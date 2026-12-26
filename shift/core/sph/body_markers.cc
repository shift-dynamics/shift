#include "shift/core/sph/body_markers.h"

#include <algorithm>
#include <cmath>

#include "ksl/vec3.h"
#include "shift/core/collision_geometry/base.h"
#include "shift/core/exception.h"

size_t shift::core::sph::AddBodyMarkers(
  const ksl_SE3_t& body_pose,
  const std::vector<shift::core::collision_geometry::Base*>& geometry_list,
  uint32_t body, double spacing, long layers, const Material& material,
  const std::string& where, State& state) {
  const double s = spacing;
  size_t count = 0;
  for(shift::core::collision_geometry::Base* geometry : geometry_list) {
    geometry->UpdatePose(body_pose);
    const ksl_SE3_t& d = geometry->get_d_absolute();
    /* the box of the geometry along its axes, in lattice points */
    long lo[3], hi[3];
    bool bounded = true;
    for(int a = 0; a < 3; a++) {
      double extent[2];
      for(int side = 0; side < 2; side++) {
        const double sign = side == 0 ? -1.0 : 1.0;
        const ksl_vec3_t direction = {{sign * d.R.v[a].x, sign * d.R.v[a].y,
                                       sign * d.R.v[a].z}};
        ksl_vec3_t local, global;
        int hint = 0;
        geometry->Support(direction, local, global, hint);
        const ksl_vec3_t r = {{global.x - d.t.x, global.y - d.t.y,
                               global.z - d.t.z}};
        extent[side] = ksl_dot_vv(&d.R.v[a], &r);
      }
      if(!std::isfinite(extent[0]) || !std::isfinite(extent[1])) {
        bounded = false;
        break;
      }
      lo[a] = static_cast<long>(std::floor(extent[0] / s)) - 1;
      hi[a] = static_cast<long>(std::ceil(extent[1] / s)) + 1;
    }
    if(!bounded) {
      throw shift::core::Exception(where + "the collision geometry " +
                                   geometry->get_name() + " is unbounded");
    }
    const long n[3] = {hi[0] - lo[0] + 1, hi[1] - lo[1] + 1,
                       hi[2] - lo[2] + 1};
    if(double(n[0]) * n[1] * n[2] > 5e7) {
      throw shift::core::Exception(where + "too large for markers at "
                                   "this spacing");
    }
    auto point = [&](double u, double v, double w) {
      const double c[3] = {u, v, w};
      ksl_vec3_t p = d.t;
      for(int a = 0; a < 3; a++) {
        for(int k = 0; k < 3; k++) {
          p.at[k] += d.R.v[a].at[k] * c[a];
        }
      }
      return p;
    };
    auto index = [&](long i, long j, long k) {
      return static_cast<size_t>(((k - lo[2]) * n[1] + (j - lo[1])) * n[0] +
                                 (i - lo[0]));
    };
    /* inside, then the shell: inside, with a point outside within layers
    along an axis (an erosion of the inside, axis by axis) */
    std::vector<char> inside(size_t(n[0]) * n[1] * n[2], 0);
    for(long k = lo[2]; k <= hi[2]; k++) {
      for(long j = lo[1]; j <= hi[1]; j++) {
        for(long i = lo[0]; i <= hi[0]; i++) {
          double t;
          ksl_vec3_t normal;
          if(geometry->RayCast(point((i + 0.5) * s, (j + 0.5) * s,
                                     (k + 0.5) * s),
                               d.R.v2, 1e-9 * s, t, normal) &&
             t <= 0.0) {
            inside[index(i, j, k)] = 1;
          }
        }
      }
    }
    std::vector<char> core = inside, next(inside.size());
    for(int a = 0; a < 3; a++) {
      for(long k = lo[2]; k <= hi[2]; k++) {
        for(long j = lo[1]; j <= hi[1]; j++) {
          for(long i = lo[0]; i <= hi[0]; i++) {
            char value = 1;
            for(long m = -layers; m <= layers && value; m++) {
              long c[3] = {i, j, k};
              c[a] += m;
              value = c[a] >= lo[a] && c[a] <= hi[a] &&
                      core[index(c[0], c[1], c[2])];
            }
            next[index(i, j, k)] = value;
          }
        }
      }
      core.swap(next);
    }
    std::vector<char> taken(inside.size(), 0);
    auto add = [&](const ksl_vec3_t& p) {
      const ksl_vec3_t r = {{p.x - body_pose.t.x, p.y - body_pose.t.y,
                             p.z - body_pose.t.z}};
      state.AddBodyMarker({static_cast<float>(ksl_dot_vv(&body_pose.R.v0, &r)),
                           static_cast<float>(ksl_dot_vv(&body_pose.R.v1, &r)),
                           static_cast<float>(ksl_dot_vv(&body_pose.R.v2, &r))},
                          body, material,
                          static_cast<float>(s));
      count++;
    };
    for(long k = lo[2]; k <= hi[2]; k++) {
      for(long j = lo[1]; j <= hi[1]; j++) {
        for(long i = lo[0]; i <= hi[0]; i++) {
          if(inside[index(i, j, k)] && !core[index(i, j, k)]) {
            taken[index(i, j, k)] = 1;
            add(point((i + 0.5) * s, (j + 0.5) * s, (k + 0.5) * s));
          }
        }
      }
    }
    /* the surface, along each axis from both sides */
    for(int a = 0; a < 3; a++) {
      const int b1 = (a + 1) % 3, b2 = (a + 2) % 3;
      for(int side = 0; side < 2; side++) {
        const double sign = side == 0 ? 1.0 : -1.0;
        const ksl_vec3_t direction = {{sign * d.R.v[a].x, sign * d.R.v[a].y,
                                       sign * d.R.v[a].z}};
        const double from = (side == 0 ? lo[a] : hi[a]) * s;
        const double reach = (hi[a] - lo[a]) * s;
        for(long v = lo[b2]; v <= hi[b2]; v++) {
          for(long u = lo[b1]; u <= hi[b1]; u++) {
            double c[3];
            c[a] = from;
            c[b1] = (u + 0.5) * s;
            c[b2] = (v + 0.5) * s;
            double t;
            ksl_vec3_t normal;
            if(!geometry->RayCast(point(c[0], c[1], c[2]), direction, reach,
                                  t, normal)) {
              continue;
            }
            /* half a spacing inside, as the walls' markers are, so that the
            soil meets the body at its surface; on the surface where the
            body is thinner */
            c[a] = from + sign * (t + 0.5 * s);
            double depth;
            if(!(geometry->RayCast(point(c[0], c[1], c[2]), direction,
                                   1e-9 * s, depth, normal) &&
                 depth <= 0.0)) {
              c[a] = from + sign * t;
            }
            long cell[3];
            for(int m = 0; m < 3; m++) {
              cell[m] = std::clamp(static_cast<long>(std::floor(c[m] / s)),
                                   lo[m], hi[m]);
            }
            const size_t key = index(cell[0], cell[1], cell[2]);
            if(!taken[key]) {
              taken[key] = 1;
              add(point(c[0], c[1], c[2]));
            }
          }
        }
      }
    }
  }
  return count;
}
