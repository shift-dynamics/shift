#include "shift/core/dem/aggregates.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <numeric>
#include <thread>

#include "shift/core/collision_geometry/fitting.h"
#include "shift/core/exception.h"

namespace shift {
namespace core {
namespace dem {

/* the radius about the center of mass that holds a particle of t */
static double BoundingRadius(const shift::core::dem::Template& t) {
  if(!t.hull.vertices.empty()) {
    return t.hull.BoundingRadius();
  }
  double radius = 0.0;
  for(const auto& s : t.spheres) {
    radius = std::max(radius, std::sqrt(double(s.center[0]) * s.center[0] +
                                        double(s.center[1]) * s.center[1] +
                                        double(s.center[2]) * s.center[2]) +
                                s.radius);
  }
  return radius;
}

static ksl_vec3_t Position(const shift::core::dem::State& state, size_t g) {
  const auto& x = state.position[g];
  return ksl_vec3(x[0], x[1], x[2]);
}

static ksl_vec3_t Velocity(const shift::core::dem::State& state, size_t g) {
  const auto& v = state.velocity[g];
  return ksl_vec3(v[0], v[1], v[2]);
}

/* the rotation from the principal axes of particle g to the frame of the
particles */
static ksl_mat3x3_t Rotation(const shift::core::dem::State& state, size_t g) {
  const auto& e = state.orientation[g];
  ksl_quaternion_t q = ksl_quaternion(e[0], e[1], e[2], e[3]);
  ksl_quaternion_normalize(&q);
  ksl_mat3x3_t r;
  ksl_quaternion_toMat3x3(&q, &r);
  return r;
}

/* the angular momentum of particle g's spin, in the frame of the particles */
static ksl_vec3_t SpinMomentum(const shift::core::dem::State& state, size_t g,
                               const shift::core::dem::Template& t,
                               const ksl_mat3x3_t& r) {
  const auto& w = state.angular_velocity[g];
  const ksl_vec3_t h = ksl_vec3(double(t.inertia[0]) * w[0],
                                double(t.inertia[1]) * w[1],
                                double(t.inertia[2]) * w[2]);
  ksl_vec3_t out;
  ksl_product_drv(&r, &h, &out);
  return out;
}

shift::core::dem::Aggregate MeasureAggregate(
  const State& state, const std::vector<Template>& templates,
  const std::vector<uint32_t>& particles) {
  if(particles.empty()) {
    throw shift::core::Exception("DEM: an aggregate needs a particle");
  }
  Aggregate out;
  out.particles = particles;
  std::sort(out.particles.begin(), out.particles.end());
  out.center = ksl_vec3(0.0, 0.0, 0.0);
  out.velocity = ksl_vec3(0.0, 0.0, 0.0);
  for(uint32_t g : out.particles) {
    const double m = templates[state.template_index[g]].mass;
    const ksl_vec3_t x = Position(state, g), v = Velocity(state, g);
    out.mass += m;
    ksl_axpy_vv(m, &x, &out.center);
    ksl_axpy_vv(m, &v, &out.velocity);
  }
  ksl_vec3_scale(&out.center, 1.0 / out.mass);
  ksl_vec3_scale(&out.velocity, 1.0 / out.mass);

  /* the inertia and the angular momentum about the center of mass */
  ksl_mat3x3_t inertia;
  std::fill(&inertia.at[0][0], &inertia.at[0][0] + 9, 0.0);
  out.angular_momentum = ksl_vec3(0.0, 0.0, 0.0);
  for(uint32_t g : out.particles) {
    const Template& t = templates[state.template_index[g]];
    ksl_vec3_t d = Position(state, g), u = Velocity(state, g);
    ksl_axpy_vv(-1.0, &out.center, &d);
    ksl_axpy_vv(-1.0, &out.velocity, &u);
    const double d2 = ksl_dot_vv(&d, &d);
    const ksl_mat3x3_t r = Rotation(state, g);
    for(int i = 0; i < 3; i++) {
      for(int j = 0; j < 3; j++) {
        double sum = t.mass * ((i == j ? d2 : 0.0) - d.at[i] * d.at[j]);
        for(int k = 0; k < 3; k++) { // R I R^T; at[column][row]
          sum += r.at[k][i] * t.inertia[k] * r.at[k][j];
        }
        inertia.at[j][i] += sum;
      }
    }
    ksl_vec3_t h;
    ksl_cross_vv(&d, &u, &h);
    ksl_axpy_vv(t.mass, &h, &out.angular_momentum);
    h = SpinMomentum(state, g, t, r);
    ksl_axpy_vv(1.0, &h, &out.angular_momentum);
  }

  /* the principal axes, by ascending moment */
  ksl_mat3x3_t axes;
  shift::core::collision_geometry::Jacobi(inertia, axes);
  std::array<int, 3> order = {0, 1, 2};
  std::sort(order.begin(), order.end(), [&inertia](int i, int j) {
    return inertia.at[i][i] < inertia.at[j][j];
  });
  out.angular_velocity = ksl_vec3(0.0, 0.0, 0.0);
  for(int k = 0; k < 3; k++) {
    const int c = order[k];
    out.moments[k] = inertia.at[c][c];
    out.axes[k] = ksl_vec3(axes.at[c][0], axes.at[c][1], axes.at[c][2]);
    if(out.moments[k] > 0.0) {
      ksl_axpy_vv(ksl_dot_vv(&out.axes[k], &out.angular_momentum) /
                    out.moments[k],
                  &out.axes[k], &out.angular_velocity);
    }
  }
  const double trace = out.moments[0] + out.moments[1] + out.moments[2];
  for(int k = 0; k < 3; k++) {
    out.semi_axes[k] = std::sqrt(
      std::max(0.0, 2.5 * (trace - 2.0 * out.moments[k]) / out.mass));
  }

  double squares = 0.0;
  for(uint32_t g : out.particles) {
    ksl_vec3_t d = Position(state, g), u = Velocity(state, g), rigid;
    ksl_axpy_vv(-1.0, &out.center, &d);
    ksl_axpy_vv(-1.0, &out.velocity, &u);
    ksl_cross_vv(&out.angular_velocity, &d, &rigid);
    ksl_axpy_vv(-1.0, &rigid, &u);
    squares += ksl_dot_vv(&u, &u);
  }
  out.internal_speed = std::sqrt(squares / double(out.particles.size()));
  return out;
}

std::vector<shift::core::dem::Aggregate> FindAggregates(
  const State& state, const std::vector<Template>& templates, double link,
  size_t least) {
  if(!(link > 0.0)) {
    throw shift::core::Exception("DEM: the link of aggregates must be "
                                 "positive");
  }
  const size_t n = state.size();
  std::vector<Aggregate> out;
  if(n == 0) {
    return out;
  }
  std::vector<double> radius(templates.size());
  for(size_t t = 0; t < templates.size(); t++) {
    radius[t] = BoundingRadius(templates[t]);
  }
  /* a grid of cells as wide as the farthest link of two particles, the
  particles sorted by cell */
  double widest = 0.0;
  for(uint32_t t : state.template_index) {
    widest = std::max(widest, radius[t]);
  }
  const double width = 2.0 * link * widest;
  typedef std::array<int64_t, 3> Cell;
  std::vector<std::pair<Cell, uint32_t>> sorted(n);
  for(size_t g = 0; g < n; g++) {
    for(int k = 0; k < 3; k++) {
      sorted[g].first[k] =
        static_cast<int64_t>(std::floor(state.position[g][k] / width));
    }
    sorted[g].second = static_cast<uint32_t>(g);
  }
  std::sort(sorted.begin(), sorted.end());

  /* the particles joined to the least index of their aggregate */
  std::vector<uint32_t> parent(n);
  std::iota(parent.begin(), parent.end(), 0u);
  auto root = [&parent](uint32_t g) {
    while(parent[g] != g) {
      parent[g] = parent[parent[g]];
      g = parent[g];
    }
    return g;
  };
  /* the cells at and after each particle's own along x, y and z in order,
  so that each pair is seen once: a run of 3 cells along z, found once for
  each cell */
  for(size_t begin = 0; begin < n;) {
    const Cell cell = sorted[begin].first;
    size_t end = begin;
    while(end < n && sorted[end].first == cell) {
      end++;
    }
    for(int64_t dx = 0; dx <= 1; dx++) {
      for(int64_t dy = dx == 0 ? 0 : -1; dy <= 1; dy++) {
        const bool own = dx == 0 && dy == 0;
        const Cell first = {cell[0] + dx, cell[1] + dy,
                            cell[2] - (own ? 0 : 1)};
        const Cell last = {cell[0] + dx, cell[1] + dy, cell[2] + 1};
        auto it = std::lower_bound(sorted.begin(), sorted.end(),
                                   std::make_pair(first, uint32_t(0)));
        for(; it != sorted.end() && it->first <= last; ++it) {
          const uint32_t b = it->second;
          const size_t at = size_t(it - sorted.begin());
          for(size_t k = begin; k < end; k++) {
            if(at < end && at <= k) {
              break; // a pair of one cell once
            }
            const uint32_t a = sorted[k].second;
            double d2 = 0.0;
            for(int i = 0; i < 3; i++) {
              const double d = state.position[a][i] - state.position[b][i];
              d2 += d * d;
            }
            const double reach = link * (radius[state.template_index[a]] +
                                         radius[state.template_index[b]]);
            if(d2 <= reach * reach) {
              const uint32_t p = root(a), q = root(b);
              parent[std::max(p, q)] = std::min(p, q);
            }
          }
        }
      }
    }
    begin = end;
  }

  std::vector<std::vector<uint32_t>> members(n);
  for(size_t g = 0; g < n; g++) {
    members[root(uint32_t(g))].push_back(uint32_t(g));
  }
  for(const auto& m : members) {
    if(!m.empty() && m.size() >= least) {
      out.push_back(MeasureAggregate(state, templates, m));
    }
  }
  std::stable_sort(out.begin(), out.end(),
                   [](const Aggregate& a, const Aggregate& b) {
                     return a.mass > b.mass;
                   });
  return out;
}

shift::core::dem::Budget MeasureBudget(
  const State& state, const std::vector<Template>& templates,
  const SelfGravity& gravity, unsigned threads) {
  const size_t n = state.size();
  Budget out;
  out.center = ksl_vec3(0.0, 0.0, 0.0);
  out.momentum = ksl_vec3(0.0, 0.0, 0.0);
  out.angular_momentum = ksl_vec3(0.0, 0.0, 0.0);
  /* the positions and masses as arrays of their own, for the pairs */
  std::vector<double> x(n), y(n), z(n), mass(n);
  for(size_t g = 0; g < n; g++) {
    const double m = templates[state.template_index[g]].mass;
    const ksl_vec3_t p = Position(state, g), v = Velocity(state, g);
    x[g] = p.at[0];
    y[g] = p.at[1];
    z[g] = p.at[2];
    mass[g] = m;
    out.mass += m;
    ksl_axpy_vv(m, &p, &out.center);
    ksl_axpy_vv(m, &v, &out.momentum);
    out.translation += 0.5 * m * ksl_dot_vv(&v, &v);
  }
  if(out.mass > 0.0) {
    ksl_vec3_scale(&out.center, 1.0 / out.mass);
  }
  for(size_t g = 0; g < n; g++) {
    const Template& t = templates[state.template_index[g]];
    ksl_vec3_t d = Position(state, g), h;
    const ksl_vec3_t v = Velocity(state, g);
    ksl_axpy_vv(-1.0, &out.center, &d);
    ksl_cross_vv(&d, &v, &h);
    ksl_axpy_vv(mass[g], &h, &out.angular_momentum);
    const ksl_mat3x3_t r = Rotation(state, g);
    h = SpinMomentum(state, g, t, r);
    ksl_axpy_vv(1.0, &h, &out.angular_momentum);
    const auto& w = state.angular_velocity[g];
    for(int k = 0; k < 3; k++) {
      out.rotation += 0.5 * double(t.inertia[k]) * w[k] * w[k];
    }
  }
  if(!gravity.enabled || n < 2) {
    return out;
  }

  /* each particle with those after it, the particles handed out in blocks;
  each row's sum is kept, and the rows are added in order */
  const double softening = gravity.softening;
  const double e2 = softening * softening;
  std::vector<double> rows(n, 0.0);
  std::atomic<size_t> next(0);
  const size_t block = 64;
  auto work = [&]() {
    for(size_t begin = next.fetch_add(block); begin < n;
        begin = next.fetch_add(block)) {
      for(size_t i = begin; i < std::min(n, begin + block); i++) {
        const size_t lanes = 8; // sums side by side, for the compiler's SIMD
        double sums[lanes] = {};
        size_t j = i + 1;
        for(; j + lanes <= n; j += lanes) {
          for(size_t k = 0; k < lanes; k++) {
            const double dx = x[j + k] - x[i], dy = y[j + k] - y[i],
                         dz = z[j + k] - z[i];
            sums[k] +=
              mass[j + k] / std::sqrt(dx * dx + dy * dy + dz * dz + e2);
          }
        }
        for(; j < n; j++) {
          const double dx = x[j] - x[i], dy = y[j] - y[i], dz = z[j] - z[i];
          sums[0] += mass[j] / std::sqrt(dx * dx + dy * dy + dz * dz + e2);
        }
        for(double s : sums) {
          rows[i] += s;
        }
        rows[i] *= mass[i];
      }
    }
  };
  if(threads == 0) {
    threads = std::max(1u, std::thread::hardware_concurrency());
  }
  threads = unsigned(std::min<size_t>(threads, (n + block - 1) / block));
  std::vector<std::thread> workers;
  for(unsigned k = 1; k < threads; k++) {
    workers.emplace_back(work);
  }
  work();
  for(auto& w : workers) {
    w.join();
  }
  double sum = 0.0;
  for(double row : rows) {
    sum += row;
  }
  out.gravity = -double(gravity.constant) * sum;
  return out;
}

shift::core::dem::MutualOrbit OrbitOf(
  const Aggregate& a, const Aggregate& b, double gravitational_constant) {
  ksl_vec3_t d = b.center, v = b.velocity, h;
  ksl_axpy_vv(-1.0, &a.center, &d);
  ksl_axpy_vv(-1.0, &a.velocity, &v);
  ksl_cross_vv(&d, &v, &h);
  const double mu = gravitational_constant * (a.mass + b.mass);
  MutualOrbit o;
  o.separation = ksl_vec3_l2norm(&d);
  o.speed = ksl_vec3_l2norm(&v);
  /* the specific energy and the semi-latus rectum */
  const double energy = 0.5 * o.speed * o.speed - mu / o.separation;
  const double p = ksl_dot_vv(&h, &h) / mu;
  o.bound = energy < 0.0;
  o.semi_major = -0.5 * mu / energy;
  o.eccentricity = std::sqrt(std::max(0.0, 1.0 + 2.0 * energy * p / mu));
  o.periapsis = p / (1.0 + o.eccentricity);
  o.period = o.bound
               ? 2.0 * 3.14159265358979323846 *
                   std::sqrt(o.semi_major * o.semi_major * o.semi_major / mu)
               : std::numeric_limits<double>::infinity();
  return o;
}

} // namespace dem
} // namespace core
} // namespace shift
