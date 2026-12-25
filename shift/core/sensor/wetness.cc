#include "shift/core/sensor/wetness.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "ksl/matrix.h"
#include "ksl/vec3.h"
#include "shift/core/body/base.h"
#include "shift/core/body/flex.h"
#include "shift/core/context.h"
#include "shift/core/exception.h"
#include "shift/core/factory.h"
#include "shift/core/force_module/sph_fluid.h"
#include "shift/core/force_module/tire/base.h"
#include "shift/core/geometry/mesh.h"

bool shift::core::sensor::Wetness::registered_ =
  shift::core::Factory<shift::core::sensor::Base>::get()->RegisterModule(
    "wetness", shift::core::sensor::Wetness::Create);

std::unique_ptr<shift::core::sensor::Wetness>
shift::core::sensor::Wetness::Create() {
  return std::make_unique<shift::core::sensor::Wetness>();
}

void shift::core::sensor::Wetness::DeclareParameters() {
  shift::core::sensor::Base::DeclareParameters();
  DeclareParameter("bodies", &body_names_,
                   "the bodies whose surfaces the liquid wets, each found by "
                   "name anywhere in the model; their meshes (geometry of "
                   "type mesh) are the surfaces",
                   true);
  DeclareParameter("liquid", &liquid_name_,
                   "the force module of type sph_fluid whose particles wet "
                   "the bodies",
                   true);
  DeclareParameter("cell_size", &cell_size_,
                   "the side of the cubic cells of each body's grid (m), "
                   "over which the wetness of its surfaces is resolved",
                   false);
  DeclareParameter("film_thickness", &film_thickness_,
                   "the thickness of the film of liquid on a surface just "
                   "out of it (m), which the <body>_film output reports as "
                   "it runs off",
                   false);
  DeclareParameter("runoff_time", &runoff_time_,
                   "the time constant (s) in which the film runs off a "
                   "level top facing up; a vertical face drains in 0.3 of "
                   "it",
                   false);
  DeclareParameter("evaporation_time", &evaporation_time_,
                   "the time (s) in which the damp layer left after the "
                   "film runs off evaporates from a face, on average, "
                   "standing in the open; a face toward the ground takes "
                   "up to twice as long, and moving through the air "
                   "shortens it",
                   false);
}

/* -------------------------------------------------------------- drying */

static double Smoothstep(double a, double b, double x) {
  const double s = std::clamp((x - a) / (b - a), 0.0, 1.0);
  return s * s * (3.0 - 2.0 * s);
}

double shift::core::sensor::Wetness::Film(double soak, double age, double up,
                                          double runoff_time) {
  const double t = std::max(runoff_time * (0.3 + 0.7 * up), 1e-6);
  return soak * std::exp(-std::max(age, 0.0) / t);
}

double shift::core::sensor::Wetness::Water(double soak, double age, double up,
                                           double down, double threshold,
                                           double runoff_time,
                                           double evaporation_time) {
  const double film =
    shift::core::sensor::Wetness::Film(soak, age, up, runoff_time);
  const double t = std::max(evaporation_time * (1.0 + down), 1e-6);
  const double damp =
    soak * (1.0 - Smoothstep(threshold - 0.12, threshold + 0.12,
                             std::max(age, 0.0) / t));
  return std::max(film, damp);
}

/* the hash of wet.glsl's WetHash */
static double Hash(double x, double y, double z) {
  auto fract = [](double v) { return v - std::floor(v); };
  double p[3] = {fract(x * 0.1031), fract(y * 0.1030), fract(z * 0.0973)};
  const double d = p[0] * (p[1] + 33.33) + p[1] * (p[0] + 33.33) +
                   p[2] * (p[2] + 33.33);
  for(double& c : p) {
    c += d;
  }
  return fract((p[0] + p[1]) * p[2]);
}

double shift::core::sensor::Wetness::Noise(const ksl_vec3_t& p) {
  const double i[3] = {std::floor(p.x), std::floor(p.y), std::floor(p.z)};
  double f[3];
  for(int c = 0; c < 3; c++) {
    const double u = p.at[c] - i[c];
    f[c] = u * u * (3.0 - 2.0 * u);
  }
  double n[2][2][2];
  for(int a = 0; a < 2; a++) {
    for(int b = 0; b < 2; b++) {
      for(int c = 0; c < 2; c++) {
        n[a][b][c] = Hash(i[0] + a, i[1] + b, i[2] + c);
      }
    }
  }
  auto mix = [](double a, double b, double t) { return a + t * (b - a); };
  return mix(mix(mix(n[0][0][0], n[1][0][0], f[0]),
                 mix(n[0][1][0], n[1][1][0], f[0]), f[1]),
             mix(mix(n[0][0][1], n[1][0][1], f[0]),
                 mix(n[0][1][1], n[1][1][1], f[0]), f[1]),
             f[2]);
}

double shift::core::sensor::Wetness::Threshold(const ksl_vec3_t& p) {
  ksl_vec3_t a = p, b = p;
  ksl_vec3_scale(&a, 6.0);
  ksl_vec3_scale(&b, 23.0);
  const double n = 0.7 * Noise(a) + 0.3 * Noise(b);
  return 0.55 + 0.9 * n;
}

/* ------------------------------------------------------------- connect */

void shift::core::sensor::Wetness::Connect() {
  if(!(cell_size_ > 0.0) || !(runoff_time_ > 0.0) ||
     !(evaporation_time_ > 0.0) || film_thickness_ < 0.0) {
    throw shift::core::Exception(
      "Sensor " + get_name() + ": cell_size, runoff_time and "
      "evaporation_time must be positive, film_thickness not negative");
  }
  std::string qualified;
  try {
    context_->FindActiveComponent("force_modules", liquid_name_, &qualified);
  } catch(const shift::core::Exception& e) {
    throw shift::core::Exception("Sensor " + get_name() + ": liquid " +
                                 e.what());
  }
  liquid_ = nullptr;
  for(auto module : context_->get_active_force_modules()) {
    if(module->FullyQualifiedName(module->get_name()) == qualified) {
      liquid_ = dynamic_cast<shift::core::force_module::SphFluid*>(module);
    }
  }
  if(!liquid_) {
    throw shift::core::Exception("Sensor " + get_name() + ": liquid " +
                                 liquid_name_ +
                                 " is not a force module of type sph_fluid");
  }
  grids_.clear();
  std::vector<std::string> names;
  for(const auto& name : body_names_) {
    Grid grid;
    grid.name = name;
    grid.body = context_->FindActiveBody(name, get_parent_assembly());
    if(!grid.body) {
      throw shift::core::Exception("Sensor " + get_name() + ": body " + name +
                                   " not found among the active bodies");
    }
    for(auto module : context_->get_active_force_modules()) {
      auto tire = dynamic_cast<shift::core::force_module::tire::Base*>(module);
      if(tire && tire->get_wheel_body() == grid.body) {
        grid.wheel = true;
      }
    }
    names.push_back(name + "_wet_area");
    names.push_back(name + "_film");
    if(grid.wheel) {
      names.push_back(name + "_tread_wetness");
    }
    grids_.push_back(std::move(grid));
  }
  output_of_grid_.clear();
  int output = 0;
  for(const Grid& grid : grids_) {
    output_of_grid_.push_back(output);
    output += grid.wheel ? 3 : 2;
  }
  DeclareOutputs(names, &outputs_,
                 "wetness of a body: _wet_area, the share of its surface "
                 "wet; _film, the mean thickness of the film on it (m); "
                 "_tread_wetness, the mean water on the tread of a wheel "
                 "(0 dry to 1 just out of the liquid)");
}

void shift::core::sensor::Wetness::Load() {
  shift::core::sensor::Base::Load();
  /* the grids over the meshes, loaded by now */
  slots_.clear();
  soak_.clear();
  wet_time_.clear();
  normals_.clear();
  thresholds_.clear();
  cell_index_.clear();
  for(Grid& grid : grids_) {
    grid.tread.clear();
    BuildGrid(grid);
  }
  marks_.assign(soak_.size(), 0.f);
  clocks_.assign(grids_.size(), 0.0);
  last_poses_.assign(grids_.size(), ksl_SE3_t{});
  started_ = false;
}

void shift::core::sensor::Wetness::BuildGrid(Grid& grid) {
  /* the triangles of the body's meshes */
  std::vector<std::array<ksl_vec3_t, 3>> triangles;
  auto flex = dynamic_cast<const shift::core::body::Flex*>(grid.body);
  for(auto& geometry : grid.body->get_geometry()) {
    auto mesh = dynamic_cast<shift::core::geometry::Mesh*>(geometry.get());
    if(!mesh || !mesh->is_active()) {
      continue;
    }
    if(flex && flex->builds_model() &&
       flex->get_fe_geometry() == mesh->get_name()) {
      continue;
    }
    for(const auto& data : mesh->get_mesh_data()) {
      const auto& v = data.vertices;
      for(size_t f = 0; f + 2 < data.faces.size(); f += 3) {
        std::array<ksl_vec3_t, 3> t;
        for(int c = 0; c < 3; c++) {
          const size_t i = 3 * size_t(data.faces[f + size_t(c)]);
          if(i + 2 >= v.size()) {
            continue;
          }
          t[size_t(c)] = ksl_vec3(v[i], v[i + 1], v[i + 2]);
        }
        triangles.push_back(t);
      }
    }
  }
  if(triangles.empty()) {
    throw shift::core::Exception("Sensor " + get_name() + ": body " +
                                 grid.name + " has no mesh to wet");
  }
  ksl_vec3_t lo = triangles[0][0], hi = triangles[0][0];
  for(const auto& t : triangles) {
    for(const auto& p : t) {
      for(int c = 0; c < 3; c++) {
        lo.at[c] = std::min(lo.at[c], p.at[c]);
        hi.at[c] = std::max(hi.at[c], p.at[c]);
      }
    }
  }
  const double h = cell_size_;
  int64_t cells = 1;
  for(int c = 0; c < 3; c++) {
    grid.origin.at[c] = lo.at[c] - h;
    grid.dims[size_t(c)] =
      std::max(1, int(std::ceil((hi.at[c] - lo.at[c]) / h)) + 2);
    cells *= grid.dims[size_t(c)];
  }
  if(cells > kMaxGridCells) {
    throw shift::core::Exception(
      "Sensor " + get_name() + ": body " + grid.name + " needs " +
      std::to_string(cells) + " cells of cell_size " + std::to_string(h) +
      "; give a larger cell_size");
  }
  grid.first_slot = int64_t(slots_.size());
  grid.first = int(soak_.size());
  slots_.resize(slots_.size() + size_t(cells), -1);
  int32_t* slots = slots_.data() + grid.first_slot;
  const int nx = grid.dims[0], ny = grid.dims[1], nz = grid.dims[2];
  std::vector<std::array<double, 3>> normal_sums;
  /* each triangle, sampled at half a cell or closer: the 8 cells about
  each sample, which a lookup between cell centres reads, are surface cells,
  with the triangle's normal times its area */
  for(const auto& t : triangles) {
    ksl_vec3_t e1, e2, n;
    ksl_subtract_vv(&t[1], &t[0], &e1);
    ksl_subtract_vv(&t[2], &t[0], &e2);
    ksl_cross_vv(&e1, &e2, &n);
    const double longest = std::max(
      {ksl_vec3_l2norm(&e1), ksl_vec3_l2norm(&e2),
       std::hypot(e1.x - e2.x, e1.y - e2.y, e1.z - e2.z)});
    const int m = std::max(1, int(std::ceil(longest / (0.5 * h))));
    for(int a = 0; a <= m; a++) {
      for(int b = 0; a + b <= m; b++) {
        const double u = double(a) / m, w = double(b) / m;
        double q[3];
        for(int c = 0; c < 3; c++) {
          const double p = t[0].at[c] + u * e1.at[c] + w * e2.at[c];
          q[c] = (p - grid.origin.at[c]) / h - 0.5;
        }
        const int i0 = int(std::floor(q[0])), j0 = int(std::floor(q[1])),
                  k0 = int(std::floor(q[2]));
        for(int corner = 0; corner < 8; corner++) {
          const int i = i0 + (corner & 1), j = j0 + ((corner >> 1) & 1),
                    k = k0 + ((corner >> 2) & 1);
          if(i < 0 || j < 0 || k < 0 || i >= nx || j >= ny || k >= nz) {
            continue;
          }
          int32_t& slot = slots[i + int64_t(nx) * (j + int64_t(ny) * k)];
          if(slot < 0) {
            slot = int32_t(soak_.size());
            soak_.push_back(0.f);
            wet_time_.push_back(-kWetNow);
            cell_index_.push_back(int32_t(i + nx * (j + ny * k)));
            normal_sums.push_back({0.0, 0.0, 0.0});
          }
          auto& s = normal_sums[size_t(slot - grid.first)];
          for(int c = 0; c < 3; c++) {
            s[size_t(c)] += n.at[c] / double((m + 1) * (m + 2) / 2);
          }
        }
      }
    }
  }
  grid.count = int(soak_.size()) - grid.first;
  double r_max = 0.0;
  std::vector<double> radii;
  for(int s = 0; s < grid.count; s++) {
    const auto& sum = normal_sums[size_t(s)];
    const double l = std::sqrt(sum[0] * sum[0] + sum[1] * sum[1] +
                               sum[2] * sum[2]);
    std::array<float, 3> normal = {0.f, 0.f, 0.f};
    if(l > 0.0) {
      for(int c = 0; c < 3; c++) {
        normal[size_t(c)] = float(sum[size_t(c)] / l);
      }
    }
    normals_.push_back(normal);
    const int index = cell_index_[size_t(grid.first + s)];
    const int i = index % nx, j = (index / nx) % ny, k = index / (nx * ny);
    const ksl_vec3_t p = ksl_vec3(grid.origin.x + (i + 0.5) * h,
                                  grid.origin.y + (j + 0.5) * h,
                                  grid.origin.z + (k + 0.5) * h);
    thresholds_.push_back(float(Threshold(p)));
    /* the distance from the wheel's y axis */
    const double r = std::hypot(p.x, p.z);
    radii.push_back(r);
    r_max = std::max(r_max, r);
  }
  /* the tread of a wheel: the cells within two cells of its largest radius
  facing out */
  if(grid.wheel) {
    for(int s = 0; s < grid.count; s++) {
      const auto& n = normals_[size_t(grid.first + s)];
      const int index = cell_index_[size_t(grid.first + s)];
      const int i = index % nx, k = index / (nx * ny);
      const double x = grid.origin.x + (i + 0.5) * h;
      const double z = grid.origin.z + (k + 0.5) * h;
      const double r = radii[size_t(s)];
      const double outward = r > 0.0 ? (n[0] * x + n[2] * z) / r : 0.0;
      if(r > r_max - 2.0 * h && outward > 0.5) {
        grid.tread.push_back(grid.first + s);
      }
    }
  }
}

/* -------------------------------------------------------------- update */

void shift::core::sensor::Wetness::Dry() {
  std::fill(soak_.begin(), soak_.end(), 0.f);
  std::fill(wet_time_.begin(), wet_time_.end(), -kWetNow);
  std::fill(clocks_.begin(), clocks_.end(), 0.0);
}

void shift::core::sensor::Wetness::Mark() {
  std::fill(marks_.begin(), marks_.end(), 0.f);
  const double spacing = liquid_->get_settings().spacing;
  const double reach = 2.0 * spacing;
  const double h = cell_size_;
  struct Placed {
    ksl_SE3_t to_body; /* world to body */
    double lo[3], hi[3]; /* the grid's box in the world, and the reach */
  };
  std::vector<Placed> placed(grids_.size());
  for(size_t g = 0; g < grids_.size(); g++) {
    const Grid& grid = grids_[g];
    const ksl_SE3_t pose = context_->get_body_origin_pose(grid.body);
    ksl_SE3_inverted(&pose, &placed[g].to_body);
    for(int c = 0; c < 3; c++) {
      placed[g].lo[c] = 1e300;
      placed[g].hi[c] = -1e300;
    }
    for(int corner = 0; corner < 8; corner++) {
      ksl_vec3_t local, world;
      for(int c = 0; c < 3; c++) {
        local.at[c] = grid.origin.at[c] +
                      (((corner >> c) & 1) ? grid.dims[size_t(c)] * h : 0.0);
      }
      ksl_product_dv(&pose, &local, &world);
      for(int c = 0; c < 3; c++) {
        placed[g].lo[c] = std::min(placed[g].lo[c], world.at[c] - reach);
        placed[g].hi[c] = std::max(placed[g].hi[c], world.at[c] + reach);
      }
    }
  }
  /* the particles */
  const shift::core::sph::State& particles = liquid_->get_positions();
  const double r = reach / h;
  for(size_t k = 0; k < particles.size(); k++) {
    if(particles.kind[k] & shift::core::sph::State::kMarker) {
      continue;
    }
    const auto& x = particles.position[k];
    for(size_t g = 0; g < grids_.size(); g++) {
      const Placed& p = placed[g];
      if(x[0] < p.lo[0] || x[0] > p.hi[0] || x[1] < p.lo[1] ||
         x[1] > p.hi[1] || x[2] < p.lo[2] || x[2] > p.hi[2]) {
        continue;
      }
      const Grid& grid = grids_[g];
      const ksl_vec3_t world = ksl_vec3(x[0], x[1], x[2]);
      ksl_vec3_t local;
      ksl_product_dv(&p.to_body, &world, &local);
      double q[3];
      int lo[3], hi[3];
      for(int c = 0; c < 3; c++) {
        q[c] = (local.at[c] - grid.origin.at[c]) / h;
        lo[c] = std::max(int(std::ceil(q[c] - r - 0.5)), 0);
        hi[c] = std::min(int(std::floor(q[c] + r - 0.5)),
                         grid.dims[size_t(c)] - 1);
      }
      const int32_t* slots = slots_.data() + grid.first_slot;
      for(int kz = lo[2]; kz <= hi[2]; kz++) {
        for(int j = lo[1]; j <= hi[1]; j++) {
          for(int i = lo[0]; i <= hi[0]; i++) {
            const int32_t slot =
              slots[i + int64_t(grid.dims[0]) *
                          (j + int64_t(grid.dims[1]) * kz)];
            if(slot < 0) {
              continue;
            }
            const double d = std::sqrt(
              (i + 0.5 - q[0]) * (i + 0.5 - q[0]) +
              (j + 0.5 - q[1]) * (j + 0.5 - q[1]) +
              (kz + 0.5 - q[2]) * (kz + 0.5 - q[2]));
            const float mark =
              float(std::clamp(2.0 * (1.0 - d / r), 0.0, 1.0));
            marks_[size_t(slot)] = std::max(marks_[size_t(slot)], mark);
          }
        }
      }
    }
  }
  /* the still water beyond the liquid's box, under its level */
  const auto* still = liquid_->get_still_water();
  std::array<double, 4> box;
  double absorbing = 0.0;
  if(still && still->x.size() == 2 && still->y.size() == 2 &&
     liquid_->get_terrain_box(box, absorbing)) {
    for(const Grid& grid : grids_) {
      const ksl_SE3_t pose = context_->get_body_origin_pose(grid.body);
      for(int s = grid.first; s < grid.first + grid.count; s++) {
        const int index = cell_index_[size_t(s)];
        const int i = index % grid.dims[0];
        const int j = (index / grid.dims[0]) % grid.dims[1];
        const int kz = index / (grid.dims[0] * grid.dims[1]);
        const ksl_vec3_t local = ksl_vec3(grid.origin.x + (i + 0.5) * h,
                                          grid.origin.y + (j + 0.5) * h,
                                          grid.origin.z + (kz + 0.5) * h);
        ksl_vec3_t p;
        ksl_product_dv(&pose, &local, &p);
        const bool beyond =
          p.x < box[0] || p.x > box[1] || p.y < box[2] || p.y > box[3];
        if(beyond && p.x >= still->x[0] && p.x <= still->x[1] &&
           p.y >= still->y[0] && p.y <= still->y[1] && p.z > still->level) {
          marks_[size_t(s)] = 1.f;
        }
      }
    }
  }
}

void shift::core::sensor::Wetness::UpdateOutputs(double t, const double*) {
  changes_.clear();
  if(!started_ || t < last_time_) {
    Dry();
    started_ = true;
    last_time_ = t;
    for(size_t g = 0; g < grids_.size(); g++) {
      last_poses_[g] = context_->get_body_origin_pose(grids_[g].body);
    }
  }
  const double dt = t - last_time_;
  /* the clocks: faster through the air */
  std::vector<double> before = clocks_;
  for(size_t g = 0; g < grids_.size(); g++) {
    const ksl_SE3_t pose = context_->get_body_origin_pose(grids_[g].body);
    if(dt > 0.0) {
      ksl_vec3_t moved;
      ksl_subtract_vv(&pose.t, &last_poses_[g].t, &moved);
      const double speed = ksl_vec3_l2norm(&moved) / dt;
      clocks_[g] += dt * (1.0 + speed / kAirSpeed);
    }
    last_poses_[g] = pose;
  }
  last_time_ = t;
  Mark();
  for(size_t g = 0; g < grids_.size(); g++) {
    const Grid& grid = grids_[g];
    const ksl_SE3_t& pose = last_poses_[g];
    for(int s = grid.first; s < grid.first + grid.count; s++) {
      const float mark = marks_[size_t(s)];
      float soak = soak_[size_t(s)];
      float wet = wet_time_[size_t(s)];
      if(mark > 0.f) {
        if(wet != kWetNow) {
          /* wet again: as wet as the liquid makes it, or as it still is */
          const auto& nb = normals_[size_t(s)];
          const ksl_vec3_t n_body = ksl_vec3(nb[0], nb[1], nb[2]);
          ksl_vec3_t n;
          ksl_product_drv(&pose.R, &n_body, &n);
          const double left =
            Water(soak, clocks_[g] - wet, std::max(-n.z, 0.0),
                  std::max(n.z, 0.0), thresholds_[size_t(s)], runoff_time_,
                  evaporation_time_);
          soak = std::max(mark, float(left));
        } else {
          soak = std::max(soak, mark);
        }
        wet = kWetNow;
      } else if(wet == kWetNow) {
        /* out of the liquid since the last output time */
        wet = float(before[g]);
      }
      if(soak != soak_[size_t(s)] || wet != wet_time_[size_t(s)]) {
        soak_[size_t(s)] = soak;
        wet_time_[size_t(s)] = wet;
        changes_.push_back({int32_t(s), soak, wet});
      }
    }
  }
  Measure();
}

void shift::core::sensor::Wetness::Measure() {
  for(size_t g = 0; g < grids_.size(); g++) {
    const Grid& grid = grids_[g];
    const ksl_SE3_t pose = context_->get_body_origin_pose(grid.body);
    std::vector<double> water(size_t(grid.count));
    int wet = 0;
    double film = 0.0;
    for(int s = grid.first; s < grid.first + grid.count; s++) {
      const auto& nb = normals_[size_t(s)];
      const ksl_vec3_t n_body = ksl_vec3(nb[0], nb[1], nb[2]);
      ksl_vec3_t n;
      ksl_product_drv(&pose.R, &n_body, &n);
      const double up = std::max(-n.z, 0.0), down = std::max(n.z, 0.0);
      const double soak = soak_[size_t(s)];
      const double age =
        wet_time_[size_t(s)] == kWetNow ? 0.0
                                        : clocks_[g] - wet_time_[size_t(s)];
      const double w = soak > 0.0
                         ? Water(soak, age, up, down, thresholds_[size_t(s)],
                                 runoff_time_, evaporation_time_)
                         : 0.0;
      water[size_t(s - grid.first)] = w;
      wet += w > 0.5 ? 1 : 0;
      film += soak > 0.0 ? Film(soak, age, up, runoff_time_) : 0.0;
    }
    const size_t o = size_t(output_of_grid_[g]);
    const double count = std::max(grid.count, 1);
    outputs_[o] = wet / count;
    outputs_[o + 1] = film_thickness_ * film / count;
    if(grid.wheel) {
      double tread = 0.0;
      for(int s : grid.tread) {
        tread += water[size_t(s - grid.first)];
      }
      outputs_[o + 2] =
        grid.tread.empty() ? 0.0 : tread / double(grid.tread.size());
    }
  }
}

void shift::core::sensor::Wetness::Checkpoint(
  shift::core::checkpoint::Archive& archive) {
  shift::core::sensor::Base::Checkpoint(archive);
  archive.Version("sensor::Wetness", 1);
  archive.Value("started", started_);
  archive.Value("last_time", last_time_);
  archive.Values("soak", soak_.data(), soak_.size());
  archive.Values("wet_time", wet_time_.data(), wet_time_.size());
  archive.Values("clocks", clocks_.data(), clocks_.size());
  archive.Values("last_poses", last_poses_.data(), last_poses_.size());
  archive.Values("changes", changes_);
  archive.Values("outputs", outputs_.data(), outputs_.size());
}

void shift::core::sensor::Wetness::SetCells(
  const std::vector<float>& soak, const std::vector<float>& wet_time,
  const std::vector<double>& clocks) {
  if(soak.size() != soak_.size() || wet_time.size() != wet_time_.size() ||
     clocks.size() != clocks_.size()) {
    throw shift::core::Exception("Sensor " + get_name() +
                                 ": the cells set do not match its grids");
  }
  soak_ = soak;
  wet_time_ = wet_time;
  clocks_ = clocks;
  Measure();
}
