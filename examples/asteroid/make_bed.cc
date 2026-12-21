/* asteroid-bed: writes the models of a bed of regolith like Bennu's surface,
for a probe's low speed impact (see readme.rst): the rocks, convex hulls of
22 sizes from 3 to 25 mm in the numbers of a power law, their particles placed
apart in a tall column, and the models that settle them into a bed and
relax it to the asteroid's gravity. The shapes and the placement are
shift's (shift::core::dem::RockPointsOfAspect, Template::OfHull,
PlaceParticles); the same seed always writes the same files. */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <random>
#include <string>
#include <vector>

#include "argagg/argagg.hpp"
#include "shift/core/dem/dem.h"
#include "shift/core/exception.h"
#include "ksl/quaternion.h"

namespace shift {
namespace examples {

static const double kPi = 3.14159265358979323846;

/* the size bins, 1 mm wide from 3 to 25 mm, by the diameter of the sphere
of a particle's volume, and their numbers of particles: a volumetric power law
dN/dD ~ D^-3.6 filling 11,700 cm^3 of solid, 0.52 of a bed 30 x 50 x 15 cm */
static const int kBins = 22;
static const double kFirstDiameter = 0.0035; // m, the mean of the first bin
static const int kCounts[kBins] = {49572, 19611, 9415, 5126, 3050, 1938,
                                   1296,  903,   650,  481,  364,  282,
                                   221,   177,   143,  117,  97,   81,
                                   68,    58,    49,   43};

/* the bed: width (y), length (x, the probe's direction) and depth (m) */
static const double kWidth = 0.30, kLength = 0.50, kDepth = 0.15;
/* Bennu's gravity at its surface (m/s^2) */
static const double kBennuGravity = 7.0e-5;

/* the triaxial aspect ratios of rubble-pile rocks: b/a ~ N(0.71, 0.13) in
[0.45, 0.98], c/a ~ N(0.48, 0.11) in [0.25, b/a] */
static const double kMeanBA = 0.71, kSpreadBA = 0.13;
static const double kMeanCA = 0.48, kSpreadCA = 0.11;
static const double kLeastBA = 0.45, kMostBA = 0.98, kLeastCA = 0.25;
static const float kJitter = 0.15f; // radial, of the points of a rock
/* the probe: a cube of side kProbeSide and mass kProbeMass, of the rocks'
stiffness, whose lowest corner starts kProbeClearance above the bed's
nominal surface */
static const double kProbeSide = 0.05, kProbeMass = 0.2;
static const double kProbeClearance = 0.01;

struct Options {
  std::string output;
  uint32_t seed = 1;
  int prototypes = 18;
  double fraction = 1.0;
  double density = 2200.0;
  double youngs_modulus = 5.0e6;
  double poisson_ratio = 0.35;
  double restitution = 0.6;
  double wall_restitution = 0.3;
  double friction = 0.5;
  double settle_gravity = 1.0;
  double settle_time = 3.0;
  double relax_gravity = 0.01;
  double relax_time = 0.1;
  double hold_time = 1.0;
  double probe_speed = 0.1;
  double probe_angle = 45.0;
  double probe_spin = 2.0 * kPi;
  double probe_restitution = 0.6;
  double impact_time = 2.0;
  double frozen_depth = 0.01;
  double column_fraction = 0.2;
  int max_neighbors = 4096;
  std::string device = "gpu";
};

static std::string Number(double x) {
  char s[32];
  std::snprintf(s, sizeof(s), "%.9g", x);
  return s;
}

static std::string RockName(int bin, int prototype) {
  char s[32];
  std::snprintf(s, sizeof(s), "rock_%02d_%02d", bin, prototype);
  return s;
}

static void WriteObj(const std::string& path,
                     const shift::core::dem::Template& t) {
  std::ofstream f(path);
  f.precision(9);
  for(const auto& v : t.mesh_vertices) {
    f << "v " << v[0] << " " << v[1] << " " << v[2] << "\n";
  }
  for(const auto& tri : t.mesh_triangles) {
    f << "f " << tri[0] + 1 << " " << tri[1] + 1 << " " << tri[2] + 1 << "\n";
  }
  if(!f) {
    throw shift::core::Exception("asteroid-bed: can't write " + path);
  }
}

/* the probe of the impact model: the position (m) and orientation of its
center in the bed's frame, its velocity and angular velocity in its own
axes (the float joint's), and the integrator's longest step (s) */
struct Probe {
  double position[3];
  ksl_quaternion_t orientation;
  double velocity[6];
  double hmax;
};

/* a model of the bed's particles: gravity g (m/s^2, down), filled from fill,
saving the particles at the end to save, frozen below the floor's frozen_depth
if frozen, run for time_span with the fastest collisions at max_speed; with
probe, the probe's impact, its motion logged to impact_probe.csv and the
whole run, the rocks too, to impact.h5. The impact has no walls at the
sides, which would keep the rocks thrown up over the bed: the rocks within
the largest bounding radius of each side, all those that touch it, are
frozen instead, a wall of the bed's own rocks as high as the bed */
static void WriteModel(const std::string& path, const std::string& name,
                       const Options& o,
                       const std::vector<std::string>& names,
                       const std::vector<shift::core::dem::Template>& rocks,
                       double half_x, double half_y, double g,
                       const std::string& fill, const std::string& save,
                       bool frozen, double time_span, double max_speed,
                       const Probe* probe = nullptr) {
  std::ofstream f(path);
  f << R"({
 "model_parameters": {
  "version": "0.2",
  "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
            "time": "seconds"},
  "gravity": [0, 0, )" << Number(g) << R"(],
  "solvers": [{"type": "rnca"}],
  "integrators": [{"type": "ode113", "time_span": )" << Number(time_span)
    << R"(, "time_step": )" << (probe ? "0.01" : "0.05")
    << R"(, "hmax": )" << Number(probe ? probe->hmax : 0.001) << "}]";
  if(probe) {
    f << R"(,
  "loggers": [{"type": "csv", "csv_logfile": "impact_probe.csv",
               "timestamp_logfile": false},
              {"type": "hdf5", "logfile": "impact.h5"}])";
  }
  f << R"(
 },
 "assemblies": [
  {
   "name": ")" << name << R"(",
)";
  if(probe) {
    const double inertia = kProbeMass * kProbeSide * kProbeSide / 6.0;
    const double h = 0.5 * kProbeSide;
    const ksl_quaternion_t& q = probe->orientation;
    f << R"(   "bodies": [
    {"name": "probe", "center_of_mass": [0, 0, 0],
     "inertia": {"mass": )" << Number(kProbeMass) << R"(, "Ixx": )"
      << Number(inertia) << R"(, "Iyy": )" << Number(inertia) << R"(, "Izz": )"
      << Number(inertia) << R"(,
                 "Ixy": 0, "Iyz": 0, "Izx": 0},
     "geometry": [{"name": "probe_mesh", "type": "mesh",
                   "filename": ["probe.obj"]}],
     "collision_geometry": [{"name": "probe_box", "type": "box",
                             "half_extents": [)" << Number(h) << ", "
      << Number(h) << ", " << Number(h) << R"(], "contact": false}]}
   ],
   "joints": [
    {"name": "flight", "type": "float", "parent": [["fixed"], "origin"],
     "child": [["probe"], "origin"],
     "initial_displacement": {"T": [)" << Number(probe->position[0]) << ", "
      << Number(probe->position[1]) << ", " << Number(probe->position[2])
      << R"(],
                              "quaternion": [)" << Number(q.x) << ", "
      << Number(q.y) << ", " << Number(q.z) << ", " << Number(q.w) << R"(]},
     "initial_velocity": [)";
    for(int k = 0; k < 6; k++) {
      f << Number(probe->velocity[k]) << (k < 5 ? ", " : "]}\n");
    }
    f << R"(   ],
)";
  } else {
    f << R"(   "bodies": [
    {"name": "anchor", "center_of_mass": [0, 0, 1],
     "inertia": {"mass": 1, "Ixx": 1e-3, "Iyy": 1e-3, "Izz": 1e-3,
                 "Ixy": 0, "Iyz": 0, "Izx": 0}}
   ],
   "joints": [
    {"name": "hold", "type": "revolute", "parent": [["fixed"], "origin"],
     "child": [["anchor"], "origin"], "axis": [0, 0, 1]}
   ],
)";
  }
  f << R"(   "force_modules": [
    {
     "type": "dem",
     "name": "regolith",
     "device": ")" << o.device << R"(",
     "max_speed": )" << Number(max_speed) << R"(,
     "max_neighbors": )" << o.max_neighbors << R"(,
     "save": ")" << save << R"(",
     "materials": [
      {"name": "regolith", "youngs_modulus": )" << Number(o.youngs_modulus)
    << R"(, "poisson_ratio": )" << Number(o.poisson_ratio)
    << R"(, "restitution": )" << Number(o.restitution)
    << R"(, "friction": )" << Number(o.friction) << R"(},
      {"name": "wall", "youngs_modulus": )" << Number(o.youngs_modulus)
    << R"(, "poisson_ratio": )" << Number(o.poisson_ratio)
    << R"(, "restitution": )" << Number(o.wall_restitution)
    << R"(, "friction": )" << Number(o.friction) << "}";
  if(probe) {
    f << R"(,
      {"name": "probe", "youngs_modulus": )" << Number(o.youngs_modulus)
      << R"(, "poisson_ratio": )" << Number(o.poisson_ratio)
      << R"(, "restitution": )" << Number(o.probe_restitution)
      << R"(, "friction": )" << Number(o.friction) << "}";
  }
  f << R"(
     ],
     "pairs": [
      {"materials": ["regolith", "wall"], "restitution": )"
    << Number(o.wall_restitution) << R"(, "friction": )"
    << Number(o.friction) << "}";
  if(probe) {
    f << R"(,
      {"materials": ["regolith", "probe"], "restitution": )"
      << Number(o.probe_restitution) << R"(, "friction": )"
      << Number(o.friction) << "}";
  }
  f << R"(
     ],
     "particles": [
)";
  for(size_t k = 0; k < rocks.size(); k++) {
    const auto& t = rocks[k];
    f << "      {\"name\": \"" << names[k] << "\", \"material\": \"regolith\", "
      << "\"hull\": \"rocks/" << names[k] << ".obj\",\n       \"mass\": "
      << Number(t.mass) << ", \"inertia\": [" << Number(t.inertia[0]) << ", "
      << Number(t.inertia[1]) << ", " << Number(t.inertia[2]) << "]}"
      << (k + 1 < rocks.size() ? ",\n" : "\n");
  }
  f << R"(     ],
     "fill": [{"file": ")" << fill << R"("}],
)";
  /* boxes of frozen particles, min and max (z down) */
  std::vector<std::array<double, 6>> boxes;
  if(frozen) {
    boxes.push_back({-half_x, -half_y, -o.frozen_depth, half_x, half_y, 0.0});
  }
  if(probe) {
    double d = 0.0;
    for(const auto& t : rocks) {
      d = std::max(d, double(t.hull.BoundingRadius()));
    }
    const double top = -1.0; // above any rock
    boxes.push_back({-half_x, -half_y, top, -half_x + d, half_y, 0.0});
    boxes.push_back({half_x - d, -half_y, top, half_x, half_y, 0.0});
    boxes.push_back({-half_x, -half_y, top, half_x, -half_y + d, 0.0});
    boxes.push_back({-half_x, half_y - d, top, half_x, half_y, 0.0});
  }
  if(!boxes.empty()) {
    f << R"(     "frozen": [)";
    for(size_t b = 0; b < boxes.size(); b++) {
      const auto& x = boxes[b];
      f << (b > 0 ? ",\n                " : "") << "{\"min\": [" << Number(x[0])
        << ", " << Number(x[1]) << ", " << Number(x[2]) << "], \"max\": ["
        << Number(x[3]) << ", " << Number(x[4]) << ", " << Number(x[5])
        << "]}";
    }
    f << "],\n";
  }
  f << R"(     "walls": [
      {"normal": [0, 0, -1], "offset": 0, "material": "wall"})";
  if(probe) {
    f << R"(
     ])";
  } else {
    f << R"(,
      {"normal": [1, 0, 0], "offset": )" << Number(-half_x)
    << R"(, "material": "wall"},
      {"normal": [-1, 0, 0], "offset": )" << Number(-half_x)
    << R"(, "material": "wall"},
      {"normal": [0, 1, 0], "offset": )" << Number(-half_y)
    << R"(, "material": "wall"},
      {"normal": [0, -1, 0], "offset": )" << Number(-half_y)
    << R"(, "material": "wall"}
     ])";
  }
  if(probe) {
    f << R"(,
     "bodies": [{"body": "probe", "geometry": ["probe_box"],
                 "material": "probe"}])";
  }
  f << R"(
    }
   ]
  }
 ]
}
)";
  if(!f) {
    throw shift::core::Exception("asteroid-bed: can't write " + path);
  }
}

static void Write(const Options& o) {
  namespace fs = std::filesystem;
  fs::create_directories(fs::path(o.output) / "rocks");
  std::mt19937 generator(o.seed);
  std::normal_distribution<double> normal(0.0, 1.0);
  std::uniform_real_distribution<double> uniform(0.0, 1.0);
  /* the prototypes: rocks of unit volume, each of its own aspect ratios and
  number of points */
  std::vector<std::vector<std::array<float, 3>>> prototypes;
  std::printf("prototype   b/a    c/a   points vertices\n");
  for(int p = 0; p < o.prototypes; p++) {
    const double ba = std::clamp(kMeanBA + kSpreadBA * normal(generator),
                                 kLeastBA, kMostBA);
    const double ca = std::clamp(kMeanCA + kSpreadCA * normal(generator),
                                 kLeastCA, ba);
    const uint32_t count = 14 + static_cast<uint32_t>(generator() % 5);
    prototypes.push_back(shift::core::dem::RockPointsOfAspect(
      o.seed * 1000u + static_cast<uint32_t>(p), static_cast<float>(ba),
      static_cast<float>(ca), count, kJitter));
    const auto t =
      shift::core::dem::Template::OfHull(prototypes.back(), 1.0f, 0);
    const auto aspect = t.hull.Aspect();
    std::printf("%9d  %5.3f  %5.3f  %6u %8zu\n", p, aspect[0], aspect[1],
                count, t.hull.vertices.size());
  }
  /* the rocks: each prototype at each bin's size, the sphere of its volume
  of the bin's mean diameter */
  std::vector<shift::core::dem::Template> rocks;
  std::vector<std::string> names;
  for(int b = 0; b < kBins; b++) {
    const double diameter = kFirstDiameter + 0.001 * b;
    const float scale = static_cast<float>(
      std::cbrt(kPi / 6.0 * diameter * diameter * diameter));
    for(int p = 0; p < o.prototypes; p++) {
      std::vector<std::array<float, 3>> points = prototypes[p];
      for(auto& v : points) {
        for(int k = 0; k < 3; k++) {
          v[k] *= scale;
        }
      }
      rocks.push_back(shift::core::dem::Template::OfHull(
        points, static_cast<float>(o.density), 0));
      names.push_back(RockName(b, p));
      WriteObj((fs::path(o.output) / "rocks" / (names.back() + ".obj")).string(),
               rocks.back());
    }
  }
  /* the particles: the numbers of each bin, of fraction of the bed, each of a
  prototype at random */
  std::vector<uint32_t> shapes;
  double solid = 0.0;
  for(int b = 0; b < kBins; b++) {
    const long count = std::lround(o.fraction * kCounts[b]);
    for(long k = 0; k < count; k++) {
      const uint32_t p = static_cast<uint32_t>(generator() % o.prototypes);
      shapes.push_back(static_cast<uint32_t>(b * o.prototypes) + p);
      solid += rocks[shapes.back()].mass / o.density;
    }
  }
  /* placed apart, the largest first, turned at random, in a column over the
  bed's floor of fraction of its area, as tall as column_fraction of it
  holds them */
  std::sort(shapes.begin(), shapes.end(), [&rocks](uint32_t a, uint32_t b) {
    const float ra = rocks[a].hull.BoundingRadius(),
                rb = rocks[b].hull.BoundingRadius();
    return ra > rb || (ra == rb && a < b);
  });
  shift::core::dem::State state;
  for(uint32_t s : shapes) {
    state.AddParticle(s, {0.0, 0.0, 0.0});
    double q[4], size = 0.0;
    for(int k = 0; k < 4; k++) {
      q[k] = normal(generator);
      size += q[k] * q[k];
    }
    size = std::sqrt(size);
    state.orientation.back() = {
      static_cast<float>(q[0] / size), static_cast<float>(q[1] / size),
      static_cast<float>(q[2] / size), static_cast<float>(q[3] / size)};
  }
  const double side = std::sqrt(o.fraction);
  const double half_x = 0.5 * kLength * side, half_y = 0.5 * kWidth * side;
  const double area = 4.0 * half_x * half_y;
  const double height = std::max(kDepth, solid / (o.column_fraction * area));
  const auto placed = shift::core::dem::PlaceParticles(
    rocks, state, {-half_x, -half_y, -height}, {half_x, half_y, 0.0}, o.seed);
  for(size_t g = 0; g < state.size(); g++) {
    state.position[g] = placed[g];
  }
  shift::core::dem::WriteParticles(
    (fs::path(o.output) / "particles.csv").string(), state, names);
  /* the models: settle, then lower gravity in two steps; each step lets
  go of most of the elastic energy of the bed's weight at once, and the
  rocks are stopped after it (asteroid-rest) before the next */
  const double fall = std::sqrt(2.0 * o.settle_gravity * height);
  WriteModel((fs::path(o.output) / "settle.json").string(), "settle", o,
             names, rocks, half_x, half_y, o.settle_gravity, "particles.csv",
             "settled.csv", false, o.settle_time, std::max(0.1, fall));
  WriteModel((fs::path(o.output) / "relax.json").string(), "relax", o, names,
             rocks, half_x, half_y, o.relax_gravity, "settled.csv",
             "relaxed.csv", true, o.relax_time, 0.1);
  WriteModel((fs::path(o.output) / "bennu.json").string(), "bennu", o, names,
             rocks, half_x, half_y, kBennuGravity, "relaxed_rest.csv",
             "bennu.csv", false, o.relax_time, 0.1);
  WriteModel((fs::path(o.output) / "hold.json").string(), "hold", o, names,
             rocks, half_x, half_y, kBennuGravity, "bennu_rest.csv",
             "bed.csv", false, o.hold_time, 0.1);
  /* the impact: the probe turned at random and spinning about a random
  axis, of a generator of its own so that the bed is the same whatever the
  probe, its center headed down at probe_angle from the vertical, along x,
  to cross the bed's nominal surface over the middle of the floor */
  std::mt19937 probe_generator(o.seed + 1);
  std::normal_distribution<double> probe_normal(0.0, 1.0);
  Probe probe;
  double axis[3], size = 0.0;
  for(int k = 0; k < 4; k++) {
    probe.orientation.at[k] = probe_normal(probe_generator);
    size += probe.orientation.at[k] * probe.orientation.at[k];
  }
  for(int k = 0; k < 4; k++) {
    probe.orientation.at[k] /= std::sqrt(size);
  }
  size = 0.0;
  for(int k = 0; k < 3; k++) {
    axis[k] = probe_normal(probe_generator);
    size += axis[k] * axis[k];
  }
  ksl_mat3x3_t r;
  ksl_quaternion_toMat3x3(&probe.orientation, &r);
  double reach = 0.0; // of the lowest corner below the center
  for(int k = 0; k < 3; k++) {
    reach += 0.5 * kProbeSide * std::abs(r.at[k][2]);
  }
  const double above = kProbeClearance + reach;
  const double angle = o.probe_angle * kPi / 180.0;
  const double v[3] = {o.probe_speed * std::sin(angle), 0.0,
                       o.probe_speed * std::cos(angle)};
  probe.position[0] = -above * std::tan(angle);
  probe.position[1] = 0.0;
  probe.position[2] = -(kDepth + above);
  for(int k = 0; k < 3; k++) {
    probe.velocity[k] = r.at[k][0] * v[0] + r.at[k][1] * v[1] +
                        r.at[k][2] * v[2];
    probe.velocity[3 + k] = o.probe_spin * axis[k] / std::sqrt(size);
  }
  const double impact_speed = std::max(0.1, o.probe_speed);
  {
    /* the probe drawn: its cube, about its center, each face of its own
    four corners and its normal, so that it is drawn flat (a loader joins
    corners of the same position and normal), its triangles turning
    outward */
    std::ofstream f((fs::path(o.output) / "probe.obj").string());
    f << "mtllib probe.mtl\nusemtl probe\n";
    const double h = 0.5 * kProbeSide;
    for(int axis = 0; axis < 3; axis++) {
      for(int side = -1; side <= 1; side += 2) {
        const int u = (axis + 1) % 3, w = (axis + 2) % 3;
        const double corner[4][2] = {{-h, -h}, {h, -h}, {h, h}, {-h, h}};
        for(int c = 0; c < 4; c++) {
          double v[3];
          v[axis] = side * h;
          v[u] = corner[c][0];
          v[w] = side * corner[c][1];
          f << "v " << Number(v[0]) << " " << Number(v[1]) << " "
            << Number(v[2]) << "\n";
        }
        double n[3] = {0.0, 0.0, 0.0};
        n[axis] = side;
        f << "vn " << n[0] << " " << n[1] << " " << n[2] << "\n";
      }
    }
    for(int face = 0; face < 6; face++) {
      const int k = 4 * face + 1, n = face + 1;
      f << "f " << k << "//" << n << " " << k + 1 << "//" << n << " " << k + 2
        << "//" << n << "\nf " << k << "//" << n << " " << k + 2 << "//" << n
        << " " << k + 3 << "//" << n << "\n";
    }
    if(!f) {
      throw shift::core::Exception("asteroid-bed: can't write probe.obj");
    }
    /* dark gray and not metallic, so that it stands out against the sky,
    which a metal or a light gray would reflect */
    std::ofstream m((fs::path(o.output) / "probe.mtl").string());
    m << "# dark gray: color (linear), metalness Pm, roughness Pr\n"
         "newmtl probe\nKd 0.06 0.06 0.065\nPm 0.0\nPr 0.5\n";
    if(!m) {
      throw shift::core::Exception("asteroid-bed: can't write probe.mtl");
    }
  }
  {
    std::vector<shift::core::dem::Material> m(1);
    m[0].youngs_modulus = static_cast<float>(o.youngs_modulus);
    m[0].poisson_ratio = static_cast<float>(o.poisson_ratio);
    probe.hmax =
      2.0 * shift::core::dem::StableStep(rocks, m, impact_speed);
  }
  WriteModel((fs::path(o.output) / "impact.json").string(), "impact", o,
             names, rocks, half_x, half_y, kBennuGravity, "bed.csv",
             "impact.csv", false, o.impact_time, impact_speed, &probe);
  std::vector<shift::core::dem::Material> materials(1);
  materials[0].youngs_modulus = static_cast<float>(o.youngs_modulus);
  materials[0].poisson_ratio = static_cast<float>(o.poisson_ratio);
  std::printf(
    "%zu particles of %zu shapes, %.0f cm^3 of solid: a bed %.1f cm deep at a "
    "solid fraction of 0.52, %.1f x %.1f cm\n"
    "placed in a column %.1f cm tall (%.2f of it solid); they fall at up "
    "to %.2f m/s at %.3g m/s^2\n"
    "largest bounding radius %.1f mm; substep %.3g s\n",
    shapes.size(), rocks.size(), 1e6 * solid,
    100.0 * solid / (0.52 * area), 200.0 * half_x, 200.0 * half_y,
    100.0 * height, o.column_fraction, fall, o.settle_gravity,
    1e3 * rocks[shapes.front()].hull.BoundingRadius(),
    shift::core::dem::StableStep(rocks, materials, std::max(0.1, fall)));
}

} // namespace examples
} // namespace shift

int main(int argc, char** argv) {
  argagg::parser parser{
    {{"help", {"-h", "--help"}, "show this help message and exit", 0},
     {"output", {"-o", "--output"},
      "directory to write the models to (made if missing); required", 1},
     {"seed", {"--seed"}, "seed of the shapes and the placement (1)", 1},
     {"prototypes", {"--prototypes"},
      "number of shapes of rock, each at all 22 sizes (18)", 1},
     {"fraction", {"--fraction"},
      "fraction of the particles and of the bed's floor, 0 to 1, for a small "
      "bed (1)",
      1},
     {"density", {"--density"}, "density of the rock (2200 kg/m^3)", 1},
     {"restitution", {"--restitution"},
      "restitution of the particles (0.6)", 1},
     {"friction", {"--friction"}, "friction of the particles (0.5)", 1},
     {"settle_gravity", {"--settle-gravity"},
      "gravity the particles settle in (1 m/s^2)", 1},
     {"settle_time", {"--settle-time"}, "time to settle (3 s)", 1},
     {"relax_gravity", {"--relax-gravity"},
      "gravity of the step between settling and Bennu's (0.01 m/s^2)", 1},
     {"relax_time", {"--relax-time"},
      "time after each step of gravity, before the rocks are stopped "
      "(0.1 s)",
      1},
     {"hold_time", {"--hold-time"},
      "time the stopped bed is held in Bennu's gravity (1 s)", 1},
     {"probe_speed", {"--probe-speed"}, "speed of the probe (0.1 m/s)", 1},
     {"probe_angle", {"--probe-angle"},
      "angle of the probe's path from the vertical (45 degrees)", 1},
     {"probe_spin", {"--probe-spin"},
      "the probe's rate of spin (2 pi rad/s)", 1},
     {"probe_restitution", {"--probe-restitution"},
      "restitution between the probe and the rocks (0.6)", 1},
     {"impact_time", {"--impact-time"}, "time of the impact model (2 s)",
      1},
     {"frozen_depth", {"--frozen-depth"},
      "particles whose centers are within this of the floor are frozen, a "
      "rough floor (0.01 m)",
      1},
     {"column_fraction", {"--column-fraction"},
      "solid fraction of the column the particles are placed in (0.2)", 1},
     {"max_neighbors", {"--max-neighbors"},
      "the most neighbors of a particle (4096: the bounding sphere of a "
      "slender 25 mm rock holds some 300 to 500 small rocks, and over 1024 "
      "among the small rocks thrown up in an impact; on the GPU the room for "
      "them follows the neighbors found)",
      1},
     {"device", {"--device"}, "gpu or cpu (gpu)", 1}}};
  argagg::parser_results args;
  try {
    args = parser.parse(argc, argv);
  } catch(const std::exception& e) {
    std::cerr << e.what() << std::endl;
    return EXIT_FAILURE;
  }
  if(args["help"] || !args["output"]) {
    std::cerr << "usage: asteroid-bed --output DIRECTORY [options]\n\n"
                 "writes the rocks, the particles and the models settle.json, "
                 "relax.json, bennu.json and\nhold.json of a bed of "
                 "regolith, and impact.json of the probe's impact on it, to "
                 "run\nin that order with shift-cli, the rocks stopped with "
                 "asteroid-rest after relax and\nbennu (see readme.rst)\n\n"
              << parser;
    return args["help"] ? EXIT_SUCCESS : EXIT_FAILURE;
  }
  shift::examples::Options o;
  try {
    o.output = args["output"].as<std::string>();
    o.seed = args["seed"].as<uint32_t>(o.seed);
    o.prototypes = args["prototypes"].as<int>(o.prototypes);
    o.fraction = args["fraction"].as<double>(o.fraction);
    o.density = args["density"].as<double>(o.density);
    o.restitution = args["restitution"].as<double>(o.restitution);
    o.friction = args["friction"].as<double>(o.friction);
    o.settle_gravity = args["settle_gravity"].as<double>(o.settle_gravity);
    o.settle_time = args["settle_time"].as<double>(o.settle_time);
    o.relax_gravity = args["relax_gravity"].as<double>(o.relax_gravity);
    o.relax_time = args["relax_time"].as<double>(o.relax_time);
    o.hold_time = args["hold_time"].as<double>(o.hold_time);
    o.probe_speed = args["probe_speed"].as<double>(o.probe_speed);
    o.probe_angle = args["probe_angle"].as<double>(o.probe_angle);
    o.probe_spin = args["probe_spin"].as<double>(o.probe_spin);
    o.probe_restitution =
      args["probe_restitution"].as<double>(o.probe_restitution);
    o.impact_time = args["impact_time"].as<double>(o.impact_time);
    o.frozen_depth = args["frozen_depth"].as<double>(o.frozen_depth);
    o.column_fraction = args["column_fraction"].as<double>(o.column_fraction);
    o.max_neighbors = args["max_neighbors"].as<int>(o.max_neighbors);
    o.device = args["device"].as<std::string>(o.device);
    if(!(o.fraction > 0.0 && o.fraction <= 1.0) || o.prototypes < 1 ||
       !(o.column_fraction > 0.0 && o.column_fraction < 0.5)) {
      throw shift::core::Exception(
        "fraction must be in (0, 1], prototypes at least 1, column_fraction "
        "in (0, 0.5)");
    }
    shift::examples::Write(o);
  } catch(const std::exception& e) {
    std::cerr << "asteroid-bed: " << e.what() << std::endl;
    return EXIT_FAILURE;
  }
  return EXIT_SUCCESS;
}
