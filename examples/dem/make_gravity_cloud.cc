/* dem-gravity-cloud: writes a model of a cloud of rocks in space that falls
together under its own gravity (the dem force module's self_gravity) into a
spinning rubble pile: convex hull rocks of four sizes, in the numbers of a
power law, scattered in clumps within clumps (a box fractal, as the clumpy
starts of N-body models of star clusters; or spread evenly over a sphere,
--distribution sphere), the cloud turning about z at a fraction of the rate
of a circular orbit at its edge, sqrt(g m / r^3), and each clump drifting
at a small random velocity of its own; a tenth of the rocks float alone
between and beyond the clumps, ever fewer farther out (--scattered). The gravity sums every pair, faster than the tree
for a few thousand rocks or fewer. The shapes are shift's
(shift::core::dem::RockPointsOfAspect, Template::OfHull); the same seed
always writes the same files. The sky is black, with the stars of the HYG
database (the catalog the build downloads, meson option stars) seen from
1.1 au from the Sun. */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <random>
#include <string>
#include <unordered_map>
#include <vector>

#include "argagg/argagg.hpp"
#include "shift/core/dem/dem.h"
#include "shift/core/exception.h"

namespace shift {
namespace examples {

static const double kPi = 3.14159265358979323846;
static const double kGravitationalConstant = 6.674e-11;

/* the sizes, by the diameter of the sphere of a rock's volume (m), and
their numbers in every 100 rocks */
static const int kSizes = 4;
static const double kDiameters[kSizes] = {5.0, 7.0, 9.0, 11.0};
static const int kCounts[kSizes] = {50, 28, 15, 7};

/* the aspect ratios of rubble-pile rocks, as asteroid-bed's */
static const double kMeanBA = 0.71, kSpreadBA = 0.13;
static const double kMeanCA = 0.48, kSpreadCA = 0.11;
static const double kLeastBA = 0.45, kMostBA = 0.98, kLeastCA = 0.25;
static const float kJitter = 0.15f;

struct Options {
  std::string output;
  int rocks = 100;
  uint32_t seed = 1;
  int prototypes = 8;
  double density = 2000.0;
  double youngs_modulus = 1.0e7;
  double poisson_ratio = 0.3;
  double restitution = 0.5;
  double friction = 0.5;
  double fill = 0.0; // of the cloud's volume, by the rocks; 0: 0.003 for a
                     // fractal, 0.025 for a sphere
  double spin = 0.6;       // of the rate of a circular orbit at the edge
  double dispersion = 0.1; // random speed, of the circular speed at the edge
  std::string distribution = "fractal"; // or "sphere"
  double fractal_dimension = 2.0;
  double scattered = 0.1; // of a fractal's rocks, alone, outside the clumps
  double time = 0.0; // 0: 1.6 free-fall times
  double output_step = 30.0;
  std::string device = "gpu";
};

static std::string Number(double x) {
  char s[32];
  std::snprintf(s, sizeof(s), "%.9g", x);
  return s;
}

static std::string RockName(int size, int prototype) {
  char s[32];
  std::snprintf(s, sizeof(s), "rock_%d_%02d", size, prototype);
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
    throw shift::core::Exception("dem-gravity-cloud: can't write " + path);
  }
}

static void WriteModel(const std::string& path, const Options& o,
                       const std::vector<std::string>& names,
                       const std::vector<shift::core::dem::Template>& rocks,
                       double max_speed, size_t shapes_count) {
  std::ofstream f(path);
  f << R"({
  "model_parameters": {
    "version": "0.2",
    "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
              "time": "seconds"},
    "gravity": [0.0, 0.0, 0.0],
    "solvers": [{"type": "rnca"}],
    "integrators": [{"type": "ode113", "time_span": )"
    << Number(o.time) << R"(, "time_step": )" << Number(o.output_step)
    << R"(,
                     "hmax": )" << Number(o.output_step) << R"(}]
  },
  "environment": {
    "sky": {"type": "gradient", "zenith_color": [0, 0, 0],
            "horizon_color": [0, 0, 0], "ground_color": [0, 0, 0]},
    "sun": {"azimuth": 135, "elevation": 20, "intensity": 3},
    "stars": {"epoch": "2026-12-18",
              "observer": {"center": "Sun", "frame": "ECLIPJ2000",
                           "position": [1.1, 0, 0], "units": "au"},
              "magnitude_limit": 8}
  },
  "assemblies": [{"name": "cloud",
    "bodies": [{"name": "anchor", "center_of_mass": [0, 0, 0],
                "inertia": {"mass": 1, "Ixx": 0.001, "Iyy": 0.001,
                            "Izz": 0.001, "Ixy": 0, "Iyz": 0, "Izx": 0}}],
    "joints": [{"name": "hold", "type": "revolute",
                "parent": [["fixed"], "origin"],
                "child": [["anchor"], "origin"], "axis": [0, 0, 1]}],
    "force_modules": [{"type": "dem", "name": "rocks", "device": ")"
    << o.device << R"(",
     "self_gravity": true, "opening_angle": )"
    << (shapes_count > 5000 ? "0.5" : "0") << R"(,
     "max_speed": )" << Number(max_speed) << R"(,
     "max_neighbors": 512,
     "materials": [{"name": "rock", "youngs_modulus": )"
    << Number(o.youngs_modulus) << R"(,
                    "poisson_ratio": )" << Number(o.poisson_ratio)
    << R"(, "restitution": )" << Number(o.restitution) << R"(,
                    "friction": )" << Number(o.friction) << R"(}],
     "particles": [
)";
  for(size_t k = 0; k < rocks.size(); k++) {
    const auto& t = rocks[k];
    f << "      {\"name\": \"" << names[k] << "\", \"material\": \"rock\", "
      << "\"hull\": \"rocks/" << names[k] << ".obj\",\n       \"mass\": "
      << Number(t.mass) << ", \"inertia\": [" << Number(t.inertia[0]) << ", "
      << Number(t.inertia[1]) << ", " << Number(t.inertia[2]) << "]}"
      << (k + 1 < rocks.size() ? ",\n" : "\n");
  }
  f << R"(     ],
     "fill": [{"file": "particles.csv"}]}]
  }]
}
)";
  if(!f) {
    throw shift::core::Exception("dem-gravity-cloud: can't write " + path);
  }
}

/* points of a box fractal of dimension (Goodwin and Whitworth, "The
dynamical evolution of fractal star clusters", A&A 413, 929, 2004), the
clumpy start of a cloud: the cube [-1, 1]^3 split into 8 cubes, each of
which goes on to be split with probability 2^(dimension - 3), generation
after generation, until at least count cubes are left; the points at their
centers, moved at random by a quarter of their size, in random order; those
outside the unit sphere thinned out with distance r from its center, kept
with probability exp(-((r - 1) / 0.25)^2), so that the cloud has no edge. 3 fills the cube evenly; the lower
the dimension, the more the points gather into clumps within clumps (2:
filaments and sheets, 1.6: a few dense knots). Each cube's velocity is its
parent's plus a random part in proportion to its size, so that each clump
drifts as one, each component of unit rms over all the points. */
static void FractalCloud(double dimension, size_t count, std::mt19937& generator,
                         std::vector<std::array<double, 3>>& points,
                         std::vector<std::array<double, 3>>& velocities) {
  std::normal_distribution<double> normal(0.0, 1.0);
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  struct Cube {
    std::array<double, 3> x, v;
  };
  std::vector<Cube> parents{{{0.0, 0.0, 0.0},
                             {normal(generator), normal(generator),
                              normal(generator)}}};
  const double mature = std::pow(2.0, dimension - 3.0);
  double half = 1.0; // of the parents' side
  std::vector<Cube> children;
  for(int generation = 0; generation < 24; generation++) {
    children.clear();
    const double h = 0.5 * half;
    for(const Cube& parent : parents) {
      for(int octant = 0; octant < 8; octant++) {
        Cube child = parent;
        for(int k = 0; k < 3; k++) {
          child.x[k] += ((octant >> k) & 1 ? h : -h);
          child.v[k] += h * normal(generator);
        }
        if(unit(generator) < mature) {
          children.push_back(child);
        }
      }
    }
    if(children.empty()) {
      continue; // none grew up: the parents split again
    }
    half = h;
    parents.swap(children);
    size_t inside = 0;
    for(const Cube& c : parents) {
      inside += c.x[0] * c.x[0] + c.x[1] * c.x[1] + c.x[2] * c.x[2] <= 1.0;
    }
    if(inside >= count) {
      break;
    }
  }
  std::vector<Cube> kept;
  for(Cube c : parents) {
    for(int k = 0; k < 3; k++) {
      c.x[k] += 0.25 * half * normal(generator);
    }
    const double r =
      std::sqrt(c.x[0] * c.x[0] + c.x[1] * c.x[1] + c.x[2] * c.x[2]);
    const double fade = (r - 1.0) / 0.25;
    if(r <= 1.0 || unit(generator) < std::exp(-fade * fade)) {
      kept.push_back(c);
    }
  }
  std::shuffle(kept.begin(), kept.end(), generator);
  double mean_square = 0.0;
  for(const Cube& c : kept) {
    mean_square += (c.v[0] * c.v[0] + c.v[1] * c.v[1] + c.v[2] * c.v[2]) /
                   (3.0 * double(kept.size()));
  }
  const double scale = 1.0 / std::sqrt(std::max(mean_square, 1e-300));
  points.clear();
  velocities.clear();
  for(const Cube& c : kept) {
    points.push_back(c.x);
    velocities.push_back(
      {scale * c.v[0], scale * c.v[1], scale * c.v[2]});
  }
}

static void Write(Options o) {
  if(o.fill <= 0.0) {
    o.fill = o.distribution == "fractal" ? 0.003 : 0.025;
  }
  namespace fs = std::filesystem;
  fs::create_directories(fs::path(o.output) / "rocks");
  std::mt19937 generator(o.seed);
  std::normal_distribution<double> normal(0.0, 1.0);
  std::uniform_real_distribution<double> uniform(-1.0, 1.0);
  /* the prototypes, rocks of unit volume, at each size */
  std::vector<shift::core::dem::Template> rocks;
  std::vector<std::string> names;
  std::vector<std::vector<std::array<float, 3>>> prototypes;
  for(int p = 0; p < o.prototypes; p++) {
    const double ba = std::clamp(kMeanBA + kSpreadBA * normal(generator),
                                 kLeastBA, kMostBA);
    const double ca = std::clamp(kMeanCA + kSpreadCA * normal(generator),
                                 kLeastCA, ba);
    const uint32_t count = 14 + static_cast<uint32_t>(generator() % 5);
    prototypes.push_back(shift::core::dem::RockPointsOfAspect(
      o.seed * 1000u + static_cast<uint32_t>(p), static_cast<float>(ba),
      static_cast<float>(ca), count, kJitter));
  }
  for(int s = 0; s < kSizes; s++) {
    const double d = kDiameters[s];
    const float scale = static_cast<float>(std::cbrt(kPi / 6.0 * d * d * d));
    for(int p = 0; p < o.prototypes; p++) {
      std::vector<std::array<float, 3>> points = prototypes[p];
      for(auto& v : points) {
        for(int k = 0; k < 3; k++) {
          v[k] *= scale;
        }
      }
      rocks.push_back(shift::core::dem::Template::OfHull(
        points, static_cast<float>(o.density), 0));
      names.push_back(RockName(s, p));
      WriteObj((fs::path(o.output) / "rocks" / (names.back() + ".obj")).string(),
               rocks.back());
    }
  }
  /* the rocks, the largest first, each of a prototype at random */
  std::vector<uint32_t> shapes;
  double mass = 0.0;
  for(int s = kSizes - 1; s >= 0; s--) {
    // the numbers of the sizes in proportion, the smallest taking the rest
    int count = s > 0 ? (o.rocks * kCounts[s] + 50) / 100 : o.rocks;
    if(s == 0) {
      for(int t = 1; t < kSizes; t++) {
        count -= (o.rocks * kCounts[t] + 50) / 100;
      }
    }
    for(int k = 0; k < count; k++) {
      const uint32_t p = static_cast<uint32_t>(generator() % o.prototypes);
      shapes.push_back(static_cast<uint32_t>(s * o.prototypes) + p);
      mass += rocks[shapes.back()].mass;
    }
  }
  /* the cloud: within a sphere of fill solid. Spread over it evenly, or
  in the clumps of a box fractal (FractalCloud), at the place of a point of
  the fractal or as near it as there is room; their bounding spheres apart,
  turned at random */
  const double radius = std::cbrt(3.0 * mass / (4.0 * kPi * o.density * o.fill));
  const bool fractal = o.distribution == "fractal";
  std::vector<std::array<double, 3>> points, point_velocities;
  if(fractal) {
    FractalCloud(o.fractal_dimension, 4 * shapes.size(), generator, points,
                 point_velocities);
    if(points.size() < shapes.size()) {
      throw shift::core::Exception("dem-gravity-cloud: too few points of "
                                   "the fractal");
    }
  } else if(o.distribution != "sphere") {
    throw shift::core::Exception("dem-gravity-cloud: --distribution is "
                                 "fractal or sphere, not " + o.distribution);
  }
  if(!(o.scattered >= 0.0 && o.scattered <= 1.0)) {
    throw shift::core::Exception("dem-gravity-cloud: --scattered is from 0 "
                                 "to 1");
  }
  if(!(o.fractal_dimension > 0.0 && o.fractal_dimension <= 3.0)) {
    throw shift::core::Exception("dem-gravity-cloud: --fractal-dimension is "
                                 "from 0 to 3");
  }
  shift::core::dem::State state;
  std::vector<double> bounds;
  std::vector<std::array<double, 3>> random_velocity;
  /* the rocks placed so far, by the cell of a grid of cells as wide as the
  largest bounding sphere's diameter, to look only at those near a place;
  the cells kept by their indices, only those holding rocks */
  double largest = 0.0;
  for(const auto& rock : rocks) {
    largest = std::max(largest, double(rock.hull.BoundingRadius()));
  }
  const double cell = 2.0 * largest;
  std::unordered_map<uint64_t, std::vector<uint32_t>> grid;
  auto key = [](int64_t i, int64_t j, int64_t l) {
    const int64_t offset = int64_t(1) << 20; // cells from the center
    return uint64_t(i + offset) << 42 | uint64_t(j + offset) << 21 |
           uint64_t(l + offset);
  };
  auto cell_of = [&](double x) { return int64_t(std::floor(x / cell)); };
  auto apart_at = [&](const std::array<double, 3>& x, double r) {
    const int64_t c[3] = {cell_of(x[0]), cell_of(x[1]), cell_of(x[2])};
    for(int64_t i = c[0] - 1; i <= c[0] + 1; i++) {
      for(int64_t j = c[1] - 1; j <= c[1] + 1; j++) {
        for(int64_t l = c[2] - 1; l <= c[2] + 1; l++) {
          const auto found = grid.find(key(i, j, l));
          if(found == grid.end()) {
            continue;
          }
          for(uint32_t g : found->second) {
            double d2 = 0.0;
            for(int k = 0; k < 3; k++) {
              const double d = x[k] - state.position[g][k];
              d2 += d * d;
            }
            if(d2 <= (r + bounds[g]) * (r + bounds[g])) {
              return false;
            }
          }
        }
      }
    }
    return true;
  };
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  for(size_t n = 0; n < shapes.size(); n++) {
    const uint32_t s = shapes[n];
    const double r = rocks[s].hull.BoundingRadius();
    // a fractal's rock that floats alone, between and beyond the clumps
    const bool alone = fractal && unit(generator) < o.scattered;
    std::array<double, 3> x;
    for(int tries = 0;; tries++) {
      if(tries > 1000000) {
        throw shift::core::Exception(
          "dem-gravity-cloud: no room for the rocks; lower --fill");
      }
      if(fractal && !alone) {
        // the point, then places about it ever farther out: a crowded
        // clump grows
        const auto& point = points[n];
        const double spread = 0.5 * r * std::sqrt(double(tries));
        for(int k = 0; k < 3; k++) {
          x[k] = radius * point[k] + spread * normal(generator);
        }
      } else if(alone) {
        // at a distance of the density of Plummer's sphere of scale 0.6 of
        // the radius, rho ~ (1 + d^2 / a^2)^(-5/2): densest at the center,
        // thinning out smoothly, without an edge (as far as 4 radii)
        const double a = 0.6 * radius;
        const double m = std::max(unit(generator), 1e-12);
        const double d = a / std::sqrt(std::pow(m, -2.0 / 3.0) - 1.0);
        if(d > 4.0 * radius) {
          continue;
        }
        double size = 0.0;
        for(int k = 0; k < 3; k++) {
          x[k] = normal(generator);
          size += x[k] * x[k];
        }
        size = std::sqrt(size);
        for(int k = 0; k < 3; k++) {
          x[k] *= d / size;
        }
      } else {
        for(int k = 0; k < 3; k++) {
          x[k] = (radius - r) * uniform(generator);
        }
        if(x[0] * x[0] + x[1] * x[1] + x[2] * x[2] >
           (radius - r) * (radius - r)) {
          continue;
        }
      }
      if(apart_at(x, r)) {
        break;
      }
    }
    grid[key(cell_of(x[0]), cell_of(x[1]), cell_of(x[2]))].push_back(
      uint32_t(state.size()));
    state.AddParticle(s, x);
    bounds.push_back(r);
    random_velocity.push_back(fractal && !alone ? point_velocities[n]
                                      : std::array<double, 3>{
                                          normal(generator), normal(generator),
                                          normal(generator)});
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
  /* turning about z (z down: x toward y), at spin of the orbital rate, and
  a random velocity of rms dispersion of the circular speed at the edge,
  each component; the center of mass at the origin, at rest */
  const double rate = std::sqrt(kGravitationalConstant * mass /
                                (radius * radius * radius));
  const double omega = o.spin * rate;
  double mean_square = 0.0;
  for(const auto& v : random_velocity) {
    mean_square += (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]) /
                   (3.0 * double(random_velocity.size()));
  }
  const double noise = o.dispersion * rate * radius / std::sqrt(3.0) /
                       std::sqrt(std::max(mean_square, 1e-300));
  double center[3] = {0.0, 0.0, 0.0}, momentum[3] = {0.0, 0.0, 0.0};
  std::vector<std::array<double, 3>> velocity(state.size());
  for(size_t g = 0; g < state.size(); g++) {
    const double m = rocks[state.template_index[g]].mass;
    const auto& x = state.position[g];
    velocity[g] = {-omega * x[1] + noise * random_velocity[g][0],
                   omega * x[0] + noise * random_velocity[g][1],
                   noise * random_velocity[g][2]};
    for(int k = 0; k < 3; k++) {
      center[k] += m * x[k] / mass;
      momentum[k] += m * velocity[g][k] / mass;
    }
  }
  for(size_t g = 0; g < state.size(); g++) {
    for(int k = 0; k < 3; k++) {
      state.position[g][k] -= center[k];
      state.velocity[g][k] = static_cast<float>(velocity[g][k] - momentum[k]);
    }
  }
  shift::core::dem::WriteParticles(
    (fs::path(o.output) / "particles.csv").string(), state, names);
  /* the fastest collisions: a rock falling onto the whole mass gathered as
  densely as the rocks, from the edge, with room to spare */
  const double packed = std::cbrt(3.0 * mass / (4.0 * kPi * o.density));
  const double escape =
    std::sqrt(2.0 * kGravitationalConstant * mass / packed);
  const double free_fall =
    kPi / 2.0 *
    std::sqrt(radius * radius * radius / (2.0 * kGravitationalConstant * mass));
  if(o.time <= 0.0) {
    // the collapse and some of the settling after it, in whole output steps
    o.time = std::ceil(1.6 * free_fall / o.output_step) * o.output_step;
  }
  WriteModel((fs::path(o.output) / "gravity_cloud.json").string(), o, names,
             rocks, 2.0 * escape, state.size());
  std::printf("%zu rocks of %.4g kg in a cloud of radius %.4g m; orbital "
              "rate %.4g rad/s, spin %.4g rad/s, escape speed %.4g m/s, "
              "free-fall time %.4g s; model time %.6g s\n",
              state.size(), mass, radius, rate, omega, escape,
              free_fall, o.time);
}

} // namespace examples
} // namespace shift

int main(int argc, char** argv) {
  argagg::parser parser{
    {{"help", {"-h", "--help"}, "show this help message and exit", 0},
     {"output", {"-o", "--output"},
      "directory to write the model to (made if missing); required", 1},
     {"rocks", {"--rocks"},
      "number of rocks (100), of the 4 sizes in the numbers 50, 28, 15 and 7 "
      "of every 100",
      1},
     {"seed", {"--seed"}, "seed of the shapes and the placement (1)", 1},
     {"prototypes", {"--prototypes"},
      "number of shapes of rock, each at all 4 sizes (8)", 1},
     {"density", {"--density"}, "density of the rock (2000 kg/m^3)", 1},
     {"youngs_modulus", {"--youngs-modulus"},
      "Young's modulus of the rock (1e7 Pa)", 1},
     {"restitution", {"--restitution"}, "restitution of the rocks (0.5)", 1},
     {"friction", {"--friction"}, "friction of the rocks (0.5)", 1},
     {"fill", {"--fill"},
      "fraction of the cloud's volume the rocks fill (0.003 for a fractal, "
      "0.025 for a sphere); their bounding spheres take about 8 times as "
      "much",
      1},
     {"spin", {"--spin"},
      "the cloud's rate of turning, of the rate of a circular orbit at its "
      "edge (0.6)",
      1},
     {"dispersion", {"--dispersion"},
      "random speed of the rocks, of the circular speed at the edge (0.1)",
      1},
     {"distribution", {"--distribution"},
      "fractal: the rocks in clumps within clumps, a box fractal (Goodwin "
      "and Whitworth 2004) within the cloud's sphere; sphere: spread over it "
      "evenly (fractal)",
      1},
     {"fractal_dimension", {"--fractal-dimension"},
      "dimension of the fractal, 1.6 (a few dense clumps) to 3 (even) (2)",
      1},
     {"scattered", {"--scattered"},
      "with fractal: the share of the rocks floating alone, spread evenly "
      "over the sphere outside the clumps, each at a random velocity of its "
      "own (0.1)",
      1},
     {"time", {"--time"},
      "time of the model (1.6 times the free-fall time of the cloud)", 1},
     {"output_step", {"--output-step"},
      "the model's output step (30 s)", 1},
     {"device", {"--device"}, "gpu or cpu (gpu)", 1}}};
  argagg::parser_results args;
  try {
    args = parser.parse(argc, argv);
  } catch(const std::exception& e) {
    std::cerr << e.what() << std::endl;
    return EXIT_FAILURE;
  }
  if(args["help"] || !args["output"]) {
    std::cerr << "usage: dem-gravity-cloud --output DIRECTORY [options]\n\n"
                 "writes gravity_cloud.json, particles.csv and rocks/ of a "
                 "cloud of rocks that falls\ntogether under its own gravity "
                 "into a spinning rubble pile\n\n"
              << parser;
    return args["help"] ? EXIT_SUCCESS : EXIT_FAILURE;
  }
  shift::examples::Options o;
  try {
    o.output = args["output"].as<std::string>();
    o.rocks = args["rocks"].as<int>(o.rocks);
    o.seed = args["seed"].as<uint32_t>(o.seed);
    o.prototypes = args["prototypes"].as<int>(o.prototypes);
    o.density = args["density"].as<double>(o.density);
    o.youngs_modulus = args["youngs_modulus"].as<double>(o.youngs_modulus);
    o.restitution = args["restitution"].as<double>(o.restitution);
    o.friction = args["friction"].as<double>(o.friction);
    o.fill = args["fill"].as<double>(o.fill);
    o.spin = args["spin"].as<double>(o.spin);
    o.dispersion = args["dispersion"].as<double>(o.dispersion);
    o.distribution = args["distribution"].as<std::string>(o.distribution);
    o.fractal_dimension =
      args["fractal_dimension"].as<double>(o.fractal_dimension);
    o.scattered = args["scattered"].as<double>(o.scattered);
    o.time = args["time"].as<double>(o.time);
    o.output_step = args["output_step"].as<double>(o.output_step);
    o.device = args["device"].as<std::string>(o.device);
    shift::examples::Write(o);
  } catch(const std::exception& e) {
    std::cerr << e.what() << std::endl;
    return EXIT_FAILURE;
  }
  return EXIT_SUCCESS;
}
