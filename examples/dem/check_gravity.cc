/* dem-gravity-check: the gravity and contact of the DEM against results known
from theory (see readme.rst):

- orbit: two spheres on an eccentric orbit, against Kepler's
- collapse: a uniform sphere of particles falling together from rest, against
  the solution for dust
- plummer: a star cluster in equilibrium, which keeps its energy and its size
- spin: a pile of spheres set turning at fractions of the rate at which its
  equator is weightless, against the limit of a Mohr-Coulomb material without
  cohesion

Each case prints what it finds beside what the theory gives. */

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <random>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "argagg/argagg.hpp"
#include "shift/core/dem/aggregates.h"
#include "shift/core/dem/cpu_solver.h"
#include "shift/core/dem/dem.h"
#include "shift/core/dem/gpu_solver.h"
#include "shift/core/exception.h"
#include "shift/core/gpu/device.h"

namespace shift {
namespace examples {

static const double kPi = 3.14159265358979323846;
static const double kG = 6.674e-11;

/* spheres that pass through each other: so soft that the steps of collapse
and plummer, far longer than a real contact's, resolve any that meet, and
their push is far less than the gravity softened between them */
static shift::core::dem::Material Dust() {
  shift::core::dem::Material m;
  m.youngs_modulus = 1.0e-6f;
  return m;
}

struct Options {
  bool gpu = false;
  double opening = 0.0;
  int particles = 1000;
  double turns = 1.5;
  std::vector<double> frictions = {0.0, 0.5};
  std::vector<double> rates = {0.3, 0.5, 0.7, 0.8, 0.9, 1.0};
};

static std::unique_ptr<shift::core::gpu::Device> device;

static std::unique_ptr<shift::core::dem::Solver> MakeSolver(
  const Options& o, const shift::core::dem::Settings& settings,
  const shift::core::dem::Material& material,
  const std::vector<shift::core::dem::Template>& templates,
  const shift::core::dem::State& state) {
  if(o.gpu) {
    if(!device) {
      device = std::make_unique<shift::core::gpu::Device>();
    }
    return std::make_unique<shift::core::dem::GpuSolver>(
      *device, settings, std::vector<shift::core::dem::Material>{material},
      templates, state);
  }
  return std::make_unique<shift::core::dem::CpuSolver>(
    settings, std::vector<shift::core::dem::Material>{material}, templates,
    state);
}

static shift::core::dem::Settings Space(const Options& o) {
  shift::core::dem::Settings s;
  s.gravity = {0.0f, 0.0f, 0.0f};
  s.self_gravity.enabled = true;
  s.self_gravity.opening = static_cast<float>(o.opening);
  s.max_neighbors = 64;
  return s;
}

/* a point drawn evenly from the unit sphere */
static std::array<double, 3> InSphere(std::mt19937& generator) {
  std::uniform_real_distribution<double> uniform(-1.0, 1.0);
  for(;;) {
    const std::array<double, 3> x = {uniform(generator), uniform(generator),
                                     uniform(generator)};
    if(x[0] * x[0] + x[1] * x[1] + x[2] * x[2] <= 1.0) {
      return x;
    }
  }
}

/* the center of mass to the origin and the momentum to zero */
static void Center(shift::core::dem::State& state,
                   const std::vector<shift::core::dem::Template>& templates) {
  const auto b = shift::core::dem::MeasureBudget(
    state, templates, shift::core::dem::SelfGravity());
  for(size_t g = 0; g < state.size(); g++) {
    for(int k = 0; k < 3; k++) {
      state.position[g][k] -= b.center.at[k];
      state.velocity[g][k] -= static_cast<float>(b.momentum.at[k] / b.mass);
    }
  }
}

/* the radius about the center of mass that holds a share of the particles */
static double RadiusOf(shift::core::dem::State state,
                       const std::vector<shift::core::dem::Template>& t,
                       double share) {
  Center(state, t);
  std::vector<double> r;
  for(const auto& x : state.position) {
    r.push_back(std::sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]));
  }
  std::sort(r.begin(), r.end());
  return r[std::min(r.size() - 1, size_t(share * double(r.size())))];
}

static void Orbit(const Options& o) {
  /* two spheres of radius 10 m at apoapsis, 400 m apart, of eccentricity
  0.5 */
  const auto sphere =
    shift::core::dem::Template::SingleSphere(10.0f, 2000.0f, 0);
  const double apart = 400.0, e = 0.5, mu = 2.0 * kG * sphere.mass;
  const double a = apart / (1.0 + e);
  const double speed = std::sqrt(mu * (1.0 - e) / (a * (1.0 + e)));
  const double period = 2.0 * kPi * std::sqrt(a * a * a / mu);
  shift::core::dem::State state;
  state.AddParticle(0, {-0.5 * apart, 0.0, 0.0});
  state.AddParticle(0, {0.5 * apart, 0.0, 0.0});
  state.velocity[0] = {0.0f, float(-0.5 * speed), 0.0f};
  state.velocity[1] = {0.0f, float(0.5 * speed), 0.0f};
  auto settings = Space(o);
  const std::vector<shift::core::dem::Template> templates = {sphere};
  auto solver = MakeSolver(o, settings, shift::core::dem::Material(),
                           templates, state);
  const double e0 =
    shift::core::dem::MeasureBudget(state, templates, settings.self_gravity)
      .Energy();
  const int per_period = 10000, periods = 10;
  double drift = 0.0, nearest = apart;
  for(int k = 0; k < 100 * periods; k++) {
    solver->Steps(float(period / per_period), per_period / 100);
    solver->GetState(state);
    const auto b =
      shift::core::dem::MeasureBudget(state, templates, settings.self_gravity);
    drift = std::max(drift, std::abs(b.Energy() / e0 - 1.0));
    nearest = std::min(nearest, std::abs(std::hypot(
                                  state.position[1][0] - state.position[0][0],
                                  state.position[1][1] -
                                    state.position[0][1])));
  }
  const double off = std::hypot(
    state.position[1][0] - state.position[0][0] - apart,
    state.position[1][1] - state.position[0][1]);
  std::printf("orbit: eccentricity 0.5, %d periods of %d steps\n"
              "  periapsis %.4f m (theory %.4f), energy within %.1e of its "
              "start,\n  after the last period %.2e of the apoapsis from the "
              "start\n\n",
              periods, per_period, nearest, a * (1.0 - e), drift, off / apart);
}

static void Collapse(const Options& o) {
  /* spheres spread evenly over a sphere of radius 1000 m, at rest, too
  small to meet on the way; the half-mass radius, all shells of dust falling
  alike */
  const auto sphere =
    shift::core::dem::Template::SingleSphere(1.0f, 1.0e6f, 0);
  const std::vector<shift::core::dem::Template> templates = {sphere};
  const double radius = 1000.0;
  std::mt19937 generator(1);
  shift::core::dem::State state;
  for(int k = 0; k < o.particles; k++) {
    auto x = InSphere(generator);
    state.AddParticle(0, {radius * x[0], radius * x[1], radius * x[2]});
  }
  const double density =
    o.particles * double(sphere.mass) / (4.0 / 3.0 * kPi * std::pow(radius, 3));
  const double fall = std::sqrt(3.0 * kPi / (32.0 * kG * density));
  auto settings = Space(o);
  /* softened by a tenth of the spacing, against close pairs */
  settings.self_gravity.softening =
    static_cast<float>(0.1 * radius / std::cbrt(double(o.particles)));
  auto solver = MakeSolver(o, settings, Dust(),
                           templates, state);
  const double r0 = RadiusOf(state, templates, 0.5);
  const double e0 = shift::core::dem::MeasureBudget(state, templates,
                                                    settings.self_gravity)
                      .Energy();
  std::printf("collapse: %d particles at rest in a sphere, free-fall time "
              "%.5g s\n  %6s %12s %10s %12s\n",
              o.particles, fall, "t/fall", "radius/first", "theory", "energy");
  const int steps = 4000;
  int at = 0;
  for(double t : {0.25, 0.5, 0.7, 0.8, 0.9}) {
    const int to = int(std::lround(t * steps));
    solver->Steps(float(fall / steps), to - at);
    at = to;
    solver->GetState(state);
    /* t/fall = 2/pi (eta + sin(2 eta)/2), r/r0 = cos(eta)^2, by bisection */
    double low = 0.0, high = 0.5 * kPi;
    for(int k = 0; k < 60; k++) {
      const double eta = 0.5 * (low + high);
      (2.0 / kPi * (eta + 0.5 * std::sin(2.0 * eta)) < t ? low : high) = eta;
    }
    const double theory = std::pow(std::cos(low), 2);
    const double energy = shift::core::dem::MeasureBudget(
                            state, templates, settings.self_gravity)
                            .Energy();
    std::printf("  %6.2f %12.4f %10.4f %12.1e\n", t,
                RadiusOf(state, templates, 0.5) / r0, theory,
                energy / e0 - 1.0);
  }
  std::printf("\n");
}

static void Plummer(const Options& o) {
  /* Plummer's model of scale 100 m in equilibrium (Aarseth, Henon and
  Wielen 1974), softened by a tenth of it, for five crossing times */
  const auto sphere =
    shift::core::dem::Template::SingleSphere(0.1f, 1.0e8f, 0);
  const std::vector<shift::core::dem::Template> templates = {sphere};
  const double scale = 100.0, mass = o.particles * double(sphere.mass);
  std::mt19937 generator(2);
  std::uniform_real_distribution<double> uniform(0.0, 1.0);
  auto direction = [&generator](double size) {
    for(;;) {
      const auto x = InSphere(generator);
      const double d = std::sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]);
      if(d > 0.1) {
        return std::array<double, 3>{size * x[0] / d, size * x[1] / d,
                                     size * x[2] / d};
      }
    }
  };
  shift::core::dem::State state;
  while(state.size() < size_t(o.particles)) {
    const double u = std::max(1e-9, uniform(generator));
    const double r = scale / std::sqrt(std::pow(u, -2.0 / 3.0) - 1.0);
    if(r > 10.0 * scale) {
      continue;
    }
    double q, g;
    do {
      q = uniform(generator);
      g = 0.1 * uniform(generator);
    } while(g > q * q * std::pow(1.0 - q * q, 3.5));
    const double escape = std::sqrt(2.0 * kG * mass) /
                          std::pow(r * r + scale * scale, 0.25);
    state.AddParticle(0, direction(r));
    const auto v = direction(q * escape);
    state.velocity.back() = {float(v[0]), float(v[1]), float(v[2])};
  }
  Center(state, templates);
  auto settings = Space(o);
  settings.self_gravity.softening = static_cast<float>(0.1 * scale);
  auto solver = MakeSolver(o, settings, Dust(),
                           templates, state);
  const auto first =
    shift::core::dem::MeasureBudget(state, templates, settings.self_gravity);
  const double half = RadiusOf(state, templates, 0.5);
  const double dynamic = std::sqrt(std::pow(scale, 3) / (kG * mass));
  const int steps = 500;
  std::printf("plummer: %d particles in equilibrium; twice the kinetic over "
              "the gravitational\n  energy %.3f (theory 1 without softening)\n"
              "  %12s %17s %12s\n",
              o.particles, -2.0 * first.translation / first.gravity, "time",
              "half-mass radius", "energy");
  for(int k = 1; k <= 5; k++) {
    solver->Steps(float(2.0 * std::sqrt(2.0) * dynamic / steps), steps);
    solver->GetState(state);
    const auto b =
      shift::core::dem::MeasureBudget(state, templates, settings.self_gravity);
    std::printf("  %3d crossing %17.4f %12.1e\n", k,
                RadiusOf(state, templates, 0.5) / half,
                b.Energy() / first.Energy() - 1.0);
  }
  std::printf("\n");
}

/* the rate of turning of the liquid spheroid of semi-axes ratio c/a in
equilibrium (Maclaurin), of the rate sqrt(4/3 pi g rho) at which the equator
of a sphere of its density is weightless */
static double Maclaurin(double ratio) {
  const double e2 = 1.0 - ratio * ratio;
  if(e2 < 1e-4) {
    return std::sqrt(0.4 * e2); // the limit of a small flattening
  }
  const double e = std::sqrt(e2);
  return std::sqrt(0.75 * (2.0 * ratio / (e2 * e) * (3.0 - 2.0 * e2) *
                             std::asin(e) -
                           6.0 * (1.0 - e2) / e2));
}

/* a pile turned at one rate */
struct Turned {
  bool found = false;
  shift::core::dem::Aggregate largest;
};

static void Spin(const Options& o) {
  /* spheres of 8, 10 and 12 m (so that they do not pack as a crystal) */
  const double density = 2000.0;
  std::vector<shift::core::dem::Template> templates;
  for(float r : {8.0f, 10.0f, 12.0f}) {
    templates.push_back(
      shift::core::dem::Template::SingleSphere(r, float(density), 0));
  }
  std::printf("spin: a pile of %d spheres of density %.0f kg/m^3, %.3g turns\n"
              "  a Mohr-Coulomb sphere without cohesion holds up to the rate "
              "sqrt(2 sin(phi) / (1 +\n  sin(phi))) of the rate at which its "
              "equator is weightless: 0.71 at a friction\n  angle phi of 20 "
              "degrees, 0.82 at 30, 0.88 at 40\n"
              "  liquid: the rate of the spheroid of the shape it has then "
              "(Maclaurin)\n"
              "  %8s %6s %11s %8s %8s %10s %9s %8s\n",
              o.particles, density, o.turns, "friction", "rate", "c/a before",
              "after", "b/a", "shed mass", "rate then", "liquid");
  for(double friction : o.frictions) {
    shift::core::dem::Material material;
    material.youngs_modulus = 1.0e5f; // stiff against the pile's ~10 Pa
    material.restitution = 0.3f;
    material.friction = static_cast<float>(friction);
    /* gathered from a loose ball */
    std::mt19937 generator(3);
    shift::core::dem::State loose;
    const double radius = 12.0 * std::cbrt(o.particles / 0.12);
    while(loose.size() < size_t(o.particles)) {
      const auto u = InSphere(generator);
      const std::array<double, 3> x = {radius * u[0], radius * u[1],
                                       radius * u[2]};
      bool apart = true;
      for(const auto& y : loose.position) {
        apart = apart && std::hypot(x[0] - y[0], x[1] - y[1], x[2] - y[2]) >
                           24.5;
      }
      if(apart) {
        loose.AddParticle(uint32_t(loose.size() % 3), x);
      }
    }
    auto settings = Space(o);
    settings.self_gravity.interval = 10; // of steps of about a second
    const float dt = static_cast<float>(
      shift::core::dem::StableStep(templates, {material}, 0.3, 0.15));
    auto solver = MakeSolver(o, settings, material, templates, loose);
    const double fall = std::sqrt(3.0 * kPi / (32.0 * kG * density * 0.1));
    solver->Steps(dt, long(5.0 * fall / dt));
    shift::core::dem::State pile;
    solver->GetState(pile);
    const auto piles =
      shift::core::dem::FindAggregates(pile, templates, 1.02, 10);
    if(piles.empty() || piles[0].particles.size() < 0.95 * o.particles) {
      throw shift::core::Exception("spin: the spheres did not gather");
    }
    /* at rest; the rate at which the equator of the sphere of its moments
    is weightless */
    const auto& s = piles[0].semi_axes;
    const double size = std::cbrt(s[0] * s[1] * s[2]);
    const double limit = std::sqrt(kG * piles[0].mass / std::pow(size, 3));
    shift::core::dem::State rest;
    for(uint32_t g : piles[0].particles) {
      rest.AddParticle(pile.template_index[g], pile.position[g]);
    }
    Center(rest, templates);
    const double before = s[2] / s[0];
    /* the rates side by side on the CPU, one after another on the GPU */
    std::vector<Turned> turned(o.rates.size());
    auto turn = [&](size_t k) {
      shift::core::dem::State state = rest;
      const double omega = o.rates[k] * limit;
      for(size_t g = 0; g < state.size(); g++) {
        state.velocity[g] = {float(-omega * state.position[g][1]),
                             float(omega * state.position[g][0]), 0.0f};
        state.angular_velocity[g] = {0.0f, 0.0f, float(omega)};
      }
      auto turning = MakeSolver(o, settings, material, templates, state);
      turning->Steps(dt, long(o.turns * 2.0 * kPi / omega / dt));
      turning->GetState(state);
      const auto after =
        shift::core::dem::FindAggregates(state, templates, 1.02, 10);
      if(!after.empty()) {
        turned[k].found = true;
        turned[k].largest = after[0];
      }
    };
    if(o.gpu) {
      for(size_t k = 0; k < turned.size(); k++) {
        turn(k);
      }
    } else {
      std::vector<std::thread> workers;
      for(size_t k = 0; k < turned.size(); k++) {
        workers.emplace_back(turn, k);
      }
      for(auto& w : workers) {
        w.join();
      }
    }
    for(size_t k = 0; k < turned.size(); k++) {
      if(!turned[k].found) {
        std::printf("  %8.2f %6.2f %11.3f %8s\n", friction, o.rates[k], before,
                    "gone");
        continue;
      }
      const auto& a = turned[k].largest;
      const double then = std::sqrt(kG * a.mass /
                                    (a.semi_axes[0] * a.semi_axes[1] *
                                     a.semi_axes[2]));
      const double ratio = a.semi_axes[2] / a.semi_axes[0];
      std::printf("  %8.2f %6.2f %11.3f %8.3f %8.3f %9.1f%% %9.2f %8.2f\n",
                  friction, o.rates[k], before, ratio,
                  a.semi_axes[1] / a.semi_axes[0],
                  100.0 * (1.0 - a.mass / piles[0].mass),
                  ksl_vec3_l2norm(&a.angular_velocity) / then,
                  Maclaurin(ratio));
    }
    std::fflush(stdout);
  }
  std::printf("\n");
}

static std::vector<double> Numbers(const std::string& text) {
  std::vector<double> out;
  std::stringstream in(text);
  for(std::string item; std::getline(in, item, ',');) {
    out.push_back(std::stod(item));
  }
  return out;
}

} // namespace examples
} // namespace shift

int main(int argc, char** argv) {
  argagg::parser parser{
    {{"help", {"-h", "--help"}, "show this help message and exit", 0},
     {"device", {"--device"}, "cpu or gpu (cpu)", 1},
     {"opening", {"--opening-angle"},
      "opening angle of the tree; 0 sums every pair (0)", 1},
     {"particles", {"--particles"},
      "particles of collapse, plummer and spin (1000)", 1},
     {"turns", {"--turns"}, "spin: turns of the pile (1.5)", 1},
     {"frictions", {"--frictions"},
      "spin: coefficients of friction, comma separated (0,0.5)", 1},
     {"rates", {"--rates"},
      "spin: rates of turning, of the rate at which the equator is "
      "weightless, comma separated (0.3,0.5,0.7,0.8,0.9,1)",
      1}}};
  argagg::parser_results args;
  try {
    args = parser.parse(argc, argv);
  } catch(const std::exception& e) {
    std::cerr << e.what() << std::endl;
    return EXIT_FAILURE;
  }
  if(args["help"]) {
    std::cerr << "usage: dem-gravity-check [orbit] [collapse] [plummer] "
                 "[spin] [options]\n\n"
                 "compares the gravity and contact of the DEM with theory; all "
                 "cases by default\n\n"
              << parser;
    return EXIT_SUCCESS;
  }
  try {
    shift::examples::Options o;
    const std::string on = args["device"].as<std::string>("cpu");
    if(on != "cpu" && on != "gpu") {
      throw shift::core::Exception("--device must be cpu or gpu");
    }
    o.gpu = on == "gpu";
    o.opening = args["opening"].as<double>(o.opening);
    o.particles = args["particles"].as<int>(o.particles);
    o.turns = args["turns"].as<double>(o.turns);
    if(args["frictions"]) {
      o.frictions =
        shift::examples::Numbers(args["frictions"].as<std::string>());
    }
    if(args["rates"]) {
      o.rates = shift::examples::Numbers(args["rates"].as<std::string>());
    }
    if(o.particles < 100) {
      throw shift::core::Exception("--particles must be at least 100");
    }
    const std::vector<
      std::pair<std::string, void (*)(const shift::examples::Options&)>>
      cases =
      {{"orbit", shift::examples::Orbit},
       {"collapse", shift::examples::Collapse},
       {"plummer", shift::examples::Plummer},
       {"spin", shift::examples::Spin}};
    std::set<std::string> asked;
    for(const char* name : args.pos) {
      asked.insert(name);
    }
    for(const auto& name : asked) {
      if(std::none_of(cases.begin(), cases.end(),
                      [&name](const auto& c) { return c.first == name; })) {
        throw shift::core::Exception("no case " + name);
      }
    }
    for(const auto& c : cases) {
      if(asked.empty() || asked.count(c.first)) {
        c.second(o);
      }
    }
  } catch(const std::exception& e) {
    std::cerr << e.what() << std::endl;
    return EXIT_FAILURE;
  }
  return EXIT_SUCCESS;
}
