/* the aggregates of particles (aggregates.h): two blocks of spheres turning
and moving as rigid bodies, found with their masses, shapes, spins and orbit,
loose particles left out; the energy and angular momentum of an eccentric
orbit, kept by the solver; and a sphere of particles falling together from
rest as dust does */

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <random>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "examples/load_model.h"
#include "shift/core/context.h"
#include "shift/core/dem/aggregates.h"
#include "shift/core/dem/cpu_solver.h"
#include "shift/core/dem/dem.h"

namespace shift {
namespace test {

static const double kPi = 3.14159265358979323846;

/* a block of nx x ny x nz spheres of radius r touching, about center, moving
at velocity and turning about z at omega; its spheres turn with it */
static void AddBlock(shift::core::dem::State& state, const int n[3], double r,
                     const std::array<double, 3>& center,
                     const std::array<double, 3>& velocity, double omega) {
  for(int i = 0; i < n[0]; i++) {
    for(int j = 0; j < n[1]; j++) {
      for(int k = 0; k < n[2]; k++) {
        const double x = (2 * i - n[0] + 1) * r, y = (2 * j - n[1] + 1) * r,
                     z = (2 * k - n[2] + 1) * r;
        state.AddParticle(0, {center[0] + x, center[1] + y, center[2] + z});
        state.velocity.back() = {static_cast<float>(velocity[0] - omega * y),
                                 static_cast<float>(velocity[1] + omega * x),
                                 static_cast<float>(velocity[2])};
        state.angular_velocity.back() = {0.0f, 0.0f,
                                         static_cast<float>(omega)};
      }
    }
  }
}

TEST(DemAggregates, FindsBlocks) {
  const double r = 1.0;
  const std::vector<shift::core::dem::Template> templates = {
    shift::core::dem::Template::SingleSphere(static_cast<float>(r), 1000.0f,
                                             0)};
  const double m = templates[0].mass;
  shift::core::dem::State state;
  /* loose particles first, so that indices and masses are in other orders;
  the blocks straddle cells of negative and positive coordinates */
  state.AddParticle(0, {50.0, 50.0, 50.0});
  state.AddParticle(0, {-50.0, 0.0, 3.0});
  const int small[3] = {2, 3, 4}, large[3] = {8, 5, 3};
  AddBlock(state, small, r, {30.0, 0.0, 0.0}, {0.0, 0.25, 0.0}, -0.02);
  AddBlock(state, large, r, {0.3, -0.2, 0.1}, {0.5, 0.0, 0.0}, 0.01);

  const auto found = shift::core::dem::FindAggregates(state, templates, 1.01);
  ASSERT_EQ(found.size(), 2u);
  EXPECT_EQ(found[0].particles.size(), 120u);
  EXPECT_EQ(found[1].particles.size(), 24u);
  EXPECT_EQ(found[1].particles.front(), 2u);
  EXPECT_NEAR(found[0].mass, 120 * m, 1e-9 * m);
  EXPECT_NEAR(found[0].center.at[0], 0.3, 1e-12);
  EXPECT_NEAR(found[0].velocity.at[0], 0.5, 1e-6);
  EXPECT_NEAR(found[0].angular_velocity.at[2], 0.01, 1e-7);
  EXPECT_NEAR(found[1].angular_velocity.at[2], -0.02, 1e-7);
  EXPECT_LT(found[0].internal_speed, 1e-6);
  /* along x, y and z, the mean square of the centers, r^2 (n^2 - 1) / 3, and
  of each sphere, r^2 / 5: a fifth of the semi-axis squared */
  for(int k = 0; k < 3; k++) {
    EXPECT_NEAR(found[0].semi_axes[k],
                std::sqrt(5.0 * ((large[k] * large[k] - 1) / 3.0 + 0.2)), 1e-5);
    EXPECT_NEAR(std::abs(found[0].axes[k].at[k]), 1.0, 1e-9);
  }
  /* every particle is an aggregate of its own, at the least */
  EXPECT_EQ(shift::core::dem::FindAggregates(state, templates, 1.01, 1).size(),
            4u);
}

/* linked as every pair compared says, for particles of two sizes scattered
at random */
TEST(DemAggregates, LinksEveryPairInReach) {
  const std::vector<shift::core::dem::Template> templates = {
    shift::core::dem::Template::SingleSphere(1.0f, 1000.0f, 0),
    shift::core::dem::Template::SingleSphere(0.3f, 1000.0f, 0)};
  const double radius[2] = {1.0, 0.3f};
  std::mt19937 generator(5);
  std::uniform_real_distribution<double> uniform(-9.0, 9.0);
  shift::core::dem::State state;
  for(uint32_t g = 0; g < 700; g++) {
    state.AddParticle(g % 2,
                      {uniform(generator), uniform(generator),
                       uniform(generator)});
  }
  std::vector<uint32_t> label(state.size());
  for(uint32_t g = 0; g < state.size(); g++) {
    label[g] = g;
  }
  for(bool changed = true; changed;) {
    changed = false;
    for(uint32_t a = 0; a < state.size(); a++) {
      for(uint32_t b = 0; b < a; b++) {
        double d2 = 0.0;
        for(int k = 0; k < 3; k++) {
          d2 += std::pow(state.position[a][k] - state.position[b][k], 2);
        }
        if(std::sqrt(d2) <= radius[a % 2] + radius[b % 2] &&
           label[a] != label[b]) {
          label[a] = label[b] = std::min(label[a], label[b]);
          changed = true;
        }
      }
    }
  }
  const auto found =
    shift::core::dem::FindAggregates(state, templates, 1.0, 1);
  std::vector<uint32_t> roots(label);
  std::sort(roots.begin(), roots.end());
  roots.erase(std::unique(roots.begin(), roots.end()), roots.end());
  EXPECT_EQ(found.size(), roots.size());
  EXPECT_GT(found[0].particles.size(), 10u);
  for(const auto& a : found) {
    for(uint32_t g : a.particles) {
      EXPECT_EQ(label[g], a.particles.front());
    }
  }
}

TEST(DemAggregates, BudgetOfEveryPair) {
  const std::vector<shift::core::dem::Template> templates = {
    shift::core::dem::Template::SingleSphere(0.1f, 1000.0f, 0)};
  std::mt19937 generator(6);
  std::normal_distribution<double> normal(0.0, 10.0);
  shift::core::dem::State state;
  for(int g = 0; g < 301; g++) {
    state.AddParticle(0, {normal(generator), normal(generator),
                          normal(generator)});
  }
  shift::core::dem::SelfGravity gravity;
  gravity.enabled = true;
  gravity.softening = 0.5f;
  double expected = 0.0;
  for(size_t a = 0; a < state.size(); a++) {
    for(size_t b = 0; b < a; b++) {
      double d2 = 0.25;
      for(int k = 0; k < 3; k++) {
        d2 += std::pow(state.position[a][k] - state.position[b][k], 2);
      }
      expected -= double(gravity.constant) * templates[0].mass *
                  templates[0].mass / std::sqrt(d2);
    }
  }
  const auto one =
    shift::core::dem::MeasureBudget(state, templates, gravity, 1);
  const auto many =
    shift::core::dem::MeasureBudget(state, templates, gravity, 5);
  EXPECT_NEAR(one.gravity, expected, 1e-12 * std::abs(expected));
  EXPECT_EQ(one.gravity, many.gravity);
}

/* two spheres of an orbit of eccentricity 0.5 and period 1 s, from its
farthest point: the orbit found from any of its points is the same, and the
solver keeps its energy and angular momentum over a period */
TEST(DemAggregates, EccentricOrbitKeepsEnergy) {
  const std::vector<shift::core::dem::Template> templates = {
    shift::core::dem::Template::SingleSphere(0.005f, 2500.0f, 0)};
  const double a = 0.1, e = 0.5, mu = 4.0 * kPi * kPi * a * a * a;
  shift::core::dem::Settings settings;
  settings.gravity = {0.0f, 0.0f, 0.0f};
  settings.self_gravity.enabled = true;
  settings.self_gravity.opening = 0.0f;
  settings.self_gravity.constant =
    static_cast<float>(mu / (2.0 * templates[0].mass));
  const double far = a * (1.0 + e);
  const float v =
    static_cast<float>(0.5 * std::sqrt(mu * (1.0 - e) / (a * (1.0 + e))));
  shift::core::dem::State state;
  state.AddParticle(0, {-0.5 * far, 0.0, 0.0});
  state.AddParticle(0, {0.5 * far, 0.0, 0.0});
  state.velocity[0] = {0.0f, -v, 0.0f};
  state.velocity[1] = {0.0f, v, 0.0f};
  const auto start =
    shift::core::dem::MeasureBudget(state, templates, settings.self_gravity);
  EXPECT_NEAR(start.Energy(),
              -0.25 * templates[0].mass * mu / a, // -g m m / (2 a)
              1e-5 * std::abs(start.Energy()));
  shift::core::dem::CpuSolver solver(
    settings, {shift::core::dem::Material()}, templates, state);
  const long steps = 8000;
  for(int eighth = 0; eighth < 8; eighth++) {
    solver.Steps(1.0f / steps, steps / 8);
    solver.GetState(state);
    const auto now =
      shift::core::dem::MeasureBudget(state, templates, settings.self_gravity);
    EXPECT_NEAR(now.Energy(), start.Energy(), 2e-3 * std::abs(start.Energy()));
    EXPECT_NEAR(now.angular_momentum.at[2], start.angular_momentum.at[2],
                1e-4 * start.angular_momentum.at[2]);
    const auto orbit = shift::core::dem::OrbitOf(
      shift::core::dem::MeasureAggregate(state, templates, {0}),
      shift::core::dem::MeasureAggregate(state, templates, {1}),
      settings.self_gravity.constant);
    EXPECT_TRUE(orbit.bound);
    EXPECT_NEAR(orbit.semi_major, a, 2e-3 * a);
    EXPECT_NEAR(orbit.eccentricity, e, 2e-3);
    EXPECT_NEAR(orbit.periapsis, a * (1.0 - e), 2e-3 * a);
    EXPECT_NEAR(orbit.period, 1.0, 4e-3);
  }
}

/* 500 particles spread evenly in a sphere at rest, too soft to push each
other: at 0.7 of the free-fall time sqrt(3 pi / (32 g rho)) every shell of
dust has come to cos(eta)^2 of its radius, 2/pi (eta + sin(2 eta)/2) = 0.7 */
TEST(DemAggregates, SphereFallsAsDust) {
  const std::vector<shift::core::dem::Template> templates = {
    shift::core::dem::Template::SingleSphere(0.001f, 1.0e6f, 0)};
  shift::core::dem::Material dust;
  dust.youngs_modulus = 1.0e-3f;
  std::mt19937 generator(9);
  std::uniform_real_distribution<double> uniform(-1.0, 1.0);
  shift::core::dem::State state;
  while(state.size() < 500) {
    const std::array<double, 3> x = {uniform(generator), uniform(generator),
                                     uniform(generator)};
    if(x[0] * x[0] + x[1] * x[1] + x[2] * x[2] < 1.0) {
      state.AddParticle(0, x);
    }
  }
  shift::core::dem::Settings settings;
  settings.gravity = {0.0f, 0.0f, 0.0f};
  settings.self_gravity.enabled = true;
  settings.self_gravity.opening = 0.0f;
  settings.self_gravity.softening = 0.02f;
  /* a free-fall time of 1 s */
  const double density = 500 * double(templates[0].mass) / (4.0 / 3.0 * kPi);
  settings.self_gravity.constant =
    static_cast<float>(3.0 * kPi / (32.0 * density));
  auto size = [&templates](const shift::core::dem::State& s) {
    std::vector<uint32_t> all(s.size());
    for(uint32_t g = 0; g < all.size(); g++) {
      all[g] = g;
    }
    const auto a = shift::core::dem::MeasureAggregate(s, templates, all);
    return std::cbrt(a.semi_axes[0] * a.semi_axes[1] * a.semi_axes[2]);
  };
  const double first = size(state);
  const auto start =
    shift::core::dem::MeasureBudget(state, templates, settings.self_gravity);
  shift::core::dem::CpuSolver solver(settings, {dust}, templates, state);
  const int steps = 1400;
  solver.Steps(0.7f / steps, steps);
  solver.GetState(state);
  double low = 0.0, high = 0.5 * kPi;
  for(int k = 0; k < 60; k++) {
    const double eta = 0.5 * (low + high);
    (2.0 / kPi * (eta + 0.5 * std::sin(2.0 * eta)) < 0.7 ? low : high) = eta;
  }
  EXPECT_NEAR(size(state) / first, std::pow(std::cos(low), 2), 0.03);
  const auto end =
    shift::core::dem::MeasureBudget(state, templates, settings.self_gravity);
  EXPECT_NEAR(end.Energy(), start.Energy(), 2e-3 * std::abs(start.Energy()));
}

/* a program that only reads a model leaves the recording its logger names as
it is, where loading the model to run it starts the recording over */
TEST(DemAggregates, LoadingToReadKeepsTheRecording) {
  const std::filesystem::path directory =
    std::filesystem::path(::testing::TempDir()) / "dem_aggregates_recording";
  std::filesystem::create_directories(directory);
  const std::string recording = (directory / "recording.h5").string();
  const std::string model = (directory / "model.json").string();
  std::ofstream(recording) << "a recording";
  std::ofstream(model) << R"({"model_parameters": {
    "version": "0.2",
    "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
              "time": "seconds"},
    "gravity": [0.0, 0.0, 0.0],
    "solvers": [{"type": "rnca"}],
    "integrators": [{"type": "rk4", "time_span": 1, "time_step": 0.1}],
    "loggers": [{"type": "hdf5", "logfile": ")"
                       << recording << R"("}]},
    "assemblies": [{"name": "cloud", "force_modules": [{"type": "dem",
      "name": "dust", "device": "cpu", "materials": [{"name": "rock",
      "youngs_modulus": 1e7}], "particles": [{"name": "ball",
      "radius": 0.1, "density": 2000, "material": "rock"}],
      "fill": [{"particle": "ball", "min": [0, 0, 0], "max": [1, 1, 1],
      "spacing": 0.5}]}]}]})";
  auto contents = [&recording]() {
    std::ifstream in(recording);
    return std::string(std::istreambuf_iterator<char>(in), {});
  };
  {
    shift::core::Context context;
    shift::examples::LoadWithoutLoggers(context, model);
  }
  EXPECT_EQ(contents(), "a recording");
  {
    shift::core::Context context;
    context.LoadJSON(model);
  }
  EXPECT_NE(contents(), "a recording");
  std::filesystem::remove_all(directory);
}

} // namespace test
} // namespace shift
