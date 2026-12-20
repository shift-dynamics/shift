/* gravity between the particles of the DEM (Settings::self_gravity): off unless
enabled; a particle's first step from rest is g m / d^2 toward another, a frozen
one too, which stays put; two spheres in a circular orbit come back to where
they started after a period; a spinning cloud of spheres and convex hull
rocks of more than one tile of the GPU's sums falls together keeping its
momentum and angular momentum, on the GPU as on the CPU, and the same bits
on every GPU run. The GPU tests are skipped when shift is built without
Vulkan, or when no device is found unless the GPU is required. */

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <random>
#include <vector>

#include <gtest/gtest.h>

#include "shift/core/dem/cpu_solver.h"
#include "shift/core/dem/dem.h"
#include "shift/core/dem/gpu_solver.h"
#include "shift/core/dem/gravity.h"
#include "shift/core/exception.h"
#include "shift/core/gpu/device.h"
#include "test/options.h"

static const double kPi = 3.14159265358979323846;
static const float kRadius = 0.005f;
static const float kDensity = 2500.0f;

static shift::core::dem::Material Glass() {
  shift::core::dem::Material m;
  m.youngs_modulus = 5.0e7f;
  m.poisson_ratio = 0.3f;
  m.restitution = 0.5f;
  m.friction = 0.5f;
  return m;
}

/* no gravity of the model; the particles' own, of constant, if constant > 0 */
static shift::core::dem::Settings Space(float constant) {
  shift::core::dem::Settings s;
  s.gravity = {0.0f, 0.0f, 0.0f};
  s.self_gravity.enabled = constant > 0.0f;
  if(constant > 0.0f) {
    s.self_gravity.constant = constant;
  }
  return s;
}

static std::unique_ptr<shift::core::gpu::Device> TestDevice() {
  if(!shift::core::gpu::Device::is_built()) {
    return nullptr;
  }
  try {
    return std::make_unique<shift::core::gpu::Device>();
  } catch(const shift::core::Exception& e) {
    if(shift::test::Options::is_gpu_required()) {
      ADD_FAILURE() << e.what();
    }
    return nullptr;
  }
}

#define REQUIRE_DEVICE(device)                                                \
  auto device = TestDevice();                                                \
  if(!device) {                                                               \
    GTEST_SKIP() << "no GPU device";                                          \
  }

/* two spheres at rest 0.1 m apart, the first step of dt */
static void TwoAtRest(bool frozen, shift::core::dem::State& state) {
  state = shift::core::dem::State();
  state.AddParticle(0, {0.0, 0.0, 0.0});
  state.AddParticle(0, {0.1, 0.0, 0.0});
  if(frozen) {
    state.frozen = {0, 1};
  }
}

TEST(DemGravity, OffByDefault) {
  const auto sphere =
    shift::core::dem::Template::SingleSphere(kRadius, kDensity, 0);
  shift::core::dem::State state;
  TwoAtRest(false, state);
  shift::core::dem::Settings settings = Space(0.0f);
  EXPECT_FALSE(settings.self_gravity.enabled);
  shift::core::dem::CpuSolver solver(settings, {Glass()}, {sphere}, state);
  solver.Steps(1e-4f, 100);
  solver.GetState(state);
  EXPECT_EQ(state.velocity[0][0], 0.0f);
  EXPECT_EQ(state.velocity[1][0], 0.0f);
}

/* each step adds dt g m / d^2 toward the other, on the CPU and on the GPU;
a frozen particle attracts and stays put */
static void ExpectFirstStep(shift::core::dem::Solver& solver, bool frozen,
                            float mass) {
  const float constant = 1.0e-3f, dt = 1e-3f;
  solver.Step(dt);
  shift::core::dem::State state;
  solver.GetState(state);
  const double expected = dt * constant * mass / (0.1 * 0.1);
  EXPECT_NEAR(state.velocity[0][0], expected, 1e-5 * expected);
  if(frozen) {
    EXPECT_EQ(state.velocity[1][0], 0.0f);
    EXPECT_NEAR(state.position[1][0], 0.1, 1e-7);
  } else {
    EXPECT_NEAR(state.velocity[1][0], -expected, 1e-5 * expected);
  }
  for(int k = 1; k < 3; k++) {
    EXPECT_EQ(state.velocity[0][k], 0.0f) << k;
  }
}

TEST(DemGravity, FirstStepIsNewtons) {
  const auto sphere =
    shift::core::dem::Template::SingleSphere(kRadius, kDensity, 0);
  for(bool frozen : {false, true}) {
    shift::core::dem::State state;
    TwoAtRest(frozen, state);
    shift::core::dem::CpuSolver cpu(Space(1.0e-3f), {Glass()}, {sphere},
                                    state);
    ExpectFirstStep(cpu, frozen, sphere.mass);
  }
}

TEST(DemGravity, GpuFirstStepIsNewtons) {
  REQUIRE_DEVICE(device);
  const auto sphere =
    shift::core::dem::Template::SingleSphere(kRadius, kDensity, 0);
  for(bool frozen : {false, true}) {
    shift::core::dem::State state;
    TwoAtRest(frozen, state);
    shift::core::dem::GpuSolver gpu(*device, Space(1.0e-3f), {Glass()},
                                    {sphere}, state);
    ExpectFirstStep(gpu, frozen, sphere.mass);
  }
}

/* two equal spheres 0.1 m apart in a circular orbit of period 1 s about
their center: g = omega^2 d^3 / (2 m) */
static void Orbit(shift::core::dem::Settings& settings,
                  shift::core::dem::State& state, float& dt, long& steps) {
  const auto sphere =
    shift::core::dem::Template::SingleSphere(kRadius, kDensity, 0);
  const double d = 0.1, omega = 2.0 * kPi;
  settings = Space(static_cast<float>(omega * omega * d * d * d /
                                      (2.0 * sphere.mass)));
  state = shift::core::dem::State();
  state.AddParticle(0, {-0.5 * d, 0.0, 0.0});
  state.AddParticle(0, {0.5 * d, 0.0, 0.0});
  const float v = static_cast<float>(0.5 * omega * d);
  state.velocity[0] = {0.0f, -v, 0.0f};
  state.velocity[1] = {0.0f, v, 0.0f};
  steps = 4000;
  dt = 1.0f / steps;
}

static void ExpectOrbitCloses(shift::core::dem::Solver& solver,
                              const shift::core::dem::State& start,
                              float dt, long steps) {
  double farthest = 0.0, nearest = 1.0;
  for(int quarter = 0; quarter < 4; quarter++) {
    solver.Steps(dt, steps / 4);
    shift::core::dem::State s;
    solver.GetState(s);
    double d2 = 0.0;
    for(int k = 0; k < 3; k++) {
      const double d = s.position[1][k] - s.position[0][k];
      d2 += d * d;
    }
    farthest = std::max(farthest, std::sqrt(d2));
    nearest = std::min(nearest, std::sqrt(d2));
  }
  shift::core::dem::State end;
  solver.GetState(end);
  double error = 0.0;
  for(size_t g = 0; g < 2; g++) {
    for(int k = 0; k < 3; k++) {
      error = std::max(error, std::abs(end.position[g][k] - start.position[g][k]));
    }
  }
  std::printf("after a period: %.3g m from the start; separation %.6g to "
              "%.6g m\n",
              error, nearest, farthest);
  EXPECT_LT(error, 1e-3 * 0.1);
  EXPECT_GT(nearest, 0.1 * (1.0 - 1e-3));
  EXPECT_LT(farthest, 0.1 * (1.0 + 1e-3));
}

TEST(DemGravity, CircularOrbitCloses) {
  const auto sphere =
    shift::core::dem::Template::SingleSphere(kRadius, kDensity, 0);
  shift::core::dem::Settings settings;
  shift::core::dem::State state;
  float dt;
  long steps;
  Orbit(settings, state, dt, steps);
  shift::core::dem::CpuSolver cpu(settings, {Glass()}, {sphere}, state);
  ExpectOrbitCloses(cpu, state, dt, steps);
}

TEST(DemGravity, GpuCircularOrbitCloses) {
  REQUIRE_DEVICE(device);
  const auto sphere =
    shift::core::dem::Template::SingleSphere(kRadius, kDensity, 0);
  shift::core::dem::Settings settings;
  shift::core::dem::State state;
  float dt;
  long steps;
  Orbit(settings, state, dt, steps);
  shift::core::dem::GpuSolver gpu(*device, settings, {Glass()}, {sphere},
                                  state);
  ExpectOrbitCloses(gpu, state, dt, steps);
}

/* a cloud of 300 particles, spheres and convex hull rocks, in a sphere of
radius 0.07 m turning about z, of a gravitational constant that brings it
together in about 0.05 s */
static void Cloud(std::vector<shift::core::dem::Template>& templates,
                  shift::core::dem::Settings& settings,
                  shift::core::dem::State& state) {
  templates = {
    shift::core::dem::Template::SingleSphere(kRadius, kDensity, 0),
    shift::core::dem::Template::OfHull(
      shift::core::dem::RockPoints(7, kRadius), kDensity, 0)};
  settings = Space(1.0f);
  settings.self_gravity.opening = 0.0f; // every pair: no error of a tree
  state = shift::core::dem::State();
  uint32_t seed = 12345u;
  auto random = [&seed]() {
    seed = seed * 1664525u + 1013904223u;
    return (seed >> 8) / 16777216.0f - 0.5f;
  };
  const double s = 3.2 * kRadius, reach = 0.07;
  const int n = 9;
  for(int k = 0; k < n && state.size() < 300; k++) {
    for(int j = 0; j < n && state.size() < 300; j++) {
      for(int i = 0; i < n && state.size() < 300; i++) {
        const std::array<double, 3> x = {(i - 0.5 * (n - 1)) * s,
                                         (j - 0.5 * (n - 1)) * s,
                                         (k - 0.5 * (n - 1)) * s};
        if(x[0] * x[0] + x[1] * x[1] + x[2] * x[2] > reach * reach) {
          continue;
        }
        state.AddParticle(state.size() % 3 == 0 ? 1 : 0,
                          {x[0] + 0.1 * s * random(), x[1] + 0.1 * s * random(),
                           x[2] + 0.1 * s * random()});
        const float omega = 3.0f;
        state.velocity.back() = {-omega * static_cast<float>(x[1]),
                                 omega * static_cast<float>(x[0]), 0.0f};
      }
    }
  }
}

static void Momentum(const shift::core::dem::State& state,
                     const std::vector<shift::core::dem::Template>& templates,
                     double p[3], double l[3]) {
  for(int k = 0; k < 3; k++) {
    p[k] = l[k] = 0.0;
  }
  for(size_t g = 0; g < state.size(); g++) {
    const double m = templates[state.template_index[g]].mass;
    const auto& x = state.position[g];
    const auto& v = state.velocity[g];
    for(int k = 0; k < 3; k++) {
      p[k] += m * v[k];
    }
    l[0] += m * (x[1] * v[2] - x[2] * v[1]);
    l[1] += m * (x[2] * v[0] - x[0] * v[2]);
    l[2] += m * (x[0] * v[1] - x[1] * v[0]);
  }
}

/* the cloud's radius of gyration about its center of mass */
static double Gyration(const shift::core::dem::State& state) {
  double c[3] = {0.0, 0.0, 0.0}, r2 = 0.0;
  for(size_t g = 0; g < state.size(); g++) {
    for(int k = 0; k < 3; k++) {
      c[k] += state.position[g][k] / state.size();
    }
  }
  for(size_t g = 0; g < state.size(); g++) {
    for(int k = 0; k < 3; k++) {
      const double d = state.position[g][k] - c[k];
      r2 += d * d / state.size();
    }
  }
  return std::sqrt(r2);
}

/* the cloud's fall on the GPU follows the CPU's while it falls, keeping its
momentum and angular momentum (few contacts yet), then gathers in a pack
whose collisions amplify the two's differences in rounding, as in a GPU
run of the same bits every time */
TEST(DemGravity, CloudFallsTogetherOnGpuAsOnCpu) {
  REQUIRE_DEVICE(device);
  std::vector<shift::core::dem::Template> templates;
  shift::core::dem::Settings settings;
  shift::core::dem::State state;
  Cloud(templates, settings, state);
  ASSERT_GT(state.size(), 256u); // more than two tiles of the GPU's sums
  const std::vector<shift::core::dem::Material> materials = {Glass()};
  const float dt =
    static_cast<float>(shift::core::dem::StableStep(templates, materials, 2.0));
  const long falling = static_cast<long>(0.015 / dt);
  const long steps = static_cast<long>(0.035 / dt);
  shift::core::dem::CpuSolver cpu(settings, materials, templates, state);
  shift::core::dem::GpuSolver gpu(*device, settings, materials, templates,
                                  state);
  cpu.Steps(dt, falling);
  gpu.Steps(dt, falling);
  shift::core::dem::State a, b;
  cpu.GetState(a);
  gpu.GetState(b);
  double moved = 0.0, difference = 0.0;
  for(size_t g = 0; g < state.size(); g++) {
    for(int k = 0; k < 3; k++) {
      moved = std::max(moved, std::abs(a.position[g][k] - state.position[g][k]));
      difference =
        std::max(difference, std::abs(a.position[g][k] - b.position[g][k]));
    }
  }
  double p0[3], l0[3], p1[3], l1[3];
  Momentum(state, templates, p0, l0);
  Momentum(b, templates, p1, l1);
  std::printf("%zu particles, %ld steps falling: moved %.3g m, CPU and GPU "
              "differ by %.3g m; L_z %.6g -> %.6g\n",
              state.size(), falling, moved, difference, l0[2], l1[2]);
  EXPECT_GT(moved, 3e-3);
  EXPECT_LT(difference, 1e-4 * moved);
  double mass = 0.0;
  for(size_t g = 0; g < state.size(); g++) {
    mass += templates[state.template_index[g]].mass;
  }
  for(int k = 0; k < 3; k++) {
    EXPECT_NEAR(p1[k], p0[k], 1e-5 * mass) << k;
    EXPECT_NEAR(l1[k], l0[k], 1e-3 * std::abs(l0[2])) << k;
  }
  /* together, and the same bits on another GPU run */
  gpu.Steps(dt, steps - falling);
  gpu.GetState(b);
  const double r0 = Gyration(state), r1 = Gyration(b);
  std::printf("after %ld steps: radius of gyration %.4g -> %.4g m\n", steps,
              r0, r1);
  EXPECT_LT(r1, 0.7 * r0);
  shift::core::dem::GpuSolver again(*device, settings, materials, templates,
                                    state);
  again.Steps(dt, steps);
  shift::core::dem::State c;
  again.GetState(c);
  EXPECT_EQ(std::memcmp(b.position.data(), c.position.data(),
                        b.size() * sizeof(b.position[0])),
            0);
}

/* n particles in a Plummer sphere of scale 0.2 m about the origin (its dense
core puts many particles in one cell of the tree's keys), each of mass 1 kg
(spheres of radius 1e-4 m, which do not touch), of a fixed seed */
static void Plummer(size_t n, std::vector<shift::core::dem::Template>& templates,
                    shift::core::dem::State& state) {
  shift::core::dem::Template sphere =
    shift::core::dem::Template::SingleSphere(1e-4f, kDensity, 0);
  sphere.mass = 1.0f;
  templates = {sphere};
  state = shift::core::dem::State();
  std::mt19937 generator(7);
  std::uniform_real_distribution<double> uniform(0.0, 1.0);
  std::normal_distribution<double> normal(0.0, 1.0);
  const double scale = 0.2;
  while(state.size() < n) {
    const double u = std::max(1e-12, uniform(generator));
    const double r = scale / std::sqrt(std::pow(u, -2.0 / 3.0) - 1.0);
    if(r > 5.0 * scale) {
      continue;
    }
    double d[3], size = 0.0;
    for(int k = 0; k < 3; k++) {
      d[k] = normal(generator);
      size += d[k] * d[k];
    }
    size = std::sqrt(size);
    state.AddParticle(0, {r * d[0] / size, r * d[1] / size, r * d[2] / size});
  }
}

/* the anchors and offsets of the particles of state, as the solvers lay them
out, of cell width cell */
static void Anchored(const shift::core::dem::State& state, float cell,
                     std::vector<std::array<int32_t, 4>>& anchor,
                     std::vector<std::array<float, 4>>& offset) {
  anchor.resize(state.size());
  offset.resize(state.size());
  for(size_t g = 0; g < state.size(); g++) {
    for(int k = 0; k < 3; k++) {
      const double c = std::floor(state.position[g][k] / cell);
      anchor[g][k] = static_cast<int32_t>(c);
      offset[g][k] = static_cast<float>(state.position[g][k] - c * cell);
    }
    anchor[g][3] = 0;
    offset[g][3] = 0.0f;
  }
}

/* the relative errors of a against exact: the root mean square and the
largest, over the particles, each over the size of the exact */
static void Errors(const std::vector<std::array<float, 4>>& a,
                   const std::vector<std::array<float, 4>>& exact,
                   double& rms, double& largest) {
  rms = largest = 0.0;
  for(size_t g = 0; g < a.size(); g++) {
    double e2 = 0.0, x2 = 0.0;
    for(int k = 0; k < 3; k++) {
      e2 += double(a[g][k] - exact[g][k]) * (a[g][k] - exact[g][k]);
      x2 += double(exact[g][k]) * exact[g][k];
    }
    const double e = std::sqrt(e2 / x2);
    rms += e * e / a.size();
    largest = std::max(largest, e);
  }
  rms = std::sqrt(rms);
}

/* the tree's accelerations are those of every pair within the error of its
opening angle, which falls as the angle does, about as its fourth power
with the quadrupoles; the Plummer core's particles
share keys (the cells are 0.01 m, coarser than the core) */
TEST(DemGravity, TreeMatchesEveryPair) {
  std::vector<shift::core::dem::Template> templates;
  shift::core::dem::State state;
  Plummer(6000, templates, state);
  std::vector<std::array<int32_t, 4>> anchor;
  std::vector<std::array<float, 4>> offset;
  const float cell = 0.01f;
  Anchored(state, cell, anchor, offset);
  const std::vector<std::array<float, 4>> mass = {{1.0f, 0.0f, 0.0f, 0.0f}};
  shift::core::dem::SelfGravity settings;
  settings.enabled = true;
  settings.constant = 1.0f;
  settings.opening = 0.0f;
  std::vector<std::array<float, 4>> exact, tree;
  shift::core::dem::SelfGravityAccelerations(settings, cell, anchor, offset,
                                             mass, exact);
  double last = 1.0;
  for(float opening : {1.0f, 0.7f, 0.5f, 0.3f}) {
    settings.opening = opening;
    shift::core::dem::SelfGravityAccelerations(settings, cell, anchor, offset,
                                               mass, tree);
    double rms, largest;
    Errors(tree, exact, rms, largest);
    std::printf("opening %.1f: relative error %.3g rms, %.3g largest\n",
                opening, rms, largest);
    EXPECT_LT(rms, last);
    last = rms;
    /* the largest are of particles in the core, whose pulls nearly cancel */
    if(opening == 0.5f) {
      EXPECT_LT(rms, 3e-4);
      EXPECT_LT(largest, 5e-3);
    }
    if(opening == 0.3f) {
      EXPECT_LT(rms, 5e-5);
      EXPECT_LT(largest, 1e-3);
    }
  }
}

/* one step of the particles of state, from rest and apart, on a solver: their
velocities over dt, the accelerations */
static void Accelerations(shift::core::dem::Solver& solver, size_t n,
                          std::vector<std::array<float, 4>>& a) {
  const float dt = 1e-6f;
  solver.Step(dt);
  shift::core::dem::State s;
  solver.GetState(s);
  a.resize(n);
  for(size_t g = 0; g < n; g++) {
    for(int k = 0; k < 3; k++) {
      a[g][k] = s.velocity[g][k] / dt;
    }
    a[g][3] = 0.0f;
  }
}

/* the GPU does the CPU's arithmetic, the tree and every pair, and gives the
same bits on every run */
TEST(DemGravity, GpuTreeMatchesCpu) {
  REQUIRE_DEVICE(device);
  std::vector<shift::core::dem::Template> templates;
  shift::core::dem::State state;
  Plummer(6000, templates, state);
  for(float opening : {0.0f, 0.5f}) {
    shift::core::dem::Settings settings = Space(1.0f);
    settings.self_gravity.opening = opening;
    shift::core::dem::CpuSolver cpu(settings, {Glass()}, templates, state);
    shift::core::dem::GpuSolver gpu(*device, settings, {Glass()}, templates,
                                    state);
    shift::core::dem::GpuSolver again(*device, settings, {Glass()}, templates,
                                      state);
    std::vector<std::array<float, 4>> a, b, c;
    Accelerations(cpu, state.size(), a);
    Accelerations(gpu, state.size(), b);
    Accelerations(again, state.size(), c);
    double rms, largest;
    Errors(b, a, rms, largest);
    std::printf("opening %.1f: GPU from CPU %.3g rms, %.3g largest\n",
                opening, rms, largest);
    EXPECT_LT(rms, 1e-5);
    EXPECT_LT(largest, 1e-3);
    EXPECT_EQ(std::memcmp(b.data(), c.data(), b.size() * sizeof(b[0])), 0);
  }
}

/* with an interval, the accelerations of the first step act until the
next evaluation */
TEST(DemGravity, IntervalKeepsAccelerations) {
  const auto sphere =
    shift::core::dem::Template::SingleSphere(kRadius, kDensity, 0);
  shift::core::dem::State state;
  TwoAtRest(false, state);
  shift::core::dem::Settings settings = Space(1.0e-3f);
  settings.self_gravity.interval = 4;
  shift::core::dem::CpuSolver cpu(settings, {Glass()}, {sphere}, state);
  const float dt = 1e-3f;
  cpu.Steps(dt, 4);
  cpu.GetState(state);
  const double expected = 4.0 * dt * 1.0e-3 * sphere.mass / (0.1 * 0.1);
  EXPECT_NEAR(state.velocity[0][0], expected, 1e-6 * expected);
}

/* the time of an evaluation of the gravity on the GPU, of 10^5 and 10^6
particles in a Plummer sphere, by the tree and, of 10^5, every pair: the time
of the steps with gravity less that of the steps without (benchmark
dem_gravity) */
TEST(DemSpeed, GravityTree) {
  REQUIRE_DEVICE(device);
  for(size_t n : {size_t(100000), size_t(1000000)}) {
    std::vector<shift::core::dem::Template> templates;
    shift::core::dem::State state;
    Plummer(n, templates, state);
    auto seconds_of = [&](const shift::core::dem::Settings& settings) {
      shift::core::dem::GpuSolver gpu(*device, settings, {Glass()}, templates,
                                      state);
      gpu.Steps(1e-6f, 4); // warm up
      const long steps = 32;
      const auto start = std::chrono::steady_clock::now();
      gpu.Steps(1e-6f, steps);
      return std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                           start)
               .count() /
             steps;
    };
    const double without = seconds_of(Space(0.0f));
    /* every pair, at 10^5 only: 10^6 takes seconds an evaluation */
    std::vector<float> openings = {0.5f, 0.7f, 1.0f};
    if(n <= 100000) {
      openings.push_back(0.0f);
    }
    for(float opening : openings) {
      shift::core::dem::Settings settings = Space(1.0f);
      settings.self_gravity.opening = opening;
      const double with = seconds_of(settings);
      std::printf("%zu particles, opening %.1f: %.2f ms an evaluation (steps "
                  "%.2f ms without gravity)\n",
                  n, opening, 1e3 * (with - without), 1e3 * without);
    }
  }
}
