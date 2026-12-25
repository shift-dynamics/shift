/* SPH water (shift/core/sph, Material::fluid): water at rest in a tank
carries its weight onto the tank's floor; the GPU does the CPU's arithmetic
in a tank that accelerates; the water in a tank sloshes at the frequency of
its first mode; a lone drop bounces off a wall no faster than it came, and
merges into a pool it is fired at. The
GPU tests are skipped when shift is built without
Vulkan, or when no device is found unless the GPU is required
(test::Options). */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <vector>

#include <gtest/gtest.h>

#include "shift/core/exception.h"
#include "shift/core/gpu/device.h"
#include "shift/core/sph/cpu_solver.h"
#include "shift/core/sph/gpu_solver.h"
#include "shift/core/sph/sph.h"
#include "test/options.h"

namespace shift {
namespace test {

class SphFluidTest : public ::testing::Test {
protected:
  /* water at 20 C */
  static shift::core::sph::Material Water() {
    shift::core::sph::Material water;
    water.fluid = true;
    water.density = 1000.0f;
    water.viscosity = 0.001f;
    return water;
  }

  static shift::core::sph::Settings Settings(float spacing, float sound_speed) {
    shift::core::sph::Settings settings;
    settings.spacing = spacing;
    settings.sound_speed = sound_speed;
    settings.artificial_viscosity = 0.0f;
    return settings;
  }

  /* an open tank of body 0's markers, layers deep around the inside
  |x| <= half_x, |y| <= half_y, -height <= z <= 0 (z down, the tank's origin
  the centre of its floor), on the lattice of spacing */
  static void AddTank(shift::core::sph::State& state, float half_x,
                      float half_y, float height, float spacing, int layers,
                      const shift::core::sph::Material& material) {
    const float s = spacing;
    const int nx = static_cast<int>(std::lround(half_x / s)) + layers;
    const int ny = static_cast<int>(std::lround(half_y / s)) + layers;
    const int nz = static_cast<int>(std::lround(height / s));
    for(int k = -nz; k < layers; k++) {
      for(int j = -ny; j < ny; j++) {
        for(int i = -nx; i < nx; i++) {
          const float x = (i + 0.5f) * s, y = (j + 0.5f) * s,
                      z = (k + 0.5f) * s;
          if(std::abs(x) < half_x && std::abs(y) < half_y && z < 0.0f) {
            continue; // inside
          }
          state.AddBodyMarker({x, y, z}, 0, material, s);
        }
      }
    }
  }

  /* the mass and the mean x of the particles of the liquid */
  static void Centre(const shift::core::sph::State& state, double& mass,
                     double& x) {
    mass = 0.0;
    double moment = 0.0;
    for(size_t k = 0; k < state.size(); k++) {
      if(state.kind[k] & shift::core::sph::State::kMarker) {
        continue;
      }
      mass += state.position[k][3];
      moment += state.position[k][3] * state.position[k][0];
    }
    x = moment / mass;
  }

  /* the GPU device for the tests, or null with the test skipped */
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
};

#define REQUIRE_DEVICE(device)                                                \
  auto device = TestDevice();                                                 \
  if(!device) {                                                               \
    GTEST_SKIP() << "no GPU device";                                          \
  }

/* 8 cm of water in a tank 8 cm square, started at its hydrostatic pressure:
the force of the water on the tank is its weight, and the water stays at
rest but for the particles settling from their lattice near the free surface,
at a root mean square speed of about 3 % of the speed of a shallow-water
wave, sqrt(g d) = 0.89 m/s, which nothing damps without artificial
viscosity (particle shifting, Lind et al. 2012, would settle them) */
TEST_F(SphFluidTest, WaterAtRestCarriesItsWeight) {
  REQUIRE_DEVICE(device);
  const float s = 0.005f;
  const shift::core::sph::Material water = Water();
  const shift::core::sph::Settings settings = Settings(s, 10.0f);
  shift::core::sph::State state;
  state.AddLiquidBox({-0.04, -0.04, -0.08}, {0.04, 0.04, 0.0}, 0, water,
                     settings);
  AddTank(state, 0.04f, 0.04f, 0.1f, s, 3, water);
  shift::core::sph::GpuSolver solver(*device, settings, {water}, state);
  const shift::core::sph::BodyPose rest;
  solver.SetBodyPaths({rest}, {rest}, 0.0, 1.0);
  solver.Advance(0.3);
  solver.ClearImpulses();
  const double window = 0.2;
  solver.Advance(window);
  std::vector<std::array<double, 6>> impulse;
  solver.GetImpulses(impulse);
  shift::core::sph::State end;
  solver.GetState(end);
  double mass, x;
  Centre(end, mass, x);
  double squares = 0.0;
  size_t particles = 0;
  for(size_t k = 0; k < end.size(); k++) {
    if(!(end.kind[k] & shift::core::sph::State::kMarker)) {
      const auto& v = end.velocity[k];
      squares += v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
      particles++;
    }
  }
  const double rms = std::sqrt(squares / particles);
  const double weight = mass * settings.gravity[2];
  const double force = impulse[0][2] / window;
  std::printf("water %.4f kg, force on the tank %.4f N of its weight %.4f N; "
              "sideways %.2g N; root mean square speed %.4f m/s; centre x %.2g m\n",
              mass, force, weight, impulse[0][0] / window, rms, x);
  EXPECT_NEAR(force, weight, 0.02 * weight);
  EXPECT_LT(std::abs(impulse[0][0] / window), 0.01 * weight);
  EXPECT_LT(std::abs(impulse[0][1] / window), 0.01 * weight);
  EXPECT_LT(rms, 0.04);
  EXPECT_LT(std::abs(x), 1e-4);
}

/* the GPU solver does the CPU's arithmetic on water in a tank that
accelerates sideways, its particles and its impulse on the tank */
TEST_F(SphFluidTest, GpuMatchesCpu) {
  REQUIRE_DEVICE(device);
  const float s = 0.01f;
  const shift::core::sph::Material water = Water();
  const shift::core::sph::Settings settings = Settings(s, 10.0f);
  shift::core::sph::State state;
  state.AddLiquidBox({-0.04, -0.03, -0.06}, {0.04, 0.03, 0.0}, 0, water,
                     settings);
  AddTank(state, 0.04f, 0.03f, 0.08f, s, 3, water);
  const float dt = shift::core::sph::StableStep(settings, {water});
  const long n = 40;
  const double duration = n * double(dt), a = 5.0;
  shift::core::sph::BodyPose start, end;
  end.t = {0.5 * a * duration * duration, 0.0, 0.0};
  end.v = {a * duration, 0.0, 0.0};
  shift::core::sph::CpuSolver cpu(settings, {water}, state);
  shift::core::sph::GpuSolver gpu(*device, settings, {water}, state);
  shift::core::sph::Solver* solvers[2] = {&cpu, &gpu};
  std::vector<std::array<double, 6>> impulse[2];
  shift::core::sph::State out[2];
  for(int k = 0; k < 2; k++) {
    solvers[k]->SetBodyPaths({start}, {end}, 0.0, duration);
    solvers[k]->Steps(dt, n);
    solvers[k]->GetImpulses(impulse[k]);
    solvers[k]->GetState(out[k]);
  }
  std::vector<std::array<float, 4>> p[2];
  for(int k = 0; k < 2; k++) {
    p[k].resize(state.size());
    for(size_t m = 0; m < out[k].size(); m++) {
      p[k][out[k].id[m]] = out[k].position[m];
    }
  }
  float moved = 0.0f, difference = 0.0f;
  for(size_t m = 0; m < state.size(); m++) {
    if(state.kind[m] & shift::core::sph::State::kMarker) {
      continue;
    }
    for(int c = 0; c < 3; c++) {
      moved = std::max(moved, std::abs(p[0][m][c] - state.position[m][c]));
      difference = std::max(difference, std::abs(p[0][m][c] - p[1][m][c]));
    }
  }
  std::printf("moved %.3g m, CPU and GPU differ by %.3g m; impulse x %.4g "
              "N s, GPU %.4g N s\n",
              moved, difference, impulse[0][0][0], impulse[1][0][0]);
  EXPECT_GT(moved, 1e-5f);
  EXPECT_LT(difference, 1e-3f * moved);
  for(int c = 0; c < 6; c++) {
    EXPECT_NEAR(impulse[1][0][c], impulse[0][0][c],
                1e-3 * std::abs(impulse[0][0][2]) + 1e-9)
      << c;
  }
}

/* water 10 cm deep in a tank 20 cm long, nudged 5 mm along its length,
sloshes at the frequency of the first mode of linear water waves in a
rectangular tank, omega^2 = g k tanh(k d), k = pi / L (Ibrahim 2005,
Liquid Sloshing Dynamics): 1.892 Hz. The tank is 2.5 cm wide, so that the test is short; the
waves run along x. Without artificial viscosity: Monaghan's, a kinematic
viscosity of about alpha h c / 10, raises the frequency (by 1.4 % at
alpha = 0.01) and damps the sloshing */
TEST_F(SphFluidTest, SloshesAtItsFirstMode) {
  REQUIRE_DEVICE(device);
  const float s = 0.005f;
  const double length = 0.2, depth = 0.1, g = 9.81;
  const shift::core::sph::Material water = Water();
  const shift::core::sph::Settings settings = Settings(s, 15.0f);
  shift::core::sph::State state;
  state.AddLiquidBox({-0.5 * length, -0.0125, -depth},
                     {0.5 * length, 0.0125, 0.0}, 0, water, settings);
  AddTank(state, 0.5f * length, 0.0125f, 0.14f, s, 3, water);
  shift::core::sph::GpuSolver solver(*device, settings, {water}, state);
  /* the nudge: x = 5 mm (3 r^2 - 2 r^3), r = t / 0.1 s, then still */
  const double nudge = 0.005, rise = 0.1;
  auto pose = [&](double t) {
    shift::core::sph::BodyPose p;
    const double r = std::min(1.0, t / rise);
    p.t[0] = nudge * r * r * (3.0 - 2.0 * r);
    p.v[0] = t < rise ? nudge * 6.0 * r * (1.0 - r) / rise : 0.0;
    return p;
  };
  const double interval = 0.005, last = 1.6;
  std::vector<double> times, centres;
  shift::core::sph::State now;
  double mass = 0.0, x = 0.0;
  for(double t = 0.0; t < last - 1e-9; t += interval) {
    solver.SetBodyPaths({pose(t)}, {pose(t + interval)}, t, t + interval);
    solver.Advance(interval);
    solver.GetState(now);
    Centre(now, mass, x);
    times.push_back(t + interval);
    centres.push_back(x);
  }
  /* the frequency and decay of the damped sine x = exp(-lambda t)
  (a sin(2 pi f t) + b cos(2 pi f t)) + c that fits the centre best after
  the nudge, the tank still: least squares in a, b and c over a grid of f
  and lambda */
  const double kPi = 3.14159265358979;
  auto det = [](const double m[3][3]) {
    return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
           m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
           m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
  };
  double best = 1e300, frequency = 0.0, decay = 0.0;
  for(double f = 1.5; f < 2.3; f += 0.0005) {
    for(double lambda = 0.0; lambda < 3.0; lambda += 0.05) {
      double n[3][3] = {{0.0}}, r[3] = {0.0}, yy = 0.0;
      for(size_t m = 0; m < times.size(); m++) {
        if(times[m] < 0.2) {
          continue;
        }
        const double e = std::exp(-lambda * times[m]);
        const double basis[3] = {e * std::sin(2.0 * kPi * f * times[m]),
                                 e * std::cos(2.0 * kPi * f * times[m]), 1.0};
        for(int i = 0; i < 3; i++) {
          for(int j = 0; j < 3; j++) {
            n[i][j] += basis[i] * basis[j];
          }
          r[i] += basis[i] * centres[m];
        }
        yy += centres[m] * centres[m];
      }
      /* the residual, yy - r^T N^-1 r, with N^-1 r by Cramer's rule */
      const double d = det(n);
      double fit = 0.0;
      for(int i = 0; i < 3; i++) {
        double column[3][3];
        for(int a = 0; a < 3; a++) {
          for(int b = 0; b < 3; b++) {
            column[a][b] = b == i ? r[a] : n[a][b];
          }
        }
        fit += r[i] * det(column) / d;
      }
      if(yy - fit < best) {
        best = yy - fit;
        frequency = f;
        decay = lambda;
      }
    }
  }
  const double k = kPi / length;
  const double expected =
    std::sqrt(g * k * std::tanh(k * depth)) / (2.0 * kPi);
  std::printf("sloshes at %.4f Hz, the first mode %.4f Hz; decays at "
              "%.2f /s\n",
              frequency, expected, decay);
  EXPECT_NEAR(frequency, expected, 0.02 * expected);
}

/* a lone drop thrown at a wall of markers at 5 and 10 m/s, as water squeezed
out of the gap between a tyre and a wall is, leaves it no more than 4 %
faster than it came (2.5 % at 10 m/s, the error of the substeps over the
bounce), on the CPU and the GPU. At 10 m/s it left at 14.8 m/s: the markers
took the pressure of the substep before, and pushed less on the drop coming
in than going out (CpuSolver::Markers), 10.8 m/s with that fixed; and the
substep of the sound speed alone did not resolve the bounce, 11.5 m/s with
the substep no longer than Solver::get_stable_step but the markers' pressure
late */
TEST_F(SphFluidTest, DropBouncesOffAWallNoFasterThanItCame) {
  const float s = 0.03f;
  const shift::core::sph::Material water = Water();
  const shift::core::sph::Settings settings = Settings(s, 15.0f);
  std::unique_ptr<shift::core::gpu::Device> device = TestDevice();
  for(const float speed : {5.0f, 10.0f}) {
    shift::core::sph::State state;
    state.AddParticle({0.2f, 0.0f, 0.0f}, 0, water, s);
    state.velocity.back() = {-speed, 0.0f, 0.0f, 0.0f};
    /* the wall x <= 0, three markers deep, and its plane, which no particle
    crosses (WallStop) */
    for(int a = 0; a < 3; a++) {
      for(int j = -6; j <= 6; j++) {
        for(int k = -6; k <= 6; k++) {
          state.AddMarker({-(a + 0.5f) * s, j * s, k * s}, water, s);
        }
      }
    }
    std::vector<std::unique_ptr<shift::core::sph::Solver>> solvers;
    solvers.push_back(std::make_unique<shift::core::sph::CpuSolver>(
      settings, std::vector<shift::core::sph::Material>{water}, state));
    if(device) {
      solvers.push_back(std::make_unique<shift::core::sph::GpuSolver>(
        *device, settings, std::vector<shift::core::sph::Material>{water},
        state));
    }
    shift::core::sph::WallBox box;
    box.x0 = 0.0f;
    box.x1 = 10.0f;
    box.y0 = -10.0f;
    box.y1 = 10.0f;
    box.top = -10.0f;
    for(size_t k = 0; k < solvers.size(); k++) {
      shift::core::sph::Solver& solver = *solvers[k];
      solver.SetWalls({box});
      /* there and back, and a little more */
      const double duration = 0.4 / speed + 0.01;
      long substeps = 0;
      while(solver.get_time() < duration) {
        substeps += solver.Advance(
          std::min(double(shift::core::sph::StableStep(settings, {water})),
                   duration - solver.get_time() + 1e-9));
      }
      shift::core::sph::State end;
      solver.GetState(end);
      const long i = end.Find(0);
      ASSERT_GE(i, 0);
      const std::array<float, 4>& v = end.velocity[size_t(i)];
      std::printf("drop at %g m/s on the %s: back at %g m/s, in %ld "
                  "substeps\n",
                  speed, k == 0 ? "cpu" : "gpu", v[0], substeps);
      /* its speed off the wall (gravity is along it) */
      EXPECT_GT(v[0], 0.5f * speed) << (k == 0 ? "cpu" : "gpu");
      EXPECT_LT(v[0], 1.04f * speed) << (k == 0 ? "cpu" : "gpu");
    }
  }
}

/* a drop of one particle fired at 5 m/s onto a still pool 12 cm deep, 2 cm
particles, straight down and at a slant (3 m/s along x, 4 down), merges
into the pool: it rises no more than two spacings above the surface after
it meets it, and it keeps less than a third of its speed along the surface,
which goes to the pool (a third of it at least, 30 ms on: the walls, which
the impact's pressure waves reach in milliseconds, take the rest). Without the spray's viscosity (Settings::spray_viscosity) its impact
was elastic but for half its speed: it bounced 0.33 m above the surface
and skipped on along it */
TEST_F(SphFluidTest, DropMergesIntoAPool) {
  const float s = 0.02f, surface = -0.12f;
  const shift::core::sph::Material water = Water();
  shift::core::sph::Settings settings = Settings(s, 30.0f);
  settings.spray_viscosity = 5.0f;
  settings.spray_kernel_sum = 0.3f;
  std::unique_ptr<shift::core::gpu::Device> device = TestDevice();
  for(const bool slant : {false, true}) {
    shift::core::sph::State state;
    state.AddLiquidBox({-0.12, -0.12, surface}, {0.12, 0.12, 0.0}, 0, water,
                       settings);
    state.AddParticle({slant ? -0.1f : 0.01f, 0.01f, -0.27f}, 0, water, s);
    state.velocity.back() = {slant ? 3.0f : 0.0f, 0.0f, slant ? 4.0f : 5.0f,
                             0.0f};
    const uint32_t drop = state.id.back();
    const float mass = state.position.back()[3];
    /* the floor and the walls, three markers deep, up to 12 cm above the
    surface */
    for(int i = -9; i < 9; i++) {
      for(int j = -9; j < 9; j++) {
        const float x = (i + 0.5f) * s, y = (j + 0.5f) * s;
        const bool inside = std::abs(x) < 0.12f && std::abs(y) < 0.12f;
        for(int k = inside ? 0 : -12; k < (inside ? 3 : 18); k++) {
          state.AddMarker({x, y, (k + 0.5f) * s}, water, s);
        }
      }
    }
    std::vector<std::unique_ptr<shift::core::sph::Solver>> solvers;
    solvers.push_back(std::make_unique<shift::core::sph::CpuSolver>(
      settings, std::vector<shift::core::sph::Material>{water}, state));
    if(device) {
      solvers.push_back(std::make_unique<shift::core::sph::GpuSolver>(
        *device, settings, std::vector<shift::core::sph::Material>{water},
        state));
    }
    for(size_t k = 0; k < solvers.size(); k++) {
      shift::core::sph::Solver& solver = *solvers[k];
      const char* name = k == 0 ? "cpu" : "gpu";
      double met = -1.0;
      float highest = 1.0f, pool_px = 0.0f, drop_vx = 0.0f;
      while(solver.get_time() < 0.1) {
        solver.Advance(
          std::min(double(shift::core::sph::StableStep(settings, {water})),
                   0.1 - solver.get_time() + 1e-9));
        shift::core::sph::State now;
        solver.GetState(now);
        const long d = now.Find(drop);
        ASSERT_GE(d, 0);
        const std::array<float, 4>& p = now.position[size_t(d)];
        if(met < 0.0 && p[2] > surface - 1.5f * s) {
          met = solver.get_time();
        }
        if(met >= 0.0) {
          highest = std::min(highest, p[2]);
        }
        /* the pool's momentum along x 30 ms after the drop met it, before
        the waves reach the walls */
        if(met >= 0.0 && pool_px == 0.0f && solver.get_time() > met + 0.03) {
          for(size_t m = 0; m < now.size(); m++) {
            if(!(now.kind[m] & shift::core::sph::State::kMarker) &&
               now.id[m] != drop) {
              pool_px += now.position[m][3] * now.velocity[m][0];
            }
          }
          drop_vx = now.velocity[size_t(d)][0];
        }
      }
      ASSERT_GE(met, 0.0) << name;
      std::printf("drop%s on the %s: met the pool at %.3f s, rose to %.3f m "
                  "above it; 30 ms on along x the drop %.3f m/s, the pool "
                  "%.4f of its %.4f kg m/s\n",
                  slant ? " at a slant" : "", name, met, surface - highest,
                  drop_vx, pool_px, slant ? 3.0f * mass : 0.0f);
      EXPECT_LT(surface - highest, 2.0f * s) << name;
      if(slant) {
        EXPECT_LT(std::abs(drop_vx), 1.0f) << name;
        EXPECT_GT(pool_px, 0.3f * 3.0f * mass) << name;
      }
    }
  }
}

} // namespace test
} // namespace shift
