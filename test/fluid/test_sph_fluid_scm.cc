/* SPH water over SCM soil (force_module::SphFluid's terrain over a
terrain::Scm): a plate pressed into the soil under the water leaves a rut,
the markers under the soil's surface follow it down (Scm::ChangedNodes,
sph::Solver::MoveMarkers), in the solver as in the fluid's own list, and no
water goes under the deformed surface. */

#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <H5Cpp.h>
#include <gtest/gtest.h>

#include "shift/core/context.h"
#include "shift/core/exception.h"
#include "shift/core/force_module/sph_fluid.h"
#include "shift/core/gpu/device.h"
#include "shift/core/sph/cpu_solver.h"
#include "shift/core/sph/gpu_solver.h"
#include "shift/core/sph/surface_markers.h"
#include "shift/core/terrain/base.h"
#include "shift/core/terrain/scm.h"
#include "test/options.h"

namespace shift {
namespace test {

class SphFluidScmTest : public ::testing::Test {
protected:
  /* flat wet clay (an SCM terrain 0.4 m square, nodes 1 cm apart, z down
  from 0) under water 3 cm deep, closed in by walls, on the CPU at 1 cm; a
  plate of 100 kg, 10 cm square, set on the soil in the middle and moving
  down at 0.3 m/s, presses a rut about 2 cm deep (Bekker's law of the soil
  under its weight) */
  static void Load(shift::core::Context& context, double time_span,
                   bool bounding = false, double tracking_time = 0.0,
                   const std::string& logfile = "") {
    const std::string path = testing::TempDir() + "/sph_fluid_scm.json";
    std::ostringstream model;
    model << R"({
  "model_parameters": {
    "version": "0.2",
    "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
              "time": "seconds"},
    "gravity": [0.0, 0.0, 9.81],
    "solvers": [{"type": "rnca"}],
    "integrators": [{"type": "ode113", "time_span": )"
          << time_span << R"(,
                     "time_step": 0.01, "hmax": 0.002}])"
          << (logfile.empty() ? std::string()
                              : ",\n    \"loggers\": [{\"type\": \"hdf5\", "
                                "\"logfile\": \"" +
                                  logfile +
                                  "\", \"timestamp_logfile\": false}]")
          << R"(
  },
  "terrain": [{"type": "scm", "name": "soil", "x": [0, 0.4], "y": [0, 0.4],
               "spacing": 0.01, "damping": 0.1,
               "soil": {"name": "clayey_soil_wet"},
               "bulldozing": {"enable": true}}],
  "assemblies": [{"name": "a",
    "bodies": [{"name": "plate", "center_of_mass": [0.2, 0.2, -0.01],
                "inertia": {"mass": 100.0, "Ixx": 1, "Iyy": 1, "Izz": 1,
                            "Ixy": 0, "Iyz": 0, "Izx": 0},
                "collision_geometry": [{"name": "plate", "type": "box",
                  "half_extents": [0.05, 0.05, 0.01], "contact": false,
                  "pose": {"T": [0.2, 0.2, -0.01]}}]}],
    "joints": [{"name": "press", "type": "prismatic",
                "parent": [["fixed"], "origin"],
                "child": [["plate"], "origin"], "axis": [0, 0, 1],
                "initial_velocity": 0.3}],
    "force_modules": [
      {"type": "soil_contact", "name": "soil", "bodies": ["plate"]},
      {"type": "sph_fluid", "name": "water", "device": "cpu",
       "spacing": 0.01, "sound_speed": 10,
       "materials": [{"name": "water", "density": 1000, "viscosity": 0.001}],
       "fill": [{"material": "water", "min": [0, 0, -0.03],
                 "max": [0.4, 0.4, 0]}],)"
          << (bounding ? R"(
       "bodies": [{"body": "plate", "geometry": ["plate"]}],)"
                       : "")
          << R"(
       "terrain": [{"terrain": "soil", "x": [0, 0.4], "y": [0, 0.4],
                    "top": -0.05, "walls": true,
                    "soil_tracking_time": )"
          << tracking_time << R"(}]}]
  }]
})";
    {
      std::ofstream file(path);
      file << model.str();
    }
    try {
      context.LoadJSON(path);
    } catch(...) {
      std::remove(path.c_str());
      throw;
    }
    std::remove(path.c_str());
  }

  static shift::core::force_module::SphFluid* GetWater(
    shift::core::Context& context) {
    for(auto module : context.get_active_force_modules()) {
      if(auto fluid =
           dynamic_cast<shift::core::force_module::SphFluid*>(module)) {
        return fluid;
      }
    }
    return nullptr;
  }

  /* the shallowest marker of each column over the box, by its centre in
  spacings */
  /* the plate pressed into the soil under the water for 0.1 s, the
  particles under the soil afterward checked, with KeepAboveSoil or not */
  static void Squeeze(bool keeps);

  static std::map<std::pair<int, int>, float> Tops(
    const std::vector<std::array<float, 3>>& markers) {
    std::map<std::pair<int, int>, float> tops;
    for(const auto& p : markers) {
      if(p[0] < 0.f || p[0] > 0.4f || p[1] < 0.f || p[1] > 0.4f) {
        continue; // the walls
      }
      const std::pair<int, int> column = {int(std::floor(p[0] / 0.01f)),
                                          int(std::floor(p[1] / 0.01f))};
      const auto found = tops.find(column);
      if(found == tops.end() || p[2] < found->second) {
        tops[column] = p[2];
      }
    }
    return tops;
  }
};

TEST_F(SphFluidScmTest, MarkersFollowTheRut) {
  shift::core::Context context;
  Load(context, 0.1);
  shift::core::force_module::SphFluid* water = GetWater(context);
  ASSERT_NE(water, nullptr);
  ASSERT_EQ(context.get_active_terrain().size(), 1u);
  auto* scm =
    dynamic_cast<shift::core::terrain::Scm*>(context.get_active_terrain()[0]);
  ASSERT_NE(scm, nullptr);
  const size_t particles = water->get_initial_particles().size();
  ASSERT_GT(particles, 0u);
  context.Simulate();
  EXPECT_GT(water->get_time(), 0.099);

  auto surface_z = [scm](double x, double y) {
    const ksl_vec3_t point = {{x, y, 0.0}};
    ksl_vec3_t surface, normal;
    EXPECT_TRUE(scm->Query(point, surface, normal));
    return surface.z;
  };
  /* a rut under the plate */
  ASSERT_GT(scm->get_changed_node_count(), 0u);
  const double rut = surface_z(0.2, 0.2);
  EXPECT_GT(rut, 0.005);

  /* each column's markers start half a spacing under the surface at its
  centre, or at it where the plate presses it (SphFluid::UpdatePressed): in
  the fluid's list and in the solver */
  const auto listed = Tops(water->get_terrain_markers());
  shift::core::sph::State state;
  water->GetParticles(state);
  std::vector<std::array<float, 3>> fixed;
  size_t under = 0, count = 0;
  for(size_t k = 0; k < state.size(); k++) {
    const auto& p = state.position[k];
    if(state.kind[k] == shift::core::sph::State::kMarker) {
      fixed.push_back({p[0], p[1], p[2]});
      continue;
    }
    if(state.kind[k] & shift::core::sph::State::kMarker) {
      continue;
    }
    count++;
    if(p[0] > 0.0 && p[0] < 0.4 && p[1] > 0.0 && p[1] < 0.4 &&
       p[2] > surface_z(p[0], p[1]) + 1e-3) {
      under++;
    }
  }
  const auto solved = Tops(fixed);
  ASSERT_EQ(listed.size(), 40u * 40u);
  ASSERT_EQ(solved.size(), listed.size());
  size_t moved = 0, pressed = 0;
  for(const auto& [column, z] : listed) {
    const double x = (column.first + 0.5) * 0.01;
    const double y = (column.second + 0.5) * 0.01;
    const double surface = surface_z(x, y);
    const bool at = std::fabs(z - surface) < 1e-5;
    if(!at) {
      EXPECT_NEAR(z, surface + 0.005, 1e-5)
        << column.first << " " << column.second;
    }
    /* pressed only under the plate (0.15 to 0.25), within a column */
    const bool under = std::fabs(x - 0.2) < 0.065 && std::fabs(y - 0.2) < 0.065;
    if(at) {
      EXPECT_TRUE(under) << column.first << " " << column.second;
    }
    pressed += at;
    EXPECT_FLOAT_EQ(solved.at(column), z);
    moved += surface > 0.002;
  }
  /* the plate's 10 by 10 columns at least went down with the rut, pressed */
  EXPECT_GE(moved, 100u);
  EXPECT_GE(pressed, 100u);
  EXPECT_EQ(count, particles);
  EXPECT_EQ(under, 0u);
}

/* the plate bounds the water too, with its own markers: the water caught
between it and the soil as it presses its rut is squeezed against the
soil's markers, risen under it to meet the plate's (SphFluid::UpdatePressed),
and none of it goes through them, under the soil, nor out of the liquid's
domain (get_lost_particles); the markers hold it alone, without lifting it
out (SphFluid::KeepAboveSoil), and with the lifting none is lifted */
TEST_F(SphFluidScmTest, SqueezedWaterStaysOutOfTheSoil) {
  for(bool keeps : {false, true}) {
    SCOPED_TRACE(keeps ? "lifted" : "markers alone");
    Squeeze(keeps);
  }
}

void SphFluidScmTest::Squeeze(bool keeps) {
  shift::core::Context context;
  Load(context, 0.1, true);
  shift::core::force_module::SphFluid* water = GetWater(context);
  ASSERT_NE(water, nullptr);
  water->set_keeps_above_soil(keeps);
  auto* scm =
    dynamic_cast<shift::core::terrain::Scm*>(context.get_active_terrain()[0]);
  ASSERT_NE(scm, nullptr);
  std::array<float, 5> domain;
  ASSERT_TRUE(water->get_domain(domain));
  context.Simulate();
  ASSERT_GT(scm->get_changed_node_count(), 0u);
  /* in the solver: the particles under the surface of their column, at
  its centre, which its markers lie under */
  shift::core::sph::State state;
  water->GetParticles(state);
  size_t under = 0, out = 0;
  double deepest = -1.0;
  for(size_t k = 0; k < state.size(); k++) {
    if(state.kind[k] & shift::core::sph::State::kMarker) {
      continue;
    }
    const auto& p = state.position[k];
    out += shift::core::force_module::SphFluid::IsOutOfDomain(domain, p[0],
                                                              p[1], p[2]);
    if(p[0] > 0.f && p[0] < 0.4f && p[1] > 0.f && p[1] < 0.4f) {
      const double x = (std::floor(p[0] / 0.01f) + 0.5) * 0.01;
      const double y = (std::floor(p[1] / 0.01f) + 0.5) * 0.01;
      const ksl_vec3_t point = {{x, y, 0.0}};
      ksl_vec3_t surface, normal;
      ASSERT_TRUE(scm->Query(point, surface, normal));
      const double below = double(p[2]) - surface.z;
      deepest = std::max(deepest, below);
      under += below > 1e-4;
    }
  }
  EXPECT_EQ(under, 0u) << "deepest " << deepest;
  EXPECT_EQ(out, 0u);
  (void)water->get_positions();
  EXPECT_EQ(water->get_lost_particles(), 0u);
  EXPECT_EQ(water->get_soil_lifts(), 0u);
}

/* the GPU moves the fixed markers and lifts the particles out of raised
columns as the CPU does (State::MoveMarkers, the reference): water over a
floor of markers, the particles stepped on the GPU so that they are in the
order of its sort, then a move of the markers of some columns down and of
others up, with their particles lifted; the same move of the same particles
on the CPU gives the same positions and velocities, bit for bit */
TEST_F(SphFluidScmTest, GpuMovesMarkersAsTheCpu) {
  if(!shift::core::gpu::Device::is_built()) {
    GTEST_SKIP() << "no GPU device";
  }
  std::unique_ptr<shift::core::gpu::Device> device;
  try {
    device = std::make_unique<shift::core::gpu::Device>();
  } catch(const shift::core::Exception& e) {
    if(shift::test::Options::is_gpu_required()) {
      ADD_FAILURE() << e.what();
    }
    GTEST_SKIP() << "no GPU device";
  }
  const float s = 0.01f;
  shift::core::sph::Material water;
  water.fluid = true;
  water.density = 1000.0f;
  water.viscosity = 0.001f;
  shift::core::sph::Settings settings;
  settings.spacing = s;
  settings.sound_speed = 10.0f;
  shift::core::sph::State state;
  state.AddLiquidBox({0.0, 0.0, -0.03}, {0.1, 0.1, 0.0}, 0, water, settings);
  const size_t particles = state.size();
  std::vector<uint32_t> counts;
  const shift::core::sph::SurfaceZ flat = [](double, double) { return 0.0; };
  shift::core::sph::AddSurfaceMarkers(flat, {0.0, 0.1}, {0.0, 0.1}, NAN, s, 3,
                                      water, state, &counts);
  ASSERT_EQ(counts.size(), 100u);
  shift::core::sph::GpuSolver gpu(*device, settings, {water}, state);
  gpu.Steps(shift::core::sph::StableStep(settings, {water}), 3);
  shift::core::sph::State before;
  gpu.GetState(before);
  /* columns 0 to 39 down 2 cm, a rut; 60 to 79 up 1.2 cm, a rim */
  std::vector<uint32_t> ids;
  std::vector<std::array<float, 3>> positions;
  shift::core::sph::RaisedColumns rim;
  rim.origin = {0.0, 0.0};
  rim.spacing = s;
  rim.nx = 10;
  rim.ny = 10;
  uint32_t id = static_cast<uint32_t>(particles);
  for(size_t c = 0; c < counts.size(); c++) {
    const float surface = c < 40 ? 0.02f : (c >= 60 && c < 80 ? -0.012f : 0.f);
    if(c >= 60 && c < 80) {
      rim.columns.push_back(long(c));
      rim.surface.push_back(surface);
    }
    for(uint32_t k = 0; k < counts[c]; k++, id++) {
      if(surface != 0.f) {
        const float x = (float(c % 10) + 0.5f) * s;
        const float y = (float(c / 10) + 0.5f) * s;
        ids.push_back(id);
        positions.push_back({x, y, surface + (float(k) + 0.5f) * s});
      }
    }
  }
  shift::core::sph::CpuSolver cpu(settings, {water}, before);
  shift::core::sph::Solver* solvers[2] = {&cpu, &gpu};
  shift::core::sph::State after[2];
  for(int k = 0; k < 2; k++) {
    solvers[k]->MoveMarkers(ids, positions, {rim}, 0.0);
    solvers[k]->GetState(after[k]);
  }
  ASSERT_EQ(after[0].size(), after[1].size());
  /* by id */
  std::vector<std::array<float, 8>> by_id[2];
  for(int k = 0; k < 2; k++) {
    by_id[k].resize(after[k].size());
    for(size_t m = 0; m < after[k].size(); m++) {
      const auto& p = after[k].position[m];
      const auto& v = after[k].velocity[m];
      by_id[k][after[k].id[m]] = {p[0], p[1], p[2], p[3], v[0], v[1], v[2], 0.f};
    }
  }
  size_t lifted = 0, moved = 0;
  for(size_t m = 0; m < by_id[0].size(); m++) {
    for(int c = 0; c < 7; c++) {
      EXPECT_EQ(by_id[0][m][c], by_id[1][m][c]) << m << " " << c;
    }
    const long k = before.Find(static_cast<uint32_t>(m));
    ASSERT_GE(k, 0);
    if(m < particles) {
      lifted += by_id[0][m][2] != before.position[size_t(k)][2];
    } else {
      moved += by_id[0][m][2] != before.position[size_t(k)][2];
    }
  }
  EXPECT_EQ(moved, ids.size());
  /* the particles of the 20 raised columns' bottom layer at least */
  EXPECT_GE(lifted, 20u);
  /* again, the ids in another order, then the rim's columns once more in
  the same step; then every moved marker on its way over two substeps, a
  third of the way at the end of the first and there at the end of the
  second, at the speed of the way, and at rest after it */
  std::vector<uint32_t> shuffled;
  std::vector<std::array<float, 3>> placed;
  for(size_t k = 0; k < ids.size(); k++) {
    const size_t m = (k * 7) % ids.size(); // 7 and the count are coprime
    shuffled.push_back(ids[m]);
    placed.push_back({positions[m][0], positions[m][1],
                      positions[m][2] + 0.25f * s});
  }
  ASSERT_NE(ids.size() % 7, 0u);
  std::vector<uint32_t> rim_ids;
  std::vector<std::array<float, 3>> rim_placed;
  for(size_t k = 0; k < shuffled.size(); k++) {
    if(placed[k][2] < 0.f) {
      rim_ids.push_back(shuffled[k]);
      rim_placed.push_back({placed[k][0], placed[k][1], placed[k][2] - 0.1f * s});
    }
  }
  ASSERT_FALSE(rim_ids.empty());
  const float dt = shift::core::sph::StableStep(settings, {water});
  cpu.set_time(gpu.get_time());
  std::vector<std::array<float, 3>> ways = placed;
  for(auto& w : ways) {
    w[2] += 0.3f * s;
  }
  for(int k = 0; k < 2; k++) {
    solvers[k]->MoveMarkers(shuffled, placed, {}, 0.0);
    solvers[k]->MoveMarkers(rim_ids, rim_placed, {}, 0.0);
    solvers[k]->GetState(after[k]);
  }
  std::map<uint32_t, std::array<float, 3>> expected;
  for(size_t k = 0; k < shuffled.size(); k++) {
    expected[shuffled[k]] = placed[k];
  }
  for(size_t k = 0; k < rim_ids.size(); k++) {
    expected[rim_ids[k]] = rim_placed[k];
  }
  for(int k = 0; k < 2; k++) {
    SCOPED_TRACE(k == 0 ? "CPU" : "GPU");
    size_t checked = 0;
    for(size_t m = 0; m < after[k].size(); m++) {
      const auto found = expected.find(after[k].id[m]);
      if(found == expected.end()) {
        continue;
      }
      for(int c = 0; c < 3; c++) {
        EXPECT_EQ(after[k].position[m][c], found->second[c]);
      }
      checked++;
    }
    EXPECT_EQ(checked, expected.size());
  }
  for(int k = 0; k < 2; k++) {
    solvers[k]->MoveMarkers(shuffled, ways, {}, 2.0 * double(dt));
  }
  for(int step = 1; step <= 3; step++) {
    for(int k = 0; k < 2; k++) {
      solvers[k]->Step(dt);
      solvers[k]->GetState(after[k]);
    }
    std::map<uint32_t, std::array<float, 6>> on[2];
    for(int k = 0; k < 2; k++) {
      for(size_t m = 0; m < after[k].size(); m++) {
        const auto& p = after[k].position[m];
        const auto& v = after[k].velocity[m];
        on[k][after[k].id[m]] = {p[0], p[1], p[2], v[0], v[1], v[2]};
      }
    }
    for(size_t k = 0; k < shuffled.size(); k++) {
      const std::array<float, 6>& c = on[0][shuffled[k]];
      const std::array<float, 6>& g = on[1][shuffled[k]];
      const float from = expected[shuffled[k]][2], to = ways[k][2];
      const float share = std::min(1.0f, float(step) / 2.0f);
      EXPECT_NEAR(c[2], from + share * (to - from), 1e-6f) << step;
      EXPECT_NEAR(c[5], step <= 2 ? (to - from) / (2.0f * dt) : 0.0f,
                  1e-3f)
        << step;
      for(int q = 0; q < 6; q++) {
        EXPECT_NEAR(g[q], c[q], 1e-5f) << step << " " << q;
      }
    }
  }
}

/* lifting only the particles under the surface (RaisedColumns::under_only)
leaves those resting on it, about half a spacing above it, where they are,
and lifts those under it to half a spacing above it, on the CPU and the
GPU alike */
TEST_F(SphFluidScmTest, LiftsOnlyThoseUnderTheSoil) {
  const float s = 0.01f;
  shift::core::sph::Material water;
  water.fluid = true;
  water.density = 1000.0f;
  water.viscosity = 0.001f;
  shift::core::sph::Settings settings;
  settings.spacing = s;
  settings.sound_speed = 10.0f;
  shift::core::sph::State state;
  state.AddLiquidBox({0.0, 0.0, -0.02}, {0.02, 0.02, 0.0}, 0, water,
                     settings);
  ASSERT_EQ(state.size(), 8u);
  /* the soil's surface at 0, its three markers from half a spacing under
  it to two and a half: two particles through them all, one among them,
  pressed past the top one, the rest above */
  state.position[0][2] = 0.03f;
  state.position[1][2] = 0.0255f;
  state.position[2][2] = 0.012f;
  shift::core::sph::RaisedColumns soil;
  soil.origin = {0.0, 0.0};
  soil.spacing = s;
  soil.nx = 2;
  soil.ny = 2;
  soil.columns = {0, 1, 2, 3};
  soil.surface = {0.f, 0.f, 0.f, 0.f};
  soil.bottom = {2.5f * s, 2.5f * s, 2.5f * s, 2.5f * s};
  soil.under_only = true;
  shift::core::sph::State lifted = state;
  lifted.LiftParticles({soil});
  for(size_t k = 0; k < state.size(); k++) {
    EXPECT_FLOAT_EQ(lifted.position[k][2],
                    k < 2 ? -0.5f * s : state.position[k][2])
      << k;
  }
  if(!shift::core::gpu::Device::is_built()) {
    return;
  }
  std::unique_ptr<shift::core::gpu::Device> device;
  try {
    device = std::make_unique<shift::core::gpu::Device>();
  } catch(const shift::core::Exception& e) {
    if(shift::test::Options::is_gpu_required()) {
      ADD_FAILURE() << e.what();
    }
    return;
  }
  shift::core::sph::GpuSolver gpu(*device, settings, {water}, state);
  gpu.LiftParticles({soil});
  shift::core::sph::State on_gpu;
  gpu.GetState(on_gpu);
  ASSERT_EQ(on_gpu.size(), state.size());
  for(size_t k = 0; k < on_gpu.size(); k++) {
    const long m = lifted.Find(on_gpu.id[k]);
    ASSERT_GE(m, 0);
    EXPECT_EQ(on_gpu.position[k][2], lifted.position[size_t(m)][2]);
  }
}

/* beside a rut's wall a particle is lifted only if it is under the deepest
markers of its column and the eight around it: the right columns are the
rut, a spacing lower (z down) than the left, each with three markers; a
particle in the middle column, under its markers but over the rut's, stays;
one under the left column's markers, by columns no lower, and one under the
rut's are lifted, on the CPU and the GPU alike */
TEST_F(SphFluidScmTest, LiftsOnlyThoseUnderTheDeepestSurfaceAround) {
  const float s = 0.01f;
  shift::core::sph::Material water;
  water.fluid = true;
  water.density = 1000.0f;
  water.viscosity = 0.001f;
  shift::core::sph::Settings settings;
  settings.spacing = s;
  settings.sound_speed = 10.0f;
  shift::core::sph::State state;
  state.AddLiquidBox({0.0, 0.0, -0.02}, {0.03, 0.02, 0.0}, 0, water,
                     settings);
  ASSERT_EQ(state.size(), 12u);
  /* the deepest markers two and a half spacings under the surface */
  state.position[0] = {0.005f, 0.005f, 0.028f, state.position[0][3]};
  state.position[1] = {0.015f, 0.005f, 0.028f, state.position[1][3]};
  state.position[2] = {0.025f, 0.005f, 0.038f, state.position[2][3]};
  shift::core::sph::RaisedColumns soil;
  soil.origin = {0.0, 0.0};
  soil.spacing = s;
  soil.nx = 3;
  soil.ny = 2;
  soil.columns = {0, 1, 2, 3, 4, 5};
  soil.surface = {0.f, 0.f, s, 0.f, 0.f, s};
  soil.bottom = {2.5f * s, 2.5f * s, 3.5f * s, 2.5f * s, 2.5f * s, 3.5f * s};
  soil.under_only = true;
  shift::core::sph::State lifted = state;
  EXPECT_EQ(lifted.LiftParticles({soil}), 2u);
  EXPECT_FLOAT_EQ(lifted.position[0][2], -0.5f * s);
  EXPECT_FLOAT_EQ(lifted.position[1][2], 0.028f);
  EXPECT_FLOAT_EQ(lifted.position[2][2], 0.5f * s);
  if(!shift::core::gpu::Device::is_built()) {
    return;
  }
  std::unique_ptr<shift::core::gpu::Device> device;
  try {
    device = std::make_unique<shift::core::gpu::Device>();
  } catch(const shift::core::Exception& e) {
    if(shift::test::Options::is_gpu_required()) {
      ADD_FAILURE() << e.what();
    }
    return;
  }
  shift::core::sph::GpuSolver gpu(*device, settings, {water}, state);
  EXPECT_EQ(gpu.LiftParticles({soil}), 2u);
  shift::core::sph::State on_gpu;
  gpu.GetState(on_gpu);
  ASSERT_EQ(on_gpu.size(), state.size());
  for(size_t k = 0; k < on_gpu.size(); k++) {
    const long m = lifted.Find(on_gpu.id[k]);
    ASSERT_GE(m, 0);
    EXPECT_FLOAT_EQ(on_gpu.position[k][2], lifted.position[size_t(m)][2]);
  }
}

/* a stream at no pressure, falling at 2 m/s at its tail and 4 m/s at its
head (stretched, as the stream into the wake of a tyre in a ford), into a
floor of soil whose columns the soil lowered half a spacing (moved markers,
as in a rut): no particle goes under the top markers, on the CPU and the GPU
alike */
TEST_F(SphFluidScmTest, StreamStaysAboveTheMovedSoil) {
  const float s = 0.065f;
  shift::core::sph::Material water;
  water.fluid = true;
  water.density = 1000.0f;
  water.viscosity = 0.001f;
  shift::core::sph::Settings settings;
  settings.spacing = s;
  settings.sound_speed = 30.0f;
  shift::core::sph::State state;
  const double lo = 8.0 * s, hi = 12.0 * s;
  state.AddLiquidBox({lo, lo, -12.5 * s}, {hi, hi, -0.5 * s}, 0, water,
                     settings);
  const size_t particles = state.size();
  ASSERT_EQ(particles, 4u * 4u * 12u);
  for(size_t k = 0; k < particles; k++) {
    const float head = (state.position[k][2] + 12.5f * s) / (12.0f * s);
    state.velocity[k] = {0.0f, 0.0f, 2.0f + 2.0f * head, 0.0f};
    state.density[k] = water.density;
    state.stress[k] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
  }
  const long n = 20;
  std::vector<uint32_t> counts;
  const shift::core::sph::SurfaceZ flat = [](double, double) { return 0.0; };
  shift::core::sph::AddSurfaceMarkers(flat, {0.0, n * s}, {0.0, n * s}, NAN,
                                      s, 5, water, state, &counts);
  ASSERT_EQ(counts.size(), size_t(n * n));
  /* every column down half a spacing */
  const float surface = 0.5f * s, top = surface + 0.5f * s;
  std::vector<uint32_t> ids;
  std::vector<std::array<float, 3>> positions;
  uint32_t id = static_cast<uint32_t>(particles);
  for(size_t c = 0; c < counts.size(); c++) {
    for(uint32_t k = 0; k < counts[c]; k++, id++) {
      ids.push_back(id);
      positions.push_back({(float(c % n) + 0.5f) * s, (float(c / n) + 0.5f) * s,
                           surface + (float(k) + 0.5f) * s});
    }
  }
  /* the device outlives the GPU's solver */
  std::unique_ptr<shift::core::gpu::Device> device;
  std::vector<std::unique_ptr<shift::core::sph::Solver>> solvers;
  solvers.push_back(std::make_unique<shift::core::sph::CpuSolver>(
    settings, std::vector<shift::core::sph::Material>{water}, state));
  if(shift::core::gpu::Device::is_built()) {
    try {
      device = std::make_unique<shift::core::gpu::Device>();
      solvers.push_back(std::make_unique<shift::core::sph::GpuSolver>(
        *device, settings, std::vector<shift::core::sph::Material>{water},
        state));
    } catch(const shift::core::Exception& e) {
      if(shift::test::Options::is_gpu_required()) {
        ADD_FAILURE() << e.what();
      }
    }
  }
  for(size_t k = 0; k < solvers.size(); k++) {
    SCOPED_TRACE(k == 0 ? "CPU" : "GPU");
    shift::core::sph::Solver& solver = *solvers[k];
    solver.MoveMarkers(ids, positions, {}, 0.0);
    /* the head through the five layers and more at its speed */
    solver.Advance(0.35);
    shift::core::sph::State after;
    solver.GetState(after);
    size_t under = 0;
    float deepest = -1e30f;
    for(size_t m = 0; m < after.size(); m++) {
      const auto& p = after.position[m];
      if((after.kind[m] & shift::core::sph::State::kMarker) || p[0] < 0.f ||
         p[0] > n * s || p[1] < 0.f || p[1] > n * s) {
        continue;
      }
      deepest = std::max(deepest, (p[2] - top) / s);
      under += p[2] > top;
    }
    EXPECT_EQ(under, 0u) << "deepest " << deepest << " spacings under the top "
                         << "markers";
  }
}

/* the markers of a patch of columns lowered a spacing under
water at rest, over 0.02 s (sph::Solver::MoveMarkers with a duration,
sph::Travel): halfway through they are halfway there at the speed of the
move, at the end of it there, at rest; the water follows them down and
keeps its pressure over them, that of the water around at the same height
over the soil and the head of the drop, with none under the top markers,
on the CPU and the GPU alike */
TEST_F(SphFluidScmTest, LoweredSoilTravelsUnderRestingWater) {
  const float s = 0.065f;
  shift::core::sph::Material water;
  water.fluid = true;
  water.density = 1000.0f;
  water.viscosity = 0.001f;
  shift::core::sph::Settings settings;
  settings.spacing = s;
  settings.sound_speed = 30.0f;
  const long n = 10;
  const double side = n * s, depth = 0.4;
  shift::core::sph::State state;
  state.AddLiquidBox({0.0, 0.0, -depth}, {side, side, 0.0}, 0, water,
                     settings);
  const size_t particles = state.size();
  std::vector<uint32_t> counts;
  const shift::core::sph::SurfaceZ flat = [](double, double) { return 0.0; };
  shift::core::sph::AddSurfaceMarkers(flat, {0.0, side}, {0.0, side},
                                      -depth - 0.2, s, 5, water, state,
                                      &counts);
  shift::core::sph::AddWallMarkers(flat, {0.0, side}, {0.0, side},
                                   -depth - 0.2, s, 3, water, state);
  /* the patch: columns 3 to 6 along x and y */
  const float drop = s;
  const double duration = 0.02;
  auto in_patch = [](long i, long j) {
    return i >= 3 && i < 7 && j >= 3 && j < 7;
  };
  std::vector<uint32_t> ids;
  std::vector<std::array<float, 3>> targets;
  uint32_t id = static_cast<uint32_t>(particles);
  for(size_t c = 0; c < counts.size(); c++) {
    const long i = long(c) % n, j = long(c) / n;
    for(uint32_t k = 0; k < counts[c]; k++, id++) {
      if(in_patch(i, j)) {
        ids.push_back(id);
        targets.push_back({(float(i) + 0.5f) * s, (float(j) + 0.5f) * s,
                           drop + (float(k) + 0.5f) * s});
      }
    }
  }
  /* the device outlives the GPU's solver */
  std::unique_ptr<shift::core::gpu::Device> device;
  std::vector<std::unique_ptr<shift::core::sph::Solver>> solvers;
  solvers.push_back(std::make_unique<shift::core::sph::CpuSolver>(
    settings, std::vector<shift::core::sph::Material>{water}, state));
  if(shift::core::gpu::Device::is_built()) {
    try {
      device = std::make_unique<shift::core::gpu::Device>();
      solvers.push_back(std::make_unique<shift::core::sph::GpuSolver>(
        *device, settings, std::vector<shift::core::sph::Material>{water},
        state));
    } catch(const shift::core::Exception& e) {
      if(shift::test::Options::is_gpu_required()) {
        ADD_FAILURE() << e.what();
      }
    }
  }
  const float step = shift::core::sph::StableStep(settings, {water});
  for(size_t k = 0; k < solvers.size(); k++) {
    SCOPED_TRACE(k == 0 ? "CPU" : "GPU");
    shift::core::sph::Solver& solver = *solvers[k];
    solver.Advance(0.1);
    solver.MoveMarkers(ids, targets, {}, duration);
    /* halfway, in whole substeps */
    const long half = long(std::ceil(0.5 * duration / step));
    solver.Steps(float(0.5 * duration / double(half)), half);
    shift::core::sph::State now;
    solver.GetState(now);
    size_t moving = 0;
    for(size_t m = 0; m < now.size(); m++) {
      const uint32_t marker = now.id[m];
      if(now.kind[m] != shift::core::sph::State::kMarker) {
        continue;
      }
      const auto found = std::lower_bound(ids.begin(), ids.end(), marker);
      if(found == ids.end() || *found != marker) {
        continue;
      }
      const auto& target = targets[size_t(found - ids.begin())];
      /* the fraction of the way the end of the substep reached: about half,
      the velocity that of the whole way */
      EXPECT_NEAR(now.position[m][2] - (target[2] - drop), 0.5f * drop,
                  0.05f * drop);
      EXPECT_NEAR(now.velocity[m][2], drop / float(duration),
                  1e-3f * drop / float(duration));
      moving++;
    }
    EXPECT_EQ(moving, ids.size());
    solver.Steps(float(0.5 * duration / double(half)), half);
    /* the substep after the way's end places them, at rest */
    solver.Steps(step, 1);
    solver.GetState(now);
    for(size_t m = 0; m < now.size(); m++) {
      const auto found = std::lower_bound(ids.begin(), ids.end(), now.id[m]);
      if(now.kind[m] != shift::core::sph::State::kMarker ||
         found == ids.end() || *found != now.id[m]) {
        continue;
      }
      EXPECT_EQ(now.position[m][2], targets[size_t(found - ids.begin())][2]);
      EXPECT_EQ(now.velocity[m][2], 0.0f);
    }
    /* the pressure over the patch and around it, within two spacings of
    its top markers, a while after; and none under them */
    double over[2] = {0.0, 0.0};
    long counted[2] = {0, 0};
    size_t under = 0;
    solver.Advance(0.2);
    for(int sample = 0; sample < 5; sample++) {
      solver.Advance(0.02);
      solver.GetState(now);
      for(size_t m = 0; m < now.size(); m++) {
        if(now.kind[m] & shift::core::sph::State::kMarker) {
          continue;
        }
        const auto& q = now.position[m];
        const long i = long(std::floor(q[0] / s)), j = long(std::floor(q[1] / s));
        if(i < 0 || j < 0 || i >= n || j >= n) {
          continue;
        }
        const bool patch = in_patch(i, j);
        const float top = (patch ? drop : 0.0f) + 0.5f * s;
        under += q[2] > top;
        const float height = (top - q[2]) / s;
        if(height > 0.5f && height < 2.5f && i >= 1 && j >= 1 &&
           i < n - 1 && j < n - 1) {
          over[patch] += -(now.stress[m][0] + now.stress[m][1] +
                           now.stress[m][2]) / 3.0f;
          counted[patch]++;
        }
      }
    }
    ASSERT_GT(counted[0], 0);
    ASSERT_GT(counted[1], 0);
    const double around = over[0] / double(counted[0]);
    const double patch = over[1] / double(counted[1]);
    /* deeper by the drop: rho g drop more, no void over the patch; the
    water in the pit, walled by the columns around, settles toward it */
    const double expected = around + 1000.0 * 9.81 * drop;
    EXPECT_GT(patch, around);
    EXPECT_NEAR(patch, expected, 0.3 * expected)
      << "around " << around << " Pa";
    EXPECT_EQ(under, 0u);
  }
}

/* with a soil_tracking_time, the markers under the soil close the distance
to its surface as a first order lag: over steps of any lengths the distance
left is exp(-t / tau) of it (SphFluid::TrackingShare), and with none they
close it in the step; in the soil a plate presses, the markers then lag
behind its surface */
TEST_F(SphFluidScmTest, MarkersLagTheSoilByTheTrackingTime) {
  const double tau = 0.05;
  const double steps[5] = {0.001, 0.004, 0.0025, 0.01, 0.0005};
  double left = 1.0, time = 0.0;
  for(double dt : steps) {
    left -= left * shift::core::force_module::SphFluid::TrackingShare(dt, tau);
    time += dt;
  }
  EXPECT_NEAR(left, std::exp(-time / tau), 1e-12);
  EXPECT_EQ(shift::core::force_module::SphFluid::TrackingShare(0.01, 0.0),
            1.0);
  EXPECT_EQ(shift::core::force_module::SphFluid::TrackingShare(0.0, tau), 1.0);
  /* the column at the middle of the plate, pressed: its top marker's place
  is at the surface, which sinks under the plate; the markers there, which
  start half a spacing under the surface, follow it at once without a
  tracking time, and lag with one */
  for(double tracking : {0.0, tau}) {
    SCOPED_TRACE(tracking);
    shift::core::Context context;
    Load(context, 0.01, true, tracking);
    auto* scm = dynamic_cast<shift::core::terrain::Scm*>(
      context.get_active_terrain()[0]);
    ASSERT_NE(scm, nullptr);
    shift::core::force_module::SphFluid* water = GetWater(context);
    ASSERT_NE(water, nullptr);
    context.Simulate();
    const ksl_vec3_t point = {{0.205, 0.205, 0.0}};
    ksl_vec3_t surface, normal;
    ASSERT_TRUE(scm->Query(point, surface, normal));
    ASSERT_GT(surface.z, 1e-3);
    float top = 1e30f;
    for(const auto& m : water->get_terrain_markers()) {
      if(m[0] > 0.2f && m[0] < 0.21f && m[1] > 0.2f && m[1] < 0.21f) {
        top = std::min(top, m[2]);
      }
    }
    const double lag = std::fabs(double(top) - surface.z);
    if(tracking > 0.0) {
      EXPECT_GT(lag, 5e-4);
    } else {
      EXPECT_LT(lag, 1e-6);
    }
  }
}

/* the HDF5 log of the liquid holds its particles in the order of their
ids, so that a row's k-th is the same particle in each row, and the fixed
markers that moved since the last row (marker_index, marker_z,
marker_row_start), all of them on the first: applied row after row, they
are the solver's markers under the rut where the run left them */
TEST_F(SphFluidScmTest, LogsTheParticlesByIdAndTheMovedMarkers) {
  const std::string h5 = testing::TempDir() + "/sph_fluid_scm_log.h5";
  shift::core::Context context;
  Load(context, 0.03, true, 0.0, h5);
  shift::core::force_module::SphFluid* water = GetWater(context);
  ASSERT_NE(water, nullptr);
  context.Simulate();
  shift::core::sph::State state;
  water->GetParticles(state);
  const std::vector<std::array<float, 3>> markers =
    water->get_terrain_markers();

  H5::H5File file(h5, H5F_ACC_RDONLY);
  const H5::Group group = file.openGroup("/sph_fluid/a__water");
  auto read = [&](const std::string& name, const H5::PredType& type,
                  auto& values) {
    H5::DataSet dataset = group.openDataSet(name);
    const H5::DataSpace space = dataset.getSpace();
    values.resize(size_t(space.getSimpleExtentNpoints()));
    dataset.read(values.data(), type);
    std::vector<hsize_t> dims(size_t(space.getSimpleExtentNdims()));
    space.getSimpleExtentDims(dims.data());
    return dims;
  };
  std::vector<float> position;
  const std::vector<hsize_t> dims =
    read("position", H5::PredType::NATIVE_FLOAT, position);
  ASSERT_EQ(dims.size(), 3u);
  const size_t rows = size_t(dims[0]), particles = size_t(dims[1]);
  ASSERT_GT(rows, 2u);
  size_t checked = 0;
  for(size_t k = 0; k < state.size(); k++) {
    if(state.kind[k] & shift::core::sph::State::kMarker) {
      continue;
    }
    ASSERT_LT(state.id[k], particles);
    const float* logged =
      &position[3 * ((rows - 1) * particles + size_t(state.id[k]))];
    for(int c = 0; c < 3; c++) {
      ASSERT_EQ(logged[c], state.position[k][c]);
    }
    checked++;
  }
  EXPECT_EQ(checked, particles);
  std::vector<float> xy, z;
  std::vector<int32_t> index;
  std::vector<int64_t> row_start;
  read("marker_xy", H5::PredType::NATIVE_FLOAT, xy);
  read("marker_z", H5::PredType::NATIVE_FLOAT, z);
  read("marker_index", H5::PredType::NATIVE_INT32, index);
  read("marker_row_start", H5::PredType::NATIVE_INT64, row_start);
  ASSERT_EQ(xy.size(), 2 * markers.size());
  ASSERT_EQ(row_start.size(), rows);
  /* all of them on the first row the solver had started by, some moved
  after it */
  size_t first = 0;
  while(first + 1 < rows && row_start[first + 1] == 0) {
    first++;
  }
  ASSERT_LT(first + 1, rows);
  EXPECT_EQ(row_start[first + 1], int64_t(markers.size()));
  EXPECT_GT(index.size(), markers.size());
  std::vector<float> now(markers.size(), NAN);
  for(size_t k = 0; k < index.size(); k++) {
    ASSERT_LT(size_t(index[k]), now.size());
    now[size_t(index[k])] = z[k];
  }
  uint32_t first_marker = UINT32_MAX;
  for(size_t k = 0; k < state.size(); k++) {
    if(state.kind[k] == shift::core::sph::State::kMarker) {
      first_marker = std::min(first_marker, state.id[k]);
    }
  }
  size_t compared = 0;
  for(size_t k = 0; k < state.size(); k++) {
    if(state.kind[k] != shift::core::sph::State::kMarker) {
      continue;
    }
    const size_t m = state.id[k] - first_marker;
    ASSERT_LT(m, markers.size());
    ASSERT_EQ(xy[2 * m], state.position[k][0]);
    ASSERT_EQ(xy[2 * m + 1], state.position[k][1]);
    ASSERT_EQ(now[m], state.position[k][2]) << m;
    compared++;
  }
  EXPECT_EQ(compared, markers.size());
  std::remove(h5.c_str());
}

} // namespace test
} // namespace shift
