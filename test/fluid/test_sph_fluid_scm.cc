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
                   bool bounding = false) {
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
                     "time_step": 0.01, "hmax": 0.002}]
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
                    "top": -0.05, "walls": true}]}]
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
    solvers[k]->MoveMarkers(ids, positions, {rim});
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

} // namespace test
} // namespace shift
