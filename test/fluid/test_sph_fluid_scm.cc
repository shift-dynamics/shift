/* SPH water over SCM soil (force_module::SphFluid's terrain over a
terrain::Scm): a plate pressed into the soil under the water leaves a rut,
the markers under the soil's surface follow it down (Scm::ChangedNodes,
sph::Solver::MoveMarkers), in the solver as in the fluid's own list, and no
water goes under the deformed surface. */

#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "shift/core/context.h"
#include "shift/core/force_module/sph_fluid.h"
#include "shift/core/terrain/base.h"
#include "shift/core/terrain/scm.h"

namespace shift {
namespace test {

class SphFluidScmTest : public ::testing::Test {
protected:
  /* flat wet clay (an SCM terrain 0.4 m square, nodes 1 cm apart, z down
  from 0) under water 3 cm deep, closed in by walls, on the CPU at 1 cm; a
  plate of 100 kg, 10 cm square, set on the soil in the middle and moving
  down at 0.3 m/s, presses a rut about 2 cm deep (Bekker's law of the soil
  under its weight) */
  static void Load(shift::core::Context& context, double time_span) {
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
                 "max": [0.4, 0.4, 0]}],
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
  centre: in the fluid's list and in the solver */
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
  size_t moved = 0;
  for(const auto& [column, z] : listed) {
    const double x = (column.first + 0.5) * 0.01;
    const double y = (column.second + 0.5) * 0.01;
    EXPECT_NEAR(z, surface_z(x, y) + 0.005, 1e-5)
      << column.first << " " << column.second;
    EXPECT_FLOAT_EQ(solved.at(column), z);
    moved += z > 0.005f + 0.002f;
  }
  /* the plate's 10 by 10 columns at least went down with the rut */
  EXPECT_GE(moved, 100u);
  EXPECT_EQ(count, particles);
  EXPECT_EQ(under, 0u);
}

} // namespace test
} // namespace shift
