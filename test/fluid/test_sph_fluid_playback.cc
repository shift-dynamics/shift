/* an SPH liquid (force_module::SphFluid) in the viewer (gui::Simulation),
played back from an HDF5 log: the logger holds the liquid's particles and
the markers on its bodies of each row (/sph_fluid), and the viewer draws
them from the log, without simulating them again, at the first row as the
fill placed them and at the last as the run ended, the markers that bound
it with them. */

#include <algorithm>
#include <array>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include <json/json.h>

#include <QFloat16>
#include <gtest/gtest.h>

#include "shift/core/context.h"
#include "shift/core/force_module/sph_fluid.h"
#include "shift/gui/simulation.h"

namespace shift {
namespace test {

/* water 3 cm deep in a tank 6 cm square, on the CPU, the tank on a slide
along x */
static const char* kTankModel = R"({
  "model_parameters": {
    "version": "0.2",
    "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
              "time": "seconds"},
    "gravity": [0.0, 0.0, 9.81],
    "solvers": [{"type": "rnca"}],
    "integrators": [{"type": "ode113", "time_span": 0.03, "time_step": 0.01,
                     "hmax": 0.002}]
  },
  "assemblies": [{"name": "a",
    "bodies": [{"name": "tank", "center_of_mass": [0, 0, 0],
      "collision_geometry": [
        {"name": "floor", "type": "box", "half_extents": [0.06, 0.06, 0.015],
         "contact": false, "pose": {"T": [0, 0, 0.015]}},
        {"name": "front", "type": "box", "half_extents": [0.015, 0.06, 0.04],
         "contact": false, "pose": {"T": [0.045, 0, -0.04]}},
        {"name": "back", "type": "box", "half_extents": [0.015, 0.06, 0.04],
         "contact": false, "pose": {"T": [-0.045, 0, -0.04]}},
        {"name": "right", "type": "box", "half_extents": [0.03, 0.015, 0.04],
         "contact": false, "pose": {"T": [0, 0.045, -0.04]}},
        {"name": "left", "type": "box", "half_extents": [0.03, 0.015, 0.04],
         "contact": false, "pose": {"T": [0, -0.045, -0.04]}}],
      "inertia": {"mass": 1.0, "Ixx": 1e-3, "Iyy": 1e-3, "Izz": 1e-3,
                  "Ixy": 0, "Iyz": 0, "Izx": 0}}],
    "joints": [{"name": "slide", "type": "prismatic",
                "parent": [["fixed"], "origin"],
                "child": [["tank"], "origin"], "axis": [1, 0, 0]}],
    "force_modules": [{"type": "sph_fluid", "name": "water", "device": "cpu",
      "spacing": 0.01, "sound_speed": 10,
      "materials": [{"name": "water", "density": 1000, "viscosity": 0.001}],
      "fill": [{"material": "water", "min": [-0.03, -0.03, -0.03],
                "max": [0.03, 0.03, 0.0]}],
      "bodies": [{"body": "tank"}]}]
  }]
})";

/* the positions of the particles of state (or of its markers), as the
viewer holds them (qfloat16), sorted */
static std::vector<std::array<float, 3>> Positions(
  const shift::core::sph::State& state, bool markers = false) {
  std::vector<std::array<float, 3>> positions;
  for(size_t k = 0; k < state.size(); k++) {
    if(bool(state.kind[k] & shift::core::sph::State::kMarker) != markers) {
      continue;
    }
    std::array<float, 3> p;
    for(int c = 0; c < 3; c++) {
      p[c] = float(qfloat16(state.position[k][c]));
    }
    positions.push_back(p);
  }
  std::sort(positions.begin(), positions.end());
  return positions;
}

/* the centres of the liquid's particles the viewer draws now (or of the
markers that bound it), sorted */
static std::vector<std::array<float, 3>> Drawn(shift::gui::Simulation& log,
                                               bool markers = false) {
  std::vector<shift::gui::ParticleUpdate> updates;
  log.TakeParticleUpdates(updates, true);
  std::vector<std::array<float, 3>> positions;
  if(updates.size() != 1) {
    ADD_FAILURE() << updates.size() << " liquids drawn";
    return positions;
  }
  const std::vector<float>& centers =
    markers ? updates[0].boundary : updates[0].centers;
  for(size_t k = 0; 4 * k < centers.size(); k++) {
    positions.push_back(
      {centers[4 * k], centers[4 * k + 1], centers[4 * k + 2]});
  }
  std::sort(positions.begin(), positions.end());
  return positions;
}

TEST(SphFluidPlayback, PlaysBackTheParticlesOfAnHdf5Log) {
  const std::filesystem::path directory =
    std::filesystem::path(testing::TempDir()) / "sph_fluid_hdf5_log";
  std::filesystem::create_directories(directory);
  const std::string h5 = (directory / "water.h5").string();
  Json::Value model;
  {
    std::istringstream in(kTankModel);
    in >> model;
  }
  Json::Value logger;
  logger["type"] = "hdf5";
  logger["logfile"] = h5;
  logger["timestamp_logfile"] = false;
  model["model_parameters"]["loggers"].append(logger);
  const std::string path = (directory / "water.json").string();
  {
    std::ofstream out(path);
    out << model;
  }
  shift::core::Context context;
  context.LoadJSON(path);
  shift::core::force_module::SphFluid* water = nullptr;
  for(auto module : context.get_active_force_modules()) {
    if(auto w = dynamic_cast<shift::core::force_module::SphFluid*>(module)) {
      water = w;
    }
  }
  ASSERT_NE(water, nullptr);
  const std::vector<std::array<float, 3>> start =
    Positions(water->get_initial_particles());
  context.Simulate();
  shift::core::sph::State state;
  water->GetParticles(state);
  const std::vector<std::array<float, 3>> end = Positions(state);
  const std::vector<std::array<float, 3>> end_markers = Positions(state, true);
  ASSERT_EQ(end.size(), start.size());
  ASSERT_NE(end, start);

  shift::gui::Simulation log;
  log.Load(h5);
  ASSERT_TRUE(log.has_results());
  log.ShowTime(log.get_computed_time());
  EXPECT_EQ(Drawn(log), end);
  /* the walls of the tank, which the liquid pushed along the slide, where
  the run left them */
  log.ShowTime(log.get_computed_time());
  EXPECT_EQ(Drawn(log, true), end_markers);
  log.ShowTime(0.0);
  EXPECT_EQ(Drawn(log), start);
  std::filesystem::remove_all(directory);
}

} // namespace test
} // namespace shift
