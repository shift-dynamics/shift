/* the filter of an SPH liquid's loads on its bodies (SphFluid's
load_time_constant): after a window much longer than the time constant,
the filtered load is the mean load of the liquid's impulse over it. */

#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

#include <json/json.h>

#include <gtest/gtest.h>

#include "shift/core/context.h"
#include "shift/core/force_module/sph_fluid.h"

namespace shift {
namespace test {

/* water 3 cm deep in a tank 6 cm square on the CPU, the tank held still on
a slide along x, with the filter's time constant */
static std::string TankModel(double time_span, double time_constant) {
  std::ostringstream text;
  text << R"({
  "model_parameters": {
    "version": "0.2",
    "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
              "time": "seconds"},
    "gravity": [0.0, 0.0, 9.81],
    "solvers": [{"type": "rnca"}],
    "integrators": [{"type": "ode113", "time_step": 0.01, "hmax": 0.002,
                     "time_span": )" << time_span << R"(}]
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
      "inertia": {"mass": 1000.0, "Ixx": 1.0, "Iyy": 1.0, "Izz": 1.0,
                  "Ixy": 0, "Iyz": 0, "Izx": 0}}],
    "joints": [{"name": "slide", "type": "prismatic",
                "parent": [["fixed"], "origin"],
                "child": [["tank"], "origin"], "axis": [1, 0, 0]}],
    "force_modules": [{"type": "sph_fluid", "name": "water", "device": "cpu",
      "spacing": 0.01, "sound_speed": 10,
      "load_time_constant": )" << time_constant << R"(,
      "materials": [{"name": "water", "density": 1000, "viscosity": 0.001}],
      "fill": [{"material": "water", "min": [-0.03, -0.03, -0.03],
                "max": [0.03, 0.03, 0.0]}],
      "bodies": [{"body": "tank"}]}]
  }]
})";
  return text.str();
}

/* runs the tank to time_span: the liquid's filtered load on the tank and
its impulse on it since the start (z) */
static void RunTank(double time_span, double time_constant, double& load,
                double& impulse) {
  const std::filesystem::path directory =
    std::filesystem::path(testing::TempDir()) / "sph_fluid_load_filter";
  std::filesystem::create_directories(directory);
  const std::string path = (directory / "tank.json").string();
  {
    std::ofstream out(path);
    out << TankModel(time_span, time_constant);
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
  context.Simulate();
  load = water->get_body_load(0).lin.at[2];
  impulse = water->get_body_impulse(0).lin.at[2];
  std::filesystem::remove_all(directory);
}

TEST(SphFluidLoadFilter, FilteredLoadIsTheMeanLoad) {
  /* the water settles in the tank, its pressure waves of a few
  milliseconds smoothed by the filter; the load at 0.3 s is the mean of
  the impulse from 0.1 s, 10 time constants */
  const double time_constant = 0.02;
  double load_0, impulse_0, load_1, impulse_1;
  RunTank(0.1, time_constant, load_0, impulse_0);
  RunTank(0.3, time_constant, load_1, impulse_1);
  const double mean = (impulse_1 - impulse_0) / 0.2;
  std::printf("filtered load %.4f N, mean load %.4f N\n", load_1, mean);
  EXPECT_GT(mean, 0.1);
  EXPECT_NEAR(load_1, mean, 0.15 * mean);
}

} // namespace test
} // namespace shift
