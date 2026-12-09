/* Aerodynamic drag and downforce (force_module::AerodynamicDrag and
AerodynamicDownforce): a body sliding along x slowed by drag as
v = v0 / (1 + k v0 t / m), k = rho cd a / 2, and a carriage carrying a body
at a steady speed pushed down by the downforce of its speed, by lift_area
and by force_curve, none backward */

#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "shift/core/context.h"
#include "shift/core/exception.h"

/* "body" (2 kg) slides along x on "carriage" (3 kg), which slides along z,
down; body starts at speed along x */
static void LoadAeroModel(shift::core::Context& context,
                          const std::string& name, double speed,
                          const std::string& modules, double time_span) {
  const std::string path = testing::TempDir() + "/" + name + ".json";
  {
    std::ofstream file(path);
    file << R"({"model_parameters": {"version": "0.2",
      "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
                "time": "seconds"},
      "gravity": [0, 0, 0], "solvers": [{"type": "rnca"}],
      "integrators": [{"type": "ode113", "time_span": )"
         << time_span << R"(, "time_step": 0.01,
                             "relative_error": 1e-10,
                             "absolute_error": 1e-12}]},
      "assemblies": [{"name": "test",
        "bodies": [
          {"name": "carriage", "center_of_mass": [0, 0, 0],
           "inertia": {"mass": 3, "Ixx": 0.1, "Iyy": 0.1, "Izz": 0.1,
                       "Ixy": 0, "Iyz": 0, "Izx": 0}},
          {"name": "body", "center_of_mass": [0, 0, 0],
           "frames": [{"name": "wing", "T": [-1, 0, -0.5]}],
           "inertia": {"mass": 2, "Ixx": 0.1, "Iyy": 0.2, "Izz": 0.3,
                       "Ixy": 0, "Iyz": 0, "Izx": 0}}],
        "joints": [
          {"name": "down", "type": "prismatic", "axis": [0, 0, 1],
           "parent": [["fixed"], "origin"], "child": [["carriage"], "origin"]},
          {"name": "along", "type": "prismatic", "axis": [1, 0, 0],
           "initial_velocity": )"
         << speed << R"(,
           "parent": [["carriage"], "origin"], "child": [["body"], "origin"]}],
        "force_modules": [)"
         << modules << R"(]}]})";
  }
  try {
    context.LoadJSON(path);
    std::remove(path.c_str());
  } catch(...) {
    std::remove(path.c_str());
    throw;
  }
}

/* the states at the end: q_down, q_along, dq_down, dq_along */
static std::vector<double> RunAeroToEnd(shift::core::Context& context) {
  std::vector<double> last;
  context.set_state_observer(
    [&last](double, const std::vector<double>& y) { last = y; });
  context.Simulate();
  return last;
}

TEST(Aerodynamics, DragSlowsASlidingBody) {
  // k = 1.2 * 0.5 / 2 = 0.3, v0 = 20, m = 2: after 1 s, 20 / (1 + 3)
  shift::core::Context context;
  LoadAeroModel(context, "aero_drag", 20.0,
                R"({"type": "aerodynamic_drag", "name": "drag",
                    "body": "body", "drag_area": 0.5, "air_density": 1.2})",
                1.0);
  const auto y = RunAeroToEnd(context);
  EXPECT_NEAR(y[3], 5.0, 1e-6);
  EXPECT_NEAR(y[2], 0.0, 1e-9);
}

TEST(Aerodynamics, DownforceOfTheForwardSpeed) {
  // 0.6 * 0.8 / 2 * 10^2 = 24 N down at a steady 10 m/s on the 5 kg pair,
  // off the origin of the body (a moment the slider takes)
  shift::core::Context context;
  LoadAeroModel(context, "aero_downforce", 10.0,
                R"({"type": "aerodynamic_downforce", "name": "wing",
                    "body": "body", "frame": "wing", "lift_area": 0.8,
                    "air_density": 0.6})",
                0.5);
  const auto y = RunAeroToEnd(context);
  EXPECT_NEAR(y[3], 10.0, 1e-9);
  EXPECT_NEAR(y[2], 24.0 / 5.0 * 0.5, 1e-6);
}

TEST(Aerodynamics, DownforceByCurveAndNoneBackward) {
  // 150 N at 10 m/s, halfway between 100 N at 5 and 200 N at 15
  {
    shift::core::Context context;
    LoadAeroModel(context, "aero_curve", 10.0,
                  R"({"type": "aerodynamic_downforce", "name": "wing",
                      "body": "body", "force_curve": [5, 100, 15, 200]})",
                  0.5);
    const auto y = RunAeroToEnd(context);
    EXPECT_NEAR(y[2], 150.0 / 5.0 * 0.5, 1e-6);
  }
  {
    shift::core::Context context;
    LoadAeroModel(context, "aero_backward", -10.0,
                  R"({"type": "aerodynamic_downforce", "name": "wing",
                      "body": "body", "lift_area": 0.8})",
                  0.5);
    const auto y = RunAeroToEnd(context);
    EXPECT_NEAR(y[2], 0.0, 1e-12);
  }
}

TEST(Aerodynamics, DownforceNeedsLiftAreaOrCurve) {
  shift::core::Context context;
  EXPECT_THROW(LoadAeroModel(context, "aero_neither", 10.0,
                             R"({"type": "aerodynamic_downforce",
                                 "name": "wing", "body": "body"})",
                             0.1),
               shift::core::Exception);
}
