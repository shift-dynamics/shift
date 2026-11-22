/* The signal chain (Context::SortSignalChain): sensors, controllers and
force modules serviced in the order of their connections, whatever their
order in the model file; an output that depends only on the state read
without a loop; and an algebraic loop, which is an error */

#include <gtest/gtest.h>

#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "shift/core/context.h"
#include "shift/core/force_module/base.h"

/* a load on a horizontal prismatic joint, moved by a hydraulic cylinder,
with a joint position sensor and the controllers of the argument */
static std::string Model(const std::string& controllers) {
  std::ostringstream model;
  model << R"({
  "model_parameters": {"version": "0.2",
    "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
              "time": "seconds"},
    "gravity": [0.0, 0.0, 9.81], "solvers": [{"type": "rnca"}],
    "integrators": [{"type": "ode113", "time_span": 0.5, "time_step": 0.01,
                     "relative_error": 1e-7, "absolute_error": 1e-9}]},
  "assemblies": [{"name": "a",
    "bodies": [{"name": "load", "center_of_mass": [0, 0, 0],
      "inertia": {"mass": 500, "Ixx": 10, "Iyy": 10, "Izz": 10, "Ixy": 0,
                  "Iyz": 0, "Izx": 0}}],
    "joints": [{"name": "slide", "type": "prismatic",
                "parent": [["fixed"], "origin"],
                "child": [["load"], "origin"], "axis": [1, 0, 0]}],
    "force_modules": [{"type": "hydraulic_cylinder", "name": "cylinder",
      "joint": "slide", "stroke": 0.5, "bore_diameter": 0.05,
      "rod_diameter": 0.03, "retracted_position": -0.1,
      "supply_pressure": 10e6, "relief_pressure": 20e6,
      "rated_flow": 4.5e-5, "friction": 1e4}],
    "sensors": [{"type": "joint", "name": "extension", "joint": "slide",
                 "quantity": "position"}],
    "controllers": [)"
        << controllers << R"(]}]})";
  return model.str();
}

static void Load(shift::core::Context& context, const std::string& json) {
  const std::string path = testing::TempDir() + "/signal_chain_test.json";
  {
    std::ofstream file(path);
    file << json;
  }
  try {
    context.LoadJSON(path);
    std::remove(path.c_str());
  } catch(...) {
    std::remove(path.c_str());
    throw;
  }
}

/* the names of the chain, in the order serviced, with their levels */
static std::vector<std::string> Chain(const shift::core::Context& context) {
  std::vector<std::string> names;
  for(const auto& node : context.get_signal_chain()) {
    names.push_back((node.state_outputs ? "state of " : "") +
                    node.get_name() + " " + std::to_string(node.level));
  }
  return names;
}

/* a schedule of the supply pressure, from 9 to 10 MPa; a map of it to the
friction (0 to 0.5 N) and a second map of that to the valve command, so
that each reads the one before it */
static const char* kPlan =
  R"({"type": "schedule", "name": "plan", "points": [0, 9e6, 0.2, 1e7],
      "targets": ["force_modules/cylinder/supply_pressure"]})";
static const char* kHalf =
  R"({"type": "map", "name": "half", "component": "plan", "output": "value",
      "points": [9e6, 0, 1e7, 0.5],
      "targets": ["force_modules/cylinder/friction"]})";
static const char* kValve =
  R"({"type": "map", "name": "valve", "component": "half",
      "output": "value", "targets": ["force_modules/cylinder/command"]})";

/* each map comes after the component it reads, and the cylinder after the
map that sets its command, at one level more each, whatever their order in
the file; the run is the same either way, to the last bit */
TEST(SignalChain, ServicedAfterWhatTheyReadInAnyOrder) {
  std::vector<std::vector<double>> finals;
  for(const std::string& controllers :
      {std::string(kValve) + ", " + kHalf + ", " + kPlan,
       std::string(kPlan) + ", " + kHalf + ", " + kValve}) {
    shift::core::Context context;
    Load(context, Model(controllers));
    EXPECT_EQ(Chain(context),
              (std::vector<std::string>{"a__extension 0", "a__plan 0",
                                        "a__half 1", "a__valve 2",
                                        "a__cylinder 3"}))
      << controllers;
    std::vector<double> y;
    context.set_state_observer(
      [&](double, const std::vector<double>& state) { y = state; });
    context.Simulate();
    ASSERT_FALSE(y.empty());
    finals.push_back(y);
  }
  EXPECT_EQ(finals[0], finals[1]);
}

/* a map that reads the head pressure, a state of the cylinder, and sets
its command makes no loop: the cylinder gives the pressure of the state
before anything is serviced, and is serviced after the map */
TEST(SignalChain, AnOutputOfTheStateMakesNoLoop) {
  shift::core::Context context;
  Load(context, Model(R"({"type": "map", "name": "relief",
      "component": "cylinder", "output": "head_pressure",
      "points": [0, 1, 1e7, -1],
      "targets": ["force_modules/cylinder/command"]})"));
  EXPECT_EQ(Chain(context),
            (std::vector<std::string>{"state of a__cylinder 0",
                                      "a__extension 0", "a__relief 0",
                                      "a__cylinder 1"}));
  std::vector<double> y;
  context.set_state_observer(
    [&](double, const std::vector<double>& state) { y = state; });
  context.Simulate();
  ASSERT_FALSE(y.empty());
  /* the map read the pressure of the last state, which the cylinder gave */
  auto& cylinder = context["assemblies"]["a"]["force_modules"]["cylinder"]
                     .get_data<shift::core::force_module::Base>()[0];
  EXPECT_EQ(cylinder.GetOutput("head_pressure"),
            y[cylinder.get_state_offset()]);
}

/* a map that reads the cylinder's force, which depends on the command, and
sets the command is an algebraic loop: an error that names both */
TEST(SignalChain, AnAlgebraicLoopIsAnError) {
  shift::core::Context context;
  std::string message;
  try {
    Load(context, Model(R"({"type": "map", "name": "limit",
        "component": "cylinder", "output": "force",
        "points": [-1e5, 1, 1e5, -1],
        "targets": ["force_modules/cylinder/command"]})"));
  } catch(const std::exception& e) {
    message = e.what();
  }
  EXPECT_NE(message.find("form a loop: "), std::string::npos) << message;
  EXPECT_NE(message.find("a__cylinder -> a__limit -> a__cylinder"),
            std::string::npos)
    << message;
}
