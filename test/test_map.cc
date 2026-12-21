/* The map controller (controller::Map): it reads an output of another
component and sets its targets to the value of a curve at it */

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#include "shift/core/context.h"
#include "shift/core/controller/map.h"
#include "shift/core/light/base.h"
#include "shift/gui/simulation.h"

/* one body on a float joint with two point lights, a schedule "pedal" that goes
from 0 to 1 over a second (setting the light \"spare\"), and the maps of the argument */
static std::string Model(const std::string& maps,
                         const std::string& assemblies = "") {
  return R"({"model_parameters": {"version": "0.2",
  "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
            "time": "seconds"},
  "gravity": [0, 0, 9.81], "solvers": [{"type": "rnca"}],
  "integrators": [{"type": "ode113", "time_span": 0.0, "time_step": 0.01}]},
 "assemblies": [{"name": "a",
  "bodies": [{"name": "car", "center_of_mass": [0, 0, 0],
    "inertia": {"mass": 30, "Ixx": 1, "Iyy": 1, "Izz": 1, "Ixy": 0,
                "Iyz": 0, "Izx": 0},
    "lights": [{"name": "lamp", "type": "point", "parent": ["car", "origin"],
                "Ka": [0, 0, 0], "Kd": [1, 0, 0], "Ks": [1, 0, 0],
                "intensity": 0.0},
               {"name": "spare", "type": "point", "parent": ["car", "origin"],
                "Ka": [0, 0, 0], "Kd": [1, 0, 0], "Ks": [1, 0, 0]}]}],
  "joints": [{"name": "j", "type": "float", "parent": [["fixed"], "origin"],
    "child": [["car"], "origin"],
    "initial_displacement": {"T": [0, 0, 0],
                             "R": [[1, 0, 0], [0, 1, 0], [0, 0, 1]]}}],
  "controllers": [{"type": "schedule", "name": "pedal",
                   "points": [0, 0, 1, 1],
                   "targets": ["bodies/car/lights/spare/intensity"]})" +
         maps + "]}" + assemblies + "]}";
}

static void Load(shift::core::Context& context, const std::string& json) {
  const std::string path = testing::TempDir() + "/map_test.json";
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

static std::string Map(const std::string& extra,
                       const std::string& component = "pedal",
                       const std::string& output = "value") {
  return R"(, {"type": "map", "name": "m", "component": ")" + component +
         R"(", "output": ")" + output +
         R"(", "targets": ["bodies/car/lights/lamp/intensity"])" + extra + "}";
}

static std::string LoadError(const std::string& maps) {
  shift::core::Context context;
  try {
    Load(context, Model(maps));
  } catch(const std::exception& e) {
    return e.what();
  }
  return "";
}

static shift::core::controller::Map* FindMap(shift::core::Context& context) {
  return dynamic_cast<shift::core::controller::Map*>(
    context["assemblies"]["a"]["controllers"]["m"]
      .get_data<shift::core::controller::Base>());
}

static const shift::core::light::Base* Lamp(shift::core::Context& context) {
  return context["assemblies"]["a"]["bodies"]["car"]["lights"]["lamp"]
    .get_data<shift::core::light::Base>();
}

/* evaluates the forces of the model at each time, calling check(t) after */
template <typename Check>
static void Evaluate(shift::core::Context& context,
                     const std::vector<double>& times, Check check) {
  context.UpdateDHVA();
  std::vector<double> y(context.get_q());
  y.resize(y.size() + context.get_auxiliary_state_count(), 0.0);
  std::vector<double> dy(y.size(), 0.0);
  for(double t : times) {
    SCOPED_TRACE(t);
    context.SetForces(t, y, dy);
    check(t);
  }
}

TEST(Map, SetsALightFromAScheduleThroughItsCurve) {
  shift::core::Context context;
  // full brightness 8 once the pedal passes 0.05, as the brake lamps of the
  // Polo R WRC of the vehicles repository
  Load(context, Model(Map(R"(, "points": [0, 0, 0.05, 8])")));
  shift::core::controller::Map* map = FindMap(context);
  ASSERT_NE(map, nullptr);
  ASSERT_NE(Lamp(context), nullptr);
  EXPECT_DOUBLE_EQ(map->Curve(-1.0), 0.0);
  EXPECT_DOUBLE_EQ(map->Curve(0.025), 4.0);
  EXPECT_DOUBLE_EQ(map->Curve(0.5), 8.0);
  Evaluate(context, {0.0, 0.01, 0.025, 0.5, 2.0}, [&](double t) {
    const double pedal = std::min(t, 1.0);
    EXPECT_DOUBLE_EQ(map->get_input(), pedal);
    EXPECT_DOUBLE_EQ(Lamp(context)->get_intensity(), map->Curve(pedal));
    EXPECT_DOUBLE_EQ(
      context["assemblies"]["a"]["controllers"]["m"]["value"].get<double>(),
      map->Curve(pedal));
  });
}

TEST(Map, WithoutPointsPassesTheOutputOn) {
  shift::core::Context context;
  Load(context, Model(Map("")));
  Evaluate(context, {0.0, 0.3, 0.7}, [&](double t) {
    EXPECT_DOUBLE_EQ(Lamp(context)->get_intensity(), t);
  });
}

TEST(Map, FindsAComponentOfAnotherAssemblyByItsFullyQualifiedName) {
  // the pedals of assembly "b" and of "inner", nested in it, go up twice and
  // three times as fast as the one of "a"
  const std::string others = R"(,
   {"name": "b",
    "controllers": [{"type": "schedule", "name": "pedal",
                     "points": [0, 0, 1, 2],
                     "targets": ["bodies/car/lights/spare/intensity"]}],
    "bodies": [{"name": "car", "center_of_mass": [0, 0, 0],
      "inertia": {"mass": 1, "Ixx": 1, "Iyy": 1, "Izz": 1, "Ixy": 0,
                  "Iyz": 0, "Izx": 0},
      "lights": [{"name": "spare", "type": "point",
                  "parent": ["car", "origin"]}]}],
    "joints": [{"name": "j", "type": "float", "parent": [["fixed"], "origin"],
      "child": [["car"], "origin"]}],
    "assemblies": [{"name": "inner",
      "controllers": [{"type": "schedule", "name": "pedal",
                       "points": [0, 0, 1, 3],
                       "targets": ["bodies/car/lights/spare/intensity"]}],
      "bodies": [{"name": "car", "center_of_mass": [0, 0, 0],
        "inertia": {"mass": 1, "Ixx": 1, "Iyy": 1, "Izz": 1, "Ixy": 0,
                    "Iyz": 0, "Izx": 0},
        "lights": [{"name": "spare", "type": "point",
                    "parent": ["car", "origin"]}]}],
      "joints": [{"name": "j", "type": "float", "parent": [["fixed"], "origin"],
        "child": [["car"], "origin"]}]}]}]})";
  for(const auto& [component, rate] :
      std::vector<std::pair<std::string, double>>{
        {"pedal", 1.0}, {"b__pedal", 2.0}, {"controllers/b__pedal", 2.0},
        {"a__pedal", 1.0}, {"b__inner__pedal", 3.0}}) {
    SCOPED_TRACE(component);
    shift::core::Context context;
    Load(context, Model(Map("", component), others));
    Evaluate(context, {0.0, 0.25}, [&](double t) {
      EXPECT_DOUBLE_EQ(Lamp(context)->get_intensity(), rate * t);
    });
  }
}

TEST(Map, RefusesWhatItCannotRead) {
  auto fails = [&](const std::string& maps, const std::string& message) {
    const std::string error = LoadError(maps);
    EXPECT_NE(error.find(message), std::string::npos)
      << "wanted '" << message << "' in '" << error << "'";
  };
  fails(Map("", "nothing"), "'nothing'");
  fails(Map("", "c__pedal"), "fully qualified name");
  fails(Map("", "a__nothing"), "fully qualified name");
  fails(Map("", "pedal", "nothing"), "nothing");
  fails(Map("", "m"), "its own output");
  fails(Map(R"(, "points": [0, 0, 1])"), "pairs");
  fails(Map(R"(, "points": [1, 0, 0, 1])"), "must increase");
}

/* a log played back shows the lights as the controllers set them in the run:
the map's value where a map sets a light, the schedule's where a schedule does
(it once left them as the model starts them, so that stop lamps stayed dark) */
TEST(Map, LightsOfALogPlayedBack) {
  const std::string h5 = testing::TempDir() + "/map_lights.h5";
  std::string json = Model(Map(R"(, "points": [0.2, 0, 0.6, 8])"));
  const std::string span = R"("time_span": 0.0)";
  json.replace(json.find(span), span.size(), R"("time_span": 1.0)");
  json.insert(json.find(R"("integrators")"),
              R"("loggers": [{"type": "hdf5", "timestamp_logfile": false,
                              "logfile": ")" + h5 + R"("}], )");
  {
    shift::core::Context context;
    Load(context, json);
    context.Simulate();
  }
  shift::gui::Simulation log;
  log.Load(h5);
  ASSERT_TRUE(log.has_results());
  ASSERT_EQ(log.get_scene().lights.size(), 2u);
  shift::gui::Poses poses;
  for(double t : {0.1, 0.4, 0.9, 0.1}) {
    log.ShowTime(t);
    log.TakePoses(poses);
    ASSERT_EQ(poses.lights.size(), 2u);
    for(size_t k = 0; k < 2; k++) {
      const double expected = k == 0 // the lamp, then the spare
                                ? std::clamp((t - 0.2) / 0.4, 0.0, 1.0) * 8.0
                                : t;
      EXPECT_NEAR(poses.lights[k], expected, 1e-4) << "at " << t << " s";
    }
  }
  std::remove(h5.c_str());
}

/* a log played back sounds, and its exhaust flames, as the engine's recorded
speed and load have it: here those of a schedule and of a map, the load shut
at 0.5 s, which sets off the bangs of the anti-lag */
TEST(Map, SoundOfALogPlayedBack) {
  const std::string h5 = testing::TempDir() + "/map_sound.h5";
  std::string json = Model(
    Map(R"(, "points": [0.5, 1, 0.501, 0])") + R"(],
        "sensors": [{"type": "engine_sound", "name": "engine",
          "frame": ["car", "origin"], "speed": ["pedal", "value"],
          "load": ["m", "value"], "anti_lag": true, "anti_lag_speed": 0.1,
          "pop_rate": 100})");
  const std::string span = R"("time_span": 0.0)";
  json.replace(json.find(span), span.size(), R"("time_span": 1.0)");
  json.insert(json.find(R"("integrators")"),
              R"("loggers": [{"type": "hdf5", "timestamp_logfile": false,
                              "logfile": ")" + h5 + R"("}], )");
  {
    shift::core::Context context;
    Load(context, json);
    context.Simulate();
  }
  shift::gui::Simulation log;
  log.Load(h5);
  ASSERT_TRUE(log.has_results());
  const auto loudness = [&](double from) {
    std::vector<float> stereo(2 * 9600);
    shift::gui::SoundTracks::Listener listener;
    listener.position = ksl_vec3(0.0, 2.0, 0.0);
    log.get_sound_tracks().Mix(from, 9600, 48000.0, listener, listener, 100.0,
                               stereo.data());
    double sum = 0.0;
    for(float s : stereo) {
      sum += double(s) * s;
    }
    return sum;
  };
  EXPECT_GT(loudness(0.1), 1e-3);
  const auto flames = [&](double from) {
    size_t count = 0;
    shift::gui::Poses poses;
    log.ShowTime(0.0);
    log.TakePoses(poses);
    for(double t = from; t < from + 0.4; t += 0.02) {
      std::vector<shift::gui::Flame> list;
      log.FlamesAt(t, poses.bodies, list);
      count += list.size();
    }
    return count;
  };
  EXPECT_EQ(flames(0.05), 0u);
  EXPECT_GT(flames(0.55), 5u);
  std::remove(h5.c_str());
}
