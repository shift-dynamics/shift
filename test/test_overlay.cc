/* The overlay of a model ("overlay" at the root of the model file): its
elements read from the model file through their declared parameters
(shift::core::overlay::Readout), checked and connected to the outputs they
show once the model is loaded, written back with the model, and the text of
a readout: the value of its source scaled and offset into the units shown,
written by its format, labels in place of numbers */

#include <gtest/gtest.h>

#include <json/json.h>

#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>

#include "shift/core/context.h"
#include "shift/core/overlay/readout.h"

/* a rotor on a revolute joint, its speed measured by a sensor, with the
overlay given */
static std::string Model(const std::string& overlay) {
  return R"({
  "model_parameters": {"version": "0.2",
    "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
              "time": "seconds"},
    "gravity": [0.0, 0.0, 9.81], "solvers": [{"type": "rnca"}],
    "integrators": [{"type": "ode113", "time_span": 0.5, "time_step": 0.1,
                     "relative_error": 1e-9, "absolute_error": 1e-11}]},
  "assemblies": [{"name": "spinner",
    "bodies": [{"name": "rotor", "center_of_mass": [0, 0, 0],
      "inertia": {"mass": 1, "Ixx": 0.01, "Iyy": 0.01, "Izz": 0.01,
                  "Ixy": 0, "Iyz": 0, "Izx": 0}}],
    "joints": [{"name": "bearing", "type": "revolute", "axis": [0, 0, 1],
                "parent": [["fixed"], "origin"],
                "child": [["rotor"], "origin"]}],
    "sensors": [{"type": "joint", "name": "speed", "joint": "bearing",
                 "quantity": "velocity"}]}],
  "overlay": [)" +
         overlay + "]}";
}

static const char* const kSpeed =
  R"({"type": "readout", "name": "speed",
      "source": ["sensors", "speed", "value"],
      "scale": 9.5492966, "format": "%.0f", "units": " rpm",
      "position": [0.96, 0.92], "anchor": "bottom_right", "size": 0.06})";

static std::string Write(const std::string& name, const std::string& text) {
  const std::string path = testing::TempDir() + "/" + name;
  std::ofstream file(path);
  file << text;
  return path;
}

static void Load(shift::core::Context& context, const std::string& name,
                 const std::string& json) {
  const std::string path = Write(name + ".json", json);
  try {
    context.LoadJSON(path);
    std::remove(path.c_str());
  } catch(...) {
    std::remove(path.c_str());
    throw;
  }
}

static const shift::core::overlay::Readout&
ReadoutOf(shift::core::Context& context, size_t k) {
  const auto* readout = dynamic_cast<const shift::core::overlay::Readout*>(
    context.get_overlay().at(k).get());
  EXPECT_NE(readout, nullptr);
  return *readout;
}

/* the message of the exception loading the model with overlay throws */
static std::string LoadError(const std::string& name,
                             const std::string& overlay) {
  shift::core::Context context;
  try {
    Load(context, name, Model(overlay));
  } catch(const std::exception& e) {
    return e.what();
  } catch(...) {
    return "an exception that is not a std::exception";
  }
  return std::string();
}

TEST(Overlay, ReadsReadoutsAndConnectsTheirSources) {
  shift::core::Context context;
  Load(context, "overlay_reads",
       Model(std::string(kSpeed) + R"(, {"name": "clock", "source": ["time"],
              "format": "%.1f", "units": " s"})"));
  ASSERT_EQ(context.get_overlay().size(), 2u);
  const auto& speed = ReadoutOf(context, 0);
  EXPECT_EQ(speed.get_name(), "speed");
  EXPECT_EQ(speed.get_anchor(), "bottom_right");
  EXPECT_DOUBLE_EQ(speed.get_position()[0], 0.96);
  EXPECT_DOUBLE_EQ(speed.get_size(), 0.06);
  ASSERT_EQ(speed.get_sources().size(), 1u);
  const auto& source = speed.get_sources().front();
  EXPECT_FALSE(source.time);
  EXPECT_EQ(source.kind, "sensors");
  EXPECT_EQ(source.component, "spinner__speed");
  EXPECT_EQ(source.LogPath(), "/sensors/spinner__speed/value");
  ASSERT_NE(source.value, nullptr);
  /* the type is "readout" by default; the style keys take their defaults */
  const auto& clock = ReadoutOf(context, 1);
  EXPECT_EQ(clock.get_type(), "");
  EXPECT_TRUE(clock.get_sources().front().time);
  EXPECT_EQ(clock.get_anchor(), "top_left");
  EXPECT_EQ(clock.get_weight(), "semibold");
  EXPECT_DOUBLE_EQ(clock.get_background()[3], 0.45);
}

TEST(Overlay, ConvertsAndFormatsTheValue) {
  shift::core::Context context;
  Load(context, "overlay_formats",
       Model(R"({"name": "mph", "source": ["time"], "scale": 2.2369363,
                 "format": "%.0f", "units": " mph", "label": "SPEED "},
                {"name": "fahrenheit", "source": ["time"], "scale": 1.8,
                 "offset": -459.67, "format": "%5.1f", "units": "°F"},
                {"name": "gear", "source": ["time"], "format": "%d",
                 "labels": [{"value": 0, "text": "N"},
                            {"value": -1, "text": "R"}],
                 "interpolation": "hold"},
                {"name": "magnitude", "source": ["time"], "absolute": true,
                 "format": "%+.2e"},
                {"name": "percent", "source": ["time"], "scale": 100,
                 "format": "%.0f%%"})"));
  /* 26.8224 m/s is 60 mph */
  auto mph = ReadoutOf(context, 0).Format(26.8224);
  EXPECT_EQ(mph.label, "SPEED ");
  EXPECT_EQ(mph.number, "60");
  EXPECT_EQ(mph.units, " mph");
  /* 300 K is 80.3 °F */
  EXPECT_EQ(ReadoutOf(context, 1).Format(300.0).number, " 80.3");
  /* the labels in place of the gears they stand for, by the rounded value */
  const auto& gear = ReadoutOf(context, 2);
  EXPECT_TRUE(gear.holds());
  EXPECT_EQ(gear.Format(0.0).number, "N");
  EXPECT_EQ(gear.Format(-1.2).number, "R");
  EXPECT_EQ(gear.Format(3.0).number, "3");
  EXPECT_EQ(gear.Format(2.6).number, "3");
  EXPECT_EQ(ReadoutOf(context, 3).Format(-1234.5).number, "+1.23e+03");
  EXPECT_EQ(ReadoutOf(context, 4).Format(0.256).number, "26%");
  /* no minus sign on a number written as zero; a dash where the value is
  not finite */
  EXPECT_EQ(ReadoutOf(context, 0).Format(-0.1).number, "0");
  EXPECT_EQ(ReadoutOf(context, 0).Format(std::nan("")).number, "—");
}

TEST(Overlay, HoldsTheValueAtTheUpdateRate) {
  shift::core::Context context;
  Load(context, "overlay_rate",
       Model(R"({"name": "slow", "source": ["time"], "update_rate": 4})"));
  const auto& slow = ReadoutOf(context, 0);
  EXPECT_DOUBLE_EQ(slow.SampleTime(0.0), 0.0);
  EXPECT_DOUBLE_EQ(slow.SampleTime(0.2), 0.0);
  EXPECT_DOUBLE_EQ(slow.SampleTime(0.25), 0.25);
  EXPECT_DOUBLE_EQ(slow.SampleTime(0.74), 0.5);
  /* without update_rate, every time */
  shift::core::Context every;
  Load(every, "overlay_every", Model(kSpeed));
  EXPECT_DOUBLE_EQ(ReadoutOf(every, 0).SampleTime(0.123), 0.123);
}

TEST(Overlay, ParsesFormats) {
  std::string conversion;
  EXPECT_TRUE(shift::core::overlay::Readout::ParseFormat("%.0f", conversion));
  EXPECT_EQ(conversion, "%.0f");
  EXPECT_TRUE(shift::core::overlay::Readout::ParseFormat("%03d", conversion));
  EXPECT_EQ(conversion, "%03.0f");
  EXPECT_TRUE(shift::core::overlay::Readout::ParseFormat("%g%%", conversion));
  EXPECT_EQ(conversion, "%g%%");
  EXPECT_FALSE(shift::core::overlay::Readout::ParseFormat("", conversion));
  EXPECT_FALSE(shift::core::overlay::Readout::ParseFormat("%s", conversion));
  EXPECT_FALSE(shift::core::overlay::Readout::ParseFormat("%f %f",
                                                          conversion));
  EXPECT_FALSE(shift::core::overlay::Readout::ParseFormat("%.2d",
                                                          conversion));
  EXPECT_FALSE(shift::core::overlay::Readout::ParseFormat("%ld", conversion));
  EXPECT_FALSE(shift::core::overlay::Readout::ParseFormat("%5", conversion));
}

TEST(Overlay, RejectsWhatItCannotShow) {
  /* a component, output or kind that does not exist */
  EXPECT_NE(LoadError("overlay_no_component",
                      R"({"name": "a", "source": ["sensors", "torque",
                                                  "value"]})")
              .find("there is no active sensor of that name"),
            std::string::npos);
  EXPECT_NE(LoadError("overlay_no_output",
                      R"({"name": "a", "source": ["sensors", "speed",
                                                  "speed"]})")
              .find("Overlay 'a': source: sensors: 'speed': "),
            std::string::npos);
  EXPECT_NE(LoadError("overlay_no_kind",
                      R"({"name": "a", "source": ["joints", "bearing",
                                                  "q"]})")
              .find("is not a kind of component with outputs"),
            std::string::npos);
  EXPECT_NE(LoadError("overlay_short_source",
                      R"({"name": "a", "source": ["sensors", "speed"]})")
              .find("source must be"),
            std::string::npos);
  /* a format of no conversion, a label given twice, sizes, rates */
  EXPECT_NE(LoadError("overlay_format",
                      R"({"name": "a", "source": ["time"], "format": "%s"})")
              .find("format '%s'"),
            std::string::npos);
  EXPECT_NE(LoadError("overlay_labels",
                      R"({"name": "a", "source": ["time"],
                          "labels": [{"value": 0, "text": "N"},
                                     {"value": 0, "text": "0"}]})")
              .find("given more than once"),
            std::string::npos);
  EXPECT_NE(LoadError("overlay_size",
                      R"({"name": "a", "source": ["time"], "size": 0})")
              .find("must be more than 0"),
            std::string::npos);
  EXPECT_NE(LoadError("overlay_rate_negative",
                      R"({"name": "a", "source": ["time"],
                          "update_rate": -1})")
              .find("update_rate"),
            std::string::npos);
  /* what the declared parameters reject: an anchor or interpolation not of
  their valid values, a position of the wrong length, an unknown type, a key
  of the wrong type, a name missing */
  EXPECT_FALSE(LoadError("overlay_anchor",
                         R"({"name": "a", "source": ["time"],
                             "anchor": "middle"})")
                 .empty());
  EXPECT_FALSE(LoadError("overlay_interpolation",
                         R"({"name": "a", "source": ["time"],
                             "interpolation": "cubic"})")
                 .empty());
  EXPECT_FALSE(LoadError("overlay_position",
                         R"({"name": "a", "source": ["time"],
                             "position": [0.5]})")
                 .empty());
  EXPECT_FALSE(LoadError("overlay_color",
                         R"({"name": "a", "source": ["time"],
                             "color": [1, 1, 1]})")
                 .empty());
  EXPECT_NE(LoadError("overlay_type",
                      R"({"type": "dial", "name": "a", "source": ["time"]})")
              .find("'dial'"),
            std::string::npos);
  EXPECT_FALSE(LoadError("overlay_scale",
                         R"({"name": "a", "source": ["time"],
                             "scale": "fast"})")
                 .empty());
  EXPECT_FALSE(LoadError("overlay_name", R"({"source": ["time"]})").empty());
}

TEST(Overlay, IsWrittenBackWithTheModel) {
  const std::string overlay = std::string(kSpeed) +
                              R"(, {"type": "readout", "name": "gear",
     "source": ["time"], "label": "GEAR ", "interpolation": "hold",
     "labels": [{"value": 0, "text": "N"}]})";
  shift::core::Context context;
  Load(context, "overlay_write", Model(overlay));
  const std::string path = testing::TempDir() + "/overlay_written.json";
  context.WriteJSON(path);
  std::ostringstream text;
  {
    std::ifstream file(path);
    text << file.rdbuf();
  }
  std::remove(path.c_str());
  /* the overlay as the file gives it: its keys, in its order, without the
  defaults filled in */
  Json::Value written;
  std::istringstream in(text.str());
  in >> written;
  Json::Value given;
  std::istringstream given_in("[" + overlay + "]");
  given_in >> given;
  EXPECT_EQ(written["overlay"], given);
  /* and loaded again, the same readouts */
  shift::core::Context again;
  Load(again, "overlay_write_again", text.str());
  ASSERT_EQ(again.get_overlay().size(), 2u);
  EXPECT_EQ(ReadoutOf(again, 0).Format(10.0).number,
            ReadoutOf(context, 0).Format(10.0).number);
  EXPECT_EQ(ReadoutOf(again, 1).Format(0.0).number, "N");
  EXPECT_EQ(ReadoutOf(again, 1).get_sources().size(), 1u);
}

TEST(Overlay, ReadsTheSameFromYaml) {
  const std::string yaml = R"(model_parameters:
  version: "0.2"
  units: {angle: radians, length: meters, mass: kilograms, time: seconds}
  gravity: [0.0, 0.0, 9.81]
  solvers: [{type: rnca}]
  integrators: [{type: ode113, time_span: 0.5, time_step: 0.1}]
assemblies:
  - name: spinner
    bodies:
      - name: rotor
        center_of_mass: [0, 0, 0]
        inertia: {mass: 1, Ixx: 0.01, Iyy: 0.01, Izz: 0.01,
                  Ixy: 0, Iyz: 0, Izx: 0}
    joints:
      - {name: bearing, type: revolute, axis: [0, 0, 1],
         parent: [[fixed], origin], child: [[rotor], origin]}
    sensors:
      - {type: joint, name: speed, joint: bearing, quantity: velocity}
overlay:
  - type: readout
    name: speed
    source: [sensors, speed, value]
    scale: 9.5492966
    format: "%.0f"
    units: " rpm"
    position: [0.96, 0.92]
    anchor: bottom_right
    size: 0.06
)";
  const std::string path = Write("overlay.yaml", yaml);
  shift::core::Context from_yaml;
  from_yaml.LoadJSON(path);
  std::remove(path.c_str());
  shift::core::Context from_json;
  Load(from_json, "overlay_json", Model(kSpeed));
  const auto& a = ReadoutOf(from_yaml, 0);
  const auto& b = ReadoutOf(from_json, 0);
  EXPECT_EQ(a.get_anchor(), b.get_anchor());
  EXPECT_EQ(a.get_position(), b.get_position());
  EXPECT_EQ(a.get_sources().front().component,
            b.get_sources().front().component);
  EXPECT_EQ(a.Format(10.0).number, b.Format(10.0).number);
  EXPECT_EQ(a.Format(10.0).units, b.Format(10.0).units);
}

TEST(Overlay, ModelsWithoutItLoadUnchanged) {
  shift::core::Context context;
  std::string model = Model("");
  model.replace(model.find(R"(,
  "overlay": [])"),
                std::string(R"(,
  "overlay": [])").size(),
                "");
  Load(context, "overlay_none", model);
  EXPECT_TRUE(context.get_overlay().empty());
}
