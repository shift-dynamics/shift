/* the wetness sensor (shift::core::sensor::Wetness): a probe, a cube of 2 cm
whose mesh is its surface, starts in the middle of a block of water 6 cm
across and 3 cm deep (an SPH liquid on the CPU, spacing 1 cm) and leaves it
upward at 4 m/s. Two sensors track it, with the same run-off time and
evaporation times far apart. In the liquid every surface cell is soaked;
out of it the film runs off in a few run-off times and the damp layer stays
for the long evaporation time but is gone for the short one. The HDF5 log
holds the cells' changes, from which the viewer (shift::gui::Simulation)
shows the cells of any row, played forward and back. */

#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include <H5Cpp.h>
#include <json/json.h>

#include <gtest/gtest.h>

#include "shift/core/context.h"
#include "shift/core/sensor/wetness.h"
#include "shift/gui/simulation.h"

namespace shift {
namespace test {

static const char* kProbeModel = R"({
  "model_parameters": {
    "version": "0.2",
    "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
              "time": "seconds"},
    "gravity": [0.0, 0.0, 9.81],
    "solvers": [{"type": "rnca"}],
    "integrators": [{"type": "ode113", "time_span": 0.06, "time_step": 0.01,
                     "hmax": 0.002}]
  },
  "assemblies": [{"name": "a",
    "bodies": [{"name": "probe", "center_of_mass": [0, 0, 0],
      "geometry": [{"name": "skin", "type": "mesh",
                    "filename": ["probe.obj"]}],
      "inertia": {"mass": 0.1, "Ixx": 1e-5, "Iyy": 1e-5, "Izz": 1e-5,
                  "Ixy": 0, "Iyz": 0, "Izx": 0}}],
    "joints": [{"name": "lift", "type": "prismatic",
                "parent": [["fixed"], "origin"],
                "child": [["probe"], "origin"], "axis": [0, 0, 1],
                "initial_displacement": -0.015, "initial_velocity": -4.0}],
    "force_modules": [{"type": "sph_fluid", "name": "water", "device": "cpu",
      "spacing": 0.01, "sound_speed": 10,
      "materials": [{"name": "water", "density": 1000, "viscosity": 0.001}],
      "fill": [{"material": "water", "min": [-0.03, -0.03, -0.03],
                "max": [0.03, 0.03, 0.0]}]}],
    "sensors": [
      {"type": "wetness", "name": "slow", "liquid": "water",
       "bodies": ["probe"], "cell_size": 0.005, "film_thickness": 0.001,
       "runoff_time": 0.01, "evaporation_time": 100.0},
      {"type": "wetness", "name": "fast", "liquid": "water",
       "bodies": ["probe"], "cell_size": 0.005, "film_thickness": 0.001,
       "runoff_time": 0.01, "evaporation_time": 0.005}]
  }]
})";

/* a cube of half side 0.01 m */
static const char* kProbeMesh = R"(o probe
v 0.01 -0.01 -0.01
v 0.01 -0.01 0.01
v -0.01 -0.01 0.01
v -0.01 -0.01 -0.01
v 0.01 0.01 -0.01
v 0.01 0.01 0.01
v -0.01 0.01 0.01
v -0.01 0.01 -0.01
f 1 2 3 4
f 5 8 7 6
f 1 5 6 2
f 2 6 7 3
f 3 7 8 4
f 5 1 4 8
)";

class WetnessSensor : public testing::Test {
protected:
  void SetUp() override {
    directory_ = std::filesystem::path(testing::TempDir()) / "wetness_probe";
    std::filesystem::create_directories(directory_);
    h5_ = (directory_ / "probe.h5").string();
    Json::Value model;
    {
      std::istringstream in(kProbeModel);
      in >> model;
    }
    Json::Value logger;
    logger["type"] = "hdf5";
    logger["logfile"] = h5_;
    logger["timestamp_logfile"] = false;
    model["model_parameters"]["loggers"].append(logger);
    path_ = (directory_ / "probe.json").string();
    {
      std::ofstream out(path_);
      out << model;
    }
    {
      std::ofstream out((directory_ / "probe.obj").string());
      out << kProbeMesh;
    }
    context_.LoadJSON(path_);
    for(auto sensor : context_.get_active_sensors()) {
      if(auto w = dynamic_cast<shift::core::sensor::Wetness*>(sensor)) {
        (w->get_name() == "slow" ? slow_ : fast_) = w;
      }
    }
    ASSERT_NE(slow_, nullptr);
    ASSERT_NE(fast_, nullptr);
    context_.Simulate();
  }
  void TearDown() override {
    std::filesystem::remove_all(directory_);
  }

  /* the rows of a dataset of the log */
  std::vector<double> Column(const std::string& path) {
    H5::H5File file(h5_, H5F_ACC_RDONLY);
    H5::DataSet dataset = file.openDataSet(path);
    hsize_t dims[2] = {0, 0};
    dataset.getSpace().getSimpleExtentDims(dims);
    std::vector<double> values(dims[0] * std::max<hsize_t>(dims[1], 1));
    dataset.read(values.data(), H5::PredType::NATIVE_DOUBLE);
    return values;
  }

  std::filesystem::path directory_;
  std::string h5_;
  std::string path_;
  shift::core::Context context_;
  shift::core::sensor::Wetness* slow_ = nullptr;
  shift::core::sensor::Wetness* fast_ = nullptr;
};

TEST_F(WetnessSensor, DryingFollowsTheTimesOfTheModel) {
  /* the film: e^-1 after a run-off time on a level top, faster on a wall */
  EXPECT_NEAR(shift::core::sensor::Wetness::Film(1.0, 0.01, 1.0, 0.01), std::exp(-1.0), 1e-12);
  EXPECT_NEAR(shift::core::sensor::Wetness::Film(1.0, 0.003, 0.0, 0.01), std::exp(-1.0), 1e-12);
  /* the damp layer: all there well before its threshold, gone well after */
  EXPECT_NEAR(shift::core::sensor::Wetness::Water(0.8, 10.0, 1.0, 0.0, 1.0, 0.01, 100.0), 0.8,
              1e-12);
  EXPECT_EQ(shift::core::sensor::Wetness::Water(0.8, 200.0, 1.0, 0.0, 1.0, 0.01, 100.0), 0.0);
  /* undersides take twice as long */
  EXPECT_NEAR(shift::core::sensor::Wetness::Water(0.8, 150.0, 0.0, 1.0, 1.0, 0.01, 100.0), 0.8,
              1e-12);
  for(const double th : {shift::core::sensor::Wetness::Threshold(ksl_vec3(0.1, 0.2, 0.3)),
                         shift::core::sensor::Wetness::Threshold(ksl_vec3(-1.7, 0.4, 2.2))}) {
    EXPECT_GE(th, 0.55);
    EXPECT_LE(th, 1.45);
  }
}

TEST_F(WetnessSensor, WetsInTheLiquidAndDriesOutOfIt) {
  ASSERT_GT(slow_->get_cell_count(), 0);
  ASSERT_EQ(slow_->get_cell_count(), fast_->get_cell_count());
  for(const char* name : {"a__slow", "a__fast"}) {
    const std::string group = std::string("/sensors/") + name + "/";
    const std::vector<double> area = Column(group + "probe_wet_area");
    const std::vector<double> film = Column(group + "probe_film");
    ASSERT_EQ(area.size(), 7u) << name;
    /* in the liquid at the start: all wet, the film whole */
    EXPECT_EQ(area[0], 1.0) << name;
    EXPECT_NEAR(film[0], 0.001, 1e-9) << name;
    /* 0.05 s later, out of it: the film run off */
    EXPECT_LT(film[6], 1e-6) << name;
  }
  /* the damp layer: still there for the long evaporation time, gone for the
  short one */
  EXPECT_EQ(Column("/sensors/a__slow/probe_wet_area")[6], 1.0);
  EXPECT_EQ(Column("/sensors/a__fast/probe_wet_area")[6], 0.0);
  /* no cell wet now, each last wet at a drying time already past */
  for(float t : slow_->get_wet_time()) {
    EXPECT_NE(t, shift::core::sensor::Wetness::kWetNow);
    EXPECT_LT(t, slow_->get_clocks()[0]);
  }
  /* the drying clock ran faster than the time, as the probe moved, by
  1 + v / 5 m/s with v at most 4 m/s */
  const std::vector<double> clock = Column("/wetness/a__slow/clock");
  ASSERT_EQ(clock.size(), 7u);
  EXPECT_EQ(clock[0], 0.0);
  EXPECT_GT(clock[6], 0.06 * 1.2);
  EXPECT_LT(clock[6], 0.06 * 1.8);
  EXPECT_DOUBLE_EQ(clock[6], slow_->get_clocks()[0]);
}

TEST_F(WetnessSensor, PlaysBackForwardAndBackward) {
  const std::vector<float> soak = slow_->get_soak();
  const std::vector<float> wet_time = slow_->get_wet_time();
  const int cells = slow_->get_cell_count();
  shift::gui::Simulation log;
  log.Load(h5_);
  ASSERT_TRUE(log.has_results());
  std::vector<float> shown, clocks;
  /* the cells of the slow sensor come first, then those of the fast */
  auto check_end = [&](const char* when) {
    log.ShowTime(log.get_computed_time());
    ASSERT_TRUE(log.TakeWetnessUpdate(shown, clocks, true)) << when;
    ASSERT_EQ(shown.size(), 4 * size_t(cells)) << when;
    for(int c = 0; c < cells; c++) {
      EXPECT_EQ(shown[2 * size_t(c)], soak[size_t(c)]) << when << " " << c;
      EXPECT_EQ(shown[2 * size_t(c) + 1], wet_time[size_t(c)])
        << when << " " << c;
    }
    ASSERT_EQ(clocks.size(), 2u);
    EXPECT_FLOAT_EQ(clocks[0], float(slow_->get_clocks()[0])) << when;
  };
  check_end("forward");
  /* back to the start: every cell under the liquid, as at the first row */
  log.ShowTime(0.0);
  ASSERT_TRUE(log.TakeWetnessUpdate(shown, clocks));
  for(int c = 0; c < 2 * cells; c++) {
    EXPECT_EQ(shown[2 * size_t(c)], 1.f) << c;
    EXPECT_EQ(shown[2 * size_t(c) + 1], shift::core::sensor::Wetness::kWetNow)
      << c;
  }
  EXPECT_EQ(clocks[0], 0.f);
  /* nothing changed since */
  EXPECT_FALSE(log.TakeWetnessUpdate(shown, clocks));
  check_end("forward again");
}

} // namespace test
} // namespace shift
