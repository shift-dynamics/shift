/* the ring tire (force_module::tire::RingTire): its fit to a vertical
stiffness, its static load against deflection and pressure, the length of
its contact patch, a rim carried at a steady velocity feeling no force, a
restart from a checkpoint the same as the run, and its tread drawn from the
log as in the run */

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

#include <H5Cpp.h>
#include <json/json.h>

#include "ksl/SE3.h"
#include "ksl/screw.h"
#include "shift/config.h"
#include "shift/core/context.h"
#include "shift/core/force_module/tire/ring.h"
#include "shift/core/parameter/include.h"
#include "shift/gui/simulation.h"

namespace shift {
namespace test {

class RingTireTest {
public:
  /* a 235/60R15 car tire: the radius and width of its size, its rim's
  flange at 15 in / 2; 220 kPa (32 psi); the vertical stiffness of the Iowa
  and Fiala tires' default */
  static void Configure(shift::core::force_module::tire::RingTire& ring,
                        int around = 32) {
    ring.unloaded_radius = 0.344;
    ring.width = 0.235;
    ring.rim_radius = 0.1905;
    ring.nodes_around = around;
    ring.tread_mass = 6.0;
    ring.pressure = 220000.0;
    ring.vertical_stiffness = 310000.0;
    ring.reference_load = 4000.0;
    /* sidewalls ten times as stiff in shear, along the tread, as radially:
    the tread then flattens rather than shifts as a whole */
    ring.sidewall_stiffness = {1.0, 1.0, 10.0};
  }

  static std::string ExampleModel(const std::string& h5, double time_span) {
    const std::string path =
      (std::filesystem::path(SHIFT_EXAMPLES_DIR) / "vehicle/tire_ring.json")
        .string();
    Json::Value model =
      shift::core::parameter::Include::ReadFile(path, nullptr, nullptr);
    Json::Value& parameters = model["model_parameters"];
    parameters["include_directories"] = Json::Value(Json::arrayValue);
    parameters["include_directories"].append(
      (std::filesystem::path(SHIFT_EXAMPLES_DIR) / "vehicle").string());
    parameters["integrators"][0]["time_span"] = time_span;
    Json::Value logger;
    logger["type"] = "hdf5";
    logger["logfile"] = h5;
    logger["output_interval"] = 0.01;
    parameters["loggers"] = Json::Value(Json::arrayValue);
    parameters["loggers"].append(logger);
    const std::string out = testing::TempDir() + "/tire_ring_model.json";
    std::ofstream file(out);
    file << model;
    return out;
  }
};

TEST(RingTire, TheSidewallsAreFittedToTheVerticalStiffness) {
  shift::core::force_module::tire::RingTire ring;
  RingTireTest::Configure(ring);
  ring.Prepare("test", ksl_vec3(0.0, 0.0, 9.81));
  const double delta = ring.reference_load / ring.vertical_stiffness;
  EXPECT_NEAR(ring.StaticLoad(delta, ring.pressure, ring.get_scale()),
              ring.reference_load, 1e-3 * ring.reference_load);
}

TEST(RingTire, TheLoadRisesSmoothlyWithTheDeflectionAndThePressure) {
  shift::core::force_module::tire::RingTire ring;
  RingTireTest::Configure(ring);
  ring.Prepare("test", ksl_vec3(0.0, 0.0, 9.81));
  const double scale = ring.get_scale();
  /* the secant and tangent stiffnesses positive, the tangent changing
  smoothly (no jump as the patch takes in nodes) */
  std::vector<double> load;
  const double step = 0.002;
  for(int k = 0; k <= 15; k++) {
    load.push_back(ring.StaticLoad(step * k, ring.pressure, scale));
  }
  EXPECT_NEAR(load[0], 0.0, 1e-6);
  double largest = 0.0, worst = 0.0;
  for(int k = 1; k <= 15; k++) {
    const double tangent = (load[size_t(k)] - load[size_t(k - 1)]) / step;
    EXPECT_GT(tangent, 0.0) << k;
    largest = std::max(largest, tangent);
    if(k >= 2) {
      const double before =
        (load[size_t(k - 1)] - load[size_t(k - 2)]) / step;
      worst = std::max(worst, std::fabs(tangent - before));
    }
  }
  EXPECT_LT(worst, 0.3 * largest);
  /* more pressure, a stiffer tire: the tread's tension spreads the
  deflection */
  const double delta = 0.012;
  const double low = ring.StaticLoad(delta, 150000.0, scale);
  const double mid = ring.StaticLoad(delta, 220000.0, scale);
  const double high = ring.StaticLoad(delta, 300000.0, scale);
  EXPECT_LT(low, mid);
  EXPECT_LT(mid, high);
}

/* the patch of a ring of 96 nodes around on flat ground grows with the
deflection, within the chord of the unloaded tread at the deflection,
2 sqrt(2 R delta - delta^2) */
TEST(RingTire, ThePatchGrowsWithinTheChord) {
  shift::core::force_module::tire::RingTire ring;
  RingTireTest::Configure(ring, 96);
  ring.Prepare("test", ksl_vec3(0.0, 0.0, 9.81));
  const double r = ring.unloaded_radius;
  const double spacing = 2.0 * M_PI * r / ring.nodes_around;
  std::vector<double> lengths;
  for(double delta : {0.01, 0.02, 0.03}) {
    std::vector<ksl_vec3_t> nodes;
    ring.StaticLoad(delta, ring.pressure, ring.get_scale(), &nodes);
    double front = 0.0, back = 0.0;
    for(size_t k = 1; k < nodes.size(); k += size_t(ring.nodes_across)) {
      if(nodes[k].z >= r - delta - 1e-9) { // the middle row on the ground
        front = std::max(front, nodes[k].x);
        back = std::min(back, nodes[k].x);
      }
    }
    const double length = front - back;
    const double chord = 2.0 * std::sqrt(2.0 * r * delta - delta * delta);
    EXPECT_LT(length, chord) << delta;
    EXPECT_GT(length, spacing) << delta;
    lengths.push_back(length);
  }
  EXPECT_GT(lengths[1], lengths[0]);
  EXPECT_GT(lengths[2], lengths[1]);
}

/* the rim moving at a steady velocity, rolling, in the air: the tread
follows it with no force on it */
TEST(RingTire, ATreadCarriedAlongFeelsNoForce) {
  shift::core::force_module::tire::RingTire ring;
  RingTireTest::Configure(ring);
  ring.Prepare("test", ksl_vec3(0.0, 0.0, 0.0));
  ksl_SE3_t hub = ksl_SE3_identity();
  const ksl_screw_t velocity = ksl_screw(5.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  ring.Advance(nullptr, 0.0, hub, velocity);
  for(int k = 1; k <= 100; k++) {
    const double t = 0.005 * k;
    hub.t.x = 5.0 * t;
    ring.Advance(nullptr, t, hub, velocity);
  }
  const ksl_coscrew_t load = ring.RimLoad(nullptr, hub, velocity, false);
  EXPECT_LT(std::fabs(load.lin.x) + std::fabs(load.lin.z), 1e-6);
}

/* the example rolling and settling for 0.4 s, restarted at 0.25 s from a
checkpoint: the same log */
TEST(RingTire, ARestartFromACheckpointIsTheSameRun) {
  const std::string full = testing::TempDir() + "/ring_full.h5";
  const std::string again = testing::TempDir() + "/ring_again.h5";
  const auto run = [&](const std::string& h5, bool restart) {
    const std::string path = RingTireTest::ExampleModel(h5, 0.4);
    shift::core::parameter::Origins origins;
    Json::Value model =
      shift::core::parameter::Include::ReadFile(path, nullptr, &origins);
    model["model_parameters"]["loggers"][0]["checkpoint"] = true;
    model["model_parameters"]["loggers"][0]["checkpoint_rate"] = 8.0;
    shift::core::Context context;
    if(restart) {
      context.set_restart(full, 0.25);
    }
    context.LoadJSON(model, path, &origins);
    context.Simulate();
  };
  run(full, false);
  run(again, true);
  const auto read = [](const std::string& h5, const std::string& name) {
    H5::H5File file(h5, H5F_ACC_RDONLY);
    H5::DataSet dataset = file.openDataSet(name);
    std::vector<float> values(size_t(dataset.getSpace().getSimpleExtentNpoints()));
    dataset.read(values.data(), H5::PredType::NATIVE_FLOAT);
    return values;
  };
  const std::string nodes = "/tire/tire__tire/displacement";
  const std::string load = "/force_modules/tire__tire/normal_force";
  const auto a = read(full, nodes), b = read(again, nodes);
  ASSERT_FALSE(a.empty());
  EXPECT_EQ(a, b);
  EXPECT_EQ(read(full, load), read(again, load));
  std::filesystem::remove(full);
  std::filesystem::remove(again);
}

/* the tread drawn as the run left it and as its log plays it back */
TEST(RingTire, TheTreadIsDrawnTheSameFromTheLog) {
  const std::string h5 = testing::TempDir() + "/ring_drawn.h5";
  const std::string path = RingTireTest::ExampleModel(h5, 0.3);
  std::vector<shift::gui::FlexUpdate> run, played;
  {
    shift::gui::Simulation simulation;
    simulation.Load(path);
    ASSERT_TRUE(simulation.get_error().empty()) << simulation.get_error();
    simulation.Run();
    while(simulation.is_computing()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_TRUE(simulation.get_error().empty()) << simulation.get_error();
    simulation.ShowTime(0.3);
    simulation.TakeFlexUpdates(run, true);
  }
  shift::gui::Simulation log;
  log.Load(h5);
  ASSERT_TRUE(log.has_results());
  log.ShowTime(0.3);
  log.TakeFlexUpdates(played, true);
  ASSERT_EQ(run.size(), 1u);
  ASSERT_EQ(played.size(), 1u);
  ASSERT_EQ(run[0].coefficients.size(), played[0].coefficients.size());
  double most = 0.0, apart = 0.0;
  for(size_t c = 0; c < run[0].coefficients.size(); c++) {
    most = std::max(most, double(std::fabs(run[0].coefficients[c])));
    apart = std::max(apart, double(std::fabs(run[0].coefficients[c] -
                                             played[0].coefficients[c])));
  }
  EXPECT_GT(most, 1e-4); // the patch flattened
  EXPECT_LT(apart, 1e-5);
  std::filesystem::remove(h5);
  std::filesystem::remove(path);
}

} // namespace test
} // namespace shift
