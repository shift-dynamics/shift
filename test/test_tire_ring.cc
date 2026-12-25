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
  /* a 235/60R15 car tire: the radius of its size, the width of its
  footprint and its rim's flange at 15 in / 2; 220 kPa (32 psi); its
  vertical stiffness Rhyne's correlation (see
  ItsFootprintsAndStiffnessFollowTheMeasuredTire), 25.5 kg/mm, 3.45 of them
  the structure's */
  static void Configure(shift::core::force_module::tire::RingTire& ring,
                        int around = 32) {
    ring.unloaded_radius = 0.344;
    ring.width = 0.186;
    ring.rim_radius = 0.1905;
    ring.nodes_around = around;
    ring.tread_mass = 6.0;
    ring.pressure = 220000.0;
    ring.vertical_stiffness = 250000.0;
    ring.structural_stiffness = 33800.0;
    ring.reference_load = 4000.0;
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
  /* the structure's part at zero pressure */
  EXPECT_NEAR(ring.StaticLoad(delta, 0.0, ring.get_scale()),
              ring.structural_stiffness * delta,
              1e-3 * ring.structural_stiffness * delta);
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

/* the length of a tire's contact patch on the plane of a ring at delta:
the longest of its rows', between where they cross the plane */
static double PatchLength(const shift::core::force_module::tire::RingTire& ring,
                          const std::vector<ksl_vec3_t>& nodes, double delta) {
  const size_t m = size_t(ring.nodes_across), n = size_t(ring.nodes_around);
  const double plane = ring.unloaded_radius - delta;
  double length = 0.0;
  for(size_t j = 0; j < m; j++) {
    double front = 0.0, back = 0.0;
    for(size_t i = 0; i < n; i++) {
      const ksl_vec3_t& a = nodes[i * m + j];
      const ksl_vec3_t& b = nodes[((i + 1) % n) * m + j];
      const double da = a.z - plane, db = b.z - plane;
      if((da > 0.0) != (db > 0.0)) {
        const double x = a.x + (b.x - a.x) * da / (da - db);
        front = std::max(front, x);
        back = std::min(back, x);
      }
    }
    length = std::max(length, front - back);
  }
  return length;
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
    const double length = PatchLength(ring, nodes, delta);
    const double chord = 2.0 * std::sqrt(2.0 * r * delta - delta * delta);
    EXPECT_LT(length, chord) << delta;
    EXPECT_GT(length, spacing) << delta;
    lengths.push_back(length);
  }
  EXPECT_GT(lengths[1], lengths[0]);
  EXPECT_GT(lengths[2], lengths[1]);
}

/* a P205/60R16 tire on a 16x6.0 rim (Gent and Walter, eds., The Pneumatic
Tire, NHTSA DOT HS 810 561, 2006, figure 15.4: its footprints at 3.1, 2.1
and 1.1 bar and 44 and 78 % of its 615 kg maximum load), its vertical
stiffness Rhyne's correlation over 50 tires (ibid., chapter 5, equations 4
to 6): K_z = 0.00028 P sqrt(W OD) + 3.45 kg/mm, P in kPa, the footprint
width W = (-0.004 AR + 1.03) S_N and the outside diameter OD in mm, the
structure's 3.45 kg/mm at zero pressure. Fitted at 2.1 bar and 78 %, the
tire's deflection follows the correlation at the other pressures and loads,
and its patch the footprints' lengths, measured from the figure as their
length over their width (0.585, 0.798; 0.722, 0.895; 1.056, 1.141) times W.
Both within 25 %: the figure's footprints include the grooves' edges, the
correlation scatters by about 1.5 kg/mm, and the 3.1 bar stiffness is past
its data. */
TEST(RingTire, ItsFootprintsAndStiffnessFollowTheMeasuredTire) {
  const double kg = 9.81, footprint = (-0.004 * 60.0 + 1.03) * 205.0; // mm
  const double diameter = 16.0 * 25.4 + 2.0 * 0.60 * 205.0;          // mm
  const auto rhyne = [&](double p) { // N/m at p Pa
    return (0.00028 * p / 1000.0 * std::sqrt(footprint * diameter) + 3.45) *
           kg * 1000.0;
  };
  const double pressures[3] = {310000.0, 210000.0, 110000.0};
  const double loads[2] = {0.44 * 615.0 * kg, 0.78 * 615.0 * kg};
  const double measured[3][2] = {
    {0.585, 0.798}, {0.722, 0.895}, {1.056, 1.141}};
  shift::core::force_module::tire::RingTire ring;
  ring.unloaded_radius = 0.5e-3 * diameter;
  ring.width = 1e-3 * footprint;
  ring.rim_radius = 8.0 * 0.0254;
  ring.nodes_around = 96;
  ring.tread_mass = 5.0;
  ring.pressure = 210000.0;
  ring.vertical_stiffness = rhyne(ring.pressure);
  ring.structural_stiffness = 3.45 * kg * 1000.0;
  ring.reference_load = loads[1];
  ring.Prepare("test", ksl_vec3(0.0, 0.0, 9.81));
  const double scale = ring.get_scale();
  for(int i = 0; i < 3; i++) {
    for(int j = 0; j < 2; j++) {
      /* the deflection that carries the load */
      double low = 0.0, high = 0.06;
      for(int k = 0; k < 30; k++) {
        const double mid = 0.5 * (low + high);
        (ring.StaticLoad(mid, pressures[i], scale) < loads[j] ? low : high) =
          mid;
      }
      const double delta = 0.5 * (low + high);
      std::vector<ksl_vec3_t> nodes;
      ring.StaticLoad(delta, pressures[i], scale, &nodes);
      const double expected = loads[j] / rhyne(pressures[i]);
      EXPECT_NEAR(delta, expected, 0.25 * expected) << pressures[i];
      const double length = measured[i][j] * ring.width;
      EXPECT_NEAR(PatchLength(ring, nodes, delta), length, 0.25 * length)
        << pressures[i] << " " << loads[j];
    }
  }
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

/* the example's tire on the ground: the forces of an evaluation are a
function of its time and state alone, bit for bit the same when evaluated
again, after another state between, smooth in the state (the change of
the tire's load with a move of the wheel up or down linear in it) and
continuous in time where the count of the nodes' substeps changes */
TEST(RingTire, TheSameEvaluationGivesTheSameForces) {
  const std::string h5 = testing::TempDir() + "/ring_same.h5";
  const std::string path = RingTireTest::ExampleModel(h5, 0.2);
  shift::core::Context context;
  context.LoadJSON(path);
  context.Simulate();
  const unsigned int q_count = context.get_q_count();
  const std::vector<double> y = context.get_q();
  const double start = context.get_force_time(); // the accepted step
  const double t = start + 2.5e-4;
  const auto forces_at = [&](const std::vector<double>& state, double at) {
    std::vector<double> dy(state.size(), 0.0);
    context.UpdateDHVA(state.data(), state.data() + q_count);
    context.SetForces(at, state, dy);
    std::vector<double> loads;
    for(const ksl_coscrew_t& load : context.get_body_loads()) {
      loads.insert(loads.end(), load.at, load.at + 6);
    }
    return loads;
  };
  const auto forces = [&](const std::vector<double>& state) {
    return forces_at(state, t);
  };
  /* the wheel's height, the third of its joints' coordinates (C) */
  const auto moved = [&](double by) {
    std::vector<double> state = y;
    state[2] += by;
    return state;
  };
  const std::vector<double> first = forces(y);
  EXPECT_EQ(forces(y), first);
  forces(moved(1e-4));
  EXPECT_EQ(forces(y), first);
  std::vector<std::vector<double>> change;
  for(double by : {1e-7, 1e-6, 1e-5}) {
    const std::vector<double> f = forces(moved(by));
    std::vector<double> d(f.size());
    for(size_t c = 0; c < f.size(); c++) {
      d[c] = f[c] - first[c];
    }
    change.push_back(d);
  }
  for(size_t k = 1; k < change.size(); k++) {
    double size = 0.0, off = 0.0;
    for(size_t c = 0; c < first.size(); c++) {
      size = std::max(size, std::fabs(change[k][c]));
      off = std::max(off, std::fabs(change[k][c] - 10.0 * change[k - 1][c]));
    }
    EXPECT_GT(size, 0.0) << k;
    EXPECT_LT(off, 0.02 * size) << k;
  }
  /* about the time of two whole substeps from the accepted step, 1e-9 s
  either side changes the loads by about 1e-9 s of their rate, not by a
  jump: a thousandth of their change 1e-6 s either side */
  const double boundary = start + 2.0e-4;
  const auto apart = [&](double by) {
    const std::vector<double> before = forces_at(y, boundary - by);
    const std::vector<double> after = forces_at(y, boundary + by);
    double most = 0.0;
    for(size_t c = 0; c < before.size(); c++) {
      most = std::max(most, std::fabs(after[c] - before[c]));
    }
    return most;
  };
  const double near = apart(1e-9), far = apart(1e-6);
  EXPECT_GT(far, 0.0);
  EXPECT_LT(near, 0.01 * far);
  std::filesystem::remove(h5);
  std::filesystem::remove(path);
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
