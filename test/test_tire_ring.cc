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
#include <stdexcept>
#include <exception>
#include <cfenv>
#include <csignal>
#include <cstring>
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
#include "shift/core/force_module/tire/base.h"
#include "shift/core/context.h"
#include "shift/core/fea/trap_suspension.h"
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

  /* the ring, its rim held in the air, no gravity, plucked into its n-th
  shape (radial amplitude a, m; inextensible for n > 0) and let go for
  duration (s): the frequency (Hz) and the damping ratio of the motion of
  that shape, from its first peaks (0, 0 without three), and the largest
  share of a it reached */
  static void Pluck(shift::core::force_module::tire::RingTire& ring, int n,
                    double a, double duration, double& frequency,
                    double& ratio, double& most) {
    ring.Prepare("test", ksl_vec3(0.0, 0.0, 0.0));
    const int around = ring.nodes_around, across = ring.nodes_across;
    std::vector<double> d(size_t(3 * around * across), 0.0);
    for(int i = 0; i < around; i++) {
      const double phi = 2.0 * M_PI * i / around;
      for(int j = 0; j < across; j++) {
        const size_t k = size_t(3 * (across * i + j));
        /* inextensible for n > 0: the tangential move v = -w / n
        integrated, so that the tread is not stretched */
        const double w = a * std::cos(n * phi),
                     v = n > 0 ? -a * std::sin(n * phi) / n : 0.0;
        d[k] = w * std::cos(phi) - v * std::sin(phi);
        d[k + 2] = w * std::sin(phi) + v * std::cos(phi);
      }
    }
    const ksl_SE3_t hub = ksl_SE3_identity();
    const ksl_screw_t still = ksl_screw(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    ring.PlaceDisplaced(hub, 0.0, d);
    const double dt = 2e-4;
    std::vector<double> y;
    for(int s = 0; s <= int(std::lround(duration / dt)); s++) {
      if(s > 0) {
        ring.Advance(nullptr, dt * s, hub, still);
      }
      const auto& u = ring.get_displacements();
      double sum = 0.0;
      for(int i = 0; i < around; i++) {
        const double phi = 2.0 * M_PI * i / around;
        for(int j = 0; j < across; j++) {
          const size_t k = size_t(3 * (across * i + j));
          sum += std::cos(n * phi) *
                 (u[k] * std::cos(phi) + u[k + 2] * std::sin(phi));
        }
      }
      y.push_back(sum / (a * around * across * (n == 0 ? 1.0 : 0.5)));
    }
    /* the peaks of |y| (both signs: half periods), interpolated */
    std::vector<double> times, heights;
    for(size_t s = 1; s + 1 < y.size() && times.size() < 7; s++) {
      const double l = std::fabs(y[s - 1]), c = std::fabs(y[s]),
                   r = std::fabs(y[s + 1]);
      if(c > l && c >= r && c > 1e-3) {
        const double den = l - 2.0 * c + r;
        const double off = den != 0.0 ? 0.5 * (l - r) / den : 0.0;
        times.push_back(dt * (double(s) + off));
        heights.push_back(c - 0.25 * (l - r) * off);
      }
    }
    most = 0.0;
    for(double v : y) {
      most = std::max(most, std::fabs(v));
    }
    frequency = ratio = 0.0;
    if(times.size() < 3) {
      return;
    }
    const size_t last = times.size() - 1;
    const double half = (times[last] - times[0]) / double(last);
    frequency = 0.5 / half;
    const double decrement = std::log(heights[0] / heights[last]) /
                             (0.5 * double(last));
    ratio = decrement / std::sqrt(4.0 * M_PI * M_PI + decrement * decrement);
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

/* the tread drawn as the run left it and as its log plays it back, at its
end and halfway, where the run's last step is long past the knot shown and
the wheel has turned since: the nodes drawn are those of the knot */
TEST(RingTire, TheTreadIsDrawnTheSameFromTheLog) {
  const std::string h5 = testing::TempDir() + "/ring_drawn.h5";
  const std::string path = RingTireTest::ExampleModel(h5, 0.3);
  const double times[2] = {0.15, 0.3};
  std::vector<shift::gui::FlexUpdate> run[2], played[2];
  {
    shift::gui::Simulation simulation;
    simulation.Load(path);
    ASSERT_TRUE(simulation.get_error().empty()) << simulation.get_error();
    simulation.Run();
    while(simulation.is_computing()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_TRUE(simulation.get_error().empty()) << simulation.get_error();
    for(int s = 0; s < 2; s++) {
      simulation.ShowTime(times[s]);
      simulation.TakeFlexUpdates(run[s], true);
    }
  }
  shift::gui::Simulation log;
  log.Load(h5);
  ASSERT_TRUE(log.has_results());
  for(int s = 0; s < 2; s++) {
    log.ShowTime(times[s]);
    log.TakeFlexUpdates(played[s], true);
    ASSERT_EQ(run[s].size(), 1u);
    ASSERT_EQ(played[s].size(), 1u);
    const auto& a = run[s][0].coefficients;
    const auto& b = played[s][0].coefficients;
    ASSERT_EQ(a.size(), b.size());
    double most = 0.0, apart = 0.0;
    for(size_t c = 0; c < a.size(); c++) {
      most = std::max(most, double(std::fabs(a[c])));
      apart = std::max(apart, double(std::fabs(a[c] - b[c])));
    }
    EXPECT_GT(most, 1e-4) << "t = " << times[s]; // the patch flattened
    EXPECT_LT(apart, 1e-5) << "t = " << times[s];
  }
  std::filesystem::remove(h5);
  std::filesystem::remove(path);
}

/* the free ring, its rim held, plucked into a shape and let go: at 0 bar,
where only the structure holds the tread, its motion never grows past the
pluck, even at substeps far longer than the stable explicit step of the
tread's stiffness (1e-4 s); with the default substep each shape keeps the
frequency of a run at a quarter of it within 2 %, the n = 1 shape (the
tread on its sidewalls, the rim's own motion) decays at the sidewalls'
damping_ratio within 0.003 (the two-stage substeps add next to none of
their own) and every shape decays as at a quarter of the substep, and the
n = 1 to 4 shapes at 2.1 bar are near those
measured of a 225/55R17 tire (Simon, Ripamonti, Corradi, La Paglia and Baro,
"A theoretical model for investigating the structural dynamics of a
rolling tyre", ASME J. Comput. Nonlinear Dynam., manuscript CND-21-1323,
2021, Table 3: 78.7, 100.3, 121.4 and 145.5 Hz) */
TEST(RingTire, APluckedTreadDecaysAtItsFrequency) {
  const auto make = [](double p) {
    shift::core::force_module::tire::RingTire ring;
    RingTireTest::Configure(ring, 64);
    ring.rim_radius = 0.233;
    ring.reference_pressure = 220000.0;
    ring.pressure = p;
    return ring;
  };
  double f, z, most;
  for(int n : {0, 2}) {
    auto ring = make(0.0);
    ring.substep = 1e-4;
    RingTireTest::Pluck(ring, n, n == 0 ? 1e-4 : 0.002, 0.15, f, z, most);
    EXPECT_LE(most, 1.0 + 1e-9) << "n = " << n;
  }
  for(int n : {1, 3}) {
    auto ring = make(0.0);
    RingTireTest::Pluck(ring, n, 0.002, 0.15, f, z, most);
    auto fine = make(0.0);
    fine.substep = 0.25 * ring.get_substep();
    double f_fine, z_fine, most_fine;
    RingTireTest::Pluck(fine, n, 0.002, 0.15, f_fine, z_fine, most_fine);
    EXPECT_NEAR(f, f_fine, 0.02 * f_fine) << "n = " << n;
    EXPECT_LE(most, 1.0 + 1e-9) << "n = " << n;
    EXPECT_NEAR(z, z_fine, 0.003) << "n = " << n;
    if(n == 1) {
      EXPECT_NEAR(z, ring.damping_ratio, 0.003);
    }
  }
  const double measured[4] = {78.7, 100.3, 121.4, 145.5};
  for(int n = 1; n <= 4; n++) {
    auto ring = make(210000.0);
    RingTireTest::Pluck(ring, n, 0.002, 0.08, f, z, most);
    EXPECT_NEAR(f, measured[n - 1], 0.15 * measured[n - 1]) << "n = " << n;
  }
}

/* a flat tire (0 bar) pressed on flat ground 1 cm past its rim: the rim's
cylinder holds the tread outside it, as it is drawn, within the tread's
squeeze between the ground and the rim; without it the tread goes inside */
TEST(RingTire, TheTreadStaysOutsideTheRim) {
  const auto inside = [](double stiffness) {
    shift::core::force_module::tire::RingTire ring;
    RingTireTest::Configure(ring);
    ring.rim_radius = 0.233;
    ring.reference_pressure = 220000.0;
    ring.pressure = 0.0;
    ring.contact.tread_rim_stiffness = stiffness;
    ring.Prepare("test", ksl_vec3(0.0, 0.0, 9.81));
    std::vector<ksl_vec3_t> nodes;
    ring.StaticLoad(ring.unloaded_radius - ring.rim_radius + 0.01, 0.0,
                    ring.get_scale(), &nodes);
    double closest = 1e9;
    for(const ksl_vec3_t& x : nodes) {
      closest = std::min(closest, std::hypot(x.x, x.z));
    }
    return ring.rim_radius - closest;
  };
  EXPECT_LT(inside(1e7), 0.0015);
  EXPECT_GT(inside(0.0), 0.005);
}

/* the cyclic block tridiagonal solve of the substeps: a diagonally
dominant system of 3 x 3 and 2 x 2 blocks, its residual at rounding */
TEST(RingTire, TheCyclicBlockSolveSolves) {
  for(int b : {2, 3, 4}) {
    const int n = 7;
    std::vector<double> a(size_t(n * b * b)), next(size_t(n * b * b)),
      r(size_t(n * b)), work;
    unsigned seed = 12345;
    const auto random = [&]() {
      seed = seed * 1103515245u + 12345u;
      return double((seed >> 8) & 0xffff) / 65535.0 - 0.5;
    };
    for(int i = 0; i < n; i++) {
      for(int k = 0; k < b; k++) {
        /* the diagonal blocks not symmetric (the friction's change with
        the depth) */
        for(int q = 0; q < b; q++) {
          a[size_t(i * b * b + k * b + q)] = random() + (k == q ? 8.0 : 0.0);
        }
        for(int q = 0; q < b; q++) {
          next[size_t(i * b * b + k * b + q)] = random();
        }
        r[size_t(i * b + k)] = random();
      }
    }
    const std::vector<double> a0 = a, r0 = r;
    shift::core::force_module::tire::RingTire::SolveCyclic(n, b, a, next, r,
                                                           work);
    for(int i = 0; i < n; i++) {
      const int up = (i + 1) % n, down = (i + n - 1) % n;
      for(int k = 0; k < b; k++) {
        double sum = 0.0;
        for(int q = 0; q < b; q++) {
          sum += a0[size_t(i * b * b + k * b + q)] * r[size_t(i * b + q)] +
                 next[size_t(i * b * b + k * b + q)] * r[size_t(up * b + q)] +
                 next[size_t(down * b * b + q * b + k)] *
                   r[size_t(down * b + q)];
        }
        EXPECT_NEAR(sum, r0[size_t(i * b + k)], 1e-12)
          << "b " << b << " block " << i << " row " << k;
      }
    }
  }
}

/* the four tires of the example car evaluated at once on four threads, as
one at a time: the same states, bit for bit, at every output (Fiala tires,
then ring tires) */
/* a flat tire (0 bar) on a quarter car of 400 kg: dropped on flat ground
at 6 m/s, and started with the tread 9 cm under the ground, its rim clear:
no node goes inside the rim by more than 1 mm (the rim's cylinder and the
ground taken implicitly in the substeps, the nodes started under the ground
placed on it) */
TEST(RingTire, ADroppedFlatTireStaysOutsideTheRim) {
  const auto inside = [](double height, double speed) {
    Json::Value model;
    Json::Reader().parse(R"({
      "model_parameters": {
        "version": "0.2",
        "units": {"angle": "radians", "length": "meters",
                  "mass": "kilograms", "time": "seconds"},
        "gravity": [0.0, 0.0, 9.81],
        "solvers": [{"type": "rnca"}],
        "integrators": [{"type": "ode113", "time_span": 0.1,
                         "time_step": 0.005, "relative_error": 1e-4,
                         "absolute_error": 1e-4}]},
      "assemblies": [{
        "name": "drop",
        "bodies": [
          {"name": "car", "center_of_mass": [0.0, 0.0, 0.0],
           "inertia": {"mass": 400.0, "Ixx": 10.0, "Iyy": 10.0,
                       "Izz": 10.0, "Ixy": 0.0, "Iyz": 0.0, "Izx": 0.0}},
          {"name": "wheel", "center_of_mass": [0.0, 0.0, 0.0],
           "inertia": {"mass": 20.1, "Ixx": 0.578, "Iyy": 0.931,
                       "Izz": 0.578, "Ixy": 0.0, "Iyz": 0.0,
                       "Izx": 0.0}}],
        "joints": [
          {"name": "fall", "type": "prismatic",
           "parent": [["fixed"], "origin"], "child": [["car"], "origin"],
           "axis": [0, 0, 1]},
          {"name": "axle", "type": "revolute",
           "parent": [["car"], "origin"], "child": [["wheel"], "origin"],
           "axis": [0, 1, 0]}],
        "force_modules": [{
          "type": "tire", "name": "tire", "tire_type": "ring",
          "wheel_body": "wheel",
          "ring": {"unloaded_radius": 0.344, "width": 0.186,
                   "rim_radius": 0.233, "tread_mass": 6.0, "pressure": 0.0,
                   "reference_pressure": 220000.0,
                   "vertical_stiffness": 250000.0,
                   "structural_stiffness": 33800.0,
                   "reference_load": 4000.0}}]}]})",
                         model);
    Json::Value& fall = model["assemblies"][0]["joints"][0];
    fall["initial_displacement"] = -height;
    fall["initial_velocity"] = speed;
    shift::core::Context context;
    context.LoadJSON(model, "drop.json", nullptr);
    const shift::core::force_module::tire::RingTire* ring = nullptr;
    for(auto module : context.get_active_force_modules()) {
      if(auto tire =
           dynamic_cast<shift::core::force_module::tire::Base*>(module)) {
        ring = tire->get_ring();
      }
    }
    EXPECT_NE(ring, nullptr);
    double closest = 1e9;
    context.set_state_observer([&](double, const std::vector<double>&) {
      const std::vector<double>& d = ring->get_displacements();
      const int n = ring->nodes_around, m = ring->nodes_across;
      for(int k = 0; k < n * m && size_t(3 * k + 2) < d.size(); k++) {
        const double phi = 2.0 * M_PI * double(k / m) / double(n);
        closest = std::min(
          closest,
          std::hypot(ring->unloaded_radius * std::cos(phi) + d[size_t(3 * k)],
                     ring->unloaded_radius * std::sin(phi) +
                       d[size_t(3 * k + 2)]));
      }
    });
    context.Simulate();
    return 0.233 - closest;
  };
  EXPECT_LT(inside(0.35, 6.0), 1e-3);
  EXPECT_LT(inside(0.25, 0.0), 1e-3);
}

/* a wheel on a ring tire spinning free in space (no gravity, no ground),
started with a small tumble and with no damping in the sidewalls: it keeps
its spin about its axle, as a conserved system must. With the air's push
along the axle on the tread's tilted panels (the sidewalls' and the rim's)
taken on the open tread band, the tread rocked on its rim, gained energy,
and the wheel tumbled within 0.3 s */
TEST(RingTire, AFreeSpinningWheelKeepsItsAxle) {
  Json::Value model;
  Json::Reader().parse(R"({
    "model_parameters": {
      "version": "0.2",
      "units": {"angle": "radians", "length": "meters",
                "mass": "kilograms", "time": "seconds"},
      "gravity": [0.0, 0.0, 0.0],
      "solvers": [{"type": "rnca"}],
      "integrators": [{"type": "ode113", "time_span": 0.4,
                       "time_step": 0.005, "relative_error": 1e-4,
                       "absolute_error": 1e-4}]},
    "assemblies": [{
      "name": "spin",
      "bodies": [{"name": "wheel", "center_of_mass": [0.0, 0.0, 0.0],
                  "inertia": {"mass": 20.1, "Ixx": 0.578, "Iyy": 0.931,
                              "Izz": 0.578, "Ixy": 0.0, "Iyz": 0.0,
                              "Izx": 0.0}}],
      "joints": [{"name": "free", "type": "float",
                  "parent": [["fixed"], "origin"],
                  "child": [["wheel"], "origin"],
                  "initial_displacement": {"T": [0.0, 0.0, -3.0]},
                  "initial_velocity": [0.0, 0.0, 0.0, 1.0, -75.0, 0.5]}],
      "force_modules": [{
        "type": "tire", "name": "tire", "tire_type": "ring",
        "wheel_body": "wheel",
        "ring": {"unloaded_radius": 0.314, "width": 0.205,
                 "rim_radius": 0.19, "tread_mass": 5.0,
                 "pressure": 200000.0, "vertical_stiffness": 180000.0,
                 "structural_stiffness": 24000.0, "reference_load": 3000.0,
                 "damping_ratio": 0.0}}]}]})",
                       model);
  std::vector<double> last;
  shift::core::Context context;
  context.set_state_observer(
    [&](double, const std::vector<double>& y) { last = y; });
  context.LoadJSON(model, "spin.json", nullptr);
  context.Simulate();
  ASSERT_EQ(last.size(), size_t(13));
  /* the angular velocity in the wheel's frame, the last three of dq */
  const double wx = last[10], wy = last[11], wz = last[12];
  EXPECT_NEAR(wy, -75.0, 1.0);
  EXPECT_LT(std::hypot(wx, wz), 3.0);
}

TEST(TireThreads, FourTiresOnThreadsAreTheSameRunAsOneAtATime) {
  const std::string path =
    (std::filesystem::path(SHIFT_EXAMPLES_DIR) / "vehicle/vehicle.json")
      .string();
  const auto run = [&](bool ring, int threads, std::vector<size_t>& groups) {
    Json::Value model =
      shift::core::parameter::Include::ReadFile(path, nullptr, nullptr);
    Json::Value& parameters = model["model_parameters"];
    parameters["loggers"] = Json::Value(Json::arrayValue);
    parameters["integrators"][0]["time_span"] = ring ? 0.1 : 0.3;
    for(Json::Value& assembly : model["assemblies"]) {
      for(Json::Value& module : assembly["force_modules"]) {
        if(module["type"].asString() != "tire" || !ring) {
          continue;
        }
        module["tire_type"] = "ring";
        Json::Value& block = module["ring"];
        block["unloaded_radius"] = 0.344;
        block["width"] = 0.186;
        block["rim_radius"] = 0.233;
        block["tread_mass"] = 6.0;
        block["pressure"] = 220000.0;
        block["vertical_stiffness"] = 250000.0;
        block["structural_stiffness"] = 33800.0;
        block["reference_load"] = 4000.0;
      }
    }
    shift::core::Context::set_tire_threads(threads);
    std::vector<double> states;
    shift::core::Context context;
    context.set_state_observer(
      [&](double, const std::vector<double>& y) {
        states.insert(states.end(), y.begin(), y.end());
      });
    try {
      context.LoadJSON(model, path, nullptr);
      context.Simulate();
    } catch(...) {
      shift::core::Context::set_tire_threads(0);
      throw;
    }
    shift::core::Context::set_tire_threads(0);
    groups = context.GetTireGroupSizes();
    return states;
  };
  for(bool ring : {false, true}) {
    std::vector<size_t> groups;
    const std::vector<double> serial = run(ring, 1, groups);
    const std::vector<double> parallel = run(ring, 4, groups);
    ASSERT_EQ(groups, std::vector<size_t>({4})) << (ring ? "ring" : "fiala");
    ASSERT_GT(serial.size(), 100u);
    ASSERT_EQ(serial.size(), parallel.size());
    for(size_t k = 0; k < serial.size(); k++) {
      ASSERT_EQ(std::memcmp(&serial[k], &parallel[k], sizeof(double)), 0)
        << (ring ? "ring" : "fiala") << " state " << k;
    }
  }
}

/* a division by zero on a worker of an OpenMP region that takes the traps
of the thread that started it (as the tires evaluated at once do) traps,
throws on the worker from shift-cli's kind of handler, and is handed back;
the workers' own traps are as they were after it */
#if defined(SHIFT_FP_TRAP) && defined(__linux__)
static void ThrowOnSigfpe(int) {
  feenableexcept(FE_DIVBYZERO);
  throw std::runtime_error("division by zero");
}

TEST(TireThreads, ADivisionByZeroOnAWorkerTraps) {
  struct sigaction action = {}, previous = {};
  action.sa_handler = ThrowOnSigfpe;
  sigemptyset(&action.sa_mask);
  action.sa_flags = SA_NODEFER;
  sigaction(SIGFPE, &action, &previous);
  const int before = fegetexcept();
  feenableexcept(FE_DIVBYZERO);
  const int traps = shift::core::fea::FloatingPointTraps::Current();
  constexpr int kCount = 4;
  std::vector<std::exception_ptr> failures(static_cast<size_t>(kCount));
  std::vector<int> after(static_cast<size_t>(kCount), -1);
  std::vector<double> quotients(static_cast<size_t>(kCount), 0.0);
#pragma omp parallel for schedule(static, 1) num_threads(kCount)
  for(int k = 0; k < kCount; k++) {
    const int own = fegetexcept();
    try {
      const shift::core::fea::FloatingPointTraps trapping(traps);
      volatile double zero = 0.0;
      quotients[size_t(k)] = 1.0 / zero;
    } catch(...) {
      failures[size_t(k)] = std::current_exception();
    }
    after[size_t(k)] = fegetexcept() == own ? 1 : 0;
  }
  sigaction(SIGFPE, &previous, nullptr);
  fedisableexcept(FE_ALL_EXCEPT);
  feclearexcept(FE_ALL_EXCEPT);
  feenableexcept(before);
  for(int k = 0; k < kCount; k++) {
    EXPECT_TRUE(failures[size_t(k)]) << "worker " << k;
    EXPECT_EQ(quotients[size_t(k)], 0.0) << "worker " << k;
    EXPECT_EQ(after[size_t(k)], 1) << "worker " << k;
  }
}
#endif

} // namespace test
} // namespace shift
