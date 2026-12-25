/* The real-time tire (force_module::tire::Iowa): the forces against the
expressions of the model, and the contact by slices of the wheel on flat
ground, on a slope and on a step smaller than the contact patch */

#include <gtest/gtest.h>
#include <tiffio.h>

#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <sstream>
#include <string>
#include <vector>

#include "ksl/coscrew.h"
#include "shift/config.h"
#include "shift/core/context.h"
#include "shift/core/controller/rally_driver.h"
#include "shift/core/force_module/tire/base.h"
#include "shift/core/force_module/tire/bekker_wong.h"
#include "shift/core/force_module/tire/fiala.h"
#include "shift/core/force_module/tire/iowa.h"
#include "shift/core/joint/base.h"
#include "shift/core/sensor/tire_sound.h"

static void Configure(shift::core::force_module::tire::Iowa& tire) {
  tire.unloaded_radius = 0.3;
  tire.vertical_stiffness = 2e5;
  tire.vertical_damping = 1000.0;
  tire.friction_coefficient = 0.8;
  tire.rolling_resistance = 0.02;
  tire.cornering_stiffness = 5e4;
  tire.aligning_coefficient = 0.03;
}

/* a wheel 1 cm into the ground, at the speed v, 4 kN of load at rest; the
spin gives the slip: negative rolling forward */
static shift::core::force_module::tire::Contact Rolling(double v_x, double v_y, double slip) {
  shift::core::force_module::tire::Contact c;
  c.in_contact = true;
  c.depth = 0.02;
  c.hub_velocity_w = {{v_x, v_y, 0.0}};
  c.vx = v_x;
  c.omega = -v_x * (1.0 + slip) / (0.3 - 0.02);
  c.spin_axis_w = {{0.0, 1.0, 0.0}};
  c.hub_w = {{0.0, 0.0, -0.28}};
  return c;
}

static ksl_coscrew_t Force(shift::core::force_module::tire::Iowa& tire, const shift::core::force_module::tire::Contact& contact) {
  ksl_coscrew_t force;
  tire.Evaluate(contact, nullptr, nullptr, &force);
  return force;
}

TEST(IowaTire, TheLoadIsASpringAndADamperThatDoNotPull) {
  shift::core::force_module::tire::Iowa tire;
  Configure(tire);
  shift::core::force_module::tire::Contact c = Rolling(0.0, 0.0, 0.0);
  EXPECT_NEAR(Force(tire, c).lin.z, -4000.0, 1e-9); // z down: up on the wheel
  c.hub_velocity_w.z = 1.0; // moving into the ground
  EXPECT_NEAR(Force(tire, c).lin.z, -5000.0, 1e-9);
  c.hub_velocity_w.z = -10.0; // leaving faster than the spring extends
  const ksl_coscrew_t lifted = Force(tire, c);
  EXPECT_EQ(lifted.lin.z, 0.0);
  EXPECT_EQ(lifted.lin.x, 0.0);
  c.in_contact = false;
  EXPECT_EQ(Force(tire, c).lin.z, 0.0);
}

TEST(IowaTire, TheFrictionRisesToItsPeakAndFallsToItsSlidingValue) {
  shift::core::force_module::tire::Iowa tire;
  Configure(tire);
  EXPECT_EQ(tire.LongitudinalFriction(0.0), 0.0);
  EXPECT_NEAR(tire.LongitudinalFriction(0.1), 0.42, 1e-12);
  EXPECT_NEAR(tire.LongitudinalFriction(0.2), 0.84, 1e-12);
  EXPECT_NEAR(tire.LongitudinalFriction(0.25), 0.84, 1e-12);
  EXPECT_NEAR(tire.LongitudinalFriction(0.375), 0.82, 1e-12);
  EXPECT_NEAR(tire.LongitudinalFriction(0.5), 0.8, 1e-12);
  EXPECT_NEAR(tire.LongitudinalFriction(0.9), 0.8, 1e-12);
}

TEST(IowaTire, DrivingPushesForwardAndBrakingBack) {
  shift::core::force_module::tire::Iowa tire;
  Configure(tire);
  // driving at a slip of 10 %: the rim is 10 % faster than the hub, so the
  // slip is 0.1 / 1.1, faded by |v_p| / (v_e + |v_p|)
  const double v = 20.0, tread = 2.0;
  const double slip = tread / 22.0 * tread / (0.0635 + tread);
  const ksl_coscrew_t drive = Force(tire, Rolling(v, 0.0, 0.1));
  EXPECT_NEAR(tire.get_slip(), slip, 1e-12);
  const double rolling = 0.02 * 4000.0 * v / (0.0635 + v);
  EXPECT_NEAR(drive.lin.x, 4000.0 * 5.0 * 0.84 * slip - rolling, 1e-9);
  // locked: the slip is -1 and the tire slides at its sliding friction
  shift::core::force_module::tire::Contact locked = Rolling(v, 0.0, 0.0);
  locked.omega = 0.0;
  const ksl_coscrew_t sliding = Force(tire, locked);
  EXPECT_NEAR(tire.get_slip(), -1.0 * v / (0.0635 + v), 1e-12);
  EXPECT_NEAR(sliding.lin.x, -0.8 * 4000.0 - rolling, 1e-9);
}

TEST(IowaTire, TheSlipsFadeOutAtRest) {
  shift::core::force_module::tire::Iowa tire;
  Configure(tire);
  Force(tire, Rolling(1e-5, 1e-5, 0.0));
  EXPECT_NEAR(tire.get_slip(), 0.0, 1e-9);
  EXPECT_LT(std::fabs(tire.get_slip_angle()), 1e-6);
  const ksl_coscrew_t rest = Force(tire, Rolling(0.0, 0.0, 0.0));
  EXPECT_EQ(rest.lin.x, 0.0);
  EXPECT_EQ(rest.lin.y, 0.0);
}

TEST(IowaTire, TheLateralForceLeavesWithTheCorneringStiffnessAndSaturates) {
  shift::core::force_module::tire::Iowa tire;
  Configure(tire);
  const double limit = 3200.0, stiffness = 5e4;
  EXPECT_NEAR(tire.LateralForce(1e-5, limit), stiffness * 1e-5, 1e-3);
  const double end = 2.5 * limit / stiffness;
  EXPECT_NEAR(tire.LateralForce(end, limit), limit, 1e-9);
  EXPECT_EQ(tire.LateralForce(2.0 * end, limit), limit);
  // no slope where it reaches the limit, and rising up to it
  EXPECT_NEAR(tire.LateralForce(end * (1.0 - 1e-4), limit), limit, 1e-3);
  double last = 0.0;
  for(double alpha = 0.0; alpha <= end; alpha += end / 100.0) {
    const double force = tire.LateralForce(alpha, limit);
    EXPECT_GE(force, last);
    last = force;
  }
  // it opposes the sideways velocity, y to the right
  EXPECT_LT(Force(tire, Rolling(20.0, 1.0, 0.0)).lin.y, 0.0);
  EXPECT_GT(Force(tire, Rolling(20.0, -1.0, 0.0)).lin.y, 0.0);
}

TEST(IowaTire, TheFrictionEllipseLimitsTheForces) {
  shift::core::force_module::tire::Iowa tire;
  Configure(tire);
  tire.rolling_resistance = 0.0;
  const ksl_coscrew_t f = Force(tire, Rolling(20.0, 3.0, 0.3));
  EXPECT_NEAR(std::hypot(f.lin.x, f.lin.y), 0.8 * 4000.0, 1e-6);
  EXPECT_GT(f.lin.x, 100.0);
  EXPECT_LT(f.lin.y, -100.0);
}

TEST(IowaTire, TheAligningMomentActsBehindTheContact) {
  shift::core::force_module::tire::Iowa tire;
  Configure(tire);
  tire.rolling_resistance = 0.0;
  const ksl_coscrew_t f = Force(tire, Rolling(20.0, 0.5, 0.0));
  // the force acts 3 cm behind the point of contact: x f_y, x = -t
  EXPECT_NEAR(f.ang.z, -0.03 * f.lin.y, 1e-9);
  // camber: the load across the wheel acts behind it the same way
  shift::core::force_module::tire::Contact tilted = Rolling(0.0, 0.0, 0.0);
  const double gamma = 0.1;
  tilted.spin_axis_w = {{0.0, std::cos(gamma), std::sin(gamma)}};
  const ksl_coscrew_t c = Force(tire, tilted);
  const double moment = 0.03 * 4000.0 * std::sin(gamma);
  EXPECT_NEAR(c.ang.z, moment * std::cos(gamma), 1e-9);
  EXPECT_NEAR(c.ang.y, -moment * std::sin(gamma), 1e-9);
}

TEST(IowaTire, TheRollingResistanceActsAtTheHub) {
  shift::core::force_module::tire::Iowa tire;
  Configure(tire);
  tire.aligning_coefficient = 0.0;
  const ksl_coscrew_t f = Force(tire, Rolling(20.0, 0.0, 0.0));
  // a force at the hub, 28 cm above the origin of the w frame, is the same
  // force there with the moment arm x f
  EXPECT_LT(f.lin.x, 0.0);
  EXPECT_NEAR(f.ang.y, -0.28 * f.lin.x, 1e-9);
}

TEST(IowaTire, WhatItRefuses) {
  shift::core::force_module::tire::Iowa tire;
  Configure(tire);
  EXPECT_NO_THROW(tire.Prepare());
  tire.friction_coefficient = 0.0;
  EXPECT_THROW(tire.Prepare(), std::exception);
  Configure(tire);
  tire.segments = -1;
  EXPECT_THROW(tire.Prepare(), std::exception);
}

/* the relaxed slip ratio, the state of a tire with a relaxation length */
static ksl_coscrew_t Relaxed(shift::core::force_module::tire::Iowa& tire, const shift::core::force_module::tire::Contact& contact, double kappa,
                             double* rate) {
  ksl_coscrew_t force;
  tire.Evaluate(contact, &kappa, rate, &force);
  return force;
}

TEST(IowaTire, ARelaxationLengthAddsTheRelaxedSlipAsAState) {
  shift::core::force_module::tire::Iowa tire;
  Configure(tire);
  EXPECT_EQ(tire.get_state_count(), 0u);
  tire.relaxation_length = 0.3;
  EXPECT_EQ(tire.get_state_count(), 1u);
  tire.relaxation_length = -0.1;
  EXPECT_THROW(tire.Prepare(), std::exception);
}

TEST(IowaTire, TheRelaxedSlipLagsTheSlipOfTheTread) {
  // l dk'/dt = -v_p - (|v_x| + v_eps) k', from rest of the state and settled
  shift::core::force_module::tire::Iowa tire;
  Configure(tire);
  tire.relaxation_length = 0.3;
  const shift::core::force_module::tire::Contact c = Rolling(10.0, 0.0, 0.1); // driving: the tread slips back
  const double v_p = c.vx + c.omega * (0.3 - 0.02);
  double rate = 0.0;
  const ksl_coscrew_t start = Relaxed(tire, c, 0.0, &rate);
  EXPECT_NEAR(rate, -v_p / 0.3, 1e-9);
  EXPECT_GT(rate, 0.0);
  EXPECT_NEAR(start.lin.x, -0.02 * 4000.0 * 10.0 / (0.0635 + 10.0), 1e-9);
  const double settled = -v_p / (10.0 + 0.0635);
  const ksl_coscrew_t force = Relaxed(tire, c, settled, &rate);
  EXPECT_NEAR(rate, 0.0, 1e-9);
  EXPECT_EQ(tire.get_slip(), settled);
  EXPECT_NEAR(force.lin.x,
              4000.0 * tire.LongitudinalFriction(settled) -
                0.02 * 4000.0 * 10.0 / (0.0635 + 10.0),
              1e-9);
}

TEST(IowaTire, TheRelaxedSlipIsHeldWithinOne) {
  shift::core::force_module::tire::Iowa tire;
  Configure(tire);
  tire.relaxation_length = 0.3;
  const shift::core::force_module::tire::Contact spinning = Rolling(1.0, 0.0, 5.0);
  double rate = 0.0;
  Relaxed(tire, spinning, 1.0, &rate);
  EXPECT_EQ(rate, 0.0);
  Relaxed(tire, spinning, 0.9, &rate);
  EXPECT_GT(rate, 0.0);
  const shift::core::force_module::tire::Contact locked = Rolling(10.0, 0.0, -1.5); // spun backwards
  Relaxed(tire, locked, -1.0, &rate);
  EXPECT_EQ(rate, 0.0);
  shift::core::force_module::tire::Contact flying = locked;
  flying.in_contact = false;
  Relaxed(tire, flying, 0.5, &rate);
  EXPECT_NEAR(rate, -(10.0 + 0.0635) * 0.5 / 0.3, 1e-9);
}

TEST(IowaTire, WithARelaxationLengthTheLongitudinalForceTakesTheFrictionFirst) {
  shift::core::force_module::tire::Iowa tire;
  Configure(tire);
  tire.relaxation_length = 0.3;
  tire.rolling_resistance = 0.0;
  const double limit = 0.8 * 4000.0;
  double rate = 0.0;
  // past the limit alone: the longitudinal force is the limit, no lateral
  const ksl_coscrew_t peak = Relaxed(tire, Rolling(10.0, 3.0, 0.0), 0.2, &rate);
  EXPECT_NEAR(peak.lin.x, limit, 1e-9);
  EXPECT_EQ(peak.lin.y, 0.0);
  EXPECT_EQ(peak.ang.z, 0.0);
  // within it: the lateral force takes what is left
  const ksl_coscrew_t both = Relaxed(tire, Rolling(10.0, 3.0, 0.0), 0.1, &rate);
  const double f_x = 4000.0 * tire.LongitudinalFriction(0.1);
  EXPECT_NEAR(both.lin.x, f_x, 1e-9);
  EXPECT_NEAR(both.lin.y, -std::sqrt(limit * limit - f_x * f_x), 1e-9);
  EXPECT_NEAR(both.ang.z, -0.03 * both.lin.y, 1e-9);
}

TEST(IowaTire, OnSoftSoilTheLoadAndTheResistanceAreBekkers) {
  // W = (3 - n)/3 b k sqrt(d) z^(n + 1/2), r_c = b k z^(n + 1)/(n + 1)
  shift::core::force_module::tire::Iowa tire;
  Configure(tire);
  tire.width = 0.2;
  shift::core::force_module::SoilProperties& soil = tire.soil;
  soil.n = 0.7;
  soil.k_c = 5270.0;
  soil.k_phi = 1515040.0;
  const double k = 5270.0 / 0.2 + 1515040.0;
  const double z = 0.02;
  double load, resistance;
  tire.SoilForces(z, &load, &resistance);
  EXPECT_NEAR(load, 2.3 / 3.0 * 0.2 * k * std::sqrt(0.6) * std::pow(z, 1.2),
              1e-9);
  EXPECT_NEAR(resistance, 0.2 * k * std::pow(z, 1.7) / 1.7, 1e-9);
}

/* a wheel that moves freely along x and z and does not spin */
static void LoadWheel(shift::core::Context& context, const std::string& tire,
                      const std::string& terrain, double x0, double z0,
                      double v0, double time_span,
                      const std::string& type = "iowa",
                      const std::string& root = "",
                      const std::string& assembly = "") {
  const std::string path = testing::TempDir() + "/iowa_test.json";
  {
    std::ofstream file(path);
    file.precision(17);
    file << R"({
  "model_parameters": {
    "version": "0.2",
    "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
              "time": "seconds"},
    "gravity": [0.0, 0.0, 9.81],
    "include_directories": [")"
         << testing::TempDir() << R"("],
    "solvers": [{"type": "rnca"}],
    "integrators": [{"type": "ode113", "time_span": )"
         << time_span << R"(, "time_step": 0.001, "relative_error": 1e-7,
                     "absolute_error": 1e-8}]
  },
  "frames": [{"name": "terrain", "T": [0, 0, 0],
              "R": [[1, 0, 0], [0, 1, 0], [0, 0, 1]]}],
  "terrain": [)"
         << terrain << R"(],)" << root << R"(
  "assemblies": [{"name": "rig",
    "force_modules": [{"type": "tire", "name": "tire", "tire_type": ")"
         << type << R"(", "wheel_body": "wheel", ")" << type
         << R"(": {)"
         << (type == "pac2002" ? "" : R"("unloaded_radius": 0.3,
       "vertical_stiffness": 2e5, "vertical_damping": 4000, )")
         << tire << R"(}}],)" << assembly << R"(
    "bodies": [
      {"name": "cart", "center_of_mass": [0, 0, 0],
       "inertia": {"mass": 1, "Ixx": 1, "Iyy": 1, "Izz": 1, "Ixy": 0,
                   "Iyz": 0, "Izx": 0}},
      {"name": "wheel", "center_of_mass": [0, 0, 0],
       "inertia": {"mass": 299, "Ixx": 1, "Iyy": 1, "Izz": 1, "Ixy": 0,
                   "Iyz": 0, "Izx": 0}}],
    "joints": [
      {"name": "x", "type": "prismatic", "parent": [["fixed"], "origin"],
       "child": [["cart"], "origin"], "axis": [1, 0, 0],
       "initial_displacement": )"
         << x0 << R"(, "initial_velocity": )" << v0 << R"(},
      {"name": "z", "type": "prismatic", "parent": [["cart"], "origin"],
       "child": [["wheel"], "origin"], "axis": [0, 0, 1],
       "initial_displacement": )"
         << z0 << R"(}]
  }]
})";
  }
  try {
    context.LoadJSON(path);
    std::remove(path.c_str());
  } catch(...) {
    std::remove(path.c_str());
    throw;
  }
}

static shift::core::force_module::tire::Base* Find(
  shift::core::Context& context) {
  for(auto module : context.get_active_force_modules()) {
    if(auto tire =
         dynamic_cast<shift::core::force_module::tire::Base*>(module)) {
      return tire;
    }
  }
  return nullptr;
}

static std::vector<double> Simulate(shift::core::Context& context) {
  std::vector<double> state;
  context.set_state_observer(
    [&state](double, const std::vector<double>& y) { state = y; });
  context.Simulate();
  return state;
}

static double Position(shift::core::Context& context,
                       const std::vector<double>& y, const char* joint) {
  return y[context["assemblies"]["rig"]["joints"][joint]
             .get_data<shift::core::joint::Base>()
             ->get_q_index()];
}

static double Velocity(shift::core::Context& context,
                       const std::vector<double>& y, const char* joint) {
  return y[context.get_q_count() +
           context["assemblies"]["rig"]["joints"][joint]
             .get_data<shift::core::joint::Base>()
             ->get_dq_index()];
}

/* a single channel float elevation map of the surface z(x) over columns of
x_scale, from x = 0 */
static std::string WriteMap(const std::function<float(double)>& z,
                            double x_scale, int columns) {
  const std::string name = "iowa_map.tiff";
  TIFF* tiff = TIFFOpen((testing::TempDir() + "/" + name).c_str(), "w");
  TIFFSetField(tiff, TIFFTAG_IMAGEWIDTH, columns);
  TIFFSetField(tiff, TIFFTAG_IMAGELENGTH, 8);
  TIFFSetField(tiff, TIFFTAG_SAMPLESPERPIXEL, 1);
  TIFFSetField(tiff, TIFFTAG_BITSPERSAMPLE, 32);
  TIFFSetField(tiff, TIFFTAG_SAMPLEFORMAT, SAMPLEFORMAT_IEEEFP);
  TIFFSetField(tiff, TIFFTAG_PHOTOMETRIC, PHOTOMETRIC_MINISBLACK);
  TIFFSetField(tiff, TIFFTAG_PLANARCONFIG, PLANARCONFIG_CONTIG);
  TIFFSetField(tiff, TIFFTAG_ROWSPERSTRIP, 1);
  std::vector<float> row(columns);
  for(int c = 0; c < columns; c++) {
    row[c] = z(c * x_scale);
  }
  for(int r = 0; r < 8; r++) {
    TIFFWriteScanline(tiff, row.data(), r, 0);
  }
  TIFFClose(tiff);
  std::ostringstream terrain;
  terrain << R"({"type": "basic", "name": "map", "filename": ")" << name
          << R"(", "parent": [["fixed"], "terrain"], "x_scale": )" << x_scale
          << R"(, "y_scale": 1.0, "z_scale": 1.0,
              "interpolation_type": "bilinear"})";
  return terrain.str();
}

TEST(IowaTireContact, OnFlatGroundTheDeflectionCarriesTheLoad) {
  // 299 kg (the cart rides on the x joint) on a 2e5 N/m tire. The slices find
  // the area of the circular segment of the deflection, so the wheel's center
  // rests about that far below its unloaded height
  shift::core::Context context;
  LoadWheel(context, R"("segments": 40)", "", 0.0, -0.29, 0.0, 1.5);
  const auto state = Simulate(context);
  const double deflection = 299.0 * 9.81 / 2e5;
  EXPECT_NEAR(Find(context)->get_contact().depth, deflection, 1e-5);
  EXPECT_NEAR(Position(context, state, "z"), -(0.3 - deflection), 1e-3);
  const auto& w = Find(context)->get_contact().w_frame;
  EXPECT_NEAR(w.t.x, 0.0, 1e-9);
  EXPECT_NEAR(w.R.v2.z, 1.0, 1e-12);
}

TEST(IowaTireContact, ASinglePointOfContactGivesTheSameRest) {
  shift::core::Context context;
  LoadWheel(context, R"("segments": 0)", "", 0.0, -0.29, 0.0, 1.5);
  const auto state = Simulate(context);
  const double deflection = 299.0 * 9.81 / 2e5;
  EXPECT_NEAR(Position(context, state, "z"), -(0.3 - deflection), 1e-5);
}

TEST(IowaTireContact, ALockedWheelSlidesToAStopAtItsFriction) {
  // a wheel that does not spin slides at the sliding friction of the
  // tire: v = v0 - mu g t
  shift::core::Context context;
  LoadWheel(context,
            R"("segments": 20, "friction_coefficient": 0.5,
               "rolling_resistance": 0)",
            "", 0.0, -0.285, 10.0, 1.0);
  const auto state = Simulate(context);
  EXPECT_NEAR(Velocity(context, state, "x"), 10.0 - 0.5 * 9.81 * 1.0, 0.02);
}

/* the Fiala tire publishes the Iowa tire's outputs: a locked wheel sliding
at 10 m/s, its slip -1, its forces those it applies in the contact frame */
TEST(TireOutputs, FialaPublishesTheForcesItApplies) {
  shift::core::Context context;
  LoadWheel(context,
            R"("u_max": 0.5, "u_min": 0.5, "rolling_resistance": 0,
               "x_relaxation_length": 0.05)",
            "", 0.0, -0.285, 10.0, 0.2, "fiala");
  Simulate(context);
  auto tire = Find(context);
  const auto output = [tire](const char* name) {
    const double* value = tire->GetOutputAddress(name);
    EXPECT_NE(value, nullptr) << name;
    return value ? *value : 0.0;
  };
  const ksl_coscrew_t& f = tire->get_force_w();
  EXPECT_EQ(output("normal_force"), -f.lin.z);
  EXPECT_EQ(output("longitudinal_force"), f.lin.x);
  EXPECT_EQ(output("lateral_force"), f.lin.y);
  EXPECT_EQ(output("aligning_moment"), f.ang.z);
  EXPECT_EQ(output("deflection"), tire->get_contact().depth);
  EXPECT_NEAR(output("normal_force"), 299.0 * 9.81, 0.05 * 299.0 * 9.81);
  EXPECT_NEAR(output("longitudinal_force"), -0.5 * output("normal_force"),
              0.02 * output("normal_force"));
  EXPECT_NEAR(output("slip"), -1.0, 0.02);
  EXPECT_NEAR(output("slip_angle"), 0.0, 1e-6);
}

TEST(IowaTireContact, OnASlopeTheNormalIsThatOfTheSlope) {
  // the surface z = -0.1 x rises along x
  shift::core::Context context;
  const std::string map =
    WriteMap([](double x) { return -0.1 * (x - 3.0); }, 0.5, 13);
  LoadWheel(context, R"("segments": 20)", map, 3.0, -0.285, 0.0, 0.01);
  Simulate(context);
  const auto& w = Find(context)->get_contact().w_frame;
  const double size = std::sqrt(1.01);
  EXPECT_NEAR(w.R.v2.x, 0.1 / size, 1e-6);
  EXPECT_NEAR(w.R.v2.y, 0.0, 1e-9);
  EXPECT_NEAR(w.R.v2.z, 1.0 / size, 1e-6);
  std::remove((testing::TempDir() + "/iowa_map.tiff").c_str());
}

TEST(IowaTireContact, AStepSmallerThanThePatchMovesTheForceAndTiltsTheNormal) {
  // ground 2 cm higher ahead of x = 3, ramping over 2 cm: the wheel over the
  // edge is pressed in more ahead of its center, so the point of action is
  // ahead of the hub and the normal leans back from the step; a point of
  // contact under the hub would see only the ground under it
  shift::core::Context context;
  const std::string map = WriteMap(
    [](double x) {
      return x < 2.995 ? 0.0f : (x > 3.015 ? -0.02f : -(x - 2.995f));
    },
    0.01, 601);
  LoadWheel(context, R"("segments": 40)", map, 3.0, -0.285, 0.0, 0.001);
  Simulate(context);
  const shift::core::force_module::tire::Contact& c = Find(context)->get_contact();
  EXPECT_TRUE(c.in_contact);
  EXPECT_GT(c.w_frame.t.x, 3.02);
  EXPECT_GT(c.w_frame.R.v2.x, 0.05);
  // deeper than on the lower ground alone (0.015), not as deep as on the
  // upper (0.035), for the same area
  EXPECT_GT(c.depth, 0.015);
  EXPECT_LT(c.depth, 0.035);
  std::remove((testing::TempDir() + "/iowa_map.tiff").c_str());
}

TEST(IowaTireContact, WithARelaxationLengthALockedWheelStillSlidesAtItsFriction) {
  // the relaxed slip reaches the slip of the sliding tread within a fraction
  // of a relaxation length
  shift::core::Context context;
  LoadWheel(context,
            R"("segments": 20, "friction_coefficient": 0.5,
               "rolling_resistance": 0, "relaxation_length": 0.3)",
            "", 0.0, -0.285, 10.0, 1.0);
  const auto state = Simulate(context);
  const double v = Velocity(context, state, "x");
  EXPECT_NEAR(v, 10.0 - 0.5 * 9.81 * 1.0, 0.05);
  // settled at -v_p / (|v_x| + v_eps), with v_p = v_x for a locked wheel
  EXPECT_NEAR(dynamic_cast<const shift::core::force_module::tire::Iowa*>(Find(context)->get_model())
                ->get_slip(),
              -v / (v + 0.0635), 1e-3);
}

TEST(IowaTireContact, OnSoftSoilTheWheelSinksToBekkersSinkage) {
  // at rest W = (3 - n)/3 b k sqrt(d) z^(n + 1/2), so the wheel sinks by
  // z = (3 W / ((3 - n) b k sqrt(d)))^(1 / (n + 1/2)) into sandy loam, and the
  // tire, in series with the soil, deflects by W / k_t besides
  shift::core::Context context;
  LoadWheel(context,
            R"("segments": 0, "width": 0.235,
               "soil": {"name": "sandy_loam"})",
            "", 0.0, -0.29, 0.0, 1.5);
  const auto state = Simulate(context);
  const double n = 0.7, k = 5270.0 / 0.235 + 1515040.0, load = 299.0 * 9.81;
  const double sinkage =
    std::pow(3.0 * load / ((3.0 - n) * 0.235 * k * std::sqrt(0.6)),
             1.0 / (n + 0.5));
  const double depth = sinkage + load / 2e5;
  EXPECT_NEAR(Find(context)->get_contact().depth, depth, 1e-5);
  EXPECT_NEAR(Position(context, state, "z"), -(0.3 - depth), 1e-4);
  // the steady deflection the tire gives others (the rally driver's slides)
  // is the same, with the soil's compaction resistance and the tire's own
  const auto* tire = dynamic_cast<const shift::core::force_module::tire::Iowa*>(Find(context)->get_model());
  ASSERT_NE(tire, nullptr);
  double deflection, resistance, ignored, compaction;
  tire->RestingDeflection(load, &deflection, &resistance);
  EXPECT_NEAR(deflection, depth, 1e-9);
  tire->SoilForces(sinkage, &ignored, &compaction);
  EXPECT_NEAR(resistance, compaction + tire->rolling_resistance * load, 1e-6);
}

TEST(IowaTireContact, WithoutASoilOfItsOwnTheTireTakesTheTerrains) {
  // flat ground of sandy loam: the tire sinks as if it gave the soil itself;
  // with saturation "soil" its forces there saturate with no peak
  shift::core::Context context;
  std::string map = WriteMap([](double) { return 0.0f; }, 0.5, 13);
  map.insert(map.rfind('}'), R"(, "soil": {"name": "sandy_loam"})");
  LoadWheel(context, R"("segments": 0, "saturation": "soil")", map, 3.0,
            -0.29, 0.0, 1.5);
  Simulate(context);
  const shift::core::force_module::tire::Contact& c = Find(context)->get_contact();
  ASSERT_NE(c.soil, nullptr);
  const double n = 0.7, k = 5270.0 / 0.235 + 1515040.0, load = 299.0 * 9.81;
  const double sinkage =
    std::pow(3.0 * load / ((3.0 - n) * 0.235 * k * std::sqrt(0.6)),
             1.0 / (n + 0.5));
  EXPECT_NEAR(c.depth, sinkage + load / 2e5, 1e-5);
  const auto* tire = dynamic_cast<const shift::core::force_module::tire::Iowa*>(Find(context)->get_model());
  EXPECT_TRUE(tire->is_loose(c.soil != nullptr));
  EXPECT_FALSE(tire->is_loose(false));
  std::remove((testing::TempDir() + "/iowa_map.tiff").c_str());
}

TEST(TireParameters, EachModelReadsTheBlockOfItsName) {
  {
    shift::core::Context context;
    LoadWheel(context, R"("cslip": 40000, "u_max": 0.7)", "", 0.0, -0.29, 0.0,
              0.1, "fiala");
    const auto* tire = dynamic_cast<const shift::core::force_module::tire::Fiala*>(Find(context)->get_model());
    ASSERT_NE(tire, nullptr);
    EXPECT_EQ(tire->unloaded_radius, 0.3);
    EXPECT_EQ(tire->vertical_stiffness, 2e5);
    EXPECT_EQ(tire->cslip, 40000.0);
    EXPECT_EQ(tire->u_max, 0.7);
    EXPECT_EQ(tire->width, 0.235); // a default
  }
  {
    shift::core::Context context;
    LoadWheel(context,
              R"("soil_damping": 50, "max_stress_angle": 0.35, "strips": 3,
                 "bulldozing": false, "soil": {"name": "lete_sand"})",
              "", 0.0, -0.29, 0.0, 0.1, "bekker_wong");
    const auto* tire =
      dynamic_cast<const shift::core::force_module::tire::BekkerWong*>(Find(context)->get_model());
    ASSERT_NE(tire, nullptr);
    EXPECT_EQ(tire->radius, 0.3);
    EXPECT_EQ(tire->vertical_damping, 50.0);
    EXPECT_EQ(tire->c1, 0.35);
    EXPECT_EQ(tire->strips, 3);
    EXPECT_FALSE(tire->bulldozing);
    EXPECT_EQ(tire->soil.n, 0.79); // from the table
  }
  {
    shift::core::Context context;
    LoadWheel(context, R"("segments": 6, "aligning_coefficient": 0.04)", "",
              0.0, -0.29, 0.0, 0.1);
    const auto* tire = dynamic_cast<const shift::core::force_module::tire::Iowa*>(Find(context)->get_model());
    ASSERT_NE(tire, nullptr);
    EXPECT_EQ(tire->segments, 6);
    EXPECT_EQ(tire->aligning_coefficient, 0.04);
    EXPECT_EQ(tire->vertical_stiffness, 2e5);
  }
}

TEST(TireParameters, AParameterBesideTheBlockIsRefusedNotIgnored) {
  shift::core::Context context;
  try {
    LoadWheel(context,
              R"("segments": 0}, "vertical_stiffness": 1, "fiala": {"width": 0.2)",
              "", 0.0, -0.29, 0.0, 0.1);
    ADD_FAILURE() << "loaded";
  } catch(const std::exception& e) {
    EXPECT_NE(std::string(e.what()).find("vertical_stiffness"),
              std::string::npos);
  }
}

TEST(IowaTire, WithCombinedSlipEachSlipAloneGivesItsPureForce) {
  shift::core::force_module::tire::Iowa plain, combined;
  Configure(plain);
  Configure(combined);
  plain.rolling_resistance = combined.rolling_resistance = 0.0;
  combined.combined_slip = true;
  for(const shift::core::force_module::tire::Contact& c : {Rolling(10.0, 0.0, 0.05), Rolling(10.0, 0.0, 0.5),
                          Rolling(10.0, 0.3, 0.0), Rolling(10.0, 3.0, 0.0)}) {
    const ksl_coscrew_t a = Force(plain, c);
    const ksl_coscrew_t b = Force(combined, c);
    EXPECT_NEAR(b.lin.x, a.lin.x, 1e-6);
    EXPECT_NEAR(b.lin.y, a.lin.y, 1e-6);
  }
}

TEST(IowaTire, WithCombinedSlipASpunWheelInASlideKeepsItsLateralForce) {
  // 25 degrees of slip angle, the wheel spun 20 % faster than it rolls: the
  // tread slides mostly sideways, and the force acts against its sliding
  shift::core::force_module::tire::Iowa tire;
  Configure(tire);
  tire.rolling_resistance = 0.0;
  tire.combined_slip = true;
  const double limit = 0.8 * 4000.0;
  const shift::core::force_module::tire::Contact c = Rolling(10.0, 10.0 * std::tan(0.436), 0.2);
  const ksl_coscrew_t f = Force(tire, c);
  EXPECT_NEAR(std::hypot(f.lin.x, f.lin.y), limit, 1e-6);
  EXPECT_GT(f.lin.x, 0.0);
  EXPECT_LT(f.lin.y, -0.9 * limit);
  const double kappa = tire.get_slip();
  EXPECT_NEAR(std::atan2(f.lin.y, f.lin.x),
              std::atan2(-c.hub_velocity_w.y, kappa * 10.0), 1e-9);
  // without it, the friction ellipse shares the force in proportion to the
  // two pure forces, and the longitudinal force first leaves less lateral
  shift::core::force_module::tire::Iowa relaxed;
  Configure(relaxed);
  relaxed.rolling_resistance = 0.0;
  relaxed.relaxation_length = 0.3;
  double rate = 0.0;
  const ksl_coscrew_t r = Relaxed(relaxed, c, kappa, &rate);
  EXPECT_GT(std::fabs(f.lin.y), std::fabs(r.lin.y) + 0.2 * limit);
}

TEST(IowaTire, WithCombinedSlipALockedWheelLosesItsLateralForce) {
  // locked, sliding along the heading at 5 degrees: the force is mostly
  // back along the heading, where the ellipse leaves it most of its lateral
  shift::core::force_module::tire::Iowa tire, ellipse;
  Configure(tire);
  Configure(ellipse);
  tire.rolling_resistance = ellipse.rolling_resistance = 0.0;
  tire.combined_slip = true;
  const double limit = 0.8 * 4000.0;
  const shift::core::force_module::tire::Contact c = Rolling(10.0, 10.0 * std::tan(0.087), -1.0);
  const ksl_coscrew_t f = Force(tire, c);
  EXPECT_NEAR(std::hypot(f.lin.x, f.lin.y), limit, 1e-6);
  EXPECT_LT(f.lin.x, -0.99 * limit);
  EXPECT_NEAR(std::atan2(f.lin.y, f.lin.x),
              std::atan2(-c.hub_velocity_w.y, tire.get_slip() * 10.0), 1e-9);
  EXPECT_LT(std::fabs(f.lin.y), 0.1 * limit);
  EXPECT_LT(Force(ellipse, c).lin.y, -0.25 * limit);
}

TEST(IowaTire, TheTreadForcesAreThoseItAppliesLessTheRollingResistance) {
  // what others take from the tire (the rally driver's slides) is what it
  // applies, with combined slip or without, and the rest gives the spring's
  // deflection and the rolling resistance
  for(bool combined : {false, true}) {
    shift::core::force_module::tire::Iowa tire;
    Configure(tire);
    tire.combined_slip = combined;
    for(double slip : {-1.0, -0.1, 0.05, 0.3}) {
      const shift::core::force_module::tire::Contact c = Rolling(10.0, 10.0 * std::tan(0.2), slip);
      const ksl_coscrew_t f = Force(tire, c);
      double f_x, f_y, aligning;
      tire.TreadForces(tire.get_slip(), tire.get_slip_angle(), 10.0,
                       10.0 * std::tan(0.2), 4000.0, false, &f_x, &f_y,
                       &aligning);
      EXPECT_NEAR(f.lin.x, f_x - 0.02 * 4000.0 * 10.0 / (10.0 + 0.0635),
                  1e-6);
      EXPECT_NEAR(f.lin.y, f_y, 1e-9);
    }
  }
  shift::core::force_module::tire::Iowa tire;
  Configure(tire);
  double deflection, resistance;
  tire.RestingDeflection(4000.0, &deflection, &resistance);
  EXPECT_DOUBLE_EQ(deflection, 0.02);
  EXPECT_DOUBLE_EQ(resistance, 80.0);
}

TEST(IowaTire, LoosePureForcesRiseToTheFrictionWithNoPeak) {
  // saturation "exponential", as measured off the road (e.g. NIAE 1978 in
  // A. S. A. El-Razaz, Lateral Tyre Forces on Off-Road Surfaces, Leeds,
  // 1988, eq. 2.1): f = f_m (1 - exp(-c_alpha alpha / f_m)), with the same
  // slope at no slip as the peaked curves, and never above the friction
  shift::core::force_module::tire::Iowa tire;
  Configure(tire);
  const double limit = 0.8 * 4000.0;
  double last = 0.0;
  for(double alpha = 0.01; alpha < 1.0; alpha += 0.01) {
    const double f = tire.LateralForce(alpha, limit, true);
    EXPECT_NEAR(f, limit * (1.0 - std::exp(-5e4 * alpha / limit)), 1e-9);
    EXPECT_GT(f, last);
    last = f;
  }
  EXPECT_NEAR(tire.LateralForce(1e-6, limit, true) / 1e-6, 5e4, 1.0);
  EXPECT_NEAR(tire.LongitudinalFriction(1e-6, true) / 1e-6,
              tire.LongitudinalFriction(1e-6) / 1e-6, 1e-3);
  EXPECT_LT(tire.LongitudinalFriction(1.0, true), 0.8);
  EXPECT_GT(tire.LongitudinalFriction(0.25), 0.8);
}

TEST(IowaTire, WithALoadSensitivityTheFrictionFallsWithTheLoad) {
  // mu (f_n / f_0)^n: at the reference load the friction is mu; at twice it,
  // 2^n mu, which limits the sliding force
  shift::core::force_module::tire::Iowa tire;
  Configure(tire);
  tire.load_sensitivity = -0.1;
  tire.reference_load = 2000.0;
  tire.Prepare();
  EXPECT_DOUBLE_EQ(tire.Friction(2000.0), 0.8);
  EXPECT_NEAR(tire.Friction(4000.0), 0.8 * std::pow(2.0, -0.1), 1e-12);
  tire.rolling_resistance = 0.0;
  const ksl_coscrew_t f = Force(tire, Rolling(10.0, 10.0, 0.0));
  EXPECT_NEAR(std::fabs(f.lin.y), 4000.0 * tire.Friction(4000.0), 1e-6);
  tire.reference_load = 0.0;
  EXPECT_THROW(tire.Prepare(), std::exception);
  tire.reference_load = 2000.0;
  tire.saturation = "gravel";
  EXPECT_THROW(tire.Prepare(), std::exception);
}

TEST(IowaTire, CombinedSlipNeedsACorneringStiffness) {
  shift::core::force_module::tire::Iowa tire;
  Configure(tire);
  tire.combined_slip = true;
  tire.Prepare();
  tire.cornering_stiffness = 0.0;
  EXPECT_THROW(tire.Prepare(), std::exception);
}

/* a single channel float elevation map of the surface z(x, y) over columns
of x_scale from x = 0 and rows of y_scale from y = 0 */
static std::string WriteMap2(const std::function<float(double, double)>& z,
                             double x_scale, int columns, double y_scale,
                             int rows) {
  const std::string name = "iowa_map.tiff";
  TIFF* tiff = TIFFOpen((testing::TempDir() + "/" + name).c_str(), "w");
  TIFFSetField(tiff, TIFFTAG_IMAGEWIDTH, columns);
  TIFFSetField(tiff, TIFFTAG_IMAGELENGTH, rows);
  TIFFSetField(tiff, TIFFTAG_SAMPLESPERPIXEL, 1);
  TIFFSetField(tiff, TIFFTAG_BITSPERSAMPLE, 32);
  TIFFSetField(tiff, TIFFTAG_SAMPLEFORMAT, SAMPLEFORMAT_IEEEFP);
  TIFFSetField(tiff, TIFFTAG_PHOTOMETRIC, PHOTOMETRIC_MINISBLACK);
  TIFFSetField(tiff, TIFFTAG_PLANARCONFIG, PLANARCONFIG_CONTIG);
  TIFFSetField(tiff, TIFFTAG_ROWSPERSTRIP, 1);
  std::vector<float> row(columns);
  for(int r = 0; r < rows; r++) {
    for(int c = 0; c < columns; c++) {
      row[c] = z(c * x_scale, r * y_scale);
    }
    TIFFWriteScanline(tiff, row.data(), r, 0);
  }
  TIFFClose(tiff);
  std::ostringstream terrain;
  terrain << R"({"type": "basic", "name": "map", "filename": ")" << name
          << R"(", "parent": [["fixed"], "terrain"], "x_scale": )" << x_scale
          << R"(, "y_scale": )" << y_scale << R"(, "z_scale": 1.0,
              "interpolation_type": "bilinear")";
  return terrain.str() + "}";
}

/* a ground 10 cm higher from y = 0.05 (ramping up over 2 cm from y = 0.03):
under the tread's outer half, not under the wheel's plane at y = 0 */
static std::string WriteBlock() {
  return WriteMap2(
    [](double, double y) {
      return y < 0.03 ? 0.0f
                      : (y > 0.05 ? -0.1f : -0.1f * float(y - 0.03) / 0.02f);
    },
    0.01, 601, 0.01, 40);
}

TEST(IowaTireContact, WithLateralSegmentsAStoneUnderHalfTheTreadIsFelt) {
  // the wheel 0.285 m above the lower ground; its plane at y = 0 is off the
  // block, which the outer lines of five (at y = 0.047 and 0.094 of the
  // 0.235 m tread) are over: they find it, one line does not
  const auto contact = [](int lines) {
    shift::core::Context context;
    LoadWheel(context,
              R"("segments": 20, "lateral_segments": )" +
                std::to_string(lines),
              WriteBlock(), 3.0, -0.285, 0.0, 0.001);
    Simulate(context);
    return Find(context)->get_contact();
  };
  const auto one = contact(1), five = contact(5);
  ASSERT_TRUE(one.in_contact);
  ASSERT_TRUE(five.in_contact);
  EXPECT_NEAR(one.depth, 0.015, 1e-3);
  EXPECT_NEAR(one.w_frame.t.y, 0.0, 1e-9);
  // two of five lines 10 cm deeper: far deeper than the lower ground's
  EXPECT_GT(five.depth, 0.04);
  // the point of action moves toward the block, and the normal leans away
  // from its edge
  EXPECT_GT(five.w_frame.t.y, 0.03);
  std::remove((testing::TempDir() + "/iowa_map.tiff").c_str());
}

TEST(IowaTireContact, OnFlatGroundLateralSegmentsChangeNothing) {
  // a locked wheel sliding on flat ground: the same contact and the same run
  // with one line and five, to rounding
  const auto run = [](int lines) {
    shift::core::Context context;
    LoadWheel(context,
              R"("segments": 20, "friction_coefficient": 0.5,
                 "rolling_resistance": 0, "lateral_segments": )" +
                std::to_string(lines),
              WriteMap2([](double, double) { return 0.0f; }, 0.5, 13, 0.5,
                        13),
              3.0, -0.285, 10.0, 0.05);
    const auto state = Simulate(context);
    return std::make_pair(state, Find(context)->get_contact());
  };
  const auto one = run(1), five = run(5);
  ASSERT_EQ(one.first.size(), five.first.size());
  for(size_t i = 0; i < one.first.size(); i++) {
    EXPECT_NEAR(one.first[i], five.first[i], 1e-9) << i;
  }
  EXPECT_NEAR(one.second.depth, five.second.depth, 1e-12);
  EXPECT_NEAR(one.second.w_frame.t.y, five.second.w_frame.t.y, 1e-12);
  std::remove((testing::TempDir() + "/iowa_map.tiff").c_str());
}

/* the keys of a Fiala or a PAC2002 tire without those of the contact */
static std::string PlainTire(const std::string& type) {
  return type == "pac2002" ? R"("definition": ")" +
                               std::string(SHIFT_EXAMPLES_DIR) +
                               R"(/vehicle/pac2002_235_60R15.tir")"
                           : R"("rolling_resistance": 0.001)";
}

/* the keys of a Fiala or a PAC2002 tire (the 235/60 R15 of the examples,
0.344 m in radius) with the sliced contact of segments and lines across the
tread */
static std::string SlicedTire(const std::string& type, int segments,
                              int lines) {
  const std::string keys = R"("segments": )" + std::to_string(segments) +
                           R"(, "lateral_segments": )" +
                           std::to_string(lines);
  return type == "pac2002" ? PlainTire(type) + ", " + keys : keys;
}

TEST(SlicedContact, FialaAndPac2002FeelAStoneUnderHalfTheTread) {
  // as the Iowa tire's: the outer lines of five over the block 10 cm higher
  // find it, one line in the wheel's plane does not
  for(const std::string type : {"fiala", "pac2002"}) {
    // the hub 0.285 m above the lower ground less the radius past Iowa's
    const double z0 = type == "pac2002" ? -0.329 : -0.285;
    const auto contact = [&](int lines) {
      shift::core::Context context;
      LoadWheel(context, SlicedTire(type, 20, lines), WriteBlock(), 3.0, z0,
                0.0, 0.001, type);
      Simulate(context);
      return Find(context)->get_contact();
    };
    const auto one = contact(1), five = contact(5);
    ASSERT_TRUE(one.in_contact) << type;
    ASSERT_TRUE(five.in_contact) << type;
    EXPECT_NEAR(one.depth, 0.015, 1e-3) << type;
    EXPECT_NEAR(one.w_frame.t.y, 0.0, 1e-9) << type;
    EXPECT_GT(five.depth, 0.04) << type;
    EXPECT_GT(five.w_frame.t.y, 0.03) << type;
  }
  std::remove((testing::TempDir() + "/iowa_map.tiff").c_str());
}

TEST(SlicedContact, FialaAndPac2002ByDefaultTakeThePlaneUnderTheWheel) {
  // without the keys the plane tangent to the terrain under the wheel, as
  // before them: the same run, bit for bit, as segments 0 and one line
  for(const std::string type : {"fiala", "pac2002"}) {
    const double z0 = type == "pac2002" ? -0.329 : -0.285;
    const auto run = [&](const std::string& keys) {
      shift::core::Context context;
      LoadWheel(context, keys,
                WriteMap2([](double, double) { return 0.0f; }, 0.5, 13, 0.5,
                          13),
                3.0, z0, 10.0, 0.05, type);
      return Simulate(context);
    };
    const auto by_default = run(PlainTire(type));
    const auto plane = run(SlicedTire(type, 0, 1));
    ASSERT_FALSE(by_default.empty()) << type;
    EXPECT_EQ(by_default, plane) << type;
  }
  std::remove((testing::TempDir() + "/iowa_map.tiff").c_str());
}

TEST(SlicedContact, FialaAndPac2002CheckTheKeys) {
  const std::string flat =
    WriteMap2([](double, double) { return 0.0f; }, 0.5, 13, 0.5, 13);
  for(const std::string type : {"fiala", "pac2002"}) {
    for(const auto& [segments, lines] :
        {std::pair{20, 0}, std::pair{0, 5}, std::pair{-2, 1}}) {
      shift::core::Context context;
      EXPECT_ANY_THROW(LoadWheel(context, SlicedTire(type, segments, lines),
                                 flat, 3.0, -0.285, 0.0, 0.001, type))
        << type << " " << segments << " " << lines;
    }
  }
  std::remove((testing::TempDir() + "/iowa_map.tiff").c_str());
}

/* an 8 bit material map of 13 by 13 samples 0.5 m apart, value 0 for x < 3
and 1 beyond, and the two surface materials of those values, of frictions
friction_0 and friction_1 (0: none) */
static std::string WriteZones(double friction_0, double friction_1,
                              std::string* root) {
  const std::string name = "iowa_materials.tiff";
  TIFF* tiff = TIFFOpen((testing::TempDir() + "/" + name).c_str(), "w");
  TIFFSetField(tiff, TIFFTAG_IMAGEWIDTH, 13);
  TIFFSetField(tiff, TIFFTAG_IMAGELENGTH, 13);
  TIFFSetField(tiff, TIFFTAG_SAMPLESPERPIXEL, 1);
  TIFFSetField(tiff, TIFFTAG_BITSPERSAMPLE, 8);
  TIFFSetField(tiff, TIFFTAG_SAMPLEFORMAT, SAMPLEFORMAT_UINT);
  TIFFSetField(tiff, TIFFTAG_PHOTOMETRIC, PHOTOMETRIC_MINISBLACK);
  TIFFSetField(tiff, TIFFTAG_PLANARCONFIG, PLANARCONFIG_CONTIG);
  TIFFSetField(tiff, TIFFTAG_ROWSPERSTRIP, 1);
  std::vector<uint8_t> row(13);
  for(int c = 0; c < 13; c++) {
    row[c] = c * 0.5 < 3.0 ? 0 : 1;
  }
  for(int r = 0; r < 13; r++) {
    TIFFWriteScanline(tiff, row.data(), r, 0);
  }
  TIFFClose(tiff);
  std::ostringstream materials;
  materials.precision(17);
  const auto material = [&materials](const char* label, double friction) {
    materials << R"({"name": ")" << label << R"(")";
    if(friction > 0.0) {
      materials << R"(, "friction": )" << friction;
    }
    materials << "}";
  };
  materials << R"(
  "surface_materials": [)";
  material("zone_0", friction_0);
  materials << ", ";
  material("zone_1", friction_1);
  materials << "],";
  *root = materials.str();
  std::string terrain =
    WriteMap2([](double, double) { return 0.0f; }, 0.5, 13, 0.5, 13);
  terrain.insert(terrain.rfind('}'), R"(, "material_map": {"filename": ")" +
                                       name + R"(", "x_scale": 0.5,
                 "y_scale": 0.5, "materials": [
                   {"value": 0, "material": "zone_0"},
                   {"value": 1, "material": "zone_1"}]})");
  return terrain;
}

/* the velocity lost in t by a wheel locked sliding from 10 m/s at x0 on the
zones of WriteZones, the tire type's friction 0.5 */
static double Lost(const std::string& type, double friction_0,
                   double friction_1, double x0, double t) {
  std::string root;
  const std::string terrain = WriteZones(friction_0, friction_1, &root);
  const std::string tire =
    type == "iowa" ? R"("segments": 20, "friction_coefficient": 0.5,
                        "rolling_resistance": 0)"
                   : R"("u_max": 0.5, "u_min": 0.5, "rolling_resistance": 0,
                        "x_relaxation_length": 0.05)";
  shift::core::Context context;
  LoadWheel(context, tire, terrain, x0, -0.285, -10.0, t, type, root);
  const auto state = Simulate(context);
  std::remove((testing::TempDir() + "/iowa_map.tiff").c_str());
  std::remove((testing::TempDir() + "/iowa_materials.tiff").c_str());
  return -10.0 - Velocity(context, state, "x");
}

TEST(TireGroundFriction, EachZoneGivesItsFriction) {
  // sliding back from x = 1.8 (zone 0) and from x = 5.8 (zone 1) for 0.1 s,
  // about 1 m: the velocities lost are mu g t, in the ratio of the zones'
  // frictions; a zone with none takes the tire's own, 0.5
  for(const char* type : {"iowa", "fiala"}) {
    EXPECT_NEAR(Lost(type, 0.3, 0.6, 1.8, 0.1) / Lost(type, 0.3, 0.6, 5.8, 0.1),
                0.5, 0.02)
      << type;
    EXPECT_NEAR(Lost(type, 0.0, 0.6, 1.8, 0.1) / Lost(type, 0.0, 0.6, 5.8, 0.1),
                0.5 / 0.6, 0.02)
      << type;
  }
}

TEST(TireGroundFriction, TheRallyDriversBoundsTakeTheGroundUnderTheCar) {
  // the zones of WriteZones, 0.3 for x < 3 and 0.6 beyond, under a tire of
  // 0.5: the rally driver's ground grip is their friction over the tire's,
  // blended across the edge without a step, and its friction bound, after
  // outputs over zone 0, that zone's
  std::string root;
  const std::string terrain = WriteZones(0.3, 0.6, &root);
  const std::string driver = R"(
    "controllers": [{"type": "rally_driver", "name": "driver",
      "body_frame_pair": ["wheel", "origin"], "path": [0, 0, 100, 0],
      "wheelbase": 2.5, "mass": 1413, "yaw_inertia": 2100,
      "center_of_mass": 1.29, "center_of_mass_height": 0.45, "track": 1.5,
      "tire": "tire"}],)";
  shift::core::Context context;
  LoadWheel(context, R"("segments": 20, "friction_coefficient": 0.5)",
            terrain, 1.8, -0.285, -10.0, 0.05, "iowa", root, driver);
  auto* rally = dynamic_cast<shift::core::controller::RallyDriver*>(
    context["assemblies"]["rig"]["controllers"]["driver"]
      .get_data<shift::core::controller::Base>());
  ASSERT_NE(rally, nullptr);
  Simulate(context);
  EXPECT_NEAR(rally->GroundGrip(1.0, 0.0), 0.6, 1e-12);
  EXPECT_NEAR(rally->GroundGrip(5.0, 0.0), 1.2, 1e-12);
  double last = rally->GroundGrip(2.0, 0.0);
  for(double x = 2.0; x <= 4.0; x += 0.01) {
    const double grip = rally->GroundGrip(x, 0.0);
    EXPECT_GE(grip, last - 1e-12);
    EXPECT_LE(grip - last, 0.02);
    last = grip;
  }
  EXPECT_NEAR(rally->Friction(), 0.3, 1e-12);
  std::remove((testing::TempDir() + "/iowa_map.tiff").c_str());
  std::remove((testing::TempDir() + "/iowa_materials.tiff").c_str());
}

TEST(TireGroundFriction, NoStepAtTheEdgeOfAZone) {
  // across the edge between samples at x = 2.5 and 3 the friction is the
  // bilinear blend of the two: half way, their mean
  std::string root;
  const std::string terrain = WriteZones(0.3, 0.6, &root);
  shift::core::Context context;
  LoadWheel(context, R"("segments": 20)", terrain, 2.75, -0.285, 0.0, 0.001,
            "iowa", root);
  Simulate(context);
  const auto& c = Find(context)->get_contact();
  ASSERT_TRUE(c.in_contact);
  EXPECT_NEAR(c.w_frame.t.x, 2.75, 1e-6);
  EXPECT_NEAR(c.GroundFriction(0.9), 0.45, 1e-6);
  std::remove((testing::TempDir() + "/iowa_map.tiff").c_str());
  std::remove((testing::TempDir() + "/iowa_materials.tiff").c_str());
}

TEST(TireContact, BeforeTheFirstContactTheFrameIsTheIdentity) {
  // a tire's contact frame before the tire first looks for the ground: the
  // tire sound sensor's position outputs read it at the first output
  const shift::core::force_module::tire::Contact contact;
  const double identity[12] = {1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0};
  for(int k = 0; k < 12; k++) {
    EXPECT_EQ(contact.w_frame.as_array[k], identity[k]) << k;
  }
}

TEST(TireContact, TheTireSoundStartsAtTheOrigin) {
  // a tire sound sensor's first outputs, before its tire has found the
  // ground, are the contact frame's origin, not what was in memory
  const std::string sensor = R"(
    "sensors": [{"type": "tire_sound", "name": "sound", "tire": "tire",
                 "frame": ["wheel", "origin"]}],)";
  shift::core::Context context;
  LoadWheel(context, R"("segments": 20)",
            WriteMap2([](double, double) { return 0.0f; }, 0.5, 13, 0.5, 13),
            0.0, -0.285, 0.0, 0.001,
            "iowa", "", sensor);
  auto* sound = dynamic_cast<shift::core::sensor::TireSound*>(
    context["assemblies"]["rig"]["sensors"]["sound"]
      .get_data<shift::core::sensor::Base>());
  ASSERT_NE(sound, nullptr);
  sound->UpdateOutputs(0.0, nullptr);
  for(int k = 0; k < 3; k++) {
    EXPECT_EQ(sound->get_position().at[k], 0.0) << k;
  }
}
