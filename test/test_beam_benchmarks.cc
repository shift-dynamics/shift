/* the beam benchmarks of Bauchau, Betsch, Cardona, Gerstmayr, Jonker,
Masarati and Sonneville ("Validation of flexible multibody dynamics beam
formulations using benchmark problems", Multibody System Dynamics
37:29-48, 2016) with the shear-deformable ANCF beam, from the models in
examples/flex/benchmarks. The tests run each model briefly; the DISABLED_
tests run them in full and print the quantities the paper compares
(shift-test --gtest_also_run_disabled_tests
--gtest_filter='BeamBenchmarks.DISABLED_*') */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <json/json.h>

#include "shift/config.h"
#include "shift/core/body/ancf.h"
#include "shift/core/context.h"
#include "shift/core/joint/base.h"
#include "shift/core/linearization.h"
#include "shift/core/sparse_symmetric.h"
#include "ksl/linalg.h"

/* a benchmark model, with time_span set and an edit of its JSON */
static std::unique_ptr<shift::core::Context>
LoadBenchmark(const std::string& name, double time_span,
              const std::function<void(Json::Value&)>& edit = nullptr) {
  const std::string path =
    std::string(SHIFT_EXAMPLES_DIR) + "/flex/benchmarks/" + name + ".json";
  Json::Value model;
  {
    Json::CharReaderBuilder builder;
    std::string errors;
    std::ifstream file(path);
    EXPECT_TRUE(Json::parseFromStream(builder, file, &model, &errors))
      << errors;
  }
  model["model_parameters"]["integrators"][0]["time_span"] = time_span;
  model["model_parameters"]["include_directories"].append(
    std::string(SHIFT_EXAMPLES_DIR) + "/flex/benchmarks");
  if(edit) {
    edit(model);
  }
  const std::string copy = testing::TempDir() + "/benchmark_" + name + ".json";
  {
    std::ofstream file(copy);
    file << model;
  }
  auto context = std::make_unique<shift::core::Context>();
  context->LoadJSON(copy);
  std::remove(copy.c_str());
  return context;
}

static shift::core::body::Ancf* Beam(shift::core::Context& context,
                                     const std::string& assembly,
                                     const std::string& name) {
  return dynamic_cast<shift::core::body::Ancf*>(
    context["assemblies"][assembly]["bodies"][name]
      .get_data<shift::core::body::Base>());
}

static shift::core::joint::Base* Joint(shift::core::Context& context,
                                       const std::string& assembly,
                                       const std::string& name) {
  return context["assemblies"][assembly]["joints"][name]
    .get_data<shift::core::joint::Base>();
}

/* the sectional strains at the middle of a beam of an even number of
elements: the mean of the two elements' ends there */
static void MiddleStrains(const shift::core::body::Ancf& beam,
                          const double* eta, double strain[6]) {
  const unsigned int k = beam.get_element_count() / 2;
  double before[6], after[6];
  beam.ShearStrainsAt(k - 1, 1.0, eta, before);
  beam.ShearStrainsAt(k, 0.0, eta, after);
  for(int i = 0; i < 6; i++) {
    strain[i] = 0.5 * (before[i] + after[i]);
  }
}

/* the four-bar mechanism (sect. 2.2): the crank (bar 1) driven at 0.6
rad/s by a stiff controller from rest, the axis of the joint at C tilted
by 5 degrees. The axial force F_1 = EA gamma_1 at the middle of bar 1, and
the rotation at D */
struct FourBarRecord {
  double t = 0.0;
  double crank = 0.0;  /*!< the crank's angle at A */
  double rocker = 0.0; /*!< the rotation at D */
  double force = 0.0;  /*!< F_1 at the middle of bar 1 */
  double moment = 0.0; /*!< M_2 at the middle of bar 1 */
};

static std::vector<FourBarRecord> RunFourBar(double time_span,
                                             int refine = 1) {
  auto context = LoadBenchmark("four_bar", time_span, [refine](Json::Value& m) {
    for(Json::Value& body : m["assemblies"][0]["bodies"]) {
      const int elements = body["element_count"].asInt() * refine;
      body["element_count"] = elements;
      for(Json::Value& attachment : body["attachments"]) {
        attachment["node"] =
          attachment["frame"].asString() == "tip" ? 2 * elements : elements;
      }
    }
  });
  shift::core::body::Ancf* bar = Beam(*context, "four_bar", "bar_1");
  EXPECT_NE(bar, nullptr);
  const int a = Joint(*context, "four_bar", "A")->get_q_index();
  const int d = Joint(*context, "four_bar", "D")->get_q_index();
  const double side = 0.016, e = 207e9;
  const double ea = e * side * side;
  const double ei = e * side * side * side * side / 12.0;
  std::vector<FourBarRecord> records;
  context->set_state_observer([&](double t, const std::vector<double>& y) {
    FourBarRecord r;
    r.t = t;
    r.crank = y[size_t(a)];
    r.rocker = y[size_t(d)];
    double strain[6];
    MiddleStrains(*bar, y.data() + bar->get_elastic_q_index(), strain);
    r.force = ea * strain[0];
    r.moment = ei * strain[4];
    records.push_back(r);
  });
  context->Simulate();
  return records;
}

/* briefly: the controller holds the crank to its 0.6 rad/s, bar 1 is
loaded along its axis, and the rocker turns */
TEST(BeamBenchmarks, FourBarRuns) {
  const std::vector<FourBarRecord> records = RunFourBar(0.05);
  ASSERT_GT(records.size(), 10u);
  double force = 0.0;
  for(const FourBarRecord& r : records) {
    EXPECT_NEAR(r.crank, 0.6 * r.t, 1e-3) << r.t;
    force = std::fmax(force, std::fabs(r.force));
  }
  EXPECT_GT(force, 0.1);
  EXPECT_GT(std::fabs(records.back().rocker), 0.01);
}

/* in full: the paper's mean of eight codes is min F_1 = -5966 N and max
rotation at D 1.579 rad; with the elements of the model and twice as many
(four times as many, -5944.5 N and 1.5798 rad, take 14 minutes) */
TEST(BeamBenchmarks, DISABLED_FourBar) {
  for(int refine : {1, 2}) {
  const std::vector<FourBarRecord> records = RunFourBar(12.0, refine);
  ASSERT_FALSE(records.empty());
  double force = 0.0, rocker = 0.0, tracking = 0.0;
  for(const FourBarRecord& r : records) {
    tracking = std::fmax(tracking, std::fabs(r.crank - 0.6 * r.t));
    if(r.t > 1.0) {
      force = std::fmin(force, r.force);
      rocker = std::fmax(rocker, std::fabs(r.rocker));
    }
  }
  double next = refine == 1 ? 0.0 : 1e300;
  for(const FourBarRecord& r : records) {
    if(r.t >= next) {
      std::printf("t %6.3f crank %8.5f D %8.5f F1 %10.2f M2 %9.3f\n", r.t,
                  r.crank, r.rocker, r.force, r.moment);
      next += 0.25;
    }
  }
  std::printf("four-bar, elements x%d: min F1 %.1f N (paper -5966), max "
              "|rotation at D| %.4f rad (paper 1.579), crank tracking error "
              "%.2e rad\n",
              refine, force, rocker, tracking);
  }
}

/* the lateral buckling of a thin beam (sect. 2.3): the beam clamped, its
tip pushed in its stiff plane through a link by a crank turned half a turn
in 0.4 s, the link's plane and the joint at the tip 0.1 mm to the side.
The motion of the beam's middle, its lateral displacement u_2 and its
angular velocity omega_1 about the beam's axis, and the shear force F_3
there */
struct BucklingRecord {
  double t = 0.0;
  double crank = 0.0;
  double u2 = 0.0;     /*!< the middle's displacement along y */
  double omega1 = 0.0; /*!< the middle's angular velocity about x */
  double shear = 0.0;  /*!< F_3 at the middle */
};

static std::vector<BucklingRecord>
RunBuckling(double time_span,
            const std::function<void(Json::Value&)>& edit = nullptr) {
  auto context = LoadBenchmark("lateral_buckling", time_span, edit);
  shift::core::body::Ancf* beam = Beam(*context, "lateral_buckling", "beam");
  EXPECT_NE(beam, nullptr);
  const int crank = Joint(*context, "lateral_buckling", "crank")->get_q_index();
  /* the node frame at the middle */
  unsigned int middle = 0;
  for(unsigned int k = 0; k < beam->get_node_count(); k++) {
    const unsigned int elements = beam->get_element_count();
    if(beam->get_node_cable_node(k) ==
       (beam->is_shear_beam() ? elements : elements / 2)) {
      middle = k;
    }
  }
  const size_t n = beam->get_elastic_count();
  const double ga = 73e9 / 2.6 * 1e-3;
  const double k3 = 23.40e6 / ga;
  std::vector<BucklingRecord> records;
  context->set_state_observer([&](double t, const std::vector<double>& y) {
    BucklingRecord r;
    r.t = t;
    r.crank = y[size_t(crank)];
    const double* eta = y.data() + beam->get_elastic_q_index();
    const double* eta_dot =
      y.data() + context->get_q_count() + beam->get_elastic_dq_index();
    ksl_SE3_t d;
    std::vector<ksl_screw_t> h(n);
    beam->EvaluateNode(middle, eta, eta_dot, &d, h.data(), nullptr);
    r.u2 = d.t.y;
    for(size_t j = 0; j < n; j++) {
      r.omega1 += h[j].ang.x * eta_dot[j];
    }
    double strain[6];
    if(beam->is_shear_beam()) {
      MiddleStrains(*beam, eta, strain);
      r.shear = k3 * ga * strain[2];
    }
    records.push_back(r);
  });
  context->Simulate();
  return records;
}

/* briefly: the crank follows its motion and pushes the tip, which loads
the beam in shear */
TEST(BeamBenchmarks, LateralBucklingRuns) {
  const std::vector<BucklingRecord> records = RunBuckling(0.05);
  ASSERT_GT(records.size(), 10u);
  for(const BucklingRecord& r : records) {
    const double target =
      M_PI * (1.0 - std::cos(M_PI * r.t / 0.4)) / 2.0;
    EXPECT_NEAR(r.crank, target, 1e-3) << r.t;
  }
  EXPECT_GT(std::fabs(records.back().shear), 10.0);
}

/* in full: the paper's mean of eight codes for the peak of omega_1 near
0.25 s is -27.11 rad/s (its sign is that of the paper's axes; the model's z
is down) */
TEST(BeamBenchmarks, DISABLED_LateralBuckling) {
  /* the model; with 16 elements; with the thin beam's element; with a
  hundredth of the tolerances */
  for(int variant : {0, 1, 2, 3}) {
  const std::vector<BucklingRecord> records =
    RunBuckling(0.5, [variant](Json::Value& m) {
      Json::Value& beam = m["assemblies"][0]["bodies"][0];
      if(variant == 1) {
        beam["element_count"] = 16;
        beam["attachments"][0]["node"] = 16;
        beam["attachments"][1]["node"] = 32;
      } else if(variant == 3) {
        Json::Value& integrator = m["model_parameters"]["integrators"][0];
        integrator["relative_error"] = 1e-6;
        integrator["absolute_error"] = 1e-8;
      } else if(variant == 2) {
        beam["element"] = "beam";
        beam["section"].removeMember("shear_coefficients");
        beam["attachments"][0]["node"] = 4;
        beam["attachments"][1]["node"] = 8;
      }
    });
  ASSERT_FALSE(records.empty());
  double peak = 0.0, peak_t = 0.0, u2 = 0.0, shear = 0.0, tracking = 0.0;
  double next = 0.0;
  for(const BucklingRecord& r : records) {
    const double phi = r.t < 0.4
                         ? M_PI * (1.0 - std::cos(M_PI * r.t / 0.4)) / 2.0
                         : M_PI;
    tracking = std::fmax(tracking, std::fabs(r.crank - phi));
    if(r.t < 0.3 && std::fabs(r.omega1) > std::fabs(peak)) {
      peak = r.omega1;
      peak_t = r.t;
    }
    u2 = std::fmax(u2, std::fabs(r.u2));
    shear = std::fmax(shear, std::fabs(r.shear));
    if(variant == 0 && r.t >= next) {
      std::printf("t %6.3f crank %8.5f u2 %10.6f omega1 %9.4f F3 %10.2f\n",
                  r.t, r.crank, r.u2, r.omega1, r.shear);
      next += 0.01;
    }
  }
  /* the large extrema of omega_1 */
  for(size_t k = 1; variant == 0 && k + 1 < records.size(); k++) {
    const double w = records[k].omega1;
    if(std::fabs(w) > 10.0 &&
       std::fabs(w) >= std::fabs(records[k - 1].omega1) &&
       std::fabs(w) >= std::fabs(records[k + 1].omega1)) {
      std::printf("  extremum omega1 %8.3f at %.4f s\n", w, records[k].t);
    }
  }
  std::printf("lateral buckling, variant %d: peak omega1 %.3f rad/s at "
              "%.3f s (paper -27.11 near 0.25 s), max |u2| %.4f m, max |F3| "
              "%.1f N, crank tracking error %.2e rad\n",
              variant, peak, peak_t, u2, shear, tracking);
  }
}

/* the rotating shaft (sect. 2.4): clamped at R by the driven revolute, by a
cylindrical joint at T (a prismatic and a revolute joint), with the
unbalanced disk at its middle. It starts at rest, deformed under gravity:
the model is first held at rest, damped, until it settles, and its
coordinates start the undamped run. The middle's displacement from the
axis, in the fixed axes (u_2, u_3) and in the axes turned with R */
struct ShaftRecord {
  double t = 0.0;
  double speed = 0.0;
  double u2 = 0.0, u3 = 0.0;            /*!< in the fixed axes */
  double turned2 = 0.0, turned3 = 0.0; /*!< in the axes turned with R */
};

/* the shaft of a number of elements (the model's 8 by default) */
static void ShaftElements(Json::Value& m, int elements) {
  Json::Value& shaft = m["assemblies"][0]["bodies"][0];
  shaft["element_count"] = elements;
  shaft["attachments"][0]["node"] = elements;
  shaft["attachments"][1]["node"] = 2 * elements;
}

static std::vector<double> SettledShaft(int elements, double time_span) {
  auto context =
    LoadBenchmark("rotating_shaft", time_span, [elements](Json::Value& m) {
    ShaftElements(m, elements);
    Json::Value& assembly = m["assemblies"][0];
    /* the ratio of the shaft's lowest mode without the disk, 17 rad/s: the
    disk's mode, 56.7 rad/s, is about critically damped */
    assembly["bodies"][0]["damping_ratio"] = 0.3;
    Json::Value& points = assembly["controllers"][1]["points"];
    points = Json::Value(Json::arrayValue);
    for(double value : {0.0, 0.0, 10.0, 0.0}) {
      points.append(value);
    }
  });
  std::vector<double> q;
  context->set_state_observer([&](double, const std::vector<double>& y) {
    q.assign(y.begin(), y.begin() + context->get_q_count());
  });
  context->Simulate();
  return q;
}

/* settled for settle s */
static std::vector<ShaftRecord> RunShaft(double time_span, int elements = 8,
                                         double settle = 1.0) {
  const std::vector<double> settled = SettledShaft(elements, settle);
  auto context =
    LoadBenchmark("rotating_shaft", time_span, [elements](Json::Value& m) {
      ShaftElements(m, elements);
    });
  /* get_q() holds the state: the coordinates, then the velocities (zero) */
  EXPECT_EQ(settled.size(), size_t(context->get_q_count()));
  std::copy(settled.begin(), settled.end(), context->get_q().begin());
  shift::core::body::Ancf* shaft = Beam(*context, "rotating_shaft", "shaft");
  EXPECT_NE(shaft, nullptr);
  auto* joint = Joint(*context, "rotating_shaft", "R");
  const int angle = joint->get_q_index();
  const int rate = context->get_q_count() + joint->get_dq_index();
  unsigned int middle = 0;
  for(unsigned int k = 0; k < shaft->get_node_count(); k++) {
    if(shaft->get_node_cable_node(k) == shaft->get_element_count()) {
      middle = k;
    }
  }
  std::vector<ShaftRecord> records;
  context->set_state_observer([&](double t, const std::vector<double>& y) {
    ShaftRecord r;
    r.t = t;
    r.speed = y[size_t(rate)];
    ksl_SE3_t d;
    shaft->EvaluateNode(middle, y.data() + shaft->get_elastic_q_index(),
                        nullptr, &d, nullptr, nullptr);
    /* the middle in the shaft's frame, turned about x by R's angle */
    r.turned2 = d.t.y;
    r.turned3 = d.t.z;
    const double c = std::cos(y[size_t(angle)]), s = std::sin(y[size_t(angle)]);
    r.u2 = c * d.t.y - s * d.t.z;
    r.u3 = s * d.t.y + c * d.t.z;
    records.push_back(r);
  });
  context->Simulate();
  return records;
}

/* the clamped shaft with its disk bends first at 56.7 rad/s (the paper) */
TEST(BeamBenchmarks, ShaftFirstBendingFrequency) {
  auto context = LoadBenchmark("rotating_shaft", 0.001);
  std::vector<double> state;
  double time = 0.0;
  context->set_state_observer([&](double t, const std::vector<double>& y) {
    time = t;
    state = y;
  });
  context->Simulate();
  shift::core::Linearization linearization(*context);
  linearization.Compute(time, state);
  std::vector<double> omega;
  for(const auto& mode : linearization.Modes()) {
    if(mode.eigenvalue.imag() > 1.0) {
      omega.push_back(std::abs(mode.eigenvalue));
    }
  }
  std::sort(omega.begin(), omega.end());
  /* the lowest, near 2 rad/s, is the drive's control of the shaft's turn;
  then the bending pair */
  ASSERT_GE(omega.size(), 4u);
  EXPECT_LT(omega[1], 5.0);
  EXPECT_NEAR(omega[2], 56.7, 0.1);
  EXPECT_NEAR(omega[3], 56.7, 0.2);
}

/* briefly: the shaft starts from its sag and the drive follows the speed */
TEST(BeamBenchmarks, RotatingShaftRuns) {
  const std::vector<ShaftRecord> records = RunShaft(0.05, 8, 0.3);
  ASSERT_GT(records.size(), 10u);
  /* the sag under gravity, clamped at both ends: P L^3 / 192 EI of the
  disk and w L^4 / 384 EI of the shaft, 3.3 mm (+z is down) */
  EXPECT_NEAR(records.front().u3, 3.3e-3, 0.1e-3);
  EXPECT_NEAR(records.front().u2, 0.0, 1e-6);
  for(const ShaftRecord& r : records) {
    const double target = 0.8 * 60.0 * (1.0 - std::cos(M_PI * r.t / 0.5)) / 2.0;
    EXPECT_NEAR(r.speed, target, 1e-2) << r.t;
  }
}

/* in full: the paper's middle reaches about 0.27 m from the axis (fig.
17), and seen turning with the shaft it ends on a circle of radius about
0.16 m centred about 0.1 m from the axis, opposite the disk's centre of mass
(fig. 18; here the extent of the path after 1.5 s); with the model's 8
elements and with 16 */
TEST(BeamBenchmarks, DISABLED_RotatingShaft) {
  for(int elements : {8, 16}) {
  const std::vector<ShaftRecord> records = RunShaft(2.5, elements);
  ASSERT_FALSE(records.empty());
  double radius = 0.0;
  double low2 = 1e300, high2 = -1e300, low3 = 1e300, high3 = -1e300;
  double next = 0.0;
  for(const ShaftRecord& r : records) {
    radius = std::fmax(radius, std::hypot(r.u2, r.u3));
    if(r.t > 1.5) {
      low2 = std::fmin(low2, r.turned2);
      high2 = std::fmax(high2, r.turned2);
      low3 = std::fmin(low3, r.turned3);
      high3 = std::fmax(high3, r.turned3);
    }
    if(elements == 8 && r.t >= next) {
      std::printf("t %5.2f speed %7.3f u2 %8.4f u3 %8.4f turned %8.4f "
                  "%8.4f\n",
                  r.t, r.speed, r.u2, r.u3, r.turned2, r.turned3);
      next += 0.05;
    }
  }
  std::printf("rotating shaft, %d elements: max distance from the axis %.4f "
              "m (paper about 0.27); turning with the shaft after 1.5 s, "
              "centred at (%.4f, %.4f) m (+z away from the disk's centre of "
              "mass), half widths %.4f and %.4f m (paper about 0.16, centred "
              "about 0.1 from the axis)\n",
              elements, radius, 0.5 * (low2 + high2), 0.5 * (low3 + high3),
              0.5 * (high2 - low2), 0.5 * (high3 - low3));
  }
}

/* the Princeton beam experiment (sect. 2.1): an aluminium strip 0.508 m
long, 3.2 mm thick along y (e_2) and 12.4 mm wide along z (e_3), clamped,
under a dead load P at its tip at the loading angle theta, -P (sin theta
e_2 + cos theta e_3) (the beam's weight neglected, as in the paper). Its
static deflection, by Newton's method on the elastic forces with the
tangent stiffness of body::Ancf::ElasticTangents, the load in ten steps:
the tip's flapwise u_2 and chordwise u_3 displacements and its twist
phi = atan(e_3 . y / e_3 . z) */
struct PrincetonTip {
  double u2 = 0.0, u3 = 0.0, twist = 0.0;
};

static PrincetonTip Princeton(shift::core::body::Ancf& beam, double load,
                              double theta) {
  const int n = int(beam.get_elastic_count());
  /* the tip node's position is the last node's first three coordinates */
  const int tip = n - 9;
  std::vector<double> eta(size_t(n), 0.0), zero(size_t(n), 0.0);
  const int steps = 10;
  for(int step = 1; step <= steps; step++) {
    const double p = load * step / steps;
    /* until the step is that of the forces' round-off (the tangent is by
    differences, so the steps fall linearly, fast) */
    double step_size = 1e300;
    for(int iteration = 0;; iteration++) {
      beam.EvaluateElastic(eta.data(), zero.data(),
                           ksl_screw(0.0, 0.0, 0.0, 0.0, 0.0, 0.0));
      std::vector<double> residual(beam.get_bias_e(), beam.get_bias_e() + n);
      residual[size_t(tip + 1)] -= p * std::sin(theta);
      residual[size_t(tip + 2)] -= p * std::cos(theta);
      if(step_size < 1e-13) {
        break;
      }
      EXPECT_LT(iteration, 30) << "P " << load << " theta " << theta;
      if(iteration >= 30) {
        return {};
      }
      const shift::core::SparseSymmetric* stiffness = nullptr;
      const shift::core::SparseSymmetric* damping = nullptr;
      beam.ElasticTangents(eta.data(), zero.data(), &stiffness, &damping);
      std::vector<double> k = stiffness->Dense();
      EXPECT_EQ(ksl_linalg_cholesky_rmo(k.data(), n), 0);
      std::vector<double> delta(size_t(n), 0.0);
      ksl_linalg_cholesky_solve_rmo(k.data(), residual.data(), delta.data(),
                                    n);
      step_size = 0.0;
      for(int j = 0; j < n; j++) {
        eta[size_t(j)] += delta[size_t(j)];
        step_size = std::fmax(step_size, std::fabs(delta[size_t(j)]));
      }
    }
  }
  PrincetonTip result;
  ksl_SE3_t d;
  beam.EvaluateNode(0, eta.data(), nullptr, &d, nullptr, nullptr);
  result.u2 = d.t.y;
  result.u3 = d.t.z;
  /* the tip section's e_3 is the third column of its rotation */
  result.twist = std::atan2(d.R.at[2][1], d.R.at[2][2]);
  return result;
}

/* at a small load the tip deflects by Timoshenko's linear solution, (P
L^3 / 3 H_33 + P L / K_22) sin theta and (P L^3 / 3 H_22 + P L / K_33)
cos theta, and does not twist; at P_3 = 13.345 N it twists, most near
theta = 45 degrees */
TEST(BeamBenchmarks, PrincetonBeam) {
  auto context = LoadBenchmark("princeton_beam", 0.001);
  shift::core::body::Ancf* beam = Beam(*context, "princeton_beam", "beam");
  ASSERT_NE(beam, nullptr);
  const double l = 0.508, p = 0.01, theta = M_PI / 6.0;
  const PrincetonTip linear = Princeton(*beam, p, theta);
  const double u2 =
    -(p * l * l * l / (3.0 * 2.429) + p * l / 0.6401e6) * std::sin(theta);
  const double u3 =
    -(p * l * l * l / (3.0 * 36.28) + p * l / 0.9039e6) * std::cos(theta);
  EXPECT_NEAR(linear.u2, u2, 2e-3 * std::fabs(u2));
  EXPECT_NEAR(linear.u3, u3, 2e-3 * std::fabs(u3));
  EXPECT_LT(std::fabs(linear.twist), 1e-5);
  const PrincetonTip large = Princeton(*beam, 13.345, M_PI / 4.0);
  EXPECT_GT(std::fabs(large.twist), 0.04);
}

/* in full: the three loads at the loading angles 0 to 90 degrees; the
paper's mean of eight codes for the largest twist at P_3 is 0.06177 rad,
and the experiment's deflections at P_1 are 5.3594 mm chordwise at 0
degrees and 77.635 mm flapwise at 90 */
TEST(BeamBenchmarks, DISABLED_PrincetonBeam) {
  auto context = LoadBenchmark("princeton_beam", 0.001);
  shift::core::body::Ancf* beam = Beam(*context, "princeton_beam", "beam");
  ASSERT_NE(beam, nullptr);
  for(double load : {4.448, 8.896, 13.345}) {
    double largest = 0.0;
    for(int degrees = 0; degrees <= 90; degrees += 15) {
      const PrincetonTip tip = Princeton(*beam, load, degrees * M_PI / 180.0);
      std::printf("P %6.3f N theta %2d: flapwise |u2| %7.3f mm chordwise "
                  "|u3| %7.3f mm twist |phi| %.5f rad\n",
                  load, degrees, 1e3 * std::fabs(tip.u2),
                  1e3 * std::fabs(tip.u3), std::fabs(tip.twist));
      largest = std::fmax(largest, std::fabs(tip.twist));
    }
    /* and the largest twist in steps of one degree */
    double finest = 0.0;
    int at = 0;
    for(int degrees = 0; degrees <= 90; degrees++) {
      const double twist =
        std::fabs(Princeton(*beam, load, degrees * M_PI / 180.0).twist);
      if(twist > finest) {
        finest = twist;
        at = degrees;
      }
    }
    std::printf("P %6.3f N: largest twist %.5f rad at 15 degree steps, "
                "%.5f rad at %d degrees%s\n",
                load, largest, finest, at,
                load > 13.0 ? " (paper 0.06177)" : "");
  }
}
