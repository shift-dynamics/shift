/* The ANCF bodies with the implicit integrators. The tangent stiffness and
damping of the elastic forces of each element (body::Ancf::ElasticTangents:
the cable, the beam and the thin shell here; the layered shells in
test_ancf_tire.cc) against central differences of the elastic forces; and
the examples examples/flex/hose.json (cable), strip.json (beam) and
sheet.json (thin shell) run by HHT with RNCA, ABA and DCA, against ODE113 at
a tight tolerance; damped (Kelvin-Voigt), which makes their highest modes so
stiff that ODE113 takes minutes over 20 ms, HHT takes a few dozen steps. */

#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <string>
#include <vector>

#include <json/json.h>

#include "shift/config.h"
#include "shift/core/body/ancf.h"
#include "shift/core/context.h"
#include "shift/core/integrator/alpha.h"
#include "shift/core/integrator/base.h"
#include "shift/core/sparse_symmetric.h"

/* the example examples/flex/<name>.json with its ANCF body damped by
damping_ratio, the solver and integrator given, over time_span */
static Json::Value AncfExample(const std::string& name, double damping_ratio,
                               const std::string& solver,
                               const std::string& integrator, double time_span,
                               double tolerance) {
  const std::string path =
    std::string(SHIFT_EXAMPLES_DIR) + "/flex/" + name + ".json";
  Json::Value model;
  Json::CharReaderBuilder builder;
  std::string errors;
  std::ifstream file(path);
  EXPECT_TRUE(Json::parseFromStream(builder, file, &model, &errors)) << errors;
  Json::Value& parameters = model["model_parameters"];
  parameters["solvers"][0]["type"] = solver;
  Json::Value& integrators = parameters["integrators"][0];
  integrators["type"] = integrator;
  integrators["time_span"] = time_span;
  integrators["time_step"] = time_span;
  integrators["relative_error"] = tolerance;
  integrators["absolute_error"] = tolerance;
  parameters["loggers"] = Json::Value(Json::arrayValue);
  for(Json::Value& assembly : model["assemblies"]) {
    for(Json::Value& body : assembly["bodies"]) {
      if(body["type"].asString() == "ancf") {
        body["damping_ratio"] = damping_ratio;
      }
    }
  }
  return model;
}

static shift::core::body::Ancf* AncfBody(shift::core::Context& context) {
  for(int i : context.get_elastic_bodies()) {
    if(auto ancf = dynamic_cast<shift::core::body::Ancf*>(
         context.get_active_articulated_bodies()[i])) {
      return ancf;
    }
  }
  return nullptr;
}

/* K and C of ElasticTangents at eta (the rates zero, where the terms
quadratic in them have no derivative) against central differences of the
elastic forces, the bias forces of the elastic coordinates with the
reference frame at rest */
static void ExpectElasticTangents(shift::core::body::Ancf& body,
                                  const std::vector<double>& eta,
                                  double tolerance) {
  const unsigned int n = body.get_elastic_count();
  ASSERT_EQ(eta.size(), size_t(n));
  const std::vector<double> rest(n, 0.0);
  const shift::core::SparseSymmetric* stiffness = nullptr;
  const shift::core::SparseSymmetric* damping = nullptr;
  ASSERT_TRUE(
    body.ElasticTangents(eta.data(), rest.data(), &stiffness, &damping));
  ASSERT_NE(stiffness, nullptr);
  ASSERT_NE(damping, nullptr);
  const std::vector<double> k = stiffness->Dense();
  const std::vector<double> c = damping->Dense();

  const ksl_screw_t at_rest = ksl_screw(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  auto forces = [&](const std::vector<double>& q,
                    const std::vector<double>& q_dot) {
    body.EvaluateElastic(q.data(), q_dot.data(), at_rest);
    return std::vector<double>(body.get_bias_e(), body.get_bias_e() + n);
  };
  double largest[2] = {0.0, 0.0}, error[2] = {0.0, 0.0};
  for(unsigned int j = 0; j < n; j++) {
    for(int velocity = 0; velocity < 2; velocity++) {
      std::vector<double> q_plus(eta), q_minus(eta), rate_plus(rest),
        rate_minus(rest);
      std::vector<double>& plus = velocity ? rate_plus : q_plus;
      std::vector<double>& minus = velocity ? rate_minus : q_minus;
      const double h = 1e-6 * std::fmax(1.0, std::fabs(plus[j]));
      plus[j] += h;
      minus[j] -= h;
      const std::vector<double> f_plus = forces(q_plus, rate_plus);
      const std::vector<double> f_minus = forces(q_minus, rate_minus);
      const std::vector<double>& tangent = velocity ? c : k;
      for(unsigned int i = 0; i < n; i++) {
        const double difference = -(f_plus[i] - f_minus[i]) / (2.0 * h);
        largest[velocity] = std::fmax(largest[velocity], std::fabs(difference));
        error[velocity] =
          std::fmax(error[velocity],
                    std::fabs(tangent[size_t(i) * n + j] - difference));
      }
    }
  }
  EXPECT_GT(largest[0], 0.0);
  EXPECT_GT(largest[1], 0.0);
  EXPECT_LE(error[0], tolerance * largest[0]) << "stiffness";
  EXPECT_LE(error[1], tolerance * largest[1]) << "damping";
}

TEST(AncfImplicit, ElasticTangentsAreTheDifferences) {
  for(const std::string name : {"hose", "strip", "sheet"}) {
    SCOPED_TRACE(name);
    shift::core::Context context;
    context.LoadJSON(AncfExample(name, 0.02, "rnca", "ode113", 0.01, 1e-8),
                     std::string(SHIFT_EXAMPLES_DIR) + "/flex/" + name +
                       ".json");
    shift::core::body::Ancf* body = AncfBody(context);
    ASSERT_NE(body, nullptr);
    /* deformed well beyond the linear range: coordinates of a few
    percent of the elements' length */
    std::vector<double> eta(body->get_elastic_count());
    for(size_t j = 0; j < eta.size(); j++) {
      eta[j] = 2e-3 * std::sin(1.3 * double(j) + 0.4);
    }
    ExpectElasticTangents(*body, eta, 1e-5);
  }
}

/* the end of a run of the example, and the steps the integrator took */
static std::vector<double> RunExample(const std::string& name,
                                      double damping_ratio,
                                      const std::string& solver,
                                      const std::string& integrator,
                                      double time_span, double tolerance,
                                      unsigned int* steps = nullptr) {
  shift::core::Context context;
  context.LoadJSON(AncfExample(name, damping_ratio, solver, integrator,
                               time_span, tolerance),
    std::string(SHIFT_EXAMPLES_DIR) + "/flex/" + name + ".json");
  std::vector<double> y;
  context.set_state_observer(
    [&](double, const std::vector<double>& state) { y = state; });
  context.Simulate();
  if(steps) {
    auto alpha = dynamic_cast<shift::core::integrator::Alpha*>(
      context.get_active_integrators()[0]);
    *steps = alpha ? alpha->get_accepted_steps() : 0u;
  }
  y.resize(context.get_state_count());
  return y;
}

/* HHT with each solver follows ODE113 to its tolerance, the elastic
stiffness in its iteration matrix from the tangents (at 1e-7 the
coordinates differ by 16 times as much: the difference is HHT's error,
which falls as its tolerance to the 2/3); damped, it takes a few dozen
steps */
TEST(AncfImplicit, HhtFollowsOde113) {
  const double time_span = 0.02;
  for(const std::string name : {"hose", "strip", "sheet"}) {
    SCOPED_TRACE(name);
    const std::vector<double> reference =
      RunExample(name, 0.0, "rnca", "ode113", time_span, 1e-9);
    /* the coordinates (no quaternions here), then the velocities */
    const size_t half = reference.size() / 2;
    double moved[2] = {0.0, 0.0};
    for(size_t k = 0; k < reference.size(); k++) {
      moved[k < half ? 0 : 1] =
        std::fmax(moved[k < half ? 0 : 1], std::fabs(reference[k]));
    }
    EXPECT_GT(moved[0], 1e-3);
    for(const std::string solver : {"rnca", "aba", "dca"}) {
      SCOPED_TRACE(solver);
      unsigned int steps = 0;
      const std::vector<double> y =
        RunExample(name, 0.0, solver, "hht", time_span, 1e-9, &steps);
      EXPECT_GT(steps, 0u);
      ASSERT_EQ(y.size(), reference.size());
      double error[2] = {0.0, 0.0};
      for(size_t k = 0; k < y.size(); k++) {
        error[k < half ? 0 : 1] = std::fmax(error[k < half ? 0 : 1],
                                            std::fabs(y[k] - reference[k]));
      }
      EXPECT_LT(error[0], 1e-3 * moved[0]) << "steps " << steps;
      EXPECT_LT(error[1], 1e-2 * moved[1]) << "steps " << steps;
    }
    unsigned int steps = 0;
    RunExample(name, 0.02, "rnca", "hht", time_span, 1e-7, &steps);
    EXPECT_GT(steps, 0u);
    EXPECT_LT(steps, 100u);
  }
}
