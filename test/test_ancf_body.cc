/* body::Ancf: a cable of gradient-deficient ANCF elements, its elastic
coordinates the nodal positions and slopes in the frame of its root. The
elastic forces are the gradient of the strain energy and do not change in a
rigid motion; the stiffness at rest is the cantilever's for a tip load (the
cubic elements are exact for it); a large tip load bends it into the
elastica; clamped, it has the Euler-Bernoulli frequencies and the damping
ratio asked for; the node frames' influence screws and quadratic terms are
the derivatives of their motion; RNCA, ABA and DCA agree; and energy is kept
in a free swing. The thin beam (element beam: position, slope and the
section's angle at each node, Gruber et al. 2013) is checked alike, with its
torsion: the cantilever's compliances about both section axes and in
torsion, the roll into a full circle under a tip moment, the torsional
frequencies, and the error where its axis turns onto its director. */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include <json/json.h>

#include "shift/config.h"
#include "test/separable_sums.h"
#include "shift/core/body/ancf.h"
#include "shift/core/context.h"
#include "shift/core/exception.h"
#include "shift/core/integrator/base.h"
#include "shift/core/jacobian.h"
#include "shift/core/linearization.h"
#include "shift/core/solver/base.h"

#include "ksl/linalg.h"

/* the options of the test cable: along x from the root, of length 1 */
struct CableOptions {
  std::string solver = "rnca";
  std::string integrator = "ode113";
  std::string joint = "rigid"; /*!< at the root: rigid, revolute (y) */
  int elements = 8;
  double gravity = 0.0;
  double damping_ratio = 0.0;
  bool clamped_root = true;
  bool hanging = false; /*!< a body on a revolute joint (x) at the tip */
  bool loop = false;    /*!< the tip pinned (y) to a crank hinged to fixed */
  double time_span = 0.001;
  std::string path = "[[0, 0, 0], [1, 0, 0]]";
  /* a soft hose: radius 0.01, density 1000, E 1e7 */
  std::string section = R"({"radius": 0.01})";
  double density = 1000.0;
  double youngs_modulus = 1.0e7;
  std::string element = "cable";
  std::string section_up; /*!< empty: not given */
  bool attach_tip = false; /*!< the tip frame listed in attachments */
  bool poisson_ratio = true;
  std::string color; /*!< empty: not given */
};

static std::string CableModel(const CableOptions& o) {
  std::stringstream ss;
  ss << std::setprecision(17) << std::showpoint;
  ss << R"({"model_parameters": {"version": "0.2",
  "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
            "time": "seconds"},
  "gravity": [0.0, 0.0, )"
     << o.gravity << R"(], "solvers": [{"type": ")" << o.solver << R"("}],
  "integrators": [{"type": ")"
     << o.integrator << R"(", "time_span": )" << o.time_span << R"(, "time_step": 0.001, "relative_error": 1e-10,
                   "absolute_error": 1e-10}]},
 "assemblies": [{"name": "a",
  "bodies": [{"name": "cable", "type": "ancf", "geometry": [],
    "density": )"
     << o.density << R"(, "element": ")" << o.element
     << R"(", "youngs_modulus": )" << o.youngs_modulus
     << (o.poisson_ratio ? R"(, "poisson_ratio": 0.45)" : "")
     << (o.section_up.empty() ? "" : R"(, "section_up": )" + o.section_up)
     << (o.attach_tip ? R"(, "attachments": [{"frame": "tip"}])" : "")
     << (o.color.empty() ? "" : R"(, "color": )" + o.color)
     << R"(, "section": )" << o.section
     << R"(, "path": )" << o.path << R"(, "element_count": )" << o.elements
     << R"(, "damping_ratio": )" << o.damping_ratio
     << R"(, "clamped_root": )" << (o.clamped_root ? "true" : "false")
     << R"(, "frames": [{"name": "tip", "T": [1.0, 0.0, 0.0]}]})";
  if(o.hanging) {
    ss << R"(,
   {"name": "c", "geometry": [], "center_of_mass": [0.0, 0.05, 0.1],
    "inertia": {"mass": 0.1, "Ixx": 0.0004, "Iyy": 0.0003, "Izz": 0.0002,
                "Ixy": 0.0, "Iyz": 0.00005, "Izx": 0.0}})";
  }
  if(o.loop) {
    ss << R"(,
   {"name": "crank", "geometry": [], "center_of_mass": [0.0, 0.0, -0.15],
    "frames": [{"name": "end", "T": [0.0, 0.0, -0.3]}],
    "inertia": {"mass": 0.2, "Ixx": 0.002, "Iyy": 0.002, "Izz": 0.0001,
                "Ixy": 0.0, "Iyz": 0.0, "Izx": 0.0}})";
  }
  ss << R"(],
  "joints": [{"name": "root", "type": ")"
     << o.joint << R"(", "axis": [0, 1, 0], "initial_velocity": 0.7,
    "parent": [["fixed"], "origin"], "child": [["cable"], "origin"]})";
  if(o.hanging) {
    ss << R"(,
   {"name": "hinge", "type": "revolute", "axis": [1, 0, 0],
    "initial_displacement": 0.4, "initial_velocity": -1.2,
    "parent": [["cable"], "tip"], "child": [["c"], "origin"]})";
  }
  if(o.loop) {
    ss << R"(,
   {"name": "crank_pin", "type": "revolute", "axis": [0, 1, 0],
    "initial_velocity": 0.5,
    "parent": [["fixed"], "crank_hinge"], "child": [["crank"], "origin"]},
   {"name": "tip_pin", "type": "revolute", "axis": [0, 1, 0],
    "parent": [["cable"], "tip"], "child": [["crank"], "end"]})";
  }
  ss << "]}]";
  if(o.loop) {
    ss << R"(, "frames": [{"name": "crank_hinge", "T": [1.0, 0.0, 0.3]}])";
  }
  ss << "}\n";
  return ss.str();
}

static std::unique_ptr<shift::core::Context> LoadCable(const CableOptions& o,
                                                       const std::string& name) {
  const std::string path = testing::TempDir() + "/" + name + ".json";
  {
    std::ofstream file(path);
    file << CableModel(o);
  }
  auto context = std::make_unique<shift::core::Context>();
  context->LoadJSON(path);
  std::remove(path.c_str());
  return context;
}

static shift::core::body::Ancf* Cable(shift::core::Context& context) {
  for(int i : context.get_elastic_bodies()) {
    if(auto ancf = dynamic_cast<shift::core::body::Ancf*>(
         context.get_active_articulated_bodies()[i])) {
      return ancf;
    }
  }
  return nullptr;
}

/* a deformation of the cable: each node moved and its slope turned, by
amplitude */
static std::vector<double> Deformation(const shift::core::body::Ancf& cable,
                                       double amplitude, double phase = 0.0) {
  std::vector<double> eta(cable.get_elastic_count());
  for(size_t j = 0; j < eta.size(); j++) {
    eta[j] = amplitude * std::sin(1.3 * double(j) + 0.4 + phase);
  }
  return eta;
}

/* -dU/d eta: the bias forces with the body at rest */
static std::vector<double> ElasticForce(shift::core::body::Ancf& cable,
                                        const std::vector<double>& eta) {
  const std::vector<double> zero(eta.size(), 0.0);
  cable.EvaluateElastic(eta.data(), zero.data(),
                        ksl_screw(0.0, 0.0, 0.0, 0.0, 0.0, 0.0));
  return std::vector<double>(cable.get_bias_e(),
                             cable.get_bias_e() + eta.size());
}

/* the elastic force is minus the gradient of the strain energy, for a
large deformation of a straight and of a curved cable, clamped or not */
TEST(AncfBody, ElasticForceIsTheEnergyGradient) {
  for(const std::string path :
      {"[[0, 0, 0], [1, 0, 0]]", "[[0, 0, 0], [0.5, 0, 0], [0.5, 0.5, 0.2]]"}) {
    for(bool clamped : {true, false}) {
      CableOptions o;
      o.elements = 4;
      o.path = path;
      o.clamped_root = clamped;
      auto context = LoadCable(o, "ancf_gradient");
      auto cable = Cable(*context);
      ASSERT_NE(cable, nullptr);
      ASSERT_EQ(cable->get_elastic_count(), 24u + (clamped ? 0u : 1u));
      const std::vector<double> eta = Deformation(*cable, 0.05);
      const std::vector<double> force = ElasticForce(*cable, eta);
      double largest = 0.0;
      for(size_t j = 0; j < eta.size(); j++) {
        const double h = 1e-6;
        std::vector<double> plus = eta, minus = eta;
        plus[j] += h;
        minus[j] -= h;
        const double gradient =
          (cable->ElasticEnergy(plus.data()) -
           cable->ElasticEnergy(minus.data())) /
          (2.0 * h);
        largest = std::fmax(largest, std::fabs(gradient));
        EXPECT_NEAR(-force[j], gradient, 1e-6 * std::fmax(1.0, std::fabs(gradient)))
          << path << " " << clamped << " " << j;
      }
      EXPECT_GT(largest, 1.0);
    }
  }
}

/* at rest, a straight or a curved cable has no strain energy and no
elastic force: the undeformed strains are measured from */
TEST(AncfBody, UndeformedCableIsFreeOfStress) {
  CableOptions o;
  o.path = "[[0, 0, 0], [0.4, 0, 0], [0.7, 0.3, 0], [0.7, 0.6, 0.4]]";
  auto context = LoadCable(o, "ancf_rest");
  auto cable = Cable(*context);
  ASSERT_NE(cable, nullptr);
  const std::vector<double> zero(cable->get_elastic_count(), 0.0);
  EXPECT_NEAR(cable->ElasticEnergy(zero.data()), 0.0, 1e-20);
  for(double f : ElasticForce(*cable, zero)) {
    EXPECT_NEAR(f, 0.0, 1e-9);
  }
}

/* turning a deformed straight cable about its root's tangent (x) is a rigid
motion that keeps the root: the energy is unchanged and the forces turn
with the nodes */
TEST(AncfBody, ForcesTurnWithARigidRotation) {
  CableOptions o;
  o.elements = 5;
  auto context = LoadCable(o, "ancf_rigid");
  auto cable = Cable(*context);
  ASSERT_NE(cable, nullptr);
  const std::vector<double> eta = Deformation(*cable, 0.1);
  const double angle = 0.9, c = std::cos(angle), s = std::sin(angle);
  /* each node's position and slope (the root fixed at the origin along x),
  turned about x; their elastic coordinates are their changes */
  std::vector<double> turned(eta.size());
  const unsigned int nodes = cable->get_cable_node_count();
  ASSERT_EQ(eta.size(), 6u * (nodes - 1));
  for(unsigned int i = 1; i < nodes; i++) {
    ksl_vec3_t r, r_x;
    cable->NodeState(i, eta.data(), &r, &r_x);
    const ksl_vec3_t r0 = ksl_vec3(double(i) / (nodes - 1), 0.0, 0.0);
    const ksl_vec3_t r_x0 = ksl_vec3(1.0, 0.0, 0.0);
    const ksl_vec3_t values[2] = {r, r_x};
    const ksl_vec3_t rest[2] = {r0, r_x0};
    for(int part = 0; part < 2; part++) {
      const ksl_vec3_t& x = values[part];
      const ksl_vec3_t y = ksl_vec3(x.x, c * x.y - s * x.z, s * x.y + c * x.z);
      for(int k = 0; k < 3; k++) {
        turned[6 * (i - 1) + 3 * part + k] = y.at[k] - rest[part].at[k];
      }
    }
  }
  EXPECT_NEAR(cable->ElasticEnergy(turned.data()),
              cable->ElasticEnergy(eta.data()),
              1e-10 * cable->ElasticEnergy(eta.data()));
  const std::vector<double> f = ElasticForce(*cable, eta);
  const std::vector<double> g = ElasticForce(*cable, turned);
  for(size_t b = 0; b < eta.size(); b += 3) {
    const double y = c * f[b + 1] - s * f[b + 2];
    const double z = s * f[b + 1] + c * f[b + 2];
    EXPECT_NEAR(g[b], f[b], 1e-8 * std::fmax(1.0, std::fabs(f[b])));
    EXPECT_NEAR(g[b + 1], y, 1e-8 * std::fmax(1.0, std::fabs(y)));
    EXPECT_NEAR(g[b + 2], z, 1e-8 * std::fmax(1.0, std::fabs(z)));
  }
}

/* the stiffness at rest is the cantilever's for a tip load: the cubic
elements are exact for it, for any number of them: a force P along z bends
the tip by P L^3 / 3EI and turns its slope by P L^2 / 2EI, and one along x
stretches it by P L / EA when the root may stretch. A clamped root holds
its slope, so the strain is zero there, and the cable is stiffer along its
length by a part that falls as 1 / elements (11, 3.9 and 1.5 % for 1, 3
and 8) */
TEST(AncfBody, TipStiffnessIsTheCantilevers) {
  for(bool clamped : {true, false}) {
    double previous = 1e300;
    for(int elements : {1, 3, 8}) {
      CableOptions o;
      o.elements = elements;
      o.clamped_root = clamped;
      auto context = LoadCable(o, "ancf_tip_stiffness");
      auto cable = Cable(*context);
      ASSERT_NE(cable, nullptr);
      const int n = int(cable->get_elastic_count());
      std::vector<double> k = cable->get_stiffness().Dense();
      ASSERT_EQ(ksl_linalg_cholesky_rmo(k.data(), n), 0);
      const double r = 0.01, e = o.youngs_modulus;
      const double ea = e * M_PI * r * r;
      const double ei = e * 0.25 * M_PI * r * r * r * r;
      const int tip = n - 6;
      std::vector<double> f(n, 0.0), x(n, 0.0);
      f[tip + 2] = 1.0;
      ksl_linalg_cholesky_solve_rmo(k.data(), f.data(), x.data(), n);
      EXPECT_NEAR(x[tip + 2], 1.0 / (3.0 * ei), 1e-9 / (3.0 * ei)) << elements;
      EXPECT_NEAR(x[tip + 5], 1.0 / (2.0 * ei), 1e-9 / (2.0 * ei)) << elements;
      f.assign(n, 0.0);
      f[tip] = 1.0;
      ksl_linalg_cholesky_solve_rmo(k.data(), f.data(), x.data(), n);
      if(clamped) {
        const double error = 1.0 - x[tip] * ea;
        EXPECT_GT(error, 0.0) << elements;
        EXPECT_LT(error, 0.12 / elements) << elements;
        EXPECT_LT(error, previous) << elements;
        previous = error;
      } else {
        EXPECT_NEAR(x[tip], 1.0 / ea, 1e-9 / ea) << elements;
      }
    }
  }
}

/* the elastica of a cantilever under a tip load P across it, alpha = P L^2
/ EI, from the exact solution: with theta the slope, EI theta'' = -P cos
theta, theta(0) = 0 and theta'(L) = 0, the tip slope theta_0 solves sqrt(2
alpha) = int_0^theta_0 dtheta / sqrt(sin theta_0 - sin theta), and the tip
is at x / L = sqrt(2 sin theta_0 / alpha), y / L = int_0^theta_0 sin theta
dtheta / sqrt(sin theta_0 - sin theta) / sqrt(2 alpha). With sin theta =
sin theta_0 - u^2 the integrals have smooth integrands, integrated here by
Simpson's rule. */
static void Elastica(double alpha, double* x, double* y) {
  auto integrals = [](double theta_0, double* length, double* rise) {
    const double s0 = std::sin(theta_0);
    const double top = std::sqrt(s0);
    const int steps = 20000;
    const double h = top / steps;
    *length = 0.0;
    *rise = 0.0;
    for(int i = 0; i <= steps; i++) {
      const double u = i * h;
      const double sine = s0 - u * u;
      const double cosine = std::sqrt(1.0 - sine * sine);
      const double weight = (i == 0 || i == steps) ? 1.0 : (i % 2 ? 4.0 : 2.0);
      *length += weight * 2.0 / cosine;
      *rise += weight * 2.0 * sine / cosine;
    }
    *length *= h / 3.0;
    *rise *= h / 3.0;
  };
  double low = 1e-9, high = 0.5 * M_PI - 1e-9;
  for(int i = 0; i < 200; i++) {
    const double mid = 0.5 * (low + high);
    double length, rise;
    integrals(mid, &length, &rise);
    (length < std::sqrt(2.0 * alpha) ? low : high) = mid;
  }
  double length, rise;
  integrals(low, &length, &rise);
  *x = std::sqrt(2.0 * std::sin(low) / alpha);
  *y = rise / std::sqrt(2.0 * alpha);
}

/* a large tip load across the cantilever bends it into the elastica: the
static equilibrium dU/d eta = F by Newton's method in load steps, the
Hessian by differences of the elastic forces. The cable is nearly
inextensible (EA L^2 / EI = 1e6), as the elastica is. The tip's error falls
quickly with the elements: across the load, 3.3e-3, 3.3e-4 and 8e-6 L for
alpha = 1 with 4, 8 and 16 elements, and 6.5e-3, 1.2e-3 and 6.7e-5 L for
alpha = 3; 8 are checked. */
TEST(AncfBody, LargeDeflectionIsTheElastica) {
  double x_check, y_check;
  Elastica(1.0, &x_check, &y_check);
  /* the tabulated values (Bisshopp and Drucker 1945) */
  EXPECT_NEAR(y_check, 0.30172, 1e-5);
  EXPECT_NEAR(1.0 - x_check, 0.05643, 1e-5);

  CableOptions o;
  o.elements = 8;
  o.section =
    R"({"area": 1.0e6, "second_moment": 1.0, "polar_moment": 2.0})";
  o.youngs_modulus = 1.0;
  o.density = 1.0e-6;
  auto context = LoadCable(o, "ancf_elastica");
  auto cable = Cable(*context);
  ASSERT_NE(cable, nullptr);
  const int n = int(cable->get_elastic_count());
  const int tip = n - 6;
  std::vector<double> eta(n, 0.0);
  for(double alpha : {1.0, 3.0}) {
    /* from the last equilibrium, in steps of 0.5 */
    const double start = alpha == 1.0 ? 0.0 : 1.0;
    const int steps = int(std::lround((alpha - start) / 0.5));
    for(int step = 1; step <= steps; step++) {
      const double load = start + (alpha - start) * step / steps;
      for(int iteration = 0; iteration < 30; iteration++) {
        std::vector<double> residual = ElasticForce(*cable, eta);
        residual[tip + 2] += load;
        double norm = 0.0;
        for(double r : residual) {
          norm = std::fmax(norm, std::fabs(r));
        }
        if(norm < 1e-10) {
          break;
        }
        /* the Hessian of U, symmetrized */
        std::vector<double> hessian(size_t(n) * n);
        for(int j = 0; j < n; j++) {
          const double h = 1e-7;
          std::vector<double> plus = eta, minus = eta;
          plus[j] += h;
          minus[j] -= h;
          const std::vector<double> fp = ElasticForce(*cable, plus);
          const std::vector<double> fm = ElasticForce(*cable, minus);
          for(int i = 0; i < n; i++) {
            hessian[size_t(i) * n + j] = -(fp[i] - fm[i]) / (2.0 * h);
          }
        }
        for(int i = 0; i < n; i++) {
          for(int j = 0; j < i; j++) {
            const double mean =
              0.5 * (hessian[size_t(i) * n + j] + hessian[size_t(j) * n + i]);
            hessian[size_t(i) * n + j] = hessian[size_t(j) * n + i] = mean;
          }
        }
        ASSERT_EQ(ksl_linalg_cholesky_rmo(hessian.data(), n), 0) << load;
        std::vector<double> delta(n);
        ksl_linalg_cholesky_solve_rmo(hessian.data(), residual.data(),
                                      delta.data(), n);
        for(int i = 0; i < n; i++) {
          eta[i] += delta[i];
        }
      }
    }
    double x, y;
    Elastica(alpha, &x, &y);
    const double tolerance = alpha == 1.0 ? 5e-4 : 2e-3;
    EXPECT_NEAR(1.0 + eta[tip], x, tolerance) << alpha;
    EXPECT_NEAR(eta[tip + 2], y, tolerance) << alpha;
    /* a large deflection: the tip is well below and short of the root */
    EXPECT_GT(y, alpha == 1.0 ? 0.3 : 0.6);
  }
}

/* the frequencies (rad/s) and damping ratios of the linearized model at
rest, ascending */
static void Modes(const CableOptions& o, const std::string& name,
                  std::vector<double>* omega, std::vector<double>* zeta) {
  auto context = LoadCable(o, name);
  std::vector<double> state;
  double time = 0.0;
  context->set_state_observer([&](double t, const std::vector<double>& y) {
    time = t;
    state = y;
  });
  context->Simulate();
  ASSERT_FALSE(state.empty());
  shift::core::Linearization linearization(*context);
  linearization.Compute(time, state);
  std::vector<std::pair<double, double>> modes;
  for(const auto& mode : linearization.Modes()) {
    if(mode.eigenvalue.imag() > 1e-3) {
      const double magnitude = std::abs(mode.eigenvalue);
      modes.emplace_back(magnitude, -mode.eigenvalue.real() / magnitude);
    }
  }
  std::sort(modes.begin(), modes.end());
  for(const auto& [w, z] : modes) {
    omega->push_back(w);
    zeta->push_back(z);
  }
}

/* clamped, the cable has the clamped-free frequencies of Euler-Bernoulli
bending in both planes, from above and closer with more elements (the
consistent mass matrix, the errors falling as h^4: 3.3e-5, 1.2e-3 and 7.7e-3
for the first three modes with 4 elements, 2.4e-6, 8.0e-5 and 6.1e-4 with
8); with a damping ratio, the lowest mode is damped by
it and the higher ones in proportion to their frequency */
TEST(AncfBody, ClampedFrequenciesAndDamping) {
  static constexpr double kClamped[3] = {1.87510406871196, 4.69409113297417,
                                         7.85475743823761};
  const double r = 0.01, e = 1.0e7, density = 1000.0;
  const double ei = e * 0.25 * M_PI * r * r * r * r;
  const double mu = density * M_PI * r * r;
  std::vector<double> previous;
  for(int elements : {4, 8}) {
    CableOptions o;
    o.elements = elements;
    std::vector<double> omega, zeta;
    Modes(o, "ancf_frequencies", &omega, &zeta);
    ASSERT_GE(omega.size(), 6u);
    const double tolerance[2][3] = {{5e-5, 2e-3, 1e-2}, {5e-6, 2e-4, 1e-3}};
    for(int m = 0; m < 3; m++) {
      const double exact = kClamped[m] * kClamped[m] * std::sqrt(ei / mu);
      for(int plane = 0; plane < 2; plane++) {
        const int k = 2 * m + plane;
        EXPECT_GE(omega[k], exact * (1.0 - 1e-9)) << elements << " " << m;
        EXPECT_NEAR(omega[k], exact, tolerance[elements == 8][m] * exact)
          << elements << " " << m;
        if(!previous.empty()) {
          EXPECT_LE(omega[k], previous[k] * (1.0 + 1e-9));
        }
      }
    }
    previous = omega;
  }

  CableOptions o;
  o.elements = 8;
  o.damping_ratio = 0.02;
  std::vector<double> omega, zeta;
  Modes(o, "ancf_damping", &omega, &zeta);
  ASSERT_GE(omega.size(), 6u);
  const double omega_1 = kClamped[0] * kClamped[0] * std::sqrt(ei / mu);
  EXPECT_NEAR(zeta[0], 0.02, 1e-4);
  EXPECT_NEAR(zeta[1], 0.02, 1e-4);
  for(int k = 2; k < 6; k++) {
    EXPECT_NEAR(zeta[k], 0.02 * omega[k] / omega_1, 2e-3 * omega[k] / omega_1)
      << k;
  }
}

/* the influence screws of node frame 0 are the derivatives of its
displacement in the elastic coordinates, and its quadratic term the
derivative of the influence screws along the rates */
static void ExpectNodeKinematics(const shift::core::body::Ancf& cable,
                                 const std::vector<double>& eta,
                                 const std::vector<double>& eta_dot,
                                 const std::string& name) {
  const size_t n = cable.get_elastic_count();
  ksl_SE3_t d;
  std::vector<ksl_screw_t> h(n);
  ksl_screw_t gamma;
  cable.EvaluateNode(0, eta.data(), eta_dot.data(), &d, h.data(), &gamma);
  const double step = 1e-6;
  for(size_t j = 0; j < n; j++) {
    std::vector<double> plus = eta, minus = eta;
    plus[j] += step;
    minus[j] -= step;
    ksl_SE3_t dp, dm;
    cable.EvaluateNode(0, plus.data(), nullptr, &dp, nullptr, nullptr);
    cable.EvaluateNode(0, minus.data(), nullptr, &dm, nullptr, nullptr);
    /* the velocity of the frame's origin, h.lin + h.ang x x */
    ksl_vec3_t moment, velocity;
    ksl_cross_vv(&h[j].ang, &d.t, &moment);
    ksl_add_vv(&h[j].lin, &moment, &velocity);
    for(int c = 0; c < 3; c++) {
      EXPECT_NEAR(velocity.at[c], (dp.t.at[c] - dm.t.at[c]) / (2.0 * step),
                  1e-6)
        << name << " " << j;
    }
    /* the angular velocity: (R+ - R-) R^T / 2 step, its axial vector */
    double w[3][3];
    for(int row = 0; row < 3; row++) {
      for(int col = 0; col < 3; col++) {
        w[row][col] = 0.0;
        for(int m = 0; m < 3; m++) {
          w[row][col] += (dp.R.at[m][row] - dm.R.at[m][row]) *
                         d.R.at[m][col] / (2.0 * step);
        }
      }
    }
    EXPECT_NEAR(h[j].ang.x, w[2][1], 1e-6) << name << " " << j;
    EXPECT_NEAR(h[j].ang.y, w[0][2], 1e-6) << name << " " << j;
    EXPECT_NEAR(h[j].ang.z, w[1][0], 1e-6) << name << " " << j;
  }
  /* gamma = sum_j (dh_j / d eta . eta_dot) eta_dot_j */
  std::vector<double> plus = eta, minus = eta;
  for(size_t j = 0; j < n; j++) {
    plus[j] += step * eta_dot[j];
    minus[j] -= step * eta_dot[j];
  }
  std::vector<ksl_screw_t> hp(n), hm(n);
  ksl_SE3_t dp;
  cable.EvaluateNode(0, plus.data(), nullptr, &dp, hp.data(), nullptr);
  cable.EvaluateNode(0, minus.data(), nullptr, &dp, hm.data(), nullptr);
  double expected[6] = {};
  double size = 0.0;
  for(size_t j = 0; j < n; j++) {
    for(int c = 0; c < 6; c++) {
      expected[c] += (hp[j].at[c] - hm[j].at[c]) / (2.0 * step) * eta_dot[j];
    }
  }
  for(int c = 0; c < 6; c++) {
    EXPECT_NEAR(gamma.at[c], expected[c], 1e-6) << name << " " << c;
    size = std::fmax(size, std::fabs(expected[c]));
  }
  EXPECT_GT(size, 0.1) << name;
}

/* the node frame at the tip of a curved cable, deformed and moving, with
the root clamped or free to stretch */
TEST(AncfBody, NodeKinematicsMatchDifferences) {
  for(bool clamped : {true, false}) {
    CableOptions o;
    o.elements = 3;
    o.joint = "revolute";
    o.hanging = true;
    o.clamped_root = clamped;
    o.path = "[[0, 0, 0], [0.6, 0, 0], [1.0, 0.0, 0.3]]";
    auto context = LoadCable(o, "ancf_node");
    auto cable = Cable(*context);
    ASSERT_NE(cable, nullptr);
    ASSERT_EQ(cable->get_node_count(), 1u);
    EXPECT_EQ(cable->get_node_cable_node(0), 3u);
    ExpectNodeKinematics(*cable, Deformation(*cable, 0.15),
                         Deformation(*cable, 0.8, 1.0),
                         clamped ? "clamped" : "stretching");
  }
}

/* bent into a half circle, its tip turned back along -x, the cable's tip
frame is defined: turned half a turn about y, and its kinematics still the
derivatives of its motion */
TEST(AncfBody, NodeFrameTurnsPastHalfATurn) {
  CableOptions o;
  o.elements = 6;
  o.joint = "revolute";
  o.hanging = true;
  auto context = LoadCable(o, "ancf_half_turn");
  auto cable = Cable(*context);
  ASSERT_NE(cable, nullptr);
  const unsigned int nodes = cable->get_cable_node_count();
  std::vector<double> eta(cable->get_elastic_count(), 0.0);
  const double radius = 1.0 / M_PI;
  for(unsigned int i = 1; i < nodes; i++) {
    const double theta = M_PI * double(i) / double(nodes - 1);
    const double target[6] = {radius * std::sin(theta), 0.0,
                              radius * (1.0 - std::cos(theta)),
                              std::cos(theta), 0.0, std::sin(theta)};
    const double rest[6] = {double(i) / double(nodes - 1), 0.0, 0.0,
                            1.0, 0.0, 0.0};
    for(int c = 0; c < 6; c++) {
      eta[6 * (i - 1) + c] = target[c] - rest[c];
    }
  }
  ksl_SE3_t d;
  cable->EvaluateNode(0, eta.data(), nullptr, &d, nullptr, nullptr);
  /* x -> -x and z -> -z: a half turn about y */
  const double expected[3][3] = {{-1, 0, 0}, {0, 1, 0}, {0, 0, -1}};
  for(int row = 0; row < 3; row++) {
    for(int col = 0; col < 3; col++) {
      EXPECT_NEAR(d.R.at[col][row], expected[row][col], 1e-9)
        << row << " " << col;
    }
  }
  EXPECT_NEAR(d.t.x, 0.0, 1e-9);
  EXPECT_NEAR(d.t.z, 2.0 * radius, 1e-9);
  ExpectNodeKinematics(*cable, eta, Deformation(*cable, 0.8, 1.0),
                       "half turn");
}

/* the state of a run of the pinned cable with a body hanging from its tip,
under gravity: deformed and moving */
static std::vector<double> SwingState(const std::string& name) {
  CableOptions o;
  o.joint = "revolute";
  o.hanging = true;
  o.gravity = 9.81;
  o.elements = 4;
  o.time_span = 0.05;
  auto context = LoadCable(o, name);
  std::vector<double> last;
  context->set_state_observer(
    [&last](double, const std::vector<double>& y) { last = y; });
  context->Simulate();
  return last;
}

/* deformed and moving, the cable gives the same state derivatives in RNCA,
ABA and DCA */
TEST(AncfBody, SolversAgree) {
  const std::vector<double> state = SwingState("ancf_swing");
  ASSERT_FALSE(state.empty());
  std::vector<std::vector<double>> derivatives;
  for(const std::string solver : {"rnca", "aba", "dca"}) {
    CableOptions o;
    o.joint = "revolute";
    o.hanging = true;
    o.gravity = 9.81;
    o.elements = 4;
    o.solver = solver;
    auto context = LoadCable(o, "ancf_solvers_" + solver);
    context->get_active_integrators()[0]->Initialize();
    auto s = (*context)["model_parameters"]["solvers"][0]
               .get_data<shift::core::solver::Base>();
    s->Initialize();
    std::vector<double> y(context->get_state_count() +
                            context->get_auxiliary_state_count(),
                          0.0);
    ASSERT_GE(state.size(), size_t(context->get_state_count()));
    std::copy(state.begin(), state.begin() + context->get_state_count(),
              y.begin());
    std::vector<double> dy(y.size(), 0.0);
    ASSERT_FALSE(s->Solve(0.05, y, dy)) << solver;
    derivatives.push_back(dy);
  }
  double largest = 0.0;
  for(size_t k = 0; k < derivatives[0].size(); k++) {
    const double reference = derivatives[0][k];
    largest = std::fmax(largest, std::fabs(reference));
    for(size_t s = 1; s < derivatives.size(); s++) {
      EXPECT_NEAR(derivatives[s][k], reference,
                  1e-8 * std::fmax(1.0, std::fabs(reference)))
        << s << " " << k;
    }
  }
  EXPECT_GT(largest, 1.0);
}

/* undamped, the pinned cable and the body hanging from it keep their
energy, kinetic, gravitational and strain, over a short swing */
TEST(AncfBody, EnergyIsConserved) {
  CableOptions o;
  o.joint = "revolute";
  o.hanging = true;
  o.gravity = 9.81;
  o.elements = 4;
  o.time_span = 0.1;
  for(const std::string solver : {"rnca", "aba"}) {
    o.solver = solver;
    auto context = LoadCable(o, "ancf_energy_" + solver);
    auto cable = Cable(*context);
    ASSERT_NE(cable, nullptr);
    auto solve = [&](double t, const std::vector<double>& state) {
      std::copy(state.begin(), state.begin() + context->get_q_count(),
                context->get_q().begin());
      std::copy(state.begin() + context->get_q_count(),
                state.begin() + context->get_state_count(),
                context->get_dq());
      auto s = (*context)["model_parameters"]["solvers"][0]
                 .get_data<shift::core::solver::Base>();
      std::vector<double> y(state.begin(),
                            state.begin() + context->get_state_count());
      y.resize(context->get_state_count() +
               context->get_auxiliary_state_count());
      std::vector<double> dy(y.size(), 0.0);
      EXPECT_FALSE(s->Solve(t, y, dy));
    };
    auto energy = [&]() {
      const double* q = context->get_q().data();
      return context->KineticEnergy() +
             context->GravitationalPotentialEnergy() +
             cable->ElasticEnergy(q + cable->get_elastic_q_index());
    };
    context->get_active_integrators()[0]->Initialize();
    (*context)["model_parameters"]["solvers"][0]
      .get_data<shift::core::solver::Base>()
      ->Initialize();
    std::vector<double> initial_state(context->get_state_count());
    std::copy(context->get_q().begin(), context->get_q().end(),
              initial_state.begin());
    std::copy(context->get_dq(), context->get_dq() + context->get_dq_count(),
              initial_state.begin() + context->get_q_count());
    solve(0.0, initial_state);
    const double initial = energy();
    const double kinetic = context->KineticEnergy();
    std::vector<double> last;
    double strain = 0.0;
    context->set_state_observer([&](double, const std::vector<double>& y) {
      last = y;
      strain = std::fmax(
        strain, cable->ElasticEnergy(y.data() + cable->get_elastic_q_index()));
    });
    context->Simulate();
    ASSERT_FALSE(last.empty());
    solve(o.time_span, last);
    EXPECT_GT(kinetic, 0.01) << solver;
    EXPECT_GT(strain, 1e-4 * kinetic) << solver;
    EXPECT_NEAR(energy(), initial, 1e-6 * std::fabs(initial) + 1e-7 * kinetic)
      << solver;
  }
}

/* the cable clamped at its root and pinned at its tip to a crank closes a
loop: the factorization takes some of its elastic coordinates as dependent,
and the run keeps the tip on the crank */
TEST(AncfBody, LoopThroughTheCable) {
  CableOptions o;
  o.loop = true;
  o.elements = 4;
  o.gravity = 9.81;
  o.time_span = 0.02;
  auto context = LoadCable(o, "ancf_loop");
  auto cable = Cable(*context);
  ASSERT_NE(cable, nullptr);
  std::vector<double> last;
  context->set_state_observer(
    [&last](double, const std::vector<double>& y) { last = y; });
  context->Simulate();
  ASSERT_FALSE(last.empty());
  const auto& jacobian = context->get_jacobian();
  ASSERT_EQ(jacobian.get_substructures().size(), 1u);
  const auto& dependent = jacobian.get_is_dependent_po1();
  int elastic_dependent = 0;
  for(unsigned int m = 0; m < cable->get_elastic_count(); m++) {
    elastic_dependent += dependent[cable->get_elastic_dq_index() + m];
  }
  EXPECT_GE(elastic_dependent, 1);
  /* the tip (node 4) and the crank's end, in the fixed frame: the crank
  turns about y at (1, 0, 0.3), its end 0.3 along its -z */
  const int q_crank = [&]() {
    for(auto joint : context->get_active_joints()) {
      if(joint->get_name() == "crank_pin") {
        return joint->get_q_index();
      }
    }
    return -1;
  }();
  ASSERT_GE(q_crank, 0);
  const double angle = last[size_t(q_crank)];
  const ksl_vec3_t end = ksl_vec3(1.0 - 0.3 * std::sin(angle), 0.0,
                                  0.3 - 0.3 * std::cos(angle));
  ksl_vec3_t tip, slope;
  cable->CablePoint(3, 1.0, last.data() + cable->get_elastic_q_index(), &tip,
                    &slope);
  EXPECT_GT(std::fabs(angle), 1e-4);
  for(int c = 0; c < 3; c++) {
    EXPECT_NEAR(tip.at[c], end.at[c], 1e-6) << c;
  }
}

/* what a model file may not ask of a cable */
TEST(AncfBody, RefusesWhatItCannotModel) {
  auto refused = [](const CableOptions& o, const std::string& needle) {
    try {
      LoadCable(o, "ancf_refused");
    } catch(const shift::core::Exception& e) {
      EXPECT_NE(std::string(e.what()).find(needle), std::string::npos)
        << e.what();
      return;
    }
    ADD_FAILURE() << "loaded: " << needle;
  };
  CableOptions o;
  o.section = R"({"area": 1.0})";
  refused(o, "section");
  o = CableOptions();
  o.path = "[[0, 0, 0]]";
  refused(o, "path");
  o = CableOptions();
  o.elements = 0;
  refused(o, "element_count");
  o = CableOptions();
  o.color = "[0.5, 0.5]";
  refused(o, "color");
  o.color = "[0.5, 1.5, 0.5]";
  refused(o, "color");
}

/* the color the viewer draws the body in, kept as given, and none when
not given */
TEST(AncfBody, KeepsItsColor) {
  CableOptions o;
  auto context = LoadCable(o, "ancf_no_color");
  ASSERT_NE(Cable(*context), nullptr);
  EXPECT_TRUE(Cable(*context)->get_color().empty());
  o.color = "[0.05, 0.1, 0.3]";
  context = LoadCable(o, "ancf_color");
  ASSERT_NE(Cable(*context), nullptr);
  EXPECT_EQ(Cable(*context)->get_color(),
            (std::vector<double>{0.05, 0.1, 0.3}));
}

/* the beam's tests: element beam, the tip frame a node */
static CableOptions BeamOptions() {
  CableOptions o;
  o.element = "beam";
  o.attach_tip = true;
  return o;
}

/* a deformation of the beam that turns the sections too */
static std::vector<double> BeamDeformation(const shift::core::body::Ancf& beam,
                                           double amplitude,
                                           double phase = 0.0) {
  return Deformation(beam, amplitude, phase);
}

/* the mass blocks and quadratic forces of the cable and of the beam (whose
sections are summed apart) summed by classes of coordinates are those summed
over the points (body::Flex, Separable shapes) */
TEST(AncfBeam, SeparableSumsAreThePointSums) {
  for(const std::string element : {"cable", "beam"}) {
    SCOPED_TRACE(element);
    CableOptions o = element == "beam" ? BeamOptions() : CableOptions();
    auto context = LoadCable(o, "separable_" + element);
    shift::core::body::Ancf* body = Cable(*context);
    ASSERT_NE(body, nullptr);
    ExpectSeparableSumsArePointSums(body, Deformation(*body, 0.05),
                                    Deformation(*body, 0.7, 0.8));
  }
}

/* the beam's elastic force is minus the gradient of its strain energy, for a
large deformation of a straight and of a curved beam, clamped or not, and
its stiffness at rest the Hessian of the energy there */
TEST(AncfBeam, ElasticForceIsTheEnergyGradient) {
  for(const std::string path :
      {"[[0, 0, 0], [1, 0, 0]]", "[[0, 0, 0], [0.5, 0, 0], [0.5, 0.5, 0.2]]"}) {
    for(bool clamped : {true, false}) {
      CableOptions o = BeamOptions();
      o.elements = 4;
      o.path = path;
      o.clamped_root = clamped;
      auto context = LoadCable(o, "beam_gradient");
      auto beam = Cable(*context);
      ASSERT_NE(beam, nullptr);
      ASSERT_TRUE(beam->is_beam());
      const size_t n = beam->get_elastic_count();
      ASSERT_EQ(n, 28u + (clamped ? 0u : 1u));
      const std::vector<double> eta = BeamDeformation(*beam, 0.05);
      const std::vector<double> force = ElasticForce(*beam, eta);
      double largest = 0.0;
      for(size_t j = 0; j < n; j++) {
        const double h = 1e-6;
        std::vector<double> plus = eta, minus = eta;
        plus[j] += h;
        minus[j] -= h;
        const double gradient = (beam->ElasticEnergy(plus.data()) -
                                 beam->ElasticEnergy(minus.data())) /
                                (2.0 * h);
        largest = std::fmax(largest, std::fabs(gradient));
        EXPECT_NEAR(-force[j], gradient,
                    1e-6 * std::fmax(1.0, std::fabs(gradient)))
          << path << " " << clamped << " " << j;
      }
      EXPECT_GT(largest, 0.1);
      /* at rest: no energy, no force, and K = -dF/d eta */
      const std::vector<double> zero(n, 0.0);
      EXPECT_NEAR(beam->ElasticEnergy(zero.data()), 0.0, 1e-20);
      for(double f : ElasticForce(*beam, zero)) {
        EXPECT_NEAR(f, 0.0, 1e-9);
      }
      const std::vector<double>& K = beam->get_stiffness().Dense();
      for(size_t j = 0; j < n; j++) {
        const double h = 1e-6;
        std::vector<double> plus = zero, minus = zero;
        plus[j] = h;
        minus[j] = -h;
        const std::vector<double> fp = ElasticForce(*beam, plus);
        const std::vector<double> fm = ElasticForce(*beam, minus);
        for(size_t i = 0; i < n; i++) {
          const double expected = -(fp[i] - fm[i]) / (2.0 * h);
          EXPECT_NEAR(K[i * n + j], expected,
                      1e-6 * std::fmax(1.0, std::fabs(expected)))
            << path << " " << i << " " << j;
        }
      }
    }
  }
}

/* a rectangular cantilever, 0.01 wide (along y, its e_2) and 0.02 high
(along z, e_3): the cubic elements are exact for a tip load, which bends it
by P L^3 / 3EI about each axis (I_2 = w h^3 / 12 for a load along z, I_3 =
h w^3 / 12 along y) and turns its slope by P L^2 / 2EI; the linear angle is
exact for a tip torque, which twists it by T L / GJ, J Saint-Venant's
constant of the rectangle (0.1406 a^4 for a square, 0.2287 h w^3 for h = 2
w, as tabulated by Timoshenko and Goodier); unclamped, a load
along x stretches it by P L / EA */
TEST(AncfBeam, TipStiffnessIsTheCantilevers) {
  EXPECT_NEAR(shift::core::body::AncfSection::RectangleTorsion(1.0, 1.0),
              0.1406, 1e-4);
  EXPECT_NEAR(shift::core::body::AncfSection::RectangleTorsion(1.0, 2.0),
              2.0 * 0.2287, 1e-4);
  for(bool clamped : {true, false}) {
    for(int elements : {1, 3}) {
      CableOptions o = BeamOptions();
      o.elements = elements;
      o.clamped_root = clamped;
      o.section = R"({"width": 0.01, "height": 0.02})";
      auto context = LoadCable(o, "beam_tip_stiffness");
      auto beam = Cable(*context);
      ASSERT_NE(beam, nullptr);
      const int n = int(beam->get_elastic_count());
      std::vector<double> k = beam->get_stiffness().Dense();
      ASSERT_EQ(ksl_linalg_cholesky_rmo(k.data(), n), 0);
      const double w = 0.01, h = 0.02, e = o.youngs_modulus;
      const double g = e / (2.0 * 1.45);
      const double ei2 = e * w * h * h * h / 12.0;
      const double ei3 = e * h * w * w * w / 12.0;
      const double gj =
        g * shift::core::body::AncfSection::RectangleTorsion(w, h);
      const double ea = e * w * h;
      const int tip = n - 7;
      auto solve = [&](int c) {
        std::vector<double> f(n, 0.0), x(n, 0.0);
        f[tip + c] = 1.0;
        ksl_linalg_cholesky_solve_rmo(k.data(), f.data(), x.data(), n);
        return x;
      };
      std::vector<double> x = solve(2);
      EXPECT_NEAR(x[tip + 2], 1.0 / (3.0 * ei2), 1e-9 / (3.0 * ei2));
      EXPECT_NEAR(x[tip + 5], 1.0 / (2.0 * ei2), 1e-9 / (2.0 * ei2));
      x = solve(1);
      EXPECT_NEAR(x[tip + 1], 1.0 / (3.0 * ei3), 1e-9 / (3.0 * ei3));
      EXPECT_NEAR(x[tip + 4], 1.0 / (2.0 * ei3), 1e-9 / (2.0 * ei3));
      x = solve(6);
      EXPECT_NEAR(x[tip + 6], 1.0 / gj, 1e-9 / gj);
      EXPECT_NEAR(x[tip + 2], 0.0, 1e-12 / gj);
      if(!clamped) {
        x = solve(0);
        EXPECT_NEAR(x[tip], 1.0 / ea, 1e-9 / ea);
      }
    }
  }
}

/* a tip moment M = 2 pi EI_3 / L about z rolls the cantilever into a full
circle, its tip back at the root and its frame turned a full turn (Gruber et
al. 2013, sect. 6.4): static equilibrium by Newton's method in load steps,
the moment's work M . W(eta), in the plane of the bending (x, y), where a
moment about a fixed axis is conservative. The tip falls short of the root
by 1.557e-3 L with 8 elements and 9.62e-5 L with 16, converging as h^4 (the
paper gives 1.332e-3 and 9.07e-5 L; its quadrature is not stated) */
static void RollIntoACircle(int elements, double* short_of_root,
                            double* aside, double* turn,
                            const std::string& element = "beam") {
  CableOptions o = BeamOptions();
  o.element = element;
  o.elements = elements;
  auto context = LoadCable(o, element + "_circle");
  auto beam = Cable(*context);
  ASSERT_NE(beam, nullptr);
  ASSERT_EQ(beam->get_node_count(), 1u);
  const int n = int(beam->get_elastic_count());
  /* per node r and r_x (the beam's angle after), or r, r_2 and r_3 */
  const int per_node = element == "shear_beam" ? 9 : 7;
  const int tip = n - per_node;
  const double r = 0.01;
  const double ei = o.youngs_modulus * 0.25 * M_PI * r * r * r * r;
  /* the generalized force of a moment M about z on the tip's section */
  auto residual = [&](const std::vector<double>& eta, double moment) {
    std::vector<double> f = ElasticForce(*beam, eta);
    ksl_SE3_t d;
    std::vector<ksl_screw_t> h(static_cast<size_t>(n));
    beam->EvaluateNode(0, eta.data(), nullptr, &d, h.data(), nullptr);
    for(int j = 0; j < n; j++) {
      f[j] += moment * h[j].ang.z;
    }
    return f;
  };
  std::vector<int> planar;
  for(int j = 0; j < n; j++) {
    const int c = j % per_node;
    if(c == 0 || c == 1 || c == 3 || c == 4) {
      planar.push_back(j);
    }
  }
  const int p = int(planar.size());
  std::vector<double> eta(size_t(n), 0.0);
  const int steps = 16;
  for(int step = 1; step <= steps; step++) {
    const double moment = 2.0 * M_PI * ei * step / steps;
    /* the Hessian kept while the residual halves at each iteration */
    std::vector<double> hessian;
    double previous = 1e300;
    for(int iteration = 0; iteration < 100; iteration++) {
      const std::vector<double> full = residual(eta, moment);
      std::vector<double> f(static_cast<size_t>(p));
      double norm = 0.0;
      for(int a = 0; a < p; a++) {
        f[a] = full[planar[a]];
        norm = std::fmax(norm, std::fabs(f[a]));
      }
      if(norm < 1e-11) {
        break;
      }
      if(hessian.empty() || norm > 0.5 * previous) {
      hessian.assign(size_t(p) * p, 0.0);
      for(int b = 0; b < p; b++) {
        const double h = 1e-7;
        std::vector<double> plus = eta, minus = eta;
        plus[planar[b]] += h;
        minus[planar[b]] -= h;
        const std::vector<double> fp = residual(plus, moment);
        const std::vector<double> fm = residual(minus, moment);
        for(int a = 0; a < p; a++) {
          hessian[size_t(a) * p + b] =
            -(fp[planar[a]] - fm[planar[a]]) / (2.0 * h);
        }
      }
      for(int a = 0; a < p; a++) {
        for(int b = 0; b < a; b++) {
          const double mean =
            0.5 * (hessian[size_t(a) * p + b] + hessian[size_t(b) * p + a]);
          hessian[size_t(a) * p + b] = hessian[size_t(b) * p + a] = mean;
        }
      }
      ASSERT_EQ(ksl_linalg_cholesky_rmo(hessian.data(), p), 0) << step;
      }
      ASSERT_LT(iteration, 99) << step;
      previous = norm;
      std::vector<double> delta(static_cast<size_t>(p));
      ksl_linalg_cholesky_solve_rmo(hessian.data(), f.data(), delta.data(), p);
      for(int a = 0; a < p; a++) {
        eta[planar[a]] += delta[a];
      }
    }
  }
  /* the tip at 1 + eta along x */
  *short_of_root = 1.0 + eta[tip];
  *aside = eta[tip + 1];
  EXPECT_NEAR(eta[tip + 2], 0.0, 1e-12);
  ksl_SE3_t d;
  beam->EvaluateNode(0, eta.data(), nullptr, &d, nullptr, nullptr);
  /* the largest departure of the tip's frame from its own orientation */
  *turn = 0.0;
  for(int c = 0; c < 3; c++) {
    *turn = std::fmax(*turn, 1.0 - d.R.at[c][c]);
  }
}

TEST(AncfBeam, TipMomentRollsItIntoACircle) {
  double x8, y8, turn8, x16, y16, turn16;
  RollIntoACircle(8, &x8, &y8, &turn8);
  RollIntoACircle(16, &x16, &y16, &turn16);
  EXPECT_NEAR(x8, -1.557e-3, 1e-6);
  EXPECT_NEAR(x16, -9.62e-5, 1e-7);
  EXPECT_GT(x8 / x16, 15.0);
  EXPECT_LT(std::fabs(y8), 1e-4);
  EXPECT_LT(std::fabs(y16), 2e-6);
  EXPECT_LT(turn8, 1e-4);
  EXPECT_LT(turn16, turn8);
}

/* with sections much stiffer in bending than in torsion, the lowest modes
of the clamped beam are its torsional ones, (2m - 1) pi / 2L sqrt(GJ / rho
I_p), I_p = I_2 + I_3, from above (the linear angle and the consistent
inertia: errors 1.6e-3, 1.4e-2 and 4e-2 for the first three with 8
elements) */
TEST(AncfBeam, TorsionalFrequencies) {
  CableOptions o = BeamOptions();
  o.attach_tip = false;
  o.elements = 8;
  const double i = 1.0e-5, j = 1.0e-8;
  std::stringstream section;
  section << R"({"area": 3.0e-4, "second_moments": [)" << i << ", " << i
          << R"(], "torsion_constant": )" << j << "}";
  o.section = section.str();
  std::vector<double> omega, zeta;
  Modes(o, "beam_torsion", &omega, &zeta);
  ASSERT_GE(omega.size(), 3u);
  const double g = o.youngs_modulus / (2.0 * 1.45);
  const double base = 0.5 * M_PI * std::sqrt(g * j / (o.density * 2.0 * i));
  const double tolerance[3] = {3e-3, 2e-2, 6e-2};
  for(int m = 0; m < 3; m++) {
    const double exact = (2 * m + 1) * base;
    EXPECT_GE(omega[m], exact * (1.0 - 1e-9)) << m;
    EXPECT_NEAR(omega[m], exact, tolerance[m] * exact) << m;
  }
}

/* the tip frame of a curved beam, deformed, twisted and moving, with the
root clamped or free to stretch: its influence screws and quadratic term
are the derivatives of its motion */
TEST(AncfBeam, NodeKinematicsMatchDifferences) {
  for(bool clamped : {true, false}) {
    CableOptions o = BeamOptions();
    o.elements = 3;
    o.joint = "revolute";
    o.hanging = true;
    o.clamped_root = clamped;
    o.path = "[[0, 0, 0], [0.6, 0, 0], [1.0, 0.0, 0.3]]";
    auto context = LoadCable(o, "beam_node");
    auto beam = Cable(*context);
    ASSERT_NE(beam, nullptr);
    ASSERT_EQ(beam->get_node_count(), 1u);
    ExpectNodeKinematics(*beam, BeamDeformation(*beam, 0.15),
                         BeamDeformation(*beam, 0.8, 1.0),
                         clamped ? "clamped" : "stretching");
  }
}

/* the beam pinned at its root with a body hanging from its tip, under
gravity, run briefly: its state, deformed and moving */
static CableOptions BeamSwing() {
  CableOptions o = BeamOptions();
  o.attach_tip = false;
  o.joint = "revolute";
  o.hanging = true;
  o.gravity = 9.81;
  o.elements = 4;
  o.section = R"({"width": 0.02, "height": 0.01})";
  return o;
}

/* deformed and moving, the beam gives the same state derivatives in RNCA,
ABA and DCA */
TEST(AncfBeam, SolversAgree) {
  CableOptions o = BeamSwing();
  o.time_span = 0.05;
  std::vector<double> state;
  {
    auto context = LoadCable(o, "beam_swing");
    context->set_state_observer(
      [&state](double, const std::vector<double>& y) { state = y; });
    context->Simulate();
  }
  ASSERT_FALSE(state.empty());
  std::vector<std::vector<double>> derivatives;
  for(const std::string solver : {"rnca", "aba", "dca"}) {
    o.solver = solver;
    auto context = LoadCable(o, "beam_solvers_" + solver);
    context->get_active_integrators()[0]->Initialize();
    auto s = (*context)["model_parameters"]["solvers"][0]
               .get_data<shift::core::solver::Base>();
    s->Initialize();
    std::vector<double> y(context->get_state_count() +
                            context->get_auxiliary_state_count(),
                          0.0);
    ASSERT_GE(state.size(), size_t(context->get_state_count()));
    std::copy(state.begin(), state.begin() + context->get_state_count(),
              y.begin());
    std::vector<double> dy(y.size(), 0.0);
    ASSERT_FALSE(s->Solve(0.05, y, dy)) << solver;
    derivatives.push_back(dy);
  }
  double largest = 0.0;
  for(size_t k = 0; k < derivatives[0].size(); k++) {
    const double reference = derivatives[0][k];
    largest = std::fmax(largest, std::fabs(reference));
    for(size_t s = 1; s < derivatives.size(); s++) {
      EXPECT_NEAR(derivatives[s][k], reference,
                  1e-8 * std::fmax(1.0, std::fabs(reference)))
        << s << " " << k;
    }
  }
  EXPECT_GT(largest, 1.0);
}

/* undamped, the swinging beam and the body hanging from it keep their
energy, kinetic (with the turning sections'), gravitational and strain */
TEST(AncfBeam, EnergyIsConserved) {
  CableOptions o = BeamSwing();
  o.time_span = 0.1;
  for(const std::string solver : {"rnca", "aba"}) {
    o.solver = solver;
    auto context = LoadCable(o, "beam_energy_" + solver);
    auto beam = Cable(*context);
    ASSERT_NE(beam, nullptr);
    auto solve = [&](double t, const std::vector<double>& state) {
      std::copy(state.begin(), state.begin() + context->get_q_count(),
                context->get_q().begin());
      std::copy(state.begin() + context->get_q_count(),
                state.begin() + context->get_state_count(),
                context->get_dq());
      auto s = (*context)["model_parameters"]["solvers"][0]
                 .get_data<shift::core::solver::Base>();
      std::vector<double> y(state.begin(),
                            state.begin() + context->get_state_count());
      y.resize(context->get_state_count() +
               context->get_auxiliary_state_count());
      std::vector<double> dy(y.size(), 0.0);
      EXPECT_FALSE(s->Solve(t, y, dy));
    };
    auto energy = [&]() {
      const double* q = context->get_q().data();
      return context->KineticEnergy() +
             context->GravitationalPotentialEnergy() +
             beam->ElasticEnergy(q + beam->get_elastic_q_index());
    };
    context->get_active_integrators()[0]->Initialize();
    (*context)["model_parameters"]["solvers"][0]
      .get_data<shift::core::solver::Base>()
      ->Initialize();
    std::vector<double> initial_state(context->get_state_count());
    std::copy(context->get_q().begin(), context->get_q().end(),
              initial_state.begin());
    std::copy(context->get_dq(), context->get_dq() + context->get_dq_count(),
              initial_state.begin() + context->get_q_count());
    solve(0.0, initial_state);
    const double initial = energy();
    const double kinetic = context->KineticEnergy();
    std::vector<double> last;
    double strain = 0.0, twist = 0.0;
    context->set_state_observer([&](double, const std::vector<double>& y) {
      last = y;
      const double* q = y.data() + beam->get_elastic_q_index();
      strain = std::fmax(strain, beam->ElasticEnergy(q));
      double s[4];
      beam->BeamStrainsAt(3, 1.0, q, s);
      twist = std::fmax(twist, std::fabs(s[1]));
    });
    context->Simulate();
    ASSERT_FALSE(last.empty());
    solve(o.time_span, last);
    EXPECT_GT(kinetic, 0.01) << solver;
    EXPECT_GT(strain, 1e-4 * kinetic) << solver;
    EXPECT_GT(twist, 1e-4) << solver;
    EXPECT_NEAR(energy(), initial, 1e-6 * std::fabs(initial) + 1e-7 * kinetic)
      << solver;
  }
}

/* bent a quarter turn toward its director (z), the beam's sections are not
defined: the body says so rather than going on */
TEST(AncfBeam, ReportsTheDirectorSingularity) {
  CableOptions o = BeamOptions();
  o.elements = 2;
  auto context = LoadCable(o, "beam_singular");
  auto beam = Cable(*context);
  ASSERT_NE(beam, nullptr);
  std::vector<double> eta(beam->get_elastic_count(), 0.0);
  /* the second element turned from x to z, straight: the middle node's
  slope along z, and the tip 0.5 above it */
  ASSERT_EQ(eta.size(), 14u);
  eta[3] = -1.0;
  eta[5] = 1.0;
  eta[7] = -0.5;
  eta[9] = 0.5;
  eta[10] = -1.0;
  eta[12] = 1.0;
  try {
    beam->ElasticEnergy(eta.data());
    ADD_FAILURE() << "no error";
  } catch(const shift::core::Exception& e) {
    EXPECT_NE(std::string(e.what()).find("director"), std::string::npos)
      << e.what();
  }
}

/* what a model file may not ask of a beam */
TEST(AncfBeam, RefusesWhatItCannotModel) {
  auto refused = [](const CableOptions& o, const std::string& needle) {
    try {
      LoadCable(o, "beam_refused");
    } catch(const shift::core::Exception& e) {
      EXPECT_NE(std::string(e.what()).find(needle), std::string::npos)
        << e.what();
      return;
    }
    ADD_FAILURE() << "loaded: " << needle;
  };
  CableOptions o = BeamOptions();
  o.poisson_ratio = false;
  refused(o, "poisson_ratio");
  o = BeamOptions();
  o.section = R"({"width": 0.01})";
  refused(o, "section");
  o = BeamOptions();
  o.section = R"({"area": 1.0, "second_moment": 1.0, "polar_moment": 2.0})";
  refused(o, "section");
  o = BeamOptions();
  o.section_up = "[1, 0, 0]";
  refused(o, "section_up");
  o = CableOptions();
  o.section_up = "[0, 0, 1]";
  refused(o, "section_up");
  o = CableOptions();
  o.section = R"({"width": 0.01, "height": 0.02})";
  refused(o, "beam");
}

/* the beam's mass blocks and quadratic terms, with its turning sections,
are those of its kinetic energy T(v_r, eta, eta_dot): for the elastic
coordinates, Lagrange's equations, b_e = dT/d eta - d/dt (dT/d eta_dot) at
zero accelerations; for the reference frame, Kirchhoff's, the bias wrench
b = v x* (M_bb v) - {P_dot + w x P; L_dot + w x L + v x P} with the momenta
{P; L} = dT/dv_r. T is quadratic in the velocities, so its derivatives in
them are exact by differences of unit steps; those in eta by central
differences. The section's rotary inertia is a tenth of its mass per
length (in m^2), so the sections' terms matter. */
TEST(AncfBeam, EquationsAreThoseOfTheKineticEnergy) {
  CableOptions o = BeamOptions();
  o.elements = 3;
  o.clamped_root = false;
  o.path = "[[0, 0, 0], [0.6, 0, 0], [1.0, 0.0, 0.3]]";
  o.section =
    R"({"area": 3.0e-4, "second_moments": [1.0e-5, 2.0e-5], "torsion_constant": 1.0e-8})";
  auto context = LoadCable(o, "beam_lagrange");
  auto beam = Cable(*context);
  ASSERT_NE(beam, nullptr);
  const size_t n = beam->get_elastic_count();
  const std::vector<double> eta = BeamDeformation(*beam, 0.15);
  const std::vector<double> eta_dot = BeamDeformation(*beam, 0.8, 1.0);
  const ksl_screw_t v_r = ksl_screw(0.3, -0.2, 0.5, 0.7, -0.4, 0.9);
  auto kinetic = [&](const std::vector<double>& q,
                     const std::vector<double>& q_dot, const ksl_screw_t& v) {
    return beam->KineticEnergy(q.data(), q_dot.data(), v);
  };
  /* the momenta: of the elastic coordinates, then of v_r */
  auto momenta = [&](const std::vector<double>& q) {
    std::vector<double> p(n + 6);
    for(size_t k = 0; k < n; k++) {
      std::vector<double> plus = eta_dot, minus = eta_dot;
      plus[k] += 1.0;
      minus[k] -= 1.0;
      p[k] = 0.5 * (kinetic(q, plus, v_r) - kinetic(q, minus, v_r));
    }
    for(int c = 0; c < 6; c++) {
      ksl_screw_t plus = v_r, minus = v_r;
      plus.at[c] += 1.0;
      minus.at[c] -= 1.0;
      p[n + c] = 0.5 * (kinetic(q, eta_dot, plus) - kinetic(q, eta_dot, minus));
    }
    return p;
  };
  const double h = 1e-6;
  std::vector<double> ahead = eta, behind = eta;
  for(size_t j = 0; j < n; j++) {
    ahead[j] += h * eta_dot[j];
    behind[j] -= h * eta_dot[j];
  }
  const std::vector<double> p_ahead = momenta(ahead);
  const std::vector<double> p_behind = momenta(behind);
  const std::vector<double> p = momenta(eta);
  std::vector<double> p_dot(n + 6);
  for(size_t k = 0; k < n + 6; k++) {
    p_dot[k] = (p_ahead[k] - p_behind[k]) / (2.0 * h);
  }

  /* the quadratic terms: the bias less the elastic forces */
  const std::vector<double> elastic = ElasticForce(*beam, eta);
  beam->EvaluateElastic(eta.data(), eta_dot.data(), v_r);

  /* the mass blocks the solvers use give the momenta: M_ee eta_dot + M_eb
  v_r, and M_bb v_r + M_be eta_dot */
  {
    const std::vector<double> mass_ee_dense = beam->get_mass_ee()->Dense();
    const double* mass_ee = mass_ee_dense.data();
    const ksl_coscrew_t* mass_be = beam->get_mass_be();
    ksl_inertia_t inertia = beam->get_inertia_wrt_reference();
    /* M_bb v = {m v + w x s; s x v + J w}, J = I_c - (1/m) s~ s~, the
    ten-term form of Flex::get_inertia_wrt_reference */
    ksl_coscrew_t frame;
    ksl_product_is(&inertia, &v_r, &frame);
    ksl_vec3_t s_w, s_s_w;
    ksl_cross_vv(&inertia.mt, &v_r.ang, &s_w);
    ksl_cross_vv(&inertia.mt, &s_w, &s_s_w);
    ksl_axpy_vv(-1.0 / inertia.m, &s_s_w, &frame.ang);
    for(size_t k = 0; k < n; k++) {
      double value = ksl_dot_cs(&mass_be[k], &v_r);
      for(size_t j = 0; j < n; j++) {
        value += mass_ee[k * n + j] * eta_dot[j];
      }
      for(int c = 0; c < 6; c++) {
        frame.at[c] += mass_be[k].at[c] * eta_dot[k];
      }
      EXPECT_NEAR(value, p[k], 1e-9 * std::fmax(1.0, std::fabs(p[k]))) << k;
    }
    for(int c = 0; c < 6; c++) {
      EXPECT_NEAR(frame.at[c], p[n + c],
                  1e-9 * std::fmax(1.0, std::fabs(p[n + c])))
        << c;
    }
  }
  const std::vector<double> bias_e(beam->get_bias_e(),
                                   beam->get_bias_e() + n);
  const ksl_coscrew_t bias_b = beam->get_bias_b();
  double largest = 0.0;
  for(size_t k = 0; k < n; k++) {
    std::vector<double> plus = eta, minus = eta;
    plus[k] += h;
    minus[k] -= h;
    const double dT = (kinetic(plus, eta_dot, v_r) -
                       kinetic(minus, eta_dot, v_r)) /
                      (2.0 * h);
    const double expected = dT - p_dot[k];
    largest = std::fmax(largest, std::fabs(expected));
    EXPECT_NEAR(bias_e[k] - elastic[k], expected,
                1e-6 * std::fmax(1.0, std::fabs(expected)))
      << k;
  }
  EXPECT_GT(largest, 0.01);

  /* the frame: momenta with eta_dot = 0 are M_bb v */
  const std::vector<double> still(n, 0.0);
  ksl_vec3_t P0, L0, P, L, P_dot, L_dot;
  for(int c = 0; c < 3; c++) {
    ksl_screw_t plus = v_r, minus = v_r;
    plus.at[c] += 1.0;
    minus.at[c] -= 1.0;
    P0.at[c] = 0.5 * (kinetic(eta, still, plus) - kinetic(eta, still, minus));
    plus = v_r;
    minus = v_r;
    plus.at[3 + c] += 1.0;
    minus.at[3 + c] -= 1.0;
    L0.at[c] = 0.5 * (kinetic(eta, still, plus) - kinetic(eta, still, minus));
    P.at[c] = p[n + c];
    L.at[c] = p[n + 3 + c];
    P_dot.at[c] = p_dot[n + c];
    L_dot.at[c] = p_dot[n + 3 + c];
  }
  const ksl_vec3_t& v = v_r.lin;
  const ksl_vec3_t& w = v_r.ang;
  ksl_vec3_t a, b;
  double expected[6];
  /* linear: w x P0 - (P_dot + w x P) */
  ksl_cross_vv(&w, &P0, &a);
  ksl_cross_vv(&w, &P, &b);
  for(int c = 0; c < 3; c++) {
    expected[c] = a.at[c] - P_dot.at[c] - b.at[c];
  }
  /* angular: w x L0 + v x P0 - (L_dot + w x L + v x P) */
  ksl_vec3_t d, e;
  ksl_cross_vv(&w, &L0, &a);
  ksl_cross_vv(&v, &P0, &b);
  ksl_cross_vv(&w, &L, &d);
  ksl_cross_vv(&v, &P, &e);
  for(int c = 0; c < 3; c++) {
    expected[3 + c] = a.at[c] + b.at[c] - L_dot.at[c] - d.at[c] - e.at[c];
  }
  double size = 0.0;
  for(int c = 0; c < 6; c++) {
    size = std::fmax(size, std::fabs(expected[c]));
    EXPECT_NEAR(bias_b.at[c], expected[c],
                1e-6 * std::fmax(1.0, std::fabs(expected[c])))
      << c;
  }
  EXPECT_GT(size, 0.01);
}

/* the straight beam's rigid inertia at rest: the line's mass rho A L, with
rho A L^3 / 12 about the axes across it through its centroid, and the
sections' rho I L: rho (I_2 + I_3) L about the axis (x), rho I_2 L about
e_2 (y) and rho I_3 L about e_3 (z), section_up z */
TEST(AncfBeam, RestInertiaIsTheBeams) {
  CableOptions o = BeamOptions();
  o.elements = 3;
  o.section =
    R"({"area": 3.0e-4, "second_moments": [1.0e-5, 3.0e-5], "torsion_constant": 1.0e-8})";
  auto context = LoadCable(o, "beam_inertia");
  auto beam = Cable(*context);
  ASSERT_NE(beam, nullptr);
  const ksl_inertia_t& inertia = beam->get_inertia();
  const double rho = o.density, area = 3.0e-4, i2 = 1.0e-5, i3 = 3.0e-5;
  const double mass = rho * area;
  EXPECT_NEAR(inertia.m, mass, 1e-12);
  EXPECT_NEAR(inertia.mt.x, mass * 0.5, 1e-12);
  EXPECT_NEAR(inertia.Ixx, rho * (i2 + i3), 1e-12);
  EXPECT_NEAR(inertia.Iyy, mass / 12.0 + rho * i2, 1e-12);
  EXPECT_NEAR(inertia.Izz, mass / 12.0 + rho * i3, 1e-12);
  EXPECT_NEAR(inertia.Ixy, 0.0, 1e-12);
  EXPECT_NEAR(inertia.Iyz, 0.0, 1e-12);
  EXPECT_NEAR(inertia.Izx, 0.0, 1e-12);
}

/* sensors at a node of a flexible body: examples/flex/hose.json, its tip a
node with the nozzle welded there, run briefly with a CSV log. The frame
sensor's position and its rate, its velocity and the marker sensor's at the
tip follow the node (the velocity is the difference of the position, and
the welded nozzle's), and the log's header names each column of its rows,
the elastic coordinates by their body */
TEST(AncfBody, SensorsAtANodeFollowIt) {
  const std::string path =
    std::string(SHIFT_EXAMPLES_DIR) + "/flex/hose.json";
  Json::Value model;
  {
    Json::CharReaderBuilder builder;
    std::string errors;
    std::ifstream file(path);
    ASSERT_TRUE(Json::parseFromStream(builder, file, &model, &errors))
      << errors;
  }
  const std::string log = testing::TempDir() + "/ancf_hose_sensors.csv";
  Json::Value& parameters = model["model_parameters"];
  Json::Value& integrator = parameters["integrators"][0];
  integrator["time_span"] = 0.02;
  integrator["time_step"] = 0.002;
  Json::Value logger;
  logger["type"] = "csv";
  logger["csv_logfile"] = log;
  logger["timestamp_logfile"] = false;
  parameters["loggers"] = Json::Value(Json::arrayValue);
  parameters["loggers"].append(logger);
  Json::Value& sensors = model["assemblies"][0]["sensors"];
  sensors = Json::Value(Json::arrayValue);
  auto sensor = [&sensors](const std::string& name, const std::string& body,
                           const std::string& frame,
                           const std::string& quantity) {
    Json::Value s;
    s["type"] = "frame";
    s["name"] = name;
    s["body_frame_pair"].append(body);
    s["body_frame_pair"].append(frame);
    s["quantity"] = quantity;
    s["dof"] = "Tz";
    if(quantity == "velocity") {
      s["coordinate_system"] = "global";
    }
    sensors.append(s);
  };
  sensor("tip_z", "hose", "tip", "position");
  sensor("tip_vz", "hose", "tip", "velocity");
  sensor("nozzle_vz", "nozzle", "origin", "velocity");
  Json::Value marker;
  marker["type"] = "marker";
  marker["name"] = "tip_marker";
  Json::Value pair;
  pair.append("hose");
  pair.append("tip");
  marker["frames"].append(pair);
  sensors.append(marker);
  {
    shift::core::Context context;
    context.LoadJSON(model, path);
    context.Simulate();
  }

  std::ifstream file(log);
  std::vector<std::vector<std::string>> rows;
  std::string line;
  while(std::getline(file, line)) {
    std::vector<std::string> fields;
    std::stringstream ss(line);
    std::string field;
    while(std::getline(ss, field, ',')) {
      fields.push_back(field);
    }
    rows.push_back(fields);
  }
  std::remove(log.c_str());
  ASSERT_GT(rows.size(), 4u);
  const std::vector<std::string>& header = rows[0];
  for(size_t k = 1; k < rows.size(); k++) {
    EXPECT_EQ(rows[k].size(), header.size()) << "row " << k;
  }
  auto column = [&header](const std::string& name) {
    const auto at = std::find(header.begin(), header.end(), name);
    EXPECT_NE(at, header.end()) << name;
    return size_t(at - header.begin());
  };
  column("hose__hose__q_0");
  column("hose__hose__dq_0");
  column("hose__hose__ddq_0");
  const size_t z = column("hose__tip_z__value");
  const size_t rate = column("hose__tip_z__rate");
  const size_t vz = column("hose__tip_vz__value");
  const size_t nozzle = column("hose__nozzle_vz__value");
  const size_t marker_z = column("hose__tip_marker__hose_tip_z");
  const size_t marker_vz = column("hose__tip_marker__hose_tip_vz");
  auto value = [&rows](size_t k, size_t c) { return std::stod(rows[k][c]); };
  for(size_t k = rows.size() - 3; k + 1 < rows.size(); k++) {
    const double v = value(k, vz);
    const double difference = (value(k + 1, z) - value(k - 1, z)) /
                              (value(k + 1, 0) - value(k - 1, 0));
    EXPECT_GT(std::fabs(v), 0.01);
    EXPECT_NEAR(v, difference, 0.02 * std::fabs(v));
    EXPECT_NEAR(value(k, rate), v, 1e-12 + 1e-6 * std::fabs(v));
    EXPECT_NEAR(value(k, nozzle), v, 1e-12 + 1e-6 * std::fabs(v));
    EXPECT_NEAR(value(k, marker_vz), v, 1e-12 + 1e-6 * std::fabs(v));
    EXPECT_NEAR(value(k, marker_z), value(k, z), 1e-9);
  }
}

/* the shear-deformable beam (element shear_beam): three nodes per element,
9 coordinates per node (r, r_2, r_3) */
static CableOptions ShearBeamOptions() {
  CableOptions o;
  o.element = "shear_beam";
  o.attach_tip = true;
  return o;
}

/* its elastic force is minus the gradient of its strain energy, for a large
deformation of a straight and of a curved beam, clamped or not; at rest it
has no energy and no force, and its stiffness at rest is the Hessian of the
energy there */
TEST(AncfShearBeam, ElasticForceIsTheEnergyGradient) {
  for(const std::string path :
      {"[[0, 0, 0], [1, 0, 0]]", "[[0, 0, 0], [0.5, 0, 0], [0.5, 0.5, 0.2]]"}) {
    for(bool clamped : {true, false}) {
      CableOptions o = ShearBeamOptions();
      o.elements = 3;
      o.path = path;
      o.clamped_root = clamped;
      o.section = R"({"width": 0.05, "height": 0.08})";
      auto context = LoadCable(o, "shear_beam_gradient");
      auto beam = Cable(*context);
      ASSERT_NE(beam, nullptr);
      ASSERT_TRUE(beam->is_shear_beam());
      ASSERT_EQ(beam->get_element_count(), 3u);
      ASSERT_EQ(beam->get_cable_node_count(), 7u);
      const size_t n = beam->get_elastic_count();
      ASSERT_EQ(n, 54u + (clamped ? 0u : 2u));
      const std::vector<double> eta = Deformation(*beam, 0.05);
      const std::vector<double> force = ElasticForce(*beam, eta);
      double largest = 0.0;
      for(size_t j = 0; j < n; j++) {
        const double h = 1e-6;
        std::vector<double> plus = eta, minus = eta;
        plus[j] += h;
        minus[j] -= h;
        const double gradient = (beam->ElasticEnergy(plus.data()) -
                                 beam->ElasticEnergy(minus.data())) /
                                (2.0 * h);
        largest = std::fmax(largest, std::fabs(gradient));
        EXPECT_NEAR(-force[j], gradient,
                    1e-6 * std::fmax(1.0, std::fabs(gradient)))
          << path << " " << clamped << " " << j;
      }
      EXPECT_GT(largest, 100.0);
      const std::vector<double> zero(n, 0.0);
      EXPECT_NEAR(beam->ElasticEnergy(zero.data()), 0.0, 1e-20);
      for(double f : ElasticForce(*beam, zero)) {
        EXPECT_NEAR(f, 0.0, 1e-9);
      }
      const std::vector<double>& K = beam->get_stiffness().Dense();
      /* the differences round off near 1e-9 of the largest entry */
      double scale = 0.0;
      for(double value : K) {
        scale = std::fmax(scale, std::fabs(value));
      }
      for(size_t j = 0; j < n; j++) {
        const double h = 1e-7;
        std::vector<double> plus = zero, minus = zero;
        plus[j] = h;
        minus[j] = -h;
        const std::vector<double> fp = ElasticForce(*beam, plus);
        const std::vector<double> fm = ElasticForce(*beam, minus);
        for(size_t i = 0; i < n; i++) {
          const double expected = -(fp[i] - fm[i]) / (2.0 * h);
          EXPECT_NEAR(K[i * n + j], expected,
                      1e-6 * std::fabs(expected) + 1e-8 * scale)
            << path << " " << i << " " << j;
        }
      }
    }
  }
}

/* a thick rectangular cantilever, 0.1 wide (along y, e_2) and 0.2 high
(along z, e_3), 1 long: under a tip load it bends and shears, by
Timoshenko's P L^3 / 3EI + P L / kGA about each axis (k Cowper's
10 (1 + nu) / (12 + 11 nu)), the tip exact for any number of elements; a
tip torque T about x, whose generalized force T . W_j (the section axes
follow r_2) is T on r_2's z, twists it by T L / GJ; a load along x
stretches it by P L / EA, the root's slopes clamped or not */
TEST(AncfShearBeam, TipStiffnessIsTimoshenkos) {
  for(bool clamped : {true, false}) {
    for(int elements : {1, 3}) {
      CableOptions o = ShearBeamOptions();
      o.elements = elements;
      o.clamped_root = clamped;
      o.section = R"({"width": 0.1, "height": 0.2})";
      auto context = LoadCable(o, "shear_beam_tip_stiffness");
      auto beam = Cable(*context);
      ASSERT_NE(beam, nullptr);
      const int n = int(beam->get_elastic_count());
      std::vector<double> k = beam->get_stiffness().Dense();
      ASSERT_EQ(ksl_linalg_cholesky_rmo(k.data(), n), 0);
      const double w = 0.1, h = 0.2, e = o.youngs_modulus, nu = 0.45;
      const double g = e / (2.0 * (1.0 + nu));
      const double kappa = 10.0 * (1.0 + nu) / (12.0 + 11.0 * nu);
      const double ga = kappa * g * w * h;
      const double ei2 = e * w * h * h * h / 12.0;
      const double ei3 = e * h * w * w * w / 12.0;
      const double gj =
        g * shift::core::body::AncfSection::RectangleTorsion(w, h);
      const double ea = e * w * h;
      const int tip = n - 9;
      auto solve = [&](const std::vector<std::pair<int, double>>& loads) {
        std::vector<double> f(n, 0.0), x(n, 0.0);
        for(const auto& [c, value] : loads) {
          f[tip + c] = value;
        }
        ksl_linalg_cholesky_solve_rmo(k.data(), f.data(), x.data(), n);
        return x;
      };
      const double bend_z = 1.0 / (3.0 * ei2) + 1.0 / ga;
      const double bend_y = 1.0 / (3.0 * ei3) + 1.0 / ga;
      std::vector<double> x = solve({{2, 1.0}});
      EXPECT_NEAR(x[tip + 2], bend_z, 1e-9 * bend_z) << elements;
      x = solve({{1, 1.0}});
      EXPECT_NEAR(x[tip + 1], bend_y, 1e-9 * bend_y) << elements;
      x = solve({{5, 1.0}});
      const double twist = x[tip + 5];
      EXPECT_NEAR(twist, 1.0 / gj, 1e-9 / gj) << elements;
      x = solve({{0, 1.0}});
      EXPECT_NEAR(x[tip], 1.0 / ea, 1e-9 / ea) << elements;
    }
  }
}

/* the mass blocks summed by classes are those summed over the points */
TEST(AncfShearBeam, SeparableSumsAreThePointSums) {
  CableOptions o = ShearBeamOptions();
  o.path = "[[0, 0, 0], [0.5, 0, 0], [0.5, 0.5, 0.2]]";
  o.section = R"({"width": 0.05, "height": 0.08})";
  auto context = LoadCable(o, "separable_shear_beam");
  shift::core::body::Ancf* body = Cable(*context);
  ASSERT_NE(body, nullptr);
  ExpectSeparableSumsArePointSums(body, Deformation(*body, 0.05),
                                  Deformation(*body, 0.7, 0.8));
}

/* the node frame at the tip of a curved beam, deformed and moving, with the
root clamped or its slopes free to stretch */
TEST(AncfShearBeam, NodeKinematicsMatchDifferences) {
  for(bool clamped : {true, false}) {
    CableOptions o = ShearBeamOptions();
    o.elements = 3;
    o.joint = "revolute";
    o.hanging = true;
    o.clamped_root = clamped;
    o.path = "[[0, 0, 0], [0.6, 0, 0], [1.0, 0.0, 0.3]]";
    auto context = LoadCable(o, "shear_beam_node");
    auto beam = Cable(*context);
    ASSERT_NE(beam, nullptr);
    ASSERT_EQ(beam->get_node_count(), 1u);
    /* the node nearest the frame at (1, 0, 0), the middle node of the last
    element */
    EXPECT_EQ(beam->get_node_cable_node(0), 5u);
    ExpectNodeKinematics(*beam, Deformation(*beam, 0.15),
                         Deformation(*beam, 0.8, 1.0),
                         clamped ? "clamped" : "stretching");
  }
}

/* a tip moment 2 pi EI / L rolls the slender shear-deformable beam into a
circle: its tip returns to the root, its section turned a full turn, the
errors falling more than tenfold as the elements halve (3.8e-2 short of the
root with 4 elements, 3.0e-3 with 8) */
TEST(AncfShearBeam, TipMomentRollsItIntoACircle) {
  double x4, y4, turn4, x8, y8, turn8;
  RollIntoACircle(4, &x4, &y4, &turn4, "shear_beam");
  RollIntoACircle(8, &x8, &y8, &turn8, "shear_beam");
  EXPECT_NEAR(x4, -3.759e-2, 1e-5);
  EXPECT_NEAR(x8, -2.993e-3, 1e-6);
  EXPECT_GT(x4 / x8, 10.0);
  EXPECT_LT(std::fabs(y4), 5e-3);
  EXPECT_LT(std::fabs(y8), 5e-5);
  EXPECT_LT(turn4, 3e-2);
  EXPECT_LT(turn8, 2e-4);
}

/* the shear-deformable beam pinned at its root with a body hanging from its
tip, under gravity */
static CableOptions ShearBeamSwing() {
  CableOptions o = BeamSwing();
  o.element = "shear_beam";
  o.elements = 2;
  return o;
}

/* deformed and moving, it gives the same state derivatives in RNCA, ABA
and DCA */
TEST(AncfShearBeam, SolversAgree) {
  CableOptions o = ShearBeamSwing();
  o.time_span = 0.05;
  std::vector<double> state;
  {
    auto context = LoadCable(o, "shear_beam_swing");
    context->set_state_observer(
      [&state](double, const std::vector<double>& y) { state = y; });
    context->Simulate();
  }
  ASSERT_FALSE(state.empty());
  std::vector<std::vector<double>> derivatives;
  for(const std::string solver : {"rnca", "aba", "dca"}) {
    o.solver = solver;
    auto context = LoadCable(o, "shear_beam_solvers_" + solver);
    context->get_active_integrators()[0]->Initialize();
    auto s = (*context)["model_parameters"]["solvers"][0]
               .get_data<shift::core::solver::Base>();
    s->Initialize();
    std::vector<double> y(context->get_state_count() +
                            context->get_auxiliary_state_count(),
                          0.0);
    ASSERT_GE(state.size(), size_t(context->get_state_count()));
    std::copy(state.begin(), state.begin() + context->get_state_count(),
              y.begin());
    std::vector<double> dy(y.size(), 0.0);
    ASSERT_FALSE(s->Solve(0.05, y, dy)) << solver;
    derivatives.push_back(dy);
  }
  double largest = 0.0;
  for(size_t k = 0; k < derivatives[0].size(); k++) {
    const double reference = derivatives[0][k];
    largest = std::fmax(largest, std::fabs(reference));
    for(size_t s = 1; s < derivatives.size(); s++) {
      EXPECT_NEAR(derivatives[s][k], reference,
                  1e-8 * std::fmax(1.0, std::fabs(reference)))
        << s << " " << k;
    }
  }
  EXPECT_GT(largest, 1.0);
}

/* undamped, the swinging shear-deformable beam and the body hanging from it
keep their energy, kinetic, gravitational and strain */
TEST(AncfShearBeam, EnergyIsConserved) {
  CableOptions o = ShearBeamSwing();
  o.time_span = 0.05;
  for(const std::string solver : {"rnca", "aba"}) {
    o.solver = solver;
    auto context = LoadCable(o, "shear_beam_energy_" + solver);
    auto beam = Cable(*context);
    ASSERT_NE(beam, nullptr);
    auto solve = [&](double t, const std::vector<double>& state) {
      std::copy(state.begin(), state.begin() + context->get_q_count(),
                context->get_q().begin());
      std::copy(state.begin() + context->get_q_count(),
                state.begin() + context->get_state_count(),
                context->get_dq());
      auto s = (*context)["model_parameters"]["solvers"][0]
                 .get_data<shift::core::solver::Base>();
      std::vector<double> y(state.begin(),
                            state.begin() + context->get_state_count());
      y.resize(context->get_state_count() +
               context->get_auxiliary_state_count());
      std::vector<double> dy(y.size(), 0.0);
      EXPECT_FALSE(s->Solve(t, y, dy));
    };
    auto energy = [&]() {
      const double* q = context->get_q().data();
      return context->KineticEnergy() +
             context->GravitationalPotentialEnergy() +
             beam->ElasticEnergy(q + beam->get_elastic_q_index());
    };
    context->get_active_integrators()[0]->Initialize();
    (*context)["model_parameters"]["solvers"][0]
      .get_data<shift::core::solver::Base>()
      ->Initialize();
    std::vector<double> initial_state(context->get_state_count());
    std::copy(context->get_q().begin(), context->get_q().end(),
              initial_state.begin());
    std::copy(context->get_dq(), context->get_dq() + context->get_dq_count(),
              initial_state.begin() + context->get_q_count());
    solve(0.0, initial_state);
    const double initial = energy();
    const double kinetic = context->KineticEnergy();
    std::vector<double> last;
    double strain = 0.0, shear = 0.0;
    context->set_state_observer([&](double, const std::vector<double>& y) {
      last = y;
      const double* q = y.data() + beam->get_elastic_q_index();
      strain = std::fmax(strain, beam->ElasticEnergy(q));
      double s[6];
      beam->ShearStrainsAt(0, 0.2, q, s);
      shear = std::fmax(shear, std::fabs(s[1]) + std::fabs(s[2]));
    });
    context->Simulate();
    ASSERT_FALSE(last.empty());
    solve(o.time_span, last);
    EXPECT_GT(kinetic, 0.01) << solver;
    EXPECT_GT(strain, 1e-4 * kinetic) << solver;
    EXPECT_GT(shear, 1e-7) << solver;
    EXPECT_NEAR(energy(), initial, 1e-6 * std::fabs(initial) + 1e-7 * kinetic)
      << solver;
  }
}

/* clamped, the slender shear-deformable beam (radius 0.01, length 1) has
nearly the clamped-free frequencies of Euler-Bernoulli bending, equal in
both planes and just below them, by its shear and rotary inertia: with 8
elements by 2.4e-4, 1.5e-3 and 2.2e-3 for the first three (Timoshenko's
correction, about (beta_m r / 2)^2 (1 + E / kG) / 2, is 1.9e-4, 1.2e-3 and
3.3e-3) */
TEST(AncfShearBeam, ClampedFrequencies) {
  static constexpr double kClamped[3] = {1.87510406871196, 4.69409113297417,
                                         7.85475743823761};
  for(int elements : {8}) {
    CableOptions o = ShearBeamOptions();
    o.attach_tip = false;
    o.elements = elements;
    std::vector<double> omega, zeta;
    Modes(o, "shear_beam_modes", &omega, &zeta);
    ASSERT_GE(omega.size(), 6u);
    const double r = 0.01;
    const double base = std::sqrt(o.youngs_modulus * 0.25 * r * r /
                                  o.density);
    for(int m = 0; m < 3; m++) {
      const double exact = kClamped[m] * kClamped[m] * base;
      EXPECT_NEAR(omega[2 * m + 1], omega[2 * m], 1e-9 * exact) << m;
      EXPECT_LT(omega[2 * m], exact) << m;
      EXPECT_GT(omega[2 * m], (1.0 - 3e-3) * exact) << m;
    }
  }
}

/* HHT, the elastic stiffness in its iteration matrix from the tangents of
the elements, follows ODE113 for the swinging shear-deformable beam */
TEST(AncfShearBeam, HhtFollowsOde113) {
  CableOptions o = ShearBeamSwing();
  o.time_span = 0.02;
  auto run = [&](const std::string& integrator) {
    o.integrator = integrator;
    auto context = LoadCable(o, "shear_beam_" + integrator);
    std::vector<double> y;
    context->set_state_observer(
      [&y](double, const std::vector<double>& state) { y = state; });
    context->Simulate();
    y.resize(context->get_q_count());
    return y;
  };
  const std::vector<double> reference = run("ode113");
  const std::vector<double> y = run("hht");
  ASSERT_EQ(y.size(), reference.size());
  double moved = 0.0, error = 0.0;
  for(size_t k = 0; k < y.size(); k++) {
    moved = std::fmax(moved, std::fabs(reference[k]));
    error = std::fmax(error, std::fabs(y[k] - reference[k]));
  }
  EXPECT_GT(moved, 0.05);
  EXPECT_LT(error, 1e-5 * moved);
}

/* the shear coefficients: Cowper's for a circle or a rectangle, required
for a section given by its area, two positive values, and only the
shear-deformable beam's */
TEST(AncfShearBeam, ShearCoefficients) {
  auto refused = [](const CableOptions& o, const std::string& needle) {
    try {
      LoadCable(o, "shear_beam_refused");
    } catch(const shift::core::Exception& e) {
      EXPECT_NE(std::string(e.what()).find(needle), std::string::npos)
        << e.what();
      return;
    }
    ADD_FAILURE() << "loaded: " << needle;
  };
  CableOptions o = ShearBeamOptions();
  o.section = R"({"area": 3e-4, "second_moments": [1e-8, 1e-8],
                  "torsion_constant": 2e-8})";
  refused(o, "shear_coefficients");
  o.section = R"({"area": 3e-4, "second_moments": [1e-8, 1e-8],
                  "torsion_constant": 2e-8, "shear_coefficients": [0.8]})";
  refused(o, "number of elements");
  o.poisson_ratio = false;
  o.section = R"({"radius": 0.01})";
  refused(o, "poisson_ratio");
  o = BeamOptions();
  o.section = R"({"radius": 0.01, "shear_coefficients": [0.9, 0.9]})";
  refused(o, "shear_beam");

  /* given, k_2 and k_3 set the tip's shear compliances L / k GA */
  o = ShearBeamOptions();
  o.elements = 1;
  o.section = R"({"area": 2e-2, "second_moments": [1e-4, 2e-4],
                  "torsion_constant": 1e-4, "shear_coefficients": [0.5, 0.25]})";
  auto context = LoadCable(o, "shear_beam_coefficients");
  auto beam = Cable(*context);
  ASSERT_NE(beam, nullptr);
  const int n = int(beam->get_elastic_count());
  std::vector<double> k = beam->get_stiffness().Dense();
  ASSERT_EQ(ksl_linalg_cholesky_rmo(k.data(), n), 0);
  const double ga = o.youngs_modulus / (2.0 * 1.45) * 2e-2;
  const int tip = n - 9;
  for(int c : {1, 2}) {
    std::vector<double> f(n, 0.0), x(n, 0.0);
    f[tip + c] = 1.0;
    ksl_linalg_cholesky_solve_rmo(k.data(), f.data(), x.data(), n);
    /* about z (along y) EI_3, about y (along z) EI_2 */
    const double ei = o.youngs_modulus * (c == 1 ? 2e-4 : 1e-4);
    const double expected = 1.0 / (3.0 * ei) + 1.0 / ((c == 1 ? 0.5 : 0.25) * ga);
    EXPECT_NEAR(x[tip + c], expected, 1e-9 * expected) << c;
  }
}
