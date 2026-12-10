/* body::Ancf's layered shell (element layered_shell: r and r_z at each node
of a grid of bilinear shear-deformable elements with EAS and ANS,
orthotropic layers; Yamashita, Valkeapaa, Jayakumar and Sugiyama 2015). The
elastic forces are the gradient of the condensed strain energy and the
stiffness at rest its Hessian, for flat and curved, open and closed shells
of one or several layers; a plate clamped along an edge bends under a moment
as the beam does, exactly, and under an edge load nearly; a sandwich bends
with the stiffness of its layers; a layer turned a quarter turn is the layer
with its moduli exchanged; the rest inertia is the plate's, the thickness
included; the node frames' influence screws and quadratic terms are the
derivatives of their motion; RNCA, ABA and DCA agree; and energy is kept in
a free swing. */

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <omp.h>

#include <gtest/gtest.h>

#include "shift/core/body/ancf.h"
#include "shift/core/context.h"
#include "shift/core/exception.h"
#include "shift/core/integrator/base.h"
#include "shift/core/linearization.h"
#include "shift/core/solver/base.h"
#include "shift/core/solver/rnca.h"

#include "ksl/linalg.h"

/* the options of the test shell: a rectangle from the root at the origin */
struct LayeredOptions {
  std::string solver = "rnca";
  std::string joint = "rigid"; /*!< at the root: rigid, revolute (y) */
  int nx = 2, ny = 2;
  double a = 1.0, b = 0.5;
  double thickness = 0.05;
  double density = 1000.0;
  double youngs_modulus = 1.0e6;
  double poisson_ratio = 0.3;
  std::string layers; /*!< the layers key's array; empty: isotropic */
  std::string surface;
  std::string clamped_edge;
  bool clamped_root = true;
  double gravity = 0.0;
  double damping_ratio = 0.0;
  double time_span = 0.001;
  std::string tip0 = "[1.0, 0.0, 0.0]", tip1 = "[1.0, 0.5, 0.0]";
  bool hanging = false; /*!< a body on a revolute joint (x) at tip1 */
  std::string element = "layered_shell";
  std::string extra;
};

static std::string LayeredModel(const LayeredOptions& o) {
  std::stringstream ss;
  ss << std::setprecision(17) << std::showpoint;
  ss << R"({"model_parameters": {"version": "0.2",
  "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
            "time": "seconds"},
  "gravity": [0.0, 0.0, )"
     << o.gravity << R"(], "solvers": [{"type": ")" << o.solver << R"("}],
  "integrators": [{"type": "ode113", "time_span": )"
     << o.time_span << R"(, "time_step": 0.001, "relative_error": 1e-10,
                   "absolute_error": 1e-10}]},
 "assemblies": [{"name": "a",
  "bodies": [{"name": "shell", "type": "ancf", "element": ")"
     << o.element << R"(", "geometry": [])";
  if(o.layers.empty()) {
    ss << R"(, "density": )" << o.density << R"(, "youngs_modulus": )"
       << o.youngs_modulus << R"(, "poisson_ratio": )" << o.poisson_ratio
       << R"(, "thickness": )" << o.thickness;
  } else {
    ss << R"(, "layers": )" << o.layers;
  }
  ss << R"(, "size": [)" << o.a << ", " << o.b << R"(], "element_counts": [)"
     << o.nx << ", " << o.ny << "]"
     << (o.surface.empty() ? "" : R"(, "surface": )" + o.surface)
     << (o.clamped_edge.empty()
           ? ""
           : R"(, "clamped_edge": ")" + o.clamped_edge + "\"")
     << R"(, "clamped_root": )" << (o.clamped_root ? "true" : "false")
     << R"(, "damping_ratio": )" << o.damping_ratio << o.extra
     << R"(, "attachments": [{"frame": "tip0"}, {"frame": "tip1"}],
    "frames": [{"name": "tip0", "T": )"
     << o.tip0 << R"(}, {"name": "tip1", "T": )" << o.tip1 << "}]}";
  if(o.hanging) {
    ss << R"(,
   {"name": "c", "geometry": [], "center_of_mass": [0.0, 0.05, 0.1],
    "inertia": {"mass": 0.1, "Ixx": 0.0004, "Iyy": 0.0003, "Izz": 0.0002,
                "Ixy": 0.0, "Iyz": 0.00005, "Izx": 0.0}})";
  }
  ss << R"(],
  "joints": [{"name": "root", "type": ")"
     << o.joint << R"(", "axis": [0, 1, 0], "initial_velocity": 0.7,
    "parent": [["fixed"], "origin"], "child": [["shell"], "origin"]})";
  if(o.hanging) {
    ss << R"(,
   {"name": "hinge", "type": "revolute", "axis": [1, 0, 0],
    "initial_displacement": 0.4, "initial_velocity": -1.2,
    "parent": [["shell"], "tip1"], "child": [["c"], "origin"]})";
  }
  ss << "]}]}\n";
  return ss.str();
}

static std::unique_ptr<shift::core::Context>
LoadLayered(const LayeredOptions& o, const std::string& name) {
  const std::string path = testing::TempDir() + "/" + name + ".json";
  {
    std::ofstream file(path);
    file << LayeredModel(o);
  }
  auto context = std::make_unique<shift::core::Context>();
  context->LoadJSON(path);
  std::remove(path.c_str());
  return context;
}

static shift::core::body::Ancf* Layered(shift::core::Context& context) {
  for(int i : context.get_elastic_bodies()) {
    if(auto ancf = dynamic_cast<shift::core::body::Ancf*>(
         context.get_active_articulated_bodies()[i])) {
      return ancf;
    }
  }
  return nullptr;
}

static std::vector<double> Deformation(const shift::core::body::Ancf& shell,
                                       double amplitude, double phase = 0.0) {
  std::vector<double> eta(shell.get_elastic_count());
  for(size_t j = 0; j < eta.size(); j++) {
    eta[j] = amplitude * std::sin(1.3 * double(j) + 0.4 + phase);
  }
  return eta;
}

/* -dU/d eta: the bias forces with the body at rest */
static std::vector<double> ElasticForce(shift::core::body::Ancf& shell,
                                        const std::vector<double>& eta) {
  const std::vector<double> zero(eta.size(), 0.0);
  shell.EvaluateElastic(eta.data(), zero.data(),
                        ksl_screw(0.0, 0.0, 0.0, 0.0, 0.0, 0.0));
  return std::vector<double>(shell.get_bias_e(),
                             shell.get_bias_e() + eta.size());
}

/* two orthotropic layers at angles to x */
static const char* kTwoLayers = R"([
  {"thickness": 0.02, "density": 1200, "youngs_moduli": [8e6, 2e6, 2e6],
   "poisson_ratios": [0.3, 0.25, 0.4], "shear_moduli": [1e6, 0.8e6, 0.7e6],
   "angle": 0.4},
  {"thickness": 0.03, "density": 900, "youngs_moduli": [3e6, 1e6, 1.5e6],
   "poisson_ratios": [0.2, 0.3, 0.35], "shear_moduli": [0.6e6, 0.5e6, 0.4e6],
   "angle": -0.9}])";

/* a flat plate (root clamped, root free with no clamped edge), an open
cylindrical panel of two orthotropic layers clamped along an edge and a
closed cylinder: free of stress at rest, the force the energy's gradient
for a large deformation, and the stiffness at rest the force's Jacobian
there */
TEST(AncfLayeredShell, ElasticForceIsTheEnergyGradient) {
  struct Case {
    const char* name;
    LayeredOptions o;
  };
  std::vector<Case> cases;
  {
    LayeredOptions o;
    cases.push_back({"flat", o});
    o.clamped_root = false;
    cases.push_back({"flat, root free", o});
  }
  {
    LayeredOptions o;
    o.surface = R"({"cylinder": 0.5})";
    o.b = 1.2;
    o.clamped_edge = "x0";
    o.layers = kTwoLayers;
    o.tip1 = "[1.0, 0.466, -0.19]";
    cases.push_back({"panel", o});
  }
  {
    LayeredOptions o;
    o.surface = R"({"cylinder": 0.2})";
    o.b = 2.0 * M_PI * 0.2;
    o.ny = 4;
    o.nx = 1;
    o.tip1 = "[1.0, 0.0, -0.4]";
    cases.push_back({"closed", o});
  }
  for(const Case& c : cases) {
    auto context = LoadLayered(c.o, "layered_gradient");
    auto shell = Layered(*context);
    ASSERT_NE(shell, nullptr);
    ASSERT_TRUE(shell->is_layered_shell());
    const size_t n = shell->get_elastic_count();
    const std::vector<double> zero(n, 0.0);
    EXPECT_NEAR(shell->ElasticEnergy(zero.data()), 0.0, 1e-14) << c.name;
    for(double f : ElasticForce(*shell, zero)) {
      EXPECT_NEAR(f, 0.0, 1e-7) << c.name;
    }
    const std::vector<double> eta = Deformation(*shell, 0.01);
    const std::vector<double> force = ElasticForce(*shell, eta);
    double largest = 0.0;
    for(size_t j = 0; j < n; j++) {
      const double h = 1e-7;
      std::vector<double> plus = eta, minus = eta;
      plus[j] += h;
      minus[j] -= h;
      const double gradient = (shell->ElasticEnergy(plus.data()) -
                               shell->ElasticEnergy(minus.data())) /
                              (2.0 * h);
      largest = std::fmax(largest, std::fabs(gradient));
      EXPECT_NEAR(-force[j], gradient,
                  1e-6 * std::fmax(1.0, std::fabs(gradient)))
        << c.name << " " << j;
    }
    EXPECT_GT(largest, 1.0) << c.name;
    const std::vector<double>& K = shell->get_stiffness().Dense();
    std::vector<double> differences(n * n);
    double stiffest = 0.0;
    for(size_t j = 0; j < n; j++) {
      const double h = 1e-7;
      std::vector<double> plus = zero, minus = zero;
      plus[j] = h;
      minus[j] = -h;
      const std::vector<double> fp = ElasticForce(*shell, plus);
      const std::vector<double> fm = ElasticForce(*shell, minus);
      for(size_t i = 0; i < n; i++) {
        differences[i * n + j] = -(fp[i] - fm[i]) / (2.0 * h);
        stiffest = std::fmax(stiffest, std::fabs(K[i * n + j]));
      }
    }
    EXPECT_GT(stiffest, 1.0) << c.name;
    for(size_t m = 0; m < n * n; m++) {
      EXPECT_NEAR(K[m], differences[m],
                  1e-8 * stiffest + 1e-6 * std::fabs(K[m]))
        << c.name << " " << m / n << " " << m % n;
    }
  }
}

/* the static displacement x of the clamped plate (clamped along x = 0) under
loads f on the free edge's nodes: per node, f_r (3) on its position and
f_d (3) on its r_z (the work of a traction through the thickness) */
static std::vector<double> EdgeLoad(const shift::core::body::Ancf& shell,
                                    int nx, int ny, const double f_r[3],
                                    const double f_d[3]) {
  const int n = int(shell.get_elastic_count());
  std::vector<double> k = shell.get_stiffness().Dense();
  EXPECT_EQ(ksl_linalg_cholesky_rmo(k.data(), n), 0);
  const int ring = ny + 1;
  const double t = shell.get_thickness();
  std::vector<double> f(size_t(n), 0.0), x(size_t(n), 0.0);
  for(int j = 0; j <= ny; j++) {
    /* the edge's consistent loads: half an element at each end node */
    const double share = (j == 0 || j == ny) ? 0.5 / ny : 1.0 / ny;
    const int node = 6 * ((nx - 1) * ring + j);
    for(int c = 0; c < 3; c++) {
      f[size_t(node + c)] += share * f_r[c];
      /* the coordinate is t times r_z's change */
      f[size_t(node + 3 + c)] += share * f_d[c] / t;
    }
  }
  ksl_linalg_cholesky_solve_rmo(k.data(), f.data(), x.data(), n);
  return x;
}

/* with no Poisson effect, a moment M about y spread along the free edge of
the plate clamped along x = 0 (a traction through the thickness linear in
z) bends it uniformly: the edge deflects by M a^2 / 2EI and r_z turns by M a
/ EI, exactly for any number of elements (the assumed transverse shear holds
the bending free of shear); a sandwich of stiff faces and a soft core bends
with EI = sum E_l I_l about the mid-surface. A load P along z deflects it by
P a^3 / 3EI + P a / G b t (no shear correction: the transverse shear is
constant through the thickness) less P a^3 / 12 EI n_x^2, exactly */
TEST(AncfLayeredShell, CantileverPlateIsTheBeams) {
  for(int sandwich = 0; sandwich < 2; sandwich++) {
    for(int nx : {1, 3}) {
      LayeredOptions o;
      o.nx = nx;
      o.ny = 2;
      o.b = 0.2;
      o.tip1 = "[1.0, 0.2, 0.0]";
      o.poisson_ratio = 0.0;
      o.clamped_edge = "x0";
      double ei = 0.0;
      if(sandwich) {
        o.layers = R"([
  {"thickness": 0.01, "density": 2000, "youngs_moduli": [5e7, 5e7, 5e7],
   "poisson_ratios": [0, 0, 0], "shear_moduli": [2e7, 2e7, 2e7]},
  {"thickness": 0.03, "density": 100, "youngs_moduli": [1e5, 1e5, 1e5],
   "poisson_ratios": [0, 0, 0], "shear_moduli": [4e4, 4e4, 4e4]},
  {"thickness": 0.01, "density": 2000, "youngs_moduli": [5e7, 5e7, 5e7],
   "poisson_ratios": [0, 0, 0], "shear_moduli": [2e7, 2e7, 2e7]}])";
        const double t = 0.05, tc = 0.03;
        ei = o.b * (5e7 * (t * t * t - tc * tc * tc) + 1e5 * tc * tc * tc) /
             12.0;
      } else {
        const double t = o.thickness;
        ei = o.youngs_modulus * o.b * t * t * t / 12.0;
      }
      auto context = LoadLayered(o, "layered_cantilever");
      auto shell = Layered(*context);
      ASSERT_NE(shell, nullptr);
      const int ring = o.ny + 1;
      ASSERT_EQ(int(shell->get_elastic_count()), 6 * nx * ring);
      const double none[3] = {0.0, 0.0, 0.0};
      /* a moment M = 1 about y: the traction sigma_xx z, its work on
      r_z's x */
      const double moment[3] = {-1.0, 0.0, 0.0};
      const std::vector<double> x = EdgeLoad(*shell, nx, o.ny, none, moment);
      for(int j = 0; j <= o.ny; j++) {
        ksl_vec3_t v[4];
        shell->ShellNodeState(shell->ShellNode(nx, j), x.data(), v);
        const std::string name = std::to_string(sandwich) + " " +
                                 std::to_string(nx) + " " + std::to_string(j);
        EXPECT_NEAR(v[0].z, 1.0 / (2.0 * ei), 1e-8 / (2.0 * ei)) << name;
        EXPECT_NEAR(v[1].x, -1.0 / ei, 1e-8 / ei) << name;
        EXPECT_NEAR(v[1].y, 0.0, 1e-8 / ei) << name;
      }
      if(sandwich) {
        continue;
      }
      /* the load P = 1 along z: each element's curvature is constant, the
      moment at its middle, which leaves P a^3 / 12 EI n_x^2 of the
      bending's deflection */
      const double load[3] = {0.0, 0.0, 1.0};
      const std::vector<double> y = EdgeLoad(*shell, nx, o.ny, load, none);
      const double gbt = o.youngs_modulus / 2.0 * o.b * o.thickness;
      const double expected =
        1.0 / (3.0 * ei) + 1.0 / gbt - 1.0 / (12.0 * ei * nx * nx);
      for(int j = 0; j <= o.ny; j++) {
        ksl_vec3_t v[4];
        shell->ShellNodeState(shell->ShellNode(nx, j), y.data(), v);
        EXPECT_NEAR(v[0].z, expected, 1e-8 * expected) << nx << " " << j;
      }
    }
  }
}


/* the frequencies (rad/s) of the linearized model at rest, ascending, and
their damping ratios */
static std::vector<double> Frequencies(const LayeredOptions& o,
                                       std::vector<double>* zeta = nullptr) {
  auto context = LoadLayered(o, "layered_modes");
  std::vector<double> state;
  double time = 0.0;
  context->set_state_observer([&](double t, const std::vector<double>& y) {
    time = t;
    state = y;
  });
  context->Simulate();
  std::vector<double> omega;
  if(state.empty()) {
    return omega;
  }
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
    omega.push_back(w);
    if(zeta) {
      zeta->push_back(z);
    }
  }
  return omega;
}

/* with no Poisson effect, the lowest mode of the plate clamped along x = 0
is near the cantilever's bending, 1.8751^2 sqrt(EI / rho A a^4) (0.18 %
above it with 6 elements along x: the consistent mass raises it a little
more than the elements' softness in bending lowers it); with damping_ratio,
it has that damping ratio and the next mode one in proportion to its
frequency */
TEST(AncfLayeredShell, CantileverPlateFrequency) {
  LayeredOptions o;
  o.nx = 6;
  o.ny = 1;
  o.b = 0.1;
  o.tip1 = "[1.0, 0.1, 0.0]";
  o.poisson_ratio = 0.0;
  o.clamped_edge = "x0";
  const double t = o.thickness;
  const double ei = o.youngs_modulus * o.b * t * t * t / 12.0;
  const double mu = o.density * o.b * t;
  const double exact = 1.87510406871196 * 1.87510406871196 * std::sqrt(ei / mu);
  const std::vector<double> omega = Frequencies(o);
  ASSERT_FALSE(omega.empty());
  EXPECT_NEAR(omega[0], exact, 3e-3 * exact);
  o.damping_ratio = 0.02;
  std::vector<double> zeta;
  const std::vector<double> damped = Frequencies(o, &zeta);
  ASSERT_GE(zeta.size(), 2u);
  EXPECT_NEAR(zeta[0], 0.02, 1e-4);
  EXPECT_NEAR(zeta[1], 0.02 * damped[1] / damped[0],
              2e-3 * damped[1] / damped[0]);
}

/* a shell of many elements shares them among threads, a color of elements
at a time: the forces and the tangents are those of one thread, and the
same, bit for bit, whatever the number of threads */
TEST(AncfLayeredShell, ThreadsGiveTheForcesAndTangentsOfOne) {
  LayeredOptions o;
  o.nx = 16;
  o.ny = 10;
  o.damping_ratio = 0.02;
  auto context = LoadLayered(o, "ancf_layered_threads");
  shift::core::body::Ancf* shell = Layered(*context);
  ASSERT_NE(shell, nullptr);
  const std::vector<double> eta = Deformation(*shell, 1e-3);
  const std::vector<double> eta_dot = Deformation(*shell, 0.1, 0.7);
  const size_t n = eta.size();
  struct Result {
    std::vector<double> force, stiffness, damping;
  };
  auto evaluate = [&](int threads) {
    const int kept = omp_get_max_threads();
    omp_set_num_threads(threads);
    Result result;
    shell->EvaluateElastic(eta.data(), eta_dot.data(),
                           ksl_screw(0.0, 0.0, 0.0, 0.0, 0.0, 0.0));
    result.force.assign(shell->get_bias_e(), shell->get_bias_e() + n);
    const shift::core::SparseSymmetric *k = nullptr, *c = nullptr;
    EXPECT_TRUE(shell->ElasticTangents(eta.data(), eta_dot.data(), &k, &c));
    result.stiffness = k->values();
    result.damping = c->values();
    omp_set_num_threads(kept);
    return result;
  };
  const Result one = evaluate(1), three = evaluate(3), four = evaluate(4);
  auto near = [](const std::vector<double>& a, const std::vector<double>& b) {
    ASSERT_EQ(a.size(), b.size());
    double scale = 0.0;
    for(double v : a) {
      scale = std::max(scale, std::fabs(v));
    }
    for(size_t i = 0; i < a.size(); i++) {
      EXPECT_NEAR(a[i], b[i], 1e-12 * scale);
    }
  };
  near(one.force, four.force);
  near(one.stiffness, four.stiffness);
  near(one.damping, four.damping);
  EXPECT_EQ(three.force, four.force);
  EXPECT_EQ(three.stiffness, four.stiffness);
  EXPECT_EQ(three.damping, four.damping);
}

static std::string Layer(double t, double rho, const double e[3],
                         const double nu[3], const double g[3], double angle) {
  std::stringstream ss;
  ss << std::setprecision(17);
  ss << R"({"thickness": )" << t << R"(, "density": )" << rho
     << R"(, "youngs_moduli": [)" << e[0] << ", " << e[1] << ", " << e[2]
     << R"(], "poisson_ratios": [)" << nu[0] << ", " << nu[1] << ", " << nu[2]
     << R"(], "shear_moduli": [)" << g[0] << ", " << g[1] << ", " << g[2]
     << R"(], "angle": )" << angle << "}";
  return ss.str();
}

/* a layer with its fibres along y (angle a quarter turn) is the layer along
x with E_1 and E_2, nu_13 and nu_23, G_13 and G_23 exchanged and nu_12 made
nu_21 = nu_12 E_2 / E_1: the same stiffness, on a panel; the angle matters */
TEST(AncfLayeredShell, QuarterTurnExchangesTheModuli) {
  const double e[3] = {8e6, 2e6, 1.5e6}, nu[3] = {0.3, 0.2, 0.25},
               g[3] = {1e6, 0.7e6, 0.5e6};
  const double e_b[3] = {e[1], e[0], e[2]},
               nu_b[3] = {nu[0] * e[1] / e[0], nu[2], nu[1]},
               g_b[3] = {g[0], g[2], g[1]};
  const double soft[3] = {1e6, 1e6, 1e6}, soft_nu[3] = {0.3, 0.3, 0.3},
               soft_g[3] = {0.4e6, 0.4e6, 0.4e6};
  std::vector<std::vector<double>> stiffness;
  for(int variant = 0; variant < 3; variant++) {
    LayeredOptions o;
    o.surface = R"({"cylinder": 0.5})";
    o.b = 1.2;
    o.clamped_edge = "x0";
    o.tip1 = "[1.0, 0.466, -0.19]";
    const std::string fibres =
      variant == 0   ? Layer(0.03, 1000, e, nu, g, 0.5 * M_PI)
      : variant == 1 ? Layer(0.03, 1000, e_b, nu_b, g_b, 0.0)
                     : Layer(0.03, 1000, e, nu, g, 0.0);
    o.layers = "[" + Layer(0.02, 800, soft, soft_nu, soft_g, 0.0) + ", " +
               fibres + "]";
    auto context = LoadLayered(o, "layered_quarter");
    auto shell = Layered(*context);
    ASSERT_NE(shell, nullptr);
    stiffness.push_back(shell->get_stiffness().Dense());
  }
  double largest = 0.0, change = 0.0;
  for(size_t m = 0; m < stiffness[0].size(); m++) {
    largest = std::fmax(largest, std::fabs(stiffness[0][m]));
    change = std::fmax(change, std::fabs(stiffness[2][m] - stiffness[0][m]));
  }
  for(size_t m = 0; m < stiffness[0].size(); m++) {
    EXPECT_NEAR(stiffness[1][m], stiffness[0][m], 1e-10 * largest) << m;
  }
  EXPECT_GT(change, 0.05 * largest);
}

/* the mass, centre of mass and inertia about it of the flat plate: of one
layer, the plate's, rho t^2 / 12 of the thickness included; of two layers
of different densities, their sums, the centre of mass off the
mid-surface */
TEST(AncfLayeredShell, RestInertiaIsThePlates) {
  for(int two = 0; two < 2; two++) {
    LayeredOptions o;
    if(two) {
      o.layers = kTwoLayers;
    }
    auto context = LoadLayered(o, "layered_inertia");
    auto shell = Layered(*context);
    ASSERT_NE(shell, nullptr);
    const ksl_inertia_t& inertia = shell->get_inertia();
    const double a = o.a, b = o.b;
    /* the layers: z from, z to, density */
    std::vector<std::array<double, 3>> layers;
    if(two) {
      layers = {{-0.025, -0.005, 1200.0}, {-0.005, 0.025, 900.0}};
    } else {
      layers = {{-0.025, 0.025, o.density}};
    }
    double mass = 0.0, first = 0.0, second = 0.0;
    for(const auto& [z0, z1, rho] : layers) {
      mass += rho * a * b * (z1 - z0);
      first += rho * a * b * 0.5 * (z1 * z1 - z0 * z0);
      second += rho * a * b * (z1 * z1 * z1 - z0 * z0 * z0) / 3.0;
    }
    const double zc = first / mass;
    const double izz_c = second - mass * zc * zc;
    EXPECT_NEAR(inertia.m, mass, 1e-10 * mass) << two;
    EXPECT_NEAR(inertia.mt.x, mass * 0.5 * a, 1e-10 * mass) << two;
    EXPECT_NEAR(inertia.mt.y, mass * 0.5 * b, 1e-10 * mass) << two;
    EXPECT_NEAR(inertia.mt.z, first, 1e-10 * mass) << two;
    EXPECT_NEAR(inertia.Ixx, mass * b * b / 12.0 + izz_c, 1e-10 * mass) << two;
    EXPECT_NEAR(inertia.Iyy, mass * a * a / 12.0 + izz_c, 1e-10 * mass) << two;
    EXPECT_NEAR(inertia.Izz, mass * (a * a + b * b) / 12.0, 1e-10 * mass)
      << two;
    EXPECT_NEAR(inertia.Ixy, 0.0, 1e-10 * mass);
    EXPECT_NEAR(inertia.Iyz, 0.0, 1e-10 * mass);
    EXPECT_NEAR(inertia.Izx, 0.0, 1e-10 * mass);
  }
}

/* the influence screws of node frame k are the derivatives of its
displacement in the elastic coordinates, zero outside the node's
coordinates, and its quadratic term the derivative of the influence screws
along the rates */
static void ExpectNodeKinematics(const shift::core::body::Ancf& shell,
                                 unsigned int k, const std::vector<double>& eta,
                                 const std::vector<double>& eta_dot,
                                 const std::string& name) {
  const size_t n = shell.get_elastic_count();
  ksl_SE3_t d;
  std::vector<ksl_screw_t> h(n);
  ksl_screw_t gamma;
  shell.EvaluateNode(k, eta.data(), eta_dot.data(), &d, h.data(), &gamma);
  std::vector<unsigned int> own;
  ASSERT_TRUE(static_cast<const shift::core::body::Base&>(shell)
                .NodeElasticCoordinates(k, &own));
  std::vector<bool> listed(n, false);
  for(unsigned int j : own) {
    listed[j] = true;
  }
  const double step = 1e-6;
  for(size_t j = 0; j < n; j++) {
    if(!listed[j]) {
      for(int c = 0; c < 6; c++) {
        EXPECT_EQ(h[j].at[c], 0.0) << name << " " << j;
      }
    }
    std::vector<double> plus = eta, minus = eta;
    plus[j] += step;
    minus[j] -= step;
    ksl_SE3_t dp, dm;
    shell.EvaluateNode(k, plus.data(), nullptr, &dp, nullptr, nullptr);
    shell.EvaluateNode(k, minus.data(), nullptr, &dm, nullptr, nullptr);
    ksl_vec3_t moment, velocity;
    ksl_cross_vv(&h[j].ang, &d.t, &moment);
    ksl_add_vv(&h[j].lin, &moment, &velocity);
    for(int c = 0; c < 3; c++) {
      EXPECT_NEAR(velocity.at[c], (dp.t.at[c] - dm.t.at[c]) / (2.0 * step),
                  1e-6)
        << name << " " << j;
    }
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
  std::vector<double> plus = eta, minus = eta;
  for(size_t j = 0; j < n; j++) {
    plus[j] += step * eta_dot[j];
    minus[j] -= step * eta_dot[j];
  }
  std::vector<ksl_screw_t> hp(n), hm(n);
  ksl_SE3_t dp;
  shell.EvaluateNode(k, plus.data(), nullptr, &dp, hp.data(), nullptr);
  shell.EvaluateNode(k, minus.data(), nullptr, &dp, hm.data(), nullptr);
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

/* the frames at the corners x = a of a deformed, moving plate (root
clamped or free), at a node of the first column and on a cylindrical panel,
offset from their nodes */
TEST(AncfLayeredShell, NodeKinematicsMatchDifferences) {
  for(int shape = 0; shape < 4; shape++) {
    LayeredOptions o;
    o.clamped_root = shape != 1;
    o.tip1 = "[1.02, 0.47, 0.03]";
    if(shape == 2) {
      o.tip0 = "[0.01, 0.48, -0.02]";
    }
    if(shape == 3) {
      o.surface = R"({"cylinder": 0.5})";
      o.b = 1.2;
      o.tip1 = "[1.0, 0.466, -0.19]";
      o.layers = kTwoLayers;
    }
    auto context = LoadLayered(o, "layered_node");
    auto shell = Layered(*context);
    ASSERT_NE(shell, nullptr);
    ASSERT_EQ(shell->get_node_count(), 2u);
    const std::string name = "shape " + std::to_string(shape);
    for(unsigned int k = 0; k < 2; k++) {
      ExpectNodeKinematics(*shell, k, Deformation(*shell, 0.02),
                           Deformation(*shell, 0.8, 1.0),
                           name + " frame " + std::to_string(k));
    }
  }
}

static LayeredOptions Swing() {
  LayeredOptions o;
  o.joint = "revolute";
  o.hanging = true;
  o.gravity = 9.81;
  return o;
}

/* deformed and moving, the plate gives the same state derivatives in RNCA,
ABA and DCA */
TEST(AncfLayeredShell, SolversAgree) {
  LayeredOptions o = Swing();
  o.time_span = 0.02;
  o.layers = kTwoLayers;
  std::vector<double> state;
  {
    auto context = LoadLayered(o, "layered_swing");
    context->set_state_observer(
      [&state](double, const std::vector<double>& y) { state = y; });
    context->Simulate();
  }
  ASSERT_FALSE(state.empty());
  std::vector<std::vector<double>> derivatives;
  for(const std::string solver : {"rnca", "aba", "dca"}) {
    o.solver = solver;
    auto context = LoadLayered(o, "layered_solvers_" + solver);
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
    ASSERT_FALSE(s->Solve(o.time_span, y, dy)) << solver;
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

/* a shell of 1643 elastic coordinates, deformed and moving on its hinge:
ABA and DCA, which factor its constant M_ee by its pattern, and RNCA, which
condenses it, give the same state derivatives, and the body stores its
matrices by their patterns, not densely. RNCA factors M_ee in another order
(by supernodes) than ABA and DCA (by its envelope): the condensed equations,
M_bb - B M_ee^-1 B^T, cancel nearly all of the shell's rigid mass and raise
rounding of 1e-16 in the solutions of M_ee to about 1e-8 of the
derivatives, so RNCA is held to 1e-6 and DCA, with ABA's factor, to 1e-8 */
TEST(AncfLayeredShell, LargeShellSolversAgree) {
  LayeredOptions o;
  o.joint = "revolute";
  o.gravity = 9.81;
  o.nx = 24;
  o.ny = 10;
  o.a = 2.4;
  o.b = 1.0;
  o.tip0 = "[2.4, 0.0, 0.0]";
  o.tip1 = "[2.4, 1.0, 0.0]";
  const char* solvers[] = {"aba", "dca", "rnca"};
  std::vector<std::vector<double>> derivatives;
  for(const std::string solver : solvers) {
    o.solver = solver;
    auto context = LoadLayered(o, "layered_large_" + solver);
    shift::core::body::Ancf* shell = Layered(*context);
    ASSERT_NE(shell, nullptr);
    const unsigned int n = shell->get_elastic_count();
    /* 25 x 11 nodes of 6, less the clamped root node's 6 and the
    restraint of its neighbour along x (1) */
    EXPECT_EQ(n, 6u * 25u * 11u - 7u);
    /* nine nodes' coordinates at most share an element with one */
    EXPECT_LT(shell->get_stiffness().values().size(), size_t(n) * 6 * 9);
    EXPECT_LT(shell->get_mass_ee()->values().size(), size_t(n) * 6 * 9);
    context->get_active_integrators()[0]->Initialize();
    auto s = (*context)["model_parameters"]["solvers"][0]
               .get_data<shift::core::solver::Base>();
    s->Initialize();
    std::vector<double> y(context->get_state_count() +
                            context->get_auxiliary_state_count(),
                          0.0);
    const std::vector<double> eta = Deformation(*shell, 1e-3);
    const std::vector<double> eta_dot = Deformation(*shell, 0.05, 0.8);
    const int q = shell->get_elastic_q_index();
    const int dq = int(context->get_q_count()) + shell->get_elastic_dq_index();
    for(unsigned int m = 0; m < n; m++) {
      y[size_t(q) + m] = eta[m];
      y[size_t(dq) + m] = eta_dot[m];
    }
    y[context->get_q_count()] = 0.7; /* the hinge's rate */
    std::vector<double> dy(y.size(), 0.0);
    ASSERT_FALSE(s->Solve(0.0, y, dy)) << solver;
    derivatives.push_back(dy);
  }
  double largest = 0.0;
  for(size_t k = 0; k < derivatives[0].size(); k++) {
    const double reference = derivatives[0][k];
    largest = std::fmax(largest, std::fabs(reference));
    for(size_t s = 1; s < derivatives.size(); s++) {
      const double tolerance = solvers[s] == std::string("rnca") ? 1e-6 : 1e-8;
      EXPECT_NEAR(derivatives[s][k], reference,
                  tolerance * std::fmax(1.0, std::fabs(reference)))
        << solvers[s] << " " << k;
    }
  }
  EXPECT_GT(largest, 1.0);
}

/* a four-bar (a closed loop, which RNCA solves) with a shell hinged to its
crank: RNCA condenses the shell,
whose elastic coordinates are in no loop, and gives the state derivatives
of its general path, which keeps them in the mass matrix */
static std::string FourBarWithShell() {
  return R"({"model_parameters": {"version": "0.2",
  "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
            "time": "seconds"},
  "gravity": [0.0, 0.0, 9.81], "solvers": [{"type": "rnca"}],
  "integrators": [{"type": "ode113", "time_span": 0.001, "time_step": 0.001,
                   "relative_error": 1e-10, "absolute_error": 1e-10}]},
 "assemblies": [{"name": "a",
  "bodies": [
   {"name": "ground", "geometry": [], "center_of_mass": [0.5, 0.0, 0.0],
    "inertia": {"mass": 1.0, "Ixx": 0.1, "Iyy": 0.1, "Izz": 0.1,
                "Ixy": 0.0, "Iyz": 0.0, "Izx": 0.0},
    "frames": [{"name": "d", "T": [1.0, 0.0, 0.0]}]},
   {"name": "crank", "geometry": [], "center_of_mass": [0.0, 0.0, 0.2],
    "inertia": {"mass": 0.5, "Ixx": 0.01, "Iyy": 0.01, "Izz": 0.002,
                "Ixy": 0.0, "Iyz": 0.0, "Izx": 0.0},
    "frames": [{"name": "b", "T": [0.0, 0.0, 0.4]},
               {"name": "s", "T": [0.0, 0.1, 0.2]}]},
   {"name": "coupler", "geometry": [], "center_of_mass": [0.45, 0.0, 0.05],
    "inertia": {"mass": 0.8, "Ixx": 0.002, "Iyy": 0.06, "Izz": 0.06,
                "Ixy": 0.0, "Iyz": 0.0, "Izx": 0.001},
    "frames": [{"name": "c", "T": [0.9, 0.0, 0.1]}]},
   {"name": "rocker", "geometry": [], "center_of_mass": [-0.05, 0.0, 0.25],
    "inertia": {"mass": 0.6, "Ixx": 0.015, "Iyy": 0.015, "Izz": 0.002,
                "Ixy": 0.0, "Iyz": 0.0, "Izx": 0.0},
    "frames": [{"name": "c", "T": [-0.1, 0.0, 0.5]}]},
   {"name": "shell", "type": "ancf", "element": "layered_shell",
    "geometry": [], "density": 1000.0, "youngs_modulus": 1.0e6,
    "poisson_ratio": 0.3, "thickness": 0.02, "size": [0.4, 0.2],
    "element_counts": [3, 2], "attachments": [{"frame": "tip"}],
    "frames": [{"name": "tip", "T": [0.4, 0.2, 0.0]}]}],
  "joints": [
   {"name": "base", "type": "rigid", "parent": [["fixed"], "origin"],
    "child": [["ground"], "origin"]},
   {"name": "a", "type": "revolute", "axis": [0, 1, 0],
    "initial_velocity": 1.5, "parent": [["ground"], "origin"],
    "child": [["crank"], "origin"]},
   {"name": "b", "type": "revolute", "axis": [0, 1, 0],
    "parent": [["crank"], "b"], "child": [["coupler"], "origin"]},
   {"name": "d", "type": "revolute", "axis": [0, 1, 0],
    "parent": [["ground"], "d"], "child": [["rocker"], "origin"]},
   {"name": "c", "type": "revolute", "axis": [0, 1, 0],
    "parent": [["coupler"], "c"], "child": [["rocker"], "c"]},
   {"name": "hinge", "type": "revolute", "axis": [0, 1, 0],
    "initial_velocity": -0.8, "parent": [["crank"], "s"],
    "child": [["shell"], "origin"]}]}]}
)";
}

TEST(AncfLayeredShell, CondensedInALoopModel) {
  const std::string path = testing::TempDir() + "/four_bar_shell.json";
  {
    std::ofstream file(path);
    file << FourBarWithShell();
  }
  std::vector<std::vector<double>> derivatives;
  for(int condense = 1; condense >= 0; condense--) {
    auto context = std::make_unique<shift::core::Context>();
    context->LoadJSON(path);
    ASSERT_FALSE(context->get_jacobian().get_substructures().empty());
    shift::core::body::Ancf* shell = Layered(*context);
    ASSERT_NE(shell, nullptr);
    auto s = dynamic_cast<shift::core::solver::RNCA*>(
      (*context)["model_parameters"]["solvers"][0]
        .get_data<shift::core::solver::Base>());
    ASSERT_NE(s, nullptr);
    context->get_active_integrators()[0]->Initialize();
    s->set_condense(condense != 0);
    s->Initialize();
    EXPECT_EQ(s->get_condensed_count(), size_t(condense));
    /* a consistent state from the solver's initialization, the shell
    deformed and moving */
    std::vector<double> y(context->get_state_count() +
                            context->get_auxiliary_state_count(),
                          0.0);
    const std::vector<double>& q = context->get_q();
    std::copy(q.begin(), q.begin() + context->get_state_count(), y.begin());
    const unsigned int n = shell->get_elastic_count();
    const std::vector<double> eta = Deformation(*shell, 2e-3);
    const std::vector<double> eta_dot = Deformation(*shell, 0.1, 0.8);
    const size_t qe = size_t(shell->get_elastic_q_index());
    const size_t dqe =
      context->get_q_count() + size_t(shell->get_elastic_dq_index());
    for(unsigned int m = 0; m < n; m++) {
      y[qe + m] = eta[m];
      y[dqe + m] = eta_dot[m];
    }
    std::vector<double> dy(y.size(), 0.0);
    ASSERT_FALSE(s->Solve(0.0, y, dy)) << condense;
    derivatives.push_back(dy);
  }
  std::remove(path.c_str());
  double largest = 0.0;
  for(size_t k = 0; k < derivatives[0].size(); k++) {
    const double reference = derivatives[1][k];
    largest = std::fmax(largest, std::fabs(reference));
    EXPECT_NEAR(derivatives[0][k], reference,
                1e-8 * std::fmax(1.0, std::fabs(reference)))
      << k;
  }
  EXPECT_GT(largest, 1.0);
}

/* undamped, the swinging plate and the body hanging from it keep their
energy, kinetic, gravitational and strain */
TEST(AncfLayeredShell, EnergyIsConserved) {
  LayeredOptions o = Swing();
  o.time_span = 0.03;
  for(const std::string solver : {"rnca", "aba"}) {
    o.solver = solver;
    auto context = LoadLayered(o, "layered_energy_" + solver);
    auto shell = Layered(*context);
    ASSERT_NE(shell, nullptr);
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
             shell->ElasticEnergy(q + shell->get_elastic_q_index());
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
        strain, shell->ElasticEnergy(y.data() + shell->get_elastic_q_index()));
    });
    context->Simulate();
    ASSERT_FALSE(last.empty());
    solve(o.time_span, last);
    EXPECT_GT(kinetic, 0.01) << solver;
    EXPECT_GT(strain, 1e-5 * kinetic) << solver;
    EXPECT_NEAR(energy(), initial, 1e-6 * std::fabs(initial) + 1e-7 * kinetic)
      << solver;
  }
}

/* what a model file may not ask of a layered shell */
TEST(AncfLayeredShell, RefusesWhatItCannotModel) {
  auto refused = [](const LayeredOptions& o, const std::string& needle) {
    try {
      LoadLayered(o, "layered_refused");
    } catch(const shift::core::Exception& e) {
      EXPECT_NE(std::string(e.what()).find(needle), std::string::npos)
        << e.what();
      return;
    }
    ADD_FAILURE() << "loaded: " << needle;
  };
  const double e[3] = {1e6, 1e6, 1e6}, nu[3] = {0.3, 0.3, 0.3},
               g[3] = {0.4e6, 0.4e6, 0.4e6};
  LayeredOptions o;
  o.thickness = 0.0;
  refused(o, "thickness");
  o = LayeredOptions();
  o.layers = kTwoLayers;
  o.extra = R"(, "thickness": 0.05)";
  refused(o, "thickness is given by each of its layers");
  o = LayeredOptions();
  o.layers = R"([{"thickness": 0.05, "density": 1000,
    "youngs_moduli": [1e6, 1e6], "poisson_ratios": [0.3, 0.3, 0.3],
    "shear_moduli": [4e5, 4e5, 4e5]}])";
  refused(o, "incorrect number of elements");
  o = LayeredOptions();
  const double unstable[3] = {0.6, 0.6, 0.6};
  o.layers = "[" + Layer(0.05, 1000, e, unstable, g, 0.0) + "]";
  refused(o, "not a material");
  o = LayeredOptions();
  o.layers = "[" + Layer(0.05, 0.0, e, nu, g, 0.0) + "]";
  refused(o, "positive thickness and density");
  o = LayeredOptions();
  o.element = "shell";
  o.extra = std::string(R"(, "layers": )") + kTwoLayers;
  refused(o, "layers is a key of the layered_shell");
  o = LayeredOptions();
  o.extra = R"(, "path": [[0, 0, 0], [1, 0, 0]])";
  refused(o, "path");
}
