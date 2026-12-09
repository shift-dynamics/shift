/* body::Ancf's thin shell (element shell: r, r_x, r_y and r_xy at each node
of a grid of bicubic Hermite elements, Dmitrochenko and Pogorelov 2003). The
elastic forces are the gradient of the strain energy and the stiffness at
rest its Hessian, for flat and curved, open and closed shells; with no
Poisson effect a plate clamped along an edge has the cantilever's
compliances, exactly, and its lowest frequency from above; a moment along
its free edge rolls it into a full cylinder; the node frames' influence
screws and quadratic terms are the derivatives of their motion; the rest
inertia is the plate's; RNCA, ABA and DCA agree; and energy is kept in a
free swing. */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <memory>
#include <set>
#include <sstream>
#include <utility>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "shift/core/body/ancf.h"
#include "shift/core/context.h"
#include "shift/core/exception.h"
#include "shift/core/integrator/base.h"
#include "shift/core/linearization.h"
#include "shift/core/solver/base.h"

#include "ksl/linalg.h"

/* the options of the test shell: a rectangle from the root at the origin */
struct ShellOptions {
  std::string solver = "rnca";
  std::string joint = "rigid"; /*!< at the root: rigid, revolute (y) */
  int nx = 2, ny = 2;
  double a = 1.0, b = 0.5;
  double thickness = 0.01;
  double density = 1000.0;
  double youngs_modulus = 1.0e7;
  double poisson_ratio = 0.3;
  std::string surface; /*!< e.g. {"cylinder": 0.5}; empty: flat */
  std::string clamped_edge;
  bool clamped_root = true;
  double gravity = 0.0;
  double damping_ratio = 0.0;
  double time_span = 0.001;
  /*!< the frames tip0 and tip1, attached */
  std::string tip0 = "[1.0, 0.0, 0.0]", tip1 = "[1.0, 0.5, 0.0]";
  bool hanging = false; /*!< a body on a revolute joint (x) at tip1 */
  /*!< a crank about y at (1.3, 0, 0), its end 0.3 along its -x pinned
   * (about y) to tip0, so that it moves the corner out of plane */
  bool loop = false;
  std::string extra;    /*!< more keys of the shell */
};

static std::string ShellModel(const ShellOptions& o) {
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
  "bodies": [{"name": "shell", "type": "ancf", "element": "shell",
    "geometry": [], "density": )"
     << o.density << R"(, "youngs_modulus": )" << o.youngs_modulus
     << R"(, "poisson_ratio": )" << o.poisson_ratio << R"(, "thickness": )"
     << o.thickness << R"(, "size": [)" << o.a << ", " << o.b
     << R"(], "element_counts": [)" << o.nx << ", " << o.ny << "]"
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
  if(o.loop) {
    ss << R"(,
   {"name": "crank", "geometry": [], "center_of_mass": [-0.15, 0.0, 0.0],
    "frames": [{"name": "end", "T": [-0.3, 0.0, 0.0]}],
    "inertia": {"mass": 0.2, "Ixx": 0.0001, "Iyy": 0.002, "Izz": 0.002,
                "Ixy": 0.0, "Iyz": 0.0, "Izx": 0.0}})";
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
  if(o.loop) {
    ss << R"(,
   {"name": "crank_pin", "type": "revolute", "axis": [0, 1, 0],
    "initial_velocity": 0.5,
    "parent": [["fixed"], "crank_hinge"], "child": [["crank"], "origin"]},
   {"name": "tip_pin", "type": "revolute", "axis": [0, 1, 0],
    "parent": [["shell"], "tip0"], "child": [["crank"], "end"]})";
  }
  ss << "]}]";
  if(o.loop) {
    ss << R"(, "frames": [{"name": "crank_hinge", "T": [1.3, 0.0, 0.0]}])";
  }
  ss << "}\n";
  return ss.str();
}

static std::unique_ptr<shift::core::Context> LoadShell(const ShellOptions& o,
                                                       const std::string& name) {
  const std::string path = testing::TempDir() + "/" + name + ".json";
  {
    std::ofstream file(path);
    file << ShellModel(o);
  }
  auto context = std::make_unique<shift::core::Context>();
  context->LoadJSON(path);
  std::remove(path.c_str());
  return context;
}

static shift::core::body::Ancf* Shell(shift::core::Context& context) {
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

/* a flat plate (root clamped or not), an open cylindrical panel clamped
along an edge and a closed cylinder: free of stress at rest, the force the
energy's gradient for a large deformation, and the stiffness at rest the
force's Jacobian there */
TEST(AncfShell, ElasticForceIsTheEnergyGradient) {
  struct Case {
    const char* name;
    ShellOptions o;
  };
  std::vector<Case> cases;
  {
    ShellOptions o;
    cases.push_back({"flat", o});
    o.clamped_root = false;
    cases.push_back({"flat, root free", o});
  }
  {
    ShellOptions o;
    o.surface = R"({"cylinder": 0.5})";
    o.b = 1.2;
    o.clamped_edge = "x0";
    o.tip1 = "[1.0, 0.466, -0.19]";
    cases.push_back({"panel", o});
  }
  {
    ShellOptions o;
    o.surface = R"({"cylinder": 0.2})";
    o.b = 2.0 * M_PI * 0.2;
    o.ny = 4;
    o.nx = 1;
    o.tip1 = "[1.0, 0.0, -0.4]";
    cases.push_back({"closed", o});
  }
  for(const Case& c : cases) {
    auto context = LoadShell(c.o, "shell_gradient");
    auto shell = Shell(*context);
    ASSERT_NE(shell, nullptr);
    const size_t n = shell->get_elastic_count();
    const std::vector<double> zero(n, 0.0);
    EXPECT_NEAR(shell->ElasticEnergy(zero.data()), 0.0, 1e-18) << c.name;
    for(double f : ElasticForce(*shell, zero)) {
      EXPECT_NEAR(f, 0.0, 1e-9) << c.name;
    }
    const std::vector<double> eta = Deformation(*shell, 0.05);
    const std::vector<double> force = ElasticForce(*shell, eta);
    double largest = 0.0;
    for(size_t j = 0; j < n; j++) {
      const double h = 1e-6;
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
    /* the differences of the forces, whose round-off is that of the
    stiffest entries */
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

/* with no Poisson effect, a plate clamped along x = 0 is a cantilever of
width b: a load P spread evenly along its free edge (the consistent nodal
loads of the edge) bends it by P a^3 / 3EI and turns its edge by P a^2 /
2EI, I = b t^3 / 12, exactly for any number of elements, which hold the
cubic deflection uniform in y; one along x stretches it by nearly P a / E b
t */
TEST(AncfShell, CantileverPlateIsTheBeams) {
  for(int nx : {1, 3}) {
    for(int ny : {1, 2}) {
      ShellOptions o;
      o.nx = nx;
      o.ny = ny;
      o.b = 0.2;
      o.tip1 = "[1.0, 0.2, 0.0]";
      o.poisson_ratio = 0.0;
      o.clamped_edge = "x0";
      auto context = LoadShell(o, "shell_cantilever");
      auto shell = Shell(*context);
      ASSERT_NE(shell, nullptr);
      const int ring = ny + 1;
      const int n = int(shell->get_elastic_count());
      ASSERT_EQ(n, 12 * nx * ring);
      std::vector<double> k = shell->get_stiffness().Dense();
      ASSERT_EQ(ksl_linalg_cholesky_rmo(k.data(), n), 0);
      /* the elastic coordinate of component c of node (i, j), i >= 1 */
      auto index = [&](int i, int j, int c) {
        return 12 * ((i - 1) * ring + j) + c;
      };
      const double e = o.youngs_modulus, t = o.thickness;
      const double ei = e * o.b * t * t * t / 12.0;
      const double hy = o.b / ny;
      /* the coordinates are lengths: r_y's change times h_y */
      for(int axis : {2, 0}) {
        /* q = 1 / b along the edge: q hy / 2 on each end of an element's
        edge, and the moments +-q hy^2 / 12 on its r_y */
        std::vector<double> f(size_t(n), 0.0), x(size_t(n), 0.0);
        const double q = 1.0 / o.b;
        for(int j = 0; j < ny; j++) {
          f[index(nx, j, axis)] += 0.5 * q * hy;
          f[index(nx, j + 1, axis)] += 0.5 * q * hy;
          f[index(nx, j, 6 + axis)] += q * hy / 12.0;
          f[index(nx, j + 1, 6 + axis)] -= q * hy / 12.0;
        }
        ksl_linalg_cholesky_solve_rmo(k.data(), f.data(), x.data(), n);
        for(int j = 0; j <= ny; j++) {
          ksl_vec3_t v[4];
          shell->ShellNodeState(shell->ShellNode(nx, j), x.data(), v);
          if(axis == 2) {
            EXPECT_NEAR(v[0].z, 1.0 / (3.0 * ei), 1e-8 / (3.0 * ei))
              << nx << " " << ny << " " << j;
            EXPECT_NEAR(v[1].z, 1.0 / (2.0 * ei), 1e-8 / (2.0 * ei))
              << nx << " " << ny << " " << j;
            EXPECT_NEAR(v[2].z, 0.0, 1e-8 / ei);
          } else {
            /* the clamped edge holds r_x, so the strain is zero there
            and the plate stiffer along x by a part that falls as 1 / nx,
            as the clamped cable's (11 and 3.9 % for 1 and 3 elements) */
            const double stretch = 1.0 / (e * o.b * t);
            const double error = 1.0 - x[index(nx, j, 0)] / stretch;
            EXPECT_GT(error, 0.0) << nx << " " << ny << " " << j;
            EXPECT_LT(error, 0.12 / nx) << nx << " " << ny << " " << j;
            EXPECT_NEAR(x[index(nx, j, 1)], 0.0, 1e-8 * stretch);
          }
        }
      }
    }
  }
}

/* the frequencies (rad/s) of the linearized model at rest, ascending, and
their damping ratios */
static std::vector<double> Frequencies(const ShellOptions& o,
                                       std::vector<double>* zeta = nullptr) {
  auto context = LoadShell(o, "shell_modes");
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
is the cantilever's bending, 1.8751^2 sqrt(EI / rho A a^4), from above
(the consistent mass: errors of 3e-5 with 4 elements along x, as the
cable's); with damping_ratio, it has that damping ratio */
TEST(AncfShell, CantileverPlateFrequency) {
  ShellOptions o;
  o.nx = 4;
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
  EXPECT_GE(omega[0], exact * (1.0 - 1e-9));
  EXPECT_NEAR(omega[0], exact, 1e-4 * exact);
  o.damping_ratio = 0.02;
  std::vector<double> zeta;
  const std::vector<double> damped = Frequencies(o, &zeta);
  ASSERT_GE(zeta.size(), 2u);
  EXPECT_NEAR(zeta[0], 0.02, 1e-4);
  EXPECT_NEAR(zeta[1], 0.02 * damped[1] / damped[0],
              2e-3 * damped[1] / damped[0]);
}

/* the influence screws of node frame k are the derivatives of its
displacement in the elastic coordinates, and its quadratic term the
derivative of the influence screws along the rates */
static void ExpectNodeKinematics(const shift::core::body::Ancf& shell,
                                 unsigned int k, const std::vector<double>& eta,
                                 const std::vector<double>& eta_dot,
                                 const std::string& name) {
  const size_t n = shell.get_elastic_count();
  ksl_SE3_t d;
  std::vector<ksl_screw_t> h(n);
  ksl_screw_t gamma;
  shell.EvaluateNode(k, eta.data(), eta_dot.data(), &d, h.data(), &gamma);
  const double step = 1e-6;
  for(size_t j = 0; j < n; j++) {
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

/* the corner frames of a deformed, moving plate (root clamped or not) and
of a cylindrical panel, offset from their nodes */
TEST(AncfShell, NodeKinematicsMatchDifferences) {
  for(int shape = 0; shape < 3; shape++) {
    ShellOptions o;
    o.clamped_root = shape != 1;
    o.tip1 = "[1.02, 0.47, 0.03]";
    if(shape == 2) {
      o.surface = R"({"cylinder": 0.5})";
      o.b = 1.2;
      o.tip1 = "[1.0, 0.466, -0.19]";
    }
    auto context = LoadShell(o, "shell_node");
    auto shell = Shell(*context);
    ASSERT_NE(shell, nullptr);
    ASSERT_EQ(shell->get_node_count(), 2u);
    const std::string name = "shape " + std::to_string(shape);
    for(unsigned int k = 0; k < 2; k++) {
      ExpectNodeKinematics(*shell, k, Deformation(*shell, 0.15),
                           Deformation(*shell, 0.8, 1.0),
                           name + " frame " + std::to_string(k));
    }
  }
}

/* with no Poisson effect, a moment M = 2 pi D b / a about y spread along
the free edge of the plate clamped along x = 0 rolls it into a cylinder.
Its change of curvature n . r_xx is the curvature k times the stretch
lambda^2, lambda = |r_x|, so that the energy per length, C eps^2 / 2 + D
lambda^4 k^2 / 2 less the moment's work m lambda k (per width, C = E t, D =
E t^3 / 12, eps = (lambda^2 - 1) / 2), is least at k = m / (D lambda^3) and
C eps lambda = -m k: the plate shortens by about 4 pi^2 t^2 / 12 a^2 and
rolls into a circle through the angle lambda k a, a little more than a full
turn (the strain measures hold for small strains, (t k)^2 << 1). The free
edge is then at sin(lambda k a) / k along x and (1 - cos(lambda k a)) / k
across. Static equilibrium by Newton's method in load steps, among
deformations uniform in y (the rows of nodes along y moving together in
the x-z plane), the moment's work that of M / 2 on each corner frame about
y, which is conservative for motion in that plane; the error of the free
edge, *error (1.96e-3 and 9.95e-5 a with 8 and 16 elements, converging as
h^4), and the largest 1 - R_cc of the corner frames, *turn */
static void RollIntoACylinder(int nx, double thickness, double* error,
                              double* turn, double* angle) {
  ShellOptions o;
  o.thickness = thickness;
  o.nx = nx;
  o.ny = 1;
  o.b = 0.1;
  o.tip1 = "[1.0, 0.1, 0.0]";
  o.poisson_ratio = 0.0;
  o.clamped_edge = "x0";
  auto context = LoadShell(o, "shell_roll");
  auto shell = Shell(*context);
  ASSERT_NE(shell, nullptr);
  ASSERT_EQ(shell->get_node_count(), 2u);
  const int n = int(shell->get_elastic_count());
  const double t = o.thickness;
  const double ei = o.youngs_modulus * o.b * t * t * t / 12.0;
  /* the reduced coordinates: x and z of r and r_x of each row i >= 1, the
  same for both nodes of the row */
  std::vector<std::vector<int>> columns;
  for(int i = 1; i <= nx; i++) {
    for(int c : {0, 2, 3, 5}) {
      columns.push_back({12 * (2 * (i - 1)) + c, 12 * (2 * (i - 1) + 1) + c});
    }
  }
  const int p = int(columns.size());
  auto residual = [&](const std::vector<double>& eta, double moment) {
    std::vector<double> f = ElasticForce(*shell, eta);
    for(unsigned int k = 0; k < 2; k++) {
      ksl_SE3_t d;
      std::vector<ksl_screw_t> h(static_cast<size_t>(n));
      shell->EvaluateNode(k, eta.data(), nullptr, &d, h.data(), nullptr);
      for(int j = 0; j < n; j++) {
        f[j] += 0.5 * moment * h[j].ang.y;
      }
    }
    std::vector<double> reduced(static_cast<size_t>(p), 0.0);
    for(int a = 0; a < p; a++) {
      for(int column : columns[a]) {
        reduced[a] += f[column];
      }
    }
    return reduced;
  };
  std::vector<double> eta(size_t(n), 0.0);
  auto move = [&](std::vector<double>* x, int a, double delta) {
    for(int column : columns[a]) {
      (*x)[column] += delta;
    }
  };
  const int steps = 16;
  for(int step = 1; step <= steps; step++) {
    const double moment = -2.0 * M_PI * ei * step / steps;
    std::vector<double> hessian;
    double previous = 1e300;
    for(int iteration = 0; iteration < 100; iteration++) {
      const std::vector<double> f = residual(eta, moment);
      double norm = 0.0;
      for(double value : f) {
        norm = std::fmax(norm, std::fabs(value));
      }
      if(norm < 1e-9) {
        break;
      }
      if(hessian.empty() || norm > 0.5 * previous) {
        hessian.assign(size_t(p) * p, 0.0);
        for(int b = 0; b < p; b++) {
          const double h = 1e-7;
          std::vector<double> plus = eta, minus = eta;
          move(&plus, b, h);
          move(&minus, b, -h);
          const std::vector<double> fp = residual(plus, moment);
          const std::vector<double> fm = residual(minus, moment);
          for(int a = 0; a < p; a++) {
            hessian[size_t(a) * p + b] = -(fp[a] - fm[a]) / (2.0 * h);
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
      std::vector<double> g = f;
      ksl_linalg_cholesky_solve_rmo(hessian.data(), g.data(), delta.data(), p);
      for(int a = 0; a < p; a++) {
        move(&eta, a, delta[a]);
      }
    }
  }
  /* the exact roll */
  const double c = o.youngs_modulus * t, d = c * t * t / 12.0;
  const double m = 2.0 * M_PI * d / o.a;
  double lambda = 1.0, k = 0.0;
  for(int iteration = 0; iteration < 100; iteration++) {
    k = m / (d * lambda * lambda * lambda);
    const double epsilon = -m * k / (c * lambda);
    lambda = std::sqrt(1.0 + 2.0 * epsilon);
  }
  *angle = lambda * k * o.a;
  const double x = std::sin(*angle) / k, z = (1.0 - std::cos(*angle)) / k;
  /* the free edge's nodes at 1 + eta along x */
  const int tip = 12 * (2 * (nx - 1));
  *error = std::fmax(std::fabs(1.0 + eta[tip] - x),
                     std::fabs(std::fabs(eta[tip + 2]) - z));
  *turn = 0.0;
  for(unsigned int k = 0; k < 2; k++) {
    ksl_SE3_t d;
    shell->EvaluateNode(k, eta.data(), nullptr, &d, nullptr, nullptr);
    for(int c = 0; c < 3; c++) {
      *turn = std::fmax(*turn, 1.0 - d.R.at[c][c]);
    }
  }
}

TEST(AncfShell, EdgeMomentRollsItIntoACylinder) {
  double error8, turn8, error16, turn16, angle;
  RollIntoACylinder(8, 0.01, &error8, &turn8, &angle);
  RollIntoACylinder(16, 0.01, &error16, &turn16, &angle);
  EXPECT_GT(angle - 2.0 * M_PI, 1e-3);
  EXPECT_LT(error8, 2e-3);
  EXPECT_LT(error16, error8 / 10.0);
  /* the frames turned by the angle less a full turn, the slope of the edge
  converging more slowly than its position (errors 4.2e-3 and 6.4e-4) */
  const double excess = angle - 2.0 * M_PI;
  const double miss8 = std::fabs(std::acos(1.0 - turn8) - excess);
  const double miss16 = std::fabs(std::acos(1.0 - turn16) - excess);
  EXPECT_LT(miss8, 5e-3);
  EXPECT_LT(miss16, miss8 / 4.0);
}

/* the rest inertia is that of the rigid plate, with its thickness */
TEST(AncfShell, RestInertiaIsThePlates) {
  ShellOptions o;
  o.thickness = 0.05;
  auto context = LoadShell(o, "shell_inertia");
  auto shell = Shell(*context);
  ASSERT_NE(shell, nullptr);
  const ksl_inertia_t& inertia = shell->get_inertia();
  const double a = o.a, b = o.b, t = o.thickness;
  const double mass = o.density * a * b * t;
  EXPECT_NEAR(inertia.m, mass, 1e-10);
  EXPECT_NEAR(inertia.mt.x, mass * 0.5 * a, 1e-10);
  EXPECT_NEAR(inertia.mt.y, mass * 0.5 * b, 1e-10);
  EXPECT_NEAR(inertia.mt.z, 0.0, 1e-10);
  EXPECT_NEAR(inertia.Ixx, mass * (b * b + t * t) / 12.0, 1e-10);
  EXPECT_NEAR(inertia.Iyy, mass * (a * a + t * t) / 12.0, 1e-10);
  EXPECT_NEAR(inertia.Izz, mass * (a * a + b * b) / 12.0, 1e-10);
  EXPECT_NEAR(inertia.Ixy, 0.0, 1e-10);
  EXPECT_NEAR(inertia.Iyz, 0.0, 1e-10);
  EXPECT_NEAR(inertia.Izx, 0.0, 1e-10);
}

static ShellOptions Swing() {
  ShellOptions o;
  o.joint = "revolute";
  o.hanging = true;
  o.gravity = 9.81;
  o.youngs_modulus = 2.0e6;
  return o;
}

/* deformed and moving, the plate gives the same state derivatives in RNCA,
ABA and DCA */
TEST(AncfShell, SolversAgree) {
  ShellOptions o = Swing();
  o.time_span = 0.03;
  std::vector<double> state;
  {
    auto context = LoadShell(o, "shell_swing");
    context->set_state_observer(
      [&state](double, const std::vector<double>& y) { state = y; });
    context->Simulate();
  }
  ASSERT_FALSE(state.empty());
  std::vector<std::vector<double>> derivatives;
  for(const std::string solver : {"rnca", "aba", "dca"}) {
    o.solver = solver;
    auto context = LoadShell(o, "shell_solvers_" + solver);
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

/* undamped, the swinging plate and the body hanging from it keep their
energy, kinetic, gravitational and strain */
TEST(AncfShell, EnergyIsConserved) {
  ShellOptions o = Swing();
  o.time_span = 0.05;
  for(const std::string solver : {"rnca", "aba"}) {
    o.solver = solver;
    auto context = LoadShell(o, "shell_energy_" + solver);
    auto shell = Shell(*context);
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

/* the plate clamped along x = 0 with its corner pinned to a crank closes a
loop through node (2, 0): the loop's Jacobian has columns for that node's
twelve coordinates only (the others move it not at all), the factorization
takes some of them as dependent, and the run keeps the corner on the crank */
TEST(AncfShell, LoopThroughACornerNode) {
  ShellOptions o;
  o.loop = true;
  o.clamped_edge = "x0";
  o.gravity = 9.81;
  o.time_span = 0.02;
  auto context = LoadShell(o, "shell_loop");
  auto shell = Shell(*context);
  ASSERT_NE(shell, nullptr);
  std::vector<double> last;
  context->set_state_observer(
    [&last](double, const std::vector<double>& y) { last = y; });
  context->Simulate();
  ASSERT_FALSE(last.empty());
  const auto& jacobian = context->get_jacobian();
  ASSERT_EQ(jacobian.get_substructures().size(), 1u);
  const int first = shell->get_elastic_dq_index();
  const int end = first + int(shell->get_elastic_count());
  EXPECT_EQ(shell->get_elastic_count(), 6u * 12u);
  std::set<int> columns;
  for(const auto* sides : {&jacobian.get_positive_loop_members_compressed(),
                           &jacobian.get_negative_loop_members_compressed()}) {
    for(int member : (*sides)[0]) {
      if(member >= first && member < end) {
        columns.insert(member);
      }
    }
  }
  EXPECT_EQ(columns.size(), 12u);
  const auto& dependent = jacobian.get_is_dependent_po1();
  int elastic_dependent = 0;
  for(int m = first; m < end; m++) {
    elastic_dependent += dependent[size_t(m)];
  }
  EXPECT_GE(elastic_dependent, 1);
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
  /* the crank's end, (-0.3, 0, 0) turned by the angle about y */
  const ksl_vec3_t crank_end = ksl_vec3(1.3 - 0.3 * std::cos(angle), 0.0,
                                        0.3 * std::sin(angle));
  /* node (2, 0): the end x = a, y = 0 of element (1, 0) */
  ksl_vec3_t corner, normal;
  shell->ShellPoint(2, 1.0, 0.0, last.data() + shell->get_elastic_q_index(),
                    &corner, &normal);
  EXPECT_GT(std::fabs(angle), 1e-4);
  for(int c = 0; c < 3; c++) {
    EXPECT_NEAR(corner.at[c], crank_end.at[c], 1e-6) << c;
  }
}

/* what a model file may not ask of a shell */
TEST(AncfShell, RefusesWhatItCannotModel) {
  auto refused = [](const ShellOptions& o, const std::string& needle) {
    try {
      LoadShell(o, "shell_refused");
    } catch(const shift::core::Exception& e) {
      EXPECT_NE(std::string(e.what()).find(needle), std::string::npos)
        << e.what();
      return;
    }
    ADD_FAILURE() << "loaded: " << needle;
  };
  ShellOptions o;
  o.thickness = 0.0;
  refused(o, "thickness");
  o = ShellOptions();
  o.clamped_edge = "z0";
  refused(o, "clamped_edge");
  o = ShellOptions();
  o.clamped_edge = "x1";
  refused(o, "not on the clamped edge");
  o = ShellOptions();
  o.surface = R"({"cylinder": 0.1})";
  o.b = 1.0;
  refused(o, "circumference");
  o = ShellOptions();
  o.surface = R"({"cylinder": 0.2})";
  o.b = 2.0 * M_PI * 0.2;
  o.ny = 4;
  o.clamped_edge = "y0";
  refused(o, "closed surface has no edge");
  o = ShellOptions();
  o.extra = R"(, "path": [[0, 0, 0], [1, 0, 0]])";
  refused(o, "path");
  o = ShellOptions();
  o.extra = R"(, "section": {"radius": 0.01})";
  refused(o, "section");
}
