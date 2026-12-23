/* body::Ancf's bicubic layered shell (element layered_shell, interpolation
bicubic: r, r_x, r_y, r_xy and the director d at each node; the bending the
curvature of the bicubic mid-surface, the shears and the stretch from the
nodes). The elastic forces are the gradient of the strain energy and the
stiffness at rest its Hessian, for flat and curved, open and closed shells
of one or several layers; the rest inertia is the plate's; a plate clamped
along an edge deflects under an edge load as the shear-deformable beam does,
exactly, a sandwich with the stiffness and the shear of its layers; a thin
ring pinched across a diameter converges to the ring's closing, the
assumed membrane strains relaxing its locking;
the node frames' influence screws and quadratic terms are the derivatives
of their motion; RNCA, ABA and DCA agree; and the keys it does not take are
refused. */

#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "shift/core/body/ancf.h"
#include "shift/core/context.h"
#include "shift/core/exception.h"
#include "shift/core/integrator/base.h"
#include "shift/core/solver/base.h"

#include "ksl/linalg.h"

/* the test shell: a rectangle (or a cylinder) from the root at the origin */
struct BicubicOptions {
  std::string solver = "rnca";
  std::string joint = "rigid"; /*!< at the root: rigid, revolute (y) */
  std::string interpolation = "bicubic";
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
  std::string tip0 = "[1.0, 0.0, 0.0]", tip1 = "[1.0, 0.5, 0.0]";
  bool hanging = false; /*!< a body on a revolute joint (x) at tip1 */
  std::string element = "layered_shell";
};

static std::string BicubicModel(const BicubicOptions& o) {
  std::stringstream ss;
  ss << std::setprecision(17) << std::showpoint;
  ss << R"({"model_parameters": {"version": "0.2",
  "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
            "time": "seconds"},
  "gravity": [0.0, 0.0, )"
     << o.gravity << R"(], "solvers": [{"type": ")" << o.solver << R"("}],
  "integrators": [{"type": "ode113", "time_span": 0.02, "time_step": 0.001,
                   "relative_error": 1e-10, "absolute_error": 1e-10}]},
 "assemblies": [{"name": "a",
  "bodies": [{"name": "shell", "type": "ancf", "element": ")"
     << o.element << R"(", "interpolation": ")" << o.interpolation
     << R"(", "geometry": [])";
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
LoadBicubic(const BicubicOptions& o, const std::string& name) {
  const std::string path = testing::TempDir() + "/" + name + ".json";
  {
    std::ofstream file(path);
    file << BicubicModel(o);
  }
  auto context = std::make_unique<shift::core::Context>();
  try {
    context->LoadJSON(path);
  } catch(...) {
    std::remove(path.c_str());
    throw;
  }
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

/* two orthotropic layers at angles to x */
static const char* kTwoLayers = R"([
  {"thickness": 0.02, "density": 1200, "youngs_moduli": [8e6, 2e6, 2e6],
   "poisson_ratios": [0.3, 0.25, 0.4], "shear_moduli": [1e6, 0.8e6, 0.7e6],
   "angle": 0.4},
  {"thickness": 0.03, "density": 900, "youngs_moduli": [3e6, 1e6, 1.5e6],
   "poisson_ratios": [0.2, 0.3, 0.35], "shear_moduli": [0.6e6, 0.5e6, 0.4e6],
   "angle": -0.9}])";

/* the static displacement of the shell under the generalized forces f */
static std::vector<double> Static(const shift::core::body::Ancf& shell,
                                  const std::vector<double>& f) {
  const int n = int(shell.get_elastic_count());
  std::vector<double> k = shell.get_stiffness().Dense();
  EXPECT_EQ(ksl_linalg_cholesky_rmo(k.data(), n), 0);
  std::vector<double> x(size_t(n), 0.0);
  ksl_linalg_cholesky_solve_rmo(k.data(), f.data(), x.data(), n);
  return x;
}

/* a force per length \p q along the edge zeta (0 or 1, xi from 0 to 1) or
xi (0 or 1) of element k, integrated by five Gauss points */
static void AddLineLoad(const shift::core::body::Ancf& shell, unsigned int k,
                        bool along_x, double at, double length,
                        const ksl_vec3_t& q, std::vector<double>* f) {
  const double x[5] = {0.0469100770306680, 0.2307653449471585, 0.5,
                       0.7692346550528415, 0.9530899229693320};
  const double w[5] = {0.1184634425280945, 0.2393143352496832,
                       0.2844444444444444, 0.2393143352496832,
                       0.1184634425280945};
  for(int g = 0; g < 5; g++) {
    ksl_vec3_t force;
    ksl_product_av(w[g] * length, &q, &force);
    shell.AddLayeredSurfaceForce(k, along_x ? x[g] : at, along_x ? at : x[g],
                                 0.0, force, f->data());
  }
}

/* a flat plate (root clamped, root free with no clamped edge), an open
cylindrical panel of two orthotropic layers clamped along an edge and a
closed cylinder: free of stress at rest, the force the energy's gradient
for a large deformation, and the stiffness at rest the force's Jacobian
there */
TEST(AncfBicubicShell, ElasticForceIsTheEnergyGradient) {
  struct Case {
    const char* name;
    BicubicOptions o;
  };
  std::vector<Case> cases;
  {
    BicubicOptions o;
    cases.push_back({"flat", o});
    o.clamped_root = false;
    cases.push_back({"flat, root free", o});
  }
  {
    BicubicOptions o;
    o.surface = R"({"cylinder": 0.5})";
    o.b = 1.2;
    o.clamped_edge = "x0";
    o.layers = kTwoLayers;
    o.tip1 = "[1.0, 0.466, -0.19]";
    cases.push_back({"panel", o});
  }
  {
    BicubicOptions o;
    o.surface = R"({"cylinder": 0.2})";
    o.b = 2.0 * M_PI * 0.2;
    o.ny = 4;
    o.nx = 1;
    o.tip1 = "[1.0, 0.0, -0.4]";
    cases.push_back({"closed", o});
  }
  for(const Case& c : cases) {
    auto context = LoadBicubic(c.o, "bicubic_gradient");
    auto shell = Shell(*context);
    ASSERT_NE(shell, nullptr);
    ASSERT_TRUE(shell->is_bicubic_shell());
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
                  1e-5 * std::fmax(1.0, std::fabs(gradient)))
        << c.name << " " << j;
    }
    EXPECT_GT(largest, 1.0) << c.name;
    const std::vector<double>& K = shell->get_stiffness().Dense();
    double stiffest = 0.0;
    std::vector<double> differences(n * n);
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

/* the mass, first and second moments of a flat plate of one and of two
layers, the thickness included */
TEST(AncfBicubicShell, RestInertiaIsThePlates) {
  for(int two = 0; two < 2; two++) {
    BicubicOptions o;
    if(two) {
      o.layers = kTwoLayers;
    }
    auto context = LoadBicubic(o, "bicubic_inertia");
    auto shell = Shell(*context);
    ASSERT_NE(shell, nullptr);
    const ksl_inertia_t& inertia = shell->get_inertia();
    const double a = o.a, b = o.b;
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
  }
}

/* with no Poisson effect, a load P along z spread along the free edge of
the plate clamped along x = 0 deflects it by P a^3 / 3EI + P a / S, S =
b sum G_l t_l the shear stiffness (no shear correction), exactly for any
number of elements: the cubic mid-surface bends exactly and the shear is
constant; a sandwich of stiff faces and a soft core, with EI = b sum E_l
(z_1^3 - z_0^3) / 3 and its core's shear */
TEST(AncfBicubicShell, CantileverPlateIsTheBeams) {
  for(int sandwich = 0; sandwich < 2; sandwich++) {
    for(int nx : {1, 3}) {
      BicubicOptions o;
      o.nx = nx;
      o.ny = 2;
      o.b = 0.2;
      o.tip1 = "[1.0, 0.2, 0.0]";
      o.poisson_ratio = 0.0;
      o.clamped_edge = "x0";
      double ei = 0.0, shear = 0.0;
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
        shear = o.b * (2.0 * 2e7 * 0.01 + 4e4 * 0.03);
      } else {
        const double t = o.thickness;
        ei = o.youngs_modulus * o.b * t * t * t / 12.0;
        shear = o.youngs_modulus / 2.0 * o.b * t;
      }
      auto context = LoadBicubic(o, "bicubic_cantilever");
      auto shell = Shell(*context);
      ASSERT_NE(shell, nullptr);
      std::vector<double> f(shell->get_elastic_count(), 0.0);
      const ksl_vec3_t load = {{0.0, 0.0, 1.0 / o.b}};
      for(int j = 0; j < o.ny; j++) {
        AddLineLoad(*shell, (unsigned int)((nx - 1) * o.ny + j), false, 1.0,
                    o.b / o.ny, load, &f);
      }
      const std::vector<double> x = Static(*shell, f);
      const double expected = 1.0 / (3.0 * ei) + 1.0 / shear;
      for(int j = 0; j <= o.ny; j++) {
        ksl_vec3_t v[4];
        shell->ShellNodeState(shell->ShellNode((unsigned int)nx,
                                               (unsigned int)j),
                              x.data(), v);
        EXPECT_NEAR(v[0].z, expected, 1e-8 * expected)
          << sandwich << " " << nx << " " << j;
      }
    }
  }
}

/* the closing of a ring of radius R pinched by P across a diameter, (P R^3
/ EI)(pi / 4 - 2 / pi) for a thin ring (t / R = 0.01): on a cylinder of
width b, one element across and ny around, the root held at phi = 0, the
load along the line at phi = 90 and 270 degrees */
static double PinchedRing(const std::string& interpolation, int ny,
                          unsigned int* coordinates) {
  BicubicOptions o;
  o.interpolation = interpolation;
  o.nx = 1;
  o.ny = ny;
  o.a = 0.1;
  o.b = 2.0 * M_PI;
  o.thickness = 0.01;
  o.poisson_ratio = 0.0;
  o.surface = R"({"cylinder": 1.0})";
  o.tip0 = "[0.1, 0.0, 0.0]";
  o.tip1 = "[0.1, 0.0, -2.0]";
  auto context = LoadBicubic(o, "bicubic_ring");
  auto shell = Shell(*context);
  EXPECT_NE(shell, nullptr);
  *coordinates = shell->get_elastic_count();
  std::vector<double> f(shell->get_elastic_count(), 0.0);
  const unsigned int top = (unsigned int)ny / 4, bottom = 3u * top;
  /* P = 1 over the width a, inward: the top (y = R) along -y */
  const ksl_vec3_t down = {{0.0, -1.0 / o.a, 0.0}}, up = {{0.0, 1.0 / o.a, 0.0}};
  AddLineLoad(*shell, top, true, 0.0, o.a, down, &f);
  AddLineLoad(*shell, bottom, true, 0.0, o.a, up, &f);
  const std::vector<double> x = Static(*shell, f);
  const std::vector<double> zero(x.size(), 0.0);
  double closing = 0.0;
  for(unsigned int i = 0; i <= 1; i++) {
    ksl_vec3_t a[4], b[4], a0[4], b0[4];
    shell->ShellNodeState(shell->ShellNode(i, top), x.data(), a);
    shell->ShellNodeState(shell->ShellNode(i, bottom), x.data(), b);
    shell->ShellNodeState(shell->ShellNode(i, top), zero.data(), a0);
    shell->ShellNodeState(shell->ShellNode(i, bottom), zero.data(), b0);
    closing += 0.5 * ((a0[0].y - b0[0].y) - (a[0].y - b[0].y));
  }
  const double ei = o.youngs_modulus * o.a * std::pow(o.thickness, 3) / 12.0;
  return closing / ((M_PI / 4.0 - 2.0 / M_PI) / ei);
}

/* the stress at the faces: of a cantilever plate of one material and of a
sandwich, under an edge load, the bending stress E z M / EI of the face's
layer (compression on the side it bends to); of a closed cylinder under a
pressure, away from its held root, the hoop stress p R / t along the
circumference, in the body's coordinates */
TEST(AncfBicubicShell, FaceStresses) {
  for(int sandwich = 0; sandwich < 2; sandwich++) {
    BicubicOptions o;
    o.nx = 3;
    o.ny = 1;
    o.b = 0.2;
    o.tip1 = "[1.0, 0.2, 0.0]";
    o.poisson_ratio = 0.0;
    o.clamped_edge = "x0";
    double face = o.youngs_modulus, ei = 0.0;
    const double t = o.thickness;
    if(sandwich) {
      o.layers = R"([
  {"thickness": 0.01, "density": 2000, "youngs_moduli": [5e7, 5e7, 5e7],
   "poisson_ratios": [0, 0, 0], "shear_moduli": [2e7, 2e7, 2e7]},
  {"thickness": 0.03, "density": 100, "youngs_moduli": [1e5, 1e5, 1e5],
   "poisson_ratios": [0, 0, 0], "shear_moduli": [4e4, 4e4, 4e4]},
  {"thickness": 0.01, "density": 2000, "youngs_moduli": [5e7, 5e7, 5e7],
   "poisson_ratios": [0, 0, 0], "shear_moduli": [2e7, 2e7, 2e7]}])";
      const double tc = 0.03;
      face = 5e7;
      ei = o.b * (5e7 * (t * t * t - tc * tc * tc) + 1e5 * tc * tc * tc) /
           12.0;
    } else {
      ei = o.youngs_modulus * o.b * t * t * t / 12.0;
    }
    auto context = LoadBicubic(o, "bicubic_face_stress");
    auto shell = Shell(*context);
    ASSERT_NE(shell, nullptr);
    /* small enough to be linear */
    const double load = 1e-7;
    std::vector<double> f(shell->get_elastic_count(), 0.0);
    AddLineLoad(*shell, 2u, false, 1.0, o.b,
                ksl_vec3(0.0, 0.0, load / o.b), &f);
    const std::vector<double> x = Static(*shell, f);
    const double xi[4] = {0.2, 0.7, 0.2, 0.7}, zeta[4] = {0.5, 0.1, 0.5, 0.1};
    const int side[4] = {1, 1, -1, -1};
    for(unsigned int k = 0; k < 3; k++) {
      double stress[24];
      shell->LayeredFaceStresses(k, 4, xi, zeta, side, x.data(), stress);
      for(int p = 0; p < 4; p++) {
        const double moment = load * (1.0 - (k + xi[p]) / 3.0);
        const double expected = -side[p] * face * 0.5 * t * moment / ei;
        EXPECT_NEAR(stress[6 * p], expected, 1e-4 * std::fabs(expected))
          << sandwich << " " << k << " " << p;
        for(int c : {1, 3}) {
          EXPECT_NEAR(stress[6 * p + c], 0.0, 1e-4 * std::fabs(expected))
            << sandwich << " " << k << " " << p << " " << c;
        }
      }
    }
  }
  BicubicOptions o;
  const double radius = 0.2;
  o.thickness = 0.005;
  o.surface = R"({"cylinder": 0.2})";
  o.a = 0.5;
  o.b = 2.0 * M_PI * radius;
  o.nx = 3;
  o.ny = 12;
  o.poisson_ratio = 0.0;
  o.tip0 = "[0.5, 0.0, 0.0]";
  o.tip1 = "[0.5, 0.0, -0.4]";
  auto context = LoadBicubic(o, "bicubic_hoop_stress");
  auto shell = Shell(*context);
  ASSERT_NE(shell, nullptr);
  const size_t n = shell->get_elastic_count();
  const std::vector<double> zero(n, 0.0);
  std::vector<double> f(n, 0.0);
  const double pressure = 0.01;
  shell->AddPressureForces(pressure, zero.data(), f.data());
  const std::vector<double> x = Static(*shell, f);
  const double hoop = pressure * radius / o.thickness;
  /* the middle of the length, a sixth to five sixths of the way round */
  for(unsigned int j = 2; j < 10; j++) {
    const unsigned int k = 1u * 12u + j;
    const double xi[2] = {0.5, 0.5}, zeta[2] = {0.5, 0.5};
    const int side[2] = {1, -1};
    double stress[12];
    shell->LayeredFaceStresses(k, 2, xi, zeta, side, x.data(), stress);
    /* the circumference's direction, from the surface at rest */
    ksl_vec3_t a, b, normal;
    shell->ShellPoint(k, 0.5, 0.49, zero.data(), &a, &normal);
    shell->ShellPoint(k, 0.5, 0.51, zero.data(), &b, &normal);
    ksl_axpy_vv(-1.0, &a, &b);
    ksl_vec3_scale(&b, 1.0 / ksl_vec3_l2norm(&b));
    const double expected[6] = {b.x * b.x, b.y * b.y, b.z * b.z,
                                b.x * b.y, b.y * b.z, b.z * b.x};
    for(int c = 0; c < 6; c++) {
      /* the mean of the faces: without the bending */
      EXPECT_NEAR(0.5 * (stress[c] + stress[6 + c]), hoop * expected[c],
                  0.03 * hoop)
        << j << " " << c;
    }
  }
}

/* the assumed membrane strains relax the membrane locking of the coarse
ring (full integration closes it by 0.70 of the thin ring's on eight
elements, the MITC16 tying by 0.83) and the closing converges to the thin
ring's */
TEST(AncfBicubicShell, PinchedRingConverges) {
  double previous = 0.0;
  for(int ny : {8, 16, 32}) {
    unsigned int count = 0;
    const double closing = PinchedRing("bicubic", ny, &count);
    std::printf("pinched ring, closing over the thin ring's: %d elements "
                "(%u coordinates) %.4f\n",
                ny, count, closing);
    EXPECT_GT(closing, previous) << ny;
    EXPECT_LT(closing, 1.0) << ny;
    previous = closing;
    if(ny == 8) {
      EXPECT_GT(closing, 0.8);
    } else if(ny == 16) {
      EXPECT_NEAR(closing, 1.0, 0.05);
    } else {
      EXPECT_NEAR(closing, 1.0, 0.005);
    }
  }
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

TEST(AncfBicubicShell, NodeKinematicsMatchDifferences) {
  for(int shape = 0; shape < 2; shape++) {
    BicubicOptions o;
    o.clamped_root = shape != 0;
    o.tip1 = "[1.02, 0.47, 0.03]";
    if(shape == 1) {
      o.surface = R"({"cylinder": 0.5})";
      o.b = 1.2;
      o.tip1 = "[1.0, 0.466, -0.19]";
      o.layers = kTwoLayers;
    }
    auto context = LoadBicubic(o, "bicubic_node");
    auto shell = Shell(*context);
    ASSERT_NE(shell, nullptr);
    ASSERT_EQ(shell->get_node_count(), 2u);
    for(unsigned int k = 0; k < 2; k++) {
      ExpectNodeKinematics(*shell, k, Deformation(*shell, 0.02),
                           Deformation(*shell, 0.8, 1.0),
                           "shape " + std::to_string(shape) + " frame " +
                             std::to_string(k));
    }
  }
}

/* deformed and moving on its hinge with a body hanging from it, the plate
gives the same state derivatives in RNCA, ABA and DCA */
TEST(AncfBicubicShell, SolversAgree) {
  BicubicOptions o;
  o.joint = "revolute";
  o.hanging = true;
  o.gravity = 9.81;
  o.layers = kTwoLayers;
  std::vector<std::vector<double>> derivatives;
  for(const std::string solver : {"rnca", "aba", "dca"}) {
    o.solver = solver;
    auto context = LoadBicubic(o, "bicubic_solvers_" + solver);
    shift::core::body::Ancf* shell = Shell(*context);
    ASSERT_NE(shell, nullptr);
    context->get_active_integrators()[0]->Initialize();
    auto s = (*context)["model_parameters"]["solvers"][0]
               .get_data<shift::core::solver::Base>();
    s->Initialize();
    std::vector<double> y(context->get_state_count() +
                            context->get_auxiliary_state_count(),
                          0.0);
    const unsigned int n = shell->get_elastic_count();
    const std::vector<double> eta = Deformation(*shell, 1e-3);
    const std::vector<double> eta_dot = Deformation(*shell, 0.05, 0.8);
    const int q = shell->get_elastic_q_index();
    const int dq = int(context->get_q_count()) + shell->get_elastic_dq_index();
    for(unsigned int m = 0; m < n; m++) {
      y[size_t(q) + m] = eta[m];
      y[size_t(dq) + m] = eta_dot[m];
    }
    y[context->get_q_count()] = 0.7;
    std::vector<double> dy(y.size(), 0.0);
    ASSERT_FALSE(s->Solve(0.0, y, dy)) << solver;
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

TEST(AncfBicubicShell, RefusesWhatItCannotModel) {
  {
    BicubicOptions o;
    o.interpolation = "quadratic";
    EXPECT_THROW(LoadBicubic(o, "bicubic_unknown"), shift::core::Exception);
  }
  {
    BicubicOptions o;
    o.element = "shell";
    o.poisson_ratio = 0.3;
    EXPECT_THROW(LoadBicubic(o, "bicubic_thin"), shift::core::Exception);
  }
}
