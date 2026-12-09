/* The ANCF tire: a layered shell (body::Ancf) on a revolved surface, in
bands of their own layers, both beads held on the rim (clamped_edge x),
inflated and in contact with the ground node by node (tire_type ancf). The
surface's nodes lie on the profile revolved, at equal arc lengths, with
the normal out of the tire; each band has its layers' mass; the pressure's
generalized forces are the gradient of p times the volume functional; a
node's force is the virtual work of its point; pressed onto the ground at
rest, the tire is pushed up through the nodes under it, and RNCA, ABA and
DCA give the same state derivatives; the bicubic carcass lies on the
torus, nearer it than the facets, and its contact sampled inside the
elements agrees across the solvers; and the HMMWV example, bilinear (5400
coordinates) and bicubic (6930), falls freely, inflated, above the
ground. */

#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "test/separable_sums.h"

#include "shift/config.h"
#include "shift/core/body/ancf.h"
#include "shift/core/context.h"
#include "shift/core/exception.h"
#include "shift/core/force_module/tire/base.h"
#include "shift/core/integrator/alpha.h"
#include "shift/core/integrator/base.h"
#include "shift/core/joint/base.h"
#include "shift/core/solver/articulated_body.h"
#include "shift/core/solver/base.h"
#include "shift/core/solver/rnca.h"
#include "shift/core/sparse_symmetric.h"
#include "shift/core/tangents.h"

/* the test tire: a half circle of radius a on a rim of radius r, revolved */
struct TireOptions {
  std::string solver = "aba";
  double rim_radius = 0.25, a = 0.1;
  int around = 16;
  /* bands from one bead: elements, and their layers' density and modulus */
  std::vector<int> bands = {1, 2, 2, 1};
  std::vector<double> density = {1500.0, 1100.0, 1100.0, 1500.0};
  std::vector<double> thickness = {0.006, 0.004, 0.004, 0.006};
  double modulus = 2.0e7;
  double pressure = 1.0e5;
  double height = 0.0; /*!< of the wheel centre above the ground (-z) */
  double gravity = 0.0;
  double spin = 0.0;
  std::string regions; /*!< overrides the bands */
  std::string interpolation = "bilinear";
  int samples = 1; /*!< the contact's samples */
  double friction = 0.8;
  double damping_ratio = 0.0; /*!< the carcass's */
  std::string integrator = "ode113";
  double time_span = 0.001;
  double tolerance = 1e-10; /*!< the integrator's absolute error */
};

static std::string TireModel(const TireOptions& o) {
  std::stringstream ss;
  ss << std::setprecision(17) << std::showpoint;
  ss << R"({"model_parameters": {"version": "0.2",
  "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
            "time": "seconds"},
  "gravity": [0.0, 0.0, )"
     << o.gravity << R"(], "solvers": [{"type": ")" << o.solver << R"("}],
  "integrators": [{"type": ")"
     << o.integrator << R"(", "time_span": )" << o.time_span
     << R"(, "time_step": )" << o.time_span
     << R"(, "relative_error": 1e-8, "absolute_error": )" << o.tolerance
     << R"(}]},
 "frames": [{"name": "start", "T": [0.0, 0.0, )"
     << -o.height << R"(]}],
 "assemblies": [{"name": "a",
  "bodies": [
   {"name": "carrier", "geometry": [], "center_of_mass": [0.0, 0.0, 0.0],
    "inertia": {"mass": 40.0, "Ixx": 1.0, "Iyy": 1.0, "Izz": 1.0,
                "Ixy": 0.0, "Iyz": 0.0, "Izx": 0.0}},
   {"name": "rim", "geometry": [], "center_of_mass": [0.0, 0.0, 0.0],
    "inertia": {"mass": 8.0, "Ixx": 0.2, "Iyy": 0.3, "Izz": 0.2,
                "Ixy": 0.0, "Iyz": 0.0, "Izx": 0.0}},
   {"name": "carcass", "type": "ancf", "element": "layered_shell",
    "geometry": [], "damping_ratio": )"
     << o.damping_ratio << R"(, "interpolation": ")"
     << o.interpolation << R"(", "element_counts": [)";
  int total = 0;
  for(int b : o.bands) {
    total += b;
  }
  ss << total << ", " << o.around << R"(],
    "surface": {"revolved": {"rim_radius": )"
     << o.rim_radius << R"(, "profile": [)";
  const int points = 13;
  for(int k = 0; k < points; k++) {
    const double theta = -0.5 * M_PI + M_PI * k / (points - 1);
    ss << (k ? ", " : "") << "[" << o.a * std::cos(theta) << ", "
       << o.a * std::sin(theta) << "]";
  }
  ss << R"(]}}, "clamped_edge": "x", "regions": )";
  if(!o.regions.empty()) {
    ss << o.regions;
  } else {
    ss << "[";
    for(size_t b = 0; b < o.bands.size(); b++) {
      /* a cord-like layer inside, a softer one outside */
      const double e = o.modulus;
      ss << (b ? ", " : "") << R"({"elements": )" << o.bands[b]
         << R"(, "layers": [{"thickness": )" << 0.25 * o.thickness[b]
         << R"(, "density": )" << o.density[b] << R"(, "youngs_moduli": [)"
         << 4.0 * e << ", " << e << ", " << e
         << R"(], "poisson_ratios": [0.3, 0.3, 0.3], "shear_moduli": [)"
         << 0.4 * e << ", " << 0.4 * e << ", " << 0.4 * e
         << R"(]}, {"thickness": )" << 0.75 * o.thickness[b]
         << R"(, "density": )" << o.density[b] << R"(, "youngs_moduli": [)"
         << e << ", " << e << ", " << e
         << R"(], "poisson_ratios": [0.3, 0.3, 0.3], "shear_moduli": [)"
         << 0.38 * e << ", " << 0.38 * e << ", " << 0.38 * e << "]}]}";
    }
    ss << "]";
  }
  ss << R"(}],
  "joints": [
   {"name": "drop", "type": "prismatic", "axis": [0, 0, 1],
    "parent": [["fixed"], "start"], "child": [["carrier"], "origin"]},
   {"name": "axle", "type": "revolute", "axis": [0, 1, 0],
    "initial_velocity": )"
     << o.spin << R"(,
    "parent": [["carrier"], "origin"], "child": [["rim"], "origin"]},
   {"name": "bead", "type": "rigid",
    "parent": [["rim"], "origin"], "child": [["carcass"], "origin"]}],
  "force_modules": [
   {"type": "tire", "name": "tire", "tire_type": "ancf", "wheel_body": "rim",
    "ancf": {"tire_body": "carcass", "pressure": )"
     << o.pressure << R"(,
             "contact": {"stiffness": 2.0e5, "damping": 20.0,
                         "friction": )"
     << o.friction << R"(, "slip_speed": 0.05,
                         "samples": )"
     << o.samples << R"(}}}]}]}
)";
  return ss.str();
}

static std::unique_ptr<shift::core::Context>
LoadTire(const TireOptions& o, const std::string& name) {
  const std::string path = testing::TempDir() + "/" + name + ".json";
  {
    std::ofstream file(path);
    file << TireModel(o);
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

static shift::core::body::Ancf* Carcass(shift::core::Context& context) {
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

TEST(AncfTire, RevolvedSurfaceOnTheProfile) {
  TireOptions o;
  auto context = LoadTire(o, "tire_surface");
  shift::core::body::Ancf* shell = Carcass(*context);
  ASSERT_NE(shell, nullptr);
  const unsigned int nx = shell->get_shell_count_x();
  const unsigned int ny = shell->get_shell_count_y();
  ASSERT_EQ(nx, 6u);
  ASSERT_EQ(ny, 16u);
  EXPECT_TRUE(shell->is_shell_closed());
  /* both beads held: the nodes between them have six coordinates each */
  EXPECT_EQ(shell->get_elastic_count(), 6u * (nx - 1) * ny);
  const std::vector<double> zero(shell->get_elastic_count(), 0.0);
  for(unsigned int i = 0; i <= nx; i++) {
    for(unsigned int j = 0; j < ny; j++) {
      ksl_vec3_t v[4];
      shell->ShellNodeState(shell->ShellNode(i, j), zero.data(), v);
      /* on the circle of the profile, at equal angles along it: the arc
      lengths of a circle */
      const double rho = std::hypot(v[0].x, v[0].z);
      const double r = rho - o.rim_radius, y = v[0].y;
      EXPECT_NEAR(std::hypot(r, y), o.a, 1e-4 * o.a) << i << " " << j;
      const double theta = std::atan2(y, r);
      EXPECT_NEAR(theta, -0.5 * M_PI + M_PI * i / nx, 2e-3) << i;
      /* the unit normal out of the tire */
      const ksl_vec3_t out = {{std::cos(theta) * v[0].x / rho,
                               std::sin(theta),
                               std::cos(theta) * v[0].z / rho}};
      EXPECT_NEAR(ksl_vec3_l2norm(&v[1]), 1.0, 1e-12);
      /* to the spline's tangent; at the beads, the natural spline's end
      (no curvature) turns it by about 4 degrees */
      EXPECT_GT(ksl_dot_vv(&v[1], &out), i == 0 || i == nx ? 0.99 : 0.9995)
        << i << " " << j;
      /* equal steps around the axis */
      const double phi = std::atan2(-v[0].x, v[0].z);
      EXPECT_NEAR(std::remainder(phi - 2.0 * M_PI * j / ny, 2.0 * M_PI), 0.0,
                  1e-9)
        << j;
    }
  }
}

TEST(AncfTire, EachBandHasItsLayersMass) {
  TireOptions o;
  o.around = 48;
  o.bands = {4, 8, 4};
  o.density = {3000.0, 1000.0, 2000.0};
  o.thickness = {0.006, 0.003, 0.004};
  auto context = LoadTire(o, "tire_mass");
  shift::core::body::Ancf* shell = Carcass(*context);
  ASSERT_NE(shell, nullptr);
  /* Pappus: the band from theta_0 to theta_1 has the area 2 pi a (R
  (theta_1 - theta_0) + a (sin theta_1 - sin theta_0)) */
  double expected = 0.0;
  double theta = -0.5 * M_PI;
  for(size_t b = 0; b < o.bands.size(); b++) {
    const double next = theta + M_PI * o.bands[b] / 16.0;
    const double area =
      2.0 * M_PI * o.a *
      (o.rim_radius * (next - theta) + o.a * (std::sin(next) - std::sin(theta)));
    expected += o.density[b] * o.thickness[b] * area;
    theta = next;
  }
  /* the facets of 16 x 48 elements have 0.23 % less area than the surface,
  and the bilinear r_z between unit normals at the corners is shorter by up
  to cos(pi / 32) cos(pi / 48) inside an element, which thins it (about
  0.7 % on average); the element's stiffness is of the same shape */
  EXPECT_NEAR(shell->get_inertia_wrt_reference().m, 0.991 * expected,
              2e-3 * expected);
  for(unsigned int k = 0; k < 16u * 48u; k++) {
    const unsigned int band = k / 48u < 4u ? 0u : k / 48u < 12u ? 1u : 2u;
    EXPECT_DOUBLE_EQ(shell->ShellThickness(k), o.thickness[band]);
  }
  /* the outer face at a node between bands is the thicker band's */
  EXPECT_DOUBLE_EQ(shell->LayeredNodeHalfThickness(shell->ShellNode(4, 0)),
                   0.003);
  EXPECT_DOUBLE_EQ(shell->LayeredNodeHalfThickness(shell->ShellNode(8, 3)),
                   0.0015);
}

TEST(AncfTire, PressureIsTheVolumeGradient) {
  TireOptions o;
  auto context = LoadTire(o, "tire_pressure");
  shift::core::body::Ancf* shell = Carcass(*context);
  ASSERT_NE(shell, nullptr);
  const unsigned int n = shell->get_elastic_count();
  std::vector<double> eta = Deformation(*shell, 5e-3);
  std::vector<double> force(n, 0.0);
  const double p = 2.0e5;
  shell->AddPressureForces(p, eta.data(), force.data());
  const double h = 1e-6;
  double largest = 0.0;
  for(unsigned int j = 0; j < n; j++) {
    const double e = eta[j];
    eta[j] = e + h;
    const double plus = shell->PressureVolume(eta.data());
    eta[j] = e - h;
    const double minus = shell->PressureVolume(eta.data());
    eta[j] = e;
    const double gradient = p * (plus - minus) / (2.0 * h);
    largest = std::fmax(largest, std::fabs(gradient));
    EXPECT_NEAR(force[j], gradient, 1e-6 * std::fabs(p) * o.a * o.a) << j;
  }
  EXPECT_GT(largest, 1e2);
}

TEST(AncfTire, PressureVolumeIsTheAirsVolume) {
  /* the tire and the rim's cylinder between the beads close the air: its
  volume is the functional plus (1/3) of r . n over the cylinder, whose
  normal out of the air points to the axis, -(4/3) pi R^2 a; for the half
  torus, pi a^2 / 2 times 2 pi (R + 4 a / 3 pi), to the facets of 16 x 64
  elements */
  TireOptions o;
  o.around = 64;
  o.bands = {2, 6, 6, 2};
  auto context = LoadTire(o, "tire_volume");
  shift::core::body::Ancf* shell = Carcass(*context);
  ASSERT_NE(shell, nullptr);
  const std::vector<double> zero(shell->get_elastic_count(), 0.0);
  const double rim = 4.0 / 3.0 * M_PI * o.rim_radius * o.rim_radius * o.a;
  const double torus = 0.5 * M_PI * o.a * o.a * 2.0 * M_PI *
                       (o.rim_radius + 4.0 * o.a / (3.0 * M_PI));
  EXPECT_NEAR(shell->PressureVolume(zero.data()) - rim, torus, 1.5e-2 * torus);
}

TEST(AncfTire, NodeForceIsTheVirtualWorkOfItsPoint) {
  TireOptions o;
  auto context = LoadTire(o, "tire_node");
  shift::core::body::Ancf* shell = Carcass(*context);
  ASSERT_NE(shell, nullptr);
  const unsigned int n = shell->get_elastic_count();
  const std::vector<double> eta = Deformation(*shell, 4e-3);
  const std::vector<double> eta_dot = Deformation(*shell, 0.3, 1.1);
  const unsigned int i = shell->ShellNode(3, 5);
  const double z = shell->LayeredNodeHalfThickness(i);
  const ksl_vec3_t f = {{12.0, -3.0, 40.0}};
  std::vector<double> q(n, 0.0);
  shell->AddLayeredNodeForce(i, z, f, q.data());
  ksl_vec3_t p, p_dot;
  shell->LayeredNodePoint(i, z, eta.data(), eta_dot.data(), &p, &p_dot);
  /* the point is linear in eta: its rate is its change along eta_dot, and
  the force's power f . p_dot is q . eta_dot */
  std::vector<double> moved = eta;
  for(unsigned int j = 0; j < n; j++) {
    moved[j] += 1e-3 * eta_dot[j];
  }
  ksl_vec3_t p_moved;
  shell->LayeredNodePoint(i, z, moved.data(), nullptr, &p_moved, nullptr);
  double power = 0.0;
  for(unsigned int j = 0; j < n; j++) {
    power += q[j] * eta_dot[j];
  }
  for(int c = 0; c < 3; c++) {
    EXPECT_NEAR((p_moved.at[c] - p.at[c]) / 1e-3, p_dot.at[c], 1e-12);
  }
  EXPECT_NEAR(power, ksl_dot_vv(&f, &p_dot), 1e-12);
  EXPECT_GT(std::fabs(power), 1e-3);
  /* the outer point at rest is half the thickness out along the normal */
  const std::vector<double> zero(n, 0.0);
  ksl_vec3_t v[4], outer;
  shell->ShellNodeState(i, zero.data(), v);
  shell->LayeredNodePoint(i, z, zero.data(), nullptr, &outer, nullptr);
  ksl_vec3_t offset;
  ksl_subtract_vv(&outer, &v[0], &offset);
  EXPECT_NEAR(ksl_vec3_l2norm(&offset), z, 1e-15);
}

/* the tire pressed 6 mm into the ground, spinning, at rest otherwise */
static std::vector<double> PressedDerivatives(const std::string& solver,
                                              int* nodes, ksl_vec3_t* force,
                                              TireOptions o = TireOptions()) {
  o.solver = solver;
  o.gravity = 9.81;
  o.spin = 3.0;
  /* the crown's outer face at R + a + t/2 */
  o.height = o.rim_radius + o.a + 0.5 * o.thickness[1] - 0.006;
  auto context = LoadTire(o, "tire_pressed_" + solver);
  shift::core::body::Ancf* shell = Carcass(*context);
  EXPECT_NE(shell, nullptr);
  context->get_active_integrators()[0]->Initialize();
  auto s = (*context)["model_parameters"]["solvers"][0]
             .get_data<shift::core::solver::Base>();
  s->Initialize();
  std::vector<double> y(context->get_state_count() +
                          context->get_auxiliary_state_count(),
                        0.0);
  const unsigned int n = shell->get_elastic_count();
  const std::vector<double> eta = Deformation(*shell, 1e-4);
  const std::vector<double> eta_dot = Deformation(*shell, 0.01, 0.8);
  const int q = shell->get_elastic_q_index();
  const int dq = int(context->get_q_count()) + shell->get_elastic_dq_index();
  for(unsigned int m = 0; m < n; m++) {
    y[size_t(q) + m] = eta[m];
    y[size_t(dq) + m] = eta_dot[m];
  }
  /* the axle's rate */
  y[context->get_q_count() + 1] = o.spin;
  std::vector<double> dy(y.size(), 0.0);
  EXPECT_FALSE(s->Solve(0.0, y, dy)) << solver;
  auto tire = dynamic_cast<shift::core::force_module::tire::Base*>(
    (*context)["assemblies"]["a"]["force_modules"]["tire"]
      .get_data<shift::core::force_module::Base>());
  EXPECT_NE(tire, nullptr);
  *nodes = tire->get_ancf().get_contact_nodes();
  *force = tire->get_ancf().get_contact_force();
  return dy;
}

TEST(AncfTire, PressedOntoTheGroundSolversAgree) {
  std::vector<std::vector<double>> derivatives;
  for(const std::string solver : {"aba", "dca", "rnca"}) {
    int nodes = 0;
    ksl_vec3_t force;
    derivatives.push_back(PressedDerivatives(solver, &nodes, &force));
    /* the nodes of the crown under the axle, pushed up (-z), and dragged
    against the spin: for a spin about +y, z down, the bottom moves along
    +x */
    EXPECT_GE(nodes, 1) << solver;
    EXPECT_LT(force.z, -100.0) << solver;
    EXPECT_LT(force.x, 0.0) << solver;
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

TEST(AncfTire, RefusesWhatItCannotModel) {
  TireOptions o;
  o.regions = R"([{"elements": 2, "layers": [{"thickness": 0.004,
    "density": 1000.0, "youngs_moduli": [1e7, 1e7, 1e7],
    "poisson_ratios": [0.3, 0.3, 0.3], "shear_moduli": [4e6, 4e6, 4e6]}]}])";
  EXPECT_THROW(LoadTire(o, "tire_regions"), shift::core::Exception);
}

/* the bicubic carcass (interpolation bicubic): its nodes on the profile
revolved, r_x the profile's unit tangent and r_y along the circle around
the axis, the director the unit normal out of the tire; both beads held but
for their slope across the bead, the 15 coordinates of the others */
TEST(AncfTire, BicubicRevolvedSurfaceOnTheProfile) {
  TireOptions o;
  o.interpolation = "bicubic";
  auto context = LoadTire(o, "tire_bicubic_surface");
  shift::core::body::Ancf* shell = Carcass(*context);
  ASSERT_NE(shell, nullptr);
  ASSERT_TRUE(shell->is_bicubic_shell());
  const unsigned int nx = shell->get_shell_count_x();
  const unsigned int ny = shell->get_shell_count_y();
  EXPECT_EQ(shell->get_elastic_count(), 15u * (nx - 1) * ny + 3u * 2u * ny);
  const std::vector<double> zero(shell->get_elastic_count(), 0.0);
  for(unsigned int i = 0; i <= nx; i++) {
    for(unsigned int j = 0; j < ny; j++) {
      const unsigned int node = shell->ShellNode(i, j);
      ksl_vec3_t v[4];
      shell->ShellNodeState(node, zero.data(), v);
      const ksl_vec3_t d = shell->ShellNodeDirector(node, zero.data());
      const double rho = std::hypot(v[0].x, v[0].z);
      const double r = rho - o.rim_radius, y = v[0].y;
      EXPECT_NEAR(std::hypot(r, y), o.a, 1e-4 * o.a) << i << " " << j;
      const double theta = std::atan2(y, r);
      const ksl_vec3_t out = {{std::cos(theta) * v[0].x / rho,
                               std::sin(theta),
                               std::cos(theta) * v[0].z / rho}};
      const ksl_vec3_t around = {{v[0].z / rho, 0.0, -v[0].x / rho}};
      EXPECT_NEAR(ksl_vec3_l2norm(&v[1]), 1.0, 1e-12) << i << " " << j;
      EXPECT_NEAR(ksl_dot_vv(&v[1], &out), 0.0,
                  i == 0 || i == nx ? 0.08 : 0.03)
        << i << " " << j;
      EXPECT_NEAR(ksl_dot_vv(&v[1], &around), 0.0, 1e-12) << i << " " << j;
      ksl_vec3_t along;
      ksl_cross_vv(&around, &v[2], &along);
      EXPECT_LT(ksl_vec3_l2norm(&along), 1e-12 * ksl_vec3_l2norm(&v[2]))
        << i << " " << j;
      EXPECT_NEAR(ksl_vec3_l2norm(&d), 1.0, 1e-12) << i << " " << j;
      ksl_vec3_t across;
      ksl_cross_vv(&v[1], &v[2], &across);
      EXPECT_NEAR(std::fabs(ksl_dot_vv(&d, &across)) /
                    ksl_vec3_l2norm(&across),
                  1.0, 1e-12)
        << i << " " << j;
      EXPECT_GT(ksl_dot_vv(&d, &out), i == 0 || i == nx ? 0.99 : 0.9995)
        << i << " " << j;
    }
  }
}

/* the bicubic carcass follows the torus: its air volume much nearer the
exact one than the bilinear facets of as many elements; its mass too,
short only by the bilinear director, whose length between the unit normals
at the corners thins the shell inside an element (the bilinear element's
thins it as much, and its facets have less area) */
TEST(AncfTire, BicubicMassAndVolumeFollowTheTorus) {
  double error[2][2];
  for(int bicubic = 0; bicubic < 2; bicubic++) {
    TireOptions o;
    o.interpolation = bicubic ? "bicubic" : "bilinear";
    o.around = 24;
    o.bands = {2, 4, 2};
    o.density = {3000.0, 1000.0, 2000.0};
    o.thickness = {0.006, 0.003, 0.004};
    auto context = LoadTire(o, "tire_bicubic_mass");
    shift::core::body::Ancf* shell = Carcass(*context);
    ASSERT_NE(shell, nullptr);
    double expected = 0.0, theta = -0.5 * M_PI;
    for(size_t b = 0; b < o.bands.size(); b++) {
      const double next = theta + M_PI * o.bands[b] / 8.0;
      expected += o.density[b] * o.thickness[b] * 2.0 * M_PI * o.a *
                  (o.rim_radius * (next - theta) +
                   o.a * (std::sin(next) - std::sin(theta)));
      theta = next;
    }
    error[bicubic][0] =
      shell->get_inertia_wrt_reference().m / expected - 1.0;
    const std::vector<double> zero(shell->get_elastic_count(), 0.0);
    const double rim = 4.0 / 3.0 * M_PI * o.rim_radius * o.rim_radius * o.a;
    const double torus = 0.5 * M_PI * o.a * o.a * 2.0 * M_PI *
                         (o.rim_radius + 4.0 * o.a / (3.0 * M_PI));
    error[bicubic][1] = (shell->PressureVolume(zero.data()) - rim) / torus - 1.0;
  }
  std::printf("mass, volume over the torus's, less 1: bilinear %.2e %.2e, "
              "bicubic %.2e %.2e\n",
              error[0][0], error[0][1], error[1][0], error[1][1]);
  EXPECT_LT(std::fabs(error[1][0]), 0.6 * std::fabs(error[0][0]));
  EXPECT_LT(std::fabs(error[1][1]), 0.1 * std::fabs(error[0][1]));
}

TEST(AncfTire, BicubicPressureIsTheVolumeGradient) {
  TireOptions o;
  o.interpolation = "bicubic";
  auto context = LoadTire(o, "tire_bicubic_pressure");
  shift::core::body::Ancf* shell = Carcass(*context);
  ASSERT_NE(shell, nullptr);
  const unsigned int n = shell->get_elastic_count();
  std::vector<double> eta = Deformation(*shell, 5e-3);
  std::vector<double> force(n, 0.0);
  const double p = 2.0e5;
  shell->AddPressureForces(p, eta.data(), force.data());
  const double h = 1e-6;
  double largest = 0.0;
  for(unsigned int j = 0; j < n; j++) {
    const double e = eta[j];
    eta[j] = e + h;
    const double plus = shell->PressureVolume(eta.data());
    eta[j] = e - h;
    const double minus = shell->PressureVolume(eta.data());
    eta[j] = e;
    const double gradient = p * (plus - minus) / (2.0 * h);
    largest = std::fmax(largest, std::fabs(gradient));
    EXPECT_NEAR(force[j], gradient, 1e-6 * std::fabs(p) * o.a * o.a) << j;
  }
  EXPECT_GT(largest, 1e2);
}

/* a point of the outer face inside an element (the contact's samples): its
force is the virtual work of the point, linear in the coordinates, on both
interpolations; at an element's corner it is the node's outer point */
TEST(AncfTire, SurfaceForceIsTheVirtualWorkOfItsPoint) {
  for(const std::string interpolation : {"bilinear", "bicubic"}) {
    TireOptions o;
    o.interpolation = interpolation;
    auto context = LoadTire(o, "tire_surface_force");
    shift::core::body::Ancf* shell = Carcass(*context);
    ASSERT_NE(shell, nullptr);
    const unsigned int n = shell->get_elastic_count();
    const std::vector<double> eta = Deformation(*shell, 4e-3);
    const std::vector<double> eta_dot = Deformation(*shell, 0.3, 1.1);
    const unsigned int k = 2u * 16u + 5u;
    const double z = 0.5 * shell->ShellThickness(k);
    const ksl_vec3_t f = {{12.0, -3.0, 40.0}};
    std::vector<double> q(n, 0.0);
    shell->AddLayeredSurfaceForce(k, 0.3, 0.7, z, f, q.data());
    ksl_vec3_t p, p_dot;
    shell->LayeredSurfacePoint(k, 0.3, 0.7, z, eta.data(), eta_dot.data(), &p,
                               &p_dot);
    std::vector<double> moved = eta;
    for(unsigned int j = 0; j < n; j++) {
      moved[j] += 1e-3 * eta_dot[j];
    }
    ksl_vec3_t p_moved;
    shell->LayeredSurfacePoint(k, 0.3, 0.7, z, moved.data(), nullptr,
                               &p_moved, nullptr);
    double power = 0.0;
    for(unsigned int j = 0; j < n; j++) {
      power += q[j] * eta_dot[j];
    }
    for(int c = 0; c < 3; c++) {
      EXPECT_NEAR((p_moved.at[c] - p.at[c]) / 1e-3, p_dot.at[c], 1e-12)
        << interpolation;
    }
    EXPECT_NEAR(power, ksl_dot_vv(&f, &p_dot), 1e-12) << interpolation;
    EXPECT_GT(std::fabs(power), 1e-3) << interpolation;
    /* the corner (2, 5) of element k */
    const unsigned int node = shell->ShellNode(2, 5);
    const double half = shell->LayeredNodeHalfThickness(node);
    ksl_vec3_t corner, at_node, corner_dot, at_node_dot;
    shell->LayeredSurfacePoint(k, 0.0, 0.0, half, eta.data(), eta_dot.data(),
                               &corner, &corner_dot);
    shell->LayeredNodePoint(node, half, eta.data(), eta_dot.data(), &at_node,
                            &at_node_dot);
    for(int c = 0; c < 3; c++) {
      EXPECT_NEAR(corner.at[c], at_node.at[c], 1e-14) << interpolation;
      EXPECT_NEAR(corner_dot.at[c], at_node_dot.at[c], 1e-12)
        << interpolation;
    }
  }
}

/* the bicubic tire pressed onto the ground, its contact sampled three times
as finely as the nodes: more points touch, and RNCA, ABA and DCA agree */
TEST(AncfTire, BicubicSampledContactSolversAgree) {
  TireOptions o;
  o.interpolation = "bicubic";
  int node_contacts = 0;
  {
    ksl_vec3_t force;
    PressedDerivatives("aba", &node_contacts, &force, o);
    EXPECT_LT(force.z, -100.0);
  }
  o.samples = 3;
  std::vector<std::vector<double>> derivatives;
  for(const std::string solver : {"aba", "dca", "rnca"}) {
    int points = 0;
    ksl_vec3_t force;
    derivatives.push_back(PressedDerivatives(solver, &points, &force, o));
    EXPECT_GT(points, node_contacts) << solver;
    EXPECT_LT(force.z, -100.0) << solver;
    EXPECT_LT(force.x, 0.0) << solver;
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

TEST(AncfTire, RefusesTooFewSamples) {
  TireOptions o;
  o.samples = 0;
  EXPECT_THROW(LoadTire(o, "tire_samples"), shift::core::Exception);
}

/* at rest above the ground the pressure's forces are the air's, inside the
tire and the rim, so the wheel falls at g */
static void ExpectHmmwvFalls(shift::core::Context& context,
                             shift::core::body::Ancf* shell) {
  context.get_active_integrators()[0]->Initialize();
  auto s = context["model_parameters"]["solvers"][0]
             .get_data<shift::core::solver::Base>();
  s->Initialize();
  std::vector<double> y(context.get_state_count() +
                          context.get_auxiliary_state_count(),
                        0.0);
  std::vector<double> dy(y.size(), 0.0);
  ASSERT_FALSE(s->Solve(0.0, y, dy));
  auto joint = [&](const char* name) {
    return context["assemblies"]["ancf_tire"]["joints"][name]
      .get_data<shift::core::joint::Base>();
  };
  const size_t q_count = context.get_q_count();
  EXPECT_NEAR(dy[q_count + size_t(joint("drop")->get_dq_index())], 9.81,
              1e-6);
  EXPECT_NEAR(dy[q_count + size_t(joint("axle")->get_dq_index())], 0.0, 1e-6);
  /* the pressure inflates the carcass */
  double largest = 0.0;
  const int dq = int(q_count) + shell->get_elastic_dq_index();
  for(unsigned int m = 0; m < shell->get_elastic_count(); m++) {
    largest = std::fmax(largest, std::fabs(dy[size_t(dq) + m]));
  }
  EXPECT_GT(largest, 1.0);
}

/* examples/ancf_tire: the HMMWV's carcass on 16 x 60 elements, both beads
held */
TEST(AncfTire, HmmwvExample) {
  shift::core::Context context;
  context.LoadJSON(std::string(SHIFT_EXAMPLES_DIR) +
                   "/ancf_tire/ancf_tire.json");
  shift::core::body::Ancf* shell = Carcass(context);
  ASSERT_NE(shell, nullptr);
  EXPECT_EQ(shell->get_shell_count_x(), 16u);
  EXPECT_EQ(shell->get_shell_count_y(), 60u);
  EXPECT_EQ(shell->get_elastic_count(), 6u * 15u * 60u);
  /* the tread: cord, two steel belts and 12 mm of rubber */
  EXPECT_NEAR(shell->ShellThickness(8u * 60u), 0.0131, 1e-12);
  EXPECT_NEAR(shell->ShellThickness(0u), 0.006, 1e-12);
  ExpectHmmwvFalls(context, shell);
}

/* examples/ancf_tire/ancf_tire_bicubic.json: the same carcass bicubic, on
16 x 30 elements, its contact sampled twice as finely as the nodes */
TEST(AncfTire, HmmwvBicubicExample) {
  shift::core::Context context;
  context.LoadJSON(std::string(SHIFT_EXAMPLES_DIR) +
                   "/ancf_tire/ancf_tire_bicubic.json");
  shift::core::body::Ancf* shell = Carcass(context);
  ASSERT_NE(shell, nullptr);
  EXPECT_TRUE(shell->is_bicubic_shell());
  EXPECT_EQ(shell->get_shell_count_x(), 16u);
  EXPECT_EQ(shell->get_shell_count_y(), 30u);
  EXPECT_EQ(shell->get_elastic_count(), 15u * 15u * 30u + 3u * 2u * 30u);
  EXPECT_NEAR(shell->ShellThickness(8u * 30u), 0.0131, 1e-12);
  ExpectHmmwvFalls(context, shell);
}

/* the tire of o pressed 6 mm into the ground, its solver initialized, and
a state: the carcass deformed and, if moving, the axle spinning and the
carcass's coordinates moving */
static std::unique_ptr<shift::core::Context>
LoadPressed(TireOptions o, const std::string& name, bool moving, bool condense,
            std::vector<double>* y) {
  o.gravity = 9.81;
  o.spin = moving ? 3.0 : 0.0;
  o.height = o.rim_radius + o.a + 0.5 * o.thickness[1] - 0.006;
  auto context = LoadTire(o, name);
  shift::core::body::Ancf* shell = Carcass(*context);
  EXPECT_NE(shell, nullptr);
  context->get_active_integrators()[0]->Initialize();
  auto s = (*context)["model_parameters"]["solvers"][0]
             .get_data<shift::core::solver::Base>();
  if(auto rnca = dynamic_cast<shift::core::solver::RNCA*>(s)) {
    rnca->set_condense(condense);
  }
  s->Initialize();
  y->assign(context->get_state_count() + context->get_auxiliary_state_count(),
            0.0);
  const unsigned int n = shell->get_elastic_count();
  const std::vector<double> eta = Deformation(*shell, 1e-4);
  const std::vector<double> eta_dot = Deformation(*shell, 0.01, 0.8);
  const int q = shell->get_elastic_q_index();
  const int dq = int(context->get_q_count()) + shell->get_elastic_dq_index();
  for(unsigned int m = 0; m < n; m++) {
    (*y)[size_t(q) + m] = eta[m];
    (*y)[size_t(dq) + m] = moving ? eta_dot[m] : 0.0;
  }
  /* the axle's rate */
  (*y)[context->get_q_count() + 1] = o.spin;
  return context;
}

/* the carcass's mass blocks and quadratic forces summed by classes of
coordinates are those summed over its points (body::Flex, Separable shapes),
bilinear and bicubic, deformed, moving and turning */
TEST(AncfTire, SeparableSumsAreThePointSums) {
  for(const std::string interpolation : {"bilinear", "bicubic"}) {
    SCOPED_TRACE(interpolation);
    TireOptions o;
    o.interpolation = interpolation;
    auto context = LoadTire(o, "tire_separable_" + interpolation);
    shift::core::body::Ancf* shell = Carcass(*context);
    ASSERT_NE(shell, nullptr);
    ExpectSeparableSumsArePointSums(shell, Deformation(*shell, 2e-3),
                                    Deformation(*shell, 0.3, 0.8));
  }
}

/* the carcass's elastic tangents (body::Ancf::ElasticTangents) against
central differences of its elastic forces, bilinear and bicubic, damped,
deformed by a few percent, at every seventh (bilinear, 6 coordinates a node)
or thirty-first (bicubic, 15) coordinate, which meets every kind of
coordinate */
TEST(AncfTire, CarcassTangentsAreTheDifferences) {
  for(const std::string interpolation : {"bilinear", "bicubic"}) {
    SCOPED_TRACE(interpolation);
    TireOptions o;
    o.interpolation = interpolation;
    o.damping_ratio = 0.02;
    auto context = LoadTire(o, "tire_carcass_tangents_" + interpolation);
    shift::core::body::Ancf* shell = Carcass(*context);
    ASSERT_NE(shell, nullptr);
    const unsigned int n = shell->get_elastic_count();
    const std::vector<double> eta = Deformation(*shell, 2e-3);
    const std::vector<double> rest(n, 0.0);
    const shift::core::SparseSymmetric* stiffness = nullptr;
    const shift::core::SparseSymmetric* damping = nullptr;
    ASSERT_TRUE(
      shell->ElasticTangents(eta.data(), rest.data(), &stiffness, &damping));
    const ksl_screw_t at_rest = ksl_screw(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    auto forces = [&](const std::vector<double>& q,
                      const std::vector<double>& q_dot) {
      shell->EvaluateElastic(q.data(), q_dot.data(), at_rest);
      return std::vector<double>(shell->get_bias_e(),
                                 shell->get_bias_e() + n);
    };
    double largest[2] = {0.0, 0.0}, error[2] = {0.0, 0.0};
    const unsigned int stride = interpolation == "bicubic" ? 31u : 7u;
    for(unsigned int j = 0; j < n; j += stride) {
      for(int velocity = 0; velocity < 2; velocity++) {
        std::vector<double> q_plus(eta), q_minus(eta), rate_plus(rest),
          rate_minus(rest);
        std::vector<double>& plus = velocity ? rate_plus : q_plus;
        std::vector<double>& minus = velocity ? rate_minus : q_minus;
        const double h = 1e-6;
        plus[j] += h;
        minus[j] -= h;
        const std::vector<double> f_plus = forces(q_plus, rate_plus);
        const std::vector<double> f_minus = forces(q_minus, rate_minus);
        const shift::core::SparseSymmetric& tangent =
          velocity ? *damping : *stiffness;
        for(unsigned int i = 0; i < n; i++) {
          const double difference = -(f_plus[i] - f_minus[i]) / (2.0 * h);
          largest[velocity] =
            std::fmax(largest[velocity], std::fabs(difference));
          error[velocity] = std::fmax(
            error[velocity], std::fabs(tangent.Value(i, j) - difference));
        }
      }
    }
    EXPECT_GT(largest[0], 0.0);
    EXPECT_GT(largest[1], 0.0);
    EXPECT_LE(error[0], 1e-5 * largest[0]) << "stiffness";
    EXPECT_LE(error[1], 1e-5 * largest[1]) << "damping";
  }
}

/* the tangents of the tire module (the pressure and the contact, with the
carcass's coordinates and its frame, tire::AncfTire::AddTangents) mapped to
the generalized velocities against central differences of the generalized
forces it applies, Q = f + J^T g (the elastic forces f of the carcass's
coordinates, the wrench g on its frame, J the frame's Jacobian at the state):
the stiffness at rest, the damping in motion; bilinear at the nodes, and
bicubic sampled twice as finely */
TEST(AncfTire, TangentsAreTheDifferences) {
  for(int bicubic = 0; bicubic < 2; bicubic++) {
    for(int moving = 0; moving < 2; moving++) {
      SCOPED_TRACE(bicubic ? "bicubic" : "bilinear");
      SCOPED_TRACE(moving ? "damping" : "stiffness");
      TireOptions o;
      o.solver = "rnca";
      if(bicubic) {
        o.interpolation = "bicubic";
        o.samples = 2;
      }
      std::vector<double> y;
      auto context = LoadPressed(o, "tire_tangents", moving != 0, true, &y);
      shift::core::body::Ancf* shell = Carcass(*context);
      ASSERT_NE(shell, nullptr);
      auto tire = (*context)["assemblies"]["a"]["force_modules"]["tire"]
                    .get_data<shift::core::force_module::Base>();
      const unsigned int q_count = context->get_q_count();
      const unsigned int dq_count = context->get_dq_count();
      const int load = context->GetBodyLoadIndex(shell);
      ASSERT_GT(load, -1);

      /* the frame's Jacobian at y, from its twists at unit velocities */
      std::vector<double> jacobian(6 * size_t(dq_count), 0.0);
      for(unsigned int l = 0; l < dq_count; l++) {
        std::vector<double> unit(dq_count, 0.0);
        unit[l] = 1.0;
        context->UpdateDHVA(y.data(), unit.data());
        const ksl_screw_t twist = context->GetBodyVelocity(load);
        for(int m = 0; m < 6; m++) {
          jacobian[size_t(m) * dq_count + l] = twist.at[m];
        }
      }
      auto forces = [&](const std::vector<double>& state) {
        std::vector<double> dy(state.size(), 0.0);
        context->UpdateDHVA(state.data(), state.data() + q_count);
        context->SetForces(0.0, state, dy);
        std::vector<double> q(context->get_joint_working_forces().begin(),
                              context->get_joint_working_forces().begin() +
                                dq_count);
        const ksl_coscrew_t& g = context->get_body_loads()[load];
        for(unsigned int l = 0; l < dq_count; l++) {
          for(int m = 0; m < 6; m++) {
            q[l] += jacobian[size_t(m) * dq_count + l] * g.at[m];
          }
        }
        return q;
      };

      /* the tangents at y, mapped */
      forces(y);
      shift::core::Tangents tangents;
      ASSERT_TRUE(tire->AddTangents(y.data(), tangents));
      std::vector<double> tangent(size_t(dq_count) * dq_count, 0.0);
      shift::core::solver::Base::ForEachTangentEntry(
        *context, tangents, moving ? 1.0 : 0.0, moving ? 0.0 : 1.0,
        [&](int row, int column, double value) {
          tangent[size_t(row) * dq_count + column] += value;
        });

      std::vector<double> difference(size_t(dq_count) * dq_count, 0.0);
      const double step = 1e-7;
      for(unsigned int l = 0; l < dq_count; l++) {
        std::vector<double> plus(y), minus(y);
        if(moving) {
          plus[q_count + l] += step;
          minus[q_count + l] -= step;
        } else {
          std::vector<double> delta(dq_count, 0.0);
          delta[l] = step;
          context->IncrementPositions(y.data(), delta.data(), plus.data());
          delta[l] = -step;
          context->IncrementPositions(y.data(), delta.data(), minus.data());
        }
        const std::vector<double> q_plus = forces(plus);
        const std::vector<double> q_minus = forces(minus);
        for(unsigned int i = 0; i < dq_count; i++) {
          difference[size_t(i) * dq_count + l] =
            -(q_plus[i] - q_minus[i]) / (2.0 * step);
        }
      }
      /* each row against its largest entry, above roundoff of the
      largest of all */
      double scale = 0.0;
      for(double value : difference) {
        scale = std::fmax(scale, std::fabs(value));
      }
      EXPECT_GT(scale, 1.0);
      for(unsigned int i = 0; i < dq_count; i++) {
        double largest = 0.0, error = 0.0;
        unsigned int worst = 0;
        for(unsigned int l = 0; l < dq_count; l++) {
          const size_t e = size_t(i) * dq_count + l;
          largest = std::fmax(largest, std::fabs(difference[e]));
          if(std::fabs(tangent[e] - difference[e]) > error) {
            error = std::fabs(tangent[e] - difference[e]);
            worst = l;
          }
        }
        EXPECT_LE(error, 1e-4 * std::fmax(largest, 1e-6 * scale))
          << "row " << i << ", column " << worst << ": the tangent "
          << tangent[size_t(i) * dq_count + worst] << ", the difference "
          << difference[size_t(i) * dq_count + worst];
      }
    }
  }
}

/* RNCA with the carcass condensed and without: the same residual of the
equations of motion (Residual) for a pressed, spinning tire, and the same
solution of the iteration matrix, whose tangents of the carcass (deformed
at random, partly in compression), of its pressure and of the contact's
friction are neither symmetric nor positive definite */
TEST(AncfTire, CondensedIsTheFullSystem) {
  {
    TireOptions o;
    o.solver = "rnca";
    std::vector<std::vector<double>> residuals, solutions;
    for(int condense = 1; condense >= 0; condense--) {
      std::vector<double> y;
      auto context = LoadPressed(o, "tire_condensed", true, condense != 0, &y);
      auto s = dynamic_cast<shift::core::solver::RNCA*>(
        (*context)["model_parameters"]["solvers"][0]
          .get_data<shift::core::solver::Base>());
      ASSERT_NE(s, nullptr);
      EXPECT_EQ(s->get_condensed_count(), size_t(condense));
      const unsigned int dq_count = context->get_dq_count();
      std::vector<double> dy(y.size(), 0.0);
      ASSERT_FALSE(s->Solve(0.0, y, dy));
      std::vector<double> ddq(dq_count), la, r;
      for(unsigned int l = 0; l < dq_count; l++) {
        ddq[l] = std::sin(0.7 * double(l) + 0.2);
      }
      s->Multipliers(la);
      ASSERT_FALSE(s->Residual(0.0, y, ddq, la, r, dy));
      residuals.push_back(r);
      shift::core::Tangents tangents;
      ASSERT_TRUE(context->CollectTangents(y, tangents));
      ASSERT_FALSE(s->FactorIterationMatrix(tangents, 2e-3, 1e-6, {}, {}, {}));
      std::vector<double> rhs(r.size());
      for(size_t l = 0; l < rhs.size(); l++) {
        rhs[l] = std::cos(1.1 * double(l) + 0.3);
      }
      ASSERT_FALSE(s->SolveIterationMatrix(rhs));
      solutions.push_back(rhs);
    }
    auto expect_equal = [](const std::vector<double>& a,
                           const std::vector<double>& b, double tolerance) {
      ASSERT_EQ(a.size(), b.size());
      double largest = 0.0, error = 0.0;
      for(size_t l = 0; l < a.size(); l++) {
        largest = std::fmax(largest, std::fabs(b[l]));
        error = std::fmax(error, std::fabs(a[l] - b[l]));
      }
      EXPECT_GT(largest, 0.0);
      EXPECT_LE(error, tolerance * largest);
    };
    expect_equal(residuals[0], residuals[1], 1e-10);
    expect_equal(solutions[0], solutions[1], 1e-8);
  }
}

/* HHT with RNCA, the carcass condensed, presses the inflated, spinning tire
1 mm into the ground under its weight, from its undeformed shape: in
contact, every iteration matrix from the tangents, which are complete (none
with columns by differences), and none formed again by differences to
rescue a step. Without friction: with it, a node that touches down within a
step adds mu k delta along its sliding, which Newton's method from such a
start does not follow with any matrix (ABA, which forms its iteration
matrix in another way, and differences fail at the same steps) */
TEST(AncfTire, HhtPressesTheTire) {
  TireOptions o;
  o.solver = "rnca";
  o.gravity = 9.81;
  o.spin = 3.0;
  o.integrator = "hht";
  o.time_span = 0.002;
  o.tolerance = 1e-6;
  o.friction = 0.0;
  o.height = o.rim_radius + o.a + 0.5 * o.thickness[1] - 0.001;
  auto context = LoadTire(o, "tire_hht");
  auto s = dynamic_cast<shift::core::solver::RNCA*>(
    (*context)["model_parameters"]["solvers"][0]
      .get_data<shift::core::solver::Base>());
  ASSERT_NE(s, nullptr);
  context->Simulate();
  EXPECT_EQ(s->get_condensed_count(), 1u);
  auto alpha = dynamic_cast<shift::core::integrator::Alpha*>(
    context->get_active_integrators()[0]);
  ASSERT_NE(alpha, nullptr);
  const unsigned int steps = alpha->get_accepted_steps();
  EXPECT_GT(steps, 0u);
  EXPECT_LT(steps, 60u);
  EXPECT_GT(alpha->get_tangent_matrix_count(), 0u);
  EXPECT_EQ(alpha->get_tangent_matrix_count(),
            alpha->get_iteration_matrix_count());
  EXPECT_EQ(alpha->get_mixed_matrix_count(), 0u);
  EXPECT_LT(alpha->get_newton_iterations(), 8u * steps);
  auto tire = dynamic_cast<shift::core::force_module::tire::Base*>(
    (*context)["assemblies"]["a"]["force_modules"]["tire"]
      .get_data<shift::core::force_module::Base>());
  ASSERT_NE(tire, nullptr);
  EXPECT_GE(tire->get_ancf().get_contact_nodes(), 1);
  EXPECT_LT(tire->get_ancf().get_contact_force().z, -100.0);
}


/* the same with friction, where Newton fails as nodes touch down within a
step: the matrix from the tangents is formed again at the iterate, and the
tire's 600 and more velocities are past the columns for which a matrix by
differences is tried (Alpha::kRescueColumns), so the troubled steps are
rejected and taken shorter instead, and the run goes on */
TEST(AncfTire, HhtRejectsRatherThanDifferences) {
  TireOptions o;
  o.solver = "rnca";
  o.gravity = 9.81;
  o.spin = 3.0;
  o.integrator = "hht";
  o.time_span = 0.002;
  o.tolerance = 1e-6;
  o.friction = 0.8;
  o.height = o.rim_radius + o.a + 0.5 * o.thickness[1] - 0.001;
  auto context = LoadTire(o, "tire_hht_friction");
  context->Simulate();
  auto alpha = dynamic_cast<shift::core::integrator::Alpha*>(
    context->get_active_integrators()[0]);
  ASSERT_NE(alpha, nullptr);
  EXPECT_GT(context->get_dq_count(), 200u);
  EXPECT_GT(alpha->get_accepted_steps(), 0u);
  EXPECT_GT(alpha->get_reformed_matrix_count(), 0u);
  EXPECT_EQ(alpha->get_differenced_matrix_count(), 0u);
}

/* ABA and DCA factor the iteration matrix of the pressed, spinning tire by
the carcass's sparse block (ArticulatedBody, "Implicit integration of
flexible bodies"): M x from MassProduct is undone by M^-1 (InverseMass), and
the solution of the iteration matrix is that of the dense S = I + M^-1
(c C + k K), with the tangents of friction and pressure, and that of RNCA
(with the carcass condensed) for the same equations; "auto", every tree
delegated to ABA, solves as ABA */
TEST(AncfTire, TreeSolversFactorTheCarcassBlock) {
  TireOptions o;
  std::vector<double> rnca_solution;
  std::vector<double> aba_solution;
  for(const std::string solver : {"rnca", "aba", "dca", "auto"}) {
    SCOPED_TRACE(solver);
    o.solver = solver;
    std::vector<std::vector<double>> solutions;
    for(int sparse = 1; sparse >= 0; sparse--) {
      if(solver == "rnca" && !sparse) {
        continue;
      }
      std::vector<double> y;
      auto context = LoadPressed(o, "tire_tree_blocks", true, true, &y);
      auto s = (*context)["model_parameters"]["solvers"][0]
                 .get_data<shift::core::solver::Base>();
      auto tree = dynamic_cast<shift::core::solver::ArticulatedBody*>(s);
      if(tree) {
        tree->set_sparse_iteration(sparse != 0);
      }
      const unsigned int dq_count = context->get_dq_count();
      std::vector<double> dy(y.size(), 0.0);
      ASSERT_FALSE(s->Solve(0.0, y, dy));
      std::vector<double> ddq(dq_count), la, r;
      for(unsigned int l = 0; l < dq_count; l++) {
        ddq[l] = std::sin(0.7 * double(l) + 0.2);
      }
      s->Multipliers(la);
      ASSERT_FALSE(s->Residual(0.0, y, ddq, la, r, dy));
      std::vector<double> inverse;
      if(tree && sparse) {
        /* M^-1 M x = x */
        std::vector<double> mx;
        tree->MassProduct(ddq, mx);
        ASSERT_FALSE(tree->InverseMass(inverse));
        const std::vector<int>& rows = tree->get_tree_dq();
        ASSERT_EQ(rows.size(), size_t(dq_count));
        double error = 0.0, largest = 0.0;
        for(size_t i = 0; i < rows.size(); i++) {
          double x = 0.0;
          for(size_t m = 0; m < rows.size(); m++) {
            x += inverse[i * rows.size() + m] * mx[rows[m]];
          }
          largest = std::fmax(largest, std::fabs(ddq[rows[i]]));
          error = std::fmax(error, std::fabs(x - ddq[rows[i]]));
        }
        EXPECT_LE(error, 1e-6 * largest);
      }
      shift::core::Tangents tangents;
      ASSERT_TRUE(context->CollectTangents(y, tangents));
      ASSERT_FALSE(s->FactorIterationMatrix(tangents, 2e-3, 1e-6, {}, {}, {}));
      if(tree) {
        EXPECT_EQ(tree->get_sparse_iteration_used(), sparse != 0);
      }
      /* the right-hand side of each solver's own residual: the
      accelerations' for ABA and DCA, M times them for RNCA */
      std::vector<double> rhs(r.size());
      for(size_t l = 0; l < rhs.size(); l++) {
        rhs[l] = std::cos(1.1 * double(l) + 0.3);
      }
      if(solver == "auto") {
        /* every tree delegated: ABA's matrix and residual, by the blocks */
        ASSERT_FALSE(s->SolveIterationMatrix(rhs));
        double largest = 0.0, error = 0.0;
        for(unsigned int l = 0; l < dq_count; l++) {
          largest = std::fmax(largest, std::fabs(aba_solution[l]));
          error = std::fmax(error, std::fabs(rhs[l] - aba_solution[l]));
        }
        EXPECT_GT(largest, 0.0);
        EXPECT_LE(error, 1e-12 * largest) << "against ABA";
        continue;
      }
      if(!tree) {
        rnca_solution = rhs;
        ASSERT_FALSE(s->SolveIterationMatrix(rnca_solution));
        continue;
      }
      std::vector<double> rho(rhs);
      ASSERT_FALSE(s->SolveIterationMatrix(rho));
      solutions.push_back(rho);
      if(solver == "aba" && sparse) {
        aba_solution = rho;
      }
      if(sparse) {
        /* RNCA's residual is M times that of the accelerations: for its
        right-hand side b, the tree solvers' is M^-1 b */
        std::vector<double> scaled(dq_count, 0.0);
        for(unsigned int i = 0; i < dq_count; i++) {
          for(unsigned int m = 0; m < dq_count; m++) {
            scaled[i] += inverse[size_t(i) * dq_count + m] * rhs[m];
          }
        }
        ASSERT_FALSE(s->SolveIterationMatrix(scaled));
        double largest = 0.0, error = 0.0;
        for(unsigned int l = 0; l < dq_count; l++) {
          largest = std::fmax(largest, std::fabs(rnca_solution[l]));
          error =
            std::fmax(error, std::fabs(scaled[l] - rnca_solution[l]));
        }
        EXPECT_GT(largest, 0.0);
        EXPECT_LE(error, 1e-6 * largest) << "against RNCA";
      }
    }
    if(solutions.size() < 2) {
      continue;
    }
    double largest = 0.0, error = 0.0;
    for(size_t l = 0; l < solutions[0].size(); l++) {
      largest = std::fmax(largest, std::fabs(solutions[1][l]));
      error = std::fmax(error, std::fabs(solutions[0][l] - solutions[1][l]));
    }
    EXPECT_GT(largest, 0.0);
    EXPECT_LE(error, 1e-7 * largest);
  }
}
