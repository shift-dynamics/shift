/* the tire drawn conforming to the ground (force_module::tire::Conform,
gui::TireConformVertices): the tread flattened onto the ground and never
under it, the rim still, the shape smooth around the wheel, the brush
model's shear along the patch, and only the tires with a conform deformed,
in a run and played back from its log */

#include <gtest/gtest.h>

#include <H5Cpp.h>
#include <tiffio.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

#include "ksl/vec3.h"
#include "shift/core/context.h"
#include "shift/core/force_module/tire/base.h"
#include "shift/gui/simulation.h"
#include "shift/gui/tire_conform.h"

namespace shift {
namespace test {

class TireConformTest {
public:
  /* a tire of radius 0.3 on a rim of 0.2, 0.2 wide: its profile (radius,
  y) revolved, around rings of points around the wheel */
  static constexpr double kRadius = 0.3;
  static constexpr double kRim = 0.2;
  static constexpr double kHalfWidth = 0.1;

  static std::vector<std::pair<double, double>> Profile() {
    std::vector<std::pair<double, double>> profile;
    const int side = 8, across = 12;
    for(int k = 0; k <= side; k++) {
      profile.emplace_back(kRim + (kRadius - kRim) * k / side, -kHalfWidth);
    }
    for(int k = 1; k <= across; k++) {
      profile.emplace_back(kRadius, -kHalfWidth + 2.0 * kHalfWidth * k / across);
    }
    for(int k = side - 1; k >= 0; k--) {
      profile.emplace_back(kRim + (kRadius - kRim) * k / side, kHalfWidth);
    }
    return profile;
  }

  static std::vector<ksl_vec3_t> Vertices(int around) {
    std::vector<ksl_vec3_t> vertices;
    for(int i = 0; i < around; i++) {
      const double phi = 2.0 * M_PI * i / around;
      for(const auto& [r, y] : Profile()) {
        vertices.push_back(ksl_vec3(r * std::cos(phi), y, r * std::sin(phi)));
      }
    }
    return vertices;
  }

  static void WriteObj(const std::string& path, int around) {
    std::ofstream obj(path);
    const auto vertices = Vertices(around);
    for(const auto& v : vertices) {
      obj << "v " << v.x << " " << v.y << " " << v.z << "\n";
    }
    const int n = int(Profile().size());
    for(int i = 0; i < around; i++) {
      const int j = (i + 1) % around;
      for(int k = 0; k + 1 < n; k++) {
        const int a = i * n + k + 1, b = j * n + k + 1;
        obj << "f " << a << " " << b << " " << b + 1 << "\n";
        obj << "f " << a << " " << b + 1 << " " << a + 1 << "\n";
      }
    }
  }

  /* the contact of the tire 2 cm into flat ground under its axis, rolling
  forward (x), with a lateral force of 2 kN at a slip angle of 0.1 */
  static shift::gui::TireConformContact Contact(double lateral_force) {
    shift::gui::TireConformContact contact;
    contact.in_contact = true;
    contact.ground = kRadius - 0.02;
    contact.normal_force = 4000.0;
    contact.lateral_force = lateral_force;
    contact.slip_angle = 0.1;
    contact.cornering_stiffness = 5e4;
    contact.friction = 0.9;
    return contact;
  }

  static ksl_vec3_t Moved(const shift::gui::TireConformShape& shape,
                          const std::vector<float>& d, size_t v) {
    return ksl_vec3(shape.rest[v].x + d[3 * v], shape.rest[v].y + d[3 * v + 1],
                    shape.rest[v].z + d[3 * v + 2]);
  }

  static void WriteTiff(const std::string& path, int size, uint8_t value) {
    TIFF* tiff = TIFFOpen(path.c_str(), "w");
    ASSERT_NE(tiff, nullptr);
    TIFFSetField(tiff, TIFFTAG_IMAGEWIDTH, size);
    TIFFSetField(tiff, TIFFTAG_IMAGELENGTH, size);
    TIFFSetField(tiff, TIFFTAG_SAMPLESPERPIXEL, 1);
    TIFFSetField(tiff, TIFFTAG_BITSPERSAMPLE, 8);
    TIFFSetField(tiff, TIFFTAG_SAMPLEFORMAT, SAMPLEFORMAT_UINT);
    TIFFSetField(tiff, TIFFTAG_PHOTOMETRIC, PHOTOMETRIC_MINISBLACK);
    TIFFSetField(tiff, TIFFTAG_PLANARCONFIG, PLANARCONFIG_CONTIG);
    TIFFSetField(tiff, TIFFTAG_ROWSPERSTRIP, 1);
    std::vector<uint8_t> bytes(size_t(size), value);
    for(int r = 0; r < size; r++) {
      TIFFWriteScanline(tiff, bytes.data(), r, 0);
    }
    TIFFClose(tiff);
  }

  /* a wheel rolling at 5 m/s with 0.5 m/s across on flat ground, 2 cm into
  it, on a Fiala tire with conform (and a second, the same but without, on
  another wheel beside it), logged to h5 */
  static std::string Model(const std::string& conform, const std::string& h5) {
    const std::string dir = testing::TempDir() + "/";
    const auto wheel = [&](const std::string& name,
                           const std::string& conform) {
      return R"({"type": "tire", "name": ")" + name + R"(", "tire_type": "fiala",
    "wheel_body": ")" + name + R"(_wheel")" + conform + R"(,
    "fiala": {"unloaded_radius": 0.3, "width": 0.2, "vertical_stiffness": 2e5,
              "vertical_damping": 4000, "u_max": 0.9, "u_min": 0.8,
              "calpha": 50000, "rolling_resistance": 0}})";
    };
    const auto bodies = [&](const std::string& name) {
      return R"({"name": ")" + name + R"(_cart", "center_of_mass": [0, 0, 0],
     "inertia": {"mass": 1, "Ixx": 1, "Iyy": 1, "Izz": 1, "Ixy": 0,
                 "Iyz": 0, "Izx": 0}},
    {"name": ")" + name + R"(_slide", "center_of_mass": [0, 0, 0],
     "inertia": {"mass": 1, "Ixx": 1, "Iyy": 1, "Izz": 1, "Ixy": 0,
                 "Iyz": 0, "Izx": 0}},
    {"name": ")" + name + R"(_lift", "center_of_mass": [0, 0, 0],
     "inertia": {"mass": 400, "Ixx": 1, "Iyy": 1, "Izz": 1, "Ixy": 0,
                 "Iyz": 0, "Izx": 0}},
    {"name": ")" + name + R"(_wheel", "center_of_mass": [0, 0, 0],
     "inertia": {"mass": 10, "Ixx": 1, "Iyy": 1, "Izz": 1, "Ixy": 0,
                 "Iyz": 0, "Izx": 0},
     "geometry": [{"type": "mesh", "name": "tire", "filename": [")" + dir +
             R"(conform_tire.obj"]}]})";
    };
    const auto joints = [&](const std::string& name, double y) {
      return R"({"name": ")" + name + R"(_x", "type": "prismatic",
     "parent": [["fixed"], "origin"], "child": [[")" + name + R"(_cart"], "origin"],
     "axis": [1, 0, 0], "initial_displacement": 10, "initial_velocity": 5},
    {"name": ")" + name + R"(_y", "type": "prismatic",
     "parent": [[")" + name + R"(_cart"], "origin"], "child": [[")" + name +
             R"(_slide"], "origin"],
     "axis": [0, 1, 0], "initial_displacement": )" + std::to_string(y) +
             R"(, "initial_velocity": 0.5},
    {"name": ")" + name + R"(_z", "type": "prismatic",
     "parent": [[")" + name + R"(_slide"], "origin"], "child": [[")" + name +
             R"(_lift"], "origin"],
     "axis": [0, 0, 1], "initial_displacement": -0.28},
    {"name": ")" + name + R"(_spin", "type": "revolute",
     "parent": [[")" + name + R"(_lift"], "origin"], "child": [[")" + name +
             R"(_wheel"], "origin"],
     "axis": [0, 1, 0], "initial_velocity": 16.6667})";
    };
    return R"({"model_parameters": {"version": "0.2",
  "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
            "time": "seconds"},
  "gravity": [0, 0, 9.81], "solvers": [{"type": "rnca"}],
  "loggers": [{"type": "hdf5", "logfile": ")" + h5 + R"(", "output_interval": 0.01}],
  "integrators": [{"type": "ode113", "time_span": 0.05, "time_step": 0.01,
                   "relative_error": 1e-6, "absolute_error": 1e-7}]},
 "terrain": [{"type": "basic", "name": "ground",
   "filename": ")" + dir + R"(conform_elevation.tiff",
   "x_scale": 1.0, "y_scale": 1.0, "z_scale": 1.0, "coordinate_type": "sae"}],
 "assemblies": [{"name": "rig",
  "force_modules": [)" + wheel("a", conform) + ", " + wheel("b", "") + R"(],
  "bodies": [)" + bodies("a") + ", " + bodies("b") + R"(],
  "joints": [)" + joints("a", 10.0) + ", " + joints("b", 14.0) + R"(]}]})";
  }

  /* the updates of a model with conform, and the largest move of each */
  static void Updates(shift::gui::Simulation& simulation,
                      std::vector<shift::gui::FlexUpdate>& updates,
                      std::vector<double>& largest) {
    simulation.TakeFlexUpdates(updates, true);
    largest.clear();
    for(const auto& update : updates) {
      double most = 0.0;
      for(float c : update.coefficients) {
        most = std::max(most, double(std::fabs(c)));
      }
      largest.push_back(most);
    }
  }
};

TEST(TireConform, TheBrushIsZeroAtTheLeadingEdgeAndMostBehindTheMiddle) {
  const double a = 0.08, alpha = 0.05, fz = 4000.0, c = 5e4, mu = 0.9;
  EXPECT_EQ(shift::gui::TireBrushDeflection(1.0, a, alpha, fz, c, mu), 0.0);
  EXPECT_EQ(shift::gui::TireBrushDeflection(-1.0, a, alpha, fz, c, mu), 0.0);
  EXPECT_EQ(shift::gui::TireBrushDeflection(1.5, a, alpha, fz, c, mu), 0.0);
  double best = -1.0, at = 0.0;
  for(int k = -99; k <= 99; k++) {
    const double xi = k / 100.0;
    const double v = shift::gui::TireBrushDeflection(xi, a, alpha, fz, c, mu);
    if(v > best) {
      best = v;
      at = xi;
    }
  }
  EXPECT_LT(at, 0.0);
  EXPECT_GT(best, 0.0);
  /* adhesion alone at the front: (1 - xi) a tan(alpha) */
  EXPECT_NEAR(shift::gui::TireBrushDeflection(0.9, a, alpha, fz, c, mu),
              0.1 * a * std::tan(alpha), 1e-12);
}

TEST(TireConform, TheTreadLiesOnTheGroundAndTheRimStaysStill) {
  const auto rest = TireConformTest::Vertices(256);
  const auto shape = shift::gui::MakeTireConformShape(
    rest, TireConformTest::kRadius, TireConformTest::kRim, 0.25, 96);
  EXPECT_NEAR(shape.half_width, TireConformTest::kHalfWidth, 1e-9);
  const auto contact = TireConformTest::Contact(0.0);
  std::vector<float> d;
  shift::gui::TireConformVertices(shape, contact, d);
  ASSERT_EQ(d.size(), 3 * rest.size());
  double lowest = -1e9, rim = 0.0;
  for(size_t v = 0; v < rest.size(); v++) {
    const ksl_vec3_t x = TireConformTest::Moved(shape, d, v);
    lowest = std::max(lowest, x.z);
    if(std::hypot(rest[v].x, rest[v].z) < TireConformTest::kRim + 1e-9) {
      rim = std::max(rim, std::fabs(double(d[3 * v])) +
                            std::fabs(double(d[3 * v + 1])) +
                            std::fabs(double(d[3 * v + 2])));
    }
  }
  /* on the ground to within the float's rounding, not under it */
  EXPECT_LE(lowest, contact.ground + 1e-6);
  EXPECT_GT(lowest, contact.ground - 2e-3);
  EXPECT_LT(rim, 1e-12);
  /* the sidewall bulges out under the patch */
  const size_t bottom = 64 * TireConformTest::Profile().size(); // phi = pi/2
  EXPECT_LT(TireConformTest::Moved(shape, d, bottom + 4).y,
            -TireConformTest::kHalfWidth);
  /* out of contact, no move */
  auto off = contact;
  off.in_contact = false;
  shift::gui::TireConformVertices(shape, off, d);
  EXPECT_EQ(*std::max_element(d.begin(), d.end()), 0.f);
}

/* a deflected, slipping tire, and a ring's tread nodes moved at random:
no vertex out to the rim's flange and bead moves at all, and the move
grows from zero continuously across the bead, along lines out from the rim
to the tread under the patch */
TEST(TireConform, TheRimAndBeadStayRigidAndTheSidewallBlends) {
  const double bead = 0.01, step = 0.0005;
  const double r0 = TireConformTest::kRadius, ri = TireConformTest::kRim;
  std::vector<ksl_vec3_t> rest;
  for(double y : {-1.0, 1.0}) { // the tread's edges, of its width
    rest.push_back(ksl_vec3(r0, y * TireConformTest::kHalfWidth, 0.0));
  }
  const size_t first = rest.size();
  const int count = int((r0 - (ri - 0.03)) / step);
  for(double phi : {0.45 * M_PI, 0.5 * M_PI, 0.55 * M_PI}) {
    for(double y : {-0.9, 0.0, 0.9}) {
      for(int k = 0; k <= count; k++) {
        const double r = ri - 0.03 + step * k;
        rest.push_back(ksl_vec3(r * std::cos(phi),
                                y * TireConformTest::kHalfWidth,
                                r * std::sin(phi)));
      }
    }
  }
  const auto check = [&](const std::vector<float>& d) {
    double most = 0.0, jump = 0.0;
    for(size_t v = first; v < rest.size(); v++) {
      const double r = std::hypot(rest[v].x, rest[v].z);
      const double size = std::sqrt(double(d[3 * v] * d[3 * v] +
                                           d[3 * v + 1] * d[3 * v + 1] +
                                           d[3 * v + 2] * d[3 * v + 2]));
      if(r <= ri + bead - 1e-12) { // inside, to the rounding of r
        EXPECT_EQ(size, 0.0) << r;
      }
      most = std::max(most, size);
      if((v - first) % size_t(count + 1) != 0) { // along its line
        double change = 0.0;
        for(int c = 0; c < 3; c++) {
          change = std::max(change, std::fabs(double(d[3 * v + size_t(c)]) -
                                              double(d[3 * (v - 1) + size_t(c)])));
        }
        if(r <= ri + bead + 0.01) {
          jump = std::max(jump, change);
        }
      }
    }
    EXPECT_GT(most, 0.01);
    /* within 1 cm past the bead each 0.5 mm moves it a small part of the
    most */
    EXPECT_LT(jump, 0.02 * most);
  };
  const auto shape = shift::gui::MakeTireConformShape(
    rest, r0, ri, 0.25, 96, 3, bead);
  std::vector<float> d;
  auto contact = TireConformTest::Contact(2000.0);
  contact.slip_angle = 0.08;
  shift::gui::TireConformVertices(shape, contact, d);
  check(d);
  /* a ring's nodes */
  const auto ring = shift::gui::MakeTireConformShape(rest, r0, ri, 0.25, 32,
                                                     3, bead);
  std::vector<double> nodes(size_t(3 * 32 * 3));
  for(size_t k = 0; k < nodes.size(); k++) {
    nodes[k] = 0.02 * std::sin(1.7 * double(k) + 0.3);
  }
  auto touching = contact;
  touching.node_ground.clear();
  shift::gui::TireNodeVertices(ring, touching, nodes, d);
  check(d);
}

/* a ring's tread pushed toward the axis by the whole height of its
sidewall under the patch: the carcass compresses under it and no vertex,
of the tread's outer surface or of the inner one under it, ends inside the
rim and its bead, where it would show through the wheel */
TEST(TireConform, ATreadPushedToTheRimStaysOutsideIt) {
  const double bead = 0.005, r0 = TireConformTest::kRadius,
               ri = TireConformTest::kRim;
  const int n = 32, m = 3;
  std::vector<ksl_vec3_t> rest;
  for(double y : {-1.0, 1.0}) {
    rest.push_back(ksl_vec3(r0, y * TireConformTest::kHalfWidth, 0.0));
  }
  for(int k = 0; k <= 200; k++) { // around the bottom, through the carcass
    const double phi = 0.3 * M_PI + 0.4 * M_PI * k / 200.0;
    for(double r = ri; r <= r0 + 1e-12; r += 0.002) {
      for(double y : {-0.9, 0.0, 0.9}) {
        rest.push_back(ksl_vec3(r * std::cos(phi),
                                y * TireConformTest::kHalfWidth,
                                r * std::sin(phi)));
      }
    }
  }
  const auto shape =
    shift::gui::MakeTireConformShape(rest, r0, ri, 0.25, n, m, bead);
  /* the nodes under the hub moved in by the sidewall's height, those
  beside them partly, along their radial direction */
  std::vector<double> nodes(size_t(3 * n * m), 0.0);
  for(int i = 0; i < n; i++) {
    const double phi = 2.0 * M_PI * i / n;
    const double by = (r0 - ri - bead) *
                      std::max(0.0, std::cos(phi - 0.5 * M_PI) * 3.0 - 2.0);
    for(int j = 0; j < m; j++) {
      nodes[size_t(3 * (m * i + j))] = -by * std::cos(phi);
      nodes[size_t(3 * (m * i + j) + 2)] = -by * std::sin(phi);
    }
  }
  shift::gui::TireConformContact contact; // not touching: no lift
  std::vector<float> d;
  shift::gui::TireNodeVertices(shape, contact, nodes, d);
  double closest = 1e9, most = 0.0;
  for(size_t v = 2; v < rest.size(); v++) {
    if(std::hypot(rest[v].x, rest[v].z) < ri + bead) {
      continue; // the rim's and the bead's own
    }
    const double x = rest[v].x + d[3 * v], z = rest[v].z + d[3 * v + 2];
    closest = std::min(closest, std::hypot(x, z));
    most = std::max(most, std::hypot(double(d[3 * v]), double(d[3 * v + 2])));
  }
  EXPECT_GT(most, 0.9 * (r0 - ri - bead));
  EXPECT_GE(closest, ri + bead - 1e-6);
}

TEST(TireConform, TheShapeIsSmoothAroundTheWheel) {
  /* points of the tread's middle on either side of each node, and halfway:
  the second differences of the moves are those of a smooth curve, no
  kinks at the nodes */
  const int nodes = 48;
  std::vector<ksl_vec3_t> rest;
  const int per = 16, around = nodes * per;
  for(int k = 0; k < around; k++) {
    const double phi = 2.0 * M_PI * k / around;
    rest.push_back(ksl_vec3(TireConformTest::kRadius * std::cos(phi), 0.0,
                            TireConformTest::kRadius * std::sin(phi)));
  }
  rest.push_back(ksl_vec3(TireConformTest::kRim, -TireConformTest::kHalfWidth, 0));
  rest.push_back(ksl_vec3(TireConformTest::kRim, TireConformTest::kHalfWidth, 0));
  const auto shape = shift::gui::MakeTireConformShape(
    rest, TireConformTest::kRadius, TireConformTest::kRim, 0.25, nodes);
  std::vector<float> d;
  shift::gui::TireConformVertices(shape, TireConformTest::Contact(2000.0), d);
  /* the move toward the axis of each point */
  std::vector<double> toward(static_cast<size_t>(around));
  for(int k = 0; k < around; k++) {
    const ksl_vec3_t& u = shape.direction[size_t(k)];
    toward[size_t(k)] = -(d[3 * k] * u.x + d[3 * k + 2] * u.z);
  }
  /* the slope's jump at a node against its change over a span */
  double jump = 0.0, change = 0.0;
  for(int k = 0; k < around; k++) {
    const double s0 = toward[size_t(k)] - toward[size_t((k + around - 1) % around)];
    const double s1 = toward[size_t((k + 1) % around)] - toward[size_t(k)];
    if(k % per == 0) {
      jump = std::max(jump, std::fabs(s1 - s0));
    } else {
      change = std::max(change, std::fabs(s1 - s0));
    }
  }
  EXPECT_GT(change, 0.0);
  EXPECT_LT(jump, 2.0 * change);
}

TEST(TireConform, TheLateralForceShearsThePatchTowardIt) {
  const auto rest = TireConformTest::Vertices(256);
  const auto shape = shift::gui::MakeTireConformShape(
    rest, TireConformTest::kRadius, TireConformTest::kRim, 0.0, 96);
  std::vector<double> t, v;
  shift::gui::TireConformNodes(shape, TireConformTest::Contact(2000.0), t, v);
  double most = 0.0, sum = 0.0;
  for(double x : v) {
    EXPECT_GE(x, 0.0);
    most = std::max(most, x);
    sum += x;
  }
  EXPECT_GT(most, 1e-4);
  shift::gui::TireConformNodes(shape, TireConformTest::Contact(-2000.0), t, v);
  double negative = 0.0;
  for(double x : v) {
    negative += x;
  }
  EXPECT_NEAR(negative, -sum, 1e-12);
  /* none without the force */
  shift::gui::TireConformNodes(shape, TireConformTest::Contact(0.0), t, v);
  EXPECT_EQ(*std::max_element(v.begin(), v.end()), 0.0);
}

TEST(TireConform, ConformIsTrueOrABlockAndOnlyItsTireDeforms) {
  const std::string dir = testing::TempDir();
  TireConformTest::WriteObj(dir + "/conform_tire.obj", 128);
  TireConformTest::WriteTiff(dir + "/conform_elevation.tiff", 41, 0);
  const std::string h5 = dir + "/conform.h5";
  const std::string path = dir + "/conform.json";
  for(const std::string& conform :
      {std::string(R"(, "conform": true)"),
       std::string(R"(, "conform": {"geometry": "tire", "rim_radius": 0.2})")}) {
    {
      std::ofstream file(path);
      file << TireConformTest::Model(conform, h5);
    }
    std::vector<shift::gui::FlexUpdate> updates;
    std::vector<double> largest, played;
    {
      shift::gui::Simulation simulation;
      simulation.Load(path);
      ASSERT_TRUE(simulation.get_error().empty()) << simulation.get_error();
      simulation.Run();
      while(simulation.is_computing()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      ASSERT_TRUE(simulation.get_error().empty()) << simulation.get_error();
      simulation.ShowTime(0.05);
      TireConformTest::Updates(simulation, updates, largest);
      /* tire a's mesh only, drawn as deflected as the tire's logged
      deflection, about 2 cm: within the smooth lift onto the ground and the
      bulge and shear */
      ASSERT_EQ(updates.size(), 1u);
      EXPECT_GT(largest[0], 0.01);
      const double deflection = [&] {
        H5::H5File file(h5, H5F_ACC_RDONLY);
        H5::DataSet set = file.openDataSet("/force_modules/rig__a/deflection");
        std::vector<double> values(
          size_t(set.getSpace().getSimpleExtentNpoints()));
        set.read(values.data(), H5::PredType::NATIVE_DOUBLE);
        return values.back();
      }();
      EXPECT_NEAR(largest[0], deflection, 0.1 * deflection);
      const auto& mesh =
        simulation.get_scene().meshes[size_t(updates[0].mesh)];
      EXPECT_TRUE(mesh.flex_direct);
      EXPECT_EQ(updates[0].coefficients.size(), mesh.flex_columns);
    }
    /* played back from the log: the same */
    shift::gui::Simulation log;
    log.Load(h5);
    ASSERT_TRUE(log.has_results());
    log.ShowTime(0.05);
    std::vector<shift::gui::FlexUpdate> again;
    TireConformTest::Updates(log, again, played);
    ASSERT_EQ(again.size(), 1u);
    EXPECT_NEAR(played[0], largest[0], 1e-3 * largest[0]);
    std::remove(h5.c_str());
  }
  /* false: none */
  {
    std::ofstream file(path);
    file << TireConformTest::Model(R"(, "conform": false)", h5);
  }
  shift::gui::Simulation none;
  none.Load(path);
  ASSERT_TRUE(none.get_error().empty()) << none.get_error();
  std::vector<shift::gui::FlexUpdate> updates;
  none.TakeFlexUpdates(updates, true);
  EXPECT_TRUE(updates.empty());
  std::remove(path.c_str());
  std::remove(h5.c_str());
}

} // namespace test
} // namespace shift
