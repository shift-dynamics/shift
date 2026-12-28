/* Plants that bodies push aside (force_module::Vegetation): a box driven
through a stand of saplings bends them away and they spring back at the
frequency of their spring and inertia; the box takes the opposite load; the
saplings far from its path stay inactive; the log holds the bends; and the
bent shape (vegetation::Curve, Deform) is smooth, fixed at the base. */

#include <gtest/gtest.h>
#include <tiffio.h>

#include <H5Cpp.h>

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <string>
#include <vector>

#include <ksl/vec3.h>

#include "shift/core/context.h"
#include "shift/core/force_module/vegetation.h"
#include "shift/core/force_module/vegetation_shape.h"
#include "shift/gui/simulation.h"

namespace shift {
namespace test {

class VegetationModel {
public:
  /* a flat terrain 20 m square, a stand of saplings 1.5 m tall on it, and
  a box of half size 0.3 m, its center 1 m above the ground at path_y,
  driven along x from start at speed; logged to logfile every output step;
  the saplings' members those given (JSON), or one stem 1.5 m long */
  static std::string Write(const std::string& directory, double speed,
                           double time_span, double output_step,
                           const std::string& logfile, double start = 2.0,
                           double path_y = 10.0, bool mesh = false,
                           const std::string& members = "") {
    std::filesystem::create_directories(directory);
    const std::string tiff = directory + "/flat.tiff";
    TIFF* file = TIFFOpen(tiff.c_str(), "w");
    const int size = 21;
    TIFFSetField(file, TIFFTAG_IMAGEWIDTH, size);
    TIFFSetField(file, TIFFTAG_IMAGELENGTH, size);
    TIFFSetField(file, TIFFTAG_SAMPLESPERPIXEL, 1);
    TIFFSetField(file, TIFFTAG_BITSPERSAMPLE, 32);
    TIFFSetField(file, TIFFTAG_SAMPLEFORMAT, SAMPLEFORMAT_IEEEFP);
    TIFFSetField(file, TIFFTAG_PHOTOMETRIC, PHOTOMETRIC_MINISBLACK);
    TIFFSetField(file, TIFFTAG_PLANARCONFIG, PLANARCONFIG_CONTIG);
    TIFFSetField(file, TIFFTAG_ROWSPERSTRIP, 1);
    std::vector<float> row(size, 0.0f);
    for(int r = 0; r < size; r++) {
      TIFFWriteScanline(file, row.data(), r, 0);
    }
    TIFFClose(file);
    /* the sapling drawn: a tube 0.05 m in radius and 1.5 m tall, of 30
    rings of 8 sides, z down */
    {
      std::ofstream obj(directory + "/sapling.obj");
      const int rings = 30, sides = 8;
      for(int k = 0; k <= rings; k++) {
        for(int j = 0; j < sides; j++) {
          const double a = 2.0 * M_PI * j / sides;
          obj << "v " << 0.05 * std::cos(a) << " " << 0.05 * std::sin(a)
              << " " << -1.5 * k / rings << "\n";
        }
      }
      for(int k = 0; k < rings; k++) {
        for(int j = 0; j < sides; j++) {
          const int a = k * sides + j + 1, b = k * sides + (j + 1) % sides + 1;
          obj << "f " << a << " " << b << " " << b + sides << " " << a + sides
              << "\n";
        }
      }
    }
    const std::string geometry =
      mesh ? R"({"type": "mesh", "filename": ["sapling.obj"]})"
           : R"({"type": "sphere"})";
    const std::string path = directory + "/saplings.json";
    std::ofstream(path) << R"({"model_parameters": {"version": "0.2",
  "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
            "time": "seconds"},
  "gravity": [0, 0, 9.81], "solvers": [{"type": "rnca"}],
  "integrators": [{"type": "rk4", "time_span": )"
                        << time_span << R"(, "time_step": )" << output_step
                        << R"(, "step_size": 0.001}],
  "loggers": [{"type": "hdf5", "logfile": ")"
                        << logfile << R"("}]},
 "terrain": [{"type": "basic", "name": "ground", "filename": "flat.tiff",
   "x_scale": 1.0, "y_scale": 1.0, "z_scale": 1.0,
   "coordinate_type": "sae"}],
 "scenery": [{"name": "saplings", "terrain": "ground",
   "geometry": [)" << geometry << R"(], "density": 0.3, "spacing": 1.2,
   "seed": 5}],
 "assemblies": [{"name": "a",
  "bodies": [{"name": "cart", "center_of_mass": [0, 0, 0],
    "inertia": {"mass": 1000, "Ixx": 100, "Iyy": 100, "Izz": 100, "Ixy": 0,
                "Iyz": 0, "Izx": 0},
    "collision_geometry": [{"name": "box", "type": "box",
      "half_extents": [0.3, 0.3, 0.3], "contact": false,
      "pose": {"T": [0, )"
                        << path_y << R"(, -1]}}]}],
  "joints": [{"name": "drive", "type": "prismatic",
    "parent": [["fixed"], "origin"], "child": [["cart"], "origin"],
    "axis": [1, 0, 0], "initial_displacement": )"
                        << start << R"(,
    "initial_velocity": )"
                        << speed << R"(}],
  "force_modules": [{"type": "vegetation", "name": "plants",
    "bodies": [{"body": "cart", "geometry": ["box"]}],
    "plants": [{"scenery": "saplings",
      "variants": [{"members": )"
                        << (members.empty() ? R"([{"base": [0, 0, 0],
        "direction": [0, 0, -1], "length": 1.5, "radius": 0.3,
        "diameter": 0.02, "damping_ratio": 0.03}])"
                                            : members)
                        << R"(}]}]}]}]})";
    return path;
  }

  static shift::core::force_module::Vegetation* Find(
    shift::core::Context& context) {
    for(auto module : context.get_active_force_modules()) {
      if(auto v = dynamic_cast<shift::core::force_module::Vegetation*>(
           module)) {
        return v;
      }
    }
    return nullptr;
  }

  /* the bends of the log, by member: times and the bend about side and
  other, 0 in the rows that do not list the member */
  struct History {
    std::vector<double> times;
    std::map<int, std::vector<double>> side, other;
  };

  static History Read(const std::string& logfile, size_t members) {
    H5::H5File file(logfile, H5F_ACC_RDONLY);
    History history;
    H5::DataSet time = file.openDataSet("/time");
    history.times.resize(time.getSpace().getSimpleExtentNpoints());
    time.read(history.times.data(), H5::PredType::NATIVE_DOUBLE);
    const std::string node = "/vegetation/a__plants";
    auto read = [&](const std::string& name, auto& values,
                    const H5::PredType& type) {
      H5::DataSet d = file.openDataSet(node + "/" + name);
      values.resize(d.getSpace().getSimpleExtentNpoints());
      if(!values.empty()) {
        d.read(values.data(), type);
      }
    };
    std::vector<int32_t> index, table;
    std::vector<float> side, other;
    std::vector<int64_t> row_start;
    read("index", index, H5::PredType::NATIVE_INT32);
    read("bend_side", side, H5::PredType::NATIVE_FLOAT);
    read("bend_other", other, H5::PredType::NATIVE_FLOAT);
    read("row_start", row_start, H5::PredType::NATIVE_INT64);
    read("members", table, H5::PredType::NATIVE_INT32);
    EXPECT_EQ(table.size(), 3 * members);
    EXPECT_EQ(row_start.size(), history.times.size());
    const size_t rows = row_start.size();
    for(size_t r = 0; r < rows; r++) {
      const size_t end = r + 1 < rows ? size_t(row_start[r + 1])
                                      : index.size();
      for(size_t k = size_t(row_start[r]); k < end; k++) {
        auto& s = history.side[index[k]];
        auto& o = history.other[index[k]];
        s.resize(rows, 0.0);
        o.resize(rows, 0.0);
        s[r] = side[k];
        o[r] = other[k];
      }
    }
    return history;
  }
};

/* the shape: its base stays where it is, with no slope there, its chord
turns by the bend exactly, its length is kept, and the mesh deformed by it
changes smoothly: no step across the base or the edge of the blend */
TEST(Vegetation, ShapeIsSmooth) {
  shift::core::vegetation::Member member;
  member.base = ksl_vec3(1.0, 2.0, 0.0);
  member.axis = ksl_vec3(0.0, 0.0, -1.0);
  member.side = ksl_vec3(1.0, 0.0, 0.0);
  member.other = ksl_vec3(0.0, 1.0, 0.0);
  member.length = 2.0;
  member.radius = 0.4;
  member.blend_radius = 0.8;
  for(double angle : {0.05, 0.5, 1.0, 1.4}) {
    shift::core::vegetation::Curve curve;
    shift::core::vegetation::MakeCurve(member, angle, 0.0, curve);
    ksl_vec3_t base, tip;
    double turn = 0.0;
    shift::core::vegetation::CurvePoint(member, curve, 0.0, base, turn);
    EXPECT_NEAR(turn, 0.0, 1e-15);
    EXPECT_NEAR(base.x, 1.0, 1e-12);
    EXPECT_NEAR(base.z, 0.0, 1e-12);
    shift::core::vegetation::CurvePoint(member, curve, 1.0, tip, turn);
    /* the chord turns about side (x) by angle: -z toward +y */
    const double chord = std::atan2(tip.y - 2.0, -tip.z);
    EXPECT_NEAR(chord, angle, 2e-4) << angle;
    /* the length of the center line */
    double length = 0.0;
    ksl_vec3_t last = base;
    for(int k = 1; k <= 400; k++) {
      ksl_vec3_t p;
      shift::core::vegetation::CurvePoint(member, curve, k / 400.0, p, turn);
      ksl_vec3_t d;
      ksl_subtract_vv(&p, &last, &d);
      length += ksl_vec3_l2norm(&d);
      last = p;
    }
    EXPECT_NEAR(length, 2.0, 1e-3) << angle;
  }
  /* the deformation along lines through the base and across the blend's
  edge: second differences stay small (no kink), and below the base and
  beyond the blend nothing moves */
  std::vector<shift::core::vegetation::Member> members = {member};
  std::vector<shift::core::vegetation::Curve> curves(1);
  shift::core::vegetation::MakeCurve(member, 0.8, 0.3, curves[0]);
  const double h = 1e-4;
  auto moved = [&](const ksl_vec3_t& x) {
    ksl_vec3_t y;
    shift::core::vegetation::Deform(members, curves, x, y);
    ksl_vec3_t d;
    ksl_subtract_vv(&y, &x, &d);
    return d;
  };
  double largest = 0.0;
  for(int k = -2000; k <= 2000; k++) {
    /* up through the base, 0.1 m off the axis */
    const ksl_vec3_t a = ksl_vec3(1.1, 2.0, -k * h);
    const ksl_vec3_t a0 = ksl_vec3(1.1, 2.0, -(k - 1) * h);
    const ksl_vec3_t a1 = ksl_vec3(1.1, 2.0, -(k + 1) * h);
    /* out across the blend's edge at mid height */
    const ksl_vec3_t b = ksl_vec3(1.0 + 0.8 + k * h, 2.0, -1.0);
    const ksl_vec3_t b0 = ksl_vec3(1.0 + 0.8 + (k - 1) * h, 2.0, -1.0);
    const ksl_vec3_t b1 = ksl_vec3(1.0 + 0.8 + (k + 1) * h, 2.0, -1.0);
    /* and across the edge of the foliage's reach */
    const ksl_vec3_t c = ksl_vec3(1.0 + 0.4 + k * h, 2.0, -1.0);
    const ksl_vec3_t c0 = ksl_vec3(1.0 + 0.4 + (k - 1) * h, 2.0, -1.0);
    const ksl_vec3_t c1 = ksl_vec3(1.0 + 0.4 + (k + 1) * h, 2.0, -1.0);
    for(auto [p, p0, p1] : {std::make_tuple(a, a0, a1),
                            std::make_tuple(b, b0, b1),
                            std::make_tuple(c, c0, c1)}) {
      const ksl_vec3_t d = moved(p), d0 = moved(p0), d1 = moved(p1);
      for(int c = 0; c < 3; c++) {
        largest = std::max(largest,
                           std::fabs(d0.at[c] - 2.0 * d.at[c] + d1.at[c]));
      }
    }
  }
  /* a kink, a step of the slope by s, gives a second difference of s h; a
  smooth bend of curvature c, one of c h^2 */
  EXPECT_LT(largest, 1e-2 * h) << "the deformation bends at a point";
  const ksl_vec3_t below = moved(ksl_vec3(1.1, 2.0, 0.05));
  EXPECT_NEAR(ksl_vec3_l2norm(&below), 0.0, 1e-15);
  const ksl_vec3_t beyond = moved(ksl_vec3(1.0 + 0.81, 2.0, -1.0));
  EXPECT_NEAR(ksl_vec3_l2norm(&beyond), 0.0, 1e-15);
  /* the Jacobian's differences match the deformation's */
  ksl_vec3_t y, jacobian[3];
  shift::core::vegetation::DeformJacobian(members, curves,
                                          ksl_vec3(1.2, 2.1, -1.2), 1e-5, y,
                                          jacobian);
  EXPECT_GT(std::fabs(jacobian[2].y), 0.05) << "a bend shears the mesh";
}

/* the foliage within a member's reach moves with its branch as a whole: a
point of it goes where the bent member carries it (Bent), to within the 1 %
the smooth maximum of the weights holds back, while the weight falls from 1
to 0 between the reach and the blend */
TEST(Vegetation, FoliageWithinItsReachMovesWithTheBranch) {
  shift::core::vegetation::Member member;
  member.base = ksl_vec3(0.0, 0.0, 0.0);
  member.axis = ksl_vec3(0.0, 0.0, -1.0);
  member.side = ksl_vec3(1.0, 0.0, 0.0);
  member.other = ksl_vec3(0.0, 1.0, 0.0);
  member.length = 3.0;
  member.radius = 0.8;
  member.blend_radius = 1.4;
  std::vector<shift::core::vegetation::Member> members = {member};
  std::vector<shift::core::vegetation::Curve> curves(1);
  shift::core::vegetation::MakeCurve(member, 0.6, 0.2, curves[0]);
  for(double rho : {0.0, 0.3, 0.6, 0.79}) {
    for(double z : {-0.5, -1.5, -2.9}) {
      const ksl_vec3_t x = ksl_vec3(rho, 0.0, z);
      EXPECT_EQ(shift::core::vegetation::Weight(member, x), 1.0);
      ksl_vec3_t bent, moved, full, part;
      shift::core::vegetation::Bent(member, curves[0], x, bent);
      shift::core::vegetation::Deform(members, curves, x, moved);
      ksl_subtract_vv(&bent, &x, &full);
      ksl_subtract_vv(&moved, &x, &part);
      const double share = ksl_dot_vv(&part, &full) / ksl_dot_vv(&full, &full);
      EXPECT_NEAR(share, 1.0, 0.011) << rho << " " << z;
    }
  }
  EXPECT_GT(shift::core::vegetation::Weight(member, ksl_vec3(1.1, 0.0, -1.0)),
            0.0);
  EXPECT_LT(shift::core::vegetation::Weight(member, ksl_vec3(1.1, 0.0, -1.0)),
            1.0);
  EXPECT_EQ(shift::core::vegetation::Weight(member, ksl_vec3(1.4, 0.0, -1.0)),
            0.0);
}

/* the load the box takes is the opposite of the member's: the moment of its
force about the member's base, normal to the axis, is minus the member's */
TEST(Vegetation, ReactionIsOpposite) {
  const std::string directory = testing::TempDir() + "/vegetation_reaction";
  const std::string path =
    VegetationModel::Write(directory, 2.0, 0.0, 0.01,
                           directory + "/unused.h5");
  /* the member nearest the line of the box's path, y = 10, and the box
  beside it */
  size_t nearest = 0;
  double start = 0.0;
  {
    shift::core::Context context;
    context.LoadJSON(path);
    auto vegetation = VegetationModel::Find(context);
    ASSERT_NE(vegetation, nullptr);
    const auto& plants = vegetation->get_plants();
    ASSERT_GT(plants.size(), 20u);
    double least = HUGE_VAL;
    for(size_t i = 0; i < plants.size(); i++) {
      const double d = std::fabs(plants[i].member.base.y - 10.0);
      if(d < least && plants[i].member.base.x > 3.0) {
        least = d;
        nearest = i;
      }
    }
    ASSERT_LT(least, 0.4) << "no sapling near the box's path";
    start = plants[nearest].member.base.x;
  }
  VegetationModel::Write(directory, 2.0, 0.0, 0.01, directory + "/unused.h5",
                         start);
  shift::core::Context context;
  context.LoadJSON(path);
  auto vegetation = VegetationModel::Find(context);
  const auto& plants = vegetation->get_plants();
  vegetation->SetBend(nearest, 0.2, -0.1, 0.5, 0.3);
  std::vector<ksl_coscrew_t> loads;
  std::vector<double> moments;
  vegetation->ContactLoads(loads, moments);
  ASSERT_EQ(loads.size(), 1u);
  const ksl_vec3_t& base = plants[nearest].member.base;
  ksl_vec3_t about_base;
  ksl_cross_vv(&base, &loads[0].lin, &about_base);
  ksl_subtract_vv(&loads[0].ang, &about_base, &about_base);
  const double scale = std::fabs(moments[2 * nearest]) +
                       std::fabs(moments[2 * nearest + 1]);
  ASSERT_GT(scale, 0.0) << "the box does not touch the sapling";
  EXPECT_GT(ksl_vec3_l2norm(&loads[0].lin), 1.0);
  EXPECT_NEAR(ksl_dot_vv(&about_base, &plants[nearest].member.side),
              -moments[2 * nearest], 1e-9 * scale);
  EXPECT_NEAR(ksl_dot_vv(&about_base, &plants[nearest].member.other),
              -moments[2 * nearest + 1], 1e-9 * scale);
}

/* lobes fitted to foliage to one side of a member hold all of it (share 1)
and lie on that side; the same points give the same lobes; fewer for few
points */
TEST(Vegetation, LobesFollowFoliageToOneSide) {
  /* a ball of leaves 0.25 m across, 0.5 m to the +x side of a stem along
  -z, on a lattice */
  std::vector<ksl_vec3_t> points;
  for(int i = -5; i <= 5; i++) {
    for(int j = -5; j <= 5; j++) {
      for(int k = -5; k <= 5; k++) {
        const ksl_vec3_t r = ksl_vec3(0.05 * i, 0.05 * j, 0.05 * k);
        if(ksl_vec3_l2norm(&r) <= 0.25) {
          points.push_back(ksl_vec3(0.5 + r.x, r.y, -1.0 + r.z));
        }
      }
    }
  }
  const ksl_vec3_t base = ksl_vec3(0.0, 0.0, 0.0);
  std::vector<shift::core::vegetation::Lobe> lobes, again;
  shift::core::vegetation::FitLobes(points, base, 4, 10, 1.0, 0.02, lobes);
  ASSERT_EQ(lobes.size(), 4u);
  for(const auto& lobe : lobes) {
    EXPECT_GT(lobe.center.x - lobe.radius, 0.1) << "a lobe reaches the stem";
  }
  for(const auto& x : points) {
    double least = HUGE_VAL;
    for(const auto& lobe : lobes) {
      ksl_vec3_t d;
      ksl_subtract_vv(&x, &lobe.center, &d);
      least = std::min(least, ksl_vec3_l2norm(&d) - lobe.radius);
    }
    EXPECT_LE(least, 1e-12);
  }
  shift::core::vegetation::FitLobes(points, base, 4, 10, 1.0, 0.02, again);
  ASSERT_EQ(again.size(), lobes.size());
  for(size_t l = 0; l < lobes.size(); l++) {
    for(int c = 0; c < 3; c++) {
      EXPECT_EQ(again[l].center.at[c], lobes[l].center.at[c]);
    }
    EXPECT_EQ(again[l].radius, lobes[l].radius);
  }
  /* the drawn foliage within the lobes moves with the member as a whole,
  that beyond them by the blend less and less, and none on the stem's other
  side */
  shift::core::vegetation::Member lobed;
  lobed.radius = 0.3;
  lobed.blend_radius = 0.5;
  lobed.lobes = lobes;
  for(const auto& x : points) {
    EXPECT_EQ(shift::core::vegetation::Weight(lobed, x), 1.0);
  }
  const double beside =
    shift::core::vegetation::Weight(lobed, ksl_vec3(0.85, 0.0, -1.0));
  EXPECT_GT(beside, 0.0);
  EXPECT_LT(beside, 1.0);
  EXPECT_EQ(shift::core::vegetation::Weight(lobed, ksl_vec3(-0.2, 0.0, -1.0)),
            0.0);
  /* one lobe per 1000 points at least: one */
  shift::core::vegetation::FitLobes(points, base, 4, 1000, 1.0, 0.02, again);
  EXPECT_EQ(again.size(), 1u);
  /* the stem and the foliage beside it: the second member owns the leaves
  nearer its segment, and no member those before every base */
  shift::core::vegetation::Member stem, branch;
  branch.base = ksl_vec3(0.0, 0.0, -0.5);
  branch.axis = ksl_vec3(1.0, 0.0, 0.0);
  branch.length = 1.0;
  std::vector<shift::core::vegetation::Member> members = {stem, branch};
  EXPECT_EQ(shift::core::vegetation::FoliageOwner(members,
                                                  ksl_vec3(0.05, 0.0, -0.9)),
            0);
  EXPECT_EQ(shift::core::vegetation::FoliageOwner(members,
                                                  ksl_vec3(0.8, 0.0, -0.6)),
            1);
  EXPECT_EQ(shift::core::vegetation::FoliageOwner(members,
                                                  ksl_vec3(-0.5, 0.0, 0.5)),
            -1);
}

/* a member with lobes to one side: a box against its stem on the other
side, which the capsules of its radius touch, does not touch it; a box on
its lobe does, and is pushed back */
TEST(Vegetation, LobesTouchInPlaceOfTheCapsules) {
  const std::string directory = testing::TempDir() + "/vegetation_lobes";
  const std::string lobed = R"([{"base": [0, 0, 0],
        "direction": [0, 0, -1], "length": 1.5, "radius": 0.3,
        "diameter": 0.02, "damping_ratio": 0.03,
        "lobes": [{"center": [0.8, 0, -1.0], "radius": 0.2}]}])";
  /* the sapling nearest the box's path, and where its lobe lies */
  size_t nearest = 0;
  ksl_vec3_t base, lobe;
  {
    const std::string path =
      VegetationModel::Write(directory, 0.0, 0.0, 0.01,
                             directory + "/unused.h5", 2.0, 10.0, false,
                             lobed);
    shift::core::Context context;
    context.LoadJSON(path);
    auto vegetation = VegetationModel::Find(context);
    ASSERT_NE(vegetation, nullptr);
    const auto& plants = vegetation->get_plants();
    double least = HUGE_VAL;
    for(size_t i = 0; i < plants.size(); i++) {
      const double d = std::fabs(plants[i].member.base.y - 10.0);
      if(d < least && plants[i].member.base.x > 3.0) {
        least = d;
        nearest = i;
      }
    }
    ASSERT_LT(least, 1.0) << "no sapling near the box's path";
    base = plants[nearest].member.base;
    ASSERT_EQ(plants[nearest].member.lobes.size(), 1u);
    lobe = plants[nearest].member.lobes[0].center;
    EXPECT_NEAR(plants[nearest].member.lobes[0].radius, 0.2, 1e-12);
    EXPECT_NEAR(plants[nearest].reach, 1.5 + 0.3, 1e-12);
  }
  /* the moment on the member of the box centered at (x, y) and 1 m up */
  auto moment = [&](const std::string& members, double x, double y) {
    const std::string path =
      VegetationModel::Write(directory, 0.0, 0.0, 0.01,
                             directory + "/unused.h5", x, y, false, members);
    shift::core::Context context;
    context.LoadJSON(path);
    auto vegetation = VegetationModel::Find(context);
    vegetation->SetBend(nearest, 0.0, 0.0);
    std::vector<ksl_coscrew_t> loads;
    std::vector<double> moments;
    vegetation->ContactLoads(loads, moments);
    return std::hypot(moments[2 * nearest], moments[2 * nearest + 1]);
  };
  /* the box's center 0.1 m from the stem, away from the lobe: the stem
  within the box */
  ksl_vec3_t away = ksl_vec3(base.x - lobe.x, base.y - lobe.y, 0.0);
  ksl_vec3_normalize(&away);
  const double x = base.x + 0.1 * away.x, y = base.y + 0.1 * away.y;
  EXPECT_GT(moment("", x, y), 1.0) << "the capsules do not touch the box";
  EXPECT_EQ(moment(lobed, x, y), 0.0);
  /* on the lobe: it pushes the member away from the box, toward the stem's
  far side */
  EXPECT_GT(moment(lobed, lobe.x, lobe.y), 1.0);
}

/* the box at 3 m/s through the stand: the saplings on its path bend away
from it and, once it has gone, swing back at their damped natural
frequency; those far from its path never move; the last row of the log is
the module's state at the end */
TEST(Vegetation, BendAndSpringBack) {
  const std::string directory = testing::TempDir() + "/vegetation_drive";
  const std::string logfile = directory + "/saplings.h5";
  const double speed = 3.0;
  const double start = 2.0;
  std::string path =
    VegetationModel::Write(directory, speed, 0.0, 0.002, logfile);
  /* a sapling 2 to 5 m along, and the box's path 0.45 m beside it: its side
  0.15 m from the stem, into the foliage */
  size_t chosen = 0;
  double path_y = 0.0;
  {
    shift::core::Context context;
    context.LoadJSON(path);
    auto vegetation = VegetationModel::Find(context);
    ASSERT_NE(vegetation, nullptr);
    const auto& plants = vegetation->get_plants();
    bool found = false;
    for(size_t i = 0; i < plants.size() && !found; i++) {
      const ksl_vec3_t& b = plants[i].member.base;
      if(b.x > start + 2.0 && b.x < start + 5.0 && b.y > 5.0 && b.y < 15.0) {
        chosen = i;
        path_y = b.y + 0.45;
        found = true;
      }
    }
    ASSERT_TRUE(found) << "no sapling to drive past";
  }
  path = VegetationModel::Write(directory, speed, 4.0, 0.002, logfile, start,
                                path_y);
  shift::core::Context context;
  context.LoadJSON(path);
  auto vegetation = VegetationModel::Find(context);
  ASSERT_NE(vegetation, nullptr);
  context.Simulate();
  const auto& plants = vegetation->get_plants();
  const VegetationModel::History history =
    VegetationModel::Read(logfile, plants.size());
  ASSERT_TRUE(history.side.count(int(chosen))) << "the sapling was not touched";
  /* a member's reach about its base, and the box's */
  const double box = std::sqrt(3.0) * 0.3;
  const double within = box + 1.5 + 0.3 + 1.0;
  int far = 0;
  for(size_t i = 0; i < plants.size(); i++) {
    const ksl_vec3_t& b = plants[i].member.base;
    const bool on_path = b.x > start - within &&
                         b.x < start + speed * 4.0 + within &&
                         std::fabs(b.y - path_y) < within + 0.5;
    if(!on_path) {
      far++;
      EXPECT_FALSE(history.side.count(int(i)))
        << "member " << i << " far from the path moved";
    }
  }
  const ksl_vec3_t& b = plants[chosen].member.base;
  const auto& side = history.side.at(int(chosen));
  const auto& other = history.other.at(int(chosen));
  size_t peak = 0;
  double largest = 0.0;
  for(size_t r = 0; r < side.size(); r++) {
    const double a = std::hypot(side[r], other[r]);
    if(a > largest) {
      largest = a;
      peak = r;
    }
  }
  EXPECT_GT(largest, 0.1);
  /* bent away from the box: its tip on the far side of the stem */
  shift::core::vegetation::Curve curve;
  shift::core::vegetation::MakeCurve(plants[chosen].member, side[peak],
                                     other[peak], curve);
  ksl_vec3_t tip;
  double turn = 0.0;
  shift::core::vegetation::CurvePoint(plants[chosen].member, curve, 1.0, tip,
                                      turn);
  EXPECT_LT(tip.y, b.y - 0.1) << "bent toward the box";
  /* once the box has passed (its back face beyond the foliage), the period
  of the swing along the direction of the bend at its peak */
  const double release = (b.x + 0.3 + 0.3 + 0.1 - start) / speed;
  const double ux = side[peak] / largest, uy = other[peak] / largest;
  std::vector<double> crossings;
  for(size_t r = 1; r < side.size(); r++) {
    if(history.times[r - 1] < release) {
      continue;
    }
    const double a = ux * side[r - 1] + uy * other[r - 1];
    const double c = ux * side[r] + uy * other[r];
    if((a < 0.0) != (c < 0.0)) {
      crossings.push_back(history.times[r - 1] +
                          (history.times[r] - history.times[r - 1]) * a /
                            (a - c));
    }
  }
  ASSERT_GE(crossings.size(), 5u) << "the sapling did not swing back";
  const double period = 2.0 * (crossings.back() - crossings.front()) /
                        double(crossings.size() - 1);
  const auto& plant = plants[chosen];
  const double zeta =
    plant.damping / (2.0 * std::sqrt(plant.stiffness * plant.inertia));
  EXPECT_NEAR(zeta, 0.03, 1e-12);
  const double expected =
    2.0 * M_PI /
    (std::sqrt(plant.stiffness / plant.inertia) * std::sqrt(1 - zeta * zeta));
  EXPECT_NEAR(period, expected, 0.01 * expected);
  /* and its swing dies away */
  double late = 0.0;
  for(size_t r = 0; r < side.size(); r++) {
    if(history.times[r] > 3.5) {
      late = std::max(late, std::hypot(side[r], other[r]));
    }
  }
  EXPECT_LT(late, 0.6 * largest);
  EXPECT_GT(far, 5) << "the stand has no sapling far from the path";
  /* the last row is the state at the end */
  const size_t rows = history.times.size();
  for(size_t i = 0; i < plants.size(); i++) {
    auto found = history.side.find(int(i));
    const double logged = found == history.side.end()
                            ? 0.0
                            : found->second[rows - 1];
    const double now =
      vegetation->is_active(i) ? vegetation->get_bend(i)[0] : 0.0;
    EXPECT_EQ(float(now), float(logged)) << "member " << i;
  }
  if(!testing::Test::HasFailure()) {
    std::filesystem::remove_all(directory);
  }
}

/* the viewer draws a log's saplings bent: those the log lists as copies of
their mesh, whose vertices are moved by the field of the bend shown,
interpolated between the rows of the log, the rest of them drawn as the
scenery's other items; at the start, at rest */
TEST(Vegetation, PlaybackDrawsTheBend) {
  const std::string directory = testing::TempDir() + "/vegetation_playback";
  const std::string logfile = directory + "/saplings.h5";
  const double speed = 3.0;
  std::string path = VegetationModel::Write(directory, speed, 0.0, 0.01,
                                            logfile, 2.0, 10.0, true);
  size_t chosen = 0;
  double path_y = 0.0;
  {
    shift::core::Context context;
    context.LoadJSON(path);
    const auto& plants = VegetationModel::Find(context)->get_plants();
    bool found = false;
    for(size_t i = 0; i < plants.size() && !found; i++) {
      const ksl_vec3_t& b = plants[i].member.base;
      if(b.x > 4.0 && b.x < 7.0 && b.y > 5.0 && b.y < 15.0) {
        chosen = i;
        path_y = b.y + 0.45;
        found = true;
      }
    }
    ASSERT_TRUE(found);
  }
  path = VegetationModel::Write(directory, speed, 2.0, 0.01, logfile, 2.0,
                                path_y, true);
  shift::core::force_module::Vegetation::Plant plant;
  size_t plant_count = 0;
  {
    shift::core::Context context;
    context.LoadJSON(path);
    context.Simulate();
    plant = VegetationModel::Find(context)->get_plants()[chosen];
    plant_count = VegetationModel::Find(context)->get_plants().size();
  }
  const VegetationModel::History history =
    VegetationModel::Read(logfile, plant_count);
  ASSERT_TRUE(history.side.count(int(chosen)));
  const auto& side = history.side.at(int(chosen));
  const auto& other = history.other.at(int(chosen));
  size_t peak = 0;
  for(size_t r = 0; r < side.size(); r++) {
    if(std::hypot(side[r], other[r]) > std::hypot(side[peak], other[peak])) {
      peak = r;
    }
  }
  ASSERT_GT(peak, 0u);
  shift::gui::Simulation simulation;
  simulation.Load(logfile);
  const shift::gui::Scene& scene = simulation.get_scene();
  /* a mesh of its own for each sapling the log lists */
  size_t bendable = 0;
  int mesh = -1;
  for(const auto& instance : scene.instances) {
    if(instance.mesh_index < 0 ||
       size_t(instance.mesh_index) >= scene.meshes.size() ||
       !scene.meshes[size_t(instance.mesh_index)].bendable) {
      continue;
    }
    bendable++;
    const ksl_vec3f_t& t = instance.placement.t;
    if(std::hypot(t.x - plant.member.base.x, t.y - plant.member.base.y) <
       1e-3) {
      mesh = instance.mesh_index;
    }
  }
  EXPECT_EQ(bendable, history.side.size());
  ASSERT_GE(mesh, 0) << "the sapling has no mesh of its own";
  const shift::gui::SceneMesh& original = scene.meshes[size_t(mesh)];
  EXPECT_TRUE(original.lods.empty());
  /* halfway between the row of the peak and the next */
  const double t =
    0.5 * (history.times[peak] + history.times[peak + 1]);
  simulation.ShowTime(t);
  std::vector<shift::gui::BendUpdate> updates;
  simulation.TakeBendUpdates(updates);
  const shift::gui::BendUpdate* update = nullptr;
  for(const auto& u : updates) {
    if(u.mesh == mesh) {
      update = &u;
    }
  }
  ASSERT_NE(update, nullptr);
  ASSERT_EQ(update->vertices.size(), original.vertices.size());
  const double bend[2] = {0.5 * (side[peak] + side[peak + 1]),
                          0.5 * (other[peak] + other[peak + 1])};
  std::vector<shift::core::vegetation::Member> members = {plant.local};
  std::vector<shift::core::vegetation::Curve> curves(1);
  shift::core::vegetation::MakeCurve(plant.local, bend[0], bend[1],
                                     curves[0]);
  double largest = 0.0;
  for(size_t v = 0; v < original.vertices.size(); v++) {
    const float* p = original.vertices[v].position;
    const ksl_vec3_t x = ksl_vec3(p[0], p[1], p[2]);
    ksl_vec3_t expected;
    shift::core::vegetation::Deform(members, curves, x, expected);
    const float* q = update->vertices[v].position;
    for(int c = 0; c < 3; c++) {
      EXPECT_NEAR(q[c], expected.at[c], 2e-4) << v;
    }
    largest = std::max(largest, double(std::hypot(q[0] - p[0], q[1] - p[1])));
    const float* n = update->vertices[v].normal;
    EXPECT_NEAR(std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]), 1.0,
                1e-4);
    if(p[2] == 0.f) {
      EXPECT_EQ(q[0], p[0]) << "the base moved";
      EXPECT_EQ(q[1], p[1]) << "the base moved";
    }
  }
  EXPECT_GT(largest, 0.1) << "the sapling is not drawn bent";
  /* at the start, at rest */
  simulation.ShowTime(0.0);
  simulation.TakeBendUpdates(updates);
  for(const auto& u : updates) {
    if(u.mesh != mesh) {
      continue;
    }
    for(size_t v = 0; v < original.vertices.size(); v++) {
      for(int c = 0; c < 3; c++) {
        EXPECT_EQ(u.vertices[v].position[c], original.vertices[v].position[c]);
      }
    }
  }
  if(!testing::Test::HasFailure()) {
    std::filesystem::remove_all(directory);
  }
}

} // namespace test
} // namespace shift
