/* SPH water bounded by a terrain (force_module::SphFluid's terrain,
sph::AddSurfaceMarkers, sph::RemoveUnderSurface): the markers under a steep
bank reach as deep as those under the foot of the bank, the fill under the
surface is left out, and water in a pool of a basic terrain stays in it, at
rest; the domain of the liquid is the terrain's box, over ground with no
markers under it too. */

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <tiffio.h>

#include "shift/core/context.h"
#include "shift/core/force_module/sph_fluid.h"
#include "shift/core/sph/surface_markers.h"
#include "shift/core/terrain/base.h"

namespace shift {
namespace test {

class SphFluidTerrainTest : public ::testing::Test {
protected:
  static shift::core::sph::Material Water() {
    shift::core::sph::Material water;
    water.fluid = true;
    water.density = 1000.0f;
    water.viscosity = 0.001f;
    return water;
  }

  /* the pool of the terrain below: a floor 0.06 deep (z down) within 0.1 of
  (0.2, 0.2) along x and y, banks of 45 degrees up to the ground, z = 0,
  0.16 from the middle */
  static double PoolZ(double x, double y) {
    const double r = std::max(std::abs(x - 0.2), std::abs(y - 0.2));
    return std::min(0.06, std::max(0.0, 0.06 - (r - 0.1)));
  }

  /* the pool as a float TIFF of 41 by 41 samples 0.01 apart, x fastest */
  static void WritePool(const std::string& path) {
    TIFF* tiff = TIFFOpen(path.c_str(), "w");
    ASSERT_NE(tiff, nullptr);
    const int n = 41;
    TIFFSetField(tiff, TIFFTAG_IMAGEWIDTH, n);
    TIFFSetField(tiff, TIFFTAG_IMAGELENGTH, n);
    TIFFSetField(tiff, TIFFTAG_SAMPLESPERPIXEL, 1);
    TIFFSetField(tiff, TIFFTAG_BITSPERSAMPLE, 32);
    TIFFSetField(tiff, TIFFTAG_SAMPLEFORMAT, SAMPLEFORMAT_IEEEFP);
    TIFFSetField(tiff, TIFFTAG_PHOTOMETRIC, PHOTOMETRIC_MINISBLACK);
    TIFFSetField(tiff, TIFFTAG_PLANARCONFIG, PLANARCONFIG_CONTIG);
    TIFFSetField(tiff, TIFFTAG_ROWSPERSTRIP, 1);
    for(int r = 0; r < n; r++) {
      std::vector<float> row(n);
      for(int c = 0; c < n; c++) {
        row[c] = static_cast<float>(PoolZ(0.01 * c, 0.01 * r));
      }
      TIFFWriteScanline(tiff, row.data(), r, 0);
    }
    TIFFClose(tiff);
  }

  /* a model of the pool, a basic terrain, and the water filled 4 cm deep
  in a box over all of it, on the CPU at 1 cm; a block on a slide, so that
  there is something to integrate */
  static void LoadPool(shift::core::Context& context, double time_span) {
    const std::string dir = testing::TempDir();
    WritePool(dir + "/sph_pool.tiff");
    const std::string path = dir + "/sph_pool.json";
    std::ostringstream model;
    model << R"({
  "model_parameters": {
    "version": "0.2",
    "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
              "time": "seconds"},
    "gravity": [0.0, 0.0, 9.81],
    "include_directories": [")" << dir << R"("],
    "solvers": [{"type": "rnca"}],
    "integrators": [{"type": "ode113", "time_span": )" << time_span << R"(,
                     "time_step": 0.01, "hmax": 0.005}]
  },
  "terrain": [{"type": "basic", "name": "pool", "filename": "sph_pool.tiff",
               "x_scale": 0.01, "y_scale": 0.01, "z_scale": 1.0}],
  "assemblies": [{"name": "a",
    "bodies": [{"name": "block", "center_of_mass": [0, 0, 0],
                "inertia": {"mass": 1.0, "Ixx": 1, "Iyy": 1, "Izz": 1,
                            "Ixy": 0, "Iyz": 0, "Izx": 0}}],
    "joints": [{"name": "slide", "type": "prismatic",
                "parent": [["fixed"], "origin"],
                "child": [["block"], "origin"], "axis": [1, 0, 0]}],
    "force_modules": [{"type": "sph_fluid", "name": "water", "device": "cpu",
      "spacing": 0.01, "sound_speed": 10,
      "materials": [{"name": "water", "density": 1000, "viscosity": 0.001,
                     "absorption": [0.45, 0.35, 1.5]}],
      "fill": [{"material": "water", "min": [0, 0, 0.02],
                "max": [0.4, 0.4, 0.06]}],
      "terrain": [{"terrain": "pool", "x": [0, 0.4], "y": [0, 0.4],
                   "top": 0.01}]}]
  }]
})";
    {
      std::ofstream file(path);
      file << model.str();
    }
    try {
      context.LoadJSON(path);
    } catch(...) {
      std::remove(path.c_str());
      std::remove((dir + "/sph_pool.tiff").c_str());
      throw;
    }
    std::remove(path.c_str());
    std::remove((dir + "/sph_pool.tiff").c_str());
  }

  static shift::core::force_module::SphFluid* GetWater(
    shift::core::Context& context) {
    for(auto module : context.get_active_force_modules()) {
      if(auto fluid =
           dynamic_cast<shift::core::force_module::SphFluid*>(module)) {
        return fluid;
      }
    }
    return nullptr;
  }
};

/* a cliff 10 spacings high: the columns on its top reach 3 layers under its
foot (13 markers), those further away 3 layers under their own surface, and
none stand above top */
TEST_F(SphFluidTerrainTest, MarkersCloseASteepBank) {
  const double s = 0.01;
  const shift::core::sph::SurfaceZ cliff = [](double x, double) {
    return x < 0.0 ? 0.0 : 0.1;
  };
  shift::core::sph::State state;
  const size_t count = shift::core::sph::AddSurfaceMarkers(
    cliff, {-0.1, 0.1}, {0.0, 0.01}, NAN, s, 3, Water(), state);
  ASSERT_EQ(count, state.size());
  /* per column of x, the number of markers and the deepest */
  std::vector<int> markers(20, 0);
  std::vector<double> deepest(20, -1.0);
  for(size_t k = 0; k < state.size(); k++) {
    EXPECT_TRUE(state.kind[k] & shift::core::sph::State::kMarker);
    const int i = static_cast<int>(std::floor((state.position[k][0] + 0.1) / s));
    ASSERT_GE(i, 0);
    ASSERT_LT(i, 20);
    markers[i]++;
    deepest[i] = std::max(deepest[i], double(state.position[k][2]));
  }
  /* the columns within 3 of the cliff's top edge reach under its foot */
  for(int i = 7; i < 10; i++) {
    EXPECT_EQ(markers[i], 13) << i;
    EXPECT_NEAR(deepest[i], 0.1 + 2.5 * s, 1e-6) << i;
  }
  for(int i = 0; i < 7; i++) {
    EXPECT_EQ(markers[i], 3) << i;
  }
  for(int i = 10; i < 20; i++) {
    EXPECT_EQ(markers[i], 3) << i;
    EXPECT_NEAR(deepest[i], 0.1 + 2.5 * s, 1e-6) << i;
  }
  /* with top between the two levels, only the foot's columns */
  shift::core::sph::State low;
  EXPECT_EQ(shift::core::sph::AddSurfaceMarkers(cliff, {-0.1, 0.1},
                                                {0.0, 0.01}, 0.05, s, 3,
                                                Water(), low),
            30u);
}

/* the particles of a box under a slope are left out, those half a spacing
above it or more kept, in order, renumbered */
TEST_F(SphFluidTerrainTest, FillUnderTheSurfaceIsLeftOut) {
  shift::core::sph::Settings settings;
  settings.spacing = 0.01f;
  settings.sound_speed = 10.0f;
  shift::core::sph::State state;
  state.AddLiquidBox({0.0, 0.0, -0.1}, {0.1, 0.02, 0.0}, 0, Water(), settings);
  ASSERT_EQ(state.size(), 200u);
  const shift::core::sph::SurfaceZ slope = [](double x, double) {
    return -x; // rising along x, 45 degrees
  };
  const size_t removed = shift::core::sph::RemoveUnderSurface(
    slope, {0.0, 0.1}, {0.0, 0.02}, 0.01, state);
  EXPECT_EQ(removed + state.size(), 200u);
  EXPECT_GT(removed, 0u);
  size_t expected = 0;
  for(int i = 0; i < 10; i++) {
    for(int k = 0; k < 10; k++) {
      const double x = (i + 0.5) * 0.01, z = -0.1 + (k + 0.5) * 0.01;
      if(z <= -x - 0.005) {
        expected++;
      }
    }
  }
  EXPECT_EQ(state.size(), 2 * expected);
  for(size_t k = 0; k < state.size(); k++) {
    EXPECT_EQ(state.id[k], k);
    EXPECT_LE(state.position[k][2], -state.position[k][0] - 0.005f + 1e-6f);
  }
}

/* water 4 cm deep in the pool of a basic terrain, filled from a box over
all of it: only the water above the pool's floor and banks is kept, the
banks have markers up to top and the ground around has none, and after
0.05 s the water is still in the pool and at rest (its centre has not
moved by more than a millimetre, nor any particle gone through the bed) */
TEST_F(SphFluidTerrainTest, WaterStaysInAPool) {
  shift::core::Context context;
  LoadPool(context, 0.05);
  shift::core::force_module::SphFluid* water = GetWater(context);
  ASSERT_NE(water, nullptr);
  ASSERT_EQ(water->get_absorption().size(), 1u);
  ASSERT_EQ(water->get_absorption()[0].size(), 3u);
  EXPECT_DOUBLE_EQ(water->get_absorption()[0][2], 1.5);
  const shift::core::sph::State initial = water->get_initial_particles();
  ASSERT_GT(initial.size(), 0u);
  ASSERT_EQ(context.get_active_terrain().size(), 1u);
  const shift::core::terrain::Base* pool = context.get_active_terrain()[0];
  /* the surface of the terrain, the bicubic surface through the samples of
  the pool */
  auto surface_z = [pool](double x, double y) {
    const ksl_vec3_t point = {{x, y, 0.0}};
    ksl_vec3_t surface, normal;
    EXPECT_TRUE(pool->Query(point, surface, normal));
    return surface.z;
  };
  EXPECT_NEAR(surface_z(0.2, 0.2), 0.06, 1e-6);
  EXPECT_NEAR(surface_z(0.02, 0.2), 0.0, 1e-6);
  size_t expected = 0;
  for(int j = 0; j < 40; j++) {
    for(int i = 0; i < 40; i++) {
      for(int k = 0; k < 4; k++) {
        const double x = (i + 0.5) * 0.01, y = (j + 0.5) * 0.01,
                     z = 0.02 + (k + 0.5) * 0.01;
        if(z <= surface_z(x, y) - 0.005) {
          expected++;
        }
      }
    }
  }
  EXPECT_EQ(initial.size(), expected);
  for(const auto& p : water->get_terrain_markers()) {
    EXPECT_GE(p[2], 0.01 + 0.5 * 0.01 - 1e-6);
  }
  EXPECT_GT(water->get_terrain_markers().size(), 40u * 40u);
  double z0 = 0.0, mass0 = 0.0;
  for(size_t k = 0; k < initial.size(); k++) {
    z0 += initial.position[k][3] * initial.position[k][2];
    mass0 += initial.position[k][3];
  }
  z0 /= mass0;
  context.Simulate();
  EXPECT_GT(water->get_time(), 0.049);
  shift::core::sph::State state;
  water->GetParticles(state);
  double z = 0.0, mass = 0.0;
  size_t particles = 0, under = 0;
  for(size_t k = 0; k < state.size(); k++) {
    if(state.kind[k] & shift::core::sph::State::kMarker) {
      continue;
    }
    particles++;
    const auto& p = state.position[k];
    z += p[3] * p[2];
    mass += p[3];
    if(p[2] > surface_z(p[0], p[1]) + 1e-3) {
      under++;
    }
  }
  EXPECT_EQ(particles, initial.size());
  EXPECT_EQ(under, 0u);
  EXPECT_NEAR(z / mass, z0, 1e-3);
}

/* the domain, out of which a particle is lost (get_lost_particles), is the
terrain's box: over the pool's rim, ground above top with no markers under
it (the markers stop 4 cm inside the box), a particle stays in the domain,
and one past the box's side is out of it. The domain was the markers' box
alone, and a vehicle that carried water out of a ford up a track over the
ground above top lost it at the last marker */
TEST_F(SphFluidTerrainTest, DomainIsTheBoxOverGroundWithoutMarkers) {
  shift::core::Context context;
  LoadPool(context, 0.01);
  shift::core::force_module::SphFluid* water = GetWater(context);
  ASSERT_NE(water, nullptr);
  std::array<float, 5> domain;
  ASSERT_TRUE(water->get_domain(domain));
  float lowest = 1.0f, highest = 0.0f;
  for(const auto& p : water->get_terrain_markers()) {
    lowest = std::min(lowest, float(p[0]));
    highest = std::max(highest, float(p[0]));
  }
  std::printf("markers x %g to %g; domain x %g to %g, y %g to %g\n", lowest,
              highest, domain[0], domain[1], domain[2], domain[3]);
  /* the rim has no markers */
  EXPECT_GT(lowest, 0.03f);
  EXPECT_LT(highest, 0.37f);
  EXPECT_FLOAT_EQ(domain[0], 0.0f);
  EXPECT_FLOAT_EQ(domain[1], 0.4f);
  EXPECT_FLOAT_EQ(domain[2], 0.0f);
  EXPECT_FLOAT_EQ(domain[3], 0.4f);
  /* a particle on the rim, just above the ground (z = 0) */
  for(const float x : {0.01f, 0.39f}) {
    EXPECT_FALSE(shift::core::force_module::SphFluid::IsOutOfDomain(
      domain, x, 0.2f, -0.005f))
      << x;
    EXPECT_FALSE(shift::core::force_module::SphFluid::IsOutOfDomain(
      domain, 0.2f, x, -0.005f))
      << x;
  }
  /* one past the box's sides */
  for(const float x : {-0.01f, 0.41f}) {
    EXPECT_TRUE(shift::core::force_module::SphFluid::IsOutOfDomain(
      domain, x, 0.2f, -0.005f))
      << x;
    EXPECT_TRUE(shift::core::force_module::SphFluid::IsOutOfDomain(
      domain, 0.2f, x, -0.005f))
      << x;
  }
}

} // namespace test
} // namespace shift
