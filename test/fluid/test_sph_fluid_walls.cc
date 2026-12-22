/* the ends of a stretch of SPH water in a river (force_module::SphFluid's
terrain walls and absorbing): sph::AddWallMarkers closes the box where the
bed runs on past it and leaves out the columns of a bank above top, and
sph::Absorbing slows the particles in a zone inside the box's sides, with
the quadratic ramp of a sponge layer. */

#include <cmath>
#include <map>
#include <utility>

#include <gtest/gtest.h>

#include "shift/core/sph/sph.h"
#include "shift/core/sph/surface_markers.h"

namespace shift {
namespace test {

TEST(SphFluidWalls, AbsorbingZoneRamp) {
  shift::core::sph::Settings settings;
  settings.absorbing_box = {0.0f, 1.0f, 0.0f, 2.0f};
  settings.absorbing_width = 0.2f;
  settings.absorbing_rate = 10.0f;
  const float dt = 1e-3f;
  /* inside the zone's inner edge, untouched */
  EXPECT_FLOAT_EQ(shift::core::sph::Absorbing(settings, 0.5f, 1.0f, dt), 1.0f);
  EXPECT_FLOAT_EQ(shift::core::sph::Absorbing(settings, 0.5f, 1.8f, dt),
                  1.0f);
  /* halfway in, a quarter of the greatest rate */
  EXPECT_NEAR(shift::core::sph::Absorbing(settings, 0.5f, 1.9f, dt),
              std::exp(-10.0 * 0.25 * dt), 1e-6);
  EXPECT_NEAR(shift::core::sph::Absorbing(settings, 0.05f, 1.0f, dt),
              std::exp(-10.0 * 0.5625 * dt), 1e-6);
  /* at the side and beyond it, the greatest rate */
  EXPECT_NEAR(shift::core::sph::Absorbing(settings, 0.5f, 2.0f, dt),
              std::exp(-10.0 * dt), 1e-6);
  EXPECT_NEAR(shift::core::sph::Absorbing(settings, 0.5f, 2.3f, dt),
              std::exp(-10.0 * dt), 1e-6);
  /* no zone */
  settings.absorbing_width = 0.0f;
  EXPECT_FLOAT_EQ(shift::core::sph::Absorbing(settings, 0.5f, 2.0f, dt), 1.0f);
}

/* a bed 5 cm under the water's top level, 0, that runs on past the box
x, y in [0, 0.1], except a bank 2 cm above the water for x > 0.08: the walls
are 2 layers of columns around the box, from half a spacing under top to 2
layers under the bed, and none stand on the bank or in the box */
TEST(SphFluidWalls, WallsCloseTheBox) {
  const shift::core::sph::SurfaceZ surface_z = [](double x, double) {
    return x > 0.08 ? -0.02 : 0.05;
  };
  shift::core::sph::Material water;
  water.fluid = true;
  water.density = 1000.0f;
  shift::core::sph::State state;
  const double s = 0.01;
  const size_t count = shift::core::sph::AddWallMarkers(
    surface_z, {0.0, 0.1}, {0.0, 0.1}, 0.0, s, 2, water, state);
  ASSERT_EQ(count, state.size());
  std::map<std::pair<long, long>, int> columns;
  for(size_t k = 0; k < state.size(); k++) {
    const auto& p = state.position[k];
    EXPECT_TRUE(state.kind[k] & shift::core::sph::State::kMarker);
    EXPECT_FALSE(p[0] > 0.0 && p[0] < 0.1 && p[1] > 0.0 && p[1] < 0.1);
    EXPECT_LT(p[0], 0.08);
    EXPECT_GT(p[2], 0.0);
    EXPECT_LT(p[2], 0.05 + 2 * s);
    columns[{std::lround(p[0] / s - 0.5), std::lround(p[1] / s - 0.5)}]++;
  }
  /* columns i = -2 .. 7 off the bank: 10 along each of the 2 rows at either
  end, and 2 by 10 along the side x < 0 between them */
  EXPECT_EQ(columns.size(), 2u * 2u * 10u + 2u * 10u);
  for(const auto& c : columns) {
    /* z = 0.005 to 0.065: 7 markers */
    EXPECT_EQ(c.second, 7);
  }
  EXPECT_EQ(columns.count({-1, -1}), 1u);
  EXPECT_EQ(columns.count({3, 10}), 1u);
  EXPECT_EQ(columns.count({3, 5}), 0u);
}

} // namespace test
} // namespace shift
