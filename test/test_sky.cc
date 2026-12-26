/* the viewer's sky (shift/gui/environment.h): the equirectangular map of
directions, the clear sky of Preetham et al., the color of sunlight through
the air, and a sky from an OpenEXR image */

#include <cmath>
#include <cstdio>
#include <string>

#include <gtest/gtest.h>

#ifdef SHIFT_HAVE_OPENEXR
#include <ImfArray.h>
#include <ImfRgbaFile.h>
#endif

#include "ksl/vec3.h"
#include "shift/gui/environment.h"

/* the length of v */
static float Length(const ksl_vec3f_t& v) { return ksl_vec3f_l2norm(&v); }

/* the length of a - b */
static float Distance(const ksl_vec3f_t& a, const ksl_vec3f_t& b) {
  ksl_vec3f_t d;
  ksl_subtract_vvf(&a, &b, &d);
  return ksl_vec3f_l2norm(&d);
}

/* a direction above the horizon at azimuth (from +x toward +y) and
elevation, radians; z is down */
static ksl_vec3f_t Direction(float azimuth, float elevation) {
  return ksl_vec3f(std::cos(elevation) * std::cos(azimuth),
                   std::cos(elevation) * std::sin(azimuth),
                   -std::sin(elevation));
}

/* u from azimuth -pi to pi, v from the zenith to the nadir, and back */
TEST(Sky, EquirectangularMap) {
  float u, v;
  shift::gui::EquirectCoordinates(ksl_vec3f(0.f, 0.f, -1.f), u, v);
  EXPECT_NEAR(v, 0.f, 1e-6f);
  shift::gui::EquirectCoordinates(ksl_vec3f(1.f, 0.f, 0.f), u, v);
  EXPECT_NEAR(u, 0.5f, 1e-6f);
  EXPECT_NEAR(v, 0.5f, 1e-6f);
  shift::gui::EquirectCoordinates(ksl_vec3f(0.f, 1.f, 0.f), u, v);
  EXPECT_NEAR(u, 0.75f, 1e-6f);
  for(float a : {-2.5f, -0.3f, 0.f, 1.2f, 3.f}) {
    for(float e : {-1.2f, -0.2f, 0.f, 0.4f, 1.4f}) {
      const ksl_vec3f_t d = Direction(a, e);
      shift::gui::EquirectCoordinates(d, u, v);
      const ksl_vec3f_t back = shift::gui::EquirectDirection(u, v);
      EXPECT_NEAR(Distance(back, d), 0.f, 1e-5f) << a << " " << e;
    }
  }
}

/* the clear sky is brightest about the sun, darkest away from it, and
bluer overhead than at the horizon; scaled so that the default sun's zenith
is about the default gradient sky's */
TEST(Sky, Preetham) {
  const shift::gui::SceneEnvironment defaults;
  const ksl_vec3f_t sun = defaults.sun_direction;
  const ksl_vec3f_t zenith =
    shift::gui::PreethamRadiance(ksl_vec3f(0.f, 0.f, -1.f), sun, 3.f);
  const float scale = Length(zenith) / Length(defaults.zenith);
  EXPECT_GT(scale, 0.7f);
  EXPECT_LT(scale, 1.4f);
  const float sun_azimuth = std::atan2(sun.y, sun.x);
  const ksl_vec3f_t near_sun =
    shift::gui::PreethamRadiance(Direction(sun_azimuth, 0.85f), sun, 3.f);
  const ksl_vec3f_t opposite = shift::gui::PreethamRadiance(
    Direction(sun_azimuth + float(M_PI), 0.85f), sun, 3.f);
  EXPECT_GT(Length(near_sun), 2.f * Length(opposite));
  const ksl_vec3f_t horizon =
    shift::gui::PreethamRadiance(Direction(sun_azimuth + 1.5f, 0.02f), sun,
                                 3.f);
  EXPECT_GT(zenith.z / zenith.x, horizon.z / horizon.x);
  /* hazier: a brighter, whiter horizon */
  const ksl_vec3f_t hazy =
    shift::gui::PreethamRadiance(Direction(sun_azimuth + 1.5f, 0.02f), sun,
                                 8.f);
  EXPECT_LT(hazy.z / hazy.x, horizon.z / horizon.x);
}

/* sunlight reddens as the sun sets and as the haze thickens */
TEST(Sky, SunlightColor) {
  auto redness = [](const ksl_vec3f_t& c) { return c.x / c.z; };
  const ksl_vec3f_t high = shift::gui::SunlightColor(Direction(0.f, 1.4f), 3.f);
  const ksl_vec3f_t low = shift::gui::SunlightColor(Direction(0.f, 0.05f), 3.f);
  EXPECT_GT(redness(low), 1.5f * redness(high));
  EXPECT_LT(Length(low), Length(high));
  const ksl_vec3f_t hazy = shift::gui::SunlightColor(Direction(0.f, 0.3f), 8.f);
  const ksl_vec3f_t clear = shift::gui::SunlightColor(Direction(0.f, 0.3f), 2.f);
  EXPECT_GT(redness(hazy), redness(clear));
}

#ifdef SHIFT_HAVE_OPENEXR
/* an image of a bright sky above the horizon, a dark ground below it and a
red quarter about +y; turned by the rotation */
TEST(Sky, OpenExrImage) {
  const int width = 64, height = 32;
  Imf::Array2D<Imf::Rgba> pixels(height, width);
  for(int j = 0; j < height; j++) {
    for(int i = 0; i < width; i++) {
      const float u = (i + 0.5f) / width;
      const bool sky = j < height / 2;
      const bool red = u > 0.625f && u < 0.875f; // azimuth 45 to 135 deg
      pixels[j][i] = sky ? (red ? Imf::Rgba(4.f, 0.f, 0.f, 1.f)
                                : Imf::Rgba(1.f, 2.f, 3.f, 1.f))
                         : Imf::Rgba(0.1f, 0.1f, 0.1f, 1.f);
    }
  }
  const std::string path = testing::TempDir() + "/sky_test.exr";
  {
    Imf::RgbaOutputFile file(path.c_str(), width, height, Imf::WRITE_RGBA);
    file.setFrameBuffer(&pixels[0][0], 1, width);
    file.writePixels(height);
  }
  shift::gui::SkyMap map;
  std::string error;
  ASSERT_TRUE(shift::gui::LoadSkyImage(path, 0.f, map, error)) << error;
  EXPECT_EQ(map.width, shift::gui::EnvironmentTables::kRadianceWidth);
  const ksl_vec3f_t up = map.Sample(Direction(0.f, 0.6f));
  EXPECT_NEAR(up.x, 1.f, 0.01f);
  EXPECT_NEAR(up.z, 3.f, 0.01f);
  EXPECT_NEAR(map.Sample(Direction(1.57f, 0.6f)).x, 4.f, 0.01f);
  EXPECT_NEAR(map.Sample(Direction(0.f, -0.6f)).x, 0.1f, 0.01f);
  /* turned 90 degrees: the red quarter about +y moves to about -x */
  ASSERT_TRUE(shift::gui::LoadSkyImage(path, float(M_PI / 2), map, error));
  EXPECT_NEAR(map.Sample(Direction(float(M_PI), 0.6f)).x, 4.f, 0.01f);
  EXPECT_NEAR(map.Sample(Direction(1.57f, 0.6f)).x, 1.f, 0.01f);
  /* a file that is not an image */
  {
    std::FILE* f = std::fopen(path.c_str(), "w");
    std::fputs("not an image", f);
    std::fclose(f);
  }
  EXPECT_FALSE(shift::gui::LoadSkyImage(path, 0.f, map, error));
  EXPECT_FALSE(error.empty());
  std::remove(path.c_str());
}
#endif

/* an angle in degrees, in radians */
static float Radians(float degrees) {
  return degrees * float(M_PI) / 180.f;
}

TEST(Sky, TwilightDarkensThePhysicalSky) {
  // the sun high: the model of Preetham et al. as it is
  EXPECT_EQ(shift::gui::TwilightShare(Direction(0.f, Radians(30.f))), 1.f);
  EXPECT_EQ(shift::gui::TwilightShare(Direction(0.f, Radians(2.f))), 1.f);
  // below 1.15 degrees the measured illuminance of the twilight over its
  // own at 1.15 degrees (665 lux): 430 lux at sunset, 1.35 lux 6 degrees
  // below the horizon, 0.002 lux from 18 degrees on
  const float at_clamp = std::pow(
    10.f, std::log10(430.6f) +
            (1.146f / 3.f) * (std::log10(1345.5f) - std::log10(430.6f)));
  EXPECT_NEAR(shift::gui::TwilightShare(Direction(0.f, Radians(0.f))),
              430.6f / at_clamp, 1e-3f);
  EXPECT_NEAR(shift::gui::TwilightShare(Direction(0.f, Radians(-6.f))),
              1.3455f / at_clamp, 1e-5f);
  EXPECT_NEAR(shift::gui::TwilightShare(Direction(0.f, Radians(-18.f))),
              0.002f / at_clamp, 1e-7f);
  EXPECT_EQ(shift::gui::TwilightShare(Direction(0.f, Radians(-40.f))),
            shift::gui::TwilightShare(Direction(0.f, Radians(-18.f))));
  // falling all the way
  float last = 2.f;
  for(float elevation = 1.1f; elevation > -20.f; elevation -= 0.5f) {
    const float share = shift::gui::TwilightShare(Direction(0.f, Radians(elevation)));
    EXPECT_LE(share, last) << elevation;
    last = share;
  }
}

TEST(Sky, AtNightThePhysicalSkyMapIsDark) {
  shift::gui::SceneEnvironment day, night;
  day.sky_type = night.sky_type = shift::gui::SceneEnvironment::kPhysical;
  day.sun_direction = Direction(0.f, Radians(1.2f));
  night.sun_direction = Direction(0.f, Radians(-12.f));
  const auto bright = shift::gui::BuildSkyMap(day, nullptr);
  const auto dark = shift::gui::BuildSkyMap(night, nullptr);
  const size_t zenith = bright.width / 2;
  EXPECT_LT(Length(dark.texels[zenith]),
            1e-3f * Length(bright.texels[zenith]));
}

/* the illuminance (lux) a sky map gives a horizontal surface, a white, matte
surface's shade over pi in the units of the default white_lux */
static double HorizontalLux(const shift::gui::SkyMap& map) {
  double sum = 0.0;
  for(int j = 0; j < map.height / 2; j++) {
    const double polar = (j + 0.5) * M_PI / map.height;
    const double weight = std::cos(polar) * std::sin(polar) *
                          (2.0 * M_PI / map.width) * (M_PI / map.height);
    for(int i = 0; i < map.width; i++) {
      const ksl_vec3f_t& t = map.texels[static_cast<size_t>(j) * map.width + i];
      sum += weight * (0.2126 * t.x + 0.7152 * t.y + 0.0722 * t.z);
    }
  }
  return sum / M_PI * shift::core::environment::Environment::kWhiteLux;
}

TEST(Sky, TheTwilightSkyGivesTheMeasuredIlluminance) {
  // from 6 degrees below the horizon on, the light of the sky on the ground
  // is the illuminance measured at the sun's elevation: 1.35 lux at 6
  // degrees, 0.053 lux at 12 (Koomen et al., 1952, and the fall after it)
  for(const auto& [elevation, lux] :
      {std::pair{-6.f, 1.3455}, std::pair{-12.f, 0.05252},
       std::pair{-18.f, 0.002}}) {
    shift::gui::SceneEnvironment e;
    e.sky_type = shift::gui::SceneEnvironment::kPhysical;
    e.sun_direction = Direction(0.f, Radians(elevation));
    EXPECT_NEAR(HorizontalLux(shift::gui::BuildSkyMap(e, nullptr)) / lux, 1.0,
                0.01)
      << elevation;
  }
}
