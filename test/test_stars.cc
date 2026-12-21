/* the stars of the environment (shift::core::environment::Stars): read from
a table of the HYG database, placed in space and seen from an observer */

#include <cmath>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <json/json.h>

#include "shift/core/environment/environment.h"
#include "shift/core/environment/stars.h"
#include "shift/core/exception.h"

/* four rows of the HYG database (v4.0), its columns as it gives them */
static const char* kCatalog =
  R"("id","hip","hd","hr","gl","bf","proper","ra","dec","dist","pmra","pmdec","rv","mag","absmag","spect","ci","x","y","z","vx","vy","vz"
0,,,,"","",Sol,0.0,0.0,0.0,0.0,0.0,0.0,-26.7,4.85,G2V,0.656,0.000005,0.0,0.0,0.0,0.0,0.0
32263,32349,48915,2491,"Gl 244A","9Alp CMa",Sirius,6.752481,-16.716116,2.6371,-546.01,-1223.08,-9.4,-1.44,1.454,A0m...,0.009,-0.494323,2.476731,-0.758485,0.00000953,-0.00001207,-0.00001221
71456,71683,128620,5459,"Gl 559A","Alp1Cen",Rigil Kentaurus,14.660765,-60.833976,1.3248,-3678.19,481.84,-26.2,-0.01,4.379,G2V,0.71,-0.495203,-0.414084,-1.156625,-0.00000722,0.00002476,0.00002491
90979,91262,172167,7001,"Gl 721","3Alp Lyr",Vega,18.61564,38.783692,7.6787,201.02,287.46,-12.1,0.03,0.604,A0Vvar,-0.001,0.960565,-5.908009,4.809731,0.00000476,0.00001734,0.00000059
)";

static const double kDegree = M_PI / 180.0;

static std::vector<shift::core::environment::CatalogStar> Catalog() {
  const std::string path = testing::TempDir() + "/stars.csv";
  {
    std::ofstream file(path);
    file << kCatalog;
  }
  auto stars = shift::core::environment::ReadStarCatalog(path);
  std::remove(path.c_str());
  return stars;
}

/* the stars of the JSON of an environment's "stars" */
static shift::core::environment::Stars Parse(const std::string& json) {
  Json::Value value;
  std::string errors;
  const std::string text = R"({"stars": )" + json + "}";
  std::unique_ptr<Json::CharReader> reader(
    Json::CharReaderBuilder().newCharReader());
  EXPECT_TRUE(reader->parse(text.data(), text.data() + text.size(), &value,
                            &errors))
    << errors;
  shift::core::environment::Environment environment;
  environment.ReadJSON(value);
  environment.Check();
  return *environment.get_stars();
}

/* the unit vector toward right ascension ra and declination dec (degrees),
 * in the ICRS */
static ksl_vec3f_t Toward(double ra, double dec) {
  return ksl_vec3f(float(std::cos(dec * kDegree) * std::cos(ra * kDegree)),
                   float(std::cos(dec * kDegree) * std::sin(ra * kDegree)),
                   float(std::sin(dec * kDegree)));
}

static void ExpectNear(const ksl_vec3f_t& a, const ksl_vec3f_t& b,
                       float tolerance) {
  EXPECT_NEAR(a.x, b.x, tolerance);
  EXPECT_NEAR(a.y, b.y, tolerance);
  EXPECT_NEAR(a.z, b.z, tolerance);
}

TEST(Stars, ReadsTheHygDatabase) {
  const auto catalog = Catalog();
  ASSERT_EQ(catalog.size(), 4u);
  EXPECT_EQ(catalog[1].name, "Sirius");
  EXPECT_EQ(catalog[1].hip, 32349u);
  EXPECT_FLOAT_EQ(catalog[1].magnitude, -1.44f);
  EXPECT_FLOAT_EQ(catalog[1].color_index, 0.009f);
  EXPECT_FLOAT_EQ(catalog[2].velocity[2], 0.00002491f);
  EXPECT_EQ(catalog[0].hip, 0u);
}

/* from the Sun, as the catalog gives them, brightest first, the Sun left out */
TEST(Stars, FromTheSun) {
  const auto seen =
    shift::core::environment::SeeStars(Parse(R"({"catalog": "x"})"), Catalog());
  ASSERT_EQ(seen.size(), 3u);
  EXPECT_FLOAT_EQ(seen[0].magnitude, -1.44f);
  EXPECT_FLOAT_EQ(seen[1].magnitude, -0.01f);
  EXPECT_FLOAT_EQ(seen[2].magnitude, 0.03f);
  ExpectNear(seen[0].direction, Toward(6.752481 * 15.0, -16.716116), 1e-5f);
  ExpectNear(seen[2].direction, Toward(18.61564 * 15.0, 38.783692), 1e-5f);
  // the faintest drawn
  const auto bright = shift::core::environment::SeeStars(
    Parse(R"({"catalog": "x", "magnitude_limit": 0.0})"), Catalog());
  EXPECT_EQ(bright.size(), 2u);
}

/* halfway to Sirius it is twice as near, 5 log10(2) magnitudes brighter,
 * and the Sun, 1.3 pc away, is among the stars */
TEST(Stars, HalfwayToSirius) {
  const auto seen = shift::core::environment::SeeStars(
    Parse(R"({"catalog": "x", "observer": {"units": "pc",
              "position": [-0.2471615, 1.2383655, -0.3792425]}})"),
    Catalog());
  ASSERT_EQ(seen.size(), 4u);
  EXPECT_NEAR(seen[0].magnitude, -1.44 - 5.0 * std::log10(2.0), 1e-5);
  ExpectNear(seen[0].direction, Toward(6.752481 * 15.0, -16.716116), 1e-5f);
}

/* from Sirius, by name or number: the Sun is a star of about magnitude 2
 * opposite it, and Sirius itself is left out */
TEST(Stars, FromSirius) {
  for(const char* center : {"Sirius", "HIP 32349"}) {
    const auto seen = shift::core::environment::SeeStars(
      Parse(std::string(R"({"catalog": "x", "observer": {"center": ")") +
            center + "\"}}"),
      Catalog());
    ASSERT_EQ(seen.size(), 3u) << center;
    // the Sun, at its absolute magnitude 4.85 brought from 10 pc to 2.64
    EXPECT_NEAR(seen[2].magnitude, 4.85 + 5.0 * std::log10(0.26371), 0.1);
    ExpectNear(seen[2].direction, Toward(6.752481 * 15.0 + 180.0, 16.716116),
               1e-5f);
  }
  EXPECT_THROW(shift::core::environment::SeeStars(
                 Parse(R"({"catalog": "x", "observer": {"center": "Polaris"}})"),
                 Catalog()),
               shift::core::Exception);
}

/* a century on, the stars have moved along their velocities */
TEST(Stars, Epoch) {
  const auto seen = shift::core::environment::SeeStars(
    Parse(R"({"catalog": "x", "epoch": "J2100.0"})"), Catalog());
  const double p[3] = {-0.495203 - 0.00072200, -0.414084 + 0.0024760,
                       -1.156625 + 0.0024910};
  const double d = std::sqrt(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]);
  ExpectNear(seen[1].direction,
             ksl_vec3f(float(p[0] / d), float(p[1] / d), float(p[2] / d)),
             1e-6f);
  // from its distance from the Sun at J2000
  const double d0 = std::sqrt(0.495203 * 0.495203 + 0.414084 * 0.414084 +
                              1.156625 * 1.156625);
  EXPECT_NEAR(seen[1].magnitude, -0.01 + 5.0 * std::log10(d / d0), 1e-5);

  EXPECT_DOUBLE_EQ(shift::core::environment::JulianEpoch("2000-01-01T12:00:00"),
                   2000.0);
  EXPECT_DOUBLE_EQ(shift::core::environment::JulianEpoch("2000-01-01"),
                   2000.0 - 0.5 / 365.25);
  // 2026-12-18 is Julian day 2461392.5
  EXPECT_DOUBLE_EQ(shift::core::environment::JulianEpoch("2026-12-18"),
                   2000.0 + (2461392.5 - 2451545.0) / 365.25);
  EXPECT_DOUBLE_EQ(shift::core::environment::JulianEpoch("J1991.25"), 1991.25);
  for(const char* bad : {"", "J", "2026-12", "2026-13-01", "2026-12-18T25:00",
                         "yesterday"}) {
    EXPECT_THROW(shift::core::environment::JulianEpoch(bad),
                 shift::core::Exception)
      << bad;
  }
}

/* the galactic center and the pole of the ecliptic, in the ICRS */
TEST(Stars, Frames) {
  ksl_mat3x3_t r = shift::core::environment::FrameToIcrs("GALACTIC");
  ExpectNear(ksl_vec3f(float(r.m00), float(r.m10), float(r.m20)),
             Toward(266.40499, -28.93617), 1e-6f);
  r = shift::core::environment::FrameToIcrs("ECLIPJ2000");
  ExpectNear(ksl_vec3f(float(r.m02), float(r.m12), float(r.m22)),
             Toward(270.0, 90.0 - 23.4392911), 1e-6f);
  EXPECT_THROW(shift::core::environment::FrameToIcrs("FK4"),
               shift::core::Exception);
}

/* the orientation turns the sky: a quarter turn about z of the inertial
 * frame to the ICRS brings the ICRS's +y to the inertial frame's +x */
TEST(Stars, Orientation) {
  const double h = std::sqrt(0.5);
  const auto turned = shift::core::environment::SeeStars(
    Parse(R"({"catalog": "x", "orientation": [0, 0, )" + std::to_string(h) +
          ", " + std::to_string(h) + "]}"),
    Catalog());
  const ksl_vec3f_t d = Toward(6.752481 * 15.0, -16.716116);
  ExpectNear(turned[0].direction, ksl_vec3f(d.y, -d.x, d.z), 1e-5f);
}

/* the color of a star: of luminance 1, blue for the hot ones, red for the
 * cool ones */
TEST(Stars, Colors) {
  for(double bv : {-0.3, 0.0, 0.65, 1.5, 2.0}) {
    const ksl_vec3f_t c = shift::core::environment::StarColor(bv);
    EXPECT_NEAR(0.2126729 * c.x + 0.7151522 * c.y + 0.0721750 * c.z, 1.0,
                1e-5)
      << bv;
  }
  const ksl_vec3f_t hot = shift::core::environment::StarColor(-0.3);
  const ksl_vec3f_t sun = shift::core::environment::StarColor(0.65);
  const ksl_vec3f_t cool = shift::core::environment::StarColor(1.85);
  EXPECT_GT(hot.z, hot.x);
  EXPECT_GT(sun.x, sun.z);
  EXPECT_GT(cool.x, 2.0f * cool.z);
}
