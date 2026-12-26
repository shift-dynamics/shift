/* the surroundings of a model as the viewer and cameras see them, at the
root of the model file: "environment" (sky, sun, fog and water) and
"surface_materials" */

#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>

#include <gtest/gtest.h>

#include "shift/config.h"
#include "shift/core/context.h"
#include "shift/core/terrain/basic.h"
#include "shift/core/environment/environment.h"
#include "shift/core/environment/surface_material.h"
#include "shift/core/exception.h"

/* a pendulum, with root holding more keys of the root of the model file,
each followed by a comma */
static void Load(shift::core::Context& context, const std::string& name,
                 const std::string& root) {
  const std::string path = testing::TempDir() + "/" + name + ".json";
  {
    std::ofstream file(path);
    file << R"({
  "model_parameters": {
    "version": "0.2",
    "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
              "time": "seconds"},
    "gravity": [0.0, 0.0, 9.81],
    "solvers": [{"type": "rnca"}],
    "integrators": [{"type": "ode113", "time_span": 0.0, "time_step": 0.01}]
  },
  )" << root << R"(
  "assemblies": [{"name": "a",
    "bodies": [{"name": "bob", "center_of_mass": [0.0, 0.0, 1.0],
                "inertia": {"mass": 1.0, "Ixx": 0.1, "Iyy": 0.1, "Izz": 0.1,
                            "Ixy": 0.0, "Iyz": 0.0, "Izx": 0.0}}],
    "joints": [{"name": "pin", "type": "revolute",
                "parent": [["fixed"], "origin"], "child": [["bob"], "origin"],
                "initial_displacement": 0.0}]}]
})";
  }
  try {
    context.LoadJSON(path);
  } catch(...) {
    std::remove(path.c_str());
    throw;
  }
  std::remove(path.c_str());
}

/* the message of the exception loading root throws, empty if none */
static std::string Error(const std::string& root) {
  try {
    shift::core::Context context;
    Load(context, "environment_error", root);
  } catch(const shift::core::Exception& e) {
    return e.what();
  }
  return "";
}

TEST(Environment, NoneGiven) {
  shift::core::Context context;
  Load(context, "environment_none", "");
  EXPECT_EQ(context.get_environment(), nullptr);
  EXPECT_TRUE(context.get_surface_materials().empty());
}

TEST(Environment, Values) {
  shift::core::Context context;
  Load(context, "environment_values", R"("environment": {
    "sky": {"type": "physical", "turbidity": 4.0},
    "sun": {"azimuth": 90.0, "elevation": 30.0},
    "fog": {"density": 0.01},
    "water": {"height": -0.5, "wave_height": 0.4, "wave_direction": 45.0}},)");
  const auto* environment = context.get_environment();
  ASSERT_NE(environment, nullptr);
  EXPECT_EQ(environment->get_sky().get_type(), "physical");
  EXPECT_EQ(environment->get_sky().get_turbidity(), 4.0);
  /* toward the sun, z down: azimuth 90 is +y */
  const ksl_vec3_t d = environment->get_sun().Direction();
  EXPECT_NEAR(d.x, 0.0, 1e-12);
  EXPECT_NEAR(d.y, std::cos(M_PI / 6.0), 1e-12);
  EXPECT_NEAR(d.z, -0.5, 1e-12);
  EXPECT_EQ(environment->get_fog().get_density(), 0.01);
  EXPECT_FALSE(environment->get_fog().has_color());
  const auto* water = environment->get_water();
  ASSERT_NE(water, nullptr);
  EXPECT_EQ(water->get_height(), -0.5);
  EXPECT_EQ(water->get_wave_height(), 0.4);
  EXPECT_EQ(water->get_wave_direction(), 45.0);
  EXPECT_EQ(water->get_wavelength(), 5.0); // the default
}

/* water only when given */
TEST(Environment, NoWater) {
  shift::core::Context context;
  Load(context, "environment_no_water",
       R"("environment": {"sky": {"type": "gradient"}},)");
  ASSERT_NE(context.get_environment(), nullptr);
  EXPECT_EQ(context.get_environment()->get_water(), nullptr);
}

TEST(Environment, Checks) {
  EXPECT_NE(Error(R"("environment": {"sky": {"type": "physical",
                                             "turbidity": 12.0}},)")
              .find("turbidity"),
            std::string::npos);
  EXPECT_NE(Error(R"("environment": {"water": {"wave_height": -1.0}},)")
              .find("wave_height"),
            std::string::npos);
  EXPECT_NE(Error(R"("environment": {"fog": {"density": -1.0}},)")
              .find("density"),
            std::string::npos);
  /* a missing sky image only changes the look */
  EXPECT_EQ(Error(R"("environment": {"sky": {"type": "hdri",
                                             "filename": "missing.exr"}},)"),
            "");
  /* so does a missing star catalog; a wrong frame, unit or epoch does not
   * load */
  EXPECT_EQ(Error(R"("environment": {"stars": {"catalog": "missing.csv"}},)"),
            "");
  EXPECT_NE(Error(R"("environment": {"stars": {"catalog": "missing.csv",
                     "observer": {"frame": "B1950"}}},)")
              .find("frame"),
            std::string::npos);
  EXPECT_NE(Error(R"("environment": {"stars": {"catalog": "missing.csv",
                     "observer": {"units": "furlong"}}},)")
              .find("units"),
            std::string::npos);
  EXPECT_NE(Error(R"("environment": {"stars": {"catalog": "missing.csv",
                     "epoch": "2026-13-01"}},)")
              .find("epoch"),
            std::string::npos);
}

/* the stars only when given, their catalog looked for next to the model */
TEST(Environment, Stars) {
  shift::core::Context context;
  Load(context, "environment_stars", R"("environment": {
    "stars": {"catalog": "missing.csv", "epoch": "2026-12-18",
              "observer": {"center": "Sirius", "frame": "GALACTIC",
                           "position": [1.0, 2.0, 3.0], "units": "au"},
              "magnitude_limit": 6.5}},)");
  const auto* environment = context.get_environment();
  ASSERT_NE(environment, nullptr);
  const auto* stars = environment->get_stars();
  ASSERT_NE(stars, nullptr);
  EXPECT_EQ(stars->get_catalog(), "missing.csv");
  EXPECT_EQ(stars->get_path(), ""); // not found
  EXPECT_EQ(stars->get_observer().get_center(), "Sirius");
  EXPECT_EQ(stars->get_observer().get_frame(), "GALACTIC");
  EXPECT_EQ(stars->get_observer().get_position().z, 3.0);
  EXPECT_EQ(stars->get_magnitude_limit(), 6.5);
  EXPECT_EQ(stars->get_brightness(), 1.0); // the default

  /* without a catalog of its own, the one the build downloaded */
  shift::core::Context built;
  Load(built, "environment_built_stars",
       R"("environment": {"stars": {"epoch": "J2000.0"}},)");
  const auto* default_stars = built.get_environment()->get_stars();
  ASSERT_NE(default_stars, nullptr);
  if(std::string(SHIFT_STAR_CATALOG).empty()) {
    GTEST_SKIP() << "the build has no star catalog (meson option stars)";
  }
  EXPECT_EQ(default_stars->get_path(), SHIFT_STAR_CATALOG);

  shift::core::Context none;
  Load(none, "environment_no_stars",
       R"("environment": {"sky": {"type": "gradient"}},)");
  EXPECT_EQ(none.get_environment()->get_stars(), nullptr);
}

TEST(SurfaceMaterials, Values) {
  shift::core::Context context;
  Load(context, "surface_materials", R"("surface_materials": [
    {"name": "wet_sand", "label": "sand", "roughness": 0.4,
     "texture_filename": "qrc:/textures/dry_sand.jpg"},
    {"name": "rock", "texture_filename": "missing.jpg"}],)");
  const auto materials = context.get_surface_materials();
  ASSERT_EQ(materials.size(), 2u);
  EXPECT_EQ(materials[0]->get_label(), "sand");
  EXPECT_EQ(materials[0]->get_roughness(), 0.4);
  /* built-in textures pass through; a missing file is drawn without */
  EXPECT_EQ(materials[0]->get_texture_path(), "qrc:/textures/dry_sand.jpg");
  EXPECT_EQ(materials[1]->get_label(), "rock");
  EXPECT_EQ(materials[1]->get_texture_path(), "");
}

/* a terrain's surface_material covers it where it has no material map: by
the name given, its keys as set, nothing taken from its name; a name that is
not among the materials stops the load, listing them */
TEST(SurfaceMaterials, TerrainsMaterial) {
  shift::core::Context context;
  Load(context, "terrain_material", R"("surface_materials": [
    {"name": "gravel_wet_mud"},
    {"name": "gravel", "silt": 0.083, "loose_depth": 0.001, "stones": 1.0}],
  "terrain": [{"type": "scm", "name": "ground", "x": [-1, 1], "y": [-1, 1],
               "spacing": 0.1, "soil": {"name": "dry_sand"},
               "surface_material": "gravel_wet_mud"}],)");
  ASSERT_EQ(context.get_active_terrain().size(), 1u);
  auto* terrain = dynamic_cast<shift::core::terrain::Basic*>(
    context.get_active_terrain()[0]);
  ASSERT_NE(terrain, nullptr);
  const ksl_vec3_t point = {{0.2, 0.3, 0.0}};
  const auto* material = terrain->SurfaceMaterialAt(point);
  ASSERT_NE(material, nullptr);
  EXPECT_EQ(material->get_name(), "gravel_wet_mud");
  EXPECT_EQ(material->get_silt(), 0.0);
  EXPECT_EQ(material->get_loose_depth(), 0.0);
  EXPECT_EQ(material->get_stones(), 0.0);
  EXPECT_EQ(material->get_moisture(), 0.0);
  const std::string error = Error(R"("surface_materials": [{"name": "gravel"}],
  "terrain": [{"type": "scm", "name": "ground", "x": [-1, 1], "y": [-1, 1],
               "spacing": 0.1, "soil": {"name": "dry_sand"},
               "surface_material": "sand"}],)");
  EXPECT_NE(error.find("no surface material named 'sand'"), std::string::npos)
    << error;
  EXPECT_NE(error.find("gravel"), std::string::npos) << error;
}

/* the keys of the look of a road (GroundVariation, GroundStones,
GroundMarks, ThrownStones) load and are checked; without them, none */
TEST(SurfaceMaterials, RoadLook) {
  shift::core::Context context;
  Load(context, "road_look", R"("surface_materials": [
    {"name": "gravel", "hex_tiling": true,
     "variation": {"scale": 40.0, "brightness": 0.15, "hue": 0.06,
                   "fines": 0.3, "fines_scale": 5.0},
     "stones_layer": {"coverage": 0.35, "size": 0.025, "relief": 0.006,
                      "shade": 0.35},
     "marks": {"darkening": 0.25, "smoothing": 0.6},
     "thrown_stones": {"median": 0.008, "spread": 1.5, "smallest": 0.003,
                       "largest": 0.03, "restitution": 0.3}},
    {"name": "plain"}],)");
  const auto materials = context.get_surface_materials();
  ASSERT_EQ(materials.size(), 2u);
  const auto& gravel = *materials[0];
  EXPECT_TRUE(gravel.get_hex_tiling());
  EXPECT_DOUBLE_EQ(gravel.get_variation().get_scale(), 40.0);
  EXPECT_DOUBLE_EQ(gravel.get_variation().get_fines(), 0.3);
  EXPECT_DOUBLE_EQ(gravel.get_stones_layer().get_size(), 0.025);
  EXPECT_DOUBLE_EQ(gravel.get_marks().get_darkening(), 0.25);
  EXPECT_DOUBLE_EQ(gravel.get_thrown_stones().get_median(), 0.008);
  const auto& plain = *materials[1];
  EXPECT_FALSE(plain.get_hex_tiling());
  EXPECT_EQ(plain.get_variation().get_scale(), 0.0);
  EXPECT_EQ(plain.get_stones_layer().get_coverage(), 0.0);
  EXPECT_EQ(plain.get_marks().get_darkening(), 0.0);
  EXPECT_EQ(plain.get_thrown_stones().get_median(), 0.0);
  EXPECT_NE(Error(R"("surface_materials": [{"name": "a",
                       "marks": {"darkening": 1.5}}],)")
              .find("marks"),
            std::string::npos);
  EXPECT_NE(Error(R"("surface_materials": [{"name": "a",
                       "thrown_stones": {"median": 0.01, "smallest": 0.05}}],)")
              .find("thrown_stones"),
            std::string::npos);
}

TEST(SurfaceMaterials, Checks) {
  EXPECT_FALSE(Error(R"("surface_materials": [{"name": "a"},
                                              {"name": "a"}],)")
                 .empty());
  EXPECT_NE(Error(R"("surface_materials": [{"name": "a",
                                            "roughness": 2.0}],)")
              .find("roughness"),
            std::string::npos);
}
