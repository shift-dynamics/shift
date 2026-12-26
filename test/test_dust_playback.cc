/* the dust of a tire's friction takes the tire's own forces, in a run and in
a recording of it, and the share of the weight in a recording without them;
the ground's dust comes from its surface material's keys, never its name */

#include <gtest/gtest.h>
#include <tiffio.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

#include "shift/core/context.h"
#include "shift/gui/simulation.h"

namespace shift {
namespace test {

class DustPlayback {
public:
  /* a single channel TIFF of 8 bit samples, all of them value */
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

  /* a locked wheel of 300 kg on a Fiala tire (friction 0.5) sliding from
  5 m/s over flat gravel for 0.5 s, logged to h5; with logs_tires false the
  log holds no outputs of the tire */
  /* gravel: silt 8.3 percent, the mean of the EPA's samples of quarries'
  haul roads (AP-42, table 13.2.2-1) */
  static constexpr const char* kGravel =
    R"({"name": "gravel", "silt": 0.083, "clay": 0.05, "bulk_density": 1700,
        "loose_depth": 0.001, "stones": 1.0})";

  static std::string Model(const std::string& h5, bool logs_tires,
                           const std::string& material) {
    const std::string dir = testing::TempDir() + "/";
    return R"({"model_parameters": {"version": "0.2",
  "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
            "time": "seconds"},
  "gravity": [0, 0, 9.81], "solvers": [{"type": "rnca"}],
  "loggers": [{"type": "hdf5", "logfile": ")" +
           h5 + R"(", "output_interval": 0.01)" +
           (logs_tires ? "" : R"(, "force_modules": [])") + R"(}],
  "integrators": [{"type": "ode113", "time_span": 0.5, "time_step": 0.01,
                   "relative_error": 1e-7, "absolute_error": 1e-8}]},
 "surface_materials": [)" + material + R"(],
 "terrain": [{"type": "basic", "name": "ground",
   "filename": ")" + dir + R"(dust_elevation.tiff",
   "x_scale": 1.0, "y_scale": 1.0, "z_scale": 1.0, "coordinate_type": "sae",
   "material_map": {"filename": ")" + dir + R"(dust_materials.tiff",
     "x_scale": 1.0, "y_scale": 1.0,
     "materials": [{"value": 0, "material": ")" + Name(material) + R"("}]}}],
 "assemblies": [{"name": "rig",
  "force_modules": [{"type": "tire", "name": "tire", "tire_type": "fiala",
    "wheel_body": "wheel",
    "fiala": {"unloaded_radius": 0.3, "vertical_stiffness": 2e5,
              "vertical_damping": 4000, "u_max": 0.5, "u_min": 0.5,
              "rolling_resistance": 0, "x_relaxation_length": 0.05}}],
  "bodies": [
    {"name": "cart", "center_of_mass": [0, 0, 0],
     "inertia": {"mass": 1, "Ixx": 1, "Iyy": 1, "Izz": 1, "Ixy": 0,
                 "Iyz": 0, "Izx": 0}},
    {"name": "wheel", "center_of_mass": [0, 0, 0],
     "inertia": {"mass": 299, "Ixx": 1, "Iyy": 1, "Izz": 1, "Ixy": 0,
                 "Iyz": 0, "Izx": 0}}],
  "joints": [
    {"name": "x", "type": "prismatic", "parent": [["fixed"], "origin"],
     "child": [["cart"], "origin"], "axis": [1, 0, 0],
     "initial_displacement": 10, "initial_velocity": 5},
    {"name": "z", "type": "prismatic", "parent": [["cart"], "origin"],
     "child": [["wheel"], "origin"], "axis": [0, 0, 1],
     "initial_displacement": -0.2853}]}]})";
  }

  /* the "name" of a material's JSON */
  static std::string Name(const std::string& material) {
    const size_t key = material.find("\"name\": \"") + 9;
    return material.substr(key, material.find('"', key) - key);
  }

  /* the mass of the dust shown at t: the integral of the extinction of each
  parcel, as in test_dust.cc */
  static double Mass(shift::gui::Simulation& simulation, double t) {
    std::vector<shift::gui::DustParcel> parcels;
    simulation.DustAt(t, parcels);
    double total = 0.0;
    for(const auto& p : parcels) {
      total += p.extinction * std::pow(2.0 * M_PI, 1.5) * std::pow(p.sigma, 3);
    }
    return total;
  }

  /* the dust at the end of a run of Model, and that of its log played back */
  static void RunAndPlayBack(bool logs_tires, double* run, double* played,
                             const std::string& material = kGravel) {
    const std::string h5 = testing::TempDir() + "/dust_playback.h5";
    const std::string path = testing::TempDir() + "/dust_playback.json";
    {
      std::ofstream file(path);
      file << Model(h5, logs_tires, material);
    }
    {
      shift::gui::Simulation simulation;
      simulation.Load(path);
      simulation.Run();
      while(simulation.is_computing()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      ASSERT_TRUE(simulation.get_error().empty()) << simulation.get_error();
      ASSERT_GE(simulation.get_computed_time(), 0.5 - 1e-9);
      *run = Mass(simulation, 0.5);
    }
    std::remove(path.c_str());
    shift::gui::Simulation log;
    log.Load(h5);
    ASSERT_TRUE(log.has_results());
    *played = Mass(log, 0.5);
    std::remove(h5.c_str());
  }
};

TEST(DustPlayback, TheFrictionOfTheTireRaisesTheSameDustPlayedBack) {
  DustPlayback::WriteTiff(testing::TempDir() + "/dust_elevation.tiff", 41, 0);
  DustPlayback::WriteTiff(testing::TempDir() + "/dust_materials.tiff", 41, 0);
  double run = 0.0, played = 0.0;
  DustPlayback::RunAndPlayBack(true, &run, &played);
  ASSERT_GT(run, 0.0);
  EXPECT_NEAR(played, run, 1e-3 * run);
  /* a recording without the tire's outputs: the friction 0.6 of the share
  of the weight, against the tire's 0.5 of its load; the dust of rolling,
  the same in both, keeps the ratio of the two between 5/6 and 1 */
  double bare_run = 0.0, bare = 0.0;
  DustPlayback::RunAndPlayBack(false, &bare_run, &bare);
  EXPECT_NEAR(bare_run, run, 1e-3 * run);
  EXPECT_GT(run / bare, 0.5 / 0.6);
  EXPECT_LT(run / bare, 0.9);
}

/* a material raises dust from its keys, not its name: named
"gravel_wet_mud" with none it raises none; with silt and loose_depth, dust
that rises with its silt (in proportion in its mass, Dust.FineDustGoesAsTheSilt;
the faintest parcels are not drawn); the moisture is Dust's
(Dust.MoistGroundRaisesLessWithoutAStep), the soil a sliding tread throws,
most of what shows here, as much moist as dry */
TEST(DustPlayback, TheMaterialsKeysNotItsNameRaiseTheDust) {
  DustPlayback::WriteTiff(testing::TempDir() + "/dust_elevation.tiff", 41, 0);
  DustPlayback::WriteTiff(testing::TempDir() + "/dust_materials.tiff", 41, 0);
  double run = 0.0, played = 0.0;
  DustPlayback::RunAndPlayBack(true, &run, &played,
                               R"({"name": "gravel_wet_mud"})");
  EXPECT_EQ(run, 0.0);
  EXPECT_EQ(played, 0.0);
  const auto with = [](double silt, double moisture) {
    double run = 0.0, played = 0.0;
    DustPlayback::RunAndPlayBack(
      true, &run, &played,
      R"({"name": "gravel_wet_mud", "silt": )" + std::to_string(silt) +
        R"(, "clay": 0.05, "loose_depth": 0.001, "moisture": )" +
        std::to_string(moisture) + "}");
    return run;
  };
  const double dusty = with(0.08, 0.0);
  const double half = with(0.04, 0.0);
  EXPECT_GT(half, 0.0);
  EXPECT_GT(dusty, 1.2 * half);
  /* the clay's 5 percent holds 0.885 percent of water */
  EXPECT_LE(with(0.08, 0.3), dusty);
}

/* the tires' marks and the stones they throw of a ground with them: the
same in a recording played back as in the run, the marks packed alike and
the stones' poses at a time the same, after a seek to it */
TEST(DustPlayback, MarksAndStonesPlayedBack) {
  DustPlayback::WriteTiff(testing::TempDir() + "/dust_elevation.tiff", 41, 0);
  DustPlayback::WriteTiff(testing::TempDir() + "/dust_materials.tiff", 41, 0);
  const std::string material =
    R"({"name": "road", "silt": 0.083, "clay": 0.05, "bulk_density": 1700,
        "loose_depth": 0.001, "stones": 1.0,
        "marks": {"darkening": 0.25},
        "thrown_stones": {"median": 0.008}})";
  const std::string h5 = testing::TempDir() + "/marks_playback.h5";
  const std::string path = testing::TempDir() + "/marks_playback.json";
  {
    std::ofstream file(path);
    file << DustPlayback::Model(h5, true, material);
  }
  const auto take = [](shift::gui::Simulation& simulation,
                       std::vector<uint32_t>& words,
                       std::vector<ksl_SE3f_t>& stones) {
    uint64_t version = ~uint64_t(0);
    float grid[3];
    int32_t info[4];
    ASSERT_TRUE(simulation.TakeMarks(version, 0, words, grid, info));
    ASSERT_GT(simulation.get_scene().debris_count, 0);
    simulation.ShowTime(0.3);
    shift::gui::Poses poses;
    ASSERT_TRUE(simulation.TakePoses(poses));
    const size_t count = size_t(simulation.get_scene().debris_count);
    ASSERT_GE(poses.bodies.size(), count);
    stones.assign(poses.bodies.end() - long(count), poses.bodies.end());
  };
  std::vector<uint32_t> run_words, log_words;
  std::vector<ksl_SE3f_t> run_stones, log_stones;
  {
    shift::gui::Simulation simulation;
    simulation.Load(path);
    simulation.Run();
    while(simulation.is_computing()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_TRUE(simulation.get_error().empty()) << simulation.get_error();
    take(simulation, run_words, run_stones);
  }
  std::remove(path.c_str());
  {
    shift::gui::Simulation log;
    log.Load(h5);
    ASSERT_TRUE(log.has_results());
    take(log, log_words, log_stones);
  }
  std::remove(h5.c_str());
  EXPECT_FALSE(run_words.empty());
  EXPECT_EQ(run_words, log_words);
  ASSERT_EQ(run_stones.size(), log_stones.size());
  /* some in the air or on the ground over it, not all hidden under it */
  int above = 0;
  for(size_t k = 0; k < run_stones.size(); k++) {
    for(int e = 0; e < 3; e++) {
      EXPECT_NEAR(run_stones[k].t.at[e], log_stones[k].t.at[e], 1e-5f);
    }
    above += run_stones[k].t.z < 0.f;
  }
  EXPECT_GT(above, 10);
}

} // namespace test
} // namespace shift
