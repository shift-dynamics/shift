/* the waves on the still water around an SPH liquid (SphFluid's
still_water, sph::StillWaves) in a pond: the HDF5 logger holds their
elevations at each row (wave_elevation), the same in two runs of the model,
and the viewer (gui::Simulation) shows the row of the time shown, played
back from the log, going back and forth. */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include <H5Cpp.h>
#include <QFloat16>
#include <gtest/gtest.h>
#include <tiffio.h>

#include "shift/core/context.h"
#include "shift/core/force_module/sph_fluid.h"
#include "shift/gui/simulation.h"

namespace shift {
namespace test {

class StillWavesPlayback : public ::testing::Test {
protected:
  /* a pond 0.05 deep (z down) over x, y in [0.1, 0.9], banks of 45
  degrees up to the ground, z = 0, beyond */
  static double PondZ(double x, double y) {
    const double r = std::max(std::abs(x - 0.5), std::abs(y - 0.5));
    return std::min(0.05, std::max(0.0, 0.05 - (r - 0.4)));
  }

  /* the pond as a float TIFF of 101 by 101 samples 0.01 apart */
  static void WritePond(const std::string& path) {
    TIFF* tiff = TIFFOpen(path.c_str(), "w");
    ASSERT_NE(tiff, nullptr);
    const int n = 101;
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
        row[c] = static_cast<float>(PondZ(0.01 * c, 0.01 * r));
      }
      TIFFWriteScanline(tiff, row.data(), r, 0);
    }
    TIFFClose(tiff);
  }

  /* the pond full to z = 0, the SPH water in the box x, y in [0.35, 0.65]
  with an absorbing zone 4 cm wide, the still water over all of the pond,
  on the CPU at 1 cm; logged to h5 */
  static std::string WriteModel(const std::filesystem::path& directory,
                                const std::string& h5) {
    WritePond((directory / "pond.tiff").string());
    const std::string path = (directory / "pond.json").string();
    std::ofstream file(path);
    file << R"({
  "model_parameters": {
    "version": "0.2",
    "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
              "time": "seconds"},
    "gravity": [0.0, 0.0, 9.81],
    "include_directories": [")" << directory.string() << R"("],
    "solvers": [{"type": "rnca"}],
    "integrators": [{"type": "ode113", "time_span": 0.04,
                     "time_step": 0.01, "hmax": 0.005}],
    "loggers": [{"type": "hdf5", "logfile": ")" << h5 << R"(",
                 "timestamp_logfile": false}]
  },
  "terrain": [{"type": "basic", "name": "pond", "filename": "pond.tiff",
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
      "materials": [{"name": "water", "density": 1000, "viscosity": 0.001}],
      "fill": [{"material": "water", "min": [0.35, 0.35, 0.0],
                "max": [0.65, 0.65, 0.05]}],
      "terrain": [{"terrain": "pond", "x": [0.35, 0.65], "y": [0.35, 0.65],
                   "top": -0.02, "walls": true, "absorbing": 0.04}],
      "still_water": {"level": 0.0, "x": [0.0, 1.0], "y": [0.0, 1.0]}}]
  }]
})";
    return path;
  }

  /* the rows of wave_elevation of the log, and its times */
  static void ReadWaves(const std::string& h5,
                        std::vector<std::vector<float>>& rows,
                        std::vector<double>& times) {
    H5::H5File file(h5, H5F_ACC_RDONLY);
    H5::DataSet time = file.openDataSet("/time");
    hsize_t time_dims[2] = {0, 0};
    time.getSpace().getSimpleExtentDims(time_dims);
    times.resize(size_t(time_dims[0]));
    time.read(times.data(), H5::PredType::NATIVE_DOUBLE);
    H5::DataSet waves = file.openDataSet("/sph_fluid/a__water/wave_elevation");
    hsize_t dims[3] = {0, 0, 0};
    waves.getSpace().getSimpleExtentDims(dims);
    std::vector<float> all(size_t(dims[0] * dims[1] * dims[2]));
    waves.read(all.data(), H5::PredType::NATIVE_FLOAT);
    rows.clear();
    for(hsize_t r = 0; r < dims[0]; r++) {
      rows.emplace_back(all.begin() + long(r * dims[1]),
                        all.begin() + long((r + 1) * dims[1]));
    }
  }

  /* the elevations the viewer draws at the time shown */
  static std::vector<float> Drawn(shift::gui::Simulation& log) {
    std::vector<shift::gui::ParticleUpdate> updates;
    log.TakeParticleUpdates(updates, true);
    if(updates.size() != 1) {
      ADD_FAILURE() << updates.size() << " liquids drawn";
      return {};
    }
    return updates[0].waves;
  }

  /* a row as the viewer holds it (qfloat16) */
  static std::vector<float> AsHeld(const std::vector<float>& row) {
    std::vector<float> held(row.size());
    for(size_t k = 0; k < row.size(); k++) {
      held[k] = float(qfloat16(row[k]));
    }
    return held;
  }
};

TEST_F(StillWavesPlayback, LogsAndSeeksTheWaves) {
  const std::filesystem::path directory =
    std::filesystem::path(testing::TempDir()) / "still_waves_playback";
  std::filesystem::create_directories(directory);
  std::vector<std::vector<std::vector<float>>> runs(2);
  std::vector<double> times;
  std::string h5;
  for(int run = 0; run < 2; run++) {
    h5 = (directory / ("pond" + std::to_string(run) + ".h5")).string();
    const std::string model = WriteModel(directory, h5);
    shift::core::Context context;
    context.LoadJSON(model);
    shift::core::force_module::SphFluid* water = nullptr;
    for(auto module : context.get_active_force_modules()) {
      if(auto w = dynamic_cast<shift::core::force_module::SphFluid*>(module)) {
        water = w;
      }
    }
    ASSERT_NE(water, nullptr);
    const shift::core::sph::StillWaves* waves = water->get_still_waves();
    ASSERT_NE(waves, nullptr);
    /* over the pond, cells of the smoothing length of the liquid's
    surface (1.5 times 1.3 spacings), a generation and a damping zone
    derived from the absorbing zone */
    EXPECT_NEAR(waves->get_resolution(), 1.5 * 1.3 * 0.01, 1e-12);
    EXPECT_GT(waves->get_nx(), 40);
    EXPECT_DOUBLE_EQ(waves->get_generation_width(), 0.04);
    EXPECT_DOUBLE_EQ(waves->get_damping_width(), 0.08);
    EXPECT_FALSE(waves->get_drive_points().empty());
    context.Simulate();
    ReadWaves(h5, runs[size_t(run)], times);
  }
  const auto& rows = runs[0];
  ASSERT_GE(rows.size(), 4u);
  ASSERT_EQ(rows.size(), times.size());
  /* the same in both runs, and the waves made by the time of the last */
  EXPECT_EQ(runs[0], runs[1]);
  float largest = 0.f;
  for(float e : rows.back()) {
    largest = std::max(largest, std::fabs(e));
  }
  EXPECT_GT(largest, 0.f);
  EXPECT_LT(largest, 0.01f);

  shift::gui::Simulation log;
  log.Load(h5);
  ASSERT_TRUE(log.has_results());
  /* forward, back to the start, and forward again past where it was */
  const size_t middle = rows.size() / 2;
  for(size_t r : {middle, rows.size() - 1, size_t(0), middle, size_t(1),
                  rows.size() - 1, middle}) {
    log.ShowTime(times[r]);
    EXPECT_EQ(Drawn(log), AsHeld(rows[r])) << "row " << r;
  }
  std::filesystem::remove_all(directory);
}

} // namespace test
} // namespace shift
