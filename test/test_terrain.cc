/* Elevation map terrain (terrain::Basic): surface queries, and a tire
resting on it */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <sstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <json/json.h>
#include <tiffio.h>

#include "shift/core/body/base.h"
#include "shift/core/context.h"
#include "shift/core/exception.h"
#include "shift/core/terrain/base.h"
#include "shift/core/terrain/basic.h"
#include "shift/core/terrain/road.h"

/* a single channel 32 bit float TIFF, sample(row, column) */
static void WriteTiff(const std::string& path, int width, int height,
                      const std::function<float(int, int)>& sample) {
  TIFF* tiff = TIFFOpen(path.c_str(), "w");
  ASSERT_NE(tiff, nullptr);
  TIFFSetField(tiff, TIFFTAG_IMAGEWIDTH, width);
  TIFFSetField(tiff, TIFFTAG_IMAGELENGTH, height);
  TIFFSetField(tiff, TIFFTAG_SAMPLESPERPIXEL, 1);
  TIFFSetField(tiff, TIFFTAG_BITSPERSAMPLE, 32);
  TIFFSetField(tiff, TIFFTAG_SAMPLEFORMAT, SAMPLEFORMAT_IEEEFP);
  TIFFSetField(tiff, TIFFTAG_PHOTOMETRIC, PHOTOMETRIC_MINISBLACK);
  TIFFSetField(tiff, TIFFTAG_PLANARCONFIG, PLANARCONFIG_CONTIG);
  TIFFSetField(tiff, TIFFTAG_ROWSPERSTRIP, 1);
  std::vector<float> row(width);
  for(int r = 0; r < height; r++) {
    for(int c = 0; c < width; c++) {
      row[c] = sample(r, c);
    }
    TIFFWriteScanline(tiff, row.data(), r, 0);
  }
  TIFFClose(tiff);
}

/* a single channel 16 bit (half) float TIFF of the halves sample(row, column) */
static void WriteHalfTiff(const std::string& path, int width, int height,
                          const std::function<uint16_t(int, int)>& sample) {
  TIFF* tiff = TIFFOpen(path.c_str(), "w");
  ASSERT_NE(tiff, nullptr);
  TIFFSetField(tiff, TIFFTAG_IMAGEWIDTH, width);
  TIFFSetField(tiff, TIFFTAG_IMAGELENGTH, height);
  TIFFSetField(tiff, TIFFTAG_SAMPLESPERPIXEL, 1);
  TIFFSetField(tiff, TIFFTAG_BITSPERSAMPLE, 16);
  TIFFSetField(tiff, TIFFTAG_SAMPLEFORMAT, SAMPLEFORMAT_IEEEFP);
  TIFFSetField(tiff, TIFFTAG_PHOTOMETRIC, PHOTOMETRIC_MINISBLACK);
  TIFFSetField(tiff, TIFFTAG_PLANARCONFIG, PLANARCONFIG_CONTIG);
  TIFFSetField(tiff, TIFFTAG_ROWSPERSTRIP, height);
  std::vector<uint16_t> row(width);
  for(int r = 0; r < height; r++) {
    for(int c = 0; c < width; c++) {
      row[c] = sample(r, c);
    }
    TIFFWriteScanline(tiff, row.data(), r, 0);
  }
  TIFFClose(tiff);
}

/* a single channel 32 bit float tiled TIFF of tiles of size a side,
sample(row, column), without the tiles (column, row of tiles) for which
skip is true; with nodata, the GDAL_NODATA tag */
static void WriteTiledTiff(const std::string& path, int width, int height,
                           int size,
                           const std::function<bool(int, int)>& skip,
                           const std::function<float(int, int)>& sample,
                           const char* nodata = nullptr) {
  TIFF* tiff = TIFFOpen(path.c_str(), "w");
  ASSERT_NE(tiff, nullptr);
  TIFFSetField(tiff, TIFFTAG_IMAGEWIDTH, width);
  TIFFSetField(tiff, TIFFTAG_IMAGELENGTH, height);
  TIFFSetField(tiff, TIFFTAG_SAMPLESPERPIXEL, 1);
  TIFFSetField(tiff, TIFFTAG_BITSPERSAMPLE, 32);
  TIFFSetField(tiff, TIFFTAG_SAMPLEFORMAT, SAMPLEFORMAT_IEEEFP);
  TIFFSetField(tiff, TIFFTAG_PHOTOMETRIC, PHOTOMETRIC_MINISBLACK);
  TIFFSetField(tiff, TIFFTAG_PLANARCONFIG, PLANARCONFIG_CONTIG);
  TIFFSetField(tiff, TIFFTAG_TILEWIDTH, size);
  TIFFSetField(tiff, TIFFTAG_TILELENGTH, size);
  if(nodata) {
    /* the tag as GDAL defines it, unknown to libtiff */
    static const TIFFFieldInfo info[] = {
      {TIFFTAG_GDAL_NODATA, -1, -1, TIFF_ASCII, FIELD_CUSTOM, 1, 0,
       const_cast<char*>("GDALNoDataValue")}};
    TIFFMergeFieldInfo(tiff, info, 1);
    TIFFSetField(tiff, TIFFTAG_GDAL_NODATA, nodata);
  }
  std::vector<float> tile(size_t(size) * size);
  for(int row = 0; row < height; row += size) {
    for(int column = 0; column < width; column += size) {
      if(skip(column / size, row / size)) {
        continue; // left out: no bytes
      }
      for(int r = 0; r < size; r++) {
        for(int c = 0; c < size; c++) {
          const bool inside = row + r < height && column + c < width;
          tile[size_t(r) * size + c] =
            inside ? sample(row + r, column + c) : 0.f;
        }
      }
      ASSERT_GE(TIFFWriteTile(tiff, tile.data(), column, row, 0, 0), 0);
    }
  }
  TIFFClose(tiff);
}

/* an image of a TIFF of levels (WriteLevelsTiff): width by height samples
sample(row, column), in tiles of size a side, NaN where missing, without
the tiles where none is given */
struct TiffLevel {
  int width, height, size;
  std::function<float(int, int)> sample;
};

/* a single channel 32 bit float tiled TIFF of the first of levels and then
each of the others as a reduced resolution image, as GDAL writes overviews */
static void WriteLevelsTiff(const std::string& path,
                            const std::vector<TiffLevel>& levels) {
  TIFF* tiff = TIFFOpen(path.c_str(), "w");
  ASSERT_NE(tiff, nullptr);
  for(size_t l = 0; l < levels.size(); l++) {
    const TiffLevel& level = levels[l];
    if(l > 0) {
      TIFFSetField(tiff, TIFFTAG_SUBFILETYPE, FILETYPE_REDUCEDIMAGE);
    }
    TIFFSetField(tiff, TIFFTAG_IMAGEWIDTH, level.width);
    TIFFSetField(tiff, TIFFTAG_IMAGELENGTH, level.height);
    TIFFSetField(tiff, TIFFTAG_SAMPLESPERPIXEL, 1);
    TIFFSetField(tiff, TIFFTAG_BITSPERSAMPLE, 32);
    TIFFSetField(tiff, TIFFTAG_SAMPLEFORMAT, SAMPLEFORMAT_IEEEFP);
    TIFFSetField(tiff, TIFFTAG_PHOTOMETRIC, PHOTOMETRIC_MINISBLACK);
    TIFFSetField(tiff, TIFFTAG_PLANARCONFIG, PLANARCONFIG_CONTIG);
    TIFFSetField(tiff, TIFFTAG_TILEWIDTH, level.size);
    TIFFSetField(tiff, TIFFTAG_TILELENGTH, level.size);
    const int size = level.size;
    std::vector<float> tile(size_t(size) * size);
    bool written = false;
    for(int row = 0; row < level.height; row += size) {
      for(int column = 0; column < level.width; column += size) {
        bool any = false;
        for(int r = 0; r < size; r++) {
          for(int c = 0; c < size; c++) {
            const bool inside =
              row + r < level.height && column + c < level.width;
            const float z = inside ? level.sample(row + r, column + c) : NAN;
            tile[size_t(r) * size + c] = z;
            any = any || !std::isnan(z);
          }
        }
        if(any) {
          ASSERT_GE(TIFFWriteTile(tiff, tile.data(), column, row, 0, 0), 0);
          written = true;
        }
      }
    }
    if(!written) {
      /* an image of no samples still has its table of tiles */
      std::fill(tile.begin(), tile.end(), NAN);
      ASSERT_GE(TIFFWriteTile(tiff, tile.data(), 0, 0, 0, 0), 0);
    }
    ASSERT_EQ(TIFFWriteDirectory(tiff), 1);
  }
  TIFFClose(tiff);
}


/* an upright wheel on a vertical prismatic joint, with a terrain if terrain
is not empty. Without forward speed the transient slip of the Fiala model is
undamped, so the wheel neither moves forward nor spins. */
static void LoadWheel(shift::core::Context& context, const std::string& name,
                      const std::string& terrain, const std::string& frame,
                      double z0, double time_span) {
  const std::string path = testing::TempDir() + "/" + name + ".json";
  std::ostringstream model;
  model.precision(17);
  model << R"({
  "model_parameters": {
    "version": "0.2",
    "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
              "time": "seconds"},
    "gravity": [0.0, 0.0, 9.81],
    "include_directories": [")" << testing::TempDir() << R"("],
    "solvers": [{"type": "rnca"}],
    "integrators": [{"type": "ode113", "time_span": )" << time_span
        << R"(, "time_step": 0.01, "relative_error": 1e-6,
                     "absolute_error": 1e-6}]
  },
  "frames": [)" << frame << R"(],
  "terrain": [)" << terrain << R"(],
  "assemblies": [{"name": "tire",
    "force_modules": [{"type": "tire", "name": "tire", "tire_type": "fiala",
                       "wheel_body": "wheel"}],
    "bodies": [{"name": "wheel", "geometry": [], "center_of_mass": [0, 0, 0],
                "inertia": {"mass": 20.0, "Ixx": 0.578, "Iyy": 0.931,
                            "Izz": 0.578, "Ixy": 0, "Iyz": 0, "Izx": 0}}],
    "joints": [
      {"name": "C", "type": "prismatic", "parent": [["fixed"], "origin"],
       "child": [["wheel"], "origin"], "axis": [0, 0, 1],
       "initial_displacement": )" << z0 << R"(}]
  }]
})";
  {
    std::ofstream file(path);
    file << model.str();
  }
  try {
    context.LoadJSON(path);
    std::remove(path.c_str());
  } catch(...) {
    std::remove(path.c_str());
    throw;
  }
}

static ksl_vec3_t WheelCenter(shift::core::Context& context) {
  for(auto body : context.get_active_articulated_bodies()) {
    if(body->get_name() == "wheel") {
      return context.get_body_origin_pose(body).t;
    }
  }
  ADD_FAILURE() << "no wheel";
  return {{0, 0, 0}};
}

static std::string Terrain(const std::string& file, const std::string& extra) {
  return R"({"type": "basic", "name": "map", "filename": ")" + file +
         R"(", "parent": [["fixed"], "terrain"], "x_scale": 0.5,
            "y_scale": 0.25)" + extra + "}";
}

/* a terrain frame turned 30 degrees about z and moved */
static const char* kTerrainFrame =
  R"({"name": "terrain", "T": [-3.0, -1.0, 0.2],
      "R": [[0.8660254037844387, -0.5, 0.0], [0.5, 0.8660254037844387, 0.0],
            [0.0, 0.0, 1.0]]})";

/* a plane z = a x + b y + c of the terrain frame is reproduced exactly by
both interpolations, including the cells at the edges of the map */
TEST(Terrain, PlaneQuery) {
  const double a = 0.05, b = -0.08, c = 0.1; // dz/dx, dz/dy, z(0, 0)
  const std::string file = "terrain_plane.tiff";
  WriteTiff(testing::TempDir() + "/" + file, 20, 16, [&](int row, int column) {
    return float(a * 0.5 * column + b * 0.25 * row + c); // sae: x by column
  });
  for(const char* interpolation : {"bilinear", "bicubic"}) {
    shift::core::Context context;
    LoadWheel(context, std::string("plane_") + interpolation,
              Terrain(file, std::string(R"(, "interpolation_type": ")") +
                              interpolation + "\""),
              kTerrainFrame, -0.345, 0.0);
    ASSERT_EQ(context.get_active_terrain().size(), 1u);
    const auto* terrain = context.get_active_terrain()[0];
    const double cos30 = std::sqrt(3.0) / 2.0, sin30 = 0.5;
    for(const auto& local : std::vector<std::pair<double, double>>{
          {1.3, 0.9}, {4.71, 2.02}, {7.5, 3.0}, {2.0, 1.5}, {0.1, 0.05},
          {9.4, 3.7}}) {
      const double x = local.first, y = local.second;
      /* a point 1 m above the surface, in the inertial frame */
      const double z = a * x + b * y + c;
      const ksl_vec3_t point = {{-3.0 + cos30 * x - sin30 * y,
                                 -1.0 + sin30 * x + cos30 * y, 0.2 + z - 1.0}};
      ksl_vec3_t surface, normal;
      ASSERT_TRUE(terrain->Query(point, surface, normal));
      EXPECT_NEAR(surface.x, point.x, 1e-12) << interpolation;
      EXPECT_NEAR(surface.y, point.y, 1e-12) << interpolation;
      EXPECT_NEAR(surface.z, 0.2 + z, 1e-6) << interpolation << " " << x;
      /* into the terrain: (-a, -b, 1) normalized, turned about z */
      const double length = std::sqrt(a * a + b * b + 1.0);
      EXPECT_NEAR(normal.x, (-a * cos30 + b * sin30) / length, 1e-6);
      EXPECT_NEAR(normal.y, (-a * sin30 - b * cos30) / length, 1e-6);
      EXPECT_NEAR(normal.z, 1.0 / length, 1e-6);
    }
  }
  std::remove((testing::TempDir() + "/" + file).c_str());
}

/* the bicubic surface passes through every sample of the map, including
those of its edges and corners, and is C2 continuous across the boundaries of
the cells: its slope and second derivative are the same on both sides */
TEST(Terrain, BicubicInterpolatesTheSamples) {
  const int columns = 9, rows = 7;
  const double dx = 0.5, dy = 0.25;
  /* a fixed pattern of samples, from a constant seed */
  std::vector<float> samples(columns * rows);
  unsigned state = 12345u;
  for(auto& sample : samples) {
    state = state * 1664525u + 1013904223u;
    sample = float(0.3 * (state >> 8) / double(1u << 24));
  }
  const std::string file = "terrain_samples.tiff";
  WriteTiff(testing::TempDir() + "/" + file, columns, rows,
            [&](int row, int column) { return samples[row * columns + column]; });
  shift::core::Context context;
  LoadWheel(context, "samples", Terrain(file, ""),
            R"({"name": "terrain", "T": [0.0, 0.0, 0.0]})", -0.345, 0.0);
  ASSERT_EQ(context.get_active_terrain().size(), 1u);
  const auto* terrain = dynamic_cast<const shift::core::terrain::Basic*>(
    context.get_active_terrain()[0]);
  ASSERT_NE(terrain, nullptr);
  ASSERT_TRUE(terrain->is_bicubic());
  double z_x, z_y;
  for(int row = 0; row < rows; row++) {
    for(int column = 0; column < columns; column++) {
      EXPECT_NEAR(terrain->LocalZ(column * dx, row * dy, z_x, z_y),
                  samples[row * columns + column], 1e-12)
        << row << " " << column;
    }
  }
  /* across the boundary x = 2 dx, along the line y = 1.3 dy: the slope on
  each side, and the second derivative from the slopes on each side */
  const double x = 2.0 * dx, y = 1.3 * dy, h = 1e-6;
  auto slope = [&](double at) {
    terrain->LocalZ(at, y, z_x, z_y);
    return z_x;
  };
  EXPECT_NEAR(slope(x - h), slope(x + h), 1e-5);
  const double left = (slope(x - h) - slope(x - 3.0 * h)) / (2.0 * h);
  const double right = (slope(x + 3.0 * h) - slope(x + h)) / (2.0 * h);
  EXPECT_NEAR(left, right, 1e-4 * (1.0 + std::fabs(left)));
  std::remove((testing::TempDir() + "/" + file).c_str());
}

/* a tiled map is the striped map of the same samples, to the last bit,
whatever its tile size: its tiles need not line up with those Basic stores */
TEST(Terrain, TiledMatchesStriped) {
  const int columns = 300, rows = 200;
  std::vector<float> samples(size_t(columns) * rows);
  unsigned state = 2468u; // a constant seed
  for(auto& sample : samples) {
    state = state * 1664525u + 1013904223u;
    sample = float(0.4 * (state >> 8) / double(1u << 24));
  }
  auto sample = [&](int row, int column) {
    return samples[size_t(row) * columns + column];
  };
  const std::string striped = "terrain_striped.tiff";
  const std::string tiled = "terrain_tiled.tiff";
  WriteTiff(testing::TempDir() + "/" + striped, columns, rows, sample);
  WriteTiledTiff(testing::TempDir() + "/" + tiled, columns, rows, 48,
                 [](int, int) { return false; }, sample);
  for(const char* interpolation : {"bilinear", "bicubic"}) {
    const std::string extra =
      std::string(R"(, "interpolation_type": ")") + interpolation + "\"";
    shift::core::Context a, b;
    LoadWheel(a, "striped", Terrain(striped, extra),
              R"({"name": "terrain", "T": [0, 0, 0]})", -0.345, 0.0);
    LoadWheel(b, "tiled", Terrain(tiled, extra),
              R"({"name": "terrain", "T": [0, 0, 0]})", -0.345, 0.0);
    const auto* s = dynamic_cast<const shift::core::terrain::Basic*>(
      a.get_active_terrain()[0]);
    const auto* t = dynamic_cast<const shift::core::terrain::Basic*>(
      b.get_active_terrain()[0]);
    ASSERT_NE(s, nullptr);
    ASSERT_NE(t, nullptr);
    for(double x = -0.3; x < 151.0; x += 1.37) {
      for(double y = -0.2; y < 50.5; y += 0.61) {
        double sx, sy, tx, ty;
        EXPECT_EQ(s->LocalZ(x, y, sx, sy), t->LocalZ(x, y, tx, ty))
          << interpolation << " " << x << " " << y;
        EXPECT_EQ(sx, tx);
        EXPECT_EQ(sy, ty);
      }
    }
  }
  std::remove((testing::TempDir() + "/" + striped).c_str());
  std::remove((testing::TempDir() + "/" + tiled).c_str());
}

/* a sparse map stores only its tiles with samples; the terrain has no
surface over the tile left out, nor over the cells that need its samples,
and reproduces a plane exactly elsewhere, up to the edges of the tile left
out and around its corners */
TEST(Terrain, SparseTiles) {
  const double a = 0.05, b = -0.08, c = 0.1; // dz/dx, dz/dy, z(0, 0)
  const std::string file = "terrain_sparse.tiff";
  /* 3 x 2 tiles of 128, without the middle of the first row */
  WriteTiledTiff(testing::TempDir() + "/" + file, 384, 256, 128,
                 [](int column, int row) { return column == 1 && row == 0; },
                 [&](int row, int column) {
                   return float(a * 0.5 * column + b * 0.25 * row + c);
                 });
  for(const char* interpolation : {"bilinear", "bicubic"}) {
    shift::core::Context context;
    LoadWheel(context, std::string("sparse_") + interpolation,
              Terrain(file, std::string(R"(, "interpolation_type": ")") +
                              interpolation + "\""),
              R"({"name": "terrain", "T": [0, 0, 0]})", -0.345, 0.0);
    const auto* terrain = dynamic_cast<const shift::core::terrain::Basic*>(
      context.get_active_terrain()[0]);
    ASSERT_NE(terrain, nullptr);
    EXPECT_EQ(terrain->get_control_points().StoredTiles(), 5);
    const bool bicubic = std::string(interpolation) == "bicubic";
    ksl_vec3_t surface, normal;
    /* in the tile left out, and in the cell next to it, whose bicubic
    surface needs its first column of samples */
    EXPECT_FALSE(terrain->Query({{96.0, 16.0, -5.0}}, surface, normal));
    EXPECT_EQ(terrain->Query({{127.2 * 0.5, 16.0, -5.0}}, surface, normal),
              false);
    EXPECT_EQ(terrain->Query({{126.5 * 0.5, 16.0, -5.0}}, surface, normal),
              !bicubic);
    double z_x, z_y;
    EXPECT_TRUE(std::isnan(terrain->LocalZ(96.0, 16.0, z_x, z_y)));
    /* the plane elsewhere: far from the tile left out, at its edges, below
    it, and at its inner corners */
    for(const auto& p : std::vector<std::pair<double, double>>{
          {10.3, 5.1}, {125.4 * 0.5, 16.0}, {96.0, 130.6 * 0.25},
          {125.5 * 0.5, 129.5 * 0.25}, {130.5 * 0.5, 129.6 * 0.25},
          {258.5 * 0.5, 20.0}, {180.0, 60.0}}) {
      ASSERT_TRUE(terrain->Query({{p.first, p.second, -5.0}}, surface, normal))
        << interpolation << " " << p.first << " " << p.second;
      EXPECT_NEAR(surface.z, a * p.first + b * p.second + c, 1e-6)
        << interpolation << " " << p.first << " " << p.second;
    }
  }
  std::remove((testing::TempDir() + "/" + file).c_str());
}

/* samples of the map's GDAL_NODATA value are missing */
TEST(Terrain, NoDataSamples) {
  const std::string file = "terrain_nodata.tiff";
  WriteTiledTiff(testing::TempDir() + "/" + file, 40, 32, 16,
                 [](int, int) { return false; },
                 [](int row, int column) {
                   return row < 6 && column < 8 ? -9999.f : 0.01f * column;
                 },
                 "-9999");
  shift::core::Context context;
  LoadWheel(context, "nodata", Terrain(file, ""),
            R"({"name": "terrain", "T": [0, 0, 0]})", -0.345, 0.0);
  const auto* terrain = context.get_active_terrain()[0];
  ksl_vec3_t surface, normal;
  EXPECT_FALSE(terrain->Query({{1.0, 0.5, -5.0}}, surface, normal));
  ASSERT_TRUE(terrain->Query({{12.0, 5.0, -5.0}}, surface, normal));
  EXPECT_NEAR(surface.z, 0.01 * 24.0, 1e-6);
  std::remove((testing::TempDir() + "/" + file).c_str());
}

/* the land about a fine map at coarser levels of the same file: where the
finest level has no samples the surface is exactly that of the coarser
level alone, where it has them it passes through them, and it is
continuous, with continuous slopes for the bicubic surface, where it turns
from one to the other */
TEST(Terrain, LevelsOfTheMap) {
  const double sx = 0.5, sy = 0.25; // of the finest level, as Terrain
  /* the land, and the finest samples 0.4 above it over a square of them */
  auto land = [](double x, double y) {
    return 3.0 * std::sin(x / 20.0) * std::cos(y / 15.0) + 0.01 * x;
  };
  auto fine = [&](int row, int column) {
    const bool inside = row >= 40 && row <= 100 && column >= 40 &&
                        column <= 100;
    return inside ? float(land(sx * column, sy * row) + 0.4) : NAN;
  };
  /* level 1 left out (no samples), level 2 the land, 4 samples apart */
  auto coarse = [&](int row, int column) {
    return float(land(4.0 * sx * column, 4.0 * sy * row));
  };
  const std::string file = "terrain_levels.tiff";
  const std::string alone = "terrain_levels_coarse.tiff";
  WriteLevelsTiff(testing::TempDir() + "/" + file,
                  {{257, 257, 128, fine},
                   {129, 129, 64, [](int, int) { return float(NAN); }},
                   {65, 65, 32, coarse}});
  WriteLevelsTiff(testing::TempDir() + "/" + alone, {{65, 65, 32, coarse}});
  for(const char* interpolation : {"bilinear", "bicubic"}) {
    const std::string type = std::string(R"(, "interpolation_type": ")") +
                             interpolation + "\"";
    shift::core::Context context, context_alone;
    LoadWheel(context, std::string("levels_") + interpolation,
              Terrain(file, type), R"({"name": "terrain", "T": [0, 0, 0]})",
              -0.345, 0.0);
    LoadWheel(context_alone, std::string("levels_alone_") + interpolation,
              R"({"type": "basic", "name": "map", "filename": ")" + alone +
                R"(", "parent": [["fixed"], "terrain"], "x_scale": 2.0,
                   "y_scale": 1.0)" + type + "}",
              R"({"name": "terrain", "T": [0, 0, 0]})", -0.345, 0.0);
    const auto* terrain = dynamic_cast<const shift::core::terrain::Basic*>(
      context.get_active_terrain()[0]);
    const auto* coarse_terrain =
      dynamic_cast<const shift::core::terrain::Basic*>(
        context_alone.get_active_terrain()[0]);
    ASSERT_NE(terrain, nullptr);
    ASSERT_NE(coarse_terrain, nullptr);
    EXPECT_EQ(terrain->get_level_count(), 3) << interpolation;
    EXPECT_DOUBLE_EQ(terrain->get_x_extent(), 128.0);
    EXPECT_DOUBLE_EQ(terrain->get_y_extent(), 64.0);
    double x0, y0, x1, y1;
    terrain->GetSampleBounds(x0, y0, x1, y1);
    EXPECT_DOUBLE_EQ(x0, 0.0);
    EXPECT_DOUBLE_EQ(y0, 0.0);
    EXPECT_DOUBLE_EQ(x1, 127.0 * sx);
    EXPECT_DOUBLE_EQ(y1, 127.0 * sy);
    double z_x, z_y, c_x, c_y;
    /* away from the finest samples: the coarse level's surface */
    for(const auto& p : std::vector<std::pair<double, double>>{
          {3.3, 2.7}, {90.1, 40.2}, {127.0, 63.0}, {10.0, 50.0}}) {
      const double z = terrain->LocalZ(p.first, p.second, z_x, z_y);
      const double c = coarse_terrain->LocalZ(p.first, p.second, c_x, c_y);
      EXPECT_NEAR(z, c, 1e-9) << interpolation << " " << p.first;
      EXPECT_NEAR(z_x, c_x, 1e-9) << interpolation << " " << p.first;
      EXPECT_NEAR(z_y, c_y, 1e-9) << interpolation << " " << p.first;
    }
    /* among them: through the finest samples */
    for(int k = 60; k <= 80; k += 5) {
      const double x = sx * k, y = sy * (k + 3);
      EXPECT_NEAR(terrain->LocalZ(x, y, z_x, z_y), fine(k + 3, k), 1e-9)
        << interpolation << " " << k;
    }
    /* along x across the edges of the finest samples (x 20 and 50 m): the
    surface, and the slope of the bicubic, change by no more than their
    slope, and curvature, allow from step to step */
    const double step = 1e-3, y = sy * 70.5;
    double z_last = NAN, slope_last = NAN, rise = 0.0, turn = 0.0;
    for(double x = 15.0; x <= 55.0; x += step) {
      const double z = terrain->LocalZ(x, y, z_x, z_y);
      ASSERT_FALSE(std::isnan(z)) << interpolation << " " << x;
      if(!std::isnan(z_last)) {
        rise = std::max(rise, std::fabs(z - z_last) / step);
        turn = std::max(turn, std::fabs(z_x - slope_last) / step);
      }
      z_last = z;
      slope_last = z_x;
    }
    EXPECT_LT(rise, 2.0) << interpolation;
    if(std::string(interpolation) == "bicubic") {
      EXPECT_LT(turn, 20.0);
    }
  }
  std::remove((testing::TempDir() + "/" + file).c_str());
  std::remove((testing::TempDir() + "/" + alone).c_str());
}

/* iso: rows along x, columns along y, samples are heights (up) */
TEST(Terrain, IsoConvention) {
  const std::string file = "terrain_iso.tiff";
  WriteTiff(testing::TempDir() + "/" + file, 12, 10, [](int row, int column) {
    return float(0.02 * row + 0.03 * column);
  });
  shift::core::Context context;
  LoadWheel(context, "iso",
            Terrain(file, R"(, "coordinate_type": "iso", "interpolation_type": "bilinear")"),
            R"({"name": "terrain", "T": [0, 0, 0]})", -0.345, 0.0);
  const auto* terrain = context.get_active_terrain()[0];
  ksl_vec3_t surface, normal;
  /* sample row 3 at x = 1.5, column 4 at y = 1.0 */
  ASSERT_TRUE(terrain->Query({{1.5, 1.0, -5.0}}, surface, normal));
  EXPECT_NEAR(surface.z, -(0.02 * 3 + 0.03 * 4), 1e-6);
  EXPECT_LT(normal.z, 0.0 + 1.0); // into the terrain, mostly +z
  EXPECT_GT(normal.z, 0.9);
}

/* 16 bit float maps (e.g. examples/excavator) are read exactly */
TEST(Terrain, HalfFloat) {
  const std::string file = "terrain_half.tiff";
  /* halves 0x3800 = 0.5, 0xc000 = -2, 0x2e66 = 0.0999755859375 and the
  subnormal 0x0001 = 2^-24, in the four quadrants of the map */
  WriteHalfTiff(testing::TempDir() + "/" + file, 8, 8, [](int row, int column) {
    const uint16_t halves[4] = {0x3800, 0xc000, 0x2e66, 0x0001};
    return halves[2 * (row >= 4) + (column >= 4)];
  });
  shift::core::Context context;
  LoadWheel(context, "half",
            Terrain(file, R"(, "interpolation_type": "bilinear")"),
            R"({"name": "terrain", "T": [0, 0, 0]})", -0.345, 0.0);
  const auto* terrain = context.get_active_terrain()[0];
  ksl_vec3_t surface, normal;
  /* sae: x = 0.5 column, y = 0.25 row */
  const double expected[4] = {0.5, -2.0, 0.0999755859375, std::ldexp(1.0, -24)};
  const double x[2] = {0.5, 3.0}, y[2] = {0.25, 1.5};
  for(int quadrant = 0; quadrant < 4; quadrant++) {
    ASSERT_TRUE(terrain->Query({{x[quadrant % 2], y[quadrant / 2], -5.0}},
                               surface, normal));
    EXPECT_DOUBLE_EQ(surface.z, expected[quadrant]) << quadrant;
  }
  std::remove((testing::TempDir() + "/" + file).c_str());
}

/* a wheel comes to rest as far above a flat terrain 0.3 m above the ground
as it does above the ground without a terrain */
TEST(Terrain, TireRestsOnTerrain) {
  shift::core::Context flat;
  LoadWheel(flat, "flat", "", R"({"name": "terrain", "T": [0, 0, 0]})", -0.345,
            1.5);
  flat.Simulate();
  const ksl_vec3_t on_ground = WheelCenter(flat);

  const std::string file = "terrain_raised.tiff";
  WriteTiff(testing::TempDir() + "/" + file, 8, 8,
            [](int, int) { return -0.3f; }); // sae: 0.3 m up
  shift::core::Context raised;
  LoadWheel(raised, "raised", Terrain(file, ""),
            R"({"name": "terrain", "T": [-2.0, -1.0, 0]})", -0.645, 1.5);
  raised.Simulate();
  const ksl_vec3_t on_terrain = WheelCenter(raised);
  std::remove((testing::TempDir() + "/" + file).c_str());

  EXPECT_LT(on_ground.z, -0.3); // resting, the tire is compressed
  EXPECT_NEAR(on_terrain.z, on_ground.z - 0.3, 1e-6);
}

/* the surfaces drawn over a terrain load in order, with their values, and
the texture variation with them */
TEST(Terrain, SurfacesLoadInOrder) {
  const std::string file = "terrain_surfaces.tiff";
  WriteTiff(testing::TempDir() + "/" + file, 4, 4,
            [](int, int) { return 0.f; });
  shift::core::Context context;
  LoadWheel(context, "surfaces",
            Terrain(file, R"(, "texture_variation": true, "surfaces": [
              {"texture_filename": "qrc:/textures/dry_sand.jpg",
               "texture_scale": 2.0, "coverage": 0.35, "patch_size": 8.0},
              {"texture_filename": "qrc:/textures/grass.jpg",
               "normal_map_filename": "qrc:/textures/grass_normal.jpg",
               "normal_scale": 0.5, "coverage": 0.15}])"),
            R"({"name": "terrain", "T": [0.0, 0.0, 0.0]})", -0.345, 0.0);
  const auto* terrain = dynamic_cast<const shift::core::terrain::Basic*>(
    context.get_active_terrain()[0]);
  ASSERT_NE(terrain, nullptr);
  EXPECT_TRUE(terrain->get_texture_variation());
  const auto& surfaces = terrain->get_surfaces();
  ASSERT_EQ(surfaces.size(), 2u);
  EXPECT_EQ(surfaces[0]->get_texture_path(), "qrc:/textures/dry_sand.jpg");
  EXPECT_TRUE(surfaces[0]->get_normal_map_path().empty());
  EXPECT_DOUBLE_EQ(surfaces[0]->get_texture_scale(), 2.0);
  EXPECT_DOUBLE_EQ(surfaces[0]->get_coverage(), 0.35);
  EXPECT_DOUBLE_EQ(surfaces[0]->get_patch_size(), 8.0);
  EXPECT_EQ(surfaces[1]->get_normal_map_path(),
            "qrc:/textures/grass_normal.jpg");
  EXPECT_DOUBLE_EQ(surfaces[1]->get_normal_scale(), 0.5);
  EXPECT_DOUBLE_EQ(surfaces[1]->get_texture_scale(), 1.0); // the defaults
  EXPECT_DOUBLE_EQ(surfaces[1]->get_patch_size(), 10.0);
  std::remove((testing::TempDir() + "/" + file).c_str());
}

/* more surfaces than can be drawn, or a coverage out of range, do not load */
TEST(Terrain, SurfacesAreChecked) {
  const std::string file = "terrain_surfaces_checked.tiff";
  WriteTiff(testing::TempDir() + "/" + file, 4, 4,
            [](int, int) { return 0.f; });
  const std::string sand =
    R"({"texture_filename": "qrc:/textures/dry_sand.jpg"})";
  for(const std::string& surfaces : std::vector<std::string>{
         "[" + sand + ", " + sand + ", " + sand + "]",
       R"([{"texture_filename": "qrc:/textures/dry_sand.jpg",
            "coverage": 1.5}])",
       R"([{"texture_filename": "qrc:/textures/dry_sand.jpg",
            "patch_size": 0.0}])"}) {
    shift::core::Context context;
    EXPECT_ANY_THROW(LoadWheel(context, "surfaces_checked",
                               Terrain(file, ", \"surfaces\": " + surfaces),
                               R"({"name": "terrain", "T": [0.0, 0.0, 0.0]})",
                               -0.345, 0.0))
      << surfaces;
  }
  std::remove((testing::TempDir() + "/" + file).c_str());
}

/* a road from its JSON */
static void ReadRoad(shift::core::terrain::Road& road,
                     const std::vector<double>& points, double width) {
  Json::Value json(Json::objectValue);
  json["points"] = Json::Value(Json::arrayValue);
  for(double v : points) {
    json["points"].append(v);
  }
  json["width"] = width;
  road.ReadJSON(json);
}

/* the distance from (x, y) to the polyline line */
static double PolylineDistance(const std::vector<double>& line, double x,
                               double y) {
  double best = 1e30;
  for(size_t k = 0; k + 3 < line.size(); k += 2) {
    const double ax = line[k], ay = line[k + 1];
    const double bx = line[k + 2] - ax, by = line[k + 3] - ay;
    const double t = std::clamp(
      ((x - ax) * bx + (y - ay) * by) / std::max(bx * bx + by * by, 1e-18),
      0.0, 1.0);
    best = std::min(best, std::hypot(x - ax - t * bx, y - ay - t * by));
  }
  return best;
}

/* the middle of a road through a hairpin: through every control point, its
pieces no longer than asked and within the tolerance of the curve (a far
finer polyline of it), and fewer along the straight than around the bend */
TEST(Terrain, RoadPolyline) {
  // a straight, a hairpin of radius 10 m, a straight back
  std::vector<double> points = {0.0, 0.0, 20.0, 0.0, 40.0, 0.0};
  for(int k = 1; k < 8; k++) {
    const double a = -M_PI / 2.0 + M_PI * k / 8.0;
    points.push_back(40.0 + 10.0 * std::cos(a));
    points.push_back(10.0 + 10.0 * std::sin(a));
  }
  for(double x : {40.0, 20.0, 0.0}) {
    points.push_back(x);
    points.push_back(20.0);
  }
  shift::core::terrain::Road road;
  ReadRoad(road, points, 6.8);
  road.Validate("t");
  const std::vector<double> line = road.Polyline(0.002, 4.0);
  ASSERT_GE(line.size(), 4u);
  for(size_t k = 0; k < points.size(); k += 2) {
    bool found = false;
    for(size_t e = 0; e < line.size(); e += 2) {
      found = found || std::hypot(line[e] - points[k],
                                  line[e + 1] - points[k + 1]) < 1e-9;
    }
    EXPECT_TRUE(found) << "control point " << k / 2;
  }
  int straight = 0, bend = 0;
  for(size_t k = 0; k + 3 < line.size(); k += 2) {
    const double length =
      std::hypot(line[k + 2] - line[k], line[k + 3] - line[k + 1]);
    EXPECT_LE(length, 4.0 + 1e-9);
    (line[k] < 20.0 && line[k + 1] < 1.0 ? straight : bend) += 1;
  }
  EXPECT_EQ(straight, 8); // 20 m halved to pieces of at most 4 m
  EXPECT_GT(bend, 40);
  const std::vector<double> fine = road.Polyline(1e-5, 0.05);
  for(size_t k = 0; k < fine.size(); k += 2) {
    EXPECT_LT(PolylineDistance(line, fine[k], fine[k + 1]), 0.0021);
  }
  // round the bend, near the circle (the spline smooths the step of the
  // curvature where the straights meet it)
  for(size_t k = 0; k < fine.size(); k += 2) {
    if(fine[k] > 41.0) {
      EXPECT_NEAR(std::hypot(fine[k] - 40.0, fine[k + 1] - 10.0), 10.0,
                  0.1);
    }
  }
}

/* a road needs two points, pairs of coordinates and room for its lines */
TEST(Terrain, RoadIsChecked) {
  shift::core::terrain::Road odd, one, narrow;
  ReadRoad(odd, {0.0, 0.0, 1.0}, 6.8);
  ReadRoad(one, {0.0, 0.0}, 6.8);
  ReadRoad(narrow, {0.0, 0.0, 10.0, 0.0}, 0.5);
  EXPECT_THROW(odd.Validate("t"), shift::core::Exception);
  EXPECT_THROW(one.Validate("t"), shift::core::Exception);
  EXPECT_THROW(narrow.Validate("t"), shift::core::Exception);
}

/* the markers of a road: half a spacing along and every spacing after, as
high as given on their tops, nothing between them, and slopes that match
the height's differences */
TEST(Terrain, RoadMarkers) {
  shift::core::terrain::Road road;
  Json::Value json(Json::objectValue);
  json["points"] = Json::Value(Json::arrayValue);
  for(double v : {0.0, 0.0, 30.0, 0.0, 60.0, 0.0}) {
    json["points"].append(v);
  }
  json["width"] = 6.8;
  json["marker_spacing"] = 7.5;
  road.ReadJSON(json);
  road.Validate("t");
  road.PlaceMarkers();
  EXPECT_EQ(road.get_marker_count(), 8u); // at 3.75, 11.25, ..., 56.25 m
  double h_x, h_y;
  EXPECT_NEAR(road.MarkerHeight(11.25, 0.0, h_x, h_y), 0.018, 1e-12);
  EXPECT_NEAR(h_x, 0.0, 1e-12);
  EXPECT_EQ(road.MarkerHeight(7.5, 0.0, h_x, h_y), 0.0);     // between
  EXPECT_EQ(road.MarkerHeight(11.25, 0.06, h_x, h_y), 0.0);  // beside
  /* on the sides, the slopes by central differences */
  const double e = 1e-6;
  const double points[3][2] = {
    {11.25 + 0.04, 0.01}, {11.25 - 0.01, -0.045}, {11.25 - 0.035, 0.038}};
  for(const double* p : points) {
    const double h = road.MarkerHeight(p[0], p[1], h_x, h_y);
    EXPECT_GT(h, 0.0);
    EXPECT_LT(h, 0.018);
    double a, b;
    const double dx = (road.MarkerHeight(p[0] + e, p[1], a, b) -
                       road.MarkerHeight(p[0] - e, p[1], a, b)) /
                      (2.0 * e);
    const double dy = (road.MarkerHeight(p[0], p[1] + e, a, b) -
                       road.MarkerHeight(p[0], p[1] - e, a, b)) /
                      (2.0 * e);
    EXPECT_NEAR(h_x, dx, 1e-5);
    EXPECT_NEAR(h_y, dy, 1e-5);
  }
  /* none without a spacing */
  shift::core::terrain::Road plain;
  ReadRoad(plain, {0.0, 0.0, 60.0, 0.0}, 6.8);
  plain.Validate("t");
  plain.PlaceMarkers();
  EXPECT_EQ(plain.get_marker_count(), 0u);
  EXPECT_EQ(plain.MarkerHeight(3.75, 0.0, h_x, h_y), 0.0);
}

/* recessed markers in staggered pairs beside the middle, as on a road
plowed of snow (Caltrans Standard Plan A20D, Type 2 recess): the right one
(+y, z down) at the station, the left one a stagger further along, each top recess_depth
- marker_height below the surface on a floor recess_depth deep, the recess
rising to the surface at its ends, and slopes that match the height's
differences */
TEST(Terrain, RoadRecessedMarkers) {
  shift::core::terrain::Road road;
  Json::Value json(Json::objectValue);
  json["points"] = Json::Value(Json::arrayValue);
  for(double v : {0.0, 0.0, 30.0, 0.0, 60.0, 0.0}) {
    json["points"].append(v);
  }
  json["width"] = 6.8;
  json["marker_spacing"] = 7.5;
  json["marker_offset"] = 0.3;
  json["marker_stagger"] = 0.5;
  json["marker_length"] = 0.057;
  json["marker_width"] = 0.119;
  json["marker_height"] = 0.0103;
  json["recess_length"] = 1.524;
  json["recess_flat"] = 0.305;
  json["recess_width"] = 0.146;
  json["recess_depth"] = 0.0127;
  road.ReadJSON(json);
  road.Validate("t");
  road.PlaceMarkers();
  EXPECT_EQ(road.get_marker_count(), 16u); // 8 pairs
  double h_x, h_y;
  /* the tops: the right at 11.25 m, the left at 11.75 m */
  EXPECT_NEAR(road.MarkerHeight(11.25, 0.3, h_x, h_y), -0.0024, 1e-12);
  EXPECT_NEAR(road.MarkerHeight(11.75, -0.3, h_x, h_y), -0.0024, 1e-12);
  EXPECT_NEAR(h_x, 0.0, 1e-12);
  EXPECT_NEAR(h_y, 0.0, 1e-12);
  /* the floors beside them and before them, the surface beyond the ends,
  between the pair and outside the walls */
  EXPECT_NEAR(road.MarkerHeight(11.25 + 0.1, 0.3, h_x, h_y), -0.0127, 1e-12);
  EXPECT_NEAR(road.MarkerHeight(11.25, 0.3 + 0.06, h_x, h_y), -0.0127,
              1e-12);
  EXPECT_EQ(road.MarkerHeight(11.25 + 0.77, 0.3, h_x, h_y), 0.0);
  EXPECT_EQ(road.MarkerHeight(11.25, 0.0, h_x, h_y), 0.0);
  EXPECT_EQ(road.MarkerHeight(11.25, 0.3 + 0.074, h_x, h_y), 0.0);
  /* half way up the taper, a smoothstep, half as deep */
  EXPECT_NEAR(road.MarkerHeight(11.75 - 0.5 * (0.1525 + 0.762), -0.3, h_x,
                                h_y),
              -0.5 * 0.0127, 1e-12);
  EXPECT_LT(h_x, 0.0); // falling toward the floor, forward along
  /* on the taper, the walls and the sides of a marker, the slopes by
  central differences */
  const double e = 1e-6;
  const double points[4][2] = {{11.25 + 0.4, 0.31},
                               {11.25 - 0.2, 0.3 - 0.069},
                               {11.75 + 0.02, -0.3 + 0.05},
                               {11.75 - 0.6, -0.3 + 0.071}};
  for(const double* p : points) {
    const double h = road.MarkerHeight(p[0], p[1], h_x, h_y);
    EXPECT_LT(h, 0.0);
    double a, b;
    const double dx = (road.MarkerHeight(p[0] + e, p[1], a, b) -
                       road.MarkerHeight(p[0] - e, p[1], a, b)) /
                      (2.0 * e);
    const double dy = (road.MarkerHeight(p[0], p[1] + e, a, b) -
                       road.MarkerHeight(p[0], p[1] - e, a, b)) /
                      (2.0 * e);
    EXPECT_NEAR(h_x, dx, 1e-5);
    EXPECT_NEAR(h_y, dy, 1e-5);
  }
  /* domes, in pairs side by side: the top of the left one, half way out,
  the slopes, and nothing between them; an unknown shape is refused */
  Json::Value domes = json;
  domes.removeMember("recess_depth");
  domes["marker_shape"] = "dome";
  domes["marker_spacing"] = 0.9144;
  domes["marker_offset"] = 0.065;
  domes["marker_stagger"] = 0.0;
  domes["marker_length"] = 0.102;
  domes["marker_height"] = 0.018;
  shift::core::terrain::Road dotted;
  dotted.ReadJSON(domes);
  dotted.Validate("t");
  dotted.PlaceMarkers();
  EXPECT_TRUE(dotted.get_marker_dome());
  const double first = 0.5 * 0.9144;
  EXPECT_NEAR(dotted.MarkerHeight(first, 0.065, h_x, h_y), 0.018, 1e-12);
  EXPECT_NEAR(dotted.MarkerHeight(first, -0.065, h_x, h_y), 0.018, 1e-12);
  const double s = 0.5;
  EXPECT_NEAR(dotted.MarkerHeight(first + s * 0.051, 0.065, h_x, h_y),
              0.018 * std::pow(1.0 - s * s, 1.5), 1e-12);
  EXPECT_EQ(dotted.MarkerHeight(first, 0.0, h_x, h_y), 0.0);
  EXPECT_EQ(dotted.MarkerHeight(first + 0.4572, 0.065, h_x, h_y), 0.0);
  const double on_domes[2][2] = {{first + 0.02, 0.065 + 0.03},
                                 {first - 0.03, -0.065 + 0.01}};
  for(const double* p : on_domes) {
    const double h = dotted.MarkerHeight(p[0], p[1], h_x, h_y);
    EXPECT_GT(h, 0.0);
    double a, b;
    EXPECT_NEAR(h_x, (dotted.MarkerHeight(p[0] + e, p[1], a, b) -
                      dotted.MarkerHeight(p[0] - e, p[1], a, b)) / (2.0 * e),
                1e-5);
    EXPECT_NEAR(h_y, (dotted.MarkerHeight(p[0], p[1] + e, a, b) -
                      dotted.MarkerHeight(p[0], p[1] - e, a, b)) / (2.0 * e),
                1e-5);
  }
  domes["marker_shape"] = "cone";
  shift::core::terrain::Road cones;
  cones.ReadJSON(domes);
  EXPECT_THROW(cones.Validate("t"), shift::core::Exception);
  /* a recess shallower than its marker is refused */
  json["recess_depth"] = 0.005;
  shift::core::terrain::Road shallow;
  shallow.ReadJSON(json);
  EXPECT_THROW(shallow.Validate("t"), shift::core::Exception);
}

/* the asphalt berms of a road: the section of Caltrans Type D (6 in. high,
its crest 1 ft 8 in. and its base 2 ft 2 in. from its toe at the edge) on
the right of the middle (+y here, z down) from 20 to 60 m and on the left
from 30 to 40 m, its faces and rounded crest as given, its ends rising over
Road::kBermTaper, nothing on the road, beyond it or off its stretches, and
slopes that match the height's differences */
TEST(Terrain, RoadBerms) {
  Json::Value json(Json::objectValue);
  json["points"] = Json::Value(Json::arrayValue);
  for(double v : {0.0, 0.0, 50.0, 0.0, 100.0, 0.0}) {
    json["points"].append(v);
  }
  json["width"] = 6.8;
  json["berms"] = Json::Value(Json::arrayValue);
  for(double v : {1.0, 20.0, 60.0, -1.0, 30.0, 40.0}) {
    json["berms"].append(v);
  }
  shift::core::terrain::Road road;
  road.ReadJSON(json);
  road.Validate("t");
  road.PlaceMarkers();
  EXPECT_EQ(road.get_marker_count(), 0u);
  const double edge = 3.4, height = 0.1524, crest = 0.508, base = 0.6604;
  const double rise = height / crest, fall = height / (base - crest);
  const double r = shift::core::terrain::Road::kBermRound;
  double h_x, h_y;
  /* the front face, the rounded crest and the back face */
  EXPECT_NEAR(road.MarkerHeight(45.0, edge + 0.25, h_x, h_y), rise * 0.25,
              1e-12);
  EXPECT_NEAR(h_x, 0.0, 1e-12);
  EXPECT_NEAR(h_y, rise, 1e-12);
  EXPECT_NEAR(road.MarkerHeight(45.0, edge + crest, h_x, h_y),
              height - (rise + fall) * r / 4.0, 1e-12);
  EXPECT_NEAR(road.MarkerHeight(45.0, edge + 0.6, h_x, h_y),
              height - fall * (0.6 - crest), 1e-12);
  EXPECT_NEAR(h_y, -fall, 1e-12);
  /* the left side mirrored */
  EXPECT_NEAR(road.MarkerHeight(35.0, -edge - 0.25, h_x, h_y), rise * 0.25,
              1e-12);
  EXPECT_NEAR(h_y, -rise, 1e-12);
  /* nothing on the road, beyond the back, off the stretches */
  EXPECT_EQ(road.MarkerHeight(45.0, edge - 0.1, h_x, h_y), 0.0);
  EXPECT_EQ(road.MarkerHeight(45.0, edge + base + 0.1, h_x, h_y), 0.0);
  EXPECT_EQ(road.MarkerHeight(10.0, edge + 0.25, h_x, h_y), 0.0);
  EXPECT_EQ(road.MarkerHeight(65.0, edge + 0.25, h_x, h_y), 0.0);
  EXPECT_EQ(road.MarkerHeight(45.0, -edge - 0.25, h_x, h_y), 0.0);
  /* half way up the taper, half the height */
  const double taper = shift::core::terrain::Road::kBermTaper;
  EXPECT_NEAR(road.MarkerHeight(20.0 + 0.5 * taper, edge + 0.25, h_x, h_y),
              0.5 * rise * 0.25, 1e-12);
  EXPECT_GT(h_x, 0.0);
  /* the slopes against central differences: on the faces, about the
  corners and on the tapers, both sides */
  const double points[][2] = {
    {45.0, edge + 0.01},       {45.0, edge - 0.01},
    {45.0, edge + crest - 0.02}, {45.0, edge + crest + 0.015},
    {45.0, edge + base - 0.01}, {20.4, edge + 0.3},
    {59.3, edge + 0.55},       {30.8, -edge - 0.2},
    {39.6, -edge - 0.5}};
  const double e = 1e-6;
  for(const auto& p : points) {
    const double h = road.MarkerHeight(p[0], p[1], h_x, h_y);
    EXPECT_GT(h, 0.0) << p[0] << ", " << p[1];
    double a, b;
    EXPECT_NEAR(h_x, (road.MarkerHeight(p[0] + e, p[1], a, b) -
                      road.MarkerHeight(p[0] - e, p[1], a, b)) / (2.0 * e),
                1e-5);
    EXPECT_NEAR(h_y, (road.MarkerHeight(p[0], p[1] + e, a, b) -
                      road.MarkerHeight(p[0], p[1] - e, a, b)) / (2.0 * e),
                1e-5);
  }
  /* overlapping stretches of a side, a side that is not 1 or -1, and a base
  that leaves no back face are refused */
  for(const auto& berms : {std::vector<double>{1.0, 0.0, 10.0, 1.0, 5.0, 8.0},
                           std::vector<double>{0.0, 0.0, 10.0},
                           std::vector<double>{1.0, 0.0, 10.0, -1.0}}) {
    Json::Value bad = json;
    bad["berms"] = Json::Value(Json::arrayValue);
    for(double v : berms) {
      bad["berms"].append(v);
    }
    shift::core::terrain::Road refused;
    refused.ReadJSON(bad);
    EXPECT_THROW(refused.Validate("t"), shift::core::Exception);
  }
  Json::Value flat = json;
  flat["berm_base"] = 0.5;
  shift::core::terrain::Road refused;
  refused.ReadJSON(flat);
  EXPECT_THROW(refused.Validate("t"), shift::core::Exception);
}
