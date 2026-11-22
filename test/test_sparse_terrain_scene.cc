/* a sparse terrain (a tiled TIFF that leaves tiles out) in the viewer
(gui::Simulation): the scene holds only its tiles with control points, and
its mesh has triangles only where the terrain has a surface */

#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <tiffio.h>

#include "shift/core/context.h"
#include "shift/gui/simulation.h"

/* 3 x 2 tiles of 128 samples, without tile (1, 0), on the plane
z = 0.05 x - 0.08 y + 0.1 at 0.5 m by 0.25 m */
static void WriteSparseTiff(const std::string& path) {
  const int width = 384, height = 256, size = 128;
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
  std::vector<float> tile(size_t(size) * size);
  for(int row = 0; row < height; row += size) {
    for(int column = 0; column < width; column += size) {
      if(column == size && row == 0) {
        continue;
      }
      for(int r = 0; r < size; r++) {
        for(int c = 0; c < size; c++) {
          tile[size_t(r) * size + c] =
            float(0.05 * 0.5 * (column + c) - 0.08 * 0.25 * (row + r) + 0.1);
        }
      }
      ASSERT_GE(TIFFWriteTile(tiff, tile.data(), column, row, 0, 0), 0);
    }
  }
  TIFFClose(tiff);
}

TEST(SparseTerrainScene, TilesAndMesh) {
  const std::string dir = testing::TempDir();
  const std::string map = dir + "/sparse_scene.tiff";
  const std::string model = dir + "/sparse_scene.json";
  WriteSparseTiff(map);
  {
    std::ofstream file(model);
    file << R"({
  "model_parameters": {
    "version": "0.2",
    "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
              "time": "seconds"},
    "gravity": [0.0, 0.0, 9.81],
    "solvers": [{"type": "rnca"}],
    "integrators": [{"type": "ode113", "time_span": 0.0, "time_step": 0.01,
                     "relative_error": 1e-6, "absolute_error": 1e-6}]
  },
  "frames": [{"name": "terrain", "T": [0, 0, 0]}],
  "terrain": [{"type": "basic", "name": "map", "filename": "sparse_scene.tiff",
               "parent": [["fixed"], "terrain"], "x_scale": 0.5,
               "y_scale": 0.25}],
  "assemblies": [{"name": "a",
    "bodies": [{"name": "box", "center_of_mass": [0, 0, 0],
                "inertia": {"mass": 1, "Ixx": 1, "Iyy": 1, "Izz": 1,
                            "Ixy": 0, "Iyz": 0, "Izx": 0}}],
    "joints": [{"name": "slide", "type": "prismatic",
                "parent": [["fixed"], "origin"],
                "child": [["box"], "origin"], "axis": [0, 0, 1],
                "initial_displacement": -1.0}]
  }]
})";
  }
  shift::gui::Simulation simulation;
  simulation.Load(model);
  const auto& scene = simulation.get_scene();
  ASSERT_EQ(scene.terrains.size(), 1u);
  const shift::gui::SceneTerrain& t = scene.terrains[0];
  EXPECT_EQ(t.width, 384);
  EXPECT_EQ(t.height, 256);
  ASSERT_EQ(t.tile_size, 128);
  /* the tiles, x fastest: all but (1, 0), each 128 x 128 */
  const std::vector<int32_t> table = {0, -1, 1, 2, 3, 4};
  EXPECT_EQ(t.tile_table, table);
  ASSERT_EQ(t.z.size(), size_t(5) * 128 * 128);
  /* control point (2, 3) of tile (2, 1), the fourth stored: on the plane,
  whose B-spline control points are its samples */
  const int i = 256 + 2, j = 128 + 3;
  EXPECT_NEAR(t.z[size_t(4) * 128 * 128 + 3 * 128 + 2],
              0.05 * 0.5 * i - 0.08 * 0.25 * j + 0.1, 1e-5);
  /* the triangles of the mesh: on the plane, none over the tile left out */
  ASSERT_GE(t.mesh_index, 0);
  const shift::gui::SceneMesh& mesh = scene.meshes[size_t(t.mesh_index)];
  ASSERT_FALSE(mesh.indices.empty());
  for(uint32_t k : mesh.indices) {
    const shift::gui::Vertex& v = mesh.vertices[k];
    const double x = v.position[0], y = v.position[1];
    EXPECT_FALSE(x > 64.0 && x < 127.5 && y < 31.75) << x << " " << y;
    EXPECT_NEAR(v.position[2], 0.05 * x - 0.08 * y + 0.1, 1e-4);
  }
  std::remove(map.c_str());
  std::remove(model.c_str());
}
