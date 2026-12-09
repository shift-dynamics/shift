/* a sparse terrain (a tiled TIFF that leaves tiles out) in the viewer
(gui::Simulation): the scene holds only its tiles with control points, and
its mesh has triangles only where the terrain has a surface */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <tiffio.h>

#include "shift/core/context.h"
#include "shift/core/terrain/basic.h"
#include "shift/core/terrain/material_map.h"
#include "shift/core/terrain/road.h"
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

/* an 8 bit TIFF of channels channels, tiled 128 by 128: its first image
width by height and, if reduced, a reduced image of half the size after it;
the tile at column skip, row 0 of the first image left out (-1 for none),
and sample (c, r) of channel k of image l value(l, c, r, k) */
static void WriteImageTiff(const std::string& path, int width, int height,
                           int channels, int skip,
                           int (*value)(int, int, int, int)) {
  const int size = 128;
  TIFF* tiff = TIFFOpen(path.c_str(), "w");
  ASSERT_NE(tiff, nullptr);
  for(int l = 0; l < 2; l++) {
    const int w = width >> l, h = height >> l;
    if(l > 0) {
      TIFFSetField(tiff, TIFFTAG_SUBFILETYPE, FILETYPE_REDUCEDIMAGE);
    }
    TIFFSetField(tiff, TIFFTAG_IMAGEWIDTH, w);
    TIFFSetField(tiff, TIFFTAG_IMAGELENGTH, h);
    TIFFSetField(tiff, TIFFTAG_SAMPLESPERPIXEL, channels);
    TIFFSetField(tiff, TIFFTAG_BITSPERSAMPLE, 8);
    TIFFSetField(tiff, TIFFTAG_SAMPLEFORMAT, SAMPLEFORMAT_UINT);
    TIFFSetField(tiff, TIFFTAG_PHOTOMETRIC,
                 channels >= 3 ? PHOTOMETRIC_RGB : PHOTOMETRIC_MINISBLACK);
    if(channels == 4) {
      const uint16_t extra = EXTRASAMPLE_UNASSALPHA;
      TIFFSetField(tiff, TIFFTAG_EXTRASAMPLES, 1, &extra);
    }
    TIFFSetField(tiff, TIFFTAG_PLANARCONFIG, PLANARCONFIG_CONTIG);
    TIFFSetField(tiff, TIFFTAG_TILEWIDTH, size);
    TIFFSetField(tiff, TIFFTAG_TILELENGTH, size);
    std::vector<uint8_t> tile(size_t(size) * size * size_t(channels));
    for(int row = 0; row < h; row += size) {
      for(int column = 0; column < w; column += size) {
        if(l == 0 && column == skip && row == 0) {
          continue;
        }
        for(int r = 0; r < size; r++) {
          for(int c = 0; c < size; c++) {
            for(int k = 0; k < channels; k++) {
              tile[(size_t(r) * size + c) * size_t(channels) + k] =
                uint8_t(value(l, column + c, row + r, k));
            }
          }
        }
        ASSERT_GE(TIFFWriteTile(tiff, tile.data(), column, row, 0, 0), 0);
      }
    }
    ASSERT_TRUE(TIFFWriteDirectory(tiff));
  }
  TIFFClose(tiff);
}

static int ImageValue(int l, int c, int r, int k) {
  return k == 3 ? 200 : (10 * l + c + 3 * r + 7 * k) % 256;
}

static int MaterialValue(int, int, int, int) {
  return 0;
}

static int HeightValue(int l, int c, int r, int) {
  return (5 * l + c + 2 * r) % 9;
}

/* the aerial image over a material map: the levels of the scene's map, the
box of the blocks of each, its samples packed red first, 0 where the tile
left out is; its heights over the same boxes */
TEST(SparseTerrainScene, MaterialMapImage) {
  const std::string dir = testing::TempDir();
  const std::string map = dir + "/image_scene.tiff";
  const std::string materials = dir + "/image_scene_materials.tiff";
  const std::string image = dir + "/image_scene_image.tiff";
  const std::string heights = dir + "/image_scene_heights.tiff";
  const std::string model = dir + "/image_scene.json";
  WriteSparseTiff(map);
  WriteImageTiff(materials, 384, 256, 1, -1, MaterialValue);
  // the first image 384 x 256, its tile (128, 0) left out; then 192 x 128
  WriteImageTiff(image, 384, 256, 4, 128, ImageValue);
  WriteImageTiff(heights, 384, 256, 1, -1, HeightValue);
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
  "surface_materials": [{"name": "soil"}],
  "terrain": [{"type": "basic", "name": "map", "filename": "image_scene.tiff",
               "parent": [["fixed"], "terrain"], "x_scale": 0.5,
               "y_scale": 0.25,
               "material_map": {"filename": "image_scene_materials.tiff",
                 "x_scale": 0.5, "y_scale": 0.25,
                 "materials": [{"value": 0, "material": "soil"}],
                 "image": {"filename": "image_scene_image.tiff",
                           "x_scale": 0.5, "y_scale": 0.25,
                           "height_filename": "image_scene_heights.tiff",
                           "height_scale": 0.2}}}],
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
  ASSERT_EQ(scene.material_maps.size(), 1u);
  const shift::gui::SceneMaterialMap& m = scene.material_maps[0];
  EXPECT_FLOAT_EQ(m.image_x_scale, 0.5f);
  EXPECT_FLOAT_EQ(m.image_y_scale, 0.25f);
  ASSERT_EQ(m.image.size(), 2u);
  auto packed = [](int l, int c, int r) {
    uint32_t word = 0;
    for(int k = 0; k < 4; k++) {
      word |= uint32_t(ImageValue(l, c, r, k)) << (8 * k);
    }
    return word;
  };
  /* the first level: its box all of it, the tile left out 0 */
  const auto& fine = m.image[0];
  EXPECT_EQ(fine.i0, 0);
  EXPECT_EQ(fine.j0, 0);
  ASSERT_EQ(fine.width, 384);
  ASSERT_EQ(fine.height, 256);
  EXPECT_EQ(fine.pixels[size_t(5) * 384 + 300], packed(0, 300, 5));
  EXPECT_EQ(fine.pixels[size_t(200) * 384 + 140], packed(0, 140, 200));
  EXPECT_EQ(fine.pixels[size_t(5) * 384 + 140], 0u);
  /* the reduced image */
  const auto& coarse = m.image[1];
  ASSERT_EQ(coarse.width, 192);
  ASSERT_EQ(coarse.height, 128);
  EXPECT_EQ(coarse.pixels[size_t(100) * 192 + 150], packed(1, 150, 100));
  /* the heights, at the samples of each level's box */
  EXPECT_FLOAT_EQ(m.image_height_scale, 0.2f);
  ASSERT_EQ(fine.heights.size(), fine.pixels.size());
  ASSERT_EQ(coarse.heights.size(), coarse.pixels.size());
  EXPECT_EQ(fine.heights[size_t(5) * 384 + 300], HeightValue(0, 300, 5, 0));
  EXPECT_EQ(fine.heights[size_t(200) * 384 + 140],
            HeightValue(0, 140, 200, 0));
  EXPECT_EQ(coarse.heights[size_t(100) * 192 + 150],
            HeightValue(1, 150, 100, 0));
  std::remove(map.c_str());
  std::remove(materials.c_str());
  std::remove(image.c_str());
  std::remove(heights.c_str());
  std::remove(model.c_str());
}

/* the roads of a material map in the scene: their lines at the distances
of terrain::Road, the middle as pieces, and the grid listing, for a point
across the road, the piece nearest it */
TEST(SparseTerrainScene, MaterialMapRoads) {
  const std::string dir = testing::TempDir();
  const std::string map = dir + "/road_scene.tiff";
  const std::string materials = dir + "/road_scene_materials.tiff";
  const std::string model = dir + "/road_scene.json";
  WriteSparseTiff(map);
  WriteImageTiff(materials, 384, 256, 1, -1, MaterialValue);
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
  "surface_materials": [{"name": "soil"}],
  "terrain": [{"type": "basic", "name": "map", "filename": "road_scene.tiff",
               "parent": [["fixed"], "terrain"], "x_scale": 0.5,
               "y_scale": 0.25,
               "material_map": {"filename": "road_scene_materials.tiff",
                 "x_scale": 0.5, "y_scale": 0.25,
                 "materials": [{"value": 0, "material": "soil"}],
                 "roads": [{"points": [10, 5, 60, 20, 100, 10, 120, 40,
                                       150, 45, 180, 30],
                            "width": 6.8,
                            "center_color": [0.7, 0.4, 0.0],
                            "edge_color": [0.8, 0.8, 0.8],
                            "marker_spacing": 8.0},
                           {"points": [10, 40, 40, 42, 60, 45],
                            "width": 6.8, "center_line": false}]}}],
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
  ASSERT_EQ(scene.material_maps.size(), 1u);
  const shift::gui::SceneMaterialMap& m = scene.material_maps[0];
  ASSERT_EQ(m.roads.size(), 2u);
  const auto& road = m.roads[0];
  EXPECT_FLOAT_EQ(road.center_width, 0.1f);
  EXPECT_FLOAT_EQ(m.roads[1].center_width, 0.f); // no double line
  EXPECT_FLOAT_EQ(road.marker_spacing, 8.f);
  EXPECT_FLOAT_EQ(m.roads[1].marker_spacing, 0.f); // no markers
  /* the terrain's surface rises over the first marker, 4 m along the road
  from its first point (10, 5), toward (60, 20) */
  {
    const auto& terrains = simulation.get_context()->get_active_terrain();
    ASSERT_FALSE(terrains.empty());
    const auto* map =
      dynamic_cast<const shift::core::terrain::Basic*>(terrains[0])
        ->get_material_map();
    ASSERT_NE(map, nullptr);
    EXPECT_TRUE(map->has_markers());
    const shift::core::terrain::Road* first = map->get_roads()[0];
    const std::vector<double> line = first->Polyline(
      shift::core::terrain::Road::kPolylineTolerance,
      shift::core::terrain::Road::kPolylineLongest);
    // the point 4 m along the polyline
    double left = 4.0, x = line[0], y = line[1];
    for(size_t k = 0; k + 3 < line.size(); k += 2) {
      const double l = std::hypot(line[k + 2] - line[k],
                                  line[k + 3] - line[k + 1]);
      if(l >= left) {
        x = line[k] + (line[k + 2] - line[k]) * left / l;
        y = line[k + 1] + (line[k + 3] - line[k + 1]) * left / l;
        break;
      }
      left -= l;
    }
    double h_x, h_y;
    EXPECT_NEAR(map->MarkerHeight(x, y, h_x, h_y), 0.018, 1e-9);
    // the terrain frame is the world's: the surface 18 mm above the map
    // (z down)
    const auto* basic =
      dynamic_cast<const shift::core::terrain::Basic*>(terrains[0]);
    const ksl_vec3_t on = {{x, y, -5.0}};
    ksl_vec3_t surface, n;
    ASSERT_TRUE(terrains[0]->Query(on, surface, n));
    double z_x, z_y;
    EXPECT_NEAR(surface.z, basic->LocalZ(x, y, z_x, z_y) - 0.018, 1e-9);
  }
  EXPECT_FLOAT_EQ(road.half_width, 3.4f);
  EXPECT_FLOAT_EQ(road.center_line, 0.1f);    // gap 0.1, lines 0.1 wide
  EXPECT_FLOAT_EQ(road.edge_line, 3.19f);     // 0.15 in, 0.12 wide
  EXPECT_FLOAT_EQ(road.center_color.x, 0.7f);
  EXPECT_FLOAT_EQ(road.edge_color.z, 0.8f);
  const size_t pieces = m.road_piece_road.size();
  ASSERT_GT(pieces, 10u);
  ASSERT_EQ(m.road_pieces.size(), 4 * pieces);
  EXPECT_EQ(road.material, 0); // the map's one material under it
  /* each piece starts where the one before ends, along its road */
  ASSERT_EQ(m.road_piece_station.size(), pieces);
  EXPECT_FLOAT_EQ(m.road_piece_station[0], 0.f);
  for(size_t k = 1; k < pieces; k++) {
    if(m.road_piece_road[k] != m.road_piece_road[k - 1]) {
      EXPECT_FLOAT_EQ(m.road_piece_station[k], 0.f);
      continue;
    }
    const float* p = &m.road_pieces[4 * (k - 1)];
    EXPECT_NEAR(m.road_piece_station[k] - m.road_piece_station[k - 1],
                std::hypot(p[2] - p[0], p[3] - p[1]), 1e-3f);
  }
  ASSERT_GT(m.road_cell, 0.f);
  const size_t cells = size_t(m.road_cells_x) * size_t(m.road_cells_y);
  ASSERT_EQ(m.road_cell_start.size(), cells + 1);
  ASSERT_EQ(size_t(m.road_cell_start.back()), m.road_cell_pieces.size());

  auto distance = [&](size_t k, float x, float y) {
    const float* p = &m.road_pieces[4 * k];
    const float bx = p[2] - p[0], by = p[3] - p[1];
    const float t = std::clamp(((x - p[0]) * bx + (y - p[1]) * by) /
                                 std::max(bx * bx + by * by, 1e-12f),
                               0.f, 1.f);
    return std::hypot(x - p[0] - t * bx, y - p[1] - t * by);
  };
  /* across the road at the middle of every piece, out to its edges */
  int checked = 0;
  for(size_t k = 0; k < pieces; k++) {
    const float* p = &m.road_pieces[4 * k];
    const float length = std::hypot(p[2] - p[0], p[3] - p[1]);
    const float nx = -(p[3] - p[1]) / length, ny = (p[2] - p[0]) / length;
    for(float u : {-3.4f, -3.19f, -1.0f, 0.1f, 2.0f, 3.19f, 3.4f}) {
      const float x = 0.5f * (p[0] + p[2]) + u * nx;
      const float y = 0.5f * (p[1] + p[3]) + u * ny;
      float nearest = 1e30f;
      for(size_t e = 0; e < pieces; e++) {
        nearest = std::min(nearest, distance(e, x, y));
      }
      const int i = int(std::floor((x - m.road_origin[0]) / m.road_cell));
      const int j = int(std::floor((y - m.road_origin[1]) / m.road_cell));
      ASSERT_TRUE(i >= 0 && j >= 0 && i < m.road_cells_x &&
                  j < m.road_cells_y);
      const size_t c = size_t(j) * size_t(m.road_cells_x) + size_t(i);
      float listed = 1e30f;
      for(int32_t e = m.road_cell_start[c]; e < m.road_cell_start[c + 1];
          e++) {
        listed = std::min(listed,
                          distance(size_t(m.road_cell_pieces[size_t(e)]), x,
                                   y));
      }
      EXPECT_FLOAT_EQ(listed, nearest) << "piece " << k << " at " << u;
      EXPECT_NEAR(nearest, std::fabs(u), 0.01f);
      checked++;
    }
  }
  EXPECT_EQ(checked, int(7 * pieces));
}
