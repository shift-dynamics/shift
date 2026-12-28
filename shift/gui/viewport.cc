#include "shift/gui/viewport.h"
#include "shift/gui/lamp_shadow.h"
#include "shift/gui/overlay_layer.h"

#include "shift/core/gpu/device.h"
#include "shift/core/log.h"
#include "shift/gui/opacity_micromap.h"

#include "shift/core/context.h"
#include "shift/core/terrain/base.h"
#include "shift/core/terrain/basic.h"

#include "shift/gui/environment.h"
#include "shift/gui/liquid_optics.h"
#include "shift/gui/simulation.h"

#include <QExposeEvent>
#include <QFile>
#include <QGuiApplication>
#include <QMouseEvent>
#include <QPlatformSurfaceEvent>
#include <QVulkanFunctions>
#include <QVulkanInstance>
#include <QWheelEvent>
#include <qpa/qplatformwindow.h>
#include <rhi/qrhi.h>
#include <rhi/qrhi_platform.h>
#include <rhi/qshader.h>

#include <QFloat16>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <initializer_list>
#include <limits>
#include <map>
#include <vector>

namespace shift {
namespace gui {

static constexpr int kRtMaxFrames = 1024; //!< accumulated samples per pixel
/* the ray traced liquid (liquid.glsl): the voxels of its field at most, the
voxels along a brick's edge, the photons along a side of the sun's rectangle
in a frame and the entries of the caustics' hash table (a power of 2) */
static constexpr int kLiquidVoxels = 1 << 23;
static constexpr int kLiquidBrick = 8;
static constexpr int kCausticSide = 512;
static constexpr int kCausticEntries = 1 << 20;
/* the most photons along a side of the sun's rectangle, with the still
water's caustics */
static constexpr int kMostCausticSide = 2048;
static constexpr int kAtrousIterations = 5;  //!< steps 1, 2, 4, 8, 16
// maximum SVGF history: short while bodies move (less ghosting), longer when
// only the camera moves (reprojection is exact for a static scene)
static constexpr float kHistoryMoving = 12.f;
static constexpr float kHistoryCamera = 32.f;
static constexpr float kHistoryStatic = 64.f;
// a static view blends from the denoised image into the exact progressive
// mean between these numbers of accumulated frames
static constexpr float kBlendStart = 4.f;
static constexpr float kBlendEnd = 256.f;

/*! particles colored by their speed at least this opaque hide what is behind
 * them (Viewport::set_particle_speed_colors) */
static constexpr float kParticleSolidOpacity = 0.5f;

// uniform and storage buffer layouts, keep in sync with the shaders

/*! the stars' uniforms (stars.vert) */
struct StarUniforms {
  float view_projection[16];
  float viewport[4]; // width, height (pixels), exposure (stops), tone curve
  float params[4];   // sigma (pixels) of a faint star; 1: ray traced
};

/*! sigma of the spot of a faint star (pixels) */
static constexpr float kStarSigma = 0.7f;

struct FrameUniforms {
  float view_projection[16];
  float inverse_view_projection[16];
  float camera_position[4];
  float sun_direction[4];
  float sun_color[4];
  float sky_zenith[4]; // w = exposure (stops), see tonemap.glsl
  float sky_horizon[4]; // w = tone curve (0 Reinhard, 1 ACES)
  float floor_params[4];
  float floor_frame[16]; // column major: axes u, v, normal, origin
  float fog_params[4]; // density, height falloff, height, 1 if any fog
  float fog_color[4];
  float water_params[4]; // height (up), wave height, wavelength, 1 if water
  float water_wave[4];   // direction of travel (x, y), time
  float water_color[4];
  float water_extinction[4];
  // the colors of the stress drawn on flexible bodies (set_color_map),
  // sRGB; only mesh.frag declares them
  float color_map[shift::gui::Viewport::kColorMapSamples][4];
  float section[4]; // the section's normal, its plane's offset (mesh.frag)
};

/*! the soil surface over SPH particles, see fluid_common.glsl */
struct FluidUniforms {
  float view_projection[16];
  float inverse_view_projection[16];
  float camera_position[4]; // w: 1 if clip space depth runs 0 to 1
  float camera_forward[4];
  float particles[4];     // radius, pixels per unit length at unit depth
  float filter_params[4]; // blur radius, its range in depth beyond a slant,
                          // its largest radius in pixels
  float section[4];    // as in FrameUniforms
  float liquid[4];     // 1 for a liquid, the roughness of its surface
  float indices[4];    // a liquid's refractive indices of the channels
  float absorption[4]; // a liquid's absorption coefficients (1/m)
  float still[4];      // still water around a liquid: level, 1 if any,
                       // the absorbing zone's width
  float still_extent[4];
  float still_box[4];
  float wave_grid[4]; // the waves on it (WaveUniforms)
  float wave_dims[4];
};

/*! the roughness of the surface of a liquid: a liquid at rest is smooth
 * to well below the wavelength of light; the least roughness the raster
 * shading uses (mesh.frag clamps to it) keeps the sun a small highlight */
static constexpr float kLiquidRoughness = 0.05f;

/*! the surface over SPH particles: the blur's radius and its range in
 * depth beyond that of a slant, in radii of the particles drawn; the
 * strides of its levels in pixels, an even number of them so that the last
 * writes fluid_depth_[0]: doubling to the largest, then fine again, which
 * takes out what the sparse samples of the coarse levels leave between
 * neighbouring pixels (the normals are found from them); and its largest
 * radius (fluid_blur.frag) */
static constexpr float kFluidBlurRadius = 4.0f;
static constexpr float kFluidBlurRange = 2.0f;
static constexpr int kFluidBlurStrides[] = {1, 2, 4, 8, 16, 32, 2, 1};
static constexpr int kFluidBlurLevels =
  int(sizeof(kFluidBlurStrides) / sizeof(kFluidBlurStrides[0]));
static constexpr float kFluidBlurMaxPixels = 64.f;
static_assert(kFluidBlurLevels % 2 == 0, "the last level writes [0]");

/*! the most levels of a sparse terrain the shaders take */
static constexpr int kMaxTerrainLevels = 12;

/*! per terrain, see terrain_common.glsl */
struct TerrainUniforms {
  float pose[16];
  float extent[4];       // x, y extent (m), patches along x, y
  float tessellation[4]; // pixels per unit angle, pixels per triangle edge,
                         // maximum level
  float scale[4];        // spacing of the control points (m)
  int32_t samples[4];    // control points along x, y; 1: bicubic
  // of a sparse terrain, each level: control points along x, y, tiles
  // along x, the first entry of its table
  int32_t levels[kMaxTerrainLevels][4];
  int32_t level_count[4]; // x: levels (1 for a dense terrain)
};
static_assert(sizeof(TerrainUniforms) == 144 + 16 * kMaxTerrainLevels);

/* a terrain patch covers this many control point cells a side; the
tessellator divides it into up to kTerrainMaximumLevel segments a side */
static constexpr int kTerrainPatchCells = 4;
static constexpr float kTerrainMaximumLevel = 64.f;
static constexpr float kTerrainPixelsPerEdge = 6.f;
/* a patch of a sparse terrain is divided into this many segments a side,
half as many along a side beside a larger patch */
static constexpr int kTerrainPatchSegments = 16;
/* the most patches of a sparse terrain drawn in a view */
static constexpr int kTerrainMaximumPatches = 1 << 17;

/*! CAD tessellation and edges, see cad_uniforms.glsl */
struct CadUniforms {
  float tessellation[4]; // pixels per unit angle, pixels per triangle edge,
                         // maximum level, largest distance from the surface
                         // (pixels)
  float edges[4];        // half width of edge lines (pixels), darkening,
                         // widening of the trims (pixels)
};
static_assert(sizeof(CadUniforms) == 32);
static constexpr float kCadPixelsPerEdge = 12.f;
static constexpr float kCadMaximumLevel = 64.f;
static constexpr float kCadSagittaPixels = 0.2f;
static constexpr float kCadEdgeHalfWidth = 0.5f;
static constexpr float kCadEdgeDarkening = 0.6f;
static constexpr float kCadTrimWidening = 0.5f;

/*! the lights of the model, see lights.glsl */
struct LightData {
  float position[4];    // xyz: world position, w: type (SceneLight::Type)
  float direction[4];   // xyz: direction it shines, w: cos of cone angle
  float axis_x[4];      // xyz: x axis of its frame, w: cos of inner angle
  float diffuse[4];     // rgb: pi Kd intensity, w: IES profile or -1
  float specular[4];    // rgb: pi Ks intensity
  float attenuation[4]; // xyz: c, l, q
};
static constexpr int kMaxLights = 32;
struct LightUniforms {
  int32_t count[4]; // x: lights, y: IES profiles
  float ambient[4]; // rgb: sum of Ka
  LightData lights[kMaxLights];
};
static_assert(sizeof(LightUniforms) == 32 + kMaxLights * 96);
/*! the shadows of the lamps, as lights.glsl LampShadows takes them */
struct LampShadowUniforms {
  float atlas[4];             // x: texels along a face, y: 1 if rows count
                              // up the framebuffer, z: rows of the atlas
  float slot[kMaxLights][4];  // x: row of the atlas, -1: none; y: near,
                              // z: far
};
static_assert(sizeof(LampShadowUniforms) == 16 + kMaxLights * 16);

/*! per mesh, at a dynamic offset */
struct MaterialUniforms {
  float albedo[4];   // w = normal map scale
  float material[4]; // x = metallic, y = roughness, z = triplanar (2: hex-tiled
                     // too),
                     // w = 1 / texture scale
  int32_t layers[4]; // base color, metallic roughness, normal; -1: none;
                     // w = holes used
  float variation[4]; // x = 1: vary the tiles of triplanar textures, y =
                      // material map + 1, z = alpha cutoff (0: opaque),
                      // w = opacity (1: opaque)
  int32_t surface_layers[4]; // base color and normal of surfaces 0 and 1
  float surface[2][4]; // x = 1 / texture scale, y = normal scale, z = noise
                       // level, w = 1 / patch size
  float emission[4]; // rgb: factor of the base color added to the shading,
                     // w: retroreflective share (SceneMesh)
  float holes[4][4]; // of a terrain, in its uv: x0, y0, x1, y1 (SceneMesh)
  float flex[4]; // x = 1: a flexible body's stress drawn (FlexUpdate)
};

/*! the material maps of the terrains, as in ground.glsl (std430), followed
 * by their samples' indices, four per 32 bit word */
struct GroundMaterialData {
  float color[4];     // rgb: factor of the texture, w = roughness factor
  float scale[4];     // x = 1 / texture scale, y = normal scale, z = height
                      // scale, w = 1: hex-tiled
  int32_t layers[4];  // base color, normal, roughness; -1: none
  float variation[4]; // x = 1 / size of its patches (0: none), y =
                      // brightness, z = hue, w = fines share
  float stones[4];    // x = coverage (0: none), y = 1 / median size, z =
                      // relief (m), w = shade
  float marks[4];     // x = darkening (0: none), y = smoothing, z = 1 /
                      // size of the fines' patches, w = share wet
};
struct GroundMapData {
  float world_to_map[16];
  float scale[4];  // x, y = 1 / spacing of the samples, z = blend width,
                   // w = side of the tiles of a sparse map, 0 if not
  int32_t size[4]; // samples along x, y; first index byte (of a sparse
                   // map, of its table of tiles), first material
  float image_scale[4]; // x, y = spacing of the image's first level (m),
                        // z = m of a unit of its heights, w = the most
                        // of them (m), 0 for none
  int32_t image[4];     // x = first word of the table of its levels, y =
                        // its levels, 0 for no image
  float road_grid[4];   // x, y = the corner of the grid of its roads
                        // (terrain frame), z = 1 / side of its squares
  int32_t roads[4];     // x = first word of the table of its roads, y = of
                        // the grid's starts, z, w = squares along x, y (w =
                        // 0 for no roads)
};
struct GroundBuffer {
  int32_t counts[4];
  float marks_grid[4]; // the tires' marks (TireMarks::Pack): x, y = the
                       // corner of their grid (world), z = 1 / side of its
                       // squares, w = the time shown (s)
  int32_t marks[4];    // squares along x, y (0: no marks), the first word
                       // of their starts and of the pieces
  GroundMapData maps[shift::gui::Scene::kMaxMaterialMaps];
  GroundMaterialData materials[shift::gui::Scene::kMaxGroundMaterials];
};
static_assert(sizeof(GroundMaterialData) == 96);
static_assert(sizeof(GroundMapData) == 160);
static_assert(sizeof(GroundBuffer) == 48 + 8 * 160 + 64 * 96);

void shift::gui::Viewport::SelectTerrainPatches(GpuTerrain& gpu,
                                                const SceneTerrain& terrain,
                                                const ksl_vec3f_t& eye,
                                                const float planes[6][4],
                                                float pixels_per_angle) {
  gpu.drawn.clear();
  const float sx = terrain.x_scale, sy = terrain.y_scale;
  const float x_end = terrain.x_extent(), y_end = terrain.y_extent();
  // the box of node (m, a, b), its z widened by a margin: the surface keeps
  // within its control points
  auto box = [&](int m, long a, long b, const TerrainTree::Node& node,
                 float lo[3], float hi[3]) {
    const float cells = std::ldexp(1.f, m);
    lo[0] = float(a) * cells * sx;
    lo[1] = float(b) * cells * sy;
    hi[0] = std::min(lo[0] + cells * sx, x_end);
    hi[1] = std::min(lo[1] + cells * sy, y_end);
    const float margin = 1.f + 0.1f * (node.z1 - node.z0);
    lo[2] = node.z0 - margin;
    hi[2] = node.z1 + margin;
  };
  // a node is divided while its segments would be longer on screen than
  // kTerrainPixelsPerEdge pixels, down to a quarter of a cell of the finest
  // level in it
  const float meters_per_pixel = 1.f / pixels_per_angle;
  auto split = [&](int m, long a, long b, const TerrainTree::Node& node) {
    if(m <= node.finest + 2) {
      return false;
    }
    float lo[3], hi[3];
    box(m, a, b, node, lo, hi);
    float d2 = 0.f;
    for(int k = 0; k < 3; k++) {
      const float d = eye.at[k] - std::clamp(eye.at[k], lo[k], hi[k]);
      d2 += d * d;
    }
    const float segment =
      std::ldexp(1.f, m) * std::max(sx, sy) / float(kTerrainPatchSegments);
    return segment > kTerrainPixelsPerEdge * meters_per_pixel *
                       std::sqrt(d2);
  };
  // whether the box is (partly) in the view
  auto visible = [&](const float lo[3], const float hi[3]) {
    for(int k = 0; k < 6; k++) {
      const float* p = planes[k];
      const float x = p[0] >= 0.f ? hi[0] : lo[0];
      const float y = p[1] >= 0.f ? hi[1] : lo[1];
      const float z = p[2] >= 0.f ? hi[2] : lo[2];
      if(p[0] * x + p[1] * y + p[2] * z + p[3] < 0.f) {
        return false;
      }
    }
    return true;
  };
  std::vector<TerrainTree::Leaf> leaves;
  gpu.tree.Leaves(2, split, leaves);
  for(const TerrainTree::Leaf& leaf : leaves) {
    float lo[3], hi[3];
    box(leaf.m, leaf.a, leaf.b, leaf.node, lo, hi);
    if(!visible(lo, hi)) {
      continue;
    }
    if(int(gpu.drawn.size() / 2) >= kTerrainMaximumPatches) {
      break;
    }
    // its corner in patches of kTerrainPatchCells, its size k (log2 of
    // those patches) and the levels of its edges u = 0, v = 0, u = 1, v = 1
    const int k = leaf.m - 2;
    const long scale = 1L << k;
    uint32_t edges = uint32_t(k);
    for(int side = 0; side < 4; side++) {
      const uint32_t level = (leaf.larger & (1 << side))
                               ? kTerrainPatchSegments / 2
                               : kTerrainPatchSegments;
      edges |= level << (4 + 7 * side);
    }
    gpu.drawn.push_back(int32_t(leaf.a * scale) |
                        (int32_t(leaf.b * scale) << 16));
    gpu.drawn.push_back(int32_t(edges));
  }
}

/*! the contents of the ground buffer for the material maps of a scene,
 * which keeps to Scene::kMaxMaterialMaps and kMaxGroundMaterials */
/*! the material maps of the scene for ground.glsl, with room for kMarkWords
 * words of the tires' marks after them if a material has marks; the first
 * of those in \p marks_word, 0 if none */
static QByteArray GroundContents(const shift::gui::Scene& scene,
                                 uint32_t& marks_word) {
  GroundBuffer header{};
  std::vector<uint8_t> bytes;
  int materials = 0;
  int map_count = 0;
  for(const auto& map : scene.material_maps) {
    if(map_count == shift::gui::Scene::kMaxMaterialMaps ||
       materials + int(map.materials.size()) >
         shift::gui::Scene::kMaxGroundMaterials) {
      break; // not in a scene from Simulation
    }
    GroundMapData& m = header.maps[map_count];
    ksl_mat4x4f_t world_to_map;
    ksl_SE3f_toMat4x4f(&map.world_to_map, &world_to_map);
    std::memcpy(m.world_to_map, world_to_map.as_array, 16 * sizeof(float));
    m.scale[0] = 1.f / map.x_scale;
    m.scale[1] = 1.f / map.y_scale;
    m.scale[2] = map.blend_width;
    m.size[0] = map.width;
    m.size[1] = map.height;
    m.size[3] = materials;
    if(map.tile_size > 0) {
      /* a sparse map: its table of tiles, a word each, the byte of the
      tile's first index in the buffer or -1, then the tiles */
      bytes.resize((bytes.size() + 3) / 4 * 4, 0);
      m.size[2] = int32_t(bytes.size());
      m.scale[3] = float(map.tile_size);
      const size_t table = bytes.size();
      const size_t tile_bytes = size_t(map.tile_size) * size_t(map.tile_size);
      bytes.resize(table + 4 * map.tile_table.size(), 0);
      const size_t data = bytes.size();
      for(size_t k = 0; k < map.tile_table.size(); k++) {
        const int32_t index = map.tile_table[k];
        const int32_t start =
          index < 0 ? -1 : int32_t(data + size_t(index) * tile_bytes);
        std::memcpy(&bytes[table + 4 * k], &start, 4);
      }
      bytes.insert(bytes.end(), map.indices.begin(), map.indices.end());
    } else {
      m.size[2] = int32_t(bytes.size());
      bytes.insert(bytes.end(), map.indices.begin(), map.indices.end());
    }
    if(!map.image.empty()) {
      /* the aerial image: a table of its levels, 6 words each (the first
      sample of its box, its samples along x and y, the word of its first
      sample, the word of its first height, four a word, -1 for none),
      then their samples and heights */
      bytes.resize((bytes.size() + 3) / 4 * 4, 0);
      const size_t table = bytes.size() / 4;
      m.image[0] = int32_t(table);
      m.image[1] = int32_t(map.image.size());
      m.image_scale[0] = map.image_x_scale;
      m.image_scale[1] = map.image_y_scale;
      m.image_scale[2] = map.image_height_scale;
      size_t first = table + 6 * map.image.size();
      std::vector<int32_t> entries;
      uint8_t highest = 0;
      for(const auto& level : map.image) {
        entries.insert(entries.end(),
                       {level.i0, level.j0, level.width, level.height,
                        int32_t(first)});
        first += level.pixels.size();
        entries.push_back(level.heights.empty() ? -1 : int32_t(first));
        first += (level.heights.size() + 3) / 4;
        for(uint8_t h : level.heights) {
          highest = std::max(highest, h);
        }
      }
      m.image_scale[3] = map.image_height_scale * float(highest);
      const size_t start = bytes.size();
      bytes.resize(start + 4 * first - 4 * table, 0);
      std::memcpy(&bytes[start], entries.data(), 4 * entries.size());
      size_t at = start + 4 * entries.size();
      for(const auto& level : map.image) {
        std::memcpy(&bytes[at], level.pixels.data(), 4 * level.pixels.size());
        at += 4 * level.pixels.size();
        if(!level.heights.empty()) {
          std::memcpy(&bytes[at], level.heights.data(), level.heights.size());
          at += 4 * ((level.heights.size() + 3) / 4);
        }
      }
    }
    if(!map.road_cell_start.empty()) {
      /* the roads: a table of them, kRoadWords words each (half width,
      middle and width of the double line, of the edge lines, the colors of
      both, the asphalt in the buffer's materials or -1, the spacing,
      offset, stagger, length and width of the markers, their color, and
      the length, floor and width of their recesses, the height of the
      markers, the depth of the recesses, 1 for domes, the height, crest,
      top, base and offset of the berms, and the word of the first stretch
      of the berms on the right and their count, and on the left), the
      pieces, kPieceWords words each (x0, y0, x1, y1, the distance along the
      road of the start, the road), the starts of the squares' lists, the
      words of their first entries, the lists, the word of each piece, and
      the stretches of the berms, start and end along the road each */
      constexpr size_t kRoadWords = 35;
      constexpr size_t kPieceWords = 6;
      bytes.resize((bytes.size() + 3) / 4 * 4, 0);
      const size_t table = bytes.size() / 4;
      const size_t pieces = table + kRoadWords * map.roads.size();
      const size_t piece_count = map.road_piece_road.size();
      const size_t starts = pieces + kPieceWords * piece_count;
      const size_t lists = starts + map.road_cell_start.size();
      const size_t stretches = lists + map.road_cell_pieces.size();
      size_t stretch_words = 0;
      for(const auto& road : map.roads) {
        stretch_words += road.berm_right.size() + road.berm_left.size();
      }
      std::vector<uint32_t> words(stretches + stretch_words - table, 0);
      auto put = [&](size_t word, float v) {
        std::memcpy(&words[word - table], &v, 4);
      };
      for(size_t r = 0; r < map.roads.size(); r++) {
        const auto& road = map.roads[r];
        const size_t w = table + kRoadWords * r;
        const float values[11] = {
          road.half_width,     road.center_line,    road.center_width,
          road.edge_line,      road.edge_width,     road.center_color.x,
          road.center_color.y, road.center_color.z, road.edge_color.x,
          road.edge_color.y,   road.edge_color.z};
        for(size_t k = 0; k < 11; k++) {
          put(w + k, values[k]);
        }
        words[w + 11 - table] = uint32_t(
          road.material < 0 ? -1 : int32_t(materials) + road.material);
        const float markers[14] = {
          road.marker_spacing, road.marker_offset,  road.marker_stagger,
          road.marker_length,  road.marker_width,   road.marker_color.x,
          road.marker_color.y, road.marker_color.z, road.recess_length,
          road.recess_flat,    road.recess_width,   road.marker_height,
          road.recess_depth,   road.marker_dome};
        for(size_t k = 0; k < 14; k++) {
          put(w + 12 + k, markers[k]);
        }
      }
      size_t next = stretches;
      for(size_t r = 0; r < map.roads.size(); r++) {
        const auto& road = map.roads[r];
        const size_t w = table + kRoadWords * r;
        const float berm[5] = {road.berm_height, road.berm_crest,
                               road.berm_top, road.berm_base,
                               road.berm_offset};
        for(size_t k = 0; k < 5; k++) {
          put(w + 26 + k, berm[k]);
        }
        size_t at = 31;
        for(const auto* side : {&road.berm_right, &road.berm_left}) {
          words[w + at - table] = uint32_t(next);
          words[w + at + 1 - table] = uint32_t(side->size() / 2);
          for(float v : *side) {
            put(next++, v);
          }
          at += 2;
        }
      }
      for(size_t k = 0; k < piece_count; k++) {
        for(size_t c = 0; c < 4; c++) {
          put(pieces + kPieceWords * k + c, map.road_pieces[4 * k + c]);
        }
        put(pieces + kPieceWords * k + 4, map.road_piece_station[k]);
        words[pieces + kPieceWords * k + 5 - table] =
          uint32_t(map.road_piece_road[k]);
      }
      for(size_t c = 0; c < map.road_cell_start.size(); c++) {
        words[starts + c - table] =
          uint32_t(lists + size_t(map.road_cell_start[c]));
      }
      for(size_t e = 0; e < map.road_cell_pieces.size(); e++) {
        words[lists + e - table] =
          uint32_t(pieces + kPieceWords * size_t(map.road_cell_pieces[e]));
      }
      const size_t start = bytes.size();
      bytes.resize(start + 4 * words.size());
      std::memcpy(&bytes[start], words.data(), 4 * words.size());
      m.road_grid[0] = map.road_origin[0];
      m.road_grid[1] = map.road_origin[1];
      m.road_grid[2] = 1.f / map.road_cell;
      m.roads[0] = int32_t(table);
      m.roads[1] = int32_t(starts);
      m.roads[2] = map.road_cells_x;
      m.roads[3] = map.road_cells_y;
    }
    for(const auto& g : map.materials) {
      GroundMaterialData& d = header.materials[materials++];
      d.color[0] = g.color.x;
      d.color[1] = g.color.y;
      d.color[2] = g.color.z;
      d.color[3] = g.roughness;
      d.scale[0] = 1.f / g.texture_scale;
      d.scale[1] = g.normal_scale;
      d.scale[2] = g.height_scale;
      d.scale[3] = g.hex_tiling ? 1.f : 0.f;
      d.variation[0] =
        g.variation_scale > 0.f ? 1.f / g.variation_scale : 0.f;
      d.variation[1] = g.variation_brightness;
      d.variation[2] = g.variation_hue;
      d.variation[3] = g.variation_fines;
      d.stones[0] = g.stones_coverage;
      d.stones[1] = 1.f / g.stones_size;
      d.stones[2] = g.stones_relief;
      d.stones[3] = g.stones_shade;
      d.marks[0] = g.marks_darkening;
      d.marks[1] = g.marks_smoothing;
      d.marks[2] = 1.f / g.variation_fines_scale;
      d.marks[3] = g.wet;
      d.layers[0] = g.base_color_layer;
      d.layers[1] = g.normal_layer;
      d.layers[2] = g.roughness_layer;
      d.layers[3] = g.height_layer;
    }
    map_count++;
  }
  header.counts[0] = map_count;
  header.counts[1] = materials;
  bytes.resize((bytes.size() + 3) / 4 * 4 + 4, 0); // whole words, not empty
  marks_word = 0;
  for(int k = 0; k < materials; k++) {
    if(header.materials[k].marks[0] > 0.f) {
      marks_word = uint32_t(bytes.size() / 4);
      bytes.resize(bytes.size() + 4 * shift::gui::Viewport::kMarkWords, 0);
      break;
    }
  }
  QByteArray data(int(sizeof(GroundBuffer) + bytes.size()), 0);
  std::memcpy(data.data(), &header, sizeof(GroundBuffer));
  std::memcpy(data.data() + sizeof(GroundBuffer), bytes.data(), bytes.size());
  return data;
}

/*! per instance vertex attributes: the body origin pose, column major */
struct InstanceAttributes {
  float model[16];
  float tint[4]; // as in mesh.vert: sRGB color, opacity; w = 0 for none
};
static_assert(sizeof(InstanceAttributes) == 80);

/*! a vertex of the arrows of a coordinate frame, see axes.vert */
struct AxesVertex {
  float position[3];
  float normal[3];
  float color[3];
};

/*! per frame or joint axis drawn, see axes.vert */
struct AxesInstance {
  float model[16];
  float tint[4];
};
static_assert(sizeof(AxesInstance) == 80);

/*! a x + b y */
static ksl_vec3f_t Combined(float a, const ksl_vec3f_t& x, float b,
                            const ksl_vec3f_t& y) {
  ksl_vec3f_t sum;
  ksl_product_avf(a, &x, &sum);
  ksl_axpy_vvf(b, &y, &sum);
  return sum;
}

/*! the unit vector along a + b */
static ksl_vec3f_t Bisector(const ksl_vec3f_t& a, const ksl_vec3f_t& b) {
  ksl_vec3f_t sum;
  ksl_add_vvf(&a, &b, &sum);
  ksl_vec3f_normalize(&sum);
  return sum;
}

/* the arrows of a coordinate frame, one unit long: along each axis a
cylinder and a cone at its end, x red, y green and z blue; arrow_indices of
the indices are theirs. Then the arrow of a joint axis, white, from -1 to 1
along z, pointing to +z: a cylinder of radius 1, scaled to the thickness of
the line, and a cone three times as wide over the last 12 % of its length. */
static void MakeAxesMesh(std::vector<AxesVertex>& vertices,
                         std::vector<uint32_t>& indices,
                         uint32_t& arrow_indices) {
  constexpr int kSegments = 24;
  constexpr float kShaftRadius = 0.025f;
  constexpr float kShaftLength = 0.78f;
  constexpr float kHeadRadius = 0.07f;
  const float kColors[3][3] = {
    {0.92f, 0.16f, 0.14f}, {0.18f, 0.78f, 0.18f}, {0.20f, 0.38f, 0.98f}};
  const ksl_vec3f_t zero = ksl_vec3f(0.f, 0.f, 0.f);
  vertices.clear();
  indices.clear();
  for(int axis = 0; axis < 3; axis++) {
    ksl_vec3f_t e = zero, u = zero, v = zero;
    e.at[axis] = 1.f;
    u.at[(axis + 1) % 3] = 1.f;
    v.at[(axis + 2) % 3] = 1.f;
    ksl_vec3f_t minus_e;
    ksl_product_avf(-1.f, &e, &minus_e);
    const float* color = kColors[axis];
    auto add = [&](const ksl_vec3f_t& p, const ksl_vec3f_t& n) {
      AxesVertex vertex;
      for(int i = 0; i < 3; i++) {
        vertex.position[i] = p.at[i];
        vertex.normal[i] = n.at[i];
        vertex.color[i] = color[i];
      }
      vertices.push_back(vertex);
      return static_cast<uint32_t>(vertices.size() - 1);
    };
    // the slope of the cone's side
    const float head_length = 1.f - kShaftLength;
    const float slope = std::hypot(head_length, kHeadRadius);
    const ksl_vec3f_t tip = e;
    const ksl_vec3f_t base = Combined(kShaftLength, e, 0.f, e);
    const uint32_t base_center = add(base, minus_e);
    for(int k = 0; k < kSegments; k++) {
      const float a0 = 2.f * float(M_PI) * float(k) / kSegments;
      const float a1 = 2.f * float(M_PI) * float(k + 1) / kSegments;
      const ksl_vec3f_t r0 = Combined(std::cos(a0), u, std::sin(a0), v);
      const ksl_vec3f_t r1 = Combined(std::cos(a1), u, std::sin(a1), v);
      // shaft
      const uint32_t s0 = add(Combined(kShaftRadius, r0, 0.f, r0), r0);
      const uint32_t s1 = add(Combined(kShaftRadius, r1, 0.f, r1), r1);
      const uint32_t s2 = add(Combined(1.f, base, kShaftRadius, r1), r1);
      const uint32_t s3 = add(Combined(1.f, base, kShaftRadius, r0), r0);
      indices.insert(indices.end(), {s0, s1, s2, s0, s2, s3});
      // the base of the head
      const uint32_t b0 = add(Combined(1.f, base, kHeadRadius, r0), minus_e);
      const uint32_t b1 = add(Combined(1.f, base, kHeadRadius, r1), minus_e);
      indices.insert(indices.end(), {base_center, b1, b0});
      // the side of the head
      const ksl_vec3f_t n0 =
        Combined(head_length / slope, r0, kHeadRadius / slope, e);
      const ksl_vec3f_t n1 =
        Combined(head_length / slope, r1, kHeadRadius / slope, e);
      const uint32_t h0 = add(Combined(1.f, base, kHeadRadius, r0), n0);
      const uint32_t h1 = add(Combined(1.f, base, kHeadRadius, r1), n1);
      const uint32_t h2 = add(tip, Bisector(n0, n1));
      indices.insert(indices.end(), {h0, h1, h2});
    }
  }
  arrow_indices = static_cast<uint32_t>(indices.size());

  constexpr int kLineSegments = 16;
  constexpr float kLineRadius = 1.f;
  constexpr float kLineHeadRadius = 3.f;
  constexpr float kLineHeadLength = 0.24f; // of the length 2
  auto add = [&](const ksl_vec3f_t& p, const ksl_vec3f_t& n) {
    AxesVertex vertex;
    for(int i = 0; i < 3; i++) {
      vertex.position[i] = p.at[i];
      vertex.normal[i] = n.at[i];
      vertex.color[i] = 1.f;
    }
    vertices.push_back(vertex);
    return static_cast<uint32_t>(vertices.size() - 1);
  };
  const ksl_vec3f_t z = ksl_vec3f(0.f, 0.f, 1.f);
  const ksl_vec3f_t minus_z = ksl_vec3f(0.f, 0.f, -1.f);
  const ksl_vec3f_t head_base = ksl_vec3f(0.f, 0.f, 1.f - kLineHeadLength);
  const float head_slope = std::hypot(kLineHeadLength, kLineHeadRadius);
  const uint32_t tail_center = add(minus_z, minus_z);
  const uint32_t head_center = add(head_base, minus_z);
  for(int k = 0; k < kLineSegments; k++) {
    const float a0 = 2.f * float(M_PI) * float(k) / kLineSegments;
    const float a1 = 2.f * float(M_PI) * float(k + 1) / kLineSegments;
    const ksl_vec3f_t r0 = ksl_vec3f(std::cos(a0), std::sin(a0), 0.f);
    const ksl_vec3f_t r1 = ksl_vec3f(std::cos(a1), std::sin(a1), 0.f);
    // shaft, closed at the tail
    const uint32_t s0 = add(Combined(kLineRadius, r0, 1.f, minus_z), r0);
    const uint32_t s1 = add(Combined(kLineRadius, r1, 1.f, minus_z), r1);
    const uint32_t s2 = add(Combined(1.f, head_base, kLineRadius, r1), r1);
    const uint32_t s3 = add(Combined(1.f, head_base, kLineRadius, r0), r0);
    indices.insert(indices.end(), {s0, s1, s2, s0, s2, s3});
    const uint32_t t0 = add(Combined(kLineRadius, r0, 1.f, minus_z), minus_z);
    const uint32_t t1 = add(Combined(kLineRadius, r1, 1.f, minus_z), minus_z);
    indices.insert(indices.end(), {tail_center, t1, t0});
    // the base of the head
    const uint32_t b0 =
      add(Combined(1.f, head_base, kLineHeadRadius, r0), minus_z);
    const uint32_t b1 =
      add(Combined(1.f, head_base, kLineHeadRadius, r1), minus_z);
    indices.insert(indices.end(), {head_center, b1, b0});
    // the side of the head
    const ksl_vec3f_t n0 = Combined(kLineHeadLength / head_slope, r0,
                                    kLineHeadRadius / head_slope, z);
    const ksl_vec3f_t n1 = Combined(kLineHeadLength / head_slope, r1,
                                    kLineHeadRadius / head_slope, z);
    const uint32_t h0 = add(Combined(1.f, head_base, kLineHeadRadius, r0), n0);
    const uint32_t h1 = add(Combined(1.f, head_base, kLineHeadRadius, r1), n1);
    const uint32_t h2 = add(z, Bisector(n0, n1));
    indices.insert(indices.end(), {h0, h1, h2});
  }
}

struct RtUniforms {
  float inverse_view[16];
  float inverse_projection[16];
  float camera_position[4];
  float sun_direction[4];
  float sun_color[4];
  float sky_zenith[4];
  float sky_horizon[4];
  float floor_params[4];
  float texture_params[4]; // x = pixel spread angle, y = texture size
  int32_t control[4];
  float floor_frame[16]; // as in FrameUniforms
  float fog_params[4];   // as in FrameUniforms
  float fog_color[4];
  float water_params[4]; // as in FrameUniforms
  float water_wave[4];
  float water_color[4];
  float water_extinction[4];
  uint32_t hardware[4]; // xy = address of the top level acceleration
                        // structure (low, high bits), z = 1 if any
  float color_map[shift::gui::Viewport::kColorMapSamples][4]; // as in
                                                              // FrameUniforms
  float section[4]; // as in FrameUniforms
  // the liquid, as in raytrace.comp (liquid.glsl)
  float liquid_box[4];
  int32_t liquid_dims[4];
  int32_t liquid_bricks[4];
  float liquid_optics[4];
  float liquid_absorption[4];
  float caustic_grid[4];
  int32_t liquid_control[4];
  float still_water[4];
  float still_extent[4];
  float still_box[4];
  float wave_grid[4]; // the waves on the still water (WaveUniforms)
  float wave_dims[4];
  float caustic_area[4];
};

/* the uniforms of the passes that build the liquid's field
(liquid_field.glsl) */
struct LiquidUniforms {
  float box_min[4];
  int32_t dims[4];
  int32_t bricks[4];
  float kernel[4];
  int32_t control[4];
  float still[4];
  float still_extent[4];
  float still_box[4];
  float wave_grid[4];
  float wave_dims[4];
};

struct RtInstance {
  float body_to_world[16];
  float world_to_body[16];
  float box_min[4];
  float box_max[4];
  float albedo[4];
  float material[4]; // as in MaterialUniforms
  int32_t offsets[4]; // x = root node, y..w = texture layers as in
                      // MaterialUniforms
  float previous_body_to_world[16]; // pose in the previous frame
  float optical[4]; // x = opacity, yzw = glow (CopyEmission)
  float variation[4]; // as in MaterialUniforms, but w = the retroreflective
                      // share (SceneMesh)
  int32_t surface_layers[4];
  float surface[2][4];
  int32_t lods[4]; // x = the levels in lod_roots, yzw = the mesh's own
                   // texture layers (as offsets 1..3), which they take
  int32_t lod_roots[4]; // the mesh and its simplified levels, finest first,
                        // which shadow and bounce rays choose from
  float lod_errors[4];  // how far each strays from the mesh (m, world)
  float flex[4]; // x = 1: colored by the stress (FlexUpdate; a mesh's in u,
                 // a CAD's in its motion's w); a flexible body's CAD's: y =
                 // its motion's entry - its triangle, z = 1
  float sphere[4]; // the bounding sphere in the world: center, radius, of
                   // which the camera's level of detail follows (LodPixels)
  float reach[4];  // x = the draw distance of placed scenery (0: none), y =
                   // the last stretch of it over which it fades out
  int32_t camera[4]; // x = first level in rt_camera_lod_buffer_, y =
                     // levels, z = 1: CAD geometry, w = the hardware
                     // structure of the mesh itself
  int32_t owner[4];  // whether it is drawn (Drawn in camera_lod.glsl): x =
                     // its body, y = its mesh's entry of
                     // rt_visibility_buffer_, z = 1: a flexible body's mesh,
                     // drawn with its surface, 2: its CAD, drawn without;
                     // w = its body's wetness grid + 1, 0 none (wet.glsl)
};
static_assert(sizeof(shift::gui::RtInstance) == 480);

/* a level of detail that camera rays see (CameraLod in raytrace.comp) */
struct RtCameraLod {
  int32_t lod[4] = {-1, -1, -1, -1}; // root node, texture layers as
                                     // RtInstance::offsets 1..3
  float max_pixels = 0.f; // seen where the instance spans fewer pixels
  int32_t structure = -1; // HardwareRayTracing::structure_of_root
  int32_t unused[2] = {0, 0};
};
static_assert(sizeof(RtCameraLod) == 32);
static_assert(sizeof(MaterialUniforms) == 208);

struct DenoiseUniforms {
  float previous_view_projection[16];
  float params[4]; // x = pixel spread angle, y = maximum history length,
                   // z = history valid, w = a-trous step
  float blend[4];  // x = progressive frames, y, z = blend start, end,
                   // w = maximum history length of the unmoved
  int32_t control[4]; // x = instance count
  float view_projection[16]; // current frame
  float upscale[4]; // xy = the primary rays' jitter (ray traced pixels),
                    // zw = ray traced size / output size (1 = not scaled)
  float tone[4];    // x = exposure (stops), y = curve, see tonemap.glsl
};
static_assert(sizeof(DenoiseUniforms) == 208);

/* the uniforms of the motion blur passes, std140 (blur_uniforms.glsl) */
struct BlurUniforms {
  float view_projection[16];
  float open_view_projection[16];
  float close_view_projection[16];
  float scale[4];
  int32_t control[4];
  float tone[4];
};
static_assert(sizeof(BlurUniforms) == 240);

/* the longest simulated time between two frames over which the camera's
 * motion is taken for the motion blur; longer is a jump of the playback */
static constexpr double kBlurLongestStep = 1.0;

/* the radical inverse of index in base, as in raytrace.comp */
static float Halton(uint32_t index, uint32_t base) {
  float f = 1.f, r = 0.f;
  while(index > 0u) {
    f /= float(base);
    r += f * float(index % base);
    index /= base;
  }
  return r;
}

/*! Vulkan instance shared by all viewports, created on first use */
static QVulkanInstance* GetVulkanInstance() {
  static QVulkanInstance* instance = [] {
    auto* created = new QVulkanInstance;
    created->setApiVersion(created->supportedApiVersion());
    created->setExtensions(QRhiVulkanInitParams::preferredInstanceExtensions() +
                           shift::gui::Dlss::InstanceExtensions(*created));
    // the Khronos validation layer (--vulkan-validation); its messages are
    // logged as warnings
    if(shift::core::gpu::Device::get_validation()) {
      created->setLayers({"VK_LAYER_KHRONOS_validation"});
    }
    if(!created->create()) {
      qWarning("Failed to create a Vulkan instance: %d",
               int(created->errorCode()));
    }
    return created;
  }();
  return instance;
}

/*! RGBA16F texture contents from RGBA float values */
static QByteArray ToHalf(const std::vector<float>& values) {
  QByteArray data(int(values.size() * sizeof(qfloat16)), Qt::Uninitialized);
  qFloatToFloat16(reinterpret_cast<qfloat16*>(data.data()), values.data(),
                  qsizetype(values.size()));
  return data;
}

/*! a matrix with a projection, column major */
static void CopyMatrix(const QMatrix4x4& m, float* out) {
  std::memcpy(out, m.constData(), 16 * sizeof(float));
}

/*! a rigid transform as a 4 by 4 matrix, column major */
static void CopyMatrix(const ksl_SE3f_t& d, float* out) {
  ksl_mat4x4f_t m;
  ksl_SE3f_toMat4x4f(&d, &m);
  std::memcpy(out, m.as_array, 16 * sizeof(float));
}

static void CopyVector(const ksl_vec3f_t& v, float w, float* out) {
  out[0] = v.x;
  out[1] = v.y;
  out[2] = v.z;
  out[3] = w;
}

/*! k v */
static ksl_vec3f_t Scaled(float k, const ksl_vec3f_t& v) {
  ksl_vec3f_t kv;
  ksl_product_avf(k, &v, &kv);
  return kv;
}

/*! the rigid part of the mesh of instance in the world, for a body of pose
 * body; the mesh is scaled by instance.scale before it */
static ksl_SE3f_t Placed(const ksl_SE3f_t& body,
                         const shift::gui::SceneInstance& instance) {
  ksl_SE3f_t placed;
  ksl_product_ddf(&body, &instance.placement, &placed);
  return placed;
}

/*! a rigid transform that follows a uniform scale, as a 4 by 4 matrix,
 * column major */
static void CopyScaledMatrix(const ksl_SE3f_t& pose, float scale, float* out) {
  CopyMatrix(pose, out);
  for(int k = 0; k < 12; k++) {
    out[k] *= scale;
  }
}

/*! the inverse of CopyScaledMatrix's, column major */
static void CopyInverseScaledMatrix(const ksl_SE3f_t& pose, float scale,
                                    float* out) {
  ksl_SE3f_t inverse;
  ksl_SE3f_inverted(&pose, &inverse);
  CopyMatrix(inverse, out);
  for(int c = 0; c < 4; c++) {
    for(int r = 0; r < 3; r++) {
      out[4 * c + r] /= scale;
    }
  }
}

/*! the mesh of instance in the world as a 4 by 4 matrix, column major: the
 * rigid placement with the instance's uniform scale */
static void CopyPlacedMatrix(const ksl_SE3f_t& body,
                             const shift::gui::SceneInstance& instance,
                             float* out) {
  CopyScaledMatrix(Placed(body, instance), instance.scale, out);
}

/*! v divided by its length */
static ksl_vec3f_t Normalized(const ksl_vec3f_t& v) {
  ksl_vec3f_t n;
  ksl_vec3f_normalized(&v, &n);
  return n;
}

/*! a color component from sRGB to linear, as SrgbToLinear in mesh.frag */
static float SrgbToLinear(float c) {
  return c <= 0.04045f ? c / 12.92f
                       : std::pow((c + 0.055f) / 1.055f, 2.4f);
}

static void CopyArray(const float* in, float* out) {
  std::memcpy(out, in, 4 * sizeof(float));
}

/*! material parameters and texture layers of a mesh, as in MaterialUniforms;
 * writes material[4] and the three texture layers layers[0..2] (base
 * color, metallic roughness, normal); RtInstance passes offsets + 1, so a
 * fourth layer would overwrite the next field */
static void CopyMaterial(const shift::gui::SceneMesh& mesh, float* material,
                  int32_t* layers) {
  material[0] = mesh.metallic;
  material[1] = mesh.roughness;
  material[2] = mesh.hex_tiling ? 2.f : mesh.triplanar ? 1.f : 0.f;
  material[3] = 1.f / mesh.texture_scale;
  layers[0] = mesh.base_color_layer;
  layers[1] = mesh.metallic_roughness_layer;
  layers[2] = mesh.normal_layer;
}

/*! the variation of the textures of a mesh and its surfaces, as in
 * MaterialUniforms */
static void CopySurfaces(const shift::gui::SceneMesh& mesh, float* variation,
                         int32_t* surface_layers, float surface[2][4]) {
  variation[0] = mesh.texture_variation ? 1.f : 0.f;
  variation[1] = float(mesh.material_map + 1);
  variation[2] = mesh.alpha_cutoff;
  variation[3] = mesh.opacity;
  for(int i = 0; i < 2; i++) {
    surface_layers[2 * i] = surface_layers[2 * i + 1] = -1;
    surface[i][0] = surface[i][1] = surface[i][3] = 1.f;
    surface[i][2] = 2.f;
    if(i < static_cast<int>(mesh.surfaces.size())) {
      const auto& s = mesh.surfaces[i];
      surface_layers[2 * i] = s.base_color_layer;
      surface_layers[2 * i + 1] = s.normal_layer;
      surface[i][0] = 1.f / s.texture_scale;
      surface[i][1] = s.normal_scale;
      surface[i][2] = s.level;
      surface[i][3] = 1.f / s.patch_size;
    }
  }
}

/*! the glow of a mesh at the time shown, as rgb factors of its base color:
 * the light it gives off of itself (SceneMesh::emissive) and the diffuse
 * color times the intensity of the light it glows with
 * (SceneMesh::glow_light) */
static void CopyEmission(const shift::gui::Scene& scene,
                         const shift::gui::SceneMesh& mesh,
                         const shift::gui::Poses& poses, float* emission) {
  // the light it gives off of itself, as a factor of its base color (the
  // emissive color itself where it has no texture)
  for(int k = 0; k < 3; k++) {
    emission[k] = mesh.emissive.at[k] / std::max(mesh.albedo.at[k], 1e-3f);
  }
  if(mesh.glow_light < 0 ||
     mesh.glow_light >= static_cast<int>(scene.lights.size())) {
    return;
  }
  const auto& light = scene.lights[mesh.glow_light];
  const float intensity = mesh.glow_light < int(poses.lights.size())
                            ? poses.lights[mesh.glow_light]
                            : light.intensity;
  // in photometric units, the lens's luminance over that of white
  const float glow = light.Glow(intensity, scene.environment.white_lux);
  for(int k = 0; k < 3; k++) {
    emission[k] += light.diffuse.at[k] * glow;
  }
}

/*! world space box of a body space box under a pose */
static void TransformBox(const ksl_SE3f_t& pose, const ksl_vec3f_t& box_min,
                         const ksl_vec3f_t& box_max, float* out_min,
                         float* out_max) {
  for(int k = 0; k < 3; k++) {
    out_min[k] = 1e30f;
    out_max[k] = -1e30f;
  }
  for(int corner = 0; corner < 8; corner++) {
    const ksl_vec3f_t local =
      ksl_vec3f((corner & 1) ? box_max.x : box_min.x,
                (corner & 2) ? box_max.y : box_min.y,
                (corner & 4) ? box_max.z : box_min.z);
    ksl_vec3f_t p;
    ksl_product_dvf(&pose, &local, &p);
    for(int k = 0; k < 3; k++) {
      out_min[k] = std::min(out_min[k], p.at[k]);
      out_max[k] = std::max(out_max[k], p.at[k]);
    }
  }
  out_min[3] = out_max[3] = 0.f;
}

/*! the lights of a scene in the given body poses; returns the number of
 * those of the model (the light of flames does not stand for the sun) */
/*! the lights of the scene at poses, into out; sources, if given, takes the
 * index in Scene::lights of each of out's */
static int FillLights(const shift::gui::Scene& scene,
                      const shift::gui::Poses& poses, LightUniforms& out,
                      std::vector<int>* sources = nullptr) {
  out = LightUniforms{};
  if(sources) {
    sources->clear();
  }
  int count = 0, model_count = 0;
  ksl_vec3f_t ambient = ksl_vec3f(0.f, 0.f, 0.f);
  for(size_t i = 0; i < scene.lights.size(); i++) {
    const auto& light = scene.lights[i];
    if(count == kMaxLights) {
      break;
    }
    // as bright as at the time shown (a controller may switch it)
    const float dimmer =
      i < poses.lights.size() ? poses.lights[i] : light.intensity;
    // in photometric units, its candela over the lux shown as white
    const float intensity = light.Cast(dimmer, scene.environment.white_lux);
    if(light.body_index >= int(poses.bodies.size()) ||
       (light.flame && !(intensity > 0.f))) {
      continue;
    }
    model_count += light.flame ? 0 : 1;
    // a lamp switched off (a direction indicator between flashes) lights
    // nothing: it takes no place among the kMaxLights
    if(!(intensity > 0.f)) {
      ksl_xpy_vvf(&light.ambient, &ambient);
      continue;
    }
    ksl_SE3f_t frame;
    ksl_product_ddf(&poses.bodies[light.body_index], &light.frame, &frame);
    LightData& d = out.lights[count++];
    if(sources) {
      sources->push_back(int(i));
    }
    // the light shines along -z of its frame
    const ksl_vec3f_t shine = Normalized(Scaled(-1.f, frame.R.v2));
    const float cos_outer = std::cos(light.cone_angle);
    const float cos_inner =
      std::max(std::cos(light.inner_cone_angle), cos_outer + 1e-4f);
    CopyVector(frame.t, float(light.type), d.position);
    CopyVector(shine, cos_outer, d.direction);
    CopyVector(Normalized(frame.R.v0), cos_inner, d.axis_x);
    // pi: a white matte surface facing the light shows its color Kd
    CopyVector(Scaled(float(M_PI) * intensity, light.diffuse),
               float(light.ies_profile), d.diffuse);
    CopyVector(Scaled(float(M_PI) * intensity, light.specular), 0.f,
               d.specular);
    CopyVector(light.attenuation, 0.f, d.attenuation);
    ksl_xpy_vvf(&light.ambient, &ambient);
  }
  out.count[0] = count;
  out.count[1] = int(scene.ies_profiles.size());
  CopyVector(ambient, 0.f, out.ambient);
  return model_count;
}

shift::gui::Viewport::Viewport(QWindow* parent)
  : QWindow(parent) {
  setSurfaceType(QSurface::VulkanSurface);
  setVulkanInstance(GetVulkanInstance());
  sun_direction_ = environment_.sun_direction;
}

shift::gui::Viewport::~Viewport() {
  ReleaseRhi();
}

bool shift::gui::Viewport::CreatePipeline(QRhiGraphicsPipeline* pipeline,
                                          std::function<void()> failed) {
  return CreatePipeline([pipeline]() { return pipeline->create(); },
                        std::move(failed));
}

bool shift::gui::Viewport::CreatePipeline(QRhiComputePipeline* pipeline,
                                          std::function<void()> failed) {
  return CreatePipeline([pipeline]() { return pipeline->create(); },
                        std::move(failed));
}

bool shift::gui::Viewport::CreatePipeline(std::function<bool()> create,
                                          std::function<void()> failed) {
  if(!offscreen_target_ && rhi_ && rhi_->backend() == QRhi::Vulkan) {
    pending_pipelines_.push_back(
      {std::move(create), std::move(failed), false, creating_pipelines_});
    return true;
  }
  const bool ok = create();
  if(!ok && failed) {
    failed();
  }
  return ok;
}

void shift::gui::Viewport::StartPipelineCompile() {
  if(pending_pipelines_.empty() || pipeline_thread_.joinable()) {
    return;
  }
  pipelines_made_ = false;
  emit CompilingPipelines(true);
  // the GUI thread leaves the device alone until it is joined
  pipeline_thread_ = std::thread([this]() {
    for(auto& pending : pending_pipelines_) {
      pending.ok = pending.create();
    }
    pipelines_made_ = true;
    QMetaObject::invokeMethod(this, [this]() { update(); },
                              Qt::QueuedConnection);
  });
}

bool shift::gui::Viewport::FinishPipelineCompile(bool wait) {
  if(!pipeline_thread_.joinable()) {
    return true;
  }
  if(!wait && !pipelines_made_) {
    return false;
  }
  pipeline_thread_.join();
  std::vector<PendingPipeline> made;
  made.swap(pending_pipelines_);
  for(auto& pending : made) {
    if(!pending.ok && pending.failed) {
      pending.failed();
    }
  }
  emit CompilingPipelines(false);
  return true;
}

void shift::gui::Viewport::set_simulation(Simulation* simulation,
                                          bool frame_scene) {
  set_follow_body(-1);
  simulation_ = simulation;
  poses_ = Poses();
  cad_triangles_.clear();
  cad_triangle_faces_.clear();
  cad_triangles_dirty_ = simulation_ != nullptr;
  drone_obstacles_built_ = false;
  if(simulation_) {
    simulation_->TakePoses(poses_);
  }
  scene_dirty_ = true;
  frame_stale_ = true;
  if(frame_scene) {
    FrameScene();
  }
}

void shift::gui::Viewport::set_render_mode(RenderMode mode) {
  render_mode_ = mode;
  rt_frame_ = 0;
  rt_history_valid_ = false;
  update();
}

void shift::gui::Viewport::set_smooth_terrain(bool smooth) {
  smooth_terrain_ = smooth;
  update();
}

void shift::gui::Viewport::set_particle_surface(bool surface) {
  particle_surface_ = surface;
  update();
}

bool shift::gui::Viewport::is_liquid() const {
  if(!simulation_) {
    return false;
  }
  const Scene& scene = simulation_->get_scene();
  return !scene.particles.empty() && scene.particles[0].liquid;
}

/* the tone curve as the shaders take it (tonemap.glsl) */
static float ToneCurveValue(shift::gui::Viewport::ToneCurve curve) {
  return curve == shift::gui::Viewport::ToneCurve::kAces ? 1.f : 0.f;
}

void shift::gui::Viewport::set_tone_curve(ToneCurve curve) {
  tone_curve_ = curve;
  // as the exposure, applied after the ray traced history
  update();
}

void shift::gui::Viewport::set_exposure(float stops) {
  exposure_ = stops;
  // the ray traced history is kept before the filmic curve, so it stays
  update();
}

void shift::gui::Viewport::set_motion_blur(MotionBlur blur) {
  motion_blur_ = blur;
  blur_bodies_dirty_ = true;
  blur_camera_set_ = false;
  update(); // initialize makes or drops the images
}

void shift::gui::Viewport::set_shutter_angle(float degrees) {
  shutter_angle_ = std::clamp(degrees, 1.f, 360.f);
  blur_bodies_dirty_ = true;
  rt_frame_ = 0;
  update();
}

void shift::gui::Viewport::set_motion_blur_frame(double frame_rate,
                                                 double speed) {
  if(frame_rate > 0.0 && speed > 0.0 &&
     (frame_rate != blur_frame_rate_ || speed != blur_speed_)) {
    blur_frame_rate_ = frame_rate;
    blur_speed_ = speed;
    blur_bodies_dirty_ = true;
    rt_frame_ = 0;
    update();
  }
}

bool shift::gui::Viewport::WantsMotionBlur() const {
  return motion_blur_ != MotionBlur::kOff && ray_tracing_supported_ &&
         render_mode_ == RenderMode::kRayTraced;
}

void shift::gui::Viewport::UpdateBlurPoses() {
  blur_bodies_dirty_ = false;
  blur_records_dirty_ = true;
  blur_open_bodies_.clear();
  blur_close_bodies_.clear();
  if(!simulation_ || poses_.bodies.empty()) {
    return;
  }
  // half the exposure, or of a sub-frame's share of it
  const double h =
    0.5 * get_exposure_time() / double(std::max(blur_subframes_, 1));
  double open_time = 0.0, close_time = 0.0;
  if(!simulation_->BodyPosesAt(poses_.time - h, blur_open_bodies_,
                               open_time) ||
     !simulation_->BodyPosesAt(poses_.time + h, blur_close_bodies_,
                               close_time)) {
    blur_open_bodies_.clear();
    blur_close_bodies_.clear();
  }
}

void shift::gui::Viewport::UploadBlurInstances(
  QRhiResourceUpdateBatch* batch) {
  if(!blur_records_dirty_ || !rt_blur_buffer_) {
    return;
  }
  blur_records_dirty_ = false;
  const bool known = !blur_open_bodies_.empty();
  for(size_t k = 0; k < rt_moving_.size(); k++) {
    const int i = rt_moving_[k];
    const SceneInstance& instance = rt_instance_list_[size_t(i)];
    const size_t b = size_t(instance.body_index);
    ksl_SE3f_t open, close;
    ksl_SE3f_setIdentity(&open);
    ksl_SE3f_setIdentity(&close);
    if(known && b < blur_open_bodies_.size() && b < poses_.bodies.size()) {
      // from the world now to the world then: the instance's placement on
      // its body cancels
      ksl_SE3f_t inverse;
      ksl_SE3f_inverted(&poses_.bodies[b], &inverse);
      ksl_product_ddf(&blur_open_bodies_[b], &inverse, &open);
      ksl_product_ddf(&blur_close_bodies_[b], &inverse, &close);
    }
    float record[36];
    CopyMatrix(open, record);
    CopyMatrix(close, record + 16);
    // the center of its sphere (PoseInstance)
    const RtInstance& placed = rt_moving_records_[k];
    std::copy(placed.sphere, placed.sphere + 4, record + 32);
    batch->uploadStaticBuffer(rt_blur_buffer_.get(),
                              quint32(size_t(i) * sizeof(record)),
                              quint32(sizeof(record)), record);
  }
}

void shift::gui::Viewport::set_floor_enabled(bool enabled) {
  floor_enabled_ = enabled;
  rt_frame_ = 0;
  rt_history_valid_ = false;
  update();
}

void shift::gui::Viewport::set_liquid_smoothing(float factor) {
  if(factor > 0.f && factor != liquid_smoothing_) {
    liquid_smoothing_ = factor;
    liquid_dirty_ = true;
    update();
  }
}

void shift::gui::Viewport::set_particle_speed_colors(bool enabled,
                                                     float full_speed,
                                                     float least_opacity,
                                                     float rest_speed) {
  particle_speed_colors_ = enabled;
  particle_full_speed_ = std::max(full_speed, 1e-30f);
  particle_rest_speed_ =
    std::clamp(rest_speed, 0.f, 0.999f * particle_full_speed_);
  particle_least_opacity_ = std::clamp(least_opacity, 0.001f, 1.f);
  // the ray tracer's instances hold the particles' colors
  rt_instances_dirty_ = true;
  rt_frame_ = 0;
  rt_history_valid_ = false;
  update();
}

bool shift::gui::Viewport::ParticleTint(const Scene& scene,
                                        const SceneInstance& instance,
                                        float tint[4]) const {
  const int g = instance.body_index - scene.body_count;
  if(!particle_speed_colors_ || g < 0) {
    return false;
  }
  const float speed = size_t(g) < poses_.particle_speeds.size()
                        ? poses_.particle_speeds[size_t(g)]
                        : 0.f;
  const float t =
    std::clamp((speed - particle_rest_speed_) /
                 (particle_full_speed_ - particle_rest_speed_), 0.f, 1.f);
  // the color map at t, between its samples (as mesh.frag the stress's)
  ksl_vec3f_t color = ksl_vec3f(t, 0.2f, 1.f - t);
  const size_t n = color_map_.size();
  if(n == 1) {
    color = color_map_[0];
  } else if(n > 1) {
    const float x = t * float(n - 1);
    const size_t k = std::min(size_t(x), n - 2);
    const float f = x - float(k);
    color = color_map_[k];
    ksl_vec3f_scale(&color, 1.f - f);
    ksl_axpy_vvf(f, &color_map_[k + 1], &color);
  }
  tint[0] = color.x;
  tint[1] = color.y;
  tint[2] = color.z;
  tint[3] = particle_least_opacity_ + (1.f - particle_least_opacity_) * t;
  return true;
}

void shift::gui::Viewport::set_section(bool enabled,
                                       const ksl_vec3f_t& normal,
                                       float offset) {
  section_enabled_ = enabled;
  section_normal_ = Normalized(normal);
  section_offset_ = offset;
  rt_frame_ = 0;
  rt_history_valid_ = false;
  update();
}

void shift::gui::Viewport::SectionUniforms(float section[4]) const {
  if(section_enabled_) {
    CopyVector(section_normal_, section_offset_, section);
  } else {
    // a zero normal: no point is beyond the plane
    const float none[4] = {0.f, 0.f, 0.f, 0.f};
    CopyArray(none, section);
  }
}

void shift::gui::Viewport::set_frame_axes(std::vector<FrameAxes> axes) {
  frame_axes_ = std::move(axes);
  update();
}

void shift::gui::Viewport::set_frame_axes_scale(float scale) {
  frame_axes_scale_ = scale;
  update();
}

void shift::gui::Viewport::set_joint_axes(std::vector<JointAxis> axes) {
  joint_axes_ = std::move(axes);
  update();
}

void shift::gui::Viewport::set_joint_color(const ksl_vec3f_t& color) {
  joint_color_ = color;
  update();
}

void shift::gui::Viewport::set_joint_thickness(float thickness) {
  joint_thickness_ = thickness;
  update();
}

void shift::gui::Viewport::set_render_scale(float scale) {
  render_scale_ = std::clamp(scale, 0.25f, 1.f);
  // initialize makes the images of the new size
  update();
}

void shift::gui::Viewport::set_output_scale(float scale) {
  output_scale_ = std::clamp(scale, 0.25f, 1.f);
  update(); // initialize makes the images of the new size
}

QSize shift::gui::Viewport::ScaledOutputSize(const QSize& window) const {
  if(output_scale_ >= 1.f) {
    return window;
  }
  return QSize(
    std::max(int(std::lround(window.width() * output_scale_)), 1),
    std::max(int(std::lround(window.height() * output_scale_)), 1));
}

QSize shift::gui::Viewport::RayTracedOutputSize() const {
  const QSize full = get_render_target()->pixelSize();
  // offscreen images at their full size, unless they are to be made as the
  // window makes them
  if(is_offscreen() && !dlss_offscreen_) {
    return full;
  }
  return ScaledOutputSize(full);
}

QSize shift::gui::Viewport::RayTracedSize() const {
  const QSize full = RayTracedOutputSize();
  if(is_offscreen() && !dlss_offscreen_) {
    return full;
  }
  if(WantsDlss()) {
    const QSize render_size = dlss_.RenderSize(full, dlss_quality_);
    if(!render_size.isEmpty()) {
      return render_size; // DLSS's mode, in place of the render scale
    }
  }
  if(render_scale_ >= 1.f) {
    return full;
  }
  return QSize(std::max(int(std::lround(full.width() * render_scale_)), 1),
               std::max(int(std::lround(full.height() * render_scale_)), 1));
}

void shift::gui::Viewport::set_lod_tolerance(float pixels) {
  lod_tolerance_ = std::max(pixels, 0.f);
  // the ray tracer's levels follow it (CameraEntry)
  rt_frame_ = 0;
  update();
}

void shift::gui::Viewport::set_export_quality(float lod_tolerance,
                                              float draw_distance_scale) {
  export_lod_tolerance_ = std::max(lod_tolerance, 0.f);
  export_draw_distance_scale_ = std::max(draw_distance_scale, 1.f);
  if(offscreen_target_) {
    rt_instances_dirty_ = true;
    rt_frame_ = 0;
  }
}

float shift::gui::Viewport::RenderLodTolerance() const {
  return offscreen_target_ ? export_lod_tolerance_ : lod_tolerance_;
}

float shift::gui::Viewport::DrawDistanceScale() const {
  return offscreen_target_ ? export_draw_distance_scale_ : 1.f;
}

float shift::gui::Viewport::MeshReach(const SceneMesh& mesh) const {
  const bool impostor = !mesh.lods.empty() && mesh.lods.back().material >= 0;
  return mesh.draw_distance *
         (impostor ? std::max(DrawDistanceScale(), kImpostorReach)
                   : DrawDistanceScale());
}

void shift::gui::Viewport::set_hidden_bodies(std::vector<bool> hidden) {
  hidden_bodies_ = std::move(hidden);
  // which the ray tracer reads from its table of the bodies drawn
  rt_visibility_dirty_ = true;
  rt_frame_ = 0;
  update();
}

void shift::gui::Viewport::set_hidden_terrains(std::vector<bool> hidden) {
  hidden_terrains_ = std::move(hidden);
  rt_visibility_dirty_ = true;
  rt_frame_ = 0;
  update();
}

void shift::gui::Viewport::set_hidden_particles(std::vector<bool> hidden) {
  if(hidden != hidden_particles_) {
    liquid_dirty_ = true; // a liquid shown or hidden
  }
  hidden_particles_ = std::move(hidden);
  update();
}

bool shift::gui::Viewport::is_mesh_shown(int mesh) const {
  if(!simulation_) {
    return true;
  }
  const Scene& scene = simulation_->get_scene();
  if(mesh < 0 || mesh >= static_cast<int>(scene.meshes.size())) {
    return true;
  }
  /* a mesh drawn on a flexible body, while the body shows its stresses */
  const int body = scene.meshes[size_t(mesh)].flex_visual_body;
  if(body >= 0 && body < static_cast<int>(flex_stress_bodies_.size()) &&
     flex_stress_bodies_[size_t(body)]) {
    return false;
  }
  if(hidden_terrains_.empty()) {
    return true;
  }
  const int terrain = scene.meshes[size_t(mesh)].terrain;
  return terrain < 0 || terrain >= static_cast<int>(hidden_terrains_.size()) ||
         !hidden_terrains_[size_t(terrain)];
}

void shift::gui::Viewport::set_flex_mesh_surfaces(
  std::vector<bool> mesh_surface) {
  flex_mesh_surfaces_ = std::move(mesh_surface);
  // the ray tracer's instances: those of the surface drawn (Drawn)
  rt_visibility_dirty_ = true;
  rt_frame_ = 0;
  update();
}

bool shift::gui::Viewport::is_flex_cad_covered(int cad, int body) const {
  const Scene& scene = simulation_->get_scene();
  if(cad < 0 || size_t(cad) >= scene.cads.size() ||
     scene.cads[size_t(cad)].flex_mesh < 0 ||
     (body >= 0 && body < static_cast<int>(flex_stress_bodies_.size()) &&
      flex_stress_bodies_[size_t(body)])) {
    return false;
  }
  return std::any_of(scene.meshes.begin(), scene.meshes.end(),
                     [body](const SceneMesh& mesh) {
                       return mesh.flex_visual_body == body;
                     });
}

void shift::gui::Viewport::set_flex_stress_bodies(std::vector<bool> stresses) {
  flex_stress_bodies_ = std::move(stresses);
  rt_visibility_dirty_ = true;
  rt_frame_ = 0;
  update();
}

void shift::gui::Viewport::set_flex_mesh_edges(std::vector<bool> edges) {
  flex_mesh_edges_ = std::move(edges);
  update();
}

void shift::gui::Viewport::set_color_map(
  const std::vector<ksl_vec3f_t>& colors) {
  color_map_ = colors;
  rt_frame_ = 0;
  update();
}

float shift::gui::Viewport::get_flex_stress_maximum() const {
  float largest = 0.f;
  for(const GpuMesh& gpu : gpu_meshes_) {
    if(gpu.flex_shown.stress == FlexUpdate::Stress::kNone) {
      continue;
    }
    largest = std::max(largest, gpu.flex >= 0 && flex_gpu_
                                  ? flex_gpu_->get_stress_maximum(gpu.flex)
                                  : gpu.stress_maximum);
  }
  return largest;
}

float shift::gui::Viewport::get_flex_safety_factor_minimum() const {
  float smallest = 0.f;
  for(const GpuMesh& gpu : gpu_meshes_) {
    const FlexUpdate& shown = gpu.flex_shown;
    if(shown.stress == FlexUpdate::Stress::kNone ||
       shown.quantity != FlexUpdate::Quantity::kSafetyFactor) {
      continue;
    }
    const float largest = gpu.flex >= 0 && flex_gpu_
                            ? flex_gpu_->get_stress_maximum(gpu.flex)
                            : gpu.stress_maximum;
    const float factor = largest > 0.f
                           ? shown.yield_strength / largest
                           : std::numeric_limits<float>::infinity();
    smallest = smallest > 0.f ? std::min(smallest, factor) : factor;
  }
  return smallest;
}

void shift::gui::Viewport::set_flex_constrained_nodes(
  std::vector<bool> nodes) {
  flex_constrained_nodes_ = std::move(nodes);
  update();
}

void shift::gui::Viewport::FrameScene() {
  if(simulation_ && !poses_.bodies.empty()) {
    ksl_vec3f_t box_min, box_max;
    SceneBounds(simulation_->get_scene(), poses_, box_min, box_max);
    camera_.Frame(box_min, box_max);
    UpdateEnvironment();
  }
  rt_frame_ = 0;
  update();
}

void shift::gui::Viewport::FrameSphere(const ksl_vec3f_t& center,
                                       float radius) {
  const ksl_vec3f_t reach = ksl_vec3f(radius, radius, radius);
  ksl_vec3f_t box_min, box_max;
  ksl_subtract_vvf(&center, &reach, &box_min);
  ksl_add_vvf(&center, &reach, &box_max);
  camera_.Frame(box_min, box_max);
  UpdateEnvironment();
  rt_frame_ = 0;
  update();
}

void shift::gui::Viewport::set_view(float azimuth, float elevation) {
  camera_.set_direction(azimuth, elevation);
  FrameScene();
}

/*! true if two lists of poses differ, bit for bit */
static bool PosesDiffer(const std::vector<ksl_SE3f_t>& a,
                        const std::vector<ksl_SE3f_t>& b) {
  return a.size() != b.size() ||
         (!a.empty() &&
          std::memcmp(a.data(), b.data(), a.size() * sizeof(ksl_SE3f_t)) != 0);
}

bool shift::gui::Viewport::UpdatePoses() {
  Poses poses;
  bool changed = false;
  if(simulation_ && simulation_->TakePoses(poses)) {
    changed = PosesDiffer(poses.bodies, poses_.bodies) ||
              poses.lights != poses_.lights || poses.time != poses_.time;
    poses_ = std::move(poses);
  }
  if(changed) {
    blur_bodies_dirty_ = true;
    // the ray tracer's instances that may move follow them in its next
    // frame (UploadMovingInstances)
    LowerFloorBelowModel();
    if(follow_body_ >= 0 && follow_mode_ != FollowMode::kDrone &&
       follow_body_ < static_cast<int>(poses_.bodies.size())) {
      ksl_SE3f_t frame = FollowFrame(follow_body_, follow_mode_);
      if(follow_mode_ == FollowMode::kGround && follow_frame_.get_lag() > 0.f) {
        // a sub-frame of the shutter a moment back holds the frame taken
        follow_frame_.Apply(poses_.time, frame);
      }
      ksl_SE3f_t follow;
      ksl_product_ddf(&frame, &follow_offset_, &follow);
      camera_.set_follow(follow);
    }
  }
  // the drone each frame: the view may change while the poses do not
  if(is_drone_flying() && !drone_held_) {
    const ksl_vec3f_t camera = drone_.get_camera();
    UpdateDrone();
    const ksl_vec3f_t flown = drone_.get_camera();
    changed = changed || std::memcmp(&camera, &flown, sizeof(camera)) != 0;
  } else if(changed && drone_shutter_ && is_drone_flying() &&
            size_t(follow_body_) < poses_.bodies.size()) {
    // a sub-frame of the shutter: the camera where the drone flew at the
    // frame's time, carried along with the body from there, so that the
    // body it follows stays sharp and what it passes blurs
    const ksl_vec3f_t flown = drone_.get_camera();
    ksl_vec3f_t carried, eye, look_at;
    ksl_subtract_vvf(&poses_.bodies[follow_body_].t, &drone_body_at_, &carried);
    ksl_add_vvf(&flown, &carried, &eye);
    ksl_add_vvf(&drone_view_at_, &carried, &look_at);
    camera_.set_follow_looking(eye, look_at);
  }
  if(blur_bodies_dirty_ && WantsMotionBlur()) {
    UpdateBlurPoses();
  }
  return changed;
}

bool shift::gui::Viewport::GroundZ(float x, float y, float& z) const {
  bool found = false;
  const ksl_vec3_t point = {{x, y, 0.0}};
  for(const auto* terrain : simulation_->get_context()->get_active_terrain()) {
    ksl_vec3_t surface, normal;
    const auto* basic =
      dynamic_cast<const shift::core::terrain::Basic*>(terrain);
    if(basic ? basic->QueryUndisturbed(point, surface, normal)
             : terrain->Query(point, surface, normal)) {
      // the highest
      z = found ? std::min(z, float(surface.z)) : float(surface.z);
      found = true;
    }
  }
  float top;
  if(drone_structures_.Top(x, y, top)) {
    z = found ? std::min(z, top) : top;
    found = true;
  }
  // the drone flies over the water, not in it (water_over)
  float water;
  if(drone_distances_.water_over && WaterZ(x, y, water)) {
    z = found ? std::min(z, water) : water;
    found = true;
  }
  return found;
}

bool shift::gui::Viewport::WaterZ(float x, float y, float& z) const {
  bool found = false;
  const Scene& scene = simulation_->get_scene();
  for(size_t l = 0; l < scene.particles.size(); l++) {
    const SceneParticles& liquid = scene.particles[l];
    if(!liquid.liquid) {
      continue;
    }
    // the free surface where the liquid's particles are
    bool live = false;
    for(const LiquidSurface& surface : liquid_surfaces_) {
      if(surface.particles != int(l) || surface.nx == 0) {
        continue;
      }
      float top;
      if(LiquidSurfaceZ(surface, x, y, top)) {
        z = found ? std::min(z, top) : top;
        found = live = true;
      }
    }
    // else its still water, outside the box of its particles or where
    // they are not
    if(!live && liquid.still && x >= liquid.still_extent[0] &&
       x <= liquid.still_extent[1] && y >= liquid.still_extent[2] &&
       y <= liquid.still_extent[3]) {
      z = found ? std::min(z, liquid.still_level) : liquid.still_level;
      found = true;
    }
  }
  return found;
}

void shift::gui::Viewport::UpdateDrone() {
  if(follow_body_ >= static_cast<int>(poses_.bodies.size())) {
    return;
  }
  // where the camera is asked to be, held to the frame on the ground under
  // the body, and what it looks at; the frame headed the way the body
  // moves, so that behind is where it has come from (its heading while it
  // has not moved, or sliding sideways, or reversing), and turned slowly
  // (Drone::TurnHeading), so that a hairpin does not swing the place asked
  // for around the body faster than the drone can fly
  ksl_SE3f_t frame = FollowFrame(follow_body_, FollowMode::kGround);
  {
    // a body in water: the frame on the water, so that the drone holds its
    // height over the water as over the ground. The water's free surface
    // under the body, which the body stirs, rises and falls by tenths of a
    // metre from frame to frame: the frame raised by it smoothly, over
    // water_lag, so that the camera and the point it looks at do not bob;
    // with water_follow false, the frame stays on the ground under the water
    const Drone::Distances& settings = drone_distances_;
    float water, raise = 0.f;
    if(settings.water_follow && WaterZ(frame.t.x, frame.t.y, water) &&
       water < frame.t.z) {
      raise = frame.t.z - water;
    }
    const double since = poses_.time - drone_time_;
    if(since > 0.0 && since < double(settings.longest_flight) &&
       drone_water_set_) {
      const float blend =
        settings.water_lag > 0.f
          ? float(1.0 - std::exp(-since / double(settings.water_lag)))
          : 1.f;
      drone_water_raise_ += blend * (raise - drone_water_raise_);
    } else if(since != 0.0 || !drone_water_set_) {
      drone_water_raise_ = raise;
      drone_water_set_ = true;
    }
    frame.t.z -= drone_water_raise_;
  }
  {
    const ksl_vec3f_t& at = poses_.bodies[follow_body_].t;
    const double since_flown = poses_.time - drone_time_;
    const bool flown =
      since_flown > 0.0 && since_flown < double(drone_distances_.longest_flight);
    if(!drone_track_set_ || (since_flown != 0.0 && !flown)) {
      // from here on: the playback jumped, which is no motion
      drone_moving_ = false;
      drone_track_ = at;
      drone_track_set_ = true;
    }
    const float dx = at.x - drone_track_.x, dy = at.y - drone_track_.y;
    if(std::hypot(dx, dy) >= drone_distances_.motion_step) {
      drone_motion_heading_ = std::atan2(dy, dx);
      drone_moving_ = true;
      drone_track_ = at;
    }
    const float heading =
      drone_moving_ ? drone_motion_heading_
                    : std::atan2(frame.R.at[0][1], frame.R.at[0][0]);
    if(flown && drone_heading_set_) {
      // as far from the body as the place last asked for
      const float reach = std::hypot(drone_goal_.x - at.x, drone_goal_.y - at.y);
      drone_heading_ = Drone::TurnHeading(drone_heading_, heading,
                                          float(since_flown), reach,
                                          drone_distances_);
    } else if(since_flown != 0.0 || !drone_heading_set_) {
      drone_heading_ = heading;
      drone_heading_set_ = true;
    }
    const float c = std::cos(drone_heading_), s = std::sin(drone_heading_);
    frame.R.at[0][0] = c;
    frame.R.at[0][1] = s;
    frame.R.at[1][0] = -s;
    frame.R.at[1][1] = c;
  }
  drone_.set_distances(drone_distances_);
  if(!drone_obstacles_built_ ||
     drone_obstacle_height_ != drone_.get_obstacle_height() ||
     drone_obstacle_profile_ != drone_distances_.tree_profile) {
    // what stands as high as the drone's camera may come down to
    drone_obstacle_height_ = drone_.get_obstacle_height();
    drone_obstacle_profile_ = drone_distances_.tree_profile;
    drone_obstacles_.Build(simulation_->get_scene(), poses_.bodies,
                           drone_obstacle_height_, drone_obstacle_profile_);
  }
  if(drone_obstacles_built_ &&
     (drone_structure_grid_ != drone_distances_.structure_grid ||
      drone_structure_margin_ != drone_distances_.structure_margin)) {
    drone_structures_.Build(simulation_->get_scene(), poses_.bodies,
                            drone_distances_.structure_grid,
                            drone_distances_.structure_margin);
    drone_structure_grid_ = drone_distances_.structure_grid;
    drone_structure_margin_ = drone_distances_.structure_margin;
  }
  if(!drone_obstacles_built_) {
    drone_structures_.Build(simulation_->get_scene(), poses_.bodies,
                            drone_distances_.structure_grid,
                            drone_distances_.structure_margin);
    drone_structure_grid_ = drone_distances_.structure_grid;
    drone_structure_margin_ = drone_distances_.structure_margin;
    // the boxes of the moving bodies' meshes, in their coordinates: the
    // corners of each mesh's box, scaled and placed on the body. The
    // model's bodies only: not the particles of a DEM nor the stones the
    // tires throw (Scene::body_count on), which the camera flies through
    // as through the dust, and which would push it about as they pass
    const Scene& scene = simulation_->get_scene();
    std::vector<int> index(poses_.bodies.size(), -1);
    drone_body_boxes_.clear();
    const int bodies =
      std::min(scene.body_count, int(poses_.bodies.size()));
    for(const SceneInstance& instance : scene.instances) {
      const int b = instance.body_index;
      if(b <= 0 || b >= bodies || instance.mesh_index < 0 ||
         instance.mesh_index >= int(scene.meshes.size())) {
        continue;
      }
      const SceneMesh& mesh = scene.meshes[size_t(instance.mesh_index)];
      if(mesh.terrain >= 0 || !(mesh.bounds_max.x >= mesh.bounds_min.x)) {
        continue;
      }
      if(index[size_t(b)] < 0) {
        index[size_t(b)] = int(drone_body_boxes_.size());
        Drone::BodyBox box;
        box.pose = Identity();
        box.min = ksl_vec3f(1e30f, 1e30f, 1e30f);
        box.max = ksl_vec3f(-1e30f, -1e30f, -1e30f);
        drone_body_boxes_.push_back({b, box});
      }
      Drone::BodyBox& box = drone_body_boxes_[size_t(index[size_t(b)])].second;
      for(int corner = 0; corner < 8; corner++) {
        ksl_vec3f_t local = ksl_vec3f(
          instance.scale *
            ((corner & 1) ? mesh.bounds_max.x : mesh.bounds_min.x),
          instance.scale *
            ((corner & 2) ? mesh.bounds_max.y : mesh.bounds_min.y),
          instance.scale *
            ((corner & 4) ? mesh.bounds_max.z : mesh.bounds_min.z));
        ksl_vec3f_t on_body;
        ksl_product_dvf(&instance.placement, &local, &on_body);
        for(int k = 0; k < 3; k++) {
          box.min.at[k] = std::min(box.min.at[k], on_body.at[k]);
          box.max.at[k] = std::max(box.max.at[k], on_body.at[k]);
        }
      }
    }
    drone_obstacles_built_ = true;
  }
  {
    std::vector<Drone::BodyBox> boxes;
    boxes.reserve(drone_body_boxes_.size());
    for(const auto& [b, box] : drone_body_boxes_) {
      boxes.push_back(box);
      boxes.back().pose = poses_.bodies[size_t(b)];
    }
    drone_.set_bodies(std::move(boxes));
  }
  const Drone::GroundQuery ground = [this](float x, float y, float& z) {
    return GroundZ(x, y, z);
  };
  // the eye and the target in the frame followed
  const ksl_vec3f_t eye = camera_.get_turntable_position();
  ksl_vec3f_t eye_local, target_local;
  ksl_product_dvf(&follow_offset_, &eye, &eye_local);
  ksl_product_dvf(&follow_offset_, &camera_.get_turntable_target(),
                  &target_local);
  // to the side facing down the mountain: crossed to when the ground there
  // is clearly lower, and not again for a while; where it was asked for
  // until the ground decides
  // the view steered (dragged or zoomed) since the last update: the side
  // is the one the view is steered to, and stays a while
  const bool steered = drone_steered_;
  drone_steered_ = false;
  const float drop = Drone::DownhillSide(frame, ground, drone_distances_);
  const double since = std::fabs(poses_.time - drone_side_time_);
  if(drone_side_ == 0.f || steered) {
    if(steered && (eye_local.y < 0.f ? -1.f : 1.f) != drone_side_) {
      drone_side_time_ = poses_.time;
    }
    drone_side_ = eye_local.y < 0.f ? -1.f : 1.f;
  }
  bool crossed = false;
  if(!steered && drop * drone_side_ < -drone_distances_.side_drop &&
     since >= double(drone_distances_.side_dwell)) {
    drone_side_ = -drone_side_;
    drone_side_time_ = poses_.time;
    crossed = true;
  }
  if(eye_local.y * drone_side_ < 0.f) {
    // the turntable mirrored across the body with the camera, so that it
    // holds the view shown and steering starts from there
    eye_local.y = -eye_local.y;
    target_local.y = -target_local.y;
    ksl_vec3f_t eye_turntable, target_turntable;
    ksl_product_dinvvf(&follow_offset_, &eye_local, &eye_turntable);
    ksl_product_dinvvf(&follow_offset_, &target_local, &target_turntable);
    camera_.set_turntable(eye_turntable, target_turntable);
  }
  // up and down, and now and then pulled back to show more of the road
  eye_local =
    Drone::Wander(eye_local, target_local, poses_.time, drone_distances_);
  ksl_vec3f_t goal, look_at;
  ksl_product_dvf(&frame, &eye_local, &goal);
  ksl_product_dvf(&frame, &target_local, &look_at);
  // the camera looks ahead of the body, to show the road coming up; the
  // drone keeps the body itself in sight (look_at)
  const ksl_vec3f_t ahead_local = Drone::LookAhead(eye_local, target_local, drone_distances_.look_ahead);
  ksl_vec3f_t view_at;
  ksl_product_dvf(&frame, &ahead_local, &view_at);
  const double dt = poses_.time - drone_time_;
  ksl_vec3f_t moved;
  ksl_subtract_vvf(&goal, &drone_goal_, &moved);
  const double longest = double(drone_distances_.longest_flight);
  if(!steered && dt > 0.0 && dt < longest) {
    // the goal's velocity, smoothed over a few tenths of a second
    // (not the jump of the goal across the body to the other side), and
    // its acceleration, the change of that velocity smoothed again, no more
    // than the drone has
    const float blend =
      crossed ? 0.f
              : std::min(float(dt) / drone_distances_.goal_velocity_lag, 1.f);
    const float blend_acceleration =
      crossed
        ? 0.f
        : std::min(float(dt) / drone_distances_.goal_acceleration_lag, 1.f);
    for(int k = 0; k < 3; k++) {
      const float before = drone_goal_velocity_.at[k];
      drone_goal_velocity_.at[k] +=
        blend * (moved.at[k] / float(dt) - drone_goal_velocity_.at[k]);
      drone_goal_acceleration_.at[k] +=
        blend_acceleration *
        ((drone_goal_velocity_.at[k] - before) / float(dt) -
         drone_goal_acceleration_.at[k]);
    }
    const float acceleration = ksl_vec3f_l2norm(&drone_goal_acceleration_);
    if(acceleration > drone_distances_.max_acceleration) {
      ksl_vec3f_scale(&drone_goal_acceleration_,
                      drone_distances_.max_acceleration / acceleration);
    }
    drone_.Fly(float(dt), goal, drone_goal_velocity_,
               drone_goal_acceleration_, look_at, ground, drone_obstacles_);
  } else if(steered || dt != 0.0) {
    // the playback jumped, or the view was steered: the drone where the
    // camera is asked to be, clear of what is there, so that the view
    // answers the mouse as the other modes do. With the poses still and the
    // view not steered (another update in the same frame), the drone stays
    // where it is: a goal moved then (to the other side) is flown to with
    // the poses that follow, not jumped to
    if(steered && dt > 0.0 && dt < longest) {
      // steered while playing: moving on with the body, as it was
      drone_.Reset(drone_.Clear(goal, ground, drone_obstacles_),
                   drone_goal_velocity_);
    } else {
      drone_.Reset(drone_.Clear(goal, ground, drone_obstacles_));
      drone_goal_velocity_ = ksl_vec3f(0.f, 0.f, 0.f);
      drone_goal_acceleration_ = ksl_vec3f(0.f, 0.f, 0.f);
    }
  }
  drone_time_ = poses_.time;
  drone_goal_ = goal;
  drone_view_at_ = view_at;
  drone_body_at_ = poses_.bodies[follow_body_].t;
  camera_.set_follow_looking(drone_.get_camera(), view_at);
}

bool shift::gui::Viewport::BlurCameraViews(const QMatrix4x4& projection,
                                           QMatrix4x4& open,
                                           QMatrix4x4& close) const {
  const size_t b = size_t(follow_body_);
  if(follow_body_ < 0 || b >= blur_open_bodies_.size() ||
     b >= poses_.bodies.size()) {
    return false;
  }
  const float h = float(0.5 * get_exposure_time() /
                        double(std::max(blur_subframes_, 1)));
  for(int k = 0; k < 2; k++) {
    const ksl_SE3f_t& pose = k == 0 ? blur_open_bodies_[b]
                                    : blur_close_bodies_[b];
    Camera camera = camera_;
    if(follow_mode_ == FollowMode::kDrone) {
      if(!is_drone_flying()) {
        return false;
      }
      ksl_vec3f_t eye = drone_.get_camera(), moved, look_at;
      if(drone_shutter_) {
        // a sub-frame of the shutter: carried along with the body, as the
        // sub-frame's camera is (UpdatePoses)
        ksl_subtract_vvf(&pose.t, &drone_body_at_, &moved);
        ksl_add_vvf(&moved, &eye, &eye);
      } else {
        // the drone along its velocity; where it looks, with the body
        const float sign = k == 0 ? -h : h;
        const ksl_vec3f_t velocity = drone_.get_velocity();
        ksl_axpy_vvf(sign, &velocity, &eye);
        ksl_subtract_vvf(&pose.t, &poses_.bodies[b].t, &moved);
      }
      ksl_add_vvf(&drone_view_at_, &moved, &look_at);
      camera.set_follow_looking(eye, look_at);
    } else {
      ksl_SE3f_t frame = FollowFrameOf(pose, follow_mode_);
      if(follow_mode_ == FollowMode::kGround && follow_frame_.get_lag() > 0.f) {
        // the smoothed heading and height of the frame, at the body's place
        // then
        follow_frame_.Hold(frame);
      }
      ksl_SE3f_t follow;
      ksl_product_ddf(&frame, &follow_offset_, &follow);
      camera.set_follow(follow);
    }
    (k == 0 ? open : close) =
      projection * ToQMatrix4x4(camera.get_view_matrix());
  }
  return true;
}

ksl_SE3f_t shift::gui::Viewport::FollowFrame(int body, FollowMode mode) const {
  return FollowFrameOf(poses_.bodies[body], mode);
}

ksl_SE3f_t shift::gui::Viewport::FollowFrameOf(const ksl_SE3f_t& pose,
                                               FollowMode mode) const {
  if(mode == FollowMode::kBody) {
    return pose;
  }
  // the height of the ground under the body; without a terrain the ground is
  // flat at z = 0, as it is for the tires
  float ground_z = 0.f;
  const ksl_vec3_t point = {{pose.t.x, pose.t.y, pose.t.z}};
  for(const auto* terrain : simulation_->get_context()->get_active_terrain()) {
    ksl_vec3_t surface, normal;
    // the worker may be changing a deformable terrain: the undisturbed
    // surface, which never changes, is safe to read from this thread
    const auto* basic =
      dynamic_cast<const shift::core::terrain::Basic*>(terrain);
    if(basic ? basic->QueryUndisturbed(point, surface, normal)
             : terrain->Query(point, surface, normal)) {
      ground_z = static_cast<float>(surface.z);
      break;
    }
  }
  return Camera::GroundFrame(pose, ground_z);
}

void shift::gui::Viewport::set_follow_body(int body, FollowMode mode) {
  follow_frame_.Reset();
  const bool was_flying = is_drone_flying();
  if(body < 0 || body >= static_cast<int>(poses_.bodies.size())) {
    follow_body_ = -1;
    camera_.ClearFollow();
  } else {
    // the camera does not move: changing bodies keeps the current view
    const bool drone = mode == FollowMode::kDrone;
    ksl_vec3f_t position = camera_.get_position();
    if(drone && !was_flying) {
      // the drone on the camera's bearing from the body, asked to stay there
      // (Drone::Start: within its distances and elevation); the turntable
      // about the body, so that orbiting and zooming move the place asked
      // for about it
      const ksl_SE3f_t ground = FollowFrame(body, FollowMode::kGround);
      ksl_vec3f_t eye_local, target_local;
      ksl_product_dinvvf(&ground, &position, &eye_local);
      ksl_product_dinvvf(&ground, &poses_.bodies[body].t, &target_local);
      const ksl_vec3f_t start =
        Drone::Start(eye_local, target_local, drone_distances_);
      ksl_product_dvf(&ground, &start, &position);
      camera_.ClearFollow();
      camera_.set_turntable(position, poses_.bodies[body].t);
    }
    follow_body_ = body;
    follow_mode_ = mode;
    const ksl_SE3f_t frame =
      FollowFrame(body, drone ? FollowMode::kGround : mode);
    ksl_product_dinvdf(&frame, &camera_.get_follow(), &follow_offset_);
    if(drone && !was_flying) {
      // a run opened with an establishing shot starts pulled back, where
      // the shot is asked for, not at the camera's place
      ksl_vec3f_t start = position;
      if(drone_distances_.establishing_shot > 0.f) {
        const ksl_SE3f_t ground = FollowFrame(body, FollowMode::kGround);
        ksl_vec3f_t eye_local, target_local, wandered;
        ksl_product_dinvvf(&ground, &position, &eye_local);
        ksl_product_dinvvf(&ground, &poses_.bodies[body].t, &target_local);
        wandered = Drone::Wander(eye_local, target_local, poses_.time,
                                 drone_distances_);
        ksl_product_dvf(&ground, &wandered, &start);
      }
      drone_.Reset(start);
      drone_goal_ = position;
      drone_goal_velocity_ = ksl_vec3f(0.f, 0.f, 0.f);
      drone_goal_acceleration_ = ksl_vec3f(0.f, 0.f, 0.f);
      drone_time_ = poses_.time;
      drone_side_ = 0.f; // the side the camera is on
      drone_side_time_ = poses_.time;
      drone_heading_set_ = false; // the heading taken at once
      drone_water_set_ = false;   // the water under it taken at once
      drone_track_set_ = false;   // the motion taken from here on
      drone_moving_ = false;
    }
  }
  rt_frame_ = 0;
  update();
}

ksl_SE3f_t shift::gui::Viewport::LevelPose(const ksl_SE3f_t& pose) {
  const float heading = std::atan2(pose.R.at[0][1], pose.R.at[0][0]);
  const float c = std::cos(heading), s = std::sin(heading);
  ksl_SE3f_t level = pose;
  level.R.at[0][0] = c;
  level.R.at[0][1] = s;
  level.R.at[0][2] = 0.f;
  level.R.at[1][0] = -s;
  level.R.at[1][1] = c;
  level.R.at[1][2] = 0.f;
  level.R.at[2][0] = 0.f;
  level.R.at[2][1] = 0.f;
  level.R.at[2][2] = 1.f;
  return level;
}

void shift::gui::Viewport::PlaceCamera(int body, const ksl_SE3f_t& start,
                                       bool look_at_body, bool level) {
  if(body < 0 || body >= static_cast<int>(poses_.bodies.size())) {
    return;
  }
  // the camera's pose in the world: its x the direction it looks
  const ksl_SE3f_t pose =
    level ? LevelPose(poses_.bodies[body]) : poses_.bodies[body];
  ksl_SE3f_t camera;
  ksl_product_ddf(&pose, &start, &camera);
  ksl_vec3f_t target = pose.t;
  if(!look_at_body) {
    const ksl_vec3f_t x = ksl_vec3f(1.f, 0.f, 0.f);
    ksl_vec3f_t forward;
    ksl_product_drvf(&camera.R, &x, &forward);
    // as far ahead as the body's origin is from the camera
    const float reach = std::max(ksl_vec3f_l2norm(&start.t), 1.f);
    target = camera.t;
    ksl_axpy_vvf(reach, &forward, &target);
  }
  if(follow_body_ >= 0) {
    set_follow_body(-1);
  }
  camera_.set_turntable(camera.t, target);
  rt_frame_ = 0;
  update();
}

void shift::gui::Viewport::set_floor_below_model(float z) {
  PlaceFloor(ksl_vec3f(0.f, 0.f, z), ksl_vec3f(0.f, 0.f, -1.f));
  floor_below_model_ = true;
  LowerFloorBelowModel();
}

void shift::gui::Viewport::LowerFloorBelowModel() {
  if(!floor_below_model_ || !simulation_ || poses_.bodies.empty()) {
    return;
  }
  // the model's instances, listed once for each scene: a scene may have
  // many placed on its terrains
  const Scene& scene = simulation_->get_scene();
  if(floor_instances_scene_ != &scene ||
     floor_instances_count_ != scene.instances.size()) {
    floor_instances_ = SceneModelInstances(scene);
    floor_instances_scene_ = &scene;
    floor_instances_count_ = scene.instances.size();
  }
  ksl_vec3f_t box_min, box_max, size;
  SceneBounds(scene, poses_, floor_instances_, box_min, box_max);
  // +z is down: the lowest point has the largest z; leave a small gap so
  // the floor does not touch the model
  ksl_subtract_vvf(&box_max, &box_min, &size);
  const float gap = 0.01f * ksl_vec3f_l2norm(&size);
  const float level = box_max.z + gap;
  if(level > floor_origin_.z) {
    // lowered as the model settles, by a little in each frame
    PlaceFloor(ksl_vec3f(0.5f * (box_min.x + box_max.x),
                         0.5f * (box_min.y + box_max.y), level),
               ksl_vec3f(0.f, 0.f, -1.f), true);
  }
}

void shift::gui::Viewport::set_floor(const ksl_vec3f_t& point,
                                     const ksl_vec3f_t& normal) {
  floor_below_model_ = false;
  PlaceFloor(point, normal);
}

void shift::gui::Viewport::PlaceFloor(const ksl_vec3f_t& point,
                                      const ksl_vec3f_t& normal,
                                      bool keep_history) {
  floor_origin_ = point;
  floor_normal_ = Normalized(normal);
  // in-plane axes: the x axis projected onto the plane, so a level floor
  // keeps its grid along x and y
  ksl_vec3f_t x = ksl_vec3f(1.f, 0.f, 0.f);
  if(std::fabs(ksl_dot_vvf(&x, &floor_normal_)) > 0.9f) {
    x = ksl_vec3f(0.f, 1.f, 0.f);
  }
  ksl_axpy_vvf(-ksl_dot_vvf(&x, &floor_normal_), &floor_normal_, &x);
  floor_u_ = Normalized(x);
  ksl_cross_vvf(&floor_normal_, &floor_u_, &floor_v_);
  if(floor_enabled_) {
    rt_frame_ = 0;
    if(!keep_history) {
      rt_history_valid_ = false;
    }
  }
  update();
}

void shift::gui::Viewport::CopyFloorFrame(float out[16]) const {
  const ksl_vec3f_t* columns[4] = {&floor_u_, &floor_v_, &floor_normal_,
                                   &floor_origin_};
  for(int c = 0; c < 4; c++) {
    out[4 * c + 0] = columns[c]->x;
    out[4 * c + 1] = columns[c]->y;
    out[4 * c + 2] = columns[c]->z;
    out[4 * c + 3] = c == 3 ? 1.f : 0.f;
  }
}

void shift::gui::Viewport::UpdateEnvironment() {
  // size the floor grid to the model in its current pose; the floor itself
  // is the floor plane of the fixed body (see set_floor)
  ksl_vec3f_t box_min, box_max, extent;
  SceneBounds(simulation_->get_scene(), poses_, box_min, box_max);
  ksl_subtract_vvf(&box_max, &box_min, &extent);
  const float size = std::max(ksl_vec3f_l2norm(&extent), 1e-3f);
  floor_spacing_ = std::pow(10.f, std::floor(std::log10(size / 4.f)));
  floor_extent_ = 100.f * size;
  // the far plane past all that is drawn
  ksl_vec3f_t center;
  float radius;
  SceneSphere(simulation_->get_scene(), poses_, center, radius);
  camera_.set_scene_sphere(center, radius);
}

int shift::gui::Viewport::TakeFrameCount() {
  const int count = frame_count_;
  frame_count_ = 0;
  return count;
}

void shift::gui::Viewport::InitializeRhi() {
  QRhiVulkanInitParams params;
  params.inst = vulkanInstance();
  params.window = this;
  // the device extensions of DLSS, on whichever device is made
  params.deviceExtensions = Dlss::DeviceExtensions(*vulkanInstance());
  // a device that traces rays in hardware, if there is one, given to QRhi;
  // otherwise QRhi makes its own
  hardware_ = HardwareRayTracing::Create(vulkanInstance(), this,
                                         params.deviceExtensions);
  if(hardware_) {
    hardware_->set_profiling(gpu_profile_);
    QRhiVulkanNativeHandles handles;
    hardware_->FillNativeHandles(&handles);
    rhi_.reset(QRhi::create(QRhi::Vulkan, &params, {}, &handles));
    if(rhi_) {
      SHIFT_INFO("Tracing rays in hardware on " +
                 hardware_->get_device_name());
    } else {
      hardware_.reset();
    }
  }
  if(!rhi_) {
    rhi_.reset(QRhi::create(QRhi::Vulkan, &params));
  }
  if(!rhi_) {
    qWarning("Failed to create a Vulkan QRhi");
    return;
  }
  if(!dlss_.Initialize(rhi_.get()) && Dlss::is_built()) {
    SHIFT_INFO("NVIDIA DLSS is not available: " +
               dlss_.get_reason().toStdString() +
               "; ray tracing uses the viewer's own anti-aliasing");
  }
  swapchain_.reset(rhi_->newSwapChain());
  depth_stencil_.reset(rhi_->newRenderBuffer(QRhiRenderBuffer::DepthStencil,
                                             QSize(), 1,
                                             QRhiRenderBuffer::UsedWithSwapChainOnly));
  swapchain_->setWindow(this);
  swapchain_->setDepthStencil(depth_stencil_.get());
  swapchain_render_pass_.reset(
    swapchain_->newCompatibleRenderPassDescriptor());
  swapchain_->setRenderPassDescriptor(swapchain_render_pass_.get());

  // a device with lazily allocated memory gets the swap chain's depth buffer
  // in it (QRhiVulkan::createTransientImage), which a split render pass loses
  scene_in_texture_ = false;
  const auto* handles =
    static_cast<const QRhiVulkanNativeHandles*>(rhi_->nativeHandles());
  if(handles && handles->physDev) {
    VkPhysicalDeviceMemoryProperties memory{};
    vulkanInstance()->functions()->vkGetPhysicalDeviceMemoryProperties(
      handles->physDev, &memory);
    for(uint32_t k = 0; k < memory.memoryTypeCount; k++) {
      if(memory.memoryTypes[k].propertyFlags &
         VK_MEMORY_PROPERTY_LAZILY_ALLOCATED_BIT) {
        scene_in_texture_ = true;
      }
    }
  }
  if(qEnvironmentVariableIsSet("SHIFT_SCENE_TEXTURE")) {
    scene_in_texture_ = qEnvironmentVariableIntValue("SHIFT_SCENE_TEXTURE");
  }
  if(scene_in_texture_) {
    SHIFT_INFO("Drawing the scene into a texture: the device has lazily "
               "allocated memory, which does not keep the depth buffer");
  }
  {
    // made here, before the pipeline worker uses the device; also used
    // while a liquid is drawn (UpdateSceneTarget)
    present_sampler_.reset(rhi_->newSampler(
      QRhiSampler::Nearest, QRhiSampler::Nearest, QRhiSampler::None,
      QRhiSampler::ClampToEdge, QRhiSampler::ClampToEdge));
    present_sampler_->create();
    present_bindings_.reset(rhi_->newShaderResourceBindings());
    present_bindings_->create(); // the layout; UpdateSceneTarget binds it
    present_pipeline_.reset(rhi_->newGraphicsPipeline());
    present_pipeline_->setShaderStages(
      {{QRhiShaderStage::Vertex, LoadShader("fullscreen.vert.qsb")},
       {QRhiShaderStage::Fragment, LoadShader("blit.frag.qsb")}});
    present_pipeline_->setRenderPassDescriptor(swapchain_render_pass_.get());
    present_pipeline_->setTopology(QRhiGraphicsPipeline::Triangles);
    present_pipeline_->setCullMode(QRhiGraphicsPipeline::None);
  }
}

bool shift::gui::Viewport::UpdateSceneTarget() {
  // a liquid reads the scene drawn behind it, which the swap chain's images
  // do not allow: the scene is drawn into textures then
  if(!scene_in_texture_ && !is_liquid()) {
    if(scene_target_) {
      ReleaseLiquidResume();
      scene_target_.reset();
      scene_color_.reset();
      scene_depth_.reset();
    }
    return true;
  }
  const QSize size = swapchain_->currentPixelSize();
  if(scene_target_ && scene_color_->pixelSize() == size) {
    return true;
  }
  ReleaseLiquidResume();
  scene_target_.reset();
  scene_color_.reset(rhi_->newTexture(QRhiTexture::RGBA8, size, 1,
                                      QRhiTexture::RenderTarget));
  scene_depth_.reset(rhi_->newTexture(QRhiTexture::D32F, size, 1,
                                      QRhiTexture::RenderTarget));
  if(!scene_color_->create() || !scene_depth_->create()) {
    qWarning("Failed to create the scene textures");
    scene_target_.reset();
    return false;
  }
  QRhiTextureRenderTargetDescription description(
    QRhiColorAttachment(scene_color_.get()));
  description.setDepthTexture(scene_depth_.get());
  scene_target_.reset(rhi_->newTextureRenderTarget(description));
  // one render pass for every size, so that a resize keeps the pipelines
  if(!scene_render_pass_) {
    scene_render_pass_.reset(scene_target_->newCompatibleRenderPassDescriptor());
  }
  scene_target_->setRenderPassDescriptor(scene_render_pass_.get());
  if(!scene_target_->create()) {
    qWarning("Failed to create the scene render target");
    scene_target_.reset();
    return false;
  }
  present_bindings_->setBindings({QRhiShaderResourceBinding::sampledTexture(
    0, QRhiShaderResourceBinding::FragmentStage, scene_color_.get(),
    present_sampler_.get())});
  present_bindings_->create();
  if(!present_pipeline_->shaderResourceBindings()) {
    present_pipeline_->setShaderResourceBindings(present_bindings_.get());
    if(!present_pipeline_->create()) {
      qWarning("Failed to create the pipeline that presents the scene");
      scene_target_.reset();
      return false;
    }
  }
  return true;
}

void shift::gui::Viewport::PresentScene(QRhiCommandBuffer* cb) {
  QRhiRenderTarget* target = swapchain_->currentFrameRenderTarget();
  const QSize size = target->pixelSize();
  cb->beginPass(target, QColor(0, 0, 0), {1.0f, 0});
  cb->setGraphicsPipeline(present_pipeline_.get());
  cb->setViewport(QRhiViewport(0, 0, float(size.width()),
                               float(size.height())));
  cb->setShaderResources(present_bindings_.get());
  cb->draw(6);
  cb->endPass();
}

/* set_gpu_profile: the mean GPU time of each pass of the ray traced
frames, to the standard error */
void shift::gui::Viewport::PrintGpuProfile() {
  if(hardware_ && hardware_->is_profiling()) {
    std::vector<std::string> names = {"top level structure", "ray tracing",
                                      "sun shadow", "denoise: temporal",
                                      "denoise: variance"};
    for(int i = 0; i < kAtrousIterations; i++) {
      names.push_back("denoise: a-trous " + std::to_string(i + 1));
    }
    if(dlss_profiled_ == 2) {
      names.resize(3);
      names.push_back("Ray Reconstruction: inputs");
      names.push_back("Ray Reconstruction");
      names.push_back("tone mapping");
    } else if(dlss_profiled_ == 1) {
      names.push_back("denoise: composite");
      names.push_back("DLSS: inputs");
      names.push_back("DLSS");
    } else {
      names.push_back("denoise: composite");
      names.push_back("anti-aliasing");
    }
    if(blur_active_) {
      names.push_back("motion blur: motion");
      names.push_back("motion blur: tiles");
      names.push_back("motion blur: neighbors");
      names.push_back("motion blur: gather");
    }
    if(liquid_profiled_) {
      names.insert(names.begin() + 1, "liquid: field and photons");
    }
    std::vector<const char*> pointers;
    for(const auto& name : names) {
      pointers.push_back(name.c_str());
    }
    std::fprintf(stderr, "%s",
                 hardware_->TakeProfileReport(pointers.data(),
                                          int(pointers.size()))
                   .c_str());
  }
}

void shift::gui::Viewport::ReleaseRhi() {
  FinishPipelineCompile(true);
  ReleaseLiquidResume();
  offscreen_target_.reset();
  offscreen_render_pass_.reset();
  offscreen_depth_.reset();
  offscreen_depth_texture_.reset();
  offscreen_texture_.reset();
  ReleaseAll();
  scene_target_.reset();
  scene_render_pass_.reset();
  scene_color_.reset();
  scene_depth_.reset();
  present_pipeline_.reset();
  present_bindings_.reset();
  present_sampler_.reset();
  scene_in_texture_ = false;
  dlss_.Shutdown(); // before the device goes
  dlss_failed_ = false;
  ray_reconstruction_failed_ = false;
  device_resources_ready_ = false;
  swapchain_ready_ = false;
  swapchain_render_pass_.reset();
  swapchain_.reset();
  depth_stencil_.reset();
  rhi_.reset();
  PrintGpuProfile();
  // the device last, as QRhi used it
  hardware_scene_ = false;
  hardware_.reset();
}

QRhiRenderTarget* shift::gui::Viewport::get_render_target() const {
  if(offscreen_target_) {
    return offscreen_target_.get();
  }
  if(scene_target_) {
    return scene_target_.get();
  }
  return swapchain_->currentFrameRenderTarget();
}

bool shift::gui::Viewport::BeginOffscreen(const QSize& size, QString& error) {
  FinishPipelineCompile(true);
  EndOffscreen();
  if(!rhi_) {
    error = "the viewport has no graphics device yet";
    return false;
  }
  const int maximum = rhi_->resourceLimit(QRhi::TextureSizeMax);
  if(size.width() <= 0 || size.height() <= 0 || size.width() > maximum ||
     size.height() > maximum) {
    error = QString("the graphics device renders images of 1 to %1 pixels "
                    "a side, not %2 x %3")
              .arg(maximum)
              .arg(size.width())
              .arg(size.height());
    return false;
  }
  offscreen_texture_.reset(rhi_->newTexture(
    QRhiTexture::RGBA8, size, 1,
    QRhiTexture::RenderTarget | QRhiTexture::UsedAsTransferSource));
  QRhiTextureRenderTargetDescription description(
    QRhiColorAttachment(offscreen_texture_.get()));
  bool depth_made = false;
  if(scene_in_texture_ || is_liquid()) {
    // as the scene's target: a depth buffer the device keeps, and that a
    // liquid reads
    offscreen_depth_texture_.reset(rhi_->newTexture(
      QRhiTexture::D32F, size, 1, QRhiTexture::RenderTarget));
    depth_made = offscreen_depth_texture_->create();
    description.setDepthTexture(offscreen_depth_texture_.get());
  } else {
    offscreen_depth_.reset(
      rhi_->newRenderBuffer(QRhiRenderBuffer::DepthStencil, size, 1));
    depth_made = offscreen_depth_->create();
    description.setDepthStencilBuffer(offscreen_depth_.get());
  }
  if(!offscreen_texture_->create() || !depth_made) {
    error = "could not allocate the image";
    EndOffscreen();
    return false;
  }
  offscreen_target_.reset(rhi_->newTextureRenderTarget(description));
  offscreen_render_pass_.reset(
    offscreen_target_->newCompatibleRenderPassDescriptor());
  offscreen_target_->setRenderPassDescriptor(offscreen_render_pass_.get());
  if(!offscreen_target_->create()) {
    error = "could not create the render target";
    EndOffscreen();
    return false;
  }
  // the ray tracer's reach of placed scenery follows the export's draw
  // distance (FillInstance)
  rt_instances_dirty_ = true;
  return true;
}

bool shift::gui::Viewport::RenderOffscreen(int samples,
                                           std::vector<uint8_t>& rgba) {
  return RenderOffscreen(samples, rgba, nullptr);
}

bool shift::gui::Viewport::RenderOffscreen(
  int samples, std::vector<uint8_t>& rgba,
  const std::function<void(double)>& show_offset) {
  if(!rhi_ || !offscreen_target_) {
    return false;
  }
  if(cad_triangles_dirty_) {
    TriangulateCad();
  }
  if(!device_resources_ready_) {
    // a frame that only makes the device's resources, which decide
    // whether the samples can be ray traced: before the window's first
    // frame (when the shaders' pipelines are slow to make, the image can be
    // asked for first), ray_tracing_supported_ is not yet set
    QRhiCommandBuffer* cb = nullptr;
    if(rhi_->beginOffscreenFrame(&cb) != QRhi::FrameOpSuccess) {
      return false;
    }
    initialize();
    if(rhi_->endOffscreenFrame() != QRhi::FrameOpSuccess) {
      return false;
    }
  }
  if(render_mode_ != RenderMode::kRayTraced || !ray_tracing_supported_) {
    samples = 1;
  }
  const int count = std::max(samples, 1);
  // the shutter: sub-frames at the middles of equal shares of the exposure
  const bool shutter = show_offset && motion_blur_ == MotionBlur::kShutter &&
                       WantsMotionBlur();
  if(shutter && blur_subframes_ != count) {
    blur_subframes_ = count;
    blur_bodies_dirty_ = true;
  }
  const double exposure = get_exposure_time();
  QRhiReadbackResult readback;
  offscreen_samples_ = count;
  // the camera drone flies once a frame, at the frame's time: the shutter's
  // sub-frames before and after it are not its flight, and a sub-frame
  // earlier than the last would be taken for a jump of the playback, which
  // puts the drone where it is asked to be at once; through them its camera
  // is carried along with the body it follows (UpdatePoses), which stays
  // sharp while what it passes blurs
  struct HeldDrone {
    bool& held;
    const bool was;
    bool& carried;
    ~HeldDrone() {
      held = was;
      carried = false;
    }
  } held_drone{drone_held_, drone_held_, drone_shutter_};
  if(shutter) {
    drone_held_ = true;
    drone_shutter_ = true;
  }
  for(int s = 0; s < count; s++) {
    if(shutter) {
      show_offset(exposure * ((double(s) + 0.5) / double(count) - 0.5));
      film_sample_ = s;
      film_samples_ = count;
    }
    QRhiCommandBuffer* cb = nullptr;
    if(rhi_->beginOffscreenFrame(&cb) != QRhi::FrameOpSuccess) {
      rt_still_ = false;
      film_samples_ = 0;
      offscreen_samples_ = 0;
      return false;
    }
    initialize();
    // the samples after the first see what the first did: the scene's
    // structure is built once (RenderRayTraced); not so the sub-frames of
    // a shutter, which move
    rt_still_ = !shutter && s > 0;
    render(cb);
    rt_still_ = false;
    if(s == std::max(samples, 1) - 1) {
      QRhiResourceUpdateBatch* batch = rhi_->nextResourceUpdateBatch();
      batch->readBackTexture(QRhiReadbackDescription(offscreen_texture_.get()),
                             &readback);
      cb->resourceUpdate(batch);
    }
    // waits for the GPU, so the readback is complete after the last frame
    if(rhi_->endOffscreenFrame() != QRhi::FrameOpSuccess) {
      film_samples_ = 0;
      offscreen_samples_ = 0;
      return false;
    }
  }
  film_samples_ = 0;
  offscreen_samples_ = 0;
  const int width = readback.pixelSize.width();
  const int height = readback.pixelSize.height();
  const size_t row = size_t(width) * 4;
  if(width <= 0 || size_t(readback.data.size()) < row * height) {
    return false;
  }
  rgba.resize(row * height);
  const bool flip = rhi_->isYUpInFramebuffer();
  for(int y = 0; y < height; y++) {
    const int source = flip ? height - 1 - y : y;
    std::memcpy(rgba.data() + row * y, readback.data.constData() + row * source,
                row);
  }
  return true;
}

void shift::gui::Viewport::EndOffscreen() {
  if(!offscreen_target_ && !offscreen_texture_) {
    return;
  }
  PrintGpuProfile();
  ReleaseLiquidResume();
  offscreen_target_.reset();
  offscreen_render_pass_.reset();
  offscreen_depth_.reset();
  offscreen_depth_texture_.reset();
  offscreen_texture_.reset();
  // the pipelines were made for the offscreen render pass
  pipeline_render_pass_ = nullptr;
  rt_history_valid_ = false;
  rt_frame_ = 0;
  rt_instances_dirty_ = true; // the viewer's draw distance again
  if(blur_subframes_ != 1) {
    blur_subframes_ = 1;
    blur_bodies_dirty_ = true;
  }
  blur_camera_set_ = false;
  update();
}

void shift::gui::Viewport::exposeEvent(QExposeEvent*) {
  if(isExposed() && !rhi_) {
    InitializeRhi();
  }
  if(isExposed() && rhi_) {
    // drawn on the update request, not here: the expose can be delivered
    // while the window system is presenting (macOS delivers it from Core
    // Animation's transaction commit), and a frame drawn then waits for a
    // swap chain image that is only released once the commit ends
    update();
    // On Wayland, Qt (6.12) takes a window covered by another one as hidden,
    // and an update requested before is neither delivered nor dropped once
    // the window shows again: every later request waits for it, and the view
    // stands still for good. Delivered here
    if(QGuiApplication::platformName().startsWith("wayland")) {
      QMetaObject::invokeMethod(
        this,
        [this]() {
          if(isExposed() && handle() && handle()->hasPendingUpdateRequest()) {
            handle()->deliverUpdateRequest();
          }
        },
        Qt::QueuedConnection);
    }
  }
}

bool shift::gui::Viewport::event(QEvent* event) {
  switch(event->type()) {
    case QEvent::UpdateRequest:
      if(isExposed() && rhi_) {
        if(UpdatePoses() ||
           (simulation_ && simulation_->HasShownUpdates())) {
          frame_stale_ = true;
        }
        // otherwise the window keeps showing the previous frame
        if(frame_stale_) {
          RenderFrame();
        }
      }
      break;
    case QEvent::PlatformSurface:
      // the swap chain must go before the native surface does
      if(static_cast<QPlatformSurfaceEvent*>(event)->surfaceEventType() ==
         QPlatformSurfaceEvent::SurfaceAboutToBeDestroyed) {
        ReleaseRhi();
      }
      break;
    default:
      break;
  }
  return QWindow::event(event);
}

void shift::gui::Viewport::RenderFrame() {
  if(offscreen_target_) {
    return; // the window waits until offscreen rendering ends
  }
  if(!FinishPipelineCompile(false)) {
    return; // drawn once the worker has made the pipelines
  }
  if(!swapchain_ready_ ||
     swapchain_->currentPixelSize() != swapchain_->surfacePixelSize()) {
    swapchain_ready_ = swapchain_->createOrResize();
    if(!swapchain_ready_) {
      return; // zero size, e.g. minimized
    }
  }
  if(!UpdateSceneTarget()) {
    scene_in_texture_ = false; // drawn to the swap chain after all
    pipeline_render_pass_ = nullptr; // the pipelines are made again for it
  }

  if(cad_triangles_dirty_) {
    TriangulateCad(); // in a frame of its own, before the scene's upload
    if(!pending_pipelines_.empty()) {
      StartPipelineCompile(); // and triangulated once it is made
      return;
    }
  }
  const QRhi::FrameOpResult result = rhi_->beginFrame(swapchain_.get());
  if(result == QRhi::FrameOpSwapChainOutOfDate) {
    swapchain_ready_ = false;
    update();
    return;
  }
  if(result != QRhi::FrameOpSuccess) {
    return;
  }
  initialize();
  // before render, which marks the frame stale again while ray traced
  // samples are accumulating
  frame_stale_ = false;
  render(swapchain_->currentFrameCommandBuffer());
  if(scene_target_) {
    PresentScene(swapchain_->currentFrameCommandBuffer());
  }
  rhi_->endFrame(swapchain_.get());
  // the pipelines this frame queued, made before the next draws
  StartPipelineCompile();
}

void shift::gui::Viewport::initialize() {
  if(!device_resources_ready_) {
    CreateDeviceResources();
    device_resources_ready_ = true;
    scene_dirty_ = simulation_ != nullptr;
  }
  if(output_size_ != get_render_target()->pixelSize() ||
     (ray_tracing_supported_ &&
      (rt_size_ != RayTracedSize() ||
       rt_output_size_ != RayTracedOutputSize() ||
       WantsDlss() != dlss_active_ ||
       WantsRayReconstruction() != ray_reconstruction_active_ ||
       WantsMotionBlur() != blur_active_))) {
    CreateSizeDependentResources();
  }
  if(pipeline_render_pass_ != get_render_target()->renderPassDescriptor()) {
    CreatePipelines();
  }
}

void shift::gui::Viewport::ReleaseAll() {
  FinishPipelineCompile(true);
  pending_pipelines_.clear();
  cad_triangulate_pipeline_.reset();
  cad_triangulate_layout_.reset();
  cad_triangulate_dummies_.clear();
  axes_pipeline_.reset();
  overlay_pipeline_.reset();
  overlay_bindings_.reset();
  overlay_texture_.reset();
  overlay_uploaded_ = false;
  axes_instances_.reset();
  axes_indices_.reset();
  axes_vertices_.reset();
  axes_mesh_uploaded_ = false;
  axes_instance_count_ = 0;
  cad_pipeline_.reset();
  gpu_cads_.clear();
  cad_rigid_grids_.reset();
  cad_ubo_.reset();
  terrain_pipeline_.reset();
  gpu_terrains_.clear();
  fluid_pipeline_.reset();
  fluid_sphere_pipeline_.reset();
  fluid_bindings_.reset();
  fluid_sphere_bindings_.reset();
  for(int k = 0; k < 2; k++) {
    fluid_blur_pipeline_[k].reset();
    fluid_blur_bindings_[k].reset();
    fluid_blur_target_[k].reset();
  }
  fluid_blur_render_pass_.reset();
  fluid_sphere_target_.reset();
  fluid_sphere_render_pass_.reset();
  fluid_depth_stencil_.reset();
  fluid_depth_[0].reset();
  fluid_depth_[1].reset();
  fluid_level_ubo_.reset();
  fluid_ubo_.reset();
  ReleaseLiquidResume();
  liquid_pipeline_.reset();
  liquid_copy_pipeline_.reset();
  liquid_thickness_pipeline_.reset();
  liquid_bindings_.reset();
  liquid_copy_bindings_.reset();
  liquid_thickness_bindings_.reset();
  liquid_copy_target_.reset();
  liquid_copy_render_pass_.reset();
  liquid_thickness_target_.reset();
  liquid_thickness_render_pass_.reset();
  liquid_color_.reset();
  liquid_distance_.reset();
  liquid_thickness_.reset();
  dust_volume_.Release();
  particle_pipeline_.reset();
  gpu_particles_.clear();
  liquid_surfaces_.clear();
  ies_texture_.reset();
  waves_texture_.reset();
  waves_sampler_.reset();
  lights_ubo_.reset();
  texture_sampler_.reset();
  texture_array_.reset();
  large_texture_array_.reset();
  linear_sampler_.reset();
  environment_brdf_.reset();
  environment_irradiance_.reset();
  environment_specular_.reset();
  blit_pipeline_.reset();
  blit_bindings_.reset();
  stars_pipeline_.reset();
  stars_bindings_.reset();
  for(auto& bindings : rt_stars_bindings_) {
    bindings.reset();
  }
  stars_ubo_.reset();
  stars_buffer_.reset();
  star_count_ = 0;
  sampler_.reset();
  linear_clamp_sampler_.reset();
  svgf_taa_pipeline_.reset();
  sun_shadow_pipeline_.reset();
  svgf_composite_pipeline_.reset();
  svgf_atrous_pipeline_.reset();
  svgf_variance_pipeline_.reset();
  svgf_temporal_pipeline_.reset();
  rt_pipeline_.reset();
  dlss_.Release();
  dlss_active_ = false;
  ray_reconstruction_active_ = false;
  dlss_prepare_pipeline_.reset();
  dlss_prepare_bindings_[0].reset();
  dlss_prepare_bindings_[1].reset();
  rr_prepare_pipeline_.reset();
  rr_prepare_bindings_[0].reset();
  rr_prepare_bindings_[1].reset();
  rr_tonemap_pipeline_.reset();
  rr_tonemap_bindings_.reset();
  rr_diffuse_.reset();
  rr_specular_.reset();
  rr_normals_.reset();
  dlss_output_.reset();
  dlss_motion_.reset();
  dlss_depth_.reset();
  dlss_color_.reset();
  for(int p = 0; p < 2; p++) {
    svgf_taa_bindings_[p].reset();
    sun_shadow_bindings_[p].reset();
    svgf_composite_bindings_[p].reset();
    rt_taa_[p].reset();
    svgf_atrous_bindings_[p][0].reset();
    svgf_atrous_bindings_[p][1].reset();
    svgf_variance_bindings_[p].reset();
    svgf_temporal_bindings_[p].reset();
    rt_bindings_[p].reset();
    rt_photon_bindings_[p].reset();
    rt_filter_[p].reset();
    rt_history_albedo_[p].reset();
    rt_history_moments_[p].reset();
    rt_history_illumination_[p].reset();
    rt_normal_[p].reset();
    rt_position_[p].reset();
    rt_sun_passed_[p].reset();
  }
  rt_motion_.reset();
  rt_triangle_motion_buffer_.reset();
  rt_color_.reset();
  rt_sun_.reset();
  rt_direct_.reset();
  rt_albedo_.reset();
  rt_illumination_.reset();
  svgf_ubo_.reset();
  blur_ubo_.reset();
  rt_blur_buffer_.reset();
  blur_velocity_.reset();
  blur_outline_.reset();
  blur_tiles_.reset();
  blur_neighbors_.reset();
  film_accumulation_.reset();
  film_output_.reset();
  for(auto& bindings : blur_motion_bindings_) {
    bindings.reset();
  }
  blur_tile_bindings_.reset();
  blur_neighbor_bindings_.reset();
  film_bindings_.reset();
  blur_motion_pipeline_.reset();
  blur_tile_pipeline_.reset();
  blur_neighbor_pipeline_.reset();
  film_pipeline_.reset();
  blur_active_ = false;
  rt_accumulation_.reset();
  rt_images_to_clear_.clear();
  rt_upscaled_mean_.reset();
  rt_output_.reset();
  rt_instance_node_buffer_.reset();
  rt_instance_buffer_.reset();
  rt_node_buffer_.reset();
  rt_cad_trim_index_buffer_.reset();
  ground_buffer_.reset();
  rt_cad_segment_buffer_.reset();
  rt_cad_face_buffer_.reset();
  rt_triangle_face_buffer_.reset();
  rt_triangle_buffer_.reset();
  rt_ubo_.reset();
  rt_photon_ubo_.reset();
  for(auto& gpu : gpu_particles_) {
    gpu.liquid_bindings.reset();
    gpu.liquid_ubo.reset();
    gpu.bound_centers = nullptr;
    gpu.boundary_wet_bindings.reset();
    gpu.boundary_bindings.reset();
    gpu.boundary_ubo.reset();
    gpu.bound_boundary = nullptr;
  }
  liquid_field_bindings_.reset();
  liquid_wave_bindings_.reset();
  liquid_wet_layout_.reset();
  liquid_wet_pipeline_.reset();
  liquid_clear_pipeline_.reset();
  liquid_scatter_pipeline_.reset();
  liquid_finalize_pipeline_.reset();
  liquid_bricks_pipeline_.reset();
  liquid_field_buffer_.reset();
  liquid_brick_buffer_.reset();
  caustic_buffer_.reset();
  wave_buffer_.reset();
  wave_cells_ = 0;
  liquid_ubo_.reset();
  liquid_no_centers_.reset();
  liquid_voxel_capacity_ = 0;
  liquid_brick_capacity_ = 0;
  caustic_entries_ = 0;
  floor_pipeline_.reset();
  sky_pipeline_.reset();
  edges_pipeline_.reset();
  points_pipeline_.reset();
  spider_pipeline_.reset();
  transparent_pipeline_.reset();
  dem_particle_pipeline_.reset();
  mesh_pipeline_.reset();
  lamp_shadow_pipeline_.reset();
  lamp_shadow_bindings_.reset();
  lamp_shadow_target_.reset();
  lamp_shadow_pass_.reset();
  lamp_shadow_atlas_.reset();
  lamp_shadow_faces_.reset();
  lamp_shadow_ubo_.reset();
  lamp_shadow_sampler_.reset();
  lamp_shadow_instances_.reset();
  lamp_shadow_rows_ = 0;
  shadowed_lamps_.clear();
  raster_bindings_.reset();
  instance_buffer_.reset();
  material_ubo_.reset();
  frame_ubo_.reset();
  flex_gpu_.reset();
  wet_.reset();
  gpu_meshes_.clear();
  pipeline_render_pass_ = nullptr;
  output_size_ = QSize();
  scene_dirty_ = simulation_ != nullptr;
  rt_history_valid_ = false;
}

void shift::gui::Viewport::CreateDeviceResources() {
  material_stride_ = rhi_->ubufAligned(sizeof(MaterialUniforms));

  frame_ubo_.reset(rhi_->newBuffer(QRhiBuffer::Dynamic,
                                   QRhiBuffer::UniformBuffer,
                                   sizeof(FrameUniforms)));
  frame_ubo_->create();
  stars_ubo_.reset(rhi_->newBuffer(QRhiBuffer::Dynamic,
                                   QRhiBuffer::UniformBuffer,
                                   sizeof(StarUniforms)));
  stars_ubo_->create();
  material_ubo_.reset(rhi_->newBuffer(
    QRhiBuffer::Dynamic, QRhiBuffer::UniformBuffer, material_stride_));
  material_ubo_->create();
  lights_ubo_.reset(rhi_->newBuffer(QRhiBuffer::Dynamic,
                                    QRhiBuffer::UniformBuffer,
                                    sizeof(LightUniforms)));
  lights_ubo_->create();
  fluid_ubo_.reset(rhi_->newBuffer(QRhiBuffer::Dynamic,
                                   QRhiBuffer::UniformBuffer,
                                   sizeof(FluidUniforms)));
  fluid_ubo_->create();
  CreateWaveBuffer(); // a placeholder until a scene has waves
  fluid_level_stride_ = rhi_->ubufAligned(4 * sizeof(float));
  fluid_level_ubo_.reset(rhi_->newBuffer(
    QRhiBuffer::Dynamic, QRhiBuffer::UniformBuffer,
    fluid_level_stride_ * quint32(kFluidBlurLevels)));
  fluid_level_ubo_->create();
  dust_volume_.Create(rhi_.get());
  // the wetness of the bodies, placeholders until a scene with a liquid is
  // loaded
  if(rhi_->isFeatureSupported(QRhi::Compute)) {
    wet_ = std::make_unique<WetSurfaces>(rhi_.get());
  }
  // placeholder until a scene with IES lights is loaded
  ies_texture_.reset(rhi_->newTexture(QRhiTexture::R16F, QSize(1, 1)));
  ies_texture_->create();

  // the water's waves, uploaded with the first frame that draws water
  waves_texture_.reset(rhi_->newTextureArray(
    QRhiTexture::RGBA16F, OceanWaves::kCascades,
    QSize(OceanWaves::kSize, OceanWaves::kSize), 1, QRhiTexture::MipMapped));
  waves_texture_->create();
  waves_sampler_.reset(rhi_->newSampler(
    QRhiSampler::Linear, QRhiSampler::Linear, QRhiSampler::Linear,
    QRhiSampler::Repeat, QRhiSampler::Repeat));
  waves_sampler_->create();
  waves_uploaded_ = false;

  // placeholder until a scene with material maps is loaded: not read
  ground_buffer_.reset(rhi_->newBuffer(QRhiBuffer::Immutable,
                                       QRhiBuffer::StorageBuffer,
                                       sizeof(GroundBuffer) + 16));
  ground_buffer_->create();

  raster_bindings_.reset(rhi_->newShaderResourceBindings());

  // the arrows of the coordinate frames, uploaded with the first frame
  {
    std::vector<AxesVertex> vertices;
    std::vector<uint32_t> indices;
    MakeAxesMesh(vertices, indices, axes_arrow_index_count_);
    axes_vertices_.reset(rhi_->newBuffer(
      QRhiBuffer::Immutable, QRhiBuffer::VertexBuffer,
      quint32(vertices.size() * sizeof(AxesVertex))));
    axes_vertices_->create();
    axes_indices_.reset(rhi_->newBuffer(
      QRhiBuffer::Immutable, QRhiBuffer::IndexBuffer,
      quint32(indices.size() * sizeof(uint32_t))));
    axes_indices_->create();
    axes_index_count_ = static_cast<uint32_t>(indices.size());
    axes_mesh_uploaded_ = false;
  }

  auto make_table = [&](int width, int height) {
    std::unique_ptr<QRhiTexture> texture(
      rhi_->newTexture(QRhiTexture::RGBA16F, QSize(width, height)));
    texture->create();
    return texture;
  };
  environment_radiance_ =
    make_table(EnvironmentTables::kRadianceWidth, EnvironmentTables::kRadianceHeight);
  environment_specular_ =
    make_table(EnvironmentTables::kSpecularWidth,
               EnvironmentTables::kSpecularHeight * EnvironmentTables::kRoughnessCount);
  environment_irradiance_ =
    make_table(EnvironmentTables::kIrradianceWidth, EnvironmentTables::kIrradianceHeight);
  environment_brdf_ = make_table(EnvironmentTables::kBrdfCount, EnvironmentTables::kBrdfCount);
  linear_sampler_.reset(rhi_->newSampler(
    QRhiSampler::Linear, QRhiSampler::Linear, QRhiSampler::None,
    QRhiSampler::ClampToEdge, QRhiSampler::ClampToEdge));
  linear_sampler_->create();
  environment_sampler_.reset(rhi_->newSampler(
    QRhiSampler::Linear, QRhiSampler::Linear, QRhiSampler::None,
    QRhiSampler::Repeat, QRhiSampler::ClampToEdge));
  environment_sampler_->create();
  environment_dirty_ = true;

  texture_sampler_.reset(rhi_->newSampler(
    QRhiSampler::Linear, QRhiSampler::Linear, QRhiSampler::Linear,
    QRhiSampler::Repeat, QRhiSampler::Repeat));
  texture_sampler_->create();
  // placeholders until a scene is loaded
  CreateTextureArray(texture_array_, 1, 1);
  CreateTextureArray(large_texture_array_, 1, 1);

  sampler_.reset(rhi_->newSampler(QRhiSampler::Nearest, QRhiSampler::Nearest,
                                  QRhiSampler::None, QRhiSampler::ClampToEdge,
                                  QRhiSampler::ClampToEdge));
  linear_clamp_sampler_.reset(rhi_->newSampler(
    QRhiSampler::Linear, QRhiSampler::Linear, QRhiSampler::None,
    QRhiSampler::ClampToEdge, QRhiSampler::ClampToEdge));
  linear_clamp_sampler_->create();
  sampler_->create();
  blit_bindings_.reset(rhi_->newShaderResourceBindings());

  tessellation_supported_ = rhi_->isFeatureSupported(QRhi::Tessellation);
  ray_tracing_supported_ = rhi_->isFeatureSupported(QRhi::Compute);
  if(ray_tracing_supported_) {
    rt_ubo_.reset(rhi_->newBuffer(QRhiBuffer::Dynamic,
                                  QRhiBuffer::UniformBuffer,
                                  sizeof(RtUniforms)));
    rt_ubo_->create();
    rt_photon_ubo_.reset(rhi_->newBuffer(QRhiBuffer::Dynamic,
                                         QRhiBuffer::UniformBuffer,
                                         sizeof(RtUniforms)));
    rt_photon_ubo_->create();
    liquid_ubo_.reset(rhi_->newBuffer(QRhiBuffer::Dynamic,
                                      QRhiBuffer::UniformBuffer,
                                      sizeof(LiquidUniforms)));
    liquid_ubo_->create();
    // static: the wetness pass's layout binds it for writing
    liquid_no_centers_.reset(rhi_->newBuffer(
      QRhiBuffer::Static, QRhiBuffer::StorageBuffer, 16));
    liquid_no_centers_->create();
    CreateLiquidBuffers(false);
    // placeholders so the bindings are valid before a scene is loaded
    rt_triangle_buffer_.reset(rhi_->newBuffer(
      QRhiBuffer::Immutable, QRhiBuffer::StorageBuffer, sizeof(RtTriangle)));
    rt_triangle_buffer_->create();
    for(auto* buffer : {&rt_triangle_face_buffer_, &rt_cad_face_buffer_,
                        &rt_cad_segment_buffer_, &rt_cad_trim_index_buffer_,
                        &rt_camera_lod_buffer_, &rt_visibility_buffer_}) {
      buffer->reset(rhi_->newBuffer(QRhiBuffer::Immutable,
                                    QRhiBuffer::StorageBuffer, 16));
      (*buffer)->create();
    }
    rt_node_buffer_.reset(rhi_->newBuffer(
      QRhiBuffer::Immutable, QRhiBuffer::StorageBuffer, sizeof(BvhNode)));
    rt_node_buffer_->create();
    rt_instance_buffer_.reset(rhi_->newBuffer(
      QRhiBuffer::Static, QRhiBuffer::StorageBuffer,
      sizeof(shift::gui::RtInstance)));
    rt_instance_buffer_->create();
    rt_instance_node_buffer_.reset(rhi_->newBuffer(
      QRhiBuffer::Static, QRhiBuffer::StorageBuffer, sizeof(BvhNode)));
    rt_instance_node_buffer_->create();
    svgf_ubo_stride_ = rhi_->ubufAligned(sizeof(DenoiseUniforms));
    // slot 0: temporal, variance and composite; 1..: a-trous iterations
    svgf_ubo_.reset(rhi_->newBuffer(
      QRhiBuffer::Dynamic, QRhiBuffer::UniformBuffer,
      svgf_ubo_stride_ * quint32(1 + kAtrousIterations)));
    svgf_ubo_->create();
    blur_ubo_.reset(rhi_->newBuffer(QRhiBuffer::Dynamic,
                                    QRhiBuffer::UniformBuffer,
                                    sizeof(BlurUniforms)));
    blur_ubo_->create();
    rt_blur_buffer_.reset(rhi_->newBuffer(
      QRhiBuffer::Static, QRhiBuffer::StorageBuffer, 36 * sizeof(float)));
    rt_blur_buffer_->create();
  }
}

void shift::gui::Viewport::CreateSizeDependentResources() {
  output_size_ = get_render_target()->pixelSize();
  rt_frame_ = 0;
  rt_history_valid_ = false;
  CreateFluidTargets();
  // bindings reference the textures; rebuild them along with the pipelines
  pipeline_render_pass_ = nullptr;
  // DLSS's views of its images go before the images do
  dlss_.Release();
  dlss_active_ = false;
  ray_reconstruction_active_ = false;
  dlss_color_.reset();
  dlss_depth_.reset();
  dlss_motion_.reset();
  dlss_output_.reset();
  rr_diffuse_.reset();
  rr_specular_.reset();
  rr_normals_.reset();
  blur_active_ = false;
  blur_velocity_.reset();
  blur_outline_.reset();
  blur_tiles_.reset();
  blur_neighbors_.reset();
  film_accumulation_.reset();
  film_output_.reset();
  if(!ray_tracing_supported_) {
    return;
  }
  rt_size_ = RayTracedSize();
  rt_output_size_ = RayTracedOutputSize();
  dlss_active_ = WantsDlss() &&
                 !dlss_.RenderSize(rt_output_size_, dlss_quality_).isEmpty();
  ray_reconstruction_active_ = dlss_active_ && WantsRayReconstruction();
  // the anti-aliasing pass and its history at the output's size: it scales
  // the ray traced images up (svgf_taa.comp)
  auto make_image = [&](QRhiTexture::Format format, QSize size = QSize()) {
    std::unique_ptr<QRhiTexture> texture(
      rhi_->newTexture(format, size.isEmpty() ? rt_size_ : size, 1,
                       QRhiTexture::UsedWithLoadStore));
    texture->create();
    rt_images_to_clear_.push_back(texture.get());
    return texture;
  };
  rt_images_to_clear_.clear(); // the images they were go below
  rt_output_ = make_image(QRhiTexture::RGBA8, rt_output_size_);
  // the progressive mean at the output's size, only read when scaled
  rt_upscaled_mean_ =
    make_image(QRhiTexture::RGBA32F,
               rt_size_ == rt_output_size_ ? QSize(1, 1) : rt_output_size_);
  rt_accumulation_ = make_image(QRhiTexture::RGBA32F);
  rt_illumination_ = make_image(QRhiTexture::RGBA16F);
  rt_albedo_ = make_image(QRhiTexture::RGBA16F);
  rt_direct_ = make_image(QRhiTexture::RGBA16F);
  rt_sun_ = make_image(QRhiTexture::RGBA16F);
  rt_color_ = make_image(QRhiTexture::RGBA16F);
  rt_motion_ = make_image(QRhiTexture::RGBA16F);
  // raytrace.comp writes the guides only into images larger than a pixel
  const QSize guide_size = ray_reconstruction_active_ ? rt_size_ : QSize(1, 1);
  rr_diffuse_ = make_image(QRhiTexture::RGBA16F, guide_size);
  rr_specular_ = make_image(QRhiTexture::RGBA16F, guide_size);
  for(int p = 0; p < 2; p++) {
    rt_position_[p] = make_image(QRhiTexture::RGBA32F);
    rt_sun_passed_[p] = make_image(QRhiTexture::R32F);
    rt_normal_[p] = make_image(QRhiTexture::RGBA16F);
    rt_history_illumination_[p] = make_image(QRhiTexture::RGBA16F);
    rt_history_moments_[p] = make_image(QRhiTexture::RGBA32F);
    rt_history_albedo_[p] = make_image(QRhiTexture::RGBA16F);
    rt_filter_[p] = make_image(QRhiTexture::RGBA16F);
    rt_taa_[p] = make_image(QRhiTexture::RGBA16F, rt_output_size_);
  }
  blur_active_ = WantsMotionBlur();
  if(blur_active_) {
    // tiles a 24th of the height square: a motion blurs at most that far
    // each way (blur_neighbor_max.comp)
    blur_tile_ = std::max(8, int(std::lround(rt_size_.height() / 24.0)));
    const QSize tiles((rt_size_.width() + blur_tile_ - 1) / blur_tile_,
                      (rt_size_.height() + blur_tile_ - 1) / blur_tile_);
    blur_velocity_ = make_image(QRhiTexture::RGBA32F);
    blur_outline_ = make_image(QRhiTexture::RGBA16F);
    blur_tiles_ = make_image(QRhiTexture::RGBA16F, tiles);
    blur_neighbors_ = make_image(QRhiTexture::RGBA16F, tiles);
    film_accumulation_ = make_image(QRhiTexture::RGBA32F, rt_output_size_);
    film_output_ = make_image(QRhiTexture::RGBA8, rt_output_size_);
    blur_camera_set_ = false;
    blur_bodies_dirty_ = true;
  }
  if(dlss_active_) {
    // DLSS's inputs at the ray traced size, its output at the target's
    dlss_color_ = make_image(QRhiTexture::RGBA16F);
    dlss_depth_ = make_image(QRhiTexture::R32F);
    dlss_motion_ = make_image(QRhiTexture::RGBA16F);
    dlss_output_ = make_image(QRhiTexture::RGBA16F, rt_output_size_);
    Dlss::Images images{dlss_color_.get(), dlss_depth_.get(),
                        dlss_motion_.get(), dlss_output_.get()};
    if(ray_reconstruction_active_) {
      rr_normals_ = make_image(QRhiTexture::RGBA16F);
      images.diffuse_albedo = rr_diffuse_.get();
      images.specular_albedo = rr_specular_.get();
      images.normals = rr_normals_.get();
      if(!dlss_.Prepare(images, dlss_quality_, true)) {
        SHIFT_WARNING("NVIDIA DLSS Ray Reconstruction: " +
                      dlss_.get_reason().toStdString() +
                      "; ray tracing uses the viewer's own denoiser");
        ray_reconstruction_failed_ = true;
        CreateSizeDependentResources(); // again, without it
        return;
      }
    } else if(!dlss_.Prepare(images, dlss_quality_)) {
      SHIFT_WARNING("NVIDIA DLSS: " + dlss_.get_reason().toStdString() +
                    "; ray tracing uses the viewer's own anti-aliasing");
      dlss_failed_ = true;
      CreateSizeDependentResources(); // again, without DLSS
      return;
    }
  }
  // bindings reference the textures; rebuild them along with the pipelines
  pipeline_render_pass_ = nullptr;
}

bool shift::gui::Viewport::WantsRayReconstruction() const {
  return WantsDlss() && ray_reconstruction_enabled_ &&
         !ray_reconstruction_failed_ &&
         dlss_.is_ray_reconstruction_available();
}

bool shift::gui::Viewport::WantsDlss() const {
  return dlss_enabled_ && !dlss_failed_ && dlss_.is_available() &&
         ray_tracing_supported_ && render_mode_ == RenderMode::kRayTraced &&
         (!is_offscreen() || dlss_offscreen_);
}

void shift::gui::Viewport::set_dlss_enabled(bool enabled) {
  dlss_enabled_ = enabled;
  update(); // initialize makes the images of the new size
}

void shift::gui::Viewport::set_dlss_offscreen(bool offscreen) {
  dlss_offscreen_ = offscreen;
}

void shift::gui::Viewport::set_ray_reconstruction_enabled(bool enabled) {
  ray_reconstruction_enabled_ = enabled;
  update(); // initialize makes the images it needs
}

void shift::gui::Viewport::set_dlss_quality(Dlss::Quality quality) {
  if(quality != dlss_quality_) {
    dlss_quality_ = quality;
    output_size_ = QSize(); // DLSS is prepared for a mode
    update();
  }
}

QSize shift::gui::Viewport::get_dlss_render_size(Dlss::Quality quality) const {
  const QSize window = output_size_.isValid()
                         ? output_size_
                         : QSize(int(std::lround(width() * devicePixelRatio())),
                                 int(std::lround(height() * devicePixelRatio())));
  return dlss_.RenderSize(ScaledOutputSize(window), quality);
}

void shift::gui::Viewport::CreateFluidTargets() {
  const QSize size(std::max(output_size_.width(), 1),
                   std::max(output_size_.height(), 1));
  for(int k = 0; k < 2; k++) {
    fluid_depth_[k].reset(rhi_->newTexture(QRhiTexture::R32F, size, 1,
                                           QRhiTexture::RenderTarget));
    fluid_depth_[k]->create();
  }
  fluid_depth_stencil_.reset(
    rhi_->newRenderBuffer(QRhiRenderBuffer::DepthStencil, size));
  fluid_depth_stencil_->create();

  QRhiTextureRenderTargetDescription spheres{
    QRhiColorAttachment(fluid_depth_[0].get())};
  spheres.setDepthStencilBuffer(fluid_depth_stencil_.get());
  fluid_sphere_target_.reset(rhi_->newTextureRenderTarget(spheres));
  fluid_sphere_render_pass_.reset(
    fluid_sphere_target_->newCompatibleRenderPassDescriptor());
  fluid_sphere_target_->setRenderPassDescriptor(
    fluid_sphere_render_pass_.get());
  fluid_sphere_target_->create();

  // [k] renders into fluid_depth_[k]; the targets are compatible
  fluid_blur_render_pass_.reset();
  for(int k = 0; k < 2; k++) {
    fluid_blur_target_[k].reset(rhi_->newTextureRenderTarget(
      QRhiTextureRenderTargetDescription(
        QRhiColorAttachment(fluid_depth_[k].get()))));
    if(!fluid_blur_render_pass_) {
      fluid_blur_render_pass_.reset(
        fluid_blur_target_[k]->newCompatibleRenderPassDescriptor());
    }
    fluid_blur_target_[k]->setRenderPassDescriptor(
      fluid_blur_render_pass_.get());
    fluid_blur_target_[k]->create();
  }

  // a liquid's: the scene behind it, and its thickness
  liquid_color_.reset(
    rhi_->newTexture(QRhiTexture::RGBA8, size, 1, QRhiTexture::RenderTarget));
  liquid_distance_.reset(
    rhi_->newTexture(QRhiTexture::R32F, size, 1, QRhiTexture::RenderTarget));
  // the thickness is smooth over a particle's radius (liquid_thickness.frag):
  // at half the resolution, a quarter of the cost
  liquid_thickness_.reset(rhi_->newTexture(
    QRhiTexture::R16F,
    QSize((size.width() + 1) / 2, (size.height() + 1) / 2), 1,
    QRhiTexture::RenderTarget));
  liquid_color_->create();
  liquid_distance_->create();
  liquid_thickness_->create();
  QRhiTextureRenderTargetDescription copy;
  copy.setColorAttachments({QRhiColorAttachment(liquid_color_.get()),
                            QRhiColorAttachment(liquid_distance_.get())});
  liquid_copy_target_.reset(rhi_->newTextureRenderTarget(copy));
  liquid_copy_render_pass_.reset(
    liquid_copy_target_->newCompatibleRenderPassDescriptor());
  liquid_copy_target_->setRenderPassDescriptor(liquid_copy_render_pass_.get());
  liquid_copy_target_->create();
  liquid_thickness_target_.reset(rhi_->newTextureRenderTarget(
    QRhiTextureRenderTargetDescription(
      QRhiColorAttachment(liquid_thickness_.get()))));
  liquid_thickness_render_pass_.reset(
    liquid_thickness_target_->newCompatibleRenderPassDescriptor());
  liquid_thickness_target_->setRenderPassDescriptor(
    liquid_thickness_render_pass_.get());
  liquid_thickness_target_->create();
}

void shift::gui::Viewport::get_target_textures(QRhiTexture*& color,
                                               QRhiTexture*& depth) const {
  color = depth = nullptr;
  if(offscreen_target_) {
    color = offscreen_texture_.get();
    depth = offscreen_depth_texture_.get();
  } else if(scene_target_) {
    color = scene_color_.get();
    depth = scene_depth_.get();
  }
  if(!depth) {
    color = nullptr;
  }
}

void shift::gui::Viewport::ReleaseLiquidResume() {
  liquid_resume_target_.reset();
  liquid_resume_render_pass_.reset();
  liquid_resume_color_ = nullptr;
}

bool shift::gui::Viewport::UpdateLiquidResume() {
  QRhiTexture* color = nullptr;
  QRhiTexture* depth = nullptr;
  get_target_textures(color, depth);
  if(!color || !liquid_copy_bindings_ || !liquid_copy_target_) {
    return false;
  }
  if(liquid_resume_target_ && liquid_resume_color_ == color) {
    return true;
  }
  ReleaseLiquidResume();
  QRhiTextureRenderTargetDescription description{QRhiColorAttachment(color)};
  description.setDepthTexture(depth);
  liquid_resume_target_.reset(rhi_->newTextureRenderTarget(
    description, QRhiTextureRenderTarget::PreserveColorContents |
                   QRhiTextureRenderTarget::PreserveDepthStencilContents));
  liquid_resume_render_pass_.reset(
    liquid_resume_target_->newCompatibleRenderPassDescriptor());
  liquid_resume_target_->setRenderPassDescriptor(
    liquid_resume_render_pass_.get());
  if(!liquid_resume_target_->create()) {
    ReleaseLiquidResume();
    return false;
  }
  liquid_resume_color_ = color;
  // the copy reads the target's textures, the layout as made in
  // CreatePipelines
  liquid_copy_bindings_->setBindings(
    {QRhiShaderResourceBinding::sampledTexture(
       0, QRhiShaderResourceBinding::FragmentStage, color, sampler_.get()),
     QRhiShaderResourceBinding::sampledTexture(
       1, QRhiShaderResourceBinding::FragmentStage, depth, sampler_.get()),
     QRhiShaderResourceBinding::uniformBuffer(
       2, QRhiShaderResourceBinding::FragmentStage, fluid_ubo_.get())});
  liquid_copy_bindings_->create();
  return true;
}

void shift::gui::Viewport::RenderLiquid(QRhiCommandBuffer* cb,
                                        const QRhiViewport& viewport) {
  cb->endPass();
  cb->beginPass(liquid_copy_target_.get(), QColor(0, 0, 0, 0), {1.0f, 0});
  cb->setGraphicsPipeline(liquid_copy_pipeline_.get());
  cb->setViewport(viewport);
  cb->setShaderResources(liquid_copy_bindings_.get());
  cb->draw(6);
  cb->endPass();

  cb->beginPass(liquid_thickness_target_.get(), QColor(0, 0, 0, 0),
                {1.0f, 0});
  cb->setGraphicsPipeline(liquid_thickness_pipeline_.get());
  const QSize half = liquid_thickness_->pixelSize();
  cb->setViewport(
    QRhiViewport(0, 0, float(half.width()), float(half.height())));
  cb->setShaderResources(liquid_thickness_bindings_.get());
  for(const auto& gpu : gpu_particles_) {
    if(gpu.count == 0 || !gpu.centers ||
       !is_particles_shown(gpu.particles_index)) {
      continue;
    }
    const QRhiCommandBuffer::VertexInput input(gpu.centers.get(), 0);
    cb->setVertexInput(0, 1, &input);
    cb->draw(6, gpu.count);
  }
  cb->endPass();

  cb->beginPass(liquid_resume_target_.get(), QColor(0, 0, 0), {1.0f, 0});
  const Scene& scene = simulation_->get_scene();
  const QRhiCommandBuffer::DynamicOffset offset(
    1, quint32(scene.particles[0].mesh_index) * material_stride_);
  cb->setGraphicsPipeline(liquid_pipeline_.get());
  cb->setViewport(viewport);
  cb->setShaderResources(liquid_bindings_.get(), 1, &offset);
  cb->draw(6);
}

void shift::gui::Viewport::CreatePipelines() {
  // a second call before the worker has started (a scene uploaded in the
  // frame whose initialize made them) replaces the pipelines the first one
  // queued: its entries would make pipelines that are gone
  pending_pipelines_.erase(
    std::remove_if(pending_pipelines_.begin(), pending_pipelines_.end(),
                   [](const PendingPipeline& pending) {
                     return pending.from_create_pipelines;
                   }),
    pending_pipelines_.end());
  creating_pipelines_ = true;
  struct Done {
    bool& creating;
    ~Done() {
      creating = false;
    }
  } done{creating_pipelines_};
  const auto vertex_fragment = QRhiShaderResourceBinding::VertexStage | QRhiShaderResourceBinding::FragmentStage;

  CreateLampShadows();
  const auto dust_bindings =
    dust_volume_.Bindings(24, QRhiShaderResourceBinding::FragmentStage);
  // the wetness of the bodies (wet.glsl), placeholders without a liquid
  if(!wet_placeholder_) {
    wet_placeholder_.reset(rhi_->newBuffer(
      QRhiBuffer::Static, QRhiBuffer::StorageBuffer, 256));
    wet_placeholder_->create();
  }
  QRhiBuffer* wet_grid_buffer =
    wet_ ? wet_->get_grid_buffer() : wet_placeholder_.get();
  QRhiBuffer* wet_cell_buffer =
    wet_ ? wet_->get_cell_buffer() : wet_placeholder_.get();
  raster_bindings_->setBindings(
    {dust_bindings[0], dust_bindings[1], dust_bindings[2],
     QRhiShaderResourceBinding::uniformBuffer(0, vertex_fragment, frame_ubo_.get()),
     QRhiShaderResourceBinding::uniformBufferWithDynamicOffset(
       1, vertex_fragment, material_ubo_.get(), sizeof(MaterialUniforms)),
     QRhiShaderResourceBinding::sampledTexture(2, QRhiShaderResourceBinding::FragmentStage,
                             environment_specular_.get(),
                             environment_sampler_.get()),
     QRhiShaderResourceBinding::sampledTexture(3, QRhiShaderResourceBinding::FragmentStage,
                             environment_irradiance_.get(),
                             environment_sampler_.get()),
     QRhiShaderResourceBinding::sampledTexture(4, QRhiShaderResourceBinding::FragmentStage,
                             environment_brdf_.get(), linear_sampler_.get()),
     QRhiShaderResourceBinding::sampledTexture(5, QRhiShaderResourceBinding::FragmentStage, texture_array_.get(),
                             texture_sampler_.get()),
     QRhiShaderResourceBinding::uniformBuffer(8, QRhiShaderResourceBinding::FragmentStage, lights_ubo_.get()),
     LampShadowBindings()[0], LampShadowBindings()[1],
     QRhiShaderResourceBinding::sampledTexture(9, QRhiShaderResourceBinding::FragmentStage, ies_texture_.get(),
                             linear_sampler_.get()),
     QRhiShaderResourceBinding::sampledTexture(10, QRhiShaderResourceBinding::FragmentStage,
                             environment_radiance_.get(),
                             environment_sampler_.get()),
     QRhiShaderResourceBinding::bufferLoad(17, QRhiShaderResourceBinding::FragmentStage, ground_buffer_.get()),
     QRhiShaderResourceBinding::sampledTexture(18, QRhiShaderResourceBinding::FragmentStage,
                             environment_radiance_.get(),
                             environment_sampler_.get()),
     QRhiShaderResourceBinding::sampledTexture(20, QRhiShaderResourceBinding::FragmentStage, waves_texture_.get(),
                             waves_sampler_.get()),
     QRhiShaderResourceBinding::sampledTexture(21, QRhiShaderResourceBinding::FragmentStage,
                             large_texture_array_.get(),
                             texture_sampler_.get()),
     QRhiShaderResourceBinding::bufferLoad(27, QRhiShaderResourceBinding::FragmentStage,
                                           wet_grid_buffer),
     QRhiShaderResourceBinding::bufferLoad(28, QRhiShaderResourceBinding::FragmentStage,
                                           wet_cell_buffer)});
  raster_bindings_->create();

  pipeline_render_pass_ = get_render_target()->renderPassDescriptor();

  auto make_pipeline = [&](const char* vertex, const char* fragment,
                           QRhiShaderResourceBindings* bindings,
                           bool depth) {
    auto* pipeline = rhi_->newGraphicsPipeline();
    pipeline->setShaderStages(
      {{QRhiShaderStage::Vertex, LoadShader(vertex)},
       {QRhiShaderStage::Fragment, LoadShader(fragment)}});
    pipeline->setShaderResourceBindings(bindings);
    pipeline->setRenderPassDescriptor(pipeline_render_pass_);
    pipeline->setTopology(QRhiGraphicsPipeline::Triangles);
    pipeline->setCullMode(QRhiGraphicsPipeline::None);
    pipeline->setDepthTest(depth);
    pipeline->setDepthWrite(depth);
    pipeline->setDepthOp(QRhiGraphicsPipeline::LessOrEqual);
    return pipeline;
  };

  mesh_pipeline_.reset(make_pipeline("mesh.vert.qsb", "mesh.frag.qsb",
                                     raster_bindings_.get(), true));
  // binding 0: mesh vertices; binding 1: the pose of each instance, as the
  // four columns of a matrix
  QRhiVertexInputLayout layout;
  layout.setBindings(
    {QRhiVertexInputBinding(sizeof(Vertex)),
     QRhiVertexInputBinding(sizeof(InstanceAttributes),
                            QRhiVertexInputBinding::PerInstance)});
  layout.setAttributes(
    {QRhiVertexInputAttribute(0, 0, QRhiVertexInputAttribute::Float3,
                              offsetof(Vertex, position)),
     QRhiVertexInputAttribute(0, 1, QRhiVertexInputAttribute::Float3,
                              offsetof(Vertex, normal)),
     QRhiVertexInputAttribute(0, 2, QRhiVertexInputAttribute::Float2,
                              offsetof(Vertex, uv)),
     QRhiVertexInputAttribute(1, 3, QRhiVertexInputAttribute::Float4, 0),
     QRhiVertexInputAttribute(1, 4, QRhiVertexInputAttribute::Float4, 16),
     QRhiVertexInputAttribute(1, 5, QRhiVertexInputAttribute::Float4, 32),
     QRhiVertexInputAttribute(1, 6, QRhiVertexInputAttribute::Float4, 48),
     QRhiVertexInputAttribute(1, 7, QRhiVertexInputAttribute::Float4, 64)});
  mesh_pipeline_->setVertexInputLayout(layout);
  CreatePipeline(mesh_pipeline_.get());

  // the edges of flexible bodies' elements: lines of the meshes' vertices,
  // tested against the depth of the surfaces but not written
  edges_pipeline_.reset(make_pipeline("mesh_edges.vert.qsb",
                                      "mesh_edges.frag.qsb",
                                      raster_bindings_.get(), true));
  edges_pipeline_->setTopology(QRhiGraphicsPipeline::Lines);
  edges_pipeline_->setDepthWrite(false);
  edges_pipeline_->setVertexInputLayout(layout);
  CreatePipeline(edges_pipeline_.get(), [this]() {
    qWarning("Cannot create the pipeline of the edges of flexible bodies' "
             "elements; they are not drawn");
    edges_pipeline_.reset();
  });
  // their constrained nodes: points of the meshes' vertices, as the edges
  points_pipeline_.reset(make_pipeline("mesh_points.vert.qsb",
                                       "mesh_points.frag.qsb",
                                       raster_bindings_.get(), true));
  points_pipeline_->setTopology(QRhiGraphicsPipeline::Points);
  points_pipeline_->setDepthWrite(false);
  points_pipeline_->setVertexInputLayout(layout);
  CreatePipeline(points_pipeline_.get(), [this]() {
    qWarning("Cannot create the pipeline of the constrained nodes of "
             "flexible bodies; they are not drawn");
    points_pipeline_.reset();
  });
  // the spiders of their attachments: lines from each attachment's frame to
  // its nodes, over everything (many lie inside the material)
  spider_pipeline_.reset(make_pipeline("mesh_points.vert.qsb", "spider.frag.qsb",
                                       raster_bindings_.get(), false));
  spider_pipeline_->setTopology(QRhiGraphicsPipeline::Lines);
  {
    QRhiGraphicsPipeline::TargetBlend blend;
    blend.enable = true;
    blend.srcColor = QRhiGraphicsPipeline::SrcAlpha;
    blend.dstColor = QRhiGraphicsPipeline::OneMinusSrcAlpha;
    blend.srcAlpha = QRhiGraphicsPipeline::One;
    blend.dstAlpha = QRhiGraphicsPipeline::OneMinusSrcAlpha;
    spider_pipeline_->setTargetBlends({blend});
  }
  spider_pipeline_->setVertexInputLayout(layout);
  CreatePipeline(spider_pipeline_.get(), [this]() {
    qWarning("Cannot create the pipeline of the spiders of flexible bodies' "
             "attachments; they are not drawn");
    spider_pipeline_.reset();
  });

  // the meshes that let light through (opacity below 1, as glass), drawn
  // over the others, blended by their opacity, without hiding what is
  // drawn after them
  transparent_pipeline_.reset(make_pipeline(
    "mesh.vert.qsb", "mesh.frag.qsb", raster_bindings_.get(), true));
  transparent_pipeline_->setDepthWrite(false);
  QRhiGraphicsPipeline::TargetBlend blend;
  blend.enable = true;
  blend.srcColor = QRhiGraphicsPipeline::SrcAlpha;
  blend.dstColor = QRhiGraphicsPipeline::OneMinusSrcAlpha;
  blend.srcAlpha = QRhiGraphicsPipeline::One;
  blend.dstAlpha = QRhiGraphicsPipeline::OneMinusSrcAlpha;
  transparent_pipeline_->setTargetBlends({blend});
  transparent_pipeline_->setVertexInputLayout(layout);
  transparent_pipeline_->create();
  // the particles colored by their speed that are nearly opaque (the moving
  // ones): blended by their opacity, but hiding what is behind them, so
  // that they are seen in depth order (set_particle_speed_colors)
  dem_particle_pipeline_.reset(make_pipeline("mesh.vert.qsb", "mesh.frag.qsb",
                                             raster_bindings_.get(), true));
  dem_particle_pipeline_->setTargetBlends({blend});
  dem_particle_pipeline_->setVertexInputLayout(layout);
  dem_particle_pipeline_->create();

  // particles: the meshes' vertices, and the centre of each instance
  particle_pipeline_.reset(make_pipeline("particle.vert.qsb", "mesh.frag.qsb",
                                         raster_bindings_.get(), true));
  QRhiVertexInputLayout particle_layout;
  particle_layout.setBindings(
    {QRhiVertexInputBinding(sizeof(Vertex)),
     QRhiVertexInputBinding(4 * sizeof(float),
                            QRhiVertexInputBinding::PerInstance)});
  particle_layout.setAttributes(
    {QRhiVertexInputAttribute(0, 0, QRhiVertexInputAttribute::Float3,
                              offsetof(Vertex, position)),
     QRhiVertexInputAttribute(0, 1, QRhiVertexInputAttribute::Float3,
                              offsetof(Vertex, normal)),
     QRhiVertexInputAttribute(0, 2, QRhiVertexInputAttribute::Float2,
                              offsetof(Vertex, uv)),
     QRhiVertexInputAttribute(1, 3, QRhiVertexInputAttribute::Float4, 0)});
  particle_pipeline_->setVertexInputLayout(particle_layout);
  CreatePipeline(particle_pipeline_.get());

  // their surface: the spheres' depth, the blur (from [0] into [1] and
  // back), and the shading of the surface in the target
  fluid_sphere_bindings_.reset(rhi_->newShaderResourceBindings());
  fluid_sphere_bindings_->setBindings(
    {QRhiShaderResourceBinding::uniformBuffer(0, vertex_fragment, fluid_ubo_.get())});
  fluid_sphere_bindings_->create();
  fluid_sphere_pipeline_.reset(rhi_->newGraphicsPipeline());
  fluid_sphere_pipeline_->setShaderStages(
    {{QRhiShaderStage::Vertex, LoadShader("fluid_depth.vert.qsb")},
     {QRhiShaderStage::Fragment, LoadShader("fluid_depth.frag.qsb")}});
  fluid_sphere_pipeline_->setShaderResourceBindings(
    fluid_sphere_bindings_.get());
  fluid_sphere_pipeline_->setRenderPassDescriptor(
    fluid_sphere_render_pass_.get());
  fluid_sphere_pipeline_->setCullMode(QRhiGraphicsPipeline::None);
  fluid_sphere_pipeline_->setDepthTest(true);
  fluid_sphere_pipeline_->setDepthWrite(true);
  fluid_sphere_pipeline_->setDepthOp(QRhiGraphicsPipeline::LessOrEqual);
  QRhiVertexInputLayout center_layout;
  center_layout.setBindings({QRhiVertexInputBinding(
    4 * sizeof(float), QRhiVertexInputBinding::PerInstance)});
  center_layout.setAttributes(
    {QRhiVertexInputAttribute(0, 0, QRhiVertexInputAttribute::Float4, 0)});
  fluid_sphere_pipeline_->setVertexInputLayout(center_layout);
  CreatePipeline(fluid_sphere_pipeline_.get());

  for(int k = 0; k < 2; k++) {
    fluid_blur_bindings_[k].reset(rhi_->newShaderResourceBindings());
    fluid_blur_bindings_[k]->setBindings(
      {QRhiShaderResourceBinding::sampledTexture(0, QRhiShaderResourceBinding::FragmentStage,
                               fluid_depth_[k].get(), sampler_.get()),
       QRhiShaderResourceBinding::uniformBuffer(1, QRhiShaderResourceBinding::FragmentStage, fluid_ubo_.get()),
       QRhiShaderResourceBinding::uniformBufferWithDynamicOffset(
         2, QRhiShaderResourceBinding::FragmentStage, fluid_level_ubo_.get(),
         4 * sizeof(float))});
    fluid_blur_bindings_[k]->create();
    fluid_blur_pipeline_[k].reset(rhi_->newGraphicsPipeline());
    fluid_blur_pipeline_[k]->setShaderStages(
      {{QRhiShaderStage::Vertex, LoadShader("fullscreen.vert.qsb")},
       {QRhiShaderStage::Fragment, LoadShader("fluid_blur.frag.qsb")}});
    fluid_blur_pipeline_[k]->setShaderResourceBindings(
      fluid_blur_bindings_[k].get());
    fluid_blur_pipeline_[k]->setRenderPassDescriptor(
      fluid_blur_render_pass_.get());
    fluid_blur_pipeline_[k]->setCullMode(QRhiGraphicsPipeline::None);
    CreatePipeline(fluid_blur_pipeline_[k].get());
  }

  // fluid.frag is mesh.frag, which also declares the ground, the sky and
  // the water: every binding it declares must be in the layout (MoltenVK
  // does not compile the pipeline otherwise)
  const std::vector<QRhiShaderResourceBinding> fluid_list = {dust_bindings[0], dust_bindings[1], dust_bindings[2],
     QRhiShaderResourceBinding::uniformBuffer(0, vertex_fragment, frame_ubo_.get()),
     QRhiShaderResourceBinding::uniformBufferWithDynamicOffset(
       1, vertex_fragment, material_ubo_.get(), sizeof(MaterialUniforms)),
     QRhiShaderResourceBinding::sampledTexture(2, QRhiShaderResourceBinding::FragmentStage,
                             environment_specular_.get(),
                             linear_sampler_.get()),
     QRhiShaderResourceBinding::sampledTexture(3, QRhiShaderResourceBinding::FragmentStage,
                             environment_irradiance_.get(),
                             linear_sampler_.get()),
     QRhiShaderResourceBinding::sampledTexture(4, QRhiShaderResourceBinding::FragmentStage,
                             environment_brdf_.get(), linear_sampler_.get()),
     QRhiShaderResourceBinding::sampledTexture(5, QRhiShaderResourceBinding::FragmentStage, texture_array_.get(),
                             texture_sampler_.get()),
     QRhiShaderResourceBinding::uniformBuffer(8, QRhiShaderResourceBinding::FragmentStage, lights_ubo_.get()),
     LampShadowBindings()[0], LampShadowBindings()[1],
     QRhiShaderResourceBinding::sampledTexture(9, QRhiShaderResourceBinding::FragmentStage, ies_texture_.get(),
                             linear_sampler_.get()),
     QRhiShaderResourceBinding::sampledTexture(10, QRhiShaderResourceBinding::FragmentStage,
                             fluid_depth_[0].get(), sampler_.get()),
     QRhiShaderResourceBinding::uniformBuffer(11, QRhiShaderResourceBinding::FragmentStage, fluid_ubo_.get()),
     QRhiShaderResourceBinding::bufferLoad(17, QRhiShaderResourceBinding::FragmentStage, ground_buffer_.get()),
     QRhiShaderResourceBinding::sampledTexture(18, QRhiShaderResourceBinding::FragmentStage,
                             environment_radiance_.get(),
                             environment_sampler_.get()),
     QRhiShaderResourceBinding::sampledTexture(20, QRhiShaderResourceBinding::FragmentStage, waves_texture_.get(),
                             waves_sampler_.get()),
     QRhiShaderResourceBinding::sampledTexture(21, QRhiShaderResourceBinding::FragmentStage,
                             large_texture_array_.get(),
                             texture_sampler_.get())};
  fluid_bindings_.reset(rhi_->newShaderResourceBindings());
  fluid_bindings_->setBindings(fluid_list.begin(), fluid_list.end());
  fluid_bindings_->create();
  fluid_pipeline_.reset(make_pipeline("fullscreen.vert.qsb", "fluid.frag.qsb",
                                      fluid_bindings_.get(), true));
  CreatePipeline(fluid_pipeline_.get());

  // a liquid's: the copy of the scene, its thickness, and its surface
  // (liquid.frag is mesh.frag too, with the copy and the thickness); the
  // copy reads the render target's textures (UpdateLiquidResume), here
  // stand-ins of the same kinds for the layout
  liquid_copy_bindings_.reset(rhi_->newShaderResourceBindings());
  liquid_copy_bindings_->setBindings(
    {QRhiShaderResourceBinding::sampledTexture(
       0, QRhiShaderResourceBinding::FragmentStage, liquid_color_.get(),
       sampler_.get()),
     QRhiShaderResourceBinding::sampledTexture(
       1, QRhiShaderResourceBinding::FragmentStage, liquid_distance_.get(),
       sampler_.get()),
     QRhiShaderResourceBinding::uniformBuffer(
       2, QRhiShaderResourceBinding::FragmentStage, fluid_ubo_.get())});
  liquid_copy_bindings_->create();
  ReleaseLiquidResume(); // the copy's bindings are set again for the target
  liquid_copy_pipeline_.reset(rhi_->newGraphicsPipeline());
  liquid_copy_pipeline_->setShaderStages(
    {{QRhiShaderStage::Vertex, LoadShader("fullscreen.vert.qsb")},
     {QRhiShaderStage::Fragment, LoadShader("liquid_copy.frag.qsb")}});
  liquid_copy_pipeline_->setShaderResourceBindings(
    liquid_copy_bindings_.get());
  liquid_copy_pipeline_->setRenderPassDescriptor(
    liquid_copy_render_pass_.get());
  liquid_copy_pipeline_->setCullMode(QRhiGraphicsPipeline::None);
  liquid_copy_pipeline_->setTargetBlends(
    {QRhiGraphicsPipeline::TargetBlend(), QRhiGraphicsPipeline::TargetBlend()});
  CreatePipeline(liquid_copy_pipeline_.get());

  liquid_thickness_bindings_.reset(rhi_->newShaderResourceBindings());
  liquid_thickness_bindings_->setBindings(
    {QRhiShaderResourceBinding::uniformBuffer(0, vertex_fragment,
                                              fluid_ubo_.get()),
     QRhiShaderResourceBinding::sampledTexture(
       1, QRhiShaderResourceBinding::FragmentStage, liquid_distance_.get(),
       sampler_.get())});
  liquid_thickness_bindings_->create();
  liquid_thickness_pipeline_.reset(rhi_->newGraphicsPipeline());
  liquid_thickness_pipeline_->setShaderStages(
    {{QRhiShaderStage::Vertex, LoadShader("liquid_thickness.vert.qsb")},
     {QRhiShaderStage::Fragment, LoadShader("liquid_thickness.frag.qsb")}});
  liquid_thickness_pipeline_->setShaderResourceBindings(
    liquid_thickness_bindings_.get());
  liquid_thickness_pipeline_->setRenderPassDescriptor(
    liquid_thickness_render_pass_.get());
  liquid_thickness_pipeline_->setCullMode(QRhiGraphicsPipeline::None);
  QRhiGraphicsPipeline::TargetBlend sum;
  sum.enable = true;
  sum.srcColor = sum.dstColor = QRhiGraphicsPipeline::One;
  sum.srcAlpha = sum.dstAlpha = QRhiGraphicsPipeline::One;
  liquid_thickness_pipeline_->setTargetBlends({sum});
  liquid_thickness_pipeline_->setVertexInputLayout(center_layout);
  CreatePipeline(liquid_thickness_pipeline_.get());

  std::vector<QRhiShaderResourceBinding> liquid_list = fluid_list;
  int binding = 12;
  for(QRhiTexture* texture : {liquid_color_.get(), liquid_distance_.get(),
                              liquid_thickness_.get()}) {
    liquid_list.push_back(QRhiShaderResourceBinding::sampledTexture(
      binding++, QRhiShaderResourceBinding::FragmentStage, texture,
      linear_sampler_.get()));
  }
  liquid_list.push_back(QRhiShaderResourceBinding::bufferLoad(
    29, QRhiShaderResourceBinding::FragmentStage, wave_buffer_.get()));
  liquid_bindings_.reset(rhi_->newShaderResourceBindings());
  liquid_bindings_->setBindings(liquid_list.begin(), liquid_list.end());
  liquid_bindings_->create();
  liquid_pipeline_.reset(make_pipeline("fullscreen.vert.qsb",
                                       "liquid.frag.qsb",
                                       liquid_bindings_.get(), true));
  CreatePipeline(liquid_pipeline_.get());

  sky_pipeline_.reset(make_pipeline("fullscreen.vert.qsb", "sky.frag.qsb",
                                    raster_bindings_.get(), false));
  CreatePipeline(sky_pipeline_.get());

  // the stars, added to the sky; in the raster passes the mask is not read
  stars_bindings_.reset(rhi_->newShaderResourceBindings());
  stars_bindings_->setBindings(
    {QRhiShaderResourceBinding::uniformBuffer(0, vertex_fragment,
                                              stars_ubo_.get()),
     QRhiShaderResourceBinding::sampledTexture(
       1, QRhiShaderResourceBinding::FragmentStage, environment_brdf_.get(),
       sampler_.get())});
  stars_bindings_->create();
  stars_pipeline_.reset(make_pipeline("stars.vert.qsb", "stars.frag.qsb",
                                      stars_bindings_.get(), false));
  {
    QRhiGraphicsPipeline::TargetBlend add;
    add.enable = true;
    add.srcColor = QRhiGraphicsPipeline::One;
    add.dstColor = QRhiGraphicsPipeline::One;
    add.srcAlpha = QRhiGraphicsPipeline::Zero;
    add.dstAlpha = QRhiGraphicsPipeline::One;
    stars_pipeline_->setTargetBlends({add});
    QRhiVertexInputLayout star_layout;
    star_layout.setBindings({QRhiVertexInputBinding(
      8 * sizeof(float), QRhiVertexInputBinding::PerInstance)});
    star_layout.setAttributes(
      {QRhiVertexInputAttribute(0, 0, QRhiVertexInputAttribute::Float4, 0),
       QRhiVertexInputAttribute(0, 1, QRhiVertexInputAttribute::Float4,
                                4 * sizeof(float))});
    stars_pipeline_->setVertexInputLayout(star_layout);
  }
  CreatePipeline(stars_pipeline_.get(), [this]() {
    qWarning("Cannot create the pipeline of the stars; they are not drawn");
    stars_pipeline_.reset();
  });

  floor_pipeline_.reset(make_pipeline("floor.vert.qsb", "floor.frag.qsb",
                                      raster_bindings_.get(), true));
  CreatePipeline(floor_pipeline_.get());

  // the arrows of the coordinate frames: binding 0 their vertices, binding
  // 1 the pose of each frame, as the meshes
  axes_pipeline_.reset(make_pipeline("axes.vert.qsb", "axes.frag.qsb",
                                     raster_bindings_.get(), true));
  QRhiVertexInputLayout axes_layout;
  axes_layout.setBindings(
    {QRhiVertexInputBinding(sizeof(AxesVertex)),
     QRhiVertexInputBinding(sizeof(AxesInstance),
                            QRhiVertexInputBinding::PerInstance)});
  axes_layout.setAttributes(
    {QRhiVertexInputAttribute(0, 0, QRhiVertexInputAttribute::Float3,
                              offsetof(AxesVertex, position)),
     QRhiVertexInputAttribute(0, 1, QRhiVertexInputAttribute::Float3,
                              offsetof(AxesVertex, normal)),
     QRhiVertexInputAttribute(0, 2, QRhiVertexInputAttribute::Float3,
                              offsetof(AxesVertex, color)),
     QRhiVertexInputAttribute(1, 3, QRhiVertexInputAttribute::Float4, 0),
     QRhiVertexInputAttribute(1, 4, QRhiVertexInputAttribute::Float4, 16),
     QRhiVertexInputAttribute(1, 5, QRhiVertexInputAttribute::Float4, 32),
     QRhiVertexInputAttribute(1, 6, QRhiVertexInputAttribute::Float4, 48),
     QRhiVertexInputAttribute(1, 7, QRhiVertexInputAttribute::Float4,
                              offsetof(AxesInstance, tint))});
  axes_pipeline_->setVertexInputLayout(axes_layout);
  CreatePipeline(axes_pipeline_.get());

  // the overlay, blended over the frame: its image is premultiplied
  if(!overlay_texture_) {
    overlay_texture_.reset(
      rhi_->newTexture(QRhiTexture::RGBA8, QSize(1, 1), 1));
    overlay_texture_->create();
    overlay_uploaded_ = false;
  }
  BindOverlay();
  overlay_pipeline_.reset(make_pipeline("fullscreen.vert.qsb", "blit.frag.qsb",
                                        overlay_bindings_.get(), false));
  QRhiGraphicsPipeline::TargetBlend overlay_blend;
  overlay_blend.enable = true;
  overlay_blend.srcColor = QRhiGraphicsPipeline::One;
  overlay_blend.dstColor = QRhiGraphicsPipeline::OneMinusSrcAlpha;
  overlay_blend.srcAlpha = QRhiGraphicsPipeline::One;
  overlay_blend.dstAlpha = QRhiGraphicsPipeline::OneMinusSrcAlpha;
  overlay_pipeline_->setTargetBlends({overlay_blend});
  CreatePipeline(overlay_pipeline_.get());

  // terrains: the bindings of the meshes, with the terrain's uniforms and
  // control points for the tessellation stages
  terrain_pipeline_.reset();
  if(tessellation_supported_ && !gpu_terrains_.empty()) {
    const auto tessellation =
      QRhiShaderResourceBinding::TessellationControlStage | QRhiShaderResourceBinding::TessellationEvaluationStage;
    for(auto& gpu : gpu_terrains_) {
      gpu.bindings.reset(rhi_->newShaderResourceBindings());
      gpu.bindings->setBindings(
        {dust_bindings[0], dust_bindings[1], dust_bindings[2],
         QRhiShaderResourceBinding::uniformBuffer(0, vertex_fragment | tessellation,
                                frame_ubo_.get()),
         QRhiShaderResourceBinding::uniformBufferWithDynamicOffset(
           1, vertex_fragment, material_ubo_.get(), sizeof(MaterialUniforms)),
         QRhiShaderResourceBinding::sampledTexture(2, QRhiShaderResourceBinding::FragmentStage,
                                 environment_specular_.get(),
                                 environment_sampler_.get()),
         QRhiShaderResourceBinding::sampledTexture(3, QRhiShaderResourceBinding::FragmentStage,
                                 environment_irradiance_.get(),
                                 environment_sampler_.get()),
         QRhiShaderResourceBinding::sampledTexture(4, QRhiShaderResourceBinding::FragmentStage,
                                 environment_brdf_.get(),
                                 linear_sampler_.get()),
         QRhiShaderResourceBinding::sampledTexture(5, QRhiShaderResourceBinding::FragmentStage,
                                 texture_array_.get(), texture_sampler_.get()),
         // the surface, also for the fragments (terrain.frag), which
         // find by it the lights a crest hides
         QRhiShaderResourceBinding::uniformBuffer(6,
                                QRhiShaderResourceBinding::VertexStage | tessellation |
                                  QRhiShaderResourceBinding::FragmentStage,
                                gpu.uniforms.get()),
         QRhiShaderResourceBinding::sampledTexture(7, tessellation | QRhiShaderResourceBinding::FragmentStage,
                                 gpu.control_points.get(), sampler_.get()),
         QRhiShaderResourceBinding::bufferLoad(10,
                             QRhiShaderResourceBinding::VertexStage | tessellation |
                               QRhiShaderResourceBinding::FragmentStage,
                             gpu.tiles.get()),
         QRhiShaderResourceBinding::uniformBuffer(8, QRhiShaderResourceBinding::FragmentStage, lights_ubo_.get()),
     LampShadowBindings()[0], LampShadowBindings()[1],
         QRhiShaderResourceBinding::sampledTexture(9, QRhiShaderResourceBinding::FragmentStage,
                                 ies_texture_.get(), linear_sampler_.get()),
         QRhiShaderResourceBinding::bufferLoad(17, QRhiShaderResourceBinding::FragmentStage,
                             ground_buffer_.get()),
         QRhiShaderResourceBinding::sampledTexture(18, QRhiShaderResourceBinding::FragmentStage,
                                 environment_radiance_.get(),
                                 environment_sampler_.get()),
         QRhiShaderResourceBinding::sampledTexture(20, QRhiShaderResourceBinding::FragmentStage,
                                 waves_texture_.get(), waves_sampler_.get()),
         QRhiShaderResourceBinding::sampledTexture(21, QRhiShaderResourceBinding::FragmentStage,
                                 large_texture_array_.get(),
                                 texture_sampler_.get())});
      gpu.bindings->create();
    }
    terrain_pipeline_.reset(rhi_->newGraphicsPipeline());
    terrain_pipeline_->setShaderStages(
      {{QRhiShaderStage::Vertex, LoadShader("terrain.vert.qsb")},
       {QRhiShaderStage::TessellationControl, LoadShader("terrain.tesc.qsb")},
       {QRhiShaderStage::TessellationEvaluation,
        LoadShader("terrain.tese.qsb")},
       {QRhiShaderStage::Fragment, LoadShader("terrain.frag.qsb")}});
    terrain_pipeline_->setShaderResourceBindings(
      gpu_terrains_[0].bindings.get());
    terrain_pipeline_->setRenderPassDescriptor(pipeline_render_pass_);
    terrain_pipeline_->setTopology(QRhiGraphicsPipeline::Patches);
    terrain_pipeline_->setPatchControlPointCount(4);
    terrain_pipeline_->setCullMode(QRhiGraphicsPipeline::None);
    terrain_pipeline_->setDepthTest(true);
    terrain_pipeline_->setDepthWrite(true);
    terrain_pipeline_->setDepthOp(QRhiGraphicsPipeline::LessOrEqual);
    terrain_pipeline_->setVertexInputLayout(QRhiVertexInputLayout());
    CreatePipeline(terrain_pipeline_.get(), [this]() {
      qWarning("Cannot create the terrain tessellation pipeline; terrains "
               "are drawn as meshes");
      terrain_pipeline_.reset();
    });
  }

  // CAD geometry: the bindings of the meshes, with the records of its faces
  // for the tessellation stages and its trims for the fragment stage
  cad_pipeline_.reset();
  if(tessellation_supported_ && !gpu_cads_.empty()) {
    const auto tessellation =
      QRhiShaderResourceBinding::TessellationControlStage | QRhiShaderResourceBinding::TessellationEvaluationStage;
    const auto all = vertex_fragment | tessellation;
    for(auto& gpu : gpu_cads_) {
      gpu.bindings.reset(rhi_->newShaderResourceBindings());
      gpu.bindings->setBindings(
        {dust_bindings[0], dust_bindings[1], dust_bindings[2],
         QRhiShaderResourceBinding::uniformBuffer(0, all, frame_ubo_.get()),
         QRhiShaderResourceBinding::uniformBufferWithDynamicOffset(
           1, vertex_fragment, material_ubo_.get(), sizeof(MaterialUniforms)),
         QRhiShaderResourceBinding::sampledTexture(2, QRhiShaderResourceBinding::FragmentStage,
                                 environment_specular_.get(),
                                 environment_sampler_.get()),
         QRhiShaderResourceBinding::sampledTexture(3, QRhiShaderResourceBinding::FragmentStage,
                                 environment_irradiance_.get(),
                                 environment_sampler_.get()),
         QRhiShaderResourceBinding::sampledTexture(4, QRhiShaderResourceBinding::FragmentStage,
                                 environment_brdf_.get(),
                                 linear_sampler_.get()),
         QRhiShaderResourceBinding::sampledTexture(5, QRhiShaderResourceBinding::FragmentStage,
                                 texture_array_.get(), texture_sampler_.get()),
         QRhiShaderResourceBinding::uniformBuffer(6, QRhiShaderResourceBinding::FragmentStage | tessellation,
                                cad_ubo_.get()),
         QRhiShaderResourceBinding::uniformBuffer(8, QRhiShaderResourceBinding::FragmentStage, lights_ubo_.get()),
     LampShadowBindings()[0], LampShadowBindings()[1],
         QRhiShaderResourceBinding::sampledTexture(9, QRhiShaderResourceBinding::FragmentStage,
                                 ies_texture_.get(), linear_sampler_.get()),
         QRhiShaderResourceBinding::bufferLoad(10, all, gpu.faces.get()),
         QRhiShaderResourceBinding::bufferLoad(11, all, gpu.curves.get()),
         QRhiShaderResourceBinding::bufferLoad(12, all, gpu.patches.get()),
         QRhiShaderResourceBinding::bufferLoad(13, all, gpu.points.get()),
         QRhiShaderResourceBinding::bufferLoad(14, all, gpu.knots.get()),
         QRhiShaderResourceBinding::bufferLoad(15, QRhiShaderResourceBinding::FragmentStage, gpu.segments.get()),
         QRhiShaderResourceBinding::bufferLoad(16, QRhiShaderResourceBinding::FragmentStage,
                             gpu.trim_index.get()),
         QRhiShaderResourceBinding::bufferLoad(17, QRhiShaderResourceBinding::FragmentStage,
                             ground_buffer_.get()),
         QRhiShaderResourceBinding::sampledTexture(18, QRhiShaderResourceBinding::FragmentStage,
                                 environment_radiance_.get(),
                                 environment_sampler_.get()),
         QRhiShaderResourceBinding::sampledTexture(20, QRhiShaderResourceBinding::FragmentStage,
                                 waves_texture_.get(), waves_sampler_.get()),
         QRhiShaderResourceBinding::sampledTexture(21, QRhiShaderResourceBinding::FragmentStage,
                                 large_texture_array_.get(),
                                 texture_sampler_.get()),
         // the deformation of a flexible body's (flex_field.glsl)
         QRhiShaderResourceBinding::bufferLoad(22, tessellation,
                             gpu.flex >= 0 ? flex_gpu_->get_cad_grids(gpu.flex)
                                           : cad_rigid_grids_.get()),
         QRhiShaderResourceBinding::bufferLoad(23, tessellation,
                             gpu.flex >= 0 ? flex_gpu_->get_cad_field(gpu.flex)
                                           : cad_rigid_grids_.get())});
      gpu.bindings->create();
    }
    cad_pipeline_.reset(rhi_->newGraphicsPipeline());
    cad_pipeline_->setShaderStages(
      {{QRhiShaderStage::Vertex, LoadShader("cad.vert.qsb")},
       {QRhiShaderStage::TessellationControl, LoadShader("cad.tesc.qsb")},
       {QRhiShaderStage::TessellationEvaluation, LoadShader("cad.tese.qsb")},
       {QRhiShaderStage::Fragment, LoadShader("cad.frag.qsb")}});
    cad_pipeline_->setShaderResourceBindings(gpu_cads_[0].bindings.get());
    cad_pipeline_->setRenderPassDescriptor(pipeline_render_pass_);
    cad_pipeline_->setTopology(QRhiGraphicsPipeline::Patches);
    cad_pipeline_->setPatchControlPointCount(4);
    cad_pipeline_->setCullMode(QRhiGraphicsPipeline::None);
    cad_pipeline_->setDepthTest(true);
    cad_pipeline_->setDepthWrite(true);
    cad_pipeline_->setDepthOp(QRhiGraphicsPipeline::LessOrEqual);
    // the pose of each body drawn, per instance, as in mesh.vert
    QRhiVertexInputLayout layout;
    layout.setBindings({QRhiVertexInputBinding(
      sizeof(InstanceAttributes), QRhiVertexInputBinding::PerInstance)});
    layout.setAttributes(
      {QRhiVertexInputAttribute(0, 3, QRhiVertexInputAttribute::Float4, 0),
       QRhiVertexInputAttribute(0, 4, QRhiVertexInputAttribute::Float4, 16),
       QRhiVertexInputAttribute(0, 5, QRhiVertexInputAttribute::Float4, 32),
       QRhiVertexInputAttribute(0, 6, QRhiVertexInputAttribute::Float4, 48)});
    cad_pipeline_->setVertexInputLayout(layout);
    CreatePipeline(cad_pipeline_.get(), [this]() {
      qWarning("Cannot create the CAD tessellation pipeline; CAD geometry is "
               "not drawn");
      cad_pipeline_.reset();
    });
  }

  if(!ray_tracing_supported_) {
    return;
  }

  const auto compute = QRhiShaderResourceBinding::ComputeStage;
  auto make_bindings = [&](std::initializer_list<QRhiShaderResourceBinding> bindings) {
    std::unique_ptr<QRhiShaderResourceBindings> srb(
      rhi_->newShaderResourceBindings());
    srb->setBindings(bindings);
    srb->create();
    return srb;
  };
  auto load = [&](int binding, const std::unique_ptr<QRhiTexture>& texture) {
    return QRhiShaderResourceBinding::imageLoad(binding, compute, texture.get(), 0);
  };
  auto store = [&](int binding, const std::unique_ptr<QRhiTexture>& texture) {
    return QRhiShaderResourceBinding::imageStore(binding, compute, texture.get(), 0);
  };
  // slot 0 of the denoiser uniforms
  const QRhiShaderResourceBinding denoise_uniforms = QRhiShaderResourceBinding::uniformBuffer(
    0, compute, svgf_ubo_.get(), 0, sizeof(DenoiseUniforms));
  const QRhiShaderResourceBinding instances =
    QRhiShaderResourceBinding::bufferLoad(1, compute, rt_instance_buffer_.get());

  const auto rt_dust = dust_volume_.Bindings(29, compute);
  // parity p writes set p of the G-buffer and the history, reading set q
  for(int p = 0; p < 2; p++) {
    const int q = 1 - p;
    // the camera's pass, and the photon pass of the liquid's caustics
    // (liquid.glsl), with its own uniforms
    for(int photons = 0; photons < 2; photons++) {
    QRhiBuffer* ubo = photons ? rt_photon_ubo_.get() : rt_ubo_.get();
    (photons ? rt_photon_bindings_ : rt_bindings_)[p] = make_bindings(
      {store(0, rt_illumination_),
       QRhiShaderResourceBinding::uniformBuffer(1, compute, ubo),
       QRhiShaderResourceBinding::bufferLoad(2, compute, rt_triangle_buffer_.get()),
       QRhiShaderResourceBinding::bufferLoad(3, compute, rt_node_buffer_.get()),
       QRhiShaderResourceBinding::bufferLoad(4, compute, rt_instance_buffer_.get()),
       QRhiShaderResourceBinding::imageLoadStore(5, compute, rt_accumulation_.get(), 0),
       QRhiShaderResourceBinding::sampledTexture(6, compute, texture_array_.get(),
                               texture_sampler_.get()),
       store(7, rt_position_[p]), store(8, rt_normal_[p]),
       store(9, rt_albedo_), store(10, rt_direct_),
       QRhiShaderResourceBinding::bufferLoad(11, compute, rt_instance_node_buffer_.get()),
       QRhiShaderResourceBinding::uniformBuffer(12, compute, lights_ubo_.get()),
       QRhiShaderResourceBinding::sampledTexture(13, compute, ies_texture_.get(),
                               linear_sampler_.get()),
       QRhiShaderResourceBinding::bufferLoad(14, compute, rt_triangle_face_buffer_.get()),
       QRhiShaderResourceBinding::bufferLoad(15, compute, rt_cad_face_buffer_.get()),
       QRhiShaderResourceBinding::bufferLoad(16, compute, rt_cad_segment_buffer_.get()),
       QRhiShaderResourceBinding::bufferLoad(17, compute, rt_cad_trim_index_buffer_.get()),
       QRhiShaderResourceBinding::sampledTexture(18, compute, environment_radiance_.get(),
                               environment_sampler_.get()),
       QRhiShaderResourceBinding::bufferLoad(19, compute, ground_buffer_.get()),
       QRhiShaderResourceBinding::sampledTexture(20, compute, waves_texture_.get(),
                               waves_sampler_.get()),
       QRhiShaderResourceBinding::sampledTexture(21, compute, large_texture_array_.get(),
                               texture_sampler_.get()),
       store(22, rt_sun_),
       QRhiShaderResourceBinding::bufferLoad(23, compute, rt_triangle_motion_buffer_.get()),
       store(24, rt_motion_),
       QRhiShaderResourceBinding::bufferLoad(25, compute, rt_camera_lod_buffer_.get()),
       QRhiShaderResourceBinding::bufferLoad(26, compute, rt_visibility_buffer_.get()),
       store(27, rr_diffuse_), store(28, rr_specular_),
       rt_dust[0], rt_dust[1], rt_dust[2],
       QRhiShaderResourceBinding::bufferLoad(32, compute, liquid_field_buffer_.get()),
       QRhiShaderResourceBinding::bufferLoad(33, compute, liquid_brick_buffer_.get()),
       QRhiShaderResourceBinding::bufferLoadStore(34, compute, caustic_buffer_.get()),
       QRhiShaderResourceBinding::bufferLoad(35, compute, wet_grid_buffer),
       QRhiShaderResourceBinding::bufferLoad(36, compute, wet_cell_buffer),
       QRhiShaderResourceBinding::bufferLoad(37, compute, wave_buffer_.get())});
    }
    sun_shadow_bindings_[p] = make_bindings(
      {denoise_uniforms, load(1, rt_position_[p]), load(2, rt_normal_[p]),
       load(3, rt_sun_),
       QRhiShaderResourceBinding::imageLoadStore(4, compute, rt_direct_.get(), 0),
       QRhiShaderResourceBinding::imageLoadStore(5, compute, rt_accumulation_.get(), 0),
       store(6, rt_sun_passed_[p])});
    svgf_temporal_bindings_[p] = make_bindings(
      {denoise_uniforms, instances, load(2, rt_illumination_),
       load(3, rt_albedo_), load(4, rt_position_[p]), load(5, rt_normal_[p]),
       load(6, rt_position_[q]), load(7, rt_normal_[q]),
       load(8, rt_history_illumination_[q]), load(9, rt_history_moments_[q]),
       load(10, rt_history_albedo_[q]), store(11, rt_history_illumination_[p]),
       store(12, rt_history_moments_[p]), store(13, rt_history_albedo_[p]),
       load(14, rt_motion_)});
    svgf_variance_bindings_[p] = make_bindings(
      {denoise_uniforms, load(1, rt_position_[p]), load(2, rt_normal_[p]),
       load(3, rt_history_illumination_[p]), load(4, rt_history_moments_[p]),
       store(5, rt_filter_[0])});
    for(int d = 0; d < 2; d++) {
      svgf_atrous_bindings_[p][d] = make_bindings(
        {QRhiShaderResourceBinding::uniformBufferWithDynamicOffset(0, compute, svgf_ubo_.get(),
                                                 sizeof(DenoiseUniforms)),
         load(1, rt_position_[p]), load(2, rt_normal_[p]),
         load(3, rt_filter_[d]), store(4, rt_filter_[1 - d]),
         // the first iteration's output becomes the history illumination
         QRhiShaderResourceBinding::imageLoadStore(5, compute,
                                 rt_history_illumination_[p].get(), 0)});
    }
    // an odd number of iterations ends in rt_filter_[1]
    static_assert(kAtrousIterations % 2 == 1);
    svgf_composite_bindings_[p] = make_bindings(
      {denoise_uniforms, load(1, rt_position_[p]), load(2, rt_illumination_),
       load(4, rt_filter_[1]),
       store(6, rt_color_), load(7, rt_direct_), load(8, rt_albedo_)});
    svgf_taa_bindings_[p] = make_bindings(
      {denoise_uniforms, instances, load(2, rt_position_[p]),
       load(3, rt_color_), load(4, rt_taa_[q]), store(5, rt_taa_[p]),
       store(6, rt_output_), load(7, rt_accumulation_),
       load(8, rt_position_[q]), load(9, rt_normal_[p]),
       load(10, rt_normal_[q]), load(11, rt_illumination_),
       load(12, rt_albedo_), load(13, rt_direct_),
       QRhiShaderResourceBinding::imageLoadStore(14, compute, rt_upscaled_mean_.get(), 0),
       load(15, rt_sun_passed_[p]), load(16, rt_sun_passed_[q]),
       load(17, rt_motion_)});
    if(ray_reconstruction_active_) {
      rr_prepare_bindings_[p] = make_bindings(
        {denoise_uniforms, instances, load(2, rt_position_[p]),
         load(3, rt_illumination_), load(4, rt_albedo_), load(5, rt_direct_),
         load(6, rt_normal_[p]), load(7, rt_motion_), load(8, rr_specular_),
         store(9, dlss_color_), store(10, dlss_motion_),
         store(11, dlss_depth_), store(12, rr_normals_)});
    } else if(dlss_active_) {
      dlss_prepare_bindings_[p] = make_bindings(
        {denoise_uniforms, instances, load(2, rt_position_[p]),
         load(3, rt_color_), store(4, dlss_color_), store(5, dlss_motion_),
         store(6, dlss_depth_), load(7, rt_motion_)});
    }
  }

  // the variant with ray queries on a device that traces rays in hardware,
  // with the same bindings
  QShader raytrace = LoadShader("raytrace.comp.qsb");
  if(hardware_) {
    raytrace.setShader(QShaderKey(QShader::SpirvShader, QShaderVersion(100)),
                       QShaderCode(HardwareRayTracing::get_spirv(), "main"));
  }
  rt_pipeline_.reset(rhi_->newComputePipeline());
  rt_pipeline_->setShaderStage({QRhiShaderStage::Compute, raytrace});
  rt_pipeline_->setShaderResourceBindings(rt_bindings_[0].get());
  rt_pipeline_->create();
  sun_shadow_pipeline_.reset(NewComputePipeline(
    "sun_shadow.comp.qsb", sun_shadow_bindings_[0].get()));
  // the passes that build the liquid's field; each liquid's particles are
  // bound for the scatter pass (DispatchLiquid)
  for(auto& gpu : gpu_particles_) {
    gpu.liquid_bindings.reset();
    gpu.bound_centers = nullptr;
  }
  liquid_field_bindings_ = make_bindings(
    {QRhiShaderResourceBinding::uniformBuffer(0, compute, liquid_ubo_.get()),
     QRhiShaderResourceBinding::bufferLoadStore(1, compute, liquid_field_buffer_.get()),
     QRhiShaderResourceBinding::bufferLoadStore(2, compute, liquid_brick_buffer_.get()),
     QRhiShaderResourceBinding::bufferLoad(3, compute, liquid_no_centers_.get()),
     QRhiShaderResourceBinding::bufferLoadStore(4, compute, caustic_buffer_.get())});
  liquid_clear_pipeline_.reset(
    NewComputePipeline("liquid_clear.comp.qsb",
                       liquid_field_bindings_.get()));
  liquid_scatter_pipeline_.reset(
    NewComputePipeline("liquid_scatter.comp.qsb",
                       liquid_field_bindings_.get()));
  liquid_wet_layout_ = make_bindings(
    {QRhiShaderResourceBinding::uniformBuffer(0, compute, liquid_ubo_.get()),
     QRhiShaderResourceBinding::bufferLoadStore(1, compute,
                                                liquid_field_buffer_.get()),
     QRhiShaderResourceBinding::bufferLoadStore(2, compute,
                                                liquid_brick_buffer_.get()),
     QRhiShaderResourceBinding::bufferLoadStore(3, compute,
                                                liquid_no_centers_.get()),
     QRhiShaderResourceBinding::bufferLoadStore(4, compute,
                                                caustic_buffer_.get())});
  liquid_wet_pipeline_.reset(
    NewComputePipeline("liquid_wet.comp.qsb", liquid_wet_layout_.get()));
  liquid_wave_bindings_ = make_bindings(
    {QRhiShaderResourceBinding::uniformBuffer(0, compute, liquid_ubo_.get()),
     QRhiShaderResourceBinding::bufferLoadStore(1, compute, liquid_field_buffer_.get()),
     QRhiShaderResourceBinding::bufferLoadStore(2, compute, liquid_brick_buffer_.get()),
     QRhiShaderResourceBinding::bufferLoad(3, compute, liquid_no_centers_.get()),
     QRhiShaderResourceBinding::bufferLoadStore(4, compute, caustic_buffer_.get()),
     QRhiShaderResourceBinding::bufferLoad(5, compute, wave_buffer_.get())});
  liquid_finalize_pipeline_.reset(
    NewComputePipeline("liquid_finalize.comp.qsb",
                       liquid_wave_bindings_.get()));
  liquid_bricks_pipeline_.reset(
    NewComputePipeline("liquid_bricks.comp.qsb",
                       liquid_wave_bindings_.get()));
  svgf_temporal_pipeline_.reset(NewComputePipeline(
    "svgf_temporal.comp.qsb", svgf_temporal_bindings_[0].get()));
  svgf_variance_pipeline_.reset(NewComputePipeline(
    "svgf_variance.comp.qsb", svgf_variance_bindings_[0].get()));
  svgf_atrous_pipeline_.reset(NewComputePipeline(
    "svgf_atrous.comp.qsb", svgf_atrous_bindings_[0][0].get()));
  svgf_composite_pipeline_.reset(NewComputePipeline(
    "svgf_composite.comp.qsb", svgf_composite_bindings_[0].get()));
  svgf_taa_pipeline_.reset(
    NewComputePipeline("svgf_taa.comp.qsb", svgf_taa_bindings_[0].get()));
  dlss_prepare_pipeline_.reset();
  rr_prepare_pipeline_.reset();
  rr_tonemap_pipeline_.reset();
  rr_tonemap_bindings_.reset();
  if(ray_reconstruction_active_) {
    rr_prepare_pipeline_.reset(NewComputePipeline(
      "rr_prepare.comp.qsb", rr_prepare_bindings_[0].get()));
    rr_tonemap_bindings_ = make_bindings(
      {denoise_uniforms, load(1, dlss_output_), store(2, rt_output_)});
    rr_tonemap_pipeline_.reset(
      NewComputePipeline("rr_tonemap.comp.qsb", rr_tonemap_bindings_.get()));
  } else if(dlss_active_) {
    dlss_prepare_pipeline_.reset(NewComputePipeline(
      "dlss_prepare.comp.qsb", dlss_prepare_bindings_[0].get()));
  }

  // DLSS's output is at the target's size, as rt_output_ is; Ray
  // Reconstruction's is tone mapped into rt_output_
  const bool blit_dlss = dlss_active_ && !ray_reconstruction_active_;
  QRhiTexture* shown = blit_dlss ? dlss_output_.get() : rt_output_.get();
  for(auto& bindings : blur_motion_bindings_) {
    bindings.reset();
  }
  blur_tile_bindings_.reset();
  blur_neighbor_bindings_.reset();
  film_bindings_.reset();
  blur_motion_pipeline_.reset();
  blur_tile_pipeline_.reset();
  blur_neighbor_pipeline_.reset();
  film_pipeline_.reset();
  if(blur_active_) {
    // the motion blur of the image shown, which is then shown in its place;
    // of Ray Reconstruction's light before its tone curve
    const QRhiShaderResourceBinding blur_uniforms = QRhiShaderResourceBinding::uniformBuffer(
      0, compute, blur_ubo_.get(), 0, sizeof(BlurUniforms));
    film_input_linear_ = ray_reconstruction_active_;
    QRhiTexture* blurred =
      ray_reconstruction_active_ ? dlss_output_.get() : shown;
    for(int p = 0; p < 2; p++) {
      blur_motion_bindings_[p] = make_bindings(
        {blur_uniforms, QRhiShaderResourceBinding::bufferLoad(1, compute, rt_blur_buffer_.get()),
         load(2, rt_position_[p]), store(3, blur_velocity_),
         store(4, blur_outline_)});
    }
    blur_tile_bindings_ = make_bindings(
      {blur_uniforms, load(1, blur_outline_), store(2, blur_tiles_)});
    blur_neighbor_bindings_ = make_bindings(
      {blur_uniforms, load(1, blur_tiles_), store(2, blur_neighbors_)});
    film_bindings_ = make_bindings(
      {blur_uniforms,
       QRhiShaderResourceBinding::sampledTexture(1, compute, blurred,
                               linear_clamp_sampler_.get()),
       load(2, blur_velocity_), load(3, blur_neighbors_),
       QRhiShaderResourceBinding::imageLoadStore(4, compute, film_accumulation_.get(), 0),
       store(5, film_output_), load(6, blur_outline_)});
    blur_motion_pipeline_.reset(NewComputePipeline(
      "blur_motion.comp.qsb", blur_motion_bindings_[0].get()));
    blur_tile_pipeline_.reset(NewComputePipeline(
      "blur_tile_max.comp.qsb", blur_tile_bindings_.get()));
    blur_neighbor_pipeline_.reset(NewComputePipeline(
      "blur_neighbor_max.comp.qsb", blur_neighbor_bindings_.get()));
    film_pipeline_.reset(
      NewComputePipeline("motion_blur.comp.qsb", film_bindings_.get()));
    shown = film_output_.get();
  }
  blit_bindings_->setBindings({QRhiShaderResourceBinding::sampledTexture(
    0, QRhiShaderResourceBinding::FragmentStage, shown, linear_clamp_sampler_.get())});
  blit_bindings_->create();
  // the stars over the ray traced image, where the ray tracer saw the sky
  for(int p = 0; p < 2; p++) {
    rt_stars_bindings_[p].reset(rhi_->newShaderResourceBindings());
    rt_stars_bindings_[p]->setBindings(
      {QRhiShaderResourceBinding::uniformBuffer(0, vertex_fragment,
                                                stars_ubo_.get()),
       QRhiShaderResourceBinding::sampledTexture(
         1, QRhiShaderResourceBinding::FragmentStage, rt_position_[p].get(),
         sampler_.get())});
    rt_stars_bindings_[p]->create();
  }
  // scaled up to the window where the output is smaller (set_output_scale)
  blit_pipeline_.reset(make_pipeline("fullscreen.vert.qsb",
                                     "upscale.frag.qsb", blit_bindings_.get(),
                                     false));
  CreatePipeline(blit_pipeline_.get());
}

QRhiComputePipeline* shift::gui::Viewport::NewComputePipeline(
  const char* shader, QRhiShaderResourceBindings* bindings) {
  QRhiComputePipeline* pipeline = rhi_->newComputePipeline();
  pipeline->setShaderStage({QRhiShaderStage::Compute, LoadShader(shader)});
  pipeline->setShaderResourceBindings(bindings);
  CreatePipeline(pipeline);
  return pipeline;
}

void shift::gui::Viewport::CreateTextureArray(
  std::unique_ptr<QRhiTexture>& array, int layer_count, int size) {
  QRhiTexture::Flags flags;
  if(size > 1) {
    flags |= QRhiTexture::MipMapped | QRhiTexture::UsedWithGenerateMips;
  }
  array.reset(rhi_->newTextureArray(QRhiTexture::RGBA8, layer_count,
                                    QSize(size, size), 1, flags));
  array->create();
}

void shift::gui::Viewport::UploadEnvironment(QRhiResourceUpdateBatch* batch) {
  environment_ = simulation_ && simulation_->is_loaded()
                   ? simulation_->get_scene().environment
                   : SceneEnvironment();
  std::string error;
  const SkyMap map = BuildSkyMap(environment_, &error);
  if(!error.empty()) {
    qWarning("environment: sky: %s; drawn as a gradient sky", error.c_str());
  }
  const EnvironmentTables tables = ComputeEnvironmentTables(map);
  sky_zenith_ = tables.zenith;
  sky_horizon_ = tables.horizon;
  if(environment_.sky_type == SceneEnvironment::kPhysical &&
     !environment_.sun_color_given) {
    environment_.sun_color =
      SunlightColor(environment_.sun_direction, environment_.turbidity);
  }
  if(!environment_.fog_color_given) {
    environment_.fog_color = sky_horizon_;
  }
  sun_direction_ = environment_.sun_direction;
  auto upload = [&](QRhiTexture* texture, const std::vector<float>& values) {
    batch->uploadTexture(texture,
                         QRhiTextureUploadDescription(
                           {0, 0, QRhiTextureSubresourceUploadDescription(
                                    ToHalf(values))}));
  };
  upload(environment_radiance_.get(), tables.radiance);
  upload(environment_specular_.get(), tables.specular);
  upload(environment_irradiance_.get(), tables.irradiance);
  upload(environment_brdf_.get(), tables.brdf);
  // the stars: direction and light of each, per instance
  star_count_ = int(environment_.stars.size());
  stars_buffer_.reset();
  if(star_count_ > 0) {
    std::vector<float> stars;
    stars.reserve(size_t(star_count_) * 8);
    for(const SceneEnvironment::Star& star : environment_.stars) {
      const float values[8] = {star.direction.x, star.direction.y,
                               star.direction.z, 0.f,
                               star.light.x,     star.light.y,
                               star.light.z,     0.f};
      stars.insert(stars.end(), values, values + 8);
    }
    stars_buffer_.reset(rhi_->newBuffer(
      QRhiBuffer::Immutable, QRhiBuffer::VertexBuffer,
      quint32(stars.size() * sizeof(float))));
    if(stars_buffer_->create()) {
      batch->uploadStaticBuffer(stars_buffer_.get(), stars.data());
    } else {
      stars_buffer_.reset();
      star_count_ = 0;
    }
  }
  environment_dirty_ = false;
  rt_frame_ = 0;
}

QRhiResourceUpdateBatch*
shift::gui::Viewport::UploadStars(QRhiResourceUpdateBatch* batch,
                                  const QMatrix4x4& view_projection,
                                  const QSize& size, bool ray_traced) {
  if(star_count_ == 0 || !stars_pipeline_) {
    return batch;
  }
  if(!batch) {
    batch = rhi_->nextResourceUpdateBatch();
  }
  StarUniforms u{};
  CopyMatrix(view_projection, u.view_projection);
  u.viewport[0] = float(std::max(size.width(), 1));
  u.viewport[1] = float(std::max(size.height(), 1));
  u.viewport[2] = exposure_;
  u.viewport[3] = ToneCurveValue(tone_curve_);
  u.params[0] = kStarSigma;
  u.params[1] = ray_traced ? 1.f : 0.f;
  batch->updateDynamicBuffer(stars_ubo_.get(), 0, sizeof(u), &u);
  return batch;
}

void shift::gui::Viewport::DrawStars(QRhiCommandBuffer* cb, bool ray_traced) {
  if(star_count_ == 0 || !stars_pipeline_ || !stars_buffer_) {
    return;
  }
  QRhiShaderResourceBindings* bindings =
    ray_traced ? rt_stars_bindings_[1 - rt_parity_].get()
               : stars_bindings_.get();
  if(!bindings) {
    return;
  }
  cb->setGraphicsPipeline(stars_pipeline_.get());
  cb->setShaderResources(bindings);
  const QRhiCommandBuffer::VertexInput input(stars_buffer_.get(), 0);
  cb->setVertexInput(0, 1, &input);
  cb->draw(6, quint32(star_count_));
}

void shift::gui::Viewport::SunUniforms(bool lights_on, float direction[4],
                                       float color[4]) const {
  // without an environment, the lights of the model replace the sun
  const bool sun = environment_.given || !lights_on;
  CopyVector(sun_direction_, sun ? environment_.sun_intensity : 0.f,
             direction);
  CopyVector(sun ? environment_.sun_color : ksl_vec3f(0.f, 0.f, 0.f), 0.f,
             color);
}

void shift::gui::Viewport::FogUniforms(float params[4], float color[4]) const {
  const float fog[4] = {environment_.fog_density,
                        environment_.fog_height_falloff,
                        environment_.fog_height,
                        environment_.fog_density > 0.f ? 1.f : 0.f};
  CopyArray(fog, params);
  // the air of the physical sky: its haze, or none (-1)
  const bool air = environment_.given &&
                   environment_.sky_type == SceneEnvironment::kPhysical;
  CopyVector(environment_.fog_color,
             air ? AngstromBeta(environment_.turbidity) : -1.f, color);
}

void shift::gui::Viewport::WaterUniforms(float params[4], float wave[4],
                                         float color[4],
                                         float extinction[4]) const {
  const auto& e = environment_;
  const float p[4] = {e.water_height, e.wave_height, e.wavelength,
                      e.water ? 1.f : 0.f};
  CopyArray(p, params);
  const float w[4] = {std::cos(e.wave_direction), std::sin(e.wave_direction),
                      float(poses_.time), float(ocean_waves_.get_crest())};
  CopyArray(w, wave);
  CopyVector(e.water_color, 0.f, color);
  CopyVector(e.water_extinction, float(ocean_waves_.get_steepest()),
             extinction);
}

void shift::gui::Viewport::UploadWaves(QRhiResourceUpdateBatch* batch) {
  const auto& e = environment_;
  if(!e.water || !waves_texture_) {
    return;
  }
  const bool changed =
    ocean_waves_.Set(e.wave_height, e.wavelength, e.wave_direction,
                     e.wind_speed);
  if(!ocean_waves_.Update(poses_.time) && !changed && waves_uploaded_) {
    return;
  }
  QVector<QRhiTextureUploadEntry> entries;
  for(int c = 0; c < OceanWaves::kCascades; c++) {
    for(int l = 0; l < OceanWaves::get_level_count(); l++) {
      const auto& level = ocean_waves_.get_level(c, l);
      QByteArray half(qsizetype(level.size() * sizeof(qfloat16)),
                      Qt::Uninitialized);
      qFloatToFloat16(reinterpret_cast<qfloat16*>(half.data()), level.data(),
                      qsizetype(level.size()));
      entries.append(QRhiTextureUploadEntry(
        c, l, QRhiTextureSubresourceUploadDescription(half)));
    }
  }
  QRhiTextureUploadDescription description;
  description.setEntries(entries.cbegin(), entries.cend());
  batch->uploadTexture(waves_texture_.get(), description);
  waves_uploaded_ = true;
}

/* the instances of ray tracing and picking: the meshes' instances, then one
per body of each SceneCad, with mesh_index meshes.size() + its index; those
of the CADs not drawn left out */
static std::vector<shift::gui::SceneInstance>
RtInstanceList(const shift::gui::Scene& scene,
               const std::vector<bool>& cad_drawn) {
  std::vector<shift::gui::SceneInstance> list(scene.instances);
  for(size_t c = 0; c < scene.cads.size(); c++) {
    if(c < cad_drawn.size() && !cad_drawn[c]) {
      continue;
    }
    for(int body : scene.cads[c].bodies) {
      list.push_back({static_cast<int>(scene.meshes.size() + c), body});
    }
  }
  return list;
}

bool shift::gui::Viewport::is_cad_drawn(int c) const {
  const Scene& scene = simulation_->get_scene();
  if(c < 0 || size_t(c) >= scene.cads.size()) {
    return false;
  }
  if(scene.cads[size_t(c)].flex_mesh < 0) {
    return true;
  }
  for(const auto& gpu : gpu_cads_) {
    if(gpu.cad_index == c && gpu.flex >= 0) {
      return true;
    }
  }
  return false;
}

std::vector<int> shift::gui::Viewport::CadFlexMeshes() const {
  const Scene& scene = simulation_->get_scene();
  std::vector<int> cad_flex(scene.cads.size(), -1);
  for(const auto& gpu : gpu_cads_) {
    if(gpu.flex >= 0) {
      cad_flex[size_t(gpu.cad_index)] =
        scene.cads[size_t(gpu.cad_index)].flex_mesh;
    }
  }
  return cad_flex;
}

std::vector<shift::gui::SceneInstance>
shift::gui::Viewport::DrawnInstances() const {
  const Scene& scene = simulation_->get_scene();
  std::vector<bool> drawn(scene.cads.size(), false);
  for(size_t c = 0; c < drawn.size(); c++) {
    drawn[c] = is_cad_drawn(static_cast<int>(c));
  }
  return RtInstanceList(scene, drawn);
}

bool shift::gui::Viewport::is_instance_drawn(
  const SceneInstance& instance) const {
  if(!is_body_shown(instance.body_index) ||
     !is_mesh_shown(instance.mesh_index)) {
    return false;
  }
  const Scene& scene = simulation_->get_scene();
  const size_t meshes = scene.meshes.size();
  const size_t m = size_t(instance.mesh_index);
  if(m < meshes) {
    // a flexible body's mesh, unless its CAD is drawn in its place
    return m >= gpu_meshes_.size() || !gpu_meshes_[m].has_cad ||
           is_flex_mesh_surface(instance.body_index);
  }
  // a flexible body's CAD, unless its mesh's surface is, or the meshes
  // drawn on the body are
  return m - meshes >= scene.cads.size() ||
         scene.cads[m - meshes].flex_mesh < 0 ||
         (!is_flex_mesh_surface(instance.body_index) &&
          !is_flex_cad_covered(int(m - meshes), instance.body_index));
}

/* one BVH per mesh in body coordinates, shared by its instances and
concatenated with absolute node and triangle indices, then one per SceneCad
from its triangles (cad_faces: their faces, made global with the face_base
of trims); roots holds the root node of each, faces the face of each
triangle (-1 for a mesh's) */
static void BuildMeshBvhs(
  const shift::gui::Scene& scene,
  const std::vector<std::vector<shift::gui::RtTriangle>>& cad_triangles,
  const std::vector<std::vector<int32_t>>& cad_faces,
  const shift::gui::CadTrimTables& trims,
  std::vector<shift::gui::RtTriangle>& all_triangles,
  std::vector<int32_t>& all_faces, std::vector<shift::gui::BvhNode>& all_nodes,
  std::vector<int>& roots,
  std::vector<shift::gui::RtDeformableTerrain>* deformables = nullptr,
  std::vector<shift::gui::SceneMeshBvh>* prebuilt = nullptr,
  std::vector<std::vector<int>>* lod_roots = nullptr,
  std::vector<shift::gui::RtFlexMesh>* flex_meshes = nullptr,
  const std::vector<int>* cad_flex = nullptr,
  std::vector<shift::gui::RtBendMesh>* bend_meshes = nullptr) {
  int last_node_count = 0;
  auto append = [&](std::vector<shift::gui::RtTriangle>& triangles,
                    std::vector<int32_t>& faces,
                    std::vector<shift::gui::BvhNode> nodes) {
    if(nodes.empty()) {
      // a leaf without triangles that no ray enters, so the root is its own
      shift::gui::BvhNode empty{};
      for(int k = 0; k < 3; k++) {
        empty.box_min[k] = 1e30f;
        empty.box_max[k] = -1e30f;
      }
      nodes.push_back(empty);
    }
    const int node_offset = static_cast<int>(all_nodes.size());
    const int triangle_offset = static_cast<int>(all_triangles.size());
    for(auto& node : nodes) {
      node.right_or_first +=
        node.triangle_count < 0 ? node_offset : triangle_offset;
    }
    roots.push_back(node_offset);
    last_node_count = static_cast<int>(nodes.size());
    all_nodes.insert(all_nodes.end(), nodes.begin(), nodes.end());
    all_triangles.insert(all_triangles.end(), triangles.begin(),
                         triangles.end());
    all_faces.insert(all_faces.end(), faces.begin(), faces.end());
  };
  if(deformables) {
    deformables->clear();
  }
  if(flex_meshes) {
    flex_meshes->clear();
  }
  if(bend_meshes) {
    bend_meshes->clear();
  }
  auto next_motion = [&]() {
    return flex_meshes->empty()
             ? 0
             : flex_meshes->back().motion_base +
                 static_cast<int>(flex_meshes->back().order.size());
  };
  for(size_t m = 0; m < scene.meshes.size(); m++) {
    const auto& mesh = scene.meshes[m];
    const bool deformable =
      deformables && mesh.terrain >= 0 &&
      mesh.terrain < static_cast<int>(scene.terrains.size()) &&
      scene.terrains[mesh.terrain].deformable;
    const bool flex =
      flex_meshes && mesh.deformable && !mesh.indices.empty();
    const bool bend = bend_meshes && mesh.bendable && !mesh.indices.empty();
    // built while the model loaded (Simulation::TakeMeshBvhs), a
    // deformable terrain's and a flexible body's tagged, the terrain's as
    // it was then: ShapeRtTerrain fits it to the terrain as shown
    shift::gui::SceneMeshBvh bvh;
    if(prebuilt && m < prebuilt->size() &&
       (*prebuilt)[m].triangles.size() == mesh.indices.size() / 3 &&
       (!(deformable || flex || bend) || (*prebuilt)[m].faces.empty() ||
        (*prebuilt)[m].faces[0] >= 0)) {
      bvh = std::move((*prebuilt)[m]);
    } else {
      bvh = shift::gui::BuildSceneMeshBvh(mesh, deformable || flex || bend);
    }
    std::vector<shift::gui::RtTriangle>& triangles = bvh.triangles;
    std::vector<int32_t>& faces = bvh.faces;
    const int first_triangle = static_cast<int>(all_triangles.size());
    append(triangles, faces, std::move(bvh.nodes));
    if(deformable) {
      shift::gui::RtDeformableTerrain d;
      d.mesh = static_cast<int>(m);
      d.terrain = mesh.terrain;
      d.first_triangle = first_triangle;
      d.first_node = roots.back();
      d.node_count = last_node_count;
      d.position.assign(faces.size(), 0);
      for(size_t k = 0; k < faces.size(); k++) {
        d.position[size_t(faces[k])] = static_cast<int32_t>(k);
        all_faces[size_t(first_triangle) + k] = -1;
      }
      deformables->push_back(std::move(d));
    }
    if(bend) {
      shift::gui::RtBendMesh b;
      b.mesh = static_cast<int>(m);
      b.first_triangle = first_triangle;
      b.first_node = roots.back();
      b.node_count = last_node_count;
      b.order.assign(faces.begin(), faces.end());
      for(size_t k = 0; k < faces.size(); k++) {
        all_faces[size_t(first_triangle) + k] = -1;
      }
      bend_meshes->push_back(std::move(b));
    }
    if(flex) {
      shift::gui::RtFlexMesh f;
      f.mesh = static_cast<int>(m);
      f.first_triangle = first_triangle;
      f.first_node = roots.back();
      f.node_count = last_node_count;
      f.order.assign(faces.begin(), faces.end());
      f.motion_base = next_motion();
      for(size_t k = 0; k < faces.size(); k++) {
        all_faces[size_t(first_triangle) + k] =
          -2 - (f.motion_base + static_cast<int32_t>(k));
      }
      flex_meshes->push_back(std::move(f));
    }
  }
  for(size_t c = 0; c < scene.cads.size(); c++) {
    std::vector<shift::gui::RtTriangle> triangles;
    std::vector<int32_t> faces;
    if(c < cad_triangles.size() && c < cad_faces.size()) {
      triangles = cad_triangles[c];
      faces = cad_faces[c];
      for(int32_t& f : faces) {
        f = 2 * ((f >> 1) + trims.face_base[c]) + (f & 1);
      }
    }
    // a flexible body's CAD, deformed: where the BVH puts each triangle
    const bool flex = flex_meshes && cad_flex && c < cad_flex->size() &&
                      (*cad_flex)[c] >= 0 && !triangles.empty();
    std::vector<int32_t> global_faces;
    if(flex) {
      global_faces = faces;
      for(size_t i = 0; i < faces.size(); i++) {
        faces[i] = static_cast<int32_t>(i);
      }
    }
    const int first_triangle = static_cast<int>(all_triangles.size());
    std::vector<shift::gui::BvhNode> nodes =
      shift::gui::BuildBvh(triangles, &faces);
    append(triangles, faces, std::move(nodes));
    if(flex) {
      shift::gui::RtFlexMesh f;
      f.mesh = (*cad_flex)[c];
      f.cad = static_cast<int>(c);
      f.first_triangle = first_triangle;
      f.first_node = roots.back();
      f.node_count = last_node_count;
      f.order.assign(faces.begin(), faces.end());
      f.motion_base = next_motion();
      for(size_t k = 0; k < faces.size(); k++) {
        all_faces[size_t(first_triangle) + k] =
          global_faces[size_t(faces[k])];
      }
      flex_meshes->push_back(std::move(f));
    }
  }
  // the bendable meshes' triangles' entries in the motion buffer, after
  // the flexible bodies'
  if(bend_meshes) {
    int motion = flex_meshes ? next_motion() : 0;
    for(auto& b : *bend_meshes) {
      b.motion_base = motion;
      for(size_t k = 0; k < b.order.size(); k++) {
        all_faces[size_t(b.first_triangle) + k] =
          -2 - (motion + static_cast<int32_t>(k));
      }
      motion += static_cast<int>(b.order.size());
    }
  }
  // the levels of detail of each mesh (SceneMesh::lods), after all the
  // others so that roots stays one per mesh and SceneCad: lod_roots holds
  // the root of the mesh and of each of its levels
  if(lod_roots) {
    lod_roots->assign(scene.meshes.size(), {});
    for(size_t m = 0; m < scene.meshes.size(); m++) {
      const auto& mesh = scene.meshes[m];
      (*lod_roots)[m].push_back(roots[m]);
      for(const auto& lod : mesh.lods) {
        shift::gui::SceneMesh level;
        level.vertices = lod.vertices;
        level.indices = lod.indices;
        shift::gui::SceneMeshBvh bvh =
          shift::gui::BuildSceneMeshBvh(level, false);
        append(bvh.triangles, bvh.faces, std::move(bvh.nodes));
        (*lod_roots)[m].push_back(roots.back());
        roots.pop_back();
      }
    }
  }
}

/* the mesh whose material level (as LodLevel) of scene.meshes[mesh] is
drawn with: an impostor's, or the mesh's own */
static const shift::gui::SceneMesh& LodMaterial(const shift::gui::Scene& scene,
                                                int mesh, int level) {
  const shift::gui::SceneMesh& own = scene.meshes[size_t(mesh)];
  if(level > 0 && own.lods[size_t(level - 1)].material >= 0) {
    return scene.meshes[size_t(own.lods[size_t(level - 1)].material)];
  }
  return own;
}

/* the pixels across the screen that the bounding sphere of mesh drawn with
model spans, seen from eye as if it were at the sphere's nearest point;
pixels_per_slope: the pixels across the screen
of a sphere of radius 1 at distance 1 */
static float LodPixels(const shift::gui::SceneMesh& mesh,
                       const ksl_SE3f_t& pose, float scale,
                       const ksl_vec3f_t& eye, float pixels_per_slope,
                       ksl_vec3f_t* world_center = nullptr,
                       float* world_radius = nullptr) {
  ksl_vec3f_t local, center, side, offset;
  ksl_add_vvf(&mesh.bounds_min, &mesh.bounds_max, &local);
  ksl_vec3f_scale(&local, 0.5f * scale);
  ksl_product_dvf(&pose, &local, &center);
  ksl_subtract_vvf(&mesh.bounds_max, &mesh.bounds_min, &side);
  const float radius = 0.5f * ksl_vec3f_l2norm(&side) * scale;
  ksl_subtract_vvf(&center, &eye, &offset);
  const float distance = ksl_vec3f_l2norm(&offset);
  if(world_center) {
    *world_center = center;
  }
  if(world_radius) {
    *world_radius = radius;
  }
  // as seen from the nearest point of the sphere, where its errors are
  // seen largest: a mesh much larger than its errors (the furniture of a
  // road in squares of hundreds of meters) keeps its detail beside the
  // camera; inside the sphere, all of it (CameraEntry in camera_lod.glsl)
  return pixels_per_slope * radius /
         std::max(distance - radius, 1e-3f * radius);
}

/* the center and radius of the bounding sphere of mesh placed by instance,
in its body */
static void PlacedSphere(const shift::gui::SceneMesh& mesh,
                         const shift::gui::SceneInstance& instance,
                         ksl_vec3f_t* center, float* radius) {
  ksl_vec3f_t local, side;
  ksl_add_vvf(&mesh.bounds_min, &mesh.bounds_max, &local);
  ksl_vec3f_scale(&local, 0.5f * instance.scale);
  ksl_product_dvf(&instance.placement, &local, center);
  ksl_subtract_vvf(&mesh.bounds_max, &mesh.bounds_min, &side);
  *radius = 0.5f * ksl_vec3f_l2norm(&side) * instance.scale;
}

void shift::gui::Viewport::PlacedCells(const Scene& scene,
                                       const SceneMesh& mesh,
                                       GpuMesh& gpu) {
  gpu.cells.clear();
  gpu.cell_instances.clear();
  if(gpu.instance_count < kPlacedCellMinimum) {
    return; // few enough to test one by one
  }
  const uint32_t first = gpu.first_instance;
  const int body = scene.instances[first].body_index;
  for(uint32_t i = first; i < first + gpu.instance_count; i++) {
    if(!scene.instances[i].is_placed() ||
       scene.instances[i].body_index != body) {
      return; // a body's own mesh: drawn wherever the body is
    }
  }
  // squares of a quarter of the draw distance, so that those in view
  // cover little more than the disk drawn
  const float side =
    mesh.draw_distance > 0.f
      ? std::clamp(0.25f * mesh.draw_distance, kPlacedCellMinimumSide,
                   kPlacedCellMaximumSide)
      : kPlacedCellMaximumSide;
  struct Item {
    int64_t key;
    uint32_t index;
    ksl_vec3f_t center;
    float radius;
  };
  std::vector<Item> placed(gpu.instance_count);
  for(uint32_t k = 0; k < gpu.instance_count; k++) {
    Item& p = placed[k];
    p.index = first + k;
    PlacedSphere(mesh, scene.instances[p.index], &p.center, &p.radius);
    const int64_t cx = int64_t(std::floor(p.center.x / side));
    const int64_t cy = int64_t(std::floor(p.center.y / side));
    p.key = (cx << 32) ^ (cy & 0xffffffff);
  }
  std::sort(placed.begin(), placed.end(),
            [](const Item& a, const Item& b) { return a.key < b.key; });
  gpu.cell_instances.resize(placed.size());
  for(size_t k = 0; k < placed.size();) {
    size_t end = k;
    ksl_vec3f_t low = placed[k].center, high = placed[k].center;
    while(end < placed.size() && placed[end].key == placed[k].key) {
      for(int c = 0; c < 3; c++) {
        low.at[c] = std::min(low.at[c],
                             placed[end].center.at[c] - placed[end].radius);
        high.at[c] = std::max(high.at[c],
                              placed[end].center.at[c] + placed[end].radius);
      }
      gpu.cell_instances[end] = placed[end].index;
      end++;
    }
    GpuMesh::Cell cell;
    ksl_add_vvf(&low, &high, &cell.center);
    ksl_vec3f_scale(&cell.center, 0.5f);
    ksl_vec3f_t half;
    ksl_subtract_vvf(&high, &low, &half);
    cell.radius = 0.5f * ksl_vec3f_l2norm(&half);
    cell.first = uint32_t(k);
    cell.count = uint32_t(end - k);
    gpu.cells.push_back(cell);
    k = end;
  }
}

/* the coarsest level of detail of mesh (0 the mesh itself, k
SceneMeshLod k - 1) made for as few pixels as it spans, with its errors
allowed to span looseness times the pixels they were made for
(SceneMeshLod::kPixelError); 0 keeps the mesh */
static int LodLevel(const shift::gui::SceneMesh& mesh, float pixels,
                    float looseness) {
  int level = 0;
  for(size_t k = 0; k < mesh.lods.size(); k++) {
    if(pixels < looseness * mesh.lods[k].max_pixels) {
      level = int(k) + 1;
    }
  }
  return level;
}

/* distance along the ray o + t d to the box, if it is hit before t_max */
static bool RayHitsBox(const ksl_vec3f_t& o, const ksl_vec3f_t& inverse_d,
                       const float box_min[3], const float box_max[3],
                       float t_max) {
  float t_near = 0.f, t_far = t_max;
  for(int k = 0; k < 3; k++) {
    float t0 = (box_min[k] - o.at[k]) * inverse_d.at[k];
    float t1 = (box_max[k] - o.at[k]) * inverse_d.at[k];
    if(t0 > t1) {
      std::swap(t0, t1);
    }
    t_near = std::max(t_near, t0);
    t_far = std::min(t_far, t1);
  }
  return t_near <= t_far;
}

/* Moller-Trumbore: the distance t along the ray o + t d to the triangle, if
it is hit at 0 < t < t_max */
static bool RayHitsTriangle(const ksl_vec3f_t& o, const ksl_vec3f_t& d,
                            const shift::gui::RtTriangle& triangle, float t_max,
                            float& t, float& b1_out, float& b2_out) {
  const ksl_vec3f_t v0 =
    ksl_vec3f(triangle.v0[0], triangle.v0[1], triangle.v0[2]);
  const ksl_vec3f_t v1 =
    ksl_vec3f(triangle.v1[0], triangle.v1[1], triangle.v1[2]);
  const ksl_vec3f_t v2 =
    ksl_vec3f(triangle.v2[0], triangle.v2[1], triangle.v2[2]);
  ksl_vec3f_t e1, e2, p, s, q;
  ksl_subtract_vvf(&v1, &v0, &e1);
  ksl_subtract_vvf(&v2, &v0, &e2);
  ksl_cross_vvf(&d, &e2, &p);
  const float det = ksl_dot_vvf(&e1, &p);
  if(std::fabs(det) < 1e-12f) {
    return false;
  }
  const float inverse_det = 1.f / det;
  ksl_subtract_vvf(&o, &v0, &s);
  const float b1 = ksl_dot_vvf(&s, &p) * inverse_det;
  if(b1 < 0.f || b1 > 1.f) {
    return false;
  }
  ksl_cross_vvf(&s, &e1, &q);
  const float b2 = ksl_dot_vvf(&d, &q) * inverse_det;
  if(b2 < 0.f || b1 + b2 > 1.f) {
    return false;
  }
  const float hit = ksl_dot_vvf(&e2, &q) * inverse_det;
  if(hit <= 0.f || hit >= t_max) {
    return false;
  }
  t = hit;
  b1_out = b1;
  b2_out = b2;
  return true;
}

void shift::gui::Viewport::UploadParticleUpdates(
  QRhiResourceUpdateBatch* batch, bool all) {
  simulation_->TakeParticleUpdates(particle_updates_, all);
  if(wave_clear_ && wave_buffer_) {
    const std::vector<float> zeros(wave_buffer_->size() / sizeof(float), 0.f);
    batch->uploadStaticBuffer(wave_buffer_.get(), 0, wave_buffer_->size(),
                              zeros.data());
    wave_clear_ = false;
  }
  for(const auto& update : particle_updates_) {
    for(auto& gpu : gpu_particles_) {
      if(gpu.particles_index != update.particles) {
        continue;
      }
      const quint32 bytes = quint32(update.centers.size() * sizeof(float));
      gpu.count = quint32(update.centers.size() / 4);
      if(bytes == 0) {
        continue;
      }
      if(!gpu.centers || gpu.centers->size() < bytes) {
        // read by the pass that builds a liquid's field too
        gpu.centers.reset(rhi_->newBuffer(
          QRhiBuffer::Static,
          QRhiBuffer::VertexBuffer | QRhiBuffer::StorageBuffer, bytes));
        gpu.centers->create();
      }
      if(gpu.liquid) {
        // the free surface the drone flies over
        const Scene& liquid_scene = simulation_->get_scene();
        if(gpu.particles_index >= 0 &&
           gpu.particles_index < int(liquid_scene.particles.size())) {
          const SceneParticles& liquid =
            liquid_scene.particles[size_t(gpu.particles_index)];
          LiquidSurface* surface = nullptr;
          for(LiquidSurface& s : liquid_surfaces_) {
            if(s.particles == gpu.particles_index) {
              surface = &s;
            }
          }
          if(!surface) {
            liquid_surfaces_.emplace_back();
            surface = &liquid_surfaces_.back();
            surface->particles = gpu.particles_index;
          }
          BuildLiquidSurface(update.centers, liquid.radius,
                             liquid.bounded ? liquid.domain : nullptr,
                             *surface, drone_distances_.water_cell,
                             drone_distances_.water_particles);
        }
        ksl_vec3f_t lo = ksl_vec3f(1e30f, 1e30f, 1e30f);
        ksl_vec3f_t hi = ksl_vec3f(-1e30f, -1e30f, -1e30f);
        // of the particles in the liquid's domain: those out of it are
        // lost, and outside the field's grid add nothing to it
        const Scene& scene = simulation_->get_scene();
        const SceneParticles* bounds =
          gpu.particles_index >= 0 &&
              gpu.particles_index < int(scene.particles.size()) &&
              scene.particles[size_t(gpu.particles_index)].bounded
            ? &scene.particles[size_t(gpu.particles_index)]
            : nullptr;
        for(size_t k = 0; k + 3 < update.centers.size(); k += 4) {
          const float* p = &update.centers[k];
          if(bounds && !(p[0] >= bounds->domain[0] &&
                         p[0] <= bounds->domain[1] &&
                         p[1] >= bounds->domain[2] &&
                         p[1] <= bounds->domain[3] &&
                         p[2] <= bounds->domain[4])) {
            continue;
          }
          for(int c = 0; c < 3; c++) {
            lo.at[c] = std::min(lo.at[c], update.centers[k + size_t(c)]);
            hi.at[c] = std::max(hi.at[c], update.centers[k + size_t(c)]);
          }
        }
        gpu.box_min = lo;
        gpu.box_max = hi;
        liquid_dirty_ = true;
      }
      batch->uploadStaticBuffer(gpu.centers.get(), 0, bytes,
                                update.centers.data());
      if(gpu.liquid && wave_buffer_ && wave_cells_ > 0 &&
         update.waves.size() == wave_cells_) {
        float peak = 0.f;
        for(float e : update.waves) {
          peak = std::max(peak, std::fabs(e));
        }
        wave_peak_ = peak;
        batch->uploadStaticBuffer(wave_buffer_.get(), 0,
                                  quint32(wave_cells_ * sizeof(float)),
                                  update.waves.data());
      }
      const quint32 boundary_bytes =
        quint32(update.boundary.size() * sizeof(float));
      gpu.boundary_count = quint32(update.boundary.size() / 4);
      if(boundary_bytes == 0) {
        continue;
      }
      if(!gpu.boundary || gpu.boundary->size() < boundary_bytes) {
        gpu.boundary.reset(rhi_->newBuffer(
          QRhiBuffer::Static, QRhiBuffer::StorageBuffer, boundary_bytes));
        gpu.boundary->create();
      }
      batch->uploadStaticBuffer(gpu.boundary.get(), 0, boundary_bytes,
                                update.boundary.data());
    }
  }
}

void shift::gui::Viewport::UploadFlexUpdates(QRhiResourceUpdateBatch* batch,
                                             bool all) {
  simulation_->TakeFlexUpdates(flex_updates_, all);
  const Scene& scene = simulation_->get_scene();
  for(const auto& update : flex_updates_) {
    if(update.mesh < 0 || update.mesh >= static_cast<int>(gpu_meshes_.size()) ||
       update.mesh >= static_cast<int>(scene.meshes.size())) {
      continue;
    }
    GpuMesh& gpu = gpu_meshes_[update.mesh];
    const SceneMesh& mesh = scene.meshes[update.mesh];
    if(update.coefficients.size() != mesh.flex_columns) {
      continue;
    }
    gpu.flex_shown = update;
    gpu.flex_shown.peak_samples.clear(); // folded in below
    gpu.pick_stale = true;
    if(gpu.flex >= 0 && flex_gpu_) {
      flex_gpu_->Update(gpu.flex, mesh, update, batch);
      if(flex_gpu_->is_ray_traced(gpu.flex) || gpu.has_cad) {
        rt_boxes_changed_ = true; // the instance's box
        rt_frame_ = 0;
      }
      continue;
    }
    gpu.stress_maximum =
      DeformFlexMesh(mesh, update, flex_vertices_, &gpu.peak);
    const quint32 bytes = quint32(flex_vertices_.size() * sizeof(Vertex));
    if(gpu.vertices && bytes == gpu.vertices->size()) {
      batch->uploadStaticBuffer(gpu.vertices.get(), 0, bytes,
                                flex_vertices_.data());
    }
  }
}

void shift::gui::Viewport::UploadBendUpdates(QRhiResourceUpdateBatch* batch,
                                             bool all) {
  simulation_->TakeBendUpdates(bend_updates_, all);
  const Scene& scene = simulation_->get_scene();
  // the meshes that moved in the frame before and not in this one: no
  // motion now
  std::set<int> moved_before;
  moved_before.swap(bend_moved_);
  for(const auto& update : bend_updates_) {
    moved_before.erase(update.mesh);
  }
  if(rt_triangle_motion_buffer_) {
    for(const auto& bend : rt_bend_meshes_) {
      if(!moved_before.count(bend.mesh)) {
        continue;
      }
      bend_motion_.assign(12 * bend.order.size(), 0.f);
      batch->uploadStaticBuffer(
        rt_triangle_motion_buffer_.get(),
        quint32(size_t(bend.motion_base) * 12 * sizeof(float)),
        quint32(bend_motion_.size() * sizeof(float)), bend_motion_.data());
      rt_frame_ = 0;
    }
  }
  for(const auto& update : bend_updates_) {
    if(update.mesh < 0 || size_t(update.mesh) >= gpu_meshes_.size() ||
       size_t(update.mesh) >= scene.meshes.size()) {
      continue;
    }
    GpuMesh& gpu = gpu_meshes_[size_t(update.mesh)];
    const quint32 bytes = quint32(update.vertices.size() * sizeof(Vertex));
    if(gpu.vertices && bytes == gpu.vertices->size()) {
      batch->uploadStaticBuffer(gpu.vertices.get(), 0, bytes,
                                update.vertices.data());
    }
    if(!ray_tracing_supported_ || !rt_triangle_buffer_ || !rt_node_buffer_) {
      continue;
    }
    const SceneMesh& mesh = scene.meshes[size_t(update.mesh)];
    for(const auto& bend : rt_bend_meshes_) {
      if(bend.mesh != update.mesh ||
         size_t(bend.first_triangle) + bend.order.size() >
           pick_triangles_.size()) {
        continue;
      }
      // its triangles bent, positions and normals (the texture coordinates
      // stay in the spare components), and the motion of their vertices
      // since they were last written, for the denoiser's reprojection
      bend_motion_.assign(12 * bend.order.size(), 0.f);
      for(size_t k = 0; k < bend.order.size(); k++) {
        RtTriangle& triangle =
          pick_triangles_[size_t(bend.first_triangle) + k];
        float* positions[3] = {triangle.v0, triangle.v1, triangle.v2};
        float* normals[3] = {triangle.n0, triangle.n1, triangle.n2};
        for(int j = 0; j < 3; j++) {
          const Vertex& v =
            update.vertices[mesh.indices[3 * size_t(bend.order[k]) +
                                         size_t(j)]];
          for(int c = 0; c < 3; c++) {
            bend_motion_[12 * k + 4 * size_t(j) + size_t(c)] =
              v.position[c] - positions[j][c];
          }
          std::copy(v.position, v.position + 3, positions[j]);
          std::copy(v.normal, v.normal + 3, normals[j]);
        }
      }
      if(rt_triangle_motion_buffer_) {
        batch->uploadStaticBuffer(
          rt_triangle_motion_buffer_.get(),
          quint32(size_t(bend.motion_base) * 12 * sizeof(float)),
          quint32(bend_motion_.size() * sizeof(float)), bend_motion_.data());
        bend_moved_.insert(bend.mesh);
      }
      RefitBvh(pick_triangles_, pick_nodes_, bend.first_node, bend.node_count);
      batch->uploadStaticBuffer(
        rt_triangle_buffer_.get(),
        quint32(size_t(bend.first_triangle) * sizeof(RtTriangle)),
        quint32(bend.order.size() * sizeof(RtTriangle)),
        pick_triangles_.data() + bend.first_triangle);
      batch->uploadStaticBuffer(
        rt_node_buffer_.get(),
        quint32(size_t(bend.first_node) * sizeof(BvhNode)),
        quint32(size_t(bend.node_count) * sizeof(BvhNode)),
        pick_nodes_.data() + bend.first_node);
      if(hardware_scene_) {
        hardware_->RebuildMesh(pick_triangles_, pick_nodes_, bend.first_node);
      }
      rt_boxes_changed_ = true; // the instance's box
      rt_frame_ = 0;
    }
  }
}

void shift::gui::Viewport::UploadTerrainUpdates(
  QRhiResourceUpdateBatch* batch) {
  simulation_->TakeTerrainUpdates(terrain_updates_);
  if(rt_terrain_smooth_ != smooth_terrain_) {
    // the ray tracer's terrains all over, on the other surface
    rt_terrain_smooth_ = smooth_terrain_;
    for(const auto& terrain : rt_terrains_) {
      const SceneTerrain& t = simulation_->get_scene().terrains[terrain.terrain];
      TerrainUpdate all;
      all.terrain = terrain.terrain;
      all.width = t.width;
      all.height = t.height;
      terrain_updates_.push_back(std::move(all)); // z unused: no texture
    }
  }
  for(const auto& update : terrain_updates_) {
    for(auto& gpu : gpu_terrains_) {
      if(gpu.terrain_index != update.terrain || update.z.empty() ||
         simulation_->get_scene().terrains[size_t(gpu.terrain_index)]
             .tile_size > 0) {
        continue; // a deformable terrain is never sparse
      }
      QRhiTextureSubresourceUploadDescription points(
        update.z.data(), quint32(update.z.size() * sizeof(float)));
      points.setDestinationTopLeft(QPoint(update.x, update.y));
      points.setSourceSize(QSize(update.width, update.height));
      batch->uploadTexture(gpu.control_points.get(),
                           QRhiTextureUploadEntry(0, 0, points));
    }
    // the ray tracer's triangles: the cells around the control points
    // changed, whose vertex normals change too
    if(!ray_tracing_supported_ || !rt_triangle_buffer_ ||
       !rt_node_buffer_) {
      continue;
    }
    for(const auto& terrain : rt_terrains_) {
      if(terrain.terrain != update.terrain) {
        continue;
      }
      int lo = INT32_MAX, hi = -1;
      ShapeRtTerrain(terrain, update.x - 2, update.y - 2,
                     update.x + update.width, update.y + update.height,
                     pick_triangles_, pick_nodes_, lo, hi);
      if(hi < lo) {
        continue;
      }
      const size_t first = size_t(terrain.first_triangle + lo);
      batch->uploadStaticBuffer(
        rt_triangle_buffer_.get(), quint32(first * sizeof(RtTriangle)),
        quint32(size_t(hi - lo + 1) * sizeof(RtTriangle)),
        pick_triangles_.data() + first);
      batch->uploadStaticBuffer(
        rt_node_buffer_.get(),
        quint32(size_t(terrain.first_node) * sizeof(BvhNode)),
        quint32(size_t(terrain.node_count) * sizeof(BvhNode)),
        pick_nodes_.data() + terrain.first_node);
      if(hardware_scene_) {
        hardware_->RebuildMesh(pick_triangles_, pick_nodes_,
                               terrain.first_node);
      }
      rt_boxes_changed_ = true; // the terrain's box
      rt_frame_ = 0;
    }
  }
}

void shift::gui::Viewport::ShapeRtTerrain(
  const RtDeformableTerrain& d, int i0, int j0, int i1, int j1,
  std::vector<RtTriangle>& triangles, std::vector<BvhNode>& nodes, int& lo,
  int& hi) const {
  const SceneTerrain& t = simulation_->get_scene().terrains[d.terrain];
  const int width = t.width, height = t.height;
  const int s = std::max(t.mesh_subdivisions, 1);
  const int squares_x = s * (width - 1);
  if(width < 2 || height < 2 ||
     d.position.size() != size_t(2 * squares_x * s * (height - 1))) {
    return;
  }
  i0 = std::max(i0, 0);
  j0 = std::max(j0, 0);
  i1 = std::min(i1, width - 2);
  j1 = std::min(j1, height - 2);
  if(i1 < i0 || j1 < j0) {
    return;
  }
  const bool smooth = smooth_terrain_;
  // control points beyond the map: those of its edge, as the shaders take
  // them (terrain_common.glsl, ControlZ without the B-spline)
  auto z = [&](int i, int j) {
    return t.z[size_t(std::clamp(j, 0, height - 1)) * size_t(width) +
               size_t(std::clamp(i, 0, width - 1))];
  };
  // the surface at control point coordinates (i + a, j + b) of cell (i, j),
  // a and b in [0, 1]: z and its slopes per control point spacing
  auto surface = [&](int i, int j, float a, float b, float& z_a, float& z_b) {
    if(!smooth) {
      const float z00 = z(i, j), z10 = z(i + 1, j);
      const float z01 = z(i, j + 1), z11 = z(i + 1, j + 1);
      z_a = (z10 - z00) * (1.f - b) + (z11 - z01) * b;
      z_b = (z01 - z00) * (1.f - a) + (z11 - z10) * a;
      return (z00 * (1.f - a) + z10 * a) * (1.f - b) +
             (z01 * (1.f - a) + z11 * a) * b;
    }
    // Catmull-Rom, as CatmullRomBasis in terrain_common.glsl
    auto basis = [](float x, float w[4], float dw[4]) {
      const float x2 = x * x, x3 = x2 * x;
      w[0] = 0.5f * (-x + 2.f * x2 - x3);
      w[1] = 0.5f * (2.f - 5.f * x2 + 3.f * x3);
      w[2] = 0.5f * (x + 4.f * x2 - 3.f * x3);
      w[3] = 0.5f * (-x2 + x3);
      dw[0] = 0.5f * (-1.f + 4.f * x - 3.f * x2);
      dw[1] = 0.5f * (-10.f * x + 9.f * x2);
      dw[2] = 0.5f * (1.f + 8.f * x - 9.f * x2);
      dw[3] = 0.5f * (-2.f * x + 3.f * x2);
    };
    float wa[4], dwa[4], wb[4], dwb[4];
    basis(a, wa, dwa);
    basis(b, wb, dwb);
    float value = 0.f;
    z_a = z_b = 0.f;
    for(int q = 0; q < 4; q++) {
      for(int p = 0; p < 4; p++) {
        const float c = z(i - 1 + p, j - 1 + q);
        value += wa[p] * wb[q] * c;
        z_a += dwa[p] * wb[q] * c;
        z_b += wa[p] * dwb[q] * c;
      }
    }
    return value;
  };
  // the vertex at control point coordinates (i + a, j + b)
  auto vertex = [&](int i, int j, float a, float b, float* position,
                    float* normal) {
    float z_a, z_b;
    const float h = surface(i, j, a, b, z_a, z_b);
    const ksl_vec3f_t local = ksl_vec3f(t.x_scale * (float(i) + a),
                                        t.y_scale * (float(j) + b), h);
    ksl_vec3f_t world;
    ksl_product_dvf(&t.pose, &local, &world);
    float z_x = z_a / t.x_scale, z_y = z_b / t.y_scale;
    if(!smooth) {
      // facets would show each cell: the normals of the central differences
      // of the control points, interpolated
      auto central = [&](int ci, int cj, float& nx, float& ny) {
        const int il = std::max(ci - 1, 0), ir = std::min(ci + 1, width - 1);
        const int jl = std::max(cj - 1, 0), jr = std::min(cj + 1, height - 1);
        nx = (z(ir, cj) - z(il, cj)) / (t.x_scale * float(ir - il));
        ny = (z(ci, jr) - z(ci, jl)) / (t.y_scale * float(jr - jl));
      };
      float x00, y00, x10, y10, x01, y01, x11, y11;
      central(i, j, x00, y00);
      central(std::min(i + 1, width - 1), j, x10, y10);
      central(i, std::min(j + 1, height - 1), x01, y01);
      central(std::min(i + 1, width - 1), std::min(j + 1, height - 1), x11,
              y11);
      z_x = (x00 * (1.f - a) + x10 * a) * (1.f - b) +
            (x01 * (1.f - a) + x11 * a) * b;
      z_y = (y00 * (1.f - a) + y10 * a) * (1.f - b) +
            (y01 * (1.f - a) + y11 * a) * b;
    }
    const float length = std::sqrt(z_x * z_x + z_y * z_y + 1.f);
    const ksl_vec3f_t n = ksl_vec3f(z_x / length, z_y / length, -1.f / length);
    ksl_vec3f_t world_normal;
    ksl_product_drvf(&t.pose.R, &n, &world_normal);
    for(int c = 0; c < 3; c++) {
      position[c] = world.at[c];
      normal[c] = world_normal.at[c];
    }
  };
  const float step = 1.f / float(s);
  for(int j = j0; j <= j1; j++) {
    for(int i = i0; i <= i1; i++) {
      for(int v = 0; v < s; v++) {
        for(int u = 0; u < s; u++) {
          const int square = (j * s + v) * squares_x + i * s + u;
          // a, b, e and a, e, c as AddTerrain (simulation.cc) made them, in
          // fractions of the cell
          const float a0 = step * float(u), a1 = step * float(u + 1);
          const float b0 = step * float(v), b1 = step * float(v + 1);
          const float corners[2][3][2] = {{{a0, b0}, {a1, b0}, {a1, b1}},
                                          {{a0, b0}, {a1, b1}, {a0, b1}}};
          for(int half = 0; half < 2; half++) {
            const int k = d.position[size_t(2 * square + half)];
            RtTriangle& triangle = triangles[size_t(d.first_triangle + k)];
            float* positions[3] = {triangle.v0, triangle.v1, triangle.v2};
            float* normals[3] = {triangle.n0, triangle.n1, triangle.n2};
            for(int c = 0; c < 3; c++) {
              vertex(i, j, corners[half][c][0], corners[half][c][1],
                     positions[c], normals[c]);
            }
            lo = std::min(lo, k);
            hi = std::max(hi, k);
          }
        }
      }
    }
  }
  // refit: in depth first order a node's children come after it
  for(int n = d.first_node + d.node_count - 1; n >= d.first_node; n--) {
    BvhNode& node = nodes[size_t(n)];
    float box_min[3] = {1e30f, 1e30f, 1e30f};
    float box_max[3] = {-1e30f, -1e30f, -1e30f};
    auto grow = [&](const float* p) {
      for(int a = 0; a < 3; a++) {
        box_min[a] = std::min(box_min[a], p[a]);
        box_max[a] = std::max(box_max[a], p[a]);
      }
    };
    if(node.triangle_count >= 0) {
      for(int k = 0; k < node.triangle_count; k++) {
        const RtTriangle& triangle =
          triangles[size_t(node.right_or_first + k)];
        grow(triangle.v0);
        grow(triangle.v1);
        grow(triangle.v2);
      }
    } else {
      for(const BvhNode* child :
          {&nodes[size_t(n + 1)], &nodes[size_t(node.right_or_first)]}) {
        grow(child->box_min);
        grow(child->box_max);
      }
    }
    if(node.triangle_count != 0 || n != d.first_node) {
      std::copy(box_min, box_min + 3, node.box_min);
      std::copy(box_max, box_max + 3, node.box_max);
    }
  }
}

void shift::gui::Viewport::UploadScene(QRhiResourceUpdateBatch* batch) {
  scene_dirty_ = false;
  if(hardware_) {
    hardware_->ReleaseMeshes();
  }
  hardware_scene_ = false;
  rt_terrains_.clear();
  rt_bend_meshes_.clear();
  flex_gpu_.reset();
  gpu_meshes_.clear();
  rt_triangles_.clear();
  rt_triangle_faces_.clear();
  rt_nodes_.clear();
  rt_roots_.clear();
  rt_lod_roots_.clear();
  rt_instance_list_.clear();
  pick_triangles_.clear();
  pick_triangle_faces_.clear();
  pick_nodes_.clear();
  pick_roots_.clear();
  pick_cad_trims_ = CadTrimTables();
  pick_flex_.clear();
  pick_built_ = false;
  if(!simulation_) {
    return;
  }
  const Scene& scene = simulation_->get_scene();

  const bool compute = rhi_->isFeatureSupported(QRhi::Compute);
  flex_gpu_ = std::make_unique<FlexGpu>(rhi_.get());
  flex_gpu_->set_pipeline_creator(
    [this](QRhiComputePipeline* pipeline) { return CreatePipeline(pipeline); });
  for(const auto& mesh : scene.meshes) {
    GpuMesh gpu;
    const quint32 vertex_bytes = quint32(mesh.vertices.size() * sizeof(Vertex));
    const quint32 index_bytes = quint32(mesh.indices.size() * sizeof(uint32_t));
    // a deformable mesh's vertices are written again as it deforms, by the
    // compute shaders where the device has them, which read its indices
    const bool on_gpu = mesh.deformable && compute && !mesh.vertices.empty();
    QRhiBuffer::UsageFlags vertex_usage = QRhiBuffer::VertexBuffer;
    QRhiBuffer::UsageFlags index_usage = QRhiBuffer::IndexBuffer;
    if(on_gpu) {
      vertex_usage |= QRhiBuffer::StorageBuffer;
      index_usage |= QRhiBuffer::StorageBuffer;
    }
    gpu.vertices.reset(rhi_->newBuffer(
      mesh.deformable || mesh.bendable ? QRhiBuffer::Static
                                       : QRhiBuffer::Immutable,
      vertex_usage, vertex_bytes));
    gpu.vertices->create();
    gpu.indices.reset(
      rhi_->newBuffer(QRhiBuffer::Immutable, index_usage, index_bytes));
    gpu.indices->create();
    batch->uploadStaticBuffer(gpu.vertices.get(), mesh.vertices.data());
    batch->uploadStaticBuffer(gpu.indices.get(), mesh.indices.data());
    gpu.index_count = quint32(mesh.indices.size());
    if(on_gpu) {
      gpu.flex =
        flex_gpu_->Add(mesh, gpu.vertices.get(), gpu.indices.get(), batch);
    }
    if(!mesh.edge_indices.empty()) {
      gpu.edge_indices.reset(rhi_->newBuffer(
        QRhiBuffer::Immutable, QRhiBuffer::IndexBuffer,
        quint32(mesh.edge_indices.size() * sizeof(uint32_t))));
      gpu.edge_indices->create();
      batch->uploadStaticBuffer(gpu.edge_indices.get(),
                                mesh.edge_indices.data());
      gpu.edge_index_count = quint32(mesh.edge_indices.size());
    }
    if(!mesh.constrained_vertices.empty()) {
      gpu.point_indices.reset(rhi_->newBuffer(
        QRhiBuffer::Immutable, QRhiBuffer::IndexBuffer,
        quint32(mesh.constrained_vertices.size() * sizeof(uint32_t))));
      gpu.point_indices->create();
      batch->uploadStaticBuffer(gpu.point_indices.get(),
                                mesh.constrained_vertices.data());
      gpu.point_index_count = quint32(mesh.constrained_vertices.size());
    }
    if(!mesh.spider_indices.empty()) {
      gpu.spider_indices.reset(rhi_->newBuffer(
        QRhiBuffer::Immutable, QRhiBuffer::IndexBuffer,
        quint32(mesh.spider_indices.size() * sizeof(uint32_t))));
      gpu.spider_indices->create();
      batch->uploadStaticBuffer(gpu.spider_indices.get(),
                                mesh.spider_indices.data());
      gpu.spider_index_count = quint32(mesh.spider_indices.size());
    }
    for(const SceneMeshLod& lod : mesh.lods) {
      GpuMesh::Lod gpu_lod;
      gpu_lod.vertices.reset(rhi_->newBuffer(
        QRhiBuffer::Immutable, QRhiBuffer::VertexBuffer,
        quint32(lod.vertices.size() * sizeof(Vertex))));
      gpu_lod.vertices->create();
      gpu_lod.indices.reset(rhi_->newBuffer(
        QRhiBuffer::Immutable, QRhiBuffer::IndexBuffer,
        quint32(lod.indices.size() * sizeof(uint32_t))));
      gpu_lod.indices->create();
      batch->uploadStaticBuffer(gpu_lod.vertices.get(), lod.vertices.data());
      batch->uploadStaticBuffer(gpu_lod.indices.get(), lod.indices.data());
      gpu_lod.index_count = quint32(lod.indices.size());
      gpu.lods.push_back(std::move(gpu_lod));
    }
    gpu.level_first.assign(mesh.lods.size() + 1, 0);
    gpu.level_count.assign(mesh.lods.size() + 1, 0);
    gpu.level_solid.assign(mesh.lods.size() + 1, 0);
    gpu_meshes_.push_back(std::move(gpu));
  }
  // the instances of a mesh are contiguous (Scene::instances)
  for(size_t i = 0; i < scene.instances.size(); i++) {
    GpuMesh& gpu = gpu_meshes_[scene.instances[i].mesh_index];
    if(gpu.instance_count == 0) {
      gpu.first_instance = quint32(i);
    }
    gpu.instance_count++;
    gpu.particles = scene.instances[i].body_index >= scene.body_count;
  }
  for(size_t m = 0; m < gpu_meshes_.size(); m++) {
    PlacedCells(scene, scene.meshes[m], gpu_meshes_[m]);
  }

  // the particles of the SPH soils, uploaded with the updates
  gpu_particles_.clear();
  liquid_surfaces_.clear();
  gpu_particles_reset_ = true;
  bool any_liquid = false;
  for(size_t p = 0; p < scene.particles.size(); p++) {
    GpuParticles gpu;
    gpu.particles_index = static_cast<int>(p);
    gpu.liquid = scene.particles[p].liquid;
    any_liquid = any_liquid || gpu.liquid;
    gpu_particles_.push_back(std::move(gpu));
  }
  liquid_dirty_ = true;
  CreateWaveBuffer();
  if(ray_tracing_supported_) {
    CreateLiquidBuffers(any_liquid);
  }

  // terrain control points, read exactly by the tessellation shaders
  gpu_terrains_.clear();
  if(tessellation_supported_) {
    const int texture_size_max = rhi_->resourceLimit(QRhi::TextureSizeMax);
    for(size_t t = 0; t < scene.terrains.size(); t++) {
      const SceneTerrain& terrain = scene.terrains[t];
      GpuTerrain gpu;
      gpu.terrain_index = static_cast<int>(t);
      std::vector<int32_t> tiles(4, 0); // TerrainTiles
      if(terrain.tile_size > 0) {
        // the tiles side by side, row tiles a row, and the patches with
        // the surface whole under them
        const int size = terrain.tile_size;
        const int count = int(terrain.z.size() / (size_t(size) * size));
        const int row = std::max(
          1, int(std::ceil(std::sqrt(double(std::max(count, 1))))));
        const int rows = std::max(1, (count + row - 1) / row);
        if(row * size > texture_size_max || rows * size > texture_size_max) {
          qWarning("A terrain has more tiles (%d) than fit in a texture of "
                   "%d a side; drawn without tessellation",
                   count, texture_size_max);
          continue;
        }
        gpu.control_points.reset(rhi_->newTexture(
          QRhiTexture::R32F, QSize(row * size, rows * size)));
        gpu.control_points->create();
        QRhiTextureUploadDescription upload;
        std::vector<QRhiTextureUploadEntry> entries;
        for(int k = 0; k < count; k++) {
          QRhiTextureSubresourceUploadDescription points(
            terrain.z.data() + size_t(k) * size * size,
            quint32(size_t(size) * size * sizeof(float)));
          points.setDestinationTopLeft(QPoint((k % row) * size, (k / row) * size));
          points.setSourceSize(QSize(size, size));
          entries.emplace_back(0, 0, points);
        }
        upload.setEntries(entries.begin(), entries.end());
        batch->uploadTexture(gpu.control_points.get(), upload);
        gpu.atlas_row = row;
        // where it has a surface, from which each view's patches are chosen
        gpu.tree.Build(terrain);
        // the header and the tables of the levels; room after them for the
        // patches of a view, each two ints, written for each view
        tiles = {int32_t(terrain.tile_table.size()), 0, 0, row};
        tiles.insert(tiles.end(), terrain.tile_table.begin(),
                     terrain.tile_table.end());
        gpu.table_size = int(tiles.size());
        tiles.resize(tiles.size() + 2 * size_t(kTerrainMaximumPatches), 0);
        gpu.patch_count = 0;
      } else {
        gpu.control_points.reset(rhi_->newTexture(
          QRhiTexture::R32F, QSize(terrain.width, terrain.height)));
        gpu.control_points->create();
        QRhiTextureSubresourceUploadDescription points(
          terrain.z.data(), quint32(terrain.z.size() * sizeof(float)));
        batch->uploadTexture(gpu.control_points.get(),
                             QRhiTextureUploadEntry(0, 0, points));
        gpu.patches_x = std::max(
          1, (terrain.width - 1 + kTerrainPatchCells - 1) / kTerrainPatchCells);
        gpu.patches_y = std::max(
          1, (terrain.height - 1 + kTerrainPatchCells - 1) / kTerrainPatchCells);
        gpu.patch_count = gpu.patches_x * gpu.patches_y;
      }
      // a sparse terrain's patches are written for each view
      gpu.tiles.reset(rhi_->newBuffer(terrain.tile_size > 0
                                        ? QRhiBuffer::Static
                                        : QRhiBuffer::Immutable,
                                      QRhiBuffer::StorageBuffer,
                                      quint32(tiles.size() * sizeof(int32_t))));
      gpu.tiles->create();
      batch->uploadStaticBuffer(gpu.tiles.get(), tiles.data());
      gpu.uniforms.reset(rhi_->newBuffer(QRhiBuffer::Dynamic,
                                         QRhiBuffer::UniformBuffer,
                                         sizeof(TerrainUniforms)));
      gpu.uniforms->create();
      gpu_terrains_.push_back(std::move(gpu));
    }
  }

  // CAD geometry, evaluated by the tessellation shaders
  gpu_cads_.clear();
  cad_rigid_grids_.reset();
  if(tessellation_supported_) {
    auto storage = [&](const void* data, size_t bytes) {
      // a buffer may not be empty: at least one record of 16 bytes
      std::unique_ptr<QRhiBuffer> b(
        rhi_->newBuffer(QRhiBuffer::Immutable, QRhiBuffer::StorageBuffer,
                        quint32(std::max<size_t>(bytes, 16))));
      b->create();
      if(bytes > 0) {
        batch->uploadStaticBuffer(b.get(), 0, quint32(bytes), data);
      }
      return b;
    };
    const CadGpuSampleGrid rigid{};
    cad_rigid_grids_ = storage(&rigid, sizeof(rigid));
    for(size_t c = 0; c < scene.cads.size(); c++) {
      const SceneCad& cad = scene.cads[c];
      if(cad.patches.empty() || cad.bodies.empty()) {
        continue;
      }
      // a flexible body's: only where its mesh deforms on the GPU
      if(cad.flex_mesh >= 0 &&
         (size_t(cad.flex_mesh) >= gpu_meshes_.size() ||
          gpu_meshes_[size_t(cad.flex_mesh)].flex < 0)) {
        continue;
      }
      GpuCad gpu;
      gpu.cad_index = static_cast<int>(c);
      if(cad.flex_mesh >= 0) {
        gpu.flex = flex_gpu_->AddCad(gpu_meshes_[size_t(cad.flex_mesh)].flex,
                                     cad, batch);
        if(gpu.flex < 0) {
          continue;
        }
        gpu_meshes_[size_t(cad.flex_mesh)].has_cad = true;
      }
      gpu.faces = storage(cad.faces.data(), cad.faces.size() * sizeof(CadGpuFace));
      gpu.curves =
        storage(cad.curves.data(), cad.curves.size() * sizeof(CadGpuCurve));
      gpu.patches =
        storage(cad.patches.data(), cad.patches.size() * sizeof(CadGpuPatch));
      gpu.points = storage(cad.points.data(), cad.points.size() * sizeof(float));
      gpu.knots = storage(cad.knots.data(), cad.knots.size() * sizeof(float));
      gpu.segments =
        storage(cad.segments.data(), cad.segments.size() * sizeof(float));
      gpu.trim_index = storage(cad.trim_index.data(),
                               cad.trim_index.size() * sizeof(int32_t));
      gpu.instances.reset(rhi_->newBuffer(
        QRhiBuffer::Dynamic, QRhiBuffer::VertexBuffer,
        quint32(cad.bodies.size() * sizeof(InstanceAttributes))));
      gpu.instances->create();
      gpu_cads_.push_back(std::move(gpu));
    }
    cad_ubo_.reset(rhi_->newBuffer(QRhiBuffer::Dynamic,
                                   QRhiBuffer::UniformBuffer,
                                   sizeof(CadUniforms)));
    cad_ubo_->create();
  }

  // texture layers, and the larger ones; without any, a placeholder layer
  // keeps the bindings valid
  auto upload_layers = [&](std::unique_ptr<QRhiTexture>& array,
                           const std::vector<QImage>& layers, int size) {
    if(layers.empty()) {
      CreateTextureArray(array, 1, 1);
      return;
    }
    CreateTextureArray(array, static_cast<int>(layers.size()), size);
    QVector<QRhiTextureUploadEntry> entries;
    for(size_t i = 0; i < layers.size(); i++) {
      entries.append(QRhiTextureUploadEntry(
        int(i), 0, QRhiTextureSubresourceUploadDescription(layers[i])));
    }
    QRhiTextureUploadDescription description;
    description.setEntries(entries.cbegin(), entries.cend());
    batch->uploadTexture(array.get(), description);
    batch->generateMips(array.get());
  };
  upload_layers(texture_array_, scene.texture_layers, Scene::kTextureSize);
  upload_layers(large_texture_array_, scene.large_texture_layers,
                Scene::kLargeTextureSize);

  // IES distributions, one block of rows each
  if(!scene.ies_profiles.empty()) {
    std::vector<float> values;
    for(const auto& profile : scene.ies_profiles) {
      values.insert(values.end(), profile.begin(), profile.end());
    }
    ies_texture_.reset(rhi_->newTexture(
      QRhiTexture::R16F,
      QSize(Scene::kIesVertical,
            Scene::kIesHorizontal * int(scene.ies_profiles.size()))));
    ies_texture_->create();
    batch->uploadTexture(ies_texture_.get(),
                         QRhiTextureUploadDescription(
                           {0, 0, QRhiTextureSubresourceUploadDescription(
                                    ToHalf(values))}));
  }

  // the material maps of the terrains
  {
    const QByteArray ground = GroundContents(scene, marks_word_);
    std::memcpy(ground_header_, ground.constData(), sizeof(ground_header_));
    marks_version_ = ~uint64_t(0);
    marks_time_ = -1.0;
    ground_buffer_.reset(rhi_->newBuffer(QRhiBuffer::Static,
                                         QRhiBuffer::StorageBuffer,
                                         quint32(ground.size())));
    ground_buffer_->create();
    batch->uploadStaticBuffer(ground_buffer_.get(), ground.constData());
  }

  // materials of the meshes, then of the CAD geometry
  const quint32 mesh_count = quint32(
    std::max<size_t>(scene.meshes.size() + scene.cads.size(), 1));
  material_ubo_.reset(rhi_->newBuffer(QRhiBuffer::Dynamic,
                                      QRhiBuffer::UniformBuffer,
                                      material_stride_ * mesh_count));
  material_ubo_->create();
  const quint32 instance_count =
    quint32(std::max<size_t>(scene.instances.size(), 1));
  instance_buffer_.reset(
    rhi_->newBuffer(QRhiBuffer::Dynamic, QRhiBuffer::VertexBuffer,
                    instance_count * sizeof(InstanceAttributes)));
  instance_buffer_->create();

  rt_instance_list_ = DrawnInstances();
  if(ray_tracing_supported_) {
    CadTrimTables trims = MergeCadTrims(scene.cads);
    // the meshes' hierarchies built while the model loaded, once
    std::vector<SceneMeshBvh> prebuilt = simulation_->TakeMeshBvhs();
    std::vector<RtFlexMesh>& rt_flex = pick_flex_;
    const std::vector<int> cad_flex = CadFlexMeshes();
    BuildMeshBvhs(scene, cad_triangles_, cad_triangle_faces_, trims,
                  rt_triangles_, rt_triangle_faces_, rt_nodes_, rt_roots_,
                  &rt_terrains_, &prebuilt, &rt_lod_roots_, &rt_flex,
                  &cad_flex, &rt_bend_meshes_);
    // the deformable terrains as shown, not as the meshes were made
    rt_terrain_smooth_ = smooth_terrain_;
    for(const auto& terrain : rt_terrains_) {
      int lo = 0, hi = -1;
      ShapeRtTerrain(terrain, 0, 0, INT32_MAX, INT32_MAX, rt_triangles_,
                     rt_nodes_, lo, hi);
    }
    if(rt_triangles_.empty()) {
      rt_triangles_.resize(1);
      rt_triangle_faces_.assign(1, -1);
      rt_nodes_.resize(1);
    }
    // the faces of the CAD triangles and their trims; storage buffers may
    // not be empty
    auto storage = [&](std::unique_ptr<QRhiBuffer>& buffer, const void* data,
                       size_t bytes) {
      buffer.reset(rhi_->newBuffer(QRhiBuffer::Immutable,
                                   QRhiBuffer::StorageBuffer,
                                   quint32(std::max<size_t>(bytes, 16))));
      buffer->create();
      if(bytes > 0) {
        batch->uploadStaticBuffer(buffer.get(), 0, quint32(bytes), data);
      }
    };
    storage(rt_triangle_face_buffer_, rt_triangle_faces_.data(),
            rt_triangle_faces_.size() * sizeof(int32_t));
    storage(rt_cad_face_buffer_, trims.faces.data(),
            trims.faces.size() * sizeof(CadGpuFace));
    storage(rt_cad_segment_buffer_, trims.segments.data(),
            trims.segments.size() * sizeof(float));
    storage(rt_cad_trim_index_buffer_, trims.trim_index.data(),
            trims.trim_index.size() * sizeof(int32_t));

    // static: the deformable terrains' ranges are uploaded again as they
    // change
    rt_triangle_buffer_.reset(rhi_->newBuffer(
      QRhiBuffer::Static, QRhiBuffer::StorageBuffer,
      quint32(rt_triangles_.size() * sizeof(RtTriangle))));
    rt_triangle_buffer_->create();
    rt_node_buffer_.reset(
      rhi_->newBuffer(QRhiBuffer::Static, QRhiBuffer::StorageBuffer,
                      quint32(rt_nodes_.size() * sizeof(BvhNode))));
    rt_node_buffer_->create();
    size_t motion_triangles = 0;
    for(const auto& flex : rt_flex) {
      motion_triangles += flex.order.size();
    }
    for(const auto& bend : rt_bend_meshes_) {
      motion_triangles += bend.order.size();
    }
    rt_triangle_motion_buffer_.reset(rhi_->newBuffer(
      QRhiBuffer::Static, QRhiBuffer::StorageBuffer,
      quint32(std::max<size_t>(3 * motion_triangles * 4 * sizeof(float), 16))));
    rt_triangle_motion_buffer_->create();
    if(motion_triangles > 0) {
      const std::vector<float> zero(12 * motion_triangles, 0.f);
      batch->uploadStaticBuffer(rt_triangle_motion_buffer_.get(), 0,
                                quint32(zero.size() * sizeof(float)),
                                zero.data());
    }
    const quint32 rt_instance_count =
      quint32(std::max<size_t>(rt_instance_list_.size(), 1));
    rt_instance_buffer_.reset(
      rhi_->newBuffer(QRhiBuffer::Static, QRhiBuffer::StorageBuffer,
                      quint32(rt_instance_count *
                              sizeof(shift::gui::RtInstance))));
    rt_instance_buffer_->create();
    // the motion blur's motion of each instance over the shutter: none,
    // but for those that may move (UploadBlurInstances)
    {
      const size_t floats = 36 * size_t(rt_instance_count);
      rt_blur_buffer_.reset(
        rhi_->newBuffer(QRhiBuffer::Static, QRhiBuffer::StorageBuffer,
                        quint32(floats * sizeof(float))));
      rt_blur_buffer_->create();
      std::vector<float> identity(floats, 0.f);
      for(size_t record = 0; record < floats; record += 36) {
        for(size_t k = record; k < record + 32; k += 16) {
          identity[k] = identity[k + 5] = identity[k + 10] =
            identity[k + 15] = 1.f;
        }
      }
      batch->uploadStaticBuffer(rt_blur_buffer_.get(), 0,
                                quint32(floats * sizeof(float)),
                                identity.data());
      blur_records_dirty_ = true;
    }
    // one leaf per instance: 2 n - 1 nodes
    rt_instance_node_buffer_.reset(rhi_->newBuffer(
      QRhiBuffer::Static, QRhiBuffer::StorageBuffer,
      quint32((2 * rt_instance_count - 1) * sizeof(BvhNode))));
    rt_instance_node_buffer_->create();
    batch->uploadStaticBuffer(rt_triangle_buffer_.get(), rt_triangles_.data());
    batch->uploadStaticBuffer(rt_node_buffer_.get(), rt_nodes_.data());
    for(const auto& flex : rt_flex) {
      if(flex.cad < 0) {
        flex_gpu_->AddRayTracing(gpu_meshes_[size_t(flex.mesh)].flex, flex,
                                 rt_nodes_, rt_triangle_buffer_.get(),
                                 rt_node_buffer_.get(),
                                 rt_triangle_motion_buffer_.get(), batch);
        continue;
      }
      for(const auto& gpu : gpu_cads_) {
        if(gpu.cad_index != flex.cad || gpu.flex < 0) {
          continue;
        }
        FlexGpu::CadSource source;
        source.cad = &scene.cads[size_t(flex.cad)];
        source.triangles = &cad_triangles_[size_t(flex.cad)];
        source.faces = gpu.faces.get();
        source.curves = gpu.curves.get();
        source.patches = gpu.patches.get();
        source.points = gpu.points.get();
        source.knots = gpu.knots.get();
        flex_gpu_->AddRayTracing(gpu.flex, flex, rt_nodes_,
                                 rt_triangle_buffer_.get(),
                                 rt_node_buffer_.get(),
                                 rt_triangle_motion_buffer_.get(), batch,
                                 &source);
      }
    }
    // the GPU copies are all that ray tracing needs from here on; picking
    // keeps the CPU copies
    pick_triangles_ = std::move(rt_triangles_);
    pick_triangle_faces_ = std::move(rt_triangle_faces_);
    pick_nodes_ = std::move(rt_nodes_);
    pick_roots_ = rt_roots_;
    pick_cad_trims_ = std::move(trims);
    pick_built_ = true;
    // the acceleration structures of the roots: of the meshes and CAD
    // geometry, and of the meshes' levels of detail; not with flexible
    // bodies, whose triangles deform on the device (FlexGpu), which the
    // structures built here would not follow
    if(hardware_ && pick_flex_.empty()) {
      // with the alpha textures that cut-out cards test their hits against
      // (AcceptHit in raytrace.comp), at the resolution of the small
      // layers, which the large ones are read at by a level of detail
      std::map<int, std::unique_ptr<AlphaCoverage>> alpha_of_layer;
      auto coverage = [&](const SceneMesh& material,
                          float cutoff) -> const AlphaCoverage* {
        const int layer = material.base_color_layer;
        if(cutoff <= 0.f || layer < 0) {
          return nullptr;
        }
        auto found = alpha_of_layer.find(layer);
        if(found == alpha_of_layer.end()) {
          const QImage* image = nullptr;
          if(layer >= Scene::kLargeLayer) {
            const size_t k = size_t(layer - Scene::kLargeLayer);
            image = k < scene.large_texture_layers.size()
                      ? &scene.large_texture_layers[k]
                      : nullptr;
          } else if(size_t(layer) < scene.texture_layers.size()) {
            image = &scene.texture_layers[size_t(layer)];
          }
          std::unique_ptr<AlphaCoverage> alpha;
          if(image && image->format() == QImage::Format_RGBA8888 &&
             image->width() == image->height() &&
             image->width() % Scene::kTextureSize == 0 &&
             image->bytesPerLine() == 4 * image->width()) {
            const std::vector<uint8_t> texels = AlphaCoverage::Downsample(
              image->constBits(), image->width(), Scene::kTextureSize);
            alpha = std::make_unique<AlphaCoverage>(texels.data(),
                                                    Scene::kTextureSize);
          }
          found = alpha_of_layer.emplace(layer, std::move(alpha)).first;
        }
        return found->second.get();
      };
      std::vector<int> roots = rt_roots_;
      std::vector<const AlphaCoverage*> coverages(roots.size(), nullptr);
      for(size_t m = 0; m < scene.meshes.size() && m < rt_roots_.size();
          m++) {
        coverages[m] = coverage(scene.meshes[m], scene.meshes[m].alpha_cutoff);
      }
      for(size_t m = 0; m < rt_lod_roots_.size(); m++) {
        const std::vector<int>& levels = rt_lod_roots_[m];
        for(size_t level = 0; level < levels.size(); level++) {
          roots.push_back(levels[level]);
          coverages.push_back(
            coverage(LodMaterial(scene, int(m), int(level)),
                     scene.meshes[m].alpha_cutoff));
        }
      }
      hardware_scene_ = hardware_->BuildMeshes(pick_triangles_, pick_nodes_,
                                               roots, coverages);
    }
    UploadCameraLods(batch);
    // the bodies of the instances, then their meshes and CAD geometry
    rt_visibility_bodies_ = 1;
    for(const auto& instance : rt_instance_list_) {
      rt_visibility_bodies_ =
        std::max(rt_visibility_bodies_, instance.body_index + 1);
    }
    rt_visibility_buffer_.reset(rhi_->newBuffer(
      QRhiBuffer::Static, QRhiBuffer::StorageBuffer,
      quint32((size_t(rt_visibility_bodies_) + scene.meshes.size() +
               scene.cads.size()) *
              sizeof(uint32_t))));
    rt_visibility_buffer_->create();
    rt_visibility_dirty_ = true;
    rt_triangles_ = std::vector<RtTriangle>();
    rt_triangle_faces_ = std::vector<int32_t>();
    rt_nodes_ = std::vector<BvhNode>();
  }

  // the wetness of the bodies a liquid meets
  if(wet_) {
    wet_->Build(scene, batch);
    wet_cells_all_ = true;
  }

  CreatePipelines();
  rt_instances_dirty_ = true;
  rt_frame_ = 0;
  rt_history_valid_ = false;
}

void shift::gui::Viewport::render(QRhiCommandBuffer* cb) {
  frame_count_++;
  UpdatePoses();

  QRhiResourceUpdateBatch* batch = rhi_->nextResourceUpdateBatch();
  if(scene_dirty_) {
    environment_dirty_ = true; // the model's environment
  }
  if(environment_dirty_) {
    UploadEnvironment(batch);
  }
  if(scene_dirty_) {
    UploadScene(batch);
    // the scene holds the terrains as shown
    if(simulation_) {
      simulation_->TakeTerrainUpdates(terrain_updates_);
    }
  } else if(simulation_) {
    UploadTerrainUpdates(batch);
  }
  if(!pending_pipelines_.empty()) {
    // pipelines queued (CreatePipeline): nothing drawn with them yet; the
    // uploads go with an empty pass, and the frame after they are made
    // draws
    cb->beginPass(get_render_target(), QColor(0, 0, 0), {1.0f, 0}, batch);
    cb->endPass();
    frame_stale_ = true;
    return;
  }
  if(simulation_) {
    // all of them after the scene was uploaded again
    UploadParticleUpdates(batch, gpu_particles_reset_);
    UploadFlexUpdates(batch, gpu_particles_reset_);
    UploadBendUpdates(batch, gpu_particles_reset_);
    gpu_particles_reset_ = false;
    if(flex_gpu_) {
      batch = flex_gpu_->Deform(
        cb, batch,
        render_mode_ == RenderMode::kRayTraced && ray_tracing_supported_);
    }
  }

  UpdateDust(batch);
  UpdateMarks(batch);
  batch = dust_volume_.Fill(cb, batch);
  UpdateWetness(batch);

  if(render_mode_ == RenderMode::kRayTraced && ray_tracing_supported_) {
    RenderRayTraced(cb, batch);
  } else {
    RenderRaster(cb, batch);
  }

  // the workspace requests frames when poses change; keep rendering while
  // ray traced samples are accumulating. Instances are uploaded by the ray
  // traced path only, so they stay dirty while rendering raster.
  const bool accumulating = render_mode_ == RenderMode::kRayTraced &&
                            ray_tracing_supported_ && rt_frame_ < kRtMaxFrames;
  if(accumulating) {
    update();
  }
}

void shift::gui::Viewport::UpdateWetness(QRhiResourceUpdateBatch* batch) {
  if(!wet_ || wet_->empty() || !simulation_ || poses_.bodies.empty()) {
    return;
  }
  std::vector<float> clocks;
  const bool changed =
    simulation_->TakeWetnessUpdate(wet_cells_, clocks, wet_cells_all_);
  wet_cells_all_ = false;
  wet_->Update(batch, poses_.bodies, clocks, changed ? &wet_cells_ : nullptr);
}

void shift::gui::Viewport::UpdateDust(QRhiResourceUpdateBatch* batch) {
  const bool had_dust = !dust_parcels_.empty();
  dust_parcels_.clear();
  if(dust_enabled_ && simulation_ && !poses_.bodies.empty()) {
    simulation_->DustAt(poses_.time, dust_parcels_);
  }
  DustVolume::View view;
  view.camera = &camera_;
  const QSize size = get_render_target()->pixelSize();
  view.aspect = float(size.width()) / float(std::max(size.height(), 1));
  view.sun_direction = sun_direction_;
  LightUniforms lights{};
  const bool lights_on =
    !poses_.bodies.empty() && simulation_ &&
    FillLights(simulation_->get_scene(), poses_, lights) > 0;
  float direction[4], color[4];
  SunUniforms(lights_on, direction, color);
  view.sun_light = ksl_vec3f(color[0] * direction[3], color[1] * direction[3],
                             color[2] * direction[3]);
  for(int k = 0; k < 3; k++) {
    view.sky_light.at[k] = 0.5f * (sky_zenith_.at[k] + sky_horizon_.at[k]);
    /* as floor.frag lights the ground, whose normal is -z */
    view.ground_light.at[k] =
      view.sun_light.at[k] * std::max(-sun_direction_.z, 0.f) /
        3.14159265f +
      sky_zenith_.at[k];
  }
  if(simulation_ && !poses_.bodies.empty()) {
    if(!dust_parcels_.empty()) {
      simulation_->DustShellsAt(poses_.bodies, view.shells);
    }
    if(flames_enabled_) {
      simulation_->FlamesAt(poses_.time, poses_.bodies, view.flames);
    }
  }
  dust_volume_.Update(batch, view, dust_parcels_);
  // the dust goes on moving while the bodies rest
  if((had_dust || !dust_parcels_.empty() || !view.flames.empty()) &&
     poses_.time != dust_time_) {
    rt_frame_ = 0;
  }
  dust_time_ = poses_.time;
}

void shift::gui::Viewport::UpdateMarks(QRhiResourceUpdateBatch* batch) {
  if(marks_word_ == 0 || !simulation_ || !ground_buffer_) {
    return;
  }
  std::vector<uint32_t> words;
  float grid[3];
  int32_t info[4];
  bool changed = false;
  if(simulation_->TakeMarks(marks_version_, marks_word_, words, grid, info)) {
    if(words.size() > kMarkWords) {
      if(!marks_warned_) {
        qWarning("The tires' marks need %zu words, more than the %u kept for "
                 "them: not drawn",
                 words.size(), unsigned(kMarkWords));
        marks_warned_ = true;
      }
      info[0] = info[1] = 0;
      words.clear();
    }
    /* the header: counts, then the marks' grid and info (GroundBuffer) */
    std::memcpy(&ground_header_[4], grid, 3 * sizeof(float));
    std::memcpy(&ground_header_[8], info, 4 * sizeof(int32_t));
    if(!words.empty()) {
      batch->uploadStaticBuffer(
        ground_buffer_.get(),
        quint32(sizeof(GroundBuffer) + 4 * size_t(marks_word_)),
        quint32(4 * words.size()), words.data());
    }
    changed = true;
  }
  if(changed || poses_.time != marks_time_) {
    const float time = float(poses_.time);
    std::memcpy(&ground_header_[7], &time, sizeof(float));
    batch->uploadStaticBuffer(ground_buffer_.get(), 0,
                              quint32(sizeof(ground_header_)),
                              ground_header_);
    marks_time_ = poses_.time;
  }
}

void shift::gui::Viewport::set_dust_enabled(bool enabled) {
  dust_enabled_ = enabled;
  rt_frame_ = 0;
  update();
}

void shift::gui::Viewport::set_flames_enabled(bool enabled) {
  flames_enabled_ = enabled;
  rt_frame_ = 0;
  update();
}

/*! the most of the distribution of light d (1 on its axis) over face f of
 * the cube about it (LampShadow): of a point light 1; of a spot its cone's,
 * of an IES light its profile's, at 33 by 33 directions across the face and
 * along its axis if it falls in the face */
static float LampFaceMost(const shift::gui::Scene& scene, const LightData& d,
                          int f) {
  const int type = int(d.position[3] + 0.5f);
  if(type != shift::gui::SceneLight::kSpot &&
     type != shift::gui::SceneLight::kIes) {
    return 1.f;
  }
  const ksl_vec3f_t axis = ksl_vec3f(d.direction[0], d.direction[1],
                                     d.direction[2]);
  const ksl_vec3f_t x = ksl_vec3f(d.axis_x[0], d.axis_x[1], d.axis_x[2]);
  const ksl_vec3f_t z = Scaled(-1.f, axis);
  ksl_vec3f_t y;
  ksl_cross_vvf(&z, &x, &y);
  const std::vector<float>* profile = nullptr;
  if(type == shift::gui::SceneLight::kIes) {
    const int k = int(d.diffuse[3] + 0.5f);
    if(k < 0 || k >= int(scene.ies_profiles.size())) {
      return 1.f;
    }
    profile = &scene.ies_profiles[size_t(k)];
  }
  // the distribution toward the unit vector shine
  auto toward = [&](const ksl_vec3f_t& shine) {
    const float cos_axis = ksl_dot_vvf(&shine, &axis);
    if(!profile) {
      const float inner = d.axis_x[3], outer = d.direction[3];
      const float t =
        std::clamp((cos_axis - outer) / std::max(inner - outer, 1e-6f), 0.f,
                   1.f);
      return t * t * (3.f - 2.f * t); // smoothstep, as lights.glsl
    }
    const float vertical = std::acos(std::clamp(cos_axis, -1.f, 1.f));
    float horizontal =
      std::atan2(ksl_dot_vvf(&shine, &y), ksl_dot_vvf(&shine, &x));
    if(horizontal < 0.f) {
      horizontal += 2.f * float(M_PI);
    }
    const int v = std::clamp(
      int(std::lround(vertical / float(M_PI) *
                      float(shift::gui::Scene::kIesVertical - 1))),
      0, shift::gui::Scene::kIesVertical - 1);
    const int h = std::clamp(
      int(std::lround(horizontal / (2.f * float(M_PI)) *
                      float(shift::gui::Scene::kIesHorizontal - 1))),
      0, shift::gui::Scene::kIesHorizontal - 1);
    return (*profile)[size_t(h * shift::gui::Scene::kIesVertical + v)];
  };
  const int k = f / 2;
  const float sign = f % 2 == 0 ? 1.f : -1.f;
  float most = 0.f;
  if(shift::gui::LampShadow::Face(axis) == f) {
    most = toward(axis);
  }
  constexpr int kSamples = 33;
  for(int a = 0; a < kSamples; a++) {
    for(int b = 0; b < kSamples; b++) {
      ksl_vec3f_t shine;
      shine.at[k] = sign;
      shine.at[(k + 1) % 3] = 2.f * float(a) / float(kSamples - 1) - 1.f;
      shine.at[(k + 2) % 3] = 2.f * float(b) / float(kSamples - 1) - 1.f;
      most = std::max(most, toward(Normalized(shine)));
    }
  }
  return most;
}

bool shift::gui::Viewport::UpdateLights(QRhiResourceUpdateBatch* batch) {
  LightUniforms lights{};
  int count = 0;
  std::vector<int> sources;
  if(simulation_ && !poses_.bodies.empty()) {
    count = FillLights(simulation_->get_scene(), poses_, lights, &sources);
  }
  batch->updateDynamicBuffer(lights_ubo_.get(), 0, sizeof(lights), &lights);

  // the lamps given a shadow: of those lit, not a flame's and not the
  // sun's like, the brightest at the camera, as many as the atlas holds
  shadowed_lamps_.clear();
  LampShadowUniforms shadows{};
  shadows.atlas[0] = float(LampShadow::kSide);
  shadows.atlas[1] = rhi_->isYUpInFramebuffer() ? 1.f : 0.f;
  shadows.atlas[2] = float(std::max(lamp_shadow_rows_, 1));
  for(int i = 0; i < kMaxLights; i++) {
    shadows.slot[i][0] = -1.f;
  }
  if(lamp_shadow_rows_ > 0 && lamp_shadow_pipeline_ && simulation_ &&
     !(render_mode_ == RenderMode::kRayTraced && ray_tracing_supported_)) {
    const Scene& scene = simulation_->get_scene();
    const ksl_vec3f_t eye = camera_.get_position();
    std::vector<std::pair<float, int>> ranked;
    for(int i = 0; i < lights.count[0]; i++) {
      const LightData& d = lights.lights[i];
      const SceneLight& light = scene.lights[size_t(sources[size_t(i)])];
      if(light.flame || int(d.position[3] + 0.5f) == 2) {
        continue; // a flame's light, a directional light
      }
      const float peak = std::max({d.diffuse[0], d.diffuse[1], d.diffuse[2],
                                   d.specular[0], d.specular[1],
                                   d.specular[2]});
      const ksl_vec3f_t at = ksl_vec3f(d.position[0], d.position[1],
                                       d.position[2]);
      ksl_vec3f_t offset;
      ksl_subtract_vvf(&at, &eye, &offset);
      const float distance = ksl_vec3f_l2norm(&offset);
      ranked.push_back({peak / (1.f + distance * distance), i});
    }
    std::sort(ranked.begin(), ranked.end(),
              [](const auto& a, const auto& b) { return a.first > b.first; });
    for(const auto& [score, i] : ranked) {
      if(int(shadowed_lamps_.size()) == lamp_shadow_rows_) {
        break;
      }
      const LightData& d = lights.lights[i];
      const float peak = std::max({d.diffuse[0], d.diffuse[1], d.diffuse[2],
                                   d.specular[0], d.specular[1],
                                   d.specular[2]});
      ShadowedLamp lamp{ksl_vec3f(d.position[0], d.position[1],
                                  d.position[2]),
                        0.f,
                        {}};
      // how far it lights in each face: by the most of its distribution
      // over the face (an IES profile's or a spot's cone)
      for(int f = 0; f < 6; f++) {
        const float most = LampFaceMost(scene, d, f);
        lamp.face_far[f] = most > 0.f
                             ? LampShadow::Reach(peak * most, d.attenuation)
                             : 0.f;
        if(lamp.face_far[f] <= 2.f * LampShadow::kNear) {
          lamp.face_far[f] = 0.f;
        }
        lamp.far = std::max(lamp.far, lamp.face_far[f]);
      }
      if(!(lamp.far > 0.f)) {
        continue;
      }
      shadows.slot[i][0] = float(shadowed_lamps_.size());
      shadows.slot[i][1] = LampShadow::kNear;
      shadows.slot[i][2] = lamp.far;
      shadowed_lamps_.push_back(lamp);
    }
  }
  batch->updateDynamicBuffer(lamp_shadow_ubo_.get(), 0, sizeof(shadows),
                             &shadows);
  return count > 0;
}

std::array<QRhiShaderResourceBinding, 2>
shift::gui::Viewport::LampShadowBindings() const {
  return {QRhiShaderResourceBinding::uniformBuffer(
            40, QRhiShaderResourceBinding::FragmentStage,
            lamp_shadow_ubo_.get()),
          QRhiShaderResourceBinding::sampledTexture(
            41, QRhiShaderResourceBinding::FragmentStage,
            lamp_shadow_atlas_.get(), lamp_shadow_sampler_.get())};
}

void shift::gui::Viewport::CreateLampShadows() {
  if(!lamp_shadow_ubo_) {
    lamp_shadow_ubo_.reset(rhi_->newBuffer(QRhiBuffer::Dynamic,
                                           QRhiBuffer::UniformBuffer,
                                           sizeof(LampShadowUniforms)));
    lamp_shadow_ubo_->create();
    lamp_shadow_sampler_.reset(rhi_->newSampler(
      QRhiSampler::Nearest, QRhiSampler::Nearest, QRhiSampler::None,
      QRhiSampler::ClampToEdge, QRhiSampler::ClampToEdge));
    lamp_shadow_sampler_->create();
  }
  // as many rows as the scene has lamps, up to kSlots
  int lamps = 0;
  if(simulation_) {
    for(const SceneLight& light : simulation_->get_scene().lights) {
      lamps += !light.flame &&
               light.type != SceneLight::kDirectional;
    }
  }
  int rows = std::min(lamps, LampShadow::kSlots);
  if(!rhi_->isTextureFormatSupported(QRhiTexture::D32F)) {
    rows = 0;
  }
  if(rows == lamp_shadow_rows_ && lamp_shadow_atlas_) {
    return;
  }
  shadowed_lamps_.clear();
  lamp_shadow_pipeline_.reset();
  lamp_shadow_bindings_.reset();
  lamp_shadow_target_.reset();
  lamp_shadow_pass_.reset();
  lamp_shadow_faces_.reset();
  lamp_shadow_rows_ = rows;
  const QSize size = rows > 0 ? QSize(6 * LampShadow::kSide,
                                      rows * LampShadow::kSide)
                              : QSize(1, 1);
  lamp_shadow_atlas_.reset(rhi_->newTexture(
    rows > 0 ? QRhiTexture::D32F : QRhiTexture::R32F, size, 1,
    rows > 0 ? QRhiTexture::RenderTarget : QRhiTexture::Flags()));
  lamp_shadow_atlas_->create();
  if(rows == 0) {
    return;
  }
  QRhiTextureRenderTargetDescription description;
  description.setDepthTexture(lamp_shadow_atlas_.get());
  lamp_shadow_target_.reset(rhi_->newTextureRenderTarget(description));
  lamp_shadow_pass_.reset(
    lamp_shadow_target_->newCompatibleRenderPassDescriptor());
  lamp_shadow_target_->setRenderPassDescriptor(lamp_shadow_pass_.get());
  lamp_shadow_target_->create();
  lamp_shadow_face_stride_ = quint32(rhi_->ubufAligned(16 * sizeof(float)));
  lamp_shadow_faces_.reset(rhi_->newBuffer(
    QRhiBuffer::Dynamic, QRhiBuffer::UniformBuffer,
    quint32(6 * rows) * lamp_shadow_face_stride_));
  lamp_shadow_faces_->create();
  lamp_shadow_bindings_.reset(rhi_->newShaderResourceBindings());
  lamp_shadow_bindings_->setBindings(
    {QRhiShaderResourceBinding::uniformBufferWithDynamicOffset(
      0, QRhiShaderResourceBinding::VertexStage, lamp_shadow_faces_.get(),
      16 * sizeof(float))});
  lamp_shadow_bindings_->create();
  lamp_shadow_pipeline_.reset(rhi_->newGraphicsPipeline());
  lamp_shadow_pipeline_->setShaderStages(
    {{QRhiShaderStage::Vertex, LoadShader("lamp_shadow.vert.qsb")},
     {QRhiShaderStage::Fragment, LoadShader("lamp_shadow.frag.qsb")}});
  lamp_shadow_pipeline_->setShaderResourceBindings(lamp_shadow_bindings_.get());
  lamp_shadow_pipeline_->setRenderPassDescriptor(lamp_shadow_pass_.get());
  lamp_shadow_pipeline_->setTopology(QRhiGraphicsPipeline::Triangles);
  lamp_shadow_pipeline_->setCullMode(QRhiGraphicsPipeline::None);
  lamp_shadow_pipeline_->setDepthTest(true);
  lamp_shadow_pipeline_->setDepthWrite(true);
  lamp_shadow_pipeline_->setDepthOp(QRhiGraphicsPipeline::LessOrEqual);
  QRhiVertexInputLayout layout;
  layout.setBindings(
    {QRhiVertexInputBinding(sizeof(Vertex)),
     QRhiVertexInputBinding(sizeof(InstanceAttributes),
                            QRhiVertexInputBinding::PerInstance)});
  layout.setAttributes(
    {QRhiVertexInputAttribute(0, 0, QRhiVertexInputAttribute::Float3,
                              offsetof(Vertex, position)),
     QRhiVertexInputAttribute(1, 3, QRhiVertexInputAttribute::Float4, 0),
     QRhiVertexInputAttribute(1, 4, QRhiVertexInputAttribute::Float4, 16),
     QRhiVertexInputAttribute(1, 5, QRhiVertexInputAttribute::Float4, 32),
     QRhiVertexInputAttribute(1, 6, QRhiVertexInputAttribute::Float4, 48)});
  lamp_shadow_pipeline_->setVertexInputLayout(layout);
  if(!lamp_shadow_pipeline_->create()) {
    qWarning("Cannot create the pipeline of the shadows of the lamps; "
             "the lamps light without shadows");
    lamp_shadow_pipeline_.reset();
  }
}

QRhiResourceUpdateBatch* shift::gui::Viewport::RenderLampShadows(
  QRhiCommandBuffer* cb, QRhiResourceUpdateBatch* batch) {
  if(shadowed_lamps_.empty() || !lamp_shadow_pipeline_ || !simulation_ ||
     poses_.bodies.empty()) {
    return batch;
  }
  const Scene& scene = simulation_->get_scene();
  // the instances that may cast a shadow of a lamp: those of the opaque
  // meshes (not a terrain, drawn by tessellation or not, nor the particles)
  // whose bounding spheres reach into the depth drawn on a face of the cube
  // about a lamp, listed for each face; the placed ones (scenery) at their
  // coarsest level of detail that is a mesh (not an impostor's cards)
  struct Sphere {
    size_t mesh;
    size_t level;
    ksl_vec3f_t center;
    float radius;
    InstanceAttributes drawn;
  };
  std::vector<Sphere> spheres;
  constexpr size_t kMaxInstances = size_t(1) << 16;
  auto reaches = [&](const ksl_vec3f_t& center, float radius) {
    for(const ShadowedLamp& lamp : shadowed_lamps_) {
      ksl_vec3f_t offset;
      ksl_subtract_vvf(&center, &lamp.position, &offset);
      if(ksl_vec3f_l2norm(&offset) < lamp.far + radius) {
        return true;
      }
    }
    return false;
  };
  for(size_t m = 0; m < gpu_meshes_.size() && spheres.size() < kMaxInstances;
       m++) {
    const GpuMesh& gpu = gpu_meshes_[m];
    const SceneMesh& mesh = scene.meshes[m];
    // a cut-out mesh (foliage) would cast the shadow of its whole cards
    if(gpu.instance_count == 0 || gpu.particles || mesh.terrain >= 0 ||
       mesh.opacity < 1.f || mesh.alpha_cutoff > 0.f ||
       !is_mesh_shown(int(m)) || (gpu.has_cad && cad_pipeline_)) {
      continue;
    }
    // the coarsest level of detail that is a mesh (not an impostor's
    // cards): of the scenery any, of a body's one that strays no more than
    // LampShadow::kBodyError from it
    const bool placed = scene.instances[gpu.first_instance].is_placed();
    ksl_vec3f_t box;
    ksl_subtract_vvf(&mesh.bounds_max, &mesh.bounds_min, &box);
    const float largest = std::max({box.x, box.y, box.z});
    size_t level = 0;
    for(size_t l = mesh.lods.size(); l > 0; l--) {
      const SceneMeshLod& lod = mesh.lods[l - 1];
      if(lod.material < 0 &&
         (placed || lod.error * largest <= LampShadow::kBodyError)) {
        level = l;
        break;
      }
    }
    auto test = [&](uint32_t i) {
      const SceneInstance& instance = scene.instances[i];
      const int body = instance.body_index;
      if(!is_body_shown(body) || spheres.size() >= kMaxInstances) {
        return;
      }
      const ksl_SE3f_t pose = Placed(poses_.bodies[body], instance);
      Sphere sphere{m, level, {}, 0.f, {}};
      ksl_vec3f_t local, side;
      ksl_add_vvf(&mesh.bounds_min, &mesh.bounds_max, &local);
      ksl_vec3f_scale(&local, 0.5f * instance.scale);
      ksl_product_dvf(&pose, &local, &sphere.center);
      ksl_subtract_vvf(&mesh.bounds_max, &mesh.bounds_min, &side);
      sphere.radius = 0.5f * ksl_vec3f_l2norm(&side) * instance.scale;
      if(!reaches(sphere.center, sphere.radius)) {
        return;
      }
      CopyPlacedMatrix(poses_.bodies[body], instance, sphere.drawn.model);
      spheres.push_back(sphere);
    };
    if(!gpu.cells.empty()) {
      const int body = scene.instances[gpu.first_instance].body_index;
      const ksl_SE3f_t& pose = poses_.bodies[body];
      for(const GpuMesh::Cell& cell : gpu.cells) {
        ksl_vec3f_t center;
        ksl_product_dvf(&pose, &cell.center, &center);
        if(!reaches(center, cell.radius)) {
          continue;
        }
        for(uint32_t k = cell.first; k < cell.first + cell.count; k++) {
          test(gpu.cell_instances[k]);
        }
      }
    } else {
      for(uint32_t i = gpu.first_instance;
           i < gpu.first_instance + gpu.instance_count; i++) {
        test(i);
      }
    }
  }
  if(spheres.empty()) {
    return batch;
  }
  // for each face of each lamp, the spheres in its pyramid (s d_k >= |d_j|
  // for the other axes j, d from the lamp) between near and far, by mesh,
  // as runs of instances
  struct Run {
    size_t mesh;
    size_t level;
    uint32_t first;
    uint32_t count;
  };
  std::vector<InstanceAttributes> instances;
  std::vector<std::vector<Run>> faces(6 * shadowed_lamps_.size());
  for(size_t r = 0; r < shadowed_lamps_.size(); r++) {
    const ShadowedLamp& lamp = shadowed_lamps_[r];
    for(int f = 0; f < 6; f++) {
      const int k = f / 2;
      const float sign = f % 2 == 0 ? 1.f : -1.f;
      std::vector<Run>& runs = faces[6 * r + size_t(f)];
      if(!(lamp.face_far[f] > 0.f)) {
        continue; // the lamp does not light the face
      }
      for(const Sphere& sphere : spheres) {
        ksl_vec3f_t d;
        ksl_subtract_vvf(&sphere.center, &lamp.position, &d);
        const float along = sign * d.at[k];
        const float reach = sphere.radius * float(M_SQRT2);
        const float distance = ksl_vec3f_l2norm(&d);
        // scenery within kSceneryReach, and nothing narrower than a texel
        const bool placed = scene.instances[gpu_meshes_[sphere.mesh]
                                              .first_instance]
                              .is_placed();
        if(along + sphere.radius < LampShadow::kNear ||
           distance - sphere.radius >
             (placed ? std::min(lamp.face_far[f], LampShadow::kSceneryReach)
                     : lamp.face_far[f]) ||
           sphere.radius * float(LampShadow::kSide) < distance ||
           along + reach < std::fabs(d.at[(k + 1) % 3]) ||
           along + reach < std::fabs(d.at[(k + 2) % 3])) {
          continue;
        }
        if(runs.empty() || runs.back().mesh != sphere.mesh) {
          runs.push_back({sphere.mesh, sphere.level, uint32_t(instances.size()),
                          0u});
        }
        instances.push_back(sphere.drawn);
        runs.back().count++;
      }
    }
  }
  if(instances.empty()) {
    return batch;
  }
  const quint32 bytes = quint32(instances.size() * sizeof(InstanceAttributes));
  if(!lamp_shadow_instances_ || lamp_shadow_instances_->size() < bytes) {
    lamp_shadow_instances_.reset(rhi_->newBuffer(
      QRhiBuffer::Dynamic, QRhiBuffer::VertexBuffer,
      std::max<quint32>(bytes + bytes / 2, 64 * sizeof(InstanceAttributes))));
    lamp_shadow_instances_->create();
  }
  batch->updateDynamicBuffer(lamp_shadow_instances_.get(), 0, bytes,
                             instances.data());
  const bool zero_to_one = rhi_->isClipDepthZeroToOne();
  for(size_t r = 0; r < shadowed_lamps_.size(); r++) {
    for(int f = 0; f < 6; f++) {
      float clip[16];
      LampShadow::Clip(f, shadowed_lamps_[r].position, LampShadow::kNear,
                       shadowed_lamps_[r].far, zero_to_one, clip);
      batch->updateDynamicBuffer(
        lamp_shadow_faces_.get(),
        quint32(6 * r + size_t(f)) * lamp_shadow_face_stride_, sizeof(clip),
        clip);
    }
  }
  cb->beginPass(lamp_shadow_target_.get(), QColor(0, 0, 0), {1.0f, 0},
                batch);
  cb->setGraphicsPipeline(lamp_shadow_pipeline_.get());
  const float side = float(LampShadow::kSide);
  for(size_t r = 0; r < shadowed_lamps_.size(); r++) {
    for(int f = 0; f < 6; f++) {
      const std::vector<Run>& runs = faces[6 * r + size_t(f)];
      if(runs.empty()) {
        continue;
      }
      // the face's square: row r from the bottom, as QRhiViewport counts
      cb->setViewport(QRhiViewport(float(f) * side, float(r) * side, side,
                                   side));
      const QRhiCommandBuffer::DynamicOffset offset(
        0, quint32(6 * r + size_t(f)) * lamp_shadow_face_stride_);
      cb->setShaderResources(lamp_shadow_bindings_.get(), 1, &offset);
      for(const Run& run : runs) {
        const GpuMesh& gpu = gpu_meshes_[run.mesh];
        const size_t l = run.level;
        QRhiBuffer* vertices =
          l == 0 ? gpu.vertices.get() : gpu.lods[l - 1].vertices.get();
        QRhiBuffer* indices =
          l == 0 ? gpu.indices.get() : gpu.lods[l - 1].indices.get();
        const quint32 index_count =
          l == 0 ? gpu.index_count : gpu.lods[l - 1].index_count;
        const QRhiCommandBuffer::VertexInput inputs[2] = {
          {vertices, 0},
          {lamp_shadow_instances_.get(),
           run.first * quint32(sizeof(InstanceAttributes))}};
        cb->setVertexInput(0, 2, inputs, indices, 0,
                           QRhiCommandBuffer::IndexUInt32);
        cb->drawIndexed(index_count, run.count);
      }
    }
  }
  cb->endPass();
  return rhi_->nextResourceUpdateBatch();
}

void shift::gui::Viewport::RenderRaster(QRhiCommandBuffer* cb,
                                        QRhiResourceUpdateBatch* batch) {
  const QSize size = get_render_target()->pixelSize();
  const float aspect = float(size.width()) / float(std::max(size.height(), 1));
  const QMatrix4x4 view_projection =
    rhi_->clipSpaceCorrMatrix() * camera_.get_projection_matrix(aspect) *
    ToQMatrix4x4(camera_.get_view_matrix());

  const bool lights_on = UpdateLights(batch);
  FrameUniforms frame{};
  CopyMatrix(view_projection, frame.view_projection);
  CopyMatrix(view_projection.inverted(), frame.inverse_view_projection);
  CopyVector(camera_.get_position(), 1.f, frame.camera_position);
  SunUniforms(lights_on, frame.sun_direction, frame.sun_color);
  CopyVector(sky_zenith_, exposure_, frame.sky_zenith);
  CopyVector(sky_horizon_, ToneCurveValue(tone_curve_), frame.sky_horizon);
  FogUniforms(frame.fog_params, frame.fog_color);
  UploadWaves(batch);
  WaterUniforms(frame.water_params, frame.water_wave, frame.water_color,
                frame.water_extinction);
  const float floor_params[4] = {0.f, floor_spacing_,
                                 floor_enabled_ ? 1.f : 0.f, floor_extent_};
  CopyArray(floor_params, frame.floor_params);
  CopyFloorFrame(frame.floor_frame);
  for(size_t k = 0; k < color_map_.size() && k < size_t(kColorMapSamples);
      k++) {
    CopyVector(color_map_[k], 1.f, frame.color_map[k]);
  }
  SectionUniforms(frame.section);
  batch->updateDynamicBuffer(frame_ubo_.get(), 0, sizeof(frame), &frame);

  const bool have_poses = simulation_ && !poses_.bodies.empty();
  if(have_poses) {
    const Scene& scene = simulation_->get_scene();
    for(size_t i = 0; i < scene.meshes.size(); i++) {
      const SceneMesh& mesh = scene.meshes[i];
      MaterialUniforms material{};
      CopyVector(mesh.albedo, mesh.normal_scale, material.albedo);
      CopyMaterial(mesh, material.material, material.layers);
      CopySurfaces(mesh, material.variation, material.surface_layers,
                   material.surface);
      // a flexible body's stress drawn: colored by its uv[0]
      // (FlexUpdate::stress)
      if(mesh.deformable && i < gpu_meshes_.size() &&
         gpu_meshes_[i].flex_shown.stress != FlexUpdate::Stress::kNone) {
        material.flex[0] = 1.f;
      }
      CopyEmission(scene, mesh, poses_, material.emission);
      material.emission[3] = mesh.retroreflective;
      const int holes = std::min<int>(int(mesh.holes.size()), 4);
      material.layers[3] = holes;
      for(int k = 0; k < holes; k++) {
        std::copy(mesh.holes[k].begin(), mesh.holes[k].end(),
                  material.holes[k]);
      }
      batch->updateDynamicBuffer(material_ubo_.get(),
                                 quint32(i) * material_stride_,
                                 sizeof(material), &material);
    }
    // the planes of the view frustum, a x + b y + c z + d >= 0 inside, of
    // unit normal (Gribb and Hartmann): placed instances outside it, or
    // beyond their mesh's draw distance, are not drawn
    QVector4D planes[6];
    for(int k = 0; k < 3; k++) {
      planes[2 * k] = view_projection.row(3) + view_projection.row(k);
      planes[2 * k + 1] = view_projection.row(3) - view_projection.row(k);
    }
    for(auto& plane : planes) {
      plane /= std::max(plane.toVector3D().length(), 1e-20f);
    }
    const ksl_vec3f_t eye = camera_.get_position();
    // the pixels across the screen of a sphere of radius 1 at distance 1
    const float pixels_per_slope =
      camera_.get_projection_matrix(aspect)(1, 1) * float(size.height());
    const float looseness = RenderLodTolerance() / SceneMeshLod::kPixelError;
    // whether a sphere is in view and within draw_distance (0: any)
    auto in_view = [&](const ksl_vec3f_t& center, float radius,
                       float draw_distance) {
      if(draw_distance > 0.f) {
        ksl_vec3f_t offset;
        ksl_subtract_vvf(&center, &eye, &offset);
        if(ksl_vec3f_l2norm(&offset) - radius >= draw_distance) {
          return false;
        }
      }
      for(const auto& plane : planes) {
        if(plane.x() * center.x + plane.y() * center.y +
             plane.z() * center.z + plane.w() <
           -radius) {
          return false;
        }
      }
      return true;
    };
    // each mesh's instances drawn, the first of its range by level of
    // detail (0 the mesh itself); of the instances of the bodies, all, a
    // hidden body's collapsed to a point; of the placed ones (scenery),
    // those in view and within the mesh's draw distance, tested square by
    // square (GpuMesh::cells) where the mesh has them
    std::vector<InstanceAttributes> instances;
    for(size_t m = 0; m < gpu_meshes_.size(); m++) {
      GpuMesh& gpu = gpu_meshes_[m];
      const SceneMesh& mesh = scene.meshes[m];
      std::fill(gpu.level_count.begin(), gpu.level_count.end(), 0u);
      std::fill(gpu.level_solid.begin(), gpu.level_solid.end(), 0u);
      gpu.drawn_count = 0;
      if(gpu.instance_count == 0) {
        continue;
      }
      drawn_instances_.clear();
      drawn_levels_.clear();
      const float draw_distance = MeshReach(mesh);
      // the instance i, if drawn, at its level
      auto test = [&](uint32_t i) {
        const SceneInstance& instance = scene.instances[i];
        const int body = instance.body_index;
        const bool placed = instance.is_placed();
        int level = 0;
        if(placed || !mesh.lods.empty()) {
          ksl_vec3f_t center;
          float radius;
          const float pixels =
            LodPixels(mesh, Placed(poses_.bodies[body], instance),
                      instance.scale, eye, pixels_per_slope, &center, &radius);
          if(placed && !(is_body_shown(body) && is_mesh_shown(int(m)) &&
                         in_view(center, radius, draw_distance))) {
            return;
          }
          level = LodLevel(mesh, pixels, looseness);
        }
        drawn_instances_.push_back(i);
        drawn_levels_.push_back(level);
        gpu.level_count[size_t(level)]++;
      };
      if(!gpu.cells.empty()) {
        const int body = scene.instances[gpu.first_instance].body_index;
        if(is_body_shown(body) && is_mesh_shown(int(m))) {
          const ksl_SE3f_t& pose = poses_.bodies[body];
          for(const GpuMesh::Cell& cell : gpu.cells) {
            ksl_vec3f_t center;
            ksl_product_dvf(&pose, &cell.center, &center);
            if(!in_view(center, cell.radius, draw_distance)) {
              continue;
            }
            for(uint32_t k = cell.first; k < cell.first + cell.count; k++) {
              test(gpu.cell_instances[k]);
            }
          }
        }
      } else {
        for(uint32_t i = gpu.first_instance;
             i < gpu.first_instance + gpu.instance_count; i++) {
          test(i);
        }
      }
      // by level, one after the other from the first of the range
      uint32_t first = 0;
      for(size_t l = 0; l < gpu.level_count.size(); l++) {
        gpu.level_first[l] = gpu.first_instance + first;
        first += gpu.level_count[l];
      }
      gpu.drawn_count = first;
      if(first == 0) {
        continue;
      }
      instances.resize(first);
      // within a level, the instances that hide what is behind them first
      // (level_solid), then the particles colored by their speed that are seen
      // through, from the end
      std::vector<uint32_t> through(gpu.level_count.size(), 0u);
      for(size_t k = 0; k < drawn_instances_.size(); k++) {
        const SceneInstance& instance = scene.instances[drawn_instances_[k]];
        const size_t l = size_t(drawn_levels_[k]);
        const uint32_t level_start = gpu.level_first[l] - gpu.first_instance;
        float tint[4] = {0.f, 0.f, 0.f, 0.f};
        const bool tinted = ParticleTint(scene, instance, tint);
        InstanceAttributes& drawn =
          tinted && tint[3] < kParticleSolidOpacity
            ? instances[level_start + gpu.level_count[l] - 1 - through[l]++]
            : instances[level_start + gpu.level_solid[l]++];
        std::copy(tint, tint + 4, drawn.tint);
        if(!tinted && wet_) {
          // untinted: x carries the body's wetness grid + 1 (wet.glsl)
          drawn.tint[0] = float(wet_->GridOf(instance.body_index));
        }
        if(is_body_shown(instance.body_index) && is_mesh_shown(int(m))) {
          CopyPlacedMatrix(poses_.bodies[instance.body_index], instance,
                           drawn.model);
        } else {
          std::fill(drawn.model, drawn.model + 16, 0.f);
        }
      }
      batch->updateDynamicBuffer(
        instance_buffer_.get(),
        quint32(gpu.first_instance * sizeof(InstanceAttributes)),
        quint32(instances.size() * sizeof(InstanceAttributes)),
        instances.data());
    }
  }

  // CAD geometry: materials, the poses of its bodies, tessellation density
  const bool draw_cad = cad_pipeline_ && have_poses;
  if(draw_cad) {
    const Scene& scene = simulation_->get_scene();
    for(const auto& gpu : gpu_cads_) {
      const SceneCad& cad = scene.cads[gpu.cad_index];
      MaterialUniforms material{};
      CopyVector(cad.albedo, 1.f, material.albedo);
      material.material[0] = cad.metallic;
      material.material[1] = cad.roughness;
      material.material[3] = 1.f;
      material.layers[0] = material.layers[1] = material.layers[2] = -1;
      material.layers[3] = 0; // no holes
      CopySurfaces(SceneMesh(), material.variation, material.surface_layers,
                   material.surface);
      // a flexible body's with its stress drawn: colored by it (cad.tese)
      if(gpu.flex >= 0 && cad.flex_mesh >= 0 &&
         size_t(cad.flex_mesh) < gpu_meshes_.size() &&
         gpu_meshes_[size_t(cad.flex_mesh)].flex_shown.stress !=
           FlexUpdate::Stress::kNone) {
        material.flex[0] = 1.f;
      }
      batch->updateDynamicBuffer(
        material_ubo_.get(),
        quint32(scene.meshes.size() + gpu.cad_index) * material_stride_,
        sizeof(material), &material);
      std::vector<InstanceAttributes> instances(cad.bodies.size());
      for(size_t i = 0; i < instances.size(); i++) {
        // the pose, its rotation scaled by the CAD's scale (zero: hidden,
        // or a flexible body drawn by its mesh's surface)
        const bool shown =
          is_body_shown(cad.bodies[i]) &&
          (cad.flex_mesh < 0 ||
           (!is_flex_mesh_surface(cad.bodies[i]) &&
            !is_flex_cad_covered(int(gpu.cad_index), cad.bodies[i])));
        const float scale = shown ? cad.scale : 0.f;
        CopyMatrix(poses_.bodies[cad.bodies[i]], instances[i].model);
        for(int c = 0; c < 3; c++) {
          for(int r = 0; r < 3; r++) {
            instances[i].model[4 * c + r] *= scale;
          }
        }
      }
      batch->updateDynamicBuffer(
        gpu.instances.get(), 0,
        quint32(instances.size() * sizeof(InstanceAttributes)),
        instances.data());
    }
    const QMatrix4x4 projection = camera_.get_projection_matrix(aspect);
    CadUniforms u{};
    u.tessellation[0] =
      0.5f * float(size.height()) * std::fabs(projection(1, 1));
    u.tessellation[1] = kCadPixelsPerEdge;
    u.tessellation[2] = kCadMaximumLevel;
    u.tessellation[3] = kCadSagittaPixels;
    u.edges[0] = kCadEdgeHalfWidth;
    u.edges[1] = kCadEdgeDarkening;
    u.edges[2] = kCadTrimWidening;
    batch->updateDynamicBuffer(cad_ubo_.get(), 0, sizeof(u), &u);
  }

  // terrains: pose, size and the tessellation density for this view
  const bool tessellate = terrain_pipeline_ && have_poses;
  if(tessellate) {
    const Scene& scene = simulation_->get_scene();
    const QMatrix4x4 projection = camera_.get_projection_matrix(aspect);
    // pixels per unit angle at the center of the view
    const float pixels_per_angle =
      0.5f * float(size.height()) * std::fabs(projection(1, 1));
    // the planes of the view, a point p in it where n . p + w >= 0
    QVector4D view_planes[6];
    for(int k = 0; k < 3; k++) {
      view_planes[2 * k] = view_projection.row(3) + view_projection.row(k);
      view_planes[2 * k + 1] = view_projection.row(3) - view_projection.row(k);
    }
    const ksl_vec3f_t eye = camera_.get_position();
    for(auto& gpu : gpu_terrains_) {
      const SceneTerrain& terrain = scene.terrains[gpu.terrain_index];
      if(terrain.tile_size > 0 && !gpu.tree.empty()) {
        // the eye and the planes in the terrain frame, and the patches in
        // view for them
        ksl_vec3f_t local_eye;
        ksl_product_dinvvf(&terrain.pose, &eye, &local_eye);
        float planes[6][4];
        for(int k = 0; k < 6; k++) {
          const ksl_vec3f_t n = ksl_vec3f(
            view_planes[k].x(), view_planes[k].y(), view_planes[k].z());
          ksl_vec3f_t local_n;
          ksl_product_drinvvf(&terrain.pose.R, &n, &local_n);
          planes[k][0] = local_n.x;
          planes[k][1] = local_n.y;
          planes[k][2] = local_n.z;
          planes[k][3] = ksl_dot_vvf(&n, &terrain.pose.t) + view_planes[k].w();
        }
        SelectTerrainPatches(gpu, terrain, local_eye, planes, pixels_per_angle);
        gpu.patch_count = int(gpu.drawn.size() / 2);
        const int32_t header[4] = {int32_t(terrain.tile_table.size()), 0,
                                   gpu.patch_count, gpu.atlas_row};
        batch->uploadStaticBuffer(gpu.tiles.get(), 0, sizeof(header), header);
        if(!gpu.drawn.empty()) {
          batch->uploadStaticBuffer(
            gpu.tiles.get(), quint32(gpu.table_size * sizeof(int32_t)),
            quint32(gpu.drawn.size() * sizeof(int32_t)), gpu.drawn.data());
        }
      }
      TerrainUniforms u{};
      CopyMatrix(terrain.pose, u.pose);
      u.extent[0] = terrain.x_extent();
      u.extent[1] = terrain.y_extent();
      u.extent[2] = float(gpu.patches_x);
      u.extent[3] = float(gpu.patches_y);
      u.tessellation[0] = pixels_per_angle;
      u.tessellation[1] = kTerrainPixelsPerEdge;
      u.tessellation[2] = kTerrainMaximumLevel;
      u.scale[0] = terrain.x_scale;
      u.scale[1] = terrain.y_scale;
      u.samples[0] = terrain.width;
      u.samples[1] = terrain.height;
      u.samples[2] = terrain.bicubic                            ? 1
                     : terrain.deformable && smooth_terrain_ ? 2
                                                             : 0;
      u.samples[3] = terrain.tile_size;
      u.tessellation[3] = float(kTerrainPatchCells);
      const int levels =
        std::min(int(terrain.levels.size()), kMaxTerrainLevels);
      for(int l = 0; l < levels; l++) {
        const SceneTerrain::Level& level = terrain.levels[size_t(l)];
        u.levels[l][0] = level.width;
        u.levels[l][1] = level.height;
        u.levels[l][2] = level.tiles_x;
        u.levels[l][3] = level.table;
      }
      u.level_count[0] = terrain.tile_size > 0 ? std::max(levels, 1) : 1;
      batch->updateDynamicBuffer(gpu.uniforms.get(), 0, sizeof(u), &u);
    }
  }

  // the depth about the lamps given shadows, in a pass before the scene's
  batch = RenderLampShadows(cb, batch);
  batch = UploadFrameAxes(batch, view_projection, false);
  // the surface over the particles: its depth before the render pass
  const bool particle_surface =
    have_poses && particle_surface_ && fluid_pipeline_ &&
    RenderFluidDepth(cb, batch, view_projection, aspect);
  // a liquid over the whole opaque scene, where it can read the scene
  const bool liquid = particle_surface && is_liquid() && liquid_pipeline_ &&
                      UpdateLiquidResume();

  batch = UploadOverlay(batch);
  batch = UploadStars(batch, view_projection, size, false);
  cb->beginPass(get_render_target(), QColor(0, 0, 0), {1.0f, 0}, batch);
  const QRhiViewport viewport(0, 0, float(size.width()), float(size.height()));
  const QRhiCommandBuffer::DynamicOffset zero_offset(1, 0);

  cb->setGraphicsPipeline(sky_pipeline_.get());
  cb->setViewport(viewport);
  cb->setShaderResources(raster_bindings_.get(), 1, &zero_offset);
  cb->draw(6);
  // the stars over the sky, under the surfaces drawn next
  DrawStars(cb, false);

  // one instanced draw per mesh, either those that hide what is behind
  // them or those that let light through (Scene::meshes opacity below 1);
  // the particles colored by their speed (set_particle_speed_colors) in both:
  // the nearly opaque ones (level_solid) hiding what is behind them, the
  // others let through
  auto draw_meshes = [&](bool transparent) {
    QRhiGraphicsPipeline* const base =
      transparent ? transparent_pipeline_.get() : mesh_pipeline_.get();
    QRhiGraphicsPipeline* pipeline = nullptr;
    const Scene& scene = simulation_->get_scene();
    for(size_t i = 0; i < gpu_meshes_.size(); i++) {
      const GpuMesh& gpu = gpu_meshes_[i];
      const bool tinted = gpu.particles && particle_speed_colors_;
      if(gpu.drawn_count == 0 ||
         (tessellate && scene.meshes[i].terrain >= 0 &&
          std::any_of(gpu_terrains_.begin(), gpu_terrains_.end(),
                      [&](const GpuTerrain& t) {
                        return t.terrain_index == scene.meshes[i].terrain;
                      })) ||
         (!tinted && (scene.meshes[i].opacity < 1.f) != transparent)) {
        continue; // terrains are tessellated below
      }
      QRhiGraphicsPipeline* const wanted =
        tinted && !transparent ? dem_particle_pipeline_.get() : base;
      int bound = -1;
      if(wanted != pipeline) {
        pipeline = wanted;
        cb->setGraphicsPipeline(pipeline);
        cb->setViewport(viewport);
      }
      if(gpu.has_cad && cad_pipeline_ &&
         !is_flex_mesh_surface(
           scene.instances[gpu.first_instance].body_index)) {
        continue; // a flexible body's CAD is drawn below, deformed
      }
      // the mesh, then each of its levels of detail, for its instances,
      // each with its material (an impostor's its own)
      for(size_t l = 0; l < gpu.level_count.size(); l++) {
        // the instances of the level drawn in this pass
        uint32_t skip = 0, count = gpu.level_count[l];
        if(tinted) {
          skip = transparent ? gpu.level_solid[l] : 0u;
          count = transparent ? gpu.level_count[l] - gpu.level_solid[l]
                              : gpu.level_solid[l];
        }
        if(count == 0) {
          continue;
        }
        const int material =
          l == 0 || scene.meshes[i].lods[l - 1].material < 0
            ? int(i)
            : scene.meshes[i].lods[l - 1].material;
        if(material != bound) {
          const QRhiCommandBuffer::DynamicOffset offset(
            1, quint32(material) * material_stride_);
          cb->setShaderResources(raster_bindings_.get(), 1, &offset);
          bound = material;
        }
        QRhiBuffer* vertices =
          l == 0 ? gpu.vertices.get() : gpu.lods[l - 1].vertices.get();
        QRhiBuffer* indices =
          l == 0 ? gpu.indices.get() : gpu.lods[l - 1].indices.get();
        const quint32 index_count =
          l == 0 ? gpu.index_count : gpu.lods[l - 1].index_count;
        const QRhiCommandBuffer::VertexInput inputs[2] = {
          {vertices, 0},
          {instance_buffer_.get(),
           (gpu.level_first[l] + skip) *
             quint32(sizeof(InstanceAttributes))}};
        cb->setVertexInput(0, 2, inputs, indices, 0,
                           QRhiCommandBuffer::IndexUInt32);
        cb->drawIndexed(index_count, count);
      }
    }
  };
  if(have_poses) {
    draw_meshes(false);
  }

  if(liquid) {
    // drawn over the opaque scene, below
  } else if(particle_surface) {
    // with the material of the first particles' sphere
    const Scene& scene = simulation_->get_scene();
    const int mesh_index = scene.particles[0].mesh_index;
    const QRhiCommandBuffer::DynamicOffset offset(
      1, quint32(mesh_index) * material_stride_);
    cb->setGraphicsPipeline(fluid_pipeline_.get());
    cb->setViewport(viewport);
    cb->setShaderResources(fluid_bindings_.get(), 1, &offset);
    cb->draw(6);
  } else if(have_poses && particle_pipeline_) {
    const Scene& scene = simulation_->get_scene();
    bool bound = false;
    for(const auto& gpu : gpu_particles_) {
      if(gpu.count == 0 || !gpu.centers ||
         !is_particles_shown(gpu.particles_index)) {
        continue;
      }
      if(!bound) {
        cb->setGraphicsPipeline(particle_pipeline_.get());
        cb->setViewport(viewport);
        bound = true;
      }
      const int mesh_index = scene.particles[gpu.particles_index].mesh_index;
      const GpuMesh& mesh = gpu_meshes_[size_t(mesh_index)];
      const QRhiCommandBuffer::DynamicOffset offset(
        1, quint32(mesh_index) * material_stride_);
      cb->setShaderResources(raster_bindings_.get(), 1, &offset);
      const QRhiCommandBuffer::VertexInput inputs[2] = {
        {mesh.vertices.get(), 0}, {gpu.centers.get(), 0}};
      cb->setVertexInput(0, 2, inputs, mesh.indices.get(), 0,
                         QRhiCommandBuffer::IndexUInt32);
      cb->drawIndexed(mesh.index_count, gpu.count);
    }
  }

  if(tessellate) {
    const Scene& scene = simulation_->get_scene();
    cb->setGraphicsPipeline(terrain_pipeline_.get());
    cb->setViewport(viewport);
    for(const auto& gpu : gpu_terrains_) {
      const int mesh_index = scene.terrains[gpu.terrain_index].mesh_index;
      bool shown = false; // as the instances of its mesh
      for(const SceneInstance& instance : scene.instances) {
        shown = shown || (instance.mesh_index == mesh_index &&
                          is_body_shown(instance.body_index));
      }
      if(!is_mesh_shown(mesh_index)) {
        shown = false;
      }
      if(!shown) {
        continue;
      }
      const QRhiCommandBuffer::DynamicOffset offset(1, quint32(mesh_index) *
                                                         material_stride_);
      cb->setShaderResources(gpu.bindings.get(), 1, &offset);
      if(gpu.patch_count > 0) {
        cb->draw(4, quint32(gpu.patch_count));
      }
    }
  }

  if(draw_cad) {
    const Scene& scene = simulation_->get_scene();
    cb->setGraphicsPipeline(cad_pipeline_.get());
    cb->setViewport(viewport);
    for(const auto& gpu : gpu_cads_) {
      const SceneCad& cad = scene.cads[gpu.cad_index];
      const QRhiCommandBuffer::DynamicOffset offset(
        1, quint32(scene.meshes.size() + gpu.cad_index) * material_stride_);
      cb->setShaderResources(gpu.bindings.get(), 1, &offset);
      const QRhiCommandBuffer::VertexInput input(gpu.instances.get(), 0);
      cb->setVertexInput(0, 1, &input);
      cb->draw(quint32(4 * cad.patches.size()), quint32(cad.bodies.size()));
    }
  }

  // the edges of flexible bodies' elements, and their constrained nodes,
  // over the surface drawn: indices into the meshes' vertices as deformed
  auto draw_over = [&](QRhiGraphicsPipeline* pipeline,
                       std::unique_ptr<QRhiBuffer> GpuMesh::*indices,
                       uint32_t GpuMesh::*count,
                       const std::vector<bool>& bodies) {
    if(!have_poses || !pipeline) {
      return;
    }
    const Scene& scene = simulation_->get_scene();
    bool bound = false;
    for(size_t i = 0; i < gpu_meshes_.size(); i++) {
      const GpuMesh& gpu = gpu_meshes_[i];
      if(gpu.*count == 0 || gpu.instance_count == 0) {
        continue;
      }
      const int body = scene.instances[gpu.first_instance].body_index;
      if(body >= static_cast<int>(bodies.size()) || !bodies[size_t(body)]) {
        continue;
      }
      if(!bound) {
        cb->setGraphicsPipeline(pipeline);
        cb->setViewport(viewport);
        bound = true;
      }
      const QRhiCommandBuffer::DynamicOffset offset(
        1, quint32(i) * material_stride_);
      cb->setShaderResources(raster_bindings_.get(), 1, &offset);
      const QRhiCommandBuffer::VertexInput inputs[2] = {
        {gpu.vertices.get(), 0},
        {instance_buffer_.get(),
         gpu.first_instance * quint32(sizeof(InstanceAttributes))}};
      cb->setVertexInput(0, 2, inputs, (gpu.*indices).get(), 0,
                         QRhiCommandBuffer::IndexUInt32);
      cb->drawIndexed(gpu.*count, gpu.instance_count);
    }
  };
  draw_over(edges_pipeline_.get(), &GpuMesh::edge_indices,
            &GpuMesh::edge_index_count, flex_mesh_edges_);
  draw_over(spider_pipeline_.get(), &GpuMesh::spider_indices,
            &GpuMesh::spider_index_count, flex_constrained_nodes_);
  draw_over(points_pipeline_.get(), &GpuMesh::point_indices,
            &GpuMesh::point_index_count, flex_constrained_nodes_);

  if(floor_enabled_ && have_poses) {
    cb->setGraphicsPipeline(floor_pipeline_.get());
    cb->setViewport(viewport);
    cb->setShaderResources(raster_bindings_.get(), 1, &zero_offset);
    cb->draw(6);
  }
  if(liquid) {
    RenderLiquid(cb, viewport);
  }
  if(have_poses) {
    draw_meshes(true);
  }
  DrawFrameAxes(cb, viewport);
  DrawOverlay(cb, viewport);
  cb->endPass();
}

bool shift::gui::Viewport::RenderFluidDepth(
  QRhiCommandBuffer* cb, QRhiResourceUpdateBatch*& batch,
  const QMatrix4x4& view_projection, float aspect) {
  const Scene& scene = simulation_->get_scene();
  float radius = 0.f;
  bool any = false;
  for(const auto& gpu : gpu_particles_) {
    if(gpu.count > 0 && gpu.centers && is_particles_shown(gpu.particles_index)) {
      any = true;
      radius = std::max(radius, scene.particles[gpu.particles_index].radius);
    }
  }
  if(!any || !fluid_depth_[0] ||
     fluid_depth_[0]->pixelSize() != output_size_) {
    return false;
  }
  const QSize size = output_size_;
  const QMatrix4x4 projection = camera_.get_projection_matrix(aspect);
  FluidUniforms u{};
  CopyMatrix(view_projection, u.view_projection);
  CopyMatrix(view_projection.inverted(), u.inverse_view_projection);
  CopyVector(camera_.get_position(), rhi_->isClipDepthZeroToOne() ? 1.f : 0.f,
             u.camera_position);
  CopyVector(Normalized(camera_.get_forward()), 0.f, u.camera_forward);
  u.particles[0] = radius;
  u.particles[1] = 0.5f * float(size.height()) * std::fabs(projection(1, 1));
  u.filter_params[0] = kFluidBlurRadius * radius;
  u.filter_params[1] = kFluidBlurRange * radius;
  u.filter_params[2] = kFluidBlurMaxPixels;
  SectionUniforms(u.section);
  if(is_liquid()) {
    // the first particles' optics
    const SceneParticles& liquid = scene.particles[0];
    const ksl_vec3f_t indices = LiquidOptics::ChannelIndices(
      liquid.refractive_index, liquid.abbe_number);
    u.liquid[0] = 1.f;
    u.liquid[1] = kLiquidRoughness;
    for(int k = 0; k < 3; k++) {
      u.indices[k] = indices.at[k];
      u.absorption[k] = liquid.absorption.at[k];
    }
    u.indices[3] = liquid.refractive_index;
    if(liquid.still) {
      u.still[0] = liquid.still_level;
      u.still[1] = 1.f;
      u.still[2] = liquid.still_blend;
      CopyArray(liquid.still_extent, u.still_extent);
      CopyArray(liquid.still_box, u.still_box);
      float area[4];
      WaveUniforms(u.wave_grid, u.wave_dims, area);
    }
  }
  batch->updateDynamicBuffer(fluid_ubo_.get(), 0, sizeof(u), &u);
  for(int k = 0; k < kFluidBlurLevels; k++) {
    const float level[4] = {float(kFluidBlurStrides[k]), 0.f, 0.f, 0.f};
    batch->updateDynamicBuffer(fluid_level_ubo_.get(),
                               quint32(k) * fluid_level_stride_,
                               sizeof(level), level);
  }

  const QRhiViewport viewport(0, 0, float(size.width()), float(size.height()));
  cb->beginPass(fluid_sphere_target_.get(), QColor(0, 0, 0, 0), {1.0f, 0},
                batch);
  batch = nullptr; // submitted with the first pass
  cb->setGraphicsPipeline(fluid_sphere_pipeline_.get());
  cb->setViewport(viewport);
  cb->setShaderResources(fluid_sphere_bindings_.get());
  for(const auto& gpu : gpu_particles_) {
    if(gpu.count == 0 || !gpu.centers ||
       !is_particles_shown(gpu.particles_index)) {
      continue;
    }
    const QRhiCommandBuffer::VertexInput input(gpu.centers.get(), 0);
    cb->setVertexInput(0, 1, &input);
    cb->draw(6, gpu.count);
  }
  cb->endPass();

  for(int level = 0; level < kFluidBlurLevels; level++) {
    // from [0] into [1], and back
    const int k = level % 2;
    const QRhiCommandBuffer::DynamicOffset offset(
      2, quint32(level) * fluid_level_stride_);
    cb->beginPass(fluid_blur_target_[1 - k].get(), QColor(0, 0, 0, 0),
                  {1.0f, 0});
    cb->setGraphicsPipeline(fluid_blur_pipeline_[k].get());
    cb->setViewport(viewport);
    cb->setShaderResources(fluid_blur_bindings_[k].get(), 1, &offset);
    cb->draw(6);
    cb->endPass();
  }
  return true;
}

/* the BVH over the world boxes of records (RtInstance), its leaves naming
the instances of indices (one per record), its nodes from first on in the
buffer of the instances' BVHs */
static std::vector<shift::gui::BvhNode> InstanceBvh(
  const std::vector<const shift::gui::RtInstance*>& records,
  const std::vector<int>& indices, int first) {
  std::vector<float> box_min(4 * records.size()), box_max(4 * records.size());
  for(size_t k = 0; k < records.size(); k++) {
    std::copy(records[k]->box_min, records[k]->box_min + 4, &box_min[4 * k]);
    std::copy(records[k]->box_max, records[k]->box_max + 4, &box_max[4 * k]);
  }
  std::vector<shift::gui::BvhNode> nodes =
    shift::gui::BuildBoxBvh(box_min, box_max);
  for(auto& node : nodes) {
    if(node.triangle_count >= 0) {
      node.right_or_first = indices[size_t(node.right_or_first)];
    } else {
      node.right_or_first += first;
    }
  }
  return nodes;
}

bool shift::gui::Viewport::may_move(int i) const {
  const Scene& scene = simulation_->get_scene();
  const SceneInstance& instance = rt_instance_list_[size_t(i)];
  if(instance.body_index != 0 || !instance.is_placed() ||
     instance.mesh_index >= static_cast<int>(scene.meshes.size())) {
    return true;
  }
  const SceneMesh& mesh = scene.meshes[size_t(instance.mesh_index)];
  return mesh.glow_light >= 0 || mesh.deformable || mesh.terrain >= 0;
}

void shift::gui::Viewport::UploadCameraLods(QRhiResourceUpdateBatch* batch) {
  const Scene& scene = simulation_->get_scene();
  const size_t meshes = scene.meshes.size();
  const size_t total = meshes + scene.cads.size();
  auto structure = [&](int root) {
    return hardware_scene_ ? hardware_->structure_of_root(root) : -1;
  };
  std::vector<RtCameraLod> lods;
  rt_camera_lod_first_.assign(total, 0);
  rt_camera_lod_count_.assign(total, 1);
  for(size_t m = 0; m < total; m++) {
    rt_camera_lod_first_[m] = static_cast<int>(lods.size());
    const std::vector<int>* roots =
      m < rt_lod_roots_.size() && !rt_lod_roots_[m].empty() ? &rt_lod_roots_[m]
                                                            : nullptr;
    // the mesh itself, with its own textures, then its levels with theirs
    // (an impostor's its own)
    RtCameraLod own;
    own.lod[0] = roots ? (*roots)[0] : m < rt_roots_.size() ? rt_roots_[m] : -1;
    float unused[4];
    if(m < meshes) {
      CopyMaterial(scene.meshes[m], unused, own.lod + 1);
    }
    own.structure = structure(own.lod[0]);
    lods.push_back(own);
    if(roots) {
      const SceneMesh& mesh = scene.meshes[m];
      for(size_t k = 0; k < mesh.lods.size() && k + 1 < roots->size(); k++) {
        RtCameraLod level;
        level.lod[0] = (*roots)[k + 1];
        CopyMaterial(LodMaterial(scene, int(m), int(k + 1)), unused,
                     level.lod + 1);
        level.max_pixels = mesh.lods[k].max_pixels;
        level.structure = structure(level.lod[0]);
        lods.push_back(level);
      }
    }
    rt_camera_lod_count_[m] =
      static_cast<int>(lods.size()) - rt_camera_lod_first_[m];
  }
  rt_camera_lod_buffer_.reset(rhi_->newBuffer(
    QRhiBuffer::Immutable, QRhiBuffer::StorageBuffer,
    quint32(std::max<size_t>(lods.size(), 1) * sizeof(RtCameraLod))));
  rt_camera_lod_buffer_->create();
  if(!lods.empty()) {
    batch->uploadStaticBuffer(rt_camera_lod_buffer_.get(), 0,
                              quint32(lods.size() * sizeof(RtCameraLod)),
                              lods.data());
  }
}

void shift::gui::Viewport::FillInstance(int i, RtInstance& record) const {
  const Scene& scene = simulation_->get_scene();
  const SceneInstance& instance = rt_instance_list_[size_t(i)];
  const int mesh_count = static_cast<int>(scene.meshes.size());
  record = RtInstance{};
  if(instance.mesh_index < mesh_count) {
    const SceneMesh& mesh = scene.meshes[instance.mesh_index];
    CopyVector(mesh.albedo, mesh.normal_scale, record.albedo);
    CopyMaterial(mesh, record.material, record.offsets + 1);
    record.optical[0] = mesh.opacity;
    CopyEmission(scene, mesh, poses_, record.optical + 1);
    CopySurfaces(mesh, record.variation, record.surface_layers,
                 record.surface);
    // the tracer takes the opacity from optical: w the retroreflective share
    record.variation[3] = mesh.retroreflective;
    if(mesh.deformable && size_t(instance.mesh_index) < gpu_meshes_.size() &&
       gpu_meshes_[size_t(instance.mesh_index)].flex_shown.stress !=
         FlexUpdate::Stress::kNone) {
      record.flex[0] = 1.f;
    }
    // placed scenery is traced as far as it is drawn, fading out over the
    // last kReachFade of it
    if(instance.is_placed()) {
      record.reach[0] = MeshReach(mesh);
      record.reach[1] = kReachFade * record.reach[0];
    }
  } else {
    // CAD geometry: its triangles are scaled, its faces may have colors
    const int c = instance.mesh_index - mesh_count;
    const SceneCad& cad = scene.cads[size_t(c)];
    CopyVector(cad.albedo, 1.f, record.albedo);
    record.material[0] = cad.metallic;
    record.material[1] = cad.roughness;
    record.material[2] = 0.f;
    record.material[3] = 1.f;
    record.optical[0] = cad.opacity;
    record.offsets[1] = record.offsets[2] = record.offsets[3] = -1;
    CopySurfaces(SceneMesh(), record.variation, record.surface_layers,
                 record.surface);
    // a flexible body's: its triangles' motion
    int flex = -1;
    for(const auto& gpu : gpu_cads_) {
      if(gpu.cad_index == c && gpu.flex >= 0) {
        flex = gpu.flex;
      }
    }
    for(const auto& rt : pick_flex_) {
      if(flex >= 0 && rt.cad == c && flex_gpu_->is_ray_traced(flex)) {
        record.flex[1] = float(rt.motion_base - rt.first_triangle);
        record.flex[2] = 1.f;
        // its stress drawn: colored by it (flex_cad.comp)
        if(size_t(cad.flex_mesh) < gpu_meshes_.size() &&
           gpu_meshes_[size_t(cad.flex_mesh)].flex_shown.stress !=
             FlexUpdate::Stress::kNone) {
          record.flex[0] = 1.f;
        }
      }
    }
    record.camera[2] |= 1;
  }
  record.offsets[0] = rt_roots_[instance.mesh_index];
  record.lods[0] = 1;
  for(int k = 1; k < 4; k++) {
    record.lods[k] = record.offsets[k];
  }
  for(int k = 0; k < 4; k++) {
    record.lod_roots[k] = record.offsets[0];
    record.lod_errors[k] = 0.f;
  }
  if(size_t(instance.mesh_index) < rt_lod_roots_.size() &&
     !rt_lod_roots_[instance.mesh_index].empty()) {
    const SceneMesh& mesh = scene.meshes[instance.mesh_index];
    const std::vector<int>& roots = rt_lod_roots_[instance.mesh_index];
    // shadow and bounce rays: the mesh and its simplified levels (not the
    // impostors, which show it to the camera only), with their errors in
    // the world
    ksl_vec3f_t sides;
    ksl_subtract_vvf(&mesh.bounds_max, &mesh.bounds_min, &sides);
    const float extent =
      std::max({sides.x, sides.y, sides.z}) * instance.scale;
    int count = 1;
    for(size_t k = 0; k < mesh.lods.size() && count < 4; k++) {
      if(mesh.lods[k].material >= 0) {
        continue;
      }
      record.lod_roots[count] = roots[k + 1];
      record.lod_errors[count] = mesh.lods[k].error * extent;
      count++;
    }
    record.lods[0] = count;
  }
  // camera rays: the level the rasterizer draws (CameraEntry in
  // camera_lod.glsl)
  if(size_t(instance.mesh_index) < rt_camera_lod_first_.size()) {
    record.camera[0] = rt_camera_lod_first_[size_t(instance.mesh_index)];
    record.camera[1] = rt_camera_lod_count_[size_t(instance.mesh_index)];
  } else {
    record.camera[1] = 0;
  }
  record.camera[3] =
    hardware_scene_ ? hardware_->structure_of_root(record.lod_roots[0]) : -1;
  float tint[4];
  if(instance.mesh_index < mesh_count && ParticleTint(scene, instance, tint)) {
    // a particle colored by its speed: that color, untextured, and seen
    // through as much as it is not opaque
    for(int k = 0; k < 3; k++) {
      record.albedo[k] = SrgbToLinear(tint[k]);
    }
    record.optical[0] = tint[3];
    record.offsets[1] = record.lods[1] = -1;
  }
  // whether it is drawn, as is_instance_drawn tells
  record.owner[0] = instance.body_index;
  record.owner[1] = rt_visibility_bodies_ + instance.mesh_index;
  // the body's wetness grid + 1, 0 none (wet.glsl)
  record.owner[3] = wet_ ? wet_->GridOf(instance.body_index) : 0;
  if(instance.mesh_index < mesh_count) {
    const size_t m = size_t(instance.mesh_index);
    record.owner[2] = m < gpu_meshes_.size() && gpu_meshes_[m].has_cad ? 1 : 0;
  } else {
    const size_t c = size_t(instance.mesh_index - mesh_count);
    record.owner[2] = scene.cads[c].flex_mesh >= 0 ? 2 : 0;
  }
}

void shift::gui::Viewport::UploadVisibility(QRhiResourceUpdateBatch* batch) {
  const Scene& scene = simulation_->get_scene();
  const size_t meshes = scene.meshes.size();
  std::vector<uint32_t> visibility(size_t(rt_visibility_bodies_) + meshes +
                                   scene.cads.size());
  for(int b = 0; b < rt_visibility_bodies_; b++) {
    visibility[size_t(b)] = (is_body_shown(b) ? 1u : 0u) |
                            (is_flex_mesh_surface(b) ? 2u : 0u);
  }
  for(size_t m = 0; m < meshes + scene.cads.size(); m++) {
    const bool shown =
      m < meshes ? is_mesh_shown(int(m))
                 : scene.cads[m - meshes].bodies.empty() ||
                     !is_flex_cad_covered(
                       int(m - meshes), scene.cads[m - meshes].bodies[0]);
    visibility[size_t(rt_visibility_bodies_) + m] = shown ? 1u : 0u;
  }
  batch->uploadStaticBuffer(rt_visibility_buffer_.get(), 0,
                            quint32(visibility.size() * sizeof(uint32_t)),
                            visibility.data());
}

void shift::gui::Viewport::PoseInstance(int i, const ksl_SE3f_t& pose,
                                        const ksl_SE3f_t& previous,
                                        RtInstance& record) const {
  const Scene& scene = simulation_->get_scene();
  const SceneInstance& instance = rt_instance_list_[size_t(i)];
  const int mesh_count = static_cast<int>(scene.meshes.size());
  // scenery is scaled before it is placed
  const float scale = instance.scale;
  CopyScaledMatrix(pose, scale, record.body_to_world);
  CopyInverseScaledMatrix(pose, scale, record.world_to_body);
  CopyScaledMatrix(previous, scale, record.previous_body_to_world);
  // the box of the mesh or CAD geometry, and of the sphere about it that
  // the camera's level of detail follows (LodPixels)
  ksl_vec3f_t own_min, own_max;
  ksl_vec3f_t bounds_min, bounds_max;
  if(instance.mesh_index < mesh_count) {
    const SceneMesh& mesh = scene.meshes[instance.mesh_index];
    own_min = bounds_min = mesh.bounds_min;
    own_max = bounds_max = mesh.bounds_max;
    // a flexible body's: a box that holds its deformation
    if(size_t(instance.mesh_index) < gpu_meshes_.size()) {
      const GpuMesh& gpu = gpu_meshes_[size_t(instance.mesh_index)];
      if(flex_gpu_ && flex_gpu_->is_ray_traced(gpu.flex)) {
        flex_gpu_->get_bounds(gpu.flex, bounds_min, bounds_max);
      }
    }
    ksl_vec3f_scale(&bounds_min, scale);
    ksl_vec3f_scale(&bounds_max, scale);
    for(const auto& bend : rt_bend_meshes_) {
      // a bendable mesh's box is that of its refitted BVH, scaled
      if(bend.mesh == instance.mesh_index &&
         bend.first_node < static_cast<int>(pick_nodes_.size())) {
        const BvhNode& root = pick_nodes_[bend.first_node];
        bounds_min =
          ksl_vec3f(root.box_min[0], root.box_min[1], root.box_min[2]);
        bounds_max =
          ksl_vec3f(root.box_max[0], root.box_max[1], root.box_max[2]);
        ksl_vec3f_scale(&bounds_min, scale);
        ksl_vec3f_scale(&bounds_max, scale);
      }
    }
    for(const auto& terrain : rt_terrains_) {
      // a deformable terrain's box is that of its refitted BVH
      if(terrain.mesh == instance.mesh_index &&
         terrain.first_node < static_cast<int>(pick_nodes_.size())) {
        const BvhNode& root = pick_nodes_[terrain.first_node];
        bounds_min =
          ksl_vec3f(root.box_min[0], root.box_min[1], root.box_min[2]);
        bounds_max =
          ksl_vec3f(root.box_max[0], root.box_max[1], root.box_max[2]);
      }
    }
  } else {
    const int c = instance.mesh_index - mesh_count;
    const SceneCad& cad = scene.cads[size_t(c)];
    own_min = bounds_min = cad.bounds_min;
    own_max = bounds_max = cad.bounds_max;
    // a flexible body's: a box that holds its deformation
    for(const auto& gpu : gpu_cads_) {
      if(gpu.cad_index == c && gpu.flex >= 0) {
        flex_gpu_->get_bounds(gpu.flex, bounds_min, bounds_max);
      }
    }
    ksl_vec3f_scale(&bounds_min, scale);
    ksl_vec3f_scale(&bounds_max, scale);
  }
  TransformBox(pose, bounds_min, bounds_max, record.box_min, record.box_max);
  ksl_vec3f_t local, center, side;
  ksl_add_vvf(&own_min, &own_max, &local);
  ksl_vec3f_scale(&local, 0.5f * scale);
  ksl_product_dvf(&pose, &local, &center);
  ksl_subtract_vvf(&own_max, &own_min, &side);
  CopyVector(center, 0.5f * ksl_vec3f_l2norm(&side) * scale, record.sphere);
}

int shift::gui::Viewport::ActiveBound(const float camera[3]) const {
  // as OutOfReach in camera_lod.glsl, a little looser, so as never to
  // count fewer than the shader finds
  int active = rt_always_active_;
  for(const ReachSphere& s : rt_reach_spheres_) {
    const float dx = s.x - camera[0], dy = s.y - camera[1],
                dz = s.z - camera[2];
    const float near = s.reach + s.radius + 1.f;
    if(dx * dx + dy * dy + dz * dz < near * near * 1.001f) {
      active++;
    }
  }
  return active;
}

void shift::gui::Viewport::UploadInstances(QRhiResourceUpdateBatch* batch) {
  const int count = static_cast<int>(rt_instance_list_.size());
  std::vector<RtInstance> records(size_t(std::max(count, 1)));
  rt_moving_.clear();
  rt_moving_records_.clear();
  rt_moving_poses_.clear();
  rt_moving_moved_.clear();
  std::vector<int> scenery;
  std::vector<const RtInstance*> scenery_records;
  for(int i = 0; i < count; i++) {
    const SceneInstance& instance = rt_instance_list_[size_t(i)];
    const ksl_SE3f_t pose =
      Placed(poses_.bodies[instance.body_index], instance);
    FillInstance(i, records[size_t(i)]);
    PoseInstance(i, pose, pose, records[size_t(i)]);
    if(may_move(i)) {
      rt_moving_.push_back(i);
      rt_moving_records_.push_back(records[size_t(i)]);
      rt_moving_poses_.push_back(pose);
      rt_moving_moved_.push_back(false);
    } else {
      scenery.push_back(i);
      scenery_records.push_back(&records[size_t(i)]);
    }
  }
  // what the top level structure must have room for (ActiveBound): those
  // with a draw distance by their spheres, the others all
  rt_reach_spheres_.clear();
  rt_always_active_ = 0;
  for(int i = 0; i < count; i++) {
    const RtInstance& record = records[size_t(i)];
    if(record.reach[0] > 0.f && !may_move(i)) {
      rt_reach_spheres_.push_back({record.sphere[0], record.sphere[1],
                                   record.sphere[2], record.sphere[3],
                                   record.reach[0]});
    } else {
      rt_always_active_++;
    }
  }
  batch->uploadStaticBuffer(rt_instance_buffer_.get(), 0,
                            quint32(records.size() * sizeof(RtInstance)),
                            records.data());
  // the scenery's BVH first, which stays as it is
  const std::vector<BvhNode> nodes = InstanceBvh(scenery_records, scenery, 0);
  rt_scenery_nodes_ = static_cast<int>(nodes.size());
  if(!nodes.empty()) {
    batch->uploadStaticBuffer(rt_instance_node_buffer_.get(), 0,
                              quint32(nodes.size() * sizeof(BvhNode)),
                              nodes.data());
  }
  rt_moving_nodes_ = 0;
  rt_boxes_changed_ = true; // the BVH of those that may move
  UploadMovingInstances(batch, false);
}

bool shift::gui::Viewport::UploadMovingInstances(
  QRhiResourceUpdateBatch* batch, bool refill) {
  const Scene& scene = simulation_->get_scene();
  bool moved_any = false;
  bool changed = refill || rt_boxes_changed_;
  // runs of consecutive instances uploaded at once
  size_t run = 0, run_count = 0;
  auto flush = [&]() {
    if(run_count > 0) {
      batch->uploadStaticBuffer(
        rt_instance_buffer_.get(),
        quint32(size_t(rt_moving_[run]) * sizeof(RtInstance)),
        quint32(run_count * sizeof(RtInstance)), &rt_moving_records_[run]);
    }
    run_count = 0;
  };
  for(size_t k = 0; k < rt_moving_.size(); k++) {
    const int i = rt_moving_[k];
    const SceneInstance& instance = rt_instance_list_[size_t(i)];
    const ksl_SE3f_t pose =
      Placed(poses_.bodies[instance.body_index], instance);
    // without history (new scene, first frame) the previous pose is the
    // current one
    const ksl_SE3f_t previous = rt_history_valid_ ? rt_moving_poses_[k] : pose;
    const bool moved = !std::equal(std::begin(previous.as_array),
                                   std::end(previous.as_array),
                                   std::begin(pose.as_array));
    // a particle colored by its speed: its color follows its speed, moved or
    // not (ParticleTint)
    const bool tinted = particle_speed_colors_ &&
                        instance.body_index >= scene.body_count;
    // after a frame with motion the record still holds the old previous
    // pose, so it is uploaded once more with previous = current
    if(!(moved || rt_moving_moved_[k] || refill || rt_boxes_changed_ ||
         tinted)) {
      flush();
      continue;
    }
    RtInstance& record = rt_moving_records_[k];
    if(refill || tinted) {
      FillInstance(i, record);
    }
    PoseInstance(i, pose, previous, record);
    rt_moving_poses_[k] = pose;
    rt_moving_moved_[k] = moved;
    moved_any = moved_any || moved;
    changed = true;
    if(run_count > 0 && rt_moving_[run + run_count - 1] + 1 != i) {
      flush();
    }
    if(run_count == 0) {
      run = k;
    }
    run_count++;
  }
  flush();
  rt_boxes_changed_ = false;
  if(changed && !rt_moving_.empty()) {
    // their BVH, after the scenery's
    std::vector<const RtInstance*> records;
    for(const RtInstance& record : rt_moving_records_) {
      records.push_back(&record);
    }
    const std::vector<BvhNode> nodes =
      InstanceBvh(records, rt_moving_, rt_scenery_nodes_);
    rt_moving_nodes_ = static_cast<int>(nodes.size());
    batch->uploadStaticBuffer(
      rt_instance_node_buffer_.get(),
      quint32(size_t(rt_scenery_nodes_) * sizeof(BvhNode)),
      quint32(nodes.size() * sizeof(BvhNode)), nodes.data());
  }
  return moved_any;
}

void shift::gui::Viewport::CreateWaveBuffer() {
  size_t cells = 0;
  if(simulation_) {
    for(const SceneParticles& p : simulation_->get_scene().particles) {
      if(p.liquid && p.still && p.waves) {
        cells = size_t(p.wave_dims[0]) * size_t(p.wave_dims[1]);
        break;
      }
    }
  }
  if(wave_buffer_ && cells == wave_cells_) {
    return;
  }
  wave_cells_ = cells;
  wave_peak_ = 0.f;
  const quint32 bytes = quint32(std::max<size_t>(cells, 4) * sizeof(float));
  wave_buffer_.reset(
    rhi_->newBuffer(QRhiBuffer::Static, QRhiBuffer::StorageBuffer, bytes));
  wave_buffer_->create();
  wave_clear_ = true; // level until the first update
}

/*!
The rectangle of the still water whose caustics are traced is the waves'
grid within the still water's extent, and within caustic_reach of the sides
of the liquid's box if that is not negative.
*/
void shift::gui::Viewport::WaveUniforms(float grid[4], float dims[4],
                                        float area[4]) const {
  for(int k = 0; k < 4; k++) {
    grid[k] = dims[k] = area[k] = 0.f;
  }
  if(!simulation_ || wave_cells_ == 0) {
    return;
  }
  for(const SceneParticles& p : simulation_->get_scene().particles) {
    if(!(p.liquid && p.still && p.waves)) {
      continue;
    }
    grid[0] = p.wave_origin[0];
    grid[1] = p.wave_origin[1];
    grid[2] = p.wave_spacing;
    grid[3] = wave_peak_;
    dims[0] = float(p.wave_dims[0]);
    dims[1] = float(p.wave_dims[1]);
    dims[2] = 1.f;
    area[0] = std::max(p.wave_origin[0], p.still_extent[0]);
    area[1] = std::min(p.wave_origin[0] + float(p.wave_dims[0]) * p.wave_spacing,
                       p.still_extent[1]);
    area[2] = std::max(p.wave_origin[1], p.still_extent[2]);
    area[3] = std::min(p.wave_origin[1] + float(p.wave_dims[1]) * p.wave_spacing,
                       p.still_extent[3]);
    if(p.caustic_reach >= 0.f) {
      area[0] = std::max(area[0], p.still_box[0] - p.caustic_reach);
      area[1] = std::min(area[1], p.still_box[1] + p.caustic_reach);
      area[2] = std::max(area[2], p.still_box[2] - p.caustic_reach);
      area[3] = std::min(area[3], p.still_box[3] + p.caustic_reach);
    }
    return;
  }
}

void shift::gui::Viewport::CreateLiquidBuffers(bool any_liquid) {
  const int voxels = any_liquid ? kLiquidVoxels : 4;
  if(voxels == liquid_voxel_capacity_) {
    return;
  }
  liquid_voxel_capacity_ = voxels;
  liquid_brick_capacity_ = any_liquid ? kLiquidVoxels / 64 : 1;
  caustic_entries_ = any_liquid ? kCausticEntries : 1;
  auto storage = [this](std::unique_ptr<QRhiBuffer>& buffer, quint32 bytes) {
    buffer.reset(rhi_->newBuffer(QRhiBuffer::Static,
                                 QRhiBuffer::StorageBuffer, bytes));
    buffer->create();
  };
  storage(liquid_field_buffer_, quint32(liquid_voxel_capacity_) * 4u);
  storage(liquid_brick_buffer_, quint32(liquid_brick_capacity_) * 16u);
  storage(caustic_buffer_, quint32(caustic_entries_) * 16u);
}

bool shift::gui::Viewport::UpdateLiquid() {
  if(!simulation_ || !liquid_field_buffer_ ||
     liquid_voxel_capacity_ < kLiquidVoxels) {
    liquid_grid_.active = false;
    return false;
  }
  if(!liquid_dirty_) {
    return liquid_grid_.active;
  }
  const Scene& scene = simulation_->get_scene();
  LiquidGrid grid;
  ksl_vec3f_t lo = ksl_vec3f(1e30f, 1e30f, 1e30f);
  ksl_vec3f_t hi = ksl_vec3f(-1e30f, -1e30f, -1e30f);
  for(const auto& gpu : gpu_particles_) {
    if(!gpu.liquid || gpu.count == 0 ||
       !is_particles_shown(gpu.particles_index) ||
       gpu.particles_index >= static_cast<int>(scene.particles.size())) {
      continue;
    }
    if(grid.first < 0) {
      grid.first = gpu.particles_index;
      // the particles' spheres hold their volume, s^3 (AddParticles of
      // simulation.cc): r = s (3 / (4 pi))^(1/3)
      grid.spacing = scene.particles[size_t(gpu.particles_index)].radius /
                     std::cbrt(3.f / (4.f * float(M_PI)));
    }
    for(int c = 0; c < 3; c++) {
      lo.at[c] = std::min(lo.at[c], gpu.box_min.at[c]);
      hi.at[c] = std::max(hi.at[c], gpu.box_max.at[c]);
    }
  }
  if(grid.first < 0 || !(grid.spacing > 0.f)) {
    liquid_grid_ = grid;
    return false;
  }
  // voxels of half the spacing, larger if the grid would hold too many;
  // around the particles, the kernel's support 2h and a voxel, where the
  // field is 0
  float voxel = 0.5f * grid.spacing;
  const float margin = 2.f * 1.3f * liquid_smoothing_ * grid.spacing;
  for(int attempt = 0; attempt < 64; attempt++) {
    long long count = 1;
    long long bricks = 1;
    for(int c = 0; c < 3; c++) {
      const float extent = hi.at[c] - lo.at[c] + 2.f * (margin + voxel);
      grid.dims[c] = std::max(1, int(std::ceil(extent / voxel)));
      grid.bricks[c] = (grid.dims[c] + kLiquidBrick - 1) / kLiquidBrick;
      count *= grid.dims[c];
      bricks *= grid.bricks[c];
    }
    if(count <= liquid_voxel_capacity_ && bricks <= liquid_brick_capacity_) {
      break;
    }
    voxel *= 1.1f;
  }
  for(int c = 0; c < 3; c++) {
    grid.origin[c] = lo.at[c] - margin - voxel;
  }
  grid.voxel = voxel;
  grid.active = true;
  liquid_grid_ = grid;
  return true;
}

void shift::gui::Viewport::DispatchLiquid(QRhiCommandBuffer* cb,
                                          QRhiResourceUpdateBatch*& batch,
                                          int parity) {
  auto pass = [&](QRhiComputePipeline* pipeline,
                  QRhiShaderResourceBindings* bindings, int x, int y) {
    cb->beginComputePass(batch);
    batch = nullptr;
    cb->setComputePipeline(pipeline);
    cb->setShaderResources(bindings);
    cb->dispatch(std::max(x, 1), std::max(y, 1), 1);
    cb->endComputePass();
  };
  // as many groups as kGroups of liquid_field.glsl
  const int strided = 4096;
  pass(liquid_clear_pipeline_.get(), liquid_field_bindings_.get(), strided,
       1);
  if(liquid_dirty_) {
    for(const auto& gpu : gpu_particles_) {
      if(gpu.liquid_bindings && gpu.liquid && gpu.count > 0 &&
         is_particles_shown(gpu.particles_index)) {
        pass(liquid_scatter_pipeline_.get(), gpu.liquid_bindings.get(),
             int((gpu.count + 255u) / 256u), 1);
      }
    }
    // the markers on the walls, by their wetness in the field of the
    // liquid alone
    for(const auto& gpu : gpu_particles_) {
      if(gpu.boundary_bindings && gpu.boundary_wet_bindings && gpu.liquid &&
         gpu.count > 0 && gpu.boundary_count > 0 &&
         is_particles_shown(gpu.particles_index)) {
        pass(liquid_wet_pipeline_.get(), gpu.boundary_wet_bindings.get(),
             int((gpu.boundary_count + 255u) / 256u), 1);
      }
    }
    for(const auto& gpu : gpu_particles_) {
      if(gpu.boundary_bindings && gpu.boundary_wet_bindings && gpu.liquid &&
         gpu.count > 0 && gpu.boundary_count > 0 &&
         is_particles_shown(gpu.particles_index)) {
        pass(liquid_scatter_pipeline_.get(), gpu.boundary_bindings.get(),
             int((gpu.boundary_count + 255u) / 256u), 1);
      }
    }
    pass(liquid_finalize_pipeline_.get(), liquid_wave_bindings_.get(),
         strided, 1);
    const int bricks = liquid_grid_.bricks[0] * liquid_grid_.bricks[1] *
                       liquid_grid_.bricks[2];
    pass(liquid_bricks_pipeline_.get(), liquid_wave_bindings_.get(),
         (bricks + 255) / 256, 1);
  }
  const int side = std::max(photon_side_, kCausticSide);
  pass(rt_pipeline_.get(), rt_photon_bindings_[parity].get(), (side + 7) / 8,
       (side + 7) / 8);
}

void shift::gui::Viewport::RenderRayTraced(QRhiCommandBuffer* cb,
                                           QRhiResourceUpdateBatch* batch) {
  // the ray tracer's images, which the anti-aliasing pass scales up to the
  // target's
  const QSize size = rt_size_;
  const QSize target_size = get_render_target()->pixelSize();
  // new images start at zero, before any pass reads them
  for(QRhiTexture* texture : rt_images_to_clear_) {
    int bytes_per_pixel = 8; // RGBA16F
    switch(texture->format()) {
      case QRhiTexture::RGBA8:
      case QRhiTexture::R32F: bytes_per_pixel = 4; break;
      case QRhiTexture::RGBA32F: bytes_per_pixel = 16; break;
      default: break;
    }
    const QSize s = texture->pixelSize();
    const QByteArray zeros(qsizetype(s.width()) * s.height() * bytes_per_pixel,
                           '\0');
    batch->uploadTexture(
      texture, QRhiTextureUploadEntry(
                 0, 0, QRhiTextureSubresourceUploadDescription(zeros)));
  }
  rt_images_to_clear_.clear();
  const float aspect =
    float(target_size.width()) / float(std::max(target_size.height(), 1));
  const ksl_SE3f_t view = camera_.get_view_matrix();
  const QMatrix4x4 projection =
    rhi_->clipSpaceCorrMatrix() * camera_.get_projection_matrix(aspect);
  const QMatrix4x4 view_projection = projection * ToQMatrix4x4(view);

  // restart the progressive mean whenever anything in view changes; the
  // denoiser's history survives through reprojection
  // the levels of detail follow the camera in the shaders (CameraEntry)
  const bool camera_moved = view_projection != rt_last_view_projection_;
  if(camera_moved) {
    rt_last_view_projection_ = view_projection;
    rt_frame_ = 0;
  }
  if(!rt_history_valid_) {
    rt_previous_view_projection_ = view_projection;
  }

  const bool have_poses = simulation_ && !poses_.bodies.empty();
  int instance_count = 0;
  bool bodies_moved = false;
  // the instances, their levels of detail or visibility changed: the top
  // level structure built again (a new key), else that of the sample before
  bool rebuild = !rt_still_ || camera_moved;
  if(have_poses) {
    instance_count = static_cast<int>(rt_instance_list_.size());
    // a light switched on or off changes the glow of its meshes, which the
    // instances hold (of those that may move), and what the progressive
    // mean converges to
    bool refill = false;
    if(poses_.lights != rt_light_values_) {
      rt_light_values_ = poses_.lights;
      refill = true;
      rt_frame_ = 0;
    }
    // all of them once; then only those that may move, where they moved
    if(rt_instances_dirty_) {
      UploadInstances(batch);
      rt_instances_dirty_ = false;
      refill = false;
      rebuild = true;
    }
    // bodies or terrains hidden or shown
    if(rt_visibility_dirty_) {
      UploadVisibility(batch);
      rt_visibility_dirty_ = false;
      rebuild = true;
    }
    rebuild = rebuild || refill;
    bodies_moved = UploadMovingInstances(batch, refill);
    if(bodies_moved) {
      rt_frame_ = 0;
      rebuild = true;
    }
  }
  if(rebuild) {
    rt_top_level_key_++;
    rt_active_bound_ = -1; // counted again where the camera is
  }

  // the liquid moved: its field built again, and the mean restarted
  const bool liquid = UpdateLiquid() && liquid_clear_pipeline_ &&
                      liquid_scatter_pipeline_ && liquid_wet_pipeline_ &&
                      liquid_finalize_pipeline_ &&
                      liquid_bricks_pipeline_;
  if(liquid && liquid_dirty_) {
    rt_frame_ = 0;
  }
  if(rt_frame_ < kRtMaxFrames) {
    RtUniforms uniforms{};
    ksl_SE3f_t inverse_view;
    ksl_SE3f_inverted(&view, &inverse_view);
    CopyMatrix(inverse_view, uniforms.inverse_view);
    CopyMatrix(projection.inverted(), uniforms.inverse_projection);
    // the levels of detail of camera rays: the pixels across the screen of
    // a sphere of radius 1 at distance 1, over the looseness of the
    // tolerance (CameraEntry in camera_lod.glsl)
    const float pixels_per_slope =
      camera_.get_projection_matrix(1.f)(1, 1) *
      float(rt_output_size_.height());
    const float looseness = RenderLodTolerance() / SceneMeshLod::kPixelError;
    const float lod_scale = looseness > 0.f
                              ? pixels_per_slope / looseness
                              : std::numeric_limits<float>::infinity();
    CopyVector(camera_.get_position(), lod_scale, uniforms.camera_position);
    const bool lights_on = UpdateLights(batch);
    SunUniforms(lights_on, uniforms.sun_direction, uniforms.sun_color);
    CopyVector(sky_zenith_, 0.f, uniforms.sky_zenith);
    CopyVector(sky_horizon_, 0.f, uniforms.sky_horizon);
    FogUniforms(uniforms.fog_params, uniforms.fog_color);
    UploadWaves(batch);
    WaterUniforms(uniforms.water_params, uniforms.water_wave,
                  uniforms.water_color, uniforms.water_extinction);
    const float floor_params[4] = {0.f, floor_spacing_,
                                   (floor_enabled_ && have_poses) ? 1.f : 0.f,
                                   floor_extent_};
    CopyArray(floor_params, uniforms.floor_params);
    CopyFloorFrame(uniforms.floor_frame);
    for(size_t k = 0; k < color_map_.size() && k < size_t(kColorMapSamples);
        k++) {
      CopyVector(color_map_[k], 1.f, uniforms.color_map[k]);
    }
    SectionUniforms(uniforms.section);
    if(liquid) {
      const LiquidGrid& grid = liquid_grid_;
      const SceneParticles& optics =
        simulation_->get_scene().particles[size_t(grid.first)];
      const float box[4] = {grid.origin[0], grid.origin[1], grid.origin[2],
                            grid.voxel};
      CopyArray(box, uniforms.liquid_box);
      for(int c = 0; c < 3; c++) {
        uniforms.liquid_dims[c] = grid.dims[c];
        uniforms.liquid_bricks[c] = grid.bricks[c];
      }
      uniforms.liquid_bricks[3] = kLiquidBrick;
      uniforms.liquid_optics[0] = optics.refractive_index;
      uniforms.liquid_optics[1] = optics.abbe_number;
      // the caustics' cells as wide as the field's voxels, half the
      // spacing of the particles: about the finest detail of the surface
      // that focuses the light
      CopyVector(optics.absorption, grid.voxel, uniforms.liquid_absorption);
      // their offset, new each frame (DepositCaustic)
      const uint32_t index = uint32_t(rt_sample_) + 1u;
      uniforms.caustic_grid[0] = Halton(index, 5u) * grid.voxel;
      uniforms.caustic_grid[1] = Halton(index, 7u) * grid.voxel;
      uniforms.caustic_grid[2] = Halton(index, 11u) * grid.voxel;
      uniforms.caustic_grid[3] = float(caustic_entries_);
      // dispersion only where enough samples average its colours
      uniforms.liquid_control[3] =
        optics.abbe_number > 0.f && offscreen_samples_ >= kDispersionSamples
          ? 1
          : 0;

      // the passes that build the field, and their particles
      LiquidUniforms field{};
      CopyArray(box, field.box_min);
      for(int c = 0; c < 3; c++) {
        field.dims[c] = grid.dims[c];
        field.bricks[c] = grid.bricks[c];
      }
      field.bricks[3] = kLiquidBrick;
      // h = 1.3 s, the smoothing length of shift::core::sph (its
      // smoothing_ratio), widened by liquid_smoothing_, V = s^3, and the
      // Wendland C2 kernel's constant
      const float h = 1.3f * liquid_smoothing_ * grid.spacing;
      field.kernel[0] = h;
      field.kernel[1] = grid.spacing * grid.spacing * grid.spacing;
      field.kernel[2] = 21.f / (16.f * float(M_PI) * h * h * h);
      field.kernel[3] = float(1 << 24);
      field.control[0] = liquid_dirty_ ? 1 : 0;
      field.control[1] = caustic_entries_;
      // the still water around the liquid
      if(optics.still) {
        const float still[4] = {optics.still_level, 1.f, optics.still_blend,
                                0.f};
        CopyArray(still, field.still);
        CopyArray(still, uniforms.still_water);
        CopyArray(optics.still_extent, field.still_extent);
        CopyArray(optics.still_extent, uniforms.still_extent);
        CopyArray(optics.still_box, field.still_box);
        CopyArray(optics.still_box, uniforms.still_box);
        WaveUniforms(uniforms.wave_grid, uniforms.wave_dims,
                     uniforms.caustic_area);
        CopyArray(uniforms.wave_grid, field.wave_grid);
        CopyArray(uniforms.wave_dims, field.wave_dims);
      }
      // the photons as dense over the still water whose caustics are
      // traced (caustic_area, set above) as over the liquid's grid: more
      // of them, by the square root of the share of the area they cover,
      // up to kMostCausticSide
      {
        const float grid_x = float(grid.dims[0]) * grid.voxel;
        const float grid_y = float(grid.dims[1]) * grid.voxel;
        const float* a = uniforms.caustic_area;
        float x0 = grid.origin[0], x1 = grid.origin[0] + grid_x;
        float y0 = grid.origin[1], y1 = grid.origin[1] + grid_y;
        if(a[1] > a[0] && a[3] > a[2]) {
          x0 = std::min(x0, a[0]);
          x1 = std::max(x1, a[1]);
          y0 = std::min(y0, a[2]);
          y1 = std::max(y1, a[3]);
        }
        const float share =
          (x1 - x0) * (y1 - y0) / std::max(grid_x * grid_y, 1e-12f);
        photon_side_ = std::min(
          kMostCausticSide,
          int(std::ceil(float(kCausticSide) * std::sqrt(std::max(share, 1.f)))));
      }
      uniforms.liquid_control[1] =
        uniforms.sun_direction[3] > 0.f ? photon_side_ : 0;
      batch->updateDynamicBuffer(liquid_ubo_.get(), 0, sizeof(field), &field);
      for(auto& gpu : gpu_particles_) {
        if(!gpu.liquid || gpu.count == 0 || !gpu.centers ||
           !is_particles_shown(gpu.particles_index)) {
          continue;
        }
        if(!gpu.liquid_ubo) {
          gpu.liquid_ubo.reset(rhi_->newBuffer(QRhiBuffer::Dynamic,
                                               QRhiBuffer::UniformBuffer,
                                               sizeof(LiquidUniforms)));
          gpu.liquid_ubo->create();
        }
        if(!gpu.liquid_bindings || gpu.bound_centers != gpu.centers.get()) {
          const auto compute = QRhiShaderResourceBinding::ComputeStage;
          gpu.liquid_bindings.reset(rhi_->newShaderResourceBindings());
          gpu.liquid_bindings->setBindings(
            {QRhiShaderResourceBinding::uniformBuffer(0, compute, gpu.liquid_ubo.get()),
             QRhiShaderResourceBinding::bufferLoadStore(1, compute, liquid_field_buffer_.get()),
             QRhiShaderResourceBinding::bufferLoadStore(2, compute, liquid_brick_buffer_.get()),
             QRhiShaderResourceBinding::bufferLoad(3, compute, gpu.centers.get()),
             QRhiShaderResourceBinding::bufferLoadStore(4, compute, caustic_buffer_.get())});
          gpu.liquid_bindings->create();
          gpu.bound_centers = gpu.centers.get();
        }
        LiquidUniforms own = field;
        own.dims[3] = int32_t(gpu.count);
        batch->updateDynamicBuffer(gpu.liquid_ubo.get(), 0, sizeof(own), &own);
        if(gpu.boundary_count == 0 || !gpu.boundary) {
          continue;
        }
        if(!gpu.boundary_ubo) {
          gpu.boundary_ubo.reset(rhi_->newBuffer(QRhiBuffer::Dynamic,
                                                 QRhiBuffer::UniformBuffer,
                                                 sizeof(LiquidUniforms)));
          gpu.boundary_ubo->create();
        }
        if(!gpu.boundary_bindings ||
           gpu.bound_boundary != gpu.boundary.get()) {
          const auto compute = QRhiShaderResourceBinding::ComputeStage;
          auto bind = [&](bool write) {
            std::unique_ptr<QRhiShaderResourceBindings> bindings(
              rhi_->newShaderResourceBindings());
            bindings->setBindings(
              {QRhiShaderResourceBinding::uniformBuffer(
                 0, compute, gpu.boundary_ubo.get()),
               QRhiShaderResourceBinding::bufferLoadStore(
                 1, compute, liquid_field_buffer_.get()),
               QRhiShaderResourceBinding::bufferLoadStore(
                 2, compute, liquid_brick_buffer_.get()),
               write ? QRhiShaderResourceBinding::bufferLoadStore(
                         3, compute, gpu.boundary.get())
                     : QRhiShaderResourceBinding::bufferLoad(
                         3, compute, gpu.boundary.get()),
               QRhiShaderResourceBinding::bufferLoadStore(
                 4, compute, caustic_buffer_.get())});
            bindings->create();
            return bindings;
          };
          gpu.boundary_wet_bindings = bind(true);
          gpu.boundary_bindings = bind(false);
          gpu.bound_boundary = gpu.boundary.get();
        }
        LiquidUniforms walls = field;
        walls.dims[3] = int32_t(gpu.boundary_count);
        walls.control[2] = 1;
        batch->updateDynamicBuffer(gpu.boundary_ubo.get(), 0, sizeof(walls),
                                   &walls);
      }
    }
    // angle subtended by a pixel, to scale the denoiser's depth tolerances
    const float spread =
      2.f * std::tan(0.5f * camera_.get_fov_y() * float(M_PI) / 180.f) /
      float(std::max(size.height(), 1));
    // and by a pixel of the output, to select texture levels of detail:
    // scaled up (set_render_scale), the anti-aliasing pass recovers the
    // detail of the output's pixels from the jittered samples, as the
    // meshes' levels of detail are chosen for them (UploadInstances)
    const float output_spread =
      spread * float(size.height()) /
      float(std::max(rt_output_size_.height(), 1));
    const float texture_params[4] = {
      output_spread, float(texture_array_->pixelSize().width()),
      std::log2(float(large_texture_array_->pixelSize().width()) /
                float(texture_array_->pixelSize().width())),
      RenderLodTolerance()};
    CopyArray(texture_params, uniforms.texture_params);
    uniforms.control[0] = instance_count;
    uniforms.control[1] = rt_sample_;
    uniforms.control[2] = rt_frame_;
    // the root of the BVH of the instances that may move, if the scenery's
    // is at 0
    uniforms.control[3] =
      rt_scenery_nodes_ > 0 && rt_moving_nodes_ > 0 ? rt_scenery_nodes_ : -1;
    const bool profile = hardware_scene_ && hardware_->is_profiling();
    int stamp = 0;
    if(hardware_scene_) {
      // the instances' acceleration structure, built ahead of the passes
      // from the instances uploaded first
      cb->resourceUpdate(batch);
      batch = rhi_->nextResourceUpdateBatch();
      cb->beginExternal();
      const auto* native =
        static_cast<const QRhiVulkanCommandBufferNativeHandles*>(
          cb->nativeHandles());
      if(profile) {
        hardware_->Collect(rhi_->currentFrameSlot());
        // in the viewer, every so often too
        if(!is_offscreen() && ++profile_frames_ % 300 == 0) {
          PrintGpuProfile();
        }
        hardware_->Stamp(native->commandBuffer, rhi_->currentFrameSlot(),
                         stamp++);
      }
      if(rt_active_bound_ < 0) {
        rt_active_bound_ = ActiveBound(uniforms.camera_position);
      }
      const uint64_t address = hardware_->RecordTopLevel(
        native->commandBuffer, rhi_->currentFrameSlot(),
        rhi_->resourceLimit(QRhi::FramesInFlight), instance_count,
        rt_instance_buffer_->nativeBuffer().objects[0],
        rt_camera_lod_buffer_->nativeBuffer().objects[0],
        rt_visibility_buffer_->nativeBuffer().objects[0],
        uniforms.camera_position, rt_active_bound_, rt_top_level_key_);
      if(profile) {
        hardware_->Stamp(native->commandBuffer, rhi_->currentFrameSlot(),
                         stamp++);
      }
      cb->endExternal();
      uniforms.hardware[0] = uint32_t(address);
      uniforms.hardware[1] = uint32_t(address >> 32);
      uniforms.hardware[2] = address != 0 ? 1u : 0u;
    }
    batch->updateDynamicBuffer(rt_ubo_.get(), 0, sizeof(uniforms), &uniforms);
    if(liquid) {
      RtUniforms photons = uniforms;
      photons.liquid_control[0] = 1;
      batch->updateDynamicBuffer(rt_photon_ubo_.get(), 0, sizeof(photons),
                                 &photons);
    }

    DenoiseUniforms denoise{};
    CopyMatrix(rt_previous_view_projection_, denoise.previous_view_projection);
    CopyMatrix(view_projection, denoise.view_projection);
    denoise.params[0] = spread;
    denoise.params[1] = bodies_moved   ? kHistoryMoving
                        : camera_moved ? kHistoryCamera
                                       : kHistoryStatic;
    denoise.params[2] = rt_history_valid_ ? 1.f : 0.f;
    denoise.blend[0] = float(rt_frame_ + 1);
    denoise.blend[1] = kBlendStart;
    denoise.blend[2] = kBlendEnd;
    // surfaces of bodies that did not move keep the history of a moving
    // camera while others move, so that a still view of a running
    // simulation settles where nothing moves
    denoise.blend[3] = bodies_moved ? kHistoryCamera : denoise.params[1];
    denoise.control[0] = instance_count;
    denoise.tone[0] = exposure_;
    denoise.tone[1] = ToneCurveValue(tone_curve_);
    // the jitter of this frame's primary rays (raytrace.comp), from which
    // the anti-aliasing pass places the samples in its larger image
    const uint32_t halton_index = uint32_t(rt_sample_) + 1u;
    denoise.upscale[0] = Halton(halton_index, 2u) - 0.5f;
    denoise.upscale[1] = Halton(halton_index, 3u) - 0.5f;
    denoise.upscale[2] = size == rt_output_size_
                           ? 1.f
                           : float(size.width()) /
                               float(rt_output_size_.width());
    denoise.upscale[3] = size == rt_output_size_
                           ? 1.f
                           : float(size.height()) /
                               float(rt_output_size_.height());
    for(int i = 0; i <= kAtrousIterations; i++) {
      denoise.params[3] = i == 0 ? 0.f : float(1 << (i - 1));
      batch->updateDynamicBuffer(svgf_ubo_.get(), quint32(i) * svgf_ubo_stride_,
                                 sizeof(denoise), &denoise);
    }

    // separate passes so that QRhi orders each pass's image reads after the
    // previous pass's writes
    const int groups_x = (size.width() + 7) / 8;
    const int groups_y = (size.height() + 7) / 8;
    auto dispatch = [&](QRhiComputePipeline* pipeline,
                        QRhiShaderResourceBindings* bindings,
                        const QRhiCommandBuffer::DynamicOffset* offset,
                        bool output_size = false, QSize groups = QSize()) {
      cb->beginComputePass(batch);
      batch = nullptr;
      cb->setComputePipeline(pipeline);
      cb->setShaderResources(bindings, offset ? 1 : 0, offset);
      if(groups.isValid()) {
        cb->dispatch(groups.width(), groups.height(), 1);
      } else if(output_size) {
        cb->dispatch((rt_output_size_.width() + 7) / 8,
                     (rt_output_size_.height() + 7) / 8, 1);
      } else {
        cb->dispatch(groups_x, groups_y, 1);
      }
      cb->endComputePass();
      if(profile) {
        // set_gpu_profile: the GPU time of each pass
        cb->beginExternal();
        hardware_->Stamp(
          static_cast<const QRhiVulkanCommandBufferNativeHandles*>(
            cb->nativeHandles())
            ->commandBuffer,
          rhi_->currentFrameSlot(), stamp++);
        cb->endExternal();
      }
    };
    const int p = rt_parity_;
    liquid_profiled_ = profile && liquid;
    if(liquid) {
      DispatchLiquid(cb, batch, p);
      liquid_dirty_ = false;
      if(profile) {
        cb->beginExternal();
        hardware_->Stamp(
          static_cast<const QRhiVulkanCommandBufferNativeHandles*>(
            cb->nativeHandles())
            ->commandBuffer,
          rhi_->currentFrameSlot(), stamp++);
        cb->endExternal();
      }
    }
    dispatch(rt_pipeline_.get(), rt_bindings_[p].get(), nullptr);
    dispatch(sun_shadow_pipeline_.get(), sun_shadow_bindings_[p].get(),
             nullptr);
    auto stamp_external = [&] {
      if(profile) {
        cb->beginExternal();
        hardware_->Stamp(
          static_cast<const QRhiVulkanCommandBufferNativeHandles*>(
            cb->nativeHandles())
            ->commandBuffer,
          rhi_->currentFrameSlot(), stamp++);
        cb->endExternal();
      }
    };
    if(ray_reconstruction_active_) {
      // Ray Reconstruction in place of the denoiser and the anti-aliasing:
      // its inputs, then DLSS, given the jitter of this frame's primary
      // rays, then the tone curve
      dlss_profiled_ = 2;
      dispatch(rr_prepare_pipeline_.get(), rr_prepare_bindings_[p].get(),
               nullptr);
      if(!dlss_.Evaluate(cb, denoise.upscale[0], denoise.upscale[1],
                         !rt_history_valid_)) {
        SHIFT_WARNING("NVIDIA DLSS Ray Reconstruction: " +
                      dlss_.get_reason().toStdString() +
                      "; ray tracing uses the viewer's own denoiser");
        // the next frame is made without it
        ray_reconstruction_failed_ = true;
        update();
      }
      stamp_external();
      dispatch(rr_tonemap_pipeline_.get(), rr_tonemap_bindings_.get(), nullptr,
               true);
    } else {
      dispatch(svgf_temporal_pipeline_.get(), svgf_temporal_bindings_[p].get(),
               nullptr);
      dispatch(svgf_variance_pipeline_.get(), svgf_variance_bindings_[p].get(),
               nullptr);
      for(int i = 0; i < kAtrousIterations; i++) {
        const QRhiCommandBuffer::DynamicOffset offset(
          0, quint32(i + 1) * svgf_ubo_stride_);
        dispatch(svgf_atrous_pipeline_.get(),
                 svgf_atrous_bindings_[p][i % 2].get(), &offset);
      }
      dispatch(svgf_composite_pipeline_.get(),
               svgf_composite_bindings_[p].get(), nullptr);
      dlss_profiled_ = dlss_active_ ? 1 : 0;
      if(dlss_active_) {
        // DLSS in place of the anti-aliasing pass: its inputs, then DLSS
        // itself, given the jitter of this frame's primary rays
        dispatch(dlss_prepare_pipeline_.get(),
                 dlss_prepare_bindings_[p].get(), nullptr);
        if(!dlss_.Evaluate(cb, denoise.upscale[0], denoise.upscale[1],
                           !rt_history_valid_)) {
          SHIFT_WARNING("NVIDIA DLSS: " + dlss_.get_reason().toStdString() +
                        "; ray tracing uses the viewer's own anti-aliasing");
          dlss_failed_ = true; // the next frame is made without it
          update();
        }
        stamp_external();
      } else {
        dispatch(svgf_taa_pipeline_.get(), svgf_taa_bindings_[p].get(),
                 nullptr, true);
      }
    }

    if(blur_active_ && film_pipeline_) {
      // the camera's motion: its rate of change between the last two frames
      // of different times, held while the time stands and the view with it
      const double now = have_poses ? poses_.time : 0.0;
      if(!blur_camera_set_) {
        blur_camera_set_ = true;
        blur_camera_time_ = now;
        blur_camera_view_projection_ = view_projection;
        blur_rate_view_projection_ = view_projection;
        blur_camera_rate_.fill(0.f);
      } else if(now != blur_camera_time_) {
        const double dt = now - blur_camera_time_;
        if(dt > 0.0 && dt <= kBlurLongestStep) {
          blur_camera_rate_ =
            (view_projection - blur_camera_view_projection_) * float(1.0 / dt);
        } else {
          blur_camera_rate_.fill(0.f); // a jump, or played backward
        }
        blur_camera_time_ = now;
        blur_camera_view_projection_ = view_projection;
        blur_rate_view_projection_ = view_projection;
      } else if(view_projection != blur_rate_view_projection_) {
        // steered while the time stands: the camera's motion is not known
        blur_camera_rate_.fill(0.f);
        blur_camera_view_projection_ = view_projection;
        blur_rate_view_projection_ = view_projection;
      }
      const float h = float(0.5 * get_exposure_time() /
                            double(std::max(blur_subframes_, 1)));
      BlurUniforms blur{};
      CopyMatrix(view_projection, blur.view_projection);
      // the camera that follows a body, placed by the body's poses at the
      // opening and the closing; else moving at its measured rate
      QMatrix4x4 open_view_projection, close_view_projection;
      if(!BlurCameraViews(projection, open_view_projection,
                          close_view_projection)) {
        open_view_projection = view_projection - blur_camera_rate_ * h;
        close_view_projection = view_projection + blur_camera_rate_ * h;
      }
      CopyMatrix(open_view_projection, blur.open_view_projection);
      CopyMatrix(close_view_projection, blur.close_view_projection);
      blur.scale[0] =
        float(rt_output_size_.width()) / float(std::max(size.width(), 1));
      blur.scale[1] =
        float(rt_output_size_.height()) / float(std::max(size.height(), 1));
      blur.scale[2] = float(blur_tile_) * blur.scale[1];
      blur.control[0] = blur_tile_;
      blur.control[1] = film_sample_;
      blur.control[2] = film_samples_;
      blur.control[3] = film_input_linear_ ? 1 : 0;
      blur.tone[0] = ToneCurveValue(tone_curve_);
      blur.tone[1] = float(blur_frame_++ % 64u);
      batch = rhi_->nextResourceUpdateBatch();
      batch->updateDynamicBuffer(blur_ubo_.get(), 0, sizeof(blur), &blur);
      UploadBlurInstances(batch);
      const QSize tiles = blur_tiles_->pixelSize();
      dispatch(blur_motion_pipeline_.get(), blur_motion_bindings_[p].get(),
               nullptr);
      dispatch(blur_tile_pipeline_.get(), blur_tile_bindings_.get(), nullptr,
               false, tiles);
      dispatch(blur_neighbor_pipeline_.get(), blur_neighbor_bindings_.get(),
               nullptr, false,
               QSize((tiles.width() + 7) / 8, (tiles.height() + 7) / 8));
      dispatch(film_pipeline_.get(), film_bindings_.get(), nullptr, true);
    }

    rt_parity_ = 1 - p;
    rt_sample_++;
    rt_frame_++;
    rt_history_valid_ = true;
    rt_previous_view_projection_ = view_projection;
  }

  batch = UploadFrameAxes(batch, view_projection, true);
  batch = UploadOverlay(batch);
  batch = UploadStars(batch, view_projection, target_size, true);
  cb->beginPass(get_render_target(), QColor(0, 0, 0), {1.0f, 0}, batch);
  const QRhiViewport viewport(0, 0, float(target_size.width()),
                              float(target_size.height()));
  cb->setGraphicsPipeline(blit_pipeline_.get());
  cb->setViewport(viewport);
  cb->setShaderResources(blit_bindings_.get());
  cb->draw(6);
  // the stars, after the denoiser, where the ray tracer saw the sky
  DrawStars(cb, true);
  DrawFrameAxes(cb, viewport);
  DrawOverlay(cb, viewport);
  cb->endPass();
}

void shift::gui::Viewport::set_overlay_visible(bool visible) {
  if(overlay_visible_ != visible) {
    overlay_visible_ = visible;
    update();
  }
}

void shift::gui::Viewport::BindOverlay() {
  if(!overlay_bindings_) {
    overlay_bindings_.reset(rhi_->newShaderResourceBindings());
  }
  overlay_bindings_->setBindings({QRhiShaderResourceBinding::sampledTexture(
    0, QRhiShaderResourceBinding::FragmentStage, overlay_texture_.get(),
    sampler_.get())});
  overlay_bindings_->create();
}

QRhiResourceUpdateBatch*
shift::gui::Viewport::UploadOverlay(QRhiResourceUpdateBatch* batch) {
  overlay_drawn_ = false;
  if(!overlay_visible_ || !overlay_pipeline_ || !simulation_) {
    return batch;
  }
  const std::vector<shift::gui::SceneReadout>& readouts =
    simulation_->get_scene().readouts;
  overlay_drawn_ =
    !readouts.empty() && poses_.overlay.size() == readouts.size();
  if(!overlay_drawn_) {
    return batch;
  }
  const QSize size = get_render_target()->pixelSize();
  if(overlay_texture_->pixelSize() != size) {
    overlay_texture_.reset(rhi_->newTexture(QRhiTexture::RGBA8, size, 1));
    if(!overlay_texture_->create()) {
      overlay_drawn_ = false;
      return batch;
    }
    BindOverlay();
    overlay_uploaded_ = false;
  }
  if(overlay_uploaded_ && overlay_texts_ == poses_.overlay) {
    return batch;
  }
  if(!batch) {
    batch = rhi_->nextResourceUpdateBatch();
  }
  batch->uploadTexture(overlay_texture_.get(),
                       shift::gui::OverlayLayer::Draw(readouts, poses_.overlay,
                                                      size));
  overlay_texts_ = poses_.overlay;
  overlay_uploaded_ = true;
  return batch;
}

void shift::gui::Viewport::DrawOverlay(QRhiCommandBuffer* cb,
                                       const QRhiViewport& viewport) {
  if(!overlay_drawn_) {
    return;
  }
  cb->setGraphicsPipeline(overlay_pipeline_.get());
  cb->setViewport(viewport);
  cb->setShaderResources(overlay_bindings_.get());
  cb->draw(6);
}

QRhiResourceUpdateBatch* shift::gui::Viewport::UploadFrameAxes(
  QRhiResourceUpdateBatch* batch, const QMatrix4x4& view_projection,
  bool frame_uniforms) {
  axes_instance_count_ = 0;
  axes_frame_instance_count_ = 0;
  if((frame_axes_.empty() && joint_axes_.empty()) || !simulation_ ||
     poses_.bodies.empty() || !axes_pipeline_) {
    return batch;
  }
  if(!batch) {
    batch = rhi_->nextResourceUpdateBatch();
  }
  if(!axes_mesh_uploaded_) {
    std::vector<AxesVertex> vertices;
    std::vector<uint32_t> indices;
    MakeAxesMesh(vertices, indices, axes_arrow_index_count_);
    batch->uploadStaticBuffer(axes_vertices_.get(), vertices.data());
    batch->uploadStaticBuffer(axes_indices_.get(), indices.data());
    axes_mesh_uploaded_ = true;
  }
  if(frame_uniforms) {
    // ray traced, the raster pass did not set the camera: only the fields
    // the arrows read, view_projection to camera_position
    FrameUniforms frame{};
    CopyMatrix(view_projection, frame.view_projection);
    CopyMatrix(view_projection.inverted(), frame.inverse_view_projection);
    CopyVector(camera_.get_position(), 1.f, frame.camera_position);
    batch->updateDynamicBuffer(frame_ubo_.get(), 0,
                               offsetof(FrameUniforms, sun_direction), &frame);
  }
  std::vector<AxesInstance> instances;
  instances.reserve(frame_axes_.size() + joint_axes_.size());
  // radius across the z axis (x, y), scale along it
  auto add = [&](int body, const ksl_SE3f_t& frame, const ksl_vec3f_t& tint,
                 float radius) {
    if(body < 0 || body >= static_cast<int>(poses_.bodies.size())) {
      return;
    }
    ksl_SE3f_t pose;
    ksl_product_ddf(&poses_.bodies[body], &frame, &pose);
    instances.emplace_back();
    float* model = instances.back().model;
    CopyMatrix(pose, model);
    // the columns of the rotation scaled: x and y by the radius, z by the
    // length
    const float scale[3] = {radius, radius, frame_axes_scale_};
    for(int c = 0; c < 3; c++) {
      for(int r = 0; r < 3; r++) {
        model[4 * c + r] *= scale[c];
      }
    }
    CopyVector(tint, 1.f, instances.back().tint);
  };
  for(const FrameAxes& axes : frame_axes_) {
    add(axes.body_index, axes.frame, ksl_vec3f(1.f, 1.f, 1.f),
        frame_axes_scale_);
  }
  axes_frame_instance_count_ = static_cast<uint32_t>(instances.size());
  for(const JointAxis& axis : joint_axes_) {
    add(axis.body_index, axis.line, joint_color_, 0.5f * joint_thickness_);
  }
  if(instances.empty()) {
    return batch;
  }
  const quint32 bytes = quint32(instances.size() * sizeof(AxesInstance));
  if(!axes_instances_ || axes_instances_->size() < bytes) {
    axes_instances_.reset(rhi_->newBuffer(QRhiBuffer::Dynamic,
                                          QRhiBuffer::VertexBuffer, bytes));
    axes_instances_->create();
  }
  batch->updateDynamicBuffer(axes_instances_.get(), 0, bytes,
                             instances.data());
  axes_instance_count_ = static_cast<uint32_t>(instances.size());
  return batch;
}

void shift::gui::Viewport::DrawFrameAxes(QRhiCommandBuffer* cb,
                                         const QRhiViewport& viewport) {
  if(axes_instance_count_ == 0) {
    return;
  }
  const QRhiCommandBuffer::DynamicOffset zero_offset(1, 0);
  cb->setGraphicsPipeline(axes_pipeline_.get());
  cb->setViewport(viewport);
  cb->setShaderResources(raster_bindings_.get(), 1, &zero_offset);
  const QRhiCommandBuffer::VertexInput inputs[2] = {
    {axes_vertices_.get(), 0}, {axes_instances_.get(), 0}};
  cb->setVertexInput(0, 2, inputs, axes_indices_.get(), 0,
                     QRhiCommandBuffer::IndexUInt32);
  // the arrows of the frames, then the lines of the joints
  if(axes_frame_instance_count_ > 0) {
    cb->drawIndexed(axes_arrow_index_count_, axes_frame_instance_count_);
  }
  if(axes_instance_count_ > axes_frame_instance_count_) {
    cb->drawIndexed(axes_index_count_ - axes_arrow_index_count_,
                    axes_instance_count_ - axes_frame_instance_count_,
                    axes_arrow_index_count_, 0, axes_frame_instance_count_);
  }
}

void shift::gui::Viewport::mousePressEvent(QMouseEvent* event) {
  if(drag_button_ == Qt::NoButton) {
    drag_button_ = event->button();
    last_mouse_ = event->position().toPoint();
  }
}

void shift::gui::Viewport::mouseMoveEvent(QMouseEvent* event) {
  const QPoint position = event->position().toPoint();
  const QPoint delta = position - last_mouse_;
  last_mouse_ = position;
  const float scale = 1.f / float(std::max(height(), 1));
  if(drag_button_ == Qt::LeftButton) {
    camera_.Orbit(-delta.x() * 3.f * scale, delta.y() * 3.f * scale);
  } else if(drag_button_ == Qt::RightButton) {
    camera_.Pan(delta.x() * scale, delta.y() * scale);
  } else if(drag_button_ == Qt::MiddleButton) {
    // drag down to move closer, as in the original workspace
    camera_.Zoom(std::exp(-2.f * delta.y() * scale));
  } else {
    return;
  }
  drone_steered_ = is_drone_flying();
  update();
}

void shift::gui::Viewport::mouseReleaseEvent(QMouseEvent* event) {
  if(event->button() == drag_button_) {
    drag_button_ = Qt::NoButton;
  }
}

void shift::gui::Viewport::wheelEvent(QWheelEvent* event) {
  const float steps = event->angleDelta().y() / 120.f;
  const float factor = std::pow(0.88f, steps);
  // zoom towards the surface under the cursor, so that it can be seen up
  // close without the camera passing through it; elsewhere (the sky, the
  // floor, terrain) towards the target
  // a drone's view zooms about the body it follows: its camera is not
  // carried by the turntable's motion, so a point picked in view is not
  // where the turntable has it
  ksl_vec3f_t point;
  if(!is_drone_flying() && Pick(event->position(), point)) {
    camera_.ZoomTowards(point, factor);
  } else {
    camera_.Zoom(factor);
  }
  drone_steered_ = is_drone_flying();
  update();
}

void shift::gui::Viewport::TriangulateCad() {
  cad_triangles_dirty_ = false;
  cad_triangles_.clear();
  cad_triangle_faces_.clear();
  if(!rhi_ || !simulation_ || !rhi_->isFeatureSupported(QRhi::Compute)) {
    return;
  }
  const Scene& scene = simulation_->get_scene();
  cad_triangles_.resize(scene.cads.size());
  cad_triangle_faces_.resize(scene.cads.size());

  struct Params {
    float scale[4];
    int32_t control[4];
  };
  const auto compute = QRhiShaderResourceBinding::ComputeStage;
  // the pipeline, made once (on a worker thread, CreatePipeline: the CADs
  // are triangulated in the frame after it is made); laid out with
  // placeholder buffers, as the bindings of each CAD are
  if(!cad_triangulate_pipeline_) {
    auto dummy = [&](QRhiBuffer::Type type, QRhiBuffer::UsageFlags usage,
                     quint32 bytes) {
      cad_triangulate_dummies_.emplace_back(
        rhi_->newBuffer(type, usage, bytes));
      cad_triangulate_dummies_.back()->create();
      return cad_triangulate_dummies_.back().get();
    };
    auto storage = [&]() {
      return dummy(QRhiBuffer::Static, QRhiBuffer::StorageBuffer, 16);
    };
    cad_triangulate_layout_.reset(rhi_->newShaderResourceBindings());
    cad_triangulate_layout_->setBindings(
      {QRhiShaderResourceBinding::uniformBuffer(0, compute,
                              dummy(QRhiBuffer::Dynamic,
                                    QRhiBuffer::UniformBuffer,
                                    sizeof(Params))),
       QRhiShaderResourceBinding::bufferLoad(1, compute, storage()),
       QRhiShaderResourceBinding::bufferStore(2, compute, storage()),
       QRhiShaderResourceBinding::bufferStore(3, compute, storage()),
       QRhiShaderResourceBinding::bufferLoad(10, compute, storage()),
       QRhiShaderResourceBinding::bufferLoad(11, compute, storage()),
       QRhiShaderResourceBinding::bufferLoad(12, compute, storage()),
       QRhiShaderResourceBinding::bufferLoad(13, compute, storage()),
       QRhiShaderResourceBinding::bufferLoad(14, compute, storage())});
    cad_triangulate_layout_->create();
    cad_triangulate_pipeline_.reset(rhi_->newComputePipeline());
    cad_triangulate_pipeline_->setShaderStage(
      {QRhiShaderStage::Compute, LoadShader("cad_triangulate.comp.qsb")});
    cad_triangulate_pipeline_->setShaderResourceBindings(
      cad_triangulate_layout_.get());
    CreatePipeline(cad_triangulate_pipeline_.get(), [this]() {
      qWarning("Cannot create the CAD triangulation pipeline; CAD geometry "
               "is not ray traced");
      cad_triangulate_pipeline_.reset();
    });
    if(!pending_pipelines_.empty()) {
      cad_triangles_dirty_ = true; // once it is made
      return;
    }
  }
  if(!cad_triangulate_pipeline_) {
    return;
  }
  QRhiComputePipeline* pipeline = cad_triangulate_pipeline_.get();
  for(size_t c = 0; c < scene.cads.size(); c++) {
    const SceneCad& cad = scene.cads[c];
    const size_t patch_count = cad.patches.size();
    const size_t triangle_count =
      cad.first_triangles.empty() ? 0 : size_t(cad.first_triangles.back());
    if(patch_count == 0 || triangle_count == 0) {
      continue;
    }
    // storage buffers are addressed with 32 bit sizes, and a dispatch has at
    // most 65535 groups of 64 patches
    if(triangle_count * sizeof(RtTriangle) >= (size_t(1) << 31) ||
       patch_count > 64 * size_t(65535)) {
      qWarning("CAD geometry has too many triangles to ray trace (%zu)",
               triangle_count);
      continue;
    }
    std::vector<int32_t> jobs(4 * patch_count, 0);
    for(size_t p = 0; p < patch_count; p++) {
      jobs[4 * p + 0] = cad.grids[2 * p];
      jobs[4 * p + 1] = cad.grids[2 * p + 1];
      jobs[4 * p + 2] = cad.first_triangles[p];
    }

    QRhiResourceUpdateBatch* batch = rhi_->nextResourceUpdateBatch();
    std::vector<std::unique_ptr<QRhiBuffer>> inputs;
    auto input = [&](const void* data, size_t bytes) {
      std::unique_ptr<QRhiBuffer> b(
        rhi_->newBuffer(QRhiBuffer::Immutable, QRhiBuffer::StorageBuffer,
                        quint32(std::max<size_t>(bytes, 16))));
      b->create();
      if(bytes > 0) {
        batch->uploadStaticBuffer(b.get(), 0, quint32(bytes), data);
      }
      inputs.push_back(std::move(b));
      return inputs.back().get();
    };
    QRhiBuffer* faces =
      input(cad.faces.data(), cad.faces.size() * sizeof(CadGpuFace));
    QRhiBuffer* curves =
      input(cad.curves.data(), cad.curves.size() * sizeof(CadGpuCurve));
    QRhiBuffer* patches =
      input(cad.patches.data(), patch_count * sizeof(CadGpuPatch));
    QRhiBuffer* points =
      input(cad.points.data(), cad.points.size() * sizeof(float));
    QRhiBuffer* knots =
      input(cad.knots.data(), cad.knots.size() * sizeof(float));
    QRhiBuffer* job_buffer = input(jobs.data(), jobs.size() * sizeof(int32_t));
    // the outputs are read back, so not Dynamic
    std::unique_ptr<QRhiBuffer> triangles(rhi_->newBuffer(
      QRhiBuffer::Static, QRhiBuffer::StorageBuffer,
      quint32(triangle_count * sizeof(RtTriangle))));
    triangles->create();
    std::unique_ptr<QRhiBuffer> triangle_faces(rhi_->newBuffer(
      QRhiBuffer::Static, QRhiBuffer::StorageBuffer,
      quint32(std::max<size_t>(triangle_count * sizeof(int32_t), 16))));
    triangle_faces->create();
    std::unique_ptr<QRhiBuffer> params_buffer(rhi_->newBuffer(
      QRhiBuffer::Dynamic, QRhiBuffer::UniformBuffer, sizeof(Params)));
    params_buffer->create();
    Params params{{cad.scale, 0.f, 0.f, 0.f},
                  {static_cast<int32_t>(patch_count), 0, 0, 0}};
    batch->updateDynamicBuffer(params_buffer.get(), 0, sizeof(params),
                               &params);

    std::unique_ptr<QRhiShaderResourceBindings> bindings(
      rhi_->newShaderResourceBindings());
    bindings->setBindings(
      {QRhiShaderResourceBinding::uniformBuffer(0, compute, params_buffer.get()),
       QRhiShaderResourceBinding::bufferLoad(1, compute, job_buffer),
       QRhiShaderResourceBinding::bufferStore(2, compute, triangles.get()),
       QRhiShaderResourceBinding::bufferStore(3, compute, triangle_faces.get()),
       QRhiShaderResourceBinding::bufferLoad(10, compute, faces),
       QRhiShaderResourceBinding::bufferLoad(11, compute, curves),
       QRhiShaderResourceBinding::bufferLoad(12, compute, patches),
       QRhiShaderResourceBinding::bufferLoad(13, compute, points),
       QRhiShaderResourceBinding::bufferLoad(14, compute, knots)});
    bindings->create();

    QRhiCommandBuffer* cb = nullptr;
    if(rhi_->beginOffscreenFrame(&cb) != QRhi::FrameOpSuccess) {
      batch->release();
      return;
    }
    cb->beginComputePass(batch);
    cb->setComputePipeline(pipeline);
    cb->setShaderResources(bindings.get());
    cb->dispatch(int((patch_count + 63) / 64), 1, 1);
    QRhiReadbackResult triangles_read, faces_read;
    QRhiResourceUpdateBatch* readback = rhi_->nextResourceUpdateBatch();
    readback->readBackBuffer(triangles.get(), 0,
                             quint32(triangle_count * sizeof(RtTriangle)),
                             &triangles_read);
    readback->readBackBuffer(triangle_faces.get(), 0,
                             quint32(triangle_count * sizeof(int32_t)),
                             &faces_read);
    cb->endComputePass(readback);
    // waits for the GPU, so the readbacks are complete
    if(rhi_->endOffscreenFrame() != QRhi::FrameOpSuccess ||
       size_t(triangles_read.data.size()) <
         triangle_count * sizeof(RtTriangle) ||
       size_t(faces_read.data.size()) < triangle_count * sizeof(int32_t)) {
      qWarning("Cannot read back the triangles of CAD geometry");
      continue;
    }
    cad_triangles_[c].resize(triangle_count);
    std::memcpy(cad_triangles_[c].data(), triangles_read.data.constData(),
                triangle_count * sizeof(RtTriangle));
    cad_triangle_faces_[c].resize(triangle_count);
    std::memcpy(cad_triangle_faces_[c].data(), faces_read.data.constData(),
                triangle_count * sizeof(int32_t));
  }
}

void shift::gui::Viewport::BuildPickBvh() {
  pick_triangles_.clear();
  pick_triangle_faces_.clear();
  pick_nodes_.clear();
  pick_roots_.clear();
  pick_cad_trims_ = CadTrimTables();
  if(simulation_) {
    const Scene& scene = simulation_->get_scene();
    pick_cad_trims_ = MergeCadTrims(scene.cads);
    const std::vector<int> cad_flex = CadFlexMeshes();
    BuildMeshBvhs(scene, cad_triangles_, cad_triangle_faces_, pick_cad_trims_,
                  pick_triangles_, pick_triangle_faces_, pick_nodes_,
                  pick_roots_, nullptr, nullptr, nullptr, &pick_flex_,
                  &cad_flex);
    for(auto& gpu : gpu_meshes_) {
      gpu.pick_stale = true;
    }
  }
  pick_built_ = true;
}

void shift::gui::Viewport::DeformPickBvh() {
  const Scene& scene = simulation_->get_scene();
  std::vector<Vertex> vertices;
  std::vector<float> field;
  std::vector<size_t> refreshed;
  for(const auto& flex : pick_flex_) {
    if(size_t(flex.mesh) >= gpu_meshes_.size() ||
       size_t(flex.mesh) >= scene.meshes.size()) {
      continue;
    }
    GpuMesh& gpu = gpu_meshes_[size_t(flex.mesh)];
    const SceneMesh& mesh = scene.meshes[size_t(flex.mesh)];
    if(!gpu.pick_stale || gpu.flex_shown.coefficients.size() !=
                            mesh.flex_columns) {
      continue;
    }
    refreshed.push_back(size_t(flex.mesh));
    if(flex.cad >= 0) {
      /* a flexible body's CAD: each corner of its undeformed triangles
      displaced by the field, as flex_cad.comp */
      const SceneCad& cad = scene.cads[size_t(flex.cad)];
      const std::vector<RtTriangle>& undeformed =
        cad_triangles_[size_t(flex.cad)];
      FlexCadField(cad, mesh, gpu.flex_shown, field);
      for(size_t k = 0; k < flex.order.size(); k++) {
        const size_t t = size_t(flex.order[k]);
        const auto& first = cad.first_triangles;
        const int patch = static_cast<int>(
          std::upper_bound(first.begin(), first.end(), int32_t(t)) -
          first.begin() - 1);
        const RtTriangle& source = undeformed[t];
        RtTriangle& triangle = pick_triangles_[size_t(flex.first_triangle) + k];
        const float* from[3][2] = {{source.v0, source.n0},
                                   {source.v1, source.n1},
                                   {source.v2, source.n2}};
        float* to[3] = {triangle.v0, triangle.v1, triangle.v2};
        for(int j = 0; j < 3; j++) {
          const ksl_vec3f_t d = FlexCadInterpolate(
            cad, field, patch, from[j][0][3], from[j][1][3], nullptr, nullptr);
          for(int c = 0; c < 3; c++) {
            to[j][c] = from[j][0][c] + d.at[c];
          }
        }
      }
      RefitBvh(pick_triangles_, pick_nodes_, flex.first_node, flex.node_count);
      continue;
    }
    DeformFlexMesh(mesh, gpu.flex_shown, vertices);
    for(size_t k = 0; k < flex.order.size(); k++) {
      RtTriangle& triangle = pick_triangles_[size_t(flex.first_triangle) + k];
      float* positions[3] = {triangle.v0, triangle.v1, triangle.v2};
      for(int j = 0; j < 3; j++) {
        const Vertex& v =
          vertices[mesh.indices[3 * size_t(flex.order[k]) + size_t(j)]];
        std::copy(v.position, v.position + 3, positions[j]);
      }
    }
    RefitBvh(pick_triangles_, pick_nodes_, flex.first_node, flex.node_count);
  }
  for(size_t m : refreshed) {
    gpu_meshes_[m].pick_stale = false;
  }
}

bool shift::gui::Viewport::Pick(const QPointF& pixel, ksl_vec3f_t& point) {
  if(!simulation_ || poses_.bodies.empty()) {
    return false;
  }
  if(!pick_built_) {
    BuildPickBvh();
  }
  DeformPickBvh();
  // the ray from the camera through the pixel
  const float w = float(std::max(width(), 1));
  const float h = float(std::max(height(), 1));
  // the pixel on the near and far planes, in the camera's coordinates:
  // undoing the projection, the only Qt matrix
  const QMatrix4x4 inverse_projection =
    camera_.get_projection_matrix(w / h).inverted();
  const float x = 2.f * float(pixel.x()) / w - 1.f;
  const float y = 1.f - 2.f * float(pixel.y()) / h;
  const QVector3D near_eye = inverse_projection.map(QVector3D(x, y, -1.f));
  const QVector3D far_eye = inverse_projection.map(QVector3D(x, y, 1.f));
  const ksl_vec3f_t along_eye =
    ksl_vec3f(far_eye.x() - near_eye.x(), far_eye.y() - near_eye.y(),
              far_eye.z() - near_eye.z());
  // then in world coordinates, from the camera's position
  const ksl_SE3f_t view = camera_.get_view_matrix();
  ksl_vec3f_t along;
  ksl_product_drinvvf(&view.R, &along_eye, &along);
  const ksl_vec3f_t origin = camera_.get_position();
  const ksl_vec3f_t direction = Normalized(along);

  float t_best = std::numeric_limits<float>::max();
  std::vector<int> stack;
  for(const auto& instance : DrawnInstances()) {
    if(instance.mesh_index >= static_cast<int>(pick_roots_.size()) ||
       instance.body_index >= static_cast<int>(poses_.bodies.size()) ||
       !is_instance_drawn(instance)) {
      continue;
    }
    // the ray in mesh coordinates; poses are rigid and placements add a
    // uniform scale, which divides o and d alike, so t is unchanged
    const ksl_SE3f_t pose =
      Placed(poses_.bodies[instance.body_index], instance);
    ksl_vec3f_t o, d;
    ksl_product_dinvvf(&pose, &origin, &o);
    ksl_product_drinvvf(&pose.R, &direction, &d);
    ksl_vec3f_scale(&o, 1.f / instance.scale);
    ksl_vec3f_scale(&d, 1.f / instance.scale);
    const ksl_vec3f_t inverse_d = ksl_vec3f(1.f / d.x, 1.f / d.y, 1.f / d.z);
    stack.assign(1, pick_roots_[instance.mesh_index]);
    while(!stack.empty()) {
      const BvhNode& node = pick_nodes_[stack.back()];
      const int index = stack.back();
      stack.pop_back();
      if(!RayHitsBox(o, inverse_d, node.box_min, node.box_max, t_best)) {
        continue;
      }
      if(node.triangle_count < 0) {
        stack.push_back(node.right_or_first);
        stack.push_back(index + 1); // the left child follows its parent
      } else {
        for(int i = 0; i < node.triangle_count; i++) {
          const int k = node.right_or_first + i;
          const RtTriangle& triangle = pick_triangles_[k];
          float t, b1, b2;
          if(!RayHitsTriangle(o, d, triangle, t_best, t, b1, b2)) {
            continue;
          }
          // a CAD face's triangle sticking out of its trims
          const int32_t face = pick_triangle_faces_[k];
          if(face >= 0 && (face & 1) != 0) {
            const float b0 = 1.f - b1 - b2;
            const float u =
              b0 * triangle.v0[3] + b1 * triangle.v1[3] + b2 * triangle.v2[3];
            const float v =
              b0 * triangle.n0[3] + b1 * triangle.n1[3] + b2 * triangle.n2[3];
            if(!CadInside(pick_cad_trims_, face >> 1, u, v)) {
              continue;
            }
          }
          t_best = t;
        }
      }
    }
  }
  if(t_best == std::numeric_limits<float>::max()) {
    return false;
  }
  point = origin;
  ksl_axpy_vvf(t_best, &direction, &point);
  return true;
}

} // namespace gui
} // namespace shift
