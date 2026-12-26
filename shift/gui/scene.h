#ifndef SHIFT_GUI_SCENE_H_
#define SHIFT_GUI_SCENE_H_

#include "shift/gui/environment.h"
#include <QImage>

#include <array>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "shift/gui/bvh.h"
#include "ksl/SE3.h"
#include "ksl/vec3.h"
#include "shift/gui/cad_scene.h"
#include "shift/gui/mesh_data.h"

namespace shift {
namespace gui {

/*! \brief the identity transform */
/*! \brief the colors of a flexible body's attachments, as drawn by
 * mesh_points.vert (which has the same table): the reference frame's
 * attachment (held) the first, the others the rest in turn */
static constexpr int kAttachmentColorCount = 8;
static constexpr float kAttachmentColors[kAttachmentColorCount][3] = {
  {0.90f, 0.10f, 0.10f}, // the reference: held
  {1.00f, 0.55f, 0.10f}, {0.20f, 0.55f, 1.00f}, {0.25f, 0.80f, 0.30f},
  {0.70f, 0.40f, 0.95f}, {0.95f, 0.85f, 0.20f}, {0.20f, 0.85f, 0.85f},
  {1.00f, 0.45f, 0.75f}};

/*! \brief the color (into kAttachmentColors) of attachment k of a flexible
 * body (body::Flex::get_attachment_nodes) */
inline int AttachmentColorIndex(size_t k) {
  return k == 0 ? 0 : 1 + int((k - 1) % (kAttachmentColorCount - 1));
}

inline ksl_SE3f_t Identity() {
  ksl_SE3f_t d;
  ksl_SE3f_setIdentity(&d);
  return d;
}

struct Vertex {
  float position[3];
  float normal[3];
  float uv[2];
};

/*! \brief a simplified copy of a SceneMesh (BuildSceneMeshLods), drawn by
 * the rasterizer in its place where the mesh covers few pixels */
struct SceneMeshLod {
  /*! \brief the pixels across the screen that the error of a level spans
   * where it is drawn at max_pixels: in the forest scene of shift-pkg the
   * levels cannot be told from the meshes at 8, and shrubs turn to blobs at
   * 32. The viewer's level of detail tolerance scales max_pixels by its
   * ratio to this. */
  static constexpr float kPixelError = 8.f;
  std::vector<Vertex> vertices;
  std::vector<uint32_t> indices;
  /*! drawn when the mesh's bounding sphere spans fewer pixels than this
   * across the screen, at the tolerance kPixelError */
  float max_pixels = 0.f;
  /*! how far the level strays from the mesh, relative to the largest side
   * of the mesh's box; no less than that of the level before */
  float error = 0.f;
  /*! the SceneMesh whose material and textures the level is drawn with (an
   * impostor's, AddSceneMeshImpostor), -1 for the mesh's own */
  int material = -1;
};

/*! \brief a few crossed cards that show a cut-out mesh (foliage) from afar,
 * with its colors and normals baked into textures (BakeSceneMeshImpostor) */
struct SceneMeshImpostor {
  /*! the cards, in the mesh's coordinates; max_pixels from error */
  SceneMeshLod lod;
  /*! the views along x, y and z, in three quarters of a Scene::kTextureSize
   * square: base color (sRGB, alpha 0 where empty) and tangent space
   * normals */
  QImage color;
  QImage normal;
  /*! how far the cards may be from the surfaces they show, relative to the
   * largest side of the mesh's box */
  double error = 0.0;
};

/*! \brief triangle mesh in body (origin frame) coordinates with its
 * material, uploaded once and drawn for each of its SceneInstance */
/*! \brief a texture drawn over a triplanar mesh's own in patches where a
 * noise of the body x, y is above level (SurfaceNoiseLevel) */
struct SceneSurface {
  int base_color_layer = -1; /*!< in Scene::texture_layers, sRGB */
  int normal_layer = -1;     /*!< tangent space, -1 if none */
  float normal_scale = 1.f;
  float texture_scale = 1.f; /*!< tile size (m) */
  float patch_size = 10.f;   /*!< size of the patches (m) */
  float level = 1.f;         /*!< noise level above which it shows */
};

/*! \brief the noise level above which surface number surface (0 or 1) of
 * a mesh covers the fraction coverage of it: a quantile of the noise of
 * surfaces.glsl (Fbm), which this repeats */
float SurfaceNoiseLevel(int surface, double coverage);

struct SceneMesh {
  std::vector<Vertex> vertices;
  std::vector<uint32_t> indices;
  ksl_vec3f_t albedo = ksl_vec3f(0.6f, 0.6f, 0.6f);
  float roughness = 0.6f;
  float metallic = 0.f;
  float opacity = 1.f; /*!< 0 lets all light through, 1 none */
  /*! cut out where the base color texture's alpha is below this (leaves,
   * blades of grass); 0 for none */
  float alpha_cutoff = 0.f;
  /*! the share of the light on it that its retroreflective sheeting
   * returns toward where the light came from (signs and markers, as the
   * pavement markers of a road do), 0 for none */
  float retroreflective = 0.f;
  /*! the light it gives off of itself (linear RGB, a glTF material's
   * emissive), added to its shading, as the lit lens of a traffic signal */
  ksl_vec3f_t emissive = ksl_vec3f(0.f, 0.f, 0.f);

  // texture layers in Scene::texture_layers, -1 if none; texture values
  // multiply the factors above
  int base_color_layer = -1;         /*!< sRGB encoded */
  int metallic_roughness_layer = -1; /*!< G roughness, B metallic */
  int normal_layer = -1;             /*!< tangent space */
  float normal_scale = 1.f;
  bool triplanar = false; /*!< project along the body axes instead of uv */
  float texture_scale = 1.f; /*!< triplanar tile size */
  /*! triplanar textures: shift their tiles at random in patches, and vary
   * the brightness, so that the tiles do not show */
  bool texture_variation = false;
  /*! triplanar: textures drawn over the mesh's own in patches
   * (shift::core::terrain::SurfaceTexture), at most two */
  std::vector<SceneSurface> surfaces;
  bool hex_tiling = false; /*!< triplanar, each plane hex-tiled (terrains) */
  /*! of a terrain: rectangles x0, y0, x1, y1 of its frame (its uv) not
   * drawn, where regions of it are drawn as surfaces of their own; the
   * raster shader takes the first 4 (MaterialUniforms) */
  std::vector<std::array<float, 4>> holes;

  ksl_vec3f_t bounds_min = ksl_vec3f(0.f, 0.f, 0.f);
  ksl_vec3f_t bounds_max = ksl_vec3f(0.f, 0.f, 0.f);

  /*! the light (Scene::lights) the mesh glows with, -1 if none
   * (shift::core::light::Base::get_glow): its color times the light's
   * diffuse color and intensity is added to its shading. Bodies that load
   * the same files share the mesh, and so the glow */
  int glow_light = -1;

  /*! the material map (Scene::material_maps) of the terrain the mesh
   * triangulates, -1 if none: its materials replace the mesh's own
   * textures */
  int material_map = -1;

  /*! placed instances (scenery) farther than this from the camera are not
   * drawn by the rasterizer (m); 0 for no limit */
  float draw_distance = 0.f;

  /*! simplified copies, each coarser than the one before, drawn far from
   * the camera (BuildSceneMeshLods, AddSceneMeshImpostor) */
  std::vector<SceneMeshLod> lods;

  /*! the terrain (Scene::terrains) the mesh triangulates, -1 if none: it is
   * drawn tessellated from the terrain's maps where the device can, and as
   * this mesh otherwise and by the ray tracer */
  int terrain = -1;
  /*! the surface of a flexible body's finite element mesh: its vertices
   * (undeformed here) move with the deformation shown, see FlexUpdate and
   * DeformFlexMesh, drawn, ray traced and picked deformed */
  bool deformable = false;
  /*! of a deformable mesh: the edges of its elements on the surface, pairs
   * of vertices, each 6-node triangle's sides as two lines through its
   * midside nodes, each edge once (Viewport::set_flex_mesh_edges) */
  std::vector<uint32_t> edge_indices;
  /*! of a deformable mesh: a vertex at each node an attachment ties to its
   * frame (body::Flex::get_attachment_nodes) that lies on the surface,
   * drawn as points (Viewport::set_flex_constrained_nodes), and a vertex
   * at each attachment's frame. Each such vertex carries its attachment's
   * color in uv[1], 1 + AttachmentColorIndex (0 elsewhere): a flexible
   * mesh has no texture, and its uv[0] is the stress map's */
  std::vector<uint32_t> constrained_vertices;
  /*! of a deformable mesh: the spider of each attachment, a line from its
   * frame's vertex to each of its nodes on the surface, pairs of vertices
   * (drawn with constrained_vertices) */
  std::vector<uint32_t> spider_indices;
  /*! of a deformable mesh: the displacement of each vertex in each of
   * flex_columns shapes, x, y, z, the shapes of a vertex together
   * (3 (v flex_columns + j) + c) */
  std::vector<float> flex_basis;
  uint32_t flex_columns = 0;
  /*! of a deformable mesh: the coefficients are the displacements of the
   * vertices themselves, x, y, z of each (flex_columns = 3 vertices), and
   * there is no basis: a mesh the CPU shapes as it deforms (an ANCF
   * cable's tube, whose sections turn with it) */
  bool flex_direct = false;
  /*! with flex_direct: the stress of each vertex can be drawn, computed by
   * the CPU as well: FlexUpdate::stress_coefficients is then the stress
   * itself, sigma_xx, sigma_yy, sigma_zz, tau_xy, tau_yz, tau_zx of each
   * vertex in turn, and there is no flex_stress_basis and no peak */
  bool flex_direct_stress = false;
  /*! of a deformable mesh: the stress at each vertex in each of the
   * flex_columns shapes (body::Flex::get_surface_stresses), sigma_xx,
   * sigma_yy, sigma_zz, tau_xy, tau_yz, tau_zx at 6 (v flex_columns + j) +
   * c; empty if the body has none */
  std::vector<float> flex_stress_basis;
  /*! of a deformable mesh: the point FlexUpdate::rotation turns about */
  ksl_vec3f_t flex_centroid = ksl_vec3f(0.f, 0.f, 0.f);
  /*! of a mesh drawn on a flexible body (not its meshed solid), deformed
   * with the body's surface: the body, by index into the poses; it is not
   * drawn while the body's stresses are. -1 for other meshes */
  int flex_visual_body = -1;
  /*! a copy of a scenery mesh for one item whose plants bend
   * (force_module::Vegetation): the CPU writes its vertices as they bend
   * (BendUpdate), drawn and ray traced bent, with no levels of detail */
  bool bendable = false;
};

/*! \brief the vertices of a bendable mesh (SceneMesh::bendable) as its
 * plant is bent now, positions and normals in its own coordinates */
struct BendUpdate {
  int mesh = 0; /*!< in Scene::meshes */
  std::vector<Vertex> vertices;
};

/*! \brief an elevation map terrain for the tessellation shaders: its
 * control points, from which the shaders evaluate the same surface as
 * terrain::Basic::LocalZ (cubic B-spline or bilinear) */
struct SceneTerrain {
  int mesh_index = -1; /*!< its SceneMesh, for the material */
  int width = 0;       /*!< control points along x */
  int height = 0;      /*!< control points along y */
  /*! control points as z (down) of the terrain frame: width by height, x
   * fastest, or with tile_size the tiles of tile_table one after the
   * other, each tile_size by tile_size, x fastest; kMissingZ where the
   * terrain has none */
  std::vector<float> z;
  /*! 0: z holds every control point; else the side of the square tiles
   * of a sparse terrain, which holds only the tiles with control points */
  int tile_size = 0;
  /*! of a sparse terrain, the tables of its levels one after the other
   * (levels): of each its tiles along x by along y, x fastest, the index
   * of each tile in z, -1 for one with no control points */
  std::vector<int32_t> tile_table;
  /*! \brief a level of a sparse terrain (terrain::Basic::get_level), its
   * control points 2^l times x_scale and y_scale apart, the first at the
   * origin of the terrain frame */
  struct Level {
    int width = 0;   /*!< control points along x */
    int height = 0;  /*!< control points along y */
    int tiles_x = 0; /*!< tiles along x */
    int tiles_y = 0; /*!< tiles along y */
    int table = 0;   /*!< the first entry of its table in tile_table */
  };
  /*! of a sparse terrain its levels, the finest (width by height) first;
   * the surface at a point is that of the finest with the control points
   * about it, as terrain::Basic::LocalZ finds it */
  std::vector<Level> levels;
  /*! \brief the extent of the surface along x and y (m), of all levels */
  float x_extent() const;
  float y_extent() const;
  /*! the z of a missing control point */
  static constexpr float kMissingZ = 3.0e38f;
  float x_scale = 1.f; /*!< spacing of the control points (m) */
  float y_scale = 1.f;
  bool bicubic = true;
  /*! a deformable terrain (shift::core::terrain::Scm): the control points
   * are the levels of its nodes, which the physics interpolates bilinearly;
   * the viewport may draw them smoothly (Viewport::set_smooth_terrain) */
  bool deformable = false;
  /*! of a deformable terrain: its mesh (mesh_index) has this many
   * triangle pairs along each side of a cell, so that the ray tracer can
   * draw the smooth surface (Viewport::ShapeRtTerrain) */
  int mesh_subdivisions = 1;
  ksl_SE3f_t pose = Identity(); /*!< terrain frame to world */
};

/*! \brief the particles of an SPH soil (shift::core::terrain::Sph), each
 * drawn as an instance of a sphere mesh (SceneMesh, without instances of
 * its own) at its centre, or as one surface over spheres of radius
 * (Viewport::set_particle_surface), with the sphere's material; their
 * centres change with the time shown (see
 * Simulation::TakeParticleUpdates). Raster only: the ray tracer does not
 * draw them. */
struct SceneParticles {
  int mesh_index = -1; /*!< the sphere, about the origin, in world units */
  float radius = 0.f;
  /*! a liquid (shift::core::force_module::SphFluid), drawn as a clear volume
   * that refracts, disperses and absorbs light, in place of the opaque
   * surface of a soil */
  bool liquid = false;
  /*! of a liquid: the refractive index at the d line, 587.6 nm (at the
   * sodium D lines, 589.3 nm, it is the same to 1e-4) */
  float refractive_index = 1.333f;
  /*! of a liquid: the Abbe number, (n_d - 1) / (n_F - n_C), of its
   * dispersion */
  float abbe_number = 55.7f;
  /*! of a liquid: its absorption coefficients (1/m) of red, green and blue
   * light, at the wavelengths of the channels (LiquidOptics); here those of
   * pure water at 611.3, 549.1 and 464.3 nm, interpolated in the table of
   * R. M. Pope and E. S. Fry, Absorption spectrum (380-700 nm) of pure
   * water. II. Integrating cavity measurements, Applied Optics 36(33),
   * 8710-8723 (1997) */
  ksl_vec3f_t absorption = ksl_vec3f(0.2655f, 0.0555f, 0.01009f);
  /*! of a liquid: still water around it (SphFluid's still_water), level at
   * still_level (z, down) within still_extent (x0, x1, y0, y1) and outside
   * still_box (x0, x1, y0, y1, the box of the liquid's first terrain), the
   * liquid's surface faded to the level across still_blend (m) inside the
   * box's sides */
  bool still = false;
  /*! of a liquid: its domain (SphFluid::get_domain: x0, x1, y0, y1 and the
   * deepest z), if bounded; the particles out of it, lost to the liquid,
   * are left out of the field of the liquid drawn, so that a few of them
   * falling under the terrain do not stretch it and coarsen its voxels */
  bool bounded = false;
  float domain[5] = {0.f, 0.f, 0.f, 0.f, 0.f};
  float still_level = 0.f;
  float still_extent[4] = {0.f, 0.f, 0.f, 0.f};
  float still_box[4] = {0.f, 0.f, 0.f, 0.f};
  float still_blend = 0.f;
  /*! of a liquid with still water: the waves on it (SphFluid::
   * get_still_waves), a grid of wave_dims cells of side wave_spacing from
   * the corner wave_origin (x, y), whose elevations (up from the level)
   * change with the time shown (ParticleUpdate::waves) */
  bool waves = false;
  float wave_origin[2] = {0.f, 0.f};
  float wave_spacing = 0.f;
  int wave_dims[2] = {0, 0};
  /*! how far beyond the sides of still_box the caustics of the still water
   * are traced (still_water's waves' caustic_reach), negative for all of
   * the waves' grid */
  float caustic_reach = -1.f;
};

/*! \brief a material of the ground (shift::core::environment::
 * SurfaceMaterial), drawn by triplanar projection along the world axes */
struct SceneGroundMaterial {
  int base_color_layer = -1; /*!< sRGB, -1 for the color alone */
  int normal_layer = -1;     /*!< tangent space, -1 if none */
  int roughness_layer = -1;  /*!< G roughness, -1 if none */
  int height_layer = -1;     /*!< R height (light high), -1 if none */
  float texture_scale = 1.f; /*!< tile size (m) */
  float normal_scale = 1.f;
  float height_scale = 0.f;       /*!< m, depth of the height map's relief */
  ksl_vec3f_t color = ksl_vec3f(1.f, 1.f, 1.f); /*!< linear factor of the texture */
  float roughness = 0.9f;         /*!< factor of the roughness map */
  std::string label;              /*!< what cameras label its pixels */
  bool hex_tiling = false; /*!< textures hex-tiled (hex_tiling.glsl) */
  /*! the variation of its look over the ground
   * (core::environment::GroundVariation): size of its patches (m, 0 for
   * none), brightness, hue and fines shares, size of the fines' patches */
  float variation_scale = 0.f;
  float variation_brightness = 0.f;
  float variation_hue = 0.f;
  float variation_fines = 0.f;
  float variation_fines_scale = 5.f;
  /*! the loose stones drawn over it (core::environment::GroundStones):
   * coverage (0 for none), median size (m), relief (m) and shade */
  float stones_coverage = 0.f;
  float stones_size = 0.02f;
  float stones_relief = 0.005f;
  float stones_shade = 0.3f;
  /*! the tires' marks (core::environment::GroundMarks): darkening (0 for
   * none) and smoothing of the stones */
  float marks_darkening = 0.f;
  float marks_smoothing = 0.5f;
  /*! share of its surface wet, darkened as wet ground (WetShare) */
  float wet = 0.f;
};

/*! \brief the surface materials of a terrain by area
 * (shift::core::terrain::MaterialMap): the material of each sample, and
 * the width over which neighbors blend */
struct SceneMaterialMap {
  ksl_SE3f_t world_to_map = Identity(); /*!< world to the terrain frame */
  int width = 0;           /*!< samples along x */
  int height = 0;          /*!< samples along y */
  float x_scale = 1.f;     /*!< spacing of the samples (m) */
  float y_scale = 1.f;
  float blend_width = 0.5f; /*!< m, on either side of a boundary */
  /*! index in materials of each sample, x fastest, or with tile_size the
   * tiles of tile_table one after the other as SceneTerrain::z;
   * kMissing where the map has none */
  std::vector<uint8_t> indices;
  int tile_size = 0; /*!< as SceneTerrain::tile_size */
  std::vector<int32_t> tile_table; /*!< as SceneTerrain::tile_table */
  /*! the index of a sample with no material */
  static constexpr uint8_t kMissing = 0xff;
  std::vector<SceneGroundMaterial> materials;

  /*! \brief a level of the aerial image over the map
   * (core::terrain::MapImage): its samples over a box of them */
  struct ImageLevel {
    int i0 = 0, j0 = 0;        /*!< the first sample of the box */
    int width = 0, height = 0; /*!< samples of the box along x, y */
    /*! the samples, x fastest, each 8 bit sRGB red, green, blue and alpha
     * from the least significant byte (unpackUnorm4x8); 0, transparent
     * black, where the level has none */
    std::vector<uint32_t> pixels;
    /*! the heights above the ground at the samples, in units of
     * image_height_scale, as pixels; empty for none */
    std::vector<uint8_t> heights;
  };
  /*! the levels of the image, level l spaced 2^l image_x_scale by 2^l
   * image_y_scale, sample (i, j) at x, y of the terrain frame (2^l
   * image_x_scale i, 2^l image_y_scale j); empty for no image */
  std::vector<ImageLevel> image;
  float image_x_scale = 1.f;
  float image_y_scale = 1.f;
  float image_height_scale = 0.f; /*!< m of a unit of the heights */

  /*! \brief a road whose lane markings are painted on the map
   * (core::terrain::Road): its half width and its lines (m), each line's
   * middle the distance from the middle of the road, and their colors
   * (linear) */
  struct Road {
    float half_width = 0.f;
    float center_line = 0.f; /*!< middle of each of the double line */
    float center_width = 0.f;
    float edge_line = 0.f; /*!< middle of each line along an edge */
    float edge_width = 0.f;
    ksl_vec3f_t center_color = ksl_vec3f(0.f, 0.f, 0.f);
    ksl_vec3f_t edge_color = ksl_vec3f(0.f, 0.f, 0.f);
    /*! the pavement markers: from one (or pair) to the next along the
     * road (0 for none), the first half a spacing along; from the middle
     * to each of a pair (0 for one on the middle), how much further along
     * the left one is; the length and width of each, their color
     * (linear) and height; and the recess of each: its length, that of its
     * floor, its width (0 length for none) and its depth */
    float marker_spacing = 0.f;
    float marker_offset = 0.f;
    float marker_stagger = 0.f;
    float marker_length = 0.f;
    float marker_width = 0.f;
    ksl_vec3f_t marker_color = ksl_vec3f(0.f, 0.f, 0.f);
    float recess_length = 0.f;
    float recess_flat = 0.f;
    float recess_width = 0.f;
    float marker_height = 0.f;
    float recess_depth = 0.f;
    /*! 1 for non-reflective domes, marker_length across, 0 for
     * retroreflective blocks */
    float marker_dome = 0.f;
    /*! the asphalt berms along its edges (core::terrain::Road): the
     * height, crest, level top, base and offset from the edge of their
     * section (m), and the stretches of each side, start and end along the
     * road by start (m), none if empty */
    float berm_height = 0.f;
    float berm_crest = 0.f;
    float berm_top = 0.f;
    float berm_base = 0.f;
    float berm_offset = 0.f;
    std::vector<float> berm_right;
    std::vector<float> berm_left;
    /*! the asphalt, in materials: the material most found under the
     * middle, -1 for none */
    int material = -1;
  };
  std::vector<Road> roads;
  /*! the middles of the roads as straight pieces, x0, y0, x1, y1 each (m,
   * terrain frame), and the index in roads of each */
  std::vector<float> road_pieces;
  std::vector<int32_t> road_piece_road;
  /*! the distance along its road of the start of each piece (m) */
  std::vector<float> road_piece_station;
  /*! a grid of squares road_cell (m) a side from road_origin (x, y of the
   * terrain frame), road_cells_x by road_cells_y, x fastest: square k lists
   * the pieces within reach of it (those nearest a point in it, within the
   * half width of their road), road_cell_pieces[road_cell_start[k]] to
   * road_cell_pieces[road_cell_start[k + 1] - 1] */
  float road_origin[2] = {0.f, 0.f};
  float road_cell = 0.f;
  int road_cells_x = 0;
  int road_cells_y = 0;
  std::vector<int32_t> road_cell_start;
  std::vector<int32_t> road_cell_pieces;
};

/*! \brief a light of the model (shift::core::light), attached to a frame
 * of a body. Spot, directional and IES lights shine along the -z axis of
 * that frame; an IES light's horizontal angle 0 is its x axis. */
struct SceneLight {
  enum Type { kPoint = 0, kSpot = 1, kDirectional = 2, kIes = 3 };
  Type type = kPoint;
  int body_index = 0;
  ksl_SE3f_t frame = Identity(); /*!< light frame with respect to the body
                                    origin */
  ksl_vec3f_t ambient = ksl_vec3f(0.f, 0.f, 0.f);  /*!< Ka */
  ksl_vec3f_t diffuse = ksl_vec3f(0.f, 0.f, 0.f);  /*!< Kd */
  ksl_vec3f_t specular = ksl_vec3f(0.f, 0.f, 0.f); /*!< Ks */
  float intensity = 1.f; /*!< factor of diffuse and specular at the start;
                          * Poses::lights at the time shown */
  ksl_vec3f_t attenuation = ksl_vec3f(1.f, 0.f, 0.f); /*!< c, l, q */
  /*! cd at intensity 1, the cast over SceneEnvironment::white_lux; 0: in
   * the units of Kd (light::Base::get_luminous_intensity) */
  float luminous_intensity = 0.f;
  /*! cd/m^2 of the meshes that glow with it at intensity 1; 0: they glow
   * with Kd times intensity (light::Base::get_glow_luminance) */
  float glow_luminance = 0.f;
  /*! \brief the factor of Kd of the light cast at the dimmer (its
   * intensity at the time shown), white_lux shown as white: the dimmer, or
   * in photometric units luminous_intensity times it over white_lux */
  float Cast(float dimmer, float white_lux) const {
    return luminous_intensity > 0.f ? dimmer * luminous_intensity / white_lux
                                    : dimmer;
  }
  /*! \brief the factor of Kd of the glow of its meshes at the dimmer: the
   * dimmer, or the lens's luminance over that of white, pi glow_luminance
   * over white_lux, times it */
  float Glow(float dimmer, float white_lux) const {
    return glow_luminance > 0.f
             ? dimmer * float(M_PI) * glow_luminance / white_lux
             : dimmer;
  }
  float cone_angle = 0.f;       /*!< spot: half angle (rad) */
  float inner_cone_angle = 0.f; /*!< spot: half angle of full light */
  int ies_profile = -1;         /*!< IES: index in Scene::ies_profiles */
  /*! the light of the flames at a tailpipe (Flames), not of the model: left
   * out while none burns */
  bool flame = false;
};

/*! \brief a mesh drawn with the pose of a body */
struct SceneInstance {
  int mesh_index = 0; /*!< in Scene::meshes */
  int body_index = 0;
  /*! the mesh in the body's coordinates, scaled by scale about its origin
   * and then placed (scenery placed over a fixed body) */
  ksl_SE3f_t placement = Identity();
  float scale = 1.f;
  /*! whether the mesh is placed other than at the body's origin */
  bool is_placed() const {
    return scale != 1.f || placement.t.x != 0.f || placement.t.y != 0.f ||
           placement.t.z != 0.f || placement.R.at[0][0] != 1.f ||
           placement.R.at[1][1] != 1.f || placement.R.at[2][2] != 1.f;
  }
};

/*! \brief renderable content of a model, in shift world coordinates (+z
 * down). Bodies that load the same mesh files share one SceneMesh and are
 * drawn as instances of it. */
/*! \brief a readout of the overlay (shift::core::overlay::Readout) as the
 * viewport draws it: where, how large and in what style; its text at the
 * time shown comes with the poses (Poses::overlay) */
struct SceneReadout {
  float position[2] = {0.04f, 0.06f}; /*!< fractions of the frame, top left */
  /*! the point of the readout at position: -1, 0 or 1 across (left, middle,
   * right) and down (top, middle, bottom) */
  int anchor[2] = {-1, -1};
  float size = 0.05f; /*!< height of the number, fraction of the frame's */
  float units_size = 0.6f; /*!< of size */
  float label_size = 0.6f; /*!< of size */
  std::string font;        /*!< family; empty: Inter */
  int weight = 600;        /*!< of the number, as CSS: 400, 600 or 700 */
  float color[4] = {1.f, 1.f, 1.f, 1.f};
  float label_color[4] = {1.f, 1.f, 1.f, 0.75f};
  float background[4] = {0.f, 0.f, 0.f, 0.45f};
  float shadow[4] = {0.f, 0.f, 0.f, 0.6f};
};

/*! \brief the text of a readout at the time shown */
struct OverlayText {
  std::string label;
  std::string number;
  std::string units;
  bool operator==(const OverlayText& other) const {
    return label == other.label && number == other.number &&
           units == other.units;
  }
};

/*! \brief the grid of cells over a body's surfaces of a wetness sensor
 * (shift::core::sensor::Wetness::Grid): cell (i, j, k) spans origin + [i,
 * i + 1) cell_size along x, and so on, in the body's coordinates; its
 * surface cell is Scene::wet_slots[first_slot + i + dims[0] (j + dims[1] k)]
 * (-1 none), an index of the cells' states (Simulation::TakeWetnessUpdate) */
struct SceneWetGrid {
  int body = 0;
  float origin[3] = {0.f, 0.f, 0.f};
  int dims[3] = {0, 0, 0};
  int64_t first_slot = 0;
  float cell_size = 0.03f;
  float runoff_time = 20.f;
  float evaporation_time = 900.f;
};

struct Scene {
  static constexpr int kTextureSize = 1024;
  /*! the side of the images larger than kTextureSize (large_texture_layers),
   * as the detailed textures of a vehicle seen up close */
  static constexpr int kLargeTextureSize = 4096;
  /*! layers from this one on are large_texture_layers[layer - kLargeLayer] */
  static constexpr int kLargeLayer = 1 << 16;

  std::vector<SceneMesh> meshes;
  /*! grouped by mesh: the instances of a mesh are contiguous */
  std::vector<SceneInstance> instances;
  int body_count = 0;
  /*! the particles of the DEM (shift::core::force_module::Dem): their poses
   * follow the bodies' in Poses::bodies, from body_count, and each is drawn
   * as an instance of the mesh of its shape */
  int dem_particle_count = 0;
  /*! the stones the tires throw (Debris): their poses follow the
   * particles', each drawn as an instance of the mesh of its shape and
   * size */
  int debris_count = 0;
  /*! texture images, all kTextureSize square, RGBA8888 */
  std::vector<QImage> texture_layers;
  /*! the texture images larger than kTextureSize, all kLargeTextureSize
   * square, RGBA8888: layers kLargeLayer and on */
  std::vector<QImage> large_texture_layers;
  std::vector<SceneTerrain> terrains;
  /*! the material maps of the terrains, at most kMaxMaterialMaps; their
   * materials together at most kMaxGroundMaterials */
  std::vector<SceneMaterialMap> material_maps;
  static constexpr int kMaxMaterialMaps = 8;
  static constexpr int kMaxGroundMaterials = 64;

  std::vector<SceneParticles> particles;
  /*! the grids of the wetness sensors, and the surface cell of each of
   * their cells (SceneWetGrid) */
  std::vector<SceneWetGrid> wet_grids;
  std::vector<int32_t> wet_slots;
  int wet_cell_count = 0;
  /*! CAD geometry, tessellated from its exact surfaces where the device
   * can; not drawn otherwise, nor ray traced */
  std::vector<SceneCad> cads;

  /*! the lights of the model; the viewer draws them in place of its sun */
  std::vector<SceneLight> lights;
  /*! the readouts of the overlay of the model, in the order drawn */
  std::vector<SceneReadout> readouts;
  /*! IES distributions over kIesVertical vertical angles, 0 (the nadir,
   * -z of the light frame) to pi, by kIesHorizontal horizontal angles, 0
   * to 2 pi inclusive, vertical fastest; normalized to a peak of 1 */
  static constexpr int kIesVertical = 128;
  static constexpr int kIesHorizontal = 65;
  std::vector<std::vector<float>> ies_profiles;

  /*! the sky, sun and fog */
  SceneEnvironment environment;
};

/*!
@brief the ray tracing triangles of a mesh in body coordinates and their
bounding volume hierarchy (BuildBvh), node and triangle indices from 0
*/
struct SceneMeshBvh {
  std::vector<RtTriangle> triangles;
  /*! per triangle, in the order of triangles: its index in the mesh when
   * tagged, else -1 */
  std::vector<int32_t> faces;
  std::vector<BvhNode> nodes; //!< empty if the mesh has no triangles
};

/*! \brief the triangles of mesh, with its texture coordinates in their
 * spare components, and their hierarchy; tagged: each triangle's index in
 * the mesh in faces, followed through the reordering */
SceneMeshBvh BuildSceneMeshBvh(const SceneMesh& mesh, bool tagged);

/*! \brief fills mesh.lods with its levels of detail when it has enough
 * triangles to gain from them: each level about a quarter of the triangles
 * of the one before, drawn where its error spans less than about two
 * pixels.
 * Cut-out cards (alpha_cutoff, foliage) are thinned by keeping a share of
 * their parts, enlarged to the same area (geometry::PruneComponents);
 * other meshes are simplified by quadric error collapses
 * (geometry::SimplifyQuadric), or by clustering
 * (geometry::SimplifyGrid) where those stop short. */
void BuildSceneMeshLods(SceneMesh& mesh);

/*! \brief the impostor of a cut-out mesh (alpha_cutoff, foliage) with a
 * base color texture and levels of detail: three cards through the center
 * of its box, across x, y and z, each showing the mesh as seen along its
 * axis (from +x, +y, +z), the nearest surface that is not cut out at each
 * texel. Returns false for other meshes. Reads only scene's textures, so
 * meshes may be baked at once on many threads. */
bool BakeSceneMeshImpostor(const Scene& scene, const SceneMesh& mesh,
                           SceneMeshImpostor& impostor);

/*! \brief add the impostor of scene.meshes[mesh] as its coarsest level of
 * detail: its textures become layers of scene, and its material a SceneMesh
 * of no instances (the mesh's, with the baked textures), which the level
 * names */
void AddSceneMeshImpostor(Scene& scene, int mesh, SceneMeshImpostor impostor);

/*!
@brief Loads the texture images of a scene into its layers, once per file,
and once per embedded image of the same data (the same texture of the parts
of a vehicle, each its own mesh file); an image larger than
Scene::kTextureSize into Scene::large_texture_layers
*/
class TextureLoader {
public:
  explicit TextureLoader(Scene& scene)
    : scene_(scene) {}

  /*! \brief images embedded in mesh files, read by Load in place of files
   * when a path is one of their keys; they must outlive the loader */
  void AddEmbedded(const std::map<std::string, EmbeddedTexture>& images);

  /*! \brief layer holding an image file or embedded image, -1 if it can't
   * be read; Scene::kLargeLayer and on if it is larger than
   * Scene::kTextureSize */
  int Load(const std::string& path);

  /*! \brief layer holding metallic (B) and roughness (G), from a packed
   * glTF image or from separate single channel images; -1 if none */
  int LoadMetallicRoughness(const std::string& packed,
                            const std::string& metallic,
                            const std::string& roughness);

private:
  /*! \brief the image of a file or embedded image as it is, null if it
   * can't be read */
  QImage ReadImage(const std::string& path);
  /*! \brief the image scaled to size square, RGBA8888 */
  static QImage Fit(QImage image, int size);
  /*! \brief the image, kTextureSize square, RGBA8888 */
  QImage Read(const std::string& path);

  Scene& scene_;
  std::map<std::string, int> layers_;
  std::map<std::string, const EmbeddedTexture*> embedded_;
};

/*! \brief body origin poses with respect to the inertial frame at one
 * output time, then those of the particles (Scene::dem_particle_count): the
 * poses of their principal axes at their centers of mass */
struct Poses {
  double time = 0.0;
  std::vector<ksl_SE3f_t> bodies;
  /*! the speed of each particle (Scene::dem_particle_count), of its center of
   * mass; empty where none was recorded (the particles as the model placed
   * them) */
  std::vector<float> particle_speeds;
  /*! the intensity of each of Scene::lights at the time (a controller may
   * change it, as a brake lamp); empty: SceneLight::intensity */
  std::vector<float> lights;
  /*! the text of each of Scene::readouts at the time */
  std::vector<OverlayText> overlay;
};

/*! \brief a rectangle of control points of a terrain (SceneTerrain) that
 * changed, a deformable terrain (shift::core::terrain::Scm) at the time
 * shown */
struct TerrainUpdate {
  int terrain = 0; /*!< in Scene::terrains */
  int x = 0;       /*!< first control point along x */
  int y = 0;       /*!< first control point along y */
  int width = 0;
  int height = 0;
  std::vector<float> z; /*!< width * height, x fastest */
};

/*! \brief the particles of an SPH soil (SceneParticles) at the time shown */
struct ParticleUpdate {
  int particles = 0;         /*!< in Scene::particles */
  std::vector<float> centers; /*!< x, y, z in the world, then 0, each */
  /*! of a liquid: the markers on the bodies that bound it, x, y, z in the
   * world, then 0, each: the ray tracer adds those the liquid wets to its
   * field (liquid_field.glsl), so that the field does not thin out along
   * the walls */
  std::vector<float> boundary;
  /*! of a liquid with waves on its still water (SceneParticles::waves): the
   * elevation of each of their cells, i + nx j (m, up from the level) */
  std::vector<float> waves;
};

/*! \brief the deformation of a deformable mesh (SceneMesh::deformable)
 * at the time shown, in its body's origin coordinates: each vertex x0
 * moves to
 * \f[ x_0 + \sum_j a_j \underline{s}_j + \underline{t} +
 *     \underline{\theta} \times (x_0 - \underline{c}) \f]
 * with a the coefficients, s the vertex's shapes (SceneMesh::flex_basis),
 * t the translation, theta the rotation and c SceneMesh::flex_centroid;
 * the normals follow the deformed triangles. Only these are uploaded as
 * the mesh deforms; the viewport deforms it on the GPU */
struct FlexUpdate {
  int mesh = 0; /*!< in Scene::meshes */
  std::vector<float> coefficients; /*!< SceneMesh::flex_columns of them */
  ksl_vec3f_t translation = ksl_vec3f(0.f, 0.f, 0.f);
  ksl_vec3f_t rotation = ksl_vec3f(0.f, 0.f, 0.f);
  /*! the stress drawn (SceneMesh::flex_stress_basis): none, or a quantity
   * of the stress of the deformation of stress_coefficients (as the
   * coefficients, but not magnified by the deformation scale), mapped to
   * [0, 1] over the range (FlexStressMapped) in each vertex's uv[0] */
  enum class Stress { kNone, kRange, kAutomatic };
  Stress stress = Stress::kNone;
  std::vector<float> stress_coefficients;
  /*! with kRange: the quantity mapped to 0 and to 1 (the safety factor's
   * always: its colors run the other way, the map's end at range[0]); with
   * kAutomatic, from 0 (a signed quantity's: -the largest magnitude) to the
   * largest magnitude on the mesh */
  float stress_range[2] = {0.f, 1.f};
  /*! the quantity drawn: the von Mises stress; the Tresca stress (the
   * largest principal stress less the smallest); the principal stresses,
   * largest first; a component, in the body's coordinates; or the safety
   * factor, yield_strength / the von Mises stress (FlexStressValue gives
   * the von Mises stress, FlexStressMapped the factor) */
  enum class Quantity {
    kVonMises,
    kTresca,
    kMaxPrincipal,
    kMiddlePrincipal,
    kMinPrincipal,
    kXx,
    kYy,
    kZz,
    kXy,
    kYz,
    kZx,
    kSafetyFactor
  };
  Quantity quantity = Quantity::kVonMises;
  float yield_strength = 0.f; /*!< kSafetyFactor's */
  /*! draw at each vertex the greatest (in magnitude) of the quantity now
   * and at the states recorded up to now (the peak), which the drawing
   * keeps: those not folded into it yet are peak_samples, peak_columns
   * stress coefficients each (of the first columns of the basis: the
   * elastic coordinates), the first of them state peak_first; peak_first 0
   * starts the peak again */
  bool peak = false;
  size_t peak_first = 0;
  size_t peak_columns = 0;
  std::vector<float> peak_samples;
};

/*! \brief whether a quantity of the stress has a sign (a principal stress
 * or a component), whose automatic range is symmetric about 0 */
bool FlexStressSigned(FlexUpdate::Quantity quantity);

/*! \brief the principal stresses of s, \f$(\sigma_{xx}, \sigma_{yy},
 * \sigma_{zz}, \tau_{xy}, \tau_{yz}, \tau_{zx})\f$, largest first: the
 * eigenvalues of the symmetric stress tensor in closed form (O. K. Smith,
 * "Eigenvalues of a symmetric 3 x 3 matrix", Communications of the ACM
 * 4(4), 1961, p. 168), as flex_common.glsl */
void FlexPrincipalStresses(const float s[6], float principal[3]);

/*! \brief the quantity of the stress s (as FlexPrincipalStresses); the
 * safety factor's is the von Mises stress (as flex_common.glsl) */
float FlexStressValue(const float s[6], FlexUpdate::Quantity quantity);

/*! \brief the quantity of the stress of vertex vertex of a deformable mesh
 * in the deformation with the given coefficients of the first count
 * columns of its stress basis (\f$\underline{\sigma} = \sum_j a_j
 * \underline{\sigma}_j\f$) */
float FlexStressAt(const SceneMesh& mesh, const float* coefficients,
                   size_t count, size_t vertex, FlexUpdate::Quantity quantity);

/*! \brief a quantity of the stress drawn (FlexStressValue) mapped to [0,
 * 1] over update's range; largest is the largest magnitude on the mesh (as
 * flex_normals.comp) */
float FlexStressMapped(const FlexUpdate& update, float value, float largest);

/*! \brief the vertices of a deformable mesh deformed as update says, on
 * the CPU (as the viewport's compute shaders do; where it has none), with
 * the stress drawn in uv[0]; peak, if given, is the greatest at each vertex
 * kept from update to update (FlexUpdate::peak). Returns the largest
 * magnitude of the quantity drawn on the mesh (0 if update draws none) */
float DeformFlexMesh(const SceneMesh& mesh, const FlexUpdate& update,
                     std::vector<Vertex>& vertices,
                     std::vector<float>* peak = nullptr);

/*! \brief the displacement of each sample of a flexible body's CAD
 * (SceneCad::flex_mesh) deformed as update says (of its mesh), body
 * coordinates: x, y, z, 0 per sample, as flex_field.comp */
void FlexCadField(const SceneCad& cad, const SceneMesh& mesh,
                  const FlexUpdate& update, std::vector<float>& field);

/*! \brief values (4 per sample of cad: the field, or the sample points)
 * at (u, v) of a patch, Catmull-Rom over its grid of samples (the end
 * intervals extended linearly), and their derivatives along u and v, as
 * flex_field.glsl */
ksl_vec3f_t FlexCadInterpolate(const SceneCad& cad,
                               const std::vector<float>& values, int patch,
                               float u, float v, ksl_vec3f_t* along_u,
                               ksl_vec3f_t* along_v);

/*! \brief area weighted vertex normals of a triangle mesh; a vertex of no
 * area gets a zero normal */
void ComputeNormals(std::vector<Vertex>& vertices,
                    const std::vector<uint32_t>& indices);

/*! a mesh of the fixed body larger than this many times the box of the
 * moving bodies is land about the model (SceneBounds) */
constexpr float kSceneBoundsSurroundings = 10.f;

/*! \brief world space bounding box of the model's meshes in the given
 * poses, to frame it: those of its moving bodies, and of the fixed body
 * those no larger than kSceneBoundsSurroundings times them and no farther
 * from them than that; not the
 * terrains, the scenery or the land about the model */
void SceneBounds(const Scene& scene, const Poses& poses, ksl_vec3f_t& box_min,
                 ksl_vec3f_t& box_max);

/*! \brief the instances SceneBounds may frame: of the model, not of the
 * terrains or the scenery placed on them, of which there may be many */
std::vector<int> SceneModelInstances(const Scene& scene);

/*! \brief SceneBounds over the instances SceneModelInstances gave, to
 * frame the model often without going through all the scene's instances */
void SceneBounds(const Scene& scene, const Poses& poses,
                 const std::vector<int>& model_instances,
                 ksl_vec3f_t& box_min, ksl_vec3f_t& box_max);

/*! \brief the bounding sphere of all the meshes drawn in the given poses,
 * the terrains and the land about the model too, but the scenery; radius 0
 * if there are none */
void SceneSphere(const Scene& scene, const Poses& poses, ksl_vec3f_t& center,
                 float& radius);

} // namespace gui
} // namespace shift

#endif
