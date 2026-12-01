#ifndef SHIFT_GUI_VIEWPORT_H_
#define SHIFT_GUI_VIEWPORT_H_

#include "shift/gui/bvh.h"
#include "shift/gui/camera.h"
#include "shift/gui/dlss.h"
#include "shift/gui/flex_gpu.h"
#include "shift/gui/hardware_ray_tracing.h"
#include "shift/gui/ocean_waves.h"
#include "shift/gui/scene.h"

#include <QPoint>
#include <QWindow>

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <thread>
#include <vector>

class QRhi;
class QRhiCommandBuffer;
class QRhiRenderBuffer;
class QRhiRenderTarget;
class QRhiSwapChain;
class QRhiBuffer;
class QRhiComputePipeline;
class QRhiGraphicsPipeline;
class QRhiRenderPassDescriptor;
class QRhiResourceUpdateBatch;
class QRhiSampler;
class QRhiShaderResourceBindings;
class QRhiTexture;
class QRhiTextureRenderTarget;
class QRhiViewport;

namespace shift {
namespace gui {

class Simulation;

/*! \brief the triangles of a deformable terrain's mesh (SceneTerrain::
 * deformable) among those of ray tracing, moved with its control points: the
 * mesh has s = mesh_subdivisions squares along each side of a cell, and two
 * triangles per square, those of square (u, v) at 2 (v s (width - 1) + u)
 * and the next in the mesh's order */
struct RtDeformableTerrain {
  int mesh = 0;    /*!< in Scene::meshes */
  int terrain = 0; /*!< in Scene::terrains */
  int first_triangle = 0;
  int first_node = 0; /*!< its root */
  int node_count = 0;
  /*! the place of each triangle of the mesh after first_triangle, as the
   * BVH ordered them */
  std::vector<int32_t> position;
};


/*!
@brief 3D view of a simulation, rendered with Qt RHI (Vulkan)

Two render modes:
- raster: GGX shading with a hemispherical ambient term. Terrains are
  tessellated on the GPU (terrain.tesc, terrain.tese): each patch is divided
  by the size of its edges on screen, and the generated vertices are placed
  on the surface evaluated from the terrain's control points, the cubic
  B-spline of the physics (terrain::Basic).
- ray traced: compute shader path tracer with sun shadows and one bounce at
  one sample per pixel and frame, denoised with SVGF (spatiotemporal
  variance-guided filtering: temporal reprojection, including moving bodies,
  and an edge-aware a-trous wavelet filter) and temporal anti-aliasing
  while the view changes, blending into the exact progressive mean once it
  is static

Both work directly in shift world coordinates (+z down).

The viewport is a native window with its own Vulkan swap chain, embedded in
the workspace with QWidget::createWindowContainer. Rendering the whole main
window through Vulkan (QRhiWidget) leaves it without client side decorations
on Wayland compositors that don't provide server side decorations (GNOME).
*/
class Viewport : public QWindow {
  Q_OBJECT

public:
  enum class RenderMode { kRaster, kRayTraced };
  /*! The curve that maps the light of the scene to the colors of the
   * screen (shaders/tonemap.glsl): Reinhard's x / (1 + x), or the ACES
   * filmic curve, with more contrast in the mid tones */
  enum class ToneCurve { kReinhard, kAces };
  /*! What the camera holds its transform to: the body itself, or the frame
   * on the ground under it (Camera::GroundFrame), which shows the body
   * bounce and tilt */
  enum class FollowMode { kBody, kGround };

  explicit Viewport(QWindow* parent = nullptr);
  ~Viewport() override;

  /*! \brief show the scene of a newly loaded simulation; frame_scene
   * places the camera to see all of it, else the camera stays (as for the
   * same model loaded again) */
  void set_simulation(Simulation* simulation, bool frame_scene = true);

  void set_render_mode(RenderMode mode);
  RenderMode get_render_mode() const {
    return render_mode_;
  }

  /*! \brief the tone curve (default Reinhard) */
  void set_tone_curve(ToneCurve curve);
  ToneCurve get_tone_curve() const {
    return tone_curve_;
  }
  /*! \brief the exposure of the image, in stops (powers of two) above the
   * default 0: scene colors are scaled by 2^stops before the tone curve
   * (set_tone_curve) */
  void set_exposure(float stops);
  float get_exposure() const {
    return exposure_;
  }

  void set_floor_enabled(bool enabled);
  /*! \brief draw deformable terrains (SceneTerrain::deformable) by the
   * Catmull-Rom surface through their nodes, smooth but for overshoots
   * beside sharp ruts, rather than bilinearly between them as the physics
   * does, which shows the facets of the grid (default true) */
  void set_smooth_terrain(bool smooth);
  /*! \brief draw the particles of SPH soils as one surface over them, as
   * the soil looks, rather than as spheres (default true). The surface is
   * found in screen space: the depths of the spheres seen, smoothed by a
   * bilateral filter, are shaded as a surface. */
  void set_particle_surface(bool surface);
  /*! \brief place the floor: a point on it and its normal, up (out of the
   * solid), in the inertial frame */
  void set_floor(const ksl_vec3f_t& point, const ksl_vec3f_t& normal);

  /*! \brief place a level floor at height z (+z down) that only marks the
   * ground: it is lowered whenever a pose shown reaches below it, so the
   * model never passes through it. For a floor plane without contact, e.g.
   * the default floor of a model without a ground plane. */
  void set_floor_below_model(float z);

  /*! \brief cut the models with a plane, to see inside them: of every
   * body, the part on the side of the plane that normal points to, in the
   * inertial frame, is not drawn, nor met by the rays traced. The plane
   * holds the points p with normal . p = offset. The insides of the solids
   * cut, seen through the cut, are lit as the face of the cut. The floor,
   * the sky and the water are not cut. */
  void set_section(bool enabled, const ksl_vec3f_t& normal, float offset);
  bool get_section_enabled() const {
    return section_enabled_;
  }
  const ksl_vec3f_t& get_section_normal() const {
    return section_normal_;
  }
  float get_section_offset() const {
    return section_offset_;
  }
  /*! \brief color the grains of DEMs by their speed, to see a wave move
   * through a bed: a grain at rest is drawn in the color at 0 of the
   * color map of the stresses (set_color_map), and seen through, at
   * least_opacity, as are the grains slower than rest_speed (which settle
   * or creep); faster grains in the colors further along it, more opaque,
   * up to the color at 1, opaque, from full_speed on (speeds in the
   * model's units of length per second). Grains this colors are drawn
   * untextured, by both the rasterizer and the ray tracer. */
  void set_grain_speed_colors(bool enabled, float full_speed,
                              float least_opacity, float rest_speed = 0.f);
  bool get_grain_speed_colors() const {
    return grain_speed_colors_;
  }
  float get_grain_full_speed() const {
    return grain_full_speed_;
  }
  float get_grain_least_opacity() const {
    return grain_least_opacity_;
  }
  float get_grain_rest_speed() const {
    return grain_rest_speed_;
  }
  /*! \brief the spacing of the floor's grid lines, a power of ten near a
   * quarter of the size of the model */
  float get_grid_spacing() const {
    return floor_spacing_;
  }

  /*! \brief frame the camera on the current poses */
  void FrameScene();

  /*! \brief frame a sphere of the scene, to look closely at a part of it */
  void FrameSphere(const ksl_vec3f_t& center, float radius);
  /*! \brief look from azimuth and elevation (radians, see Camera) and frame
   * the camera on the current poses */
  void set_view(float azimuth, float elevation);
  /*! \brief follow a body, index into the poses: from now on the transform
   * from the camera to the body stays as it is at this moment, and orbiting,
   * panning and zooming change it. -1 stops following and leaves the camera
   * where it is. */
  void set_follow_body(int body, FollowMode mode = FollowMode::kBody);
  int get_follow_body() const {
    return follow_body_;
  }

  /*! \brief take the shown poses of the simulation, if they changed;
   * returns true if they differ from the poses shown before */
  bool UpdatePoses();
  /*! \brief with set_floor_below_model, lower the floor below the poses
   * shown if they reach below it */
  void LowerFloorBelowModel();
  /*! \brief move the floor, see set_floor. A hidden floor is in no image,
   * so the ray traced images are kept; a small move (keep_history, as the
   * floor follows a model that settles) restarts the progressive mean but
   * keeps the denoiser's history, as the motion of a body does. */
  void PlaceFloor(const ksl_vec3f_t& point, const ksl_vec3f_t& normal,
                  bool keep_history = false);

  /*! \brief the poses currently drawn */
  void get_poses(Poses& poses) const {
    poses = poses_;
  }

  /*! \brief a coordinate frame drawn as arrows along its axes, x red, y
   * green and z blue (set_frame_axes) */
  struct FrameAxes {
    int body_index = 0;  /*!< into the poses */
    ksl_SE3f_t frame = Identity(); /*!< frame with respect to the body
                                      origin */
  };
  /*! \brief the coordinate frames to draw, none by default. They are drawn
   * over the model, so that frames inside a body show, in both render
   * modes. */
  void set_frame_axes(std::vector<FrameAxes> axes);
  const std::vector<FrameAxes>& get_frame_axes() const {
    return frame_axes_;
  }
  /*! \brief the length of the arrows of the frames (m), see set_frame_axes;
   * the line of a joint axis is twice as long, from -scale to scale along
   * the axis (its thickness is set_joint_thickness) */
  void set_frame_axes_scale(float scale);
  /*! \brief the axis of a joint, drawn as an arrow through it that points
   * in the positive sense of the joint */
  struct JointAxis {
    int body_index = 0; /*!< into the poses */
    /*! the line with respect to the body origin: through its origin along
     * its z axis, the arrow pointing to +z */
    ksl_SE3f_t line = Identity();
  };
  /*! \brief the joint axes to draw, none by default; drawn over the model
   * as the frames */
  void set_joint_axes(std::vector<JointAxis> axes);
  const std::vector<JointAxis>& get_joint_axes() const {
    return joint_axes_;
  }
  /*! \brief the color of the joint axes (sRGB as shown) */
  void set_joint_color(const ksl_vec3f_t& color);
  const ksl_vec3f_t& get_joint_color() const {
    return joint_color_;
  }
  /*! \brief the diameter of the lines of the joint axes (m) */
  void set_joint_thickness(float thickness);
  float get_joint_thickness() const {
    return joint_thickness_;
  }
  /*! \brief the pixels across the screen that the error of a mesh's level
   * of detail (SceneMesh::lods) may span where it is drawn; 0 draws the
   * meshes themselves. The ray tracer's shadow and bounce rays allow four
   * times as many. */
  void set_lod_tolerance(float pixels);
  float get_lod_tolerance() const {
    return lod_tolerance_;
  }
  /*! \brief the share (0.25 to 1) of the window's width and height that the
   * ray tracer renders, scaled up to the window by temporal upsampling
   * (svgf_taa.comp); offscreen images
   * (BeginOffscreen) are rendered at their full size */
  void set_render_scale(float scale);
  float get_render_scale() const {
    return render_scale_;
  }
  /*! \brief whether the meshes of each body, by index into the poses, are
   * hidden; bodies past its end are shown */
  void set_hidden_bodies(std::vector<bool> hidden);
  /*! \brief hide the terrains (Scene::terrains) that are true here, as the
   * eye beside a terrain in the Scene tree does */
  void set_hidden_terrains(std::vector<bool> hidden);
  const std::vector<bool>& get_hidden_terrains() const {
    return hidden_terrains_;
  }
  /*! \brief hide the particles of the SPH soils (Scene::particles) that
   * are true here, as the eye beside a soil in the Scene tree does */
  void set_hidden_particles(std::vector<bool> hidden);
  const std::vector<bool>& get_hidden_particles() const {
    return hidden_particles_;
  }
  const std::vector<bool>& get_hidden_bodies() const {
    return hidden_bodies_;
  }
  float get_frame_axes_scale() const {
    return frame_axes_scale_;
  }
  /*! \brief whether each flexible body built from a mesh, by index into
   * the poses, is drawn by its finite element mesh's surface rather than
   * its CAD; bodies past its end are drawn by their CAD. A body's CAD is
   * drawn only where the device deforms it on the GPU (tessellation and
   * compute shaders), and its mesh's surface otherwise. */
  void set_flex_mesh_surfaces(std::vector<bool> mesh_surface);
  const std::vector<bool>& get_flex_mesh_surfaces() const {
    return flex_mesh_surfaces_;
  }
  /*! \brief whether the edges of the finite elements of each flexible body,
   * by index into the poses, are drawn over its surface, mesh or CAD, as
   * lines (SceneMesh::edge_indices); none by default. Drawn in raster mode
   * only. */
  void set_flex_mesh_edges(std::vector<bool> edges);
  const std::vector<bool>& get_flex_mesh_edges() const {
    return flex_mesh_edges_;
  }
  /*! \brief the colors of the stress drawn on flexible bodies, sRGB, at
   * kColorMapSamples even steps from 0 to 1 (ColorMapSamples) */
  static constexpr int kColorMapSamples = 16;
  void set_color_map(const std::vector<ksl_vec3f_t>& colors);
  /*! \brief the largest magnitude of the quantity of the stress drawn on
   * the flexible bodies whose stress is drawn (FlexUpdate::quantity; the
   * safety factor's: of the von Mises stress), as last deformed; 0 if
   * none */
  float get_flex_stress_maximum() const;
  /*! \brief the smallest safety factor drawn on the flexible bodies whose
   * safety factor is drawn (FlexUpdate::Quantity::kSafetyFactor): their
   * yield strength over their largest von Mises stress, as last deformed;
   * 0 if none is drawn */
  float get_flex_safety_factor_minimum() const;

  /*! \brief whether the nodes each flexible body's attachments tie to its
   * frames (the joints' spiders), by index into the poses, are drawn as
   * points over its surface (SceneMesh::constrained_vertices); none by
   * default. Drawn in raster mode only. */
  void set_flex_constrained_nodes(std::vector<bool> nodes);
  const std::vector<bool>& get_flex_constrained_nodes() const {
    return flex_constrained_nodes_;
  }

  /*! \brief frames rendered since the previous call */
  int TakeFrameCount();

  /*! \brief schedule a frame */
  void update() {
    frame_stale_ = true;
    requestUpdate();
  }
  /*! \brief schedule a frame that is rendered only if the shown poses,
   * terrains, particles or deformable meshes of the simulation changed
   * (Simulation::HasShownUpdates); otherwise the window keeps the previous
   * frame */
  void RequestPoses() {
    requestUpdate();
  }

  /*! @name Offscreen rendering, e.g. the frames of a video

  Between BeginOffscreen and EndOffscreen the viewport renders into an image
  of its own size instead of the window, which is not updated meanwhile. */
  /*! @{ */
  /*! \brief render offscreen at size (pixels); returns false, with a
   * message in error, if the device cannot */
  bool BeginOffscreen(const QSize& size, QString& error);
  /*! \brief render the poses shown and read the image back: RGBA, 8 bits
   * per channel, top row first, 4 width bytes per row. Ray traced, samples
   * frames of the same poses are rendered, so the progressive mean
   * converges; raster takes one. */
  bool RenderOffscreen(int samples, std::vector<uint8_t>& rgba);
  /*! \brief render to the window again */
  void EndOffscreen();
  bool is_offscreen() const {
    return offscreen_target_ != nullptr;
  }
  /*! @} */

  /*! \brief false if the device has no compute support */
  bool is_ray_tracing_supported() const {
    return ray_tracing_supported_;
  }

  /*! @name NVIDIA DLSS (see Dlss)

  Ray traced, the viewport traces and denoises at a lower render size and
  DLSS upscales to the window, in place of its own temporal anti-aliasing,
  where DLSS is available and enabled. Offscreen rendering (video frames)
  never uses it: it converges to the exact progressive mean. */
  /*! @{ */
  /*! \brief whether to use DLSS where it is available (default true) */
  void set_dlss_enabled(bool enabled);
  bool is_dlss_enabled() const {
    return dlss_enabled_;
  }
  /*! \brief the DLSS mode (default Quality) */
  void set_dlss_quality(Dlss::Quality quality);
  Dlss::Quality get_dlss_quality() const {
    return dlss_quality_;
  }
  /*! \brief whether the device supports DLSS (known once the window has
   * been shown), and if not, why */
  bool is_dlss_available() const {
    return dlss_.is_available();
  }
  const QString& get_dlss_reason() const {
    return dlss_.get_reason();
  }
  /*! \brief the render size of a DLSS mode at the window's size, empty if
   * the mode is not offered there */
  QSize get_dlss_render_size(Dlss::Quality quality) const;
  /*! \brief whether the last ray traced frame was upscaled by DLSS */
  bool is_dlss_active() const {
    return dlss_active_;
  }
  /*! @} */
signals:
  /*! \brief the pipelines (the shaders compiled by the driver) are being
   * made on a worker thread, and the view is not drawn until they are
   * (compiling true), or they are made (false) */
  void CompilingPipelines(bool compiling);

protected:
  bool event(QEvent* event) override;
  void exposeEvent(QExposeEvent* event) override;

  void mousePressEvent(QMouseEvent* event) override;
  void mouseMoveEvent(QMouseEvent* event) override;
  void mouseReleaseEvent(QMouseEvent* event) override;
  void wheelEvent(QWheelEvent* event) override;

private:
  struct GpuMesh {
    std::unique_ptr<QRhiBuffer> vertices;
    std::unique_ptr<QRhiBuffer> indices;
    uint32_t index_count = 0;
    /*! range of Scene::instances drawn with this mesh */
    uint32_t first_instance = 0;
    uint32_t instance_count = 0;
    /*! of a deformable mesh, where the device has compute shaders: its
     * index in flex_gpu_, -1 if none */
    int flex = -1;
    /*! of a deformable mesh: its deformation shown, and whether picking's
     * triangles are of an earlier one */
    FlexUpdate flex_shown;
    /*! the largest magnitude of the stress drawn as last deformed on the
     * CPU (DeformFlexMesh), and its peak at each vertex there */
    float stress_maximum = 0.f;
    std::vector<float> peak;
    bool pick_stale = false;
    /*! a flexible body's mesh whose CAD can be drawn in its place,
     * deformed (GpuCad::flex), see set_flex_mesh_surfaces */
    bool has_cad = false;
    /*! of a deformable mesh: the edges of its elements (SceneMesh::
     * edge_indices), drawn with vertices */
    std::unique_ptr<QRhiBuffer> edge_indices;
    uint32_t edge_index_count = 0;
    /*! of a deformable mesh: its constrained nodes (SceneMesh::
     * constrained_vertices), drawn with vertices */
    std::unique_ptr<QRhiBuffer> point_indices;
    uint32_t point_index_count = 0;
    /*! of a deformable mesh: the spiders of its attachments (SceneMesh::
     * spider_indices), drawn with its constrained nodes */
    std::unique_ptr<QRhiBuffer> spider_indices;
    uint32_t spider_index_count = 0;
    /*! the instances drawn in this frame, the first of the range: those
     * of the bodies, and the placed ones (scenery) in view and within the
     * mesh's draw distance */
    uint32_t drawn_count = 0;
    /*! a level of detail (SceneMesh::lods) */
    struct Lod {
      std::unique_ptr<QRhiBuffer> vertices;
      std::unique_ptr<QRhiBuffer> indices;
      uint32_t index_count = 0;
    };
    std::vector<Lod> lods;
    /*! of the drawn instances, those of the mesh (level 0) and of each of
     * its levels of detail: the first in Scene::instances order and how
     * many, one after the other from first_instance */
    std::vector<uint32_t> level_first;
    std::vector<uint32_t> level_count;
    /*! of the instances of each level, how many of the first are drawn
     * hiding what is behind them; the others, after them, are grains
     * colored by their speed seen through (set_grain_speed_colors) */
    std::vector<uint32_t> level_solid;
    /*! the mesh of grains (Scene::grain_count) */
    bool grains = false;
  };

  /*! the control points of a terrain (SceneTerrain) for the tessellation
   * pipeline */
  struct GpuTerrain {
    std::unique_ptr<QRhiTexture> control_points; /*!< R32F */
    std::unique_ptr<QRhiBuffer> uniforms;
    std::unique_ptr<QRhiShaderResourceBindings> bindings;
    int terrain_index = 0; /*!< in Scene::terrains */
    int patches_x = 1;
    int patches_y = 1;
  };

  /*! CAD geometry (SceneCad) for the tessellation pipeline: its records
   * in storage buffers, and the poses of the bodies drawn with it */
  struct GpuCad {
    std::unique_ptr<QRhiBuffer> faces;
    std::unique_ptr<QRhiBuffer> curves;
    std::unique_ptr<QRhiBuffer> patches;
    std::unique_ptr<QRhiBuffer> points;
    std::unique_ptr<QRhiBuffer> knots;
    std::unique_ptr<QRhiBuffer> segments;
    std::unique_ptr<QRhiBuffer> trim_index;
    std::unique_ptr<QRhiBuffer> instances; /*!< poses times the scale */
    std::unique_ptr<QRhiShaderResourceBindings> bindings;
    int cad_index = 0; /*!< in Scene::cads */
    /*! a flexible body's CAD (SceneCad::flex_mesh): its index in
     * flex_gpu_, which writes the displacement of its samples */
    int flex = -1;
  };
  /*! the grids of the samples of a CAD that does not deform: one, of scale
   * 0 (flex_field.glsl) */
  std::unique_ptr<QRhiBuffer> cad_rigid_grids_;
  /*! \brief whether CAD c (Scene::cads) is drawn: a flexible body's only
   * when it deforms on the GPU */
  bool is_cad_drawn(int c) const;
  /*! \brief the instances of ray tracing and picking (RtInstanceList) of
   * what can be drawn: the CADs not drawn left out; is_instance_drawn
   * tells which are drawn now */
  std::vector<SceneInstance> DrawnInstances() const;
  /*! \brief per CAD the mesh it deforms with where it is drawn deformed,
   * else -1 */
  std::vector<int> CadFlexMeshes() const;
  /*! \brief whether body, a flexible body's, is drawn by its mesh's
   * surface (set_flex_mesh_surfaces) */
  bool is_flex_mesh_surface(int body) const {
    return body >= 0 && body < static_cast<int>(flex_mesh_surfaces_.size()) &&
           flex_mesh_surfaces_[size_t(body)];
  }
  /*! \brief whether an instance of ray tracing (mesh_index past the
   * meshes: a CAD's) is drawn now: its body shown, and of a flexible body
   * the surface chosen, its mesh's or its CAD's */
  bool is_instance_drawn(const SceneInstance& instance) const;

  /*! the particles of an SPH soil (SceneParticles): their centres, one
   * instance each */
  struct GpuParticles {
    std::unique_ptr<QRhiBuffer> centers;
    uint32_t count = 0;
    int particles_index = 0; /*!< in Scene::particles */
  };
  /*! \brief upload the particles that changed (Simulation::
   * TakeParticleUpdates), or all of them; the buffers grow as needed */
  void UploadParticleUpdates(QRhiResourceUpdateBatch* batch, bool all);
  /*! \brief the deformation of the deformable meshes (flexible bodies)
   * that changed, or all: on the GPU, its coefficients, for FlexGpu::Deform;
   * otherwise the vertices deformed on the CPU */
  void UploadFlexUpdates(QRhiResourceUpdateBatch* batch, bool all);

  /*! \brief upload the rectangles of the deformable terrains that changed
   * (Simulation::TakeTerrainUpdates) */
  void UploadTerrainUpdates(QRhiResourceUpdateBatch* batch);
  void InitializeRhi();
  void PrintGpuProfile();
  int profile_frames_ = 0; /*!< ray traced frames profiled */
  void ReleaseRhi();
  void RenderFrame();
  void initialize();
  void render(QRhiCommandBuffer* cb);
  QRhiRenderTarget* get_render_target() const;

  void CreateDeviceResources();
  void CreateSizeDependentResources();
  void CreatePipelines();
  void ReleaseAll();

  void UploadScene(QRhiResourceUpdateBatch* batch);
  void UploadEnvironment(QRhiResourceUpdateBatch* batch);
  /*! \brief the water's waves at the time shown, when they change */
  void UploadWaves(QRhiResourceUpdateBatch* batch);
  /*! \brief array, of layer_count layers of size square, mipmapped */
  void CreateTextureArray(std::unique_ptr<QRhiTexture>& array,
                          int layer_count, int size);
  void UpdateEnvironment();
  /*! \brief the floor's axes and origin, a column major 4x4 matrix */
  void CopyFloorFrame(float out[16]) const;
  /*! \brief the color (sRGB) and opacity of a grain colored by its speed
   * (set_grain_speed_colors); false for any other instance, or with the
   * grains not colored */
  bool GrainTint(const Scene& scene, const SceneInstance& instance,
                 float tint[4]) const;
  /*! the section's normal and offset (set_section), or zeros */
  void SectionUniforms(float section[4]) const;
  /*! \brief uploads the lights of the model in the current poses; false
   * if it has none, and the sun lights the scene */
  bool UpdateLights(QRhiResourceUpdateBatch* batch);
  void RenderRaster(QRhiCommandBuffer* cb, QRhiResourceUpdateBatch* batch);
  void RenderRayTraced(QRhiCommandBuffer* cb, QRhiResourceUpdateBatch* batch);
  /*! \brief the frame the camera holds its transform to */
  ksl_SE3f_t FollowFrame(int body, FollowMode mode) const;
  /*! \brief upload the instances (body poses, and the poses of the previous
   * frame for reprojection); returns true if a body moved */
  bool UploadInstances(QRhiResourceUpdateBatch* batch, int instance_count);
  /*! \brief the triangles of a deformable terrain over the cells i0..i1,
   * j0..j1 (clamped to the grid) from the control points of the scene, and
   * the boxes of its BVH refitted around them; the range of triangles
   * changed (relative to first_triangle) grows lo..hi. The surface is that
   * drawn by the tessellation shaders: Catmull-Rom with smooth_terrain_,
   * else bilinear between the control points */
  void ShapeRtTerrain(const RtDeformableTerrain& terrain, int i0, int j0,
                      int i1, int j1, std::vector<RtTriangle>& triangles,
                      std::vector<BvhNode>& nodes, int& lo, int& hi) const;
  /*! \brief upload the arrows of the frames (set_frame_axes) in the poses
   * shown and the camera of view_projection; returns the batch to begin the
   * render pass with (batch, or a new one if it is null) */
  QRhiResourceUpdateBatch* UploadFrameAxes(QRhiResourceUpdateBatch* batch,
                                           const QMatrix4x4& view_projection,
                                           bool frame_uniforms);
  /*! \brief draw the arrows uploaded by UploadFrameAxes, in a render pass */
  void DrawFrameAxes(QRhiCommandBuffer* cb, const QRhiViewport& viewport);
  /*! \brief compute pipeline of a shader, laid out as bindings */
  QRhiComputePipeline* NewComputePipeline(const char* shader,
                                          QRhiShaderResourceBindings* bindings);

  /*! @name Pipelines made on a worker thread

  The driver compiles a pipeline's shaders when it is made, which for the
  long shaders (the CAD's tessellation, the ray tracer) can take seconds
  when its cache of compiled shaders misses. Where the window renders with
  Vulkan, CreatePipeline only queues a pipeline; the frame that queued any
  is submitted without drawing, and then a worker thread makes them while
  the GUI thread does not use the device at all: RenderFrame draws nothing
  until they are made, and whatever else uses the device (ReleaseAll,
  ReleaseRhi, BeginOffscreen) waits for them first. Offscreen and with
  other backends, pipelines are made at once. */
  /*! @{ */
  /*! \brief make a pipeline (create), now or queued; failed is called (on
   * the GUI thread) if it cannot be made. Returns false if it was made now
   * and could not be. */
  bool CreatePipeline(QRhiGraphicsPipeline* pipeline,
                      std::function<void()> failed = {});
  bool CreatePipeline(QRhiComputePipeline* pipeline,
                      std::function<void()> failed = {});
  bool CreatePipeline(std::function<bool()> create,
                      std::function<void()> failed);
  /*! \brief make the pipelines queued on a worker thread */
  void StartPipelineCompile();
  /*! \brief once the worker has made them (or waiting for it, wait): join
   * it and report the pipelines that failed; true if none are being made */
  bool FinishPipelineCompile(bool wait);
  struct PendingPipeline {
    std::function<bool()> create;
    std::function<void()> failed;
    bool ok = false;
    /*! queued by CreatePipelines, whose next call replaces the pipeline */
    bool from_create_pipelines = false;
  };
  std::vector<PendingPipeline> pending_pipelines_;
  /*! in CreatePipelines: the pipelines queued are its own */
  bool creating_pipelines_ = false;
  std::thread pipeline_thread_;
  std::atomic<bool> pipelines_made_{false};
  /*! the CAD triangulation's (TriangulateCad), and the bindings it is laid
   * out with */
  std::unique_ptr<QRhiComputePipeline> cad_triangulate_pipeline_;
  std::unique_ptr<QRhiShaderResourceBindings> cad_triangulate_layout_;
  std::vector<std::unique_ptr<QRhiBuffer>> cad_triangulate_dummies_;
  /*! @} */

  Simulation* simulation_ = nullptr;
  Poses poses_;
  Camera camera_;
  int follow_body_ = -1;        /*!< see set_follow_body */
  FollowMode follow_mode_ = FollowMode::kBody;
  ksl_SE3f_t follow_offset_ = Identity();    /*!< the motion of the camera in the frame
                                 * followed, see FollowFrame */
  RenderMode render_mode_ = RenderMode::kRaster;
  bool floor_enabled_ = true;
  float exposure_ = 0.f; /*!< stops, see set_exposure */
  ToneCurve tone_curve_ = ToneCurve::kReinhard;
  bool smooth_terrain_ = true;
  bool particle_surface_ = true;
  /*! smooth_terrain_ when the ray tracer's terrains were shaped */
  bool rt_terrain_smooth_ = true;
  bool scene_dirty_ = false;
  /*! the window's frame no longer shows the viewport's state: set by
   * update, cleared by each frame rendered to the window */
  bool frame_stale_ = true;
  int frame_count_ = 0;

  // environment, in world coordinates
  ksl_vec3f_t sun_direction_ = ksl_vec3f(0.f, 0.f, -1.f);
  ksl_vec3f_t floor_origin_ = ksl_vec3f(0.f, 0.f, 0.f);
  ksl_vec3f_t floor_u_ = ksl_vec3f(1.f, 0.f, 0.f);
  ksl_vec3f_t floor_v_ = ksl_vec3f(0.f, -1.f, 0.f);
  ksl_vec3f_t floor_normal_ = ksl_vec3f(0.f, 0.f, -1.f); // up, +z is down
  bool floor_below_model_ = false; /*!< see set_floor_below_model */
  bool section_enabled_ = false; /*!< see set_section */
  bool grain_speed_colors_ = false; /*!< see set_grain_speed_colors */
  float grain_full_speed_ = 0.05f;
  float grain_least_opacity_ = 0.05f;
  float grain_rest_speed_ = 0.f;
  ksl_vec3f_t section_normal_ = ksl_vec3f(0.f, 0.f, -1.f);
  float section_offset_ = 0.f;
  float floor_spacing_ = 1.f;
  float floor_extent_ = 100.f;

  // mouse
  QPoint last_mouse_;
  Qt::MouseButton drag_button_ = Qt::NoButton;

  std::unique_ptr<QRhi> rhi_;
  std::unique_ptr<QRhiSwapChain> swapchain_;
  std::unique_ptr<QRhiRenderBuffer> depth_stencil_;
  std::unique_ptr<QRhiRenderPassDescriptor> swapchain_render_pass_;
  bool swapchain_ready_ = false;
  bool device_resources_ready_ = false;
  QRhiRenderPassDescriptor* pipeline_render_pass_ = nullptr;
  QSize output_size_;

  /* The scene drawn into textures of its own and copied to the swap chain,
   * on devices with lazily allocated memory (tile-based GPUs): there QRhi
   * puts the swap chain's depth buffer in memory that is not kept when a
   * driver splits a render pass, as MoltenVK does at every tessellated draw,
   * and the depth test then fails. A depth texture is always kept.
   * SHIFT_SCENE_TEXTURE=1 or 0 turns it on or off on any device. */
  bool scene_in_texture_ = false;
  std::unique_ptr<QRhiTexture> scene_color_;
  std::unique_ptr<QRhiTexture> scene_depth_;
  std::unique_ptr<QRhiTextureRenderTarget> scene_target_;
  std::unique_ptr<QRhiRenderPassDescriptor> scene_render_pass_;
  std::unique_ptr<QRhiSampler> present_sampler_;
  std::unique_ptr<QRhiShaderResourceBindings> present_bindings_;
  std::unique_ptr<QRhiGraphicsPipeline> present_pipeline_;
  /* the scene target at the swap chain's size; false if it could not be
   * made */
  bool UpdateSceneTarget();
  /* copies the scene texture to the swap chain's image, in a pass of its
   * own */
  void PresentScene(QRhiCommandBuffer* cb);

  // offscreen rendering (BeginOffscreen)
  std::unique_ptr<QRhiTexture> offscreen_texture_;
  std::unique_ptr<QRhiRenderBuffer> offscreen_depth_;
  std::unique_ptr<QRhiTexture> offscreen_depth_texture_; // scene_in_texture_
  std::unique_ptr<QRhiTextureRenderTarget> offscreen_target_;
  std::unique_ptr<QRhiRenderPassDescriptor> offscreen_render_pass_;

  // raster
  std::vector<GpuMesh> gpu_meshes_;
  /*! the deformable meshes' compute shaders (GpuMesh::flex) */
  std::unique_ptr<FlexGpu> flex_gpu_;
  std::unique_ptr<QRhiBuffer> frame_ubo_;
  std::unique_ptr<QRhiBuffer> material_ubo_; /*!< per mesh */
  std::unique_ptr<QRhiBuffer> lights_ubo_; /*!< LightUniforms */
  /*! IES distributions of the lights, R16F: see Scene::ies_profiles */
  std::unique_ptr<QRhiTexture> ies_texture_;
  quint32 material_stride_ = 0;
  /*! per instance vertex attributes (poses), in Scene::instances order */
  std::unique_ptr<QRhiBuffer> instance_buffer_;
  std::unique_ptr<QRhiShaderResourceBindings> raster_bindings_;
  std::unique_ptr<QRhiGraphicsPipeline> mesh_pipeline_;
  /*! mesh_pipeline_ blending the meshes that let light through */
  std::unique_ptr<QRhiGraphicsPipeline> transparent_pipeline_;
  std::unique_ptr<QRhiGraphicsPipeline> grain_pipeline_;
  std::unique_ptr<QRhiGraphicsPipeline> sky_pipeline_;
  std::unique_ptr<QRhiGraphicsPipeline> floor_pipeline_;

  // coordinate frames drawn as arrows (set_frame_axes)
  std::vector<FrameAxes> frame_axes_;
  float frame_axes_scale_ = 0.25f;
  std::vector<JointAxis> joint_axes_;
  ksl_vec3f_t joint_color_ = ksl_vec3f(0.63f, 0.25f, 0.88f);
  float joint_thickness_ = 0.0075f;
  float lod_tolerance_ = SceneMeshLod::kPixelError; /*!< set_lod_tolerance */
  float render_scale_ = 1.f;                         /*!< set_render_scale */
  /*! the size of the ray tracer's images: the render target's, scaled by
      render_scale_ but offscreen */
  QSize rt_size_;
  QSize RayTracedSize() const;
  uint32_t axes_arrow_index_count_ = 0; /*!< the arrows, then the line */
  uint32_t axes_frame_instance_count_ = 0;
  std::vector<bool> hidden_bodies_; /*!< see set_hidden_bodies */
  std::vector<bool> hidden_terrains_; /*!< see set_hidden_terrains */
  std::vector<bool> hidden_particles_; /*!< see set_hidden_particles */
  /*! \brief whether the particles of Scene::particles[index] are drawn */
  bool is_particles_shown(int index) const {
    return index < 0 || index >= static_cast<int>(hidden_particles_.size()) ||
           !hidden_particles_[size_t(index)];
  }
  std::vector<bool> flex_mesh_surfaces_; /*!< see set_flex_mesh_surfaces */
  std::vector<bool> flex_mesh_edges_; /*!< see set_flex_mesh_edges */
  /*! see set_flex_constrained_nodes */
  std::vector<bool> flex_constrained_nodes_;
  /*! set_color_map: sRGB, kColorMapSamples */
  std::vector<ksl_vec3f_t> color_map_;
  /*! the points of the constrained nodes (mesh_points.vert) */
  std::unique_ptr<QRhiGraphicsPipeline> points_pipeline_;
  /*! the spiders of the attachments (mesh_points.vert, spider.frag): lines
   * drawn over everything, so that those inside the material show */
  std::unique_ptr<QRhiGraphicsPipeline> spider_pipeline_;
  /*! the lines of the edges of flexible bodies' elements (mesh_edges.vert) */
  std::unique_ptr<QRhiGraphicsPipeline> edges_pipeline_;
  /*! \brief whether a mesh (Scene::meshes) is drawn: false for that of a
   * hidden terrain */
  bool is_mesh_shown(int mesh) const;
  /*! \brief whether the meshes of body are drawn */
  bool is_body_shown(int body) const {
    return body >= static_cast<int>(hidden_bodies_.size()) ||
           !hidden_bodies_[body];
  }
  std::unique_ptr<QRhiBuffer> axes_vertices_;
  std::unique_ptr<QRhiBuffer> axes_indices_;
  uint32_t axes_index_count_ = 0;
  bool axes_mesh_uploaded_ = false;
  /*! per frame drawn, then per joint axis: AxesInstance */
  std::unique_ptr<QRhiBuffer> axes_instances_;
  uint32_t axes_instance_count_ = 0;
  std::unique_ptr<QRhiGraphicsPipeline> axes_pipeline_;

  // terrains, tessellated on the GPU from their control points
  bool tessellation_supported_ = false;
  std::vector<GpuTerrain> gpu_terrains_;
  std::vector<TerrainUpdate> terrain_updates_; /*!< reused each frame */
  std::unique_ptr<QRhiGraphicsPipeline> terrain_pipeline_;
  // the particles of SPH soils, instances of a sphere
  std::vector<GpuParticles> gpu_particles_;
  std::vector<ParticleUpdate> particle_updates_; /*!< reused each frame */
  bool gpu_particles_reset_ = false; /*!< all to upload, see UploadScene */
  std::vector<FlexUpdate> flex_updates_; /*!< reused each frame */
  std::vector<Vertex> flex_vertices_; /*!< deformed on the CPU, reused */
  std::unique_ptr<QRhiGraphicsPipeline> particle_pipeline_;
  // their surface (set_particle_surface): the depth of the spheres in
  // fluid_depth_[0], blurred level by level from one into the other, ending
  // in [0], shaded in the render target by fluid_pipeline_
  std::unique_ptr<QRhiBuffer> fluid_ubo_; /*!< FluidUniforms */
  /*! the stride of each level of the blur, fluid_level_stride_ apart */
  std::unique_ptr<QRhiBuffer> fluid_level_ubo_;
  quint32 fluid_level_stride_ = 0;
  std::unique_ptr<QRhiTexture> fluid_depth_[2]; /*!< R32F, 0: none */
  std::unique_ptr<QRhiRenderBuffer> fluid_depth_stencil_;
  std::unique_ptr<QRhiTextureRenderTarget> fluid_sphere_target_; /*!< [0] */
  std::unique_ptr<QRhiRenderPassDescriptor> fluid_sphere_render_pass_;
  std::unique_ptr<QRhiTextureRenderTarget> fluid_blur_target_[2];
  std::unique_ptr<QRhiRenderPassDescriptor> fluid_blur_render_pass_;
  std::unique_ptr<QRhiShaderResourceBindings> fluid_sphere_bindings_;
  std::unique_ptr<QRhiShaderResourceBindings> fluid_blur_bindings_[2];
  std::unique_ptr<QRhiShaderResourceBindings> fluid_bindings_;
  std::unique_ptr<QRhiGraphicsPipeline> fluid_sphere_pipeline_;
  /*! the blur from fluid_depth_[k] */
  std::unique_ptr<QRhiGraphicsPipeline> fluid_blur_pipeline_[2];
  std::unique_ptr<QRhiGraphicsPipeline> fluid_pipeline_;
  /*! \brief the textures and targets of the surface, at output_size_ */
  void CreateFluidTargets();
  /*! \brief the passes of the surface before the render pass: the spheres'
   * depth and its blur; returns false if there are no particles to draw */
  bool RenderFluidDepth(QRhiCommandBuffer* cb, QRhiResourceUpdateBatch*& batch,
                        const QMatrix4x4& view_projection, float aspect);

  // CAD geometry, tessellated on the GPU from its exact surfaces
  std::vector<GpuCad> gpu_cads_;
  std::unique_ptr<QRhiBuffer> cad_ubo_; /*!< CadUniforms */
  std::unique_ptr<QRhiGraphicsPipeline> cad_pipeline_;

  // image based lighting tables of the sky (see environment.h)
  std::unique_ptr<QRhiTexture> environment_radiance_;
  /*! the material maps of the terrains and their materials (GroundBuffer,
   * ground.glsl) */
  std::unique_ptr<QRhiBuffer> ground_buffer_;
  std::unique_ptr<QRhiTexture> environment_specular_;
  std::unique_ptr<QRhiTexture> environment_irradiance_;
  std::unique_ptr<QRhiTexture> environment_brdf_;
  std::unique_ptr<QRhiSampler> linear_sampler_;
  /*! linear, wrapping in azimuth (u) and clamped at the poles (v) */
  std::unique_ptr<QRhiSampler> environment_sampler_;
  bool environment_dirty_ = false;
  /*! the environment drawn: the scene's, with the sun's and the fog's
   * colors resolved */
  SceneEnvironment environment_;
  ksl_vec3f_t sky_zenith_ = ksl_vec3f(0.f, 0.f, 0.f);  //!< radiance of the sky overhead
  ksl_vec3f_t sky_horizon_ = ksl_vec3f(0.f, 0.f, 0.f); //!< mean radiance of the sky at the horizon
  /*! \brief the sun's direction (w: intensity) and color for the frame,
   * given whether the model's lights are on */
  void SunUniforms(bool lights_on, float direction[4], float color[4]) const;
  /*! \brief the fog's density, height falloff, height and whether there is
   * fog, and its color */
  void FogUniforms(float params[4], float color[4]) const;
  /*! \brief the water's height, wave height, wavelength and whether there
   * is water; its direction of travel, the time shown and the greatest
   * height of the waves; its color; its extinction and the steepest slope
   * of the waves but the ripples */
  void WaterUniforms(float params[4], float wave[4], float color[4],
                     float extinction[4]) const;

  // the water's waves (OceanWaves), a layer per tile of the height, the
  // slopes and the sum of their squares with their levels of detail,
  // shared by both render modes
  OceanWaves ocean_waves_;
  std::unique_ptr<QRhiTexture> waves_texture_;
  std::unique_ptr<QRhiSampler> waves_sampler_;
  bool waves_uploaded_ = false; //!< whether waves_texture_ holds ocean_waves_

  // texture layers of the scene (Scene::texture_layers), shared by both
  // render modes
  std::unique_ptr<QRhiTexture> texture_array_;
  /*! the larger texture layers (Scene::large_texture_layers) */
  std::unique_ptr<QRhiTexture> large_texture_array_;
  std::unique_ptr<QRhiSampler> texture_sampler_;

  // triangles of the CAD geometry for ray tracing and picking, per
  // SceneCad, made on the GPU (cad_triangulate.comp) when a scene is set and
  // read back: body coordinates (scaled), and per triangle its face (see
  // raytrace.comp's triangle_faces)
  std::vector<std::vector<RtTriangle>> cad_triangles_;
  std::vector<std::vector<int32_t>> cad_triangle_faces_;
  bool cad_triangles_dirty_ = false;
  /*! \brief makes cad_triangles_ in a frame of its own, outside any other */
  void TriangulateCad();

  // ray tracing
  bool ray_tracing_supported_ = false;
  /*! the device, when it traces rays in hardware; made before QRhi, which
      it is given to, and destroyed after it */
  std::unique_ptr<HardwareRayTracing> hardware_;
  /*! whether hardware_ holds the scene's acceleration structures */
  bool hardware_scene_ = false;
  std::vector<RtTriangle> rt_triangles_;
  std::vector<int32_t> rt_triangle_faces_; /*!< -1 for meshes' triangles */
  std::vector<BvhNode> rt_nodes_;
  /*! root node of each mesh BVH, then of each SceneCad's */
  std::vector<int> rt_roots_;
  /*! of each mesh, the root of its BVH and of those of its levels of detail
   * (SceneMesh::lods) */
  std::vector<std::vector<int>> rt_lod_roots_;
  /*! what ray tracing instances: the meshes' (Scene::instances), then the
   * CAD geometry's, mesh_index meshes.size() + its index in Scene::cads */
  std::vector<SceneInstance> rt_instance_list_;
  /*! the deformable terrains among the meshes, whose triangles the
   * ray tracer moves with their control points (in pick_triangles_ and
   * pick_nodes_, the CPU copies of its arrays) */
  std::vector<RtDeformableTerrain> rt_terrains_;

  // picking: the point of the scene meshes under the cursor, found on the
  // CPU with one BVH per mesh (those of ray tracing when it is supported,
  // else built on the first pick), for zooming towards it
  std::vector<RtTriangle> pick_triangles_;
  std::vector<int32_t> pick_triangle_faces_;
  std::vector<BvhNode> pick_nodes_;
  std::vector<int> pick_roots_; /*!< root node of each mesh BVH */
  CadTrimTables pick_cad_trims_;
  bool pick_built_ = false;
  void BuildPickBvh();
  /*! \brief picking's triangles and BVH of the deformable meshes, as
   * shown (GpuMesh::flex_shown) */
  void DeformPickBvh();
  std::vector<RtFlexMesh> pick_flex_; /*!< in pick_triangles_ */
  /*! \brief the nearest point of the scene meshes under a point of the
   * window (logical pixels), false if none */
  bool Pick(const QPointF& pixel, ksl_vec3f_t& point);
  std::unique_ptr<QRhiBuffer> rt_ubo_;
  std::unique_ptr<QRhiBuffer> rt_triangle_buffer_;
  std::unique_ptr<QRhiBuffer> rt_triangle_face_buffer_;
  std::unique_ptr<QRhiBuffer> rt_cad_face_buffer_;
  std::unique_ptr<QRhiBuffer> rt_cad_segment_buffer_;
  std::unique_ptr<QRhiBuffer> rt_cad_trim_index_buffer_;
  std::unique_ptr<QRhiBuffer> rt_node_buffer_;
  std::unique_ptr<QRhiBuffer> rt_instance_buffer_;
  /*! BVH over the world space boxes of the instances, rebuilt with them */
  std::unique_ptr<QRhiBuffer> rt_instance_node_buffer_;
  std::unique_ptr<QRhiTexture> rt_output_;
  std::unique_ptr<QRhiTexture> rt_accumulation_; /*!< progressive mean */
  /* the ray tracer's images made since its last frame, which it fills with
   * zeros before using them: a new image's memory is undefined (on Metal it
   * holds what was there before, NaNs too, which a history weighted by 0
   * still spreads) */
  std::vector<QRhiTexture*> rt_images_to_clear_;
  /*! the progressive mean at the output's size when the ray tracer's is
      smaller (set_render_scale): rgb = sum, a = samples */
  std::unique_ptr<QRhiTexture> rt_upscaled_mean_;
  std::unique_ptr<QRhiComputePipeline> rt_pipeline_;

  // DLSS (set_dlss_enabled): while it is active, rt_size_ is the render
  // size of its mode, and DLSS takes the place of the anti-aliasing pass
  Dlss dlss_;
  bool dlss_enabled_ = true;
  Dlss::Quality dlss_quality_ = Dlss::Quality::kQuality;
  bool dlss_active_ = false;
  /*! DLSS failed on this device; the viewport's own anti-aliasing from now
   * on */
  bool dlss_failed_ = false;
  /*! the last ray traced frame used DLSS, for PrintGpuProfile */
  bool dlss_profiled_ = false;
  /*! \brief whether the next ray traced frame should use DLSS */
  bool WantsDlss() const;
  std::unique_ptr<QRhiTexture> dlss_color_;  /*!< with gamma */
  std::unique_ptr<QRhiTexture> dlss_depth_;  /*!< R32F */
  std::unique_ptr<QRhiTexture> dlss_motion_; /*!< xy in pixels */
  std::unique_ptr<QRhiTexture> dlss_output_; /*!< at the output size */
  std::unique_ptr<QRhiShaderResourceBindings> dlss_prepare_bindings_[2];
  std::unique_ptr<QRhiComputePipeline> dlss_prepare_pipeline_;

  // SVGF denoiser. The G-buffer and the history alternate between two sets
  // by frame parity: a frame writes set p and reads the previous frame's set
  // 1 - p, so each pass has a binding set per parity.
  std::unique_ptr<QRhiTexture> rt_illumination_; /*!< radiance / albedo */
  std::unique_ptr<QRhiTexture> rt_albedo_;
  std::unique_ptr<QRhiTexture> rt_direct_; /*!< sunlight, not denoised */
  /*! unshadowed sunlight on the first surface, a = distance to the solid
      that shadows it; sun_shadow.comp adds it to rt_direct_ */
  std::unique_ptr<QRhiTexture> rt_sun_;
  std::unique_ptr<QRhiTexture> rt_position_[2]; /*!< xyz, w = instance */
  /*! the share of the sunlight that passed, averaged over the penumbra
      (sun_shadow.comp); svgf_taa.comp compares it with the previous frame's
      to drop the history where a shadow moved */
  std::unique_ptr<QRhiTexture> rt_sun_passed_[2];
  std::unique_ptr<QRhiTexture> rt_normal_[2];   /*!< xyz, w = distance */
  /*! the motion of the primary hit's point of its body (deforming bodies) */
  std::unique_ptr<QRhiTexture> rt_motion_;
  /*! the motion of the deforming triangles' vertices (RtFlexMesh) */
  std::unique_ptr<QRhiBuffer> rt_triangle_motion_buffer_;
  std::unique_ptr<QRhiTexture> rt_history_illumination_[2]; /*!< w = length */
  std::unique_ptr<QRhiTexture> rt_history_moments_[2];
  std::unique_ptr<QRhiTexture> rt_history_albedo_[2];
  std::unique_ptr<QRhiTexture> rt_filter_[2]; /*!< a-trous ping-pong */
  std::unique_ptr<QRhiTexture> rt_color_;  /*!< composited, x / (1 + x) */
  /*! anti-aliased history, at the output's size */
  std::unique_ptr<QRhiTexture> rt_taa_[2];
  std::unique_ptr<QRhiBuffer> svgf_ubo_; /*!< one slot per pass/iteration */
  quint32 svgf_ubo_stride_ = 0;
  std::unique_ptr<QRhiShaderResourceBindings> rt_bindings_[2];
  std::unique_ptr<QRhiShaderResourceBindings> svgf_temporal_bindings_[2];
  std::unique_ptr<QRhiShaderResourceBindings> svgf_variance_bindings_[2];
  /*! [parity][direction], direction 0 filters rt_filter_[0] into [1] */
  std::unique_ptr<QRhiShaderResourceBindings> svgf_atrous_bindings_[2][2];
  std::unique_ptr<QRhiShaderResourceBindings> svgf_composite_bindings_[2];
  std::unique_ptr<QRhiShaderResourceBindings> svgf_taa_bindings_[2];
  std::unique_ptr<QRhiComputePipeline> svgf_temporal_pipeline_;
  std::unique_ptr<QRhiComputePipeline> svgf_variance_pipeline_;
  std::unique_ptr<QRhiComputePipeline> svgf_atrous_pipeline_;
  std::unique_ptr<QRhiComputePipeline> svgf_composite_pipeline_;
  std::unique_ptr<QRhiComputePipeline> svgf_taa_pipeline_;
  std::unique_ptr<QRhiShaderResourceBindings> sun_shadow_bindings_[2];
  std::unique_ptr<QRhiComputePipeline> sun_shadow_pipeline_;
  std::unique_ptr<QRhiSampler> sampler_;
  std::unique_ptr<QRhiShaderResourceBindings> blit_bindings_;
  std::unique_ptr<QRhiGraphicsPipeline> blit_pipeline_;
  int rt_frame_ = 0;  /*!< frames in the progressive mean */
  int rt_sample_ = 0; /*!< frames rendered, seeds the random numbers */
  int rt_parity_ = 0;
  QMatrix4x4 rt_last_view_projection_;
  bool rt_instances_dirty_ = true;
  /*! the intensities of the lights at the last ray traced frame */
  std::vector<float> rt_light_values_;
  /*! false after anything that invalidates the SVGF history (new scene,
   * resize, floor toggled, switching to ray tracing) */
  bool rt_history_valid_ = false;
  QMatrix4x4 rt_previous_view_projection_;
  std::vector<ksl_SE3f_t> rt_previous_poses_; /*!< per instance */
  /*! the last upload had a previous pose different from the current one, so
   * the instances must be uploaded again with previous = current */
  bool rt_instances_moving_ = false;
};

} // namespace gui
} // namespace shift

#endif
