#ifndef SHIFT_GUI_VIEWPORT_H_
#define SHIFT_GUI_VIEWPORT_H_

#include "shift/gui/bvh.h"
#include "shift/gui/camera.h"
#include "shift/gui/dlss.h"
#include "shift/gui/drone.h"
#include "shift/gui/dust_volume.h"
#include "shift/gui/flex_gpu.h"
#include "shift/gui/hardware_ray_tracing.h"
#include "shift/gui/ocean_waves.h"
#include "shift/gui/scene.h"
#include "shift/gui/terrain_tree.h"
#include "shift/gui/wet_surfaces.h"

#include <QPoint>
#include <QWindow>

#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <set>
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
/*! the ray tracer's record of an instance (viewport.cc, raytrace.comp) */
struct RtInstance;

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

/*! the ray tracer's triangles of a bendable mesh (SceneMesh::bendable),
 * written as its plant bends */
struct RtBendMesh {
  int mesh = 0; /*!< in Scene::meshes */
  int first_triangle = 0;
  int first_node = 0; /*!< its root */
  int node_count = 0;
  /*! the mesh's triangle at each place after first_triangle, as the BVH
   * ordered them */
  std::vector<int32_t> order;
  /*! the first of its triangles' entries in the motion buffer (its
   * triangles' faces are -2 - the entry) */
  int motion_base = 0;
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
  /*! words of the ground buffer kept for the tires' marks: 4 MiB, about
   * 100,000 pieces (TireMarks), 15 km of the path of a wheel */
  static constexpr uint32_t kMarkWords = 1u << 20;
  enum class RenderMode { kRaster, kRayTraced };
  /*! The curve that maps the light of the scene to the colors of the
   * screen (shaders/tonemap.glsl): Reinhard's x / (1 + x), or the ACES
   * filmic curve, with more contrast in the mid tones */
  enum class ToneCurve { kReinhard, kAces };
  /*! What the camera holds its transform to: the body itself, or the frame
   * on the ground under it (Camera::GroundFrame), which shows the body
   * bounce and tilt; or a drone (Drone) that flies after where the camera
   * would be held to the frame on the ground, clear of the ground and the
   * trees, its camera looking at the camera's target, from where the
   * camera was when it started */
  enum class FollowMode { kBody, kGround, kDrone };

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

  /*! \brief the motion blur of the ray traced view, see set_motion_blur */
  enum class MotionBlur {
    kOff,
    kFast,   /*!< a reconstruction filter of each frame (motion_blur.comp) */
    kShutter /*!< images and videos the mean of sub-frames through the
                  exposure, each blurred over its share; the window as
                  kFast */
  };

  /*! \brief blur what moves while the shutter is open, the exposure
   * (get_exposure_time) about the time shown (default kOff). The ray traced
   * view only; raster draws without it. */
  void set_motion_blur(MotionBlur blur);
  MotionBlur get_motion_blur() const {
    return motion_blur_;
  }
  /*! \brief the shutter angle, degrees (1 to 360, default 180): the share
   * of each frame's time, of 360, that the shutter is open */
  void set_shutter_angle(float degrees);
  float get_shutter_angle() const {
    return shutter_angle_;
  }
  /*! \brief the frames per second of the camera and the simulated seconds
   * of each second of video (default 30 and 1), which the exposure is a
   * share of: that of a video exported with them, which the window
   * previews */
  void set_motion_blur_frame(double frame_rate, double speed);
  /*! \brief the simulated time the shutter is open: shutter angle / 360 *
   * speed / frame rate */
  double get_exposure_time() const {
    return double(shutter_angle_) / 360.0 * blur_speed_ / blur_frame_rate_;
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
  /*! \brief time the passes of the ray traced frames on the GPU, and print
   * their means when an image or video is rendered (and every 300 frames
   * in the viewer); set before the viewport is first shown */
  void set_gpu_profile(bool profile) {
    gpu_profile_ = profile;
  }
  float get_exposure() const {
    return exposure_;
  }

  void set_floor_enabled(bool enabled);
  /*! \brief draw deformable terrains (SceneTerrain::deformable) by the
   * Catmull-Rom surface through their nodes, smooth but for overshoots
   * beside sharp ruts, rather than bilinearly between them as the physics
   * does, which shows the facets of the grid (default true) */
  void set_smooth_terrain(bool smooth);
  /*! \brief whether the dust that tires and impacts raise is drawn
   * (default), see Dust */
  void set_dust_enabled(bool enabled);
  bool is_dust_enabled() const {
    return dust_enabled_;
  }
  /*! \brief whether the flames of the bangs in an exhaust are drawn
   * (default), see Flames */
  void set_flames_enabled(bool enabled);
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

  /*! \brief the camera, in world coordinates (those of the model) */
  const Camera& get_camera() const {
    return camera_;
  }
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
  /*! \brief color the particles of DEMs by their speed, to see a wave move
   * through a bed: a particle at rest is drawn in the color at 0 of the
   * color map of the stresses (set_color_map), and seen through, at
   * least_opacity, as are the particles slower than rest_speed (which settle
   * or creep); faster particles in the colors further along it, more opaque,
   * up to the color at 1, opaque, from full_speed on (speeds in the
   * model's units of length per second). Particles this colors are drawn
   * untextured, by both the rasterizer and the ray tracer. */
  void set_particle_speed_colors(bool enabled, float full_speed,
                                 float least_opacity, float rest_speed = 0.f);
  /*! \brief the factor by which the ray tracer widens the kernel of the
   * simulation for the field of a liquid, whose level 1/2 it draws as the
   * liquid's surface (liquid_field.glsl): wider smooths out the jitter of
   * the particles at the surface and rounds its smallest features */
  void set_liquid_smoothing(float factor);
  float get_liquid_smoothing() const {
    return liquid_smoothing_;
  }

  bool get_particle_speed_colors() const {
    return particle_speed_colors_;
  }
  float get_particle_full_speed() const {
    return particle_full_speed_;
  }
  float get_particle_least_opacity() const {
    return particle_least_opacity_;
  }
  float get_particle_rest_speed() const {
    return particle_rest_speed_;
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
  /*! \brief hold the drone where it is (true) while other times are drawn
   * that are not the playback's, as the video panel's previews are, so that
   * it does not take them for a jump of the playback; false lets it fly on */
  /*! \brief how the camera drone keeps its distance from the body: the
   * model's follow_camera drone, or the camera panel's */
  const Drone::Distances& get_drone_distances() const {
    return drone_distances_;
  }
  void set_drone_distances(const Drone::Distances& distances) {
    drone_distances_ = distances;
  }
  void set_drone_held(bool held) {
    drone_held_ = held;
  }
  /*! \brief s, how slowly the frame of FollowMode::kGround takes the
   * body's heading and the ground's height (GroundFrameSmoother); 0 for at
   * once, as before; after a jump of the playback of jump seconds or more,
   * taken at once (the model's follow_camera frame_lag and frame_jump) */
  void set_follow_frame(float lag, float jump) {
    follow_frame_ = GroundFrameSmoother(lag, jump);
  }
  /*! \brief follow a body, index into the poses: from now on the transform
   * from the camera to the body stays as it is at this moment, and orbiting,
   * panning and zooming change it. -1 stops following and leaves the camera
   * where it is. */
  void set_follow_body(int body, FollowMode mode = FollowMode::kBody);
  /*! \brief put the camera at start, its pose in the frame of the body
   * (index into the poses; z down, its x the direction it looks), looking
   * along its x, or at the body's origin with look_at_body; the camera has
   * no roll. Following stops; set_follow_body follows from there. With
   * level, start is in the level frame through the body's origin, turned
   * with its heading (LevelPose), as a "ground" camera holds it: the same
   * place whether the body pitches or rolls when the camera is placed */
  void PlaceCamera(int body, const ksl_SE3f_t& start, bool look_at_body,
                   bool level = false);
  /*! \brief pose with its pitch and roll taken away: its origin, turned
   * about the vertical by its heading only */
  static ksl_SE3f_t LevelPose(const ksl_SE3f_t& pose);
  int get_follow_body() const {
    return follow_body_;
  }
  FollowMode get_follow_mode() const {
    return follow_mode_;
  }
  /*! \brief the pose of a body shown, index into the poses */
  const ksl_SE3f_t& get_body_pose(int body) const {
    return poses_.bodies[body];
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
  /*! \brief whether the overlay of the model (Scene::readouts) is drawn,
   * on screen and in the images and video rendered offscreen; true by
   * default */
  void set_overlay_visible(bool visible);
  bool is_overlay_visible() const {
    return overlay_visible_;
  }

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
  /*! \brief the level of detail tolerance (pixels, as set_lod_tolerance)
   * and the factor of the draw distance of placed scenery
   * (SceneMesh::draw_distance) of images and videos, rendered offscreen
   * (BeginOffscreen to EndOffscreen), in place of the viewer's: finer and
   * farther than in the window, so that scenery neither changes its level
   * nor appears within the distance where it would show in a video */
  void set_export_quality(float lod_tolerance, float draw_distance_scale);
  float get_export_lod_tolerance() const {
    return export_lod_tolerance_;
  }
  float get_export_draw_distance_scale() const {
    return export_draw_distance_scale_;
  }
  /*! \brief the share (0.25 to 1) of the window's width and height that the
   * ray tracer renders, scaled up to the window by temporal upsampling
   * (svgf_taa.comp); offscreen images
   * (BeginOffscreen) are rendered at their full size */
  void set_render_scale(float scale);
  float get_render_scale() const {
    return render_scale_;
  }
  /*! \brief the share (0.25 to 1) of the window's width and height that
   * the ray traced view is output at, before it is scaled up to the window
   * (upscale.frag): DLSS's modes and the render scale are then shares of
   * that output, so that a large window traces fewer rays. Offscreen images
   * are output at their full size unless set_dlss_offscreen. */
  void set_output_scale(float scale);
  float get_output_scale() const {
    return output_scale_;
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
  /*! \brief whether each flexible body, by index into the poses, shows its
   * stresses: its other meshes (SceneMesh::flex_visual_body) are not drawn
   * then, the stresses on its surface or CAD in their place */
  void set_flex_stress_bodies(std::vector<bool> stresses);
  /*! \brief whether a flexible body's CAD (cad: in Scene::cads, deformed
   * with its mesh) gives way to the meshes drawn on the body
   * (SceneMesh::flex_visual_body): while the body does not show its
   * stresses, those are drawn in its place */
  bool is_flex_cad_covered(int cad, int body) const;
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
  /*! \brief as RenderOffscreen; with the shutter's motion blur (set_motion_blur
   * kShutter, ray traced) the samples are sub-frames spread evenly through
   * the exposure about the time shown, each shown first by show_offset,
   * called with its time less that of the image (simulated seconds,
   * increasing), and the image is their mean */
  bool RenderOffscreen(int samples, std::vector<uint8_t>& rgba,
                       const std::function<void(double)>& show_offset);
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
  where DLSS is available and enabled. Offscreen rendering (images and
  video frames) does not use it unless set_dlss_offscreen: it converges to
  the exact progressive mean. */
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
  /*! \brief whether offscreen rendering uses DLSS too, as the window
   * does (default false), to see and time in images what the window
   * shows */
  void set_dlss_offscreen(bool offscreen);
  /*! \brief whether DLSS Ray Reconstruction denoises and upscales the ray
   * traced view in place of the viewport's denoiser, where it is available
   * and DLSS is enabled (default false) */
  void set_ray_reconstruction_enabled(bool enabled);
  bool is_ray_reconstruction_enabled() const {
    return ray_reconstruction_enabled_;
  }
  /*! \brief whether the device supports Ray Reconstruction, and if not,
   * why */
  bool is_ray_reconstruction_available() const {
    return dlss_.is_ray_reconstruction_available();
  }
  const QString& get_ray_reconstruction_reason() const {
    return dlss_.get_ray_reconstruction_reason();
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
    /*! of a mesh placed (scenery), its instances by squares of the
     * ground of its body (x and y), so that a frame tests those of the
     * squares in view only: each square's bounding sphere of its
     * instances, in the body, and its range of cell_instances */
    struct Cell {
      ksl_vec3f_t center;
      float radius = 0.f;
      uint32_t first = 0;
      uint32_t count = 0;
    };
    std::vector<Cell> cells;
    /*! indices into Scene::instances, square after square */
    std::vector<uint32_t> cell_instances;
    /*! of the instances of each level, how many of the first are drawn
     * hiding what is behind them; the others, after them, are particles
     * colored by their speed seen through (set_particle_speed_colors) */
    std::vector<uint32_t> level_solid;
    /*! the mesh of particles (Scene::dem_particle_count) */
    bool particles = false;
  };

  /*! the control points of a terrain (SceneTerrain) for the tessellation
   * pipeline */
  struct GpuTerrain {
    /*! R32F: every control point, or of a sparse terrain its tiles side by
     * side */
    std::unique_ptr<QRhiTexture> control_points;
    /*! of a sparse terrain, its table of tiles and the patches drawn
     * (terrain_common.glsl, TerrainTiles); a placeholder otherwise */
    std::unique_ptr<QRhiBuffer> tiles;
    std::unique_ptr<QRhiBuffer> uniforms;
    std::unique_ptr<QRhiShaderResourceBindings> bindings;
    int terrain_index = 0; /*!< in Scene::terrains */
    int patches_x = 1;
    int patches_y = 1;
    int patch_count = 0; /*!< patches drawn */
    /*! of a sparse terrain: where it has a surface, from which the patches
     * of a view are chosen */
    TerrainTree tree;
    int atlas_row = 0;   /*!< tiles in a row of control_points */
    int table_size = 0;  /*!< ints before the patches in tiles: the header
                          * and the table of tiles */
    std::vector<int32_t> drawn; /*!< the patches of this view, 2 ints each */
  };
  /*!
  @brief the patches of a sparse terrain to draw for the view, into
  gpu.drawn: those whose box is in the view, of the nodes of its tree
  (TerrainTree::Leaves) divided while their segments would be longer on
  screen than kTerrainPixelsPerEdge, but not finer than a quarter of a cell
  of the finest level in them

  Each patch is divided into kTerrainPatchSegments a side, and half as many
  along a side beside a larger patch, which is twice its size: patches of
  different sizes meet vertex to vertex, without cracks. A patch is two
  ints: its corner in patches of kTerrainPatchCells, x | y << 16; and k, the
  log2 of its size in those patches, | the levels of its edges u = 0, v =
  0, u = 1, v = 1 (terrain.tesc), 7 bits each from bit 4.
  @param eye the eye in the terrain frame
  @param planes the planes of the view in the terrain frame, a point p in
  the view where planes[k][0..2] . p + planes[k][3] >= 0
  @param pixels_per_angle pixels per unit angle at the center of the view
  */
  /*! \brief gpu.cells of a mesh whose instances are all placed on one body
   * (scenery), at least kPlacedCellMinimum of them: none otherwise */
  static void PlacedCells(const Scene& scene, const SceneMesh& mesh,
                          GpuMesh& gpu);
  /*! fewer placed instances of a mesh are tested one by one */
  static constexpr uint32_t kPlacedCellMinimum = 256;
  /*! the sides of the squares of PlacedCells, m: a quarter of the mesh's
   * draw distance within these */
  static constexpr float kPlacedCellMinimumSide = 4.f;
  static constexpr float kPlacedCellMaximumSide = 128.f;
  /*! scratch of each frame: the instances of a mesh drawn, and their
   * levels of detail */
  std::vector<uint32_t> drawn_instances_;
  std::vector<int> drawn_levels_;

  void SelectTerrainPatches(GpuTerrain& gpu, const SceneTerrain& terrain,
                            const ksl_vec3f_t& eye, const float planes[6][4],
                            float pixels_per_angle);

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
    /*! a liquid's (SceneParticles::liquid), which
     * the ray tracer draws from its field (UpdateLiquid) */
    bool liquid = false;
    ksl_vec3f_t box_min = {}; /*!< of the centres, in the world */
    ksl_vec3f_t box_max = {};
    /*! the pass that adds the particles to the liquid's field, its
     * uniforms (LiquidUniforms) and the centres it was bound to */
    std::unique_ptr<QRhiBuffer> liquid_ubo;
    std::unique_ptr<QRhiShaderResourceBindings> liquid_bindings;
    QRhiBuffer* bound_centers = nullptr;
    /*! of a liquid: the markers on its walls (ParticleUpdate::boundary),
     * their wetness in w; the passes that weigh them (liquid_wet.comp) and
     * add them to the field, their uniforms and the buffer they were bound
     * to */
    std::unique_ptr<QRhiBuffer> boundary;
    uint32_t boundary_count = 0;
    std::unique_ptr<QRhiBuffer> boundary_ubo;
    std::unique_ptr<QRhiShaderResourceBindings> boundary_wet_bindings;
    std::unique_ptr<QRhiShaderResourceBindings> boundary_bindings;
    QRhiBuffer* bound_boundary = nullptr;
  };
  /*! \brief upload the particles that changed (Simulation::
   * TakeParticleUpdates), or all of them; the buffers grow as needed */
  void UploadParticleUpdates(QRhiResourceUpdateBatch* batch, bool all);
  /*! \brief the deformation of the deformable meshes (flexible bodies)
   * that changed, or all: on the GPU, its coefficients, for FlexGpu::Deform;
   * otherwise the vertices deformed on the CPU */
  void UploadFlexUpdates(QRhiResourceUpdateBatch* batch, bool all);
  /*! \brief the vertices of the bendable meshes whose plants bent, and
   * their ray tracer's triangles (Simulation::TakeBendUpdates) */
  void UploadBendUpdates(QRhiResourceUpdateBatch* batch, bool all);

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
  /*! \brief the stars' uniforms for a frame of view_projection; the
   * stars over the ray traced image (DrawStars) where ray_traced */
  QRhiResourceUpdateBatch* UploadStars(QRhiResourceUpdateBatch* batch,
                                       const QMatrix4x4& view_projection,
                                       const QSize& size, bool ray_traced);
  /*! \brief draws the stars of the environment in the pass begun */
  void DrawStars(QRhiCommandBuffer* cb, bool ray_traced);
  void UploadEnvironment(QRhiResourceUpdateBatch* batch);
  /*! \brief the water's waves at the time shown, when they change */
  void UploadWaves(QRhiResourceUpdateBatch* batch);
  /*! \brief array, of layer_count layers of size square, mipmapped */
  void CreateTextureArray(std::unique_ptr<QRhiTexture>& array,
                          int layer_count, int size);
  void UpdateEnvironment();
  /*! \brief the floor's axes and origin, a column major 4x4 matrix */
  void CopyFloorFrame(float out[16]) const;
  /*! \brief the color (sRGB) and opacity of a particle colored by its speed
   * (set_particle_speed_colors); false for any other instance, or with the
   * particles not colored */
  bool ParticleTint(const Scene& scene, const SceneInstance& instance,
                    float tint[4]) const;
  /*! the section's normal and offset (set_section), or zeros */
  void SectionUniforms(float section[4]) const;
  /*! \brief uploads the lights of the model in the current poses; false
   * if it has none, and the sun lights the scene */
  bool UpdateLights(QRhiResourceUpdateBatch* batch);
  /*! \brief the atlas of the shadows of the lamps (LampShadow), its target
   * and the pipeline drawing it, for the scene's lamps; a placeholder
   * without any */
  void CreateLampShadows();
  /*! \brief the bindings 40 and 41 of the shaders that shade with the
   * lights (lights.glsl LampShadows) */
  std::array<QRhiShaderResourceBinding, 2> LampShadowBindings() const;
  /*! \brief draws the depth about each lamp given a shadow by
   * UpdateLights, in a pass before the scene's that takes batch; returns
   * the batch for the uploads after it (batch, without lamps) */
  QRhiResourceUpdateBatch* RenderLampShadows(QRhiCommandBuffer* cb,
                                             QRhiResourceUpdateBatch* batch);
  void RenderRaster(QRhiCommandBuffer* cb, QRhiResourceUpdateBatch* batch);
  void RenderRayTraced(QRhiCommandBuffer* cb, QRhiResourceUpdateBatch* batch);
  /*! \brief the frame the camera holds its transform to */
  ksl_SE3f_t FollowFrame(int body, FollowMode mode) const;
  /*! \brief the same, of a body at pose */
  ksl_SE3f_t FollowFrameOf(const ksl_SE3f_t& pose, FollowMode mode) const;
  /*! \brief the view projections of the camera at the opening and the
   * closing of the shutter where it follows a body, from the body's poses
   * then (UpdateBlurPoses): a camera that follows it, by its frame; the
   * drone by its velocity, looking where it looks moved as the body moves.
   * False where the camera follows nothing. */
  bool BlurCameraViews(const QMatrix4x4& projection, QMatrix4x4& open,
                       QMatrix4x4& close) const;
  /*! \brief the height z (down) of the highest of the terrains at x, y,
   * of what is built there (drone_structures_) and of the water of a
   * liquid (WaterZ); false where there is none */
  bool GroundZ(float x, float y, float& z) const;
  /*! \brief the level z (down) of the water of a liquid at x, y: its free
   * surface where its particles are (LiquidSurface), else the level of its
   * still water (SceneParticles::still_level); false where there is none */
  bool WaterZ(float x, float y, float& z) const;
  /*! \brief fly the drone for the time the poses moved on, or put it where
   * the camera is asked to be if they did not (the view changed) or jumped
   * (playback sought), and look from it. Where the camera is asked to be is
   * mirrored across the body to the side facing down the mountain. */
  void UpdateDrone();
  bool is_drone_flying() const {
    return follow_body_ >= 0 && follow_mode_ == FollowMode::kDrone;
  }
  /*! \brief upload all the ray tracer's instances and the BVH over the
   * placed scenery among them, which stays where it is, and keep those that
   * may move (rt_moving_) and their BVH (UploadMovingInstances) */
  void UploadInstances(QRhiResourceUpdateBatch* batch);
  /*! \brief upload again the instances that may move where they moved
   * (their poses, and the poses of the previous frame for reprojection),
   * all of them with their boxes where rt_boxes_changed_, and with all
   * they hold where refill (the lights changed their glow), and their BVH;
   * returns true if a body moved */
  bool UploadMovingInstances(QRhiResourceUpdateBatch* batch, bool refill);
  /*! \brief all of the record of instance i of rt_instance_list_ but its
   * pose (PoseInstance) */
  void FillInstance(int i, RtInstance& record) const;
  /*! \brief the pose of the record of instance i of rt_instance_list_ for
   * the pose of its body, its pose in the previous frame, its box and
   * bounding sphere in the world */
  void PoseInstance(int i, const ksl_SE3f_t& pose, const ksl_SE3f_t& previous,
                    RtInstance& record) const;
  /*! \brief whether instance i of rt_instance_list_ may move, or change
   * its box or glow: all but the placed scenery of the fixed body */
  bool may_move(int i) const;
  /*! \brief the levels of detail that camera rays see of each mesh and
   * CAD geometry (rt_camera_lod_buffer_), after the hardware structures */
  void UploadCameraLods(QRhiResourceUpdateBatch* batch);
  /*! \brief which bodies and meshes are drawn (rt_visibility_buffer_) */
  void UploadVisibility(QRhiResourceUpdateBatch* batch);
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
  /*! \brief upload the image of the overlay (OverlayLayer) at the size of
   * the render target where its text or the size changed; returns the batch
   * to begin the last render pass with (batch, or a new one) */
  QRhiResourceUpdateBatch* UploadOverlay(QRhiResourceUpdateBatch* batch);
  /*! \brief blend the overlay uploaded by UploadOverlay over the frame, last
   * in the last render pass, after tone mapping */
  void DrawOverlay(QRhiCommandBuffer* cb, const QRhiViewport& viewport);
  /*! \brief (re)make overlay_bindings_ for overlay_texture_ */
  void BindOverlay();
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
  /*! the camera drone (FollowMode::kDrone) @{ */
  Drone drone_;
  Drone::Obstacles drone_obstacles_;
  Drone::Structures drone_structures_;
  bool drone_obstacles_built_ = false;
  float drone_obstacle_height_ = 0.f; //!< drone_obstacles_ built for it
  bool drone_obstacle_profile_ = false; //!< drone_obstacles_ built for it
  /*! m, the grid and margin drone_structures_ was built with */
  float drone_structure_grid_ = 0.f;
  float drone_structure_margin_ = 0.f;
  GroundFrameSmoother follow_frame_; //!< the frame of FollowMode::kGround
  /*! m, how far the frame followed is raised to the water's surface,
   * smoothed (UpdateDrone) */
  float drone_water_raise_ = 0.f;
  bool drone_water_set_ = false;
  /*! the box of each moving body's meshes in its coordinates, with its
   * index, that the drone's camera keeps out of (Drone::BodyBox) */
  std::vector<std::pair<int, Drone::BodyBox>> drone_body_boxes_;
  double drone_time_ = 0.0;  /*!< of the poses it last flew to */
  ksl_vec3f_t drone_goal_ = ksl_vec3f(0.f, 0.f, 0.f);
  ksl_vec3f_t drone_goal_velocity_ = ksl_vec3f(0.f, 0.f, 0.f);
  ksl_vec3f_t drone_goal_acceleration_ = ksl_vec3f(0.f, 0.f, 0.f);
  /*! the heading (rad) of the frame the drone flies in: the direction the
   * body moves in, turned slowly (Drone::TurnHeading) */
  float drone_heading_ = 0.f;
  bool drone_heading_set_ = false;
  /*! where the body was when the direction of its motion was last taken,
   * and that direction (rad); the body's heading until it has moved
   * Drone::kMotionStep */
  ksl_vec3f_t drone_track_ = ksl_vec3f(0.f, 0.f, 0.f);
  float drone_motion_heading_ = 0.f;
  bool drone_track_set_ = false;
  bool drone_moving_ = false;
  bool drone_held_ = false; //!< set_drone_held
  Drone::Distances drone_distances_; //!< set_drone_distances
  /*! where the drone's camera looks (UpdateDrone) */
  ksl_vec3f_t drone_view_at_ = ksl_vec3f(0.f, 0.f, 0.f);
  /*! where the body the drone follows was when the drone last flew
   * (UpdateDrone) */
  ksl_vec3f_t drone_body_at_ = ksl_vec3f(0.f, 0.f, 0.f);
  /*! the sub-frames of a shutter are being rendered (RenderOffscreen): the
   * drone, held, has its camera carried along with the body it follows */
  bool drone_shutter_ = false;
  /*! the ray traced frame being rendered is another sample of the frame
   * before, nothing changed between them (RenderOffscreen) */
  bool rt_still_ = false;
  /*! what the top level acceleration structure was last built from: changed
   * whenever the instances, their levels of detail or visibility may have
   * (HardwareRayTracing::RecordTopLevel) */
  uint64_t rt_top_level_key_ = 0;
  /*! \brief no fewer than the instances of the top level structure that
   * may be active with the camera at camera: those not placed scenery,
   * and the scenery within its draw distance (OutOfReach in
   * camera_lod.glsl) */
  int ActiveBound(const float camera[3]) const;
  /*! of the static placed scenery, the spheres and draw distances
   * ActiveBound counts, and how many other instances there are */
  struct ReachSphere {
    float x, y, z, radius, reach;
  };
  std::vector<ReachSphere> rt_reach_spheres_;
  int rt_always_active_ = 0;
  /*! ActiveBound for the top level of rt_top_level_key_; -1: not yet */
  int rt_active_bound_ = -1;
  /*! the view was dragged or zoomed since the drone's last update */
  bool drone_steered_ = false;
  /*! the side of the frame followed (+1 its +y, -1 its -y) the drone keeps
   * to, the one facing down the mountain (Drone::DownhillSide), and the
   * time of the poses it last crossed at */
  float drone_side_ = 0.f;
  double drone_side_time_ = 0.0;
  /*! @} */
  RenderMode render_mode_ = RenderMode::kRaster;
  bool floor_enabled_ = true;
  bool gpu_profile_ = false; /*!< see set_gpu_profile */
  /*! the instances of the model the floor is kept below
   * (LowerFloorBelowModel), of the scene at floor_instances_scene_ with
   * floor_instances_count_ instances */
  std::vector<int> floor_instances_;
  const Scene* floor_instances_scene_ = nullptr;
  size_t floor_instances_count_ = 0;
  float exposure_ = 0.f; /*!< stops, see set_exposure */
  ToneCurve tone_curve_ = ToneCurve::kReinhard;
  bool smooth_terrain_ = true;
  /*! \brief the dust at the time shown, for the frame */
  void UpdateDust(QRhiResourceUpdateBatch* batch);
  /*! \brief the tires' marks (TireMarks) and the time shown, into the
   * ground buffer (ground.glsl) */
  void UpdateMarks(QRhiResourceUpdateBatch* batch);
  uint32_t marks_word_ = 0; /*!< first word of the marks, 0 if none */
  uint64_t marks_version_ = 0;
  double marks_time_ = -1.0;
  bool marks_warned_ = false;
  /*! the first 48 bytes of the ground buffer: counts, the marks' grid and
   * info */
  uint32_t ground_header_[12] = {};
  /*! \brief the wetness of the bodies at the time shown (WetSurfaces), as
   * the wetness sensors track it (Simulation::TakeWetnessUpdate) */
  void UpdateWetness(QRhiResourceUpdateBatch* batch);
  bool dust_enabled_ = true;
  bool flames_enabled_ = true;
  DustVolume dust_volume_;
  /*! the wetness of the bodies, as the wetness sensors track it */
  std::unique_ptr<WetSurfaces> wet_;
  /*! bound in place of its buffers without it */
  std::unique_ptr<QRhiBuffer> wet_placeholder_;
  std::vector<float> wet_cells_; /*!< the cells' states last uploaded */
  bool wet_cells_all_ = true;    /*!< upload them all at the next frame */
  std::vector<DustParcel> dust_parcels_;
  double dust_time_ = 0.0;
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
  bool particle_speed_colors_ = false; /*!< see set_particle_speed_colors */
  float particle_full_speed_ = 0.05f;
  float particle_least_opacity_ = 0.05f;
  float particle_rest_speed_ = 0.f;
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
  /*! the shadows of the lamps (LampShadow): the atlas of their depth (D32F,
   * a row of six faces for each lamp), its target, the pipeline that draws
   * it, the clip matrix of each face (at a dynamic offset of
   * lamp_shadow_face_stride_), LampShadowUniforms, and the instances drawn
   * into it */
  std::unique_ptr<QRhiTexture> lamp_shadow_atlas_;
  std::unique_ptr<QRhiTextureRenderTarget> lamp_shadow_target_;
  std::unique_ptr<QRhiRenderPassDescriptor> lamp_shadow_pass_;
  std::unique_ptr<QRhiShaderResourceBindings> lamp_shadow_bindings_;
  std::unique_ptr<QRhiGraphicsPipeline> lamp_shadow_pipeline_;
  std::unique_ptr<QRhiBuffer> lamp_shadow_faces_;
  std::unique_ptr<QRhiBuffer> lamp_shadow_ubo_;
  std::unique_ptr<QRhiSampler> lamp_shadow_sampler_;
  std::unique_ptr<QRhiBuffer> lamp_shadow_instances_;
  quint32 lamp_shadow_face_stride_ = 0;
  /*! rows of the atlas: lamps it can hold, at most LampShadow::kSlots; 0
   * for none (a placeholder of one texel) */
  int lamp_shadow_rows_ = 0;
  /*! the lamps given a shadow in this frame, by row: where, and how far
   * their depth is drawn */
  struct ShadowedLamp {
    ksl_vec3f_t position;
    float far;
    /*! of each face of the cube: how far the lamp lights more than
     * LampShadow::kLevel in it (0: not at all, the face is not drawn) */
    float face_far[6];
  };
  std::vector<ShadowedLamp> shadowed_lamps_;
  quint32 material_stride_ = 0;
  /*! per instance vertex attributes (poses), in Scene::instances order */
  std::unique_ptr<QRhiBuffer> instance_buffer_;
  std::unique_ptr<QRhiShaderResourceBindings> raster_bindings_;
  std::unique_ptr<QRhiGraphicsPipeline> mesh_pipeline_;
  /*! mesh_pipeline_ blending the meshes that let light through */
  std::unique_ptr<QRhiGraphicsPipeline> transparent_pipeline_;
  std::unique_ptr<QRhiGraphicsPipeline> dem_particle_pipeline_;
  std::unique_ptr<QRhiGraphicsPipeline> sky_pipeline_;
  std::unique_ptr<QRhiGraphicsPipeline> floor_pipeline_;
  // the stars of the environment (stars.vert): their directions and light,
  // per instance; the uniforms; the bindings of the raster passes and of
  // the ray traced image of each parity, with its positions as the mask of
  // the sky
  std::unique_ptr<QRhiBuffer> stars_buffer_;
  int star_count_ = 0;
  std::unique_ptr<QRhiBuffer> stars_ubo_;
  std::unique_ptr<QRhiShaderResourceBindings> stars_bindings_;
  std::unique_ptr<QRhiShaderResourceBindings> rt_stars_bindings_[2];
  std::unique_ptr<QRhiGraphicsPipeline> stars_pipeline_;

  // coordinate frames drawn as arrows (set_frame_axes)
  std::vector<FrameAxes> frame_axes_;
  float frame_axes_scale_ = 0.25f;
  std::vector<JointAxis> joint_axes_;
  ksl_vec3f_t joint_color_ = ksl_vec3f(0.63f, 0.25f, 0.88f);
  float joint_thickness_ = 0.0075f;
  float lod_tolerance_ = SceneMeshLod::kPixelError; /*!< set_lod_tolerance */
  float export_lod_tolerance_ = 2.f;       /*!< set_export_quality */
  float export_draw_distance_scale_ = 3.f; /*!< set_export_quality */
  /*! the level of detail tolerance and draw distance factor of what is
   * rendered now: the export's offscreen, otherwise the viewer's */
  float RenderLodTolerance() const;
  float DrawDistanceScale() const;
  /*! of the draw distance, how far a mesh with an impostor (its coarsest
   * level, AddSceneMeshImpostor) is drawn: out where it spans a few pixels,
   * so that its trees do not appear at the draw distance */
  static constexpr float kImpostorReach = 3.f;
  /*! of the distance placed scenery is drawn to, the last share over which
   * it fades out (camera_lod.glsl ReachFade), not to appear all at once */
  static constexpr float kReachFade = 0.2f;
  /*! m, how far placed instances of mesh are drawn (0: as far as seen):
   * its draw distance, kImpostorReach times as far with an impostor, as
   * the export's DrawDistanceScale where that is farther */
  float MeshReach(const SceneMesh& mesh) const;
  float render_scale_ = 1.f;                         /*!< set_render_scale */
  float output_scale_ = 1.f;                         /*!< set_output_scale */
  /*! the size the ray traced view is output at, before it is scaled up to
   * the render target: the target's, scaled by output_scale_ */
  QSize rt_output_size_;
  QSize RayTracedOutputSize() const;
  /*! window scaled by output_scale_ */
  QSize ScaledOutputSize(const QSize& window) const;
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
  std::vector<bool> flex_stress_bodies_; /*!< see set_flex_stress_bodies */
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
  /*! the ray traced liquid (liquid.glsl): the grid of its field over the
   * particles of the liquids (liquid_field.glsl), placed by UpdateLiquid */
  struct LiquidGrid {
    bool active = false;    /*!< any liquid particles shown */
    float origin[3] = {};   /*!< the grid's corner (m, world) */
    float voxel = 0.f;      /*!< edge of a voxel (m) */
    int dims[3] = {};       /*!< voxels along x, y, z */
    int bricks[3] = {};     /*!< bricks along x, y, z */
    float spacing = 0.f;    /*!< of the particles (m) */
    int first = -1;         /*!< the first liquid, in Scene::particles,
                                 whose optics the ray tracer takes */
  };
  /*! \brief place the liquid's grid over its particles; false if there
   * are none */
  bool UpdateLiquid();
  /*! \brief record the passes that build the liquid's field and trace
   * the photons of its caustics, ahead of the ray tracing pass */
  void DispatchLiquid(QRhiCommandBuffer* cb, QRhiResourceUpdateBatch*& batch,
                      int parity);
  LiquidGrid liquid_grid_;
  /*! \brief the buffers of the liquid's field and caustics, of full size
   * if any particles are a liquid's, else placeholders */
  void CreateLiquidBuffers(bool any_liquid);
  bool liquid_profiled_ = false; /*!< its passes stamped (PrintGpuProfile) */
  bool liquid_dirty_ = false; /*!< the particles of a liquid moved */
  std::unique_ptr<QRhiBuffer> liquid_field_buffer_;
  std::unique_ptr<QRhiBuffer> liquid_brick_buffer_;
  std::unique_ptr<QRhiBuffer> caustic_buffer_;
  /*! the elevations of the waves on the still water around the liquid
   * (ParticleUpdate::waves, SceneParticles::waves), one float a cell, or a
   * placeholder; read by the passes that finish the liquid's field, the ray
   * tracer and the raster surface of the liquid */
  std::unique_ptr<QRhiBuffer> wave_buffer_;
  size_t wave_cells_ = 0;
  float wave_peak_ = 0.f; /*!< the greatest |elevation| uploaded (m) */
  bool wave_clear_ = false; /*!< the buffer to be set to the level */
  /*! \brief the buffer of the waves of the scene's first liquid that has
   * them (a placeholder if none) */
  void CreateWaveBuffer();
  /*! \brief the uniforms of the waves: x0, y0, the side of a cell and the
   * peak elevation; nx, ny, 1 if any; and the rectangle x0, x1, y0, y1 of
   * the still water whose caustics are traced (all 0 without waves) */
  void WaveUniforms(float grid[4], float dims[4], float area[4]) const;
  /*! the bindings of the passes that finish the field (liquid_finalize and
   * liquid_bricks), with the waves */
  std::unique_ptr<QRhiShaderResourceBindings> liquid_wave_bindings_;
  int photon_side_ = 0; /*!< photons along a side of the sun's rectangle */
  std::unique_ptr<QRhiBuffer> liquid_ubo_; /*!< clear, finalize, bricks */
  std::unique_ptr<QRhiBuffer> liquid_no_centers_; /*!< their binding 3 */
  std::unique_ptr<QRhiShaderResourceBindings> liquid_field_bindings_;
  std::unique_ptr<QRhiComputePipeline> liquid_clear_pipeline_;
  std::unique_ptr<QRhiComputePipeline> liquid_scatter_pipeline_;
  /*! the wetness of the markers (liquid_wet.comp), whose binding 3 they
   * write */
  std::unique_ptr<QRhiShaderResourceBindings> liquid_wet_layout_;
  std::unique_ptr<QRhiComputePipeline> liquid_wet_pipeline_;
  float liquid_smoothing_ = 1.5f; /*!< see set_liquid_smoothing */
  std::unique_ptr<QRhiComputePipeline> liquid_finalize_pipeline_;
  std::unique_ptr<QRhiComputePipeline> liquid_bricks_pipeline_;
  /*! the voxels and bricks the buffers hold, the entries of the caustics'
   * table */
  int liquid_voxel_capacity_ = 0;
  int liquid_brick_capacity_ = 0;
  int caustic_entries_ = 0;
  /*! the ray tracer's uniforms in its photon pass, and its bindings */
  std::unique_ptr<QRhiBuffer> rt_photon_ubo_;
  std::unique_ptr<QRhiShaderResourceBindings> rt_photon_bindings_[2];
  std::vector<ParticleUpdate> particle_updates_; /*!< reused each frame */
  /*! the free surface of each liquid (BuildLiquidSurface), for WaterZ */
  std::vector<LiquidSurface> liquid_surfaces_;
  bool gpu_particles_reset_ = false; /*!< all to upload, see UploadScene */
  std::vector<FlexUpdate> flex_updates_; /*!< reused each frame */
  std::vector<BendUpdate> bend_updates_; /*!< reused each frame */
  std::vector<float> bend_motion_;       /*!< reused each frame */
  std::set<int> bend_moved_; /*!< bendable meshes moved in the last frame */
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
  /* the surface of a liquid (SceneParticles::liquid): after the opaque
   * scene the render pass ends; liquid_copy_target_ takes the scene's
   * color and the distance to it (liquid_copy.frag), liquid_thickness_
   * the length of each line of sight in the liquid (liquid_thickness.frag),
   * and the pass goes on in liquid_resume_target_, the render target's own
   * textures kept, where liquid_pipeline_ draws the liquid over them
   * (mesh.frag compiled with LIQUID) */
  std::unique_ptr<QRhiTexture> liquid_color_;     /*!< RGBA8, as drawn */
  std::unique_ptr<QRhiTexture> liquid_distance_;  /*!< R32F, 1e30: none */
  std::unique_ptr<QRhiTexture> liquid_thickness_; /*!< R16F, half size */
  std::unique_ptr<QRhiTextureRenderTarget> liquid_copy_target_;
  std::unique_ptr<QRhiRenderPassDescriptor> liquid_copy_render_pass_;
  std::unique_ptr<QRhiTextureRenderTarget> liquid_thickness_target_;
  std::unique_ptr<QRhiRenderPassDescriptor> liquid_thickness_render_pass_;
  /*! the render target's textures, kept at the start of the pass; made for
   * the target (liquid_resume_color_) when it is first needed, and released
   * with the target */
  std::unique_ptr<QRhiTextureRenderTarget> liquid_resume_target_;
  std::unique_ptr<QRhiRenderPassDescriptor> liquid_resume_render_pass_;
  QRhiTexture* liquid_resume_color_ = nullptr;
  std::unique_ptr<QRhiShaderResourceBindings> liquid_copy_bindings_;
  std::unique_ptr<QRhiShaderResourceBindings> liquid_thickness_bindings_;
  std::unique_ptr<QRhiShaderResourceBindings> liquid_bindings_;
  std::unique_ptr<QRhiGraphicsPipeline> liquid_copy_pipeline_;
  std::unique_ptr<QRhiGraphicsPipeline> liquid_thickness_pipeline_;
  std::unique_ptr<QRhiGraphicsPipeline> liquid_pipeline_;
  /*! \brief whether the particles are drawn as a liquid: those of the
   * first SPH soil or liquid (SceneParticles::liquid) */
  bool is_liquid() const;
  /*! \brief the render target's color and depth textures, null if it has
   * none (the swap chain) */
  void get_target_textures(QRhiTexture*& color, QRhiTexture*& depth) const;
  /*! \brief liquid_resume_target_ and liquid_copy_bindings_ for the render
   * target; false if it has no textures to read */
  bool UpdateLiquidResume();
  /*! \brief releases liquid_resume_target_, before the textures it holds */
  void ReleaseLiquidResume();
  /*! \brief the liquid, drawn over the opaque scene: ends the render pass,
   * copies the scene, sums the thickness, and draws the surface in the
   * resumed pass, which stays open */
  void RenderLiquid(QRhiCommandBuffer* cb, const QRhiViewport& viewport);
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
  std::vector<RtBendMesh> rt_bend_meshes_;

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
  /*! BVHs over the world space boxes of the instances: that of the placed
   * scenery (rt_scenery_nodes_ nodes), built with them, then that of those
   * that may move, rebuilt as they move */
  std::unique_ptr<QRhiBuffer> rt_instance_node_buffer_;
  int rt_scenery_nodes_ = 0;
  int rt_moving_nodes_ = 0;
  /*! the levels of detail that camera rays see (raytrace.comp, CameraLod):
   * of each mesh, then of each SceneCad, rt_camera_lod_count_ of them from
   * rt_camera_lod_first_, the mesh itself first */
  std::unique_ptr<QRhiBuffer> rt_camera_lod_buffer_;
  std::vector<int> rt_camera_lod_first_;
  std::vector<int> rt_camera_lod_count_;
  /*! which bodies and meshes the ray tracer draws (Drawn in
   * camera_lod.glsl): an entry for each of rt_visibility_bodies_ bodies,
   * then one for each mesh and SceneCad; uploaded again when bodies or
   * terrains are hidden or shown (rt_visibility_dirty_), the instances
   * not */
  std::unique_ptr<QRhiBuffer> rt_visibility_buffer_;
  int rt_visibility_bodies_ = 0;
  bool rt_visibility_dirty_ = true;
  /*! the instances that may move (may_move), their records, the poses of
   * their bodies last uploaded, and whether they moved then */
  std::vector<int> rt_moving_;
  std::vector<RtInstance> rt_moving_records_;
  std::vector<ksl_SE3f_t> rt_moving_poses_;
  std::vector<bool> rt_moving_moved_;
  /*! the boxes of flexible bodies or deformable terrains changed */
  bool rt_boxes_changed_ = false;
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
  /*! how the last ray traced frame was finished, for PrintGpuProfile: 0
   * the anti-aliasing pass, 1 DLSS, 2 Ray Reconstruction */
  int dlss_profiled_ = 0;
  /*! \brief whether the next ray traced frame should use DLSS */
  bool WantsDlss() const;
  // Ray Reconstruction (set_ray_reconstruction_enabled): while it is active,
  // DLSS denoises too, from rr_prepare.comp's inputs and raytrace.comp's
  // guides, and rr_tonemap.comp writes rt_output_ from dlss_output_
  bool ray_reconstruction_enabled_ = false;
  bool ray_reconstruction_active_ = false;
  bool dlss_offscreen_ = false; /*!< set_dlss_offscreen */
  /*! Ray Reconstruction failed on this device; DLSS without it from now
   * on */
  bool ray_reconstruction_failed_ = false;
  /*! \brief whether the next ray traced frame should use Ray
   * Reconstruction */
  bool WantsRayReconstruction() const;
  /*! raytrace.comp's guides, one pixel while Ray Reconstruction is off */
  std::unique_ptr<QRhiTexture> rr_diffuse_;
  std::unique_ptr<QRhiTexture> rr_specular_; /*!< w = roughness */
  std::unique_ptr<QRhiTexture> rr_normals_;  /*!< w = roughness */
  std::unique_ptr<QRhiShaderResourceBindings> rr_prepare_bindings_[2];
  std::unique_ptr<QRhiComputePipeline> rr_prepare_pipeline_;
  std::unique_ptr<QRhiShaderResourceBindings> rr_tonemap_bindings_;
  std::unique_ptr<QRhiComputePipeline> rr_tonemap_pipeline_;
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
  /*! bilinear, clamped: the ray traced output scaled up (upscale.frag) */
  std::unique_ptr<QRhiSampler> linear_clamp_sampler_;
  std::unique_ptr<QRhiShaderResourceBindings> blit_bindings_;
  std::unique_ptr<QRhiGraphicsPipeline> blit_pipeline_;
  /*! the overlay: its image (premultiplied RGBA, sRGB) at the size of the
   * render target, blended over the frame by blit.frag */
  std::unique_ptr<QRhiTexture> overlay_texture_;
  std::unique_ptr<QRhiShaderResourceBindings> overlay_bindings_;
  std::unique_ptr<QRhiGraphicsPipeline> overlay_pipeline_;
  bool overlay_visible_ = true;
  bool overlay_drawn_ = false; /*!< whether this frame draws it */
  bool overlay_uploaded_ = false; /*!< whether the texture holds the text */
  std::vector<OverlayText> overlay_texts_; /*!< the text it holds */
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

  // motion blur (set_motion_blur)
  MotionBlur motion_blur_ = MotionBlur::kOff;
  float shutter_angle_ = 180.f;
  double blur_frame_rate_ = 30.0;
  double blur_speed_ = 1.0;
  /*! whether the ray traced view blurs, with its images made */
  bool WantsMotionBlur() const;
  bool blur_active_ = false;
  /*! the sub-frames of the image being rendered (RenderOffscreen), each
   * blurred over its share of the exposure */
  int blur_subframes_ = 1;
  /*! this sub-frame and how many are averaged (0: none) */
  int film_sample_ = 0;
  int film_samples_ = 0;
  /*! the samples of the image RenderOffscreen is making, 0 otherwise */
  int offscreen_samples_ = 0;
  /*! the fewest samples a pixel averages for the liquid's dispersion,
   * which follows one wavelength per sample: fewer show it as speckles of
   * the three colours, as in the window, which draws one sample a frame
   * while anything moves */
  static constexpr int kDispersionSamples = 16;
  /*! the bodies' poses at the opening and closing of the shutter, about
   * the time of poses_, again when the poses or the exposure change */
  std::vector<ksl_SE3f_t> blur_open_bodies_;
  std::vector<ksl_SE3f_t> blur_close_bodies_;
  bool blur_bodies_dirty_ = true;
  bool blur_records_dirty_ = true;
  void UpdateBlurPoses();
  /*! the instances' motions over the shutter, those that may move */
  void UploadBlurInstances(QRhiResourceUpdateBatch* batch);
  /*! the camera's view projection and simulated time at the last frame of
   * another time, and its rate of change (per simulated second), measured
   * at blur_rate_view_projection_ */
  QMatrix4x4 blur_camera_view_projection_;
  double blur_camera_time_ = 0.0;
  bool blur_camera_set_ = false;
  QMatrix4x4 blur_camera_rate_;
  QMatrix4x4 blur_rate_view_projection_;
  int blur_tile_ = 16;       /*!< ray traced pixels a side */
  unsigned blur_frame_ = 0;  /*!< the noise's pattern */
  std::unique_ptr<QRhiBuffer> blur_ubo_;
  /*! BlurInstance of blur_motion.comp, each instance's */
  std::unique_ptr<QRhiBuffer> rt_blur_buffer_;
  std::unique_ptr<QRhiTexture> blur_velocity_;  /*!< ray traced size */
  /*! the motion of each pixel's body as a whole, ray traced size */
  std::unique_ptr<QRhiTexture> blur_outline_;
  std::unique_ptr<QRhiTexture> blur_tiles_;     /*!< a texel a tile */
  std::unique_ptr<QRhiTexture> blur_neighbors_; /*!< a texel a tile */
  std::unique_ptr<QRhiTexture> film_accumulation_; /*!< output size */
  std::unique_ptr<QRhiTexture> film_output_;       /*!< output size */
  std::unique_ptr<QRhiShaderResourceBindings> blur_motion_bindings_[2];
  std::unique_ptr<QRhiShaderResourceBindings> blur_tile_bindings_;
  std::unique_ptr<QRhiShaderResourceBindings> blur_neighbor_bindings_;
  std::unique_ptr<QRhiShaderResourceBindings> film_bindings_;
  std::unique_ptr<QRhiComputePipeline> blur_motion_pipeline_;
  std::unique_ptr<QRhiComputePipeline> blur_tile_pipeline_;
  std::unique_ptr<QRhiComputePipeline> blur_neighbor_pipeline_;
  std::unique_ptr<QRhiComputePipeline> film_pipeline_;
  bool film_input_linear_ = false;
};

} // namespace gui
} // namespace shift

#endif
