#ifndef SHIFT_GUI_SIMULATION_H_
#define SHIFT_GUI_SIMULATION_H_

#include "shift/core/dem/dem.h"
#include "shift/core/force_module/vegetation_shape.h"
#include "shift/core/parameter/include.h"
#include "shift/core/topology.h"
#include "shift/gui/dust.h"
#include "shift/gui/tire_marks.h"
#include "shift/gui/flames.h"
#include "shift/gui/scene.h"
#include "shift/gui/sound_tracks.h"
#include "shift/gui/tire_conform.h"

#include <QFloat16>

#include <json/json.h>

#include <array>
#include <condition_variable>
#include <map>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <tuple>
#include <thread>
#include <vector>

namespace H5 {
class H5File;
}

namespace shift {
namespace core {
class Context;
namespace body {
class Base;
class Ancf;
class Flex;
}
namespace force_module {
class Dem;
class SphFluid;
class Vegetation;
}
namespace logger {
class Base;
}
namespace light {
class Base;
}
namespace overlay {
class Readout;
}
namespace sensor {
class EngineSound;
class Wetness;
}
namespace force_module {
namespace tire {
class Base;
}
}
namespace terrain {
class Base;
class Scm;
class Sph;
} // namespace terrain
} // namespace core

namespace gui {

/*!
@brief One shift::core::Context shared by simulation, playback and jogging

Follows the conventions of the original OpenGL workspace:
- Run integrates the equations of motion from the configuration currently
  shown, recording the state at every output time step (knot points).
  Integration runs on a worker thread so the computed portion can be
  played back while the rest is still being computed.
- Playback evaluates poses at an arbitrary time by interpolating linearly
  between knot points. It uses a separate DHVA buffer, so it never touches
  the context state while the worker is integrating.
- A deformable terrain (shift::core::terrain::Scm) is drawn from the levels
  of its nodes. At each knot point only the nodes whose levels changed are
  recorded (Scm::get_output_changes), as their levels before and after;
  playback moves the levels shown forward or back through these and
  interpolates those of the knot point after the time shown, and the
  viewport uploads only the rectangle of the terrain that changed
  (TakeTerrainUpdates). Run and AdoptShownState restart the terrain from the
  levels shown (Scm::SetLevels), Reset from the undisturbed surface. Where
  an SPH region overrides it, its surface is drawn at the region's floor.
- The particles of an SPH soil (shift::core::terrain::Sph) are recorded at
  each knot point, as half floats, and the knot point at or before the time
  shown is drawn (TakeParticleUpdates). They cannot be restarted from the
  time shown: Run continues the soil from where it was last computed, and
  Reset refills it (Sph::Restart).
- The particles of a DEM (shift::core::force_module::Dem) are recorded at
  each knot point, their positions, orientations and velocities, 64 bytes
  a particle; playback interpolates them linearly (their orientations
  normalized) and draws each particle as an instance of the mesh of its shape
  (Scene::dem_particle_count). Run and AdoptShownState restart the particles
  from those shown (Dem::SetParticles), without the history of their contacts,
  Reset from the particles as the model placed them. An HDF5 log holds the
  particles of each row (/dem, see logger::HDF5), which become those of its
  knot points; in a log without them, the particles are shown as the model
  placed them.
- The readouts of the overlay (shift::core::overlay::Readout) are recorded
  at each knot point, the values of their sources, and shown as their text
  (Poses::overlay) at the time shown, at their sample times
  (shift::core::overlay::Base::SampleTime), interpolated linearly or held.
  An HDF5 log gives the outputs it recorded (/<kind>/<component>/<output>);
  a readout of one it did not record shows an em dash.
- The workspace jogs joints by editing q in the context directly. That is
  only possible while no simulation is being computed; AdoptShownState
  first moves the context to the configuration shown and discards the
  recorded results.
*/
class Simulation {
public:
  Simulation() = default;
  ~Simulation();

  Simulation(const Simulation&) = delete;
  Simulation& operator=(const Simulation&) = delete;

  /*! \brief load a model JSON or YAML file, or an HDF5 log
   * (logger::HDF5) to play back; throws on failure. A log holds its model
   * and the files it read, which are taken out to a temporary directory
   * (removed with the next Load); the model is loaded without its loggers,
   * so that a Run from the log writes no files, and the rows of the log
   * become the knot points, as if they had just been computed. */
  void Load(const std::string& filename);

  /*! \brief load the model again from model, its JSON as edited (see
   * Context::get_model_json), discarding the results; its files are found
   * as they were for the model loaded last. Throws on failure, leaving no
   * model loaded. */
  void Reload(const Json::Value& model);

  /*! \brief told what is being done while Load or Reload runs, by the
   * model's context (Context::set_load_observer, of the same type) and
   * while the scene is made from it; it may throw to stop the load, which
   * they pass on, leaving no model loaded. Called on the thread that
   * loads. */
  using LoadObserver =
    std::function<void(const std::string& stage, int done, int total)>;
  void set_load_observer(LoadObserver observer) {
    load_observer_ = std::move(observer);
  }

  bool is_loaded() const {
    return context_ != nullptr;
  }

  const std::string& get_filename() const {
    return filename_;
  }

  /*! \brief whether what is loaded is a log (an HDF5 file), not a model */
  bool is_log() const {
    return !log_path_.empty();
  }

  /*! \brief of a log: the model file it was written from, where edits to
   * its model are saved (the path the log gives, or the name it gives beside
   * the log); empty for a model, or if that file is not there */
  const std::string& get_log_model_file() const {
    return log_model_file_;
  }

  shift::core::Context* get_context() {
    return context_.get();
  }

  /*! \brief the sounds of the run, from its sound sensors */
  SoundTracks& get_sound_tracks() {
    return sound_tracks_;
  }

  const Scene& get_scene() const {
    return scene_;
  }
  /*! \brief the index in get_scene().terrains of the surface drawn for a
   * terrain of the model, -1 if it has none (an SPH soil) */
  int get_terrain_index(const shift::core::terrain::Base* terrain) const {
    const auto found = terrain_indices_.find(terrain);
    return found == terrain_indices_.end() ? -1 : found->second;
  }
  /*! \brief the index in get_scene().particles of the particles drawn for
   * an SPH soil of the model, -1 if it is not one */
  int get_particles_index(const shift::core::terrain::Base* terrain) const {
    const auto found = particles_indices_.find(terrain);
    return found == particles_indices_.end() ? -1 : found->second;
  }

  const std::vector<shift::core::body::Base*>& get_bodies() const {
    return bodies_;
  }

  // ---------------------------------------------------------------- run

  /*! \brief integrate from the configuration currently shown */
  void Run();

  /*! \brief stop computing, keeping the results computed so far */
  void Stop();

  /*! \brief stop, discard results and return to the initial conditions
   * loaded from the model file */
  void Reset();

  bool is_computing();
  bool has_results();
  double get_computed_time();
  double get_end_time() const;
  double get_time_step() const;
  void set_end_time(double time_span);
  void set_time_step(double time_step);
  std::string get_integrator_type() const;

  /*! \brief error message of the last run, empty if it succeeded */
  std::string get_error();

  /*! \brief simulated time over wall-clock time of the current run */
  double get_real_time_factor();

  // ------------------------------------------------------------- resume

  /*! \brief whether the results shown are those of an HDF5 log loaded
   * (Load) whose run stopped before the end of its time span and that
   * holds a complete checkpoint, so that Resume continues it; false while
   * computing, and once a Run, Reset or jog has replaced the results */
  bool is_resumable();
  /*! \brief the time of the last complete checkpoint of the log loaded,
   * from which Resume continues; NaN if it has none */
  double get_resume_time();
  /*! \brief why the run of the log loaded cannot be continued, empty if it
   * can (or if it is not resumable at all): the log is read-only, another
   * program has it open (a shift-cli still writing it), or its checkpoints
   * are of a format this shift does not read */
  std::string ResumeRefusal();
  /*! \brief continue the run of the log loaded from its last complete
   * checkpoint, as shift-cli --restart does (Context::set_restart): its
   * HDF5 logger is started again (Context::StartLogger), which drops the
   * rows and checkpoints of the log after the checkpoint, and the run
   * appends to the log in place. The knot points read from the log stay
   * shown until the run passes the last of them; the run computes the
   * dropped rows again, and a knot point it computes differently from the
   * log is reported once (SHIFT_WARNING). Returns false, with the reason in
   * error, if it cannot be continued (ResumeRefusal). */
  bool Resume(std::string& error);

  // ----------------------------------------------------------- playback

  /*! \brief show the recorded state at time t (clamped to the computed
   * range) */
  void ShowTime(double t);

  double get_shown_time() const {
    return shown_time_;
  }

  /*! \brief the poses of the bodies (Poses::bodies, without the particles) at
   * time t, interpolated between the knot points as ShowTime does, without
   * changing what is shown; t is clamped to the computed range and returned
   * in time. False without recorded results. The motion blur of the
   * viewport takes the poses at the opening and the closing of the
   * shutter from it (Viewport::set_motion_blur) */
  bool BodyPosesAt(double t, std::vector<ksl_SE3f_t>& bodies, double& time);

  /*! \brief the dust (see Dust) that the tires and the bodies on
   * deformable terrain raised, as it is at time \p t */
  void DustAt(double t, std::vector<DustParcel>& parcels);
  /*! \brief the tires' marks packed for ground.glsl (TireMarks::Pack) if
   * they changed since \p version, which is then theirs; false if not */
  bool TakeMarks(uint64_t& version, uint32_t first,
                 std::vector<uint32_t>& words, float grid[3],
                 int32_t info[4]);
  /*! \brief the closed bodies of vehicles, which the dust does not enter,
   * in the poses \p bodies (Poses::bodies) */
  void DustShellsAt(const std::vector<ksl_SE3f_t>& bodies,
                    std::vector<std::pair<DustShell, ksl_SE3f_t>>& shells);
  /*! \brief the flames at the tailpipes at time \p t, of the engines whose
   * sound the model has (sensor::EngineSound), in the poses \p bodies */
  void FlamesAt(double t, const std::vector<ksl_SE3f_t>& bodies,
                std::vector<Flame>& flames);

  // ------------------------------------------------------- editing q

  /*! \brief prepare the context for editing q directly (jogging): copy the
   * configuration shown at the playback time into the context and discard
   * the recorded results. Returns false while a simulation is computing. */
  bool AdoptShownState();

  /*! \brief generalized coordinate q[q_index] of the configuration shown */
  double get_shown_q(int q_index);

  /*! \brief update the shown poses from the context's own DHVA, after q was
   * edited */
  void ShowContextState();

  // -------------------------------------------------------------- poses

  /*! \brief copy the shown poses if they changed since the previous call */
  bool TakePoses(Poses& poses);

  /*! \brief the rectangles of the terrains that changed since the previous
   * call; Scene::terrains already holds them, for a viewport that uploads
   * the whole scene again */
  void TakeTerrainUpdates(std::vector<TerrainUpdate>& updates);
  /*! \brief the states of the cells of the wetness sensors' grids shown
   * (Scene::wet_grids), soak and the drying time at which each was last
   * wet, two floats a cell, if they changed since the previous call (or
   * all is true); and, always, the drying clock of each grid's body at the
   * time shown. Returns whether cells was filled */
  bool TakeWetnessUpdate(std::vector<float>& cells,
                         std::vector<float>& clocks, bool all = false);

  /*! \brief true if a terrain, the particles of an SPH soil or a deformable
   * mesh changed since TakeTerrainUpdates, TakeParticleUpdates or
   * TakeFlexUpdates */
  bool HasShownUpdates();

  /*! \brief the ray tracing hierarchies of the scene's meshes, built while
   * the model loaded (per mesh, a deformable terrain's tagged), handed
   * over once: empty after */
  std::vector<SceneMeshBvh> TakeMeshBvhs() {
    return std::move(mesh_bvhs_);
  }

  /*! \brief the particles of the SPH soils whose shown particles changed
   * since the previous call, or all */
  void TakeParticleUpdates(std::vector<ParticleUpdate>& updates,
                           bool all = false);
  /*! \brief draw the liquids played back from an HDF5 log that has their
   * fixed markers (marker_xy, ...) as their particles over the box x0, x1,
   * y0, y1 of the inertial frame, colored by where each is against the
   * markers under the soil of its column: free water pale and small,
   * between the top and the deepest marker orange, under the deepest red;
   * the particles that are ever under the deepest marker red and large
   * throughout, with a trail of where they were over the trail seconds
   * before; the fixed markers in the box as small grey points (the top one
   * of a column a body presses cyan), the grid of an SCM terrain in the box
   * as dotted lines and the centres of the columns on its surface yellow.
   * For a video of how water goes through the soil; with the view's SPH
   * soil surface off (particles drawn as spheres). Set before Load */
  static void set_liquid_leaks(const std::array<float, 4>& box, float trail);
  /*! \brief whether set_liquid_leaks was called, and its box */
  static bool has_liquid_leaks() {
    return leaks_;
  }
  static const std::array<float, 4>& get_liquid_leak_box() {
    return leak_box_;
  }
  /*! \brief an instance's tint of red, green and blue (0 to 255) and the
   * factor of its sphere's radius (to 1/32, below 4), as the bits of the w
   * of its centre (particle.vert) */
  static float PackTint(int red, int green, int blue, float scale);

  // ---------------------------------------------------- flexible bodies
  /*! \brief the flexible bodies built from a mesh, drawn by the surface of
   * their mesh: their indices in get_bodies() */
  std::vector<int> get_flex_bodies() const;
  /*! \brief whether flexible body body (an index in get_bodies()) is an
   * ANCF cable (body::Ancf), drawn as a tube and without modes */
  bool is_cable_body(int body) const;
  /*! \brief the factor the elastic deformation is drawn with (1: as
   * computed); the part of it that is a rigid motion of the body is drawn
   * as computed, see FlexView */
  void set_deformation_scale(double scale);
  /*! \brief the flexible bodies (by index into get_bodies) whose stress
   * is drawn (FlexUpdate::stress), and its range: from 0 (a signed
   * quantity's: -the largest magnitude) to the largest magnitude on each
   * body (automatic), or from low to high */
  void set_flex_stresses(std::vector<bool> bodies, bool automatic,
                         double low, double high);
  /*! \brief the quantity of the stress drawn (the von Mises stress by
   * default), and the safety factors drawn from the map's end
   * (safety_low, red in most maps) to its start (safety_high); a body
   * without a yield strength (body::Flex::get_yield_strength) has no
   * safety factor drawn */
  void set_flex_stress_quantity(FlexUpdate::Quantity quantity,
                                double safety_low, double safety_high);
  /*! \brief whether the greatest of the quantity over the states recorded
   * up to the time shown is drawn at each vertex, where it is greater than
   * now (FlexUpdate::peak) */
  void set_flex_stress_peak(bool peak);
  /*! \brief whether a flexible body has stresses to draw */
  bool has_flex_stresses(int body) const;
  double get_deformation_scale() const {
    return deformation_scale_;
  }
  /*! \brief whether layered shells (body::Ancf, element layered_shell) are
   * drawn as their elements are, bilinear between the nodes, rather than as
   * a smooth surface through the nodes (see ShellVertices) */
  void set_shell_facets(bool facets);
  bool get_shell_facets() const {
    return shell_facets_;
  }
  /*! \brief draw flexible body body (an index in get_bodies()) in a shape
   * instead of the state shown: elastic coordinate coordinate (kind 0) or
   * fixed-interface mode coordinate (kind 1, of
   * body::Flex::get_computed_shapes), scaled so that its largest nodal
   * displacement is amplitude (and not by the deformation scale);
   * ClearShapePreview draws the state shown again */
  void PreviewShape(int body, int kind, int coordinate, double amplitude);
  void ClearShapePreview();
  /*! \brief the vertices of the deformable meshes that changed since the
   * previous call, or all */
  void TakeFlexUpdates(std::vector<FlexUpdate>& updates, bool all = false);
  /*! \brief the vertices of the bendable meshes (SceneMesh::bendable) whose
   * plants' bends changed since the previous call, or all of them */
  void TakeBendUpdates(std::vector<BendUpdate>& updates, bool all = false);

private:
  /*! a flexible body built from a mesh, drawn as Scene::meshes[mesh]: a
   * vertex for each mesh node on each B-rep face it lies on */
  struct FlexView {
    const shift::core::body::Flex* flex = nullptr;
    int body = 0; /*!< in bodies_ */
    int mesh = 0;
    std::vector<int> vertex_point; /*!< the point of each vertex */
    /*! the body's other meshes, deformed with it (AddFlexVisuals) */
    std::vector<int> visual_meshes;
    std::vector<double> eta;       /*!< the elastic coordinates shown */
    /*! the rigid motion that fits each elastic coordinate's shape best
     * over the mesh's nodes (least squares, equal weights): a translation
     * and a rotation about the nodes' centroid; the deformation scale
     * magnifies only what is left of the shape, so that a body
     * whose reference frame is held at one attachment is not drawn swung
     * away from the others */
    ksl_vec3_t centroid = {};
    std::vector<ksl_vec3_t> rigid_translation;
    std::vector<ksl_vec3_t> rigid_rotation;
    bool changed = true;           /*!< since TakeFlexUpdates */
    /*! the states recorded up to the time shown, those of them the peak
     * drawn has folded in (FlexUpdate::peak), and the yield strength drawn
     * with */
    size_t peak_count = 0;
    size_t peak_sent = 0;
    double yield_strength = 0.0;
    /*! an ANCF cable's (AddCableViews), drawn as a tube of rings along its
     * elements: the cable, each ring's element and place along it, and
     * each vertex's ring and offset in the ring's section, radius (cos,
     * sin) in its axes n1, n2 (zero at the centre of an end cap). The
     * sections are carried along the deformed cable by the smallest
     * rotations from ring to ring, from the first, turned from its
     * undeformed axes by the smallest rotation to its tangent */
    const shift::core::body::Ancf* cable = nullptr;
    std::vector<unsigned int> ring_element;
    std::vector<double> ring_xi;
    ksl_vec3_t root_n1 = {}, root_n2 = {}, root_tangent = {};
    std::vector<unsigned int> vertex_ring;
    std::vector<double> vertex_cos, vertex_sin;
    std::vector<ksl_vec3_t> rest; /*!< the undeformed vertices */
    /*! an ANCF shell's (AddShellView): each vertex's element, its place
     * (xi, zeta) in it, and its side, -1 or 1 for the faces at -t/2 or t/2
     * along the normal */
    std::vector<unsigned int> vertex_element;
    std::vector<double> vertex_xi, vertex_zeta;
    std::vector<int> vertex_side;
    /*! of a bicubic layered shell, whose stress is drawn, the vertices of
     * each element (ShellStresses) */
    std::vector<std::vector<uint32_t>> element_vertices;
  };
  /*! \brief the views of the flexible bodies (in LoadModel) */
  void AddFlexViews();
  /*! \brief the views of the ANCF cables, after AddFlexViews */
  /*! \brief the meshes drawn on flexible bodies built from a mesh
   * (visuals: the body and Scene::meshes index of each), deformed with
   * them: SceneMesh::flex_visual */
  void AddFlexVisuals(const std::vector<std::pair<int, int>>& visuals);
  void AddCableViews();
  /*! \brief the view of an ANCF shell, body \p body: its two faces, at
   * half its thickness either side of its mid-surface, subdivided within
   * each element, the walls of its open edges, its elements' edges, and its
   * root, clamped and frame nodes as constrained points */
  void AddShellView(int body, const shift::core::body::Ancf* shell);
  /*! \brief the positions of a shell view's vertices for the elastic
   * coordinates \p eta. The thin shell's and the bicubic layered shell's
   * are their own bicubic surface. The bilinear layered shell's, bilinear
   * between its nodes, are drawn smooth unless
   * set_shell_facets: a C1 bicubic surface through the nodes (uniform
   * Catmull-Rom along x and around y, wrapping around a closed surface,
   * extended past an open edge by the parabola through its last three
   * nodes), its faces at +-t/2 along the
   * nodes' r_z interpolated alike (t the element's thickness); it passes
   * through the nodes and their faces' points exactly */
  std::vector<ksl_vec3_t> ShellVertices(const FlexView& view,
                                        const double* eta) const;
  /*! \brief the stress of each vertex of an ANCF shell's view at its
   * elastic coordinates \p eta, on the face of its side
   * (body::Ancf::LayeredFaceStresses), as SceneMesh::flex_direct_stress */
  std::vector<float> ShellStresses(const FlexView& view,
                                   const double* eta) const;
  /*! \brief whether and how the stress of \p view is drawn, in \p update */
  void SetFlexStress(const FlexView& view, FlexUpdate& update) const;
  /*! \brief the displacement of each vertex of a cable's tube for the
   * elastic coordinates shown (FlexUpdate coefficients, SceneMesh::
   * flex_direct); drawn as computed, not by the deformation scale, the
   * cable's deformation being large */
  void CableCoefficients(const FlexView& view, FlexUpdate& update) const;
  /*! \brief show the elastic coordinates of the state y (from q) */
  void ShowElastic(const double* y);
  /*! \brief the deformation of a view now (FlexUpdate): the elastic
   * coordinates shown, or the preview, as coefficients of the mesh's
   * shapes. The mesh's basis is the elastic coordinates' shapes, then the
   * fixed-interface modes computed (for the preview) */
  void FlexCoefficients(const FlexView& view, FlexUpdate& update) const;
  /*! \brief the states of a view not folded into its peak yet (update's
   * peak_samples), if its peak is drawn */
  void FlexPeakSamples(FlexView& view, FlexUpdate& update);
  /*! an SPH soil, or an SPH liquid, drawn as Scene::particles[particles] */
  struct SphView {
    shift::core::terrain::Sph* sph = nullptr;
    shift::core::force_module::SphFluid* fluid = nullptr; //!< or the liquid
    int particles = 0;
    /*! the particles' positions in their frame (Sph::get_particle_frame),
     * x, y, z each: at the start, and at each knot point (worker thread,
     * mutex_ held) */
    std::vector<qfloat16> initial;
    std::vector<std::vector<qfloat16>> knots;
    /*! of a liquid: the positions of the markers on the bodies that bound
     * it, x, y, z each, at the start and at each knot point, with which the
     * ray tracer's field of the liquid reaches the walls (ParticleUpdate::
     * boundary) */
    std::vector<qfloat16> initial_boundary;
    std::vector<std::vector<qfloat16>> knot_boundaries;
    /*! of a liquid played from a log: its fixed markers, of its walls and
     * terrains, x, y, z each, which come before those of knot_boundaries
     * at each of the first fixed_knots knot points, the log's rows; kept
     * once, as they do not move (a long log would otherwise hold a copy of
     * them for each of its rows). The knot points simulated after them
     * hold all their markers in knot_boundaries */
    std::vector<qfloat16> fixed_boundary;
    size_t fixed_knots = 0;
    /*! of a liquid with waves on its still water: their elevations at the
     * start and at each knot point (SnapshotWaves) */
    std::vector<qfloat16> initial_waves;
    std::vector<std::vector<qfloat16>> knot_waves;
    long shown = -1;      /*!< the knot shown, -1 for initial (GUI thread) */
    bool changed = true;  /*!< since TakeParticleUpdates */
    /*! of a liquid, from a log that has them: its fixed markers' x and y,
     * the changes of their z (index, z) and the first change of each row
     * of the log, and the row of each knot (set_liquid_leaks) */
    std::vector<float> marker_xy;
    std::vector<int32_t> marker_index;
    std::vector<float> marker_z;
    std::vector<int64_t> marker_row_start;
    std::vector<size_t> knot_rows;
    /*! the columns of the markers in the box: each marker's column (-1 out
     * of the box), the column of each lattice cell by key */
    std::vector<int32_t> marker_column;
    std::map<int64_t, int32_t> column_of_cell;
    size_t columns = 0;
    float origin[2] = {0.f, 0.f}; //!< the centre of column (0, 0)
    /*! the markers' z at scan_row, and the knots scanned for the particles
     * that go under the deepest marker (escapes, by particle) */
    std::vector<float> scan_z;
    long scan_row = -1;
    size_t scanned = 0;
    std::vector<uint8_t> escapes;
    std::vector<float> shown_z; //!< the markers' z at shown_row
    long shown_row = -1;
  };
  /*! \brief the z of the fixed markers of view at row of its log, from z at
   * row at (-1: none applied) */
  static void MarkersAtRow(const SphView& view, long row, std::vector<float>& z,
                           long& at);
  /*! \brief the top and the deepest marker of each column of view
   * (set_liquid_leaks) for the markers' z */
  static void ColumnBounds(const SphView& view, const std::vector<float>& z,
                           std::vector<float>& top, std::vector<float>& deep);
  /*! \brief the column of view under x, y, -1 for none */
  static int32_t ColumnAt(const SphView& view, float spacing, float x,
                          float y);
  /*! \brief the instances that set_liquid_leaks draws of view at its knot
   * shown, into centers (x, y, z, PackTint) */
  void LeakInstances(SphView& view, std::vector<float>& centers);
  static bool leaks_;
  static std::array<float, 4> leak_box_;
  static float leak_trail_;
  /*! \brief the particles' positions of an SPH soil now */
  static void Snapshot(const shift::core::terrain::Sph& sph,
                       std::vector<qfloat16>& positions);
  /*! \brief the particles' positions of an SPH soil or liquid now, in
   * the frame of the particles (the inertial frame for a liquid) */
  static void Snapshot(SphView& view, std::vector<qfloat16>& positions);
  /*! \brief and of a liquid, the positions of the markers on the bodies
   * that bound it now, in the inertial frame (none for an SPH soil) */
  static void Snapshot(SphView& view, std::vector<qfloat16>& positions,
                       std::vector<qfloat16>& boundary);
  /*! \brief and the elevations of the waves on the still water of a
   * liquid at time t (none without them) */
  static void SnapshotWaves(SphView& view, double t,
                            std::vector<qfloat16>& elevation);
  /*! \brief show knot (-1 for the start) of each SPH soil */
  void ShowParticles(long knot);

  /*! a deformable terrain drawn as Scene::terrains[terrain]: its control
   * points are the nodes of the grid with a ring of the undisturbed surface
   * around them, (nx + 2) by (ny + 2) */
  struct ScmView {
    shift::core::terrain::Scm* scm = nullptr;
    int terrain = 0;
    long nx = 0;
    long ny = 0;
    std::vector<float> undisturbed; /*!< z of the nodes, nx * ny */
    std::vector<float> worker;      /*!< levels recorded, worker thread */
    std::vector<float> base;        /*!< levels at base_delta_, GUI thread */
    std::vector<float> shown;       /*!< levels shown, GUI thread */
    /*! the control points changed since TakeTerrainUpdates, empty if
     * x_min > x_max */
    long x_min = 0, x_max = -1, y_min = 0, y_max = -1;
  };
  /*! the cells of a wetness sensor */
  struct WetView {
    shift::core::sensor::Wetness* sensor = nullptr;
    int first = 0;      /*!< its first cell in the scene's */
    int first_grid = 0; /*!< its first grid in Scene::wet_grids */
    std::vector<float> worker; /*!< soak, wet time: recorded, worker */
  };
  /*! a cell's state recorded at a knot point */
  struct WetDelta {
    int32_t cell; /*!< in the scene's */
    float before[2];
    float after[2];
  };
  /*! \brief the grids of the wetness sensors in the scene */
  void AddWetViews();
  /*! \brief the cells as at the end of knot k's changes, the clocks
   * between knots i0 and i1 at p (GUI thread, under the lock) */
  void ShowWetness(size_t k, size_t i0, size_t i1, double p);
  /*! \brief the changes and clocks of the wetness sensors at a knot point
   * (worker thread, under the lock); knot: a new one */
  void RecordWetness(bool knot);

  /*! a level recorded at a knot point */
  struct LevelDelta {
    int32_t view; /*!< in scm_views_ */
    int32_t index; /*!< node */
    float before;
    float after;
  };

  /*! the particles of a DEM, drawn as the poses (Poses::bodies) from first */
  struct DemView {
    shift::core::force_module::Dem* dem = nullptr;
    size_t first = 0;  /*!< pose of the first particle */
    size_t record = 0; /*!< its record in a knot point's (ParticleRecord) */
  };
  /*! the state of a particle recorded at a knot point */
  struct ParticleRecord {
    double position[3];
    float orientation[4]; /*!< scalar last */
    float velocity[3];
    float angular_velocity[3];
  };
  static_assert(sizeof(ParticleRecord) == 64, "64 bytes a particle");

  /*! \brief the meshes and instances of the particles of a DEM */
  void AddDemView(shift::core::force_module::Dem& dem,
                  TextureLoader& textures);
  /*! \brief the particles' poses (in poses_) from their states */
  /*! \brief the meshes and instances of the stones the tires throw
   * (Debris), if a ground's tires throw stones; after the DEM's */
  void AddDebris(TextureLoader& textures);
  /*! \brief the poses of the stones thrown at the time shown */
  void ShowDebris();
  size_t debris_first_ = 0; /*!< the first stone's pose */
  void ShowDemParticles(const DemView& view,
                        const shift::core::dem::State& state);
  /*! \brief the particles shown at knot points i0 and i1 and the fraction p
   * between them (mutex_ held) */
  void InterpolateParticles(size_t i0, size_t i1, double p);
  /*! \brief the state of the particles of a view shown, interpolated between
   * the knot points shown; false if none are recorded there */
  bool ShownDemParticles(const DemView& view, shift::core::dem::State& state);
  /*! \brief start the particles over from those shown, or as the model placed
   * them (reset) */
  void RestartParticles(bool reset);

  /*! \brief the view of a deformable terrain drawn as
   * Scene::terrains[index] */
  void AddScmView(shift::core::terrain::Scm& scm, int index);
  /*! \brief show level at node index of a view */
  void ShowLevel(ScmView& view, int32_t index, float level);
  /*! \brief restart the terrains and their records from the levels shown,
   * or from the undisturbed surface (reset) */
  void RestartTerrains(bool reset);
  /*! \brief show the levels at deltas_ position base plus the fraction p of
   * the deltas [partial_begin, partial_end) (GUI thread, mutex_ held) */
  void ShowLevels(size_t base, size_t partial_begin, size_t partial_end,
                  double p);

  /*! a tire that raises dust */
  struct DustTire {
    const shift::core::force_module::tire::Base* tire = nullptr;
    int load_index = -1; /*!< Context::GetBodyLoadIndex of its wheel */
    double load = 0.0;   /*!< N, its share of the weight of the model */
    /*! the tire's outputs normal_force, longitudinal_force and lateral_force
     * (the w frame), each null for a tire without them: those of the run */
    const double* forces[3] = {nullptr, nullptr, nullptr};
    /*! those outputs in the rows of a recording, empty if it has none */
    std::vector<double> recorded[3];
    /*! the water on its tread, the output \<wheel\>_tread_wetness of a
     * wetness sensor of its wheel (DustWheel::tread_water): of the run,
     * null without one, and its log path and rows in a recording */
    const double* tread_water = nullptr;
    std::string tread_water_path;
    std::vector<double> recorded_tread_water;
  };
  /*! a tire drawn conforming to the ground
   * (shift::core::force_module::tire::Conform): its own meshes, of its
   * wheel body, deformed by the CPU (SceneMesh::flex_direct) as the
   * tire's contact and outputs at the time shown say (TireConformVertices)
   */
  struct TireView {
    const shift::core::force_module::tire::Base* tire = nullptr;
    int body = 0;       /*!< in bodies_ */
    int load_index = -1; /*!< Context::GetBodyLoadIndex of its wheel */
    std::vector<int> meshes;
    std::vector<TireConformShape> shapes; /*!< of each of meshes */
    /*! the tire's outputs deflection, slip_angle, normal_force and
     * lateral_force: of the run (null for those it has not), and in the
     * rows of a recording (empty if it has none) */
    const double* outputs[4] = {nullptr, nullptr, nullptr, nullptr};
    std::vector<double> recorded[4];
    /*! a ring tire's: its tread nodes' displacements drawn
     * (TireNodeVertices), of the run or of the rows of a recording, 3 per
     * node each */
    bool ring = false;
    std::vector<float> recorded_nodes;
    std::vector<double> nodes;
    TireConformContact contact;
    bool changed = true; /*!< since TakeFlexUpdates */
  };
  /*! \brief the tire with a conform, or a ring tire, of wheel body body
   * that draws its mesh geometry geometry (Conform::geometry, or any if it
   * names none); null if none */
  const shift::core::force_module::tire::Base*
  ConformingTire(const shift::core::body::Base* body,
                 const std::string& geometry) const;
  /*! \brief the views of the conforming tires, of their meshes (tire, body
   * and Scene::meshes index of each), as LoadModel made them */
  void AddTireViews(
    const std::vector<std::tuple<const shift::core::force_module::tire::Base*,
                                 int, int>>& meshes);
  /*! \brief the conforming tires' contacts in the state y (q and dq) shown,
   * with the outputs of the rows i0 and i1 of a recording, p of the way
   * from i0 to i1, or with i0 negative those of the run */
  void ShowTires(const double* y, long i0, long i1, double p);
  /*! \brief the tires of the context, and no dust */
  void StartDust();
  /*! \brief the dust raised up to time \p t by the tires, in the state y (q
   * and dq), and by the levels changed, the deltas_ from \p first on, since
   * the time \p t0; on the thread that records the knot point, mutex_ held.
   * The forces of the tires are those of the run, or with a \p row of a
   * recording, those it recorded in the row */
  void RaiseDust(double t0, double t, const double* y, size_t first,
                 long row = -1);
  /*! \brief the closed bodies on wheels, as dust_shells_ */
  void FindDustShells();

  /*! \brief the engines that flame, each with its light in the scene */
  void AddFlames();
  /*! \brief the bangs the engines' sounds made in their last output;
   * mutex_ held */
  void RecordFlames();
  /*! \brief the sounds of a log's run, made again from the outputs it
   * recorded; after its states are read */
  void RecordLogSounds(H5::H5File& file, const std::vector<double>& times,
                       const std::vector<double>& states);

  /*! \brief the ground of the active terrains at a point: from the keys
   * of its surface material (silt, clay, bulk_density, loose_depth,
   * particle_diameter, moisture, color and texture); without a material, a
   * ground that raises no dust */
  DustGround GroundAt(const ksl_vec3_t& point) const;
  /*! \brief whether point is in a liquid: within two spacings of a
   * particle of an SPH liquid now, or under the level of its still water
   * (SphFluid's still_water), over the liquid's box too; the moisture of
   * the ground by it is its surface material's */
  bool InLiquid(const ksl_vec3_t& point) const;
  /*! \brief the ground's reflectance: the texture's mean (linear RGB)
   * times color, or color without a texture */
  void SetReflectance(const std::string& texture, const ksl_vec3_t& color,
                      DustGround& ground) const;

  struct StopRequested {};

  /*! \brief load the model file path, with Context::set_file_map; from
   * model if it is given, as if read from path; with origins, those of the
   * model when its includes were expanded, if given (Context::LoadJSON) */
  void LoadModel(const std::string& path,
                 std::map<std::string, std::string> file_map,
                 const Json::Value* model = nullptr,
                 const shift::core::parameter::Origins* origins = nullptr);
  /*! \brief load the model of an HDF5 log and its rows */
  void LoadLog(const std::string& filename);
  /*! \brief no model loaded: the context, the scene and the results
   * dropped */
  void Unload();
  /*! \brief tell the load observer, if any, what is being done */
  void ReportLoad(const std::string& stage, int done = 0, int total = 0) {
    if(load_observer_) {
      load_observer_(stage, done, total);
    }
  }
  LoadObserver load_observer_;
  std::vector<SceneMeshBvh> mesh_bvhs_; //!< see TakeMeshBvhs
  void RemoveLogDirectory();
  void JoinWorker();
  void Work();
  void Observe(double time, const std::vector<double>& y);
  /*! \brief the readouts of the overlay of the context, into readouts_ and
   * scene_.readouts */
  void AddReadouts();
  /*! \brief shown_overlay_ at time t from the knot points; mutex_ held */
  void ShowOverlay(double t);
  void ClearResults();
  /*! \brief poses of the bodies from the displacements in dhva */
  void UpdatePoses(const shift::core::topology::DHVA& dhva);
  void StoreInitialState();

  std::vector<FlexView> flex_views_;
  double deformation_scale_ = 1.0;
  bool shell_facets_ = false; /*!< see set_shell_facets */
  std::vector<bool> stress_bodies_; /*!< set_flex_stresses */
  bool stress_automatic_ = true;
  double stress_range_[2] = {0.0, 1.0};
  /*! set_flex_stress_quantity, set_flex_stress_peak */
  FlexUpdate::Quantity stress_quantity_ = FlexUpdate::Quantity::kVonMises;
  double safety_range_[2] = {1.0, 4.0};
  bool stress_peak_ = false;
  /* the shape previewed: view (-1 for none), kind, coordinate, amplitude */
  int preview_view_ = -1;
  int preview_kind_ = 0;
  int preview_coordinate_ = 0;
  double preview_amplitude_ = 0.0;
  std::string filename_;
  std::string log_directory_; /*!< files taken out of a log */
  /*! the log loaded, as an absolute path, empty for a model file */
  std::string log_path_;
  /*! the model file the log was written from (get_log_model_file) */
  std::string log_model_file_;
  /*! the entry of the log's model's loggers that wrote it, an hdf5 logger
   * with checkpoints, its logfile the log: the logger Resume starts; null
   * if the model has none */
  Json::Value log_logger_;
  /*! the time of the last complete checkpoint of the log (see
   * get_resume_time); NaN if none */
  double resume_time_ = std::numeric_limits<double>::quiet_NaN();
  /*! why the log's checkpoints cannot be read, if they cannot */
  std::string resume_problem_;
  /*! whether the results are those of the log (and its continuations) */
  bool log_results_ = false;
  /*! the logger of a run Resume continues, started and stopped by it */
  std::unique_ptr<shift::core::logger::Base> resume_logger_;
  /*! Resume: the last time of the knot points read from the log; the run
   * records knot points after it only, computing those before again */
  double replay_until_ = 0.0;
  bool replay_differed_ = false; /*!< reported once */
  double run_start_time_ = 0.0;  /*!< the simulated time a run started at */
  /*! \brief the end of a run Resume continued: its logger stopped and
   * destroyed, the restart cleared, and the time of the log's last
   * checkpoint found again; by the worker as it ends, or with it joined */
  void EndResume();
  /*! the path and file map of the model loaded last, even if it failed to
   * load, see Context::set_file_map */
  std::string model_path_;
  std::map<std::string, std::string> file_map_;
  std::unique_ptr<shift::core::Context> context_;
  std::vector<shift::core::body::Base*> bodies_;
  Scene scene_;
  std::vector<double> initial_state_; /*!< q and dq loaded from the file */
  size_t state_size_ = 0;             /*!< q count + dq count */

  // shared with the worker, guarded by mutex_
  std::thread worker_;
  std::mutex mutex_;
  SoundTracks sound_tracks_; //!< the sound sensors' output, by output time
  bool computing_ = false;
  bool stop_requested_ = false;
  std::string error_;
  std::vector<double> times_;  /*!< knot point times */
  std::vector<double> states_; /*!< knot point q and dq, state_size_ each */
  std::vector<LevelDelta> deltas_; /*!< levels changed, in order */
  /*! the first of deltas_ of each knot point, which lead to it from the
   * previous one */
  std::vector<size_t> knot_deltas_;
  /*! the particles at each knot point that has them, particle_records_ each */
  std::vector<ParticleRecord> particles_;
  size_t particle_records_ = 0; /*!< all the views' particles */
  /*! the intensity of each light of the scene at each knot point,
   * light_sources_.size() each */
  std::vector<float> light_values_;
  /*! the values of the sources of the readouts at each knot point,
   * overlay_value_count_ each */
  std::vector<double> overlay_values_;
  double wall_start_ = 0.0;
  double real_time_factor_ = 0.0;

  // GUI thread only
  shift::core::topology::DHVA playback_dhva_;
  std::vector<double> interpolated_;
  /*! BodyPosesAt's, apart from those of the time shown */
  shift::core::topology::DHVA other_dhva_;
  std::vector<double> other_state_;
  double shown_time_ = 0.0;
  Poses poses_;
  bool poses_changed_ = false;
  /*! the light of the model of each of the scene's lights */
  std::vector<const shift::core::light::Base*> light_sources_;
  std::vector<float> shown_lights_; /*!< their intensities at the time shown */
  /*! the readouts of the overlay of the model, those of Scene::readouts */
  std::vector<const shift::core::overlay::Readout*> readouts_;
  /*! the first of the values of each readout's sources in a knot point's
   * row of overlay_values_, which holds overlay_value_count_ */
  std::vector<size_t> readout_first_;
  size_t overlay_value_count_ = 0;
  std::vector<OverlayText> shown_overlay_; /*!< their text at the time shown */
  std::vector<ScmView> scm_views_;
  std::vector<DemView> dem_views_;
  shift::core::dem::State worker_particles_; /*!< worker thread */
  /*! the knot points of the particles shown and the fraction between them;
   * i0 > i1 if they are not those of a knot point (the context's) */
  size_t shown_i0_ = 1, shown_i1_ = 0;
  double shown_p_ = 0.0;
  std::vector<SphView> sph_views_;
  std::vector<WetView> wet_views_;
  std::vector<WetDelta> wet_deltas_;    /*!< cells changed, in order */
  std::vector<size_t> knot_wet_deltas_; /*!< first of each knot's */
  std::vector<float> wet_clocks_;       /*!< of each grid at each knot */
  size_t wet_base_ = 0;                 /*!< wet_deltas_ applied to shown */
  std::vector<float> wet_shown_;        /*!< soak, wet time (GUI thread) */
  std::vector<float> wet_clocks_shown_; /*!< of each grid (GUI thread) */
  bool wet_changed_ = true;

  /*! the members of the plants of a vegetation module, from first among
   * all of the modules' */
  struct BendModule {
    shift::core::force_module::Vegetation* vegetation = nullptr;
    int first = 0;
  };
  /*! an item of scenery whose plants bend, drawn as copies of the meshes of
   * its variant (SceneMesh::bendable) */
  struct BendItem {
    std::vector<int> members; /*!< among all of the modules' */
    /*! the members in the coordinates of the item's meshes */
    std::vector<shift::core::vegetation::Member> local;
    std::vector<int> meshes; /*!< in Scene::meshes */
    /*! of each mesh, the vertices within reach of a member */
    std::vector<std::vector<uint32_t>> moving;
    bool changed = true; /*!< since TakeBendUpdates */
  };
  /*! a member's bend recorded at a knot point */
  struct BendEntry {
    int32_t member; /*!< among all of the modules' */
    float bend[2];
  };
  /*! \brief the vegetation modules and the items of scenery whose members
   * may bend: those the log lists, when loading one (log_path_), else all
   * with members */
  void FindBendItems();
  /*! \brief copies of the meshes of the variants (variant_meshes, of each
   * variant of each scenery) of the items FindBendItems found, placed */
  void AddBendMeshes(
    const std::vector<std::vector<std::vector<int>>>& variant_meshes,
    std::vector<std::vector<int>>& mesh_bodies,
    std::vector<std::vector<SceneInstance>>& mesh_placements);
  /*! \brief the bends of the members at a knot point, from the modules
   * (worker thread, under the lock); knot: a new one */
  void RecordBends(bool knot);
  /*! \brief the bends shown between knots i0 and i1 at p (GUI thread) */
  void ShowBends(size_t i0, size_t i1, double p);
  std::vector<BendModule> bend_modules_;
  std::vector<BendItem> bend_items_;
  std::vector<int> member_item_;   /*!< each member's BendItem, -1 none */
  /*! the BendItem of each item of scenery, by scenery and item */
  std::map<std::pair<int, int>, int> bend_item_of_;
  std::vector<BendEntry> bend_entries_; /*!< of each knot in turn */
  std::vector<size_t> knot_bends_;      /*!< first of each knot's */
  std::vector<float> bend_shown_;       /*!< 2 a member (GUI thread) */
  Dust dust_; /*!< mutex_ */
  TireMarks marks_; /*!< mutex_ */
  std::vector<DustTire> dust_tires_;
  /*! the bodies that press on deformable terrain, and their load indices */
  std::vector<std::pair<shift::core::body::Base*, int>> dust_bodies_;
  shift::core::topology::DHVA dust_dhva_; /*!< RaiseDust's */
  std::vector<TireView> tire_views_;
  /*! the rows of the recording and the share between them that ShowTime
   * last showed, for ShowTires */
  size_t tire_i0_ = 0, tire_i1_ = 0;
  double tire_p_ = 0.0;
  shift::core::topology::DHVA tire_dhva_; /*!< ShowTires' */
  std::vector<DustShell> dust_shells_;
  /*! the mean (linear RGB) of each texture of the ground, by path; null
   * where it can't be read */
  mutable std::map<std::string, std::optional<ksl_vec3f_t>> texture_means_;
  mutable std::mutex texture_means_mutex_;
  /*! an engine whose bangs flame at its tailpipe */
  struct FlameEngine {
    const shift::core::sensor::EngineSound* sound = nullptr;
    int body_index = 0;
    ksl_vec3f_t pipe; /*!< in the body's coordinates */
    ksl_vec3f_t axis; /*!< the way the gas goes */
    int light = -1;   /*!< in Scene::lights */
  };
  std::vector<FlameEngine> flame_engines_;
  Flames flames_; /*!< mutex_ */
  /*! see get_terrain_index */
  std::map<const shift::core::terrain::Base*, int> terrain_indices_;
  /*! see get_particles_index */
  std::map<const shift::core::terrain::Base*, int> particles_indices_;
  size_t base_delta_ = 0;    /*!< deltas_ applied to ScmView::base */
  size_t partial_begin_ = 0; /*!< deltas_ shown in part */
  size_t partial_end_ = 0;
};

} // namespace gui
} // namespace shift

#endif
