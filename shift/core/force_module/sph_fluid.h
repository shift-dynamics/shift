#ifndef SHIFT_CORE_FORCE_MODULE_SPH_FLUID_H_
#define SHIFT_CORE_FORCE_MODULE_SPH_FLUID_H_

#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "ksl/vec3.h"
#include "shift/core/force_module/base.h"
#include "shift/core/parameter/array.h"
#include "shift/core/sph/sph.h"
#include "shift/core/sph/still_waves.h"

namespace shift {
namespace core {
namespace gpu {
class Device;
}
namespace body {
class Base;
}
namespace collision_geometry {
class Base;
}
namespace terrain {
class Base;
class Scm;
}
namespace force_module {

/*! \brief a liquid of an SPH fluid, see SphFluid */
class SphFluidMaterial : public parameter::List {
public:
  SphFluidMaterial() {
    DeclareParameters();
  }
  virtual ~SphFluidMaterial() {}

  static const std::string get_array_key() {
    return "materials";
  }

  std::string name;
  double density = 1000.0;
  double viscosity = 0.0;
  double density_diffusion = 0.1;
  /*! of red, green and blue light (1/m), for drawing; empty (the
   * default) for pure water's */
  std::vector<double> absorption;

protected:
  virtual void DeclareParameters() override;
};

/*! \brief a box of liquid, see SphFluid */
class SphFluidFill : public parameter::List {
public:
  SphFluidFill() {
    DeclareParameters();
  }
  virtual ~SphFluidFill() {}

  static const std::string get_array_key() {
    return "fill";
  }

  std::string material;
  ksl_vec3_t min = {{0.0, 0.0, 0.0}};
  ksl_vec3_t max = {{0.0, 0.0, 0.0}};

protected:
  virtual void DeclareParameters() override;
};

/*! \brief a body that holds or meets the liquid, see SphFluid */
class SphFluidBody : public parameter::List {
public:
  SphFluidBody() {
    DeclareParameters();
  }
  virtual ~SphFluidBody() {}

  static const std::string get_array_key() {
    return "bodies";
  }

  std::string body;
  std::vector<std::string> geometry;

protected:
  virtual void DeclareParameters() override;
};

/*! \brief a terrain that bounds the liquid, see SphFluid */
class SphFluidTerrain : public parameter::List {
public:
  SphFluidTerrain() {
    DeclareParameters();
  }
  virtual ~SphFluidTerrain() {}

  static const std::string get_array_key() {
    return "terrain";
  }

  std::string terrain;
  std::vector<double> x;
  std::vector<double> y;
  double top = NAN;
  bool walls = false;
  double absorbing = 0.0;
  double soil_tracking_time = 0.0;

protected:
  virtual void DeclareParameters() override;
};

/*! \brief the still water a viewer draws around the liquid, see SphFluid */
class SphFluidStillWater : public parameter::List {
public:
  SphFluidStillWater() {
    DeclareParameters();
  }
  virtual ~SphFluidStillWater() {}

  double level = 0.0;
  std::vector<double> x;
  std::vector<double> y;
  /*! the waves of the liquid's surface carried out across it */
  shift::core::sph::StillWaves waves;

protected:
  virtual void DeclareParameters() override;
};

/*!
@brief a liquid as SPH particles (sph::Solver), in containers and around
bodies that move

The liquid is weakly compressible, with Tait's equation of state, its
viscosity and delta-SPH's diffusion of the density (sph::Material). Each fill
places particles on a lattice of spacing, at the centres of its cells, in a
box of the inertial frame, at rest and at the pressure of the liquid above
them (the hydrostatic pressure from the top of the fill, along gravity).

The bodies are markers (sph::AddBodyMarkers): layers spacings deep under the
surface of their collision geometry of the names in geometry. A tank is a body
of boxes, its walls and floor, the liquid filled inside them. The markers take
the pressure of the liquid around them, with gravity less their acceleration
(Adami et al. 2012), and push on the liquid as walls; the force of the liquid
on them is the load on the body.

Each of terrain bounds the liquid by a terrain's surface over a box x, y of
the inertial frame, such as the bed and banks of a river: fixed wall markers
under the surface (sph::AddSurfaceMarkers), and the particles of the fill
under it left out (sph::RemoveUnderSurface), once the terrains have
connected (Bound). Where an SCM terrain (terrain::Scm, such as a region of
the terrain) lies in the box, the markers follow its surface as bodies
deform it: after each accepted step, the columns of markers over the nodes
that changed (terrain::Scm::ChangedNodes) are placed under the surface
again, before the particles next move (sph::Solver::MoveMarkers), so that
the liquid flows into the ruts and over the rims, and none leaks under
them. The markers travel to their new places at a steady speed over the
substeps of the next step, that speed their velocity in the liquid's
equations (sph::Travel), rather than jumping there at rest: the liquid
then feels the soil move as it feels a body move. With
soil_tracking_time \f$\tau\f$ they close the distance \f$d\f$ to the
surface as a first order lag, \f$d (1 - e^{-\Delta t / \tau})\f$ of it
over a step \f$\Delta t\f$, and keep following it over the steps after;
with 0 (the default) they reach it in the step.
With walls, fixed markers around the sides of its box close the liquid in
it where the surface runs on past it (sph::AddWallMarkers), such as a
river's bed up and down stream of the stretch the liquid fills; with
absorbing, a zone of that width inside the sides of its box slows the
particles (sph::Absorbing, at the greatest rate \f$4 \sqrt{|g| / w}\f$ of
the width \f$w\f$), so that waves running into the walls fade there
instead of coming back. One terrain at most has an absorbing zone.

still_water is the water around the liquid, beyond the box of the first
terrain, as a viewer draws it: level at its z level (down), within x, y,
wherever the ground is under it. Nothing in the dynamics acts on it. Its
surface meets the liquid's across the absorbing zone, where the viewer
fades the liquid's waves to the level (the zone slows them there, too).

The particles move in substeps no longer than cfl smoothing_ratio spacing /
sound_speed; sound_speed must be given, about ten times the fastest flow
(for sloshing in a tank of depth d, some ten times \f$\sqrt{g d}\f$). After
each accepted step of the integrator (AcceptStep), the particles advance to
the time of the step in equal substeps, the bodies following their poses from
the step before by cubic Hermite interpolation (sph::Interpolate); the mean
force of the liquid over those substeps acts on each body over the next step,
as with the SPH soil (terrain::Sph) and DEM (Dem): the coupling is explicit,
the liquid's load a step behind the bodies.

The solver runs on the GPU (device "gpu", see Context::GetGpuDevice) or the
CPU ("cpu", single threaded, for a few thousand particles).

\code
{"type": "sph_fluid", "name": "water", "device": "gpu", "spacing": 0.005,
 "sound_speed": 20,
 "materials": [{"name": "water", "density": 1000, "viscosity": 0.001}],
 "fill": [{"material": "water", "min": [-0.25, -0.1, -0.1],
           "max": [0.25, 0.1, 0]}],
 "bodies": [{"body": "tank", "geometry": ["floor", "front", "back", "left",
                                          "right"]}]}
\endcode
*/
class SphFluid : public Base {
public:
  SphFluid()
    : Base() {
    DeclareParameters();
  }
  SphFluid(std::string name)
    : Base(name) {
    DeclareParameters();
  }
  virtual ~SphFluid() override;

  static std::unique_ptr<SphFluid> Create();

  static bool is_registered() {
    return registered_;
  }

  void Load() override;
  /*! \brief the terrains of terrain bound the liquid again at the next
   * Bound, from the fill */
  void Connect() override;
  void Service(const double* y, double* dy) override;
  void AcceptStep() override;
  /*! \brief the centre of mass of the liquid, read from the solver */
  void UpdateOutputs(double t, const double* y) override;
  /*! \brief start the liquid over from the fill at the next simulation
   * (Context::Simulate, which starts from time 0): the solver is made again
   * at the first accepted step, and the loads and impulses on the bodies
   * start from zero */
  void Restart();
  /*!
  \brief the liquid as it is: whether it started, the times, the loads and
  impulses on the bodies, the columns of markers under the SCM terrains as
  they follow the soil (their surfaces, which are pressed, the moves still
  pending), the terrains' markers, the levels of the height grids and the
  nodes pending, the outputs, and the solver's particles, markers and state
  (sph::CheckpointState, sph::Solver::Checkpoint)

  Loading bounds the liquid by the terrains again (Bound), which leaves out
  the same particles of the fill and lays the same columns as at the start
  of the run: the force modules load before the terrains, whose surfaces
  are then as the model made them. It checks that the columns have the
  markers of the checkpoint's, and makes the solver again from the
  particles and markers loaded, with the table count of the checkpoint, so
  that the run continues as it would have, bit for bit.
  */
  void Checkpoint(shift::core::checkpoint::Archive& archive) override;

  /*! \brief the particles and markers now, read from the solver, or before
   * the first accepted step the particles the solver will start from (with
   * no markers); positions in the inertial frame */
  void GetParticles(shift::core::sph::State& state);
  /*! \brief the positions, ids and kinds of the particles and markers now
   * (as GetParticles, the other arrays not set), read from the solver once
   * after each change of the particles, however many read them, such as a
   * logger, a sensor and the outputs at the same step */
  const shift::core::sph::State& get_positions();
  /*! \brief the particles as the fill placed them, less those under the
   * terrains' surfaces */
  const shift::core::sph::State& get_initial_particles() {
    Bound();
    return initial_state_;
  }
  /*! \brief the still water a viewer draws around the liquid, nullptr
   * if the model file gives none */
  const SphFluidStillWater* get_still_water() const;
  /*! \brief the box x0, x1, y0, y1 of the first terrain, which the still
   * water surrounds, and the width of its absorbing zone (m); false
   * without terrains */
  bool get_terrain_box(std::array<double, 4>& box, double& absorbing) const;
  /*! \brief the waves on the still water (still_water's waves), their
   * grid set up on the first call after the terrains have connected;
   * nullptr without still water, terrains or with the waves off */
  shift::core::sph::StillWaves* get_still_waves();

  /*! \brief the domain of the liquid: x0, x1, y0, y1 and the deepest z
   * (z down), the box of the terrains' fixed markers (under their surfaces
   * and on their walls) a spacing beyond them, widened to the terrains'
   * boxes (x, y), and deepened as the markers of SCM columns go down; no
   * bound above. Over a box's ground with no markers under it (above its
   * top) a particle stays in the domain: the terrain's surface holds it
   * (sph::Solver::SetHeightGrids). False without terrains */
  bool get_domain(std::array<float, 5>& domain) {
    Bound();
    domain = domain_;
    return has_domain_;
  }
  /*! \brief whether a point is out of a domain (get_domain) */
  static bool IsOutOfDomain(const std::array<float, 5>& domain, float x,
                            float y, float z) {
    return !(x >= domain[0] && x <= domain[1] && y >= domain[2] &&
             y <= domain[3] && z <= domain[4]);
  }
  /*! \brief the share of the distance to the soil's surface that the
   * markers under it close over a step of duration, with the
   * soil_tracking_time tau: \f$1 - e^{-\Delta t / \tau}\f$, all of it (1)
   * with no tau or no duration */
  static double TrackingShare(double duration, double tau);
  /*! \brief the particles out of the domain (get_domain) when their
   * positions were last read (get_positions, as at each output): through
   * the markers under a terrain or off its sides, they fall without end and
   * are lost to the liquid, with a warning the first time. They stay in the
   * solver, and in the log, which keeps its number of particles; they are
   * left out of the liquid's centre (center_x, ...) and a viewer leaves
   * them out of the liquid it draws */
  size_t get_lost_particles() const {
    return lost_particles_;
  }
  /*! \brief the particles below the surface of a terrain's height grid
   * (sph::Sweep), at the last reading of the positions: 0, unless the
   * sweep failed; a check */
  size_t get_particles_below_terrain() const {
    return particles_below_;
  }

  /*! \brief the fixed markers under the terrains' surfaces */
  const std::vector<std::array<float, 3>>& get_terrain_markers() {
    Bound();
    return terrain_markers_;
  }
  /*! \brief the absorption of each liquid of materials (1/m, red, green
   * and blue), empty for pure water's */
  const std::vector<std::vector<double>>& get_absorption() const {
    return absorption_;
  }
  /*! \brief the number of particles of the liquid */
  size_t get_particle_count() {
    Bound();
    return initial_state_.size();
  }
  /*! \brief the settings of the solver */
  const shift::core::sph::Settings& get_settings() const {
    return settings_;
  }
  /*! \brief the liquids, in the order of materials */
  const std::vector<shift::core::sph::Material>& get_materials() const {
    return materials_;
  }
  /*! \brief the substep (s) */
  double get_step() const {
    return step_;
  }
  /*! \brief the time the particles have reached */
  double get_time() const {
    return time_;
  }
  /*! \brief the load of the liquid on body b of bodies over the last
   * accepted step (through the filter of load_time_constant), in the
   * inertial frame about its origin; zero before */
  const ksl_coscrew_t& get_body_load(size_t b) const {
    return body_loads_[b];
  }
  /*! \brief the impulse of the liquid on body b since the first step, in
   * the inertial frame about its origin (N s, N m s) */
  const ksl_coscrew_t& get_body_impulse(size_t b) const {
    return body_impulses_[b];
  }
  /*! \brief the number of markers of body b, from the first step */
  size_t get_body_marker_count(size_t b) const {
    return b + 1 < body_offsets_.size()
             ? body_offsets_[b + 1] - body_offsets_[b]
             : 0;
  }

protected:
  virtual void DeclareParameters() override;

private:
  /*! \brief the poses of the bodies now, in the inertial frame */
  void BodyPoses(std::vector<shift::core::sph::BodyPose>& poses);
  /*! \brief the solver, with the bodies' markers, at the first accepted
   * step */
  void Start();
  /*! \brief solver_ on the device, from state, its grid sized for
   * table_count particles and markers (0: those of state) */
  void MakeSolver(const shift::core::sph::State& state, size_t table_count);
  /*! \brief the terrains of terrain: the fill under their surfaces left
   * out, and their markers; once after Connect, when the terrains have
   * connected (Context::Connect connects them after the force modules), at
   * the first step or the first request for the particles */
  void Bound();
  /* domain_ (x and y) widened to the terrains' boxes */
  void WidenToBoxes();
  /*! \brief the bodies' loads from the impulses over duration */
  void UpdateBodyLoads(double duration);
  /*! \brief the columns over the nodes of the SCM terrains that changed in
   * the last accepted step, and those a body began or stopped pressing
   * (UpdatePressed), added to those pending */
  void FindChangedColumns();
  struct SurfaceColumns;
  /*! \brief the columns of columns whose centres lie within reach of the
   * inertial x, y of a point: i0 to i1 along x and j0 to j1 along y, empty
   * (i0 > i1 or j0 > j1) if none */
  static void ColumnsNear(const SurfaceColumns& columns, double spacing,
                          double x, double y, double reach, long& i0,
                          long& i1, long& j0, long& j1);
  /*! \brief mark the columns of columns_[c] over the nodes bodies are on
   * now (terrain::Scm::ContactNodes) as pressed, those they left not, and
   * add those that changed to the pending columns */
  void UpdatePressed(size_t c);
  /*! \brief move the markers of the pending columns toward their places
   * under the surface, in terrain_markers_ and, if started, in the solver,
   * over the duration of the step to come (0: at once); all columns, at
   * once, if all. The columns still short of their places after it stay
   * pending */
  void MoveColumns(bool all, double duration);
  /*! \brief the waves on the still water to the time t of an accepted
   * step, driven by the liquid's surface now (sph_fluid_waves.cc) */
  void AdvanceWaves(double t);

  /*! \brief the columns of markers of a terrain of terrain over which SCM
   * terrains lie (sph::AddSurfaceMarkers' columns), whose markers follow
   * their surface */
  struct SurfaceColumns {
    const shift::core::terrain::Base* terrain = nullptr;
    std::array<double, 2> x = {0.0, 0.0}, y = {0.0, 0.0};
    long nx = 0, ny = 0;
    std::vector<uint32_t> first; //!< each column's first marker, j nx + i
    std::vector<uint32_t> count; //!< and its number of markers
    /*! the surface its markers lie under, which follows the terrain's
     * with soil_tracking_time */
    std::vector<float> z;
    /*! whether a body presses the column, whose top marker is then at the
     * surface, not half a spacing under it (UpdatePressed) */
    std::vector<uint8_t> pressed;
    /*! how far the column's markers lie above their place under a free
     * surface: half a spacing while pressed when last moved, else 0 */
    std::vector<float> lift;
    std::vector<size_t> pressed_list; //!< the columns pressed
    std::vector<uint8_t> marks;       //!< scratch of UpdatePressed, all 0
    std::vector<const shift::core::terrain::Scm*> scms;
    std::vector<long> revisions; //!< of the scms, as last followed
    double tracking_time = 0.0; //!< soil_tracking_time of its terrain
    /*! the index of its terrain's height grid in height_grids_ */
    size_t height_grid = 0;
  };
  /*! \brief the level of the surface of terrain at the inertial x, y, z
   * down; a far level where it has none */
  static float SurfaceLevel(const shift::core::terrain::Base& terrain,
                            double x, double y);
  /*! \brief the levels of the pending nodes of the height grids, as the
   * terrains have them now, to the solver: those that changed move to
   * them over the step from last_time_ to t */
  void MoveHeights(double t);

  std::string device_ = "gpu";
  double spacing_ = 0.01;
  double smoothing_ratio_ = 1.3;
  double artificial_viscosity_ = 0.0;
  double spray_viscosity_ = 0.0;  //!< sph::Settings::spray_viscosity
  double spray_kernel_sum_ = 0.0; //!< sph::Settings::spray_kernel_sum
  double cfl_ = 0.25;
  double load_time_constant_ = 0.0;
  double sound_speed_ = 0.0;
  int marker_layers_ = 3;
  parameter::Array<SphFluidMaterial> materials_parameter_;
  parameter::Array<SphFluidFill> fill_parameter_;
  parameter::Array<SphFluidBody> bodies_parameter_;
  parameter::Array<SphFluidTerrain> terrain_parameter_;
  SphFluidStillWater still_water_;

  shift::core::sph::Settings settings_;
  std::vector<shift::core::sph::Material> materials_;
  shift::core::sph::State initial_state_; //!< as the fill placed them
  /*! the fill, before the terrains left out the particles under them */
  shift::core::sph::State fill_state_;
  std::vector<std::array<float, 3>> terrain_markers_;
  std::array<float, 5> domain_ = {0.f, 0.f, 0.f, 0.f, 0.f}; //!< get_domain
  bool has_domain_ = false;
  size_t lost_particles_ = 0; //!< get_lost_particles
  size_t particles_below_ = 0; //!< get_particles_below_terrain
  double below_output_ = 0.0;
  /* the height grids of the terrains (sph::HeightGrid), one per terrain
  entry, the terrain of each, the levels of their nodes as last sent, and
  the nodes whose levels may have changed since */
  std::vector<shift::core::sph::HeightGrid> height_grids_;
  std::vector<const shift::core::terrain::Base*> height_terrains_;
  std::vector<float> height_levels_;
  std::vector<uint32_t> height_pending_;
  /*! the walls of the terrain entries with walls (sph::WallStop) */
  std::vector<shift::core::sph::WallBox> walls_;
  std::vector<uint8_t> height_flags_;
  double lost_output_ = 0.0; //!< the output of get_lost_particles
  std::vector<SurfaceColumns> columns_;
  /*! the columns waiting to be moved: (index in columns_, column) */
  std::vector<std::array<size_t, 2>> pending_columns_;
  std::vector<uint8_t> pending_flags_; //!< per column of each, pending
  std::vector<size_t> pending_offsets_; //!< of each in pending_flags_
  bool bounded_ = false; //!< whether Bound has run since Connect
  bool waves_set_up_ = false; //!< the still water's waves, since Connect
  std::vector<std::vector<double>> absorption_;
  /* the device outlives the solver on it, which is destroyed first */
  std::shared_ptr<shift::core::gpu::Device> device_ptr_;
  std::unique_ptr<shift::core::sph::Solver> solver_;
  shift::core::sph::State positions_; //!< get_positions, when read
  bool positions_read_ = false;       //!< whether positions_ is now
  double step_ = 0.0;      //!< the stable substep
  /* the substeps since the start or the restart, the time they took and the
  shortest, logged at the end of the run */
  long substeps_ = 0;
  double substep_time_ = 0.0;
  double shortest_substep_ = std::numeric_limits<double>::infinity();
  double time_ = 0.0;      //!< reached by the particles
  double last_time_ = 0.0; //!< of the last accepted step
  bool started_ = false;
  double center_x_ = 0.0, center_y_ = 0.0, center_z_ = 0.0; //!< outputs

  std::vector<body::Base*> bodies_;
  std::vector<std::vector<collision_geometry::Base*>> body_geometry_;
  std::vector<uint32_t> body_offsets_;
  std::vector<int> load_indices_;
  std::vector<ksl_coscrew_t> body_loads_;
  std::vector<ksl_coscrew_t> body_impulses_;
  std::vector<shift::core::sph::BodyPose> last_poses_;

  static bool registered_;
};

} // namespace force_module
} // namespace core
} // namespace shift

#endif
