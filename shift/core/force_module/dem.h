#ifndef SHIFT_FORCEMODULE_DEM_H_
#define SHIFT_FORCEMODULE_DEM_H_

#include <memory>
#include <string>
#include <vector>

#include "ksl/vec3.h"
#include "shift/core/dem/dem.h"
#include "shift/core/force_module/base.h"
#include "shift/core/parameter/array.h"

namespace shift {
namespace core {
namespace gpu {
class Device;
}
namespace body {
class Base;
}

namespace force_module {

/*! \brief a material of the particles and of the bodies they touch, see Dem */
class DemMaterial : public parameter::List {
public:
  DemMaterial() {
    DeclareParameters();
  }
  virtual ~DemMaterial() {}

  static const std::string get_array_key() {
    return "materials";
  }

  std::string name;
  double youngs_modulus = 0.0;
  double poisson_ratio = 0.3;
  double restitution = 0.5;
  double friction = 0.5;
  double rolling_resistance = 0.0;

protected:
  virtual void DeclareParameters() override;
};

/*! \brief the restitution, friction and rolling resistance of a pair of
 * materials, in place of the averages of the two, see Dem */
class DemMaterialPair : public parameter::List {
public:
  DemMaterialPair() {
    DeclareParameters();
  }
  virtual ~DemMaterialPair() {}

  static const std::string get_array_key() {
    return "pairs";
  }

  std::vector<std::string> materials;
  double restitution = 0.5;
  double friction = 0.5;
  double rolling_resistance = 0.0;

protected:
  virtual void DeclareParameters() override;
};

/*! \brief a sphere of a clump, see DemParticle */
class DemSphere : public parameter::List {
public:
  DemSphere() {
    DeclareParameters();
  }
  virtual ~DemSphere() {}

  static const std::string get_array_key() {
    return "spheres";
  }

  ksl_vec3_t center = {{0.0, 0.0, 0.0}};
  double radius = 0.0;
  std::string material;

protected:
  virtual void DeclareParameters() override;
};

/*! \brief a shape of particles: a sphere (radius, material, mass), or a clump
 * of spheres (spheres, mass, inertia), see Dem */
class DemParticle : public parameter::List {
public:
  DemParticle() {
    DeclareParameters();
  }
  virtual ~DemParticle() {}

  static const std::string get_array_key() {
    return "particles";
  }

  std::string name;
  double radius = 0.0;
  std::string material;
  double mass = 0.0;
  double density = 0.0;
  ksl_vec3_t inertia = {{0.0, 0.0, 0.0}};
  parameter::Array<DemSphere> spheres;
  std::string hull; //!< a mesh file whose convex hull the particle is
  std::string mesh; //!< a mesh file drawn in place of the spheres or hull

protected:
  virtual void DeclareParameters() override;
};

/*! \brief a box filled with particles on a lattice, or the particles of a file
 * that Dem saved, see Dem */
class DemFill : public parameter::List {
public:
  DemFill() {
    DeclareParameters();
  }
  virtual ~DemFill() {}

  static const std::string get_array_key() {
    return "fill";
  }

  std::string file;
  std::string particle;
  ksl_vec3_t min = {{0.0, 0.0, 0.0}};
  ksl_vec3_t max = {{0.0, 0.0, 0.0}};
  double spacing = 0.0;
  double jitter = 0.0;
  int seed = 1;
  ksl_vec3_t velocity = {{0.0, 0.0, 0.0}};

protected:
  virtual void DeclareParameters() override;
};

/*! \brief a box whose particles are frozen, see Dem */
class DemFrozen : public parameter::List {
public:
  DemFrozen() {
    DeclareParameters();
  }
  virtual ~DemFrozen() {}

  static const std::string get_array_key() {
    return "frozen";
  }

  ksl_vec3_t min = {{0.0, 0.0, 0.0}};
  ksl_vec3_t max = {{0.0, 0.0, 0.0}};

protected:
  virtual void DeclareParameters() override;
};

/*! \brief a fixed plane the particles rest on, see Dem */
class DemWall : public parameter::List {
public:
  DemWall() {
    DeclareParameters();
  }
  virtual ~DemWall() {}

  static const std::string get_array_key() {
    return "walls";
  }

  ksl_vec3_t normal = {{0.0, 0.0, -1.0}};
  double offset = 0.0;
  std::string material;

protected:
  virtual void DeclareParameters() override;
};

/*! \brief a body the particles touch, by the triangles of its geometry, see
 * Dem */
class DemBody : public parameter::List {
public:
  DemBody() {
    DeclareParameters();
  }
  virtual ~DemBody() {}

  static const std::string get_array_key() {
    return "bodies";
  }

  std::string body;
  std::vector<std::string> geometry;
  std::string material;

protected:
  virtual void DeclareParameters() override;
};

/*!
@brief granular material as rigid particles (the discrete element method, see
shift/core/dem/dem.h and the theory page "Discrete Element Method"), coupled
to the bodies of the model

The particles are made from the shapes of particles: a sphere of a radius and
material, with its mass (or, to compute the mass, a density), or a clump of
spheres, rigid together, with the mass and the principal moments of inertia
of the clump, the spheres' centers from its center of mass along its
principal axes. Each box of fill places particles of a shape on a lattice of
spacing from min to max (inertial frame), moved by up to jitter spacings at
random (seed), at an initial velocity; or a fill names a file of particles
written by save (dem::WriteParticles), such as particles settled in another
simulation, which are placed as they were saved, with their velocities.
The particles whose centers are in a box of frozen at the start, and those a
file names as frozen, are frozen: fixed, of infinite mass to the particles
that touch them, such as the particles of a rough floor (smooth contact only).
Walls are fixed planes, the solid
where normal . p <= offset. Values are in SI units, in the inertial frame,
with the model's gravity.

The particles touch each body of bodies on the triangles of its geometry: the
names of mesh geometry of the body (type "mesh"), whose triangles are used as
they are, or of its collision geometry of a convex hull (types "convex_hull"
and "box"), whose hull is used. The particles move in substeps of step, or, if
step is 0, step_fraction of the shorter of the Rayleigh time and the time of
a collision at max_speed of the stiffest particles, of the least mass a
contact meets (dem::StableStep), on the
GPU (device "gpu", see Context::GetGpuDevice) or the CPU ("cpu", single
threaded, for a few thousand particles).

After each accepted step of the integrator (AcceptStep), the particles advance
by whole substeps to the time of the step; what is left of a substep is
carried to the next one. Over those substeps the bodies follow their poses
and velocities from the step before to the step, by cubic Hermite
interpolation (sph::Interpolate), and the particles push on them. The mean of
that force over the substeps, as a load on each body (get_body_load), acts
on the body over the next step: the particles and the bodies are coupled
explicitly, the particles' force a step behind the bodies, as with the SPH
soil (terrain::Sph).

With contact_method "nsc", contacts are rigid and resolved as impulses each
step (the non-smooth method of Chrono's ChSystemNSC, see dem::Nsc), on the
CPU, or on the GPU with nsc_solver "apgd" or "jacobi": the step is then step, or, if step is 0, the time to cross a tenth
of the smallest radius at max_speed, and the margin, if 0, at least the
distance two particles close at max_speed in a step. After an accepted step
the particles advance to its time exactly, in equal steps no shorter than
step, so that the load on the bodies starts where the particles stop; within
those steps each body takes part with its mass (dem::Body).

With save, the particles are written to that file (dem::WriteParticles, in the
directory of the model if the path is relative) after the accepted step
that reaches save_time, or the end of the simulation if save_time is 0.

\code
{"type": "dem", "name": "gravel", "device": "gpu",
 "materials": [{"name": "rock", "youngs_modulus": 1e8, "poisson_ratio": 0.3,
                "restitution": 0.4, "friction": 0.6,
                "rolling_resistance": 0.05}],
 "particles": [{"name": "pebble", "radius": 0.01, "material": "rock",
             "mass": 0.011}],
 "fill": [{"particle": "pebble", "min": [-0.5, -0.5, -0.5],
           "max": [0.5, 0.5, -0.02], "spacing": 0.025, "jitter": 0.1}],
 "walls": [{"normal": [0, 0, -1], "offset": 0, "material": "rock"}],
 "bodies": [{"body": "bucket", "geometry": ["bucket_mesh"],
             "material": "rock"}]}
\endcode
*/
class Dem : public Base {
public:
  Dem()
    : Base() {
    DeclareParameters();
  }
  Dem(std::string name)
    : Base(name) {
    DeclareParameters();
  }
  virtual ~Dem() override;

  static std::unique_ptr<Dem> Create();

  static bool is_registered() {
    return registered_;
  }

  void Load() override;
  void Connect() override {}
  void Service(const double* y, double* dy) override;
  void AcceptStep() override;
  /*! \brief whether the particles have started and whether they were
   * saved (save); before the start, the particles to start from; once
   * started, the times of the particles, of the last step and of the start
   * of the bodies' path, the time not yet advanced, the bodies' loads,
   * impulses and impulses owed (NSC) and poses at the start of the path,
   * and the solver's state (dem::Solver::Checkpoint). Loading a started
   * checkpoint makes the solver as the first accepted step does (Start),
   * then loads its state into it */
  virtual void Checkpoint(shift::core::checkpoint::Archive& archive) override;

  /*! \brief the particles now, read from the solver, or before the first
   * accepted step those the solver will start from */
  void GetParticles(shift::core::dem::State& state);
  /*! \brief write the particles now to a file (dem::WriteParticles) */
  void SaveParticles(const std::string& path);
  /*! \brief the names of the shapes of the particles, in the order of
   * get_templates */
  const std::vector<std::string>& get_particle_names() const {
    return particle_names_;
  }
  /*! \brief the particles as the fill placed them, at Load */
  const shift::core::dem::State& get_initial_particles() const {
    return initial_state_;
  }
  /*! \brief start the particles over from state at the next simulation
   * (Context::Simulate, which starts from time 0): the solver is made again
   * at the first accepted step, without the history of the contacts, and
   * the loads and impulses on the bodies start from zero. state holds the
   * particles of get_initial_particles, in their order, with their templates
   * and the same particles frozen; throws otherwise */
  void SetParticles(const shift::core::dem::State& state);
  /*! \brief the settings the solver is made with, as the model gives
   * them (the margin, if 0, is the solver's own) */
  const shift::core::dem::Settings& get_settings() const {
    return settings_;
  }
  /*! \brief the materials, in the order of the model */
  const std::vector<shift::core::dem::Material>& get_materials() const {
    return materials_;
  }
  /*! \brief the shapes of the particles, in the order of particles */
  const std::vector<shift::core::dem::Template>& get_templates() const {
    return templates_;
  }
  /*! \brief the number of particles */
  size_t get_particle_count() const {
    return state_.size();
  }
  /*! \brief the substep (s), from the first accepted step */
  double get_step() const {
    return step_;
  }
  /*! \brief the time the particles have reached */
  double get_time() const {
    return time_;
  }
  /*! \brief the counts of the solver: steps, searches, the most neighbors
   * and triangles of a sphere; NSC: the contacts and residual of the last
   * step */
  shift::core::dem::Statistics GetStatistics() const;
  /*! \brief the load of the particles on body b of bodies over the last
   * accepted step, in the inertial frame about its origin; zero before */
  const ksl_coscrew_t& get_body_load(size_t b) const {
    return body_loads_[b];
  }
  /*! \brief the impulse of the particles on body b since the first step, in
   * the inertial frame about its origin (N s, N m s) */
  const ksl_coscrew_t& get_body_impulse(size_t b) const {
    return body_impulses_[b];
  }
  /*! \brief the number of triangles of body b, from the first step */
  size_t get_body_triangle_count(size_t b) const {
    return b < bodies_dem_.size() ? bodies_dem_[b].triangles.size() : 0;
  }

protected:
  virtual void DeclareParameters() override;

private:
  /*! \brief the index of the material of name, throws if there is none */
  uint32_t MaterialIndex(const std::string& name,
                         const std::string& where);
  /*! \brief the triangles of each body, in the coordinates of its origin */
  void BodyTriangles();
  /*! \brief the poses of the bodies now, in the inertial frame */
  void BodyPoses(std::vector<shift::core::sph::BodyPose>& poses);
  /*! \brief the solver, at the first accepted step */
  void Start();
  /*! \brief write the particles to save once the step reaches save_at_ */
  void SaveIfDue(double t);
  /*! \brief the bodies' loads from the impulses over duration */
  void UpdateBodyLoads(double duration);

  std::string device_ = "gpu";
  double margin_ = 0.0;
  int max_neighbors_ = 16;
  int max_triangles_ = 24;
  double max_speed_ = 1.0;
  double step_fraction_ = 0.2;
  double fixed_step_ = 0.0;
  std::string save_;
  double save_time_ = 0.0;
  std::string contact_method_ = "smc";
  int nsc_iterations_ = 100;
  std::string nsc_solver_ = "apgd";
  double nsc_relaxation_ = 0.0;
  double recovery_speed_ = 0.01;
  double min_bounce_speed_ = 0.15;
  bool self_gravity_ = false;
  double gravitational_constant_ = 6.674e-11;
  double softening_ = 0.0;
  double opening_angle_ = 0.5;
  int gravity_interval_ = 1;
  double nsc_step_ = 0.0; //!< the NSC step, from Load
  parameter::Array<DemMaterial> materials_parameter_;
  parameter::Array<DemMaterialPair> pairs_parameter_;
  parameter::Array<DemParticle> particles_parameter_;
  parameter::Array<DemFill> fill_parameter_;
  parameter::Array<DemFrozen> frozen_parameter_;
  parameter::Array<DemWall> walls_parameter_;
  parameter::Array<DemBody> bodies_parameter_;

  shift::core::dem::Settings settings_;
  std::vector<shift::core::dem::Material> materials_;
  std::vector<shift::core::dem::Template> templates_;
  std::vector<std::string> particle_names_;
  shift::core::dem::State state_;
  shift::core::dem::State initial_state_; //!< as the fill placed them
  /* the device outlives the solver on it, which is destroyed first */
  std::shared_ptr<shift::core::gpu::Device> device_ptr_;
  std::unique_ptr<shift::core::dem::Solver> solver_;
  double step_ = 0.0;      //!< the substep
  double time_ = 0.0;      //!< reached by the particles
  double last_time_ = 0.0; //!< of the last accepted step
  double path_time_ = 0.0; //!< of last_poses_: when the particles last advanced
  double pending_ = 0.0;   //!< time not yet advanced, less than a substep
  bool started_ = false;
  double save_at_ = 0.0; //!< the time to save the particles at
  bool saved_ = false;

  std::vector<body::Base*> bodies_;
  std::vector<shift::core::dem::Body> bodies_dem_;
  std::vector<int> load_indices_;
  std::vector<ksl_coscrew_t> body_loads_;
  std::vector<ksl_coscrew_t> body_impulses_;
  /* NSC: the impulses of the particles not yet delivered by the loads, which
  act until the next step of the particles, however long it is */
  std::vector<ksl_coscrew_t> owed_impulses_;
  std::vector<shift::core::sph::BodyPose> last_poses_;

  static bool registered_;
};

} // namespace force_module
} // namespace core
} // namespace shift

#endif
