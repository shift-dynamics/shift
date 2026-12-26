#ifndef SHIFT_FORCEMODULE_VEGETATION_H_
#define SHIFT_FORCEMODULE_VEGETATION_H_

#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "ksl/SE3.h"
#include "ksl/coscrew.h"
#include "ksl/vec3.h"

#include "shift/core/force_module/base.h"
#include "shift/core/force_module/vegetation_shape.h"
#include "shift/core/parameter/array.h"
#include "shift/core/parameter/list.h"

namespace shift {
namespace core {

namespace body {
class Base;
}

namespace force_module {

/*! \brief a body that pushes plants aside, by its collision geometry, see
 * Vegetation */
class VegetationBody : public parameter::List {
public:
  VegetationBody() {
    DeclareParameters();
  }
  virtual ~VegetationBody() {}

  static const std::string get_array_key() {
    return "bodies";
  }

  std::string body;
  std::vector<std::string> geometry;

protected:
  virtual void DeclareParameters() override;
};

/*! \brief a sphere of a member's foliage, in its mesh's coordinates, see
 * Vegetation */
class VegetationLobe : public parameter::List {
public:
  VegetationLobe() {
    DeclareParameters();
  }
  virtual ~VegetationLobe() {}

  static const std::string get_array_key() {
    return "lobes";
  }

  ksl_vec3_t center = {{0.0, 0.0, 0.0}};
  double radius = 0.1;

protected:
  virtual void DeclareParameters() override;
};

/*! \brief a bending member of a plant: a stem, or a branch of a tree, in
 * its mesh's coordinates, see Vegetation */
class VegetationMember : public parameter::List {
public:
  VegetationMember() {
    DeclareParameters();
  }
  virtual ~VegetationMember() {}

  static const std::string get_array_key() {
    return "members";
  }

  ksl_vec3_t base = {{0.0, 0.0, 0.0}};
  ksl_vec3_t direction = {{0.0, 0.0, -1.0}};
  double length = 1.0;
  double radius = 0.3;
  double blend_radius = 0.0;
  double diameter = 0.03;
  double youngs_modulus = 8e9;
  double density = 1000.0;
  double foliage = 1.0;
  double damping_ratio = 0.1;
  parameter::Array<VegetationLobe> lobes;

protected:
  virtual void DeclareParameters() override;
};

/*! \brief the members of one mesh of a scenery's geometry, see Vegetation */
class VegetationVariant : public parameter::List {
public:
  VegetationVariant() {
    DeclareParameters();
  }
  virtual ~VegetationVariant() {}

  static const std::string get_array_key() {
    return "variants";
  }

  parameter::Array<VegetationMember> members;

protected:
  virtual void DeclareParameters() override;
};

/*! \brief the plants of a scenery, by the meshes of its geometry, see
 * Vegetation */
class VegetationPlants : public parameter::List {
public:
  VegetationPlants() {
    DeclareParameters();
  }
  virtual ~VegetationPlants() {}

  static const std::string get_array_key() {
    return "plants";
  }

  std::string scenery;
  parameter::Array<VegetationVariant> variants;

protected:
  virtual void DeclareParameters() override;
};

/*!
@brief plants that bodies push aside: stems and branches of the scenery
(environment::Scenery) that bend as a body drives through them and spring
back after it

Each plant of plants is an item of the scenery named; its members are those
of the mesh of the scenery's geometry it shows (variants, by the geometry's
index; a mesh with no entry, or with no members, is not touched): stems of
shrubs, or the branches of a tree that reach over a track, while the trunk
stays as it is. A member is given in the mesh's coordinates (z down, the
origin where the mesh meets the ground), and placed and scaled with the item.

A member is a rod pinned at its base, of length L, diameter d and of green
wood of Young's modulus E and density rho, carrying foliage of foliage times
its mass. It bends by the rotation theta (2 coordinates, normal to its axis)
that carries its axis to its chord, against a spring linear in the angle,
\f[
I \ddot{\underline{\theta}} + c \dot{\underline{\theta}} + k
\underline{\theta} = \underline{m}_\perp, \qquad k = \frac{3EI_a}{L}, \qquad
I_a = \frac{\pi d^4}{64}, \qquad I = \frac{m L^2}{3}, \qquad c = 2\zeta
\sqrt{kI}
\f]
of the stiffness of a cantilever at its tip, 3EI_a / L^3, times L^2 (Gere &
Goodno, Mechanics of Materials, the cantilever with an end load), the mass m
= rho (1 + foliage) pi d^2 L / 4 and the damping ratio zeta; m_perp is the
moment about the base of the contact forces, normal to the axis. Its center
line is the smooth curve of vegetation::Curve: the same shape the viewer
draws.

Bodies push on members by their collision geometry named in bodies, boxes and
cylinders (as their boxes), whether or not they take part in contact (their
contact key: false): the member's foliage is four capsules of radius along its
curve, or, for a member given lobes, those spheres (vegetation::Lobe), which
the bend carries with the member's cross section where their centers lie and
which follow foliage to one side of it. A capsule or lobe a depth d into a
box presses on it with a quarter of contact_stiffness min(d, radius) (the
member's radius) plus contact_damping times the speed at which they close
(the foliage gives way when pressed through), and friction of coefficient
friction, regularized over 0.05 m/s; the body takes the opposite force at
the same point. A body's load follows its pose in each evaluation of
the equations of motion, against the members as they were at the last
accepted step; after each accepted step, the members touched advance by
substeps of a twentieth of their period, or shorter for a stiff contact, to
its time, with the bodies where they are then.

Only members near a body are simulated: a member becomes active when a body's
geometry comes within reach of the sphere about its base that holds it (L +
radius, or the sphere that holds its lobes if larger), found on a grid, and goes inactive once it is at rest (its angle
under 1e-4 rad and its rate under 1e-3 rad/s) and no body is within reach.
Inactive members cost nothing.

The bends are logged to HDF5 (logger::HDF5, /vegetation/<name>): the members
active since the last row and those that just settled, sparsely.

JSON (SI units, the mesh's coordinates):
\code
{"type": "vegetation", "name": "plants",
 "bodies": [{"body": "chassis", "geometry": ["hood", "cab"]}],
 "plants": [{"scenery": "riverine_trees",
             "variants": [{"members": [{"base": [0.4, 0, -2.6],
                                        "direction": [0.8, 0, -0.6],
                                        "length": 3.0, "radius": 0.6,
                                        "diameter": 0.06}]}]}]}
\endcode
*/
class Vegetation : public Base {
public:
  Vegetation()
    : Base() {
    DeclareParameters();
  }
  Vegetation(std::string name)
    : Base(name) {
    DeclareParameters();
  }
  virtual ~Vegetation() override;

  static std::unique_ptr<Vegetation> Create();

  static bool is_registered() {
    return registered_;
  }

  void Load() override;
  void Connect() override {}
  void Service(const double* y, double* dy) override;
  void AcceptStep() override;
  /*! \brief advance the members to time, with the bodies where they are
   * now: AcceptStep at the time of the step accepted, and for a replay of
   * the bodies' motion (as their states are set) */
  void Advance(double time);
  /*! \brief the active members, their bends and rates, the members settled
   * since the last row logged and the time of the last step */
  virtual void Checkpoint(shift::core::checkpoint::Archive& archive) override;

  /*! \brief a member of a plant in the inertial frame, and what it is of */
  struct Plant {
    vegetation::Member member; /*!< in the inertial frame */
    vegetation::Member local;  /*!< in the mesh's coordinates */
    int scenery = 0; /*!< in Context::get_scenery() */
    int item = 0;    /*!< in Scenery::get_items() */
    int index = 0;   /*!< of the members of its variant */
    double stiffness = 0.0; /*!< k, N m/rad */
    double inertia = 0.0;   /*!< I, kg m^2 */
    double damping = 0.0;   /*!< c, N m s/rad */
    double reach = 0.0; /*!< of the sphere about its base that holds it */
  };

  /*! \brief the members of the plants, placed (once the scenery is): their
   * order is that of the log's ids */
  const std::vector<Plant>& get_plants();

  /*! \brief whether member i is active, and its bend and rate */
  bool is_active(size_t i) const {
    return i < active_.size() && active_[i];
  }
  const double* get_bend(size_t i) const {
    return &theta_[2 * i];
  }
  const double* get_rate(size_t i) const {
    return &omega_[2 * i];
  }
  /*! \brief how many members are active */
  size_t get_active_count() const;

  /*! \brief the members to log: those active, and those that settled since
   * the last call, and their bends (2 each, 0 for those settled) */
  void TakeLogRow(std::vector<int32_t>& ids, std::vector<float>& bends);

  /*! \brief of the bodies' geometry against the active members as they are
   * now: the load on each body (in the fixed frame, about its origin) and
   * the moment about each member's base, normal to its axis (2 each, in its
   * side and other) */
  void ContactLoads(std::vector<ksl_coscrew_t>& body_loads,
                    std::vector<double>& member_moments);

  /*! \brief set member i's bend and rate, and make it active (tests) */
  void SetBend(size_t i, double theta_1, double theta_2, double rate_1 = 0.0,
               double rate_2 = 0.0);

  double get_contact_stiffness() const {
    return contact_stiffness_;
  }

protected:
  virtual void DeclareParameters() override;

private:
  /*! a box of a body's geometry: its pose on the body and half extents */
  struct Box {
    size_t body = 0; /*!< in bodies_ */
    ksl_SE3_t on_body;
    ksl_vec3_t half = {{0.0, 0.0, 0.0}};
    double radius = 0.0; /*!< of the sphere about it */
  };

  void Setup();
  /*! the boxes in the inertial frame now */
  void PlaceBoxes(std::vector<ksl_SE3_t>& poses);
  /*! members within reach of a box now, by the grid */
  void Near(const std::vector<ksl_SE3_t>& poses, double reach,
            std::vector<int>& near);
  /*! contact of member i (bent as theta, turning at omega) with the boxes
   * at poses: adds the forces on the bodies to body_loads (if given) and
   * returns the moment about its base in moment[2] */
  void Touch(size_t i, const double* theta, const double* omega,
             const std::vector<ksl_SE3_t>& poses,
             std::vector<ksl_coscrew_t>* body_loads, double moment[2]);

  static bool registered_;

  parameter::Array<VegetationBody> bodies_parameter_;
  parameter::Array<VegetationPlants> plants_parameter_;
  double contact_stiffness_ = 2000.0;
  double contact_damping_ = 40.0;
  double friction_ = 0.3;
  double reach_ = 1.0;
  double max_bend_ = 1.2;

  bool set_up_ = false;
  std::vector<body::Base*> bodies_;
  std::vector<int> load_indices_;
  std::vector<Box> boxes_;
  std::vector<Plant> plants_;
  /* the grid of the members' bases: cell size, and the members by cell */
  double cell_ = 4.0;
  std::unordered_map<int64_t, std::vector<int>> grid_;
  double largest_reach_ = 0.0; /* of the members, L + radius */
  std::vector<uint8_t> active_;
  std::vector<double> theta_;
  std::vector<double> omega_;
  std::vector<int> active_list_;
  std::vector<int32_t> settled_;
  double last_time_ = 0.0;
  bool started_ = false;
};

} // namespace force_module
} // namespace core
} // namespace shift

#endif
