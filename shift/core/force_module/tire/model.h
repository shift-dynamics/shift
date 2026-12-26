#ifndef SHIFT_FORCEMODULE_TIRE_MODEL_H_
#define SHIFT_FORCEMODULE_TIRE_MODEL_H_

#include "ksl/types.h"

namespace shift {
namespace core {
namespace checkpoint {
class Archive;
}
namespace force_module {

struct SoilProperties;

namespace tire {

/*!
@brief Contact state of a wheel, computed by tire::Base for the tire models

Axis convention (SAE, matching the fixed frame of the vehicle models, whose
z axis points down): the contact frame w has its origin at the contact point
on the terrain surface, x along the wheel heading in the terrain plane, z
along the terrain normal pointing into the terrain (down) and \f$\underline{y} = \underline{z} \times \underline{x}\f$.
Forces and moments are computed in the w frame and act on the wheel at the
w frame origin.
*/
struct Contact {
  bool in_contact = false;
  double depth = 0.0;   //!< penetration of the lowest point of the wheel disc
  /*! contact frame in the fixed frame; the identity before the first
   * contact is found */
  ksl_SE3_t w_frame = {{{1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0}}};
  /*! velocity of the material point of the wheel at the contact point, in
   * the w frame (the slip velocities in x and y) */
  ksl_vec3_t contact_velocity_w = {{0.0, 0.0, 0.0}};
  /*! velocity of the contact center C, the w frame origin moving with the
   * wheel carrier (the wheel without its spin), in the w frame */
  ksl_vec3_t center_velocity_w = {{0.0, 0.0, 0.0}};
  ksl_vec3_t spin_axis_w = {{0.0, 1.0, 0.0}}; //!< wheel spin axis (hub y
                                              //!< axis), in the w frame
  ksl_vec3_t hub_w = {{0.0, 0.0, 0.0}}; //!< the hub, in the w frame
  /*! velocity of the hub, and angular velocity of the wheel, in the w
   * frame */
  ksl_vec3_t hub_velocity_w = {{0.0, 0.0, 0.0}};
  ksl_vec3_t angular_velocity_w = {{0.0, 0.0, 0.0}};
  double vx = 0.0;    //!< hub velocity along the w frame x axis
  double omega = 0.0; //!< wheel spin rate about the wheel axis
  /*! the soil of the terrain under the contact (terrain::Base::SoilAt), null
   * if it has none: rigid ground */
  const SoilProperties* soil = nullptr;
  /*! the tires' friction coefficient of the ground under the contact
   * (terrain::Base::FrictionAt): friction_sum, of the surface materials that
   * give one by their weights, and friction_share, the sum of those
   * weights; 0 and 0 where none does */
  double friction_sum = 0.0;
  double friction_share = 0.0;

  /*! \brief the friction coefficient of the ground for a tire whose own is
   * own: own where no material gives one, else the materials' blended with
   * own by the share of those that give none */
  double GroundFriction(double own) const {
    if(!(friction_share > 0.0)) {
      return own;
    }
    return friction_sum + (1.0 - friction_share) * own;
  }
};

/*!
@brief Tire force law, evaluated by tire::Base for each wheel

A model may have internal states (e.g. transient slip), integrated with the
equations of motion.
*/
class Model {
public:
  virtual ~Model() {}

  /*! \brief check the parameters and prepare what follows from them, once
   * they are read; throws if one is out of range */
  virtual void Prepare() {}

  /*! \brief number of internal states */
  virtual unsigned int get_state_count() const = 0;

  /*! \brief unloaded radius, for the contact geometry */
  virtual double get_unloaded_radius() const = 0;

  /*! \brief half the width of the tread, for the contact geometry: a
   * cambered wheel touches the terrain with the edge of its tread before
   * the middle of its rim does; 0 if the model has no width */
  virtual double get_half_width() const {
    return 0.0;
  }

  /*! \brief the number of slices of the wheel with which tire::Base finds
   * the contact with the terrain under it (see Iowa); 0, for the plane tangent
   * to the terrain under the wheel */
  virtual int get_contact_segments() const {
    return 0;
  }

  /*! \brief the number of lines of slices across the tread with which
   * tire::Base finds the sliced contact (see Iowa), each in the middle of
   * an equal strip of get_contact_width(); 1, the wheel's plane only */
  virtual int get_contact_lateral_segments() const {
    return 1;
  }

  /*! \brief the width of the tread across which the lines of the sliced
   * contact lie */
  virtual double get_contact_width() const {
    return 0.0;
  }

  /*! \brief compute the force and moment on the wheel in the w frame
   * (referred to the w frame origin) and the time derivatives of the
   * internal states
   * \param contact [in] contact state; if not in contact, the force is zero
   * \param states [in] internal states
   * \param state_rates [out] their time derivatives
   * \param force_w [out] force (lin) and moment (ang) in the w frame */
  virtual void Evaluate(const Contact& contact, const double* states,
                        double* state_rates, ksl_coscrew_t* force_w) = 0;

  /*! \brief the values of the last Evaluate that are read after it, such
   * as the slips of the outputs, for a checkpoint (see
   * shift::core::Base::Checkpoint); called by tire::Base. Nothing by
   * default: the internal states are integrated with the equations of
   * motion */
  virtual void Checkpoint(shift::core::checkpoint::Archive& archive) {
    (void)archive;
  }

  /*! \brief the parameters of the brush model that matches the tire's
   * lateral force at the load \p fz (N): its cornering stiffness
   * \f$C_{F\alpha} = \partial F_y / \partial \alpha\f$ at zero slip (N/rad,
   * positive) and its friction coefficient \f$\mu\f$, as the viewer's
   * conforming tire draws the tread's lateral deflection along the contact
   * patch with (Pacejka, Tire and Vehicle Dynamics, 3rd ed., 2012,
   * section 3.2); false if the model has none */
  virtual bool BrushParameters(double fz, double& cornering_stiffness,
                               double& friction) const {
    (void)fz;
    (void)cornering_stiffness;
    (void)friction;
    return false;
  }
};

} // namespace tire
} // namespace force_module
} // namespace core
} // namespace shift

#endif
