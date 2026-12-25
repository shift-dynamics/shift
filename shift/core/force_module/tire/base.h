#ifndef SHIFT_FORCEMODULE_TIRE_BASE_H_
#define SHIFT_FORCEMODULE_TIRE_BASE_H_

#include <memory>
#include <string>
#include <vector>

#include "shift/core/force_module/base.h"
#include "shift/core/force_module/soil.h"
#include "shift/core/force_module/tire/ancf.h"
#include "shift/core/force_module/tire/bekker_wong.h"
#include "shift/core/force_module/tire/conform.h"
#include "shift/core/force_module/tire/fiala.h"
#include "shift/core/force_module/tire/iowa.h"
#include "shift/core/force_module/tire/model.h"
#include "shift/core/force_module/tire/pac2002.h"
#include "shift/core/force_module/tire/ring.h"

namespace shift {
namespace core {

class Frame;
namespace body {
class Base;
}

namespace force_module {
namespace tire {

/*!
@brief Tire force module: wheel and terrain contact with a tire model

Finds the contact of the wheel disc with the terrain, builds the contact
frame and slip velocities (tire::Contact), evaluates the tire model selected
by tire_type and applies its force and moment to the wheel body.

The wheel spins about the y axis of the wheel body's origin frame. The
wheel touches the active terrains of the model (terrain::Base::Query), taken
as the plane tangent to the terrain at the contact point; without terrains
the ground is flat at z = 0 with the normal +z (SAE, z down), as in the
original implementation.

Each tire model declares its own parameters, read from the block of its name:
"fiala" (Fiala), "pac2002" (Pac2002), "bekker_wong" (BekkerWong) or "iowa" (Iowa).

tire_type "ancf" (AncfTire) is a tire of its own body: an ancf layered shell
(tire_body) on the wheel body, its rim, inflated and in contact with the
terrain node by node; it applies no wheel force of a tire model.
\code
{"type": "tire", "name": "left_front", "tire_type": "fiala",
 "wheel_body": "left_front_wheel", "fiala": {"unloaded_radius": 0.3}}
{"type": "tire", "name": "left_front", "tire_type": "pac2002",
 "wheel_body": "left_front_wheel",
 "pac2002": {"definition": "pac2002_235_60R15.tir"}}
{"type": "tire", "name": "wheel", "tire_type": "bekker_wong",
 "wheel_body": "wheel",
 "bekker_wong": {"unloaded_radius": 0.08, "width": 0.032,
                 "soil": {"name": "tri1_lunar_simulant"}}}
{"type": "tire", "name": "left_front", "tire_type": "iowa",
 "wheel_body": "left_front_wheel",
 "iowa": {"friction_coefficient": 0.8, "aligning_coefficient": 0.03}}
{"type": "tire", "name": "tire", "tire_type": "ancf", "wheel_body": "rim",
 "ancf": {"tire_body": "carcass", "pressure": 200000.0,
          "contact": {"stiffness": 2.0e6, "damping": 13.0,
                      "friction": 0.9, "slip_speed": 0.01}}}
\endcode
*/
class Base : public force_module::Base {
public:
  Base()
    : force_module::Base() {
    DeclareParameters();
  }

  Base(std::string name)
    : force_module::Base(name) {
    DeclareParameters();
  }

  virtual ~Base() override {}

  static std::unique_ptr<Base> Create();

  static bool is_registered() {
    return registered_;
  }

  const Contact& get_contact() const {
    return contact_;
  }

  /*! \brief the tire model; set by Load, nullptr for ancf */
  const Model* get_model() const {
    return model_;
  }

  /*! \brief the wheel's body, and the index of its origin frame in the
   * displacements (topology::DHVA::d); null and -1 before Connect */
  shift::core::body::Base* get_wheel_body() const {
    return wheel_body_;
  }
  int get_wheel_frame_index() const;
  /*! \brief find the contact (get_contact) for the displacements and
   * velocities of the context as they are, without the forces: of a recorded
   * run played back, whose forces are not computed */
  void FindContact();

  /*! \brief the Iowa tire as its JSON gives it, before Load resolves its
   * soil and prepares it (for those that need it at Connect, before Load);
   * null if tire_type is not "iowa" */
  const Iowa* get_iowa() const {
    return tire_type_ == "iowa" ? &iowa_ : nullptr;
  }

  /*! \brief force and moment on the wheel in the contact frame */
  const ksl_coscrew_t& get_force_w() const {
    return force_w_;
  }

  /*! \brief how the viewer draws the tire conforming to the ground; null
   * if the tire has no "conform" (Conform) */
  const Conform* get_conform() const {
    return conform_given_ ? &conform_ : nullptr;
  }
  /*! \brief the ANCF tire (tire_type ancf) */
  const AncfTire& get_ancf() const {
    return ancf_;
  }
  /*! \brief the ring tire (tire_type ring); null for the others */
  const RingTire* get_ring() const {
    return tire_type_ == "ring" ? &ring_ : nullptr;
  }
  RingTire* get_ring() {
    return tire_type_ == "ring" ? &ring_ : nullptr;
  }
  /*! \brief the unloaded radius of the tire of a model or of a ring; 0 for
   * the others */
  double get_unloaded_radius() const {
    return model_ ? model_->get_unloaded_radius()
                  : tire_type_ == "ring" ? ring_.unloaded_radius : 0.0;
  }

  void DeclareParameters() override;

  /*! \brief reads the module, and refuses a member that it does not declare:
   * the parameters of a tire are in the block of its model, and one left beside
   * it would be ignored and the tire run with its default */
  void ReadJSON(Json::Value& json_value) override;

  void Load() override;
  void Connect() override;
  void Service(const double* y, double* dy) override;
  /*! \brief whether Evaluate may run beside other tires' at once (on other
   * threads): the Iowa, Fiala, PAC2002 and ring tires, which read the state
   * and the terrains and write only their own members and states. The
   * caller keeps them off deformable terrains, which the ring tire writes */
  bool Concurrent() const;
  /*! \brief Service but for the load on the wheel, kept for the next Service,
   * which applies it alone: of a Concurrent tire, so that the tires of a
   * model may be evaluated together and their loads summed in the order
   * of the signal chain, as one at a time */
  void Evaluate(const double* y, double* dy);
  /*! \brief the derivatives of the load on the wheel and of the rates of
   * the tire's states (the relaxation of the slips, the bristles) with
   * respect to the wheel's displacement and twist, by central differences
   * of the tire's own law (24 evaluations of it, not of the model) */
  bool AddTangents(const double* y, Tangents& tangents) override;
  /*! \brief the ring tire's nodes advance to the accepted state */
  void AcceptStep() override;

  /*! \brief the names of the outputs, in the order of outputs_.
   * Bekker-Wong: sinkage, slip, drawbar_pull (\f$f_x\f$), load (\f$-f_z\f$),
   * shear_torque (BekkerWong::get_shear_torque), camber
   * (BekkerWong::get_camber) and side_force (\f$f_y\f$), of the last force
   * evaluation; Iowa, Fiala and PAC2002: deflection, slip, slip_angle,
   * normal_force, longitudinal_force, lateral_force and aligning_moment;
   * ancf: contact_force_x, contact_force_y, contact_force_z (the sum of the
   * contact forces on the tire, in the fixed frame) and contact_nodes;
   * ring: those of Iowa, Fiala and PAC2002, of the last accepted step (the
   * forces the ground's on the tread and rim, the deflection the deepest
   * node's radial move), then contact_nodes and pressure */
  std::vector<std::string> OutputNames() const;
  void UpdateOutputs(double t, const double* y) override;

  /*! \brief the contact and the force of the last evaluation, the outputs, and the
   * values the tire model keeps from its last evaluation (Model::Checkpoint,
   * AncfTire::Checkpoint); when loading, the soil under the contact is found
   * again */
  void Checkpoint(shift::core::checkpoint::Archive& archive) override;

private:
  /*! \brief path of a file next to the model file or in an include
   * directory */
  std::string FindFile(const std::string& name) const;

  /*! \brief contact of the wheel disc with the terrain */
  void UpdateContact(const ksl_SE3_t& hub, const ksl_screw_t& velocity);
  /*! \brief the load on the wheel (fixed coordinates, referred to the fixed
   * origin) for the hub pose and the wheel's twist, with the contact, the
   * force in the w frame and the rates of the states as Service sets them;
   * zero out of contact */
  ksl_coscrew_t WheelLoad(const ksl_SE3_t& hub, const ksl_screw_t& velocity,
                          const double* states, double* rates);

  /*! \brief the same, from the area of the wheel below the terrain in the
   * given number of slices (see Iowa) */
  void UpdateSlicedContact(const ksl_SE3_t& hub, const ksl_screw_t& velocity,
                           int segments);

  /*! \brief the contact frame at origin, of the heading and the terrain normal
   * (unit vectors), and the velocities of the contact */
  void SetContact(const ksl_SE3_t& hub, const ksl_screw_t& velocity,
                  const ksl_vec3_t& heading, const ksl_vec3_t& normal,
                  const ksl_vec3_t& origin, double depth);

  static bool registered_;

  std::string tire_type_;
  std::string wheel_body_name_; //!< wheel body, in the same assembly
  Fiala fiala_;
  Pac2002 pac2002_;
  BekkerWong bekker_wong_;
  Iowa iowa_;
  AncfTire ancf_;
  RingTire ring_;
  /* the ring tire's outputs of the hub at pose hub moving at velocity */
  void RingOutputs(const ksl_SE3_t& hub, const ksl_screw_t& velocity);
  Conform conform_;
  bool conform_given_ = false;
  Model* model_ = nullptr; //!< the one of them that tire_type selects, or
                           //!< nullptr for ancf

  shift::core::body::Base* wheel_body_ = nullptr;
  shift::core::Frame* wheel_origin_ = nullptr;
  int load_index_ = -2; //!< see Context::GetBodyLoadIndex, -2: unresolved
  /* Evaluate's load on the wheel, which the next Service applies (if
  pending_apply_) instead of evaluating the tire again */
  bool evaluated_ = false;
  long evaluation_ = -1; //!< Context::get_force_evaluation of Evaluate's
  bool pending_apply_ = false;
  ksl_coscrew_t pending_load_ = ksl_coscrew(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);

  Contact contact_;
  ksl_coscrew_t force_w_;
  std::vector<double> outputs_;
};

} // namespace tire
} // namespace force_module
} // namespace core
} // namespace shift

#endif
