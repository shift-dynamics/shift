#ifndef SHIFT_FORCEMODULE_TIRE_RING_H_
#define SHIFT_FORCEMODULE_TIRE_RING_H_

#include <functional>
#include <string>
#include <vector>

#include "ksl/types.h"

#include "shift/core/parameter/list.h"

namespace shift {
namespace core {
class Context;
namespace checkpoint {
class Archive;
}
namespace terrain {
class Base;
class Scm;
}
namespace force_module {
struct SoilProperties;
namespace tire {

/*!
@brief the contact of the ring tire's tread nodes with the ground
(RingTire): a penalty on the depth of each node under the terrain,
regularized Coulomb friction, and the rim's own contact once the tire is
flat
*/
class RingContact : public parameter::List {
public:
  RingContact() {
    DeclareParameters();
  }
  virtual ~RingContact() {}

  double stiffness = 1e8;   //!< Pa/m: pressure per depth of a node
  double damping = 0.0;     //!< Pa s/m
  double friction = 0.9;    //!< Coulomb friction coefficient
  double slip_speed = 0.05; //!< m/s: tanh regularization of the friction
  double rim_stiffness = 1e7; //!< N/m: of the rim on the ground
  double tread_rim_stiffness = 3e7; //!< N/m: of each tread node on the rim

protected:
  virtual void DeclareParameters() override;
};

/*!
@brief a discrete flexible ring tire: a rigid rim and a tread of point
masses, nodes_around around it at nodes_across places across its width,
carried by the sidewalls and loaded by the inflation pressure, each node in
contact with the ground on its own (tire_type "ring").

The tread nodes \f$\underline{x}_k\f$ (fixed frame) are at rest at
\f$\underline{p}_k = R_0 \underline{u}_i + y_j \underline{e}_y\f$ of the
wheel's origin frame (\f$\underline{u}_i\f$ at the angle \f$2\pi i / n\f$
from x toward z, \f$y_j\f$ evenly across the width). Each node has the mass
tread_mass / (nodes_around nodes_across) and feels:
- the sidewalls: springs and dampers from its rest point, carried by the
  rim, of stiffness \f$k = k_s + k_p p\f$ in the radial, lateral and
  tangential directions of the wheel (sidewall_stiffness and
  sidewall_pressure_stiffness, per metre of circumference, both sidewalls,
  shared out by the node's length of the circumference);
- the inflation pressure \f$p\f$ (gauge) on its panel of the tread, along
  the panel's normal and of its area as the tread deforms, less its part
  along the axle, which the sidewalls and the rim carry; with gas_law, \f$p
  = (p_0 + p_a) (V_0 / V)^\gamma - p_a\f$ of the volume the tread encloses;
- the tread: springs between neighbours along and across it
  (tread_stiffness, \f$EA\f$ per metre of width), those along it
  prestressed to the hoop tension \f$T = p R_0 w \cos(\pi / n)\f$ of each
  row of width w that carries the pressure at rest, so that the tread's
  tension, as on a string on an elastic foundation, spreads a deflection
  and stiffens the tire with the pressure; and its bending, the
  second differences of the nodes along it from those at rest
  (bending_stiffness, \f$EI\f$ per metre of width);
- the ground (RingContact): on a rigid terrain the pressure \f$k_c \delta\f$
  of the tread's depth \f$\delta\f$ under it, taken linear between the
  nodes along each row and shared by the ends of each segment, so that the
  force changes smoothly as the tire rolls from node to node, with the
  damping \f$c_c \dot\delta\f$ over the node's share; and friction \f$\mu f_n \tanh(|v_t| / v_s)\f$ against its sliding
  velocity \f$v_t\f$; on a deformable terrain (terrain::Scm) the soil's
  pressure-sinkage law instead, of the tread's width, and the nodes'
  sinkage left in the soil;
- gravity.

The tread follows the rim in whole substeps of substep and one of what is
left, so that its advance is continuous in time: at each evaluation of the
forces the nodes advance from the last accepted step to the time
evaluated, the rim's pose interpolated to its own (screw linear
interpolation), in steps of the two-stage, L-stable singly diagonally
implicit Runge-Kutta method of Alexander (SIAM J. Numer. Anal. 14(6), 1977,
gamma = 1 - 1/sqrt(2)), each stage linearized about the nodes' predicted
places: the sidewalls and the tread's springs around it (in the wheel's
plane and along the axle) and across it (along the axle), and the ground's
stiffness along its normal, the friction's damping across it and the
friction's change with the depth, implicitly and exactly, a cyclic block
tridiagonal system around the wheel, the rest (bending, what is left of the
springs) in a bound of each node's stiffness, so that the steps are stable
however stiff the tread and the ground. The friction of the second stage is
linearized about the first stage's end, and a place around whose nodes
touch the ground goes on from the first stage's end in a backward Euler
step instead, blended in continuously as the largest contact force on its
nodes grows to 20 N (kContactShareForce), so that the contact stays as stable as
backward Euler's while the free tread keeps its energy. By default the
substep is the longest at which those bounds (at rest and on flat ground)
are 3 % of a node's mass, and no longer than 5e-4 s: the tread's slow modes
keep their frequencies within 1 % and add next to no damping of their own
(test RingTire.APluckedTreadDecaysAtItsFrequency). The tread's nodes stay outside the rim's
cylinder (contact.tread_rim_stiffness), as the tire is drawn; and
the rim feels the sidewalls' forces of the nodes so advanced (RimLoad); the
advance of the last evaluation of an accepted step, that of the accepted
state, is kept (Advance), so that a rejected step leaves no trace. With the
nodes held over the step instead, the ground's force on the rim lags a step
behind its motion and the wheel's hop grows. The rim touches the ground itself, rim_stiffness, where it
reaches it (at zero pressure).

The sidewalls are given by sidewall_stiffness, or by vertical_stiffness: the
secant stiffness \f$F_z / \delta\f$ at reference_load on flat ground at
reference_pressure (the tread pressed on it as in the run), to which
sidewall_stiffness (default [1, 1, 1]) is scaled. With structural_stiffness,
the tire's stiffness at zero pressure at the same deflection,
sidewall_stiffness is scaled to it and then sidewall_pressure_stiffness
(default [1, 1, 1]) to vertical_stiffness: the structure of a car tire
carries a small part of its load, 3.45 kg/mm of Rhyne's correlation of the
vertical stiffness \f$K_z = 0.00028 P \sqrt{W D} + 3.45\f$ (kg/mm, P in kPa,
the footprint's width W and the outside diameter D in mm; Gent and Walter,
eds., The Pneumatic Tire, NHTSA DOT HS 810 561, 2006, chapter 5), the
sidewalls' tension the rest. Fitted to the structure alone, the
sidewalls are too stiff where the tread meets the ground and the patch is
short; fitted with both parts, the patch follows the measured footprints
(test RingTire.ItsFootprintsAndStiffnessFollowTheMeasuredTire).

\code
{"type": "tire", "name": "front_left", "tire_type": "ring",
 "wheel_body": "front_left_wheel",
 "ring": {"unloaded_radius": 0.344, "width": 0.186, "rim_radius": 0.19,
          "tread_mass": 6.0, "pressure": 220000,
          "vertical_stiffness": 250000, "structural_stiffness": 33800,
          "reference_load": 4000,
          "contact": {"friction": 0.9}}}
\endcode
*/
class RingTire : public parameter::List {
public:
  RingTire() {
    DeclareParameters();
  }
  virtual ~RingTire() {}

  double unloaded_radius = 0.0; //!< m, required
  double width = 0.0;           //!< m, required
  double rim_radius = 0.0;      //!< m, required
  int nodes_around = 32;
  int nodes_across = 3;
  double tread_mass = 0.0; //!< kg, required
  double pressure = 0.0;   //!< Pa gauge, required
  /*! N/m per m of circumference: radial, lateral, tangential; zeros: none
   * given */
  std::vector<double> sidewall_stiffness = {0.0, 0.0, 0.0};
  /*! N/m per m of circumference per Pa */
  std::vector<double> sidewall_pressure_stiffness = {0.0, 0.0, 0.0};
  double damping_ratio = 0.023; //!< of the sidewalls, per node
  /*! N s/m per m of circumference: radial, lateral, tangential; negative:
   * of damping_ratio */
  std::vector<double> sidewall_damping = {-1.0, -1.0, -1.0};
  double tread_stiffness = 2e6;  //!< N per m of width (EA)
  double bending_stiffness = 20.0; //!< N m per m of width (EI)
  double vertical_stiffness = 0.0; //!< N/m: fit the sidewalls to it
  double structural_stiffness = 0.0; //!< N/m: at zero pressure, fitted
  double reference_load = 0.0;     //!< N, with vertical_stiffness
  double reference_pressure = -1.0; //!< Pa; default pressure
  bool gas_law = false;
  double gamma = 1.0;
  double atmospheric_pressure = 101325.0;
  double substep = 0.0; //!< s; 0: from the tread's stiffness and mass
  RingContact contact;

  /*! \brief check the parameters, fit the sidewalls; \p owner names the
   * tire in messages, \p gravity the model's gravity */
  void Prepare(const std::string& owner, const ksl_vec3_t& gravity);

  /*! \brief the load on the rim, at the fixed origin in fixed coordinates,
   * of the hub (the wheel's origin frame) at pose hub with the twist
   * velocity (fixed coordinates, referred to the fixed origin), the nodes
   * held; on the first call the nodes are placed at rest on the rim. With
   * apply, the nodes' sinkage is written to the deformable terrains'
   * trials of this evaluation (\p evaluation, Context::get_force_evaluation)
   */
  ksl_coscrew_t RimLoad(shift::core::Context* context,
                        const ksl_SE3_t& hub, const ksl_screw_t& velocity,
                        bool apply, bool advance = true);

  /*! \brief advance the nodes from the last accepted step to the time t,
   * the hub going to pose hub at twist velocity */
  void Advance(shift::core::Context* context, double t,
               const ksl_SE3_t& hub, const ksl_screw_t& velocity);

  /*! \brief the state accepted at time t: the rim at pose hub, at rest, the
   * nodes moved from rest by the displacements d (the wheel's
   * coordinates, as get_displacements), at rest with it; an initial
   * state, a pluck */
  void PlaceDisplaced(const ksl_SE3_t& hub, double t,
                      const std::vector<double>& d);

  /*! \brief the nodes' displacements from rest in the wheel's coordinates
   * at the last accepted step, 3 per node, node (i, j) at i nodes_across +
   * j; empty before the first */
  const std::vector<double>& get_displacements() const {
    return displacements_;
  }
  /*! \brief the sum of the ground's forces on the nodes and the rim over
   * the last accepted step (fixed frame, mean over its substeps), and
   * their moment about the hub; the deepest node's depth (m, the radial
   * deflection under the hub) */
  const ksl_vec3_t& get_ground_force() const {
    return ground_force_;
  }
  const ksl_vec3_t& get_ground_moment() const {
    return ground_moment_;
  }
  double get_deflection() const {
    return deflection_;
  }
  double get_contact_nodes() const {
    return contact_nodes_;
  }
  double get_current_pressure() const {
    return current_pressure_;
  }
  bool is_started() const {
    return started_;
  }
  int get_node_count() const {
    return nodes_around * nodes_across;
  }

  /*! \brief the static load on the ground of the rim held at the
   * deflection delta over flat ground, z down, upright, at the pressure
   * p, the sidewalls scaled by scale */
  double StaticLoad(double delta, double p, double scale,
                    std::vector<ksl_vec3_t>* nodes = nullptr);
  /*! \brief the factor on sidewall_stiffness, of the fit to
   * vertical_stiffness (1 without) */
  double get_pressure_scale() const {
    return scale_pressure_;
  }
  double get_substep() const {
    return step_;
  }
  double get_scale() const {
    return scale_;
  }

  /*! \brief solve the cyclic block tridiagonal system of n blocks of b x b (the diagonal blocks dominant, not necessarily symmetric): a,
  the diagonal blocks (row major, overwritten), next, block i's coupling to
  block i + 1 (mod n; i + 1's to i its transpose); r, the right side,
  overwritten with the solution; work, scratch */
  static void SolveCyclic(int n, int b, std::vector<double>& a,
                          const std::vector<double>& next,
                          std::vector<double>& r, std::vector<double>& work);

  void Checkpoint(shift::core::checkpoint::Archive& archive);

protected:
  virtual void DeclareParameters() override;

private:
  /* the sidewalls' stiffness at the pressure p, per node (N/m), radial,
  lateral and tangential, and their damping */
  double FitScale(const std::string& prefix, double load,
                  const std::function<double(double)>& load_of);
  void SidewallStiffness(double p, double scale, double k[3], double c[3]) const;
  /* the ground under a node over a step: the terrain's tangent plane
  where the node was at the step's start, or the soil of a deformable
  terrain's grid node */
  struct Ground {
    bool found = false;
    ksl_vec3_t surface = {{0.0, 0.0, 0.0}};
    ksl_vec3_t down = {{0.0, 0.0, 1.0}};
    const shift::core::force_module::SoilProperties* soil = nullptr;
    const shift::core::terrain::Scm* scm = nullptr;
    ksl_vec3_t origin = {{0.0, 0.0, 0.0}}; // of the terrain frame
    double undisturbed = 0.0; // z of the undisturbed surface there
    double plastic = 0.0;
  };
  /* the ground under each node of x */
  /* SolveCyclic of blocks of B (0: of size) */
  template <int B>
  static void SolveCyclicOf(int n, int size, std::vector<double>& a,
                            const std::vector<double>& next,
                            std::vector<double>& r, std::vector<double>& work);
  void FindGround(shift::core::Context* context,
                  const std::vector<ksl_vec3_t>& x,
                  std::vector<Ground>& ground) const;
  /* the stiffness and damping a substep takes implicitly: in the wheel's
  plane, 2 x 2 in the hub's v0 and v2 (row major), of each node and between
  each node and the next around it; along the axle (the hub's v1), of each
  node, to the next around it and to the next across; and, for the rest, a
  bound of each node's stiffness and its damping, taken in every direction
  */
  struct Implicit {
    std::vector<double> plane, plane_next, plane_damping;
    std::vector<double> axis, axis_next, axis_across, axis_damping;
    std::vector<double> bound, damping;
    /* the contacts' (the ground's, the rim's on the tread), taken where
    the substep's end would take the nodes: the rim's in the plane, the
    rest's bound */
    std::vector<double> plane_contact, contact;
    /* the ground's along the axle, and of the axle's on the plane's (the
    friction across the wheel with the depth): taken after the plane's */
    std::vector<double> axis_contact, axis_from_plane;
    void Reset(size_t count);
  };
  /* the forces on the nodes x moving at v (fixed frame) of the rim at hub
  moving at velocity, at the pressure p, gravity with it; with ground, the
  contacts with it, their total force and moment about the hub added to the
  sums; a bound of the stiffness of each node and its damping; with
  implicit, the stiffness and damping the substeps take implicitly; the
  contacts at the nodes ahead (if given) instead of x; the friction
  linearized about the velocities sliding (if given) instead of v, as its
  value there and its damping from there */
  void NodeForces(const ksl_SE3_t& hub, const ksl_screw_t& velocity,
                  double p, const std::vector<ksl_vec3_t>& x,
                  const std::vector<ksl_vec3_t>& v, bool gravity,
                  const std::vector<Ground>* ground,
                  std::vector<ksl_vec3_t>& f, std::vector<double>& stiffness,
                  std::vector<double>& damping, ksl_vec3_t* total,
                  ksl_vec3_t* moment, int* touching,
                  Implicit* implicit = nullptr,
                  const std::vector<ksl_vec3_t>* ahead = nullptr,
                  const std::vector<ksl_vec3_t>* sliding = nullptr) const;
  /* the push of the rim's cylinder on a tread node at point of the rim at
  hub, outward, zero outside it; its stiffness along u (the direction out
  from the axle) and the size of its turn with the node around (force / r)
  */
  bool TreadOnRim(const ksl_SE3_t& hub, const ksl_vec3_t& point,
                  ksl_vec3_t& force, ksl_vec3_t& u, double& turn) const;

  void Tables();
  /* the nodes advanced from the accepted step to the time t, the rim going
  to hub at velocity */
  /* the nodes advanced from the accepted step to time, the rim at hub
  moving at velocity there: a function of those and the accepted state
  alone, so that the same evaluation gives the same forces bit for bit */
  struct Trial {
    double time = -1.0;
    ksl_SE3_t hub;
    ksl_screw_t velocity;
    std::vector<ksl_vec3_t> x, v;
    ksl_vec3_t ground = {{0.0, 0.0, 0.0}};
    ksl_vec3_t moment = {{0.0, 0.0, 0.0}};
    int touching = 0;
    double pressure = 0.0;
  };
  void Integrate(shift::core::Context* context, double t, const ksl_SE3_t& hub,
                 const ksl_screw_t& velocity, Trial& trial);
  /* the trial is that of time t, hub and velocity, bit for bit */
  static bool SameTrial(const Trial& trial, double t, const ksl_SE3_t& hub,
                        const ksl_screw_t& velocity);
  Trial trial_;
  /* N: the contact force on a node at which the second stage of its place
  around goes on from the first's end (Integrate) */
  static constexpr double kContactShareForce = 20.0;
  Implicit implicit_;
  std::vector<ksl_vec3_t> ahead_;
  /* Integrate's: the first stage's end, the second's base */
  std::vector<ksl_vec3_t> stage_x_, stage_v_, base_x_, base_v_;
  std::vector<double> plane_a_, plane_next_, plane_r_, axis_a_, axis_next_,
    axis_r_, work_;
  /* the gauge pressure of the nodes x of the rim at hub */
  double Pressure(const ksl_SE3_t& hub, const std::vector<ksl_vec3_t>& x) const;
  /* the rest point of node k at hub, and its velocity */
  ksl_vec3_t RestPoint(const ksl_SE3_t& hub, int k) const;
  /* the nodes at rest on the rim at hub moving at velocity; with context,
  those that would start under the terrain on its surface instead, so that
  the run does not open with the ground flinging the tread at the rim */
  void Place(const ksl_SE3_t& hub, const ksl_screw_t& velocity,
             const shift::core::Context* context = nullptr);
  void UpdateDisplacements(const ksl_SE3_t& hub);

  double scale_ = 1.0; /* of sidewall_stiffness, Fit's */
  double scale_pressure_ = 1.0; /* of sidewall_pressure_stiffness */
  /* the radial and tangential directions around, the rest points and
  their second differences along the tread, in the wheel's coordinates */
  std::vector<ksl_vec3_t> radial_, tangential_, rest_, bend_;
  std::vector<Ground> ground_;
  mutable std::vector<double> depth_, elastic_, normal_stiffness_; /* NodeForces' */
  /* NodeForces': the force of the ground and the rim on each node */
  mutable std::vector<double> contact_force_;
  std::vector<double> near_;
  double node_mass_ = 0.0;
  double step_ = 1e-4; /* the substep, substep's or Prepare's */
  std::vector<double> share_; /* of the width, of each place across */
  std::vector<double> y_;     /* of each place across */
  ksl_vec3_t gravity_ = {{0.0, 0.0, 9.81}};

  bool started_ = false;
  double time_ = 0.0;
  ksl_SE3_t hub_;
  ksl_screw_t velocity_;
  std::vector<ksl_vec3_t> x_, v_;
  std::vector<double> displacements_;
  ksl_vec3_t ground_force_ = {{0.0, 0.0, 0.0}};
  ksl_vec3_t ground_moment_ = {{0.0, 0.0, 0.0}};
  double deflection_ = 0.0;
  double contact_nodes_ = 0.0;
  double current_pressure_ = 0.0;
};

} // namespace tire
} // namespace force_module
} // namespace core
} // namespace shift

#endif
