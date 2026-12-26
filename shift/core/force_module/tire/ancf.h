#ifndef SHIFT_FORCEMODULE_TIRE_ANCF_H_
#define SHIFT_FORCEMODULE_TIRE_ANCF_H_

#include <string>
#include <vector>

#include "ksl/types.h"

#include "shift/core/parameter/list.h"
#include "shift/core/sparse_symmetric.h"

namespace shift {
namespace core {

class Assembly;
class Context;
class Tangents;
namespace checkpoint {
class Archive;
}
namespace body {
class Ancf;
}

namespace force_module {
namespace tire {

/*!
@brief the contact of an ANCF tire's nodes with the terrain (the key contact
of the block ancf)
*/
class AncfContact : public parameter::List {
public:
  AncfContact() {
    DeclareParameters();
  }
  virtual ~AncfContact() {}

  double stiffness = 0.0;
  double damping = 0.0;
  double friction = 0.0;
  double slip_speed = 0.01;
  int samples = 1;

protected:
  virtual void DeclareParameters() override;
};

/*!
@brief An ANCF tire: a layered shell body (body::Ancf, element
layered_shell, typically on surface revolved with clamped_edge x), inflated
by a pressure and in contact with the terrain node by node (the block ancf of
tire_type ancf, see tire::Base)

\par Pressure
The pressure p acts on the mid-surface along \f$\underline{r}_x \times
\underline{r}_y\f$ as it deforms (a follower load), as the generalized
forces of the shell's elastic coordinates
(body::Ancf::AddPressureForces). The air's pressure on the rim, which with
the tire closes the air's volume, is the opposite of the pressure's wrench on
the tire, and both act on the tire's reference frame, which the rim carries
rigidly; so they cancel and neither is applied.

\par Contact
Each node's outer point \f$\underline{p} = \underline{r} +
\frac{t}{2}\underline{r}_z\f$ (t the thickest element at the node; a
material point of the shell, linear in its coordinates) touches the
terrain: the plane tangent to it under the point (terrain::Base::Query),
flat ground z = 0 with the normal +z (into the ground, z down) without
terrains. At depth \f$\delta = (\underline{p} - \underline{s}) \cdot
\underline{n} > 0\f$ the normal force is \f$f_n = k\delta + c\dot\delta\f$,
not less than zero, and the friction \f$-\mu f_n
\tanh(|\underline{v}_t| / v_s)\,\underline{v}_t / |\underline{v}_t|\f$,
\f$\underline{v}_t\f$ the point's velocity across the normal. With samples n
greater than 1, the points are those of a grid n times as fine as the
nodes', on the outer face of the elements (\f$\underline{r} +
\frac{t}{2}\underline{r}_z\f$ at their places in the elements, t the thickest
element at the point), each with \f$1/n^2\f$ of the stiffness and damping;
on a bicubic shell (interpolation bicubic) they lie on its smooth surface.
The force
\f$\underline{f} = -f_n\underline{n} + \underline{f}_t\f$ reaches the
shell's elastic coordinates (body::Ancf::AddLayeredNodeForce) and, as the
wrench \f$(\underline{f}, \underline{p} \times \underline{f})\f$, its
reference frame.
*/
class AncfTire : public parameter::List {
public:
  AncfTire() {
    DeclareParameters();
  }
  virtual ~AncfTire() {}

  std::string tire_body;
  double pressure = 0.0;
  AncfContact contact;

  /*! \brief check the parameters; \p owner names the tire in messages */
  void Prepare(const std::string& owner) const;
  /*! \brief find the tire body in \p assembly */
  void Connect(const std::string& owner, Assembly* assembly);
  /*! \brief apply the pressure and the contact, for the state \p y */
  void Apply(Context* context, const double* y);
  /*! \brief add the tangents of the pressure and of the contact at the
   * state \p y of the last Apply (see Tangents): the pressure's stiffness
   * and the contact's stiffness and damping of the shell's elastic
   * coordinates (Tangents::AddElasticBlock), and the contact's couplings of
   * them with the tire's reference frame and of the frame with itself. The
   * terrain is taken as its tangent plane under each point; true */
  bool AddTangents(Context* context, const double* y, Tangents& tangents);
  /*! \brief the contact force and the number of nodes in contact of the
   * last Apply, for a checkpoint (see tire::Base::Checkpoint) */
  void Checkpoint(shift::core::checkpoint::Archive& archive);

  body::Ancf* get_body() const {
    return body_;
  }
  /*! \brief the sum of the contact forces on the tire in the last
   * evaluation, in the fixed frame */
  const ksl_vec3_t& get_contact_force() const {
    return contact_force_;
  }
  /*! \brief the number of nodes (or samples) in contact in the last
   * evaluation */
  int get_contact_nodes() const {
    return contact_nodes_;
  }

protected:
  virtual void DeclareParameters() override;

private:
  body::Ancf* body_ = nullptr;
  int load_index_ = -2; //!< see Context::GetBodyLoadIndex, -2: unresolved
  std::vector<double> forces_; //!< the elastic generalized forces
  ksl_vec3_t contact_force_ = {{0.0, 0.0, 0.0}};
  /*! the contact points with samples > 1: an element, the place in it and
   * the offset along r_z */
  struct Sample {
    unsigned int element = 0;
    double xi = 0.0, zeta = 0.0, z = 0.0;
  };
  std::vector<Sample> samples_;
  /*! make samples_ for the body */
  void MakeSamples();
  /*! a contact point: its place and velocity in the fixed frame, the
   * terrain's normal under it, the force on it, its share of the stiffness,
   * the normal force and rate, and the sliding velocity and speed */
  struct PointContact {
    double z = 0.0;
    ksl_vec3_t p, velocity, normal, f, sliding;
    double share = 1.0, rate = 0.0, f_n = 0.0, speed = 0.0;
  };
  /*! evaluate contact point \p i (a node, or a sample) for the frame's
   * displacement \p D and twist \p v_r; false if it does not press */
  bool EvaluatePoint(Context* context, unsigned int i, const double* eta,
                     const double* eta_dot, const ksl_SE3_t& D,
                     const ksl_screw_t& v_r, PointContact* point) const;
  /*! the matrices of AddTangents */
  SparseSymmetric stiffness_, damping_;
  int contact_nodes_ = 0;
};

} // namespace tire
} // namespace force_module
} // namespace core
} // namespace shift

#endif
