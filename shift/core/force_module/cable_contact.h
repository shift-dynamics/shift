#ifndef SHIFT_FORCEMODULE_CABLE_CONTACT_H_
#define SHIFT_FORCEMODULE_CABLE_CONTACT_H_

#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "ksl/vec3.h"

#include "shift/core/force_module/base.h"
#include "shift/core/sparse_symmetric.h"

namespace shift {
namespace core {

namespace body {
class Ancf;
class Base;
} // namespace body
namespace collision_geometry {
class Base;
class Sphere;
} // namespace collision_geometry

namespace force_module {

/*!
@brief contact along an ANCF cable or beam (body::Ancf of element cable,
beam or shear_beam) with the terrain and with the collision geometry of
rigid bodies: a hose on the ground, a rope over a sheave, a belt on a pulley

\par Points
Each element carries samples points on its axis, at \f$\xi = (s +
\frac{1}{2})/n\f$, \f$s = 0, \dots, n - 1\f$, each the centre of a sphere of
the radius (by default the section's, or that of a circle of its area). A
point carries \f$l/n\f$ of the cable's length l of an element, so the
stiffness and damping are per length of cable, and the contact does not
change with the number of elements.

\par Law
A sphere that reaches into the terrain (the plane tangent to it under the
point, terrain::Base::Query; the ground z = 0 without terrains) or into a
collision geometry of one of the bodies (collision_geometry::TestContact)
by the depth \f$\delta\f$, along the unit normal \f$\underline{u}\f$ out of
the obstacle, with the velocity \f$\underline{v}\f$ of the point relative
to the obstacle's material point there, has the normal force
\f[
f_n = \frac{l}{n} (k \delta + c \dot\delta), \quad \dot\delta =
-\underline{u} \cdot \underline{v},
\f]
not less than zero (as the ANCF tire's contact, tire::AncfTire), and the
friction \f$-\mu f_n \tanh(|\underline{v}_t| / v_s)\,\underline{v}_t /
|\underline{v}_t|\f$, \f$\underline{v}_t\f$ the part of \f$\underline{v}\f$
across \f$\underline{u}\f$. The force \f$\underline{f} = f_n \underline{u} +
\underline{f}_t\f$ acts on the cable at the point of the axis (its elastic
coordinates, body::Ancf::AddAxisForce, and the wrench \f$(\underline{f},
\underline{p} \times \underline{f})\f$ on its reference frame), and
\f$-\underline{f}\f$ on the body along the same line, so the pair carries no
moment: the moment of the friction about the cable's axis, which a cable
cannot carry, is left out.

\par Tangents
AddTangents gives the stiffness and damping of each point in contact for
the normal as it is: of the cable's elastic coordinates, of its reference
frame and of the body, and their couplings.

Outputs: normal_force (the total), contacts (the points in contact) and depth
(the deepest).

JSON (SI units):
\code
{"type": "cable_contact", "name": "hose_contact", "body": "hose",
 "bodies": ["sheave"], "terrain": true, "samples": 4,
 "stiffness": 1e6, "damping": 100, "friction": 0.5}
\endcode
*/
class CableContact : public Base {
public:
  CableContact();
  CableContact(std::string name);
  virtual ~CableContact() override;

  static std::unique_ptr<CableContact> Create();
  static bool is_registered() {
    return registered_;
  }

  void Connect() override;
  void Load() override;
  void Service(const double* y, double* dy) override;
  void UpdateOutputs(double t, const double* y) override;
  /*! \brief the stiffness and damping of the forces of the points in
   * contact (see Tangents): of the cable's elastic coordinates
   * (Tangents::AddElasticBlock), of them with the cable's reference frame
   * and with the bodies, and of the frame and the bodies with each other */
  bool AddTangents(const double* y, Tangents& tangents) override;

  double get_normal_force() const {
    return normal_force_;
  }
  int get_contacts() const {
    return int(contacts_);
  }
  double get_depth() const {
    return depth_;
  }
  /*! \brief the radius of the spheres on the axis */
  double get_radius() const {
    return sphere_radius_;
  }

protected:
  void DeclareParameters() override;

private:
  static bool registered_;

  /*! \brief the forces at the points in contact for the state \p y, applied
   * if apply, and their stiffness and damping added to tangents unless it is
   * null */
  void Evaluate(const double* y, bool apply, Tangents* tangents);

  /* keys */
  std::string body_name_;
  std::vector<std::string> body_names_;
  bool terrain_ = true;
  double radius_ = 0.0;
  int samples_ = 4;
  double stiffness_ = 0.0;
  double damping_ = 0.0;
  double friction_ = 0.0;
  double slip_speed_ = 0.01;

  body::Ancf* cable_ = nullptr;
  int cable_load_ = -2;
  std::vector<body::Base*> bodies_;
  std::vector<int> body_loads_;
  std::vector<collision_geometry::Base*> geometry_;
  std::vector<size_t> geometry_body_;
  /*! the sphere of a point, tested against the geometry */
  std::unique_ptr<collision_geometry::Sphere> probe_;
  double sphere_radius_ = 0.0;
  /*! the points: element, place in it, and the map of the elastic
   * coordinates to the point (body::Ancf::AxisPointMap), constant */
  struct Sample {
    unsigned int element = 0;
    double xi = 0.0;
    std::vector<std::pair<unsigned int, ksl_vec3_t>> map;
  };
  std::vector<Sample> samples_list_;
  double share_ = 0.0; //!< the length of cable of a point
  void MakeSamples();

  std::vector<double> forces_; //!< the elastic generalized forces
  SparseSymmetric stiffness_matrix_, damping_matrix_;
  double normal_force_ = 0.0, contacts_ = 0.0, depth_ = 0.0;
};

} // namespace force_module
} // namespace core
} // namespace shift

#endif
