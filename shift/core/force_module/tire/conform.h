#ifndef SHIFT_FORCEMODULE_TIRE_CONFORM_H_
#define SHIFT_FORCEMODULE_TIRE_CONFORM_H_

#include <string>

#include "shift/core/parameter/list.h"

namespace shift {
namespace core {
namespace force_module {
namespace tire {

/*!
@brief how the viewer draws a tire of a tire model (Fiala, Iowa, PAC2002)
conforming to the ground: its tread flattened onto the terrain over the
contact patch and sheared across it by the lateral force, rather than the
undeformed mesh passing through the ground. Only the drawing: the tire's
forces are those of its model.

The tire's mesh (geometry, of the wheel body) is deformed in the wheel's
coordinates as a ring of nodes around the wheel's axis (y), nodes around
it at the radius of the unloaded tire, each moved:
- toward the axis, onto the terrain under it, where the undeformed tread
  would be below the ground: the ground is the plane of the contact at the
  tire's deflection (its output, or the depth of the wheel's disc), with the
  terrain's own shape under the patch added;
- across, by the brush model's lateral deflection of the tread along the
  patch, \f$v(x) = \min((a - x) \tan|\alpha|, \mu q_z(x) / c_p)\f$ with the
  parabolic pressure \f$q_z(x) = \frac{3 F_z}{4 a}(1 - x^2/a^2)\f$ and
  \f$c_p = C_{F\alpha} / (2 a^2)\f$ (Pacejka, Tire and Vehicle Dynamics, 3rd
  ed., 2012, section 3.2), scaled so that \f$c_p \int v\,dx\f$ is the tire's
  lateral force, toward it; a its half length \f$\sqrt{2 R \delta -
  \delta^2}\f$, the chord of the unloaded tire at the deflection \f$\delta\f$.

Each vertex takes the nodes' displacements by the uniform Catmull-Rom
spline around the wheel (C1, through the nodes), times a weight that is 0 out to rim_radius plus bead_margin and rises
smoothly (smoothstep, C1) to 1 at the unloaded radius, so that the rim
does not move at all and the sidewall blends into it without a
crease; the sidewalls bulge out by bulge times the tread's radial
deflection, most at mid height.

\code
{"type": "tire", "tire_type": "fiala", "wheel_body": "wheel",
 "fiala": {...}, "conform": {"geometry": "tire", "rim_radius": 0.25,
                                    "bead_margin": 0.005}}
\endcode
"conform": true is the same as "conform": {}. Where the rim and the tire
are one mesh, rim_radius is the radius of the rim's flange in it; where
they are separate geometries, geometry names the tire's alone. A ring tire
(RingTire) takes geometry, rim_radius, bead_margin and bulge from conform
for its drawing (its own rim_radius by default).
*/
class Conform : public parameter::List {
public:
  Conform() {
    DeclareParameters();
  }
  virtual ~Conform() {}

  std::string geometry;    //!< the wheel body's mesh drawn; "" all of them
  double rim_radius = 0.0; //!< m; 0: 0.6 of the unloaded radius
  double bead_margin = 0.0; //!< m past rim_radius that does not deform
  double bulge = 0.25;     //!< of the tread's radial deflection
  int nodes = 96;          //!< around the wheel

  /*! \brief check the parameters; \p owner names the tire in messages */
  void Prepare(const std::string& owner) const;

protected:
  virtual void DeclareParameters() override;
};

} // namespace tire
} // namespace force_module
} // namespace core
} // namespace shift

#endif
