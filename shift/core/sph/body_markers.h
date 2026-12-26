#ifndef SHIFT_CORE_SPH_BODY_MARKERS_H_
#define SHIFT_CORE_SPH_BODY_MARKERS_H_

#include <string>
#include <vector>

#include "ksl/SE3.h"
#include "shift/core/sph/sph.h"

namespace shift {
namespace core {
namespace collision_geometry {
class Base;
}
namespace sph {

/*!
@brief the markers of a body (State::AddBodyMarker), from its collision
geometry at body_pose (the pose of the body's origin)

On a lattice of spacing along the axes of each geometry, the points inside it
that lie within layers spacings of its outside along an axis (a shell layers
deep), and points half a spacing under its surface along each axis from both
sides (on the surface where the body is thinner), so that the particles meet
the body at its surface, as they meet the walls. The markers are in the
coordinates of the body's origin, with material's density; returns their
number. where begins the messages of the exceptions, such as of a geometry
that is unbounded or too large for markers at this spacing.
*/
size_t AddBodyMarkers(
  const ksl_SE3_t& body_pose,
  const std::vector<shift::core::collision_geometry::Base*>& geometry_list,
  uint32_t body, double spacing, long layers, const Material& material,
  const std::string& where, State& state);

} // namespace sph
} // namespace core
} // namespace shift

#endif
