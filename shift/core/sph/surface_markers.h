#ifndef SHIFT_CORE_SPH_SURFACE_MARKERS_H_
#define SHIFT_CORE_SPH_SURFACE_MARKERS_H_

#include <array>
#include <functional>

#include "shift/core/sph/sph.h"

namespace shift {
namespace core {
namespace sph {

/*! \brief z (down) of a surface under x, y, such as that of a terrain, in
 * the frame of the positions; NaN where there is none */
typedef std::function<double(double, double)> SurfaceZ;

/*!
@brief fixed wall markers under a surface, such as the bed and banks of a
river under the water

On the columns of a lattice of spacing over x[0] to x[1] and y[0] to y[1]
(their centres at x[0] + (i + 1/2) spacing, likewise in y), the markers of a
column lie under the surface z_s of its centre, from half a spacing under it
in steps of spacing, down to layers spacings under the deepest surface of the
columns within layers of it,

\f[
z_s + \left( k + \tfrac{1}{2} \right) s, \quad
k = 0, 1, \ldots, \left\lceil \frac{\max_{|i' - i|, |j' - j| \le l}
z_s(i', j') - z_s}{s} \right\rceil + l - 1,
\f]

so that a steep bank is a wall l layers thick with no gaps between its
columns, as the floor is. Only the columns whose surface is at or under top
(z down: z_s >= top) have markers, so the dry ground far above the liquid
costs nothing; NaN top for all of them, as for a column without a surface.
The markers have material's density; returns their number.
*/
size_t AddSurfaceMarkers(const SurfaceZ& surface_z,
                         const std::array<double, 2>& x,
                         const std::array<double, 2>& y, double top,
                         double spacing, long layers,
                         const Material& material, State& state);

/*!
@brief leave out the particles of state that are inside x[0] to x[1] and
y[0] to y[1] and less than half a spacing above the surface (z > z_s -
spacing / 2, z down), such as the water a fill box places in the banks of a
river; the rest keep their order, and their ids are renumbered from 0 in it

State holds particles only, no markers (as State::AddLiquidBox leaves it).
Returns the number of particles left out.
*/
size_t RemoveUnderSurface(const SurfaceZ& surface_z,
                          const std::array<double, 2>& x,
                          const std::array<double, 2>& y, double spacing,
                          State& state);

} // namespace sph
} // namespace core
} // namespace shift

#endif
