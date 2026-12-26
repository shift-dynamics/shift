#ifndef SHIFT_CORE_SPH_SURFACE_MARKERS_H_
#define SHIFT_CORE_SPH_SURFACE_MARKERS_H_

#include <array>
#include <functional>
#include <vector>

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
The markers have material's density; returns their number. If columns is
not null, it gets the number of markers of each column, j nx + i over the
nx by ny columns, in the order the markers are added (0 for a column with
none), so that MoveSurfaceMarkers can follow a surface that changes.
*/
size_t AddSurfaceMarkers(const SurfaceZ& surface_z,
                         const std::array<double, 2>& x,
                         const std::array<double, 2>& y, double top,
                         double spacing, long layers,
                         const Material& material, State& state,
                         std::vector<uint32_t>* columns = nullptr);

/*!
@brief fixed wall markers around the sides of the box x[0] to x[1], y[0] to
y[1], outside it, that close the liquid in the box where the surface runs on
beyond it, such as a river's bed past the stretch of it that the liquid
fills

On the lattice of spacing of AddSurfaceMarkers, continued outside the box,
the columns of the layers rows next to each side (and the corners), from
half a spacing under top down to layers spacings under the surface of the
column, so that the wall meets the floor's markers with no gap; a column
whose surface is above top (z_s < top, z down), such as a bank higher than
the liquid reaches, has none. top must be finite. The markers have
material's density; returns their number.
*/
size_t AddWallMarkers(const SurfaceZ& surface_z,
                      const std::array<double, 2>& x,
                      const std::array<double, 2>& y, double top,
                      double spacing, long layers, const Material& material,
                      State& state);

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
