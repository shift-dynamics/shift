#ifndef SHIFT_CORE_DEM_GRAVITY_H_
#define SHIFT_CORE_DEM_GRAVITY_H_

#include <array>
#include <cstdint>
#include <vector>

namespace shift {
namespace core {
namespace dem {

struct SelfGravity;

/*!
@brief the gravity of the particles on each other (Settings::self_gravity), on
the CPU, as the GPU computes it (gpu_gravity.h, gravity_*.comp): the
accelerations of the particles anchored at anchor (cell, template) with offset
in the cell, of cell width cell, the templates' masses mass (negative for
frozen particles, which attract as their absolute value)

Either every pair is summed (SelfGravity::opening 0), each particle the others
in index order; or the particles are sorted along a Morton curve and a
Barnes-Hut tree of them is built and walked, as follows.

The keys: the anchors' least and greatest cells along each axis, and the
cells from the least, shifted right until the widest range fits in 21
bits, interleaved into a 63-bit Morton key (x in the lowest bit), so that
few particles share a key. The
particles are sorted by key, stably, so that particles of one key keep the order
of their indices.

The tree: the binary radix tree of the sorted keys of Karras (Maximizing
parallelism in the construction of BVHs, octrees, and k-d trees, HPG 2012):
internal node i of the n - 1 covers a range of the sorted particles from i,
split where the keys' common prefix ends; a key's ties are broken by the
index in the order. Its leaves are the particles.

The nodes, from the leaves up: the mass M, the center of mass c, the
traceless quadrupole \f$Q = \sum m (3 \underline{x}\underline{x}^T - x^2
I)\f$ about c and the bounding box of its particles' centers, combined from
its left child and then its right child,
\f$Q = \sum_k Q_k + m_k (3 \underline{d}_k \underline{d}_k^T - d_k^2 I)\f$
with \f$\underline{d}_k = \underline{c}_k - \underline{c}\f$; positions are
floats from the least cell. Its distance of opening is
\f$l/\theta + \delta\f$ (Barnes' criterion with the offset of the
center), of its box's longest side l, the opening angle \f$\theta\f$ and
\f$\delta\f$ the distance of c from the box's center.

The walks (after Bonsai: Bedorf, Gaburov and Portegies Zwart, J. Comput.
Phys. 231, 2012): the particles walk the tree in groups, the nodes of at most
kGravityGroup particles whose parent has more (or the root), and the leaves
whose parent has more. A group's walk judges each node against the box of
its particles' centers. A node whose box is apart from the group's and whose
center of mass is farther than \f$l/\theta + \delta\f$ from the group's
box is far; a near node of at most kGravityBucket particles, or a leaf, is
near and its particles are pairs; a larger near node is opened. The walk takes
up to kGravityGroup nodes at a time off the top of a stack, in the order of
the stack, and appends their far nodes, pairs and children (the left, then
the right) in that order. Each particle of the group then sums the far nodes,
\f$g M \underline{d} / (d^2 + \epsilon^2)^{3/2} + g (Q \underline{r} / r^5 -
\tfrac{5}{2} (\underline{r}^T Q \underline{r}) \underline{r} / r^7)\f$
with \f$\underline{d} = \underline{c} - \underline{x} = -\underline{r}\f$,
the monopole and the quadrupole, in their order, and the pairs but itself,
as point masses at their positions from the least cell, in theirs, and
adds the two sums.
*/
void SelfGravityAccelerations(
  const SelfGravity& settings, float cell,
  const std::vector<std::array<int32_t, 4>>& anchor,
  const std::vector<std::array<float, 4>>& offset,
  const std::vector<std::array<float, 4>>& mass,
  std::vector<std::array<float, 4>>& acceleration);

/*! \brief the most nodes the walk of a group keeps to visit (in shared
 * memory on the GPU); more is an error */
const uint32_t kGravityStackRoom = 4096;
/*! \brief the most particles of a group that walk the tree together, and
 * the most particles of a near node summed as pairs (gravity_walk.comp) */
const uint32_t kGravityGroup = 64;
const uint32_t kGravityBucket = 16;
/*! \brief the bits of each axis of the Morton keys */
const uint32_t kMortonBits = 21;

} // namespace dem
} // namespace core
} // namespace shift

#endif
