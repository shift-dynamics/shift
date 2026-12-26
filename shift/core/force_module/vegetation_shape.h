#ifndef SHIFT_FORCEMODULE_VEGETATION_SHAPE_H_
#define SHIFT_FORCEMODULE_VEGETATION_SHAPE_H_

#include <vector>

#include "ksl/vec3.h"

namespace shift {
namespace core {
namespace vegetation {

/*!
@brief a sphere of a member's foliage, of center and radius in the member's
coordinates: the shape bodies touch, which follows foliage to one side of the
member, as the capsules about its center line cannot; the bend carries its
center with the member's cross section (Bent)
*/
struct Lobe {
  ksl_vec3_t center = {{0.0, 0.0, 0.0}};
  double radius = 0.1;
};

/*!
@brief a bending member of a plant (a stem, or a branch of a tree), in the
coordinates of its plant's mesh or in the inertial frame

The member leaves its base along axis, a unit vector, for length. side and
other are unit vectors normal to axis and to each other: the bend's two
coordinates are rotations about them. radius is the reach of its foliage
that bodies touch, blend_radius that of the drawn mesh it bends. lobes, if
any, are the spheres that hold its foliage, which bodies touch in place of
the capsules of radius along it (Lobe).
*/
struct Member {
  ksl_vec3_t base = {{0.0, 0.0, 0.0}};
  ksl_vec3_t axis = {{0.0, 0.0, -1.0}};
  ksl_vec3_t side = {{1.0, 0.0, 0.0}};
  ksl_vec3_t other = {{0.0, 1.0, 0.0}};
  double length = 1.0;
  double radius = 0.5;
  double blend_radius = 1.0;
  std::vector<Lobe> lobes;
};

/*! samples of Curve along a member */
constexpr int kCurveSamples = 16;

/*!
@brief the shape of a bent member

The bend theta = theta_1 side + theta_2 other is the rotation, about the
member's base, that carries its axis to its chord (from the base to the tip):
its direction is the axis the member turns about, its magnitude the angle,
exactly, however large. The center line turns along the member as
\f[
\phi(u) = \psi \, h(u), \qquad h(u) = 3u^2 - 2u^3, \qquad u = s / L
\f]
about the same axis: no slope at the base (where it is fixed) and none of
the curvature at either end, so that the bent mesh is smooth through the base
and the tip (a C2 center line). The tip's slope psi is that whose chord makes
the angle |theta| (TipSlope). Along the center line,
\f[
\underline{p}(u) = \underline{b} + L \int_0^u \left( \cos\phi \,
\underline{a} + \sin\phi \, \underline{m} \right) du', \qquad \underline{m} =
\underline{n} \times \underline{a}
\f]
with the integrals sampled at kCurveSamples + 1 points and interpolated by
cubic Hermite polynomials on their derivatives, cos phi and sin phi (C1).
*/
struct Curve {
  ksl_vec3_t normal = {{1.0, 0.0, 0.0}};   /*!< the unit axis of the turn */
  ksl_vec3_t sideways = {{0.0, 1.0, 0.0}}; /*!< normal x axis */
  double angle = 0.0;                      /*!< |theta| */
  double tip_slope = 0.0;                  /*!< psi */
  double c[kCurveSamples + 1] = {};        /*!< int_0^u cos phi */
  double s[kCurveSamples + 1] = {};        /*!< int_0^u sin phi */
};

/*! \brief the angle of the chord of a center line whose tip has slope
 * tip_slope (Curve) */
double ChordAngle(double tip_slope);

/*! \brief the tip's slope psi of a center line whose chord makes the angle
 * chord_angle (at most 1.5 rad), the inverse of ChordAngle */
double TipSlope(double chord_angle);

/*! \brief the center line of member bent by (theta_1, theta_2) */
void MakeCurve(const Member& member, double theta_1, double theta_2,
               Curve& curve);

/*! \brief a point of the center line at u = s / L (beyond the tip it goes
 * on straight, along the tip's tangent; before the base, along the axis),
 * and the rotation of its cross section: the angle about curve.normal */
void CurvePoint(const Member& member, const Curve& curve, double u,
                ksl_vec3_t& point, double& turn);

/*! \brief where the bend carries x, a point of the member's mesh, unweighted:
 * its cross section at u = (x - b) . a / L turned with the center line */
void Bent(const Member& member, const Curve& curve, const ksl_vec3_t& x,
          ksl_vec3_t& moved);

/*! \brief the weight of member's bend at x, by rho, the distance of x from
 * the axis: 1 within the foliage's reach (radius; half of blend_radius if
 * that is no more than radius), so that the foliage moves with its branch as a whole, then
 * 1 - (10 q^3 - 15 q^4 + 6 q^5) of q = (rho - radius) / (blend_radius -
 * radius), and 0 beyond blend_radius (C2). For a member with lobes, the
 * foliage within them instead, which moves with it as a whole, so that the
 * foliage of another member near its axis follows that member alone: each
 * lobe weighs x by the same falloff of q = (its distance beyond the lobe) /
 * (blend_radius - radius), and the weight is their union 1 - prod(1 - w)
 * (C2) */
double Weight(const Member& member, const ksl_vec3_t& x);

/*!
@brief x moved by the bends of members (their curves, by index): the sum of
their weighted displacements over a smooth maximum of 1 and the sum of the
weights,
\f[
\underline{x}' = \underline{x} + \frac{\sum_i w_i (\underline{x}_i' -
\underline{x})}{\tfrac{1}{2}\left(1 + W + \sqrt{(W - 1)^2 + \delta^2}\right)},
\qquad W = \sum_i w_i
\f]
so that members that overlap share the mesh between them and the rest stays
where it is, with no edge (C1 throughout); with delta = 0.02, a point of
one member's foliage alone (W = 1) moves 99 % of its bend. Members whose
angle is 0 are skipped.
*/
void Deform(const std::vector<Member>& members,
            const std::vector<Curve>& curves, const ksl_vec3_t& x,
            ksl_vec3_t& moved);

/*! \brief the member of members whose foliage x is: the one whose segment,
from its base along its axis for its length, is nearest x, of those x lies
past the base of; -1 if x lies before every base */
int FoliageOwner(const std::vector<Member>& members, const ksl_vec3_t& x);

/*!
@brief lobes for foliage, points in a member's coordinates: count clusters
of them (fewer, one for each points_per_lobe points at least, if there are
few points), by Lloyd's iterations of k-means (Lloyd 1982, "Least squares
quantization in PCM", IEEE Trans. Information Theory 28(2):129-137) from
seeds placed by farthest-point sampling, the first the point farthest from
base, so that the result depends on the points alone; each lobe centered on
the mean of its cluster, with the radius that holds share of its points (at
least min_radius); none for no points
*/
void FitLobes(const std::vector<ksl_vec3_t>& points, const ksl_vec3_t& base,
              int count, int points_per_lobe, double share, double min_radius,
              std::vector<Lobe>& lobes);

/*! \brief Deform and its Jacobian, by central differences over step, by
 * columns: jacobian[k] = d moved / d x_k */
void DeformJacobian(const std::vector<Member>& members,
                    const std::vector<Curve>& curves, const ksl_vec3_t& x,
                    double step, ksl_vec3_t& moved, ksl_vec3_t jacobian[3]);

} // namespace vegetation
} // namespace core
} // namespace shift

#endif
