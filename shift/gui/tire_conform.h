#ifndef SHIFT_GUI_TIRE_CONFORM_H_
#define SHIFT_GUI_TIRE_CONFORM_H_

#include <cstdint>
#include <vector>

#include "ksl/vec3.h"

namespace shift {
namespace gui {

/*!
@brief the deformation of a tire's mesh conforming to the ground
(shift::core::force_module::tire::Conform), in the wheel's coordinates: the
wheel spins about y through the origin, z down.

The deformation is carried by nodes on the unloaded tread, nodes around
the wheel (angle \f$\phi_i = 2\pi i / n\f$ from x toward z) at three places
across it (y = -w, 0, w about the tread's middle). Each node has two
scalars: t, its move toward the axis, and v, its move across the ground
along the shear direction. A vertex takes them by the uniform Catmull-Rom
spline around the wheel (C1, through the nodes) and the quadratic through
the three nodes across (y clamped to the tread), times its radial weight,
0 out to the rim radius and its bead, rising C1 (as q times a smoothstep)
from there and then as q, the share of the way from the bead to the
unloaded radius, so that the rim does not move and a tread pushed in as far
as the bead compresses the carcass under it without passing inside the
bead. It
moves by \f$-t\,\underline{u}\f$, its own direction from the axis, by
\f$v\,\underline{s}\f$, and, on the sidewalls, out along y by bulge t
times the sine bump that is 1 halfway up the sidewall. Last, a vertex left
below the ground is lifted onto it along \f$\underline{u}\f$, smoothly (a
smooth maximum), so that no part of the tread passes through the ground.
*/
struct TireConformShape {
  int nodes = 96;
  int across_count = 3; /*!< nodes across the tread */
  double unloaded_radius = 0.0;
  double rim_radius = 0.0;
  /*! past rim_radius, the rim's flange and the tire's bead: the radial
   * weight is 0 out to rim_radius + bead */
  double bead = 0.0;
  double middle = 0.0;     /*!< y of the tread's middle */
  double half_width = 0.0; /*!< of the tread, from the mesh */
  double bulge = 0.25;
  /*! of each vertex: the node at the start of its span around the wheel,
   * its place s in the span (0 to 1), its place across, its radial weight,
   * its signed sidewall bump (0 on the tread and the rim), and its
   * direction from the axis */
  std::vector<int32_t> span;
  std::vector<float> along;
  std::vector<float> across;
  std::vector<float> weight;
  std::vector<float> side;
  std::vector<ksl_vec3_t> direction;
  std::vector<ksl_vec3_t> rest;
};

/*! \brief the shape of the vertices rest (wheel coordinates) of a tire of
 * the unloaded radius, the rim radius, bulge and nodes around */
TireConformShape MakeTireConformShape(const std::vector<ksl_vec3_t>& rest,
                                      double unloaded_radius,
                                      double rim_radius, double bulge,
                                      int nodes, int across = 3,
                                      double bead = 0.0);

/*! \brief the tire's contact at the time shown, in the wheel's coordinates */
struct TireConformContact {
  bool in_contact = false;
  ksl_vec3_t down = {{0.0, 0.0, 1.0}}; /*!< unit, into the ground */
  /*! unit, the direction of travel along the ground (the w frame's x,
   * turned around when the wheel rolls backward) */
  ksl_vec3_t heading = {{1.0, 0.0, 0.0}};
  /*! the distance from the axis to the ground along down at the middle of
   * the patch: the unloaded radius less the deflection */
  double ground = 0.0;
  /*! the ground's distance at each node, ground plus the terrain's shape
   * under the node; empty: the plane */
  std::vector<double> node_ground;
  /*! the lateral force, along the w frame's y (down x heading of the w
   * frame, SAE), the normal force, the slip angle (rad) and the brush
   * model's cornering stiffness and friction; with no cornering stiffness
   * there is no shear */
  double lateral_force = 0.0;
  double normal_force = 0.0;
  double slip_angle = 0.0;
  double cornering_stiffness = 0.0;
  double friction = 0.0;
  /*! the w frame's y in the wheel's coordinates, unit */
  ksl_vec3_t lateral = {{0.0, 1.0, 0.0}};
};

/*! \brief the rest point of node (i, j), j = 0 to across_count - 1
 * across */
ksl_vec3_t TireConformNodePoint(const TireConformShape& shape, int i, int j);

/*! \brief the brush model's lateral deflection of the tread at xi = x / a
 * along the patch (1 at the leading edge, -1 at the trailing), of half
 * length a, before its scaling to the force: \f$\min((1 - \xi) a
 * \tan|\alpha|, \frac{3 \mu F_z a}{2 C_{F\alpha}} (1 - \xi^2))\f$ (Pacejka,
 * Tire and Vehicle Dynamics, 3rd ed., section 3.2: \f$\mu q_z / c_p\f$ with
 * \f$c_p = C_{F\alpha} / (2 a^2)\f$); 0 outside the patch */
double TireBrushDeflection(double xi, double a, double slip_angle,
                           double normal_force, double cornering_stiffness,
                           double friction);

/*! \brief the nodes' moves t (toward the axis) and v (across),
 * across_count n each, node (i, j) at across_count i + j */
void TireConformNodes(const TireConformShape& shape,
                      const TireConformContact& contact,
                      std::vector<double>& t, std::vector<double>& v);

/*! \brief the displacement of each vertex, x, y, z of each in turn
 * (SceneMesh::flex_direct coefficients); all zero out of contact */
void TireConformVertices(const TireConformShape& shape,
                         const TireConformContact& contact,
                         std::vector<float>& displacement);

/*! \brief the displacement of each vertex of the nodes' displacements
 * nodes (3 each, wheel coordinates, node (i, j) at across_count i + j): by
 * the Catmull-Rom splines around the wheel (periodic) and across it
 * (clamped), times the vertex's radial weight, the sidewalls bulging by
 * bulge times the radial move; in contact, a vertex left under the ground
 * is lifted onto it (a smooth maximum) */
void TireNodeVertices(const TireConformShape& shape,
                      const TireConformContact& contact,
                      const std::vector<double>& nodes,
                      std::vector<float>& displacement);

} // namespace gui
} // namespace shift

#endif
