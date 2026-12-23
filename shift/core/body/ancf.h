#ifndef SHIFT_BODY_ANCF_H_
#define SHIFT_BODY_ANCF_H_

#include <array>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "ksl/SE3.h"
#include "ksl/mat3x3.h"
#include "ksl/vec3.h"

#include "shift/core/body/flex.h"
#include "shift/core/parameter/array.h"
#include "shift/core/parameter/list.h"

namespace shift {
namespace core {
namespace body {

/*!
@brief the cross-section of an ANCF body. For the cable: a solid circle of
the radius, or the area, the second moment of area (about either axis
through the centroid, the section's bending being the same in all
directions) and the polar moment of area. For the beam: a solid circle of
the radius, a solid rectangle of the width (along the section's
\f$\underline{e}_2\f$) and height (along \f$\underline{e}_3\f$), or the
area, the second moments of area about \f$\underline{e}_2\f$ and
\f$\underline{e}_3\f$ and the torsion constant. The shear-deformable
beam's takes the beam's keys, and shear_coefficients \f$[k_2, k_3]\f$,
its shear stiffnesses \f$k_2GA\f$ along \f$\underline{e}_2\f$ and
\f$k_3GA\f$ along \f$\underline{e}_3\f$ (by default Cowper's for the
circle, \f$6(1 + \nu)/(7 + 6\nu)\f$, and the rectangle, \f$10(1 +
\nu)/(12 + 11\nu)\f$; required with a given area)
*/
class AncfSection : public parameter::List {
public:
  AncfSection() {
    DeclareParameters();
  }
  virtual ~AncfSection() {}

  double radius = 0.0;
  double area = 0.0;
  double second_moment = 0.0;
  double polar_moment = 0.0;
  double width = 0.0;
  double height = 0.0;
  std::vector<double> second_moments;
  double torsion_constant = 0.0;
  std::vector<double> shear_coefficients;

  /*! \brief the area, second moment and polar moment, from the radius
   * (\f$\pi r^2\f$, \f$\pi r^4 / 4\f$, \f$\pi r^4 / 2\f$) or as given;
   * throws if neither is given in full, or both are */
  void Properties(const std::string& owner, double* a, double* i,
                  double* j) const;
  /*! \brief the beam's area, second moments about e_2 and e_3 and torsion
   * constant: of the circle (\f$\pi r^2\f$, \f$\pi r^4 / 4\f$ twice,
   * \f$\pi r^4 / 2\f$), of the rectangle (\f$wh\f$, \f$wh^3/12\f$,
   * \f$hw^3/12\f$ and Saint-Venant's series, RectangleTorsion), or as
   * given; throws unless exactly one of the three is given in full */
  void BeamProperties(const std::string& owner, double* a, double* i2,
                      double* i3, double* j) const;
  /*! \brief Saint-Venant's torsion constant of a solid a by b rectangle,
   * a >= b: \f$\frac{ab^3}{3}(1 - \frac{192}{\pi^5}\frac{b}{a}
   * \sum_{n\,odd} \tanh(n\pi a / 2b) / n^5)\f$ */
  static double RectangleTorsion(double a, double b);

protected:
  virtual void DeclareParameters() override;
};

/*!
@brief an entry of an ANCF body's attachments: the node of the cable that
carries a frame
*/
class AncfAttachment : public parameter::List {
public:
  AncfAttachment() {
    DeclareParameters();
  }
  virtual ~AncfAttachment() {}

  static const std::string get_array_key() {
    return "attachments";
  }

  std::string frame;
  int node = -1;

protected:
  virtual void DeclareParameters() override;
};

/*!
@brief a surface of revolution (the key revolved of surface): a profile of
points (r, y), r the radial offset from rim_radius and y the position along
the body's y axis, revolved about that axis (a tire's carcass from one bead
to the other)
*/
class AncfRevolved : public parameter::List {
public:
  AncfRevolved() {
    DeclareParameters();
  }
  virtual ~AncfRevolved() {}

  double rim_radius = 0.0;
  std::vector<double> profile; /*!< r, y of each point, row by row */

protected:
  virtual void DeclareParameters() override;
};

/*!
@brief the undeformed surface of an ANCF shell other than a flat rectangle
(the key surface)
*/
class AncfSurface : public parameter::List {
public:
  AncfSurface() {
    DeclareParameters();
  }
  virtual ~AncfSurface() {}

  double cylinder = 0.0;
  AncfRevolved revolved;

protected:
  virtual void DeclareParameters() override;
};

/*!
@brief a layer of an ANCF layered shell (the key layers), orthotropic with
its fibre direction at angle from the shell's x in its plane
*/
class AncfLayer : public parameter::List {
public:
  AncfLayer() {
    DeclareParameters();
  }
  virtual ~AncfLayer() {}

  static const std::string get_array_key() {
    return "layers";
  }

  double thickness = 0.0;
  double density = 0.0;
  std::vector<double> youngs_moduli, poisson_ratios, shear_moduli;
  double angle = 0.0;

protected:
  virtual void DeclareParameters() override;
};

/*!
@brief a band of a layered shell across its x (the key regions): elements
elements along x, with their own layers
*/
class AncfRegion : public parameter::List {
public:
  AncfRegion() {
    DeclareParameters();
  }
  virtual ~AncfRegion() {}

  static const std::string get_array_key() {
    return "regions";
  }

  int elements = 0;
  parameter::Array<AncfLayer> layers;

protected:
  virtual void DeclareParameters() override;
};

/*!
@brief A body that deforms by large amounts, described by the absolute nodal
coordinate formulation (ANCF): a cable of gradient-deficient beam elements

Each node \f$i\f$ of the cable has the coordinates of its position
\f$\underline{r}_i\f$ and of its slope \f$\underline{r}_{x,i} = \partial
\underline{r} / \partial x\f$, x the arc length along the undeformed cable,
6 per node. Element k, of length \f$\ell\f$, between nodes a and b,
interpolates them with the cubic Hermite polynomials of \f$\xi = x / \ell\f$
(Gerstmayr and Shabana 2006):

\f[
\underline{r}(\xi) = S_1\underline{r}_a + \ell S_2\underline{r}_{x,a} +
S_3\underline{r}_b + \ell S_4\underline{r}_{x,b}, \quad
S_1 = 1 - 3\xi^2 + 2\xi^3, \; S_2 = \xi - 2\xi^2 + \xi^3, \;
S_3 = 3\xi^2 - 2\xi^3, \; S_4 = \xi^3 - \xi^2
\f]

\par The hybrid with the floating frame
In classical ANCF the nodal coordinates are absolute, and the joints are
constraints on them. Here they are written in the coordinates of the body's
reference frame r, which its parent joint carries and which sits at the root
node (the node nearest r's origin): the elastic coordinates are
\f$\underline{\eta} = \underline{e} - \underline{e}_0\f$, the nodal
coordinates less their values in the undeformed cable, without the root
node's, which repeat the motion of r. A material point is then at
\f$\underline{t}(\xi) + S(\xi)\underline{\eta}\f$, linear in
\f$\underline{\eta}\f$ for any deformation, which is body::Flex's model
exactly: the cable is a Flex whose points are the Gauss points of its
elements (four per element, which integrate \f$\int\rho A S^T S\,dx\f$
exactly), with the masses \f$\rho A \ell w_g\f$ and the translation shapes
\f$S(\xi_g)\f$. Its elastic-elastic mass block \f$M_{ee}\f$ is the constant,
consistent mass matrix of ANCF, and the frame blocks are exact for any
deformation. Every solver, rnca, aba and dca, runs it as any flexible
body, and a cable hung from a moving body needs no constraint.

The root's slope is fixed in r (clamped_root, the default), so that the
cable leaves its joint frame along the frame's direction of the path; with
clamped_root false, it keeps its direction in r but may stretch, one
elastic coordinate. Either way r turns with the root's tangent.

\par Torsion
The gradient-deficient cable has no torsion and no orientation of its own
about its tangent: it is torsionally rigid, turning about its tangent with
its root. The polar mass moment of its section, \f$\rho J\f$ per length, is
a rotary inertia of each Gauss point about its undeformed tangent, fixed in
r, so that the frame-frame block is not singular about the tangent. A node
frame (a joint, force module or sensor on the cable) is carried from the
root along the nodes by the smallest rotations between the tangents
\f$\underline{t} = \underline{r}_x / |\underline{r}_x|\f$ of neighbouring
nodes, a discrete parallel transport: with \f$P(\underline{e}) = R_m
\cdots R_1\f$, \f$R_k\f$ the smallest rotation from the tangent
\f$\underline{u}\f$ of the k-th node of the path to the next's,
\f$\underline{w}\f$,

\f[
R_k = c I + \tilde{\underline{v}} +
\frac{\underline{v}\,\underline{v}^T}{1 + c}, \quad
\underline{v} = \underline{u} \times \underline{w}, \;
c = \underline{u} \cdot \underline{w},
\f]

the frame is turned from its undeformed orientation by
\f$P(\underline{e})P(\underline{e}_0)^T\f$. Each factor turns at
\f$\underline{\omega}_k = \dot{\underline{v}} + (\underline{v} \times
\dot{\underline{v}} - \dot{c}\,\underline{v}) / (1 + c)\f$, and the
product at \f$\underline{\omega} = \underline{\omega}_m + R_m
\underline{\omega}_{m-1,\ldots,1}\f$. The frame is defined however far the
cable turns, unless it folds back on itself between two neighbouring nodes.

\par Elastic forces
The strain energy is that of the elastic line, in the axial strain
\f$\varepsilon = \frac{1}{2}(\underline{r}_x \cdot \underline{r}_x - 1)\f$ and
the curvature \f$\kappa = |\underline{k}|\f$, \f$\underline{k} =
\underline{r}_x \times \underline{r}_{xx} / |\underline{r}_x|^3\f$, each
measured from its undeformed value (so a curved path is free of stress):

\f[
U = \frac{1}{2}\int_0^L \left(EA(\varepsilon - \varepsilon_0)^2 +
EI(\kappa - \kappa_0)^2\right) dx
\f]

(Gerstmayr and Shabana 2006, *Nonlinear Dyn.* 45:109-130). It replaces
\f$-K^{\eta}\underline{\eta}\f$ of body::Flex, by five-point Gauss quadrature
over each element. The forces do not change in a rigid motion, so they are
computed in r. Damping is Kelvin-Voigt: the axial stress is \f$EA(\varepsilon
- \varepsilon_0 + \beta\dot{\varepsilon})\f$, and the bending adds
\f$\beta EI\dot{\underline{k}}\f$ to the bending moment, the rate of the
curvature vector in r (smooth through a straight shape, where the rate of
\f$\kappa\f$ is not), with \f$\beta = 2\zeta / \omega_1\f$ from the
damping_ratio \f$\zeta\f$ and the lowest frequency \f$\omega_1\f$ of the
cable linearized at rest with its root held. A straight cable's modes about
rest are then damped in proportion to their frequency, the lowest by
\f$\zeta\f$; a curved part that turns without straining (relative to r) is
damped too, in proportion to \f$\beta\f$, as the curvature vector turns with
it.

\par The beam
With element beam, each node has, besides its position and slope, an angle
\f$\theta\f$ of its section about the axis, 7 coordinates per node, the
thin (Bernoulli-Euler) beam of Gruber, Nachbagauer, Vetyukov and Gerstmayr
(2013, *Mech. Sci.* 4:279-289): \f$\underline{r}\f$ is interpolated as for
the cable, \f$\theta\f$ linearly. A director \f$\underline{d}\f$ at each
node, fixed in r (the section's \f$\underline{e}_3\f$ at rest, carried from
the root along the nodes by the smallest rotations between their tangents)
and interpolated linearly, gives the section frame: with \f$\ell_a =
|\underline{r}_x|\f$, \f$\underline{e}_1 = \underline{r}_x / \ell_a\f$,
\f$g = \underline{d} \cdot \underline{e}_1\f$, \f$\underline{b}_3 =
(\underline{d} - g\underline{e}_1) / m\f$ (m its norm) and
\f$\underline{b}_2 = \underline{b}_3 \times \underline{e}_1\f$, the section
axes are \f$\underline{e}_2 = c\underline{b}_2 + s\underline{b}_3\f$,
\f$\underline{e}_3 = c\underline{b}_3 - s\underline{b}_2\f$ (c, s of
\f$\theta\f$). The strains are the axial \f$\varepsilon = (\ell_a -
\ell_{a0}) / \ell_{a0}\f$ and the twist and curvatures \f$\kappa_1 =
\theta_x + \tau\f$, \f$\tau = -(\underline{d}_x \cdot \underline{b}_2 -
g\beta_2) / m\f$, \f$\kappa_2 = s\beta_2 - c\beta_3\f$, \f$\kappa_3 =
c\beta_2 + s\beta_3\f$, \f$\beta_i = \underline{r}_{xx} \cdot
\underline{b}_i / \ell_a\f$ (the components of the Darboux vector in the
section axes, \f$\underline{e}_i' = \underline{k} \times \underline{e}_i\f$),
each less its undeformed value and per undeformed length, with the energy
\f$\frac{1}{2}\int(EA\varepsilon^2 + GJ\kappa_1^2 + EI_2\kappa_2^2 +
EI_3\kappa_3^2)\,dS\f$ (the paper's eq. 27). The sections are rigid: their
rotary inertia is Flex's sections (the section's
\f$\rho\,\mathrm{diag}(I_2 + I_3, I_2, I_3)\f$ at each of the four Gauss
points, turned with it), so \f$M_{ee}\f$ changes with the configuration.
The section frame turns at \f$\Phi\dot{\underline{r}}_x +
\dot{\theta}\underline{e}_1\f$, \f$\Phi\underline{x} =
((g/m)(\underline{b}_2 \cdot \underline{x})\underline{e}_1 -
(\underline{b}_3 \cdot \underline{x})\underline{b}_2 + (\underline{b}_2
\cdot \underline{x})\underline{b}_3) / \ell_a\f$; a node frame turns with
its node's section. The frame is singular where the axis turns onto the
director (m = 0); since the directors are fixed in r, that needs a bend of a
quarter turn toward the director relative to the root, and the body then
stops the run with an error. A clamped root fixes the root's slope and
angle.

\par The shear-deformable beam
With element shear_beam, the body is the beam of Nachbagauer, Gruber and
Gerstmayr (2013, *J. Comput. Nonlinear Dyn.* 8:021004; as given by
Bauchau, Han, Mikkola, Matikainen and Gruber 2015, *Multibody Syst. Dyn.*
34:373-389, sect. 2.3.3), whose sections turn and shear and need no
director. Each element has three nodes, at its ends and its middle, each
with the position \f$\underline{r}\f$ of the axis and the slopes
\f$\underline{r}_2\f$, \f$\underline{r}_3\f$ across the section, 9
coordinates, at rest the section's unit axes \f$\underline{e}_2\f$,
\f$\underline{e}_3\f$; with \f$N_c(\xi)\f$ the quadratic Lagrange
polynomials of the nodes, the point (y, z) of the section at \f$\xi\f$ is
\f$\sum_c N_c(\underline{r}_c + y\underline{r}_{2,c} +
z\underline{r}_{3,c})\f$. The section axes are

\f[ \underline{b}_1 = \frac{\underline{r}_2 \times
\underline{r}_3}{|\underline{r}_2 \times \underline{r}_3|}, \qquad
\underline{b}_2 = \frac{\underline{r}_2}{|\underline{r}_2|}, \qquad
\underline{b}_3 = \underline{b}_1 \times \underline{b}_2, \f]

and the strains Simo's (1985): \f$\Gamma_i = \underline{b}_i \cdot
\underline{r}_x\f$ (stretch, and shear along \f$\underline{b}_2\f$ and
\f$\underline{b}_3\f$) and \f$\kappa_1 = \underline{b}_3 \cdot
\underline{b}_2'\f$, \f$\kappa_2 = \underline{b}_1 \cdot
\underline{b}_3'\f$, \f$\kappa_3 = \underline{b}_2 \cdot
\underline{b}_1'\f$ (twist and curvatures), each less its value at rest
and per undeformed length, with the energy \f$\frac{1}{2}\int(EA\Gamma_1^2 +
k_2GA\Gamma_2^2 + k_3GA\Gamma_3^2 + GJ\kappa_1^2 + EI_2\kappa_2^2 +
EI_3\kappa_3^2)\,dS\f$ by two Gauss points per element, and the
deformation of the section \f$\frac{1}{2}\int(EA(E_{22}^2 + E_{33}^2) +
2GAE_{23}^2)\,dS\f$, \f$E_{ab} = \frac{1}{2}(\underline{r}_a \cdot
\underline{r}_b - \delta_{ab})\f$, by three Lobatto points (the nodes).
The section's inertia is that of its points: the mass is constant,
integrated exactly by three Gauss points along each element and four
points across the section at \f$(\pm\sqrt{I_3/A}, \pm\sqrt{I_2/A})\f$.
A node frame turns with its node's section axes. A clamped root fixes its
slopes; unclamped, they may stretch along their directions, two elastic
coordinates.

\par The shell
With element shell, the body is a thin (Kirchhoff-Love) shell of thickness
t: a structured grid of elements over the material coordinates (x, y) of
its mid-surface, each node with \f$\underline{r}\f$,
\f$\underline{r}_x\f$, \f$\underline{r}_y\f$ and
\f$\underline{r}_{xy}\f$, 12 coordinates, interpolated in each element
by the products of the cubic Hermite polynomials in x and in y
(Dmitrochenko and Pogorelov 2003, *Multibody Syst. Dyn.* 10:17-43; the
rectangle of Bogner, Fox and Schmit), so that the surface and its slopes
are continuous across the elements. The elastic coordinates are lengths,
the changes of \f$\underline{r}\f$, \f$h_x\underline{r}_x\f$,
\f$h_y\underline{r}_y\f$ and \f$h_x h_y\underline{r}_{xy}\f$ (h the
sides of an element), so that their mass matrix is well conditioned. With
\f$\underline{a}_1 =
\underline{r}_x\f$, \f$\underline{a}_2 = \underline{r}_y\f$, the normal
\f$\underline{n} = \underline{a}_1 \times \underline{a}_2 / |\cdot|\f$,
the membrane strains \f$\varepsilon_{\alpha\beta} =
\frac{1}{2}(\underline{a}_\alpha \cdot \underline{a}_\beta -
A_{\alpha\beta})\f$ and the changes of curvature
\f$\kappa_{\alpha\beta} = \underline{n} \cdot
\underline{r}_{\alpha\beta} - B_{\alpha\beta}\f$ (capitals at rest),
the strain energy of plane stress is

\f[
U = \frac{1}{2}\int \left(\frac{Et}{1 - \nu^2}\,\Psi(\varepsilon) +
\frac{Et^3}{12(1 - \nu^2)}\,\Psi(\kappa)\right) dA, \quad
\Psi(X) = \nu\,(\mathrm{tr}\,\hat{X})^2 + (1 - \nu)\,
\mathrm{tr}(\hat{X}\hat{X}), \quad \hat{X} = A^{-1}X,
\f]

with A the metric of the undeformed surface, so that a curved undeformed
surface is free of stress. The mass is consistent (four by four Gauss
points per element) and constant; the rotary inertia of the thickness,
\f$\rho t^3/12\f$ per area about the axes in the surface, is fixed in r.
A node frame turns with the node's axes \f$\underline{e}_1 =
\underline{a}_1 / |\underline{a}_1|\f$, \f$\underline{e}_3 =
\underline{n}\f$, \f$\underline{e}_2 = \underline{e}_3 \times
\underline{e}_1\f$, at \f$\underline{\omega} = -(\dot{\underline{c}}
\cdot \underline{e}_2 / |\underline{c}|)\underline{e}_1 -
(\dot{\underline{a}}_1 \cdot \underline{e}_3 /
|\underline{a}_1|)\underline{e}_2 + (\dot{\underline{a}}_1 \cdot
\underline{e}_2 / |\underline{a}_1|)\underline{e}_3\f$, \f$\underline{c}
= \underline{a}_1 \times \underline{a}_2\f$. The root (the node nearest
r) has its position, \f$\underline{r}_x\f$ and \f$\underline{r}_y\f$
fixed in r (clamped_root), or else \f$\underline{r}_x\f$ stretching along
its direction and \f$\underline{r}_y\f$ moving in the undeformed tangent
plane; clamped_edge fixes every coordinate of the nodes of an edge.

\par The layered shell
With element layered_shell, the body is a shear-deformable shell of
orthotropic layers (Yamashita, Valkeapaa, Jayakumar and Sugiyama 2015, *J.
Comput. Nonlinear Dyn.* 10:051012) on the grid of the shell: each node has
\f$\underline{r}\f$ and the transverse slope \f$\underline{r}_z\f$ (the
unit normal at rest), 6 coordinates, interpolated bilinearly,
\f$\underline{r}(\xi, \eta, z) = \sum_c S_c (\underline{r}_c +
z\underline{r}_{z,c})\f$, z through the thickness from the mid-surface; the
elastic coordinates are the changes of \f$\underline{r}\f$ and of
\f$t\underline{r}_z\f$. The Green strains of the gradient \f$[\underline{r}_x\
\underline{r}_y\ \underline{r}_z]\f$, in the natural coordinates, are
transformed to each layer's axes (its fibres at angle from
\f$\underline{R}_x\f$ in the surface), the transverse normal strain taken
from the corners and the transverse shears from the middles of the edges
(ANS), and five enhanced strains per layer (EAS) added, whose parameters
minimize the energy: the energy is quadratic in them, so they are solved
for directly, \f$\underline{\alpha} = -K_\alpha^{-1}\underline{h}\f$, and
the forces are the gradient of the energy so condensed. Each layer is
integrated by 2 x 2 x 2 Gauss points, which are also the mass points (the
mass consistent and exact, the thickness's inertia included). A node frame
turns with \f$\underline{e}_3 = \underline{r}_z / |\underline{r}_z|\f$ and
\f$\underline{e}_1\f$ along the edge to the next node along x (the previous
on the edge x = a), made normal to \f$\underline{e}_3\f$. A clamped root
fixes its \f$\underline{r}\f$ and \f$\underline{r}_z\f$ (or lets
\f$\underline{r}_z\f$ stretch along its direction); with no clamped_edge,
the root's neighbour along x keeps the edge between them in the plane of
the edge and the root's normal, which holds the turn about that normal.

\par The bicubic layered shell
With interpolation bicubic, the layered shell's mid-surface is the thin
shell's: each node has \f$\underline{r}\f$, \f$\underline{r}_x\f$,
\f$\underline{r}_y\f$, \f$\underline{r}_{xy}\f$ (bicubic Hermite, C1
across the elements) and a director \f$\underline{d}\f$ (the unit normal at
rest), 15 coordinates, \f$\underline{d}\f$ interpolated bilinearly. A
material point is at \f$\underline{r}(x, y) + z\,\underline{d}(x, y)\f$,
linear in the coordinates, so the mass matrix is constant (four by four by
two Gauss points per element and layer). The strains are those of a
shear-deformable (first-order) shell in hierarchic form (after Echter,
Oesterle and Bischoff 2013, *Comput. Methods Appl. Mech. Eng.* 254:170-180):
with \f$\underline{n}\f$ the unit normal of the bicubic surface and
\f$\underline{n}_c\f$ that of node c, the shear difference
\f$\underline{w} = \sum_c S_c (\underline{d}_c - \underline{n}_c)\f$
(bilinear), the in-plane Green strain at z is \f$E_{\alpha\beta}(z) =
\varepsilon_{\alpha\beta} + z\chi_{\alpha\beta}\f$, \f$\varepsilon_{\alpha\beta}
= \frac{1}{2}(\underline{a}_\alpha \cdot \underline{a}_\beta -
A_{\alpha\beta})\f$, \f$\chi_{\alpha\beta} = -(\underline{n} \cdot
\underline{r}_{\alpha\beta} - B_{\alpha\beta}) + \frac{1}{2}(\underline{a}_\alpha
\cdot \underline{w}_{,\beta} + \underline{a}_\beta \cdot
\underline{w}_{,\alpha})\f$: the bending is the curvature of the bicubic
surface, softened by the shear's gradient. The membrane strains
\f$\varepsilon_{\alpha\beta}\f$ are assumed strains, after the MITC16
element (Bucalem and Bathe 1993, *Int. J. Numer. Methods Eng.*
36:3729-3754): each is evaluated at the Gauss points of a grid, three by
four for \f$\varepsilon_{11}\f$, four by three for \f$\varepsilon_{22}\f$
and three by three for \f$\varepsilon_{12}\f$, and interpolated by the
Lagrange polynomials through them, which relaxes the membrane locking of
curved elements without zero-energy modes. The transverse shears
\f$\gamma_\alpha\f$ and the thickness stretch \f$\frac{1}{2}(|\underline{d}|^2
- 1)\f$ are interpolated bilinearly from their nodal values
\f$\underline{r}_{\alpha,c} \cdot \underline{d}_c\f$ (assumed strains), so a
bending without shear (\f$\underline{d}_c = \underline{n}_c\f$) has no shear
energy and the element does not lock in shear. Each layer is in plane
stress (its \f$\sigma_{33}\f$ condensed, which spares the Poisson thickness
locking), with its transverse shear moduli and, for the stretch, its
transverse Young's modulus; the layers are integrated through the
thickness at each in-plane point into the stiffnesses A, B, D (membrane,
coupling, bending), the shear's and the stretch's, in the natural strains
(each layer's axes transformed by the basis \f$\underline{a}_\alpha +
z\underline{n}_{,\alpha}\f$ at its two Gauss points), so the cost per point
does not grow with the layers. The position of the outer surface, the mass
and the contact use the bilinear \f$\underline{d}\f$; the strains, the
normal of the bicubic surface. A clamped edge holds its nodes'
\f$\underline{r}\f$, both slopes' derivative along the edge (the slope
along it and \f$\underline{r}_{xy}\f$) and \f$\underline{d}\f$, and leaves
the slope across it free (the shear holds the turn, as in the bilinear
element); a node frame turns with the
node's slopes, as on the thin shell.

The model is built from the model file (BuildElastic): element_count
elements of equal length along the polyline path, in the body's origin
coordinates, the slope of each node the path's direction at it. Every frame
a joint or chord uses, other than the reference frame, and each listed in
attachments, is carried by a node: the one listed, or the node nearest the
frame.
*/
class Ancf : public Flex {
public:
  Ancf()
    : Flex() {
    DeclareParameters();
  }
  Ancf(std::string name)
    : Flex(name) {
    DeclareParameters();
  }
  virtual ~Ancf() override {}
  static std::unique_ptr<Ancf> Create();
  static bool is_registered() {
    return registered_;
  }
  void DeclareParameters() override;

  /*! \brief the base class's, without finding the nodes, which
   * BuildElastic sets */
  void Connect() override;
  void BuildElastic(Frame* reference,
                    const std::vector<FrameUse>& uses) override;
  void EvaluateNode(unsigned int k, const double* eta, const double* eta_dot,
                    ksl_SE3_t* d_rk, ksl_screw_t* h_k,
                    ksl_screw_t* gamma_k) const override;
  /*! \brief the strain energy U of the elastic coordinates */
  double ElasticEnergy(const double* eta) const override;
  /*! \brief the tangent stiffness and damping of the elastic forces (see
   * body::Base::ElasticTangents), element by element: each column of an
   * element's block by a forward difference of that element's forces in
   * one of its coordinates or rates, in the pattern of the elements */
  bool ElasticTangents(const double* eta, const double* eta_dot,
                       const SparseSymmetric** stiffness,
                       const SparseSymmetric** damping) const override;

  /*! \brief the number of nodes of the cable (element_count + 1; of the
   * shear-deformable beam 2 element_count + 1) */
  unsigned int get_cable_node_count() const {
    return (unsigned int)node_position_r_.size();
  }
  /*! \brief the node that carries the reference frame */
  unsigned int get_root_node() const {
    return root_;
  }
  /*! \brief the length of each element */
  double get_element_length() const {
    return element_length_;
  }
  /*! \brief the cable node that carries node frame k (0 <= k <
   * get_node_count()) */
  unsigned int get_node_cable_node(unsigned int k) const {
    return node_points_[k];
  }
  /*! \brief Kelvin-Voigt coefficient \f$\beta\f$ of the damping */
  double get_damping_coefficient() const {
    return beta_;
  }
  /*! \brief the position and slope of cable node i, in the coordinates of
   * the reference frame, for the elastic coordinates \p eta */
  void NodeState(unsigned int i, const double* eta, ksl_vec3_t* r,
                 ksl_vec3_t* r_x) const;
  /*! \brief the position and slope of the cable at \p xi (0 to 1) of
   * element \p k, in the coordinates of the body's origin, for the elastic
   * coordinates \p eta (for drawing it) */
  void CablePoint(unsigned int k, double xi, const double* eta,
                  ksl_vec3_t* r, ksl_vec3_t* r_x) const;
  /*! \brief cable, beam and shear-deformable beam: the point of the axis
   * at \p xi (0 to 1) of element \p k and its velocity relative to the
   * reference frame, in the coordinates of the reference frame, for the
   * elastic coordinates \p eta and their rates \p eta_dot (the velocity is
   * not set if \p eta_dot is null) */
  void AxisPoint(unsigned int k, double xi, const double* eta,
                 const double* eta_dot, ksl_vec3_t* p, ksl_vec3_t* p_dot) const;
  /*! \brief the derivatives \f$\underline{s}_j = \partial \underline{p} /
   * \partial \eta_j\f$ (in the coordinates of the reference frame) of the
   * point of AxisPoint, as pairs of the elastic coordinate j and
   * \f$\underline{s}_j\f$, in \p map; the point is linear in the
   * coordinates */
  void AxisPointMap(unsigned int k, double xi,
                    std::vector<std::pair<unsigned int, ksl_vec3_t>>* map)
    const;
  /*! \brief add to \p q_e the generalized forces \f$\underline{s}_j \cdot
   * \underline{f}\f$ of the elastic coordinates for the force \p f (in the
   * coordinates of the reference frame) on the point of AxisPoint */
  void AddAxisForce(unsigned int k, double xi, const ksl_vec3_t& f,
                    double* q_e) const;
  /*! \brief the number of elements */
  unsigned int get_element_count() const {
    if(node_position_r_.empty()) {
      return 0u;
    }
    const unsigned int segments = (unsigned int)node_position_r_.size() - 1u;
    return shear_beam_ ? segments / 2u : segments;
  }
  /*! \brief the radius drawn: the section's, or that of a circle of its
   * area */
  double get_draw_radius() const {
    return draw_radius_;
  }
  /*! \brief the half width and half height of a rectangular section drawn
   * (along e_2 and e_3 of the beam), 0 for a round one */
  double get_draw_half_width() const {
    return draw_half_width_;
  }
  double get_draw_half_height() const {
    return draw_half_height_;
  }
  /*! \brief the color [r, g, b] (linear, 0 to 1) the viewer draws the
   * body in, empty for the viewer's own */
  const std::vector<double>& get_color() const {
    return color_;
  }
  /*! \brief whether the element is the shell (12 coordinates per node) */
  bool is_shell() const {
    return shell_;
  }
  /*! \brief the shell's elements along x and along y */
  unsigned int get_shell_count_x() const {
    return shell_nx_;
  }
  unsigned int get_shell_count_y() const {
    return shell_ny_;
  }
  /*! \brief whether the shell closes around its cylinder's axis */
  bool is_shell_closed() const {
    return closed_;
  }
  double get_thickness() const {
    return thickness_;
  }
  /*! \brief the shell node at grid point (i, j), i along x (0 to the count
   * along x), j along y (the last wraps to 0 on a closed cylinder) */
  unsigned int ShellNode(unsigned int i, unsigned int j) const {
    return i * shell_ring_ + (closed_ ? j % shell_ny_ : j);
  }
  /*! \brief the number of shell nodes */
  unsigned int get_shell_node_count() const {
    return (unsigned int)shell_rest_r_.size();
  }
  /*! \brief the position and unit normal of the shell's mid-surface at
   * (\p xi, \p zeta) (0 to 1 each, along x and y) of element \p k (k = i
   * count_y + j), in the coordinates of the body's origin, for \p eta (for
   * drawing it); of the layered shell, its interpolated r_z for the normal,
   * of unit length at rest, so that the faces are at +-t/2 along it */
  void ShellPoint(unsigned int k, double xi, double zeta, const double* eta,
                  ksl_vec3_t* r, ksl_vec3_t* normal) const;
  /*! \brief r, r_x, r_y and r_xy of shell node \p i, in r, for \p eta;
   * of the bilinear layered shell r, r_z, 0, 0 */
  void ShellNodeState(unsigned int i, const double* eta,
                      ksl_vec3_t v[4]) const;
  /*! \brief the layered shell's director r_z (the bicubic's d) of node
   * \p i, in r, for \p eta */
  ksl_vec3_t ShellNodeDirector(unsigned int i, const double* eta) const;
  /*! \brief the membrane strains (11, 22, 12) and changes of curvature of
   * the shell at (\p xi, \p zeta) of element \p k */
  void ShellStrainsAt(unsigned int k, double xi, double zeta,
                      const double* eta, double membrane[3],
                      double bending[3]) const;
  /*! \brief whether the shell is the layered shell (element layered_shell:
   * r and r_z at each node) */
  bool is_layered_shell() const {
    return layered_;
  }
  /*! \brief whether the layered shell is bicubic (interpolation bicubic:
   * r, r_x, r_y, r_xy and d at each node) */
  bool is_bicubic_shell() const {
    return bicubic_;
  }
  /*! \brief the thickness of element \p k of the shell: of its layers,
   * for the layered shell (its region's, see regions) */
  double ShellThickness(unsigned int k) const {
    return layered_ ? layered_element_thickness_[k] : thickness_;
  }
  /*! \brief layered shell: half the thickness of the thickest element at
   * node \p i, the offset along r_z of its outer face */
  double LayeredNodeHalfThickness(unsigned int i) const {
    return layered_node_half_[i];
  }
  /*! \brief layered shell: the material point \f$\underline{r} +
   * z\underline{r}_z\f$ of node \p i (z = t/2: its outer face) and,
   * with \p eta_dot (else nullptr), its rate, in the coordinates of the
   * reference frame */
  void LayeredNodePoint(unsigned int i, double z, const double* eta,
                        const double* eta_dot, ksl_vec3_t* p,
                        ksl_vec3_t* p_dot) const;
  /*! \brief layered shell: add to \p q_e (indexed by the elastic
   * coordinate) the generalized forces of the force \p f, in the
   * coordinates of the reference frame, at the material point
   * \f$\underline{r} + z\underline{r}_z\f$ of node \p i */
  void AddLayeredNodeForce(unsigned int i, double z, const ksl_vec3_t& f,
                           double* q_e) const;
  /*! \brief layered shell: the material point \f$\underline{r} +
   * z\underline{r}_z\f$ at (\p xi, \p zeta) (0 to 1 each) of element \p k
   * and, with \p eta_dot (else nullptr), its rate, in the coordinates of
   * the reference frame */
  void LayeredSurfacePoint(unsigned int k, double xi, double zeta, double z,
                           const double* eta, const double* eta_dot,
                           ksl_vec3_t* p, ksl_vec3_t* p_dot) const;
  /*! \brief layered shell: add to \p q_e the generalized forces of the
   * force \p f (in the reference frame's coordinates) at that point */
  void AddLayeredSurfaceForce(unsigned int k, double xi, double zeta,
                              double z, const ksl_vec3_t& f,
                              double* q_e) const;
  /*! \brief layered shell: add to \p q_e the generalized forces of a
   * pressure \p p on the mid-surface, along \f$\underline{r}_x \times
   * \underline{r}_y\f$ as it deforms (a follower load) */
  void AddPressureForces(double p, const double* eta, double* q_e) const;
  /*! \brief layered shell: \f$\frac{1}{3}\int \underline{r} \cdot
   * (\underline{r}_x \times \underline{r}_y)\,dx\,dy\f$ over the
   * mid-surface, in the coordinates of the reference frame: with the edges
   * held, its gradient is the pressure's generalized force per unit
   * pressure, and over a surface closed by the rim, the enclosed volume
   * less a constant */
  double PressureVolume(const double* eta) const;
  /*! \brief layered shell: the tangent stiffness \f$-\partial
   * \underline{Q}_p / \partial \underline{\eta}\f$ of the pressure
   * forces of AddPressureForces, element by element by forward differences,
   * in \p stiffness, in the pattern of the elements */
  void PressureTangent(double p, const double* eta,
                       SparseSymmetric* stiffness) const;
  /*! \brief layered shell: the derivatives \f$\underline{s}_j =
   * \partial \underline{p} / \partial \eta_j\f$ (in the coordinates of the
   * reference frame) of the material point of LayeredNodePoint, as pairs of
   * the elastic coordinate j and \f$\underline{s}_j\f$, in \p map; the
   * point is linear in the coordinates */
  void LayeredNodePointMap(
    unsigned int i, double z,
    std::vector<std::pair<unsigned int, ksl_vec3_t>>* map) const;
  /*! \brief layered shell: likewise for the point of LayeredSurfacePoint */
  void LayeredSurfacePointMap(
    unsigned int k, double xi, double zeta, double z,
    std::vector<std::pair<unsigned int, ksl_vec3_t>>* map) const;
  /*! \brief bicubic layered shell: the stress at the faces of element
   * \p k, at \p count places (\p xi, \p zeta) (0 to 1 each) of it, on
   * the face \p side (1: +t/2, -1: -t/2) of each: \p stress is 6 values
   * a place, sigma_xx, sigma_yy, sigma_zz, tau_xy, tau_yz, tau_zx, in the
   * coordinates of the body's origin at rest. It is the stress of the
   * strain energy (the second Piola-Kirchhoff stress of the Green strains),
   * in the layer at the face, in plane stress with the transverse shears
   * and the stretch; the damping's is not in it */
  void LayeredFaceStresses(unsigned int k, size_t count, const double* xi,
                           const double* zeta, const int* side,
                           const double* eta, double* stress) const;
  /*! \brief whether the element is the beam (7 coordinates per node) */
  bool is_beam() const {
    return beam_;
  }
  /*! \brief whether the element is the shear-deformable beam (9
   * coordinates per node, three nodes per element) */
  bool is_shear_beam() const {
    return shear_beam_;
  }
  /*! \brief the shear-deformable beam's strains at \p xi (0 to 1) of
   * element \p k: stretch, shears along b_2 and b_3, twist, curvatures about
   * b_2 and b_3, less their undeformed values, per undeformed length */
  void ShearStrainsAt(unsigned int k, double xi, const double* eta,
                      double strain[6]) const;
  /*! \brief the angle of the section of node i about the axis, for the
   * elastic coordinates \p eta (0 for the cable) */
  double NodeAngle(unsigned int i, const double* eta) const;
  /*! \brief the beam's section axes (e_1, e_2, e_3) at \p xi (0 to 1) of
   * element \p k, as the columns of \p A, in the coordinates of the body's
   * origin, for the elastic coordinates \p eta (for drawing it); throws
   * where the section is singular */
  void BeamSectionAxes(unsigned int k, double xi, const double* eta,
                       ksl_mat3x3_t* A) const;
  /*! \brief the strains of the beam at \p xi of element \p k (axial
   * strain, twist, curvatures about e_2 and e_3, less their undeformed
   * values, per undeformed length) */
  void BeamStrainsAt(unsigned int k, double xi, const double* eta,
                     double strain[4]) const;

protected:
  void AddElasticForces(const double* eta, const double* eta_dot,
                        double* bias_e) const override;
  void EvaluateSections(const double* eta, const double* eta_dot,
                        std::vector<Section>* sections) const override;

private:
  static bool registered_;

  /* Gauss-Legendre points and weights on [0, 1]: four for the mass, which
  integrate S^T S (degree 6) exactly, and five for the elastic forces, which
  integrate the cable's axial energy (degree 8) exactly */
  static constexpr int kMassPoints = 4;
  static constexpr double kMassXi[kMassPoints] = {
    0.5 * (1.0 - 0.8611363115940526), 0.5 * (1.0 - 0.3399810435848563),
    0.5 * (1.0 + 0.3399810435848563), 0.5 * (1.0 + 0.8611363115940526)};
  static constexpr double kMassWeight[kMassPoints] = {
    0.5 * 0.3478548451374538, 0.5 * 0.6521451548625461,
    0.5 * 0.6521451548625461, 0.5 * 0.3478548451374538};
  static constexpr int kGauss = 5;
  static constexpr double kGaussXi[kGauss] = {
    0.5 * (1.0 - 0.9061798459386640), 0.5 * (1.0 - 0.5384693101056831), 0.5,
    0.5 * (1.0 + 0.5384693101056831), 0.5 * (1.0 + 0.9061798459386640)};
  static constexpr double kGaussWeight[kGauss] = {
    0.5 * 0.2369268850561891, 0.5 * 0.4786286704993665,
    0.5 * 0.5688888888888889, 0.5 * 0.4786286704993665,
    0.5 * 0.2369268850561891};
  /*! the weights of an element's coordinates (r_a, r_x,a, r_b, r_x,b) in r,
   * r_x and r_xx at xi of an element of length l (cubic Hermite) */
  static void Hermite(double xi, double l, double v[4], double d[4],
                      double dd[4]);

  /* keys */
  std::string element_ = "cable";
  AncfSection section_;
  std::vector<double> path_; /*!< x, y, z of each point, row by row */
  int element_count_ = 0;
  bool clamped_root_ = true;
  parameter::Array<AncfAttachment> ancf_attachments_;
  std::vector<double> section_up_;
  double thickness_ = 0.0;
  std::vector<double> size_;
  std::vector<int> element_counts_;
  AncfSurface surface_;
  std::string clamped_edge_;
  parameter::Array<AncfLayer> layers_;
  parameter::Array<AncfRegion> regions_;
  std::string interpolation_ = "bilinear";

  /*! a coordinate of a node that is elastic: component c (0-2 position,
   * 3-5 slope, in r; 6 the beam's angle; the shell's 0-11 are r, r_x, r_y,
   * r_xy, the bicubic layered shell's 12-14 d) moves by coefficient per
   * unit of elastic coordinate j */
  struct Entry {
    int component = 0;
    unsigned int j = 0;
    double coefficient = 1.0;
  };
  /*! the elastic entries of each node */
  std::vector<std::vector<Entry>> node_entries_;
  /* the undeformed nodes, in r and in the origin's coordinates */
  std::vector<ksl_vec3_t> node_position_r_, node_slope_r_;
  std::vector<ksl_vec3_t> node_position_o_, node_slope_o_;
  ksl_SE3_t d_or_ = {}; /*!< r from the origin */
  unsigned int root_ = 0;
  double element_length_ = 0.0;
  double ea_ = 0.0, ei_ = 0.0;
  double beta_ = 0.0;
  double draw_radius_ = 0.0;
  std::vector<double> color_; /*!< drawn, linear RGB; empty: the viewer's */
  double draw_half_width_ = 0.0, draw_half_height_ = 0.0;
  /*! the undeformed strains at each element's Gauss points of the
   * elastic forces, at k kGauss + g */
  std::vector<double> epsilon_0_, kappa_0_;

  /*! of each node frame: the cable nodes from the root to its node, and
   * \f$P(\underline{e}_0)^T\f$ */
  std::vector<std::vector<unsigned int>> node_paths_;
  std::vector<ksl_mat3x3_t> rest_inverse_;
  unsigned int n_elastic_ = 0;
  void SetupNodePaths();
  /*! the unit tangent of node i and, with \p rate (elastic rates), its
   * rate and the part of its second rate quadratic in the rates */
  void NodeTangent(unsigned int i, const double* eta, const double* rate,
                   ksl_vec3_t* t, ksl_vec3_t* t_dot, ksl_vec3_t* t_ddot) const;
  /*! \f$P(\underline{e})\f$ of node frame k, and with \p rate its
   * angular velocity and the part of its angular acceleration quadratic in
   * the rates */
  void ChainRotation(unsigned int k, const double* eta, const double* rate,
                     ksl_mat3x3_t* P, ksl_vec3_t* omega,
                     ksl_vec3_t* alpha) const;
  /*! the nodal coordinates of element k in r: r_a, r_x,a, r_b, r_x,b */
  void ElementCoordinates(unsigned int k, const double* eta,
                          ksl_vec3_t e[4]) const;
  /*! the strain energy of element k and, with \p q, the generalized
   * forces on its coordinates (dU/de, added), with the damping of the
   * rates \p e_dot (nullptr: none) */
  double ElementForces(unsigned int k, const ksl_vec3_t e[4],
                       const ksl_vec3_t* e_dot, ksl_vec3_t* q) const;
  /*! add the elastic and damping forces of element \p k to \p bias_e, as
   * AddElasticForces does for every element */
  void AddElementForces(unsigned int k, const double* eta,
                        const double* eta_dot, double* bias_e) const;
  /*! the elastic coordinates of each element, ascending, for
   * DifferenceElements */
  mutable std::vector<std::vector<unsigned int>> element_coordinates_;
  /*! the elements in colors, no two of a color sharing a coordinate, so
   * that the elements of a color add to the forces and the tangents at once
   * (in threads) and in the same order whatever the number of threads */
  mutable std::vector<std::vector<unsigned int>> element_colors_;
  void PrepareElementCoordinates() const;
  /*! whether the elements are many enough to share among threads (fewer
   * are done one after another, in their own order) */
  bool ParallelElements() const;
  /*! \p stiffness \f$-\partial \underline{Q} / \partial
   * \underline{\eta}\f$ and \p damping \f$-\partial \underline{Q} /
   * \partial \underline{\dot{\eta}}\f$ (either nullptr: not wanted) of
   * the generalized forces \p force(k, eta, eta_dot, q) adds to q for
   * element k, each column of an element's block by a forward difference in
   * one of its coordinates; set to the pattern of the elements */
  void DifferenceElements(
    const std::function<void(unsigned int, const double*, const double*,
                             double*)>& force,
    const double* eta, const double* eta_dot, SparseSymmetric* stiffness,
    SparseSymmetric* damping) const;
  /*! add the pressure forces of element \p k (see AddPressureForces) */
  void AddElementPressureForces(unsigned int k, double p, const double* eta,
                                double* q_e) const;
  static void AddPointMapEntry(
    unsigned int j, int axis, double weight,
    std::vector<std::pair<unsigned int, ksl_vec3_t>>* map);
  /*! the matrices of ElasticTangents */
  mutable SparseSymmetric tangent_stiffness_, tangent_damping_;
  /*! the stiffness of the undeformed cable of \p count elastic
   * coordinates, the Hessian of U at rest */
  SparseSymmetric RestStiffness(unsigned int count) const;
  /*! the pattern of the stiffness of \p count elastic coordinates: the
   * pairs of coordinates of each element's nodes, the values zero */
  SparseSymmetric ElementPattern(unsigned int count) const;

  /* the beam */
  bool beam_ = false;
  double gj_ = 0.0, ei2_ = 0.0, ei3_ = 0.0;
  /*! the section's rotary inertia per length about e_1, e_2, e_3 */
  double rotary_[3] = {0.0, 0.0, 0.0};
  /*! the director of each node, in r */
  std::vector<ksl_vec3_t> director_r_;
  /*! the undeformed |r_x| and twist and curvatures (per x) at each
   * element's Gauss points of the elastic forces, at k kGauss + g (4 per
   * point) */
  std::vector<double> beam_rest_;
  /*! of each node frame: its node's section axes at rest, transposed */
  std::vector<ksl_mat3x3_t> node_rest_axes_t_;
  /*! the section frame at a point and the quantities its derivatives use */
  struct BeamFrame {
    ksl_vec3_t e1, b2, b3, e2, e3;
    double l = 1.0, g = 0.0, m = 1.0, c = 1.0, s = 0.0, d2 = 1.0;
  };
  /*! the frame from the slope \p a, the director \p d and the angle;
   * throws where it is singular, naming element \p k */
  void MakeBeamFrame(const ksl_vec3_t& a, const ksl_vec3_t& d, double theta,
                     unsigned int k, BeamFrame* f) const;
  /*! Phi x: the angular velocity of (e_1, b_2, b_3) per rate x of the
   * slope */
  static ksl_vec3_t DirectorRate(const BeamFrame& f, const ksl_vec3_t& x);
  /*! the part of the section's angular acceleration quadratic in the rates
   * a_dot, theta_dot: Phi_dot a_dot + theta_dot e_1_dot */
  static ksl_vec3_t SectionQuadratic(const BeamFrame& f,
                                     const ksl_vec3_t& a_dot,
                                     double theta_dot);
  /*! the raw |r_x|, kappa_1, kappa_2, kappa_3 (per x) at a point and their
   * gradients in (r_x, r_xx, theta, theta_x), 8 each */
  void BeamStrains(const ksl_vec3_t& a, const ksl_vec3_t& b, double theta,
                   double theta_x, const ksl_vec3_t& d, const ksl_vec3_t& d_x,
                   unsigned int k, double strain[4], double grad[4][8]) const;
  /*! the beam's element k at xi: r_x, r_xx, theta, theta_x and the
   * director and its derivative, for eta; with rates (else nullptr), their
   * rates too */
  struct BeamPoint {
    ksl_vec3_t a, b, d, d_x;
    double theta = 0.0, theta_x = 0.0;
    ksl_vec3_t a_dot = {{0.0, 0.0, 0.0}}, b_dot = {{0.0, 0.0, 0.0}};
    double theta_dot = 0.0, theta_x_dot = 0.0;
  };
  BeamPoint BeamPointAt(unsigned int k, double xi, const double* eta,
                        const double* eta_dot) const;
  /*! the strain energy of the beam's element k and, with \p bias_e, its
   * elastic and damping forces subtracted from it */
  double BeamElementForces(unsigned int k, const double* eta,
                           const double* eta_dot, double* bias_e) const;
  /*! the Hessian of the beam's U at rest */
  SparseSymmetric BeamRestStiffness(unsigned int count) const;
  /* the shear-deformable beam */
  bool shear_beam_ = false;
  /*! k_2 GA, k_3 GA, and GA of the section's deformation */
  double ga2_ = 0.0, ga3_ = 0.0, ga_ = 0.0;
  /*! the section's area and second moments about e_2 and e_3 */
  double shear_area_ = 0.0, shear_i2_ = 0.0, shear_i3_ = 0.0;
  /*! r_2 and r_3 of each node at rest, in r and in the origin's
   * coordinates */
  std::vector<std::array<ksl_vec3_t, 2>> shear_slopes_r_, shear_slopes_o_;
  /*! of each element, kShearRest values at rest: at each of its two Gauss
   * points |r_x| and the six raw strains, then at each of its three nodes
   * |r_x| and r_2.r_2, r_3.r_3, r_2.r_3 */
  static constexpr int kShearRest = 2 * 7 + 3 * 4;
  std::vector<double> shear_rest_;
  /*! the 9 vectors of element k in r (r, r_2, r_3 of each of its nodes, at
   * 3 node + kind) and with \p eta_dot (else nullptr) their rates */
  void ShearElementVectors(unsigned int k, const double* eta,
                           const double* eta_dot, ksl_vec3_t e[9],
                           ksl_vec3_t e_dot[9]) const;
  /*! the strain energy of element k and, with \p bias_e, its elastic and
   * damping forces subtracted from it */
  double ShearElementForces(unsigned int k, const double* eta,
                            const double* eta_dot, double* bias_e) const;
  /*! the Hessian of the shear-deformable beam's U at rest */
  SparseSymmetric ShearRestStiffness(unsigned int count) const;
  /*! build the shear-deformable beam, after BuildElastic has placed its
   * nodes and directors and made its \p count elastic coordinates */
  void BuildShearBeam(Frame* reference, const std::vector<FrameUse>& uses,
                      unsigned int count, double total);
  /*! EvaluateNode for the shear-deformable beam */
  void EvaluateShearNode(unsigned int k, const double* eta,
                         const double* eta_dot, ksl_SE3_t* d_rk,
                         ksl_screw_t* h_k, ksl_screw_t* gamma_k) const;
  /*! the axis r and r_x, and r_2, r_3, at \p xi of element \p k, in r */
  void ShearAxisPoint(unsigned int k, double xi, const double* eta,
                      ksl_vec3_t* r, ksl_vec3_t* r_x, ksl_vec3_t* r_2,
                      ksl_vec3_t* r_3) const;
  /*! the derivatives of the axis r at \p xi of element \p k in the
   * elastic coordinates (see AxisPointMap) */
  void ShearAxisPointMap(
    unsigned int k, double xi,
    std::vector<std::pair<unsigned int, ksl_vec3_t>>* map) const;

  /* the shell */
  bool shell_ = false;
  bool closed_ = false;
  unsigned int shell_nx_ = 0, shell_ny_ = 0, shell_ring_ = 0;
  double shell_hx_ = 0.0, shell_hy_ = 0.0;
  double membrane_ = 0.0, bending_ = 0.0;
  /*! r, r_x, r_y, r_xy of each node at rest, in r and in the origin's
   * coordinates */
  std::vector<std::array<ksl_vec3_t, 4>> shell_rest_r_, shell_rest_o_;
  /*! the unit normal r_x x r_y of each node at rest, in the origin's
   * coordinates (BuildShellGrid) */
  std::vector<ksl_vec3_t> shell_rest_normal_o_;
  /*! at each element's Gauss points of the elastic forces, at k kGauss^2 +
   * g: the metric A, its inverse, the curvatures B (11, 22, 12 each) and
   * the area per unit x and y */
  struct ShellRest {
    double a[3], a_inverse[3], b[3];
    double area = 1.0;
  };
  std::vector<ShellRest> shell_rest_;
  /*! the weights of an element's 16 coefficients (4 kinds at each corner,
   * at 4 corner + kind; corners (0,0), (1,0), (0,1), (1,1); kinds r, r_x,
   * r_y, r_xy) in r and its first and second derivatives */
  struct ShellWeights {
    double v[16], x[16], y[16], xx[16], yy[16], xy[16];
  };
  void ShellWeightsAt(double xi, double zeta, ShellWeights* w) const;
  /*! the nodes at element k's corners */
  void ShellCorners(unsigned int k, unsigned int corner[4]) const;
  /*! the 16 coefficients of element k in r, and with \p eta_dot (else
   * nullptr) their rates */
  void ShellElementCoordinates(unsigned int k, const double* eta,
                               const double* eta_dot, ksl_vec3_t e[16],
                               ksl_vec3_t e_dot[16]) const;
  /*! the strain energy of element k and, with \p bias_e, its elastic and
   * damping forces subtracted from it */
  double ShellElementForces(unsigned int k, const double* eta,
                            const double* eta_dot, double* bias_e) const;
  /*! the Hessian of the shell's U at rest */
  SparseSymmetric ShellRestStiffness(unsigned int count) const;
  /*! build the shell (BuildElastic for element shell); returns the
   * coordinate count */
  void BuildShell(Frame* reference, const std::vector<FrameUse>& uses);
  /*! EvaluateNode for the shell */
  void EvaluateShellNode(unsigned int k, const double* eta,
                         const double* eta_dot, ksl_SE3_t* d_rk,
                         ksl_screw_t* h_k, ksl_screw_t* gamma_k) const;

  /*! the grid of the shell or the layered shell: checks size,
   * element_counts, surface and clamped_edge, sets the grid, the root and
   * the nodes at rest in the origin's coordinates (r, r_x, r_y, r_xy; the
   * layered shell r, the unit normal, 0, 0), and marks the clamped nodes */
  void BuildShellGrid(Frame* reference, std::vector<ksl_vec3_t>* positions,
                      std::vector<bool>* clamped);

  /* the layered shell */
  bool layered_ = false;
  /*! a layer: from z_0 to z_1 (physical, from the mid-surface along the
   * normal), its density, its elasticity (11, 22, 12, 33, 13, 23; shear
   * strains engineering) and its fibre angle */
  struct LayeredLayer {
    double z0 = 0.0, z1 = 0.0, density = 0.0, angle = 0.0;
    double E[36];
  };
  std::vector<LayeredLayer> layered_layers_;
  /*! of each element, the first of its layers in layered_layers_ (its
   * region's stack), and the first of its (element, layer) pairs, which
   * index layered_points_ (pair 8 + g) and layered_k_alpha_inverse_ (pair
   * 25); the pairs' entry past the last element is their count */
  std::vector<unsigned int> layered_element_stack_, layered_element_pairs_;
  /*! the thickness of each element, and half the largest at each node */
  std::vector<double> layered_element_thickness_, layered_node_half_;
  /*! the layers of element k: its count, and layer l */
  unsigned int LayeredLayerCount(unsigned int k) const {
    return layered_element_pairs_[k + 1] - layered_element_pairs_[k];
  }
  const LayeredLayer& LayeredLayerOf(unsigned int k, unsigned int l) const {
    return layered_layers_[layered_element_stack_[k] + l];
  }
  /*! the layers of \p sources, bottom up, centred on the mid-surface;
   * returns their thickness */
  double MakeLayers(const std::vector<std::unique_ptr<AncfLayer>>& sources,
                    const std::string& owner,
                    std::vector<LayeredLayer>* layers) const;
  /*! the revolved surface's profile, from one bead to the other, at
   * arc length s (0 to its length): the radius from the axis, the axial
   * position and their derivatives in s; set up by BuildShellGrid */
  struct ProfileSpline {
    std::vector<double> t, r, y, r2, y2; /*!< knots (chord length), values,
                                             second derivatives */
    std::vector<double> s;             /*!< arc length at each knot */
    void Set(const std::vector<double>& rs, const std::vector<double>& ys);
    void Evaluate(double t, double* r, double* y, double* r_t,
                  double* y_t) const;
    /*! the parameter t at arc length \p length */
    double AtLength(double length) const;
    double Length() const {
      return s.back();
    }
    /*! arc length of the span from knot k to t */
    double SpanLength(size_t k, double t) const;
  };
  /*! at each Gauss point of the elastic forces (element, layer, 2 x 2 x 2,
   * at (k layers + l) 8 + g): the weight (with det J_0), the transformation
   * T of the natural strains to the layer's axes, the EAS matrix G = T_0 M
   * det J_0C / det J_0 (6 x 5) and r_x.r_x, r_y.r_y, r_x.r_y at rest */
  struct LayeredPoint {
    double weight = 0.0;
    double T[36], G[30];
    double rest[3];
  };
  std::vector<LayeredPoint> layered_points_;
  /*! of each element and layer, the inverse of the EAS stiffness (5 x 5) */
  std::vector<double> layered_k_alpha_inverse_;
  /*! of each element, the tying values at rest: r_z.r_z / 2 at the four
   * corners, r_x.r_z at (0, -1) and (0, 1), r_y.r_z at (-1, 0) and (1, 0) */
  std::vector<std::array<double, 8>> layered_tying_rest_;
  /*! of each node frame, the node along x whose edge sets its e_1, and
   * +1 or -1 so that the edge points along +x */
  std::vector<unsigned int> layered_frame_neighbor_;
  std::vector<double> layered_frame_sign_;
  /*! the 8 vectors of element k in r (r and r_z of each corner, at 2
   * corner + kind) and with \p eta_dot their rates */
  void LayeredElementCoordinates(unsigned int k, const double* eta,
                                 const double* eta_dot, ksl_vec3_t e[8],
                                 ksl_vec3_t e_dot[8]) const;
  /*! the natural strains (xx, yy, xy, zz, xz, yz) at Gauss point g of
   * layer l of element k, less their values at rest, and their gradients
   * in the 24 coordinates of e (6 x 24, row-major) */
  void LayeredStrains(unsigned int k, unsigned int l, unsigned int g,
                      const ksl_vec3_t e[8], const double tying[8],
                      const double tying_gradient[8][24], double strain[6],
                      double gradient[144]) const;
  /*! the tying values of element k (as layered_tying_rest_, less them)
   * and their gradients */
  void LayeredTying(unsigned int k, const ksl_vec3_t e[8], double tying[8],
                    double gradient[8][24]) const;
  /*! the strain energy of element k and, with \p bias_e, its elastic and
   * damping forces subtracted from it */
  double LayeredElementForces(unsigned int k, const double* eta,
                              const double* eta_dot, double* bias_e) const;
  /*! the Hessian of the layered shell's U at rest */
  SparseSymmetric LayeredRestStiffness(unsigned int count) const;
  /*! build the layered shell */
  void BuildLayeredShell(Frame* reference, const std::vector<FrameUse>& uses);
  /*! of the layered shell, the weights of an element's corners'
   * components (0-14) in its material point r + z r_z at (xi, zeta) */
  void LayeredSurfaceWeights(double xi, double zeta, double z,
                             double weights[4][15]) const;
  /*! the weight of a layered shell node's component in its point r + z
   * r_z */
  double LayeredComponentWeight(int component, double z) const;

  /* the bicubic layered shell (interpolation bicubic) */
  bool bicubic_ = false;
  /*! the director d of each node at rest, in r */
  std::vector<ksl_vec3_t> bicubic_director_r_;
  /*! the Gauss points of the bicubic layered shell's forces along each
   * side */
  static constexpr int kBicubicPoints = 4;
  static constexpr int kBicubicPerElement = kBicubicPoints * kBicubicPoints;
  /*! the assumed membrane strains: each of 11, 22 and 12 from its tying
   * points, the Gauss points of a grid of orders (along x, along y), and
   * interpolated by the Lagrange polynomials through them (see
   * BicubicMembraneTying) */
  static constexpr int kBicubicTying = 3 * 4 + 4 * 3 + 3 * 3;
  /*! of each element, the membrane strains at the tying points at rest */
  /*! at each element's in-plane Gauss point of the forces (4 x 4, at k 16
   * + g): its place, the weight (Gauss weight times h_x h_y), the curvatures
   * at rest (11, 22, 12) and the layers integrated through the thickness in
   * the natural strains: A, B, D (3 x 3, engineering shear), the shear's S
   * (2 x 2) and the stretch's k */
  struct BicubicPoint {
    double xi = 0.0, zeta = 0.0;
    double weight = 0.0;
    double b[3];
    double A[9], B[9], D[9], S[4];
    double k = 0.0;
  };
  std::vector<BicubicPoint> bicubic_points_;
  /*! of each element, at its corners c: r_x . d, r_y . d and d . d / 2 at
   * rest, at 3 c + m */
  std::vector<std::array<double, 12>> bicubic_tying_rest_;
  /*! the 20 vectors of element k in r (r, r_x, r_y, r_xy of each corner at
   * 4 corner + kind, then the corners' d) and with \p eta_dot their rates */
  void BicubicElementCoordinates(unsigned int k, const double* eta,
                                 const double* eta_dot, ksl_vec3_t e[20],
                                 ksl_vec3_t e_dot[20]) const;
  /*! the 9 strains (membrane 11, 22, 12; bending 11, 22, 12; shears x, y;
   * stretch) at (xi, zeta) of element k, less their values at rest given in
   * \p point, and, if \p gradient (with \p tying_gradient) is not
   * nullptr, their gradients in the 60 coordinates of e (9 x 60) */
  void BicubicStrains(unsigned int k, double xi, double zeta,
                      const BicubicPoint& point, const ksl_vec3_t e[20],
                      const double tying[kBicubicTying],
                      const double tying_gradient[kBicubicTying][48],
                      double strain[9], double gradient[540]) const;
  /*! the basis of the mid-surface at (xi, zeta) of an element of vectors
   * \p e: r_x, r_y, the unit normal and its derivatives in x and y, and the
   * curvatures (11, 22, 12) */
  void BicubicBasis(const ksl_vec3_t e[20], double xi, double zeta,
                    ksl_vec3_t* a1, ksl_vec3_t* a2, ksl_vec3_t* normal,
                    ksl_vec3_t* n1, ksl_vec3_t* n2, double b[3]) const;
  /*! the stresses of the strains \p strain at \p point: C strain */
  static void BicubicStress(const BicubicPoint& point, const double strain[9],
                            double stress[9]);
  /*! the strain energy of element k and, with \p bias_e, its elastic and
   * damping forces subtracted from it */
  double BicubicElementForces(unsigned int k, const double* eta,
                              const double* eta_dot, double* bias_e) const;
  /*! the Hessian of the bicubic shell's U at rest */
  SparseSymmetric BicubicRestStiffness(unsigned int count) const;
  /*! build the bicubic layered shell, after BuildLayeredShell has made its
   * layers and grid */
  void BuildBicubicShell(Frame* reference, const std::vector<FrameUse>& uses,
                         const std::vector<ksl_vec3_t>& node_positions,
                         const std::vector<bool>& clamped,
                         unsigned int stacks);
  std::vector<std::array<double, kBicubicTying>> bicubic_membrane_rest_;
  /*! the membrane strains of element k at its tying points, less their
   * values at rest, and, if \p gradient is not nullptr, their gradients in
   * its 16 Hermite vectors (48) */
  void BicubicMembraneTying(unsigned int k, const ksl_vec3_t e[20],
                            double tying[kBicubicTying],
                            double gradient[kBicubicTying][48]) const;

  /*! EvaluateNode for the layered shell */
  void EvaluateLayeredNode(unsigned int k, const double* eta,
                           const double* eta_dot, ksl_SE3_t* d_rk,
                           ksl_screw_t* h_k, ksl_screw_t* gamma_k) const;

  /* shared by the elements */
  /*! the lowest frequency of the body at rest with its root held, from
   * \p stiffness and the points' masses and shapes and the sections at
   * rest, by inverse iteration */
  /*! the coordinates of the node's own position and slopes (a shell's or
   * a beam's node frame), and for a cable's those of the slopes along its
   * path from the root, along which its frame is carried */
  bool NodeElasticCoordinates(
    unsigned int k, std::vector<unsigned int>* coordinates) const override;
  double LowestFrequency(const SparseSymmetric& stiffness,
                         const std::vector<double>& masses,
                         const std::vector<std::vector<ShapeEntry>>& shapes,
                         unsigned int n) const;
  /*! add \p scale \p direction to the translation of coordinate \p j in a
   * point's sparse shapes */
  static void AddShape(std::vector<ShapeEntry>* point, unsigned int j,
                       double scale, const ksl_vec3_t& direction);
  /*! make the frames joints and chords use, other than the reference
   * frame, and those listed in attachments, nodes: the node listed or the
   * node of \p positions (in the origin's coordinates) nearest the frame */
  void TieNodes(Frame* reference, const std::vector<FrameUse>& uses,
                const std::vector<ksl_vec3_t>& positions, const char* what);

  /*! EvaluateNode for the beam */
  void EvaluateBeamNode(unsigned int k, const double* eta,
                        const double* eta_dot, ksl_SE3_t* d_rk,
                        ksl_screw_t* h_k, ksl_screw_t* gamma_k) const;
  /*! the elastic coordinates and weights of a local coordinate of element
   * k (side 0 or 1, component 0-6) */
  template <typename F>
  void ForLocal(unsigned int k, F f) const;
};

} // namespace body
} // namespace core
} // namespace shift

#endif
