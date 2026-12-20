#include "shift/core/body/ancf.h"

#include <algorithm>
#include <array>
#include <cfloat>
#include <cmath>
#include <functional>
#include <set>
#include <sstream>
#include <utility>

#include <omp.h>

#include "ksl/linalg.h"
#include "ksl/matrix.h"

#include "shift/core/exception.h"
#include "shift/core/factory.h"
#include "shift/core/frame.h"
#include "shift/core/log.h"

namespace shift {
namespace core {
namespace body {

bool shift::core::body::Ancf::registered_ =
  shift::core::Factory<shift::core::body::Base>::get()->RegisterModule(
    "ancf", shift::core::body::Ancf::Create);

std::unique_ptr<shift::core::body::Ancf> shift::core::body::Ancf::Create() {
  return std::make_unique<shift::core::body::Ancf>();
}

/* the weights of the element's coordinates (r_a, r_x,a, r_b, r_x,b) in r,
r_x and r_xx at xi of an element of length l */
void shift::core::body::Ancf::Hermite(double xi, double l, double v[4],
                                      double d[4], double dd[4]) {
  const double xi2 = xi * xi, xi3 = xi2 * xi;
  v[0] = 1.0 - 3.0 * xi2 + 2.0 * xi3;
  v[1] = l * (xi - 2.0 * xi2 + xi3);
  v[2] = 3.0 * xi2 - 2.0 * xi3;
  v[3] = l * (xi3 - xi2);
  d[0] = (-6.0 * xi + 6.0 * xi2) / l;
  d[1] = 1.0 - 4.0 * xi + 3.0 * xi2;
  d[2] = (6.0 * xi - 6.0 * xi2) / l;
  d[3] = 3.0 * xi2 - 2.0 * xi;
  dd[0] = (-6.0 + 12.0 * xi) / (l * l);
  dd[1] = (-4.0 + 6.0 * xi) / l;
  dd[2] = (6.0 - 12.0 * xi) / (l * l);
  dd[3] = (6.0 * xi - 2.0) / l;
}

static ksl_vec3_t Combine(const double w[4], const ksl_vec3_t e[4]) {
  ksl_vec3_t out = ksl_vec3(0.0, 0.0, 0.0);
  for(int m = 0; m < 4; m++) {
    ksl_axpy_vv(w[m], &e[m], &out);
  }
  return out;
}

/* R x for R the smallest rotation from u to w: c x + v x x + v (v . x) / (1
+ c) */
static ksl_vec3_t TurnSmallest(const ksl_vec3_t& v, double c,
                               const ksl_vec3_t& x) {
  ksl_vec3_t out, temp;
  ksl_product_av(c, &x, &out);
  ksl_cross_vv(&v, &x, &temp);
  ksl_axpy_vv(1.0, &temp, &out);
  ksl_axpy_vv(ksl_dot_vv(&v, &x) / (1.0 + c), &v, &out);
  return out;
}

void shift::core::body::AncfSection::DeclareParameters() {
  DeclareParameter("radius", &radius,
                   "radius of a solid circular section; or give area, "
                   "second_moment and polar_moment",
                   false);
  DeclareParameter("area", &area, "area of the section", false);
  DeclareParameter("second_moment", &second_moment,
                   "second moment of area of the section about an axis "
                   "through its centroid, the same for every axis",
                   false);
  DeclareParameter("polar_moment", &polar_moment,
                   "polar moment of area of the section (its rotary "
                   "inertia about the tangent, with density)",
                   false);
  DeclareParameter("width", &width,
                   "beam: width of a solid rectangular section, along the "
                   "section's e_2; with height",
                   false);
  DeclareParameter("height", &height,
                   "beam: height of a solid rectangular section, along the "
                   "section's e_3 (section_up at the root); with width",
                   false);
  DeclareParameter("second_moments", &second_moments,
                   "beam: [I_2, I_3], the second moments of area about the "
                   "section's e_2 and e_3; with area and torsion_constant",
                   false)
    .set_row_dim(2);
  DeclareParameter("torsion_constant", &torsion_constant,
                   "beam: the torsion constant J of the section (GJ its "
                   "torsional stiffness); with area and second_moments",
                   false);
  DeclareParameter("shear_coefficients", &shear_coefficients,
                   "shear_beam: [k_2, k_3], the shear stiffnesses k_2 GA "
                   "along the section's e_2 and k_3 GA along e_3 (default: "
                   "Cowper's, 6 (1 + nu) / (7 + 6 nu) for the circle, 10 (1 "
                   "+ nu) / (12 + 11 nu) for the rectangle; required with a "
                   "given area)",
                   false)
    .set_row_dim(2);
}

void shift::core::body::AncfSection::Properties(const std::string& owner,
                                                double* a, double* i,
                                                double* j) const {
  if(width > 0.0 || height > 0.0 || !second_moments.empty() ||
     torsion_constant > 0.0) {
    throw shift::core::Exception(
      "ANCF body '" + owner +
      "': width, height, second_moments and torsion_constant are keys of "
      "the beam's section, not the cable's");
  }
  const bool any = area > 0.0 || second_moment > 0.0 || polar_moment > 0.0;
  if(radius > 0.0 && !any) {
    const double r2 = radius * radius;
    *a = M_PI * r2;
    *i = 0.25 * M_PI * r2 * r2;
    *j = 0.5 * M_PI * r2 * r2;
    return;
  }
  if(!(radius > 0.0) && area > 0.0 && second_moment > 0.0 &&
     polar_moment > 0.0) {
    *a = area;
    *i = second_moment;
    *j = polar_moment;
    return;
  }
  throw shift::core::Exception(
    "ANCF body '" + owner +
    "': its section needs a positive radius, or else a positive area, "
    "second_moment and polar_moment");
}

void shift::core::body::AncfAttachment::DeclareParameters() {
  DeclareParameter("frame", &frame, "the frame of the body it ties", true);
  DeclareParameter("node", &node,
                   "the node that carries the frame (default: the node "
                   "nearest it): of a cable or beam, 0 at the start of the "
                   "path; of a shell, i (count_y + 1) + j at grid point (i, "
                   "j), i along x and j along y (i count_y + j on a closed "
                   "cylinder)",
                   false);
}

void shift::core::body::AncfLayer::DeclareParameters() {
  DeclareParameter("thickness", &thickness, "the layer's thickness", true);
  DeclareParameter("density", &density, "the layer's density", true);
  DeclareParameter("youngs_moduli", &youngs_moduli,
                   "[E_1, E_2, E_3], Young's moduli along the fibres (1), "
                   "across them in the shell's plane (2) and along the "
                   "normal (3)",
                   true)
    .set_row_dim(3);
  DeclareParameter("poisson_ratios", &poisson_ratios,
                   "[nu_12, nu_13, nu_23], Poisson's ratios (nu_ij the "
                   "contraction along j per strain along i)",
                   true)
    .set_row_dim(3);
  DeclareParameter("shear_moduli", &shear_moduli, "[G_12, G_13, G_23]", true)
    .set_row_dim(3);
  DeclareParameter("angle", &angle,
                   "the fibre direction 1 from the shell's x toward its y, "
                   "about the normal (radians; default 0)",
                   false);
}

void shift::core::body::AncfRevolved::DeclareParameters() {
  DeclareParameter("rim_radius", &rim_radius,
                   "the radius from the body's y axis from which the "
                   "profile's r is measured (required)",
                   true);
  DeclareParameter("profile", &profile,
                   "[[r, y], ...], the profile from one edge to the other "
                   "(a tire's beads), at least three points: r the radial "
                   "offset from rim_radius, y the position along the body's "
                   "y axis; interpolated by a cubic spline (required)",
                   true)
    .set_row_dim(-1)
    .set_column_dim(2);
}

void shift::core::body::AncfRegion::DeclareParameters() {
  DeclareParameter("elements", &elements,
                   "the number of elements of the band along x (required)",
                   true);
  DeclareParameter("layers", &layers,
                   "the band's layers, as the body's layers (required)", true);
}

void shift::core::body::AncfSurface::DeclareParameters() {
  DeclareParameter("cylinder", &cylinder,
                   "shell: the radius of a cylinder about the body's x axis "
                   "through (0, 0, -radius); the rectangle of size is wrapped "
                   "around it, its y along the circumference from the "
                   "origin, closed if size's y is the circumference",
                   false);
  DeclareParameter("revolved", &revolved,
                   "layered_shell: a profile revolved about the body's y "
                   "axis, closed around it; the grid's x runs along the "
                   "profile in elements of equal arc length, its y around "
                   "the axis, and r_x x r_y points out of the surface (no "
                   "size)",
                   false);
}

void shift::core::body::Ancf::DeclareParameters() {
  shift::core::body::Base::DeclareParameters();
  DeclareParameter("element", &element_,
                   "the element: cable (gradient-deficient beam: position "
                   "and slope at each node, no torsion), beam (thin beam: "
                   "position, slope and the section's angle about the axis "
                   "at each node, with torsion), shear_beam "
                   "(shear-deformable beam of three-node elements: "
                   "position and the two slopes across the section at each "
                   "node), shell (thin shell: "
                   "position, its two slopes and their cross derivative at "
                   "each node of a grid) or layered_shell (shear-deformable "
                   "shell of orthotropic layers: position and transverse "
                   "slope r_z at each node of a grid); default cable",
                   false);
  DeclareParameter("youngs_modulus", &youngs_modulus_,
                   "Young's modulus of the material (required)", false);
  DeclareParameter("poisson_ratio", &poisson_ratio_,
                   "Poisson's ratio of the material (required for the beam "
                   "and the shear_beam, whose shear modulus is E / (2 (1 + "
                   "nu)), and the shell; "
                   "the cable does not use it)",
                   false);
  DeclareParameter("section", &section_,
                   "the cross-section (required): for the cable, radius, or "
                   "area, second_moment and polar_moment; for the beam, "
                   "radius, or width and height, or area, second_moments "
                   "and torsion_constant",
                   false);
  DeclareParameter("section_up", &section_up_,
                   "beam: [x, y, z], the direction of the section's e_3 at "
                   "the root, in the body's origin coordinates, made normal "
                   "to the path (default: the reference frame's z, or its y "
                   "where the path runs along z)",
                   false)
    .set_row_dim(3);
  DeclareParameter("path", &path_,
                   "[[x, y, z], ...], the undeformed cable as a polyline in "
                   "the body's origin coordinates, at least two points "
                   "(required)",
                   false)
    .set_row_dim(-1)
    .set_column_dim(3);
  DeclareParameter("element_count", &element_count_,
                   "number of elements, of equal length along the path "
                   "(required)",
                   false);
  DeclareParameter("thickness", &thickness_,
                   "shell: the thickness (required; the layered_shell's "
                   "without layers)",
                   false);
  DeclareParameter("size", &size_,
                   "shell: [a, b], the lengths of the undeformed mid-surface "
                   "along x and y: a rectangle from the body's origin in its "
                   "x-y plane, or wrapped around surface's cylinder "
                   "(required)",
                   false)
    .set_row_dim(2);
  DeclareParameter("element_counts", &element_counts_,
                   "shell: [n_x, n_y], the number of elements along x and y "
                   "(required)",
                   false)
    .set_row_dim(2);
  DeclareParameter("layers", &layers_,
                   "layered_shell: the layers from the side opposite the "
                   "normal r_x x r_y to the side of it, each with "
                   "thickness, density, youngs_moduli, poisson_ratios, "
                   "shear_moduli and angle (default: one isotropic layer of "
                   "thickness, density, youngs_modulus and poisson_ratio)",
                   false);
  DeclareParameter("regions", &regions_,
                   "layered_shell: bands across x from x = 0, each with its "
                   "number of elements along x (summing to element_counts' "
                   "x) and its own layers, centred on the mid-surface (in "
                   "place of layers)",
                   false);
  DeclareParameter("interpolation", &interpolation_,
                   "layered_shell: bilinear (r and r_z at each node) or "
                   "bicubic (r, r_x, r_y, r_xy and the director at each "
                   "node: a mid-surface smooth across the elements, its "
                   "curvature the bending) (default bilinear)",
                   false);
  DeclareParameter("surface", &surface_,
                   "shell: the undeformed surface other than the flat "
                   "rectangle: cylinder, or revolved",
                   false);
  DeclareParameter("clamped_edge", &clamped_edge_,
                   "shell: x0, x1, y0 or y1, the edge at x = 0, x = a, y = 0 "
                   "or y = b whose nodes are fixed in the reference frame "
                   "(position, slopes and cross derivative), or x, both "
                   "edges x = 0 and x = a (a tire's beads on its rim); the "
                   "root node must lie on it",
                   false);
  DeclareParameter("damping_ratio", &damping_ratio_,
                   "damping ratio of the lowest mode of the cable at rest "
                   "with its root held; Kelvin-Voigt damping of the strains "
                   "damps the higher modes in proportion to their "
                   "frequency (default 0)",
                   false);
  DeclareParameter("color", &color_,
                   "color [r, g, b] (linear, 0 to 1) the viewer draws the "
                   "body in; default: the viewer's",
                   false)
    .set_row_dim(-1);
  DeclareParameter("clamped_root", &clamped_root_,
                   "whether the slope of the root node (the node nearest "
                   "the reference frame) is fixed in the reference frame; "
                   "false lets it stretch along its direction (the shell's "
                   "r_y then moves in the undeformed tangent plane) "
                   "(default true)",
                   false);
  DeclareParameter("attachments", &ancf_attachments_,
                   "the node that carries each frame listed (default: the "
                   "node nearest the frame); a frame no joint or chord uses "
                   "(a force module's or a sensor's) moves with the cable "
                   "only if listed here",
                   false);
}

void shift::core::body::Ancf::Connect() {
  shift::core::body::Base::Connect();
}

void shift::core::body::Ancf::NodeState(unsigned int i, const double* eta,
                                        ksl_vec3_t* r, ksl_vec3_t* r_x) const {
  *r = node_position_r_[i];
  *r_x = node_slope_r_[i];
  for(const Entry& entry : node_entries_[i]) {
    if(entry.component == 6) {
      continue;
    }
    const double value = entry.coefficient * eta[entry.j];
    if(entry.component < 3) {
      r->at[entry.component] += value;
    } else {
      r_x->at[entry.component - 3] += value;
    }
  }
}

void shift::core::body::Ancf::ElementCoordinates(unsigned int k,
                                                 const double* eta,
                                                 ksl_vec3_t e[4]) const {
  NodeState(k, eta, &e[0], &e[1]);
  NodeState(k + 1, eta, &e[2], &e[3]);
}

void shift::core::body::Ancf::CablePoint(unsigned int k, double xi,
                                         const double* eta, ksl_vec3_t* r,
                                         ksl_vec3_t* r_x) const {
  if(shear_beam_) {
    ksl_vec3_t position, slope, r_2, r_3;
    ShearAxisPoint(k, xi, eta, &position, &slope, &r_2, &r_3);
    ksl_product_dv(&d_or_, &position, r);
    ksl_product_drv(&d_or_.R, &slope, r_x);
    return;
  }
  ksl_vec3_t e[4];
  ElementCoordinates(k, eta, e);
  double v[4], d[4], dd[4];
  Hermite(xi, element_length_, v, d, dd);
  const ksl_vec3_t position = Combine(v, e);
  const ksl_vec3_t slope = Combine(d, e);
  ksl_product_dv(&d_or_, &position, r);
  ksl_product_drv(&d_or_.R, &slope, r_x);
}

void shift::core::body::Ancf::AxisPoint(unsigned int k, double xi,
                                        const double* eta,
                                        const double* eta_dot, ksl_vec3_t* p,
                                        ksl_vec3_t* p_dot) const {
  if(shear_beam_) {
    ksl_vec3_t slope, r_2, r_3;
    ShearAxisPoint(k, xi, eta, p, &slope, &r_2, &r_3);
  } else {
    ksl_vec3_t e[4];
    ElementCoordinates(k, eta, e);
    double v[4], d[4], dd[4];
    Hermite(xi, element_length_, v, d, dd);
    *p = Combine(v, e);
  }
  if(!p_dot) {
    return;
  }
  *p_dot = ksl_vec3(0.0, 0.0, 0.0);
  if(!eta_dot) {
    return;
  }
  std::vector<std::pair<unsigned int, ksl_vec3_t>> map;
  AxisPointMap(k, xi, &map);
  for(const auto& [j, s] : map) {
    ksl_axpy_vv(eta_dot[j], &s, p_dot);
  }
}

void shift::core::body::Ancf::AxisPointMap(
  unsigned int k, double xi,
  std::vector<std::pair<unsigned int, ksl_vec3_t>>* map) const {
  if(shell_) {
    throw shift::core::Exception("Ancf " + get_name() +
                                 ": AxisPointMap needs a cable or a beam");
  }
  if(shear_beam_) {
    ShearAxisPointMap(k, xi, map);
    return;
  }
  map->clear();
  double v[4], d[4], dd[4];
  Hermite(xi, element_length_, v, d, dd);
  /* the element's nodes k and k + 1: r (components 0 to 2) by v[0] and
  v[2], r_x (3 to 5) by v[1] and v[3]; the beam's angle (6) does not move
  the axis */
  for(unsigned int c = 0; c < 2; c++) {
    for(const Entry& entry : node_entries_[k + c]) {
      if(entry.component > 5) {
        continue;
      }
      const double w = entry.component < 3 ? v[2 * c] : v[2 * c + 1];
      AddPointMapEntry(entry.j, entry.component % 3, w * entry.coefficient,
                       map);
    }
  }
}

void shift::core::body::Ancf::AddAxisForce(unsigned int k, double xi,
                                           const ksl_vec3_t& f,
                                           double* q_e) const {
  std::vector<std::pair<unsigned int, ksl_vec3_t>> map;
  AxisPointMap(k, xi, &map);
  for(const auto& [j, s] : map) {
    q_e[j] += ksl_dot_vv(&s, &f);
  }
}

double shift::core::body::Ancf::ElementForces(unsigned int k,
                                              const ksl_vec3_t e[4],
                                              const ksl_vec3_t* e_dot,
                                              ksl_vec3_t* q) const {
  const double l = element_length_;
  double energy = 0.0;
  for(int g = 0; g < kGauss; g++) {
    double v[4], d[4], dd[4];
    Hermite(kGaussXi[g], l, v, d, dd);
    const double w = kGaussWeight[g] * l;
    const ksl_vec3_t a = Combine(d, e);
    const ksl_vec3_t b = Combine(dd, e);
    const double epsilon = 0.5 * (ksl_dot_vv(&a, &a) - 1.0);
    const double depsilon = epsilon - epsilon_0_[k * kGauss + g];

    /* k = a x b / |a|^3 */
    ksl_vec3_t c;
    ksl_cross_vv(&a, &b, &c);
    const double la2 = ksl_dot_vv(&a, &a);
    const double la = std::sqrt(la2);
    const double la3 = la2 * la, la5 = la3 * la2;
    ksl_vec3_t kv;
    ksl_product_av(1.0 / la3, &c, &kv);
    const double kappa = ksl_vec3_l2norm(&kv);
    const double dkappa = kappa - kappa_0_[k * kGauss + g];
    energy += 0.5 * w * (ea_ * depsilon * depsilon + ei_ * dkappa * dkappa);
    if(!q) {
      continue;
    }

    double epsilon_dot = 0.0;
    ksl_vec3_t k_dot = ksl_vec3(0.0, 0.0, 0.0);
    if(e_dot && beta_ > 0.0) {
      const ksl_vec3_t a_dot = Combine(d, e_dot);
      const ksl_vec3_t b_dot = Combine(dd, e_dot);
      epsilon_dot = ksl_dot_vv(&a, &a_dot);
      /* k_dot = (a_dot x b + a x b_dot) / |a|^3 - 3 c (a . a_dot) / |a|^5 */
      ksl_vec3_t temp;
      ksl_cross_vv(&a_dot, &b, &k_dot);
      ksl_cross_vv(&a, &b_dot, &temp);
      ksl_axpy_vv(1.0, &temp, &k_dot);
      ksl_vec3_scale(&k_dot, 1.0 / la3);
      ksl_axpy_vv(-3.0 * epsilon_dot / la5, &c, &k_dot);
    }

    /* the axial stress: dU/de_m += w sigma d_m a */
    const double sigma = ea_ * (depsilon + beta_ * epsilon_dot);
    /* the bending: y = EI ((kappa - kappa_0) k / kappa + beta k_dot) (k
    itself where the cable is straight at rest), d(y . k)/da = (b x y) /
    |a|^3 - 3 (y . c) a / |a|^5 and d(y . k)/db = (y x a) / |a|^3 */
    const double kappa_0 = kappa_0_[k * kGauss + g];
    const double scale =
      kappa_0 == 0.0 ? 1.0 : (kappa > 1e-300 ? dkappa / kappa : 0.0);
    ksl_vec3_t y;
    ksl_product_av(ei_ * scale, &kv, &y);
    ksl_axpy_vv(ei_ * beta_, &k_dot, &y);
    ksl_vec3_t grad_a, grad_b;
    ksl_cross_vv(&b, &y, &grad_a);
    ksl_vec3_scale(&grad_a, 1.0 / la3);
    ksl_axpy_vv(-3.0 * ksl_dot_vv(&y, &c) / la5, &a, &grad_a);
    ksl_cross_vv(&y, &a, &grad_b);
    ksl_vec3_scale(&grad_b, 1.0 / la3);
    for(int m = 0; m < 4; m++) {
      ksl_axpy_vv(w * sigma * d[m], &a, &q[m]);
      ksl_axpy_vv(w * d[m], &grad_a, &q[m]);
      ksl_axpy_vv(w * dd[m], &grad_b, &q[m]);
    }
  }
  return energy;
}

void shift::core::body::Ancf::AddElasticForces(const double* eta,
                                               const double* eta_dot,
                                               double* bias_e) const {
  PrepareElementCoordinates();
  if(!ParallelElements()) {
    for(unsigned int k = 0; k < element_coordinates_.size(); k++) {
      AddElementForces(k, eta, eta_dot, bias_e);
    }
    return;
  }
  /* the elements of a color touch none of the same coordinates */
#pragma omp parallel
  for(const std::vector<unsigned int>& color : element_colors_) {
    const int count = static_cast<int>(color.size());
#pragma omp for schedule(dynamic, 4)
    for(int e = 0; e < count; e++) {
      AddElementForces(color[e], eta, eta_dot, bias_e);
    }
  }
}

void shift::core::body::Ancf::AddElementForces(unsigned int k,
                                               const double* eta,
                                               const double* eta_dot,
                                               double* bias_e) const {
  if(shell_) {
    if(bicubic_) {
      BicubicElementForces(k, eta, eta_dot, bias_e);
    } else if(layered_) {
      LayeredElementForces(k, eta, eta_dot, bias_e);
    } else {
      ShellElementForces(k, eta, eta_dot, bias_e);
    }
    return;
  }
  if(beam_) {
    BeamElementForces(k, eta, eta_dot, bias_e);
    return;
  }
  if(shear_beam_) {
    ShearElementForces(k, eta, eta_dot, bias_e);
    return;
  }
  ksl_vec3_t e[4], e_dot[4];
  ElementCoordinates(k, eta, e);
  /* the rates: the undeformed coordinates do not move */
  for(unsigned int side = 0; side < 2; side++) {
    e_dot[2 * side] = ksl_vec3(0.0, 0.0, 0.0);
    e_dot[2 * side + 1] = ksl_vec3(0.0, 0.0, 0.0);
    for(const Entry& entry : node_entries_[k + side]) {
      ksl_vec3_t& target = e_dot[2 * side + (entry.component < 3 ? 0 : 1)];
      target.at[entry.component % 3] += entry.coefficient * eta_dot[entry.j];
    }
  }
  ksl_vec3_t q[4] = {ksl_vec3(0.0, 0.0, 0.0), ksl_vec3(0.0, 0.0, 0.0),
                     ksl_vec3(0.0, 0.0, 0.0), ksl_vec3(0.0, 0.0, 0.0)};
  ElementForces(k, e, e_dot, q);
  for(unsigned int side = 0; side < 2; side++) {
    for(const Entry& entry : node_entries_[k + side]) {
      const ksl_vec3_t& force = q[2 * side + (entry.component < 3 ? 0 : 1)];
      bias_e[entry.j] -= entry.coefficient * force.at[entry.component % 3];
    }
  }
}

void shift::core::body::Ancf::PrepareElementCoordinates() const {
  const unsigned int elements =
    shell_ ? shell_nx_ * shell_ny_ : get_element_count();
  if(element_coordinates_.size() == elements) {
    return;
  }
  element_coordinates_.assign(elements, {});
  for(unsigned int k = 0; k < elements; k++) {
    unsigned int nodes[4];
    int node_count = 2;
    if(shell_) {
      ShellCorners(k, nodes);
      node_count = 4;
    } else if(shear_beam_) {
      nodes[0] = 2 * k;
      nodes[1] = 2 * k + 1;
      nodes[2] = 2 * k + 2;
      node_count = 3;
    } else {
      nodes[0] = k;
      nodes[1] = k + 1;
    }
    std::vector<unsigned int>& coordinates = element_coordinates_[k];
    for(int c = 0; c < node_count; c++) {
      for(const Entry& entry : node_entries_[nodes[c]]) {
        coordinates.push_back(entry.j);
      }
    }
    std::sort(coordinates.begin(), coordinates.end());
    coordinates.erase(std::unique(coordinates.begin(), coordinates.end()),
                      coordinates.end());
  }
  /* greedy coloring: each element takes the first color that none of the
  elements before it sharing one of its coordinates has */
  std::vector<std::vector<unsigned int>> colors_of(get_elastic_count());
  element_colors_.clear();
  for(unsigned int k = 0; k < elements; k++) {
    std::vector<bool> taken(element_colors_.size(), false);
    for(unsigned int i : element_coordinates_[k]) {
      for(unsigned int color : colors_of[i]) {
        taken[color] = true;
      }
    }
    const unsigned int color = static_cast<unsigned int>(
      std::find(taken.begin(), taken.end(), false) - taken.begin());
    if(color == element_colors_.size()) {
      element_colors_.emplace_back();
    }
    element_colors_[color].push_back(k);
    for(unsigned int i : element_coordinates_[k]) {
      colors_of[i].push_back(color);
    }
  }
}

bool shift::core::body::Ancf::ParallelElements() const {
  return element_coordinates_.size() >= 128 && omp_get_max_threads() > 1 &&
         !omp_in_parallel();
}

void shift::core::body::Ancf::DifferenceElements(
  const std::function<void(unsigned int, const double*, const double*,
                           double*)>& force,
  const double* eta, const double* eta_dot, SparseSymmetric* stiffness,
  SparseSymmetric* damping) const {
  const unsigned int n = get_elastic_count();
  PrepareElementCoordinates();
  for(SparseSymmetric* matrix : {stiffness, damping}) {
    if(matrix) {
      if(matrix->size() != n) {
        *matrix = ElementPattern(n);
      } else {
        matrix->SetZero();
      }
    }
  }
  if(n == 0) {
    return;
  }
  /* K_ij = -(Q_i(eta + h e_j) - Q_i(eta)) / h over the coordinates i, j of
  each element, and C likewise for the rates; the work arrays are cleared
  at the element's coordinates only. The elements of a color write rows of
  their own coordinates only, so they are differenced at once */
  const double root_epsilon = std::sqrt(DBL_EPSILON);
  auto difference = [&](unsigned int k, std::vector<double>& q,
                        std::vector<double>& q_dot, std::vector<double>& base,
                        std::vector<double>& changed) {
    const std::vector<unsigned int>& coordinates = element_coordinates_[k];
    for(unsigned int i : coordinates) {
      base[i] = 0.0;
    }
    force(k, eta, eta_dot, base.data());
    for(int velocity = 0; velocity < 2; velocity++) {
      SparseSymmetric* matrix = velocity ? damping : stiffness;
      if(!matrix) {
        continue;
      }
      std::vector<double>& varied = velocity ? q_dot : q;
      for(unsigned int j : coordinates) {
        const double h = root_epsilon * std::fmax(1.0, std::fabs(varied[j]));
        const double kept = varied[j];
        varied[j] = kept + h;
        for(unsigned int i : coordinates) {
          changed[i] = 0.0;
        }
        force(k, q.data(), q_dot.data(), changed.data());
        varied[j] = kept;
        for(unsigned int i : coordinates) {
          const double value = -(changed[i] - base[i]) / h;
          if(value != 0.0) {
            matrix->Add(i, j, value);
          }
        }
      }
    }
  };
  if(!ParallelElements()) {
    std::vector<double> q(eta, eta + n), q_dot(eta_dot, eta_dot + n);
    std::vector<double> base(n, 0.0), changed(n, 0.0);
    for(unsigned int k = 0; k < element_coordinates_.size(); k++) {
      difference(k, q, q_dot, base, changed);
    }
    return;
  }
#pragma omp parallel
  {
    std::vector<double> q(eta, eta + n), q_dot(eta_dot, eta_dot + n);
    std::vector<double> base(n, 0.0), changed(n, 0.0);
    for(const std::vector<unsigned int>& color : element_colors_) {
      const int count = static_cast<int>(color.size());
#pragma omp for schedule(dynamic, 2)
      for(int e = 0; e < count; e++) {
        difference(color[e], q, q_dot, base, changed);
      }
    }
  }
}

bool shift::core::body::Ancf::ElasticTangents(
  const double* eta, const double* eta_dot, const SparseSymmetric** stiffness,
  const SparseSymmetric** damping) const {
  DifferenceElements(
    [this](unsigned int k, const double* q, const double* q_dot, double* f) {
      AddElementForces(k, q, q_dot, f);
    },
    eta, eta_dot, &tangent_stiffness_, &tangent_damping_);
  *stiffness = &tangent_stiffness_;
  *damping = &tangent_damping_;
  return true;
}

double shift::core::body::Ancf::ElasticEnergy(const double* eta) const {
  double energy = 0.0;
  if(shell_) {
    for(unsigned int k = 0; k < shell_nx_ * shell_ny_; k++) {
      energy += bicubic_   ? BicubicElementForces(k, eta, nullptr, nullptr)
                : layered_ ? LayeredElementForces(k, eta, nullptr, nullptr)
                           : ShellElementForces(k, eta, nullptr, nullptr);
    }
    return energy;
  }
  if(beam_) {
    for(unsigned int k = 0; k < get_element_count(); k++) {
      energy += BeamElementForces(k, eta, nullptr, nullptr);
    }
    return energy;
  }
  if(shear_beam_) {
    for(unsigned int k = 0; k < get_element_count(); k++) {
      energy += ShearElementForces(k, eta, nullptr, nullptr);
    }
    return energy;
  }
  for(unsigned int k = 0; k < get_element_count(); k++) {
    ksl_vec3_t e[4];
    ElementCoordinates(k, eta, e);
    energy += ElementForces(k, e, nullptr, nullptr);
  }
  return energy;
}

shift::core::SparseSymmetric
shift::core::body::Ancf::ElementPattern(unsigned int count) const {
  std::vector<std::vector<unsigned int>> cliques;
  auto add = [&](const unsigned int* nodes, int node_count) {
    std::vector<unsigned int> clique;
    for(int c = 0; c < node_count; c++) {
      for(const Entry& entry : node_entries_[nodes[c]]) {
        clique.push_back(entry.j);
      }
    }
    cliques.push_back(std::move(clique));
  };
  if(shell_) {
    for(unsigned int k = 0; k < shell_nx_ * shell_ny_; k++) {
      unsigned int corner[4];
      ShellCorners(k, corner);
      add(corner, 4);
    }
  } else if(shear_beam_) {
    for(unsigned int k = 0; k < get_element_count(); k++) {
      const unsigned int nodes[3] = {2 * k, 2 * k + 1, 2 * k + 2};
      add(nodes, 3);
    }
  } else {
    for(unsigned int k = 0; k < get_element_count(); k++) {
      const unsigned int nodes[2] = {k, k + 1};
      add(nodes, 2);
    }
  }
  SparseSymmetric pattern;
  pattern.SetPattern(count, cliques);
  return pattern;
}

shift::core::SparseSymmetric
shift::core::body::Ancf::RestStiffness(unsigned int count) const {
  /* at rest the strains are their undeformed values, so the Hessian of U is
  sum w (EA g_e g_e^T + EI g_k g_k^T), with g_e and g_k the gradients of
  epsilon and kappa; where the undeformed cable is straight, kappa is not
  differentiable and EI J_k^T J_k, the Hessian of EI |k|^2 / 2, takes the
  place of the bending term */
  const size_t n = count;
  SparseSymmetric K = ElementPattern(count);
  const std::vector<double> eta(n, 0.0);
  const double l = element_length_;
  for(unsigned int k = 0; k < get_element_count(); k++) {
    ksl_vec3_t e[4];
    ElementCoordinates(k, eta.data(), e);
    /* the elastic coordinates of the element's 12 coordinates */
    std::vector<std::pair<int, const Entry*>> dofs;
    for(unsigned int side = 0; side < 2; side++) {
      for(const Entry& entry : node_entries_[k + side]) {
        dofs.emplace_back(6 * side + entry.component, &entry);
      }
    }
    for(int g = 0; g < kGauss; g++) {
      double v[4], d[4], dd[4];
      Hermite(kGaussXi[g], l, v, d, dd);
      const double w = kGaussWeight[g] * l;
      const ksl_vec3_t a = Combine(d, e);
      const ksl_vec3_t b = Combine(dd, e);
      ksl_vec3_t c;
      ksl_cross_vv(&a, &b, &c);
      const double la2 = ksl_dot_vv(&a, &a);
      const double la = std::sqrt(la2);
      const double la3 = la2 * la, la5 = la3 * la2;
      const bool straight = kappa_0_[k * kGauss + g] == 0.0;
      ksl_vec3_t k_hat = ksl_vec3(0.0, 0.0, 0.0);
      if(!straight) {
        ksl_product_av(1.0 / (la3 * kappa_0_[k * kGauss + g]), &c, &k_hat);
      }
      /* g_e and J_k of each of the element's 12 coordinates: local index
      6 side + (0-2 position, 3-5 slope); its weight m in (r_a, r_x,a, r_b,
      r_x,b) is 2 side + (slope) */
      double g_e[12];
      ksl_vec3_t J_k[12];
      for(int local = 0; local < 12; local++) {
        const int side = local / 6, component = local % 6;
        const int m = 2 * side + (component < 3 ? 0 : 1);
        const int axis = component % 3;
        g_e[local] = d[m] * a.at[axis];
        ksl_vec3_t unit = ksl_vec3(0.0, 0.0, 0.0);
        unit.at[axis] = 1.0;
        /* dk = (da x b + a x db) / |a|^3 - 3 c (a . da) / |a|^5 */
        ksl_vec3_t ua, ub;
        ksl_cross_vv(&unit, &b, &ua);
        ksl_cross_vv(&a, &unit, &ub);
        J_k[local] = ksl_vec3(0.0, 0.0, 0.0);
        ksl_axpy_vv(d[m] / la3, &ua, &J_k[local]);
        ksl_axpy_vv(dd[m] / la3, &ub, &J_k[local]);
        ksl_axpy_vv(-3.0 * d[m] * a.at[axis] / la5, &c, &J_k[local]);
      }
      for(const auto& [p, entry_p] : dofs) {
        for(const auto& [s, entry_s] : dofs) {
          double bending = straight
                             ? ksl_dot_vv(&J_k[p], &J_k[s])
                             : ksl_dot_vv(&k_hat, &J_k[p]) *
                                 ksl_dot_vv(&k_hat, &J_k[s]);
          const double value = w * (ea_ * g_e[p] * g_e[s] + ei_ * bending);
          K.Add(entry_p->j, entry_s->j,
                entry_p->coefficient * entry_s->coefficient * value);
        }
      }
    }
  }
  return K;
}

void shift::core::body::Ancf::BuildElastic(Frame* reference,
                                           const std::vector<FrameUse>& uses) {
  const std::string& name = get_name();
  auto fail = [&](const std::string& message) {
    throw shift::core::Exception("ANCF body '" + name + "': " + message);
  };
  if(element_ != "cable" && element_ != "beam" && element_ != "shear_beam" &&
     element_ != "shell" && element_ != "layered_shell") {
    fail("unknown element '" + element_ +
         "' (cable, beam, shear_beam, shell or layered_shell)");
  }
  beam_ = element_ == "beam";
  shear_beam_ = element_ == "shear_beam";
  layered_ = element_ == "layered_shell";
  shell_ = element_ == "shell" || layered_;
  if(auto value = Find("interpolation"); value && value->is_loaded_from_file()) {
    if(!layered_) {
      fail("interpolation is a key of the layered_shell, not the " + element_);
    }
    if(interpolation_ != "bilinear" && interpolation_ != "bicubic") {
      fail("unknown interpolation '" + interpolation_ +
           "' (bilinear or bicubic)");
    }
  }
  bicubic_ = layered_ && interpolation_ == "bicubic";
  has_sections_ = beam_;
  if(!reference) {
    fail("it has no parent joint");
  }
  if(!(layered_ &&
       (!layers_.get_data().empty() || !regions_.get_data().empty())) &&
     (!(density_ > 0.0) || !(youngs_modulus_ > 0.0))) {
    fail("it needs a positive density and youngs_modulus");
  }
  if(auto value = Find("poisson_ratio"); value && value->is_loaded_from_file()) {
    if(!(poisson_ratio_ > -1.0 && poisson_ratio_ < 0.5)) {
      fail("poisson_ratio must be between -1 and 0.5");
    }
  }
  if(!(damping_ratio_ >= 0.0)) {
    fail("damping_ratio must not be negative");
  }
  if(!color_.empty()) {
    if(color_.size() != 3) {
      fail("color must be [r, g, b]");
    }
    for(double c : color_) {
      if(!(c >= 0.0 && c <= 1.0)) {
        fail("color must be between 0 and 1");
      }
    }
  }
  for(const char* key : {"inertia", "center_of_mass"}) {
    if(auto value = Find(key); value && value->is_loaded_from_file()) {
      SHIFT_DEBUG("ANCF body '" + name + "': " + key +
                  " is not used; the mass properties come from the "
                  "geometry and the density");
    }
  }
  const char* shell_keys[] = {"thickness", "size", "element_counts",
                              "surface", "clamped_edge", "layers",
                              "regions"};
  if(!layered_ && !layers_.get_data().empty()) {
    fail("layers is a key of the layered_shell, not the " + element_);
  }
  if(!layered_ && !regions_.get_data().empty()) {
    fail("regions is a key of the layered_shell, not the " + element_);
  }
  if(shell_) {
    for(const char* key : {"path", "element_count", "section", "section_up"}) {
      if(auto value = Find(key); value && value->is_loaded_from_file()) {
        fail(std::string(key) + " is a key of the cable and the beam, not "
                                "the shell");
      }
    }
    if(layered_) {
      BuildLayeredShell(reference, uses);
    } else {
      BuildShell(reference, uses);
    }
    return;
  }
  for(const char* key : shell_keys) {
    if(auto value = Find(key); value && value->is_loaded_from_file()) {
      fail(std::string(key) + " is a key of the shell, not the " + element_);
    }
  }
  double area = 0.0, second_moment = 0.0, polar_moment = 0.0;
  if(!shear_beam_ && !section_.shear_coefficients.empty()) {
    fail("shear_coefficients is a key of the shear_beam's section, not the " +
         element_ + "'s");
  }
  if(beam_ || shear_beam_) {
    auto value = Find("poisson_ratio");
    if(!value || !value->is_loaded_from_file()) {
      fail("the " + element_ +
           " needs a poisson_ratio, for its shear modulus");
    }
    double i3 = 0.0, j = 0.0;
    section_.BeamProperties(name, &area, &second_moment, &i3, &j);
    if(shear_beam_) {
      const double nu = poisson_ratio_;
      const std::vector<double>& k = section_.shear_coefficients;
      double k2 = 0.0, k3 = 0.0;
      if(!k.empty()) {
        if(k.size() != 2 || !(k[0] > 0.0) || !(k[1] > 0.0)) {
          fail("shear_coefficients needs two positive values [k_2, k_3]");
        }
        k2 = k[0];
        k3 = k[1];
      } else if(section_.radius > 0.0) {
        k2 = k3 = 6.0 * (1.0 + nu) / (7.0 + 6.0 * nu);
      } else if(section_.width > 0.0) {
        k2 = k3 = 10.0 * (1.0 + nu) / (12.0 + 11.0 * nu);
      } else {
        fail("a section given by its area needs shear_coefficients [k_2, "
             "k_3]");
      }
      ga_ = youngs_modulus_ / (2.0 * (1.0 + nu)) * area;
      ga2_ = k2 * ga_;
      ga3_ = k3 * ga_;
      shear_area_ = area;
      shear_i2_ = second_moment;
      shear_i3_ = i3;
    }
    ei2_ = youngs_modulus_ * second_moment;
    ei3_ = youngs_modulus_ * i3;
    gj_ = youngs_modulus_ / (2.0 * (1.0 + poisson_ratio_)) * j;
    rotary_[0] = density_ * (second_moment + i3);
    rotary_[1] = density_ * second_moment;
    rotary_[2] = density_ * i3;
    polar_moment = 0.0;
    if(!section_up_.empty() && section_up_.size() != 3) {
      fail("section_up needs three coordinates");
    }
  } else {
    if(!section_up_.empty()) {
      fail("section_up is a key of the beam, not the cable");
    }
    section_.Properties(name, &area, &second_moment, &polar_moment);
  }
  draw_radius_ =
    section_.radius > 0.0 ? section_.radius : std::sqrt(area / M_PI);
  if((beam_ || shear_beam_) && section_.width > 0.0) {
    draw_half_width_ = 0.5 * section_.width;
    draw_half_height_ = 0.5 * section_.height;
  }
  if(path_.size() < 6 || path_.size() % 3 != 0) {
    fail("its path needs at least two points of three coordinates");
  }
  if(element_count_ < 1) {
    fail("element_count must be at least 1");
  }
  ea_ = youngs_modulus_ * area;
  ei_ = youngs_modulus_ * second_moment;

  /* the nodes, at equal arc lengths along the path, each with the path's
  direction there (the mean of the two directions at a corner) */
  const size_t points = path_.size() / 3;
  std::vector<ksl_vec3_t> vertex(points);
  for(size_t p = 0; p < points; p++) {
    vertex[p] = ksl_vec3(path_[3 * p], path_[3 * p + 1], path_[3 * p + 2]);
  }
  std::vector<double> arc(points, 0.0);
  std::vector<ksl_vec3_t> direction(points - 1);
  for(size_t p = 0; p + 1 < points; p++) {
    ksl_vec3_t d;
    ksl_subtract_vv(&vertex[p + 1], &vertex[p], &d);
    const double length = ksl_vec3_l2norm(&d);
    if(!(length > 0.0)) {
      fail("its path has two equal points in a row");
    }
    ksl_product_av(1.0 / length, &d, &direction[p]);
    arc[p + 1] = arc[p] + length;
  }
  const double total = arc.back();
  const unsigned int elements = (unsigned int)element_count_;
  element_length_ = total / elements;
  /* the nodes: the shear-deformable beam's elements have a node in their
  middle too */
  const unsigned int segments = shear_beam_ ? 2 * elements : elements;
  node_position_o_.resize(segments + 1);
  node_slope_o_.resize(segments + 1);
  for(unsigned int i = 0; i <= segments; i++) {
    const double s = total * i / segments;
    size_t p = 0;
    while(p + 2 < points && arc[p + 1] <= s) {
      p++;
    }
    ksl_vec3_t position = vertex[p];
    ksl_axpy_vv(s - arc[p], &direction[p], &position);
    node_position_o_[i] = position;
    ksl_vec3_t slope = direction[p];
    const double tolerance = 1e-12 * total;
    if(p > 0 && std::fabs(s - arc[p]) < tolerance) {
      ksl_add_vv(&direction[p - 1], &direction[p], &slope);
    } else if(p + 2 < points && std::fabs(s - arc[p + 1]) < tolerance) {
      ksl_add_vv(&direction[p], &direction[p + 1], &slope);
    }
    const double length = ksl_vec3_l2norm(&slope);
    if(!(length > 1e-9)) {
      fail("its path turns back on itself at a node");
    }
    ksl_product_av(1.0 / length, &slope, &node_slope_o_[i]);
  }

  /* the root: the node nearest the reference frame's origin */
  d_or_ = *reference->get_d_wrt_origin();
  double nearest = 1e300;
  for(unsigned int i = 0; i <= segments; i++) {
    ksl_vec3_t d;
    ksl_subtract_vv(&node_position_o_[i], &d_or_.t, &d);
    const double distance = ksl_vec3_l2norm(&d);
    if(distance < nearest) {
      nearest = distance;
      root_ = i;
    }
  }
  if(nearest > 1e-6 * total) {
    std::stringstream ss;
    ss << "ANCF body '" << name << "': its reference frame '"
       << reference->get_name() << "' is " << nearest
       << " from the root node " << root_ << ", which carries it rigidly";
    SHIFT_DEBUG(ss.str());
  }

  /* the undeformed nodes in r */
  node_position_r_.resize(segments + 1);
  node_slope_r_.resize(segments + 1);
  for(unsigned int i = 0; i <= segments; i++) {
    ksl_product_dinvv(&d_or_, &node_position_o_[i], &node_position_r_[i]);
    ksl_product_drinvv(&d_or_.R, &node_slope_o_[i], &node_slope_r_[i]);
  }

  /* the beams' directors: the section's e_3 at the root (section_up, or r's
  z, or its y), normal to the root's tangent, carried along the nodes by the
  smallest rotations between their tangents */
  if(beam_ || shear_beam_) {
    ksl_vec3_t up;
    if(section_up_.size() == 3) {
      const ksl_vec3_t up_o =
        ksl_vec3(section_up_[0], section_up_[1], section_up_[2]);
      ksl_product_drinvv(&d_or_.R, &up_o, &up);
    } else {
      up = ksl_vec3(0.0, 0.0, 1.0);
      if(std::fabs(node_slope_r_[root_].at[2]) > 0.9 *
                                                   ksl_vec3_l2norm(
                                                     &node_slope_r_[root_])) {
        up = ksl_vec3(0.0, 1.0, 0.0);
      }
    }
    director_r_.assign(segments + 1, ksl_vec3(0.0, 0.0, 0.0));
    ksl_vec3_t t;
    ksl_product_av(1.0 / ksl_vec3_l2norm(&node_slope_r_[root_]),
                   &node_slope_r_[root_], &t);
    ksl_axpy_vv(-ksl_dot_vv(&up, &t), &t, &up);
    const double norm = ksl_vec3_l2norm(&up);
    if(!(norm > 1e-6)) {
      fail("section_up runs along the path at the root");
    }
    ksl_product_av(1.0 / norm, &up, &director_r_[root_]);
    for(int step : {1, -1}) {
      for(int i = int(root_) + step; i >= 0 && i <= int(segments); i += step) {
        const ksl_vec3_t& u_raw = node_slope_r_[i - step];
        const ksl_vec3_t& w_raw = node_slope_r_[i];
        ksl_vec3_t u, w, v;
        ksl_product_av(1.0 / ksl_vec3_l2norm(&u_raw), &u_raw, &u);
        ksl_product_av(1.0 / ksl_vec3_l2norm(&w_raw), &w_raw, &w);
        ksl_cross_vv(&u, &w, &v);
        director_r_[i] =
          TurnSmallest(v, ksl_dot_vv(&u, &w), director_r_[i - step]);
      }
    }
  }
  /* the shear-deformable beam's slopes across the section at rest: r_3 the
  director, r_2 = r_3 x e_1 */
  if(shear_beam_) {
    shear_slopes_r_.resize(segments + 1);
    shear_slopes_o_.resize(segments + 1);
    for(unsigned int i = 0; i <= segments; i++) {
      ksl_vec3_t t;
      ksl_product_av(1.0 / ksl_vec3_l2norm(&node_slope_r_[i]),
                     &node_slope_r_[i], &t);
      ksl_vec3_t r2;
      ksl_cross_vv(&director_r_[i], &t, &r2);
      ksl_vec3_scale(&r2, 1.0 / ksl_vec3_l2norm(&r2));
      shear_slopes_r_[i] = {r2, director_r_[i]};
      for(int s = 0; s < 2; s++) {
        ksl_product_drv(&d_or_.R, &shear_slopes_r_[i][size_t(s)],
                        &shear_slopes_o_[i][size_t(s)]);
      }
    }
  }

  /* the elastic coordinates: position and slope(s) of every node but the
  root, in r's axes; the root's stretch along its tangent (the
  shear-deformable beam's along its two slopes) unless clamped */
  node_entries_.assign(segments + 1, {});
  unsigned int n = 0;
  for(unsigned int i = 0; i <= segments; i++) {
    if(i == root_) {
      if(!clamped_root_) {
        if(shear_beam_) {
          for(int s = 0; s < 2; s++) {
            for(int c = 0; c < 3; c++) {
              node_entries_[i].push_back(
                {3 + 3 * s + c, n, shear_slopes_r_[i][size_t(s)].at[c]});
            }
            n++;
          }
        } else {
          for(int c = 0; c < 3; c++) {
            node_entries_[i].push_back({3 + c, n, node_slope_r_[i].at[c]});
          }
          n++;
        }
      }
      continue;
    }
    const int per_node = shear_beam_ ? 9 : beam_ ? 7 : 6;
    for(int c = 0; c < per_node; c++) {
      node_entries_[i].push_back({c, n + (unsigned int)c, 1.0});
    }
    n += (unsigned int)per_node;
  }
  if(shear_beam_) {
    BuildShearBeam(reference, uses, n, total);
    return;
  }

  /* the undeformed strains at the Gauss points of the elastic forces */
  const std::vector<double> zero(n, 0.0);
  if(beam_) {
    beam_rest_.assign(size_t(elements) * kGauss * 4, 0.0);
    for(unsigned int k = 0; k < elements; k++) {
      for(int g = 0; g < kGauss; g++) {
        const BeamPoint p = BeamPointAt(k, kGaussXi[g], zero.data(), nullptr);
        BeamStrains(p.a, p.b, p.theta, p.theta_x, p.d, p.d_x, k,
                    &beam_rest_[4 * (k * kGauss + g)], nullptr);
      }
    }
  }
  epsilon_0_.assign(elements * kGauss, 0.0);
  kappa_0_.assign(elements * kGauss, 0.0);
  for(unsigned int k = 0; k < elements; k++) {
    ksl_vec3_t e[4];
    ElementCoordinates(k, zero.data(), e);
    for(int g = 0; g < kGauss; g++) {
      double v[4], d[4], dd[4];
      Hermite(kGaussXi[g], element_length_, v, d, dd);
      const ksl_vec3_t a = Combine(d, e);
      const ksl_vec3_t b = Combine(dd, e);
      ksl_vec3_t c;
      ksl_cross_vv(&a, &b, &c);
      const double la = ksl_vec3_l2norm(&a);
      epsilon_0_[k * kGauss + g] = 0.5 * (la * la - 1.0);
      /* exactly zero where straight, to round-off */
      const double kappa = ksl_vec3_l2norm(&c) / (la * la * la);
      kappa_0_[k * kGauss + g] = kappa < 1e-9 / element_length_ ? 0.0 : kappa;
    }
  }

  /* the points: four Gauss points per element, their shapes S(xi_g) in
  the origin's coordinates */
  const size_t point_count = size_t(elements) * kMassPoints;
  std::vector<ksl_vec3_t> positions(point_count);
  std::vector<double> masses(point_count);
  std::vector<ksl_mat3x3_t> rotary(point_count);
  std::vector<std::vector<ShapeEntry>> shapes(point_count);
  /* r's axes in the origin's coordinates */
  ksl_vec3_t axis_o[3];
  for(int c = 0; c < 3; c++) {
    ksl_vec3_t unit = ksl_vec3(0.0, 0.0, 0.0);
    unit.at[c] = 1.0;
    ksl_product_drv(&d_or_.R, &unit, &axis_o[c]);
  }
  for(unsigned int k = 0; k < elements; k++) {
    const ksl_vec3_t e[4] = {node_position_o_[k], node_slope_o_[k],
                             node_position_o_[k + 1], node_slope_o_[k + 1]};
    for(int g = 0; g < kMassPoints; g++) {
      const size_t p = size_t(k) * kMassPoints + size_t(g);
      double v[4], d[4], dd[4];
      Hermite(kMassXi[g], element_length_, v, d, dd);
      positions[p] = Combine(v, e);
      const double length = kMassWeight[g] * element_length_;
      masses[p] = density_ * area * length;
      ksl_vec3_t tangent = Combine(d, e);
      ksl_vec3_scale(&tangent, 1.0 / ksl_vec3_l2norm(&tangent));
      rotary[p] = {};
      for(int col = 0; col < 3; col++) {
        for(int row = 0; row < 3; row++) {
          rotary[p].at[col][row] = density_ * polar_moment * length *
                                   tangent.at[row] * tangent.at[col];
        }
      }
      for(unsigned int side = 0; side < 2; side++) {
        for(const Entry& entry : node_entries_[k + side]) {
          if(entry.component == 6) {
            continue;
          }
          const int m = 2 * int(side) + (entry.component < 3 ? 0 : 1);
          AddShape(&shapes[p], entry.j, v[m] * entry.coefficient,
                   axis_o[entry.component % 3]);
        }
      }
    }
  }

  /* the stiffness at rest, and the elastic mass matrix for the lowest
  frequency: by inverse iteration, x <- K^-1 M x, with the Rayleigh
  quotient */
  SparseSymmetric stiffness = beam_ ? BeamRestStiffness(n) : RestStiffness(n);
  SparseSymmetric damping;
  beta_ = 0.0;
  if(damping_ratio_ > 0.0 && n > 0) {
    const double omega = LowestFrequency(stiffness, masses, shapes, n);
    beta_ = 2.0 * damping_ratio_ / omega;
    damping = stiffness;
    damping.Scale(beta_);
    std::stringstream ss;
    ss << "ANCF body '" << name << "': lowest frequency at rest " << omega
       << " rad/s, Kelvin-Voigt coefficient " << beta_ << " s";
    SHIFT_DEBUG(ss.str());
  }
  SetSparseModel(positions, masses, rotary, n, shapes, stiffness, damping);

  for(const FrameUse& use : uses) {
    if(use.joint == FrameUse::Joint::kPrismatic) {
      fail("a prismatic joint cannot slide along a cable (" + use.user + ")");
    }
  }
  TieNodes(reference, uses, node_position_o_, "the cable");
  n_elastic_ = n;
  if(beam_) {
    /* the node frames turn with their nodes' sections */
    node_rest_axes_t_.assign(get_node_count(), ksl_mat3x3_t{});
    for(unsigned int k = 0; k < get_node_count(); k++) {
      const unsigned int i = node_points_[k];
      BeamFrame f;
      MakeBeamFrame(node_slope_r_[i], director_r_[i], 0.0, 0, &f);
      const ksl_vec3_t* axes[3] = {&f.e1, &f.e2, &f.e3};
      for(int c = 0; c < 3; c++) {
        for(int row = 0; row < 3; row++) {
          node_rest_axes_t_[k].at[row][c] = axes[c]->at[row];
        }
      }
    }
  } else {
    SetupNodePaths();
  }

  std::stringstream ss;
  ss << "ANCF body '" << name << "': " << elements << " " << element_
     << " elements of "
     << element_length_ << ", root node " << root_ << ", " << n
     << " elastic coordinates, mass " << density_ * area * total;
  SHIFT_DEBUG(ss.str());
}

bool shift::core::body::Ancf::NodeElasticCoordinates(
  unsigned int k, std::vector<unsigned int>* coordinates) const {
  std::set<unsigned int> columns;
  for(const Entry& entry : node_entries_[node_points_[k]]) {
    columns.insert(entry.j);
  }
  if(layered_ && !bicubic_) {
    for(const Entry& entry : node_entries_[layered_frame_neighbor_[k]]) {
      if(entry.component < 3) {
        columns.insert(entry.j);
      }
    }
  }
  if(!shell_ && !beam_ && !shear_beam_) {
    for(unsigned int node : node_paths_[k]) {
      for(const Entry& entry : node_entries_[node]) {
        if(entry.component >= 3) {
          columns.insert(entry.j);
        }
      }
    }
  }
  coordinates->assign(columns.begin(), columns.end());
  return true;
}

void shift::core::body::Ancf::AddShape(std::vector<ShapeEntry>* point,
                                       unsigned int j, double scale,
                                       const ksl_vec3_t& direction) {
  for(ShapeEntry& entry : *point) {
    if(entry.j == j) {
      ksl_axpy_vv(scale, &direction, &entry.shape.lin);
      return;
    }
  }
  ShapeEntry entry;
  entry.j = j;
  entry.shape = ksl_screw(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  ksl_axpy_vv(scale, &direction, &entry.shape.lin);
  point->push_back(entry);
}

double shift::core::body::Ancf::LowestFrequency(
  const SparseSymmetric& stiffness, const std::vector<double>& masses,
  const std::vector<std::vector<ShapeEntry>>& shapes, unsigned int n) const {
  /* the elastic mass matrix, with the sections at rest (W^T I W), on the
  pairs of coordinates of each point and section, and the lowest frequency
  by inverse iteration, x <- K^-1 M x, with the Rayleigh quotient */
  const std::vector<double> zero(n, 0.0);
  std::vector<Section> rest_sections;
  EvaluateSections(zero.data(), nullptr, &rest_sections);
  std::vector<std::vector<unsigned int>> cliques;
  for(const std::vector<ShapeEntry>& point : shapes) {
    std::vector<unsigned int> clique;
    for(const ShapeEntry& entry : point) {
      clique.push_back(entry.j);
    }
    cliques.push_back(std::move(clique));
  }
  for(const Section& section : rest_sections) {
    std::vector<unsigned int> clique;
    for(const auto& entry : section.influence) {
      clique.push_back(entry.first);
    }
    cliques.push_back(std::move(clique));
  }
  SparseSymmetric mass_ee;
  mass_ee.SetPattern(n, cliques);
  /* consecutive points on the same coordinates sum their blocks first */
  std::vector<double> block;
  size_t run = 0;
  auto flush = [&]() {
    const std::vector<ShapeEntry>& entries = shapes[run];
    const size_t m = entries.size();
    for(size_t a = 0; a < m; a++) {
      for(size_t b = 0; b < m; b++) {
        mass_ee.Add(entries[a].j, entries[b].j, block[a * m + b]);
      }
    }
  };
  for(size_t p = 0; p < masses.size(); p++) {
    const std::vector<ShapeEntry>& entries = shapes[p];
    const size_t m = entries.size();
    if(p == 0 || !SameCoordinates(entries, shapes[run])) {
      if(p > 0) {
        flush();
      }
      run = p;
      block.assign(m * m, 0.0);
    }
    for(size_t a = 0; a < m; a++) {
      for(size_t b = 0; b < m; b++) {
        block[a * m + b] +=
          masses[p] * ksl_dot_vv(&entries[a].shape.lin, &entries[b].shape.lin);
      }
    }
  }
  if(!masses.empty()) {
    flush();
  }
  for(const Section& section : rest_sections) {
    for(const auto& [i, W_i] : section.influence) {
      ksl_vec3_t I_W;
      ksl_product_drv(&section.inertia, &W_i, &I_W);
      for(const auto& [j, W_j] : section.influence) {
        mass_ee.Add(i, j, ksl_dot_vv(&I_W, &W_j));
      }
    }
  }
  EnvelopeCholesky factor;
  if(!factor.Factor(stiffness)) {
    throw shift::core::Exception(
      "ANCF body '" + get_name() +
      "': its stiffness at rest is not positive definite");
  }
  std::vector<double> x(n), y(n), mx(n), my(n);
  for(unsigned int i = 0; i < n; i++) {
    x[i] = 1.0 + 0.1 * double(i % 7);
  }
  double lambda = 0.0;
  for(int iteration = 0; iteration < 500; iteration++) {
    mass_ee.Multiply(x.data(), mx.data());
    y = mx;
    factor.Solve(y.data());
    /* the Rayleigh quotient of y: y^T K y / y^T M y, with K y = M x */
    double yky = 0.0;
    for(unsigned int i = 0; i < n; i++) {
      yky += y[i] * mx[i];
    }
    const double ymy = mass_ee.Product(y.data(), y.data());
    const double next = yky / ymy;
    const double scale = 1.0 / std::sqrt(ymy);
    for(unsigned int i = 0; i < n; i++) {
      x[i] = y[i] * scale;
    }
    const bool converged =
      iteration > 0 && std::fabs(next - lambda) <= 1e-12 * next;
    lambda = next;
    if(converged) {
      break;
    }
  }
  return std::sqrt(lambda);
}

void shift::core::body::Ancf::TieNodes(Frame* reference,
                                       const std::vector<FrameUse>& uses,
                                       const std::vector<ksl_vec3_t>& positions,
                                       const char* what) {
  /* the nodes: the frames joints and chords use, other than the reference
  frame, and those listed */
  auto find_frame = [&](const std::string& frame_name) -> Frame* {
    for(auto& frame : get_frames()) {
      if(frame->get_name() == frame_name) {
        return frame.get();
      }
    }
    return nullptr;
  };
  auto listed_node = [&](const std::string& frame_name) {
    for(const auto& attachment : ancf_attachments_.get_data()) {
      if(attachment->frame == frame_name) {
        return attachment->node;
      }
    }
    return -1;
  };
  const int count = int(positions.size());
  std::set<std::string> tied;
  auto tie = [&](Frame* frame) {
    if(frame == reference || !tied.insert(frame->get_name()).second) {
      return;
    }
    int node = listed_node(frame->get_name());
    if(node < 0) {
      double best = 1e300;
      for(int i = 0; i < count; i++) {
        ksl_vec3_t d;
        ksl_subtract_vv(&positions[size_t(i)], &frame->get_d_wrt_origin()->t,
                        &d);
        const double distance = ksl_vec3_l2norm(&d);
        if(distance < best) {
          best = distance;
          node = i;
        }
      }
    }
    if(node >= count) {
      throw shift::core::Exception(
        "ANCF body '" + get_name() + "': the attachment of frame '" +
        frame->get_name() + "' names node " + std::to_string(node) + "; " +
        what + " has nodes 0 to " + std::to_string(count - 1));
    }
    SetNode(frame->get_name(), (unsigned int)node);
  };
  for(const FrameUse& use : uses) {
    tie(use.frame);
  }
  for(const auto& attachment : ancf_attachments_.get_data()) {
    Frame* frame = find_frame(attachment->frame);
    if(!frame) {
      throw shift::core::Exception("ANCF body '" + get_name() +
                                   "': it has no frame '" + attachment->frame +
                                   "' to attach");
    }
    tie(frame);
  }
  ResolveNodes();
}

void shift::core::body::Ancf::NodeTangent(unsigned int i, const double* eta,
                                          const double* rate, ksl_vec3_t* t,
                                          ksl_vec3_t* t_dot,
                                          ksl_vec3_t* t_ddot) const {
  ksl_vec3_t p, a;
  NodeState(i, eta, &p, &a);
  const double l = ksl_vec3_l2norm(&a);
  ksl_product_av(1.0 / l, &a, t);
  *t_dot = ksl_vec3(0.0, 0.0, 0.0);
  *t_ddot = ksl_vec3(0.0, 0.0, 0.0);
  if(!rate) {
    return;
  }
  ksl_vec3_t a_dot = ksl_vec3(0.0, 0.0, 0.0);
  for(const Entry& entry : node_entries_[i]) {
    if(entry.component >= 3) {
      a_dot.at[entry.component - 3] += entry.coefficient * rate[entry.j];
    }
  }
  /* t_dot = (I - t t^T) a_dot / l; the part of t_ddot quadratic in the
  rates, -2 (l_dot / l) t_dot - |t_dot|^2 t */
  const double l_dot = ksl_dot_vv(t, &a_dot);
  *t_dot = a_dot;
  ksl_axpy_vv(-l_dot, t, t_dot);
  ksl_vec3_scale(t_dot, 1.0 / l);
  ksl_axpy_vv(-2.0 * l_dot / l, t_dot, t_ddot);
  ksl_axpy_vv(-ksl_dot_vv(t_dot, t_dot), t, t_ddot);
}

void shift::core::body::Ancf::ChainRotation(unsigned int k, const double* eta,
                                            const double* rate,
                                            ksl_mat3x3_t* P,
                                            ksl_vec3_t* omega,
                                            ksl_vec3_t* alpha) const {
  const std::vector<unsigned int>& path = node_paths_[k];
  ksl_mat3x3_setIdentity(P);
  *omega = ksl_vec3(0.0, 0.0, 0.0);
  *alpha = ksl_vec3(0.0, 0.0, 0.0);
  ksl_vec3_t u, u_dot, u_ddot;
  NodeTangent(path[0], eta, rate, &u, &u_dot, &u_ddot);
  for(size_t m = 1; m < path.size(); m++) {
    ksl_vec3_t w, w_dot, w_ddot;
    NodeTangent(path[m], eta, rate, &w, &w_dot, &w_ddot);
    const double c = ksl_dot_vv(&u, &w);
    if(!(1.0 + c > 1e-9)) {
      throw shift::core::Exception(
        "ANCF body '" + get_name() + "': the cable folds back on itself "
        "between nodes " + std::to_string(path[m - 1]) + " and " +
        std::to_string(path[m]) + ", where the orientation of frame '" +
        node_frames_[k]->get_name() + "' is not defined");
    }
    const double inv = 1.0 / (1.0 + c);
    ksl_vec3_t v;
    ksl_cross_vv(&u, &w, &v);
    /* R_m, and P <- R_m P column by column */
    for(int col = 0; col < 3; col++) {
      ksl_vec3_t column = ksl_vec3(P->at[col][0], P->at[col][1], P->at[col][2]);
      const ksl_vec3_t turned = TurnSmallest(v, c, column);
      for(int row = 0; row < 3; row++) {
        P->at[col][row] = turned.at[row];
      }
    }
    if(rate) {
      /* omega_R = v_dot + (v x v_dot - c_dot v) / (1 + c), v_dot = u_dot x w
      + u x w_dot, c_dot = u_dot . w + u . w_dot; alpha_R its rate at fixed
      second derivatives of the slopes */
      ksl_vec3_t v_dot, temp;
      ksl_cross_vv(&u_dot, &w, &v_dot);
      ksl_cross_vv(&u, &w_dot, &temp);
      ksl_axpy_vv(1.0, &temp, &v_dot);
      const double c_dot = ksl_dot_vv(&u_dot, &w) + ksl_dot_vv(&u, &w_dot);
      ksl_vec3_t q;
      ksl_cross_vv(&v, &v_dot, &q);
      ksl_axpy_vv(-c_dot, &v, &q); /* q = v x v_dot - c_dot v */
      ksl_vec3_t omega_r = v_dot;
      ksl_axpy_vv(inv, &q, &omega_r);
      /* v_ddot = u_ddot x w + 2 u_dot x w_dot + u x w_ddot, c_ddot alike */
      ksl_vec3_t v_ddot;
      ksl_cross_vv(&u_ddot, &w, &v_ddot);
      ksl_cross_vv(&u_dot, &w_dot, &temp);
      ksl_axpy_vv(2.0, &temp, &v_ddot);
      ksl_cross_vv(&u, &w_ddot, &temp);
      ksl_axpy_vv(1.0, &temp, &v_ddot);
      const double c_ddot = ksl_dot_vv(&u_ddot, &w) +
                            2.0 * ksl_dot_vv(&u_dot, &w_dot) +
                            ksl_dot_vv(&u, &w_ddot);
      /* alpha_R = v_ddot + (v x v_ddot - c_ddot v - c_dot v_dot) / (1 + c) -
      q c_dot / (1 + c)^2 */
      ksl_vec3_t alpha_r = v_ddot;
      ksl_cross_vv(&v, &v_ddot, &temp);
      ksl_axpy_vv(-c_ddot, &v, &temp);
      ksl_axpy_vv(-c_dot, &v_dot, &temp);
      ksl_axpy_vv(inv, &temp, &alpha_r);
      ksl_axpy_vv(-c_dot * inv * inv, &q, &alpha_r);
      /* omega <- omega_R + R omega, alpha <- alpha_R + omega_R x (R omega) +
      R alpha */
      const ksl_vec3_t r_omega = TurnSmallest(v, c, *omega);
      const ksl_vec3_t r_alpha = TurnSmallest(v, c, *alpha);
      ksl_cross_vv(&omega_r, &r_omega, &temp);
      ksl_add_vv(&alpha_r, &temp, alpha);
      ksl_axpy_vv(1.0, &r_alpha, alpha);
      ksl_add_vv(&omega_r, &r_omega, omega);
    }
    u = w;
    u_dot = w_dot;
    u_ddot = w_ddot;
  }
}

void shift::core::body::Ancf::SetupNodePaths() {
  const unsigned int count = get_node_count();
  node_paths_.assign(count, {});
  rest_inverse_.assign(count, ksl_mat3x3_t{});
  const std::vector<double> zero(n_elastic_, 0.0);
  for(unsigned int k = 0; k < count; k++) {
    const unsigned int i = node_points_[k];
    std::vector<unsigned int>& path = node_paths_[k];
    for(unsigned int m = root_;; m = m < i ? m + 1 : m - 1) {
      path.push_back(m);
      if(m == i) {
        break;
      }
    }
    ksl_mat3x3_t P;
    ksl_vec3_t omega, alpha;
    ChainRotation(k, zero.data(), nullptr, &P, &omega, &alpha);
    for(int col = 0; col < 3; col++) {
      for(int row = 0; row < 3; row++) {
        rest_inverse_[k].at[col][row] = P.at[row][col];
      }
    }
  }
}

void shift::core::body::Ancf::EvaluateNode(unsigned int k, const double* eta,
                                           const double* eta_dot,
                                           ksl_SE3_t* d_rk, ksl_screw_t* h_k,
                                           ksl_screw_t* gamma_k) const {
  if(layered_ && !bicubic_) {
    EvaluateLayeredNode(k, eta, eta_dot, d_rk, h_k, gamma_k);
    return;
  }
  if(shell_) {
    EvaluateShellNode(k, eta, eta_dot, d_rk, h_k, gamma_k);
    return;
  }
  if(beam_) {
    EvaluateBeamNode(k, eta, eta_dot, d_rk, h_k, gamma_k);
    return;
  }
  if(shear_beam_) {
    EvaluateShearNode(k, eta, eta_dot, d_rk, h_k, gamma_k);
    return;
  }
  const size_t n = get_elastic_count();
  const unsigned int i = node_points_[k];
  ksl_vec3_t p, a;
  NodeState(i, eta, &p, &a);

  /* the frame turned from its undeformed orientation by P(e) P(e_0)^T */
  ksl_mat3x3_t P, R;
  ksl_vec3_t omega, alpha;
  ChainRotation(k, eta, gamma_k ? eta_dot : nullptr, &P, &omega, &alpha);
  ksl_product_drdr(&P, &rest_inverse_[k], &R);
  const ksl_SE3_t* D_0 = node_frames_[k]->get_d_wrt_reference();
  ksl_vec3_t offset, offset_turned;
  ksl_subtract_vv(&D_0->t, &node_position_r_[i], &offset);
  ksl_product_drv(&R, &offset, &offset_turned);
  ksl_product_drdr(&R, &D_0->R, &d_rk->R);
  ksl_add_vv(&p, &offset_turned, &d_rk->t);

  /* in r, referred to its origin: h_j = {dp/d eta_j + p x W_j; W_j}, W_j
  the angular velocity per unit rate of eta_j, of the slopes of the nodes on
  the path */
  if(h_k) {
    for(size_t j = 0; j < n; j++) {
      h_k[j] = ksl_screw(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    }
    for(const Entry& entry : node_entries_[i]) {
      if(entry.component < 3) {
        h_k[entry.j].lin.at[entry.component] += entry.coefficient;
      }
    }
    std::vector<double> unit(n, 0.0);
    std::set<unsigned int> columns;
    for(unsigned int node : node_paths_[k]) {
      for(const Entry& entry : node_entries_[node]) {
        if(entry.component >= 3) {
          columns.insert(entry.j);
        }
      }
    }
    for(unsigned int j : columns) {
      unit[j] = 1.0;
      ksl_mat3x3_t P_j;
      ksl_vec3_t W, unused;
      ChainRotation(k, eta, unit.data(), &P_j, &W, &unused);
      unit[j] = 0.0;
      ksl_vec3_t moment;
      ksl_cross_vv(&p, &W, &moment);
      ksl_axpy_vv(1.0, &moment, &h_k[j].lin);
      ksl_axpy_vv(1.0, &W, &h_k[j].ang);
    }
  }
  /* sum_j h_dot_j eta_dot_j = {p_dot x omega + p x alpha; alpha} */
  if(gamma_k) {
    ksl_vec3_t p_dot = ksl_vec3(0.0, 0.0, 0.0);
    for(const Entry& entry : node_entries_[i]) {
      if(entry.component < 3) {
        p_dot.at[entry.component] += entry.coefficient * eta_dot[entry.j];
      }
    }
    ksl_vec3_t temp;
    ksl_cross_vv(&p_dot, &omega, &gamma_k->lin);
    ksl_cross_vv(&p, &alpha, &temp);
    ksl_axpy_vv(1.0, &temp, &gamma_k->lin);
    gamma_k->ang = alpha;
  }
}

/* the beam */

double shift::core::body::AncfSection::RectangleTorsion(double a, double b) {
  if(a < b) {
    const double t = a;
    a = b;
    b = t;
  }
  double sum = 0.0;
  for(int n = 1; n < 200; n += 2) {
    const double term = std::tanh(n * M_PI * a / (2.0 * b)) / std::pow(n, 5);
    sum += term;
    if(term < 1e-17 * sum) {
      break;
    }
  }
  return a * b * b * b / 3.0 * (1.0 - 192.0 / std::pow(M_PI, 5) * b / a * sum);
}

void shift::core::body::AncfSection::BeamProperties(const std::string& owner,
                                                    double* a, double* i2,
                                                    double* i3,
                                                    double* j) const {
  const bool circle = radius > 0.0;
  const bool rectangle = width > 0.0 || height > 0.0;
  const bool given =
    area > 0.0 || !second_moments.empty() || torsion_constant > 0.0;
  const bool cable_keys = second_moment > 0.0 || polar_moment > 0.0;
  auto fail = [&]() {
    throw shift::core::Exception(
      "ANCF body '" + owner +
      "': the beam's section needs a positive radius, or a positive width "
      "and height, or a positive area, second_moments [I_2, I_3] and "
      "torsion_constant (one of the three)");
  };
  if(cable_keys || int(circle) + int(rectangle) + int(given) != 1) {
    fail();
  }
  if(circle) {
    const double r2 = radius * radius;
    *a = M_PI * r2;
    *i2 = *i3 = 0.25 * M_PI * r2 * r2;
    *j = 0.5 * M_PI * r2 * r2;
  } else if(rectangle) {
    if(!(width > 0.0 && height > 0.0)) {
      fail();
    }
    *a = width * height;
    *i2 = width * height * height * height / 12.0;
    *i3 = height * width * width * width / 12.0;
    *j = RectangleTorsion(width, height);
  } else {
    if(!(area > 0.0 && second_moments.size() == 2 &&
         second_moments[0] > 0.0 && second_moments[1] > 0.0 &&
         torsion_constant > 0.0)) {
      fail();
    }
    *a = area;
    *i2 = second_moments[0];
    *i3 = second_moments[1];
    *j = torsion_constant;
  }
}

double shift::core::body::Ancf::NodeAngle(unsigned int i,
                                          const double* eta) const {
  double theta = 0.0;
  for(const Entry& entry : node_entries_[i]) {
    if(entry.component == 6) {
      theta += entry.coefficient * eta[entry.j];
    }
  }
  return theta;
}

template <typename F>
void shift::core::body::Ancf::ForLocal(unsigned int k, F f) const {
  for(unsigned int side = 0; side < 2; side++) {
    for(const Entry& entry : node_entries_[k + side]) {
      f(side, entry.component, entry.j, entry.coefficient);
    }
  }
}

void shift::core::body::Ancf::MakeBeamFrame(const ksl_vec3_t& a,
                                            const ksl_vec3_t& d, double theta,
                                            unsigned int k,
                                            BeamFrame* f) const {
  f->l = ksl_vec3_l2norm(&a);
  ksl_product_av(1.0 / f->l, &a, &f->e1);
  f->g = ksl_dot_vv(&d, &f->e1);
  f->d2 = ksl_dot_vv(&d, &d);
  ksl_vec3_t u = d;
  ksl_axpy_vv(-f->g, &f->e1, &u);
  f->m = ksl_vec3_l2norm(&u);
  if(!(f->m > 1e-3 * std::sqrt(f->d2))) {
    throw shift::core::Exception(
      "ANCF body '" + get_name() + "': the beam's axis in element " +
      std::to_string(k) +
      " has turned onto its director (a bend of a quarter turn toward the "
      "section's e_3 at rest, relative to the root), where the section's "
      "orientation is not defined");
  }
  ksl_product_av(1.0 / f->m, &u, &f->b3);
  ksl_cross_vv(&f->b3, &f->e1, &f->b2);
  f->c = std::cos(theta);
  f->s = std::sin(theta);
  ksl_product_av(f->c, &f->b2, &f->e2);
  ksl_axpy_vv(f->s, &f->b3, &f->e2);
  ksl_product_av(f->c, &f->b3, &f->e3);
  ksl_axpy_vv(-f->s, &f->b2, &f->e3);
}

ksl_vec3_t shift::core::body::Ancf::DirectorRate(const BeamFrame& f,
                                                 const ksl_vec3_t& x) {
  /* ((g/m)(b_2 . x) e_1 - (b_3 . x) b_2 + (b_2 . x) b_3) / l */
  const double p2 = ksl_dot_vv(&f.b2, &x) / f.l;
  const double p3 = ksl_dot_vv(&f.b3, &x) / f.l;
  ksl_vec3_t out;
  ksl_product_av(f.g / f.m * p2, &f.e1, &out);
  ksl_axpy_vv(-p3, &f.b2, &out);
  ksl_axpy_vv(p2, &f.b3, &out);
  return out;
}

ksl_vec3_t shift::core::body::Ancf::SectionQuadratic(const BeamFrame& f,
                                                     const ksl_vec3_t& a_dot,
                                                     double theta_dot) {
  /* the rate of omega_D = (g/m) p_2 e_1 - p_3 b_2 + p_2 b_3 at fixed a_dot,
  with p_i = b_i . a_dot / l: the frame turns at omega_D, d is fixed, so
  g_dot = m p_3, d(g/m)/dt = p_3 |d|^2 / m^2 and l_dot = e_1 . a_dot */
  const double p2 = ksl_dot_vv(&f.b2, &a_dot) / f.l;
  const double p3 = ksl_dot_vv(&f.b3, &a_dot) / f.l;
  const ksl_vec3_t omega = DirectorRate(f, a_dot);
  ksl_vec3_t e1_dot, b2_dot, b3_dot;
  ksl_cross_vv(&omega, &f.e1, &e1_dot);
  ksl_cross_vv(&omega, &f.b2, &b2_dot);
  ksl_cross_vv(&omega, &f.b3, &b3_dot);
  const double l_dot = ksl_dot_vv(&f.e1, &a_dot);
  const double p2_dot = (ksl_dot_vv(&b2_dot, &a_dot) - p2 * l_dot) / f.l;
  const double p3_dot = (ksl_dot_vv(&b3_dot, &a_dot) - p3 * l_dot) / f.l;
  const double gm = f.g / f.m;
  const double gm_dot = p3 * f.d2 / (f.m * f.m);
  ksl_vec3_t out;
  ksl_product_av(gm_dot * p2 + gm * p2_dot, &f.e1, &out);
  ksl_axpy_vv(gm * p2 + theta_dot, &e1_dot, &out);
  ksl_axpy_vv(-p3_dot, &f.b2, &out);
  ksl_axpy_vv(-p3, &b2_dot, &out);
  ksl_axpy_vv(p2_dot, &f.b3, &out);
  ksl_axpy_vv(p2, &b3_dot, &out);
  return out;
}

void shift::core::body::Ancf::BeamStrains(
  const ksl_vec3_t& a, const ksl_vec3_t& b, double theta, double theta_x,
  const ksl_vec3_t& d, const ksl_vec3_t& d_x, unsigned int k,
  double strain[4], double grad[4][8]) const {
  BeamFrame f;
  MakeBeamFrame(a, d, theta, k, &f);
  const double l = f.l, gm = f.g / f.m;
  const double beta2 = ksl_dot_vv(&b, &f.b2) / l;
  const double beta3 = ksl_dot_vv(&b, &f.b3) / l;
  const double c1 = ksl_dot_vv(&b, &f.e1) / l;
  const double dx_b2 = ksl_dot_vv(&d_x, &f.b2);
  const double dx_b3 = ksl_dot_vv(&d_x, &f.b3);
  const double dx_e1 = ksl_dot_vv(&d_x, &f.e1);
  const double tau = -(dx_b2 - f.g * beta2) / f.m;
  const double kappa2 = f.s * beta2 - f.c * beta3;
  const double kappa3 = f.c * beta2 + f.s * beta3;
  strain[0] = l;
  strain[1] = theta_x + tau;
  strain[2] = kappa2;
  strain[3] = kappa3;
  if(!grad) {
    return;
  }
  /* the gradients in r_x of beta_2, beta_3 and tau (their gradients in r_xx
  are b_2 / l, b_3 / l and (g/m) b_2 / l) */
  ksl_vec3_t g_beta2, g_beta3, g_tau;
  ksl_product_av((gm * beta3 - c1) / l, &f.b2, &g_beta2);
  ksl_axpy_vv(-beta2 / l, &f.e1, &g_beta2);
  ksl_product_av(-c1 / l, &f.b3, &g_beta3);
  ksl_axpy_vv(-gm * beta2 / l, &f.b2, &g_beta3);
  ksl_axpy_vv(-beta3 / l, &f.e1, &g_beta3);
  ksl_product_av(-(gm * dx_b3 - dx_e1) / (f.m * l), &f.b2, &g_tau);
  ksl_axpy_vv((beta2 + tau * f.g / f.m) / l, &f.b3, &g_tau);
  ksl_axpy_vv(gm, &g_beta2, &g_tau);
  for(int i = 0; i < 4; i++) {
    for(int c = 0; c < 8; c++) {
      grad[i][c] = 0.0;
    }
  }
  for(int c = 0; c < 3; c++) {
    grad[0][c] = f.e1.at[c];
    grad[1][c] = g_tau.at[c];
    grad[1][3 + c] = gm * f.b2.at[c] / l;
    grad[2][c] = f.s * g_beta2.at[c] - f.c * g_beta3.at[c];
    grad[2][3 + c] = (f.s * f.b2.at[c] - f.c * f.b3.at[c]) / l;
    grad[3][c] = f.c * g_beta2.at[c] + f.s * g_beta3.at[c];
    grad[3][3 + c] = (f.c * f.b2.at[c] + f.s * f.b3.at[c]) / l;
  }
  grad[1][7] = 1.0;
  grad[2][6] = kappa3;
  grad[3][6] = -kappa2;
}

shift::core::body::Ancf::BeamPoint
shift::core::body::Ancf::BeamPointAt(unsigned int k, double xi,
                                     const double* eta,
                                     const double* eta_dot) const {
  const double l = element_length_;
  double v[4], d[4], dd[4];
  Hermite(xi, l, v, d, dd);
  ksl_vec3_t e[4];
  ElementCoordinates(k, eta, e);
  BeamPoint p;
  p.a = Combine(d, e);
  p.b = Combine(dd, e);
  const double theta_a = NodeAngle(k, eta), theta_b = NodeAngle(k + 1, eta);
  p.theta = (1.0 - xi) * theta_a + xi * theta_b;
  p.theta_x = (theta_b - theta_a) / l;
  ksl_product_av(1.0 - xi, &director_r_[k], &p.d);
  ksl_axpy_vv(xi, &director_r_[k + 1], &p.d);
  ksl_subtract_vv(&director_r_[k + 1], &director_r_[k], &p.d_x);
  ksl_vec3_scale(&p.d_x, 1.0 / l);
  if(eta_dot) {
    ForLocal(k, [&](unsigned int side, int component, unsigned int j,
                    double coefficient) {
      const double rate = coefficient * eta_dot[j];
      if(component == 6) {
        p.theta_dot += (side ? xi : 1.0 - xi) * rate;
        p.theta_x_dot += (side ? 1.0 : -1.0) * rate / l;
        return;
      }
      const int m = 2 * int(side) + (component < 3 ? 0 : 1);
      p.a_dot.at[component % 3] += d[m] * rate;
      p.b_dot.at[component % 3] += dd[m] * rate;
    });
  }
  return p;
}

double shift::core::body::Ancf::BeamElementForces(unsigned int k,
                                                  const double* eta,
                                                  const double* eta_dot,
                                                  double* bias_e) const {
  const double l = element_length_;
  const double stiffness[4] = {ea_, gj_, ei2_, ei3_};
  double energy = 0.0;
  for(int g = 0; g < kGauss; g++) {
    const double xi = kGaussXi[g];
    const BeamPoint p = BeamPointAt(k, xi, eta, bias_e ? eta_dot : nullptr);
    double raw[4], grad[4][8];
    BeamStrains(p.a, p.b, p.theta, p.theta_x, p.d, p.d_x, k, raw,
                bias_e ? grad : nullptr);
    const double* rest = &beam_rest_[4 * (k * kGauss + g)];
    const double l0 = rest[0];
    const double w = kGaussWeight[g] * l * l0;
    /* the strains per undeformed length: (|r_x| - l0) / l0 and (kappa_i -
    kappa_i0) / l0 */
    double strain[4];
    for(int i = 0; i < 4; i++) {
      strain[i] = (raw[i] - rest[i]) / l0;
      energy += 0.5 * w * stiffness[i] * strain[i] * strain[i];
    }
    if(!bias_e) {
      continue;
    }
    /* dU/dv = w sum_i C_i (strain_i + beta strain_dot_i) grad_i / l0, v =
    (r_x, r_xx, theta, theta_x) */
    const double rate[8] = {p.a_dot.at[0], p.a_dot.at[1], p.a_dot.at[2],
                            p.b_dot.at[0], p.b_dot.at[1], p.b_dot.at[2],
                            p.theta_dot,   p.theta_x_dot};
    double force[8] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    for(int i = 0; i < 4; i++) {
      double strain_dot = 0.0;
      if(eta_dot && beta_ > 0.0) {
        for(int c = 0; c < 8; c++) {
          strain_dot += grad[i][c] * rate[c];
        }
        strain_dot /= l0;
      }
      const double stress =
        w * stiffness[i] * (strain[i] + beta_ * strain_dot) / l0;
      for(int c = 0; c < 8; c++) {
        force[c] += stress * grad[i][c];
      }
    }
    double v[4], d[4], dd[4];
    Hermite(xi, l, v, d, dd);
    ForLocal(k, [&](unsigned int side, int component, unsigned int j,
                    double coefficient) {
      double value;
      if(component == 6) {
        value = (side ? xi : 1.0 - xi) * force[6] +
                (side ? 1.0 : -1.0) / l * force[7];
      } else {
        const int m = 2 * int(side) + (component < 3 ? 0 : 1);
        value = d[m] * force[component % 3] + dd[m] * force[3 + component % 3];
      }
      bias_e[j] -= coefficient * value;
    });
  }
  return energy;
}

shift::core::SparseSymmetric
shift::core::body::Ancf::BeamRestStiffness(unsigned int count) const {
  /* at rest the strains vanish, so the Hessian of U is sum w C_i g_i g_i^T
  / l0^2, g_i the gradient of strain i in the elastic coordinates */
  const size_t n = count;
  SparseSymmetric K = ElementPattern(count);
  const std::vector<double> zero(n, 0.0);
  const double l = element_length_;
  const double stiffness[4] = {ea_, gj_, ei2_, ei3_};
  for(unsigned int k = 0; k < get_element_count(); k++) {
    for(int g = 0; g < kGauss; g++) {
      const double xi = kGaussXi[g];
      const BeamPoint p = BeamPointAt(k, xi, zero.data(), nullptr);
      double raw[4], grad[4][8];
      BeamStrains(p.a, p.b, p.theta, p.theta_x, p.d, p.d_x, k, raw, grad);
      const double l0 = beam_rest_[4 * (k * kGauss + g)];
      const double w = kGaussWeight[g] * l * l0;
      double v[4], d[4], dd[4];
      Hermite(xi, l, v, d, dd);
      /* the gradients of the strains in the element's elastic coordinates */
      std::vector<std::pair<unsigned int, std::array<double, 4>>> columns;
      ForLocal(k, [&](unsigned int side, int component, unsigned int j,
                      double coefficient) {
        std::array<double, 4> column;
        for(int i = 0; i < 4; i++) {
          double value;
          if(component == 6) {
            value = (side ? xi : 1.0 - xi) * grad[i][6] +
                    (side ? 1.0 : -1.0) / l * grad[i][7];
          } else {
            const int m = 2 * int(side) + (component < 3 ? 0 : 1);
            value = d[m] * grad[i][component % 3] +
                    dd[m] * grad[i][3 + component % 3];
          }
          column[i] = coefficient * value / l0;
        }
        columns.emplace_back(j, column);
      });
      for(const auto& [r, gr] : columns) {
        for(const auto& [c, gc] : columns) {
          double value = 0.0;
          for(int i = 0; i < 4; i++) {
            value += stiffness[i] * gr[i] * gc[i];
          }
          K.Add(r, c, w * value);
        }
      }
    }
  }
  return K;
}

void shift::core::body::Ancf::EvaluateSections(
  const double* eta, const double* eta_dot,
  std::vector<Section>* sections) const {
  sections->clear();
  if(!beam_) {
    return;
  }
  const double l = element_length_;
  const unsigned int elements = get_element_count();
  sections->resize(size_t(elements) * kMassPoints);
  for(unsigned int k = 0; k < elements; k++) {
    for(int g = 0; g < kMassPoints; g++) {
      const double xi = kMassXi[g];
      const BeamPoint p = BeamPointAt(k, xi, eta, eta_dot);
      BeamFrame f;
      MakeBeamFrame(p.a, p.d, p.theta, k, &f);
      Section& section = (*sections)[size_t(k) * kMassPoints + g];
      /* A diag(rotary) A^T, times the length */
      const double length = kMassWeight[g] * l;
      const ksl_vec3_t* axes[3] = {&f.e1, &f.e2, &f.e3};
      section.inertia = {};
      for(int i = 0; i < 3; i++) {
        const double value = rotary_[i] * length;
        for(int col = 0; col < 3; col++) {
          for(int row = 0; row < 3; row++) {
            section.inertia.at[col][row] +=
              value * axes[i]->at[row] * axes[i]->at[col];
          }
        }
      }
      /* W: Phi times the slope's weight, e_1 times the angle's */
      double v[4], d[4], dd[4];
      Hermite(xi, l, v, d, dd);
      section.influence.clear();
      ForLocal(k, [&](unsigned int side, int component, unsigned int j,
                      double coefficient) {
        ksl_vec3_t W;
        if(component == 6) {
          ksl_product_av(coefficient * (side ? xi : 1.0 - xi), &f.e1, &W);
        } else {
          const int m = 2 * int(side) + (component < 3 ? 0 : 1);
          ksl_vec3_t unit = ksl_vec3(0.0, 0.0, 0.0);
          unit.at[component % 3] = coefficient * d[m];
          W = DirectorRate(f, unit);
        }
        for(auto& [column, value] : section.influence) {
          if(column == j) {
            ksl_axpy_vv(1.0, &W, &value);
            return;
          }
        }
        section.influence.emplace_back(j, W);
      });
      section.gamma = eta_dot ? SectionQuadratic(f, p.a_dot, p.theta_dot)
                              : ksl_vec3(0.0, 0.0, 0.0);
    }
  }
}

void shift::core::body::Ancf::BeamSectionAxes(unsigned int k, double xi,
                                              const double* eta,
                                              ksl_mat3x3_t* A) const {
  BeamFrame f;
  if(shear_beam_) {
    /* the section axes b_1, b_2, b_3 of r_2 and r_3 */
    ksl_vec3_t r, r_x, r_2, r_3, c;
    ShearAxisPoint(k, xi, eta, &r, &r_x, &r_2, &r_3);
    ksl_cross_vv(&r_2, &r_3, &c);
    ksl_product_av(1.0 / ksl_vec3_l2norm(&c), &c, &f.e1);
    ksl_product_av(1.0 / ksl_vec3_l2norm(&r_2), &r_2, &f.e2);
    ksl_cross_vv(&f.e1, &f.e2, &f.e3);
  } else {
    const BeamPoint p = BeamPointAt(k, xi, eta, nullptr);
    MakeBeamFrame(p.a, p.d, p.theta, k, &f);
  }
  const ksl_vec3_t* axes[3] = {&f.e1, &f.e2, &f.e3};
  for(int c = 0; c < 3; c++) {
    ksl_vec3_t axis_o;
    ksl_product_drv(&d_or_.R, axes[c], &axis_o);
    for(int row = 0; row < 3; row++) {
      A->at[c][row] = axis_o.at[row];
    }
  }
}

void shift::core::body::Ancf::BeamStrainsAt(unsigned int k, double xi,
                                            const double* eta,
                                            double strain[4]) const {
  const BeamPoint p = BeamPointAt(k, xi, eta, nullptr);
  const BeamPoint p0 =
    BeamPointAt(k, xi, std::vector<double>(get_elastic_count(), 0.0).data(),
                nullptr);
  double raw[4], rest[4];
  BeamStrains(p.a, p.b, p.theta, p.theta_x, p.d, p.d_x, k, raw, nullptr);
  BeamStrains(p0.a, p0.b, p0.theta, p0.theta_x, p0.d, p0.d_x, k, rest,
              nullptr);
  for(int i = 0; i < 4; i++) {
    strain[i] = (raw[i] - rest[i]) / rest[0];
  }
}

void shift::core::body::Ancf::EvaluateBeamNode(unsigned int k,
                                               const double* eta,
                                               const double* eta_dot,
                                               ksl_SE3_t* d_rk,
                                               ksl_screw_t* h_k,
                                               ksl_screw_t* gamma_k) const {
  const size_t n = get_elastic_count();
  const unsigned int i = node_points_[k];
  ksl_vec3_t p, a;
  NodeState(i, eta, &p, &a);
  const double theta = NodeAngle(i, eta);
  BeamFrame f;
  MakeBeamFrame(a, director_r_[i], theta, i < get_element_count() ? i : i - 1,
                &f);

  /* the frame turned with the node's section: R = A A_0^T */
  ksl_mat3x3_t A, R;
  const ksl_vec3_t* axes[3] = {&f.e1, &f.e2, &f.e3};
  for(int c = 0; c < 3; c++) {
    for(int row = 0; row < 3; row++) {
      A.at[c][row] = axes[c]->at[row];
    }
  }
  ksl_product_drdr(&A, &node_rest_axes_t_[k], &R);
  const ksl_SE3_t* D_0 = node_frames_[k]->get_d_wrt_reference();
  ksl_vec3_t offset, offset_turned;
  ksl_subtract_vv(&D_0->t, &node_position_r_[i], &offset);
  ksl_product_drv(&R, &offset, &offset_turned);
  ksl_product_drdr(&R, &D_0->R, &d_rk->R);
  ksl_add_vv(&p, &offset_turned, &d_rk->t);

  /* in r, referred to its origin: h_j = {dp/d eta_j + p x W_j; W_j}, W_j =
  Phi (slope per eta_j) + e_1 (angle per eta_j) */
  if(h_k) {
    for(size_t j = 0; j < n; j++) {
      h_k[j] = ksl_screw(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    }
    for(const Entry& entry : node_entries_[i]) {
      ksl_vec3_t W = ksl_vec3(0.0, 0.0, 0.0);
      if(entry.component < 3) {
        h_k[entry.j].lin.at[entry.component] += entry.coefficient;
        continue;
      }
      if(entry.component == 6) {
        ksl_product_av(entry.coefficient, &f.e1, &W);
      } else {
        ksl_vec3_t unit = ksl_vec3(0.0, 0.0, 0.0);
        unit.at[entry.component - 3] = entry.coefficient;
        W = DirectorRate(f, unit);
      }
      ksl_vec3_t moment;
      ksl_cross_vv(&p, &W, &moment);
      ksl_axpy_vv(1.0, &moment, &h_k[entry.j].lin);
      ksl_axpy_vv(1.0, &W, &h_k[entry.j].ang);
    }
  }
  /* sum_j h_dot_j eta_dot_j = {p_dot x omega + p x alpha; alpha} */
  if(gamma_k) {
    ksl_vec3_t p_dot = ksl_vec3(0.0, 0.0, 0.0), a_dot = ksl_vec3(0.0, 0.0, 0.0);
    double theta_dot = 0.0;
    for(const Entry& entry : node_entries_[i]) {
      const double rate = entry.coefficient * eta_dot[entry.j];
      if(entry.component < 3) {
        p_dot.at[entry.component] += rate;
      } else if(entry.component < 6) {
        a_dot.at[entry.component - 3] += rate;
      } else {
        theta_dot += rate;
      }
    }
    ksl_vec3_t omega = DirectorRate(f, a_dot);
    ksl_axpy_vv(theta_dot, &f.e1, &omega);
    const ksl_vec3_t alpha = SectionQuadratic(f, a_dot, theta_dot);
    ksl_vec3_t temp;
    ksl_cross_vv(&p_dot, &omega, &gamma_k->lin);
    ksl_cross_vv(&p, &alpha, &temp);
    ksl_axpy_vv(1.0, &temp, &gamma_k->lin);
    gamma_k->ang = alpha;
  }
}

} // namespace body
} // namespace core
} // namespace shift
