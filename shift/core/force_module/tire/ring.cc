#include "shift/core/force_module/tire/ring.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <functional>

#include "ksl/SE3.h"
#include "ksl/coscrew.h"
#include "ksl/linalg.h"
#include "ksl/mat3x3.h"
#include "ksl/screw.h"
#include "ksl/vec3.h"

#include "shift/core/checkpoint.h"
#include "shift/core/context.h"
#include "shift/core/exception.h"
#include "shift/core/terrain/base.h"
#include "shift/core/terrain/scm.h"

void shift::core::force_module::tire::RingContact::DeclareParameters() {
  DeclareParameter("stiffness", &stiffness,
                   "pressure per depth of a tread node under the ground "
                   "(Pa/m, default 1e8): the tread rubber's compliance, "
                   "a millimetre or so under a car's load",
                   false);
  DeclareParameter("damping", &damping,
                   "pressure per rate of the depth (Pa s/m, default 0)",
                   false);
  DeclareParameter("friction", &friction,
                   "Coulomb friction coefficient (default 0.9)", false);
  DeclareParameter("slip_speed", &slip_speed,
                   "sliding speed (m/s) of the tanh regularization of the "
                   "friction (default 0.05)",
                   false);
  DeclareParameter("rim_stiffness", &rim_stiffness,
                   "stiffness (N/m) of the rim on the ground once the tread "
                   "reaches it (default 1e7)",
                   false);
  DeclareParameter("tread_rim_stiffness", &tread_rim_stiffness,
                   "stiffness (N/m) of the rim's cylinder on each tread "
                   "node that reaches it (default 3e7), so that the tread "
                   "stays outside the rim",
                   false);
}

void shift::core::force_module::tire::RingTire::DeclareParameters() {
  DeclareParameter("unloaded_radius", &unloaded_radius,
                   "radius of the unloaded tread (m)", true);
  DeclareParameter("width", &width, "width of the tread (m)", true);
  DeclareParameter("rim_radius", &rim_radius,
                   "radius of the rim's flange (m): where the sidewalls start "
                   "and the rim meets the ground at zero pressure",
                   true);
  DeclareParameter("nodes_around", &nodes_around,
                   "tread nodes around the tire (default 32)", false);
  DeclareParameter("nodes_across", &nodes_across,
                   "tread nodes across its width (default 3)", false);
  DeclareParameter("tread_mass", &tread_mass,
                   "mass of the tread and of the outer half of the "
                   "sidewalls (kg), shared by the nodes",
                   true);
  DeclareParameter("pressure", &pressure,
                   "inflation pressure (Pa, gauge)", true);
  DeclareParameter("sidewall_stiffness", &sidewall_stiffness,
                   "structural stiffness of the sidewalls, both together, per "
                   "metre of circumference (N/m per m): radial, lateral and "
                   "tangential; with vertical_stiffness, their ratios "
                   "(default [0, 0, 0]: none, the ratios [1, 1, 1])",
                   false)
    .set_row_dim(3);
  DeclareParameter("sidewall_pressure_stiffness",
                   &sidewall_pressure_stiffness,
                   "stiffness of the sidewalls per pascal of pressure, per "
                   "metre of circumference (N/m per m per Pa): radial, lateral "
                   "and tangential (default 0: the pressure stiffens the tire "
                   "through the tread's tension alone)",
                   false)
    .set_row_dim(3);
  DeclareParameter("damping_ratio", &damping_ratio,
                   "damping of the sidewalls, of the critical damping of a "
                   "node on them (default 0.023)",
                   false);
  DeclareParameter("sidewall_damping", &sidewall_damping,
                   "damping of the sidewalls, both together, per metre of "
                   "circumference (N s/m per m): radial, lateral and "
                   "tangential (default [-1, -1, -1]: of damping_ratio)",
                   false)
    .set_row_dim(3);
  DeclareParameter("tread_stiffness", &tread_stiffness,
                   "membrane stiffness of the tread (EA, N per m of width, "
                   "default 2e6)",
                   false);
  DeclareParameter("bending_stiffness", &bending_stiffness,
                   "bending stiffness of the tread along it (EI, N m per m "
                   "of width, default 20)",
                   false);
  DeclareParameter("vertical_stiffness", &vertical_stiffness,
                   "secant vertical stiffness (N/m) at reference_load on flat "
                   "ground at reference_pressure, to which the sidewalls are "
                   "fitted; needs reference_load",
                   false);
  DeclareParameter("structural_stiffness", &structural_stiffness,
                   "secant vertical stiffness (N/m) of the tire at zero "
                   "pressure, at the deflection of vertical_stiffness: with "
                   "it, sidewall_stiffness is fitted to it and "
                   "sidewall_pressure_stiffness, their ratios (default [1, 1, "
                   "1]), to vertical_stiffness (default 0: the pressure part "
                   "as given)",
                   false);
  DeclareParameter("reference_load", &reference_load,
                   "the load (N) of vertical_stiffness", false);
  DeclareParameter("reference_pressure", &reference_pressure,
                   "the pressure (Pa, gauge) of vertical_stiffness (default "
                   "pressure)",
                   false);
  DeclareParameter("gas_law", &gas_law,
                   "the pressure changes with the volume of the tire, "
                   "p V^gamma constant (default false: constant pressure)",
                   false);
  DeclareParameter("gamma", &gamma,
                   "exponent of gas_law (default 1, isothermal)", false);
  DeclareParameter("atmospheric_pressure", &atmospheric_pressure,
                   "absolute pressure outside (Pa, default 101325), of "
                   "gas_law",
                   false);
  DeclareParameter("substep", &substep,
                   "longest step (s) the nodes advance by (default 0: "
                   "chosen from the tread's stiffness and mass)",
                   false);
  DeclareParameter("contact", &contact,
                   "the tread's contact with the ground (RingContact)", false);
}

/* the unit radial direction of node i around, at the angle 2 pi i / n from
x toward z, and the tangential one, toward increasing angle */
static ksl_vec3_t Radial(int i, int n) {
  const double phi = 2.0 * M_PI * double(i) / double(n);
  return ksl_vec3(std::cos(phi), 0.0, std::sin(phi));
}
static ksl_vec3_t Tangential(int i, int n) {
  const double phi = 2.0 * M_PI * double(i) / double(n);
  return ksl_vec3(-std::sin(phi), 0.0, std::cos(phi));
}

void shift::core::force_module::tire::RingTire::Prepare(
  const std::string& owner, const ksl_vec3_t& gravity) {
  const std::string prefix = owner + ": ring: ";
  if(!(unloaded_radius > 0.0) || !(width > 0.0) || !(rim_radius > 0.0) ||
     !(rim_radius < unloaded_radius)) {
    throw shift::core::Exception(
      prefix + "needs 0 < rim_radius < unloaded_radius and a width");
  }
  if(nodes_around < 8 || nodes_across < 2) {
    throw shift::core::Exception(prefix +
                                 "needs nodes_around >= 8, nodes_across >= 2");
  }
  if(!(tread_mass > 0.0) || pressure < 0.0) {
    throw shift::core::Exception(prefix +
                                 "needs a tread_mass and a pressure >= 0");
  }
  for(auto* v : {&sidewall_stiffness, &sidewall_pressure_stiffness}) {
    if(v->size() != 3 || *std::min_element(v->begin(), v->end()) < 0.0) {
      throw shift::core::Exception(
        prefix + "sidewall stiffnesses are three values >= 0");
    }
  }
  if(sidewall_damping.size() != 3) {
    throw shift::core::Exception(prefix + "sidewall_damping is three values");
  }
  const bool given =
    *std::max_element(sidewall_stiffness.begin(), sidewall_stiffness.end()) >
    0.0;
  if(!given && !(vertical_stiffness > 0.0)) {
    throw shift::core::Exception(
      prefix + "needs sidewall_stiffness or vertical_stiffness");
  }
  if(structural_stiffness > 0.0 && !(vertical_stiffness > 0.0)) {
    throw shift::core::Exception(prefix +
                                 "structural_stiffness needs vertical_stiffness");
  }
  if(vertical_stiffness > 0.0 && !(reference_load > 0.0)) {
    throw shift::core::Exception(prefix +
                                 "vertical_stiffness needs reference_load");
  }
  if(!(tread_stiffness > 2.0 * std::max(pressure, reference_pressure) *
                           unloaded_radius)) {
    throw shift::core::Exception(
      prefix + "tread_stiffness must be well above the hoop tension "
               "pressure x unloaded_radius");
  }
  if(substep < 0.0 || !(gamma > 0.0) ||
     bending_stiffness < 0.0 || damping_ratio < 0.0 ||
     contact.stiffness < 0.0 || contact.friction < 0.0 ||
     !(contact.slip_speed > 0.0)) {
    throw shift::core::Exception(prefix + "a parameter is out of range");
  }
  gravity_ = gravity;
  node_mass_ = tread_mass / double(nodes_around * nodes_across);
  share_.assign(size_t(nodes_across), 1.0 / double(nodes_across - 1));
  share_.front() *= 0.5;
  share_.back() *= 0.5;
  y_.resize(size_t(nodes_across));
  for(int j = 0; j < nodes_across; j++) {
    y_[size_t(j)] = width * (-0.5 + double(j) / double(nodes_across - 1));
  }
  Tables();
  scale_ = 1.0;
  scale_pressure_ = 1.0;
  if(vertical_stiffness > 0.0) {
    const double p = reference_pressure >= 0.0 ? reference_pressure : pressure;
    const double delta = reference_load / vertical_stiffness;
    if(!(delta < 0.8 * (unloaded_radius - rim_radius))) {
      throw shift::core::Exception(
        prefix + "reference_load / vertical_stiffness is past the rim");
    }
    scale_pressure_ = 1.0;
    if(structural_stiffness > 0.0) {
      if(!(structural_stiffness < vertical_stiffness)) {
        throw shift::core::Exception(
          prefix + "structural_stiffness must be below vertical_stiffness");
      }
      /* the structure alone at zero pressure, then the pressure's part */
      scale_pressure_ = 0.0;
      scale_ = FitScale(prefix, structural_stiffness * delta, [&](double s) {
        return StaticLoad(delta, 0.0, s);
      });
      scale_pressure_ = FitScale(prefix, reference_load, [&](double s) {
        scale_pressure_ = s;
        return StaticLoad(delta, p, scale_);
      });
    } else {
      scale_ = FitScale(prefix, reference_load, [&](double s) {
        return StaticLoad(delta, p, s);
      });
    }
  }
  /* the substep: the longest with which (a) the bounds the stages take in
  every direction (of the tread's bending and what is left of its springs at
  rest, (gamma h)^2 k) are 3 % of a node's mass, so that they slow the slow
  modes by 1.5 % at most, and (b) the method keeps the frequencies up to 150
  Hz within 1 % (and their decay within 4e-4 of critical) */
  {
    const size_t count = size_t(get_node_count());
    std::vector<ksl_vec3_t> x(count), v(count, ksl_vec3(0.0, 0.0, 0.0)), f;
    const ksl_SE3_t hub = ksl_SE3_identity();
    for(int k = 0; k < get_node_count(); k++) {
      x[size_t(k)] = RestPoint(hub, k);
    }
    std::vector<double> stiffness, damping;
    Implicit implicit;
    NodeForces(hub, ksl_screw(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), pressure, x, v,
               false, nullptr, f, stiffness, damping, nullptr, nullptr,
               nullptr, &implicit);
    double most = 0.0;
    for(size_t k = 0; k < count; k++) {
      most = std::max(most, implicit.bound[k]);
    }
    /* both stages take the bounds as (gamma h / 2)^2 k */
    const double by_mass =
      std::sqrt(0.03 * node_mass_ / most) / (1.0 - 1.0 / std::sqrt(2.0));
    const double by_frequency = 5e-4;
    step_ = substep > 0.0 ? substep : std::min(by_mass, by_frequency);
  }
  started_ = false;
}

/* the scale of a part of the sidewalls with which load_of carries load:
the load rises with the scale; regula falsi (Illinois) on its logarithm,
from sidewalls far softer than any tire's to far stiffer (N/m per m, or
per m per Pa) */
double shift::core::force_module::tire::RingTire::FitScale(
  const std::string& prefix, double load,
  const std::function<double(double)>& load_of) {
  double low = 1e-6, high = 1e9;
  double fa = load_of(low) - load;
  if(fa > 0.0) {
    throw shift::core::Exception(
      prefix + "the tread alone carries more than the load fitted at its "
               "deflection: raise vertical_stiffness or structural_stiffness, "
               "or lower tread_stiffness");
  }
  double fb = load_of(high) - load;
  if(fb < 0.0) {
    throw shift::core::Exception(prefix +
                                 "vertical_stiffness is out of reach");
  }
  double a = std::log(low), b = std::log(high);
  double scale = std::sqrt(low * high);
  int side = 0;
  for(int k = 0; k < 80; k++) {
    const double c = (a * fb - b * fa) / (fb - fa);
    scale = std::exp(c);
    const double fc = load_of(scale) - load;
    if(std::fabs(fc) < 1e-4 * load) {
      break;
    }
    if(fc * fb > 0.0) {
      b = c;
      fb = fc;
      if(side == -1) {
        fa *= 0.5;
      }
      side = -1;
    } else {
      a = c;
      fa = fc;
      if(side == 1) {
        fb *= 0.5;
      }
      side = 1;
    }
  }
  return scale;
}

void shift::core::force_module::tire::RingTire::SidewallStiffness(
  double p, double scale, double k[3], double c[3]) const {
  const double length = 2.0 * M_PI * unloaded_radius / double(nodes_around);
  for(int a = 0; a < 3; a++) {
    const bool given = sidewall_stiffness[0] > 0.0 ||
                       sidewall_stiffness[1] > 0.0 ||
                       sidewall_stiffness[2] > 0.0;
    const double structural = given ? sidewall_stiffness[size_t(a)] : 1.0;
    const bool ratios = structural_stiffness > 0.0 &&
                        !(sidewall_pressure_stiffness[0] > 0.0 ||
                          sidewall_pressure_stiffness[1] > 0.0 ||
                          sidewall_pressure_stiffness[2] > 0.0);
    const double by_pressure =
      scale_pressure_ *
      (ratios ? 1.0 : sidewall_pressure_stiffness[size_t(a)]);
    /* per node: its length of the circumference, shared across */
    k[a] = (scale * structural + by_pressure * p) * length /
           double(nodes_across);
    c[a] = sidewall_damping[size_t(a)] < 0.0
             ? 2.0 * damping_ratio * std::sqrt(k[a] * node_mass_)
             : sidewall_damping[size_t(a)] * length / double(nodes_across);
  }
}

ksl_vec3_t shift::core::force_module::tire::RingTire::RestPoint(
  const ksl_SE3_t& hub, int k) const {
  ksl_vec3_t point;
  ksl_product_dv(&hub, &rest_[size_t(k)], &point);
  return point;
}

void shift::core::force_module::tire::RingTire::Tables() {
  const int n = nodes_around, m = nodes_across;
  radial_.resize(size_t(n));
  tangential_.resize(size_t(n));
  for(int i = 0; i < n; i++) {
    radial_[size_t(i)] = Radial(i, n);
    tangential_[size_t(i)] = Tangential(i, n);
  }
  rest_.resize(size_t(n * m));
  bend_.resize(size_t(n * m));
  const double curvature = -2.0 * unloaded_radius * (1.0 - std::cos(2.0 * M_PI / n));
  for(int k = 0; k < n * m; k++) {
    const int i = k / m, j = k % m;
    rest_[size_t(k)] = radial_[size_t(i)];
    ksl_vec3_scale(&rest_[size_t(k)], unloaded_radius);
    rest_[size_t(k)].y = y_[size_t(j)];
    bend_[size_t(k)] = radial_[size_t(i)];
    ksl_vec3_scale(&bend_[size_t(k)], curvature);
  }
}

double shift::core::force_module::tire::RingTire::Pressure(
  const ksl_SE3_t& hub, const std::vector<ksl_vec3_t>& x) const {
  if(!gas_law) {
    return pressure;
  }
  /* the volume: that at rest and the panels' outward moves times their
  areas */
  const double v0 = M_PI *
                    (unloaded_radius * unloaded_radius -
                     rim_radius * rim_radius) *
                    width;
  const double panel = 2.0 * M_PI * unloaded_radius / double(nodes_around);
  double change = 0.0;
  for(int k = 0; k < get_node_count(); k++) {
    const int i = k / nodes_across, j = k % nodes_across;
    const ksl_vec3_t rest = RestPoint(hub, k);
    ksl_vec3_t u;
    ksl_product_drv(&hub.R, &radial_[size_t(i)], &u);
    ksl_vec3_t d;
    ksl_subtract_vv(&x[size_t(k)], &rest, &d);
    change += ksl_dot_vv(&d, &u) * panel * width * share_[size_t(j)];
  }
  const double v = std::max(v0 + change, 0.05 * v0);
  const double absolute = pressure + atmospheric_pressure;
  return absolute * std::pow(v0 / v, gamma) - atmospheric_pressure;
}

void shift::core::force_module::tire::RingTire::Implicit::Reset(
  size_t count) {
  plane.assign(4 * count, 0.0);
  plane_next.assign(4 * count, 0.0);
  plane_damping.assign(4 * count, 0.0);
  axis.assign(count, 0.0);
  axis_next.assign(count, 0.0);
  axis_across.assign(count, 0.0);
  axis_damping.assign(count, 0.0);
  bound.assign(count, 0.0);
  damping.assign(count, 0.0);
  plane_contact.assign(4 * count, 0.0);
  contact.assign(count, 0.0);
  axis_contact.assign(count, 0.0);
  axis_from_plane.assign(2 * count, 0.0);
}

bool shift::core::force_module::tire::RingTire::TreadOnRim(
  const ksl_SE3_t& hub, const ksl_vec3_t& point, ksl_vec3_t& force,
  ksl_vec3_t& u, double& turn) const {
  ksl_vec3_t q;
  ksl_subtract_vv(&point, &hub.t, &q);
  ksl_axpy_vv(-ksl_dot_vv(&q, &hub.v1), &hub.v1, &q);
  const double r = ksl_vec3_l2norm(&q);
  if(!(contact.tread_rim_stiffness > 0.0) || !(r < rim_radius) ||
     !(r > 1e-9)) {
    return false;
  }
  u = q;
  ksl_vec3_scale(&u, 1.0 / r);
  const double push = contact.tread_rim_stiffness * (rim_radius - r);
  force = u;
  ksl_vec3_scale(&force, push);
  turn = push / r;
  return true;
}

void shift::core::force_module::tire::RingTire::SolveCyclic(
  int n, int b, std::vector<double>& a, const std::vector<double>& next,
  std::vector<double>& r, std::vector<double>& work) {
  /* blocks of 2 and 3, the wheel's plane and the axle across 3 nodes, with
  their sizes known to the compiler */
  if(b == 2) {
    SolveCyclicOf<2>(n, b, a, next, r, work);
  } else if(b == 3) {
    SolveCyclicOf<3>(n, b, a, next, r, work);
  } else {
    SolveCyclicOf<0>(n, b, a, next, r, work);
  }
}

/* the inverse of the b x b block a (row major), in place: explicitly for 2
and 3, else by Gauss-Jordan elimination (the blocks are dominated by their
diagonals, the nodes' masses) */
template <int B>
static void InvertBlock(double* a, int size) {
  if constexpr(B == 2) {
    (void)size;
    const double inverse = 1.0 / (a[0] * a[3] - a[1] * a[2]);
    const double a0 = a[0];
    a[0] = a[3] * inverse;
    a[3] = a0 * inverse;
    a[1] = -a[1] * inverse;
    a[2] = -a[2] * inverse;
  } else if constexpr(B == 3) {
    (void)size;
    ksl_mat3x3_t m, inverse;
    for(int r = 0; r < 3; r++) {
      for(int c = 0; c < 3; c++) {
        m.v[c].at[r] = a[3 * r + c];
      }
    }
    ksl_mat3x3_inverted(&m, &inverse);
    for(int r = 0; r < 3; r++) {
      for(int c = 0; c < 3; c++) {
        a[3 * r + c] = inverse.v[c].at[r];
      }
    }
  } else {
    const int b = size;
    std::vector<double> work(size_t(2 * b * b), 0.0);
    for(int r = 0; r < b; r++) {
      for(int c = 0; c < b; c++) {
        work[size_t(r * 2 * b + c)] = a[r * b + c];
      }
      work[size_t(r * 2 * b + b + r)] = 1.0;
    }
    for(int c = 0; c < b; c++) {
      const double pivot = 1.0 / work[size_t(c * 2 * b + c)];
      for(int q = 0; q < 2 * b; q++) {
        work[size_t(c * 2 * b + q)] *= pivot;
      }
      for(int r = 0; r < b; r++) {
        const double factor = work[size_t(r * 2 * b + c)];
        if(r == c || factor == 0.0) {
          continue;
        }
        for(int q = 0; q < 2 * b; q++) {
          work[size_t(r * 2 * b + q)] -= factor * work[size_t(c * 2 * b + q)];
        }
      }
    }
    for(int r = 0; r < b; r++) {
      for(int c = 0; c < b; c++) {
        a[r * b + c] = work[size_t(r * 2 * b + b + c)];
      }
    }
  }
}

template <int B>
void shift::core::force_module::tire::RingTire::SolveCyclicOf(
  int n, int size, std::vector<double>& a, const std::vector<double>& next,
  std::vector<double>& r, std::vector<double>& work) {
  const int b = B > 0 ? B : size;
  /* block 0 the border; the chain of blocks 1 to n - 1 (A_{i+1,i} =
  next_i^T, A_{i,i+1} = next_i) eliminated forward for the right side and
  the b columns of block 0's coupling to it (block 1's to 0, next_0^T, and
  block n - 1's, next_{n-1}): A~_i = A_i - next_{i-1}^T G_{i-1}, G_i = A~_i^-1
  next_i, Y_i = A~_i^-1 (W_i - next_{i-1}^T Y_{i-1}); back, X_i = Y_i - G_i
  X_{i+1}, so that x_i = y_i - z_i x_0; then block 0's own row for x_0. The
  diagonal blocks need not be symmetric */
  const int bb = b * b, c = 1 + b;
  work.resize(size_t(n * b * c + n * bb + 2 * bb + 2 * b));
  double* w = work.data();               // n blocks of b x c: W, then Y, X
  double* gs = w + size_t(n * b * c);    // n blocks of b x b: G_i
  double* s = gs + size_t(n * bb);       // b x b
  double* t = s + bb;                    // b x c scratch... b
  double* x0 = t + b;                    // b
  double scratch[64];
  std::vector<double> big;
  double* tmp = scratch;
  if(b * c > 64) {
    big.resize(size_t(b * c));
    tmp = big.data();
  }
  for(int i = 1; i < n; i++) {
    double* wi = w + size_t(i * b * c);
    for(int k = 0; k < b; k++) {
      wi[k * c] = r[size_t(i * b + k)];
      for(int q = 0; q < b; q++) {
        double coupling = 0.0;
        if(i == 1) {
          coupling += next[size_t(q * b + k)];
        }
        if(i == n - 1) {
          coupling += next[size_t((n - 1) * bb + k * b + q)];
        }
        wi[k * c + 1 + q] = coupling;
      }
    }
    double* ai = a.data() + size_t(i * bb);
    if(i > 1) {
      const double* np = next.data() + size_t((i - 1) * bb);
      const double* gp = gs + size_t((i - 1) * bb);
      const double* yp = w + size_t((i - 1) * b * c);
      for(int k = 0; k < b; k++) {
        for(int q = 0; q < b; q++) {
          double sum = 0.0;
          for(int z = 0; z < b; z++) {
            sum += np[z * b + k] * gp[z * b + q];
          }
          ai[k * b + q] -= sum;
        }
        for(int q = 0; q < c; q++) {
          double sum = 0.0;
          for(int z = 0; z < b; z++) {
            sum += np[z * b + k] * yp[z * c + q];
          }
          wi[k * c + q] -= sum;
        }
      }
    }
    InvertBlock<B>(ai, b);
    /* Y_i = A~_i^-1 W~_i, G_i = A~_i^-1 next_i */
    for(int k = 0; k < b; k++) {
      for(int q = 0; q < c; q++) {
        double sum = 0.0;
        for(int z = 0; z < b; z++) {
          sum += ai[k * b + z] * wi[z * c + q];
        }
        tmp[k * c + q] = sum;
      }
    }
    for(int k = 0; k < b * c; k++) {
      wi[k] = tmp[k];
    }
    if(i < n - 1) {
      const double* ni = next.data() + size_t(i * bb);
      double* gi = gs + size_t(i * bb);
      for(int k = 0; k < b; k++) {
        for(int q = 0; q < b; q++) {
          double sum = 0.0;
          for(int z = 0; z < b; z++) {
            sum += ai[k * b + z] * ni[z * b + q];
          }
          gi[k * b + q] = sum;
        }
      }
    }
  }
  /* back: X_i = Y_i - G_i X_{i+1} */
  for(int i = n - 2; i >= 1; i--) {
    double* wi = w + size_t(i * b * c);
    const double* gi = gs + size_t(i * bb);
    const double* wn = w + size_t((i + 1) * b * c);
    for(int k = 0; k < b; k++) {
      for(int q = 0; q < c; q++) {
        double sum = 0.0;
        for(int z = 0; z < b; z++) {
          sum += gi[k * b + z] * wn[z * c + q];
        }
        wi[k * c + q] -= sum;
      }
    }
  }
  /* block 0: (A_0 - next_0 Z_1 - next_{n-1}^T Z_{n-1}) x_0 = r_0 - next_0
  Y_1 - next_{n-1}^T Y_{n-1} */
  const double* n0 = next.data();
  const double* nl = next.data() + size_t((n - 1) * bb);
  const double* w1 = w + size_t(b * c);
  const double* wl = w + size_t((n - 1) * b * c);
  const double* a0 = a.data();
  for(int k = 0; k < b; k++) {
    double rhs = r[size_t(k)];
    for(int z = 0; z < b; z++) {
      rhs -= n0[k * b + z] * w1[z * c] + nl[z * b + k] * wl[z * c];
    }
    t[k] = rhs;
    for(int q = 0; q < b; q++) {
      double sum = 0.0;
      for(int z = 0; z < b; z++) {
        sum += n0[k * b + z] * w1[z * c + 1 + q] +
               nl[z * b + k] * wl[z * c + 1 + q];
      }
      s[k * b + q] = a0[k * b + q] - sum;
    }
  }
  InvertBlock<B>(s, b);
  for(int k = 0; k < b; k++) {
    double sum = 0.0;
    for(int z = 0; z < b; z++) {
      sum += s[k * b + z] * t[z];
    }
    x0[k] = sum;
  }
  for(int k = 0; k < b; k++) {
    r[size_t(k)] = x0[k];
  }
  for(int i = 1; i < n; i++) {
    const double* wi = w + size_t(i * b * c);
    for(int k = 0; k < b; k++) {
      double v = wi[k * c];
      for(int q = 0; q < b; q++) {
        v -= wi[k * c + 1 + q] * x0[q];
      }
      r[size_t(i * b + k)] = v;
    }
  }
}

void shift::core::force_module::tire::RingTire::NodeForces(
  const ksl_SE3_t& hub, const ksl_screw_t& velocity, double p,
  const std::vector<ksl_vec3_t>& x, const std::vector<ksl_vec3_t>& v,
  bool gravity, const std::vector<Ground>* ground, std::vector<ksl_vec3_t>& f,
  std::vector<double>& stiffness, std::vector<double>& damping,
  ksl_vec3_t* total, ksl_vec3_t* moment, int* touching, Implicit* implicit,
  const std::vector<ksl_vec3_t>* ahead,
  const std::vector<ksl_vec3_t>* sliding) const {
  /* the nodes where the contacts take them: ahead, or x */
  const std::vector<ksl_vec3_t>& xg = ahead ? *ahead : x;
  const int n = nodes_around, m = nodes_across, count = n * m;
  f.assign(size_t(count), ksl_vec3(0.0, 0.0, 0.0));
  stiffness.assign(size_t(count), 0.0);
  damping.assign(size_t(count), 0.0);
  if(implicit) {
    implicit->Reset(size_t(count));
  }
  contact_force_.assign(size_t(count), 0.0);
  double ks[3], cs[3];
  SidewallStiffness(p, scale_, ks, cs);
  const double length = 2.0 * M_PI * unloaded_radius / double(n);
  const ksl_vec3_t axis = hub.v1;
  /* the sidewalls and gravity */
  for(int k = 0; k < count; k++) {
    const int i = k / m;
    const ksl_vec3_t rest = RestPoint(hub, k);
    ksl_vec3_t rest_velocity;
    ksl_cross_vv(&velocity.ang, &rest, &rest_velocity);
    ksl_axpy_vv(1.0, &velocity.lin, &rest_velocity);
    ksl_vec3_t u, t;
    ksl_product_drv(&hub.R, &radial_[size_t(i)], &u);
    ksl_product_drv(&hub.R, &tangential_[size_t(i)], &t);
    ksl_vec3_t d, w;
    ksl_subtract_vv(&x[size_t(k)], &rest, &d);
    ksl_subtract_vv(&v[size_t(k)], &rest_velocity, &w);
    const ksl_vec3_t* direction[3] = {&u, &axis, &t};
    ksl_vec3_t& force = f[size_t(k)];
    for(int a = 0; a < 3; a++) {
      const double along = -ks[a] * ksl_dot_vv(&d, direction[a]) -
                           cs[a] * ksl_dot_vv(&w, direction[a]);
      ksl_axpy_vv(along, direction[a], &force);
    }
    stiffness[size_t(k)] += std::max(ks[0], std::max(ks[1], ks[2]));
    damping[size_t(k)] += std::max(cs[0], std::max(cs[1], cs[2]));
    if(implicit) {
      /* the sidewalls exactly: radial and tangential in the plane, lateral
      along the axle */
      const double up[2] = {ksl_dot_vv(&u, &hub.v0), ksl_dot_vv(&u, &hub.v2)};
      const double tp[2] = {ksl_dot_vv(&t, &hub.v0), ksl_dot_vv(&t, &hub.v2)};
      for(int r = 0; r < 2; r++) {
        for(int c = 0; c < 2; c++) {
          implicit->plane[size_t(4 * k + 2 * r + c)] +=
            ks[0] * up[r] * up[c] + ks[2] * tp[r] * tp[c];
          implicit->plane_damping[size_t(4 * k + 2 * r + c)] +=
            cs[0] * up[r] * up[c] + cs[2] * tp[r] * tp[c];
        }
      }
      implicit->axis[size_t(k)] += ks[1];
      implicit->axis_damping[size_t(k)] += cs[1];
    }
    /* the rim's cylinder on the node, implicitly along u in the plane, its
    turn (negative stiffness across) bounded */
    ksl_vec3_t push, out;
    double turn = 0.0;
    if(TreadOnRim(hub, xg[size_t(k)], push, out, turn)) {
      contact_force_[size_t(k)] += ksl_vec3_l2norm(&push);
      ksl_axpy_vv(1.0, &push, &force);
      stiffness[size_t(k)] += contact.tread_rim_stiffness + turn;
      if(implicit) {
        const double op[2] = {ksl_dot_vv(&out, &hub.v0),
                              ksl_dot_vv(&out, &hub.v2)};
        for(int r = 0; r < 2; r++) {
          for(int c = 0; c < 2; c++) {
            implicit->plane_contact[size_t(4 * k + 2 * r + c)] +=
              contact.tread_rim_stiffness * op[r] * op[c];
          }
        }
        implicit->contact[size_t(k)] += 2.0 * turn;
      }
    }
    if(gravity) {
      ksl_axpy_vv(node_mass_, &gravity_, &force);
    }
  }
  const auto at = [&](int i, int j) {
    return size_t(((i % n) + n) % n * m + j);
  };
  /* the pressure on each node's panel: (t_w / 2 or 1) x (t_c / 2), outward,
  in the wheel's plane only: the air's push along the axle on a tilted panel
  is the sidewalls' and the rim's, which close the volume that the open
  tread band does not. Taken on the band alone, that part is a follower load
  that does no work as a potential would: with the wheel spinning, a tread
  rocking on its rim gained energy from it and the wheel tumbled in the air
  (test RingTire.AFreeSpinningWheelKeepsItsAxle) */
  for(int i = 0; i < n; i++) {
    for(int j = 0; j < m; j++) {
      ksl_vec3_t along, across;
      ksl_subtract_vv(&x[at(i + 1, j)], &x[at(i - 1, j)], &along);
      ksl_vec3_scale(&along, 0.5);
      const int j0 = std::max(j - 1, 0), j1 = std::min(j + 1, m - 1);
      ksl_subtract_vv(&x[at(i, j1)], &x[at(i, j0)], &across);
      ksl_vec3_scale(&across, 0.5);
      ksl_vec3_t area;
      ksl_cross_vv(&across, &along, &area);
      ksl_axpy_vv(-ksl_dot_vv(&area, &hub.v1), &hub.v1, &area);
      ksl_axpy_vv(p, &area, &f[at(i, j)]);
    }
  }
  /* the tread's stretch, along and across, and its bending along */
  const double rest_along = 2.0 * unloaded_radius * std::sin(M_PI / n);
  const double rest_across = width / double(m - 1);
  /* a spring between the nodes a and b, along the tread (around) or
  across it */
  const auto spring = [&](size_t a, size_t b, double rest, double k,
                          bool around) {
    ksl_vec3_t d;
    ksl_subtract_vv(&x[b], &x[a], &d);
    const double l = ksl_vec3_l2norm(&d);
    if(!(l > 1e-12)) {
      return;
    }
    const double tension = k * (l - rest) / l;
    ksl_axpy_vv(tension, &d, &f[a]);
    ksl_axpy_vv(-tension, &d, &f[b]);
    /* 3/4 of the rows' sums of the spring's |stiffness| (its k along it
    and its tension's across it, at each end and between them) */
    const double bound = 1.5 * (k + std::fabs(tension));
    stiffness[a] += bound;
    stiffness[b] += bound;
    if(!implicit) {
      return;
    }
    /* its stiffness G = k e e^T + T (I - e e^T) (T the tension over the
    length, e along it) in the plane (v0, v2) and the axle (v1): those
    along the tread in the plane and along the axle, those across along
    the axle, implicitly, with the tension only if it pulls (so that they
    stay positive); the rest, R, bounded by the rows' sums of |R| (of the
    spring's [R, -R; -R, R]) */
    const double e[3] = {ksl_dot_vv(&d, &hub.v0) / l,
                         ksl_dot_vv(&d, &hub.v2) / l,
                         ksl_dot_vv(&d, &hub.v1) / l};
    const double pull = std::max(tension, 0.0), push = tension - pull;
    /* the implicit parts and the rows' sums of |R| */
    const double pp00 = e[0] * e[0], pp01 = e[0] * e[1], pp11 = e[1] * e[1];
    const double yy = e[2] * e[2];
    const double cross0 = std::fabs((k - tension) * e[0] * e[2]),
                 cross1 = std::fabs((k - tension) * e[1] * e[2]);
    const double axle = k * yy + pull * (1.0 - yy);
    double row0, row1;
    if(around) {
      /* R in the plane: the push's (T - T+) (I - e e^T) */
      row0 = std::fabs(push) * (std::fabs(1.0 - pp00) + std::fabs(pp01));
      row1 = std::fabs(push) * (std::fabs(pp01) + std::fabs(1.0 - pp11));
    } else {
      /* R in the plane: all of G's there */
      const double g00 = k * pp00 + tension * (1.0 - pp00),
                   g01 = (k - tension) * pp01,
                   g11 = k * pp11 + tension * (1.0 - pp11);
      row0 = std::fabs(g00) + std::fabs(g01);
      row1 = std::fabs(g01) + std::fabs(g11);
    }
    const double row2 = cross0 + cross1 + std::fabs(push) * (1.0 - yy);
    const double most = std::max(std::max(row0 + cross0, row1 + cross1), row2);
    implicit->bound[a] += 2.0 * most;
    implicit->bound[b] += 2.0 * most;
    if(around) {
      const double taken[4] = {k * pp00 + pull * (1.0 - pp00),
                               (k - pull) * pp01, (k - pull) * pp01,
                               k * pp11 + pull * (1.0 - pp11)};
      for(int q = 0; q < 4; q++) {
        implicit->plane[4 * a + size_t(q)] += taken[q];
        implicit->plane[4 * b + size_t(q)] += taken[q];
        implicit->plane_next[4 * a + size_t(q)] -= taken[q];
      }
    }
    implicit->axis[a] += axle;
    implicit->axis[b] += axle;
    (around ? implicit->axis_next : implicit->axis_across)[a] -= axle;
  };
  /* the hoop tension that carries the pressure at rest, T = p R w cos(pi /
  n) of each row of width w: the springs along are shorter at rest by T / k */
  const double strain = p * unloaded_radius * std::cos(M_PI / n) /
                        std::max(tread_stiffness, 1e-300);
  for(int i = 0; i < n; i++) {
    for(int j = 0; j < m; j++) {
      spring(at(i, j), at(i + 1, j), rest_along * (1.0 - strain),
             tread_stiffness * width * share_[size_t(j)] / rest_along, true);
      if(j + 1 < m) {
        spring(at(i, j), at(i, j + 1), rest_across,
               tread_stiffness * length / rest_across, false);
      }
    }
  }
  if(bending_stiffness > 0.0) {
    for(int j = 0; j < m; j++) {
      const double kb = bending_stiffness * width * share_[size_t(j)] /
                        (rest_along * rest_along * rest_along);
      for(int i = 0; i < n; i++) {
        /* the second difference from that at rest, carried by the rim */
        ksl_vec3_t rest;
        ksl_product_drv(&hub.R, &bend_[at(i, j)], &rest);
        ksl_vec3_t e;
        for(int c = 0; c < 3; c++) {
          e.at[c] = (x[at(i - 1, j)].at[c] - 2.0 * x[at(i, j)].at[c] +
                     x[at(i + 1, j)].at[c]) -
                    rest.at[c];
        }
        ksl_axpy_vv(-kb, &e, &f[at(i - 1, j)]);
        ksl_axpy_vv(2.0 * kb, &e, &f[at(i, j)]);
        ksl_axpy_vv(-kb, &e, &f[at(i + 1, j)]);
        /* 3/4 of the rows' sums of |kb s s^T|, s = (1, -2, 1) */
        stiffness[at(i - 1, j)] += 3.0 * kb;
        stiffness[at(i, j)] += 6.0 * kb;
        stiffness[at(i + 1, j)] += 3.0 * kb;
        if(implicit) {
          implicit->bound[at(i - 1, j)] += 4.0 * kb;
          implicit->bound[at(i, j)] += 8.0 * kb;
          implicit->bound[at(i + 1, j)] += 4.0 * kb;
        }
      }
    }
  }
  /* the ground */
  if(!ground) {
    return;
  }
  /* the depth of each node under its ground's plane, and the elastic
  normal force of each: of the tread between the nodes along each row on a
  rigid terrain, the depth taken linear along each segment and its pressure
  shared by the segment's ends (so that the force changes smoothly as the
  tire rolls from node to node), or the soil's pressure-sinkage law at the
  node on a deformable terrain */
  std::vector<double>& depth = depth_;
  std::vector<double>& elastic = elastic_;
  std::vector<double>& normal_stiffness = normal_stiffness_;
  depth.assign(size_t(count), 0.0);
  elastic.assign(size_t(count), 0.0);
  normal_stiffness.assign(size_t(count), 0.0);
  for(int k = 0; k < count; k++) {
    const Ground& under = (*ground)[size_t(k)];
    if(!under.found) {
      depth[size_t(k)] = -1.0;
      continue;
    }
    const int j = k % m;
    const ksl_vec3_t& point = xg[size_t(k)];
    if(under.soil) {
      ksl_vec3_t offset;
      ksl_subtract_vv(&point, &under.origin, &offset);
      const double s = ksl_dot_vv(&offset, &under.down) - under.undisturbed;
      const double area = length * width * share_[size_t(j)];
      depth[size_t(k)] = s;
      elastic[size_t(k)] =
        under.scm->Pressure(*under.soil, width, s, under.plastic) * area;
      const double slope =
        under.scm->PressureSlope(*under.soil, width, s, under.plastic) * area;
      stiffness[size_t(k)] += slope;
      if(implicit) {
        implicit->contact[size_t(k)] += std::fabs(slope);
      }
      continue;
    }
    ksl_vec3_t r;
    ksl_subtract_vv(&point, &under.surface, &r);
    depth[size_t(k)] = ksl_dot_vv(&r, &under.down);
  }
  for(int i = 0; i < n; i++) {
    for(int j = 0; j < m; j++) {
      const size_t a = at(i, j), b = at(i + 1, j);
      const Ground& ga = (*ground)[a];
      const Ground& gb = (*ground)[b];
      if(!ga.found || !gb.found || ga.soil || gb.soil) {
        continue;
      }
      const double da = depth[a], db = depth[b];
      if(!(da > 0.0) && !(db > 0.0)) {
        continue;
      }
      ksl_vec3_t chord;
      ksl_subtract_vv(&xg[b], &xg[a], &chord);
      const double l = ksl_vec3_l2norm(&chord);
      /* the integrals of the depth over the segment, I0 = int d ds and
      I1 = int s d ds (s from a to b, 0 to 1), times its length */
      double i0 = 0.0, i1 = 0.0;
      if(da > 0.0 && db > 0.0) {
        i0 = 0.5 * (da + db);
        i1 = da / 6.0 + db / 3.0;
      } else if(da > 0.0) {
        const double s0 = da / (da - db);
        i0 = 0.5 * da * s0;
        i1 = da * s0 * s0 / 6.0;
      } else {
        const double s1 = db / (db - da);
        i0 = 0.5 * db * s1;
        i1 = db * (0.5 * s1 - s1 * s1 / 6.0);
      }
      const double k = contact.stiffness * width * share_[size_t(j)] * l;
      elastic[a] += k * (i0 - i1);
      elastic[b] += k * i1;
      stiffness[a] += 0.5 * k;
      stiffness[b] += 0.5 * k;
      /* the segment's stiffness lumped at its ends: as stiff as it, or
      stiffer (the lumped matrix less the consistent one is positive) */
      normal_stiffness[a] += 0.5 * k;
      normal_stiffness[b] += 0.5 * k;
    }
  }
  /* the node's direction n split into the plane's (np, of v0 and v2) and
  the axle's (n1) */
  const auto split = [&](const ksl_vec3_t& n, double np[2], double& n1) {
    np[0] = ksl_dot_vv(&n, &hub.v0);
    np[1] = ksl_dot_vv(&n, &hub.v2);
    n1 = ksl_dot_vv(&n, &hub.v1);
  };
  /* a node's stiffness or damping c a b^T, exactly in the plane and along
  the axle (the axle's on the plane's, if given, apart), the rest bounded
  by its rows' sums */
  const auto take = [&](size_t k, double c, const ksl_vec3_t& a,
                        const ksl_vec3_t& b, std::vector<double>& plane,
                        std::vector<double>& axle,
                        std::vector<double>* axle_from_plane,
                        std::vector<double>& bound) {
    double ap[2], a1, bp[2], b1;
    split(a, ap, a1);
    split(b, bp, b1);
    for(int r = 0; r < 2; r++) {
      for(int q = 0; q < 2; q++) {
        plane[4 * k + size_t(2 * r + q)] += c * ap[r] * bp[q];
      }
    }
    axle[k] += c * a1 * b1;
    double rest = std::fabs(c * a1) * (std::fabs(bp[0]) + std::fabs(bp[1]));
    if(axle_from_plane) {
      (*axle_from_plane)[2 * k] += c * a1 * bp[0];
      (*axle_from_plane)[2 * k + 1] += c * a1 * bp[1];
      rest = 0.0;
    }
    bound[k] += std::max(rest, std::fabs(c * b1) *
                                 (std::fabs(ap[0]) + std::fabs(ap[1])));
  };
  /* the normal force's stiffness along the normal */
  if(implicit) {
    for(int k = 0; k < count; k++) {
      if(normal_stiffness[size_t(k)] > 0.0) {
        const ksl_vec3_t& down = (*ground)[size_t(k)].down;
        take(size_t(k), normal_stiffness[size_t(k)], down, down,
             implicit->plane_contact, implicit->axis_contact, nullptr,
             implicit->contact);
      }
    }
  }
  for(int k = 0; k < count; k++) {
    const Ground& under = (*ground)[size_t(k)];
    if(!(elastic[size_t(k)] > 0.0)) {
      continue;
    }
    const int j = k % m;
    const double area = length * width * share_[size_t(j)];
    const ksl_vec3_t& point = xg[size_t(k)];
    const ksl_vec3_t& down = under.down;
    double normal = elastic[size_t(k)];
    if(!under.soil && contact.damping > 0.0) {
      /* the damping over the node's share of the patch, of the length the
      elastic force spans at the node's depth */
      const double share =
        depth[size_t(k)] > 0.0
          ? std::min(1.0, normal / (contact.stiffness * area *
                                    depth[size_t(k)]))
          : 0.0;
      const double rate = ksl_dot_vv(&v[size_t(k)], &down);
      normal = std::max(0.0, normal + contact.damping * area * share * rate);
      damping[size_t(k)] += contact.damping * area * share;
      if(implicit) {
        take(size_t(k), contact.damping * area * share, down, down,
             implicit->plane_damping, implicit->axis_damping, nullptr,
             implicit->damping);
      }
    }
    contact_force_[size_t(k)] += std::max(normal, 0.0);
    if(!(normal > 0.0)) {
      continue;
    }
    ksl_vec3_t force = ksl_vec3(0.0, 0.0, 0.0);
    ksl_axpy_vv(-normal, &down, &force);
    /* friction against the node's sliding over the ground, linearized
    about the velocity sliding: its value there and its damping from there
    to v. The regularization saturates past slip_speed, so that its damping
    taken about a velocity far from the node's own (a stage's base, which
    carries the last stage's change on) would not bring the node back */
    const ksl_vec3_t& about = sliding ? (*sliding)[size_t(k)] : v[size_t(k)];
    ksl_vec3_t slip = about;
    ksl_axpy_vv(-ksl_dot_vv(&slip, &down), &down, &slip);
    const double speed = ksl_vec3_l2norm(&slip);
    if(speed > 1e-12) {
      const double grip = std::tanh(speed / contact.slip_speed);
      const double traction = contact.friction * normal * grip;
      ksl_axpy_vv(-traction / speed, &slip, &force);
      if(sliding) {
        ksl_vec3_t from;
        ksl_subtract_vv(&v[size_t(k)], &about, &from);
        ksl_axpy_vv(-ksl_dot_vv(&from, &down), &down, &from);
        ksl_axpy_vv(-contact.friction * normal / contact.slip_speed, &from,
                    &force);
      }
      damping[size_t(k)] += contact.friction * normal / contact.slip_speed;
      if(implicit) {
        /* the friction's damping, across the normal (I - n n^T), and its
        change with the depth (mu tanh kn s n^T, s along the slip): the
        axle's of it on the plane's after the plane's */
        const double c = contact.friction * normal / contact.slip_speed;
        implicit->plane_damping[4 * size_t(k)] += c;
        implicit->plane_damping[4 * size_t(k) + 3] += c;
        implicit->axis_damping[size_t(k)] += c;
        take(size_t(k), -c, down, down, implicit->plane_damping,
             implicit->axis_damping, nullptr, implicit->damping);
        ksl_vec3_t along = slip;
        ksl_vec3_scale(&along, 1.0 / speed);
        take(size_t(k),
             contact.friction * grip * normal_stiffness[size_t(k)], along,
             down, implicit->plane_contact, implicit->axis_contact,
             &implicit->axis_from_plane, implicit->contact);
      }
    }
    ksl_axpy_vv(1.0, &force, &f[size_t(k)]);
    ksl_axpy_vv(1.0, &force, total);
    ksl_vec3_t arm, turn;
    ksl_subtract_vv(&point, &hub.t, &arm);
    ksl_cross_vv(&arm, &force, &turn);
    ksl_axpy_vv(1.0, &turn, moment);
    ++*touching;
  }
}

void shift::core::force_module::tire::RingTire::FindGround(
  shift::core::Context* context, const std::vector<ksl_vec3_t>& x,
  std::vector<Ground>& ground) const {
  ground.assign(x.size(), Ground());
  /* the nodes far above the ground under the hub, more than the tire's
  height, are skipped */
  for(size_t k = 0; k < x.size(); k++) {
    const ksl_vec3_t& point = x[k];
    Ground& under = ground[k];
    under.surface = ksl_vec3(point.x, point.y, 0.0);
    under.down = ksl_vec3(0.0, 0.0, 1.0);
    const shift::core::terrain::Base* found = nullptr;
    for(auto terrain : context->get_active_terrain()) {
      if(terrain->Query(point, under.surface, under.down)) {
        found = terrain;
        break;
      }
    }
    under.found = true;
    const auto* scm = dynamic_cast<const shift::core::terrain::Scm*>(found);
    if(!scm) {
      continue;
    }
    const ksl_SE3_t& frame = scm->get_pose();
    ksl_vec3_t offset, local;
    ksl_subtract_vv(&point, &frame.t, &offset);
    ksl_product_drinvv(&frame.R, &offset, &local);
    long gi = 0, gj = 0;
    if(scm->NearestNode(local.x, local.y, gi, gj) &&
       (under.soil = scm->NodeSoil(gi, gj))) {
      under.scm = scm;
      under.origin = frame.t;
      under.down = frame.R.v2;
      under.undisturbed = scm->UndisturbedZ(gi, gj);
      const auto* accepted = scm->FindNode(gi, gj);
      under.plastic = accepted ? accepted->plastic_sinkage : 0.0;
    }
  }
}

void shift::core::force_module::tire::RingTire::Place(
  const ksl_SE3_t& hub, const ksl_screw_t& velocity,
  const shift::core::Context* context) {
  const int count = get_node_count();
  x_.resize(size_t(count));
  v_.resize(size_t(count));
  for(int k = 0; k < count; k++) {
    x_[size_t(k)] = RestPoint(hub, k);
    ksl_cross_vv(&velocity.ang, &x_[size_t(k)], &v_[size_t(k)]);
    ksl_axpy_vv(1.0, &velocity.lin, &v_[size_t(k)]);
    if(!context) {
      continue;
    }
    /* under the ground (the plane z = 0 without a terrain, as for the
    rim): on its surface */
    ksl_vec3_t& point = x_[size_t(k)];
    ksl_vec3_t surface = ksl_vec3(point.x, point.y, 0.0),
               down = ksl_vec3(0.0, 0.0, 1.0);
    for(auto terrain : context->get_active_terrain()) {
      if(terrain->Query(point, surface, down)) {
        break;
      }
    }
    ksl_vec3_t r;
    ksl_subtract_vv(&point, &surface, &r);
    const double depth = ksl_dot_vv(&r, &down);
    if(depth > 0.0) {
      ksl_axpy_vv(-depth, &down, &point);
    }
  }
  hub_ = hub;
  velocity_ = velocity;
  current_pressure_ = pressure;
  started_ = true;
  UpdateDisplacements(hub);
}

void shift::core::force_module::tire::RingTire::PlaceDisplaced(
  const ksl_SE3_t& hub, double t, const std::vector<double>& d) {
  if(d.size() != size_t(3 * get_node_count())) {
    throw shift::core::Exception(
      "ring tire: PlaceDisplaced needs three displacements per node");
  }
  Place(hub, ksl_screw(0.0, 0.0, 0.0, 0.0, 0.0, 0.0));
  for(int k = 0; k < get_node_count(); k++) {
    const ksl_vec3_t local =
      ksl_vec3(d[size_t(3 * k)], d[size_t(3 * k + 1)], d[size_t(3 * k + 2)]);
    ksl_vec3_t moved;
    ksl_product_drv(&hub.R, &local, &moved);
    ksl_axpy_vv(1.0, &moved, &x_[size_t(k)]);
  }
  time_ = t;
  trial_.time = -1.0;
  UpdateDisplacements(hub);
}

void shift::core::force_module::tire::RingTire::UpdateDisplacements(
  const ksl_SE3_t& hub) {
  const int count = get_node_count();
  displacements_.resize(size_t(3 * count));
  for(int k = 0; k < count; k++) {
    const ksl_vec3_t rest = RestPoint(hub, k);
    ksl_vec3_t d, local;
    ksl_subtract_vv(&x_[size_t(k)], &rest, &d);
    ksl_product_drinvv(&hub.R, &d, &local);
    for(int c = 0; c < 3; c++) {
      displacements_[size_t(3 * k + c)] = local.at[c];
    }
  }
}

ksl_coscrew_t shift::core::force_module::tire::RingTire::RimLoad(
  shift::core::Context* context, const ksl_SE3_t& hub,
  const ksl_screw_t& velocity, bool apply, bool advance) {
  if(!started_) {
    Place(hub, velocity, context);
    time_ = context ? context->get_force_time() : 0.0;
  }
  /* the nodes advanced from the accepted step to this evaluation, the rim
  along its path to hub; held as they are for the tangents */
  const double t = context ? context->get_force_time() : time_;
  if(advance) {
    Integrate(context, t, hub, velocity, trial_);
  } else if(!(trial_.time == t)) {
    Integrate(context, t, hub, velocity, trial_);
  }
  const std::vector<ksl_vec3_t>& x = trial_.x;
  const std::vector<ksl_vec3_t>& v = trial_.v;
  ksl_coscrew_t load = ksl_coscrew(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  const int n = nodes_around, m = nodes_across, count = n * m;
  const double p = trial_.pressure;
  double ks[3], cs[3];
  SidewallStiffness(p, scale_, ks, cs);
  const double length = 2.0 * M_PI * unloaded_radius / double(n);
  const ksl_vec3_t axis = hub.v1;
  /* the reactions of the sidewalls at the rest points: the nodes' forces
  turned around */
  for(int k = 0; k < count; k++) {
    const int i = k / m;
    const ksl_vec3_t rest = RestPoint(hub, k);
    ksl_vec3_t rest_velocity;
    ksl_cross_vv(&velocity.ang, &rest, &rest_velocity);
    ksl_axpy_vv(1.0, &velocity.lin, &rest_velocity);
    ksl_vec3_t u, t;
    ksl_product_drv(&hub.R, &radial_[size_t(i)], &u);
    ksl_product_drv(&hub.R, &tangential_[size_t(i)], &t);
    ksl_vec3_t d, w;
    ksl_subtract_vv(&x[size_t(k)], &rest, &d);
    ksl_subtract_vv(&v[size_t(k)], &rest_velocity, &w);
    const ksl_vec3_t* direction[3] = {&u, &axis, &t};
    ksl_vec3_t force = ksl_vec3(0.0, 0.0, 0.0);
    for(int a = 0; a < 3; a++) {
      const double along = ks[a] * ksl_dot_vv(&d, direction[a]) +
                           cs[a] * ksl_dot_vv(&w, direction[a]);
      ksl_axpy_vv(along, direction[a], &force);
    }
    ksl_vec3_t turn;
    ksl_cross_vv(&rest, &force, &turn);
    ksl_axpy_vv(1.0, &force, &load.lin);
    ksl_axpy_vv(1.0, &turn, &load.ang);
    /* the tread on the rim's cylinder: its push on the node turned around,
    at the node */
    ksl_vec3_t push, out;
    double ratio = 0.0;
    if(TreadOnRim(hub, x[size_t(k)], push, out, ratio)) {
      ksl_vec3_t back;
      ksl_cross_vv(&x[size_t(k)], &push, &back);
      ksl_axpy_vv(-1.0, &push, &load.lin);
      ksl_axpy_vv(-1.0, &back, &load.ang);
    }
  }
  /* the rim on the ground: its flange at each place around */
  if(context && contact.rim_stiffness > 0.0) {
    for(int i = 0; i < n; i++) {
      for(int j : {0, m - 1}) {
        ksl_vec3_t local = radial_[size_t(i)];
        ksl_vec3_scale(&local, rim_radius);
        local.y = y_[size_t(j)];
        ksl_vec3_t point, surface = ksl_vec3(0.0, 0.0, 0.0),
                          down = ksl_vec3(0.0, 0.0, 1.0);
        ksl_product_dv(&hub, &local, &point);
        surface = ksl_vec3(point.x, point.y, 0.0);
        for(auto terrain : context->get_active_terrain()) {
          if(terrain->Query(point, surface, down)) {
            break;
          }
        }
        ksl_vec3_t r;
        ksl_subtract_vv(&point, &surface, &r);
        const double depth = ksl_dot_vv(&r, &down);
        if(depth > 0.0) {
          ksl_vec3_t force = ksl_vec3(0.0, 0.0, 0.0);
          ksl_axpy_vv(-contact.rim_stiffness * depth / double(n), &down,
                      &force);
          ksl_vec3_t turn;
          ksl_cross_vv(&point, &force, &turn);
          ksl_axpy_vv(1.0, &force, &load.lin);
          ksl_axpy_vv(1.0, &turn, &load.ang);
        }
      }
    }
  }
  /* the nodes' sinkage left in the soil */
  if(apply && context) {
    for(int k = 0; k < count; k++) {
      const ksl_vec3_t& point = x[size_t(k)];
      for(auto terrain : context->get_active_terrain()) {
        auto* scm = dynamic_cast<shift::core::terrain::Scm*>(
          const_cast<shift::core::terrain::Base*>(terrain));
        if(!scm) {
          continue;
        }
        const ksl_SE3_t& frame = scm->get_pose();
        ksl_vec3_t offset, local;
        ksl_subtract_vv(&point, &frame.t, &offset);
        ksl_product_drinvv(&frame.R, &offset, &local);
        /* the grid nodes under the node's panel */
        const double h = scm->get_spacing();
        const double half_x = 0.5 * length, half_y = 0.5 * width / (m - 1);
        long i0 = 0, j0 = 0;
        if(!scm->NearestNode(local.x, local.y, i0, j0)) {
          continue;
        }
        scm->BeginTrials(context->get_force_evaluation());
        const long reach = long(std::ceil(std::max(half_x, half_y) / h));
        for(long gi = i0 - reach; gi <= i0 + reach; gi++) {
          for(long gj = j0 - reach; gj <= j0 + reach; gj++) {
            if(!scm->is_node(gi, gj) ||
               std::hypot(scm->NodeX(gi) - local.x, scm->NodeY(gj) - local.y) >
                 std::max(half_x, half_y)) {
              continue;
            }
            const double s = local.z - scm->UndisturbedZ(gi, gj);
            if(!(s > 0.0) || !scm->NodeSoil(gi, gj)) {
              continue;
            }
            const auto* accepted = scm->FindNode(gi, gj);
            const double plastic = accepted ? accepted->plastic_sinkage : 0.0;
            if(!(s > plastic) && accepted && accepted->in_contact) {
              continue;
            }
            shift::core::terrain::Scm::Node& node = scm->Trial(gi, gj);
            node.in_contact = true;
            node.plastic_sinkage = std::max(node.plastic_sinkage, s);
            node.level =
              std::max(node.level, scm->ReboundLevel(node.plastic_sinkage));
          }
        }
        break;
      }
    }
  }
  return load;
}

void shift::core::force_module::tire::RingTire::Integrate(
  shift::core::Context* context, double t, const ksl_SE3_t& hub,
  const ksl_screw_t& velocity, Trial& trial) {
  trial.x = x_;
  trial.v = v_;
  trial.time = t;
  trial.hub = hub;
  trial.velocity = velocity;
  trial.ground = ksl_vec3(0.0, 0.0, 0.0);
  trial.moment = ksl_vec3(0.0, 0.0, 0.0);
  trial.touching = 0;
  trial.pressure = current_pressure_;
  const double span = t - time_;
  if(!(span > 0.0)) {
    return;
  }
  /* whole substeps of substep, then one of what is left up to t: the
  advance, and the forces with it, continuous in t (no jump where the
  count of substeps changes) */
  const int whole = int(std::floor(span / step_));
  const double rest = span - double(whole) * step_;
  const int steps = whole + (rest > 0.0 ? 1 : 0);
  const ksl_SE3_t from = hub_;
  const ksl_screw_t from_velocity = velocity_;
  std::vector<ksl_vec3_t> f, predicted(x_.size());
  ahead_.resize(x_.size());
  std::vector<double> stiffness, damping;
  if(context) {
    FindGround(context, x_, ground_);
  } else {
    ground_.assign(x_.size(), Ground());
  }
  const int n = nodes_around, m = nodes_across;
  /* one stage of a substep, linearized: from the base state xb, vb, the
  forces f at xb + w s vb (the springs' and sidewalls'), the contacts at
  the stage's prediction xb + s vb; the velocities' change dv from (M +
  sigma C + sigma w d K + sigma d K_c) dv = sigma f, so that the nodes end
  at xb + s vb + d dv moving at vb + dv. K and C are those of the sidewalls,
  the tread's springs around it in the wheel's plane and along the axle,
  those across it along the axle and the ground's (its normal force along
  its normal, the friction's damping across it and its change with the
  depth), solved exactly (a cyclic block tridiagonal system in the plane of
  each row around, then another along the axle), and the rest's bounds in
  every direction (bending, what of the springs and the ground is left) */
  const auto stage = [&](const std::vector<ksl_vec3_t>& xb,
                         const std::vector<ksl_vec3_t>& vb,
                         const std::vector<ksl_vec3_t>* sliding,
                         const std::vector<ksl_vec3_t>* settled, double sigma,
                         double s, double d, double w, double time,
                         std::vector<ksl_vec3_t>& x_out,
                         std::vector<ksl_vec3_t>& v_out, ksl_vec3_t& g,
                         ksl_vec3_t& mo, int& touch) {
    /* the rim along its path from the accepted step, at time */
    const double share = std::min(1.0, time / span);
    ksl_SE3_t at;
    ksl_SE3_sclerp(&from, &hub, &share, &at);
    ksl_screw_t twist;
    for(int c = 0; c < 3; c++) {
      twist.lin.at[c] = from_velocity.lin.at[c] +
                        share * (velocity.lin.at[c] - from_velocity.lin.at[c]);
      twist.ang.at[c] = from_velocity.ang.at[c] +
                        share * (velocity.ang.at[c] - from_velocity.ang.at[c]);
    }
    for(size_t k = 0; k < xb.size(); k++) {
      predicted[k] = xb[k];
      ksl_axpy_vv(w * s, &vb[k], &predicted[k]);
      ahead_[k] = xb[k];
      ksl_axpy_vv(s, &vb[k], &ahead_[k]);
    }
    const double p = Pressure(at, predicted);
    trial.pressure = p;
    g = ksl_vec3(0.0, 0.0, 0.0);
    mo = ksl_vec3(0.0, 0.0, 0.0);
    touch = 0;
    NodeForces(at, twist, p, predicted, vb, true, &ground_, f, stiffness,
               damping, &g, &mo, &touch, &implicit_,
               settled ? settled : &ahead_, sliding);
    const Implicit& im = implicit_;
    if(settled) {
      /* the contacts taken where the last stage left the nodes, and carried
      to the stage's prediction by their stiffness: a one-sided contact
      evaluated at a prediction that carries the last stage's change on
      would switch on and off where the nodes never go */
      for(size_t k = 0; k < xb.size(); k++) {
        ksl_vec3_t gap;
        ksl_subtract_vv(&ahead_[k], &(*settled)[k], &gap);
        const double g0 = ksl_dot_vv(&gap, &at.v0),
                     g2 = ksl_dot_vv(&gap, &at.v2),
                     g1 = ksl_dot_vv(&gap, &at.v1);
        const double* pc = &im.plane_contact[4 * k];
        const double f0 = pc[0] * g0 + pc[1] * g2, f2 = pc[2] * g0 + pc[3] * g2;
        const double f1 = im.axis_contact[k] * g1 +
                          im.axis_from_plane[2 * k] * g0 +
                          im.axis_from_plane[2 * k + 1] * g2;
        ksl_axpy_vv(-f0, &at.v0, &f[k]);
        ksl_axpy_vv(-f2, &at.v2, &f[k]);
        ksl_axpy_vv(-f1, &at.v1, &f[k]);
      }
    }
    const double kk = sigma * w * d, tc = sigma * d;
    /* the plane: one system per row j around, blocks 2 x 2 */
    plane_a_.resize(size_t(4 * n));
    plane_next_.resize(size_t(4 * n));
    plane_r_.resize(size_t(2 * n));
    std::vector<ksl_vec3_t>& dv = predicted; // the change, in place
    for(int j = 0; j < m; j++) {
      for(int i = 0; i < n; i++) {
        const size_t k = size_t(i * m + j);
        const double diagonal = node_mass_ + sigma * im.damping[k] +
                                kk * im.bound[k] + tc * im.contact[k];
        for(int q = 0; q < 4; q++) {
          plane_a_[size_t(4 * i + q)] =
            sigma * im.plane_damping[4 * k + size_t(q)] +
            kk * im.plane[4 * k + size_t(q)] +
            tc * im.plane_contact[4 * k + size_t(q)] +
            (q == 0 || q == 3 ? diagonal : 0.0);
          plane_next_[size_t(4 * i + q)] = kk * im.plane_next[4 * k + size_t(q)];
        }
        plane_r_[size_t(2 * i)] = sigma * ksl_dot_vv(&f[k], &at.v0);
        plane_r_[size_t(2 * i + 1)] = sigma * ksl_dot_vv(&f[k], &at.v2);
      }
      SolveCyclic(n, 2, plane_a_, plane_next_, plane_r_, work_);
      for(int i = 0; i < n; i++) {
        const size_t k = size_t(i * m + j);
        dv[k] = ksl_vec3(0.0, 0.0, 0.0);
        ksl_axpy_vv(plane_r_[size_t(2 * i)], &at.v0, &dv[k]);
        ksl_axpy_vv(plane_r_[size_t(2 * i + 1)], &at.v2, &dv[k]);
      }
    }
    /* the axle: one system, blocks m x m of the nodes across */
    axis_a_.assign(size_t(n * m * m), 0.0);
    axis_next_.assign(size_t(n * m * m), 0.0);
    axis_r_.resize(size_t(n * m));
    for(int i = 0; i < n; i++) {
      for(int j = 0; j < m; j++) {
        const size_t k = size_t(i * m + j);
        const size_t e = size_t(i * m * m + j * m + j);
        axis_a_[e] = node_mass_ + sigma * (im.damping[k] + im.axis_damping[k]) +
                     kk * (im.bound[k] + im.axis[k]) +
                     tc * (im.contact[k] + im.axis_contact[k]);
        if(j + 1 < m) {
          axis_a_[e + 1] = kk * im.axis_across[k];
          axis_a_[e + size_t(m)] = kk * im.axis_across[k];
        }
        axis_next_[e] = kk * im.axis_next[k];
        /* the friction across the wheel with the plane's change of the
        depth, taken from the plane's solution */
        axis_r_[k] = sigma * ksl_dot_vv(&f[k], &at.v1) -
                     tc * (im.axis_from_plane[2 * k] *
                             ksl_dot_vv(&dv[k], &at.v0) +
                           im.axis_from_plane[2 * k + 1] *
                             ksl_dot_vv(&dv[k], &at.v2));
      }
    }
    SolveCyclic(n, m, axis_a_, axis_next_, axis_r_, work_);
    for(size_t k = 0; k < xb.size(); k++) {
      ksl_axpy_vv(axis_r_[k], &at.v1, &dv[k]);
      x_out[k] = ahead_[k];
      ksl_axpy_vv(d, &dv[k], &x_out[k]);
      v_out[k] = vb[k];
      ksl_axpy_vv(1.0, &dv[k], &v_out[k]);
    }
  };
  /* the two-stage singly diagonally implicit Runge-Kutta method of
  Alexander (1977), gamma = 1 - 1/sqrt(2): a backward Euler stage to gamma
  h, then another of gamma h from the state the first stage's rate takes
  over (1 - gamma) h, so that the step is second order and L-stable and each
  stage damps the fastest modes (the tread's stretch, the contacts') as
  backward Euler does. The slow modes keep their frequencies and decay
  (within 0.6 % and 2e-4 of critical up to 200 Hz at 3e-4 s). Each stage
  takes the damping at its end velocity, so that the friction's steep
  regularization settles a sliding node at once */
  const double gamma = 1.0 - 1.0 / std::sqrt(2.0);
  const double carry = (1.0 - gamma) / gamma;
  std::vector<ksl_vec3_t>& xg = stage_x_;
  std::vector<ksl_vec3_t>& vg = stage_v_;
  std::vector<ksl_vec3_t>& xb = base_x_;
  std::vector<ksl_vec3_t>& vb = base_v_;
  xg.resize(x_.size());
  vg.resize(x_.size());
  xb.resize(x_.size());
  vb.resize(x_.size());
  for(int s = 1; s <= steps; s++) {
    const double h = s <= whole ? step_ : rest;
    const double begin = double(s - 1) * step_;
    const double d = gamma * h;
    ksl_vec3_t g1, m1, g2, m2;
    int t1 = 0, t2 = 0;
    stage(trial.x, trial.v, nullptr, nullptr, d, d, d, 1.0, begin + d, xg, vg,
          g1, m1, t1);
    /* the second stage's base: the first stage's rate carried over (1 -
    gamma) h; the nodes of a place around with one on the ground or the rim
    instead go on from the first stage's end at their velocities there, so
    that their second stage is backward Euler's over the rest of the substep
    (first order there, where the contact's stiffness rules their motion):
    the first stage's rate of a node whose contact switched, carried on,
    takes it far from where it goes, and a flat tire rolled over a step with
    friction grew without bound. The share of each place's nodes that goes
    on so rises with the largest contact force on them, to all of them at
    kContactShareForce, so that the advance stays continuous in the rim's
    motion (the integrator's step control needs it) */
    near_.assign(x_.size(), 0.0);
    for(int i = 0; i < n; i++) {
      double most = 0.0;
      for(int j = 0; j < m; j++) {
        most = std::max(most, contact_force_[size_t(i * m + j)]);
      }
      const double share = std::min(1.0, most / kContactShareForce);
      for(int j = 0; j < m; j++) {
        near_[size_t(i * m + j)] = share;
      }
    }
    for(size_t k = 0; k < x_.size(); k++) {
      const double w = near_[k];
      for(int c = 0; c < 3; c++) {
        const double carried_x =
          trial.x[k].at[c] + carry * (xg[k].at[c] - trial.x[k].at[c]);
        const double carried_v =
          trial.v[k].at[c] + carry * (vg[k].at[c] - trial.v[k].at[c]);
        const double on_x = xg[k].at[c] + (1.0 - 2.0 * gamma) * h * vg[k].at[c];
        xb[k].at[c] = carried_x + w * (on_x - carried_x);
        vb[k].at[c] = carried_v + w * (vg[k].at[c] - carried_v);
      }
    }
    /* the contacts and the friction about the first stage's end, where
    they have settled */
    stage(xb, vb, &vg, &xg, d, d, d, 1.0, begin + h, trial.x, trial.v, g2, m2,
          t2);
    /* the ground's force over the substep, the stages' rates weighted as
    the step takes them */
    ksl_axpy_vv((1.0 - gamma) * h / span, &g1, &trial.ground);
    ksl_axpy_vv(gamma * h / span, &g2, &trial.ground);
    ksl_axpy_vv((1.0 - gamma) * h / span, &m1, &trial.moment);
    ksl_axpy_vv(gamma * h / span, &m2, &trial.moment);
    trial.touching = std::max(trial.touching, std::max(t1, t2));
  }
}

bool shift::core::force_module::tire::RingTire::SameTrial(
  const Trial& trial, double t, const ksl_SE3_t& hub,
  const ksl_screw_t& velocity) {
  return trial.time == t &&
         std::memcmp(&trial.hub, &hub, sizeof(ksl_SE3_t)) == 0 &&
         std::memcmp(&trial.velocity, &velocity, sizeof(ksl_screw_t)) == 0;
}

void shift::core::force_module::tire::RingTire::Advance(
  shift::core::Context* context, double t, const ksl_SE3_t& hub,
  const ksl_screw_t& velocity) {
  if(!started_) {
    Place(hub, velocity, context);
    time_ = t;
    return;
  }
  if(!(t > time_)) {
    return;
  }
  /* the last evaluation's if it was that of the accepted state */
  if(!SameTrial(trial_, t, hub, velocity)) {
    Integrate(context, t, hub, velocity, trial_);
  }
  x_.swap(trial_.x);
  v_.swap(trial_.v);
  trial_.time = -1.0;
  hub_ = hub;
  velocity_ = velocity;
  time_ = t;
  ground_force_ = trial_.ground;
  ground_moment_ = trial_.moment;
  contact_nodes_ = double(trial_.touching);
  current_pressure_ = trial_.pressure;
  /* the deflection: the deepest radial move of a node toward the axle */
  deflection_ = 0.0;
  UpdateDisplacements(hub);
  for(int k = 0; k < get_node_count(); k++) {
    const int i = k / nodes_across;
    const ksl_vec3_t& u = radial_[size_t(i)];
    const double* d = &displacements_[size_t(3 * k)];
    deflection_ = std::max(deflection_, -(d[0] * u.x + d[2] * u.z));
  }
}

double shift::core::force_module::tire::RingTire::StaticLoad(
  double delta, double p, double scale, std::vector<ksl_vec3_t>* nodes) {
  /* the hub at the origin, upright, the ground the plane z = R0 - delta,
the tread pressed on it as in the run (RingContact, without its damping
and friction): the nodes relaxed to rest (no gravity, the tread heavily
damped), the load the ground's force */
  const double saved_scale = scale_;
  const bool saved_gas = gas_law;
  const double saved_pressure = pressure;
  const double saved_friction = contact.friction;
  const double saved_damping = contact.damping;
  scale_ = scale;
  gas_law = false;
  pressure = p;
  contact.friction = 0.0;
  contact.damping = 0.0;
  const ksl_SE3_t hub = ksl_SE3_identity();
  const ksl_screw_t still = ksl_screw(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  const int count = get_node_count();
  std::vector<ksl_vec3_t> x(static_cast<size_t>(count)),
    v(static_cast<size_t>(count));
  for(int k = 0; k < count; k++) {
    x[size_t(k)] = RestPoint(hub, k);
    v[size_t(k)] = ksl_vec3(0.0, 0.0, 0.0);
  }
  std::vector<Ground> ground(static_cast<size_t>(count));
  for(Ground& under : ground) {
    under.found = true;
    under.surface = ksl_vec3(0.0, 0.0, unloaded_radius - delta);
  }
  std::vector<ksl_vec3_t> f;
  std::vector<double> stiffness, damping;
  ksl_vec3_t total, moment;
  int touching = 0;
  /* dynamic relaxation with kinetic damping (Barnes, Form finding and
  analysis of tension structures by dynamic relaxation, International
  Journal of Space Structures 14(2):89-104, 1999): a unit step, each node of the
  mass of its stiffness bound so that the step is stable, the velocities
  dropped at each peak of the kinetic energy */
  double energy = 0.0;
  for(int iteration = 0; iteration < 200000; iteration++) {
    total = ksl_vec3(0.0, 0.0, 0.0);
    moment = total;
    NodeForces(hub, still, p, x, v, false, &ground, f, stiffness, damping,
               &total, &moment, &touching);
    double residual = 0.0, kinetic = 0.0;
    for(int k = 0; k < count; k++) {
      const double mass = stiffness[size_t(k)];
      residual = std::max(residual, ksl_vec3_l2norm(&f[size_t(k)]) / mass);
      ksl_axpy_vv(1.0 / mass, &f[size_t(k)], &v[size_t(k)]);
      kinetic += mass * ksl_dot_vv(&v[size_t(k)], &v[size_t(k)]);
    }
    if(kinetic < energy) {
      /* past a peak: start again from rest here */
      for(auto& velocity : v) {
        velocity = ksl_vec3(0.0, 0.0, 0.0);
      }
      energy = 0.0;
      continue;
    }
    energy = kinetic;
    for(int k = 0; k < count; k++) {
      ksl_axpy_vv(1.0, &v[size_t(k)], &x[size_t(k)]);
    }
    if(residual < 1e-9 * unloaded_radius && iteration > 10) {
      break;
    }
  }
  /* the load: the ground's push on the tread */
  total = ksl_vec3(0.0, 0.0, 0.0);
  moment = total;
  NodeForces(hub, still, p, x, v, false, &ground, f, stiffness, damping,
             &total, &moment, &touching);
  const double load = -total.z;
  if(nodes) {
    *nodes = x;
  }
  scale_ = saved_scale;
  gas_law = saved_gas;
  pressure = saved_pressure;
  contact.friction = saved_friction;
  contact.damping = saved_damping;
  return load;
}

void shift::core::force_module::tire::RingTire::Checkpoint(
  shift::core::checkpoint::Archive& archive) {
  archive.Version("force_module::tire::RingTire", 1);
  archive.Value("started", started_);
  archive.Value("time", time_);
  archive.Value("hub", hub_);
  archive.Value("velocity", velocity_);
  archive.Values("x", x_);
  if(!archive.is_saving()) {
    trial_.time = -1.0;
  }
  archive.Values("v", v_);
  archive.Values("displacements", displacements_);
  archive.Value("ground_force", ground_force_);
  archive.Value("ground_moment", ground_moment_);
  archive.Value("deflection", deflection_);
  archive.Value("contact_nodes", contact_nodes_);
  archive.Value("pressure", current_pressure_);
}
