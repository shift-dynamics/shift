/* the shear-deformable beam of body::Ancf (element shear_beam): the
three-node element of Nachbagauer, Gruber and Gerstmayr (2013), with Simo's
sectional strains and the energy of the section's deformation, as given by
Bauchau, Han, Mikkola, Matikainen and Gruber (2015), sect. 2.3.3 */

#include <array>
#include <cmath>
#include <sstream>

#include "ksl/matrix.h"
#include "ksl/vec3.h"

#include "shift/core/body/ancf.h"
#include "shift/core/exception.h"
#include "shift/core/frame.h"
#include "shift/core/log.h"

namespace shift {
namespace core {
namespace body {

/* a value and its derivatives in N inputs (forward-mode differentiation),
for the gradients of the sectional strains */
template <int N> struct AncfJet {
  double v = 0.0;
  std::array<double, N> d{};
};

template <int N>
static AncfJet<N> operator+(const AncfJet<N>& a, const AncfJet<N>& b) {
  AncfJet<N> out;
  out.v = a.v + b.v;
  for(int m = 0; m < N; m++) {
    out.d[m] = a.d[m] + b.d[m];
  }
  return out;
}

template <int N>
static AncfJet<N> operator-(const AncfJet<N>& a, const AncfJet<N>& b) {
  AncfJet<N> out;
  out.v = a.v - b.v;
  for(int m = 0; m < N; m++) {
    out.d[m] = a.d[m] - b.d[m];
  }
  return out;
}

template <int N>
static AncfJet<N> operator*(const AncfJet<N>& a, const AncfJet<N>& b) {
  AncfJet<N> out;
  out.v = a.v * b.v;
  for(int m = 0; m < N; m++) {
    out.d[m] = a.d[m] * b.v + a.v * b.d[m];
  }
  return out;
}

template <int N>
static AncfJet<N> operator*(double s, const AncfJet<N>& a) {
  AncfJet<N> out;
  out.v = s * a.v;
  for(int m = 0; m < N; m++) {
    out.d[m] = s * a.d[m];
  }
  return out;
}

template <int N>
static AncfJet<N> operator/(double s, const AncfJet<N>& a) {
  AncfJet<N> out;
  out.v = s / a.v;
  const double scale = -out.v / a.v;
  for(int m = 0; m < N; m++) {
    out.d[m] = scale * a.d[m];
  }
  return out;
}

template <int N> static AncfJet<N> ShearSqrt(const AncfJet<N>& a) {
  AncfJet<N> out;
  out.v = std::sqrt(a.v);
  const double scale = 0.5 / out.v;
  for(int m = 0; m < N; m++) {
    out.d[m] = scale * a.d[m];
  }
  return out;
}

static double ShearSqrt(double a) {
  return std::sqrt(a);
}

template <typename T> using AncfVector = std::array<T, 3>;

template <typename T>
static T ShearDot(const AncfVector<T>& a, const AncfVector<T>& b) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

template <typename T>
static AncfVector<T> ShearCross(const AncfVector<T>& a,
                                const AncfVector<T>& b) {
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
          a[0] * b[1] - a[1] * b[0]};
}

template <typename T, typename S>
static AncfVector<T> ShearScale(const S& s, const AncfVector<T>& a) {
  return {s * a[0], s * a[1], s * a[2]};
}

template <typename T>
static AncfVector<T> ShearAdd(const AncfVector<T>& a, const AncfVector<T>& b) {
  return {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
}

template <typename T>
static AncfVector<T> ShearSubtract(const AncfVector<T>& a,
                                   const AncfVector<T>& b) {
  return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}

/* the section axes b_1 = r_2 x r_3 / |.|, b_2 = r_2 / |r_2|, b_3 = b_1 x
b_2, and their rates (or derivatives along the axis) for the rates r_2d,
r_3d of the slopes: b_1d = (I - b_1 b_1^T) c_d / |c|, c_d = r_2d x r_3 +
r_2 x r_3d, b_2d = (I - b_2 b_2^T) r_2d / |r_2|, b_3d = b_1d x b_2 + b_1 x
b_2d */
template <typename T>
static void ShearAxes(const AncfVector<T>& r_2, const AncfVector<T>& r_3,
                      const AncfVector<T>& r_2d, const AncfVector<T>& r_3d,
                      AncfVector<T> b[3], AncfVector<T> b_d[3]) {
  const AncfVector<T> c = ShearCross(r_2, r_3);
  const T inverse_c = 1.0 / ShearSqrt(ShearDot(c, c));
  const T inverse_2 = 1.0 / ShearSqrt(ShearDot(r_2, r_2));
  b[0] = ShearScale(inverse_c, c);
  b[1] = ShearScale(inverse_2, r_2);
  b[2] = ShearCross(b[0], b[1]);
  const AncfVector<T> c_d =
    ShearAdd(ShearCross(r_2d, r_3), ShearCross(r_2, r_3d));
  b_d[0] = ShearScale(
    inverse_c, ShearSubtract(c_d, ShearScale(ShearDot(b[0], c_d), b[0])));
  b_d[1] = ShearScale(
    inverse_2, ShearSubtract(r_2d, ShearScale(ShearDot(b[1], r_2d), b[1])));
  b_d[2] = ShearAdd(ShearCross(b_d[0], b[1]), ShearCross(b[0], b_d[1]));
}

/* Simo's strains of the inputs (r_x, r_2, r_3, r_2x, r_3x): b_i . r_x and
b_3 . b_2', b_1 . b_3', b_2 . b_1' (per x) */
template <typename T>
static void ShearSectionStrains(const AncfVector<T> in[5], T strain[6]) {
  AncfVector<T> b[3], b_x[3];
  ShearAxes(in[1], in[2], in[3], in[4], b, b_x);
  for(int i = 0; i < 3; i++) {
    strain[i] = ShearDot(b[i], in[0]);
  }
  strain[3] = ShearDot(b[2], b_x[1]);
  strain[4] = ShearDot(b[0], b_x[2]);
  strain[5] = ShearDot(b[1], b_x[0]);
}

/* the angular velocity of the section axes for the slopes' rates:
omega = (b_1 x b_1d + b_2 x b_2d + b_3 x b_3d) / 2 */
template <typename T>
static AncfVector<T> ShearSectionRate(const AncfVector<T>& r_2,
                                      const AncfVector<T>& r_3,
                                      const AncfVector<T>& r_2d,
                                      const AncfVector<T>& r_3d) {
  AncfVector<T> b[3], b_d[3];
  ShearAxes(r_2, r_3, r_2d, r_3d, b, b_d);
  AncfVector<T> omega = ShearCross(b[0], b_d[0]);
  omega = ShearAdd(omega, ShearCross(b[1], b_d[1]));
  omega = ShearAdd(omega, ShearCross(b[2], b_d[2]));
  return ShearScale(0.5, omega);
}

} // namespace body
} // namespace core
} // namespace shift

/* Gauss points on [0, 1]: two for Simo's energy, three for the mass (which
integrate S^T S, of degree four, exactly); and the three Lobatto points (the
nodes) of the section's deformation */
static constexpr double kShearGaussXi[2] = {0.5 - 0.5 / 1.7320508075688772,
                                            0.5 + 0.5 / 1.7320508075688772};
static constexpr double kShearMassXi[3] = {0.5 - 0.5 * 0.7745966692414834,
                                           0.5, 0.5 + 0.5 * 0.7745966692414834};
static constexpr double kShearMassWeight[3] = {5.0 / 18.0, 8.0 / 18.0,
                                               5.0 / 18.0};
static constexpr double kShearLobattoWeight[3] = {1.0 / 6.0, 4.0 / 6.0,
                                                  1.0 / 6.0};

/* the quadratic Lagrange polynomials of an element's nodes (start, middle,
end) at xi (0 to 1), and their derivatives along an element of length l */
static void ShearWeights(double xi, double l, double v[3], double d[3]) {
  const double s = 2.0 * xi - 1.0;
  v[0] = 0.5 * s * (s - 1.0);
  v[1] = 1.0 - s * s;
  v[2] = 0.5 * s * (s + 1.0);
  d[0] = (2.0 * s - 1.0) / l;
  d[1] = -4.0 * s / l;
  d[2] = (2.0 * s + 1.0) / l;
}

/* the inputs of the strains at a point: r_x, r_2, r_3, r_2x, r_3x */
static void ShearInputs(const double v[3], const double d[3],
                        const ksl_vec3_t e[9], ksl_vec3_t in[5]) {
  for(int m = 0; m < 5; m++) {
    in[m] = ksl_vec3(0.0, 0.0, 0.0);
  }
  for(int c = 0; c < 3; c++) {
    ksl_axpy_vv(d[c], &e[3 * c], &in[0]);
    ksl_axpy_vv(v[c], &e[3 * c + 1], &in[1]);
    ksl_axpy_vv(v[c], &e[3 * c + 2], &in[2]);
    ksl_axpy_vv(d[c], &e[3 * c + 1], &in[3]);
    ksl_axpy_vv(d[c], &e[3 * c + 2], &in[4]);
  }
}

/* the raw strains of the inputs and, with grad, their gradients in the 15
components of the inputs */
static void ShearPointStrains(const ksl_vec3_t in[5], double raw[6],
                              double grad[6][15]) {
  if(!grad) {
    shift::core::body::AncfVector<double> x[5];
    for(int m = 0; m < 5; m++) {
      x[m] = {in[m].x, in[m].y, in[m].z};
    }
    shift::core::body::ShearSectionStrains(x, raw);
    return;
  }
  using Jet = shift::core::body::AncfJet<15>;
  shift::core::body::AncfVector<Jet> x[5];
  for(int m = 0; m < 5; m++) {
    for(int a = 0; a < 3; a++) {
      x[m][a].v = in[m].at[a];
      x[m][a].d[3 * m + a] = 1.0;
    }
  }
  Jet strain[6];
  shift::core::body::ShearSectionStrains(x, strain);
  for(int i = 0; i < 6; i++) {
    raw[i] = strain[i].v;
    for(int m = 0; m < 15; m++) {
      grad[i][m] = strain[i].d[m];
    }
  }
}

/* the gradient in an element's 27 local components (node c, kind 0 r, 1 r_2,
2 r_3, axis a, at 9 c + 3 kind + a) of a quantity of the inputs, from its
gradient in them */
static void ShearLocalGradient(const double v[3], const double d[3],
                               const double grad[15], double local[27]) {
  for(int c = 0; c < 3; c++) {
    for(int a = 0; a < 3; a++) {
      local[9 * c + a] = d[c] * grad[a];
      local[9 * c + 3 + a] = v[c] * grad[3 + a] + d[c] * grad[9 + a];
      local[9 * c + 6 + a] = v[c] * grad[6 + a] + d[c] * grad[12 + a];
    }
  }
}

static shift::core::body::AncfVector<double> ShearVector(const ksl_vec3_t& a) {
  return {a.x, a.y, a.z};
}

void shift::core::body::Ancf::ShearElementVectors(unsigned int k,
                                                  const double* eta,
                                                  const double* eta_dot,
                                                  ksl_vec3_t e[9],
                                                  ksl_vec3_t e_dot[9]) const {
  for(unsigned int c = 0; c < 3; c++) {
    const unsigned int node = 2 * k + c;
    e[3 * c] = node_position_r_[node];
    e[3 * c + 1] = shear_slopes_r_[node][0];
    e[3 * c + 2] = shear_slopes_r_[node][1];
    if(e_dot) {
      for(int kind = 0; kind < 3; kind++) {
        e_dot[3 * c + kind] = ksl_vec3(0.0, 0.0, 0.0);
      }
    }
    for(const Entry& entry : node_entries_[node]) {
      const int kind = entry.component / 3, axis = entry.component % 3;
      e[3 * c + kind].at[axis] += entry.coefficient * eta[entry.j];
      if(e_dot && eta_dot) {
        e_dot[3 * c + kind].at[axis] += entry.coefficient * eta_dot[entry.j];
      }
    }
  }
}

void shift::core::body::Ancf::ShearAxisPoint(unsigned int k, double xi,
                                             const double* eta, ksl_vec3_t* r,
                                             ksl_vec3_t* r_x, ksl_vec3_t* r_2,
                                             ksl_vec3_t* r_3) const {
  ksl_vec3_t e[9];
  ShearElementVectors(k, eta, nullptr, e, nullptr);
  double v[3], d[3];
  ShearWeights(xi, element_length_, v, d);
  *r = *r_x = *r_2 = *r_3 = ksl_vec3(0.0, 0.0, 0.0);
  for(int c = 0; c < 3; c++) {
    ksl_axpy_vv(v[c], &e[3 * c], r);
    ksl_axpy_vv(d[c], &e[3 * c], r_x);
    ksl_axpy_vv(v[c], &e[3 * c + 1], r_2);
    ksl_axpy_vv(v[c], &e[3 * c + 2], r_3);
  }
}

void shift::core::body::Ancf::ShearAxisPointMap(
  unsigned int k, double xi,
  std::vector<std::pair<unsigned int, ksl_vec3_t>>* map) const {
  map->clear();
  double v[3], d[3];
  ShearWeights(xi, element_length_, v, d);
  for(unsigned int c = 0; c < 3; c++) {
    for(const Entry& entry : node_entries_[2 * k + c]) {
      if(entry.component < 3) {
        AddPointMapEntry(entry.j, entry.component, v[c] * entry.coefficient,
                         map);
      }
    }
  }
}

double shift::core::body::Ancf::ShearElementForces(unsigned int k,
                                                   const double* eta,
                                                   const double* eta_dot,
                                                   double* bias_e) const {
  const double l = element_length_;
  const bool rates = bias_e && eta_dot && beta_ > 0.0;
  ksl_vec3_t e[9], e_dot[9];
  ShearElementVectors(k, eta, rates ? eta_dot : nullptr, e, e_dot);
  /* dU/de of the element's 9 vectors */
  ksl_vec3_t q[9];
  for(int m = 0; m < 9; m++) {
    q[m] = ksl_vec3(0.0, 0.0, 0.0);
  }
  const double* rest = &shear_rest_[size_t(k) * kShearRest];
  const double stiffness[6] = {ea_, ga2_, ga3_, gj_, ei2_, ei3_};
  double energy = 0.0;

  /* Simo's energy, by two Gauss points */
  for(int g = 0; g < 2; g++) {
    double v[3], d[3];
    ShearWeights(kShearGaussXi[g], l, v, d);
    ksl_vec3_t in[5], in_dot[5];
    ShearInputs(v, d, e, in);
    if(rates) {
      ShearInputs(v, d, e_dot, in_dot);
    }
    const double l0 = rest[7 * g];
    const double w = 0.5 * l * l0;
    double raw[6], grad[6][15];
    ShearPointStrains(in, raw, bias_e ? grad : nullptr);
    double force[15] = {};
    for(int i = 0; i < 6; i++) {
      const double strain = (raw[i] - rest[7 * g + 1 + i]) / l0;
      energy += 0.5 * w * stiffness[i] * strain * strain;
      if(!bias_e) {
        continue;
      }
      double strain_dot = 0.0;
      if(rates) {
        for(int m = 0; m < 15; m++) {
          strain_dot += grad[i][m] * in_dot[m / 3].at[m % 3];
        }
        strain_dot /= l0;
      }
      const double stress =
        w * stiffness[i] * (strain + beta_ * strain_dot) / l0;
      for(int m = 0; m < 15; m++) {
        force[m] += stress * grad[i][m];
      }
    }
    if(bias_e) {
      for(int c = 0; c < 3; c++) {
        for(int a = 0; a < 3; a++) {
          q[3 * c].at[a] += d[c] * force[a];
          q[3 * c + 1].at[a] += v[c] * force[3 + a] + d[c] * force[9 + a];
          q[3 * c + 2].at[a] += v[c] * force[6 + a] + d[c] * force[12 + a];
        }
      }
    }
  }

  /* the section's deformation, by the three Lobatto points, the nodes:
  E_22, E_33 with EA and E_23 with 2 GA */
  const double section[3] = {ea_, ea_, 2.0 * ga_};
  for(int c = 0; c < 3; c++) {
    const double* at = rest + 14 + 4 * c;
    const double w = kShearLobattoWeight[c] * l * at[0];
    const ksl_vec3_t& r_2 = e[3 * c + 1];
    const ksl_vec3_t& r_3 = e[3 * c + 2];
    const double strain[3] = {0.5 * (ksl_dot_vv(&r_2, &r_2) - at[1]),
                              0.5 * (ksl_dot_vv(&r_3, &r_3) - at[2]),
                              0.5 * (ksl_dot_vv(&r_2, &r_3) - at[3])};
    for(int i = 0; i < 3; i++) {
      energy += 0.5 * w * section[i] * strain[i] * strain[i];
    }
    if(!bias_e) {
      continue;
    }
    double strain_dot[3] = {0.0, 0.0, 0.0};
    if(rates) {
      const ksl_vec3_t& r_2d = e_dot[3 * c + 1];
      const ksl_vec3_t& r_3d = e_dot[3 * c + 2];
      strain_dot[0] = ksl_dot_vv(&r_2, &r_2d);
      strain_dot[1] = ksl_dot_vv(&r_3, &r_3d);
      strain_dot[2] = 0.5 * (ksl_dot_vv(&r_2d, &r_3) + ksl_dot_vv(&r_2, &r_3d));
    }
    double stress[3];
    for(int i = 0; i < 3; i++) {
      stress[i] = w * section[i] * (strain[i] + beta_ * strain_dot[i]);
    }
    ksl_axpy_vv(stress[0], &r_2, &q[3 * c + 1]);
    ksl_axpy_vv(0.5 * stress[2], &r_3, &q[3 * c + 1]);
    ksl_axpy_vv(stress[1], &r_3, &q[3 * c + 2]);
    ksl_axpy_vv(0.5 * stress[2], &r_2, &q[3 * c + 2]);
  }

  if(bias_e) {
    for(unsigned int c = 0; c < 3; c++) {
      for(const Entry& entry : node_entries_[2 * k + c]) {
        const int kind = entry.component / 3, axis = entry.component % 3;
        bias_e[entry.j] -= entry.coefficient * q[3 * c + kind].at[axis];
      }
    }
  }
  return energy;
}

shift::core::SparseSymmetric
shift::core::body::Ancf::ShearRestStiffness(unsigned int count) const {
  /* at rest the strains vanish, so the Hessian of U is sum W g g^T, with g
  the gradient of each strain in the elastic coordinates and W its weight
  times its stiffness */
  SparseSymmetric K = ElementPattern(count);
  const std::vector<double> zero(count, 0.0);
  const double l = element_length_;
  const double stiffness[6] = {ea_, ga2_, ga3_, gj_, ei2_, ei3_};
  const double section[3] = {ea_, ea_, 2.0 * ga_};
  for(unsigned int k = 0; k < get_element_count(); k++) {
    ksl_vec3_t e[9];
    ShearElementVectors(k, zero.data(), nullptr, e, nullptr);
    const double* rest = &shear_rest_[size_t(k) * kShearRest];
    /* add W g g^T for g of the 27 local components */
    auto add = [&](double weight, const double local[27]) {
      std::vector<std::pair<unsigned int, double>> column;
      for(unsigned int c = 0; c < 3; c++) {
        for(const Entry& entry : node_entries_[2 * k + c]) {
          const double value = entry.coefficient * local[9 * c + entry.component];
          bool found = false;
          for(auto& [j, sum] : column) {
            if(j == entry.j) {
              sum += value;
              found = true;
              break;
            }
          }
          if(!found) {
            column.emplace_back(entry.j, value);
          }
        }
      }
      for(const auto& [r, a] : column) {
        for(const auto& [s, b] : column) {
          K.Add(r, s, weight * a * b);
        }
      }
    };
    for(int g = 0; g < 2; g++) {
      double v[3], d[3];
      ShearWeights(kShearGaussXi[g], l, v, d);
      ksl_vec3_t in[5];
      ShearInputs(v, d, e, in);
      double raw[6], grad[6][15];
      ShearPointStrains(in, raw, grad);
      const double l0 = rest[7 * g];
      const double w = 0.5 * l * l0;
      for(int i = 0; i < 6; i++) {
        double local[27];
        ShearLocalGradient(v, d, grad[i], local);
        add(w * stiffness[i] / (l0 * l0), local);
      }
    }
    for(int c = 0; c < 3; c++) {
      const double w = kShearLobattoWeight[c] * l * rest[14 + 4 * c];
      const ksl_vec3_t& r_2 = e[3 * c + 1];
      const ksl_vec3_t& r_3 = e[3 * c + 2];
      for(int i = 0; i < 3; i++) {
        double local[27] = {};
        for(int a = 0; a < 3; a++) {
          if(i == 0) {
            local[9 * c + 3 + a] = r_2.at[a];
          } else if(i == 1) {
            local[9 * c + 6 + a] = r_3.at[a];
          } else {
            local[9 * c + 3 + a] = 0.5 * r_3.at[a];
            local[9 * c + 6 + a] = 0.5 * r_2.at[a];
          }
        }
        add(w * section[i], local);
      }
    }
  }
  return K;
}

void shift::core::body::Ancf::ShearStrainsAt(unsigned int k, double xi,
                                             const double* eta,
                                             double strain[6]) const {
  const std::vector<double> zero(get_elastic_count(), 0.0);
  double v[3], d[3];
  ShearWeights(xi, element_length_, v, d);
  ksl_vec3_t e[9], e0[9], in[5], in0[5];
  ShearElementVectors(k, eta, nullptr, e, nullptr);
  ShearElementVectors(k, zero.data(), nullptr, e0, nullptr);
  ShearInputs(v, d, e, in);
  ShearInputs(v, d, e0, in0);
  double raw[6], rest[6];
  ShearPointStrains(in, raw, nullptr);
  ShearPointStrains(in0, rest, nullptr);
  const double l0 = ksl_vec3_l2norm(&in0[0]);
  for(int i = 0; i < 6; i++) {
    strain[i] = (raw[i] - rest[i]) / l0;
  }
}

void shift::core::body::Ancf::BuildShearBeam(
  Frame* reference, const std::vector<FrameUse>& uses, unsigned int count,
  double total) {
  const std::string& name = get_name();
  const unsigned int elements = get_element_count();
  const unsigned int n = count;
  const double l = element_length_;

  /* the values at rest of the strains' points: at the Gauss points |r_x|
  and the raw strains, at the nodes |r_x| and the products of the slopes */
  const std::vector<double> zero(n, 0.0);
  shear_rest_.assign(size_t(elements) * kShearRest, 0.0);
  for(unsigned int k = 0; k < elements; k++) {
    ksl_vec3_t e[9];
    ShearElementVectors(k, zero.data(), nullptr, e, nullptr);
    double* rest = &shear_rest_[size_t(k) * kShearRest];
    for(int g = 0; g < 2; g++) {
      double v[3], d[3];
      ShearWeights(kShearGaussXi[g], l, v, d);
      ksl_vec3_t in[5];
      ShearInputs(v, d, e, in);
      rest[7 * g] = ksl_vec3_l2norm(&in[0]);
      ShearPointStrains(in, rest + 7 * g + 1, nullptr);
    }
    for(int c = 0; c < 3; c++) {
      double v[3], d[3];
      ShearWeights(0.5 * c, l, v, d);
      ksl_vec3_t in[5];
      ShearInputs(v, d, e, in);
      double* at = rest + 14 + 4 * c;
      at[0] = ksl_vec3_l2norm(&in[0]);
      at[1] = ksl_dot_vv(&e[3 * c + 1], &e[3 * c + 1]);
      at[2] = ksl_dot_vv(&e[3 * c + 2], &e[3 * c + 2]);
      at[3] = ksl_dot_vv(&e[3 * c + 1], &e[3 * c + 2]);
    }
  }

  /* the points: three Gauss points per element, each with four points
  across the section at (+-sqrt(I_3 / A), +-sqrt(I_2 / A)) along (e_2,
  e_3), which carry its second moments; their shapes N_c (1, y, z) in the
  origin's coordinates */
  const double y = std::sqrt(shear_i3_ / shear_area_);
  const double z = std::sqrt(shear_i2_ / shear_area_);
  const double across[4][2] = {{y, z}, {-y, z}, {-y, -z}, {y, -z}};
  const size_t point_count = size_t(elements) * 3 * 4;
  std::vector<ksl_vec3_t> positions(point_count);
  std::vector<double> masses(point_count);
  std::vector<ksl_mat3x3_t> rotary(point_count, ksl_mat3x3_t{});
  std::vector<std::vector<ShapeEntry>> shapes(point_count);
  ksl_vec3_t axis_o[3];
  for(int c = 0; c < 3; c++) {
    ksl_vec3_t unit = ksl_vec3(0.0, 0.0, 0.0);
    unit.at[c] = 1.0;
    ksl_product_drv(&d_or_.R, &unit, &axis_o[c]);
  }
  for(unsigned int k = 0; k < elements; k++) {
    for(int g = 0; g < 3; g++) {
      double v[3], d[3];
      ShearWeights(kShearMassXi[g], l, v, d);
      ksl_vec3_t axis = ksl_vec3(0.0, 0.0, 0.0);
      for(int c = 0; c < 3; c++) {
        ksl_axpy_vv(d[c], &node_position_o_[2 * k + c], &axis);
      }
      const double mass =
        density_ * shear_area_ * kShearMassWeight[g] * l *
        ksl_vec3_l2norm(&axis) / 4.0;
      for(int s = 0; s < 4; s++) {
        const size_t p = (size_t(k) * 3 + size_t(g)) * 4 + size_t(s);
        const double offset[3] = {1.0, across[s][0], across[s][1]};
        masses[p] = mass;
        positions[p] = ksl_vec3(0.0, 0.0, 0.0);
        for(unsigned int c = 0; c < 3; c++) {
          const unsigned int node = 2 * k + c;
          ksl_axpy_vv(v[c], &node_position_o_[node], &positions[p]);
          ksl_axpy_vv(v[c] * offset[1], &shear_slopes_o_[node][0],
                      &positions[p]);
          ksl_axpy_vv(v[c] * offset[2], &shear_slopes_o_[node][1],
                      &positions[p]);
          for(const Entry& entry : node_entries_[node]) {
            const int kind = entry.component / 3, a = entry.component % 3;
            AddShape(&shapes[p], entry.j,
                     v[c] * offset[kind] * entry.coefficient, axis_o[a]);
          }
        }
      }
    }
  }

  /* the stiffness at rest, and the damping from the lowest frequency */
  SparseSymmetric stiffness = ShearRestStiffness(n);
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
      throw shift::core::Exception("ANCF body '" + name +
                                   "': a prismatic joint cannot slide along "
                                   "a beam (" +
                                   use.user + ")");
    }
  }
  TieNodes(reference, uses, node_position_o_, "the beam");
  n_elastic_ = n;

  /* the node frames turn with their nodes' section axes */
  node_rest_axes_t_.assign(get_node_count(), ksl_mat3x3_t{});
  for(unsigned int k = 0; k < get_node_count(); k++) {
    const unsigned int i = node_points_[k];
    AncfVector<double> b[3], b_d[3];
    const AncfVector<double> none = {0.0, 0.0, 0.0};
    ShearAxes(ShearVector(shear_slopes_r_[i][0]),
              ShearVector(shear_slopes_r_[i][1]), none, none, b, b_d);
    for(int c = 0; c < 3; c++) {
      for(int row = 0; row < 3; row++) {
        node_rest_axes_t_[k].at[row][c] = b[c][size_t(row)];
      }
    }
  }

  std::stringstream ss;
  ss << "ANCF body '" << name << "': " << elements
     << " shear_beam elements of " << l << ", root node " << root_ << ", "
     << n << " elastic coordinates, mass " << density_ * shear_area_ * total;
  SHIFT_DEBUG(ss.str());
}

void shift::core::body::Ancf::EvaluateShearNode(unsigned int k,
                                                const double* eta,
                                                const double* eta_dot,
                                                ksl_SE3_t* d_rk,
                                                ksl_screw_t* h_k,
                                                ksl_screw_t* gamma_k) const {
  const size_t n = get_elastic_count();
  const unsigned int i = node_points_[k];
  ksl_vec3_t p = node_position_r_[i];
  ksl_vec3_t r_2 = shear_slopes_r_[i][0], r_3 = shear_slopes_r_[i][1];
  ksl_vec3_t p_dot = ksl_vec3(0.0, 0.0, 0.0);
  ksl_vec3_t r_2d = p_dot, r_3d = p_dot;
  ksl_vec3_t* values[3] = {&p, &r_2, &r_3};
  ksl_vec3_t* rates[3] = {&p_dot, &r_2d, &r_3d};
  for(const Entry& entry : node_entries_[i]) {
    const int kind = entry.component / 3, axis = entry.component % 3;
    values[kind]->at[axis] += entry.coefficient * eta[entry.j];
    if(gamma_k) {
      rates[kind]->at[axis] += entry.coefficient * eta_dot[entry.j];
    }
  }

  /* the frame turned with the node's section: R = A A_0^T */
  const AncfVector<double> none = {0.0, 0.0, 0.0};
  const AncfVector<double> s_2 = ShearVector(r_2), s_3 = ShearVector(r_3);
  AncfVector<double> b[3], b_d[3];
  ShearAxes(s_2, s_3, none, none, b, b_d);
  ksl_mat3x3_t A, R;
  for(int c = 0; c < 3; c++) {
    for(int row = 0; row < 3; row++) {
      A.at[c][row] = b[c][size_t(row)];
    }
  }
  ksl_product_drdr(&A, &node_rest_axes_t_[k], &R);
  const ksl_SE3_t* D_0 = node_frames_[k]->get_d_wrt_reference();
  ksl_vec3_t offset, offset_turned;
  ksl_subtract_vv(&D_0->t, &node_position_r_[i], &offset);
  ksl_product_drv(&R, &offset, &offset_turned);
  ksl_product_drdr(&R, &D_0->R, &d_rk->R);
  ksl_add_vv(&p, &offset_turned, &d_rk->t);

  /* in r, referred to its origin: h_j = {dp/d eta_j + p x W_j; W_j}, W_j
  the angular velocity of the section per unit rate of eta_j */
  if(h_k) {
    for(size_t j = 0; j < n; j++) {
      h_k[j] = ksl_screw(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    }
    for(const Entry& entry : node_entries_[i]) {
      const int kind = entry.component / 3, axis = entry.component % 3;
      if(kind == 0) {
        h_k[entry.j].lin.at[axis] += entry.coefficient;
        continue;
      }
      AncfVector<double> unit = {0.0, 0.0, 0.0};
      unit[size_t(axis)] = entry.coefficient;
      const AncfVector<double> w = ShearSectionRate(
        s_2, s_3, kind == 1 ? unit : none, kind == 2 ? unit : none);
      const ksl_vec3_t W = ksl_vec3(w[0], w[1], w[2]);
      ksl_vec3_t moment;
      ksl_cross_vv(&p, &W, &moment);
      ksl_axpy_vv(1.0, &moment, &h_k[entry.j].lin);
      ksl_axpy_vv(1.0, &W, &h_k[entry.j].ang);
    }
  }
  /* sum_j h_dot_j eta_dot_j = {p_dot x omega + p x alpha; alpha}, alpha
  the rate of omega at fixed rates of the slopes: its derivative along
  (r_2d, r_3d) */
  if(gamma_k) {
    const AncfVector<double> d_2 = ShearVector(r_2d), d_3 = ShearVector(r_3d);
    const AncfVector<double> w = ShearSectionRate(s_2, s_3, d_2, d_3);
    using Jet = AncfJet<1>;
    AncfVector<Jet> j_2, j_3, j_2d, j_3d;
    for(size_t a = 0; a < 3; a++) {
      j_2[a].v = s_2[a];
      j_2[a].d[0] = d_2[a];
      j_3[a].v = s_3[a];
      j_3[a].d[0] = d_3[a];
      j_2d[a].v = d_2[a];
      j_3d[a].v = d_3[a];
    }
    const AncfVector<Jet> w_jet = ShearSectionRate(j_2, j_3, j_2d, j_3d);
    const ksl_vec3_t omega = ksl_vec3(w[0], w[1], w[2]);
    const ksl_vec3_t alpha =
      ksl_vec3(w_jet[0].d[0], w_jet[1].d[0], w_jet[2].d[0]);
    ksl_vec3_t temp;
    ksl_cross_vv(&p_dot, &omega, &gamma_k->lin);
    ksl_cross_vv(&p, &alpha, &temp);
    ksl_axpy_vv(1.0, &temp, &gamma_k->lin);
    gamma_k->ang = alpha;
  }
}
