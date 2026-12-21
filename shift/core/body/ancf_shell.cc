/* body::Ancf's thin shell: a grid of bicubic Hermite elements with r, r_x,
r_y and r_xy at each node (see "The shell" in ancf.h) */

#include <algorithm>
#include <cmath>
#include <sstream>

#include "ksl/matrix.h"

#include "shift/core/body/ancf.h"
#include "shift/core/exception.h"
#include "shift/core/frame.h"
#include "shift/core/log.h"

namespace shift {
namespace core {
namespace body {

/* the elastic energy density of plane stress, per Young's modulus factor:
psi = nu tr(A^-1 X)^2 + (1 - nu) tr(A^-1 X A^-1 X) for the symmetric 2 x 2
X = (11, 22, 12) and A^-1 = (11, 22, 12); with s, the stress S = d(psi/2)/dX
= nu tr(A^-1 X) A^-1 + (1 - nu) A^-1 X A^-1, as (11, 22, 12), so that
d(psi/2) = S11 dX11 + S22 dX22 + 2 S12 dX12 */
static double PlaneStress(const double x[3], const double a[3], double nu,
                          double s[3]) {
  const double trace = a[0] * x[0] + a[1] * x[1] + 2.0 * a[2] * x[2];
  /* P = A^-1 X, full */
  const double p11 = a[0] * x[0] + a[2] * x[2];
  const double p12 = a[0] * x[2] + a[2] * x[1];
  const double p21 = a[2] * x[0] + a[1] * x[2];
  const double p22 = a[2] * x[2] + a[1] * x[1];
  const double trace2 = p11 * p11 + 2.0 * p12 * p21 + p22 * p22;
  if(s) {
    /* A^-1 X A^-1 = P A^-1 */
    s[0] = nu * trace * a[0] + (1.0 - nu) * (p11 * a[0] + p12 * a[2]);
    s[1] = nu * trace * a[1] + (1.0 - nu) * (p21 * a[2] + p22 * a[1]);
    s[2] = nu * trace * a[2] + (1.0 - nu) * (p11 * a[2] + p12 * a[1]);
  }
  return nu * trace * trace + (1.0 - nu) * trace2;
}

/* X : C : Y of plane stress, per Young's modulus factor */
static double PlaneStressProduct(const double x[3], const double y[3],
                                 const double a[3], double nu) {
  double s[3];
  PlaneStress(x, a, nu, s);
  return s[0] * y[0] + s[1] * y[1] + 2.0 * s[2] * y[2];
}

void shift::core::body::Ancf::ShellWeightsAt(double xi, double zeta,
                                             ShellWeights* w) const {
  double vx[4], dx[4], ddx[4], vy[4], dy[4], ddy[4];
  Hermite(xi, shell_hx_, vx, dx, ddx);
  Hermite(zeta, shell_hy_, vy, dy, ddy);
  for(int corner = 0; corner < 4; corner++) {
    const int alpha = corner & 1, beta = corner >> 1;
    for(int kind = 0; kind < 4; kind++) {
      const int mx = 2 * alpha + (kind & 1), my = 2 * beta + (kind >> 1);
      const int l = 4 * corner + kind;
      w->v[l] = vx[mx] * vy[my];
      w->x[l] = dx[mx] * vy[my];
      w->y[l] = vx[mx] * dy[my];
      w->xx[l] = ddx[mx] * vy[my];
      w->yy[l] = vx[mx] * ddy[my];
      w->xy[l] = dx[mx] * dy[my];
    }
  }
}

void shift::core::body::Ancf::ShellCorners(unsigned int k,
                                           unsigned int corner[4]) const {
  const unsigned int i = k / shell_ny_, j = k % shell_ny_;
  corner[0] = ShellNode(i, j);
  corner[1] = ShellNode(i + 1, j);
  corner[2] = ShellNode(i, j + 1);
  corner[3] = ShellNode(i + 1, j + 1);
}

void shift::core::body::Ancf::ShellNodeState(unsigned int i,
                                             const double* eta,
                                             ksl_vec3_t v[4]) const {
  for(int kind = 0; kind < 4; kind++) {
    v[kind] = shell_rest_r_[i][size_t(kind)];
  }
  for(const Entry& entry : node_entries_[i]) {
    if(entry.component < 12) {
      v[entry.component / 3].at[entry.component % 3] +=
        entry.coefficient * eta[entry.j];
    }
  }
}

ksl_vec3_t shift::core::body::Ancf::ShellNodeDirector(unsigned int i,
                                                      const double* eta) const {
  if(!bicubic_) {
    ksl_vec3_t v[4];
    ShellNodeState(i, eta, v);
    return v[1];
  }
  ksl_vec3_t d = bicubic_director_r_[i];
  for(const Entry& entry : node_entries_[i]) {
    if(entry.component >= 12) {
      d.at[entry.component % 3] += entry.coefficient * eta[entry.j];
    }
  }
  return d;
}

void shift::core::body::Ancf::ShellElementCoordinates(
  unsigned int k, const double* eta, const double* eta_dot, ksl_vec3_t e[16],
  ksl_vec3_t e_dot[16]) const {
  unsigned int corner[4];
  ShellCorners(k, corner);
  for(int c = 0; c < 4; c++) {
    ShellNodeState(corner[c], eta, &e[4 * c]);
    if(!e_dot) {
      continue;
    }
    for(int kind = 0; kind < 4; kind++) {
      e_dot[4 * c + kind] = ksl_vec3(0.0, 0.0, 0.0);
    }
    if(!eta_dot) {
      continue;
    }
    for(const Entry& entry : node_entries_[corner[c]]) {
      if(entry.component < 12) {
        e_dot[4 * c + entry.component / 3].at[entry.component % 3] +=
          entry.coefficient * eta_dot[entry.j];
      }
    }
  }
}

/* the sums of the weights w times the coefficients e */
static ksl_vec3_t Combine16(const double w[16], const ksl_vec3_t e[16]) {
  ksl_vec3_t out = ksl_vec3(0.0, 0.0, 0.0);
  for(int l = 0; l < 16; l++) {
    ksl_axpy_vv(w[l], &e[l], &out);
  }
  return out;
}

double shift::core::body::Ancf::ShellElementForces(unsigned int k,
                                                   const double* eta,
                                                   const double* eta_dot,
                                                   double* bias_e) const {
  ksl_vec3_t e[16], e_dot[16];
  const bool damped = bias_e && eta_dot && beta_ > 0.0;
  ShellElementCoordinates(k, eta, damped ? eta_dot : nullptr, e,
                          damped ? e_dot : nullptr);
  ksl_vec3_t q[16];
  for(int l = 0; l < 16; l++) {
    q[l] = ksl_vec3(0.0, 0.0, 0.0);
  }
  const double nu = poisson_ratio_;
  double energy = 0.0;
  for(int gx = 0; gx < kGauss; gx++) {
    for(int gy = 0; gy < kGauss; gy++) {
      const ShellRest& rest = shell_rest_[size_t(k) * kGauss * kGauss +
                                          size_t(gx * kGauss + gy)];
      ShellWeights w;
      ShellWeightsAt(kGaussXi[gx], kGaussXi[gy], &w);
      const double weight = kGaussWeight[gx] * kGaussWeight[gy] * shell_hx_ *
                            shell_hy_ * rest.area;
      const ksl_vec3_t a1 = Combine16(w.x, e), a2 = Combine16(w.y, e);
      const ksl_vec3_t r11 = Combine16(w.xx, e), r22 = Combine16(w.yy, e),
                       r12 = Combine16(w.xy, e);
      ksl_vec3_t c, normal;
      ksl_cross_vv(&a1, &a2, &c);
      const double area = ksl_vec3_l2norm(&c);
      ksl_product_av(1.0 / area, &c, &normal);
      double epsilon[3] = {0.5 * (ksl_dot_vv(&a1, &a1) - rest.a[0]),
                           0.5 * (ksl_dot_vv(&a2, &a2) - rest.a[1]),
                           0.5 * (ksl_dot_vv(&a1, &a2) - rest.a[2])};
      const ksl_vec3_t* second[3] = {&r11, &r22, &r12};
      double kappa[3];
      for(int m = 0; m < 3; m++) {
        kappa[m] = ksl_dot_vv(&normal, second[m]) - rest.b[m];
      }
      energy += 0.5 * weight *
                (membrane_ * PlaneStress(epsilon, rest.a_inverse, nu, nullptr) +
                 bending_ * PlaneStress(kappa, rest.a_inverse, nu, nullptr));
      if(!bias_e) {
        continue;
      }

      /* the gradients of b_ab in a_1 and a_2: (a_2 x r^) / |c| and (r^ x
      a_1) / |c|, r^ = r_ab less its part along the normal */
      auto projected = [&](const ksl_vec3_t& r) {
        ksl_vec3_t out = r;
        ksl_axpy_vv(-ksl_dot_vv(&normal, &r), &normal, &out);
        return out;
      };
      if(damped) {
        const ksl_vec3_t a1_dot = Combine16(w.x, e_dot),
                         a2_dot = Combine16(w.y, e_dot);
        const ksl_vec3_t* second_dot[3];
        const ksl_vec3_t r11_dot = Combine16(w.xx, e_dot),
                         r22_dot = Combine16(w.yy, e_dot),
                         r12_dot = Combine16(w.xy, e_dot);
        second_dot[0] = &r11_dot;
        second_dot[1] = &r22_dot;
        second_dot[2] = &r12_dot;
        const double epsilon_dot[3] = {ksl_dot_vv(&a1, &a1_dot),
                                       ksl_dot_vv(&a2, &a2_dot),
                                       0.5 * (ksl_dot_vv(&a1_dot, &a2) +
                                              ksl_dot_vv(&a1, &a2_dot))};
        for(int m = 0; m < 3; m++) {
          const ksl_vec3_t r_hat = projected(*second[m]);
          ksl_vec3_t g1, g2;
          ksl_cross_vv(&a2, &r_hat, &g1);
          ksl_cross_vv(&r_hat, &a1, &g2);
          const double kappa_dot = (ksl_dot_vv(&g1, &a1_dot) +
                                    ksl_dot_vv(&g2, &a2_dot)) /
                                     area +
                                   ksl_dot_vv(&normal, second_dot[m]);
          epsilon[m] += beta_ * epsilon_dot[m];
          kappa[m] += beta_ * kappa_dot;
        }
      }
      double n_s[3], m_s[3];
      PlaneStress(epsilon, rest.a_inverse, nu, n_s);
      PlaneStress(kappa, rest.a_inverse, nu, m_s);
      for(int m = 0; m < 3; m++) {
        n_s[m] *= membrane_ * weight;
        m_s[m] *= bending_ * weight;
      }
      /* the moments' combination of the second derivatives, projected */
      ksl_vec3_t moment = ksl_vec3(0.0, 0.0, 0.0);
      ksl_axpy_vv(m_s[0], &r11, &moment);
      ksl_axpy_vv(m_s[1], &r22, &moment);
      ksl_axpy_vv(2.0 * m_s[2], &r12, &moment);
      const ksl_vec3_t moment_hat = projected(moment);
      ksl_vec3_t g1, g2;
      ksl_cross_vv(&a2, &moment_hat, &g1);
      ksl_vec3_scale(&g1, 1.0 / area);
      ksl_cross_vv(&moment_hat, &a1, &g2);
      ksl_vec3_scale(&g2, 1.0 / area);
      for(int l = 0; l < 16; l++) {
        /* membrane: N11 x a_1 + N22 y a_2 + N12 (x a_2 + y a_1) */
        ksl_axpy_vv(n_s[0] * w.x[l] + n_s[2] * w.y[l], &a1, &q[l]);
        ksl_axpy_vv(n_s[1] * w.y[l] + n_s[2] * w.x[l], &a2, &q[l]);
        /* bending */
        ksl_axpy_vv(w.x[l], &g1, &q[l]);
        ksl_axpy_vv(w.y[l], &g2, &q[l]);
        ksl_axpy_vv(m_s[0] * w.xx[l] + m_s[1] * w.yy[l] +
                      2.0 * m_s[2] * w.xy[l],
                    &normal, &q[l]);
      }
    }
  }
  if(bias_e) {
    unsigned int corner[4];
    ShellCorners(k, corner);
    for(int c = 0; c < 4; c++) {
      for(const Entry& entry : node_entries_[corner[c]]) {
        bias_e[entry.j] -= entry.coefficient *
                           q[4 * c + entry.component / 3]
                             .at[entry.component % 3];
      }
    }
  }
  return energy;
}

shift::core::SparseSymmetric
shift::core::body::Ancf::ShellRestStiffness(unsigned int count) const {
  /* at rest the strains vanish, so the Hessian of U is the integral of
  D_m de_p : C : de_s + D_b dk_p : C : dk_s over the gradients of the
  membrane strains and changes of curvature */
  const size_t n = count;
  SparseSymmetric K = ElementPattern(count);
  const std::vector<double> zero(n, 0.0);
  const double nu = poisson_ratio_;
  for(unsigned int k = 0; k < shell_nx_ * shell_ny_; k++) {
    ksl_vec3_t e[16];
    ShellElementCoordinates(k, zero.data(), nullptr, e, nullptr);
    unsigned int corner[4];
    ShellCorners(k, corner);
    struct Dof {
      int l, axis;
      const Entry* entry;
    };
    std::vector<Dof> dofs;
    for(int c = 0; c < 4; c++) {
      for(const Entry& entry : node_entries_[corner[c]]) {
        dofs.push_back({4 * c + entry.component / 3, entry.component % 3,
                        &entry});
      }
    }
    std::vector<double> d_epsilon(dofs.size() * 3), d_kappa(dofs.size() * 3);
    for(int gx = 0; gx < kGauss; gx++) {
      for(int gy = 0; gy < kGauss; gy++) {
        const ShellRest& rest = shell_rest_[size_t(k) * kGauss * kGauss +
                                            size_t(gx * kGauss + gy)];
        ShellWeights w;
        ShellWeightsAt(kGaussXi[gx], kGaussXi[gy], &w);
        const double weight = kGaussWeight[gx] * kGaussWeight[gy] *
                              shell_hx_ * shell_hy_ * rest.area;
        const ksl_vec3_t a1 = Combine16(w.x, e), a2 = Combine16(w.y, e);
        const ksl_vec3_t r11 = Combine16(w.xx, e), r22 = Combine16(w.yy, e),
                         r12 = Combine16(w.xy, e);
        ksl_vec3_t c, normal;
        ksl_cross_vv(&a1, &a2, &c);
        const double area = ksl_vec3_l2norm(&c);
        ksl_product_av(1.0 / area, &c, &normal);
        const ksl_vec3_t* second[3] = {&r11, &r22, &r12};
        ksl_vec3_t g1[3], g2[3];
        for(int m = 0; m < 3; m++) {
          ksl_vec3_t r_hat = *second[m];
          ksl_axpy_vv(-ksl_dot_vv(&normal, second[m]), &normal, &r_hat);
          ksl_cross_vv(&a2, &r_hat, &g1[m]);
          ksl_vec3_scale(&g1[m], 1.0 / area);
          ksl_cross_vv(&r_hat, &a1, &g2[m]);
          ksl_vec3_scale(&g2[m], 1.0 / area);
        }
        for(size_t p = 0; p < dofs.size(); p++) {
          const int l = dofs[p].l, u = dofs[p].axis;
          d_epsilon[3 * p] = w.x[l] * a1.at[u];
          d_epsilon[3 * p + 1] = w.y[l] * a2.at[u];
          d_epsilon[3 * p + 2] = 0.5 * (w.x[l] * a2.at[u] + w.y[l] * a1.at[u]);
          const double direct[3] = {w.xx[l], w.yy[l], w.xy[l]};
          for(int m = 0; m < 3; m++) {
            d_kappa[3 * p + size_t(m)] = w.x[l] * g1[m].at[u] +
                                         w.y[l] * g2[m].at[u] +
                                         direct[m] * normal.at[u];
          }
        }
        for(size_t p = 0; p < dofs.size(); p++) {
          for(size_t s = 0; s < dofs.size(); s++) {
            const double value =
              membrane_ * PlaneStressProduct(&d_epsilon[3 * p],
                                             &d_epsilon[3 * s],
                                             rest.a_inverse, nu) +
              bending_ * PlaneStressProduct(&d_kappa[3 * p], &d_kappa[3 * s],
                                            rest.a_inverse, nu);
            K.Add(dofs[p].entry->j, dofs[s].entry->j,
                  dofs[p].entry->coefficient * dofs[s].entry->coefficient *
                    weight * value);
          }
        }
      }
    }
  }
  return K;
}

void shift::core::body::Ancf::ProfileSpline::Set(
  const std::vector<double>& rs, const std::vector<double>& ys) {
  const size_t m = rs.size();
  r = rs;
  y = ys;
  t.assign(m, 0.0);
  for(size_t k = 1; k < m; k++) {
    t[k] = t[k - 1] + std::hypot(rs[k] - rs[k - 1], ys[k] - ys[k - 1]);
  }
  /* the natural cubic spline of each coordinate in t: the second
  derivatives from the tridiagonal system (zero at the ends) */
  auto second = [&](const std::vector<double>& v, std::vector<double>* d2) {
    d2->assign(m, 0.0);
    if(m < 3) {
      return;
    }
    std::vector<double> diagonal(m, 1.0), upper(m, 0.0), rhs(m, 0.0);
    for(size_t k = 1; k + 1 < m; k++) {
      const double h0 = t[k] - t[k - 1], h1 = t[k + 1] - t[k];
      const double lower = h0 / 6.0;
      diagonal[k] = (h0 + h1) / 3.0;
      upper[k] = h1 / 6.0;
      rhs[k] = (v[k + 1] - v[k]) / h1 - (v[k] - v[k - 1]) / h0;
      /* eliminate the lower entry with the row above */
      const double factor = lower / diagonal[k - 1];
      diagonal[k] -= factor * upper[k - 1];
      rhs[k] -= factor * rhs[k - 1];
    }
    for(size_t k = m - 1; k-- > 1;) {
      (*d2)[k] = (rhs[k] - upper[k] * (*d2)[k + 1]) / diagonal[k];
    }
  };
  second(r, &r2);
  second(y, &y2);
  s.assign(m, 0.0);
  for(size_t k = 1; k < m; k++) {
    s[k] = s[k - 1] + SpanLength(k - 1, t[k]);
  }
}

void shift::core::body::Ancf::ProfileSpline::Evaluate(double at, double* r_at,
                                                      double* y_at,
                                                      double* r_t,
                                                      double* y_t) const {
  const size_t m = t.size();
  size_t k = size_t(std::upper_bound(t.begin(), t.end(), at) - t.begin());
  k = std::min(std::max(k, size_t(1)), m - 1) - 1;
  const double h = t[k + 1] - t[k];
  const double a = (t[k + 1] - at) / h, b = (at - t[k]) / h;
  auto value = [&](const std::vector<double>& v,
                   const std::vector<double>& d2) {
    return a * v[k] + b * v[k + 1] +
           ((a * a * a - a) * d2[k] + (b * b * b - b) * d2[k + 1]) * h * h /
             6.0;
  };
  auto slope = [&](const std::vector<double>& v,
                   const std::vector<double>& d2) {
    return (v[k + 1] - v[k]) / h -
           (3.0 * a * a - 1.0) / 6.0 * h * d2[k] +
           (3.0 * b * b - 1.0) / 6.0 * h * d2[k + 1];
  };
  *r_at = value(r, r2);
  *y_at = value(y, y2);
  *r_t = slope(r, r2);
  *y_t = slope(y, y2);
}

double shift::core::body::Ancf::ProfileSpline::SpanLength(size_t k,
                                                          double to) const {
  /* five-point Gauss-Legendre over [t_k, to] of |c'(t)| */
  double length = 0.0;
  for(int g = 0; g < kGauss; g++) {
    const double at = t[k] + kGaussXi[g] * (to - t[k]);
    double r_at, y_at, r_t, y_t;
    Evaluate(at, &r_at, &y_at, &r_t, &y_t);
    length += kGaussWeight[g] * std::hypot(r_t, y_t);
  }
  return length * (to - t[k]);
}

double shift::core::body::Ancf::ProfileSpline::AtLength(double length) const {
  const size_t m = t.size();
  if(length <= 0.0) {
    return t.front();
  }
  if(length >= s.back()) {
    return t.back();
  }
  size_t k = size_t(std::upper_bound(s.begin(), s.end(), length) - s.begin());
  k = std::min(std::max(k, size_t(1)), m - 1) - 1;
  /* Newton's method on the span's arc length, kept in the span */
  double lo = t[k], hi = t[k + 1];
  double at = lo + (hi - lo) * (length - s[k]) / (s[k + 1] - s[k]);
  for(int iteration = 0; iteration < 50; iteration++) {
    const double error = s[k] + SpanLength(k, at) - length;
    if(error > 0.0) {
      hi = at;
    } else {
      lo = at;
    }
    double r_at, y_at, r_t, y_t;
    Evaluate(at, &r_at, &y_at, &r_t, &y_t);
    double next = at - error / std::hypot(r_t, y_t);
    if(!(next > lo && next < hi)) {
      next = 0.5 * (lo + hi);
    }
    if(std::fabs(next - at) <= 1e-14 * (t.back() + 1.0)) {
      return next;
    }
    at = next;
  }
  return at;
}

void shift::core::body::Ancf::BuildShellGrid(
  Frame* reference, std::vector<ksl_vec3_t>* positions,
  std::vector<bool>* clamped_nodes) {
  const std::string& name = get_name();
  auto fail = [&](const std::string& message) {
    throw shift::core::Exception("ANCF body '" + name + "': " + message);
  };
  auto given = [](parameter::List& list, const char* key) {
    auto value = list.Find(key);
    return value && value->is_loaded_from_file();
  };
  const bool revolved = given(surface_, "revolved");
  if(element_counts_.size() != 2 || element_counts_[0] < 1 ||
     element_counts_[1] < 1) {
    fail("the shell needs element_counts of at least 1 along x and y");
  }
  const double radius = surface_.cylinder;
  if(radius < 0.0) {
    fail("surface's cylinder needs a positive radius");
  }
  shell_nx_ = (unsigned int)element_counts_[0];
  shell_ny_ = (unsigned int)element_counts_[1];
  ProfileSpline profile;
  double sense = 1.0, extent = 0.0;
  if(revolved) {
    const AncfRevolved& source = surface_.revolved;
    if(!layered_) {
      fail("surface's revolved is a surface of the layered_shell");
    }
    if(radius > 0.0) {
      fail("surface has both a cylinder and revolved");
    }
    if(given(*this, "size")) {
      fail("a revolved surface has no size (the profile's length and the "
           "circumference set it)");
    }
    if(!(source.rim_radius > 0.0)) {
      fail("surface's revolved needs a positive rim_radius");
    }
    const size_t points = source.profile.size() / 2;
    if(source.profile.size() % 2 != 0 || points < 3) {
      fail("surface's revolved needs a profile of at least three points "
           "[r, y]");
    }
    std::vector<double> rs(points), ys(points);
    double largest = 0.0;
    for(size_t k = 0; k < points; k++) {
      rs[k] = source.rim_radius + source.profile[2 * k];
      ys[k] = source.profile[2 * k + 1];
      if(!(rs[k] > 0.0)) {
        fail("point " + std::to_string(k) + " of surface's revolved profile "
             "is not off the axis (rim_radius + r must be positive)");
      }
      if(k > 0 && rs[k] == rs[k - 1] && ys[k] == ys[k - 1]) {
        fail("points " + std::to_string(k - 1) + " and " +
             std::to_string(k) + " of surface's revolved profile repeat");
      }
      largest = std::fmax(largest, rs[k]);
    }
    if(ys.back() == ys.front()) {
      fail("surface's revolved profile must end at another y than it "
           "starts, so that the side of its normal is known");
    }
    /* around the axis in the sense that puts r_x x r_y out of the surface */
    sense = ys.back() > ys.front() ? 1.0 : -1.0;
    profile.Set(rs, ys);
    closed_ = true;
    shell_hx_ = profile.Length() / shell_nx_;
    shell_hy_ = 2.0 * M_PI * largest / shell_ny_;
    extent = std::fmax(profile.Length(), 2.0 * largest);
  } else {
    if(size_.size() != 2 || !(size_[0] > 0.0) || !(size_[1] > 0.0)) {
      fail("the shell needs a size of two positive lengths");
    }
    const double circumference = 2.0 * M_PI * radius;
    closed_ = radius > 0.0 && std::fabs(size_[1] - circumference) <=
                                1e-9 * circumference;
    if(radius > 0.0 && !closed_ && size_[1] > circumference) {
      fail("size's y is longer than the circumference of surface's "
           "cylinder");
    }
    shell_hx_ = size_[0] / shell_nx_;
    shell_hy_ = size_[1] / shell_ny_;
    extent = std::fmax(size_[0], size_[1]);
  }
  if(closed_ && shell_ny_ < 3) {
    fail("a closed surface needs at least 3 elements around it");
  }
  shell_ring_ = closed_ ? shell_ny_ : shell_ny_ + 1;
  const unsigned int nodes = (shell_nx_ + 1) * shell_ring_;
  if(!clamped_edge_.empty() && clamped_edge_ != "x0" &&
     clamped_edge_ != "x1" && clamped_edge_ != "x" && clamped_edge_ != "y0" &&
     clamped_edge_ != "y1") {
    fail("clamped_edge must be x0, x1, x, y0 or y1");
  }
  if(closed_ && (clamped_edge_ == "y0" || clamped_edge_ == "y1")) {
    fail("a closed surface has no edge " + clamped_edge_);
  }
  /* the undeformed nodes in the origin's coordinates: r, r_x, r_y, r_xy,
  or of the layered shell r and the unit normal r_x x r_y */
  shell_rest_o_.assign(nodes, {});
  shell_rest_normal_o_.assign(nodes, ksl_vec3(0.0, 0.0, 1.0));
  std::vector<ksl_vec3_t>& node_positions = *positions;
  node_positions.assign(nodes, ksl_vec3(0.0, 0.0, 0.0));
  for(unsigned int i = 0; i <= shell_nx_; i++) {
    /* on the revolved surface, the profile at arc length x */
    double rho = 0.0, axial = 0.0, rho_t = 0.0, axial_t = 0.0;
    if(revolved) {
      profile.Evaluate(profile.AtLength(shell_hx_ * i), &rho, &axial, &rho_t,
                       &axial_t);
    }
    for(unsigned int j = 0; j < shell_ring_; j++) {
      const double x = shell_hx_ * i, y = shell_hy_ * j;
      std::array<ksl_vec3_t, 4>& v = shell_rest_o_[ShellNode(i, j)];
      v[1] = ksl_vec3(1.0, 0.0, 0.0);
      v[3] = ksl_vec3(0.0, 0.0, 0.0);
      if(revolved) {
        /* (-s rho sin phi, y, rho cos phi), phi = 2 pi j / n_y; directions
        of r_x and r_y, scaled by positive factors */
        /* the derivatives in the arc length x along the profile and in y
        = rho_max phi around: r_x, r_y and r_xy */
        const double phi = 2.0 * M_PI * j / shell_ny_;
        const double sn = std::sin(phi), cs = std::cos(phi);
        const double speed = std::hypot(rho_t, axial_t);
        const double rho_x = rho_t / speed, axial_x = axial_t / speed;
        const double largest = shell_hy_ * shell_ny_ / (2.0 * M_PI);
        v[0] = ksl_vec3(-sense * rho * sn, axial, rho * cs);
        v[1] = ksl_vec3(-sense * rho_x * sn, axial_x, rho_x * cs);
        v[2] = ksl_vec3(-sense * rho * cs / largest, 0.0, -rho * sn / largest);
        v[3] = ksl_vec3(-sense * rho_x * cs / largest, 0.0,
                        -rho_x * sn / largest);
      } else if(radius > 0.0) {
        const double phi = y / radius;
        v[0] = ksl_vec3(x, radius * std::sin(phi),
                        -radius * (1.0 - std::cos(phi)));
        v[2] = ksl_vec3(0.0, std::cos(phi), -std::sin(phi));
      } else {
        v[0] = ksl_vec3(x, y, 0.0);
        v[2] = ksl_vec3(0.0, 1.0, 0.0);
      }
      ksl_vec3_t normal;
      ksl_cross_vv(&v[1], &v[2], &normal);
      ksl_vec3_scale(&normal, 1.0 / ksl_vec3_l2norm(&normal));
      shell_rest_normal_o_[ShellNode(i, j)] = normal;
      if(layered_ && !bicubic_) {
        v[1] = normal;
        v[2] = ksl_vec3(0.0, 0.0, 0.0);
        v[3] = ksl_vec3(0.0, 0.0, 0.0);
      }
      node_positions[ShellNode(i, j)] = v[0];
    }
  }

  /* the root: the node nearest the reference frame's origin */
  d_or_ = *reference->get_d_wrt_origin();
  double nearest = 1e300;
  for(unsigned int i = 0; i < nodes; i++) {
    ksl_vec3_t d;
    ksl_subtract_vv(&node_positions[i], &d_or_.t, &d);
    const double distance = ksl_vec3_l2norm(&d);
    if(distance < nearest) {
      nearest = distance;
      root_ = i;
    }
  }
  if(nearest > 1e-6 * extent) {
    std::stringstream ss;
    ss << "ANCF body '" << name << "': its reference frame '"
       << reference->get_name() << "' is " << nearest << " from the root node "
       << root_ << ", which carries it rigidly";
    SHIFT_DEBUG(ss.str());
  }

  /* the clamped edge's nodes */
  std::vector<bool>& clamped = *clamped_nodes;
  clamped.assign(nodes, false);
  for(unsigned int i = 0; i <= shell_nx_; i++) {
    for(unsigned int j = 0; j < shell_ring_; j++) {
      if(((clamped_edge_ == "x0" || clamped_edge_ == "x") && i == 0) ||
         ((clamped_edge_ == "x1" || clamped_edge_ == "x") &&
          i == shell_nx_) ||
         (clamped_edge_ == "y0" && j == 0) ||
         (clamped_edge_ == "y1" && j == shell_ny_)) {
        clamped[ShellNode(i, j)] = true;
      }
    }
  }
  if(!clamped_edge_.empty() && !clamped[root_]) {
    fail("its root node " + std::to_string(root_) +
         " (the node nearest the reference frame) is not on the clamped edge " +
         clamped_edge_);
  }
}

void shift::core::body::Ancf::BuildShell(Frame* reference,
                                         const std::vector<FrameUse>& uses) {
  const std::string& name = get_name();
  auto fail = [&](const std::string& message) {
    throw shift::core::Exception("ANCF body '" + name + "': " + message);
  };
  if(auto value = Find("poisson_ratio");
     !value || !value->is_loaded_from_file()) {
    fail("the shell needs a poisson_ratio");
  }
  if(!(thickness_ > 0.0)) {
    fail("the shell needs a positive thickness");
  }
  std::vector<ksl_vec3_t> node_positions;
  std::vector<bool> clamped;
  BuildShellGrid(reference, &node_positions, &clamped);
  const unsigned int nodes = (unsigned int)node_positions.size();
  const double nu = poisson_ratio_;
  membrane_ = youngs_modulus_ * thickness_ / (1.0 - nu * nu);
  bending_ = youngs_modulus_ * thickness_ * thickness_ * thickness_ /
             (12.0 * (1.0 - nu * nu));

  /* the undeformed nodes in r, and the elastic coordinates: all twelve of
  every node but the clamped and the root; of the root, r_xy, and unless
  clamped_root the stretch of r_x along its direction and r_y in the
  undeformed tangent plane. They are lengths, the slopes' changes times the
  elements' sides (h_x r_x, h_y r_y, h_x h_y r_xy), so that the elastic
  mass matrix is well scaled */
  const double scale[4] = {1.0, 1.0 / shell_hx_, 1.0 / shell_hy_,
                           1.0 / (shell_hx_ * shell_hy_)};
  shell_rest_r_.assign(nodes, {});
  node_entries_.assign(nodes, {});
  unsigned int n = 0;
  for(unsigned int i = 0; i < nodes; i++) {
    ksl_product_dinvv(&d_or_, &shell_rest_o_[i][0], &shell_rest_r_[i][0]);
    for(int kind = 1; kind < 4; kind++) {
      ksl_product_drinvv(&d_or_.R, &shell_rest_o_[i][size_t(kind)],
                         &shell_rest_r_[i][size_t(kind)]);
    }
    if(clamped[i]) {
      continue;
    }
    if(i == root_) {
      if(!clamped_root_) {
        const ksl_vec3_t& a = shell_rest_r_[i][1];
        const ksl_vec3_t& b = shell_rest_r_[i][2];
        ksl_vec3_t u, normal, v;
        ksl_product_av(1.0 / ksl_vec3_l2norm(&a), &a, &u);
        ksl_cross_vv(&a, &b, &normal);
        ksl_cross_vv(&normal, &u, &v);
        ksl_vec3_scale(&v, 1.0 / ksl_vec3_l2norm(&v));
        for(int c = 0; c < 3; c++) {
          node_entries_[i].push_back({3 + c, n, scale[1] * u.at[c]});
        }
        n++;
        for(const ksl_vec3_t* direction : {&u, &v}) {
          for(int c = 0; c < 3; c++) {
            node_entries_[i].push_back({6 + c, n, scale[2] * direction->at[c]});
          }
          n++;
        }
      }
      for(int c = 0; c < 3; c++) {
        node_entries_[i].push_back({9 + c, n + (unsigned int)c, scale[3]});
      }
      n += 3;
      continue;
    }
    for(int c = 0; c < 12; c++) {
      node_entries_[i].push_back({c, n + (unsigned int)c, scale[c / 3]});
    }
    n += 12;
  }

  /* the undeformed metric, its inverse, the curvatures and the area at the
  Gauss points of the elastic forces */
  const unsigned int elements = shell_nx_ * shell_ny_;
  const std::vector<double> zero(n, 0.0);
  shell_rest_.assign(size_t(elements) * kGauss * kGauss, ShellRest{});
  for(unsigned int k = 0; k < elements; k++) {
    ksl_vec3_t e[16];
    ShellElementCoordinates(k, zero.data(), nullptr, e, nullptr);
    for(int gx = 0; gx < kGauss; gx++) {
      for(int gy = 0; gy < kGauss; gy++) {
        ShellRest& rest = shell_rest_[size_t(k) * kGauss * kGauss +
                                      size_t(gx * kGauss + gy)];
        ShellWeights w;
        ShellWeightsAt(kGaussXi[gx], kGaussXi[gy], &w);
        const ksl_vec3_t a1 = Combine16(w.x, e), a2 = Combine16(w.y, e);
        const ksl_vec3_t r11 = Combine16(w.xx, e), r22 = Combine16(w.yy, e),
                         r12 = Combine16(w.xy, e);
        ksl_vec3_t c, normal;
        ksl_cross_vv(&a1, &a2, &c);
        rest.area = ksl_vec3_l2norm(&c);
        ksl_product_av(1.0 / rest.area, &c, &normal);
        rest.a[0] = ksl_dot_vv(&a1, &a1);
        rest.a[1] = ksl_dot_vv(&a2, &a2);
        rest.a[2] = ksl_dot_vv(&a1, &a2);
        const double det = rest.a[0] * rest.a[1] - rest.a[2] * rest.a[2];
        rest.a_inverse[0] = rest.a[1] / det;
        rest.a_inverse[1] = rest.a[0] / det;
        rest.a_inverse[2] = -rest.a[2] / det;
        rest.b[0] = ksl_dot_vv(&normal, &r11);
        rest.b[1] = ksl_dot_vv(&normal, &r22);
        rest.b[2] = ksl_dot_vv(&normal, &r12);
      }
    }
  }

  /* the points: four by four Gauss points per element, their shapes in the
  origin's coordinates; the rotary inertia of the thickness about the axes
  in the surface, fixed in r */
  const size_t point_count = size_t(elements) * kMassPoints * kMassPoints;
  std::vector<ksl_vec3_t> positions(point_count);
  std::vector<double> masses(point_count);
  std::vector<ksl_mat3x3_t> rotary(point_count);
  std::vector<std::vector<ShapeEntry>> shapes(point_count);
  ksl_vec3_t axis_o[3];
  for(int c = 0; c < 3; c++) {
    ksl_vec3_t unit = ksl_vec3(0.0, 0.0, 0.0);
    unit.at[c] = 1.0;
    ksl_product_drv(&d_or_.R, &unit, &axis_o[c]);
  }
  double total_mass = 0.0;
  for(unsigned int k = 0; k < elements; k++) {
    unsigned int corner[4];
    ShellCorners(k, corner);
    ksl_vec3_t e[16];
    for(int c = 0; c < 4; c++) {
      for(int kind = 0; kind < 4; kind++) {
        e[4 * c + kind] = shell_rest_o_[corner[c]][size_t(kind)];
      }
    }
    for(int gx = 0; gx < kMassPoints; gx++) {
      for(int gy = 0; gy < kMassPoints; gy++) {
        const size_t p =
          (size_t(k) * kMassPoints + size_t(gx)) * kMassPoints + size_t(gy);
        ShellWeights w;
        ShellWeightsAt(kMassXi[gx], kMassXi[gy], &w);
        positions[p] = Combine16(w.v, e);
        const ksl_vec3_t a1 = Combine16(w.x, e), a2 = Combine16(w.y, e);
        ksl_vec3_t c, normal;
        ksl_cross_vv(&a1, &a2, &c);
        const double area = ksl_vec3_l2norm(&c) * kMassWeight[gx] *
                            kMassWeight[gy] * shell_hx_ * shell_hy_;
        ksl_product_av(1.0 / ksl_vec3_l2norm(&c), &c, &normal);
        masses[p] = density_ * thickness_ * area;
        total_mass += masses[p];
        const double moment =
          density_ * thickness_ * thickness_ * thickness_ / 12.0 * area;
        for(int col = 0; col < 3; col++) {
          for(int row = 0; row < 3; row++) {
            rotary[p].at[col][row] =
              moment * ((row == col ? 1.0 : 0.0) -
                        normal.at[row] * normal.at[col]);
          }
        }
        for(int corner_index = 0; corner_index < 4; corner_index++) {
          for(const Entry& entry : node_entries_[corner[corner_index]]) {
            const double weight = w.v[4 * corner_index + entry.component / 3];
            AddShape(&shapes[p], entry.j, weight * entry.coefficient,
                     axis_o[entry.component % 3]);
          }
        }
      }
    }
  }

  /* the stiffness at rest, and the damping from the lowest frequency */
  SparseSymmetric stiffness = ShellRestStiffness(n);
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
      fail("a prismatic joint cannot slide along a shell (" + use.user + ")");
    }
  }
  TieNodes(reference, uses, node_positions, "the shell");
  n_elastic_ = n;

  /* the node frames turn with their nodes' axes */
  node_rest_axes_t_.assign(get_node_count(), ksl_mat3x3_t{});
  for(unsigned int k = 0; k < get_node_count(); k++) {
    const std::array<ksl_vec3_t, 4>& v = shell_rest_r_[node_points_[k]];
    ksl_vec3_t e1, e2, e3;
    ksl_product_av(1.0 / ksl_vec3_l2norm(&v[1]), &v[1], &e1);
    ksl_cross_vv(&v[1], &v[2], &e3);
    ksl_vec3_scale(&e3, 1.0 / ksl_vec3_l2norm(&e3));
    ksl_cross_vv(&e3, &e1, &e2);
    const ksl_vec3_t* axes[3] = {&e1, &e2, &e3};
    for(int c = 0; c < 3; c++) {
      for(int row = 0; row < 3; row++) {
        node_rest_axes_t_[k].at[row][c] = axes[c]->at[row];
      }
    }
  }

  std::stringstream ss;
  ss << "ANCF body '" << name << "': " << shell_nx_ << " x " << shell_ny_
     << " shell elements of " << shell_hx_ << " x " << shell_hy_
     << (closed_ ? ", closed around its cylinder" : "") << ", root node "
     << root_ << ", " << n << " elastic coordinates, mass " << total_mass;
  SHIFT_DEBUG(ss.str());
}

void shift::core::body::Ancf::EvaluateShellNode(unsigned int k,
                                                const double* eta,
                                                const double* eta_dot,
                                                ksl_SE3_t* d_rk,
                                                ksl_screw_t* h_k,
                                                ksl_screw_t* gamma_k) const {
  const size_t n = get_elastic_count();
  const unsigned int i = node_points_[k];
  ksl_vec3_t v[4];
  ShellNodeState(i, eta, v);
  const ksl_vec3_t &p = v[0], &a = v[1], &b = v[2];
  const double la = ksl_vec3_l2norm(&a);
  ksl_vec3_t c, e1, e2, e3;
  ksl_cross_vv(&a, &b, &c);
  const double lc = ksl_vec3_l2norm(&c);
  if(!(lc > 1e-9 * la * ksl_vec3_l2norm(&b))) {
    throw shift::core::Exception("ANCF body '" + get_name() + "': node " +
                                 std::to_string(i) +
                                 " of the shell has folded its slopes onto "
                                 "each other");
  }
  ksl_product_av(1.0 / la, &a, &e1);
  ksl_product_av(1.0 / lc, &c, &e3);
  ksl_cross_vv(&e3, &e1, &e2);

  /* the frame turned with the node's axes: R = A A_0^T */
  ksl_mat3x3_t A, R;
  const ksl_vec3_t* axes[3] = {&e1, &e2, &e3};
  for(int col = 0; col < 3; col++) {
    for(int row = 0; row < 3; row++) {
      A.at[col][row] = axes[col]->at[row];
    }
  }
  ksl_product_drdr(&A, &node_rest_axes_t_[k], &R);
  const ksl_SE3_t* D_0 = node_frames_[k]->get_d_wrt_reference();
  ksl_vec3_t offset, offset_turned;
  ksl_subtract_vv(&D_0->t, &shell_rest_r_[i][0], &offset);
  ksl_product_drv(&R, &offset, &offset_turned);
  ksl_product_drdr(&R, &D_0->R, &d_rk->R);
  ksl_add_vv(&p, &offset_turned, &d_rk->t);

  /* the angular velocity of the axes for the slopes' rates: -(c_dot . e_2 /
  |c|) e_1 - (a_dot . e_3 / |a|) e_2 + (a_dot . e_2 / |a|) e_3 */
  auto rate = [&](const ksl_vec3_t& a_dot, const ksl_vec3_t& b_dot) {
    ksl_vec3_t c_dot, temp;
    ksl_cross_vv(&a_dot, &b, &c_dot);
    ksl_cross_vv(&a, &b_dot, &temp);
    ksl_axpy_vv(1.0, &temp, &c_dot);
    ksl_vec3_t omega;
    ksl_product_av(-ksl_dot_vv(&c_dot, &e2) / lc, &e1, &omega);
    ksl_axpy_vv(-ksl_dot_vv(&a_dot, &e3) / la, &e2, &omega);
    ksl_axpy_vv(ksl_dot_vv(&a_dot, &e2) / la, &e3, &omega);
    return omega;
  };
  const ksl_vec3_t none = ksl_vec3(0.0, 0.0, 0.0);
  if(h_k) {
    for(size_t j = 0; j < n; j++) {
      h_k[j] = ksl_screw(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    }
    for(const Entry& entry : node_entries_[i]) {
      const int kind = entry.component / 3;
      ksl_vec3_t unit = ksl_vec3(0.0, 0.0, 0.0);
      unit.at[entry.component % 3] = entry.coefficient;
      if(kind == 0) {
        ksl_axpy_vv(1.0, &unit, &h_k[entry.j].lin);
        continue;
      }
      if(kind >= 3) {
        continue;
      }
      const ksl_vec3_t W = kind == 1 ? rate(unit, none) : rate(none, unit);
      ksl_vec3_t moment;
      ksl_cross_vv(&p, &W, &moment);
      ksl_axpy_vv(1.0, &moment, &h_k[entry.j].lin);
      ksl_axpy_vv(1.0, &W, &h_k[entry.j].ang);
    }
  }
  /* sum_j h_dot_j eta_dot_j = {p_dot x omega + p x alpha; alpha}, alpha the
  part of the angular acceleration quadratic in the rates */
  if(gamma_k) {
    ksl_vec3_t dot[5] = {none, none, none, none, none};
    for(const Entry& entry : node_entries_[i]) {
      dot[entry.component / 3].at[entry.component % 3] +=
        entry.coefficient * eta_dot[entry.j];
    }
    const ksl_vec3_t &p_dot = dot[0], &a_dot = dot[1], &b_dot = dot[2];
    ksl_vec3_t c_dot, c_ddot, temp;
    ksl_cross_vv(&a_dot, &b, &c_dot);
    ksl_cross_vv(&a, &b_dot, &temp);
    ksl_axpy_vv(1.0, &temp, &c_dot);
    ksl_cross_vv(&a_dot, &b_dot, &c_ddot);
    ksl_vec3_scale(&c_ddot, 2.0);
    const double f1 = ksl_dot_vv(&c_dot, &e2) / lc;
    const double f2 = ksl_dot_vv(&a_dot, &e3) / la;
    const double f3 = ksl_dot_vv(&a_dot, &e2) / la;
    const ksl_vec3_t omega = rate(a_dot, b_dot);
    ksl_vec3_t e1_dot, e2_dot, e3_dot;
    ksl_cross_vv(&omega, &e1, &e1_dot);
    ksl_cross_vv(&omega, &e2, &e2_dot);
    ksl_cross_vv(&omega, &e3, &e3_dot);
    const double lc_dot = ksl_dot_vv(&e3, &c_dot);
    const double la_dot = ksl_dot_vv(&e1, &a_dot);
    const double f1_dot =
      (ksl_dot_vv(&c_ddot, &e2) + ksl_dot_vv(&c_dot, &e2_dot)) / lc -
      f1 * lc_dot / lc;
    const double f2_dot = ksl_dot_vv(&a_dot, &e3_dot) / la - f2 * la_dot / la;
    const double f3_dot = ksl_dot_vv(&a_dot, &e2_dot) / la - f3 * la_dot / la;
    ksl_vec3_t alpha;
    ksl_product_av(-f1_dot, &e1, &alpha);
    ksl_axpy_vv(-f1, &e1_dot, &alpha);
    ksl_axpy_vv(-f2_dot, &e2, &alpha);
    ksl_axpy_vv(-f2, &e2_dot, &alpha);
    ksl_axpy_vv(f3_dot, &e3, &alpha);
    ksl_axpy_vv(f3, &e3_dot, &alpha);
    ksl_cross_vv(&p_dot, &omega, &gamma_k->lin);
    ksl_cross_vv(&p, &alpha, &temp);
    ksl_axpy_vv(1.0, &temp, &gamma_k->lin);
    gamma_k->ang = alpha;
  }
}

void shift::core::body::Ancf::ShellPoint(unsigned int k, double xi,
                                         double zeta, const double* eta,
                                         ksl_vec3_t* r,
                                         ksl_vec3_t* normal) const {
  if(bicubic_) {
    /* the bicubic mid-surface and the bilinear director */
    ksl_vec3_t e[16];
    ShellElementCoordinates(k, eta, nullptr, e, nullptr);
    ShellWeights w;
    ShellWeightsAt(xi, zeta, &w);
    const ksl_vec3_t position = Combine16(w.v, e);
    unsigned int corner[4];
    ShellCorners(k, corner);
    const double s[4] = {(1.0 - xi) * (1.0 - zeta), xi * (1.0 - zeta),
                         (1.0 - xi) * zeta, xi * zeta};
    ksl_vec3_t director = ksl_vec3(0.0, 0.0, 0.0);
    for(int c = 0; c < 4; c++) {
      const ksl_vec3_t d = ShellNodeDirector(corner[c], eta);
      ksl_axpy_vv(s[c], &d, &director);
    }
    ksl_product_dv(&d_or_, &position, r);
    ksl_product_drv(&d_or_.R, &director, normal);
    return;
  }
  if(layered_) {
    /* the bilinear mid-surface and its interpolated r_z */
    unsigned int corner[4];
    ShellCorners(k, corner);
    const double s[4] = {(1.0 - xi) * (1.0 - zeta), xi * (1.0 - zeta),
                         (1.0 - xi) * zeta, xi * zeta};
    ksl_vec3_t position = ksl_vec3(0.0, 0.0, 0.0),
               director = ksl_vec3(0.0, 0.0, 0.0);
    for(int c = 0; c < 4; c++) {
      ksl_vec3_t v[4];
      ShellNodeState(corner[c], eta, v);
      ksl_axpy_vv(s[c], &v[0], &position);
      ksl_axpy_vv(s[c], &v[1], &director);
    }
    ksl_product_dv(&d_or_, &position, r);
    ksl_product_drv(&d_or_.R, &director, normal);
    return;
  }
  ksl_vec3_t e[16];
  ShellElementCoordinates(k, eta, nullptr, e, nullptr);
  ShellWeights w;
  ShellWeightsAt(xi, zeta, &w);
  const ksl_vec3_t position = Combine16(w.v, e);
  const ksl_vec3_t a1 = Combine16(w.x, e), a2 = Combine16(w.y, e);
  ksl_vec3_t c;
  ksl_cross_vv(&a1, &a2, &c);
  ksl_vec3_scale(&c, 1.0 / ksl_vec3_l2norm(&c));
  ksl_product_dv(&d_or_, &position, r);
  ksl_product_drv(&d_or_.R, &c, normal);
}

void shift::core::body::Ancf::ShellStrainsAt(unsigned int k, double xi,
                                             double zeta, const double* eta,
                                             double membrane[3],
                                             double bending[3]) const {
  if(layered_) {
    throw shift::core::Exception("ANCF body '" + get_name() +
                                 "': the layered shell has no membrane "
                                 "strains and curvatures of the thin shell");
  }
  ksl_vec3_t e[16], e_0[16];
  const std::vector<double> zero(get_elastic_count(), 0.0);
  ShellElementCoordinates(k, eta, nullptr, e, nullptr);
  ShellElementCoordinates(k, zero.data(), nullptr, e_0, nullptr);
  ShellWeights w;
  ShellWeightsAt(xi, zeta, &w);
  auto measure = [&](const ksl_vec3_t coefficients[16], double metric[3],
                     double curvature[3]) {
    const ksl_vec3_t a1 = Combine16(w.x, coefficients),
                     a2 = Combine16(w.y, coefficients);
    const ksl_vec3_t r11 = Combine16(w.xx, coefficients),
                     r22 = Combine16(w.yy, coefficients),
                     r12 = Combine16(w.xy, coefficients);
    ksl_vec3_t c;
    ksl_cross_vv(&a1, &a2, &c);
    ksl_vec3_scale(&c, 1.0 / ksl_vec3_l2norm(&c));
    metric[0] = ksl_dot_vv(&a1, &a1);
    metric[1] = ksl_dot_vv(&a2, &a2);
    metric[2] = ksl_dot_vv(&a1, &a2);
    curvature[0] = ksl_dot_vv(&c, &r11);
    curvature[1] = ksl_dot_vv(&c, &r22);
    curvature[2] = ksl_dot_vv(&c, &r12);
  };
  double a[3], b[3], a_0[3], b_0[3];
  measure(e, a, b);
  measure(e_0, a_0, b_0);
  for(int m = 0; m < 3; m++) {
    membrane[m] = 0.5 * (a[m] - a_0[m]);
    bending[m] = b[m] - b_0[m];
  }
}

} // namespace body
} // namespace core
} // namespace shift
