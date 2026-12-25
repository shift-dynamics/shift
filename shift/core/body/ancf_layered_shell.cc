/* body::Ancf's layered shell: a grid of bilinear shear-deformable elements
with r and r_z at each node, orthotropic layers, EAS and ANS (see "The
layered shell" in ancf.h) */

#include <algorithm>
#include <cmath>
#include <sstream>

#include "ksl/linalg.h"
#include "ksl/matrix.h"

#include "shift/core/body/ancf.h"
#include "shift/core/exception.h"
#include "shift/core/frame.h"
#include "shift/core/log.h"

namespace shift {
namespace core {
namespace body {

/* the in-plane Gauss points of the elastic forces and the mass, +-1/sqrt(3)
on [-1, 1], and the two through each layer */
static const double kLayeredGauss = 0.57735026918962576;

/* the bilinear weights of the corners (corner c at xi = -1 or +1 by c & 1,
eta by c >> 1) and their derivatives in xi and eta */
static void LayeredBilinear(double xi, double eta, double s[4],
                            double s_xi[4], double s_eta[4]) {
  for(int c = 0; c < 4; c++) {
    const double x = (c & 1) ? 1.0 : -1.0, y = (c >> 1) ? 1.0 : -1.0;
    s[c] = 0.25 * (1.0 + x * xi) * (1.0 + y * eta);
    if(s_xi) {
      s_xi[c] = 0.25 * x * (1.0 + y * eta);
      s_eta[c] = 0.25 * y * (1.0 + x * xi);
    }
  }
}

/* the transformation of the natural strains (xx, yy, xy, zz, xz, yz; shear
engineering) to the layer's axes (11, 22, 12, 33, 13, 23), from the
components b of the layer's axes on the contravariant base vectors: b[3 a +
i] = A_i . G^a (Yamashita et al. 2015) */
static void LayeredStrainTransform(const double b[9], double T[36]) {
  /* the natural strain pairs (a, b), and whether the strain is
  engineering (a != b) */
  const int pair[6][2] = {{0, 0}, {1, 1}, {0, 1}, {2, 2}, {0, 2}, {1, 2}};
  for(int row = 0; row < 6; row++) {
    const int i = pair[row][0], j = pair[row][1];
    const double factor = i == j ? 1.0 : 2.0;
    for(int col = 0; col < 6; col++) {
      const int a = pair[col][0], c = pair[col][1];
      /* eps_ij = sum_ab E_ab (A_i . G^a)(A_j . G^b), with E_ab = eps~ (a
      == b) or eps~ / 2 (a != b) counted twice */
      double value = b[3 * a + i] * b[3 * c + j];
      if(a != c) {
        value = 0.5 * (b[3 * a + i] * b[3 * c + j] + b[3 * c + i] * b[3 * a + j]);
      }
      T[6 * row + col] = factor * value;
    }
  }
}

/* the elasticity of an orthotropic material in its axes (11, 22, 12, 33, 13,
23, shear engineering); false where it is not positive definite */
static bool LayeredElasticity(const double e[3], const double nu[3],
                              const double g[3], double C[36]) {
  const double nu12 = nu[0], nu13 = nu[1], nu23 = nu[2];
  const double delta = 1.0 - nu12 * nu12 * e[1] / e[0] -
                       nu13 * nu13 * e[2] / e[0] -
                       nu23 * nu23 * e[2] / e[1] -
                       2.0 * nu12 * nu13 * nu23 * e[2] / e[0];
  for(int m = 0; m < 36; m++) {
    C[m] = 0.0;
  }
  if(!(delta > 0.0) || !(e[0] > 0.0) || !(e[1] > 0.0) || !(e[2] > 0.0) ||
     !(g[0] > 0.0) || !(g[1] > 0.0) || !(g[2] > 0.0)) {
    return false;
  }
  C[0 * 6 + 0] = e[0] * (1.0 - nu23 * nu23 * e[2] / e[1]) / delta;
  C[1 * 6 + 1] = e[1] * (1.0 - nu13 * nu13 * e[2] / e[0]) / delta;
  C[3 * 6 + 3] = e[2] * (1.0 - nu12 * nu12 * e[1] / e[0]) / delta;
  C[0 * 6 + 1] = C[1 * 6 + 0] =
    e[1] * (nu12 + nu13 * nu23 * e[2] / e[1]) / delta;
  C[0 * 6 + 3] = C[3 * 6 + 0] = e[2] * (nu13 + nu12 * nu23) / delta;
  C[1 * 6 + 3] = C[3 * 6 + 1] =
    e[2] * (nu23 + nu12 * nu13 * e[1] / e[0]) / delta;
  C[2 * 6 + 2] = g[0];
  C[4 * 6 + 4] = g[1];
  C[5 * 6 + 5] = g[2];
  double factor[36];
  for(int m = 0; m < 36; m++) {
    factor[m] = C[m];
  }
  return ksl_linalg_cholesky_rmo(factor, 6) == 0;
}

/* the unit axes of a layer: 1 at angle about the normal from r_x, 2 across it
in the surface, 3 the normal of r_x and r_y */
static void LayeredAxes(const ksl_vec3_t& r_x, const ksl_vec3_t& r_y,
                        double angle, ksl_vec3_t axes[3]) {
  ksl_vec3_t a1, a2, a3, c;
  ksl_product_av(1.0 / ksl_vec3_l2norm(&r_x), &r_x, &a1);
  ksl_cross_vv(&r_x, &r_y, &c);
  ksl_product_av(1.0 / ksl_vec3_l2norm(&c), &c, &a3);
  ksl_cross_vv(&a3, &a1, &a2);
  const double cs = std::cos(angle), sn = std::sin(angle);
  ksl_product_av(cs, &a1, &axes[0]);
  ksl_axpy_vv(sn, &a2, &axes[0]);
  ksl_product_av(-sn, &a1, &axes[1]);
  ksl_axpy_vv(cs, &a2, &axes[1]);
  axes[2] = a3;
}

/* a layer of the bicubic shell, from its elasticity E (11, 22, 12, 33, 13,
23): the plane stress Q = C_pp - C_p3 C_3p / C_33 (p 11, 22, 12), the
transverse shear moduli G (13, 23), and, returned, the transverse Young's
modulus 1 / (C^-1)_33 for the stretch */
static double LayeredPlaneStress(const double E[36], double Q[9],
                                 double G[4]) {
  const int in_plane[3] = {0, 1, 2}, shear[2] = {4, 5};
  for(int i = 0; i < 3; i++) {
    for(int j = 0; j < 3; j++) {
      Q[3 * i + j] = E[6 * in_plane[i] + in_plane[j]] -
                     E[6 * in_plane[i] + 3] * E[6 * 3 + in_plane[j]] /
                       E[6 * 3 + 3];
    }
  }
  for(int i = 0; i < 2; i++) {
    for(int j = 0; j < 2; j++) {
      G[2 * i + j] = E[6 * shear[i] + shear[j]];
    }
  }
  double factor[36], unit[6] = {0.0, 0.0, 0.0, 1.0, 0.0, 0.0}, column[6];
  for(int m = 0; m < 36; m++) {
    factor[m] = E[m];
  }
  ksl_linalg_cholesky_rmo(factor, 6);
  ksl_linalg_cholesky_solve_rmo(factor, unit, column, 6);
  return 1.0 / column[3];
}

/* the components of the layer's axes, turned by angle about the normal from
the unit x of the surface, on the contravariant base vectors of the rest
gradients r_x, r_y, r_z; returns det [r_x r_y r_z] */
static double LayeredBeta(const ksl_vec3_t& r_x, const ksl_vec3_t& r_y,
                          const ksl_vec3_t& r_z, double angle, double b[9]) {
  ksl_vec3_t axes[3];
  LayeredAxes(r_x, r_y, angle, axes);
  ksl_vec3_t yz, zx, xy;
  ksl_cross_vv(&r_y, &r_z, &yz);
  ksl_cross_vv(&r_z, &r_x, &zx);
  ksl_cross_vv(&r_x, &r_y, &xy);
  const double det = ksl_dot_vv(&r_x, &yz);
  const ksl_vec3_t* contravariant[3] = {&yz, &zx, &xy};
  for(int a = 0; a < 3; a++) {
    for(int i = 0; i < 3; i++) {
      b[3 * a + i] = ksl_dot_vv(&axes[i], contravariant[a]) / det;
    }
  }
  return det;
}

void shift::core::body::Ancf::LayeredElementCoordinates(
  unsigned int k, const double* eta, const double* eta_dot, ksl_vec3_t e[8],
  ksl_vec3_t e_dot[8]) const {
  unsigned int corner[4];
  ShellCorners(k, corner);
  for(int c = 0; c < 4; c++) {
    ksl_vec3_t v[4];
    ShellNodeState(corner[c], eta, v);
    e[2 * c] = v[0];
    e[2 * c + 1] = v[1];
    if(!e_dot) {
      continue;
    }
    e_dot[2 * c] = ksl_vec3(0.0, 0.0, 0.0);
    e_dot[2 * c + 1] = ksl_vec3(0.0, 0.0, 0.0);
    for(const Entry& entry : node_entries_[corner[c]]) {
      e_dot[2 * c + entry.component / 3].at[entry.component % 3] +=
        entry.coefficient * eta_dot[entry.j];
    }
  }
}

void shift::core::body::Ancf::LayeredTying(unsigned int k,
                                           const ksl_vec3_t e[8],
                                           double tying[8],
                                           double gradient[8][24]) const {
  const std::array<double, 8>& rest = layered_tying_rest_[k];
  for(int t = 0; t < 8; t++) {
    for(int m = 0; m < 24; m++) {
      gradient[t][m] = 0.0;
    }
  }
  /* r_z . r_z / 2 at the corners */
  for(int c = 0; c < 4; c++) {
    tying[c] = 0.5 * ksl_dot_vv(&e[2 * c + 1], &e[2 * c + 1]) - rest[size_t(c)];
    for(int axis = 0; axis < 3; axis++) {
      gradient[c][3 * (2 * c + 1) + axis] = e[2 * c + 1].at[axis];
    }
  }
  /* r_x . r_z at (0, -1) and (0, 1), r_y . r_z at (-1, 0) and (1, 0), on
  the mid-surface */
  const double points[4][2] = {{0.0, -1.0}, {0.0, 1.0}, {-1.0, 0.0}, {1.0, 0.0}};
  for(int t = 0; t < 4; t++) {
    double s[4], s_xi[4], s_eta[4];
    LayeredBilinear(points[t][0], points[t][1], s, s_xi, s_eta);
    double w[4];
    for(int c = 0; c < 4; c++) {
      w[c] = t < 2 ? 2.0 / shell_hx_ * s_xi[c] : 2.0 / shell_hy_ * s_eta[c];
    }
    ksl_vec3_t tangent = ksl_vec3(0.0, 0.0, 0.0),
               director = ksl_vec3(0.0, 0.0, 0.0);
    for(int c = 0; c < 4; c++) {
      ksl_axpy_vv(w[c], &e[2 * c], &tangent);
      ksl_axpy_vv(s[c], &e[2 * c + 1], &director);
    }
    tying[4 + t] = ksl_dot_vv(&tangent, &director) - rest[size_t(4 + t)];
    for(int c = 0; c < 4; c++) {
      for(int axis = 0; axis < 3; axis++) {
        gradient[4 + t][3 * (2 * c) + axis] = w[c] * director.at[axis];
        gradient[4 + t][3 * (2 * c + 1) + axis] = s[c] * tangent.at[axis];
      }
    }
  }
}

void shift::core::body::Ancf::LayeredStrains(
  unsigned int k, unsigned int l, unsigned int g, const ksl_vec3_t e[8],
  const double tying[8], const double tying_gradient[8][24],
  double strain[6], double gradient[144]) const {
  const LayeredLayer& layer = LayeredLayerOf(k, l);
  const double xi = (g & 1) ? kLayeredGauss : -kLayeredGauss;
  const double eta = (g & 2) ? kLayeredGauss : -kLayeredGauss;
  const double half = 0.5 * (layer.z1 - layer.z0);
  const double z = 0.5 * (layer.z0 + layer.z1) +
                   ((g & 4) ? kLayeredGauss : -kLayeredGauss) * half;
  double s[4], s_xi[4], s_eta[4];
  LayeredBilinear(xi, eta, s, s_xi, s_eta);
  double wx[8], wy[8];
  for(int c = 0; c < 4; c++) {
    wx[2 * c] = 2.0 / shell_hx_ * s_xi[c];
    wy[2 * c] = 2.0 / shell_hy_ * s_eta[c];
    wx[2 * c + 1] = z * wx[2 * c];
    wy[2 * c + 1] = z * wy[2 * c];
  }
  ksl_vec3_t r_x = ksl_vec3(0.0, 0.0, 0.0), r_y = ksl_vec3(0.0, 0.0, 0.0);
  for(int m = 0; m < 8; m++) {
    ksl_axpy_vv(wx[m], &e[m], &r_x);
    ksl_axpy_vv(wy[m], &e[m], &r_y);
  }
  const LayeredPoint& point =
    layered_points_[(layered_element_pairs_[k] + l) * 8 + g];
  strain[0] = 0.5 * (ksl_dot_vv(&r_x, &r_x) - point.rest[0]);
  strain[1] = 0.5 * (ksl_dot_vv(&r_y, &r_y) - point.rest[1]);
  strain[2] = ksl_dot_vv(&r_x, &r_y) - point.rest[2];
  /* the assumed natural strains: zz bilinear from the corners, xz linear
  in eta, yz linear in xi */
  const double tz[2] = {0.5 * (1.0 - eta), 0.5 * (1.0 + eta)};
  const double ty[2] = {0.5 * (1.0 - xi), 0.5 * (1.0 + xi)};
  strain[3] = s[0] * tying[0] + s[1] * tying[1] + s[2] * tying[2] +
              s[3] * tying[3];
  strain[4] = tz[0] * tying[4] + tz[1] * tying[5];
  strain[5] = ty[0] * tying[6] + ty[1] * tying[7];
  for(int m = 0; m < 8; m++) {
    for(int axis = 0; axis < 3; axis++) {
      const int col = 3 * m + axis;
      gradient[0 * 24 + col] = wx[m] * r_x.at[axis];
      gradient[1 * 24 + col] = wy[m] * r_y.at[axis];
      gradient[2 * 24 + col] = wx[m] * r_y.at[axis] + wy[m] * r_x.at[axis];
      gradient[3 * 24 + col] =
        s[0] * tying_gradient[0][col] + s[1] * tying_gradient[1][col] +
        s[2] * tying_gradient[2][col] + s[3] * tying_gradient[3][col];
      gradient[4 * 24 + col] =
        tz[0] * tying_gradient[4][col] + tz[1] * tying_gradient[5][col];
      gradient[5 * 24 + col] =
        ty[0] * tying_gradient[6][col] + ty[1] * tying_gradient[7][col];
    }
  }
}

double shift::core::body::Ancf::LayeredElementForces(unsigned int k,
                                                     const double* eta,
                                                     const double* eta_dot,
                                                     double* bias_e) const {
  ksl_vec3_t e[8], e_dot[8];
  const bool damped = bias_e && eta_dot && beta_ > 0.0;
  LayeredElementCoordinates(k, eta, damped ? eta_dot : nullptr, e,
                            damped ? e_dot : nullptr);
  double tying[8], tying_gradient[8][24];
  LayeredTying(k, e, tying, tying_gradient);
  double q[24] = {};
  double energy = 0.0;
  for(unsigned int l = 0; l < LayeredLayerCount(k); l++) {
    const LayeredLayer& layer = LayeredLayerOf(k, l);
    const size_t pair = layered_element_pairs_[k] + l;
    double gradient[8][144], strain[8][6], total[8][6];
    double h_elastic[5] = {}, h[5] = {};
    for(unsigned int g = 0; g < 8; g++) {
      const LayeredPoint& point = layered_points_[pair * 8 + g];
      double natural[6];
      LayeredStrains(k, l, g, e, tying, tying_gradient, natural, gradient[g]);
      double natural_dot[6] = {};
      if(damped) {
        for(int row = 0; row < 6; row++) {
          for(int col = 0; col < 24; col++) {
            natural_dot[row] +=
              gradient[g][24 * row + col] * e_dot[col / 3].at[col % 3];
          }
        }
      }
      for(int row = 0; row < 6; row++) {
        strain[g][row] = 0.0;
        double rate = 0.0;
        for(int col = 0; col < 6; col++) {
          strain[g][row] += point.T[6 * row + col] * natural[col];
          rate += point.T[6 * row + col] * natural_dot[col];
        }
        total[g][row] = strain[g][row] + beta_ * rate;
      }
      double stress[6], stress_total[6];
      for(int row = 0; row < 6; row++) {
        stress[row] = 0.0;
        stress_total[row] = 0.0;
        for(int col = 0; col < 6; col++) {
          stress[row] += layer.E[6 * row + col] * strain[g][col];
          stress_total[row] += layer.E[6 * row + col] * total[g][col];
        }
        energy += 0.5 * point.weight * strain[g][row] * stress[row];
      }
      for(int m = 0; m < 5; m++) {
        for(int row = 0; row < 6; row++) {
          h_elastic[m] += point.weight * point.G[5 * row + m] * stress[row];
          h[m] += point.weight * point.G[5 * row + m] * stress_total[row];
        }
      }
    }
    /* the EAS parameters minimize the energy, alpha = -K_alpha^-1 h, and
    take -h^T K_alpha^-1 h / 2 from it */
    const double* k_inverse = &layered_k_alpha_inverse_[pair * 25];
    double alpha[5] = {};
    for(int m = 0; m < 5; m++) {
      double alpha_elastic = 0.0;
      for(int p = 0; p < 5; p++) {
        alpha_elastic -= k_inverse[5 * m + p] * h_elastic[p];
        alpha[m] -= k_inverse[5 * m + p] * h[p];
      }
      energy += 0.5 * alpha_elastic * h_elastic[m];
    }
    if(!bias_e) {
      continue;
    }
    for(unsigned int g = 0; g < 8; g++) {
      const LayeredPoint& point = layered_points_[pair * 8 + g];
      double enhanced[6], stress[6], natural_stress[6];
      for(int row = 0; row < 6; row++) {
        enhanced[row] = total[g][row];
        for(int m = 0; m < 5; m++) {
          enhanced[row] += point.G[5 * row + m] * alpha[m];
        }
      }
      for(int row = 0; row < 6; row++) {
        stress[row] = 0.0;
        for(int col = 0; col < 6; col++) {
          stress[row] += layer.E[6 * row + col] * enhanced[col];
        }
      }
      for(int col = 0; col < 6; col++) {
        natural_stress[col] = 0.0;
        for(int row = 0; row < 6; row++) {
          natural_stress[col] += point.T[6 * row + col] * stress[row];
        }
        natural_stress[col] *= point.weight;
      }
      for(int col = 0; col < 24; col++) {
        for(int row = 0; row < 6; row++) {
          q[col] += gradient[g][24 * row + col] * natural_stress[row];
        }
      }
    }
  }
  if(bias_e) {
    unsigned int corner[4];
    ShellCorners(k, corner);
    for(int c = 0; c < 4; c++) {
      for(const Entry& entry : node_entries_[corner[c]]) {
        bias_e[entry.j] -=
          entry.coefficient *
          q[3 * (2 * c + entry.component / 3) + entry.component % 3];
      }
    }
  }
  return energy;
}

shift::core::SparseSymmetric
shift::core::body::Ancf::LayeredRestStiffness(unsigned int count) const {
  /* at rest the stresses vanish, so the Hessian of the condensed energy is
  sum B^T E B - L^T K_alpha^-1 L, B = T B~ the strains' gradients in the
  layer's axes and L = sum G^T E B */
  const size_t n = count;
  SparseSymmetric K = ElementPattern(count);
  const std::vector<double> zero(n, 0.0);
  for(unsigned int k = 0; k < shell_nx_ * shell_ny_; k++) {
    ksl_vec3_t e[8];
    LayeredElementCoordinates(k, zero.data(), nullptr, e, nullptr);
    double tying[8], tying_gradient[8][24];
    LayeredTying(k, e, tying, tying_gradient);
    std::vector<double> element(24 * 24, 0.0);
    for(unsigned int l = 0; l < LayeredLayerCount(k); l++) {
      const LayeredLayer& layer = LayeredLayerOf(k, l);
      const size_t pair = layered_element_pairs_[k] + l;
      std::vector<double> coupling(5 * 24, 0.0);
      for(unsigned int g = 0; g < 8; g++) {
        const LayeredPoint& point = layered_points_[pair * 8 + g];
        double natural[6], gradient[144], B[144], EB[144];
        LayeredStrains(k, l, g, e, tying, tying_gradient, natural, gradient);
        for(int row = 0; row < 6; row++) {
          for(int col = 0; col < 24; col++) {
            double value = 0.0;
            for(int m = 0; m < 6; m++) {
              value += point.T[6 * row + m] * gradient[24 * m + col];
            }
            B[24 * row + col] = value;
          }
        }
        for(int row = 0; row < 6; row++) {
          for(int col = 0; col < 24; col++) {
            double value = 0.0;
            for(int m = 0; m < 6; m++) {
              value += layer.E[6 * row + m] * B[24 * m + col];
            }
            EB[24 * row + col] = value;
          }
        }
        for(int a = 0; a < 24; a++) {
          for(int b = 0; b < 24; b++) {
            double value = 0.0;
            for(int m = 0; m < 6; m++) {
              value += B[24 * m + a] * EB[24 * m + b];
            }
            element[24 * a + b] += point.weight * value;
          }
        }
        for(int m = 0; m < 5; m++) {
          for(int col = 0; col < 24; col++) {
            double value = 0.0;
            for(int row = 0; row < 6; row++) {
              value += point.G[5 * row + m] * EB[24 * row + col];
            }
            coupling[24 * m + col] += point.weight * value;
          }
        }
      }
      const double* k_inverse = &layered_k_alpha_inverse_[pair * 25];
      for(int a = 0; a < 24; a++) {
        double x[5];
        for(int m = 0; m < 5; m++) {
          x[m] = 0.0;
          for(int p = 0; p < 5; p++) {
            x[m] += k_inverse[5 * m + p] * coupling[24 * p + a];
          }
        }
        for(int b = 0; b < 24; b++) {
          double value = 0.0;
          for(int m = 0; m < 5; m++) {
            value += x[m] * coupling[24 * m + b];
          }
          element[24 * a + b] -= value;
        }
      }
    }
    unsigned int corner[4];
    ShellCorners(k, corner);
    struct Dof {
      int column;
      const Entry* entry;
    };
    std::vector<Dof> dofs;
    for(int c = 0; c < 4; c++) {
      for(const Entry& entry : node_entries_[corner[c]]) {
        dofs.push_back(
          {3 * (2 * c + entry.component / 3) + entry.component % 3, &entry});
      }
    }
    for(const Dof& p : dofs) {
      for(const Dof& s : dofs) {
        K.Add(p.entry->j, s.entry->j,
              p.entry->coefficient * s.entry->coefficient *
                element[24 * p.column + s.column]);
      }
    }
  }
  return K;
}

double shift::core::body::Ancf::MakeLayers(
  const std::vector<std::unique_ptr<AncfLayer>>& sources,
  const std::string& owner, std::vector<LayeredLayer>* layers) const {
  auto fail = [&](const std::string& message) {
    throw shift::core::Exception("ANCF body '" + get_name() + "': " +
                                 message);
  };
  double total = 0.0;
  for(const auto& source : sources) {
    total += source->thickness;
  }
  double z = -0.5 * total;
  for(size_t l = 0; l < sources.size(); l++) {
    const AncfLayer& source = *sources[l];
    const std::string which = owner + "layer " + std::to_string(l);
    if(!(source.thickness > 0.0) || !(source.density > 0.0)) {
      fail(which + " needs a positive thickness and density");
    }
    if(source.youngs_moduli.size() != 3 || source.poisson_ratios.size() != 3 ||
       source.shear_moduli.size() != 3) {
      fail(which + " needs three youngs_moduli, poisson_ratios and "
                   "shear_moduli");
    }
    LayeredLayer layer;
    layer.z0 = z;
    z += source.thickness;
    layer.z1 = z;
    layer.density = source.density;
    layer.angle = source.angle;
    if(!LayeredElasticity(source.youngs_moduli.data(),
                          source.poisson_ratios.data(),
                          source.shear_moduli.data(), layer.E)) {
      fail(which + "'s moduli and Poisson's ratios are not a material "
                   "(its elasticity is not positive definite)");
    }
    layers->push_back(layer);
  }
  return total;
}

void shift::core::body::Ancf::BuildLayeredShell(
  Frame* reference, const std::vector<FrameUse>& uses) {
  const std::string& name = get_name();
  auto fail = [&](const std::string& message) {
    throw shift::core::Exception("ANCF body '" + name + "': " + message);
  };

  /* the layers, from the side opposite the normal: one stack, or one per
  region */
  layered_layers_.clear();
  const auto& layers = layers_.get_data();
  const auto& regions = regions_.get_data();
  std::vector<unsigned int> stack_begin;
  std::vector<double> stack_thickness;
  if(!layers.empty() && !regions.empty()) {
    fail("it has both layers and regions (each region has its layers)");
  }
  if(layers.empty() && regions.empty()) {
    if(auto value = Find("poisson_ratio");
       !value || !value->is_loaded_from_file()) {
      fail("the layered_shell needs a poisson_ratio, or layers");
    }
    if(!(thickness_ > 0.0)) {
      fail("the layered_shell needs a positive thickness, or layers");
    }
    LayeredLayer layer;
    layer.z0 = -0.5 * thickness_;
    layer.z1 = 0.5 * thickness_;
    layer.density = density_;
    const double e[3] = {youngs_modulus_, youngs_modulus_, youngs_modulus_};
    const double nu[3] = {poisson_ratio_, poisson_ratio_, poisson_ratio_};
    const double g = youngs_modulus_ / (2.0 * (1.0 + poisson_ratio_));
    const double shear[3] = {g, g, g};
    if(!LayeredElasticity(e, nu, shear, layer.E)) {
      fail("its youngs_modulus and poisson_ratio are not a material");
    }
    layered_layers_.push_back(layer);
    stack_begin.push_back(0);
    stack_thickness.push_back(thickness_);
  } else {
    for(const char* key :
        {"thickness", "density", "youngs_modulus", "poisson_ratio"}) {
      if(auto value = Find(key); value && value->is_loaded_from_file()) {
        fail(std::string(key) + " is given by each of its layers");
      }
    }
    if(regions.empty()) {
      stack_begin.push_back(0);
      stack_thickness.push_back(MakeLayers(layers, "", &layered_layers_));
    } else {
      int total = 0;
      for(size_t r = 0; r < regions.size(); r++) {
        AncfRegion& region = *regions[r];
        const std::string which = "region " + std::to_string(r);
        if(region.elements < 1) {
          fail(which + " needs at least one element");
        }
        if(region.layers.get_data().empty()) {
          fail(which + " needs layers");
        }
        total += region.elements;
        stack_begin.push_back((unsigned int)layered_layers_.size());
        stack_thickness.push_back(
          MakeLayers(region.layers.get_data(), which + "'s ", &layered_layers_));
      }
      if(element_counts_.size() == 2 && total != element_counts_[0]) {
        fail("its regions have " + std::to_string(total) +
             " elements along x, and element_counts " +
             std::to_string(element_counts_[0]));
      }
    }
    thickness_ = *std::max_element(stack_thickness.begin(),
                                   stack_thickness.end());
  }
  stack_begin.push_back((unsigned int)layered_layers_.size());

  std::vector<ksl_vec3_t> node_positions;
  std::vector<bool> clamped;
  BuildShellGrid(reference, &node_positions, &clamped);
  const unsigned int nodes = (unsigned int)node_positions.size();

  /* each element's stack: its region's, by its column along x */
  const unsigned int elements = shell_nx_ * shell_ny_;
  layered_element_stack_.assign(elements, 0);
  layered_element_pairs_.assign(size_t(elements) + 1, 0);
  layered_element_thickness_.assign(elements, 0.0);
  {
    std::vector<unsigned int> region_of(shell_nx_, 0);
    unsigned int column = 0;
    for(size_t r = 0; r < regions.size(); r++) {
      for(int e = 0; e < regions[r]->elements; e++) {
        region_of[column++] = (unsigned int)r;
      }
    }
    for(unsigned int k = 0; k < elements; k++) {
      const unsigned int r = region_of[k / shell_ny_];
      layered_element_stack_[k] = stack_begin[r];
      layered_element_pairs_[k + 1] =
        layered_element_pairs_[k] + (stack_begin[r + 1] - stack_begin[r]);
      layered_element_thickness_[k] = stack_thickness[r];
    }
  }
  layered_node_half_.assign(nodes, 0.0);
  for(unsigned int k = 0; k < elements; k++) {
    unsigned int corner[4];
    ShellCorners(k, corner);
    for(int c = 0; c < 4; c++) {
      layered_node_half_[corner[c]] = std::fmax(
        layered_node_half_[corner[c]], 0.5 * layered_element_thickness_[k]);
    }
  }
  if(bicubic_) {
    BuildBicubicShell(reference, uses, node_positions, clamped,
                      (unsigned int)stack_begin.size() - 1);
    return;
  }

  /* the undeformed nodes in r, and the elastic coordinates: all six of
  every node but the clamped and the root; of the root, unless
  clamped_root, the stretch of r_z along its direction. With no clamped
  edge, the root's neighbour along x keeps the edge between them in the
  plane of the edge and the root's normal, which a pair of nodes with no
  rotations of their own needs to hold the shell's turn about that normal.
  The coordinates are lengths: r_z's change times the thickness */
  const double scale_z = 1.0 / thickness_;
  const unsigned int root_i = root_ / shell_ring_, root_j = root_ % shell_ring_;
  const unsigned int drill =
    clamped_edge_.empty()
      ? ShellNode(root_i < shell_nx_ ? root_i + 1 : root_i - 1, root_j)
      : nodes;
  shell_rest_r_.assign(nodes, {});
  node_entries_.assign(nodes, {});
  for(unsigned int i = 0; i < nodes; i++) {
    ksl_product_dinvv(&d_or_, &shell_rest_o_[i][0], &shell_rest_r_[i][0]);
    for(int kind = 1; kind < 4; kind++) {
      ksl_product_drinvv(&d_or_.R, &shell_rest_o_[i][size_t(kind)],
                         &shell_rest_r_[i][size_t(kind)]);
    }
  }
  unsigned int n = 0;
  for(unsigned int i = 0; i < nodes; i++) {
    if(clamped[i]) {
      continue;
    }
    if(i == root_) {
      if(!clamped_root_) {
        const ksl_vec3_t& d = shell_rest_r_[i][1];
        for(int c = 0; c < 3; c++) {
          node_entries_[i].push_back(
            {3 + c, n, scale_z * d.at[c] / ksl_vec3_l2norm(&d)});
        }
        n++;
      }
      continue;
    }
    if(i == drill) {
      const ksl_vec3_t& normal = shell_rest_r_[root_][1];
      ksl_vec3_t edge, along;
      ksl_subtract_vv(&shell_rest_r_[i][0], &shell_rest_r_[root_][0], &edge);
      along = edge;
      ksl_axpy_vv(-ksl_dot_vv(&edge, &normal) / ksl_dot_vv(&normal, &normal),
                  &normal, &along);
      ksl_vec3_scale(&along, 1.0 / ksl_vec3_l2norm(&along));
      ksl_vec3_t up;
      ksl_product_av(1.0 / ksl_vec3_l2norm(&normal), &normal, &up);
      for(const ksl_vec3_t* direction : {&along, &up}) {
        for(int c = 0; c < 3; c++) {
          node_entries_[i].push_back({c, n, direction->at[c]});
        }
        n++;
      }
      for(int c = 0; c < 3; c++) {
        node_entries_[i].push_back({3 + c, n + (unsigned int)c, scale_z});
      }
      n += 3;
      continue;
    }
    for(int c = 0; c < 6; c++) {
      node_entries_[i].push_back(
        {c, n + (unsigned int)c, c < 3 ? 1.0 : scale_z});
    }
    n += 6;
  }

  /* the Gauss points: weights, the strain transformations, the EAS
  matrices and the rest strains, and each layer's EAS stiffness */
  const size_t pairs = layered_element_pairs_[elements];
  const std::vector<double> zero(n, 0.0);
  layered_points_.assign(pairs * 8, LayeredPoint{});
  layered_k_alpha_inverse_.assign(pairs * 25, 0.0);
  layered_tying_rest_.assign(elements, {});
  /* r_x, r_y, r_z of element e at (xi, eta, z) */
  auto gradients = [&](const ksl_vec3_t e[8], double xi, double eta, double z,
                       ksl_vec3_t* r_x, ksl_vec3_t* r_y, ksl_vec3_t* r_z) {
    double s[4], s_xi[4], s_eta[4];
    LayeredBilinear(xi, eta, s, s_xi, s_eta);
    *r_x = ksl_vec3(0.0, 0.0, 0.0);
    *r_y = ksl_vec3(0.0, 0.0, 0.0);
    *r_z = ksl_vec3(0.0, 0.0, 0.0);
    for(int c = 0; c < 4; c++) {
      ksl_vec3_t point = e[2 * c];
      ksl_axpy_vv(z, &e[2 * c + 1], &point);
      ksl_axpy_vv(2.0 / shell_hx_ * s_xi[c], &point, r_x);
      ksl_axpy_vv(2.0 / shell_hy_ * s_eta[c], &point, r_y);
      ksl_axpy_vv(s[c], &e[2 * c + 1], r_z);
    }
  };
  for(unsigned int k = 0; k < elements; k++) {
    ksl_vec3_t e[8];
    LayeredElementCoordinates(k, zero.data(), nullptr, e, nullptr);
    std::array<double, 8>& rest = layered_tying_rest_[k];
    for(size_t t = 0; t < 8; t++) {
      rest[t] = 0.0;
    }
    double tying[8], tying_gradient[8][24];
    LayeredTying(k, e, tying, tying_gradient);
    for(size_t t = 0; t < 8; t++) {
      rest[t] = tying[t];
    }
    ksl_vec3_t c_x, c_y, c_z;
    gradients(e, 0.0, 0.0, 0.0, &c_x, &c_y, &c_z);
    const double element_thickness = layered_element_thickness_[k];
    for(unsigned int l = 0; l < LayeredLayerCount(k); l++) {
      const LayeredLayer& layer = LayeredLayerOf(k, l);
      const size_t pair = layered_element_pairs_[k] + l;
      double b[9], T0[36];
      const double det_center = LayeredBeta(c_x, c_y, c_z, layer.angle, b);
      LayeredStrainTransform(b, T0);
      double k_alpha[25] = {};
      for(unsigned int g = 0; g < 8; g++) {
        LayeredPoint& point = layered_points_[pair * 8 + g];
        const double xi = (g & 1) ? kLayeredGauss : -kLayeredGauss;
        const double eta = (g & 2) ? kLayeredGauss : -kLayeredGauss;
        const double half = 0.5 * (layer.z1 - layer.z0);
        const double z = 0.5 * (layer.z0 + layer.z1) +
                         ((g & 4) ? kLayeredGauss : -kLayeredGauss) * half;
        ksl_vec3_t r_x, r_y, r_z;
        gradients(e, xi, eta, z, &r_x, &r_y, &r_z);
        const double det = LayeredBeta(r_x, r_y, r_z, layer.angle, b);
        if(!(det > 0.0)) {
          fail("element " + std::to_string(k) +
               " is inverted through its thickness (the thickness is more "
               "than the diameter of surface's cylinder)");
        }
        LayeredStrainTransform(b, point.T);
        point.weight = 0.25 * shell_hx_ * shell_hy_ * half * det;
        point.rest[0] = ksl_dot_vv(&r_x, &r_x);
        point.rest[1] = ksl_dot_vv(&r_y, &r_y);
        point.rest[2] = ksl_dot_vv(&r_x, &r_y);
        /* M: xi on xx, eta on yy, xi and eta on xy, zeta on zz */
        double M[30] = {};
        M[5 * 0 + 0] = xi;
        M[5 * 1 + 1] = eta;
        M[5 * 2 + 2] = xi;
        M[5 * 2 + 3] = eta;
        M[5 * 3 + 4] = 2.0 * z / element_thickness;
        for(int row = 0; row < 6; row++) {
          for(int m = 0; m < 5; m++) {
            double value = 0.0;
            for(int col = 0; col < 6; col++) {
              value += T0[6 * row + col] * M[5 * col + m];
            }
            point.G[5 * row + m] = value * det_center / det;
          }
        }
        for(int a = 0; a < 5; a++) {
          for(int c = 0; c < 5; c++) {
            double value = 0.0;
            for(int row = 0; row < 6; row++) {
              for(int col = 0; col < 6; col++) {
                value += point.G[5 * row + a] * layer.E[6 * row + col] *
                         point.G[5 * col + c];
              }
            }
            k_alpha[5 * a + c] += point.weight * value;
          }
        }
      }
      if(ksl_linalg_cholesky_rmo(k_alpha, 5) != 0) {
        fail("the EAS stiffness of element " + std::to_string(k) +
             " is singular");
      }
      double* inverse = &layered_k_alpha_inverse_[pair * 25];
      for(int c = 0; c < 5; c++) {
        double unit[5] = {}, column[5];
        unit[c] = 1.0;
        ksl_linalg_cholesky_solve_rmo(k_alpha, unit, column, 5);
        for(int r = 0; r < 5; r++) {
          inverse[5 * r + c] = column[r];
        }
      }
    }
  }

  /* the mass points: two by two by two Gauss points through each layer of
  each element, which integrate the consistent mass exactly, the thickness's
  inertia with it; no rotary inertia of their own */
  const size_t point_count = pairs * 8;
  std::vector<ksl_vec3_t> positions(point_count);
  std::vector<double> masses(point_count);
  ksl_mat3x3_t none;
  for(int col = 0; col < 3; col++) {
    for(int row = 0; row < 3; row++) {
      none.at[col][row] = 0.0;
    }
  }
  std::vector<ksl_mat3x3_t> rotary(point_count, none);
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
    for(unsigned int l = 0; l < LayeredLayerCount(k); l++) {
      const LayeredLayer& layer = LayeredLayerOf(k, l);
      for(unsigned int g = 0; g < 8; g++) {
        const size_t p = (layered_element_pairs_[k] + l) * 8 + g;
        const double xi = (g & 1) ? kLayeredGauss : -kLayeredGauss;
        const double eta = (g & 2) ? kLayeredGauss : -kLayeredGauss;
        const double half = 0.5 * (layer.z1 - layer.z0);
        const double z = 0.5 * (layer.z0 + layer.z1) +
                         ((g & 4) ? kLayeredGauss : -kLayeredGauss) * half;
        double s[4];
        LayeredBilinear(xi, eta, s, nullptr, nullptr);
        positions[p] = ksl_vec3(0.0, 0.0, 0.0);
        for(int c = 0; c < 4; c++) {
          ksl_axpy_vv(s[c], &shell_rest_o_[corner[c]][0], &positions[p]);
          ksl_axpy_vv(s[c] * z, &shell_rest_o_[corner[c]][1], &positions[p]);
        }
        masses[p] = layer.density * layered_points_[p].weight;
        total_mass += masses[p];
        for(int c = 0; c < 4; c++) {
          for(const Entry& entry : node_entries_[corner[c]]) {
            const double weight = entry.component < 3 ? s[c] : s[c] * z;
            AddShape(&shapes[p], entry.j, weight * entry.coefficient,
                     axis_o[entry.component % 3]);
          }
        }
      }
    }
  }

  /* the stiffness at rest, and the damping from the lowest frequency */
  SparseSymmetric stiffness = LayeredRestStiffness(n);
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

  /* the node frames turn with r_z and with the edge to the next node along
  x (the previous one on the edge x = a) */
  const unsigned int frames = get_node_count();
  node_rest_axes_t_.assign(frames, ksl_mat3x3_t{});
  layered_frame_neighbor_.assign(frames, 0);
  layered_frame_sign_.assign(frames, 1.0);
  for(unsigned int k = 0; k < frames; k++) {
    const unsigned int i = node_points_[k];
    const unsigned int gi = i / shell_ring_, gj = i % shell_ring_;
    layered_frame_neighbor_[k] =
      ShellNode(gi < shell_nx_ ? gi + 1 : gi - 1, gj);
    layered_frame_sign_[k] = gi < shell_nx_ ? 1.0 : -1.0;
    const ksl_vec3_t& d = shell_rest_r_[i][1];
    ksl_vec3_t e1, e2, e3, edge;
    ksl_product_av(1.0 / ksl_vec3_l2norm(&d), &d, &e3);
    ksl_subtract_vv(&shell_rest_r_[layered_frame_neighbor_[k]][0],
                    &shell_rest_r_[i][0], &edge);
    ksl_vec3_scale(&edge, layered_frame_sign_[k]);
    e1 = edge;
    ksl_axpy_vv(-ksl_dot_vv(&edge, &e3), &e3, &e1);
    ksl_vec3_scale(&e1, 1.0 / ksl_vec3_l2norm(&e1));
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
     << " layered shell elements of " << shell_hx_ << " x " << shell_hy_
     << ", " << layered_layers_.size() << " layers in "
     << stack_begin.size() - 1 << " stacks, thickness up to " << thickness_
     << (closed_ ? ", closed around its axis" : "") << ", root node "
     << root_ << ", " << n << " elastic coordinates, mass " << total_mass;
  SHIFT_DEBUG(ss.str());
}

void shift::core::body::Ancf::EvaluateLayeredNode(unsigned int k,
                                                  const double* eta,
                                                  const double* eta_dot,
                                                  ksl_SE3_t* d_rk,
                                                  ksl_screw_t* h_k,
                                                  ksl_screw_t* gamma_k) const {
  const size_t n = get_elastic_count();
  const unsigned int i = node_points_[k];
  const unsigned int neighbor = layered_frame_neighbor_[k];
  const double sign = layered_frame_sign_[k];
  ksl_vec3_t v[4], w[4];
  ShellNodeState(i, eta, v);
  ShellNodeState(neighbor, eta, w);
  const ksl_vec3_t &p = v[0], &d = v[1];
  ksl_vec3_t g;
  ksl_subtract_vv(&w[0], &p, &g);
  ksl_vec3_scale(&g, sign);
  const double ld = ksl_vec3_l2norm(&d);
  ksl_vec3_t e1, e2, e3, u;
  ksl_product_av(1.0 / ld, &d, &e3);
  const double g3 = ksl_dot_vv(&g, &e3);
  u = g;
  ksl_axpy_vv(-g3, &e3, &u);
  const double lu = ksl_vec3_l2norm(&u);
  if(!(ld > 1e-9 * thickness_) || !(lu > 1e-9 * ksl_vec3_l2norm(&g))) {
    throw shift::core::Exception(
      "ANCF body '" + get_name() + "': node " + std::to_string(i) +
      " of the layered shell has turned its r_z onto the edge to node " +
      std::to_string(neighbor));
  }
  ksl_product_av(1.0 / lu, &u, &e1);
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

  /* the angular velocity of the axes for the rates of r_z and of the edge
  g: -f_1 e_1 + f_2 e_2 + f_3 e_3, f_1 = d_dot . e_2 / |d|, f_2 = d_dot .
  e_1 / |d|, f_3 = (g_dot . e_2 - (g . e_3) f_1) / |u| */
  auto rate = [&](const ksl_vec3_t& d_dot, const ksl_vec3_t& g_dot,
                  double f[3]) {
    f[0] = ksl_dot_vv(&d_dot, &e2) / ld;
    f[1] = ksl_dot_vv(&d_dot, &e1) / ld;
    f[2] = (ksl_dot_vv(&g_dot, &e2) - g3 * f[0]) / lu;
    ksl_vec3_t omega;
    ksl_product_av(-f[0], &e1, &omega);
    ksl_axpy_vv(f[1], &e2, &omega);
    ksl_axpy_vv(f[2], &e3, &omega);
    return omega;
  };
  const ksl_vec3_t none = ksl_vec3(0.0, 0.0, 0.0);
  if(h_k) {
    for(size_t j = 0; j < n; j++) {
      h_k[j] = ksl_screw(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    }
    auto add = [&](unsigned int j, const ksl_vec3_t& W) {
      ksl_vec3_t moment;
      ksl_cross_vv(&p, &W, &moment);
      ksl_axpy_vv(1.0, &moment, &h_k[j].lin);
      ksl_axpy_vv(1.0, &W, &h_k[j].ang);
    };
    double f[3];
    for(const Entry& entry : node_entries_[i]) {
      ksl_vec3_t unit = ksl_vec3(0.0, 0.0, 0.0);
      unit.at[entry.component % 3] = entry.coefficient;
      if(entry.component < 3) {
        ksl_axpy_vv(1.0, &unit, &h_k[entry.j].lin);
        ksl_vec3_t g_dot;
        ksl_product_av(-sign, &unit, &g_dot);
        add(entry.j, rate(none, g_dot, f));
      } else {
        add(entry.j, rate(unit, none, f));
      }
    }
    for(const Entry& entry : node_entries_[neighbor]) {
      if(entry.component >= 3) {
        continue;
      }
      ksl_vec3_t g_dot = ksl_vec3(0.0, 0.0, 0.0);
      g_dot.at[entry.component % 3] = sign * entry.coefficient;
      add(entry.j, rate(none, g_dot, f));
    }
  }
  /* sum_j h_dot_j eta_dot_j = {p_dot x omega + p x alpha; alpha}, alpha the
  part of the angular acceleration quadratic in the rates */
  if(gamma_k) {
    ksl_vec3_t p_dot = none, d_dot = none, q_dot = none;
    for(const Entry& entry : node_entries_[i]) {
      ksl_vec3_t& target = entry.component < 3 ? p_dot : d_dot;
      target.at[entry.component % 3] += entry.coefficient * eta_dot[entry.j];
    }
    for(const Entry& entry : node_entries_[neighbor]) {
      if(entry.component < 3) {
        q_dot.at[entry.component] += entry.coefficient * eta_dot[entry.j];
      }
    }
    ksl_vec3_t g_dot;
    ksl_subtract_vv(&q_dot, &p_dot, &g_dot);
    ksl_vec3_scale(&g_dot, sign);
    double f[3];
    const ksl_vec3_t omega = rate(d_dot, g_dot, f);
    ksl_vec3_t e1_dot, e2_dot, e3_dot;
    ksl_cross_vv(&omega, &e1, &e1_dot);
    ksl_cross_vv(&omega, &e2, &e2_dot);
    ksl_cross_vv(&omega, &e3, &e3_dot);
    const double ld_dot = ksl_dot_vv(&e3, &d_dot) / ld;
    const double f1_dot = ksl_dot_vv(&d_dot, &e2_dot) / ld - f[0] * ld_dot;
    const double f2_dot = ksl_dot_vv(&d_dot, &e1_dot) / ld - f[1] * ld_dot;
    const double g3_dot = ksl_dot_vv(&g_dot, &e3) + ksl_dot_vv(&g, &e3_dot);
    const double lu_dot = (ksl_dot_vv(&g_dot, &e1) - g3 * f[1]) / lu;
    const double f3_dot = (ksl_dot_vv(&g_dot, &e2_dot) - g3_dot * f[0] -
                           g3 * f1_dot) /
                            lu -
                          f[2] * lu_dot;
    ksl_vec3_t alpha;
    ksl_product_av(-f1_dot, &e1, &alpha);
    ksl_axpy_vv(-f[0], &e1_dot, &alpha);
    ksl_axpy_vv(f2_dot, &e2, &alpha);
    ksl_axpy_vv(f[1], &e2_dot, &alpha);
    ksl_axpy_vv(f3_dot, &e3, &alpha);
    ksl_axpy_vv(f[2], &e3_dot, &alpha);
    ksl_vec3_t temp;
    ksl_cross_vv(&p_dot, &omega, &gamma_k->lin);
    ksl_cross_vv(&p, &alpha, &temp);
    ksl_axpy_vv(1.0, &temp, &gamma_k->lin);
    gamma_k->ang = alpha;
  }
}

double shift::core::body::Ancf::LayeredComponentWeight(int component,
                                                      double z) const {
  if(component < 3) {
    return 1.0;
  }
  /* the director: the bilinear element's r_z, the bicubic's d */
  const int first = bicubic_ ? 12 : 3;
  return component >= first && component < first + 3 ? z : 0.0;
}

void shift::core::body::Ancf::LayeredNodePoint(unsigned int i, double z,
                                               const double* eta,
                                               const double* eta_dot,
                                               ksl_vec3_t* p,
                                               ksl_vec3_t* p_dot) const {
  ksl_vec3_t v[4];
  ShellNodeState(i, eta, v);
  const ksl_vec3_t d = ShellNodeDirector(i, eta);
  *p = v[0];
  ksl_axpy_vv(z, &d, p);
  if(p_dot) {
    *p_dot = ksl_vec3(0.0, 0.0, 0.0);
    for(const Entry& entry : node_entries_[i]) {
      p_dot->at[entry.component % 3] +=
        LayeredComponentWeight(entry.component, z) * entry.coefficient *
        eta_dot[entry.j];
    }
  }
}

void shift::core::body::Ancf::AddLayeredNodeForce(unsigned int i, double z,
                                                  const ksl_vec3_t& f,
                                                  double* q_e) const {
  for(const Entry& entry : node_entries_[i]) {
    q_e[entry.j] += LayeredComponentWeight(entry.component, z) *
                    entry.coefficient * f.at[entry.component % 3];
  }
}

void shift::core::body::Ancf::LayeredSurfaceWeights(double xi, double zeta,
                                                    double z,
                                                    double weights[4][15])
  const {
  const double s[4] = {(1.0 - xi) * (1.0 - zeta), xi * (1.0 - zeta),
                       (1.0 - xi) * zeta, xi * zeta};
  for(int c = 0; c < 4; c++) {
    for(int m = 0; m < 15; m++) {
      weights[c][m] = 0.0;
    }
  }
  if(!bicubic_) {
    for(int c = 0; c < 4; c++) {
      for(int m = 0; m < 3; m++) {
        weights[c][m] = s[c];
        weights[c][3 + m] = z * s[c];
      }
    }
    return;
  }
  ShellWeights w;
  ShellWeightsAt(xi, zeta, &w);
  for(int c = 0; c < 4; c++) {
    for(int m = 0; m < 12; m++) {
      weights[c][m] = w.v[4 * c + m / 3];
    }
    for(int m = 0; m < 3; m++) {
      weights[c][12 + m] = z * s[c];
    }
  }
}

void shift::core::body::Ancf::LayeredSurfacePoint(
  unsigned int k, double xi, double zeta, double z, const double* eta,
  const double* eta_dot, ksl_vec3_t* p, ksl_vec3_t* p_dot) const {
  double weights[4][15];
  LayeredSurfaceWeights(xi, zeta, z, weights);
  unsigned int corner[4];
  ShellCorners(k, corner);
  *p = ksl_vec3(0.0, 0.0, 0.0);
  if(p_dot) {
    *p_dot = ksl_vec3(0.0, 0.0, 0.0);
  }
  for(int c = 0; c < 4; c++) {
    const unsigned int node = corner[c];
    /* the rest components: r, r_x, r_y, r_xy (or r, r_z, 0, 0) and d */
    for(int m = 0; m < 15; m++) {
      if(weights[c][m] == 0.0) {
        continue;
      }
      const ksl_vec3_t& rest = m < 12 ? shell_rest_r_[node][size_t(m / 3)]
                                      : bicubic_director_r_[node];
      p->at[m % 3] += weights[c][m] * rest.at[m % 3];
    }
    for(const Entry& entry : node_entries_[node]) {
      const double weight = weights[c][entry.component] * entry.coefficient;
      p->at[entry.component % 3] += weight * eta[entry.j];
      if(p_dot) {
        p_dot->at[entry.component % 3] += weight * eta_dot[entry.j];
      }
    }
  }
}

void shift::core::body::Ancf::AddLayeredSurfaceForce(unsigned int k,
                                                     double xi, double zeta,
                                                     double z,
                                                     const ksl_vec3_t& f,
                                                     double* q_e) const {
  double weights[4][15];
  LayeredSurfaceWeights(xi, zeta, z, weights);
  unsigned int corner[4];
  ShellCorners(k, corner);
  for(int c = 0; c < 4; c++) {
    for(const Entry& entry : node_entries_[corner[c]]) {
      q_e[entry.j] += weights[c][entry.component] * entry.coefficient *
                      f.at[entry.component % 3];
    }
  }
}

void shift::core::body::Ancf::AddPressureForces(double p, const double* eta,
                                                double* q_e) const {
  for(unsigned int k = 0; k < shell_nx_ * shell_ny_; k++) {
    AddElementPressureForces(k, p, eta, q_e);
  }
}

void shift::core::body::Ancf::AddElementPressureForces(unsigned int k,
                                                       double p,
                                                       const double* eta,
                                                       double* q_e) const {
  if(bicubic_) {
    /* p r_x x r_y on the bicubic mid-surface, distributed to the 16
    coefficients by their weights; five by five Gauss points integrate it
    exactly (degree eight in each of x and y) */
    ksl_vec3_t e[16], force[16];
    ShellElementCoordinates(k, eta, nullptr, e, nullptr);
    for(int l = 0; l < 16; l++) {
      force[l] = ksl_vec3(0.0, 0.0, 0.0);
    }
    for(int gx = 0; gx < kGauss; gx++) {
      for(int gy = 0; gy < kGauss; gy++) {
        ShellWeights w;
        ShellWeightsAt(kGaussXi[gx], kGaussXi[gy], &w);
        ksl_vec3_t a1 = ksl_vec3(0.0, 0.0, 0.0), a2 = a1, normal;
        for(int l = 0; l < 16; l++) {
          ksl_axpy_vv(w.x[l], &e[l], &a1);
          ksl_axpy_vv(w.y[l], &e[l], &a2);
        }
        ksl_cross_vv(&a1, &a2, &normal);
        const double weight =
          p * kGaussWeight[gx] * kGaussWeight[gy] * shell_hx_ * shell_hy_;
        for(int l = 0; l < 16; l++) {
          ksl_axpy_vv(weight * w.v[l], &normal, &force[l]);
        }
      }
    }
    unsigned int corner[4];
    ShellCorners(k, corner);
    for(int c = 0; c < 4; c++) {
      for(const Entry& entry : node_entries_[corner[c]]) {
        if(entry.component < 12) {
          q_e[entry.j] +=
            entry.coefficient *
            force[4 * c + entry.component / 3].at[entry.component % 3];
        }
      }
    }
    return;
  }
  /* the force p r_xi x r_eta per unit (xi, eta) on the bilinear
  mid-surface, distributed to the corners by their weights; two by two Gauss
  points integrate it exactly (it is of degree two in each of xi and eta) */
  unsigned int corner[4];
  ShellCorners(k, corner);
  ksl_vec3_t r[4];
  for(int c = 0; c < 4; c++) {
    ksl_vec3_t v[4];
    ShellNodeState(corner[c], eta, v);
    r[c] = v[0];
  }
  ksl_vec3_t force[4];
  for(int c = 0; c < 4; c++) {
    force[c] = ksl_vec3(0.0, 0.0, 0.0);
  }
  for(int g = 0; g < 4; g++) {
    const double xi = (g & 1) ? kLayeredGauss : -kLayeredGauss;
    const double eta_g = (g & 2) ? kLayeredGauss : -kLayeredGauss;
    double s[4], s_xi[4], s_eta[4];
    LayeredBilinear(xi, eta_g, s, s_xi, s_eta);
    ksl_vec3_t r_xi = ksl_vec3(0.0, 0.0, 0.0), r_eta = r_xi, normal;
    for(int c = 0; c < 4; c++) {
      ksl_axpy_vv(s_xi[c], &r[c], &r_xi);
      ksl_axpy_vv(s_eta[c], &r[c], &r_eta);
    }
    ksl_cross_vv(&r_xi, &r_eta, &normal);
    for(int c = 0; c < 4; c++) {
      ksl_axpy_vv(p * s[c], &normal, &force[c]);
    }
  }
  for(int c = 0; c < 4; c++) {
    AddLayeredNodeForce(corner[c], 0.0, force[c], q_e);
  }
}

void shift::core::body::Ancf::PressureTangent(
  double p, const double* eta, SparseSymmetric* stiffness) const {
  const unsigned int n = get_elastic_count();
  std::vector<double> rates(n, 0.0);
  DifferenceElements(
    [this, p](unsigned int k, const double* q, const double*, double* f) {
      AddElementPressureForces(k, p, q, f);
    },
    eta, rates.data(), stiffness, nullptr);
}

void shift::core::body::Ancf::LayeredNodePointMap(
  unsigned int i, double z,
  std::vector<std::pair<unsigned int, ksl_vec3_t>>* map) const {
  map->clear();
  for(const Entry& entry : node_entries_[i]) {
    AddPointMapEntry(entry.j, entry.component % 3,
                     LayeredComponentWeight(entry.component, z) *
                       entry.coefficient,
                     map);
  }
}

void shift::core::body::Ancf::LayeredSurfacePointMap(
  unsigned int k, double xi, double zeta, double z,
  std::vector<std::pair<unsigned int, ksl_vec3_t>>* map) const {
  map->clear();
  double weights[4][15];
  LayeredSurfaceWeights(xi, zeta, z, weights);
  unsigned int corner[4];
  ShellCorners(k, corner);
  for(int c = 0; c < 4; c++) {
    for(const Entry& entry : node_entries_[corner[c]]) {
      AddPointMapEntry(entry.j, entry.component % 3,
                       weights[c][entry.component] * entry.coefficient, map);
    }
  }
}

void shift::core::body::Ancf::AddPointMapEntry(
  unsigned int j, int axis, double weight,
  std::vector<std::pair<unsigned int, ksl_vec3_t>>* map) {
  if(weight == 0.0) {
    return;
  }
  for(auto& [coordinate, s] : *map) {
    if(coordinate == j) {
      s.at[axis] += weight;
      return;
    }
  }
  ksl_vec3_t s = ksl_vec3(0.0, 0.0, 0.0);
  s.at[axis] = weight;
  map->push_back({j, s});
}

double shift::core::body::Ancf::PressureVolume(const double* eta) const {
  double volume = 0.0;
  if(bicubic_) {
    for(unsigned int k = 0; k < shell_nx_ * shell_ny_; k++) {
      ksl_vec3_t e[16];
      ShellElementCoordinates(k, eta, nullptr, e, nullptr);
      for(int gx = 0; gx < kGauss; gx++) {
        for(int gy = 0; gy < kGauss; gy++) {
          ShellWeights w;
          ShellWeightsAt(kGaussXi[gx], kGaussXi[gy], &w);
          ksl_vec3_t point = ksl_vec3(0.0, 0.0, 0.0), a1 = point, a2 = point,
                     normal;
          for(int l = 0; l < 16; l++) {
            ksl_axpy_vv(w.v[l], &e[l], &point);
            ksl_axpy_vv(w.x[l], &e[l], &a1);
            ksl_axpy_vv(w.y[l], &e[l], &a2);
          }
          ksl_cross_vv(&a1, &a2, &normal);
          volume += kGaussWeight[gx] * kGaussWeight[gy] * shell_hx_ *
                    shell_hy_ * ksl_dot_vv(&point, &normal) / 3.0;
        }
      }
    }
    return volume;
  }
  for(unsigned int k = 0; k < shell_nx_ * shell_ny_; k++) {
    unsigned int corner[4];
    ShellCorners(k, corner);
    ksl_vec3_t r[4];
    for(int c = 0; c < 4; c++) {
      ksl_vec3_t v[4];
      ShellNodeState(corner[c], eta, v);
      r[c] = v[0];
    }
    for(int g = 0; g < 4; g++) {
      const double xi = (g & 1) ? kLayeredGauss : -kLayeredGauss;
      const double eta_g = (g & 2) ? kLayeredGauss : -kLayeredGauss;
      double s[4], s_xi[4], s_eta[4];
      LayeredBilinear(xi, eta_g, s, s_xi, s_eta);
      ksl_vec3_t point = ksl_vec3(0.0, 0.0, 0.0), r_xi = point, r_eta = point,
                 normal;
      for(int c = 0; c < 4; c++) {
        ksl_axpy_vv(s[c], &r[c], &point);
        ksl_axpy_vv(s_xi[c], &r[c], &r_xi);
        ksl_axpy_vv(s_eta[c], &r[c], &r_eta);
      }
      ksl_cross_vv(&r_xi, &r_eta, &normal);
      volume += ksl_dot_vv(&point, &normal) / 3.0;
    }
  }
  return volume;
}

/* the bicubic layered shell (interpolation bicubic; see "The bicubic
layered shell" in ancf.h) */

/* the bilinear weights on [0, 1] of the corners (0, 0), (1, 0), (0, 1), (1,
1) and their derivatives in x and y, per unit length */
static void BicubicBilinear(double xi, double zeta, double hx, double hy,
                            double s[4], double s_x[4], double s_y[4]) {
  for(int c = 0; c < 4; c++) {
    const double fx = (c & 1) ? xi : 1.0 - xi;
    const double fy = (c >> 1) ? zeta : 1.0 - zeta;
    const double dx = (c & 1) ? 1.0 : -1.0, dy = (c >> 1) ? 1.0 : -1.0;
    s[c] = fx * fy;
    s_x[c] = dx * fy / hx;
    s_y[c] = fx * dy / hy;
  }
}

/* the Gauss-Legendre point i of order 3 or 4 on [0, 1], and the Lagrange
polynomials through the points of an order at x */
static double BicubicGauss(int order, int i) {
  if(order == 2) {
    return 0.5 * (1.0 + (i ? kLayeredGauss : -kLayeredGauss));
  }
  if(order == 3) {
    const double offset[3] = {-0.7745966692414834, 0.0, 0.7745966692414834};
    return 0.5 * (1.0 + offset[i]);
  }
  const double offset[4] = {-0.8611363115940526, -0.3399810435848563,
                            0.3399810435848563, 0.8611363115940526};
  return 0.5 * (1.0 + offset[i]);
}

static void BicubicLagrange(int order, double x, double l[4]) {
  for(int i = 0; i < order; i++) {
    l[i] = 1.0;
    for(int j = 0; j < order; j++) {
      if(j != i) {
        l[i] *= (x - BicubicGauss(order, j)) /
                (BicubicGauss(order, i) - BicubicGauss(order, j));
      }
    }
  }
}

/* the tying grids of the membrane strains 11, 22 and 12, after the MITC16
element (Bucalem and Bathe 1993): their orders along x and y and
their first tying point; 11 is quadratic along x and cubic along y, 22 the
reverse, 12 quadratic both ways, so that a curved surface's bending does
not stretch it and no deformation escapes the strains */
static const int kTyingOrder[3][2] = {{3, 4}, {4, 3}, {3, 3}};
static const int kTyingFirst[3] = {0, 12, 24};

void shift::core::body::Ancf::BicubicMembraneTying(
  unsigned int k, const ksl_vec3_t e[20], double tying[kBicubicTying],
  double gradient[kBicubicTying][48]) const {
  const std::array<double, kBicubicTying>& rest = bicubic_membrane_rest_[k];
  for(int m = 0; m < 3; m++) {
    const int ox = kTyingOrder[m][0], oy = kTyingOrder[m][1];
    for(int i = 0; i < ox; i++) {
      for(int j = 0; j < oy; j++) {
        const int t = kTyingFirst[m] + i * oy + j;
        ShellWeights w;
        ShellWeightsAt(BicubicGauss(ox, i), BicubicGauss(oy, j), &w);
        ksl_vec3_t a1 = ksl_vec3(0.0, 0.0, 0.0), a2 = a1;
        for(int l = 0; l < 16; l++) {
          ksl_axpy_vv(w.x[l], &e[l], &a1);
          ksl_axpy_vv(w.y[l], &e[l], &a2);
        }
        const double value = m == 0   ? 0.5 * ksl_dot_vv(&a1, &a1)
                              : m == 1 ? 0.5 * ksl_dot_vv(&a2, &a2)
                                       : ksl_dot_vv(&a1, &a2);
        tying[t] = value - rest[size_t(t)];
        if(!gradient) {
          continue;
        }
        for(int l = 0; l < 16; l++) {
          for(int axis = 0; axis < 3; axis++) {
            gradient[t][3 * l + axis] =
              m == 0   ? w.x[l] * a1.at[axis]
              : m == 1 ? w.y[l] * a2.at[axis]
                       : w.x[l] * a2.at[axis] + w.y[l] * a1.at[axis];
          }
        }
      }
    }
  }
}

void shift::core::body::Ancf::BicubicElementCoordinates(
  unsigned int k, const double* eta, const double* eta_dot, ksl_vec3_t e[20],
  ksl_vec3_t e_dot[20]) const {
  ShellElementCoordinates(k, eta, eta_dot, e, e_dot);
  unsigned int corner[4];
  ShellCorners(k, corner);
  for(int c = 0; c < 4; c++) {
    e[16 + c] = ShellNodeDirector(corner[c], eta);
    if(!e_dot) {
      continue;
    }
    e_dot[16 + c] = ksl_vec3(0.0, 0.0, 0.0);
    if(!eta_dot) {
      continue;
    }
    for(const Entry& entry : node_entries_[corner[c]]) {
      if(entry.component >= 12) {
        e_dot[16 + c].at[entry.component % 3] +=
          entry.coefficient * eta_dot[entry.j];
      }
    }
  }
}

void shift::core::body::Ancf::BicubicStrains(unsigned int k, double xi,
                                             double zeta,
                                             const BicubicPoint& point,
                                             const ksl_vec3_t e[20],
                                             const double tying[kBicubicTying],
                                             const double tying_gradient
                                               [kBicubicTying][48],
                                             double strain[9],
                                             double gradient[540]) const {
  ShellWeights w;
  ShellWeightsAt(xi, zeta, &w);
  ksl_vec3_t a1 = ksl_vec3(0.0, 0.0, 0.0), a2 = a1, r11 = a1, r22 = a1,
             r12 = a1;
  for(int l = 0; l < 16; l++) {
    ksl_axpy_vv(w.x[l], &e[l], &a1);
    ksl_axpy_vv(w.y[l], &e[l], &a2);
    ksl_axpy_vv(w.xx[l], &e[l], &r11);
    ksl_axpy_vv(w.yy[l], &e[l], &r22);
    ksl_axpy_vv(w.xy[l], &e[l], &r12);
  }
  ksl_vec3_t c, normal;
  ksl_cross_vv(&a1, &a2, &c);
  const double area = ksl_vec3_l2norm(&c);
  ksl_product_av(1.0 / area, &c, &normal);
  double s[4], s_x[4], s_y[4];
  BicubicBilinear(xi, zeta, shell_hx_, shell_hy_, s, s_x, s_y);
  /* the corners' normals and the shear difference's derivatives */
  ksl_vec3_t node_normal[4];
  double node_area[4];
  ksl_vec3_t w1 = ksl_vec3(0.0, 0.0, 0.0), w2 = w1;
  for(int m = 0; m < 4; m++) {
    ksl_vec3_t cross;
    ksl_cross_vv(&e[4 * m + 1], &e[4 * m + 2], &cross);
    node_area[m] = ksl_vec3_l2norm(&cross);
    ksl_product_av(1.0 / node_area[m], &cross, &node_normal[m]);
    ksl_vec3_t difference;
    ksl_subtract_vv(&e[16 + m], &node_normal[m], &difference);
    ksl_axpy_vv(s_x[m], &difference, &w1);
    ksl_axpy_vv(s_y[m], &difference, &w2);
  }
  const std::array<double, 12>& rest = bicubic_tying_rest_[k];
  double kappa[3];
  const ksl_vec3_t* second[3] = {&r11, &r22, &r12};
  for(int m = 0; m < 3; m++) {
    kappa[m] = ksl_dot_vv(&normal, second[m]) - point.b[m];
  }
  /* the assumed membrane strains, from their tying points */
  double interpolation[kBicubicTying] = {};
  for(int m = 0; m < 3; m++) {
    const int ox = kTyingOrder[m][0], oy = kTyingOrder[m][1];
    double lx[4], ly[4];
    BicubicLagrange(ox, xi, lx);
    BicubicLagrange(oy, zeta, ly);
    strain[m] = 0.0;
    for(int i = 0; i < ox; i++) {
      for(int j = 0; j < oy; j++) {
        const int t = kTyingFirst[m] + i * oy + j;
        interpolation[t] = lx[i] * ly[j];
        strain[m] += interpolation[t] * tying[t];
      }
    }
  }
  strain[3] = -kappa[0] + ksl_dot_vv(&a1, &w1);
  strain[4] = -kappa[1] + ksl_dot_vv(&a2, &w2);
  strain[5] = -2.0 * kappa[2] + ksl_dot_vv(&a1, &w2) + ksl_dot_vv(&a2, &w1);
  strain[6] = strain[7] = strain[8] = 0.0;
  for(int m = 0; m < 4; m++) {
    const ksl_vec3_t& d = e[16 + m];
    strain[6] += s[m] * (ksl_dot_vv(&e[4 * m + 1], &d) - rest[size_t(3 * m)]);
    strain[7] +=
      s[m] * (ksl_dot_vv(&e[4 * m + 2], &d) - rest[size_t(3 * m + 1)]);
    strain[8] += s[m] * (0.5 * ksl_dot_vv(&d, &d) - rest[size_t(3 * m + 2)]);
  }

  if(!gradient) {
    return;
  }
  for(int m = 0; m < 540; m++) {
    gradient[m] = 0.0;
  }
  auto add = [&](int row, int vector, const ksl_vec3_t& v, double scale) {
    for(int axis = 0; axis < 3; axis++) {
      gradient[60 * row + 3 * vector + axis] += scale * v.at[axis];
    }
  };
  /* the curvatures' gradients in a_1 and a_2: (a_2 x r^) / |c| and (r^ x
  a_1) / |c|, r^ = r_ab less its part along the normal */
  ksl_vec3_t g1[3], g2[3];
  for(int m = 0; m < 3; m++) {
    ksl_vec3_t r_hat = *second[m];
    ksl_axpy_vv(-ksl_dot_vv(&normal, second[m]), &normal, &r_hat);
    ksl_cross_vv(&a2, &r_hat, &g1[m]);
    ksl_vec3_scale(&g1[m], 1.0 / area);
    ksl_cross_vv(&r_hat, &a1, &g2[m]);
    ksl_vec3_scale(&g2[m], 1.0 / area);
  }
  const double bending_sign[3] = {-1.0, -1.0, -2.0};
  for(int m = 0; m < 3; m++) {
    const int count = kTyingOrder[m][0] * kTyingOrder[m][1];
    for(int t = kTyingFirst[m]; t < kTyingFirst[m] + count; t++) {
      for(int col = 0; col < 48; col++) {
        gradient[60 * m + col] += interpolation[t] * tying_gradient[t][col];
      }
    }
  }
  for(int l = 0; l < 16; l++) {
    const double direct[3] = {w.xx[l], w.yy[l], w.xy[l]};
    for(int m = 0; m < 3; m++) {
      add(3 + m, l, g1[m], bending_sign[m] * w.x[l]);
      add(3 + m, l, g2[m], bending_sign[m] * w.y[l]);
      add(3 + m, l, normal, bending_sign[m] * direct[m]);
    }
    add(3, l, w1, w.x[l]);
    add(4, l, w2, w.y[l]);
    add(5, l, w2, w.x[l]);
    add(5, l, w1, w.y[l]);
  }
  /* a_a . w_,b: on d_c by S_c,b a_a, and on the corner's normal n_c by -S_c,b
  a_a . dn_c, dn_c = (I - n_c n_c)(dA x B + A x dB) / |A x B| */
  struct Term {
    int row;
    const ksl_vec3_t* a;
    const double* s_b;
  };
  const Term terms[4] = {{3, &a1, s_x}, {4, &a2, s_y}, {5, &a1, s_y},
                         {5, &a2, s_x}};
  for(const Term& term : terms) {
    for(int m = 0; m < 4; m++) {
      const double scale = term.s_b[m];
      add(term.row, 16 + m, *term.a, scale);
      ksl_vec3_t v_hat = *term.a, t1, t2;
      ksl_axpy_vv(-ksl_dot_vv(term.a, &node_normal[m]), &node_normal[m],
                  &v_hat);
      ksl_cross_vv(&e[4 * m + 2], &v_hat, &t1);
      ksl_cross_vv(&v_hat, &e[4 * m + 1], &t2);
      add(term.row, 4 * m + 1, t1, -scale / node_area[m]);
      add(term.row, 4 * m + 2, t2, -scale / node_area[m]);
    }
  }
  /* the shears and the stretch, from the corners */
  for(int m = 0; m < 4; m++) {
    const ksl_vec3_t& d = e[16 + m];
    add(6, 4 * m + 1, d, s[m]);
    add(6, 16 + m, e[4 * m + 1], s[m]);
    add(7, 4 * m + 2, d, s[m]);
    add(7, 16 + m, e[4 * m + 2], s[m]);
    add(8, 16 + m, d, s[m]);
  }
}

void shift::core::body::Ancf::BicubicBasis(
  const ksl_vec3_t e[20], double xi, double zeta, ksl_vec3_t* a1,
  ksl_vec3_t* a2, ksl_vec3_t* normal, ksl_vec3_t* n1, ksl_vec3_t* n2,
  double b[3]) const {
  ShellWeights w;
  ShellWeightsAt(xi, zeta, &w);
  *a1 = *a2 = ksl_vec3(0.0, 0.0, 0.0);
  ksl_vec3_t r11 = *a1, r22 = *a1, r12 = *a1;
  for(int l = 0; l < 16; l++) {
    ksl_axpy_vv(w.x[l], &e[l], a1);
    ksl_axpy_vv(w.y[l], &e[l], a2);
    ksl_axpy_vv(w.xx[l], &e[l], &r11);
    ksl_axpy_vv(w.yy[l], &e[l], &r22);
    ksl_axpy_vv(w.xy[l], &e[l], &r12);
  }
  ksl_vec3_t c;
  ksl_cross_vv(a1, a2, &c);
  const double area = ksl_vec3_l2norm(&c);
  ksl_product_av(1.0 / area, &c, normal);
  b[0] = ksl_dot_vv(normal, &r11);
  b[1] = ksl_dot_vv(normal, &r22);
  b[2] = ksl_dot_vv(normal, &r12);
  /* n_,a = (I - n n) c_,a / |c| */
  ksl_vec3_t c1, c2, temp;
  ksl_cross_vv(&r11, a2, &c1);
  ksl_cross_vv(a1, &r12, &temp);
  ksl_axpy_vv(1.0, &temp, &c1);
  ksl_cross_vv(&r12, a2, &c2);
  ksl_cross_vv(a1, &r22, &temp);
  ksl_axpy_vv(1.0, &temp, &c2);
  *n1 = c1;
  ksl_axpy_vv(-ksl_dot_vv(normal, &c1), normal, n1);
  ksl_vec3_scale(n1, 1.0 / area);
  *n2 = c2;
  ksl_axpy_vv(-ksl_dot_vv(normal, &c2), normal, n2);
  ksl_vec3_scale(n2, 1.0 / area);
}

void shift::core::body::Ancf::LayeredFaceStresses(
  unsigned int k, size_t count, const double* xi, const double* zeta,
  const int* side, const double* eta, double* stress) const {
  if(!bicubic_) {
    throw shift::core::Exception("body " + get_name() +
                                 ": LayeredFaceStresses needs a bicubic "
                                 "layered shell");
  }
  const std::vector<double> zero(get_elastic_count(), 0.0);
  ksl_vec3_t e[20], rest[20];
  BicubicElementCoordinates(k, eta, nullptr, e, nullptr);
  BicubicElementCoordinates(k, zero.data(), nullptr, rest, nullptr);
  double tying[kBicubicTying];
  BicubicMembraneTying(k, e, tying, nullptr);
  for(size_t p = 0; p < count; p++) {
    BicubicPoint point;
    ksl_vec3_t a1, a2, normal, n1, n2;
    BicubicBasis(rest, xi[p], zeta[p], &a1, &a2, &normal, &n1, &n2, point.b);
    double strain[9];
    BicubicStrains(k, xi[p], zeta[p], point, e, tying, nullptr, strain,
                   nullptr);
    /* the face's layer, and its natural strains at the face, to its axes */
    const LayeredLayer& layer =
      LayeredLayerOf(k, side[p] > 0 ? LayeredLayerCount(k) - 1u : 0u);
    const double z = side[p] > 0 ? layer.z1 : layer.z0;
    ksl_axpy_vv(z, &n1, &a1);
    ksl_axpy_vv(z, &n2, &a2);
    double b[9], T[36];
    LayeredBeta(a1, a2, normal, layer.angle, b);
    LayeredStrainTransform(b, T);
    const double natural[6] = {strain[0] + z * strain[3],
                               strain[1] + z * strain[4],
                               strain[2] + z * strain[5],
                               strain[8],
                               strain[6],
                               strain[7]};
    const int in_plane[3] = {0, 1, 2}, shear[2] = {4, 5};
    double Q[9], G[4];
    const double stretch = LayeredPlaneStress(layer.E, Q, G);
    double plane[3] = {}, transverse[2] = {};
    for(int i = 0; i < 3; i++) {
      for(int j = 0; j < 3; j++) {
        plane[i] += T[6 * in_plane[i] + in_plane[j]] * natural[in_plane[j]];
      }
    }
    for(int i = 0; i < 2; i++) {
      for(int j = 0; j < 2; j++) {
        transverse[i] += T[6 * shear[i] + shear[j]] * natural[shear[j]];
      }
    }
    /* the stress in the layer's axes, a symmetric tensor */
    double s11 = 0.0, s22 = 0.0, s12 = 0.0;
    for(int j = 0; j < 3; j++) {
      s11 += Q[j] * plane[j];
      s22 += Q[3 + j] * plane[j];
      s12 += Q[6 + j] * plane[j];
    }
    const double s13 = G[0] * transverse[0] + G[1] * transverse[1];
    const double s23 = G[2] * transverse[0] + G[3] * transverse[1];
    const double local[3][3] = {{s11, s12, s13},
                                {s12, s22, s23},
                                {s13, s23, stretch * natural[3]}};
    /* sum_ij s_ij A_i A_j, the axes in the origin's coordinates */
    ksl_vec3_t axes[3], axes_o[3];
    LayeredAxes(a1, a2, layer.angle, axes);
    for(int i = 0; i < 3; i++) {
      ksl_product_drv(&d_or_.R, &axes[i], &axes_o[i]);
    }
    const int pair[6][2] = {{0, 0}, {1, 1}, {2, 2}, {0, 1}, {1, 2}, {2, 0}};
    for(int c = 0; c < 6; c++) {
      double value = 0.0;
      for(int i = 0; i < 3; i++) {
        for(int j = 0; j < 3; j++) {
          value += local[i][j] * axes_o[i].at[pair[c][0]] *
                   axes_o[j].at[pair[c][1]];
        }
      }
      stress[6 * p + size_t(c)] = value;
    }
  }
}

void shift::core::body::Ancf::BicubicStress(const BicubicPoint& point,
                                            const double strain[9],
                                            double stress[9]) {
  for(int i = 0; i < 3; i++) {
    stress[i] = 0.0;
    stress[3 + i] = 0.0;
    for(int j = 0; j < 3; j++) {
      stress[i] += point.A[3 * i + j] * strain[j] +
                   point.B[3 * i + j] * strain[3 + j];
      stress[3 + i] += point.B[3 * i + j] * strain[j] +
                       point.D[3 * i + j] * strain[3 + j];
    }
  }
  stress[6] = point.S[0] * strain[6] + point.S[1] * strain[7];
  stress[7] = point.S[2] * strain[6] + point.S[3] * strain[7];
  stress[8] = point.k * strain[8];
}

double shift::core::body::Ancf::BicubicElementForces(unsigned int k,
                                                     const double* eta,
                                                     const double* eta_dot,
                                                     double* bias_e) const {
  ksl_vec3_t e[20], e_dot[20];
  const bool damped = bias_e && eta_dot && beta_ > 0.0;
  BicubicElementCoordinates(k, eta, damped ? eta_dot : nullptr, e,
                            damped ? e_dot : nullptr);
  double q[60] = {};
  double energy = 0.0;
  double tying[kBicubicTying], tying_gradient[kBicubicTying][48];
  BicubicMembraneTying(k, e, tying, tying_gradient);
  for(int g = 0; g < kBicubicPerElement; g++) {
    {
      const BicubicPoint& point =
        bicubic_points_[size_t(k) * kBicubicPerElement + size_t(g)];
      double strain[9], gradient[540], stress[9];
      BicubicStrains(k, point.xi, point.zeta, point, e, tying, tying_gradient,
                     strain, gradient);
      BicubicStress(point, strain, stress);
      for(int i = 0; i < 9; i++) {
        energy += 0.5 * point.weight * strain[i] * stress[i];
      }
      if(!bias_e) {
        continue;
      }
      if(damped) {
        double total[9];
        for(int i = 0; i < 9; i++) {
          double rate = 0.0;
          for(int col = 0; col < 60; col++) {
            rate += gradient[60 * i + col] * e_dot[col / 3].at[col % 3];
          }
          total[i] = strain[i] + beta_ * rate;
        }
        BicubicStress(point, total, stress);
      }
      for(int i = 0; i < 9; i++) {
        const double weighted = point.weight * stress[i];
        for(int col = 0; col < 60; col++) {
          q[col] += gradient[60 * i + col] * weighted;
        }
      }
    }
  }
  if(bias_e) {
    unsigned int corner[4];
    ShellCorners(k, corner);
    for(int c = 0; c < 4; c++) {
      for(const Entry& entry : node_entries_[corner[c]]) {
        const int vector =
          entry.component < 12 ? 4 * c + entry.component / 3 : 16 + c;
        bias_e[entry.j] -=
          entry.coefficient * q[3 * vector + entry.component % 3];
      }
    }
  }
  return energy;
}

shift::core::SparseSymmetric
shift::core::body::Ancf::BicubicRestStiffness(unsigned int count) const {
  /* at rest the strains vanish, so the Hessian of U is sum w B^T C B over
  the strains' gradients B */
  SparseSymmetric K = ElementPattern(count);
  const std::vector<double> zero(count, 0.0);
  for(unsigned int k = 0; k < shell_nx_ * shell_ny_; k++) {
    ksl_vec3_t e[20];
    BicubicElementCoordinates(k, zero.data(), nullptr, e, nullptr);
    std::vector<double> element(60 * 60, 0.0);
    double tying[kBicubicTying], tying_gradient[kBicubicTying][48];
    BicubicMembraneTying(k, e, tying, tying_gradient);
    for(int g = 0; g < kBicubicPerElement; g++) {
      {
        const BicubicPoint& point =
          bicubic_points_[size_t(k) * kBicubicPerElement + size_t(g)];
        double strain[9], gradient[540];
        BicubicStrains(k, point.xi, point.zeta, point, e, tying,
                       tying_gradient, strain, gradient);
        for(int b = 0; b < 60; b++) {
          double column[9], stress[9];
          for(int i = 0; i < 9; i++) {
            column[i] = gradient[60 * i + b];
          }
          BicubicStress(point, column, stress);
          for(int a = 0; a < 60; a++) {
            double value = 0.0;
            for(int i = 0; i < 9; i++) {
              value += gradient[60 * i + a] * stress[i];
            }
            element[size_t(60 * a + b)] += point.weight * value;
          }
        }
      }
    }
    unsigned int corner[4];
    ShellCorners(k, corner);
    struct Dof {
      int column;
      const Entry* entry;
    };
    std::vector<Dof> dofs;
    for(int c = 0; c < 4; c++) {
      for(const Entry& entry : node_entries_[corner[c]]) {
        const int vector =
          entry.component < 12 ? 4 * c + entry.component / 3 : 16 + c;
        dofs.push_back({3 * vector + entry.component % 3, &entry});
      }
    }
    for(const Dof& p : dofs) {
      for(const Dof& s : dofs) {
        K.Add(p.entry->j, s.entry->j,
              p.entry->coefficient * s.entry->coefficient *
                element[size_t(60 * p.column + s.column)]);
      }
    }
  }
  return K;
}

void shift::core::body::Ancf::BuildBicubicShell(
  Frame* reference, const std::vector<FrameUse>& uses,
  const std::vector<ksl_vec3_t>& node_positions,
  const std::vector<bool>& clamped, unsigned int stacks) {
  const std::string& name = get_name();
  auto fail = [&](const std::string& message) {
    throw shift::core::Exception("ANCF body '" + name + "': " + message);
  };
  const unsigned int nodes = (unsigned int)node_positions.size();
  const unsigned int elements = shell_nx_ * shell_ny_;

  /* the undeformed nodes in r: r, r_x, r_y, r_xy and the director, the unit
  normal */
  shell_rest_r_.assign(nodes, {});
  bicubic_director_r_.assign(nodes, ksl_vec3(0.0, 0.0, 0.0));
  for(unsigned int i = 0; i < nodes; i++) {
    ksl_product_dinvv(&d_or_, &shell_rest_o_[i][0], &shell_rest_r_[i][0]);
    for(int kind = 1; kind < 4; kind++) {
      ksl_product_drinvv(&d_or_.R, &shell_rest_o_[i][size_t(kind)],
                         &shell_rest_r_[i][size_t(kind)]);
    }
    ksl_product_drinvv(&d_or_.R, &shell_rest_normal_o_[i],
                       &bicubic_director_r_[i]);
  }

  /* the elastic coordinates: all fifteen of every node but the clamped
  edge's and the root's. A clamped edge's node keeps only the slope across
  the edge: its r_xy held, the slope between the nodes follows theirs, which
  the shear holds (with r_xy free it would turn between the nodes, where
  the nodal shear does not see it); the root keeps r_xy and, unless
  clamped_root, the stretch
  of r_x along its direction, r_y in the undeformed tangent plane and the
  stretch of d. They are lengths: the slopes' changes times the elements'
  sides, d's times the thickness */
  const double scale[5] = {1.0, 1.0 / shell_hx_, 1.0 / shell_hy_,
                           1.0 / (shell_hx_ * shell_hy_), 1.0 / thickness_};
  const bool across_x = !clamped_edge_.empty() && clamped_edge_[0] == 'x';
  node_entries_.assign(nodes, {});
  unsigned int n = 0;
  auto add_kind = [&](unsigned int i, int kind) {
    for(int c = 0; c < 3; c++) {
      node_entries_[i].push_back(
        {3 * kind + c, n + (unsigned int)c, scale[kind]});
    }
    n += 3;
  };
  for(unsigned int i = 0; i < nodes; i++) {
    if(clamped[i]) {
      add_kind(i, across_x ? 1 : 2);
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
        const ksl_vec3_t& d = bicubic_director_r_[i];
        for(int c = 0; c < 3; c++) {
          node_entries_[i].push_back(
            {12 + c, n, scale[4] * d.at[c] / ksl_vec3_l2norm(&d)});
        }
        n++;
      }
      add_kind(i, 3);
      continue;
    }
    for(int kind = 0; kind < 5; kind++) {
      add_kind(i, kind);
    }
  }

  /* the corners' shears and stretch at rest */
  bicubic_tying_rest_.assign(elements, {});
  for(unsigned int k = 0; k < elements; k++) {
    unsigned int corner[4];
    ShellCorners(k, corner);
    for(int c = 0; c < 4; c++) {
      const std::array<ksl_vec3_t, 4>& v = shell_rest_r_[corner[c]];
      const ksl_vec3_t& d = bicubic_director_r_[corner[c]];
      bicubic_tying_rest_[k][size_t(3 * c)] = ksl_dot_vv(&v[1], &d);
      bicubic_tying_rest_[k][size_t(3 * c + 1)] = ksl_dot_vv(&v[2], &d);
      bicubic_tying_rest_[k][size_t(3 * c + 2)] = 0.5 * ksl_dot_vv(&d, &d);
    }
  }

  /* the in-plane points: the metric and curvatures at rest, and the layers
  integrated through the thickness, each in plane stress, transformed from
  its axes to the natural strains by the basis a_a + z n_,a at its two
  Gauss points */
  const std::vector<double> zero(n, 0.0);
  const int per_element = kBicubicPerElement;
  /* the membrane strains at the tying points at rest */
  bicubic_membrane_rest_.assign(elements, {});
  for(unsigned int k = 0; k < elements; k++) {
    ksl_vec3_t e[20];
    BicubicElementCoordinates(k, zero.data(), nullptr, e, nullptr);
    double tying[kBicubicTying], tying_gradient[kBicubicTying][48];
    BicubicMembraneTying(k, e, tying, tying_gradient);
    for(int t = 0; t < kBicubicTying; t++) {
      bicubic_membrane_rest_[k][size_t(t)] = tying[t];
    }
  }
  bicubic_points_.assign(size_t(elements) * kBicubicPerElement,
                         BicubicPoint{});
  for(unsigned int k = 0; k < elements; k++) {
    ksl_vec3_t e[20];
    BicubicElementCoordinates(k, zero.data(), nullptr, e, nullptr);
    for(int g = 0; g < kBicubicPerElement; g++) {
      {
        BicubicPoint& point =
          bicubic_points_[size_t(k) * kBicubicPerElement + size_t(g)];
        point.xi = kMassXi[g / kBicubicPoints];
        point.zeta = kMassXi[g % kBicubicPoints];
        point.weight = kMassWeight[g / kBicubicPoints] *
                       kMassWeight[g % kBicubicPoints] * shell_hx_ *
                       shell_hy_;
        ksl_vec3_t a1, a2, normal, n1, n2;
        BicubicBasis(e, point.xi, point.zeta, &a1, &a2, &normal, &n1, &n2,
                     point.b);
        for(int m = 0; m < 9; m++) {
          point.A[m] = point.B[m] = point.D[m] = 0.0;
        }
        for(int m = 0; m < 4; m++) {
          point.S[m] = 0.0;
        }
        point.k = 0.0;
        for(unsigned int l = 0; l < LayeredLayerCount(k); l++) {
          const LayeredLayer& layer = LayeredLayerOf(k, l);
          /* in plane stress, with the transverse shears and the stretch */
          const int in_plane[3] = {0, 1, 2}, shear[2] = {4, 5};
          double Q[9], G[4];
          const double stretch = LayeredPlaneStress(layer.E, Q, G);
          const double half = 0.5 * (layer.z1 - layer.z0);
          const double middle = 0.5 * (layer.z0 + layer.z1);
          for(int g = 0; g < 2; g++) {
            const double z = middle + (g ? kLayeredGauss : -kLayeredGauss) * half;
            ksl_vec3_t base1 = a1, base2 = a2;
            ksl_axpy_vv(z, &n1, &base1);
            ksl_axpy_vv(z, &n2, &base2);
            double b[9], T[36];
            const double det = LayeredBeta(base1, base2, normal, layer.angle, b);
            if(!(det > 0.0)) {
              fail("element " + std::to_string(k) +
                   " is inverted through its thickness (the thickness is "
                   "more than the diameter of the surface's curvature)");
            }
            LayeredStrainTransform(b, T);
            const double weight = half * det;
            /* Q_n = T_p^T Q T_p, S_n = T_s^T G T_s */
            for(int i = 0; i < 3; i++) {
              for(int j = 0; j < 3; j++) {
                double value = 0.0;
                for(int p = 0; p < 3; p++) {
                  for(int r = 0; r < 3; r++) {
                    value += T[6 * in_plane[p] + in_plane[i]] * Q[3 * p + r] *
                             T[6 * in_plane[r] + in_plane[j]];
                  }
                }
                point.A[3 * i + j] += weight * value;
                point.B[3 * i + j] += weight * z * value;
                point.D[3 * i + j] += weight * z * z * value;
              }
            }
            for(int i = 0; i < 2; i++) {
              for(int j = 0; j < 2; j++) {
                double value = 0.0;
                for(int p = 0; p < 2; p++) {
                  for(int r = 0; r < 2; r++) {
                    value += T[6 * shear[p] + shear[i]] * G[2 * p + r] *
                             T[6 * shear[r] + shear[j]];
                  }
                }
                point.S[2 * i + j] += weight * value;
              }
            }
            point.k += weight * stretch;
          }
        }
      }
    }
  }

  /* the mass points: four by four by two Gauss points through each layer
  of each element, of r + z d, which integrate the consistent mass exactly,
  the thickness's inertia with it */
  const size_t pairs = layered_element_pairs_[elements];
  const size_t point_count = pairs * size_t(per_element) * 2;
  std::vector<ksl_vec3_t> positions(point_count);
  std::vector<double> masses(point_count, 0.0);
  ksl_mat3x3_t none;
  for(int col = 0; col < 3; col++) {
    for(int row = 0; row < 3; row++) {
      none.at[col][row] = 0.0;
    }
  }
  std::vector<ksl_mat3x3_t> rotary(point_count, none);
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
    for(unsigned int l = 0; l < LayeredLayerCount(k); l++) {
      const LayeredLayer& layer = LayeredLayerOf(k, l);
      const double half = 0.5 * (layer.z1 - layer.z0);
      const double middle = 0.5 * (layer.z0 + layer.z1);
      for(int gx = 0; gx < kBicubicPoints; gx++) {
        for(int gy = 0; gy < kBicubicPoints; gy++) {
          ShellWeights w;
          ShellWeightsAt(kMassXi[gx], kMassXi[gy], &w);
          double s[4], s_x[4], s_y[4];
          BicubicBilinear(kMassXi[gx], kMassXi[gy], shell_hx_, shell_hy_, s,
                          s_x, s_y);
          for(int g = 0; g < 2; g++) {
            const size_t p =
              ((layered_element_pairs_[k] + l) * size_t(per_element) +
               size_t(gx * kBicubicPoints + gy)) *
                2 +
              size_t(g);
            const double z =
              middle + (g ? kLayeredGauss : -kLayeredGauss) * half;
            ksl_vec3_t x = ksl_vec3(0.0, 0.0, 0.0), x_x = x, x_y = x, x_z = x;
            for(int c = 0; c < 4; c++) {
              for(int kind = 0; kind < 4; kind++) {
                const ksl_vec3_t& v = shell_rest_o_[corner[c]][size_t(kind)];
                ksl_axpy_vv(w.v[4 * c + kind], &v, &x);
                ksl_axpy_vv(w.x[4 * c + kind], &v, &x_x);
                ksl_axpy_vv(w.y[4 * c + kind], &v, &x_y);
              }
              const ksl_vec3_t& d = shell_rest_normal_o_[corner[c]];
              ksl_axpy_vv(z * s[c], &d, &x);
              ksl_axpy_vv(z * s_x[c], &d, &x_x);
              ksl_axpy_vv(z * s_y[c], &d, &x_y);
              ksl_axpy_vv(s[c], &d, &x_z);
            }
            ksl_vec3_t cross;
            ksl_cross_vv(&x_y, &x_z, &cross);
            const double det = ksl_dot_vv(&x_x, &cross);
            positions[p] = x;
            masses[p] = layer.density * kMassWeight[gx] * kMassWeight[gy] *
                        shell_hx_ * shell_hy_ * half * det;
            total_mass += masses[p];
            for(int c = 0; c < 4; c++) {
              for(const Entry& entry : node_entries_[corner[c]]) {
                const double weight = entry.component < 12
                                        ? w.v[4 * c + entry.component / 3]
                                        : z * s[c];
                AddShape(&shapes[p], entry.j, weight * entry.coefficient,
                         axis_o[entry.component % 3]);
              }
            }
          }
        }
      }
    }
  }

  /* the stiffness at rest, and the damping from the lowest frequency */
  SparseSymmetric stiffness = BicubicRestStiffness(n);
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

  /* the node frames turn with their nodes' slopes, as on the thin shell */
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
     << " bicubic layered shell elements of " << shell_hx_ << " x "
     << shell_hy_ << ", " << layered_layers_.size() << " layers in " << stacks
     << " stacks, thickness up to " << thickness_
     << (closed_ ? ", closed around its axis" : "") << ", root node " << root_
     << ", " << n << " elastic coordinates, mass " << total_mass;
  SHIFT_DEBUG(ss.str());
}

} // namespace body
} // namespace core
} // namespace shift
