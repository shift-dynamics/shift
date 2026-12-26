#include "shift/core/force_module/vegetation_shape.h"

#include <algorithm>
#include <cmath>

/* h(u) = 3u^2 - 2u^3 */
static double Profile(double u) {
  return u * u * (3.0 - 2.0 * u);
}

/* int_a^b cos(psi h(u)) du and int_a^b sin(psi h(u)) du by Simpson's rule
over panels (even) */
static void Integrals(double psi, double a, double b, int panels, double& c,
                      double& s) {
  const double h = (b - a) / panels;
  c = s = 0.0;
  for(int k = 0; k <= panels; k++) {
    const double w = (k == 0 || k == panels) ? 1.0 : (k % 2 ? 4.0 : 2.0);
    const double phi = psi * Profile(a + k * h);
    c += w * std::cos(phi);
    s += w * std::sin(phi);
  }
  c *= h / 3.0;
  s *= h / 3.0;
}

/* v turned by angle about the unit vector n (Rodrigues) */
static ksl_vec3_t Turned(const ksl_vec3_t& n, double angle,
                         const ksl_vec3_t& v) {
  const double co = std::cos(angle), si = std::sin(angle);
  ksl_vec3_t nv;
  ksl_cross_vv(&n, &v, &nv);
  const double along = ksl_dot_vv(&n, &v) * (1.0 - co);
  ksl_vec3_t out;
  for(int k = 0; k < 3; k++) {
    out.at[k] = v.at[k] * co + nv.at[k] * si + n.at[k] * along;
  }
  return out;
}

double shift::core::vegetation::ChordAngle(double tip_slope) {
  double c = 0.0, s = 0.0;
  Integrals(tip_slope, 0.0, 1.0, 64, c, s);
  return std::atan2(s, c);
}

double shift::core::vegetation::TipSlope(double chord_angle) {
  if(!(chord_angle > 0.0)) {
    return 0.0;
  }
  const double target = std::min(chord_angle, 1.5);
  /* the chord turns half as far as the tip at small angles, and less than
  that as it bends further */
  double lo = 0.0, hi = 2.0 * target;
  while(ChordAngle(hi) < target && hi < 2.0 * M_PI) {
    lo = hi;
    hi *= 1.5;
  }
  for(int k = 0; k < 60; k++) {
    const double mid = 0.5 * (lo + hi);
    if(ChordAngle(mid) < target) {
      lo = mid;
    } else {
      hi = mid;
    }
  }
  return 0.5 * (lo + hi);
}

void shift::core::vegetation::MakeCurve(const Member& member, double theta_1,
                                        double theta_2, Curve& curve) {
  ksl_vec3_t theta;
  for(int k = 0; k < 3; k++) {
    theta.at[k] = theta_1 * member.side.at[k] + theta_2 * member.other.at[k];
  }
  curve.angle = ksl_vec3_l2norm(&theta);
  const int n = kCurveSamples;
  if(!(curve.angle > 1e-12)) {
    curve.angle = curve.tip_slope = 0.0;
    curve.normal = member.side;
    ksl_cross_vv(&curve.normal, &member.axis, &curve.sideways);
    for(int k = 0; k <= n; k++) {
      curve.c[k] = double(k) / n;
      curve.s[k] = 0.0;
    }
    return;
  }
  for(int k = 0; k < 3; k++) {
    curve.normal.at[k] = theta.at[k] / curve.angle;
  }
  ksl_cross_vv(&curve.normal, &member.axis, &curve.sideways);
  curve.tip_slope = TipSlope(curve.angle);
  curve.c[0] = curve.s[0] = 0.0;
  for(int k = 0; k < n; k++) {
    double c = 0.0, s = 0.0;
    Integrals(curve.tip_slope, double(k) / n, double(k + 1) / n, 8, c, s);
    curve.c[k + 1] = curve.c[k] + c;
    curve.s[k + 1] = curve.s[k] + s;
  }
}

void shift::core::vegetation::CurvePoint(const Member& member,
                                         const Curve& curve, double u,
                                         ksl_vec3_t& point, double& turn) {
  const double L = member.length;
  const double psi = curve.tip_slope;
  double c = 0.0, s = 0.0;
  if(u <= 0.0) {
    c = u;
    turn = 0.0;
  } else if(u >= 1.0) {
    const int n = kCurveSamples;
    c = curve.c[n] + (u - 1.0) * std::cos(psi);
    s = curve.s[n] + (u - 1.0) * std::sin(psi);
    turn = psi;
  } else {
    const int n = kCurveSamples;
    const int k = std::min(int(u * n), n - 1);
    const double h = 1.0 / n;
    const double t = (u - k * h) / h;
    const double t2 = t * t, t3 = t2 * t;
    const double h00 = 2.0 * t3 - 3.0 * t2 + 1.0, h10 = t3 - 2.0 * t2 + t;
    const double h01 = -2.0 * t3 + 3.0 * t2, h11 = t3 - t2;
    const double phi0 = psi * Profile(k * h), phi1 = psi * Profile((k + 1) * h);
    c = h00 * curve.c[k] + h10 * h * std::cos(phi0) + h01 * curve.c[k + 1] +
        h11 * h * std::cos(phi1);
    s = h00 * curve.s[k] + h10 * h * std::sin(phi0) + h01 * curve.s[k + 1] +
        h11 * h * std::sin(phi1);
    turn = psi * Profile(u);
  }
  for(int k = 0; k < 3; k++) {
    point.at[k] = member.base.at[k] +
                  L * (c * member.axis.at[k] + s * curve.sideways.at[k]);
  }
}

void shift::core::vegetation::Bent(const Member& member, const Curve& curve,
                                   const ksl_vec3_t& x, ksl_vec3_t& moved) {
  ksl_vec3_t r;
  ksl_subtract_vv(&x, &member.base, &r);
  const double along = ksl_dot_vv(&r, &member.axis);
  for(int k = 0; k < 3; k++) {
    r.at[k] -= along * member.axis.at[k];
  }
  ksl_vec3_t point;
  double turn = 0.0;
  CurvePoint(member, curve, along / member.length, point, turn);
  const ksl_vec3_t section = Turned(curve.normal, turn, r);
  ksl_add_vv(&point, &section, &moved);
}

double shift::core::vegetation::Weight(const Member& member,
                                       const ksl_vec3_t& x) {
  ksl_vec3_t r;
  ksl_subtract_vv(&x, &member.base, &r);
  const double along = ksl_dot_vv(&r, &member.axis);
  for(int k = 0; k < 3; k++) {
    r.at[k] -= along * member.axis.at[k];
  }
  /* all of it within the foliage's reach (radius), none beyond the blend;
  between them the quintic smoothstep, whose slope and curvature vanish at
  both ends (C2) */
  const double outer = member.blend_radius;
  const double inner = member.radius < outer ? member.radius : 0.5 * outer;
  const double rho = ksl_vec3_l2norm(&r);
  if(rho <= inner) {
    return 1.0;
  }
  if(rho >= outer) {
    return 0.0;
  }
  const double q = (rho - inner) / (outer - inner);
  return 1.0 - q * q * q * (10.0 + q * (-15.0 + 6.0 * q));
}

void shift::core::vegetation::Deform(const std::vector<Member>& members,
                                     const std::vector<Curve>& curves,
                                     const ksl_vec3_t& x, ksl_vec3_t& moved) {
  ksl_vec3_t sum = {{0.0, 0.0, 0.0}};
  double total = 0.0;
  for(size_t i = 0; i < members.size() && i < curves.size(); i++) {
    if(!(curves[i].angle > 0.0)) {
      continue;
    }
    const double w = Weight(members[i], x);
    if(w <= 0.0) {
      continue;
    }
    ksl_vec3_t bent;
    Bent(members[i], curves[i], x, bent);
    for(int k = 0; k < 3; k++) {
      sum.at[k] += w * (bent.at[k] - x.at[k]);
    }
    total += w;
  }
  constexpr double kDelta = 0.02;
  const double divisor =
    0.5 * (1.0 + total +
           std::sqrt((total - 1.0) * (total - 1.0) + kDelta * kDelta));
  for(int k = 0; k < 3; k++) {
    moved.at[k] = x.at[k] + sum.at[k] / divisor;
  }
}

void shift::core::vegetation::DeformJacobian(
  const std::vector<Member>& members, const std::vector<Curve>& curves,
  const ksl_vec3_t& x, double step, ksl_vec3_t& moved,
  ksl_vec3_t jacobian[3]) {
  Deform(members, curves, x, moved);
  for(int c = 0; c < 3; c++) {
    ksl_vec3_t plus = x, minus = x, a, b;
    plus.at[c] += step;
    minus.at[c] -= step;
    Deform(members, curves, plus, a);
    Deform(members, curves, minus, b);
    for(int k = 0; k < 3; k++) {
      jacobian[c].at[k] = (a.at[k] - b.at[k]) / (2.0 * step);
    }
  }
}
