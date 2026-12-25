#include "shift/gui/tire_conform.h"

#include <algorithm>
#include <cmath>

/* the smoothstep of x clamped to [0, 1]: C1, 0 and 1 at its ends */
static double SmoothStep(double x) {
  x = std::clamp(x, 0.0, 1.0);
  return x * x * (3.0 - 2.0 * x);
}

/* a smooth maximum of e and 0, within eps of it */
static double SmoothPositive(double e, double eps) {
  return 0.5 * (e + std::sqrt(e * e + eps * eps));
}

/* the weights of the points before, at, after and two after the start of a
span, at s (0 to 1) along it, of the uniform Catmull-Rom spline: C1, through
the points */
static void CatmullRomWeights(double s, double w[4]) {
  const double s2 = s * s, s3 = s2 * s;
  w[0] = 0.5 * (-s3 + 2.0 * s2 - s);
  w[1] = 0.5 * (3.0 * s3 - 5.0 * s2 + 2.0);
  w[2] = 0.5 * (-3.0 * s3 + 4.0 * s2 + s);
  w[3] = 0.5 * (s3 - s2);
}

/* the quadratic through the nodes at -1, 0 and 1 across, at y */
static void AcrossWeights(double y, double w[3]) {
  w[0] = 0.5 * y * (y - 1.0);
  w[1] = 1.0 - y * y;
  w[2] = 0.5 * y * (y + 1.0);
}

shift::gui::TireConformShape shift::gui::MakeTireConformShape(
  const std::vector<ksl_vec3_t>& rest, double unloaded_radius,
  double rim_radius, double bulge, int nodes) {
  TireConformShape shape;
  shape.nodes = std::max(nodes, 8);
  shape.unloaded_radius = unloaded_radius;
  shape.rim_radius =
    rim_radius > 0.0 ? rim_radius : 0.6 * unloaded_radius;
  shape.bulge = bulge;
  shape.rest = rest;
  const double r0 = shape.unloaded_radius, ri = shape.rim_radius;
  const double height = std::max(r0 - ri, 1e-6);
  /* the tread's middle and half width: of the vertices in the outer fifth
  of the sidewall's height */
  double low = 1e300, high = -1e300;
  for(const ksl_vec3_t& p : rest) {
    if(std::hypot(p.x, p.z) > ri + 0.8 * height) {
      low = std::min(low, p.y);
      high = std::max(high, p.y);
    }
  }
  if(!(high > low)) {
    for(const ksl_vec3_t& p : rest) {
      low = std::min(low, p.y);
      high = std::max(high, p.y);
    }
  }
  shape.middle = high > low ? 0.5 * (low + high) : 0.0;
  shape.half_width = high > low ? 0.5 * (high - low) : 0.0;
  const size_t count = rest.size();
  shape.span.resize(count);
  shape.along.resize(count);
  shape.across.resize(count);
  shape.weight.resize(count);
  shape.side.resize(count);
  shape.direction.resize(count);
  const double n = double(shape.nodes);
  for(size_t v = 0; v < count; v++) {
    const ksl_vec3_t& p = rest[v];
    const double r = std::hypot(p.x, p.z);
    double angle = std::atan2(p.z, p.x);
    if(angle < 0.0) {
      angle += 2.0 * M_PI;
    }
    const double f = angle / (2.0 * M_PI) * n;
    const int i = std::min(int(std::floor(f)), shape.nodes - 1);
    shape.span[v] = i;
    shape.along[v] = float(f - double(i));
    const double y = shape.half_width > 0.0
                       ? (p.y - shape.middle) / shape.half_width
                       : 0.0;
    shape.across[v] = float(std::clamp(y, -1.0, 1.0));
    const double q = (r - ri) / height;
    shape.weight[v] = float(SmoothStep(q));
    /* the sidewall: out past 0.6 of the half width, most halfway up */
    const double out = SmoothStep((std::fabs(y) - 0.6) / 0.4);
    shape.side[v] =
      float((y < 0.0 ? -1.0 : 1.0) * out *
            std::sin(M_PI * std::clamp(q, 0.0, 1.0)));
    shape.direction[v] =
      r > 1e-9 ? ksl_vec3(p.x / r, 0.0, p.z / r) : ksl_vec3(1.0, 0.0, 0.0);
  }
  return shape;
}

ksl_vec3_t shift::gui::TireConformNodePoint(const TireConformShape& shape,
                                            int i, int j) {
  const double phi = 2.0 * M_PI * double(i) / double(shape.nodes);
  return ksl_vec3(shape.unloaded_radius * std::cos(phi),
                  shape.middle + double(j - 1) * shape.half_width,
                  shape.unloaded_radius * std::sin(phi));
}

double shift::gui::TireBrushDeflection(double xi, double a, double slip_angle,
                                       double normal_force,
                                       double cornering_stiffness,
                                       double friction) {
  if(!(std::fabs(xi) < 1.0) || !(a > 0.0) || !(cornering_stiffness > 0.0)) {
    return 0.0;
  }
  const double adhesion = (1.0 - xi) * a * std::fabs(std::tan(slip_angle));
  const double sliding = 1.5 * friction * std::max(normal_force, 0.0) * a /
                         cornering_stiffness * (1.0 - xi * xi);
  return std::min(adhesion, sliding);
}

void shift::gui::TireConformNodes(const TireConformShape& shape,
                                  const TireConformContact& contact,
                                  std::vector<double>& t,
                                  std::vector<double>& v) {
  const int n = shape.nodes;
  t.assign(size_t(3 * n), 0.0);
  v.assign(size_t(3 * n), 0.0);
  if(!contact.in_contact) {
    return;
  }
  const double r0 = shape.unloaded_radius;
  const double eps = 2e-3 * r0;
  const double most = 0.9 * (r0 - shape.rim_radius);
  const bool shaped = contact.node_ground.size() == size_t(3 * n);
  for(int i = 0; i < n; i++) {
    const double phi = 2.0 * M_PI * double(i) / double(n);
    const ksl_vec3_t u = ksl_vec3(std::cos(phi), 0.0, std::sin(phi));
    const double facing = ksl_dot_vv(&u, &contact.down);
    if(facing < 0.05) {
      continue;
    }
    for(int j = 0; j < 3; j++) {
      const ksl_vec3_t q = TireConformNodePoint(shape, i, j);
      const double d =
        shaped ? contact.node_ground[size_t(3 * i + j)] : contact.ground;
      const double e = ksl_dot_vv(&q, &contact.down) - d;
      t[size_t(3 * i + j)] = std::min(SmoothPositive(e, eps) / facing, most);
    }
  }
  /* the shear along the patch, scaled so that c_p times its integral is the
  lateral force */
  const double deflection = r0 - contact.ground;
  const double a =
    std::sqrt(std::max(2.0 * r0 * deflection - deflection * deflection, 0.0));
  const double c = contact.cornering_stiffness;
  if(!(a > 1e-6) || !(c > 0.0) || contact.lateral_force == 0.0) {
    return;
  }
  const int samples = 64;
  double integral = 0.0; // of the deflection over xi in [-1, 1]
  for(int k = 0; k < samples; k++) {
    const double xi = -1.0 + (k + 0.5) * 2.0 / samples;
    integral += TireBrushDeflection(xi, a, contact.slip_angle,
                                    contact.normal_force, c, contact.friction);
  }
  integral *= 2.0 / samples;
  const double cp = c / (2.0 * a * a);
  if(!(integral > 0.0)) {
    return;
  }
  const double scale = std::fabs(contact.lateral_force) / (cp * a * integral);
  const double sign = contact.lateral_force > 0.0 ? 1.0 : -1.0;
  for(int i = 0; i < n; i++) {
    for(int j = 0; j < 3; j++) {
      const ksl_vec3_t q = TireConformNodePoint(shape, i, j);
      if(ksl_dot_vv(&q, &contact.down) < 0.0) {
        continue; // the top of the wheel, not the patch
      }
      const double xi = ksl_dot_vv(&q, &contact.heading) / a;
      v[size_t(3 * i + j)] =
        sign * scale *
        TireBrushDeflection(xi, a, contact.slip_angle, contact.normal_force,
                            c, contact.friction);
    }
  }
}

void shift::gui::TireConformVertices(const TireConformShape& shape,
                                     const TireConformContact& contact,
                                     std::vector<float>& displacement) {
  const size_t count = shape.rest.size();
  displacement.assign(3 * count, 0.f);
  if(!contact.in_contact) {
    return;
  }
  std::vector<double> t, v;
  TireConformNodes(shape, contact, t, v);
  const int n = shape.nodes;
  const bool shaped = contact.node_ground.size() == size_t(3 * n);
  const double eps = 2e-3 * shape.unloaded_radius;
  for(size_t k = 0; k < count; k++) {
    double wa[4], wc[3];
    CatmullRomWeights(shape.along[k], wa);
    AcrossWeights(shape.across[k], wc);
    double tk = 0.0, vk = 0.0, dk = 0.0;
    for(int a = 0; a < 4; a++) {
      const int i = ((shape.span[k] - 1 + a) % n + n) % n;
      for(int b = 0; b < 3; b++) {
        const size_t node = size_t(3 * i + b);
        const double w = wa[a] * wc[b];
        tk += w * t[node];
        vk += w * v[node];
        dk += w * (shaped ? contact.node_ground[node] : contact.ground);
      }
    }
    const double weight = shape.weight[k];
    const ksl_vec3_t& u = shape.direction[k];
    ksl_vec3_t move = ksl_vec3(0.0, 0.0, 0.0);
    ksl_axpy_vv(-weight * tk, &u, &move);
    ksl_axpy_vv(weight * vk, &contact.lateral, &move);
    move.y += shape.bulge * double(shape.side[k]) * tk;
    /* anything left below the ground lifted onto it, along u */
    const double facing = ksl_dot_vv(&u, &contact.down);
    if(facing > 0.05) {
      ksl_vec3_t x = shape.rest[k];
      ksl_axpy_vv(1.0, &move, &x);
      const double e = ksl_dot_vv(&x, &contact.down) - dk;
      const double lift = SmoothPositive(e, eps);
      ksl_axpy_vv(-std::min(1.0, 4.0 * weight) * lift / facing, &u, &move);
    }
    for(int c = 0; c < 3; c++) {
      displacement[3 * k + size_t(c)] = float(move.at[c]);
    }
  }
}
