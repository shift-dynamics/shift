#include "shift/gui/tire_conform.h"

#include <algorithm>
#include <cmath>

/* the smoothstep of x clamped to [0, 1]: C1, 0 and 1 at its ends */
/* the radial weight of a vertex at q, 0 at the bead to 1 at the tread: q
itself past a quarter of the way, so that a tread moved toward the axis by
up to the sidewall's height compresses the carcass under it and no vertex
of its inner surface reaches inside the bead; from the bead, q times the
smoothstep over that quarter, so that the weight and its slope are 0 at the
bead and the sidewall leaves the rigid rim without a crease */
static double RadialWeight(double q) {
  if(!(q > 0.0)) {
    return 0.0;
  }
  if(q >= 1.0) {
    return 1.0;
  }
  const double s = std::min(q / 0.25, 1.0);
  return q * s * s * (3.0 - 2.0 * s);
}

/* the share of the lift onto the ground of a node or vertex whose
direction from the axis is at facing (the cosine) to the ground's down: 0
where it faces the ground at 0.05 or less (side on), smoothly to 1 at 0.2,
so that the lift, which divides by facing, does not switch on in a step */
static double FacingRamp(double facing) {
  const double x = std::clamp((facing - 0.05) / 0.15, 0.0, 1.0);
  return x * x * (3.0 - 2.0 * x);
}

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

/* the weights of the nodes across, count of them evenly from y = -1 to 1,
at y: the Catmull-Rom spline clamped at the edges (the end nodes repeated),
the node before the span at first and the weights in w */
static void AcrossWeights(double y, int count, int& first, double w[4]) {
  if(count < 2) {
    first = 0;
    w[0] = 0.0;
    w[1] = 1.0;
    w[2] = w[3] = 0.0;
    return;
  }
  const double f =
    std::clamp((y + 1.0) * 0.5 * double(count - 1), 0.0, double(count - 1));
  const int i = std::min(int(std::floor(f)), count - 2);
  first = i - 1;
  CatmullRomWeights(f - double(i), w);
}

shift::gui::TireConformShape shift::gui::MakeTireConformShape(
  const std::vector<ksl_vec3_t>& rest, double unloaded_radius,
  double rim_radius, double bulge, int nodes, int across, double bead) {
  TireConformShape shape;
  shape.nodes = std::max(nodes, 8);
  shape.across_count = std::max(across, 1);
  shape.unloaded_radius = unloaded_radius;
  shape.rim_radius =
    rim_radius > 0.0 ? rim_radius : 0.6 * unloaded_radius;
  shape.bulge = bulge;
  shape.bead = std::max(bead, 0.0);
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
    /* 0 out to the bead, C1 (smoothstep) to 1 at the tread: the rim and
    the bead's flange rigid, the sidewall blended without a crease */
    const double q =
      (r - ri - shape.bead) / std::max(height - shape.bead, 1e-6);
    shape.weight[v] = float(RadialWeight(q));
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
  const double y =
    shape.across_count > 1
      ? -1.0 + 2.0 * double(j) / double(shape.across_count - 1)
      : 0.0;
  return ksl_vec3(shape.unloaded_radius * std::cos(phi),
                  shape.middle + y * shape.half_width,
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
  const int n = shape.nodes, m = shape.across_count;
  t.assign(size_t(m * n), 0.0);
  v.assign(size_t(m * n), 0.0);
  if(!contact.in_contact) {
    return;
  }
  const double r0 = shape.unloaded_radius;
  const double eps = 2e-3 * r0;
  const double most = 0.9 * (r0 - shape.rim_radius);
  const bool shaped = contact.node_ground.size() == size_t(m * n);
  for(int i = 0; i < n; i++) {
    const double phi = 2.0 * M_PI * double(i) / double(n);
    const ksl_vec3_t u = ksl_vec3(std::cos(phi), 0.0, std::sin(phi));
    const double facing = ksl_dot_vv(&u, &contact.down);
    if(facing < 0.05) {
      continue;
    }
    for(int j = 0; j < m; j++) {
      const ksl_vec3_t q = TireConformNodePoint(shape, i, j);
      const double d =
        shaped ? contact.node_ground[size_t(m * i + j)] : contact.ground;
      const double e = ksl_dot_vv(&q, &contact.down) - d;
      t[size_t(m * i + j)] =
        FacingRamp(facing) * std::min(SmoothPositive(e, eps) / facing, most);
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
    for(int j = 0; j < m; j++) {
      const ksl_vec3_t q = TireConformNodePoint(shape, i, j);
      if(ksl_dot_vv(&q, &contact.down) < 0.0) {
        continue; // the top of the wheel, not the patch
      }
      const double xi = ksl_dot_vv(&q, &contact.heading) / a;
      v[size_t(m * i + j)] =
        sign * scale *
        TireBrushDeflection(xi, a, contact.slip_angle, contact.normal_force,
                            c, contact.friction);
    }
  }
}

void shift::gui::TireConformVertices(const TireConformShape& shape,
                                     const TireConformContact& contact,
                                     std::vector<float>& displacement) {
  if(!contact.in_contact) {
    displacement.assign(3 * shape.rest.size(), 0.f);
    return;
  }
  std::vector<double> t, v;
  TireConformNodes(shape, contact, t, v);
  /* the nodes' moves toward the axis and along the shear */
  const int n = shape.nodes, m = shape.across_count;
  std::vector<double> nodes(size_t(3 * n * m), 0.0);
  for(int i = 0; i < n; i++) {
    const double phi = 2.0 * M_PI * double(i) / double(n);
    const ksl_vec3_t u = ksl_vec3(std::cos(phi), 0.0, std::sin(phi));
    for(int j = 0; j < m; j++) {
      const size_t k = size_t(m * i + j);
      ksl_vec3_t d = ksl_vec3(0.0, 0.0, 0.0);
      ksl_axpy_vv(-t[k], &u, &d);
      ksl_axpy_vv(v[k], &contact.lateral, &d);
      for(int c = 0; c < 3; c++) {
        nodes[3 * k + size_t(c)] = d.at[c];
      }
    }
  }
  TireNodeVertices(shape, contact, nodes, displacement);
}

void shift::gui::TireNodeVertices(const TireConformShape& shape,
                                  const TireConformContact& contact,
                                  const std::vector<double>& nodes,
                                  std::vector<float>& displacement) {
  const size_t count = shape.rest.size();
  displacement.assign(3 * count, 0.f);
  const int n = shape.nodes, m = shape.across_count;
  if(nodes.size() < size_t(3 * n * m)) {
    return;
  }
  const bool shaped = contact.node_ground.size() == size_t(m * n);
  const double eps = 2e-3 * shape.unloaded_radius;
  for(size_t k = 0; k < count; k++) {
    double wa[4], wc[4];
    int first = 0;
    CatmullRomWeights(shape.along[k], wa);
    AcrossWeights(shape.across[k], m, first, wc);
    ksl_vec3_t dk = ksl_vec3(0.0, 0.0, 0.0);
    double gk = 0.0;
    for(int a = 0; a < 4; a++) {
      const int i = ((shape.span[k] - 1 + a) % n + n) % n;
      for(int b = 0; b < 4; b++) {
        if(wc[b] == 0.0) {
          continue;
        }
        const int j = std::clamp(first + b, 0, m - 1);
        const size_t node = size_t(m * i + j);
        const double w = wa[a] * wc[b];
        for(int c = 0; c < 3; c++) {
          dk.at[c] += w * nodes[3 * node + size_t(c)];
        }
        gk += w * (shaped ? contact.node_ground[node] : contact.ground);
      }
    }
    const double weight = shape.weight[k];
    const ksl_vec3_t& u = shape.direction[k];
    ksl_vec3_t move = ksl_vec3(0.0, 0.0, 0.0);
    ksl_axpy_vv(weight, &dk, &move);
    /* the sidewall bulges out by the radial move toward the axis */
    const double toward = -(dk.x * u.x + dk.z * u.z);
    move.y += shape.bulge * double(shape.side[k]) * std::max(toward, 0.0);
    /* anything left below the ground lifted onto it, along u */
    const double facing = ksl_dot_vv(&u, &contact.down);
    if(contact.in_contact && facing > 0.05) {
      ksl_vec3_t x = shape.rest[k];
      ksl_axpy_vv(1.0, &move, &x);
      const double e = ksl_dot_vv(&x, &contact.down) - gk;
      const double lift = SmoothPositive(e, eps);
      ksl_axpy_vv(-std::min(1.0, 4.0 * weight) * FacingRamp(facing) * lift /
                    facing,
                  &u, &move);
    }
    for(int c = 0; c < 3; c++) {
      displacement[3 * k + size_t(c)] = float(move.at[c]);
    }
  }
}
