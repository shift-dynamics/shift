#include "shift/gui/debris.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <utility>

void shift::gui::Debris::Clear(float gravity) {
  stones_.clear();
  std::fill(std::begin(next_), std::end(next_), 0);
  seed_ = 11;
  gravity_ = gravity;
}

float shift::gui::Debris::Random() {
  seed_ = seed_ * 1664525u + 1013904223u;
  return float(seed_ >> 8) * (1.f / 16777216.f);
}

float shift::gui::Debris::SettlingSpeed(float d, float gravity) {
  const float excess = kStoneDensity / 1.2f - 1.f; /* over air's density */
  const float viscosity = 1.5e-5f;                 /* kinematic, m^2/s */
  const float g = excess * gravity;
  return g * d * d / (18.f * viscosity + std::sqrt(0.75f * g * d * d * d));
}

float shift::gui::Debris::Share(const DebrisSizes& sizes, float d0,
                                float d1) {
  if(!(sizes.median > 0.f) || !(d1 > d0)) {
    return 0.f;
  }
  const float n = sizes.spread;
  const float d63 = sizes.median / std::pow(std::log(2.f), 1.f / n);
  // the distribution truncated at the largest, the top size: all of it
  // passes the largest, none is larger
  const auto passing = [&](float d) {
    return 1.f -
           std::exp(-std::pow(std::clamp(d, 0.f, sizes.largest) / d63, n));
  };
  const float all = passing(sizes.largest);
  return all > 0.f ? std::max(passing(d1) - passing(d0), 0.f) / all : 0.f;
}

float shift::gui::Debris::Diameter(const DebrisSizes& sizes, float u) {
  const float n = sizes.spread;
  const float d63 = sizes.median / std::pow(std::log(2.f), 1.f / n);
  const auto passing = [&](float d) {
    return 1.f - std::exp(-std::pow(d / d63, n));
  };
  const float f0 = passing(sizes.smallest), f1 = passing(sizes.largest);
  const float f = std::min(f0 + u * (f1 - f0), 0.999999f);
  return std::clamp(d63 * std::pow(-std::log(1.f - f), 1.f / n),
                    sizes.smallest, sizes.largest);
}

void shift::gui::Debris::Classes(const DebrisSizes& sizes,
                                 float per_kg[kSizes]) {
  const float all = Share(sizes, sizes.smallest, sizes.largest);
  for(int s = 0; s < kSizes; s++) {
    const float d0 =
      s == 0 ? sizes.smallest
             : std::max(sizes.smallest,
                        std::sqrt(kDiameters[s - 1] * kDiameters[s]));
    const float d1 =
      s == kSizes - 1
        ? sizes.largest
        : std::min(sizes.largest, std::sqrt(kDiameters[s] * kDiameters[s + 1]));
    const float d = kDiameters[s];
    const float mass = kStoneDensity * 3.14159265f / 6.f * d * d * d;
    per_kg[s] = all > 0.f && d1 > d0 ? Share(sizes, d0, d1) / all / mass : 0.f;
  }
}

void shift::gui::Debris::Mesh(int shape, std::vector<float>& vertices,
                              std::vector<int>& triangles) {
  /* an icosahedron, its faces split in four, the corners pushed in and out
  and the whole flattened: a low stone */
  const float g = 0.5f * (1.f + std::sqrt(5.f));
  std::vector<std::array<float, 3>> p = {
    {-1, g, 0}, {1, g, 0}, {-1, -g, 0}, {1, -g, 0},
    {0, -1, g}, {0, 1, g}, {0, -1, -g}, {0, 1, -g},
    {g, 0, -1}, {g, 0, 1}, {-g, 0, -1}, {-g, 0, 1}};
  std::vector<std::array<int, 3>> faces = {
    {0, 11, 5}, {0, 5, 1},  {0, 1, 7},   {0, 7, 10}, {0, 10, 11},
    {1, 5, 9},  {5, 11, 4}, {11, 10, 2}, {10, 7, 6}, {7, 1, 8},
    {3, 9, 4},  {3, 4, 2},  {3, 2, 6},   {3, 6, 8},  {3, 8, 9},
    {4, 9, 5},  {2, 4, 11}, {6, 2, 10},  {8, 6, 7},  {9, 8, 1}};
  std::map<std::pair<int, int>, int> middles;
  const auto middle = [&](int a, int b) {
    const std::pair<int, int> key = {std::min(a, b), std::max(a, b)};
    auto it = middles.find(key);
    if(it != middles.end()) {
      return it->second;
    }
    p.push_back({0.5f * (p[size_t(a)][0] + p[size_t(b)][0]),
                 0.5f * (p[size_t(a)][1] + p[size_t(b)][1]),
                 0.5f * (p[size_t(a)][2] + p[size_t(b)][2])});
    middles[key] = int(p.size()) - 1;
    return int(p.size()) - 1;
  };
  std::vector<std::array<int, 3>> split;
  for(const auto& f : faces) {
    const int a = middle(f[0], f[1]), b = middle(f[1], f[2]),
              c = middle(f[2], f[0]);
    split.push_back({f[0], a, c});
    split.push_back({f[1], b, a});
    split.push_back({f[2], c, b});
    split.push_back({a, b, c});
  }
  uint32_t seed = 101u + 7919u * uint32_t(shape);
  const auto random = [&seed]() {
    seed = seed * 1664525u + 1013904223u;
    return float(seed >> 8) * (1.f / 16777216.f);
  };
  /* the lengths of its axes, the shortest the height */
  const float ax = 0.5f, ay = 0.5f * (0.65f + 0.3f * random()),
              az = 0.5f * (0.4f + 0.2f * random());
  vertices.clear();
  for(const auto& q : p) {
    const float l = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2]);
    const float r = 0.82f + 0.3f * random();
    vertices.push_back(ax * r * q[0] / l);
    vertices.push_back(ay * r * q[1] / l);
    vertices.push_back(az * r * q[2] / l);
  }
  triangles.clear();
  for(const auto& f : split) {
    triangles.insert(triangles.end(), {f[0], f[1], f[2]});
  }
}

ksl_vec3f_t shift::gui::Debris::Axpy(float a, const ksl_vec3f_t& x,
                                     const ksl_vec3f_t& y) {
  ksl_vec3f_t r = y;
  ksl_axpy_vvf(a, &x, &r);
  return r;
}

ksl_vec3f_t shift::gui::Debris::Position(const Stone& stone, const Leg& leg,
                                         float s) const {
  const float tau = stone.tau;
  const ksl_vec3f_t terminal = Axpy(-gravity_ * tau, stone.up,
                                    ksl_vec3f(0.f, 0.f, 0.f));
  ksl_vec3f_t p = Axpy(s, terminal, leg.p0);
  ksl_vec3f_t dv = leg.v0;
  ksl_axpy_vvf(-1.f, &terminal, &dv);
  return Axpy(tau * (1.f - std::exp(-s / tau)), dv, p);
}

ksl_vec3f_t shift::gui::Debris::Velocity(const Stone& stone, const Leg& leg,
                                         float s) const {
  const ksl_vec3f_t terminal = Axpy(-gravity_ * stone.tau, stone.up,
                                    ksl_vec3f(0.f, 0.f, 0.f));
  ksl_vec3f_t dv = leg.v0;
  ksl_axpy_vvf(-1.f, &terminal, &dv);
  return Axpy(std::exp(-s / stone.tau), dv, terminal);
}

float shift::gui::Debris::Landing(const Stone& stone, const Leg& leg,
                                  const ksl_vec3f_t& surface,
                                  const ksl_vec3f_t& up) const {
  const float lift = 0.3f * stone.diameter; /* its half height */
  const auto height = [&](float s) {
    ksl_vec3f_t p = Position(stone, leg, s);
    ksl_axpy_vvf(-1.f, &surface, &p);
    return ksl_dot_vvf(&p, &up) - lift;
  };
  const float step = 0.01f;
  float a = 0.f;
  float ha = height(a);
  for(float b = step; b <= kLongestFlight; b += step) {
    const float hb = height(b);
    /* coming down through the ground */
    if(hb <= 0.f && (ha > 0.f || b > 2.f * step)) {
      for(int k = 0; k < 30; k++) {
        const float m = 0.5f * (a + b);
        (height(m) > 0.f ? a : b) = m;
      }
      return b;
    }
    a = b;
    ha = hb;
  }
  return -1.f;
}

void shift::gui::Debris::Throw(double t, const ksl_vec3f_t& position,
                               const ksl_vec3f_t& up, const ksl_vec3f_t& axle,
                               float width, const ksl_vec3f_t& velocity,
                               const ksl_vec3f_t& tread, float release,
                               const float release_sines[2], float mass,
                               const DebrisSizes& sizes) {
  if(!(sizes.median > 0.f) || !(mass > 0.f)) {
    return;
  }
  /* the stones of each class the mass holds, one for one */
  float per_kg[kSizes];
  Classes(sizes, per_kg);
  int sizes_thrown[kMostPerThrow];
  int count = 0;
  for(int s = kSizes - 1; s >= 0; s--) {
    const float due = mass * per_kg[s];
    int n = int(std::floor(due));
    if(Random() < due - float(n)) {
      n++;
    }
    for(int k = 0; k < n && count < kMostPerThrow; k++) {
      sizes_thrown[count++] = s;
    }
  }
  const float speed = ksl_vec3f_l2norm(&velocity);
  for(int k = 0; k < count; k++) {
    Stone stone{};
    stone.t0 = t;
    stone.up = up;
    const int size = sizes_thrown[k];
    stone.diameter = kDiameters[size];
    const int mesh = kShapes * size + int(Random() * float(kShapes)) % kShapes;
    stone.slot = kSlotsPerMesh * mesh + next_[mesh];
    next_[mesh] = (next_[mesh] + 1) % kSlotsPerMesh;
    stone.tau = SettlingSpeed(stone.diameter, gravity_) / gravity_;
    /* where and how fast the tread throws it, as the grit */
    Leg& first = stone.leg[0];
    first.t0 = t;
    first.p0 = Axpy((Random() - 0.5f) * width, axle, position);
    first.p0 = Axpy(0.3f * stone.diameter, up, first.p0);
    first.v0 = Axpy(0.1f + 0.3f * Random(), velocity,
                    ksl_vec3f(0.f, 0.f, 0.f));
    first.v0 = Axpy(0.5f + 0.5f * Random(), tread, first.v0);
    first.v0 = Axpy(release * (release_sines[0] +
                               (release_sines[1] - release_sines[0]) *
                                 Random()),
                    up, first.v0);
    first.v0 = Axpy(speed * 0.15f * (Random() - 0.5f), axle, first.v0);
    first.spin = 20.f + 60.f * Random();
    /* a random orientation and axis of spin */
    const float u1 = Random(), u2 = Random(), u3 = Random();
    const double s1 = std::sqrt(1.0 - u1), s2 = std::sqrt(double(u1));
    stone.q0.x = s1 * std::sin(6.283185307 * u2);
    stone.q0.y = s1 * std::cos(6.283185307 * u2);
    stone.q0.z = s2 * std::sin(6.283185307 * u3);
    stone.q0.w = s2 * std::cos(6.283185307 * u3);
    const float z = 2.f * Random() - 1.f, a = 6.2831853f * Random();
    const float r = std::sqrt(std::max(1.f - z * z, 0.f));
    stone.axis = ksl_vec3f(r * std::cos(a), r * std::sin(a), z);
    /* the flight, its bounces and its rest, worked out now */
    stone.legs = 1;
    ksl_vec3f_t surface = position, normal = up;
    stone.rest = -1.0;
    for(int l = 0; l <= kBounces; l++) {
      Leg& leg = stone.leg[l];
      float s = Landing(stone, leg, surface, normal);
      for(int k2 = 0; s > 0.f && ground_ && k2 < 2; k2++) {
        ksl_vec3f_t found, found_up;
        if(!ground_(Position(stone, leg, s), found, found_up)) {
          break;
        }
        surface = found;
        normal = found_up;
        s = Landing(stone, leg, surface, normal);
      }
      if(!(s > 0.f)) {
        /* not down by kLongestFlight: gone */
        stone.rest = leg.t0 + kLongestFlight;
        stone.rest_position = Position(stone, leg, kLongestFlight);
        stone.up = normal;
        break;
      }
      const ksl_vec3f_t landed = Position(stone, leg, s);
      ksl_vec3f_t v = Velocity(stone, leg, s);
      const float into = ksl_dot_vvf(&v, &normal);
      ksl_vec3f_t along = Axpy(-into, normal, v);
      const float out = -sizes.restitution * into;
      if(l == kBounces || out < kSlowest) {
        stone.rest = leg.t0 + double(s);
        stone.rest_position = landed;
        stone.up = normal;
        break;
      }
      Leg& next = stone.leg[l + 1];
      next.t0 = leg.t0 + double(s);
      next.p0 = landed;
      ksl_vec3f_scale(&along, kSliding);
      next.v0 = Axpy(out, normal, along);
      next.spin = 0.5f * leg.spin;
      stone.legs = l + 2;
    }
    stones_.push_back(stone);
  }
}

void shift::gui::Debris::Orientation(const Stone& stone, double t,
                                     ksl_quaternion_t& q) const {
  /* the angle spun so far, leg by leg */
  double angle = 0.0;
  for(int l = 0; l < stone.legs; l++) {
    const Leg& leg = stone.leg[l];
    const double end = l + 1 < stone.legs ? stone.leg[l + 1].t0 : stone.rest;
    const double span = std::clamp(std::min(t, end) - leg.t0, 0.0, 1e9);
    angle += double(leg.spin) * span;
  }
  const double h = 0.5 * angle;
  ksl_quaternion_t turn;
  turn.x = stone.axis.x * std::sin(h);
  turn.y = stone.axis.y * std::sin(h);
  turn.z = stone.axis.z * std::sin(h);
  turn.w = std::cos(h);
  ksl_product_qq(&turn, &stone.q0, &q);
}

ksl_SE3f_t shift::gui::Debris::PoseOf(const ksl_quaternion_t& q,
                                      const ksl_vec3f_t& p) {
  ksl_quaternion_t quaternion = q;
  ksl_mat3x3_t r;
  ksl_quaternion_toMat3x3(&quaternion, &r);
  ksl_SE3f_t pose;
  for(int c = 0; c < 3; c++) {
    for(int k = 0; k < 3; k++) {
      pose.R.at[c][k] = float(r.at[c][k]);
    }
  }
  pose.t = p;
  return pose;
}

bool shift::gui::Debris::StoneAt(size_t k, double t, ksl_SE3f_t& pose,
                                 float& diameter) const {
  const Stone& stone = stones_[k];
  diameter = stone.diameter;
  if(t < stone.t0 || t > stone.rest + double(kRest + kSink)) {
    return false;
  }
  if(t >= stone.rest) {
    /* at rest, lying flat: its height along the ground's normal, turned
    about it only, then sunk into the ground */
    ksl_vec3f_t z = stone.up;
    ksl_vec3f_t x = std::abs(z.x) < 0.9f ? ksl_vec3f(1.f, 0.f, 0.f)
                                      : ksl_vec3f(0.f, 1.f, 0.f);
    ksl_axpy_vvf(-ksl_dot_vvf(&x, &z), &z, &x);
    ksl_vec3f_normalize(&x);
    ksl_vec3f_t y;
    ksl_cross_vvf(&z, &x, &y);
    const float a = 6.2831853f * float(stone.slot % 97) / 97.f;
    ksl_vec3f_t ex = Axpy(std::sin(a), y,
                          ksl_vec3f(std::cos(a) * x.x, std::cos(a) * x.y,
                                    std::cos(a) * x.z));
    ksl_vec3f_t ey;
    ksl_cross_vvf(&z, &ex, &ey);
    pose.R.v0 = ex;
    pose.R.v1 = ey;
    pose.R.v2 = z;
    const float sunk =
      t > stone.rest + double(kRest)
        ? float((t - stone.rest - double(kRest)) / double(kSink)) *
            stone.diameter
        : 0.f;
    pose.t = Axpy(-sunk, stone.up, stone.rest_position);
    return true;
  }
  int l = 0;
  while(l + 1 < stone.legs && t >= stone.leg[l + 1].t0) {
    l++;
  }
  const Leg& leg = stone.leg[l];
  ksl_quaternion_t q;
  Orientation(stone, t, q);
  pose = PoseOf(q, Position(stone, leg, float(t - leg.t0)));
  return true;
}

void shift::gui::Debris::At(double t, ksl_SE3f_t* poses) const {
  /* those not drawn: under the ground of the latest stone thrown by t */
  const auto last = std::upper_bound(
    stones_.begin(), stones_.end(), t,
    [](double time, const Stone& s) { return time < s.t0; });
  ksl_SE3f_t hidden;
  ksl_SE3f_setIdentity(&hidden);
  if(last != stones_.begin()) {
    const Stone& s = *(last - 1);
    hidden.t = Axpy(-1.f, s.up, s.leg[0].p0);
  } else if(!stones_.empty()) {
    hidden.t = Axpy(-1.f, stones_[0].up, stones_[0].leg[0].p0);
  }
  for(int k = 0; k < kSlots; k++) {
    poses[k] = hidden;
  }
  /* the latest stone of each slot by t, back to the oldest still drawn */
  std::vector<bool> filled(kSlots, false);
  const double oldest = double(kLongestFlight + kRest + kSink);
  for(auto it = last; it != stones_.begin();) {
    --it;
    if(t - it->t0 > oldest) {
      break;
    }
    if(filled[size_t(it->slot)]) {
      continue;
    }
    filled[size_t(it->slot)] = true;
    ksl_SE3f_t pose;
    float d;
    if(StoneAt(size_t(it - stones_.begin()), t, pose, d)) {
      poses[it->slot] = pose;
    }
  }
}
