#include "shift/gui/dust.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>

namespace shift {
namespace gui {

static constexpr float kPi = 3.14159265f;
static constexpr float kParticleDensity = 2650.f; /* kg/m^3, quartz */
/* the diameters of the particles drawn (m): those the air carries, those a
wheel throws, and those an impact throws */
static constexpr float kFine = 10e-6f;
static constexpr float kThrown = 150e-6f;
static constexpr float kEjected = 300e-6f;
/* the stones and lumps of soil a tread flings, m */
static constexpr float kGrit = 2e-3f;
/* the mass a wheel throws, per mass of fine dust: dust is raised by the
impacts of such larger particles, of which far more mass is moved */
static constexpr float kThrownShare = 6.f;
/* a cloud of particles drags the air within it along, and so is slowed
later than one particle: by this factor of its response time, an estimate */
static constexpr float kCurtainResponse = 4.f;
static constexpr float kWakeShare = 0.45f; /* of the wheel's velocity */
static constexpr float kParcelSpacing = 0.25f; /* along the road, m */
static constexpr float kLeastDepth = 0.002f; /* optical, that is drawn */
static constexpr float kMu = 0.45f; /* Housen and Holsapple, see Dust */

static ksl_vec3f_t Sum(const ksl_vec3f_t& a, float k, const ksl_vec3f_t& b) {
  ksl_vec3f_t sum = a;
  ksl_axpy_vvf(k, &b, &sum);
  return sum;
}

static float Length(const ksl_vec3f_t& v) {
  return ksl_vec3f_l2norm(&v);
}

/* two unit vectors that make a right-handed frame with the unit vector n */
static void Tangents(const ksl_vec3f_t& n, ksl_vec3f_t& a, ksl_vec3f_t& b) {
  const ksl_vec3f_t axis = std::fabs(n.x) < 0.7f ? ksl_vec3f(1.f, 0.f, 0.f)
                                                 : ksl_vec3f(0.f, 1.f, 0.f);
  ksl_cross_vvf(&n, &axis, &a);
  ksl_vec3f_normalize(&a);
  ksl_cross_vvf(&n, &a, &b);
}

bool DustGround::Find(const std::string& name, DustGround& ground) {
  std::string lower = name;
  std::transform(lower.begin(), lower.end(), lower.begin(),
                 [](unsigned char c) { return char(std::tolower(c)); });
  struct Known {
    const char* word;
    float silt;
    ksl_vec3f_t reflectance;
    float density;
    float loose;
    bool wet;
    float clay;
  };
  /* the first word found counts. The silt of gravel and of loam and dirt is
  the mean of the EPA's samples of quarries' haul roads and of construction
  sites (AP-42, table 13.2.2-1); the others are estimates. The reflectance is
  that of the dry ground, linear RGB, used where it has no texture. The loose
  depth, a millimetre of gravel or sand and less of firmer soil, is an
  estimate. The clay, percent by mass, is an estimate of the middle of the
  texture class (a sandy loam has less than 20 percent, a clay more than 40)
  */
  static const Known known[] = {
    {"wet", 0.f, {}, 1900.f, 0.f, true, 10.f},
    {"mud", 0.f, {}, 1900.f, 0.f, true, 30.f},
    {"asphalt", 0.f, {}, 2300.f, 0.f, false, 0.f},
    {"concrete", 0.f, {}, 2300.f, 0.f, false, 0.f},
    {"pave", 0.f, {}, 2300.f, 0.f, false, 0.f},
    {"grass", 0.f, {}, 1500.f, 0.f, false, 15.f},
    {"water", 0.f, {}, 1000.f, 0.f, true, 0.f},
    {"rock", 0.f, {}, 2600.f, 0.f, false, 0.f},
    {"snow", 6.f, {{0.90f, 0.92f, 0.95f}}, 300.f, 1e-3f, false, 0.f},
    {"gravel", Dust::kGravelSilt, {{0.29f, 0.22f, 0.15f}}, 1700.f, 1e-3f,
     false, 5.f},
    {"lunar", 20.f, {{0.12f, 0.115f, 0.11f}}, 1500.f, 0.5e-3f, false, 0.f},
    {"sand", 2.5f, {{0.45f, 0.36f, 0.24f}}, 1600.f, 1e-3f, false, 3.f},
    {"loam", 8.5f, {{0.25f, 0.18f, 0.12f}}, 1500.f, 0.3e-3f, false, 12.f},
    {"clay", 12.f, {{0.33f, 0.20f, 0.12f}}, 1500.f, 0.3e-3f, false, 45.f},
    {"dirt", 8.5f, {{0.25f, 0.18f, 0.12f}}, 1500.f, 0.3e-3f, false, 15.f},
    {"soil", 8.5f, {{0.25f, 0.18f, 0.12f}}, 1500.f, 0.3e-3f, false, 15.f},
    {"ground", 4.f, {{0.25f, 0.18f, 0.12f}}, 1400.f, 0.3e-3f, false, 15.f},
    {"forest", 4.f, {{0.25f, 0.18f, 0.12f}}, 1400.f, 0.3e-3f, false, 15.f},
  };
  /* "sandy_loam" is a loam */
  const bool loam = lower.find("loam") != std::string::npos;
  for(const Known& k : known) {
    if(loam && std::string(k.word) == "sand") {
      continue;
    }
    if(lower.find(k.word) != std::string::npos) {
      ground.silt = k.silt;
      ground.reflectance = k.reflectance;
      ground.color = Albedo(k.reflectance);
      ground.density = k.density;
      ground.loose = k.loose;
      ground.wet = k.wet;
      ground.clay = k.clay;
      return true;
    }
  }
  return false;
}

ksl_vec3f_t DustGround::Albedo(const ksl_vec3f_t& r, float absorption) {
  ksl_vec3f_t w;
  for(int k = 0; k < 3; k++) {
    const float reflectance = std::clamp(r.at[k], 0.f, 0.99f);
    const float gamma = (1.f - reflectance) / (1.f + reflectance);
    w.at[k] = 1.f - absorption * gamma * gamma;
  }
  return w;
}

DustShell::DustShell() {
  std::fill(low, low + kAxes, 1e30f);
  std::fill(high, high + kAxes, -1e30f);
}

const ksl_vec3f_t& DustShell::Axis(int k) {
  constexpr float a = 0.70710678f, b = 0.57735027f;
  /* as in dust_common.glsl */
  static const ksl_vec3f_t axes[kAxes] = {
    {{1.f, 0.f, 0.f}}, {{0.f, 1.f, 0.f}}, {{0.f, 0.f, 1.f}},
    {{a, a, 0.f}},     {{a, -a, 0.f}},    {{a, 0.f, a}},
    {{a, 0.f, -a}},    {{0.f, a, a}},     {{0.f, a, -a}},
    {{b, b, b}},       {{b, b, -b}},      {{b, -b, b}},
    {{b, -b, -b}}};
  return axes[k];
}

void DustShell::Include(const ksl_vec3f_t& point) {
  for(int k = 0; k < kAxes; k++) {
    const float c = ksl_dot_vvf(&Axis(k), &point);
    low[k] = std::min(low[k], c);
    high[k] = std::max(high[k], c);
  }
}

bool DustShell::Cross(const ksl_vec3f_t& p, const ksl_vec3f_t& d,
                      float& first, float& last) const {
  first = -1e30f;
  last = 1e30f;
  for(int k = 0; k < kAxes; k++) {
    const float c = ksl_dot_vvf(&Axis(k), &p);
    const float rate = ksl_dot_vvf(&Axis(k), &d);
    if(std::fabs(rate) < 1e-6f) {
      if(c < low[k] || c > high[k]) {
        return false;
      }
      continue;
    }
    const float a = (low[k] - c) / rate, b = (high[k] - c) / rate;
    first = std::max(first, std::min(a, b));
    last = std::min(last, std::max(a, b));
  }
  return first < last;
}

void Dust::Clear(float gravity) {
  emissions_.clear();
  wheels_.clear();
  shells_.clear();
  gravity_ = gravity;
  mass_ = 0.0;
  seed_ = 1;
  count_ = 0;
  thrown_count_ = 0;
}

float Dust::Random() {
  seed_ = seed_ * 1664525u + 1013904223u;
  return float(seed_ >> 8) * (1.f / 16777216.f);
}

float Dust::SettlingSpeed(float d, float gravity) {
  const float excess = kParticleDensity / 1.2f - 1.f; /* over air's density */
  const float viscosity = 1.5e-5f;                    /* kinematic, m^2/s */
  const float g = excess * gravity;
  return g * d * d /
         (18.f * viscosity + std::sqrt(0.75f * g * d * d * d));
}

/* the area particles of diameter d hide per mass: twice their cross section,
as they scatter by diffraction as much again as they meet */
static float Area(float d) {
  return 3.f / (kParticleDensity * d);
}

float Dust::LooseRate(const DustWheel& wheel) {
  if(!wheel.contact || !(wheel.ground.silt > 0.f)) {
    return 0.f;
  }
  const float speed = Length(wheel.velocity);
  /* 1 lb per vehicle mile is 281.9 g per vehicle km; a wheel's quarter. The
  silt of the soil loosened is AP-42's factor at its speeds, 10 mph or more,
  and as much per metre below */
  const float fitted = std::max(speed / 0.44704f, kSlowestFitted);
  const float per_metre = 6.0f * (100.f / 12.f) *
                          std::pow(fitted / 30.f, 0.3f) * 281.9e-6f / 4.f;
  /* the work of the slip beyond that of traffic, as a share of the tread's
  speed over the ground: none at kTrafficSlip of the wheel's speed or less,
  all of it where the wheel spins in place or slides locked */
  const float tread = Length(wheel.slip);
  const float slip = tread / std::max(std::max(speed, tread), 1e-3f);
  const float excess =
    std::max(slip - kTrafficSlip, 0.f) / (1.f - kTrafficSlip);
  /* the power of the tire's force against the slip, or without it that of
  a friction of 0.6 of the load */
  const float power =
    wheel.forced ? std::fabs(wheel.friction_force.x * wheel.slip.x +
                             wheel.friction_force.y * wheel.slip.y +
                             wheel.friction_force.z * wheel.slip.z)
                 : 0.6f * wheel.load * tread;
  return per_metre * speed +
         kEfficiency * (100.f / kGravelSilt) * power * excess;
}

float Dust::WakeFriction(float speed) {
  if(!(speed > 0.f)) {
    return 0.f;
  }
  const float viscosity = 1.5e-5f; /* of air, kinematic, m^2/s */
  const float reynolds = speed * kWakeLength / viscosity;
  const float skin = 0.074f * std::pow(reynolds, -0.2f);
  return speed * std::sqrt(0.5f * skin);
}

float Dust::ThresholdFriction(const DustGround& ground) {
  /* Shao and Lu (2000), for the particles of the soil loosened (kThrown) */
  const float air = 1.2f;   /* kg/m^3 */
  const float an = 0.0123f;
  const float gamma = 3e-4f; /* N/m */
  const float d = kThrown;
  const float dry = std::sqrt(
    an * ((kParticleDensity - air) / air * 9.81f * d + gamma / (air * d)));
  /* Fecan et al. (1999): the water beyond that the clay holds */
  const float c = ground.clay;
  const float held = 0.0014f * c * c + 0.17f * c;
  const float excess = ground.moisture - held;
  return excess > 0.f
           ? dry * std::sqrt(1.f + 1.21f * std::pow(excess, 0.68f))
           : dry;
}

float Dust::Entrained(float u, float threshold) {
  if(!(u > threshold)) {
    return 0.f;
  }
  const float r = threshold / u;
  return 1.f - r * r;
}

float Dust::ImpactSpeed(float along, float up, float settling,
                        float gravity) {
  if(!(up > 0.f) || !(settling > 0.f) || !(gravity > 0.f)) {
    return std::sqrt(along * along + up * up);
  }
  /* the height over the ground, falling at most at the settling speed:
  z(t) = -v_s t + tau (u + v_s)(1 - exp(-t / tau)), tau = v_s / g, zero again
  once, at the landing; bracketed and bisected */
  const float tau = settling / gravity;
  auto height = [&](float t) {
    return -settling * t + tau * (up + settling) * (1.f - std::exp(-t / tau));
  };
  float low = 0.f;
  float high = std::max(2.f * up / gravity, tau);
  for(int k = 0; k < 60 && height(high) > 0.f; k++) {
    low = high;
    high *= 2.f;
  }
  for(int k = 0; k < 40; k++) {
    const float middle = 0.5f * (low + high);
    if(height(middle) > 0.f) {
      low = middle;
    } else {
      high = middle;
    }
  }
  const float decay = std::exp(-high / tau);
  const float x = along * decay;
  const float z = -settling + (up + settling) * decay;
  return std::sqrt(x * x + z * z);
}

float Dust::WheelRate(const DustWheel& wheel) {
  const float loose = LooseRate(wheel);
  if(!(loose > 0.f)) {
    return 0.f;
  }
  const float speed = Length(wheel.velocity);
  const float tread = Length(wheel.slip);
  const float silt = 0.01f * wheel.ground.silt;
  /* lofted by the air the vehicle and the tread drag over the ground, at
  the larger of the hub's speed and the tread's surface speed, omega r */
  const float release = ReleaseSpeed(wheel);
  const float lofted =
    silt * loose *
    Entrained(WakeFriction(std::max(speed, release)),
              ThresholdFriction(wheel.ground));
  /* knocked loose by what the tread throws as it lands, thrown at the speeds
  AddWheel throws it at, on average */
  const float thrown = kThrownShare * silt * loose;
  const float grit = (speed + tread) * wheel.width * wheel.ground.loose *
                     wheel.ground.density;
  const float thrown_speed = ImpactSpeed(
    0.25f * speed + 0.55f * tread,
    release * 0.5f * (kThrownRelease[0] + kThrownRelease[1]),
    SettlingSpeed(kThrown, 9.81f), 9.81f);
  const float grit_speed = ImpactSpeed(
    0.25f * speed + 0.75f * tread,
    release * 0.5f * (kGritRelease[0] + kGritRelease[1]),
    SettlingSpeed(kGrit, 9.81f), 9.81f);
  const float energy = 0.5f * (thrown * thrown_speed * thrown_speed +
                               grit * grit_speed * grit_speed);
  return lofted + kEfficiency * (wheel.ground.silt / kGravelSilt) * energy;
}

float Dust::ReleaseSpeed(const DustWheel& wheel) {
  return Length(Sum(wheel.velocity, -1.f, wheel.slip));
}

float Dust::Dryness(float distance) {
  return std::clamp((distance - kWetDistance) / kDryingDistance, 0.f, 1.f);
}

void Dust::Emit(const Emission& emission) {
  Emission e = emission;
  /* the van der Corput sequence, over the fine dust and over what is thrown,
  so that where some is left out the rest is spread evenly */
  uint32_t bits = e.response > 0.f ? thrown_count_++ : count_++;
  bits = (bits << 16) | (bits >> 16);
  bits = ((bits & 0x00ff00ffu) << 8) | ((bits & 0xff00ff00u) >> 8);
  bits = ((bits & 0x0f0f0f0fu) << 4) | ((bits & 0xf0f0f0f0u) >> 4);
  bits = ((bits & 0x33333333u) << 2) | ((bits & 0xccccccccu) >> 2);
  bits = ((bits & 0x55555555u) << 1) | ((bits & 0xaaaaaaaau) >> 1);
  e.rank = float(bits >> 8) * (1.f / 16777216.f);
  auto place = emissions_.end();
  while(place != emissions_.begin() && (place - 1)->time > e.time) {
    --place;
  }
  emissions_.insert(place, e);
}

void Dust::AddWheel(int index, double t, const DustWheel& wheel) {
  if(index < 0) {
    return;
  }
  if(size_t(index) >= wheels_.size()) {
    wheels_.resize(size_t(index) + 1);
  }
  WheelState& state = wheels_[size_t(index)];
  const DustWheel last = state.wheel;
  const double t0 = state.time;
  const bool known = state.known;
  state.wheel = wheel;
  state.time = t;
  state.known = true;
  const float dt = float(t - t0);
  /* the way since the wheel was last in a liquid */
  if(wheel.wet || (known && last.wet)) {
    state.dry_distance = 0.0;
  } else if(known && dt > 0.f) {
    state.dry_distance +=
      0.5 * double(dt) * double(Length(last.velocity) + Length(wheel.velocity));
  }
  if(!known || !(dt > 0.f) || dt > 0.5f || !(last.contact || wheel.contact)) {
    return;
  }
  const DustWheel& ground = wheel.contact ? wheel : last;
  const float dryness =
    wheel.tread_water >= 0.f && !wheel.wet
      ? std::clamp(1.f - wheel.tread_water, 0.f, 1.f)
      : Dryness(float(state.dry_distance));
  /* the fine dust lofted, and the soil loosened, of which the tread throws
  the silt's kThrownShare (see Dust) */
  const float mass =
    0.5f * dt * (WheelRate(last) + WheelRate(wheel)) * dryness;
  const float loose =
    0.5f * dt * (LooseRate(last) + LooseRate(wheel)) * dryness;
  const float thrown_mass = kThrownShare * 0.01f * ground.ground.silt * loose;
  if(!(mass > 0.f) && !(thrown_mass > 0.f)) {
    return;
  }
  mass_ += mass;
  const float speed = 0.5f * (Length(last.velocity) + Length(wheel.velocity));
  const float slip = 0.5f * (Length(last.slip) + Length(wheel.slip));
  /* a parcel each kParcelSpacing of the way, or of the tread's over the
  ground where the wheel spins in place */
  const double due = double((speed + 0.3f * slip) * dt / kParcelSpacing);
  const double before = state.parcels;
  state.parcels += due;
  const int count = int(std::floor(state.parcels));
  state.parcels -= count;
  if(count == 0) {
    return; /* too little to see: within a parcel spacing */
  }
  const float each = mass / float(std::max(due, 1e-6));
  const float each_thrown = thrown_mass / float(std::max(due, 1e-6));
  for(int k = 0; k < count; k++) {
    const float s = std::clamp(
      float((double(k + 1) - before) / std::max(due, 1e-6)), 0.f, 1.f);
    auto mix = [&](const ksl_vec3f_t& a, const ksl_vec3f_t& b) {
      ksl_vec3f_t m;
      for(int i = 0; i < 3; i++) {
        m.at[i] = a.at[i] + s * (b.at[i] - a.at[i]);
      }
      return m;
    };
    const ksl_vec3f_t position =
      last.contact && wheel.contact ? mix(last.position, wheel.position)
                                    : ground.position;
    const ksl_vec3f_t velocity = mix(last.velocity, wheel.velocity);
    const ksl_vec3f_t tread = mix(last.slip, wheel.slip);
    const float across = (Random() - 0.5f) * ground.width;
    /* the tread lets go of the soil at the speed of its surface over the
    ground, omega r with the slip (ReleaseSpeed) */
    DustWheel between = ground;
    between.velocity = velocity;
    between.slip = tread;
    const float release = ReleaseSpeed(between);

    Emission fine{};
    fine.time = t0 + double(s) * dt;
    fine.up = ground.normal;
    fine.color = ground.ground.color;
    fine.ground = ground.ground.reflectance;
    fine.sigma = 0.12f + 0.08f * Random();
    fine.position = Sum(Sum(ground.contact ? position : ground.position,
                            across, ground.axle),
                        fine.sigma, ground.normal);
    fine.velocity =
      Sum(Sum(Sum(ksl_vec3f(0.f, 0.f, 0.f),
                  kWakeShare * (0.6f + 0.8f * Random()), velocity),
              0.15f, tread),
          speed * (kWakeLift[0] +
                   (kWakeLift[1] - kWakeLift[0]) * Random()),
          ground.normal);
    /* spread to the sides by the air the tire presses out of its way */
    fine.velocity = Sum(fine.velocity, speed * 0.12f * (Random() - 0.5f),
                        ground.axle);
    fine.mass = each;
    fine.area = Area(kFine);
    fine.settling = SettlingSpeed(kFine, gravity_);
    fine.response = 0.f;
    fine.thinning = 0.3f;
    if(each > 0.f) {
      Emit(fine);
    }

    Emission thrown = fine;
    thrown.sigma = 0.06f + 0.05f * Random();
    /* picked up by the tread and let go behind it, at part of its speed
    over the ground, low and to the rear */
    thrown.velocity =
      Sum(Sum(Sum(ksl_vec3f(0.f, 0.f, 0.f), 0.15f + 0.2f * Random(),
                  velocity),
              0.35f + 0.4f * Random(), tread),
          release * (kThrownRelease[0] +
                     (kThrownRelease[1] - kThrownRelease[0]) * Random()),
          ground.normal);
    thrown.velocity = Sum(thrown.velocity, speed * 0.12f * (Random() - 0.5f),
                          ground.axle);
    thrown.color = DustGround::Albedo(ground.ground.reflectance, 1.f);
    thrown.mass = each_thrown;
    thrown.area = Area(kThrown);
    thrown.settling = SettlingSpeed(kThrown, gravity_);
    thrown.response = thrown.settling / gravity_;
    thrown.thinning = 1e30f;
    if(each_thrown > 0.f) {
      Emit(thrown);
    }

    /* the loose stones and soil of the tread's path over the ground, flung
    from it as it leaves the ground: up and, where it spins, back, falling
    within a few metres */
    const float path = kParcelSpacing * (speed + slip) /
                       std::max(speed + 0.3f * slip, 1e-3f);
    const float grit_mass = path * ground.width * ground.ground.loose *
                            ground.ground.density * dryness;
    if(grit_mass > 0.f) {
      Emission grit = fine;
      grit.color = DustGround::Albedo(ground.ground.reflectance, 1.f);
      grit.sigma = 0.04f + 0.04f * Random();
      grit.position = Sum(grit.position, -0.5f * fine.sigma, ground.normal);
      grit.velocity =
        Sum(Sum(Sum(ksl_vec3f(0.f, 0.f, 0.f), 0.1f + 0.3f * Random(),
                    velocity),
                0.5f + 0.5f * Random(), tread),
            release * (kGritRelease[0] +
                       (kGritRelease[1] - kGritRelease[0]) * Random()),
            ground.normal);
      grit.velocity = Sum(grit.velocity, speed * 0.15f * (Random() - 0.5f),
                          ground.axle);
      grit.mass = grit_mass;
      grit.area = Area(kGrit);
      grit.settling = SettlingSpeed(kGrit, gravity_);
      grit.response = grit.settling / gravity_;
      grit.thinning = 1e30f;
      Emit(grit);
    }
  }
}

ksl_vec3f_t Dust::Offset(const Emission& e, double t) {
  if(e.pushes.empty() || t <= e.pushes.front().time) {
    return ksl_vec3f(0.f, 0.f, 0.f);
  }
  const auto next = std::upper_bound(
    e.pushes.begin(), e.pushes.end(), t,
    [](double time, const Push& push) { return time < push.time; });
  const Push& last = *(next - 1);
  if(next == e.pushes.end()) {
    return last.offset;
  }
  const float s = float((t - last.time) / (next->time - last.time));
  ksl_vec3f_t offset = last.offset;
  ksl_vec3f_scale(&offset, 1.f - s);
  return Sum(offset, s, next->offset);
}

void Dust::AddShell(int index, double t, const DustShell& shell,
                    const ksl_SE3f_t& pose) {
  if(index < 0) {
    return;
  }
  if(size_t(index) >= shells_.size()) {
    shells_.resize(size_t(index) + 1);
  }
  ShellState& state = shells_[size_t(index)];
  const ShellState last = state;
  state.time = t;
  state.known = true;
  state.pose = pose;
  const float dt = float(t - last.time);
  if(!last.known || !(dt > 0.f) || dt > 0.5f) {
    return;
  }
  ksl_vec3f_t middle;
  for(int k = 0; k < 3; k++) {
    middle.at[k] = 0.5f * (shell.low[k] + shell.high[k]);
  }
  auto e = std::lower_bound(
    emissions_.begin(), emissions_.end(), t - kOldestPushed,
    [](const Emission& emission, double time) { return emission.time < time; });
  for(; e != emissions_.end() && e->time < t; ++e) {
    if(e->caught <= t) {
      continue;
    }
    /* where it is, and was at the last time or as it was emitted */
    const double before = std::max(last.time, e->time);
    const float step = float(t - before);
    ksl_vec3f_t moved, moved_before;
    float sigma, sigma_before;
    Move(*e, float(t - e->time), moved, sigma);
    Move(*e, float(before - e->time), moved_before, sigma_before);
    const ksl_vec3f_t offset = Offset(*e, t);
    const ksl_vec3f_t p = Sum(Sum(e->position, 1.f, moved), 1.f, offset);

    /* in the body's coordinates: the parcel, up, and the way the body goes
    past it */
    ksl_vec3f_t q, q_before, up, way;
    ksl_product_dinvvf(&pose, &p, &q);
    ksl_product_dinvvf(&last.pose, &p, &q_before);
    ksl_product_drinvvf(&pose.R, &e->up, &up);
    ksl_vec3f_t drift = Sum(moved, -1.f, moved_before);
    ksl_vec3f_scale(&drift, step > 1e-6f ? 1.f / step : 0.f);
    ksl_product_drinvvf(&pose.R, &drift, &way);
    ksl_vec3f_scale(&way, -1.f);
    way = Sum(Sum(way, 1.f / dt, q_before), -1.f / dt, q);
    way = Sum(way, -ksl_dot_vvf(&way, &up), up);
    float speed = Length(way);
    if(speed < 1.f) {
      /* standing in its dust: along the body */
      speed = 0.f;
      way = ksl_vec3f(1.f, 0.f, 0.f);
      way = Sum(way, -ksl_dot_vvf(&way, &up), up);
    }
    if(!(Length(way) > 1e-3f)) {
      continue;
    }
    ksl_vec3f_normalize(&way);
    ksl_vec3f_t side;
    ksl_cross_vvf(&up, &way, &side);

    float first, end;
    const bool thrown = e->response > 0.f;
    if(!thrown) {
      /* no lower than its middle: under the floor is in the way too */
      const ksl_vec3f_t to_middle = Sum(middle, -1.f, q);
      q = Sum(q, std::max(ksl_dot_vvf(&to_middle, &up), 0.f), up);
    }
    /* behind the body soon */
    if(shell.Cross(q, way, first, end) && first < 0.f &&
       -first < kLeaving * speed) {
      continue;
    }
    if(!shell.Cross(q, side, first, end)) {
      continue;
    }
    if(thrown) {
      if(first < 0.f && end > 0.f) {
        e->caught = t;
      }
      continue;
    }
    const float clearance = std::min(sigma, kMostClearance);
    first -= clearance;
    end += clearance;
    if(first >= 0.f || end <= 0.f) {
      continue;
    }
    ksl_vec3f_t push;
    ksl_product_drvf(&pose.R, &side, &push);
    ksl_vec3f_scale(&push, -first < end ? first : end);
    if(e->pushes.empty() || e->pushes.back().time < before) {
      e->pushes.push_back({before, offset});
    }
    e->pushes.push_back({t, Sum(offset, 1.f, push)});
  }
}

float Dust::CraterRadius(float a, float u, float gravity) {
  if(!(a > 0.f) || !(u > 0.f)) {
    return 0.f;
  }
  const float third = std::cbrt(4.f * kPi / 3.f);
  const float pi2 = gravity * a / (u * u) * third;
  return 0.7f * a * third * std::pow(pi2, -kMu / (2.f + kMu));
}

float Dust::EjectionSpeed(float x, float a, float u, float crater) {
  if(x >= crater) {
    return 0.f;
  }
  return u * std::pow(std::max(x / a, 1.f), -1.f / kMu) *
         std::pow(1.f - x / crater, 0.3f);
}

void Dust::AddImpact(double t0, double t1, const DustImpact& impact) {
  const float a = impact.radius;
  if(!(impact.ground.silt > 0.f) || !(a > 0.f) || !(impact.volume > 0.f) ||
     !(t1 > t0)) {
    return;
  }
  ksl_vec3f_t e1, e2;
  Tangents(impact.normal, e1, e2);
  /* e1 the way the body goes along the ground, and the angle it comes at */
  ksl_vec3f_t along = Sum(
    impact.velocity, -ksl_dot_vvf(&impact.velocity, &impact.normal),
    impact.normal);
  const float sliding = Length(along);
  const float theta = std::atan2(impact.speed, sliding);
  const float slant = sliding > 1e-3f ? std::cos(theta) : 0.f;
  if(sliding > 1e-3f) {
    e1 = along;
    ksl_vec3f_normalize(&e1);
    ksl_cross_vvf(&impact.normal, &e1, &e2);
  }
  const float reach =
    sliding > 1e-3f ? 0.24f * (0.5f * kPi - theta) : 0.f;
  auto outward = [&](float angle) {
    return Sum(Sum(ksl_vec3f(0.f, 0.f, 0.f), std::cos(angle), e1),
               std::sin(angle), e2);
  };
  /* the dust: the soil the work loosens, of which the air lofts the share
  Entrained at the friction velocity of the body's speed where it meets the
  soil (none under a rolling wheel, whose tread is at rest on the ground) */
  const float mass =
    kEfficiency * (impact.ground.silt / kGravelSilt) *
    std::max(impact.work, 0.f) *
    Entrained(WakeFriction(Length(impact.velocity)),
              ThresholdFriction(impact.ground));
  const float crater = CraterRadius(a, impact.speed, gravity_);
  mass_ += mass;
  /* as many as show: a milligram each at least */
  const int fine_count = std::clamp(int(mass / 1e-6f), 0, 48);
  for(int k = 0; k < fine_count; k++) {
    Emission fine{};
    fine.time = t0 + double(Random()) * (t1 - t0);
    fine.up = impact.normal;
    fine.color = impact.ground.color;
    fine.ground = impact.ground.reflectance;
    fine.sigma = a * (0.2f + 0.15f * Random());
    float angle = 2.f * kPi * (float(k) + Random()) / float(fine_count);
    /* most of it ahead of a body at a slant */
    angle -= 0.8f * slant * std::sin(angle);
    const ksl_vec3f_t out = outward(angle);
    fine.position = Sum(Sum(impact.position, a * (0.8f + 0.4f * Random()),
                            out),
                        fine.sigma, impact.normal);
    /* the air pressed out from under the body, along the ground (shares of
    the body's speed that are estimates) */
    fine.velocity = Sum(Sum(ksl_vec3f(0.f, 0.f, 0.f),
                            impact.speed * (0.20f + 0.30f * Random()), out),
                        impact.speed * (0.02f + 0.10f * Random()),
                        impact.normal);
    fine.velocity = Sum(fine.velocity, kDragged * (0.5f + Random()), along);
    fine.mass = mass / float(fine_count);
    fine.area = Area(kFine);
    fine.settling = SettlingSpeed(kFine, gravity_);
    fine.thinning = std::max(0.3f, a);
    Emit(fine);
  }
  /* the curtain */
  if(!(crater > 1.02f * a)) {
    return;
  }
  /* what is thrown to each side, summed up about the normal */
  static constexpr int kSides = 64;
  const auto ratio_at = [&](float cosine) {
    return std::max(crater / a * (1.f + reach * cosine), 1.f);
  };
  float sum[kSides + 1] = {};
  for(int k = 0; k < kSides; k++) {
    const float cosine =
      std::cos(2.f * kPi * (float(k) + 0.5f) / float(kSides));
    const float r = ratio_at(cosine);
    sum[k + 1] =
      sum[k] + (1.f + 0.16f * slant * cosine) * (r * r * r - 1.f);
  }
  /* 0.3 rho (x^3 - a^3) leaves from within x (Housen and Holsapple, 2011):
  of the whole, the share of the body's way into the soil (its own volume)
  gone between t0 and t1 */
  const float body = 4.f / 3.f * kPi * a * a * a;
  const float share = std::min(impact.volume / body, 1.f);
  const float thrown = 0.3f * impact.ground.density * a * a * a *
                       sum[kSides] / float(kSides) * share;
  /* parcels in proportion to what is thrown, so that the curtain of one
  impact is about as many however many steps it takes */
  const int count = std::clamp(int(6000.f * share), 6, 600);
  const int rings = std::clamp(int(std::sqrt(float(count) / 8.f)), 1, 8);
  const int spokes = count / rings;
  const float settling = SettlingSpeed(kEjected, gravity_);
  for(int i = 0; i < rings; i++) {
    for(int k = 0; k < spokes; k++) {
      /* equal masses: the side by the sum, and evenly over x^3 */
      const float due =
        sum[kSides] * (float(k) + Random()) / float(spokes);
      const int side = std::clamp(
        int(std::upper_bound(sum, sum + kSides + 1, due) - sum) - 1, 0,
        kSides - 1);
      const float angle =
        2.f * kPi *
        (float(side) +
         (due - sum[side]) / std::max(sum[side + 1] - sum[side], 1e-9f)) /
        float(kSides);
      const float cosine = std::cos(angle);
      const float ratio = ratio_at(cosine);
      const float u = (float(i) + Random()) / float(rings);
      const float x =
        a * std::cbrt(1.f + u * (ratio * ratio * ratio - 1.f));
      /* ahead faster and lower; the speeds at 30 degrees are 1.4 to 1 at the
      body and 1.2 to 1 from half the crater on */
      const float out_share =
        std::clamp((x / a - 1.f) / std::max(0.5f * ratio - 1.f, 0.1f), 0.f,
                   1.f);
      const float faster =
        1.f + (0.167f - 0.076f * out_share) * slant / 0.866f * cosine;
      const float v =
        faster * EjectionSpeed(x, a, impact.speed, ratio * a);
      const float launch = (45.f - 15.f * slant * std::max(cosine, 0.f) +
                            10.f * (Random() - 0.5f)) *
                           kPi / 180.f;
      const ksl_vec3f_t out = outward(angle);
      Emission e{};
      e.time = t0 + double(Random()) * (t1 - t0);
      e.up = impact.normal;
      e.color = DustGround::Albedo(impact.ground.reflectance, 1.f);
      e.ground = impact.ground.reflectance;
      e.sigma = std::max(0.07f * a, 0.01f);
      e.position = Sum(impact.position, x, out);
      e.velocity = Sum(Sum(ksl_vec3f(0.f, 0.f, 0.f), v * std::cos(launch),
                           out),
                       v * std::sin(launch), impact.normal);
      e.velocity = Sum(e.velocity, kDragged * a / x, along);
      e.mass = thrown / float(rings * spokes);
      e.area = Area(kEjected);
      e.settling = settling;
      e.response = kCurtainResponse * settling / gravity_;
      e.thinning = 1e30f;
      Emit(e);
    }
  }
}

ksl_vec3f_t Dust::Eddies(const ksl_vec3f_t& p) {
  struct Mode {
    ksl_vec3f_t wave;
    ksl_vec3f_t amplitude;
    float phase;
  };
  static constexpr int kModes = 12;
  static const std::array<Mode, kModes> modes = [] {
    std::array<Mode, kModes> made{};
    uint32_t seed = 7;
    auto random = [&seed]() {
      seed = seed * 1664525u + 1013904223u;
      return float(seed >> 8) * (1.f / 16777216.f);
    };
    for(int k = 0; k < kModes; k++) {
      /* wavelengths from 8 m down to 0.7 m, the speed of the eddies falling
      as the cube root of their size (Kolmogorov) */
      const float length = 8.f * std::pow(0.8f, float(k));
      const float z = 2.f * random() - 1.f;
      const float angle = 2.f * kPi * random();
      const float r = std::sqrt(1.f - z * z);
      const ksl_vec3f_t direction =
        ksl_vec3f(r * std::cos(angle), r * std::sin(angle), z);
      ksl_vec3f_t a, b;
      Tangents(direction, a, b);
      const float turn = 2.f * kPi * random();
      const float size = 0.55f * std::cbrt(length / 8.f);
      /* along no component of the wave: no divergence */
      made[k].amplitude =
        Sum(Sum(ksl_vec3f(0.f, 0.f, 0.f), size * std::cos(turn), a),
            size * std::sin(turn), b);
      made[k].wave =
        Sum(ksl_vec3f(0.f, 0.f, 0.f), 2.f * kPi / length, direction);
      made[k].phase = 2.f * kPi * random();
    }
    return made;
  }();
  ksl_vec3f_t v = ksl_vec3f(0.f, 0.f, 0.f);
  for(const Mode& m : modes) {
    ksl_axpy_vvf(std::cos(ksl_dot_vvf(&m.wave, &p) + m.phase), &m.amplitude,
                 &v);
  }
  return v;
}

void Dust::Move(const Emission& e, float age, ksl_vec3f_t& moved,
                float& sigma) {
  if(e.response > 0.f) {
    /* thrown: slowed by the air, and falling */
    const float gone = 1.f - std::exp(-age / e.response);
    moved = Sum(ksl_vec3f(0.f, 0.f, 0.f), e.response * gone, e.velocity);
    moved = Sum(moved, -e.settling * (age - e.response * gone), e.up);
    sigma = e.sigma + 0.06f * Length(moved);
  } else {
    const float speed = Length(e.velocity);
    /* with the air: a wake of constant momentum, sigma^2 times its speed */
    const float t0 = e.sigma / (0.25f * speed + 0.05f);
    const float g = std::cbrt(1.f + age / t0);
    moved = Sum(ksl_vec3f(0.f, 0.f, 0.f), 3.f * t0 * (g - 1.f), e.velocity);
    const float diffusivity = 0.03f + 0.008f * speed;
    sigma = std::sqrt(e.sigma * e.sigma * g * g + 2.f * diffusivity * age);
    /* the eddies, as far as the parcel has spread */
    const ksl_vec3f_t eddies = Eddies(Sum(e.position, 0.7f, moved));
    moved = Sum(moved, 0.9f * (sigma - e.sigma), eddies);
    const float down = ksl_dot_vvf(&moved, &e.up);
    if(down < 0.f) {
      moved = Sum(moved, -down, e.up); /* not into the ground */
    }
  }
}

bool Dust::Parcel(const Emission& e, float age, float share,
                  DustParcel& parcel) const {
  if(e.time + double(age) >= e.caught) {
    return false;
  }
  ksl_vec3f_t moved;
  float sigma, mass = e.mass;
  Move(e, age, moved, sigma);
  if(e.response > 0.f) {
    /* back on the ground */
    const float height = ksl_dot_vvf(&moved, &e.up);
    mass *= std::clamp(1.f + (height + e.sigma) / (0.15f + sigma), 0.f, 1.f);
  } else {
    /* settled out of the layer the parcel fills */
    mass *= std::exp(-age * (e.settling + 0.01f) / (2.f * sigma));
  }
  /* neighbors that overlap drawn as one */
  if(sigma > e.thinning || share < 1.f) {
    const float keep = share * std::min(e.thinning / sigma, 1.f);
    const float weight =
      std::clamp((keep * 1.25f - e.rank) / (0.5f * keep), 0.f, 1.f);
    if(weight <= 0.f) {
      return false;
    }
    mass *= weight / keep;
  }
  /* fading in over its first moments, and out at the end */
  mass *= std::min(1.f, age / 0.03f) *
          std::min(1.f, float(kLongestAge - age) / 5.f);
  const float column = mass * e.area / (2.f * kPi * sigma * sigma);
  if(!(column > kLeastDepth)) {
    return false;
  }
  const ksl_vec3f_t offset = Offset(e, e.time + double(age));
  for(int k = 0; k < 3; k++) {
    parcel.position[k] = e.position.at[k] + moved.at[k] + offset.at[k];
    parcel.origin[k] = e.position.at[k];
    parcel.color[k] = e.color.at[k];
    parcel.ground[k] = e.ground.at[k];
  }
  parcel.sigma = sigma;
  parcel.extinction = column / (std::sqrt(2.f * kPi) * sigma);
  parcel.unused = 0.f;
  parcel.unused_2 = 0.f;
  return true;
}

void Dust::At(double t, std::vector<DustParcel>& parcels) const {
  auto earlier = [](const Emission& e, double time) { return e.time < time; };
  const auto first = std::lower_bound(emissions_.begin(), emissions_.end(),
                                      t - kLongestAge, earlier);
  const auto last =
    std::lower_bound(first, emissions_.end(), t, earlier);
  /* fewer of the parcels that spread if there are too many */
  for(float share = 1.f; ; share *= 0.6f) {
    parcels.clear();
    DustParcel parcel;
    for(auto e = last; e != first;) { /* the newest first */
      --e;
      if(Parcel(*e, float(t - e->time), share, parcel)) {
        parcels.push_back(parcel);
      }
    }
    if(parcels.size() <= size_t(kMostParcels) || share < 0.05f) {
      break;
    }
  }
  if(parcels.size() > size_t(kMostParcels)) {
    parcels.resize(size_t(kMostParcels));
  }
}

} // namespace gui
} // namespace shift
