/* the dust raised by wheels and impacts (shift::gui::Dust): its amount, the
ejection speeds of impacts, and its motion */

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "shift/gui/dust.h"

namespace shift {
namespace test {

/* grounds with the values of the dust's former table of words: the silt of
gravel and loam the mean of the EPA's samples of quarries' haul roads and
construction sites (AP-42, table 13.2.2-1), the rest estimates */
static shift::gui::DustGround Ground(float silt, float density, float loose,
                                     float clay,
                                     const ksl_vec3f_t& reflectance) {
  shift::gui::DustGround ground;
  ground.silt = silt;
  ground.density = density;
  ground.loose = loose;
  ground.clay = clay;
  ground.reflectance = reflectance;
  ground.color = shift::gui::DustGround::Albedo(reflectance);
  return ground;
}
static shift::gui::DustGround Gravel() {
  return Ground(8.3f, 1700.f, 1e-3f, 5.f, ksl_vec3f(0.29f, 0.22f, 0.15f));
}
static shift::gui::DustGround Loam() {
  return Ground(8.5f, 1500.f, 0.3e-3f, 12.f, ksl_vec3f(0.25f, 0.18f, 0.12f));
}
static shift::gui::DustGround DrySand() {
  return Ground(2.5f, 1600.f, 1e-3f, 3.f, ksl_vec3f(0.45f, 0.36f, 0.24f));
}

static shift::gui::DustWheel RollingWheel(float speed, float slip) {
  shift::gui::DustWheel wheel;
  wheel.contact = true;
  wheel.normal = ksl_vec3f(0.f, 0.f, -1.f);
  wheel.axle = ksl_vec3f(0.f, 1.f, 0.f);
  wheel.velocity = ksl_vec3f(speed, 0.f, 0.f);
  wheel.slip = ksl_vec3f(-slip, 0.f, 0.f);
  wheel.load = 3000.f;
  wheel.ground = Gravel();
  return wheel;
}

/* the mass seen: the integral of the extinction of each parcel over its
particles' area per mass, of fine dust (1/(2650 10e-6 / 3)) */
static double Extinction(const std::vector<shift::gui::DustParcel>& parcels) {
  double total = 0.0;
  for(const auto& p : parcels) {
    total += p.extinction * std::pow(2.0 * M_PI, 1.5) * std::pow(p.sigma, 3);
  }
  return total;
}

/* a ground that sets nothing raises no dust, rolling or sliding */
TEST(Dust, DefaultGroundRaisesNone) {
  auto wheel = RollingWheel(25.f, 5.f);
  wheel.ground = shift::gui::DustGround();
  EXPECT_EQ(shift::gui::Dust::WheelRate(wheel), 0.f);
  EXPECT_EQ(shift::gui::Dust::LooseRate(wheel), 0.f);
}

/* the fine dust a wheel raises goes as the silt of the ground: the share
the air lofts in proportion, and that the thrown soil knocks loose a little
faster, its soil and its efficiency each going as the silt */
TEST(Dust, FineDustGoesAsTheSilt) {
  for(float speed : {2.f, 10.f, 25.f}) {
    auto wheel = RollingWheel(speed, 0.2f * speed);
    wheel.ground = Loam();
    const float rate = shift::gui::Dust::WheelRate(wheel);
    wheel.ground.silt *= 2.f;
    const float doubled = shift::gui::Dust::WheelRate(wheel);
    EXPECT_GE(doubled, 2.f * rate * (1.f - 1e-6f)) << speed;
    EXPECT_LT(doubled, 4.f * rate) << speed;
  }
}

/* the ford's saturated grounds, the wet band of dirt of 15 percent clay at 55
percent moisture and the river's gravel bed at 43 percent, raise little:
under a fifteenth of the dust of the same ground dry, from a walking pace
to 10 m/s, by the threshold and the binding their water raises alone */
TEST(Dust, SaturatedGroundRaisesLittle) {
  for(float speed : {0.5f, 2.f, 5.f, 10.f}) {
    auto wheel = RollingWheel(speed, 0.2f * speed);
    for(auto [ground, moisture] :
        {std::pair{Ground(8.5f, 1500.f, 0.3e-3f, 15.f,
                          ksl_vec3f(0.25f, 0.18f, 0.12f)),
                   55.f},
         std::pair{Gravel(), 43.f}}) {
      wheel.ground = ground;
      const float dry = shift::gui::Dust::WheelRate(wheel);
      ASSERT_GT(dry, 0.f);
      wheel.ground.moisture = moisture;
      EXPECT_LT(shift::gui::Dust::WheelRate(wheel), dry / 15.f) << speed;
    }
  }
}
/* moist ground raises less dust than dry, falling as the moisture rises
past what the clay holds (Fecan et al.'s w'), without a step: as much as dry
up to w', then non-increasing, and just past w' the closer to dry the closer
the moisture is to w', at a walking pace and a run */
TEST(Dust, MoistGroundRaisesLessWithoutAStep) {
  for(float speed : {1.5f, 25.f}) {
    auto wheel = RollingWheel(speed, 0.2f * speed);
    wheel.ground = Loam();
    const float held = wheel.ground.HeldWater();
    ASSERT_GT(held, 0.f);
    const float dry = shift::gui::Dust::WheelRate(wheel);
    ASSERT_GT(dry, 0.f) << speed;
    float last = dry;
    const float step = 0.01f;
    for(float w = step; w <= 60.f; w += step) {
      wheel.ground.moisture = w;
      const float rate = shift::gui::Dust::WheelRate(wheel);
      if(w <= held) {
        EXPECT_EQ(rate, dry) << speed << " " << w;
      } else {
        EXPECT_LE(rate, last * (1.f + 1e-6f)) << speed << " " << w;
      }
      last = rate;
    }
    EXPECT_LT(last, 0.2f * dry) << speed;
    float drop = 1.f;
    for(float past : {1e-1f, 1e-2f, 1e-3f, 1e-4f}) {
      wheel.ground.moisture = held + past;
      const float now = 1.f - shift::gui::Dust::WheelRate(wheel) / dry;
      EXPECT_GE(now, 0.f) << speed << " " << past;
      EXPECT_LT(now, drop) << speed << " " << past;
      drop = now;
    }
    EXPECT_LT(drop, 5e-3f) << speed;
  }
}

/* AP-42, 13.2.2, equation 1b at 30 mph and 12 percent silt: 6 lb per
vehicle mile, 1691 g per km, of which a wheel loosens a quarter as silt */
TEST(Dust, RateOfARollingWheel) {
  auto wheel = RollingWheel(30.f * 0.44704f, 0.f);
  wheel.ground.silt = 12.f;
  EXPECT_NEAR(0.12f * shift::gui::Dust::LooseRate(wheel) / wheel.velocity.x,
              6.0 * 281.9e-6 / 4.0, 1e-6);
  /* lofted, a share of it */
  const float rolling = shift::gui::Dust::WheelRate(wheel);
  EXPECT_GT(rolling, 0.f);
  /* sliding raises more, off the ground nothing */
  wheel.slip = ksl_vec3f(0.f, 6.f, 0.f);
  EXPECT_GT(shift::gui::Dust::WheelRate(wheel), 2.f * rolling);
  wheel.contact = false;
  EXPECT_EQ(shift::gui::Dust::WheelRate(wheel), 0.f);
  EXPECT_EQ(shift::gui::Dust::LooseRate(wheel), 0.f);
}

/* the threshold of Shao and Lu (2000) for the loosened soil, raised by the
water beyond that the clay holds (Fecan et al., 1999); the friction velocity
of the wake rises with the speed */
TEST(Dust, ThresholdAndWake) {
  shift::gui::DustGround ground = Loam();
  const float dry = shift::gui::Dust::ThresholdFriction(ground);
  EXPECT_GT(dry, 0.f);
  ground.moisture = 10.f;
  const float damp = shift::gui::Dust::ThresholdFriction(ground);
  EXPECT_GT(damp, dry);
  ground.moisture = 25.f;
  EXPECT_GT(shift::gui::Dust::ThresholdFriction(ground), damp);
  /* the clay holds the first water */
  ground.moisture = 0.5f;
  EXPECT_EQ(shift::gui::Dust::ThresholdFriction(ground), dry);

  EXPECT_EQ(shift::gui::Dust::WakeFriction(0.f), 0.f);
  float last = 0.f;
  for(float u = 1.f; u < 40.f; u *= 1.5f) {
    const float w = shift::gui::Dust::WakeFriction(u);
    EXPECT_GT(w, last);
    EXPECT_LT(w, u);
    last = w;
  }
  EXPECT_EQ(shift::gui::Dust::Entrained(0.1f, 0.2f), 0.f);
  EXPECT_GT(shift::gui::Dust::Entrained(0.4f, 0.2f),
            shift::gui::Dust::Entrained(0.3f, 0.2f));
  EXPECT_LT(shift::gui::Dust::Entrained(10.f, 0.2f), 1.f);

  /* a particle thrown up lands slower than it left, slowed by the air, and
  thrown faster lands faster */
  const float settling = shift::gui::Dust::SettlingSpeed(150e-6f, 9.81f);
  const float slow = shift::gui::Dust::ImpactSpeed(1.f, 1.f, settling, 9.81f);
  const float fast = shift::gui::Dust::ImpactSpeed(8.f, 8.f, settling, 9.81f);
  EXPECT_LT(slow, std::sqrt(2.f));
  EXPECT_GT(fast, slow);
  EXPECT_LT(fast, std::sqrt(128.f));
}

/* a wheel slipping slowly through dry loam raises far less dust per metre
than the same wheel at rally speed, rising with the speed, and less on
wetter soil */
TEST(Dust, SlowWheelsRaiseLittle) {
  const auto wheel_on = [](float speed, float slip, float moisture) {
    auto wheel = RollingWheel(speed, slip);
    wheel.ground = Loam();
    wheel.ground.moisture = moisture;
    wheel.load = 8000.f;
    return wheel;
  };
  const auto per_metre = [](const shift::gui::DustWheel& wheel) {
    return shift::gui::Dust::WheelRate(wheel) / wheel.velocity.x;
  };
  const float crawl = per_metre(wheel_on(1.4f, 0.3f, 0.f));
  const float rally = per_metre(wheel_on(25.f, 0.3f * 25.f / 1.4f, 0.f));
  EXPECT_LT(crawl, 0.01f * rally);
  float last = 0.f;
  for(float speed = 2.f; speed < 30.f; speed *= 1.4f) {
    const float rate = per_metre(wheel_on(speed, 0.2f * speed, 0.f));
    EXPECT_GT(rate, last);
    last = rate;
  }
  EXPECT_LT(per_metre(wheel_on(15.f, 3.f, 20.f)),
            per_metre(wheel_on(15.f, 3.f, 0.f)));
  /* the soil it loosens it still throws, low */
  const auto slow = wheel_on(1.4f, 0.3f, 0.f);
  EXPECT_GT(shift::gui::Dust::LooseRate(slow), 0.f);
}

/* a wheel at 2 m/s through water for 2 s, then out of it on gravel: no
dust in the water nor for the first kWetDistance after it, then rising over
kDryingDistance to the dust of a wheel that was never wet */
TEST(Dust, NoneFromAWetTire) {
  const float speed = 2.f;
  const double dt = 0.05;
  shift::gui::Dust wet;
  shift::gui::Dust dry;
  double t = 0.0;
  auto roll = [&](double until, bool in_water) {
    for(; t < until - 1e-9;) {
      t += dt;
      auto wheel = RollingWheel(speed, 0.1f);
      wheel.position = ksl_vec3f(float(speed * t), 0.f, 0.f);
      dry.AddWheel(0, t, wheel);
      wheel.wet = in_water;
      wet.AddWheel(0, t, wheel);
    }
  };
  roll(2.0, true);
  EXPECT_EQ(wet.get_mass(), 0.0);
  EXPECT_GT(dry.get_mass(), 0.0);
  /* 10 m at 2 m/s */
  roll(2.0 + shift::gui::Dust::kWetDistance / speed - dt, false);
  EXPECT_EQ(wet.get_mass(), 0.0);
  /* dry again after the next 10 m, at the full rate */
  roll(2.0 + (shift::gui::Dust::kWetDistance +
              shift::gui::Dust::kDryingDistance) / speed + 0.5,
       false);
  const double wet_before = wet.get_mass();
  const double dry_before = dry.get_mass();
  EXPECT_GT(wet_before, 0.0);
  roll(t + 1.0, false);
  EXPECT_NEAR(wet.get_mass() - wet_before, dry.get_mass() - dry_before,
              1e-6 * dry.get_mass());
  EXPECT_FLOAT_EQ(shift::gui::Dust::Dryness(15.f), 0.5f);
}

/* below AP-42's 10 mph the soil loosened per metre is that at 10 mph; the
slip of traffic (kTrafficSlip) adds none, a spinning wheel much */
TEST(Dust, LooseningBySpeedAndSlip) {
  const float mph = 0.44704f;
  const auto per_metre = [](const shift::gui::DustWheel& wheel) {
    return shift::gui::Dust::LooseRate(wheel) / wheel.velocity.x;
  };
  const float at_10 = per_metre(RollingWheel(10.f * mph, 0.f));
  EXPECT_NEAR(per_metre(RollingWheel(5.f * mph, 0.f)), at_10, 1e-3f * at_10);
  EXPECT_NEAR(per_metre(RollingWheel(20.f * mph, 0.f)),
              at_10 * std::pow(2.f, 0.3f), 1e-3f * at_10);
  EXPECT_EQ(shift::gui::Dust::LooseRate(RollingWheel(0.f, 0.f)), 0.f);

  /* a heavy wheel crawling up a grade, slipping 3 percent: only what it
  loosens rolling, and no fine dust lofted */
  auto crawl = RollingWheel(1.8f, 0.03f * 1.8f);
  crawl.load = 25000.f;
  EXPECT_EQ(shift::gui::Dust::LooseRate(crawl),
            shift::gui::Dust::LooseRate(RollingWheel(1.8f, 0.f)));

  /* spinning in place, the tread 3 m/s over the ground */
  auto spinning = RollingWheel(0.f, 3.f);
  EXPECT_GT(shift::gui::Dust::LooseRate(spinning),
            shift::gui::Dust::LooseRate(RollingWheel(30.f * mph, 0.f)));
}

/* the same dust however the run is cut into output times, shown in any
order, and no dust before it is raised */
/* the tread lets go of the soil at the speed of its surface over the
ground, omega r with the slip (Dust::ReleaseSpeed), and the wake lifts the
fine dust with the hub's speed: a wheel's dust rises higher the faster it
goes and the more its tread slips, with no bound */
static float Highest(shift::gui::DustWheel wheel, float speed) {
  shift::gui::Dust dust;
  dust.Clear();
  std::vector<shift::gui::DustParcel> parcels;
  float top = 0.f;
  for(int k = 0; k <= 40; k++) {
    const double t = 0.025 * k;
    wheel.position = ksl_vec3f(float(speed * t), 0.f, 0.f);
    dust.AddWheel(0, t, wheel);
    if(k > 0) {
      dust.At(t, parcels);
      for(const auto& p : parcels) {
        top = std::max(top, -p.position[2]); /* z down */
      }
    }
  }
  return top;
}

TEST(Dust, ThrowsHigherFasterAndSlipping) {
  /* rolling, the tread's surface goes at the hub's speed; spinning, faster
  by the slip */
  EXPECT_FLOAT_EQ(shift::gui::Dust::ReleaseSpeed(RollingWheel(5.f, 0.f)),
                  5.f);
  EXPECT_FLOAT_EQ(shift::gui::Dust::ReleaseSpeed(RollingWheel(1.4f, 1.5f)),
                  2.9f);
  const float walking = Highest(RollingWheel(1.4f, 1.5f), 1.4f);
  const float fast = Highest(RollingWheel(20.f, 1.f), 20.f);
  EXPECT_GT(walking, 0.f);
  EXPECT_GT(fast, 2.f * walking);
  /* the same speed, slipping more */
  EXPECT_GT(Highest(RollingWheel(8.f, 6.f), 8.f),
            Highest(RollingWheel(8.f, 0.5f), 8.f));
}

TEST(Dust, ShownInAnyOrder) {
  shift::gui::Dust coarse, fine;
  coarse.Clear();
  fine.Clear();
  for(int k = 0; k <= 400; k++) {
    auto wheel = RollingWheel(15.f, 2.f);
    const double t = 0.005 * k;
    wheel.position = ksl_vec3f(float(15.0 * t), 0.f, 0.f);
    fine.AddWheel(0, t, wheel);
    if(k % 4 == 0) {
      coarse.AddWheel(0, t, wheel);
    }
  }
  EXPECT_NEAR(coarse.get_mass(), fine.get_mass(), 1e-3 * fine.get_mass());
  std::vector<shift::gui::DustParcel> a, b;
  fine.At(0.0, a);
  EXPECT_TRUE(a.empty());
  fine.At(2.0, a);
  ASSERT_FALSE(a.empty());
  fine.At(1.0, b);
  fine.At(2.0, b);
  ASSERT_EQ(a.size(), b.size());
  for(size_t k = 0; k < a.size(); k++) {
    EXPECT_EQ(a[k].position[0], b[k].position[0]);
    EXPECT_EQ(a[k].extinction, b[k].extinction);
    EXPECT_TRUE(std::isfinite(a[k].extinction) && a[k].sigma > 0.f);
    /* up is -z; a thrown parcel back on the ground fades out within 0.15 m
    and its spread below it (Dust::Parcel) */
    EXPECT_LT(a[k].position[2], 0.15f + 2.f * a[k].sigma);
  }
  /* parcels left out as the dust spreads leave its amount the same */
  const double at_stop = Extinction(a);
  fine.At(6.0, b);
  EXPECT_LT(b.size(), a.size());
  EXPECT_GT(Extinction(b), 0.1 * at_stop);
  EXPECT_LT(Extinction(b), at_stop);
  fine.At(100.0, b);
  EXPECT_TRUE(b.empty());
}

TEST(Dust, EjectaOfAnImpact) {
  using shift::gui::Dust;
  /* the crater grows as U^(2 mu / (2 + mu)), mu = 0.45 */
  const float r1 = Dust::CraterRadius(0.2f, 5.f, 9.81f);
  const float r2 = Dust::CraterRadius(0.2f, 10.f, 9.81f);
  EXPECT_NEAR(std::log2(r2 / r1), 0.9 / 2.45, 1e-4);
  EXPECT_GT(r1, 0.2f);
  /* fastest at the body, nothing at the rim */
  EXPECT_GT(Dust::EjectionSpeed(0.2f, 0.2f, 5.f, r1),
            Dust::EjectionSpeed(0.5f * (0.2f + r1), 0.2f, 5.f, r1));
  EXPECT_EQ(Dust::EjectionSpeed(r1, 0.2f, 5.f, r1), 0.f);

  shift::gui::DustImpact impact;
  impact.normal = ksl_vec3f(0.f, 0.f, -1.f);
  impact.radius = 0.2f;
  impact.volume = 0.01f;
  impact.work = 2000.f;
  impact.ground = DrySand();
  auto highest = [&](float speed, double t) {
    Dust dust;
    dust.Clear();
    impact.speed = speed;
    dust.AddImpact(0.0, 0.01, impact);
    std::vector<shift::gui::DustParcel> parcels;
    dust.At(t, parcels);
    float top = 0.f;
    for(const auto& p : parcels) {
      top = std::max(top, -p.position[2]);
    }
    return top;
  };
  EXPECT_GT(highest(10.f, 0.2), 1.5f * highest(4.f, 0.2));
  /* pressed down slowly, the soil is not thrown */
  EXPECT_LT(Dust::CraterRadius(0.2f, 0.1f, 9.81f), 0.2f);
}

/* a body that comes at an angle throws more ahead, and farther; straight
down, as much to each side */
TEST(Dust, ObliqueImpactThrowsAhead) {
  using shift::gui::Dust;
  shift::gui::DustImpact impact;
  impact.normal = ksl_vec3f(0.f, 0.f, -1.f);
  impact.radius = 0.2f;
  impact.volume = 0.03f;
  impact.work = 2000.f;
  impact.speed = 10.f;
  impact.ground = DrySand();
  struct Sides {
    double ahead = 0.0, behind = 0.0;
  };
  auto thrown = [&](const ksl_vec3f_t& velocity) {
    Dust dust;
    dust.Clear();
    impact.velocity = velocity;
    dust.AddImpact(0.0, 0.01, impact);
    std::vector<shift::gui::DustParcel> parcels;
    dust.At(0.15, parcels);
    Sides sides;
    for(const auto& p : parcels) {
      const double amount = p.extinction * std::pow(double(p.sigma), 3);
      (p.position[1] > 0.f ? sides.ahead : sides.behind) += amount;
    }
    return sides;
  };
  const Sides straight = thrown(ksl_vec3f(0.f, 0.f, 10.f));
  EXPECT_NEAR(straight.ahead / straight.behind, 1.0, 0.15);
  const Sides oblique = thrown(ksl_vec3f(0.f, 17.3f, 10.f));
  EXPECT_GT(oblique.ahead / oblique.behind, 3.0);
}

/* more dust than is drawn at once is thinned evenly: the oldest is not left
out, and the amount does not jump as the number of parcels passes the limit */
TEST(Dust, ManyParcelsKeepTheAmount) {
  shift::gui::DustImpact impact;
  impact.normal = ksl_vec3f(0.f, 0.f, -1.f);
  impact.radius = 0.3f;
  impact.volume = 0.1f;
  impact.work = 2000.f;
  impact.speed = 8.f;
  impact.ground = DrySand();
  auto amount = [&impact](int impacts, size_t& count) {
    shift::gui::Dust dust;
    dust.Clear();
    for(int k = 0; k < impacts; k++) {
      impact.position = ksl_vec3f(100.f * float(k), 0.f, 0.f);
      dust.AddImpact(0.01 * k, 0.01 * (k + 1), impact);
    }
    std::vector<shift::gui::DustParcel> parcels;
    dust.At(0.01 * impacts + 0.2, parcels);
    count = parcels.size();
    float nearest = 1e9f;
    for(const auto& p : parcels) {
      nearest = std::min(nearest, std::fabs(p.origin[0]));
    }
    EXPECT_LT(nearest, 10.f); /* of the first impact */
    return Extinction(parcels) / double(impacts);
  };
  size_t few = 0, many = 0;
  const double one = amount(10, few);
  const double each = amount(60, many);
  EXPECT_LT(many, size_t(shift::gui::Dust::kMostParcels) + 1);
  EXPECT_GT(many, size_t(shift::gui::Dust::kMostParcels) / 4);
  EXPECT_NEAR(each, one, 0.3 * one);
}

/* settling speeds of quartz in air: Stokes' law for 10 um, about 8 mm/s;
about 1 m/s for 150 um */
TEST(Dust, SettlingSpeeds) {
  EXPECT_NEAR(shift::gui::Dust::SettlingSpeed(10e-6f, 9.81f), 0.008, 0.001);
  EXPECT_NEAR(shift::gui::Dust::SettlingSpeed(150e-6f, 9.81f), 1.0, 0.2);
}

/* the eddies neither gather nor spread the dust */
TEST(Dust, EddiesHaveNoDivergence) {
  using shift::gui::Dust;
  const float h = 1e-2f;
  for(int k = 0; k < 20; k++) {
    const ksl_vec3f_t p =
      ksl_vec3f(0.37f * float(k), 1.f - 0.21f * float(k), 0.13f * float(k));
    float divergence = 0.f, gradient = 0.f;
    for(int i = 0; i < 3; i++) {
      ksl_vec3f_t a = p, b = p;
      a.at[i] -= h;
      b.at[i] += h;
      const ksl_vec3f_t u = Dust::Eddies(a), v = Dust::Eddies(b);
      divergence += (v.at[i] - u.at[i]) / (2.f * h);
      for(int j = 0; j < 3; j++) {
        gradient += std::fabs(v.at[j] - u.at[j]) / (2.f * h);
      }
    }
    EXPECT_LT(std::fabs(divergence), 0.01f * gradient + 1e-3f);
  }
}

/* the shell of a box holds the box, and cuts its corners nowhere */
TEST(Dust, ShellHoldsTheBody) {
  shift::gui::DustShell shell;
  for(int k = 0; k < 8; k++) {
    shell.Include(ksl_vec3f(k & 1 ? 2.f : -2.f, k & 2 ? 1.f : -1.f,
                            k & 4 ? 0.f : -1.5f));
  }
  const auto outside = [&](const ksl_vec3f_t& p) {
    float out = -1e30f;
    for(int k = 0; k < shift::gui::DustShell::kAxes; k++) {
      const float c = ksl_dot_vvf(&shift::gui::DustShell::Axis(k), &p);
      out = std::max(out, std::max(shell.low[k] - c, c - shell.high[k]));
    }
    return out;
  };
  EXPECT_LT(outside(ksl_vec3f(0.f, 0.f, -0.7f)), -0.5f);
  EXPECT_NEAR(outside(ksl_vec3f(2.f, 1.f, 0.f)), 0.f, 1e-5f);
  EXPECT_GT(outside(ksl_vec3f(2.2f, 0.f, -0.7f)), 0.19f);
}

/* a car drives over the dust of its front wheel: the fine dust goes past its
side, not through it nor out of its back, that of the rear wheel stays behind
it, and the times shown may come in any order */
TEST(Dust, GoesAroundTheBody) {
  shift::gui::DustShell shell;
  for(int k = 0; k < 8; k++) {
    shell.Include(ksl_vec3f(k & 1 ? 2.f : -2.f, k & 2 ? 0.9f : -0.9f,
                            k & 4 ? -0.15f : -1.4f));
  }
  /* the fine dust within the body's width and length, or right behind it,
  as a share of all of it, for a wheel at x */
  auto run = [&](float x, bool body, double& across) {
    shift::gui::Dust dust;
    dust.Clear();
    std::vector<shift::gui::DustParcel> parcels, again;
    for(int k = 0; k <= 60; k++) {
      const double t = 0.025 * k;
      const float car = float(20.0 * t);
      auto wheel = RollingWheel(20.f, 1.f);
      wheel.position = ksl_vec3f(car + x, 0.7f, 0.f);
      dust.AddWheel(0, t, wheel);
      if(body) {
        ksl_SE3f_t pose = ksl_SE3f(1.f, 0.f, 0.f, car, 0.f, 1.f, 0.f, 0.f,
                                   0.f, 0.f, 1.f, 0.f);
        dust.AddShell(0, t, shell, pose);
      }
    }
    dust.At(1.5, parcels);
    dust.At(0.7, again);
    dust.At(1.5, again);
    EXPECT_EQ(parcels.size(), again.size());
    double all = 0.0, within = 0.0;
    across = 0.0;
    for(size_t k = 0; k < std::min(parcels.size(), again.size()); k++) {
      const auto& p = parcels[k];
      EXPECT_EQ(p.position[1], again[k].position[1]);
      const double amount = p.extinction * std::pow(double(p.sigma), 3);
      const float ahead = p.position[0] - 30.f;
      if(ahead < 0.5f && ahead > -4.f) { /* behind the front wheel */
        all += amount;
        within += std::fabs(p.position[1]) < 0.9f ? amount : 0.0;
        across += p.position[1] * amount;
      }
    }
    across /= all;
    return within / all;
  };
  double across = 0.0;
  EXPECT_GT(run(1.3f, false, across), 0.5);
  EXPECT_LT(run(1.3f, true, across), 0.05);
  EXPECT_GT(across, 0.9); /* the wheel's own side */
  EXPECT_GT(run(-1.6f, true, across), 0.5);
}

} // namespace test
} // namespace shift
