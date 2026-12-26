/* the look of a gravel road in the viewer: the tires' marks
(shift::gui::TireMarks) and the stones the tires throw (shift::gui::Debris),
each a function of the time shown alone */

#include <cmath>
#include <vector>

#include <gtest/gtest.h>

#include "shift/gui/debris.h"
#include "shift/gui/dust.h"
#include "shift/gui/tire_marks.h"

namespace shift {
namespace test {

class GroundLook {
public:
  /* wheel k of four of a car driving along x at 15 m/s, weaving, at time t:
  its contact, on a ground with marks */
  static shift::gui::DustWheel Wheel(int k, double t) {
    shift::gui::DustWheel wheel;
    const float x = 15.f * float(t) + (k < 2 ? 1.25f : -1.25f);
    const float y = (k % 2 == 0 ? -0.78f : 0.78f) +
                    0.5f * std::sin(0.7f * float(t));
    wheel.contact = true;
    wheel.position = ksl_vec3f(x, y, 0.f);
    wheel.normal = ksl_vec3f(0.f, 0.f, -1.f);
    wheel.axle = ksl_vec3f(0.f, 1.f, 0.f);
    wheel.velocity = ksl_vec3f(15.f, 0.35f * std::cos(0.7f * float(t)), 0.f);
    wheel.slip = ksl_vec3f(-2.f * std::sin(float(t)), 0.5f, 0.f);
    wheel.width = 0.2f;
    wheel.load = 3000.f + 800.f * std::sin(2.f * float(t) + float(k));
    wheel.ground.marks = 0.25f;
    return wheel;
  }

  /* the marks of the wheels from 0 to end, logged every 0.01 s */
  static void Drive(shift::gui::TireMarks& marks, double end) {
    marks.Clear();
    for(int n = 0; 0.01 * n <= end + 1e-9; n++) {
      for(int k = 0; k < 4; k++) {
        marks.AddWheel(k, 0.01 * n, Wheel(k, 0.01 * n));
      }
    }
  }

  /* stones thrown from flat ground at z = 0 (z down), every 0.02 s from 0
  to end, from wheels driving along x */
  static void Throw(shift::gui::Debris& debris, double end) {
    debris.Clear(9.81f);
    debris.set_ground([](const ksl_vec3f_t& p, ksl_vec3f_t& surface,
                         ksl_vec3f_t& up) {
      surface = ksl_vec3f(p.x, p.y, 0.f);
      up = ksl_vec3f(0.f, 0.f, -1.f);
      return true;
    });
    shift::gui::DebrisSizes sizes;
    sizes.median = 0.008f;
    const float sines[2] = {0.13f, 0.30f};
    for(int n = 0; 0.02 * n <= end + 1e-9; n++) {
      const double t = 0.02 * n;
      for(int k = 0; k < 4; k++) {
        const shift::gui::DustWheel w = Wheel(k, t);
        debris.Throw(t, w.position, ksl_vec3f(0.f, 0.f, -1.f), w.axle, w.width,
                     w.velocity, ksl_vec3f(-3.f, 0.f, 0.f), 6.f, sines, 0.05f,
                     sizes);
      }
    }
  }
};

/* the marks at a time are those of the log up to it: a playback that seeks
to t shows what one that played from the start shows, and the marks laid
later do not show */
TEST(GroundLook, MarksAtATimeAreThoseLaidByThen) {
  shift::gui::TireMarks all, until;
  GroundLook::Drive(all, 6.0);
  GroundLook::Drive(until, 3.0);
  ASSERT_GT(all.get_pieces().size(), until.get_pieces().size());
  int marked = 0;
  for(float x = -2.f; x < 50.f; x += 0.37f) {
    for(float y = -1.6f; y < 1.6f; y += 0.05f) {
      const float a = all.At(x, y, 3.0), b = until.At(x, y, 3.0);
      ASSERT_NEAR(a, b, 1e-6f) << x << " " << y;
      marked += a > 0.1f;
      EXPECT_GE(a, 0.f);
      EXPECT_LE(a, 1.f);
    }
  }
  EXPECT_GT(marked, 100);
  /* none yet ahead of the car at 3 s (at x 45 m), and no marks off the
  ground with none */
  EXPECT_EQ(all.At(70.f, 0.78f, 3.0), 0.f);
  EXPECT_GT(all.At(70.f + 1.25f, -0.78f + 0.5f * std::sin(0.7f * 70.f / 15.f),
                   6.0),
            0.1f);
  shift::gui::TireMarks none;
  shift::gui::DustWheel bare = GroundLook::Wheel(0, 0.0);
  bare.ground.marks = 0.f;
  none.AddWheel(0, 0.0, bare);
  bare.position.x += 1.f;
  none.AddWheel(0, 0.1, bare);
  EXPECT_TRUE(none.get_pieces().empty());
}

/* the stones' poses are a function of the time alone: a debris thrown up to
t shows at t what one thrown for longer shows, the same each time it is
thrown; their sizes are those drawn, from the smallest to the largest */
TEST(GroundLook, StonesAreAFunctionOfTheTime) {
  shift::gui::Debris all, until, again;
  GroundLook::Throw(all, 4.0);
  GroundLook::Throw(until, 2.0);
  GroundLook::Throw(again, 4.0);
  ASSERT_GT(until.get_count(), 100u);
  std::vector<ksl_SE3f_t> a(shift::gui::Debris::kSlots),
    b(shift::gui::Debris::kSlots), c(shift::gui::Debris::kSlots);
  for(double t : {0.5, 1.3, 2.0}) {
    all.At(t, a.data());
    until.At(t, b.data());
    again.At(t, c.data());
    for(int k = 0; k < shift::gui::Debris::kSlots; k++) {
      for(int e = 0; e < 3; e++) {
        ASSERT_EQ(a[size_t(k)].t.at[e], b[size_t(k)].t.at[e]) << t << " " << k;
        ASSERT_EQ(a[size_t(k)].t.at[e], c[size_t(k)].t.at[e]) << t << " " << k;
      }
    }
  }
  int drawn = 0;
  for(size_t k = 0; k < all.get_count(); k++) {
    ksl_SE3f_t pose;
    float d = 0.f;
    drawn += all.StoneAt(k, 1.0, pose, d);
    EXPECT_GE(d, shift::gui::Debris::kDiameters[0]);
    EXPECT_LE(d, shift::gui::Debris::kDiameters[shift::gui::Debris::kSizes - 1]);
  }
  EXPECT_GT(drawn, 50);
}

/* a stone thrown from flat ground flies over it and comes to rest on it:
its center never below its half height (0.3 of its diameter) until it
sinks; and some fly, higher than a few centimetres */
TEST(GroundLook, StonesStayAboveTheGround) {
  shift::gui::Debris debris;
  GroundLook::Throw(debris, 1.0);
  float highest = 0.f;
  for(size_t k = 0; k < debris.get_count(); k++) {
    /* thrown by 1 s, none sinks before kRest */
    for(double t = 0.0; t < shift::gui::Debris::kRest; t += 0.005) {
      ksl_SE3f_t pose;
      float d = 0.f;
      if(!debris.StoneAt(k, t, pose, d)) {
        continue;
      }
      /* z down: the height is -z */
      ASSERT_GE(-pose.t.z, 0.3f * d - 1e-4f) << k << " " << t;
      highest = std::max(highest, -pose.t.z);
    }
  }
  EXPECT_GT(highest, 0.05f);
}

/* the stones drawn stand for equal shares of the mass, from the smallest to
the largest: the median by mass splits them in two halves */
TEST(GroundLook, StoneSizesByMass) {
  shift::gui::DebrisSizes sizes;
  sizes.median = 0.008f;
  sizes.smallest = 0.f + 1e-6f;
  sizes.largest = 1.f;
  EXPECT_NEAR(shift::gui::Debris::Diameter(sizes, 0.5f), 0.008f, 1e-4f);
  EXPECT_NEAR(shift::gui::Debris::Share(sizes, 0.f, 0.008f), 0.5f, 1e-4f);
  sizes.smallest = 0.003f;
  sizes.largest = 0.03f;
  float last = 0.f;
  for(float u = 0.f; u <= 1.f; u += 0.05f) {
    const float d = shift::gui::Debris::Diameter(sizes, u);
    EXPECT_GE(d, last);
    EXPECT_GE(d, 0.003f - 1e-7f);
    EXPECT_LE(d, 0.03f + 1e-7f);
    last = d;
  }
}

/* the stones are drawn one for one: the classes hold all the mass between
the smallest and largest, and a throw holds as many stones of each as its
mass does (the gravel surfacing of Skorseth and Selim's table 1, its finest
6 mm drawn) */
TEST(GroundLook, StonesThrownOneForOne) {
  shift::gui::DebrisSizes sizes;
  sizes.median = 0.0023f;
  sizes.spread = 0.54f;
  sizes.smallest = 0.006f;
  sizes.largest = 0.019f;
  float per_kg[shift::gui::Debris::kSizes];
  shift::gui::Debris::Classes(sizes, per_kg);
  float mass = 0.f;
  for(int s = 0; s < shift::gui::Debris::kSizes; s++) {
    const float d = shift::gui::Debris::kDiameters[s];
    mass += per_kg[s] * shift::gui::Debris::kStoneDensity * 3.14159265f / 6.f *
            d * d * d;
  }
  EXPECT_NEAR(mass, 1.f, 1e-5f);
  EXPECT_EQ(per_kg[shift::gui::Debris::kSizes - 1], 0.f); // over 19 mm
  shift::gui::Debris debris;
  debris.Clear(9.81f);
  const float sines[2] = {0.13f, 0.30f};
  const float kg = 0.01f;
  int expected = 0;
  for(int s = 0; s < shift::gui::Debris::kSizes; s++) {
    expected += int(std::floor(kg * per_kg[s]));
  }
  ASSERT_GT(expected, 5);
  ASSERT_LT(expected + shift::gui::Debris::kSizes,
            shift::gui::Debris::kMostPerThrow);
  debris.Throw(0.0, ksl_vec3f(0.f, 0.f, 0.f), ksl_vec3f(0.f, 0.f, -1.f),
               ksl_vec3f(0.f, 1.f, 0.f), 0.2f, ksl_vec3f(20.f, 0.f, 0.f),
               ksl_vec3f(-3.f, 0.f, 0.f), 6.f, sines, kg, sizes);
  EXPECT_GE(int(debris.get_count()), expected);
  EXPECT_LE(int(debris.get_count()), expected + shift::gui::Debris::kSizes);
}

/* the sizes of the stones change the grit thrown, sand and fine gravel
that falls within a few metres, not the dust lofted: the fine dust's mass is
that of the silt alone, the same with and without them; the grit's sand
hides more of the view while it flies */
TEST(GroundLook, StonesSizesLeaveTheDustAlone) {
  shift::gui::DebrisSizes sizes;
  sizes.median = 0.0023f;
  sizes.spread = 0.54f;
  sizes.smallest = 0.006f;
  sizes.largest = 0.019f;
  shift::gui::Dust plain, sized;
  plain.Clear(9.81f);
  sized.Clear(9.81f);
  for(int n = 0; n <= 100; n++) {
    for(int k = 0; k < 4; k++) {
      shift::gui::DustWheel wheel = GroundLook::Wheel(k, 0.01 * n);
      wheel.ground.silt = 8.3f;
      wheel.ground.clay = 5.f;
      wheel.ground.density = 1700.f;
      wheel.ground.loose = 1e-3f;
      plain.AddWheel(k, 0.01 * n, wheel);
      wheel.ground.thrown_stones = sizes;
      sized.AddWheel(k, 0.01 * n, wheel);
    }
  }
  ASSERT_GT(plain.get_mass(), 0.0);
  EXPECT_EQ(sized.get_mass(), plain.get_mass());
  EXPECT_GT(sized.get_stones().get_count(), 0u);
  EXPECT_EQ(plain.get_stones().get_count(), 0u);
  // the grit in the air just after: more of the view hidden by the sand
  const auto hidden = [](const shift::gui::Dust& dust, double t) {
    std::vector<shift::gui::DustParcel> parcels;
    dust.At(t, parcels);
    double area = 0.0;
    for(const shift::gui::DustParcel& p : parcels) {
      area += double(p.extinction) * double(p.sigma) * double(p.sigma) *
              double(p.sigma);
    }
    return area;
  };
  EXPECT_GT(hidden(sized, 1.0), hidden(plain, 1.0));
}

/* the dust a moist ground raises never grows with its water */
TEST(GroundLook, DustFallsWithTheMoisture) {
  shift::gui::DustWheel wheel = GroundLook::Wheel(0, 1.0);
  wheel.ground.silt = 8.3f;
  wheel.ground.clay = 5.f;
  wheel.ground.density = 1700.f;
  wheel.ground.loose = 1e-3f;
  float last = 1e30f;
  for(float moisture = 0.f; moisture <= 3.f; moisture += 0.1f) {
    wheel.ground.moisture = moisture;
    const float rate = shift::gui::Dust::WheelRate(wheel);
    EXPECT_LE(rate, last * (1.f + 1e-6f)) << moisture;
    last = rate;
  }
}

} // namespace test
} // namespace shift
