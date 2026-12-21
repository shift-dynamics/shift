/* the flames of the bangs in an exhaust (shift::gui::Flames) */

#include <vector>

#include <gtest/gtest.h>

#include "shift/gui/flames.h"

namespace shift {
namespace test {

TEST(Flames, BurnAsTheirBangsDo) {
  shift::gui::Flames flames;
  flames.Add(0, 1.0, 1.0);
  flames.Add(1, 1.02, 0.2);
  const ksl_vec3f_t pipe = ksl_vec3f(1.f, 2.f, -0.3f);
  const ksl_vec3f_t axis = ksl_vec3f(-1.f, 0.f, 0.f);
  const auto at = [&](int engine, double t) {
    std::vector<shift::gui::Flame> list;
    flames.At(engine, t, pipe, axis, list);
    return list;
  };
  EXPECT_TRUE(at(0, 0.999).empty());
  EXPECT_TRUE(at(0, 1.0 + shift::gui::Flames::kDuration + 0.001).empty());
  const auto large = at(0, 1.03), small = at(1, 1.05);
  ASSERT_EQ(large.size(), 1u);
  ASSERT_EQ(small.size(), 1u);
  EXPECT_GT(large[0].length, 2.f * small[0].length);
  EXPECT_GT(large[0].brightness, small[0].brightness);
  /* at the tailpipe while the fuel burns, then away from it */
  EXPECT_FLOAT_EQ(large[0].base[0], 1.f);
  EXPECT_LT(at(0, 1.1)[0].base[0], 1.f);
  /* the same again, whatever was asked in between */
  EXPECT_EQ(at(0, 1.03)[0].length, large[0].length);
  EXPECT_GT(flames.Light(0, 1.03), flames.Light(1, 1.05));
  EXPECT_EQ(flames.Light(0, 0.5), 0.f);
}

TEST(Flames, NoMoreThanAreDrawn) {
  shift::gui::Flames flames;
  for(int k = 0; k < 30; k++) {
    flames.Add(0, 1.0 + 0.002 * k, 0.5);
  }
  std::vector<shift::gui::Flame> list;
  flames.At(0, 1.06, ksl_vec3f(0.f, 0.f, 0.f), ksl_vec3f(1.f, 0.f, 0.f),
            list);
  EXPECT_EQ(list.size(), size_t(shift::gui::Flames::kMost));
}

} // namespace test
} // namespace shift
