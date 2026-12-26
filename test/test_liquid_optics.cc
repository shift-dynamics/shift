/* the optics of a clear liquid in the raster viewer (LiquidOptics): the
refractive indices of the channels from the index at the d line and the Abbe
number, by Cauchy's equation */

#include <gtest/gtest.h>

#include "shift/gui/liquid_optics.h"

namespace shift {
namespace test {

/* the fit keeps the index at the d line, and the Abbe number:
(n_d - 1) / (n_F - n_C) */
TEST(LiquidOptics, KeepsTheIndexAndTheAbbeNumber) {
  for(const double n_d : {1.333, 1.5168, 1.7}) {
    for(const double abbe : {20.0, 55.7, 64.17}) {
      EXPECT_NEAR(shift::gui::LiquidOptics::RefractiveIndex(n_d, abbe, shift::gui::LiquidOptics::kD), n_d, 1e-12);
      const double n_f = shift::gui::LiquidOptics::RefractiveIndex(n_d, abbe, shift::gui::LiquidOptics::kF);
      const double n_c = shift::gui::LiquidOptics::RefractiveIndex(n_d, abbe, shift::gui::LiquidOptics::kC);
      EXPECT_NEAR((n_d - 1.0) / (n_f - n_c), abbe, 1e-9 * abbe);
    }
  }
  EXPECT_EQ(shift::gui::LiquidOptics::RefractiveIndex(1.333, 0.0, 450.0), 1.333);
}

/* water (n_d = 1.333, V = 55.7): normal dispersion, the index falls from
blue to red, by (n_d - 1) / V = 0.0060 between the F and C lines; the
channels' wavelengths lie between them but for blue, a little beyond F */
TEST(LiquidOptics, WaterChannels) {
  const ksl_vec3f_t n = shift::gui::LiquidOptics::ChannelIndices(1.333f, 55.7f);
  EXPECT_LT(n.at[0], n.at[1]);
  EXPECT_LT(n.at[1], n.at[2]);
  EXPECT_NEAR(n.at[0], 1.33231, 1e-5);
  EXPECT_NEAR(n.at[1], 1.33431, 1e-5);
  EXPECT_NEAR(n.at[2], 1.33845, 1e-5);
  const ksl_vec3f_t none = shift::gui::LiquidOptics::ChannelIndices(1.333f, 0.f);
  for(int k = 0; k < 3; k++) {
    EXPECT_EQ(none.at[k], 1.333f);
  }
}

} // namespace test
} // namespace shift
