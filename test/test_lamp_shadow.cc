/* The shadows of the lamps in the raster view (shift::gui::LampShadow): the
matrix that draws the depth on a face of the cube about a lamp and the
lookup that the shader makes (lights.glsl LampShadow, which Project
repeats) must put a point at the same place of the same face, at the same
depth, or a lamp would shadow the wrong side of what it lights */

#include <gtest/gtest.h>

#include <cmath>

#include "shift/gui/lamp_shadow.h"

namespace shift {
namespace test {

TEST(LampShadow, TheMatrixOfAFacePutsAPointWhereTheShaderLooks) {
  const ksl_vec3f_t light = ksl_vec3f(1.f, -2.f, -0.5f);
  const float near = shift::gui::LampShadow::kNear, far = 20.f;
  const ksl_vec3f_t offsets[] = {
    ksl_vec3f(3.f, 0.5f, -1.f),  ksl_vec3f(-3.f, 1.f, 0.2f),
    ksl_vec3f(0.4f, 2.f, -1.5f), ksl_vec3f(0.3f, -5.f, 2.f),
    ksl_vec3f(1.f, 0.2f, 4.f),   ksl_vec3f(-0.5f, 0.6f, -0.9f)};
  int faces_seen = 0;
  for(const ksl_vec3f_t& d : offsets) {
    int face;
    float u, v, depth;
    shift::gui::LampShadow::Project(d, near, far, face, u, v, depth);
    faces_seen |= 1 << face;
    EXPECT_EQ(face, shift::gui::LampShadow::Face(d));
    for(bool zero_to_one : {true, false}) {
      float clip[16];
      shift::gui::LampShadow::Clip(face, light, near, far, zero_to_one, clip);
      const float p[4] = {light.x + d.x, light.y + d.y, light.z + d.z, 1.f};
      float c[4] = {0.f, 0.f, 0.f, 0.f};
      for(int r = 0; r < 4; r++) {
        for(int k = 0; k < 4; k++) {
          c[r] += clip[4 * k + r] * p[k]; // column major
        }
      }
      ASSERT_GT(c[3], 0.f);
      EXPECT_NEAR(0.5f * c[0] / c[3] + 0.5f, u, 1e-5f);
      EXPECT_NEAR(0.5f * c[1] / c[3] + 0.5f, v, 1e-5f);
      // the depth stored: z / w in Vulkan, (z / w + 1) / 2 in OpenGL
      const float stored =
        zero_to_one ? c[2] / c[3] : 0.5f * (c[2] / c[3] + 1.f);
      EXPECT_NEAR(stored, depth, 1e-5f);
    }
    // the depth back to the distance along the face's axis
    const int k = face / 2;
    EXPECT_NEAR(shift::gui::LampShadow::Distance(depth, near, far),
                std::fabs(d.at[k]), 1e-3f * std::fabs(d.at[k]));
  }
  EXPECT_EQ(faces_seen, 63); // all six faces
}

TEST(LampShadow, ALampReachesAsFarAsItLightsMoreThanTheLevel) {
  const float attenuation[3] = {0.f, 0.f, 1.f};
  const float peak = 4.f * shift::gui::LampShadow::kLevel;
  EXPECT_NEAR(shift::gui::LampShadow::Reach(peak, attenuation), 2.f, 1e-4f);
  // no farther than kFarthest
  EXPECT_EQ(shift::gui::LampShadow::Reach(1e9f, attenuation),
            shift::gui::LampShadow::kFarthest);
}

} // namespace test
} // namespace shift
