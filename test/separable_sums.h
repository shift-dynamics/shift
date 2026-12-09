#ifndef SHIFT_TEST_SEPARABLE_SUMS_H_
#define SHIFT_TEST_SEPARABLE_SUMS_H_

/* body::Flex's blocks summed by classes of coordinates (Separable shapes)
against the same blocks summed over the points, at a deformed, moving state
of a turning reference frame */

#include <algorithm>
#include <cmath>
#include <vector>

#include <gtest/gtest.h>

#include "shift/core/body/flex.h"

static inline void
ExpectSeparableSumsArePointSums(shift::core::body::Flex* body,
                                const std::vector<double>& eta,
                                const std::vector<double>& eta_dot) {
  ASSERT_TRUE(body->get_separable_sums());
  const size_t n = body->get_elastic_count();
  const ksl_screw_t v_r = ksl_screw(0.7, -1.1, 0.4, 2.3, -0.9, 1.6);
  struct Blocks {
    ksl_inertia_t inertia;
    std::vector<ksl_coscrew_t> mass_be;
    ksl_coscrew_t bias_b;
    std::vector<double> bias_e;
  };
  auto evaluate = [&](bool separable) {
    body->set_separable_sums(separable);
    body->EvaluateElastic(eta.data(), eta_dot.data(), v_r);
    Blocks blocks;
    blocks.inertia = body->get_inertia_wrt_reference();
    blocks.mass_be.assign(body->get_mass_be(), body->get_mass_be() + n);
    blocks.bias_b = body->get_bias_b();
    blocks.bias_e.assign(body->get_bias_e(), body->get_bias_e() + n);
    return blocks;
  };
  const Blocks points = evaluate(false);
  const Blocks classes = evaluate(true);
  EXPECT_TRUE(body->get_separable_sums());

  /* relative to the largest entry of each kind */
  auto expect_near = [](const std::vector<double>& a,
                        const std::vector<double>& b, const char* what) {
    double scale = 0.0, error = 0.0;
    for(size_t k = 0; k < a.size(); k++) {
      scale = std::max(scale, std::abs(a[k]));
      error = std::max(error, std::abs(a[k] - b[k]));
    }
    EXPECT_LE(error, 1e-10 * scale) << what;
  };
  const ksl_inertia_t& I = points.inertia;
  const ksl_inertia_t& K = classes.inertia;
  expect_near({I.m, I.mt.x, I.mt.y, I.mt.z},
              {K.m, K.mt.x, K.mt.y, K.mt.z}, "mass and first moment");
  expect_near({I.Ixx, I.Iyy, I.Izz, I.Ixy, I.Iyz, I.Izx},
              {K.Ixx, K.Iyy, K.Izz, K.Ixy, K.Iyz, K.Izx}, "J");
  std::vector<double> a, b;
  for(size_t j = 0; j < n; j++) {
    for(int c = 0; c < 6; c++) {
      a.push_back(points.mass_be[j].at[c]);
      b.push_back(classes.mass_be[j].at[c]);
    }
  }
  expect_near(a, b, "M_be");
  expect_near({points.bias_b.lin.x, points.bias_b.lin.y, points.bias_b.lin.z,
               points.bias_b.ang.x, points.bias_b.ang.y, points.bias_b.ang.z},
              {classes.bias_b.lin.x, classes.bias_b.lin.y,
               classes.bias_b.lin.z, classes.bias_b.ang.x,
               classes.bias_b.ang.y, classes.bias_b.ang.z},
              "b_b");
  expect_near(points.bias_e, classes.bias_e, "b_e");
}

#endif
