#include "shift/gui/lamp_shadow.h"

#include <algorithm>
#include <cmath>

int shift::gui::LampShadow::Face(const ksl_vec3f_t& d) {
  const float a[3] = {std::fabs(d.x), std::fabs(d.y), std::fabs(d.z)};
  const int k = a[0] >= a[1] && a[0] >= a[2] ? 0 : (a[1] >= a[2] ? 1 : 2);
  return 2 * k + (d.at[k] < 0.f ? 1 : 0);
}

void shift::gui::LampShadow::Clip(int face, const ksl_vec3f_t& light,
                                  float near, float far, bool zero_to_one,
                                  float out[16]) {
  const int k = face / 2;
  const float sign = face % 2 == 0 ? 1.f : -1.f;
  // rows: x = d . e_(k+1), y = d . e_(k+2), w = sign d . e_k, z from w, of
  // d = p - light
  float rows[4][4] = {};
  rows[0][(k + 1) % 3] = 1.f;
  rows[1][(k + 2) % 3] = 1.f;
  rows[3][k] = sign;
  for(int r : {0, 1, 3}) {
    rows[r][3] = -(rows[r][0] * light.x + rows[r][1] * light.y +
                   rows[r][2] * light.z);
  }
  // depth a + b / w in [0, 1]: 0 at near, 1 at far
  const float a = far / (far - near);
  const float b = -far * near / (far - near);
  for(int c = 0; c < 4; c++) {
    rows[2][c] = a * rows[3][c] + (c == 3 ? b : 0.f);
    if(!zero_to_one) {
      rows[2][c] = 2.f * rows[2][c] - rows[3][c];
    }
  }
  for(int c = 0; c < 4; c++) {
    for(int r = 0; r < 4; r++) {
      out[4 * c + r] = rows[r][c];
    }
  }
}

void shift::gui::LampShadow::Project(const ksl_vec3f_t& d, float near,
                                     float far, int& face, float& u, float& v,
                                     float& depth) {
  face = Face(d);
  const int k = face / 2;
  const float w = std::fabs(d.at[k]);
  u = 0.5f * d.at[(k + 1) % 3] / w + 0.5f;
  v = 0.5f * d.at[(k + 2) % 3] / w + 0.5f;
  depth = far / (far - near) - far * near / ((far - near) * w);
}

float shift::gui::LampShadow::Distance(float depth, float near, float far) {
  const float a = far / (far - near);
  const float b = -far * near / (far - near);
  return b / std::min(depth - a, -1e-12f);
}

float shift::gui::LampShadow::Reach(float peak, const float attenuation[3]) {
  // peak / (c + l d + q d^2) = kLevel
  const float c = attenuation[0] - peak / kLevel;
  const float l = attenuation[1];
  const float q = attenuation[2];
  float d = kFarthest;
  if(q > 0.f) {
    d = (-l + std::sqrt(std::max(l * l - 4.f * q * c, 0.f))) / (2.f * q);
  } else if(l > 0.f) {
    d = -c / l;
  }
  return std::clamp(d, 2.f * kNear, kFarthest);
}
