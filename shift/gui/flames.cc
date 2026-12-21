#include "shift/gui/flames.h"

#include <algorithm>
#include <cmath>

namespace shift {
namespace gui {

void Flames::Add(int engine, double time, double size) {
  /* the golden ratio spreads the seeds evenly */
  const double seed = double(bangs_.size()) * 0.6180339887498949;
  bangs_.push_back({engine, time, float(std::clamp(size, 0.0, 1.0)),
                    float(seed - std::floor(seed))});
}

std::vector<Flames::Bang>::const_iterator Flames::First(double time) const {
  return std::lower_bound(
    bangs_.begin(), bangs_.end(), time - kDuration,
    [](const Bang& bang, double t) { return bang.time < t; });
}

float Flames::Brightness(float size, double age) {
  if(age < 0.0 || age >= kDuration) {
    return 0.f;
  }
  const double rise = std::min(age / 0.004, 1.0);
  const double left =
    1.0 - std::max(age - kBurning, 0.0) / (kDuration - kBurning);
  return float((0.5 + 0.5 * size) * rise * left * left);
}

void Flames::At(int engine, double time, const ksl_vec3f_t& pipe,
                const ksl_vec3f_t& axis, std::vector<Flame>& flames) const {
  for(auto bang = First(time); bang != bangs_.end() && bang->time <= time;
      ++bang) {
    const double age = time - bang->time;
    const float brightness = Brightness(bang->size, age);
    if(bang->engine != engine || !(brightness > 0.f)) {
      continue;
    }
    const float longest = 0.35f + 0.8f * bang->size;
    const float tip = longest * float(1.0 - std::exp(-age / 0.012));
    /* let go of the tailpipe once the fuel is burnt */
    const float root =
      0.6f * longest *
      float(std::max(age - kBurning, 0.0) / (kDuration - kBurning));
    Flame flame{};
    for(int k = 0; k < 3; k++) {
      flame.base[k] = pipe.at[k] + root * axis.at[k];
      flame.axis[k] = axis.at[k];
    }
    flame.length = std::max(tip - root, 0.05f);
    flame.radius = 0.07f + 0.11f * bang->size;
    flame.brightness = brightness;
    flame.age = float(age);
    flame.seed = bang->seed;
    flames.push_back(flame);
  }
  if(flames.size() > size_t(kMost)) {
    std::stable_sort(flames.begin(), flames.end(),
                     [](const Flame& a, const Flame& b) {
                       return a.brightness > b.brightness;
                     });
    flames.resize(size_t(kMost));
  }
}

float Flames::Light(int engine, double time) const {
  float light = 0.f;
  for(auto bang = First(time); bang != bangs_.end() && bang->time <= time;
      ++bang) {
    if(bang->engine == engine) {
      light += bang->size * Brightness(bang->size, time - bang->time);
    }
  }
  return std::min(light, 1.5f);
}

} // namespace gui
} // namespace shift
