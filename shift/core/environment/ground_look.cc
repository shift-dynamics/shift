#include "shift/core/environment/ground_look.h"

#include "shift/core/exception.h"

void shift::core::environment::GroundVariation::DeclareParameters() {
  DeclareParameter("scale", &scale_,
                   "size of the patches over which the brightness and hue "
                   "vary (m), the largest of four octaves of noise; defaults "
                   "to 0, no variation",
                   false);
  DeclareParameter("brightness", &brightness_,
                   "the brightness varies by up to this share either way "
                   "(0 to 1); defaults to 0",
                   false);
  DeclareParameter("hue", &hue_,
                   "the color turns by up to this share either way, toward "
                   "red-brown or toward gray (0 to 1); defaults to 0",
                   false);
  DeclareParameter("fines", &fines_,
                   "share of the ground the patches of lighter dry fines "
                   "cover at most (0 to 1), smoother and rougher than the "
                   "stones; defaults to 0, none",
                   false);
  DeclareParameter("fines_scale", &fines_scale_,
                   "size of the patches of fines (m); defaults to 5",
                   false);
}

void shift::core::environment::GroundVariation::Check(
  const std::string& owner) const {
  if(!(scale_ >= 0.0) || !(fines_scale_ > 0.0)) {
    throw shift::core::Exception(owner + ": variation: scale must not be "
                                 "negative and fines_scale must be positive");
  }
  if(!(brightness_ >= 0.0 && brightness_ <= 1.0) ||
     !(hue_ >= 0.0 && hue_ <= 1.0) || !(fines_ >= 0.0 && fines_ <= 1.0)) {
    throw shift::core::Exception(owner + ": variation: brightness, hue and "
                                 "fines must be from 0 to 1");
  }
}

void shift::core::environment::GroundStones::DeclareParameters() {
  DeclareParameter("coverage", &coverage_,
                   "share of the cells of the stones' grid that hold a stone "
                   "(0 to 1); defaults to 0, none",
                   false);
  DeclareParameter("size", &size_,
                   "median diameter of the stones (m), the side of the "
                   "smaller cells; defaults to 0.02",
                   false);
  DeclareParameter("relief", &relief_,
                   "height of the domes of the stones of the median size "
                   "(m), for their shading; defaults to 0.005",
                   false);
  DeclareParameter("shade", &shade_,
                   "the stones' brightness differs from the ground's by up "
                   "to this share either way (0 to 1); defaults to 0.3",
                   false);
}

void shift::core::environment::GroundStones::Check(
  const std::string& owner) const {
  if(!(coverage_ >= 0.0 && coverage_ <= 1.0) ||
     !(shade_ >= 0.0 && shade_ <= 1.0)) {
    throw shift::core::Exception(owner + ": stones_layer: coverage and shade "
                                 "must be from 0 to 1");
  }
  if(!(size_ > 0.0) || !(relief_ >= 0.0)) {
    throw shift::core::Exception(owner + ": stones_layer: size must be "
                                 "positive and relief not negative");
  }
}

void shift::core::environment::GroundMarks::DeclareParameters() {
  DeclareParameter("darkening", &darkening_,
                   "share by which the tires' marks darken the ground at "
                   "most (0 to 1); defaults to 0, no marks",
                   false);
  DeclareParameter("smoothing", &smoothing_,
                   "share of the loose stones (stones_layer) the marks "
                   "smooth away at most (0 to 1); defaults to 0.5",
                   false);
}

void shift::core::environment::GroundMarks::Check(
  const std::string& owner) const {
  if(!(darkening_ >= 0.0 && darkening_ <= 1.0) ||
     !(smoothing_ >= 0.0 && smoothing_ <= 1.0)) {
    throw shift::core::Exception(owner + ": marks: darkening and smoothing "
                                 "must be from 0 to 1");
  }
}

void shift::core::environment::ThrownStones::DeclareParameters() {
  DeclareParameter("median", &median_,
                   "median diameter by mass of the stones a tire throws (m); "
                   "defaults to 0, none drawn",
                   false);
  DeclareParameter("spread", &spread_,
                   "the Rosin-Rammler exponent n of their sizes: the larger, "
                   "the closer to the median; defaults to 1.5",
                   false);
  DeclareParameter("smallest", &smallest_,
                   "diameter of the smallest stone drawn (m), finer ones "
                   "being the dust's grit; defaults to 0.003",
                   false);
  DeclareParameter("largest", &largest_,
                   "diameter of the largest stone thrown (m); defaults to "
                   "0.03",
                   false);
  DeclareParameter("restitution", &restitution_,
                   "the share of the speed into the ground a stone keeps "
                   "as it bounces off it (0 to 1); defaults to 0.3",
                   false);
}

void shift::core::environment::ThrownStones::Check(
  const std::string& owner) const {
  if(!(median_ >= 0.0) || !(spread_ > 0.0)) {
    throw shift::core::Exception(owner + ": thrown_stones: median must not "
                                 "be negative and spread must be positive");
  }
  if(median_ > 0.0 && !(smallest_ > 0.0 && smallest_ < largest_)) {
    throw shift::core::Exception(owner + ": thrown_stones: smallest must be "
                                 "positive and less than largest");
  }
  if(!(restitution_ >= 0.0 && restitution_ <= 1.0)) {
    throw shift::core::Exception(owner + ": thrown_stones: restitution must "
                                 "be from 0 to 1");
  }
}
