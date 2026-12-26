#include "shift/gui/liquid_optics.h"

double shift::gui::LiquidOptics::RefractiveIndex(double n_d, double abbe,
                                                 double wavelength) {
  if(abbe <= 0.0) {
    return n_d;
  }
  const double b = (n_d - 1.0) / abbe /
                   (1.0 / (kF * kF) - 1.0 / (kC * kC));
  const double a = n_d - b / (kD * kD);
  return a + b / (wavelength * wavelength);
}

ksl_vec3f_t shift::gui::LiquidOptics::ChannelIndices(float n_d, float abbe) {
  return ksl_vec3f(float(RefractiveIndex(n_d, abbe, kRedWavelength)),
                   float(RefractiveIndex(n_d, abbe, kGreenWavelength)),
                   float(RefractiveIndex(n_d, abbe, kBlueWavelength)));
}
