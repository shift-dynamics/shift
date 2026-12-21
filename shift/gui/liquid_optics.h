#ifndef SHIFT_GUI_LIQUID_OPTICS_H_
#define SHIFT_GUI_LIQUID_OPTICS_H_

#include "ksl/vec3.h"

namespace shift {
namespace gui {

/*!
@brief The optics of a clear liquid drawn by the raster viewer: the
wavelengths that stand for its red, green and blue channels, and the
refractive index at each

Each channel of the image is taken as light of one wavelength, the dominant
wavelength of the sRGB primary (ITU-R BT.709): about 611 nm, 549 nm and
464 nm. Both the refraction (RefractiveIndex) and the absorption
(SceneParticles::absorption) of a channel are those at its wavelength.
*/
struct LiquidOptics {
  /*! the wavelengths of the red, green and blue channels (nm) */
  static constexpr double kRedWavelength = 611.3;
  static constexpr double kGreenWavelength = 549.1;
  static constexpr double kBlueWavelength = 464.3;
  /*! the Fraunhofer lines that define the Abbe number (nm): F (hydrogen),
   * d (helium; the sodium D lines, 589.3 nm, are within 0.3 nm) and C
   * (hydrogen) */
  static constexpr double kF = 486.13;
  static constexpr double kD = 587.56;
  static constexpr double kC = 656.27;

  /*!
  @brief The refractive index at a wavelength of a medium of index n_d at
  the d line and Abbe number abbe

  Cauchy's equation of two terms, @f$ n(\lambda) = A + B / \lambda^2 @f$
  (A. Cauchy, Mémoire sur la dispersion de la lumière, 1836), fitted to the
  Abbe number @f$ V = (n_d - 1) / (n_F - n_C) @f$:
  @f[ B = \frac{n_d - 1}{V} \left( \frac{1}{\lambda_F^2} -
      \frac{1}{\lambda_C^2} \right)^{-1}, \quad
      A = n_d - \frac{B}{\lambda_d^2} @f]
  so that @f$ n(\lambda_d) = n_d @f$ and @f$ n_F - n_C = (n_d - 1) / V @f$.
  Over the visible spectrum water departs from the fit by less than
  0.001.

  @param n_d the refractive index at the d line
  @param abbe the Abbe number V (0 or less: no dispersion)
  @param wavelength in nm
  */
  static double RefractiveIndex(double n_d, double abbe, double wavelength);

  /*! @brief the refractive indices of the red, green and blue channels, at
   * kRedWavelength, kGreenWavelength and kBlueWavelength */
  static ksl_vec3f_t ChannelIndices(float n_d, float abbe);
};

} // namespace gui
} // namespace shift

#endif // SHIFT_GUI_LIQUID_OPTICS_H_
