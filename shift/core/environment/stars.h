#ifndef SHIFT_ENVIRONMENT_STARS_H_
#define SHIFT_ENVIRONMENT_STARS_H_

#include <cstdint>
#include <string>
#include <vector>

#include "ksl/mat3x3.h"
#include "shift/core/parameter/list.h"

namespace shift {
namespace core {
namespace environment {

/*!
@brief Where the stars are seen from: a point given relative to a center, with
coordinates in a frame of the sky

center is one of:

- "Sun" (the default), "SSB" (the barycenter of the solar system) or
  "Earth": the stars are drawn the same from each, since the largest of their
  parallaxes from a point a few astronomical units from the Sun is a few
  seconds of arc
- the proper name of a star of the catalog, such as "Sirius", or its number in
  the Hipparcos catalog, such as "HIP 32349": the star where it is at the
  epoch

frame is one of:

- "ICRS" (the default): the International Celestial Reference System, its x
  toward the equinox and its z toward the celestial north pole (the catalog's
  equatorial frame of J2000)
- "ECLIPJ2000": the ecliptic and equinox of J2000, x toward the equinox and z
  toward the north pole of the ecliptic, the ICRS turned about x by the
  obliquity of 23.4392911 degrees
- "GALACTIC": the galactic frame of the Hipparcos catalog, x toward the
  galactic center and z toward the north galactic pole

position gives the observer's coordinates in frame relative to center, in
units: "m" (the default), "km", "au", "ly" or "pc".

JSON:
\code
"observer": {"center": "Sun", "frame": "GALACTIC",
             "position": [0.0, 0.0, 50.0], "units": "pc"}
\endcode
*/
class Observer : public parameter::List {
public:
  Observer() {
    DeclareParameters();
  }
  virtual ~Observer() override {}

  /*! \brief throws if a parameter is out of range */
  void Check() const;

  const std::string& get_center() const {
    return center_;
  }
  const std::string& get_frame() const {
    return frame_;
  }
  const ksl_vec3_t& get_position() const {
    return position_;
  }
  const std::string& get_units() const {
    return units_;
  }

protected:
  void DeclareParameters() override;

private:
  std::string center_ = "Sun";
  std::string frame_ = "ICRS";
  ksl_vec3_t position_ = ksl_vec3(0.0, 0.0, 0.0);
  std::string units_ = "m";
};

/*!
@brief The stars in the sky of the environment, as seen from an observer
somewhere in the galaxy at an epoch

The stars come from catalog, a table of the HYG database (hygdata_v40.csv,
https://www.astronexus.com/hyg) or of its extension AT-HYG with the stars of
Tycho-2 and Gaia DR3: values separated by commas, with a first row of column
names. Without a catalog, the stars are those of the HYG database v4.0 that
the build downloads (assets/stars, meson option stars). Each star is placed at its position in space at J2000 (columns x, y,
z, or x0, y0, z0, in parsecs in the ICRS, from the Sun), moved along its
velocity (vx, vy, vz, in parsecs a year) to epoch, and seen from the observer:
in the direction from the observer to the star, at the apparent magnitude
\f[
m' = m + 5 \log_{10}\frac{d'}{d}
\f]
of its magnitude m from the Sun (column mag) at its distance d' from the
observer instead of its distance d from the Sun. Its color is that of a black
body at the temperature of its color index B-V (column ci, after Ballesteros,
"New insights into black bodies", 2012). Stars without a measured distance are
at 100 kpc in the HYG database: their directions and magnitudes hardly change
with the observer. Stars within 0.01 pc of the observer, such as the Sun seen
from the solar system, are left out: the sun of the environment lights the
scene in their place.

epoch is a date and time of the Gregorian calendar, "2026-12-18" or
"2026-12-18T06:30:00", in terrestrial time (to within a minute of UTC, far
finer than the stars' motions show), or a Julian epoch such as "J2000.0".

orientation [x, y, z, w] is the quaternion of the turn that takes the
coordinates of a direction in the inertial frame of the model to its
coordinates in the observer's frame: the identity (the default) lines the
inertial frame's axes up with those of the frame.

The stars of apparent magnitude up to magnitude_limit are drawn. brightness
multiplies their light: at 1, a star of magnitude 0 is a little brighter than
the display's white and one of magnitude 6.5, the faintest the eye sees under
a dark sky, about a twentieth of it (before the viewer's exposure). The stars
are not in proportion to the light of the scene: next to a sunlit surface, a
camera exposed for the surface does not show them at all.

The sky of the environment is drawn behind the stars: set its colors to black
for the sky of space.

JSON:
\code
"stars": {"epoch": "2026-12-18",
          "observer": {"center": "Sun", "position": [0.0, 0.0, 0.0]},
          "magnitude_limit": 8.0, "brightness": 1.0}
\endcode
*/
class Stars : public parameter::List {
public:
  Stars() {
    DeclareParameters();
  }
  virtual ~Stars() override {}

  void Check() const;

  const std::string& get_catalog() const {
    return catalog_;
  }
  /*! \brief path of the catalog, found by the context, or of the build's
   * (empty if neither is found) */
  const std::string& get_path() const {
    return path_;
  }
  void set_path(const std::string& path) {
    path_ = path;
  }
  const std::string& get_epoch() const {
    return epoch_;
  }
  const Observer& get_observer() const {
    return observer_;
  }
  const ksl_quaternion_t& get_orientation() const {
    return orientation_;
  }
  double get_magnitude_limit() const {
    return magnitude_limit_;
  }
  double get_brightness() const {
    return brightness_;
  }

protected:
  void DeclareParameters() override;

private:
  std::string catalog_;
  std::string path_;
  std::string epoch_ = "J2000.0";
  Observer observer_;
  ksl_quaternion_t orientation_ = {{0.0, 0.0, 0.0, 1.0}};
  double magnitude_limit_ = 8.0;
  double brightness_ = 1.0;
};

/*!
@brief A star of a catalog, at the catalog's epoch, J2000
*/
struct CatalogStar {
  float position[3];  /*!< pc, ICRS, from the Sun */
  float velocity[3];  /*!< pc/yr, ICRS */
  float magnitude;    /*!< apparent visual magnitude from the Sun */
  float color_index;  /*!< B-V */
  uint32_t hip;       /*!< number in the Hipparcos catalog, 0 if none */
  std::string name;   /*!< proper name, empty if none */
};

/*! \brief reads a catalog of the HYG database or of AT-HYG (see Stars);
 * throws a shift::core::Exception if it can't */
std::vector<CatalogStar> ReadStarCatalog(const std::string& path);

/*!
@brief A star as the observer sees it
*/
struct ApparentStar {
  ksl_vec3f_t direction; /*!< unit vector, in the inertial frame */
  float magnitude;       /*!< apparent visual magnitude */
  ksl_vec3f_t color;     /*!< linear sRGB of luminance 1 */
};

/*! \brief the stars of catalog as the observer of stars sees them, those of
 * apparent magnitude up to its magnitude_limit, brightest first; throws a
 * shift::core::Exception if its observer, epoch or frame can't be found */
std::vector<ApparentStar> SeeStars(const Stars& stars,
                                   const std::vector<CatalogStar>& catalog);

/*! \brief Julian epoch (years, J2000.0 = 2000.0) of a date "2026-12-18",
 * a date and time "2026-12-18T06:30:00" or a Julian epoch "J2000.0"; throws
 * a shift::core::Exception if it can't read it */
double JulianEpoch(const std::string& text);

/*! \brief the rotation that takes coordinates in frame ("ICRS",
 * "ECLIPJ2000" or "GALACTIC") to coordinates in the ICRS; throws a
 * shift::core::Exception for another frame */
ksl_mat3x3_t FrameToIcrs(const std::string& frame);

/*! \brief linear sRGB color of luminance 1 of a black body at the
 * temperature of color index B-V (Ballesteros 2012), its chromaticity on the
 * Planckian locus of Kim et al. (2002) */
ksl_vec3f_t StarColor(double color_index);

} // namespace environment
} // namespace core
} // namespace shift

#endif
