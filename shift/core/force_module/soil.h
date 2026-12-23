#ifndef SHIFT_CORE_FORCE_MODULE_SOIL_H_
#define SHIFT_CORE_FORCE_MODULE_SOIL_H_

#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "shift/core/parameter/list.h"

namespace shift {
namespace core {
namespace force_module {

/*!
@brief properties of a soil for terramechanics, in SI units

Bekker's pressure-sinkage law gives the pressure under a plate of width
\f$b\f$ (its smaller dimension) sunk by \f$z\f$:

\f[
p = \left( \frac{k_c}{b} + k_\phi \right) z^n
\f]

and the Mohr-Coulomb law with the Janosi-Hanamoto shear curve the shear
stress after a shear displacement \f$j\f$:

\f[
\tau = (c + p \tan\phi) \left(1 - e^{-j / k_j}\right)
\f]

with the cohesion \f$c\f$, the friction angle \f$\phi\f$ and the shear
modulus \f$k_j\f$. The unit weight, the friction angle and the friction angle
\f$\delta\f$ between the soil and a face give the earth pressure on the faces of
grousers and shoes. Coulomb's theory, for a vertical face and level soil, gives
the part of the pressure normal to the face, as a share of the weight of the
soil above, as

\f[
\kappa_p = \frac{\cos^2\phi}{(1 - s)^2}, \quad
\kappa_a = \frac{\cos^2\phi}{(1 + s)^2}, \quad
s = \sqrt{\frac{\sin(\phi + \delta) \sin\phi}{\cos\delta}}
\f]

for a face pushing into the soil (passive, \f$\kappa_p\f$) and one giving way
to it (active, \f$\kappa_a\f$). With \f$\delta = 0\f$ these are Rankine's
\f$\tan^2(\pi/4 \pm \phi/2)\f$. Against a face that does not move the
coefficient is Jaky's \f$\kappa_0 = 1 - \sin\phi\f$.
*/
struct SoilProperties {
  double n = 1.0;              //!< sinkage exponent
  double k_c = 0.0;            //!< cohesive modulus, N/m^(n+1)
  double k_phi = 0.0;          //!< frictional modulus, N/m^(n+2)
  double cohesion = 0.0;       //!< Pa
  double friction_angle = 0.0; //!< internal friction angle, radians
  double shear_modulus = 0.01; //!< Janosi-Hanamoto K, m
  double unit_weight = 16000.0; //!< weight per volume, N/m^3
  double wall_friction = 0.0;   //!< friction angle on a face, radians
  double passive_coefficient = 0.0; //!< if positive, replaces Coulomb's
  /*! weight per volume of the soil compacted as far as bodies compact it,
   * N/m^3, at least unit_weight; NaN when not given: the soil does not
   * compact (see CompactionRatio) */
  double max_unit_weight = std::numeric_limits<double>::quiet_NaN();
  /*! @name The soil as a continuum, for the SPH soil (terrain::Sph); NaN
   * when not given */
  /*! @{ */
  double youngs_modulus = std::numeric_limits<double>::quiet_NaN(); //!< Pa
  double poisson_ratio = std::numeric_limits<double>::quiet_NaN();
  double dilatancy_angle = std::numeric_limits<double>::quiet_NaN(); //!< rad
  /*! @} */

  /*! \brief whether the properties of the soil as a continuum are given,
   * youngs_modulus and poisson_ratio (dilatancy_angle is 0 if not given) */
  bool has_continuum() const {
    return !std::isnan(youngs_modulus) && !std::isnan(poisson_ratio);
  }

  /*! \brief Bekker's pressure under a plate of width \f$b\f$ at sinkage
   * \f$z\f$ */
  double Pressure(double b, double z) const;
  /*! \brief \f$\partial p / \partial z\f$ of Pressure */
  double PressureSlope(double b, double z) const;

  /*! \brief the share of a layer's volume that compaction takes, from the
   * unit weight \f$w\f$ of the soil as it lies to the most
   * \f$w_{max}\f$: \f$1 - w / w_{max}\f$; 0 if max_unit_weight is not
   * given */
  double CompactionRatio() const {
    return max_unit_weight > 0.0 ? 1.0 - unit_weight / max_unit_weight : 0.0;
  }

  /*! \brief the passive earth-pressure coefficient \f$\kappa_p\f$: Coulomb's,
   * or passive_coefficient if that is given */
  double PassiveCoefficient() const;

  /*! \brief Coulomb's active earth-pressure coefficient \f$\kappa_a\f$ */
  double ActiveCoefficient() const;

  /*! \brief Jaky's earth-pressure coefficient at rest \f$\kappa_0\f$ */
  double AtRestCoefficient() const;

  /*! \brief the passive force per width, normal to a vertical face embedded
   * to depth \f$h\f$, with Bell's term for the cohesion:
   * \f$\frac{1}{2} w h^2 \kappa_p + 2 c h \sqrt{\kappa_p}\f$, with the unit_weight
   * \f$w\f$, the cohesion \f$c\f$ and the coefficient \f$\kappa_p\f$ */
  double PassiveForce(double h) const;
  /*! \brief \f$d P_p / d h\f$ of PassiveForce */
  double PassiveForceSlope(double h) const;
};

/*!
@brief the soils of the table, by name, as SoilProperties

The Bekker and Mohr-Coulomb values (n, k_c, k_phi, cohesion, friction angle)
are those of J.Y. Wong, Theory of Ground Vehicles, as tabulated in NASA
TM-20250006958 (Table 1, "Typical Bekker values for various terrain types
and moisture content"):

| name                 | moisture | n    | k_c kN/m^(n+1) | k_phi kN/m^(n+2) | c kPa | phi deg |
|----------------------|---------:|-----:|------:|--------:|------:|-----:|
| dry_sand             | 0 %      | 1.1  | 0.99  | 1528.43 | 1.04  | 28   |
| sandy_loam           | 15 %     | 0.7  | 5.27  | 1515.04 | 1.72  | 29   |
| clayey_soil          | 38 %     | 0.5  | 13.19 | 692.15  | 4.14  | 13   |
| clayey_soil_wet      | 55 %     | 0.7  | 16.03 | 1262.53 | 2.07  | 10   |
| heavy_clay           | 25 %     | 0.13 | 12.70 | 1555.95 | 69.95 | 34   |
| heavy_clay_wet       | 40 %     | 0.11 | 1.84  | 103.27  | 20.69 | 6    |
| lean_clay            | 22 %     | 0.2  | 16.43 | 1724.69 | 68.95 | 20   |
| lean_clay_wet        | 32 %     | 0.15 | 1.52  | 119.61  | 13.79 | 11   |
| lete_sand            |          | 0.79 | 102   | 5301    | 1.3   | 31.1 |
| upland_sandy_loam    | 51 %     | 1.10 | 74.6  | 2080    | 3.3   | 33.7 |
| rubicon_sandy_loam   | 43 %     | 0.66 | 6.9   | 752     | 3.7   | 29.8 |
| north_gower_clayey_loam | 46 %  | 0.73 | 41.6  | 2471    | 6.1   | 26.6 |
| grenville_loam       | 24 %     | 1.01 | 0.06  | 5880    | 3.1   | 29.8 |
| snow                 |          | 1.6  | 4.37  | 196.72  | 1.03  | 19.7 |

and tri1_lunar_simulant, the TRI-1 lunar soil simulant of P.G. Kumar and
S. Jayalekshmi (J. Theoretical and Applied Mechanics 57(3), 2019, Table 5):
n 0.404, k_c 6.60 kN/m^(n+1), k_phi 139.00 kN/m^(n+2), c 0.36 kPa, phi
43.33 deg, K 0.0103 m (the mean of their 0.26 to 1.8 cm).

The table gives no shear modulus K or unit weight for Wong's soils; they
default to 0.01 m and 16 kN/m^3, and should be set for the soil at hand.
*/
bool LookupSoil(const std::string& name, SoilProperties& soil);

/*! \brief the moisture of a soil of the table, percent by mass, as the
 * table of LookupSoil gives it (the soil as it was tested); NaN for a name
 * not in the table or a soil it gives none for */
double SoilMoisture(const std::string& name);

/*! \brief the names of the soils of the table */
std::vector<std::string> SoilNames();

/*!
@brief a soil in a model's JSON: a soil of the table by name, any of whose
properties may be given to override it, or a soil given in full

JSON (SI units, angles in radians):
\code
"soil": {"name": "lete_sand", "shear_modulus": 0.011, "unit_weight": 15000,
         "wall_friction": 0.27}
"soil": {"sinkage_exponent": 0.8, "cohesive_modulus": 1e5,
         "frictional_modulus": 5e6, "cohesion": 1300,
         "friction_angle": 0.54, "shear_modulus": 0.01}
\endcode
*/
class Soil : public parameter::List {
public:
  Soil() {
    DeclareParameters();
  }
  virtual ~Soil() {}

  /*! \brief the properties, from the table and the overrides; throws if
   * the name is not in the table or a property is out of range. Without
   * bekker, the properties of Bekker's law need not be given (a soil only
   * of the SPH soil) */
  SoilProperties Resolve(const std::string& owner, bool bekker = true) const;

  /*! \brief the properties given here put over soil, e.g. a region's soil
   * over the soil of the terrain under it (with a name, the soil of the
   * table first); throws if a property is out of range */
  void Override(SoilProperties& soil, const std::string& owner) const;

  /*! \brief the name of the soil of the table, empty if given in full */
  const std::string& get_name() const {
    return name_;
  }

  /*! \brief whether a name or any property was given */
  bool is_given() const;

protected:
  void DeclareParameters() override;

private:
  std::string name_;
  /* NaN: not given */
  double n_, k_c_, k_phi_, cohesion_, friction_angle_, shear_modulus_,
    unit_weight_, wall_friction_, passive_coefficient_, youngs_modulus_,
    poisson_ratio_, dilatancy_angle_, max_unit_weight_;

  /* the checks of Resolve and Override */
  void Check(const SoilProperties& soil, const std::string& prefix,
             bool bekker) const;
};

} // namespace force_module
} // namespace core
} // namespace shift

#endif
