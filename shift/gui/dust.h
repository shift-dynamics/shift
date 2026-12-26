#ifndef SHIFT_GUI_DUST_H_
#define SHIFT_GUI_DUST_H_

#include <cstdint>
#include <string>
#include <vector>

#include "ksl/SE3.h"
#include "ksl/vec3.h"
#include "shift/gui/debris.h"

namespace shift {
namespace gui {

/*! \brief how dusty a ground is, see Dust */
struct DustGround {
  /*! the share of the absorption of the ground's particles that the fine
   * dust keeps: about 0.88 in blue light for the rocky gravel of the forest
   * stage, within the 0.70 to 0.96 at 370 nm and 0.85 to 0.98 at 520 nm that
   * Di Biagio et al. (2019) measured for 19 soils, an estimate */
  static constexpr float kFineAbsorption = 0.2f;
  /* the ground's properties, from its surface material's keys (silt, clay,
  bulk_density, loose_depth, particle_diameter, moisture), set explicitly;
  the defaults raise no dust */
  float silt = 0.f;    /*!< percent by mass finer than 75 micrometres; 0:
                        * raises no dust */
  /*! linear RGB, the share of the light the ground reflects as it lies: the
   * mean of its texture times its color, or its color without a texture */
  ksl_vec3f_t reflectance = {{0.29f, 0.22f, 0.15f}};
  /*! linear RGB, the share of the light a particle of the fine dust scatters
   * of that it meets (its single-scattering albedo), see Albedo */
  ksl_vec3f_t color = Albedo(reflectance);
  float density = 1600.f; /*!< of the loose layer as it lies, kg/m^3 */
  /*! depth of the loose stones and soil on top that a tread throws (m) */
  float loose = 0.f;
  /*! the water of the soil, percent by mass of the dry soil (the surface
   * material's moisture times 100), 0 dry: beyond what the clay holds
   * (HeldWater) it raises the threshold of the wind that lifts the dust
   * (Dust::ThresholdFriction) and the binding the impacts must overcome
   * (Dust::Binding), continuously */
  float moisture = 0.f;
  /*! percent of clay by mass: the water the clay holds before the
   * threshold rises */
  float clay = 0.f;
  /*! m, the median diameter of the erodible particles, of the threshold of
   * Shao and Lu (Dust::ThresholdFriction) */
  float diameter = 150e-6f;
  /*! the darkening of the tires' marks on it (the surface material's
   * marks, core::environment::GroundMarks), 0: none (TireMarks) */
  float marks = 0.f;
  /*! the sizes of the stones its tires throw (the surface material's
   * thrown_stones), drawn one by one (Debris), and of the grit under the
   * smallest: its sand and fine gravel from 75 um (the fines, the dust's,
   * under it) in three classes, fine sand, coarse sand and gravel, each
   * thrown and falling at the size of the geometric mean of its bounds;
   * median 0: none, all of the loose layer thrown drawn as grit of 2 mm */
  DebrisSizes thrown_stones;
  /*! \brief percent of water by mass the clay holds, adsorbed, before
   * capillary bridges bind the particles: w' = 0.0014 c^2 + 0.17 c of the
   * clay c (percent; Fecan, Marticorena and Bergametti, 1999) */
  float HeldWater() const {
    return 0.0014f * clay * clay + 0.17f * clay;
  }

  /*! \brief the single-scattering albedo of the fine dust of a ground of
   * the reflectance \p r (per channel)

  The ground is taken as a thick layer of isotropic scatterers, whose
  reflectance gives the albedo \f$w_g\f$ of its particles (Hapke, 1981),

  \f[
  r = \frac{1 - \gamma}{1 + \gamma}, \qquad \gamma = \sqrt{1 - w_g}
  \f]

  The fine dust absorbs kFineAbsorption of the share \f$1 - w_g\f$: light
  crosses less of each of its small particles. Iron oxides color the soil and
  set how much the dust absorbs (Di Biagio et al., 2019), so the dust of a red
  or yellow soil absorbs the blue. Coarse particles, as large as those of the
  ground, keep all of it: \p absorption 1. */
  static ksl_vec3f_t Albedo(const ksl_vec3f_t& r,
                            float absorption = kFineAbsorption);
};

/*! \brief a wheel on the ground at an output time, see Dust::AddWheel */
struct DustWheel {
  bool contact = false;
  ksl_vec3f_t position = {};  /*!< the contact point */
  ksl_vec3f_t normal = {};    /*!< of the ground, up, a unit vector */
  ksl_vec3f_t axle = {};      /*!< a unit vector */
  ksl_vec3f_t velocity = {};  /*!< of the hub, m/s */
  ksl_vec3f_t slip = {};      /*!< velocity of the tread over the ground */
  float width = 0.2f;         /*!< of the tread, m */
  float load = 0.f;           /*!< N */
  /*! the contact is in a liquid, or on ground under it: the tire raises
   * no dust, nor for a way after it leaves (Dust::Dryness) */
  bool wet = false;
  /*! the water on the tread (0 dry to 1 just out of a liquid) as a wetness
   * sensor tracks it (shift::core::sensor::Wetness, its output
   * \<wheel\>_tread_wetness), or -1 without one: with it the tire raises
   * the share 1 - tread_water of its dust, not the share Dryness of the way
   * since it left the liquid */
  float tread_water = -1.f;
  /*! the force of the ground on the tread along the ground, N, if forced:
   * the tire's own, whose work against the slip raises the dust */
  ksl_vec3f_t friction_force = {};
  bool forced = false;
  DustGround ground;
};

/*! \brief soil pressed down between two output times, see
 * Dust::AddImpact */
struct DustImpact {
  ksl_vec3f_t position = {}; /*!< the middle of the soil pressed down */
  ksl_vec3f_t normal = {};   /*!< of the ground, up, a unit vector */
  float radius = 0.f;        /*!< of a circle of its area, m */
  float volume = 0.f;        /*!< of the soil displaced, m^3 */
  float speed = 0.f;         /*!< of the surface going down, m/s */
  float work = 0.f;          /*!< done on the soil, J */
  /*! m/s, of the body's surface where it meets the soil: that of a sliding
   * body, near zero for a rolling wheel. Its part along the ground and
   * speed give the direction and the angle of the impact */
  ksl_vec3f_t velocity = {};
  DustGround ground;
};

/*! \brief a parcel of dust at a time, as drawn (64 bytes, as Parcel in
 * dust_common.glsl) */
struct DustParcel {
  float position[3];
  float sigma;         /*!< standard deviation of its density, m */
  float origin[3];     /*!< where it would be had it not moved: ties the
                        * detail drawn in the dust to the dust */
  float extinction;    /*!< at its middle, 1/m */
  float color[3];      /*!< single-scattering albedo, linear RGB */
  float unused;
  float ground[3];     /*!< reflectance of the ground it rose from */
  float unused_2;
};
static_assert(sizeof(DustParcel) == 64, "Parcel in dust_common.glsl");

/*! \brief the closed shell of a body (a car's), which the dust does not
 * enter: the solid between 13 pairs of planes about its vertices, at right
 * angles to the axes of a cube, its edges and its corners */
struct DustShell {
  static constexpr int kAxes = 13;
  int body_index = -1;
  float low[kAxes];  /*!< in the body's coordinates, m */
  float high[kAxes];

  DustShell();
  static const ksl_vec3f_t& Axis(int k);
  void Include(const ksl_vec3f_t& point);
  /*! \brief the part of the line p + s d within the shell, \p first
   * < s < \p last; false if the line misses it */
  bool Cross(const ksl_vec3f_t& p, const ksl_vec3f_t& d, float& first,
             float& last) const;
};

/*!
@brief the dust raised by wheels and by impacts on soil, for drawing

The dust has no effect on the motion of the bodies. It is made of parcels,
each a Gaussian cloud of particles of one size, emitted as the output times
of a run are recorded. Where a parcel is, and how far it has spread, follows
from its emission and its age alone, so a run can be shown at any time, in
any order, and looks the same at each.

<b>Wheels.</b> A rolling wheel loosens the soil of its path, and the air
lofts the fine dust of it only where its shear exceeds the soil's threshold;
the particles the tread throws knock more loose as they land. The mass
loosened per metre of a car's four wheels together is that whose silt, the
share \f$s\f$ (percent) finer than 75 micrometres, is the dust of the U.S.
EPA's emission factor of unpaved public roads (AP-42, section 13.2.2,
equation 1b, PM-30), in lb per mile,

\f[
E = 6.0 \, \frac{s}{12} \left(\frac{S}{30}\right)^{0.3}
\f]

at the speed \f$S\f$ (mph), held at its value at kSlowestFitted below the
speeds the factor is fitted to (10 to 45 mph): a slow wheel loosens as much
per metre. A wheel that slips beyond the slip of traffic, kTrafficSlip of
its speed, does more work on the ground and loosens more: the power of the
tire's force along the ground \f$\underline{f}_t\f$ against the tread's
velocity over the ground \f$\underline{v}_s\f$,
\f$|\underline{f}_t \cdot \underline{v}_s|\f$ (or, for a tire or a
recording without its forces, \f$0.6\,N\,|\underline{v}_s|\f$ of a share
\f$N\f$ of the weight), times the share of the slip beyond that of traffic,
\f$(s_w - s_t) / (1 - s_t)\f$ with
\f$s_w = |\underline{v}_s| / \max(|\underline{v}|, |\underline{v}_s|)\f$,
loosens kEfficiency kg of the dust of gravel per J.

Of the silt loosened, the wake lofts the share

\f[
\eta = \max\left(1 - \frac{u_{*t}^2}{u_*^2}, 0\right)
\f]

the share of the shear stress \f$\rho_a u_*^2\f$ beyond the threshold
\f$\rho_a u_{*t}^2\f$, which none but the threshold sets to zero. The
friction velocity of the air dragged over the ground under and behind the
vehicle is that of a turbulent boundary layer of the length kWakeLength,
\f$u_* = U \sqrt{C_f / 2}\f$ with the skin friction of a flat plate,
\f$C_f = 0.074 \, Re^{-1/5}\f$, \f$Re = U L / \nu\f$ (Prandtl's
one-fifth power law), an estimate: no measurement of the
friction velocity of a vehicle's wake was found. \f$U\f$ is the larger of
the hub's speed and the tread's surface speed \f$\omega r\f$ (ReleaseSpeed),
which drags the air where the wheel spins. The threshold of the soil
loosened, of particles of the diameter \f$d\f$ (DustGround::diameter) and the density
\f$\rho_p\f$, is that of Shao and Lu (2000, J. Geophys. Res.
105(D17):22437)

\f[
u_{*t} = \sqrt{A_N \left(\frac{\rho_p - \rho_a}{\rho_a} g d +
         \frac{\gamma}{\rho_a d}\right)}
\f]

with \f$A_N = 0.0123\f$ and \f$\gamma = 3 \times 10^{-4}\f$ N/m (within
their 1.65 to 5 \f$\times 10^{-4}\f$), raised by the water \f$w\f$ of the
soil (percent by mass) beyond that the clay holds,
\f$w' = 0.0014 \, c^2 + 0.17 \, c\f$ of the clay \f$c\f$ (percent), by the
factor \f$\sqrt{1 + 1.21 (w - w')^{0.68}}\f$ (Fecan, Marticorena and
Bergametti, 1999, Ann. Geophys. 17:149; both as quoted by Yu et al., 2017,
arXiv:1706.09986). For a dry loam the threshold is about 0.25 m/s, which
the wake reaches at about 5 m/s: a wheel at walking pace lofts none, and the
dust rises with the speed, measured to rise in proportion to it from 10 to
20 km/h up to 64 km/h (Gillies et al., 2005, Atmospheric Environment 39,
2341-2347).

The particles the tread throws (thrown and grit) knock dust loose where they
land, in proportion to their kinetic energy (the vertical flux of dust is the
flux of the impacting particles times their mean kinetic energy times an
efficiency of dust per J, nearly constant for a given dry soil: Kok et al.,
2012, Rep. Prog. Phys. 75 106901, equation 4.7, after Shao, Raupach and
Findlater, 1993): kEfficiency per J of the energy with which they land,
\f$\frac{1}{2} m v_i^2\f$ at the speed ImpactSpeed of their flight from the
speed they are thrown at. Thrown slowly, at the walking pace of the tread,
they land slowly and loosen little. The efficiency is that of the dry soil:
moist, it falls as the energy to free a particle grows, as the force that
binds it, of which the threshold's square is the measure, by the factor
\f$(u_{*t,\mathrm{dry}} / u_{*t})^2\f$ (Binding), continuous in the
moisture.

<b>Impacts.</b> Soil pressed down loosens dust in the same proportion to the
work done on it (times Binding), of which the air lofts the share
\f$\eta\f$ of the friction velocity of the body's speed where it meets the soil: a wheel that
rolls into soft soil, its tread at rest on the ground, lofts none. Where
it is struck fast it is also thrown out, as a curtain. With the radius \f$a\f$ of the body, its speed \f$U\f$, and the
radius \f$R\f$ of the crater in the gravity regime,

\f[
R = 0.7 \, a \left(\frac{4 \pi}{3}\right)^{1/3}
    \left(\frac{4 \pi}{3}\right)^{-\mu / (3 (2 + \mu))}
    \left(\frac{g a}{U^2}\right)^{-\mu / (2 + \mu)}
\f]

the soil at the distance \f$x\f$ from the middle, \f$a < x < R\f$, leaves at
the speed

\f[
v = U \left(\frac{x}{a}\right)^{-1 / \mu}
    \left(1 - \frac{x}{R}\right)^p
\f]

(Housen and Holsapple, 2011, with \f$\mu = 0.45\f$ and \f$p = 0.3\f$ of
their slowest impact into a granular soil, as quoted by Quillen et al.,
2022), at about 45 degrees. A slow body, \f$U^2\f$ small against
\f$g a\f$, has \f$R < a\f$ and throws out nothing.

A body that comes at an angle \f$\theta\f$ to the ground throws more soil
ahead of it than behind. With \f$\zeta\f$ the angle about the normal from
the way the body goes,

\f[
R(\theta, \zeta) = R \left(1 + 0.24 \left(\frac{\pi}{2} -
                     \theta\right) \cos\zeta\right)
\f]

and the mass thrown per angle is proportional to
\f$(1 + 0.16 \cos\theta \cos\zeta) (R^3(\theta, \zeta) - a^3)\f$: the fits
of Quillen and Doran (2024, arXiv 2404.16677) to impacts of 104 m/s into sand,
which threw 3 to 8 times as much ahead as behind. The soil ahead leaves faster,
by 40 percent near the body and 20 percent farther out at
\f$\theta\f$ = 30 degrees (Anderson, Schultz and Heineck, 2003, as quoted by
Raducan et al., 2022), and lower (Raducan et al., who give no formula: 15
degrees at most, an estimate). A slow body also drags soil along: next to it
kDragged of its speed along the ground, falling as \f$a / x\f$, an estimate.

<b>Motion.</b> The finest particles go with the air. The air a wheel drags
along slows down and spreads as the wake of a body does, its speed falling as
\f$t^{-2/3}\f$ and its width growing as \f$t^{1/3}\f$, which keeps its
momentum; turbulence spreads the parcel further, as \f$\sqrt{2 K t}\f$, and
eddies, a fixed field of random Fourier modes (Kraichnan, 1970), carry the
parcels apart. Coarser particles are thrown, slowed by the drag of the air
over their response time, and fall at their settling speed (Ferguson and
Church, 2004).

<b>Bodies.</b> A car drives over the dust of its front wheels, which the air
carries around it. AddShell follows the parcels of up to kOldestPushed past
the shell of the body from output to output: one in its way, or under its
floor, is pushed to the nearer side across the way the body goes, until its
middle is its own standard deviation (kMostClearance at most) out of the
shell. It stays there as the body passes. One that the body leaves behind
within kLeaving, as that of the rear wheels, is let be, and goes into the
wake. Thrown particles that rise into the body are caught by it. What was
pushed and caught is kept with the parcels, so the dust still looks the same
at each time shown. The rule is geometry, not the flow of the air.
*/
class Dust {
public:
  /*! kg of dust per J of work on gravel (kGravelSilt): the work of a wheel
   * of a car at 60 km/h slipping by 3 percent raises about the dust of the
   * emission factor, an estimate */
  static constexpr float kEfficiency = 5e-6f;
  /*! mph, the slowest speed AP-42's factor of unpaved roads is fitted to */
  static constexpr float kSlowestFitted = 10.f;
  /*! the slip of a wheel of traffic, as a share of its speed, whose dust
   * AP-42's factor already holds: about the slip of driving and braking
   * firmly on gravel, an estimate */
  static constexpr float kTrafficSlip = 0.05f;
  /*! the share of a body's speed along the ground that it gives to the soil
   * thrown and to the air next to it, an estimate */
  static constexpr float kDragged = 0.3f;
  /*! percent, the mean of the haul roads of stone quarries (AP-42, table
   * 13.2.2-1) */
  static constexpr float kGravelSilt = 8.3f;
  /*! the oldest dust that a body pushes aside (s) */
  static constexpr double kOldestPushed = 3.0;
  /*! the most a parcel is kept out of a body by (m) */
  static constexpr float kMostClearance = 0.5f;
  /*! dust that a body leaves behind so soon is not pushed (s) */
  static constexpr float kLeaving = 0.12f;
  /*! the oldest dust drawn (s) */
  static constexpr double kLongestAge = 40.0;
  /*! the most parcels drawn */
  static constexpr int kMostParcels = 8192;

  /*! \brief no dust; the acceleration of gravity (m/s^2) */
  void Clear(float gravity = 9.81f);

  /*! \brief wheel \p index at time \p t, after its last: raises the dust
   * of the time between them */
  void AddWheel(int index, double t, const DustWheel& wheel);

  /*! \brief body \p index, of the shell \p shell at \p pose at time \p t,
   * after its last: moves the dust raised so far out of its way. Called
   * after AddWheel of the time */
  void AddShell(int index, double t, const DustShell& shell,
                const ksl_SE3f_t& pose);

  /*! \brief the dust of soil pressed down from \p t0 to \p t1 */
  void AddImpact(double t0, double t1, const DustImpact& impact);

  /*! \brief the parcels at time \p t, replacing \p parcels, the seen ones
   * only: as they spread and grow thin, neighbors are drawn as one */
  void At(double t, std::vector<DustParcel>& parcels) const;

  bool is_empty() const {
    return emissions_.empty();
  }

  /*! \brief the stones thrown (DustGround::thrown_stones) */
  const Debris& get_stones() const {
    return stones_;
  }
  Debris& get_stones() {
    return stones_;
  }

  /*! \brief kg of dust (the particles the air carries) raised so far */
  double get_mass() const {
    return mass_;
  }

  /*! \brief kg of fine dust a wheel raises per second: the share
   * Entrained of the silt of the soil it loosens (LooseRate) and the dust
   * its thrown particles knock loose as they land (see Dust) */
  static float WheelRate(const DustWheel& wheel);
  /*! \brief kg of soil a wheel loosens per second, rolling and slipping
   * (see Dust) */
  static float LooseRate(const DustWheel& wheel);
  /*! m, the length of the boundary layer of the air the vehicle drags over
   * the ground, about a car's: the friction velocity goes as its -1/10th
   * power */
  static constexpr float kWakeLength = 4.f;
  /*! \brief the friction velocity (m/s) of the air dragged over the ground
   * by a vehicle at \p speed (m/s), see Dust */
  static float WakeFriction(float speed);
  /*! \brief the threshold friction velocity (m/s) of the loosened soil of
   * a ground, raised by its water, see Dust */
  static float ThresholdFriction(const DustGround& ground);
  /*! \brief the share of the loosened silt that the air lofts at the
   * friction velocity \p u over the threshold \p threshold, see Dust */
  static float Entrained(float u, float threshold);
  /*! \brief the share of the dust the energy of the soil the tread throws,
   * or of a body pressing the soil, frees from the ground, against that it
   * frees from the ground dry: (u_t,dry / u_t)^2, the energy to free a
   * particle growing as the force that binds it, which the square of the
   * threshold friction velocity measures (Shao and Lu, 2000), raised by the
   * ground's moisture (ThresholdFriction); 1 where the moisture is no more
   * than the clay holds */
  static float Binding(const DustGround& ground);
  /*! \brief the speed (m/s) at which a particle thrown from the ground at
   * \p along (m/s, along the ground) and \p up (m/s, up from it) lands
   * again, slowed by the air over its response time \p settling / \p
   * gravity: linear drag, falling at most at \p settling */
  static float ImpactSpeed(float along, float up, float settling,
                           float gravity);
  /*! the sines of the angles above the ground at which the tread lets go
   * of the soil it carries, for the soil thrown (kThrown) and the stones
   * (kGrit), each drawn evenly between the two: soil is let go of near the
   * contact patch, low and to the rear (Gaylard, Kirwan and Lockerby 2017),
   * about 5 to 15 degrees and 7 to 17 degrees, estimates fitted to the
   * look of the rally stages */
  static constexpr float kThrownRelease[2] = {0.08f, 0.24f};
  static constexpr float kGritRelease[2] = {0.13f, 0.30f};
  /*! the share of the hub's speed at which the wake lifts the fine dust,
   * drawn evenly between the two, estimates: the fine dust rises with the
   * vehicle's speed (Gillies et al. 2005) */
  static constexpr float kWakeLift[2] = {0.04f, 0.14f};
  /*! \brief the speed (m/s) at which a wheel's tread lets go of the soil
   * it carries: that of the tread's surface over the ground, omega r with
   * the slip, |v - v_t| of the hub's velocity v and the tread's v_t over
   * the ground. The soil leaves at it at an angle kThrownRelease or
   * kGritRelease above the ground, and flies under gravity and the drag of
   * its size; how much the tread loosens is WheelRate's */
  static float ReleaseSpeed(const DustWheel& wheel);
  /*! the way a wheel goes after it leaves a liquid before it raises dust
   * again (m), and the way over which its dust then rises to the full, as
   * the water on the tread and on the ground it wets dries off: estimates */
  static constexpr float kWetDistance = 10.f;
  static constexpr float kDryingDistance = 10.f;
  /*! \brief the share of its dust that a wheel raises the distance
   * \p distance (m) after it left a liquid: 0 up to kWetDistance, then
   * rising linearly to 1 over kDryingDistance */
  static float Dryness(float distance);
  /*! \brief the radius of the crater of a body of radius \p a at the speed
   * \p u, and the speed of the soil that leaves at \p x from its middle */
  static float CraterRadius(float a, float u, float gravity);
  static float EjectionSpeed(float x, float a, float u, float crater);
  /*! \brief the settling speed (m/s) in air of a particle of the diameter
   * \p d (m) */
  static float SettlingSpeed(float d, float gravity);
  /*! \brief the velocity (about 1) of the eddies at a point, whose
   * divergence is zero */
  static ksl_vec3f_t Eddies(const ksl_vec3f_t& p);

private:
  /*! how far a body has pushed a parcel at a time, linear between them */
  struct Push {
    double time;
    ksl_vec3f_t offset;
  };
  /*! a parcel as it was emitted */
  struct Emission {
    double time;
    ksl_vec3f_t position;
    ksl_vec3f_t velocity;
    ksl_vec3f_t up;
    ksl_vec3f_t color;
    ksl_vec3f_t ground; /*!< reflectance */
    float mass;        /*!< kg */
    float sigma;       /*!< m */
    float area;        /*!< that its particles hide per mass, m^2/kg */
    float settling;    /*!< m/s */
    float response;    /*!< s; 0: goes with the air of the wake */
    float rank;        /*!< in [0, 1): those of the highest are left out
                        * first as the dust thins */
    float thinning;    /*!< sigma over which neighbors still overlap (m) */
    double caught = 1e30; /*!< when it hit a body (s) */
    std::vector<Push> pushes; /*!< by the bodies in its way */
  };
  struct ShellState {
    double time = 0.0;
    bool known = false;
    ksl_SE3f_t pose;
  };
  struct WheelState {
    double time = 0.0;
    bool known = false;
    DustWheel wheel;
    double parcels = 0.0; /*!< due and not yet emitted */
    /*! the way the wheel has gone since it was last wet (m) */
    double dry_distance = 1e30;
  };

  /*! \brief a random number in [0, 1), the same in every run */
  float Random();
  /*! \brief emitted in the order of their times */
  void Emit(const Emission& emission);
  /*! \brief how far an emission has moved at age (s), the bodies aside,
   * and its standard deviation (m) */
  static void Move(const Emission& emission, float age, ksl_vec3f_t& moved,
                   float& sigma);
  /*! \brief how far the bodies have pushed it at time \p t */
  static ksl_vec3f_t Offset(const Emission& emission, double t);
  /*! \brief the parcel of an emission at age (s); false if not seen */
  bool Parcel(const Emission& emission, float age, float share,
              DustParcel& parcel) const;

  std::vector<Emission> emissions_;
  std::vector<WheelState> wheels_;
  std::vector<ShellState> shells_;
  float gravity_ = 9.81f;
  double mass_ = 0.0;
  uint32_t seed_ = 1;
  Debris stones_;
  uint32_t count_ = 0;
  uint32_t thrown_count_ = 0;
};

} // namespace gui
} // namespace shift

#endif
