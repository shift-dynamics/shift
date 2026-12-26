#ifndef SHIFT_CORE_SPH_STILL_WAVES_H_
#define SHIFT_CORE_SPH_STILL_WAVES_H_

#include <array>
#include <complex>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "shift/core/parameter/list.h"
#include "shift/core/sph/sph.h"

namespace shift {
namespace core {
namespace sph {

/*!
@brief linear surface gravity waves on the still water around an SPH
liquid, which carry the waves of the liquid's surface out across it
(force_module::SphFluid's still_water, its waves)

The elevation \f$\eta(\underline{x}, t)\f$ (up, from the still water's
level) and its rate \f$v = \partial \eta / \partial t\f$ follow the
linearized water wave equations of potential flow over a bed at the depth
\f$h\f$,

\f[
\frac{\partial^2 \eta}{\partial t^2} = -g \, G_h \eta, \qquad
\widehat{G_h \eta}(\underline{k}) = k \tanh(k h) \, \hat{\eta}(\underline{k}),
\f]

with \f$G_h\f$ the Dirichlet-to-Neumann operator of the linearized problem
(Craig and Sulem 1993), so that each wave of wavenumber \f$k\f$ runs at the
frequency of the full linear dispersion relation \f$\omega^2 = g k \tanh(k
h)\f$ (Dean and Dalrymple 1991), in deep water (\f$\omega^2 = g k\f$, the
iWave equation of Tessendorf 2004) and in shallow (\f$\omega = k \sqrt{g
h}\f$) alike. \f$G_h\f$ acts by fast Fourier transforms (Cooley and Tukey
1965) of a grid over the still water. The depth \f$h\f$ is that of the bed
(the terrain) under each cell; \f$G_h \eta\f$ is computed for a set of
depths \f$h_m\f$, a factor of \f$\sqrt{2}\f$ apart (wider if more than
kMostLevels would be needed), and taken at each cell
by interpolating linearly in \f$h\f$ between the two depths around the
cell's, exactly so in shallow water, where \f$k \tanh(k h) \approx h k^2\f$
is linear in \f$h\f$, and in deep water, where it does not depend on it.

The field advances in steps \f$\Delta t\f$ of the symplectic Euler method,
\f$v \leftarrow v - g \Delta t \, G_h \eta\f$, then \f$\eta \leftarrow \eta
+ \Delta t \, v\f$, stable for \f$\omega \Delta t < 2\f$; the step is
\f$\Delta t = 1 / (2 \omega_{max})\f$ of the highest frequency on the grid.

Relaxation zones (Mayer et al. 1998; Jacobsen et al. 2012) make and take up
the waves: after each step a cell of weight \f$r\f$ is blended toward a
target, \f$\eta \leftarrow (1 - r) \eta + r \eta^*\f$ and \f$v \leftarrow
(1 - r) v + r v^*\f$, with

\f[
r(\chi) = \frac{e^{\chi^{3.5}} - 1}{e - 1}
\f]

of the position \f$\chi\f$ across the zone, 0 at its side toward the free
water and 1 at its far side, and \f$r\f$ applied as \f$1 - (1 - r)^{\Delta t
/ \Delta t_0}\f$ for a step \f$\Delta t\f$ other than the nominal
\f$\Delta t_0\f$:

- the generation zone, of width generation_width, inside the inner edge of
  the liquid's absorbing zone (at the distance \f$d \ge w\f$ inside the
  sides of its box): the target is the liquid's surface (elevation and
  rate), so that the waves of the liquid run out of it into the still water
  as they reach the absorbing zone, where the liquid's own fade
- the damping zone, of width damping_width, inside the sides of the still
  water's extent: the target is the level, so that the waves leave there
  without coming back
- dry cells (the bed above the level), the grid's margin, and the liquid's
  box deeper in than the generation zone: held at the level (\f$r = 1\f$)
*/
class StillWaves : public shift::core::parameter::List {
public:
  /*! the most cells of the grid, with its margin to powers of 2 */
  static constexpr int64_t kMostCells = int64_t(1) << 24;
  /*! the most depths of G_h */
  static constexpr size_t kMostLevels = 8;

  StillWaves() {
    DeclareParameters();
  }
  virtual ~StillWaves() {}

  /*! \brief where the waves run, in the inertial frame (z down) */
  struct Region {
    double level = 0.0; //!< z of the still water's surface
    std::array<double, 4> extent = {0.0, 0.0, 0.0, 0.0}; //!< x0, x1, y0, y1
    /*! the liquid's box, x0, x1, y0, y1, and the width w of its absorbing
     * zone, inside its sides */
    std::array<double, 4> box = {0.0, 0.0, 0.0, 0.0};
    double absorbing = 0.0;
    double spacing = 0.01;   //!< of the particles
    double smoothing = 0.013; //!< the particles' smoothing length h
    double gravity = 9.81;
  };
  /*! \brief z (down) of the bed at x, y, NaN where there is none (deep) */
  using GroundZ = std::function<double(double x, double y)>;

  /*! \brief the keys checked */
  void Check(const std::string& prefix) const;
  /*! \brief the grid over the still water of region, its depths from
   * ground, and the field at rest */
  void Setup(const Region& region, const GroundZ& ground);
  bool is_set_up() const {
    return set_up_;
  }
  /*! \brief the field at rest, not yet driven (the grid kept) */
  void Restart();

  /*! \brief the centres x, y of the cells driven by the liquid's surface,
   * in the order Advance takes their elevations */
  const std::vector<std::array<double, 2>>& get_drive_points() const {
    return drive_points_;
  }
  /*! \brief whether Advance at t would step */
  bool Due(double t) const {
    return !started_ || t - time_ >= (1.0 - 1e-9) * step_;
  }
  /*! \brief to time t, with the elevations of the liquid's surface z (down)
   * at the drive points at t, NaN where there is no liquid: the first call
   * takes the liquid's rest offset from the level, the mean of them, and
   * starts the field; the next ones step from the last time in equal steps
   * no longer than twice the nominal step, the targets interpolated
   * linearly in time between the two samples, the rate their difference
   * over the time between them. Nothing happens before the nominal step
   * has passed (Due) */
  void Advance(double t, const std::vector<double>& surface_z);
  /*! \brief the elevation (m, up) of the cells at time t, nx by ny, i
   * fastest: the field of the last step carried on to t by its rate */
  void Elevation(double t, std::vector<float>& elevation) const;
  /*! \brief the rate (m/s) of the cells, as Elevation */
  void Rate(std::vector<float>& rate) const;

  /*! \brief the elevation and rate of each cell (a test's initial field),
   * nx by ny, at time t */
  void SetField(double t, const std::vector<float>& elevation,
                const std::vector<float>& rate);

  double get_resolution() const {
    return dx_;
  }
  std::array<double, 2> get_origin() const {
    return {x0_, y0_};
  }
  long get_nx() const {
    return nx_;
  }
  long get_ny() const {
    return ny_;
  }
  double get_level() const {
    return region_.level;
  }
  /*! \brief the depth of each cell (m), nx by ny, 0 where dry, infinite
   * where there is no bed */
  const std::vector<double>& get_depth() const {
    return depth_cells_;
  }
  /*! \brief the relaxation weight r of each cell, nx by ny */
  void Weights(std::vector<float>& weights) const;
  /*! \brief the nominal step (s) */
  double get_step() const {
    return step_;
  }
  /*! \brief the time the field has reached */
  double get_time() const {
    return time_;
  }
  /*! \brief the rest offset of the liquid's surface: the mean elevation of
   * the drive points at the first Advance (m, up) */
  double get_rest_offset() const {
    return offset_;
  }
  double get_generation_width() const {
    return generation_;
  }
  double get_damping_width() const {
    return damping_;
  }
  /*! \brief the depths h_m of the levels of G_h */
  const std::vector<double>& get_depth_levels() const {
    return levels_;
  }

  /*! \brief the relaxation weight r(chi) of a zone, 0 at chi <= 0, 1 at
   * chi >= 1 */
  static double RelaxationWeight(double chi);
  /*! \brief omega of the linear dispersion relation, g k tanh(k h) */
  static double Frequency(double k, double depth, double gravity);
  /*! \brief the elevation z (down) of the free surface of the liquid of
   * state over each of points (x, y): the highest z at which the field
   * phi = sum_j s^3 W(|x - x_j|, h) of the particles (not the markers)
   * reaches 1/2, the level set a viewer draws (the Wendland C2 kernel of
   * the simulation, h its smoothing length times smoothing), NaN where no
   * particle is within the kernel's support */
  static void SurfaceZ(const State& state, double spacing, double h,
                       const std::vector<std::array<double, 2>>& points,
                       std::vector<double>& z);
  /*! \brief the two dimensional discrete Fourier transform of data, nx by
   * ny (powers of 2), x fastest, in place; inverse: with e^{+i}, scaled by
   * 1 / (nx ny) (radix 2, Cooley and Tukey 1965) */
  static void Fourier(std::vector<std::complex<double>>& data, long nx,
                      long ny, bool inverse);

  /* the keys */
  bool enabled = true;
  double resolution = 0.0;
  double generation_width = 0.0;
  double damping_width = 0.0;
  double smoothing = 1.0;
  double caustic_reach = -1.0;

protected:
  virtual void DeclareParameters() override;

private:
  /*! \brief one step dt toward the targets of the drive points */
  void Step(double dt, const std::vector<double>& target,
            const std::vector<double>& target_rate);
  /*! \brief the transform along one line of n values a stride apart */
  static void FourierLine(std::complex<double>* data, long n, long stride,
                          bool inverse);

  Region region_;
  bool set_up_ = false;
  double dx_ = 0.0;
  double x0_ = 0.0, y0_ = 0.0;
  long nx_ = 0, ny_ = 0; //!< the cells over the still water
  long px_ = 0, py_ = 0; //!< with the margin, powers of 2
  double generation_ = 0.0, damping_ = 0.0;
  double step_ = 0.0;
  std::vector<double> depth_cells_; //!< nx by ny
  /* of each cell of the padded grid, px by py */
  std::vector<double> eta_, rate_;
  std::vector<float> relax_;     //!< r
  std::vector<int32_t> drive_;   //!< its drive point, -1 for the level
  std::vector<uint8_t> lower_;   //!< the level below its depth
  std::vector<float> share_;     //!< of the level above it
  std::vector<double> levels_;   //!< h_m
  std::vector<std::array<double, 2>> drive_points_;
  /* scratch */
  std::vector<std::complex<double>> spectrum_, work_;
  std::vector<double> g_eta_;
  /* the samples of the liquid's surface (elevation up, less the rest
  offset), the last one */
  std::vector<double> last_target_;
  double last_time_ = 0.0;
  bool started_ = false;
  double time_ = 0.0;
  double offset_ = 0.0;
};

} // namespace sph
} // namespace core
} // namespace shift

#endif
