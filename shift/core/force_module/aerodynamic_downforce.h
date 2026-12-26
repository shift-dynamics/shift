#ifndef SHIFT_FORCEMODULE_AERODYNAMIC_DOWNFORCE_H_
#define SHIFT_FORCEMODULE_AERODYNAMIC_DOWNFORCE_H_

#include <memory>
#include <string>
#include <vector>

#include "ksl/screw.h"
#include "ksl/vec3.h"

#include "shift/core/force_module/base.h"
#include "shift/core/force_module/table.h"

namespace shift {
namespace core {

class Frame;

namespace body {
class Base;
}

namespace force_module {

/*!
@brief The aerodynamic downforce of a wing or a body, by its forward speed

The downforce acts at the origin of a frame on body, along the frame's z
axis (down, for a frame with x forward and z down), and turns with the body
as it pitches and rolls. It is that of the forward airspeed
\f$u_x = \underline{x} \cdot (\underline{v} - \underline{w})\f$, of the
frame's x axis \f$\underline{x}\f$, the velocity \f$\underline{v}\f$ of its
origin and the velocity of the wind \f$\underline{w}\f$ (wind, in the fixed
frame):
\f[
f = \tfrac{1}{2} \rho \, c_l a \, u_x^2
\f]
of the air's density \f$\rho\f$ (air_density) and the downforce area
\f$c_l a\f$ (lift_area: the downforce coefficient times the reference area),
or \f$f = f(u_x)\f$ of force_curve, pairs of forward airspeed and downforce
from a wind tunnel or a track test, linear between its points and held past
its ends. None going backward (\f$u_x \le 0\f$). Two modules, at the front
and at the rear, give the balance between the axles. The force is multiplied
by scale, which a schedule can change.

Outputs: airspeed \f$u_x\f$ (m/s) and downforce \f$f\f$ (N).

JSON (SI units):
\code
{"type": "aerodynamic_downforce", "name": "rear_wing", "body": "chassis",
 "frame": "rear_wing", "lift_area": 0.55}
{"type": "aerodynamic_downforce", "name": "splitter", "body": "chassis",
 "frame": "front_axle", "force_curve": [0, 0, 20, 120, 40, 480, 60, 1080]}
\endcode
*/
class AerodynamicDownforce : public Base {
public:
  AerodynamicDownforce()
    : Base() {
    DeclareParameters();
  }
  AerodynamicDownforce(std::string name)
    : Base(name) {
    DeclareParameters();
  }
  virtual ~AerodynamicDownforce() override {}

  static std::unique_ptr<AerodynamicDownforce> Create();
  static bool is_registered() {
    return registered_;
  }

  void Connect() override;
  void Load() override;
  void Service(const double* y, double* dy) override;

  void UpdateOutputs(double t, const double* y) override;

  /*! \brief the airspeed and downforce of the last UpdateOutputs, which only it computes */
  virtual void Checkpoint(shift::core::checkpoint::Archive& archive) override;

  /*! \brief the downforce at the forward airspeed u_x (N) */
  double Downforce(double u_x) const;

protected:
  void DeclareParameters() override;

private:
  /*! \brief the pose of the frame in the fixed frame and the forward
   * airspeed of its origin */
  double Airspeed(ksl_SE3_t& pose);

  static bool registered_;

  std::string body_name_, frame_name_ = "origin";
  double lift_area_ = 0.0;
  std::vector<double> force_curve_values_;
  double air_density_ = 1.225;
  ksl_vec3_t wind_ = {{0.0, 0.0, 0.0}};
  double scale_ = 1.0;

  body::Base* body_ = nullptr;
  const Frame* frame_ = nullptr;
  int load_index_ = -2;
  Table curve_;
  double airspeed_ = 0.0;
  double downforce_ = 0.0;
};

} // namespace force_module
} // namespace core
} // namespace shift

#endif
