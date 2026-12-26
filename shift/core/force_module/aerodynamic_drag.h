#ifndef SHIFT_FORCEMODULE_AERODYNAMIC_DRAG_H_
#define SHIFT_FORCEMODULE_AERODYNAMIC_DRAG_H_

#include <memory>
#include <string>

#include "ksl/screw.h"
#include "ksl/vec3.h"

#include "shift/core/force_module/base.h"

namespace shift {
namespace core {

class Frame;

namespace body {
class Base;
}

namespace force_module {

/*!
@brief The aerodynamic drag of a body

The drag acts at the origin of a frame on body, its center of pressure,
against the velocity of the frame's origin through the air:
\f[
\underline{f} = -\tfrac{1}{2} \rho \, c_d a \, |\underline{u}| \, \underline{u},
\qquad \underline{u} = \underline{v} - \underline{w}
\f]
of the air's density \f$\rho\f$ (air_density), the drag area \f$c_d a\f$
(drag_area: the drag coefficient times the frontal area), the velocity
\f$\underline{v}\f$ of the frame's origin and the velocity of the wind
\f$\underline{w}\f$ (wind, in the fixed frame). The drag area is the same in
every direction: for a vehicle, that of its frontal area, as it moves mostly
forward. A frame above the ground pitches the vehicle forward under drag, as
the real drag does. The force is multiplied by scale, which a schedule can
change.

Outputs: airspeed \f$|\underline{u}|\f$ (m/s) and drag, the magnitude of
the force (N).

JSON (SI units):
\code
{"type": "aerodynamic_drag", "name": "drag", "body": "chassis",
 "frame": "center_of_pressure", "drag_area": 0.85}
\endcode
*/
class AerodynamicDrag : public Base {
public:
  AerodynamicDrag()
    : Base() {
    DeclareParameters();
  }
  AerodynamicDrag(std::string name)
    : Base(name) {
    DeclareParameters();
  }
  virtual ~AerodynamicDrag() override {}

  static std::unique_ptr<AerodynamicDrag> Create();
  static bool is_registered() {
    return registered_;
  }

  void Connect() override;
  void Load() override;
  void Service(const double* y, double* dy) override;

  void UpdateOutputs(double t, const double* y) override;

  /*! \brief the airspeed and drag of the last UpdateOutputs, which only it computes */
  virtual void Checkpoint(shift::core::checkpoint::Archive& archive) override;

protected:
  void DeclareParameters() override;

private:
  /*! \brief the pose of the frame in the fixed frame and the velocity of
   * its origin relative to the air */
  void Airflow(ksl_SE3_t& pose, ksl_vec3_t& u);

  static bool registered_;

  std::string body_name_, frame_name_ = "origin";
  double drag_area_ = 0.0;
  double air_density_ = 1.225;
  ksl_vec3_t wind_ = {{0.0, 0.0, 0.0}};
  double scale_ = 1.0;

  body::Base* body_ = nullptr;
  const Frame* frame_ = nullptr;
  int load_index_ = -2;
  double airspeed_ = 0.0;
  double drag_ = 0.0;
};

} // namespace force_module
} // namespace core
} // namespace shift

#endif
