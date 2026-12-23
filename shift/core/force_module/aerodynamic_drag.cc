#include "shift/core/force_module/aerodynamic_drag.h"

#include <cmath>

#include "ksl/SE3.h"

#include "shift/core/body/base.h"
#include "shift/core/checkpoint.h"
#include "shift/core/context.h"
#include "shift/core/exception.h"
#include "shift/core/factory.h"
#include "shift/core/frame.h"

bool shift::core::force_module::AerodynamicDrag::registered_ =
  shift::core::Factory<shift::core::force_module::Base>::get()->RegisterModule(
    "aerodynamic_drag", shift::core::force_module::AerodynamicDrag::Create);

std::unique_ptr<shift::core::force_module::AerodynamicDrag>
shift::core::force_module::AerodynamicDrag::Create() {
  return std::make_unique<shift::core::force_module::AerodynamicDrag>();
}

void shift::core::force_module::AerodynamicDrag::DeclareParameters() {
  DeclareParameter("body", &body_name_, "the body the drag acts on", true);
  DeclareParameter("frame", &frame_name_,
                   "the frame of body at whose origin the drag acts, the "
                   "center of pressure; optional, default its origin",
                   false);
  DeclareParameter("drag_area", &drag_area_,
                   "the drag coefficient times the frontal area (m^2)", true);
  DeclareParameter("air_density", &air_density_,
                   "density of the air (kg/m^3); optional, default 1.225, "
                   "at sea level and 15 C",
                   false);
  DeclareParameter("wind", &wind_,
                   "velocity of the air in the fixed frame (m/s); optional, "
                   "default still air",
                   false)
    .set_runtime();
  DeclareParameter("scale", &scale_,
                   "multiplies the drag, for a schedule to change it; "
                   "optional, default 1",
                   false)
    .set_runtime();
  DeclareOutput("airspeed", &airspeed_,
                "speed of the frame's origin through the air (m/s)");
  DeclareOutput("drag", &drag_, "magnitude of the drag (N)");
}

void shift::core::force_module::AerodynamicDrag::Connect() {
  const std::string prefix = "Aerodynamic drag " + get_name() + ": ";
  body_ = context_->FindActiveBody(body_name_, get_parent_assembly());
  if(!body_) {
    throw shift::core::Exception(prefix + "body " + body_name_ +
                                 " not found among the active bodies");
  }
  frame_ = nullptr;
  for(auto& frame : body_->get_frames()) {
    if(frame->get_name() == frame_name_ ||
       (frame_name_ == "origin" && frame->is_origin())) {
      frame_ = frame.get();
    }
  }
  if(!frame_) {
    throw shift::core::Exception(prefix + "frame " + frame_name_ +
                                 " not found on body " + body_name_);
  }
}

void shift::core::force_module::AerodynamicDrag::Load() {
  if(!(drag_area_ >= 0.0) || !(air_density_ >= 0.0)) {
    throw shift::core::Exception("Aerodynamic drag " + get_name() +
                                 ": drag_area and air_density must not be "
                                 "negative");
  }
  load_index_ = -2;
}

void shift::core::force_module::AerodynamicDrag::Airflow(ksl_SE3_t& pose,
                                                         ksl_vec3_t& u) {
  if(load_index_ == -2) {
    load_index_ = context_->GetBodyLoadIndex(body_);
  }
  pose = *frame_->get_d_wrt_origin();
  if(body_ != context_->get_fixed_body()) {
    const ksl_SE3_t origin =
      context_->get_body_origin_pose(body_, context_->get_dhva());
    ksl_product_dd(&origin, frame_->get_d_wrt_origin(), &pose);
  }
  /* the velocity of the frame's origin: v + w x p, the spatial velocity
  being referred to the fixed origin */
  const ksl_screw_t velocity = context_->GetBodyVelocity(load_index_);
  ksl_cross_vv(&velocity.ang, &pose.t, &u);
  for(int c = 0; c < 3; c++) {
    u.at[c] += velocity.lin.at[c] - wind_.at[c];
  }
}

void shift::core::force_module::AerodynamicDrag::Service(const double*,
                                                         double*) {
  ksl_SE3_t pose;
  ksl_vec3_t u;
  Airflow(pose, u);
  const double speed = std::sqrt(ksl_dot_vv(&u, &u));
  const double k = 0.5 * air_density_ * drag_area_ * scale_ * speed;
  if(k == 0.0) {
    return;
  }
  /* as a spatial force in the fixed frame referred to its origin */
  ksl_coscrew_t load;
  for(int c = 0; c < 3; c++) {
    load.lin.at[c] = -k * u.at[c];
  }
  ksl_cross_vv(&pose.t, &load.lin, &load.ang);
  context_->AddBodyLoad(load_index_, load);
}

void shift::core::force_module::AerodynamicDrag::UpdateOutputs(double,
                                                               const double*) {
  ksl_SE3_t pose;
  ksl_vec3_t u;
  Airflow(pose, u);
  airspeed_ = std::sqrt(ksl_dot_vv(&u, &u));
  drag_ = 0.5 * air_density_ * drag_area_ * scale_ * airspeed_ * airspeed_;
}

void shift::core::force_module::AerodynamicDrag::Checkpoint(
  shift::core::checkpoint::Archive& archive) {
  shift::core::force_module::Base::Checkpoint(archive);
  archive.Version("force_module::AerodynamicDrag", 1);
  archive.Value("airspeed", airspeed_);
  archive.Value("drag", drag_);
}
