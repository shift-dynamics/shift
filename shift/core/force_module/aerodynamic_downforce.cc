#include "shift/core/force_module/aerodynamic_downforce.h"

#include <cmath>

#include "ksl/SE3.h"

#include "shift/core/body/base.h"
#include "shift/core/checkpoint.h"
#include "shift/core/context.h"
#include "shift/core/exception.h"
#include "shift/core/factory.h"
#include "shift/core/frame.h"

bool shift::core::force_module::AerodynamicDownforce::registered_ =
  shift::core::Factory<shift::core::force_module::Base>::get()->RegisterModule(
    "aerodynamic_downforce",
    shift::core::force_module::AerodynamicDownforce::Create);

std::unique_ptr<shift::core::force_module::AerodynamicDownforce>
shift::core::force_module::AerodynamicDownforce::Create() {
  return std::make_unique<shift::core::force_module::AerodynamicDownforce>();
}

void shift::core::force_module::AerodynamicDownforce::DeclareParameters() {
  DeclareParameter("body", &body_name_, "the body the downforce acts on",
                   true);
  DeclareParameter("frame", &frame_name_,
                   "the frame of body at whose origin the downforce acts, "
                   "along its z axis, by the speed along its x axis; "
                   "optional, default its origin",
                   false);
  DeclareParameter("lift_area", &lift_area_,
                   "the downforce coefficient times the reference area "
                   "(m^2); in place of force_curve",
                   false);
  DeclareParameter("force_curve", &force_curve_values_,
                   "pairs [u0, f0, u1, f1, ...] of forward airspeed (m/s) "
                   "and downforce (N), in increasing speed; in place of "
                   "lift_area",
                   false)
    .set_row_dim(-1);
  DeclareParameter("air_density", &air_density_,
                   "density of the air (kg/m^3), with lift_area; optional, "
                   "default 1.225, at sea level and 15 C",
                   false);
  DeclareParameter("wind", &wind_,
                   "velocity of the air in the fixed frame (m/s); optional, "
                   "default still air",
                   false)
    .set_runtime();
  DeclareParameter("scale", &scale_,
                   "multiplies the downforce, for a schedule to change it; "
                   "optional, default 1",
                   false)
    .set_runtime();
  DeclareOutput("airspeed", &airspeed_,
                "forward speed of the frame's origin through the air, along "
                "its x axis (m/s)");
  DeclareOutput("downforce", &downforce_, "the downforce (N)");
}

void shift::core::force_module::AerodynamicDownforce::Connect() {
  const std::string prefix = "Aerodynamic downforce " + get_name() + ": ";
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

void shift::core::force_module::AerodynamicDownforce::Load() {
  const std::string prefix = "Aerodynamic downforce " + get_name();
  if((lift_area_ != 0.0) == !force_curve_values_.empty()) {
    throw shift::core::Exception(prefix + ": give lift_area or force_curve, "
                                          "one of them");
  }
  if(!(lift_area_ >= 0.0) || !(air_density_ >= 0.0)) {
    throw shift::core::Exception(prefix + ": lift_area and air_density must "
                                          "not be negative");
  }
  if(!force_curve_values_.empty()) {
    curve_ = Table::FromPairs(force_curve_values_,
                              Table::Extrapolation::kHold,
                              prefix + ": force_curve");
  }
  load_index_ = -2;
}

double shift::core::force_module::AerodynamicDownforce::Downforce(
  double u_x) const {
  if(!(u_x > 0.0)) {
    return 0.0;
  }
  const double f = curve_.empty() ? 0.5 * air_density_ * lift_area_ * u_x * u_x
                                  : curve_.Evaluate(u_x);
  return scale_ * f;
}

double shift::core::force_module::AerodynamicDownforce::Airspeed(
  ksl_SE3_t& pose) {
  if(load_index_ == -2) {
    load_index_ = context_->GetBodyLoadIndex(body_);
  }
  pose = *frame_->get_d_wrt_origin();
  if(body_ != context_->get_fixed_body()) {
    const ksl_SE3_t origin =
      context_->get_body_origin_pose(body_, context_->get_dhva());
    ksl_product_dd(&origin, frame_->get_d_wrt_origin(), &pose);
  }
  /* the velocity of the frame's origin, v + w x p, the spatial velocity
  being referred to the fixed origin, relative to the air, along the
  frame's x axis (the first column of R) */
  const ksl_screw_t velocity = context_->GetBodyVelocity(load_index_);
  ksl_vec3_t u;
  ksl_cross_vv(&velocity.ang, &pose.t, &u);
  for(int c = 0; c < 3; c++) {
    u.at[c] += velocity.lin.at[c] - wind_.at[c];
  }
  return ksl_dot_vv(&pose.R.v0, &u);
}

void shift::core::force_module::AerodynamicDownforce::Service(const double*,
                                                              double*) {
  ksl_SE3_t pose;
  const double f = Downforce(Airspeed(pose));
  if(f == 0.0) {
    return;
  }
  /* along the frame's z axis (the third column of R), as a spatial force
  in the fixed frame referred to its origin */
  ksl_coscrew_t load;
  for(int c = 0; c < 3; c++) {
    load.lin.at[c] = f * pose.R.v2.at[c];
  }
  ksl_cross_vv(&pose.t, &load.lin, &load.ang);
  context_->AddBodyLoad(load_index_, load);
}

void shift::core::force_module::AerodynamicDownforce::UpdateOutputs(
  double, const double*) {
  ksl_SE3_t pose;
  airspeed_ = Airspeed(pose);
  downforce_ = Downforce(airspeed_);
}

void shift::core::force_module::AerodynamicDownforce::Checkpoint(
  shift::core::checkpoint::Archive& archive) {
  shift::core::force_module::Base::Checkpoint(archive);
  archive.Version("force_module::AerodynamicDownforce", 1);
  archive.Value("airspeed", airspeed_);
  archive.Value("downforce", downforce_);
}
