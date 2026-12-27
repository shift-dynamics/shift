#include "shift/core/follow_camera.h"

#include "shift/core/exception.h"

#include <algorithm>

/* whether the key was read from the model file */
static bool Given(const shift::core::parameter::List& list, const char* key) {
  const shift::core::parameter::Value* value =
    const_cast<shift::core::parameter::List&>(list).Find(key);
  return value && value->is_loaded_from_file();
}

shift::core::FollowCameraStart::FollowCameraStart() {
  ksl_SE3_setIdentity(&pose_);
  DeclareParameters();
}

bool shift::core::FollowCameraStart::has_orientation() const {
  return Given(*this, "R");
}

void shift::core::FollowCameraStart::DeclareParameters() {
  DeclareParameter("T", &pose_.t,
                   "the camera's position in the frame of the body it "
                   "follows (m, z down); defaults to [0, 0, 0]",
                   false);
  DeclareParameter("R", &pose_.R,
                   "the camera's orientation relative to the body, a 3x3 "
                   "rotation matrix in row-major order: its x the direction "
                   "the camera looks, y its right, z down; the camera has no "
                   "roll. Without it the camera looks at the body's origin",
                   false);
}

void shift::core::FollowCameraDrone::DeclareParameters() {
  DeclareParameter("nearest", &nearest_,
                   "the nearest the camera drone starts from the body it "
                   "follows (m), defaults to 15",
                   false);
  DeclareParameter("farthest", &farthest_,
                   "the farthest the camera drone starts from the body (m), "
                   "defaults to 80",
                   false);
  DeclareParameter("pull_back", &pull_back_,
                   "how far the drone pulls back now and then, to show the "
                   "land about the body: up to this many times its "
                   "distance; 1 for never, defaults to 2.5",
                   false);
  DeclareParameter("pull_rise", &pull_rise_,
                   "how much the drone climbs as it pulls back, times its "
                   "distance from the body, defaults to 0.22",
                   false);
  DeclareParameter("pull_periods", &pull_periods_,
                   "the periods (s) of the two slow waves that time the "
                   "pulls back, which come when both are high, defaults to "
                   "[29, 47]",
                   false)
    .set_row_dim(2);
  DeclareParameter("establishing_shot", &establishing_shot_,
                   "how long (s) the drone opens the run pulled back as far "
                   "as pull_back and pull_rise take it, to show the land "
                   "about the body once, before it flies in to its distance "
                   "and stays there, without the periodic pulls back; "
                   "defaults to 0: no opening shot, the pulls back of "
                   "pull_periods",
                   false);
  DeclareParameter("greatest_height", &greatest_height_,
                   "the most (m) the drone climbs over the point it looks at "
                   "on the body to keep it in sight over the ground and the "
                   "trees, no higher than where it is asked to be either, "
                   "looking through the crowns from there; it still climbs "
                   "over the ground and the trees on its way; defaults to "
                   "none: as high as the line of sight asks",
                   false);
  DeclareParameter("least_distance", &least_distance_,
                   "the least (m) the drone comes to the point it looks at "
                   "on the body, level: closing in, as on a body that slows, "
                   "it brakes and stops short of it; defaults to none",
                   false);
  DeclareParameter("pull_out_time", &pull_out_time_,
                   "when (s) the drone starts to pull out, easing out over "
                   "10 s to pull_out times its distance and staying there; "
                   "defaults to none",
                   false);
  DeclareParameter("pull_out", &pull_out_,
                   "how far the drone pulls out from pull_out_time on, times "
                   "its distance, at least 1; defaults to 1",
                   false);
  DeclareParameter("look_ahead", &look_ahead_,
                   "how far ahead of the body the camera looks, times how "
                   "far behind it the drone is; less shows more of the "
                   "ground behind and beside the body; defaults to 0.6",
                   false);
  DeclareParameter("tree_profile", &tree_profile_,
                   "true: the drone takes each tree as wide as its mesh is "
                   "at each height, its crown up there and its trunk under "
                   "it, and flies under the crowns; defaults to false: each "
                   "tree a cylinder as wide as its crown from the ground up",
                   false);
  DeclareParameter("ground_clearance", &ground_clearance_,
                   "the height (m) the drone keeps over the ground and what "
                   "is built on it, on its way and under the line to the "
                   "body in proportion; defaults to 3, times nearest / 15 "
                   "for nearest under 15",
                   false);
  DeclareParameter("least_height", &least_height_,
                   "the least height (m) the drone comes down to over the "
                   "ground, its camera never less than 0.05 m over it; "
                   "defaults to 1.2, times nearest / 15 for nearest under 15",
                   false);
  DeclareParameter("tree_clearance", &tree_clearance_,
                   "how far (m) the drone keeps from the trees and other "
                   "upright scenery, its camera 0.4 times as far; defaults "
                   "to 2.5, times nearest / 15 for nearest under 15",
                   false);
  DeclareParameter("body_clearance", &body_clearance_,
                   "how far (m) the drone's camera keeps from the box of "
                   "each moving body, the body it follows among them; "
                   "defaults to 0.3 for nearest under 15, and for nearest "
                   "15 or more to none: the camera is not kept from the "
                   "bodies, as the drone flew before the key",
                   false);
}

double shift::core::FollowCameraDrone::Scaled(double value, double nearest) {
  return value * std::min(1.0, nearest / 15.0);
}

bool shift::core::FollowCameraDrone::is_given(const char* key) const {
  return Given(*this, key);
}

double shift::core::FollowCameraDrone::get_ground_clearance() const {
  return is_given("ground_clearance") ? ground_clearance_
                                      : Scaled(kGroundClearance, nearest_);
}

double shift::core::FollowCameraDrone::get_least_height() const {
  return is_given("least_height") ? least_height_
                                  : Scaled(kLeastHeight, nearest_);
}

double shift::core::FollowCameraDrone::get_tree_clearance() const {
  return is_given("tree_clearance") ? tree_clearance_
                                    : Scaled(kTreeClearance, nearest_);
}

double shift::core::FollowCameraDrone::get_body_clearance() const {
  return is_given("body_clearance") ? body_clearance_
         : nearest_ < 15.0          ? body_clearance_
                                    : -1.0;
}

void shift::core::FollowCameraDrone::Check() const {
  if(!(get_ground_clearance() > 0.0) || !(get_least_height() > 0.0) ||
     !(get_tree_clearance() >= 0.0) || !(body_clearance_ >= 0.0)) {
    throw shift::core::Exception(
      "model_parameters: follow_camera: drone: ground_clearance and "
      "least_height must be positive, tree_clearance and body_clearance not "
      "negative");
  }
  if(!(nearest_ > 0.0) || !(farthest_ >= nearest_)) {
    throw shift::core::Exception("model_parameters: follow_camera: drone: "
                                 "nearest must be positive and farthest no "
                                 "less than it");
  }
  if(!(pull_out_time_ >= 0.0) || !(pull_out_ >= 1.0)) {
    throw shift::core::Exception("model_parameters: follow_camera: drone: "
                                 "pull_out_time must not be negative and "
                                 "pull_out must be at least 1");
  }
  if(!(look_ahead_ >= 0.0)) {
    throw shift::core::Exception("model_parameters: follow_camera: drone: "
                                 "look_ahead must not be negative");
  }
  if((is_given("greatest_height") && !(greatest_height_ > 0.0)) ||
     (is_given("least_distance") && !(least_distance_ > 0.0))) {
    throw shift::core::Exception("model_parameters: follow_camera: drone: "
                                 "greatest_height and least_distance must "
                                 "be positive");
  }
  if(!(pull_back_ >= 1.0) || !(pull_rise_ >= 0.0) ||
     !(establishing_shot_ >= 0.0)) {
    throw shift::core::Exception("model_parameters: follow_camera: drone: "
                                 "pull_back must be at least 1, pull_rise "
                                 "and establishing_shot not negative");
  }
  if(pull_periods_.size() != 2 || !(pull_periods_[0] > 0.0) ||
     !(pull_periods_[1] > 0.0)) {
    throw shift::core::Exception("model_parameters: follow_camera: drone: "
                                 "pull_periods must be two positive periods");
  }
}

void shift::core::FollowCamera::DeclareParameters() {
  DeclareParameter("body", &body_,
                   "the name of the body the camera follows, as the "
                   "viewer's camera panel lists it",
                   false);
  DeclareParameter("mode", &mode_,
                   "\"body\" (default): the camera moves and turns with the "
                   "body; \"ground\": it stays level, at the height of the "
                   "ground under the body, turning with its heading; "
                   "\"drone\": a camera drone flies after the body",
                   false);
  DeclareParameter("start", &start_,
                   "where the camera starts relative to the body (see "
                   "FollowCameraStart); optional, else it starts from the "
                   "view that frames the model",
                   false);
  DeclareParameter("drone", &drone_,
                   "how the camera drone keeps its distance from the body "
                   "(see FollowCameraDrone); optional",
                   false);
  DeclareParameter("shutter_angle", &shutter_angle_,
                   "the share of each frame's time, of 360 degrees, that the "
                   "camera's shutter is open in the shutter's motion blur, "
                   "1 to 360; defaults to the viewer's setting, 180 unless "
                   "changed; the viewer's --shutter-angle overrides it",
                   false);
  DeclareParameter("frame_lag", &frame_lag_,
                   "with mode \"ground\": the time (s) over which the frame "
                   "the camera follows takes the body's heading and the "
                   "ground's height, so that it does not sway with them; "
                   "defaults to 0, at once",
                   false);
}

bool shift::core::FollowCamera::is_given(const char* key) const {
  return Given(*this, key);
}

const shift::core::FollowCameraStart*
shift::core::FollowCamera::get_start() const {
  return Given(*this, "start") ? &start_ : nullptr;
}

void shift::core::FollowCamera::Check() const {
  if(body_.empty()) {
    throw shift::core::Exception(
      "model_parameters: follow_camera: \"body\" is missing: the name of the "
      "body to follow, as the viewer's camera panel lists it");
  }
  if(mode_ != "body" && mode_ != "ground" && mode_ != "drone") {
    throw shift::core::Exception("model_parameters: follow_camera: mode \"" +
                                 mode_ +
                                 "\" is not \"body\", \"ground\" or \"drone\"");
  }
  if(!(frame_lag_ >= 0.0)) {
    throw shift::core::Exception("model_parameters: follow_camera: "
                                 "frame_lag must not be negative");
  }
  if(!(shutter_angle_ >= 1.0 && shutter_angle_ <= 360.0)) {
    throw shift::core::Exception("model_parameters: follow_camera: "
                                 "shutter_angle must be 1 to 360 degrees");
  }
  drone_.Check();
}
