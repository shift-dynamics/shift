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

/* a number of a group: [least, most], open at either end as asked */
static shift::core::FollowCameraSetting Number(
  const char* group, const char* key, double value, double least, double most,
  bool least_open, bool most_open, const char* unit, const char* description) {
  return {group, key, shift::core::FollowCameraSetting::Kind::kNumber,
          value, {}, least, most, least_open, most_open, false, unit,
          description};
}

/* a number not of its own until given: in proportion to another key */
static shift::core::FollowCameraSetting Proportional(
  const char* group, const char* key, const char* unit,
  const char* description) {
  return {group, key, shift::core::FollowCameraSetting::Kind::kNumber,
          -1.0, {}, 0.0, 1e6, false, false, true, unit, description};
}

static shift::core::FollowCameraSetting Count(const char* group,
                                              const char* key, int value,
                                              int least, int most,
                                              const char* description) {
  return {group, key, shift::core::FollowCameraSetting::Kind::kCount,
          double(value), {}, double(least), double(most), false, false,
          false, "", description};
}

static shift::core::FollowCameraSetting Switch(const char* group,
                                               const char* key, bool value,
                                               const char* description) {
  return {group, key, shift::core::FollowCameraSetting::Kind::kSwitch,
          value ? 1.0 : 0.0, {}, 0.0, 1.0, false, false, false, "",
          description};
}

/* a list of numbers, each in [least, most] (open at least as asked) */
static shift::core::FollowCameraSetting NumberList(
  const char* group, const char* key, std::vector<double> value,
  double least, double most, bool least_open, const char* unit,
  const char* description) {
  return {group, key, shift::core::FollowCameraSetting::Kind::kList,
          0.0, std::move(value), least, most, least_open, false, false, unit,
          description};
}

const std::vector<shift::core::FollowCameraSetting>&
shift::core::FollowCameraSettings() {
  static const std::vector<FollowCameraSetting> settings = {
    // flight
    Number("flight", "natural_frequency", 1.2, 0.0, 100.0, true, false,
           "rad/s",
           "the natural frequency of the critically damped spring that "
           "flies the drone to where it is asked to be: higher follows "
           "more tightly"),
    Number("flight", "max_acceleration", 20.0, 0.0, 1000.0, true, false,
           "m/s^2", "the most the drone accelerates"),
    Number("flight", "max_speed", 70.0, 0.0, 1000.0, true, false, "m/s",
           "the most the drone flies at"),
    Number("flight", "step", 1.0 / 120.0, 0.0, 1.0, true, false, "s",
           "the longest step of the drone's integration"),
    Number("flight", "longest_flight", 5.0, 0.0, 1e6, true, false, "s",
           "the longest the playback may move on between two frames for "
           "the drone to fly the time; a longer jump (the playback sought) "
           "puts it where it is asked to be"),
    Number("flight", "look_at_lag", 0.3, 0.0, 100.0, true, false, "s",
           "the smoothing of the velocity of the point the drone looks at, "
           "which least_distance holds the drone's speed to"),
    Number("flight", "goal_velocity_lag", 0.3, 0.0, 100.0, true, false,
           "s",
           "the smoothing of the velocity of where the drone is asked to "
           "be, which is fed forward"),
    Number("flight", "goal_acceleration_lag", 0.4, 0.0, 100.0, true, false,
           "s",
           "the smoothing of the acceleration of where the drone is asked "
           "to be, which is fed forward"),
    Number("flight", "max_turn_rate", 1.5, 0.0, 100.0, false, false,
           "rad/s",
           "the fastest turn of where the drone is asked to be that it "
           "carries on when it previews its way"),
    Number("flight", "gimbal", 0.09, 0.0, 10.0, false, false, "m",
           "how far below the drone's middle its camera hangs"),
    Number("flight", "start_elevation", 0.44, 0.0, 1.5707963267948966,
           false, false, "rad",
           "the most the drone starts above the level of the body, however "
           "high the camera starts"),
    Number("flight", "keep_braking", 5.0, 0.0, 1000.0, true, false, "m/s^2",
           "least_distance: the braking the drone allows for as it closes "
           "in, so that it stops short of the distance"),
    Number("flight", "keep_gain", 20.0, 0.0, 1e4, false, false, "1/s",
           "least_distance: how hard the drone's speed toward the body is "
           "held to what it can shed before the distance"),
    Number("flight", "keep_frequency", 3.0, 0.0, 100.0, false, false,
           "rad/s",
           "least_distance: the spring that pushes the drone back out where "
           "it is nearer"),
    // clearances
    Number("clearances", "camera_floor", 0.05, 0.0, 100.0, false, false,
           "m",
           "the least the camera comes over the ground, however low the "
           "drone is asked to fly"),
    Number("clearances", "step_up", 1.0, 0.0, 1000.0, true, false, "m",
           "the rise of the ground from one step to the next that the drone "
           "takes as a wall and stops at, rather than jumping up it"),
    Number("clearances", "floor_frequency", 4.0, 0.0, 100.0, false, false,
           "rad/s",
           "how hard the drone is pushed up where it is lower over the "
           "ground under it than ground_clearance"),
    Number("clearances", "wall_gain", 8.0, 0.0, 1000.0, false, false,
           "1/s^2",
           "how hard the drone is pushed away from and up off a hillside "
           "beside it, for each metre the ground there stands over its "
           "floor"),
    NumberList("clearances", "wall_reach", {3.0, 6.0}, 0.0, 1000.0, true,
               "m",
               "the distances out from the drone at which it looks for a "
               "hillside beside it, in eight directions; the push of each "
               "falls off as the first over it"),
    Number("clearances", "structure_grid", 1.0, 0.0, 100.0, true, false,
           "m",
           "the squares of the grid of the tops of what the model fixes in "
           "place, which the drone flies over as over the ground"),
    Number("clearances", "structure_margin", 1.0, 0.0, 100.0, false, false,
           "m", "how much wider than what stands each square counts it"),
    // preview
    Number("preview", "time", 3.0, 0.0, 100.0, false, false, "s",
           "how far ahead the drone previews the way it will fly, for what "
           "it must climb over"),
    Number("preview", "spacing", 0.75, 0.0, 100.0, true, false, "m",
           "how far apart the points of the preview are along the way"),
    Count("preview", "samples", 320, 1, 100000,
          "the most points of the preview"),
    Number("preview", "corridor", 1.0, 0.0, 100.0, false, false, "m",
           "how far to each side of the way the preview looks"),
    Proportional("preview", "pass_clearance", "m",
                 "how high the drone passes over what it previews; not "
                 "given, 2 m times ground_clearance / 3 m"),
    Number("preview", "brake_share", 0.6, 0.0, 1.0, false, false, "",
           "the share of max_acceleration the drone brakes with where it "
           "cannot climb over what it previews in time"),
    Number("preview", "ground_time", 2.0, 0.0, 100.0, false, false, "s",
           "how far ahead along the preview the drone is raised to "
           "ground_clearance over the ground"),
    Number("preview", "least_speed", 0.5, 0.0, 1000.0, false, false, "m/s",
           "the least speed, of the drone or of where it is asked to be, at "
           "which it previews its way"),
    Number("preview", "path_spacing", 2.0, 0.0, 1000.0, true, false, "m",
           "how far apart the ground is sampled along the straight way to "
           "where the drone is asked to be"),
    Count("preview", "path_samples", 40, 1, 100000,
          "the most samples of the straight way to where the drone is "
          "asked to be"),
    // sight
    Proportional("sight", "clearance", "m",
                 "how high over the ground and the trees the line from the "
                 "drone to the point it looks at is kept; not given, 1 m "
                 "times ground_clearance / 3 m"),
    Number("sight", "share", 0.8, 0.0, 1.0, true, true, "",
           "how much of the line to the point looked at, from the drone, "
           "is kept clear"),
    Count("sight", "samples", 8, 1, 10000,
          "the points along the line at which the ground is tested"),
    // trees
    Proportional("trees", "camera_margin", "m",
                 "the least the camera keeps from a tree, to its side or over "
                 "its top; not given, 1 m times tree_clearance / 2.5 m"),
    Proportional("trees", "height", "m",
                 "the least height of the scenery that counts as a tree to "
                 "keep clear of; not given, 1.5 m times least_height / "
                 "1.2 m"),
    Number("trees", "push", 25.0, 0.0, 1000.0, false, false, "m/s^2",
           "how hard the drone is pushed away from a tree it is within "
           "tree_clearance of, at the most"),
    Number("trees", "climb", 15.0, 0.0, 1000.0, false, false, "m/s^2",
           "how hard the drone is pushed up over such a tree, at the most"),
    NumberList("trees", "times", {0.0, 0.25, 0.5, 1.0}, 0.0, 100.0, false,
               "s",
               "the times ahead, along its velocity, at which the drone "
               "looks for the trees about it"),
    // framing
    Number("framing", "heading_lag", 1.0, 0.0, 100.0, true, false, "s",
           "the time constant with which the frame the drone flies in turns "
           "after the body's heading"),
    Number("framing", "turn_rate", 0.8, 0.0, 100.0, true, false, "rad/s",
           "the fastest the frame turns"),
    Number("framing", "swing_speed", 30.0, 0.0, 1000.0, true, false, "m/s",
           "the fastest the place asked for swings around the body as the "
           "frame turns"),
    Number("framing", "motion_step", 1.0, 0.0, 100.0, true, false, "m",
           "how far the body moves between the samples of the direction it "
           "moves in, which heads the frame: behind is where it has come "
           "from"),
    NumberList("framing", "side_reach", {8.0, 16.0, 24.0}, 0.0, 1e4, true,
               "m",
               "the distances out to each side of the body at which the "
               "ground is compared, to keep the drone on the side that faces "
               "down a hill"),
    Number("framing", "side_along", 10.0, 0.0, 1e4, false, false, "m",
           "how far ahead and behind the body the ground to each side is "
           "compared too"),
    Number("framing", "side_drop", 2.0, 0.0, 1e4, false, false, "m",
           "how much lower the ground on the other side must be for the "
           "drone to cross to it"),
    Number("framing", "side_dwell", 4.0, 0.0, 1e4, false, false, "s",
           "the least time the drone stays on a side"),
    Number("framing", "bob_period", 17.0, 0.0, 1e4, true, false, "s",
           "the period of the slow wave that bobs the drone up and down"),
    Number("framing", "bob_height", 0.045, 0.0, 10.0, false, false, "",
           "how far the drone bobs, times its distance from the body; 0 "
           "for not at all"),
    Number("framing", "pull_threshold", 0.55, 0.0, 1.0, false, true, "",
           "the level of the two pull waves (0 to 1) above which the drone "
           "pulls back"),
    Number("framing", "pull_width", 0.35, 0.0, 1.0, true, false, "",
           "over how much more of the waves' level the pull back grows to "
           "pull_back"),
    Number("framing", "establishing_ease", 10.0, 0.0, 1e4, true, false, "s",
           "how long the drone takes to fly in after the establishing shot"),
    Number("framing", "pull_out_ease", 10.0, 0.0, 1e4, true, false, "s",
           "how long the drone takes to pull out from pull_out_time"),
    // water
    Switch("water", "follow", true,
           "the frame the drone flies in is raised to the surface of the "
           "water under the body, so that the drone keeps its height over "
           "the water; false: over the ground under the water"),
    Number("water", "lag", 1.0, 0.0, 1e4, false, false, "s",
           "the time constant over which the frame rises and falls with "
           "the water, which the body stirs; 0 for at once"),
    Switch("water", "over", true,
           "the drone flies over the water as over the ground; false: "
           "through it, kept only over the ground under it"),
    Number("water", "cell", 0.5, 0.0, 100.0, true, false, "m",
           "the cells of the water's free surface the drone flies over"),
    Count("water", "particles", 4, 1, 1000,
          "the particles a cell holds for its surface to count, so that "
          "fewer drops flying over the water do not raise it"),
  };
  return settings;
}

const std::vector<std::string>& shift::core::FollowCameraDrone::GroupNames() {
  static const std::vector<std::string> names = [] {
    std::vector<std::string> found;
    for(const FollowCameraSetting& setting : FollowCameraSettings()) {
      if(std::find(found.begin(), found.end(), setting.group) ==
         found.end()) {
        found.push_back(setting.group);
      }
    }
    return found;
  }();
  return names;
}

shift::core::FollowCameraDroneGroup::FollowCameraDroneGroup(
  const std::string& group)
  : group_(group) {
  for(const FollowCameraSetting& setting : FollowCameraSettings()) {
    if(group_ == setting.group) {
      Slot slot;
      slot.setting = &setting;
      slot.number = setting.value;
      slot.count = int(setting.value);
      slot.flag = setting.value != 0.0;
      slot.list = setting.list;
      slots_.push_back(slot);
    }
  }
  DeclareParameters();
}

void shift::core::FollowCameraDroneGroup::DeclareParameters() {
  for(Slot& slot : slots_) {
    const FollowCameraSetting& setting = *slot.setting;
    std::string description = setting.description;
    if(*setting.unit) {
      description += std::string(" (") + setting.unit + ")";
    }
    switch(setting.kind) {
    case FollowCameraSetting::Kind::kNumber:
      DeclareParameter(setting.key, &slot.number, description, false);
      break;
    case FollowCameraSetting::Kind::kCount:
      DeclareParameter(setting.key, &slot.count, description, false);
      break;
    case FollowCameraSetting::Kind::kSwitch:
      DeclareParameter(setting.key, &slot.flag, description, false);
      break;
    case FollowCameraSetting::Kind::kList:
      DeclareParameter(setting.key, &slot.list, description, false)
        .set_row_dim(int(setting.list.size()));
      break;
    }
  }
}

const shift::core::FollowCameraDroneGroup::Slot&
shift::core::FollowCameraDroneGroup::Find(const std::string& key) const {
  for(const Slot& slot : slots_) {
    if(key == slot.setting->key) {
      return slot;
    }
  }
  throw shift::core::Exception("follow_camera: drone: " + group_ +
                               " has no key \"" + key + "\"");
}

double shift::core::FollowCameraDroneGroup::get_value(
  const std::string& key) const {
  const Slot& slot = Find(key);
  switch(slot.setting->kind) {
  case FollowCameraSetting::Kind::kCount:
    return double(slot.count);
  case FollowCameraSetting::Kind::kSwitch:
    return slot.flag ? 1.0 : 0.0;
  default:
    return slot.number;
  }
}

const std::vector<double>& shift::core::FollowCameraDroneGroup::get_list(
  const std::string& key) const {
  return Find(key).list;
}

bool shift::core::FollowCameraDroneGroup::is_given(
  const std::string& key) const {
  return Given(*this, key.c_str());
}

/* whether value lies in the range of setting */
static bool InRange(const shift::core::FollowCameraSetting& setting,
                    double value) {
  const bool above = setting.least_open ? value > setting.least
                                        : value >= setting.least;
  const bool below = setting.most_open ? value < setting.most
                                       : value <= setting.most;
  return above && below;
}

void shift::core::FollowCameraDroneGroup::Check() const {
  for(const Slot& slot : slots_) {
    const FollowCameraSetting& setting = *slot.setting;
    if(!is_given(setting.key)) {
      continue;
    }
    bool ok = true;
    if(setting.kind == FollowCameraSetting::Kind::kList) {
      ok = slot.list.size() == setting.list.size();
      for(const double value : slot.list) {
        ok = ok && InRange(setting, value);
      }
    } else if(setting.kind != FollowCameraSetting::Kind::kSwitch) {
      ok = InRange(setting, get_value(setting.key));
    }
    if(!ok) {
      const std::string list =
        setting.kind == FollowCameraSetting::Kind::kList
          ? " (" + std::to_string(setting.list.size()) + " of them)"
          : "";
      throw shift::core::Exception(
        "model_parameters: follow_camera: drone: " + group_ + ": " +
        setting.key + " must be " + (setting.least_open ? "above " : "") +
        std::to_string(setting.least) + " to " + std::to_string(setting.most) +
        (setting.most_open ? " (not including it)" : "") + list);
    }
  }
}

shift::core::FollowCameraDrone::FollowCameraDrone() {
  for(const std::string& name : GroupNames()) {
    groups_.push_back(std::make_unique<FollowCameraDroneGroup>(name));
  }
  DeclareParameters();
}

const shift::core::FollowCameraDroneGroup*
shift::core::FollowCameraDrone::get_group(const std::string& group) const {
  for(const auto& found : groups_) {
    if(found->get_group() == group) {
      return found.get();
    }
  }
  return nullptr;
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
  for(const auto& group : groups_) {
    DeclareParameter(group->get_group(), group.get(),
                     "the drone's " + group->get_group() +
                       " settings (see FollowCameraSettings); optional, each "
                       "key defaulting to how the drone flew before it",
                     false);
  }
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
  for(const auto& group : groups_) {
    group->Check();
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
  DeclareParameter("frame_jump", &frame_jump_,
                   "with mode \"ground\" and frame_lag: a jump of the "
                   "playback this long (s) or longer takes the frame at once; "
                   "defaults to 5",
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
  if(!(frame_jump_ > 0.0)) {
    throw shift::core::Exception("model_parameters: follow_camera: "
                                 "frame_jump must be positive");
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
