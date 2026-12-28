/* the camera the viewer follows a body with when a model opens
("follow_camera" in model_parameters): its keys, defaults and checks */

#include <algorithm>
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "shift/core/context.h"
#include "shift/core/exception.h"
#include "shift/core/follow_camera.h"

/* a pendulum, with keys added to its model_parameters, each followed by a
comma */
static void LoadFollow(shift::core::Context& context, const std::string& name,
                       const std::string& keys) {
  const std::string path = testing::TempDir() + "/" + name + ".json";
  {
    std::ofstream file(path);
    file << R"({
  "model_parameters": {
    )" << keys << R"(
    "version": "0.2",
    "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
              "time": "seconds"},
    "gravity": [0.0, 0.0, 9.81],
    "solvers": [{"type": "rnca"}],
    "integrators": [{"type": "ode113", "time_span": 0.0, "time_step": 0.01}]
  },
  "assemblies": [{"name": "a",
    "bodies": [{"name": "bob", "center_of_mass": [0.0, 0.0, 1.0],
                "inertia": {"mass": 1.0, "Ixx": 0.1, "Iyy": 0.1, "Izz": 0.1,
                            "Ixy": 0.0, "Iyz": 0.0, "Izx": 0.0}}],
    "joints": [{"name": "pin", "type": "revolute",
                "parent": [["fixed"], "origin"], "child": [["bob"], "origin"],
                "initial_displacement": 0.0}]}]
})";
  }
  try {
    context.LoadJSON(path);
  } catch(...) {
    std::remove(path.c_str());
    throw;
  }
  std::remove(path.c_str());
}

/* the message of the exception loading keys throws, empty if none */
static std::string FollowError(const std::string& keys) {
  try {
    shift::core::Context context;
    LoadFollow(context, "follow_camera_error", keys);
  } catch(const shift::core::Exception& e) {
    return e.what();
  }
  return "";
}

TEST(FollowCamera, NoneGiven) {
  shift::core::Context context;
  LoadFollow(context, "follow_camera_none", "");
  EXPECT_EQ(context.get_model_parameters().get_follow_camera(), nullptr);
}

/* only the body given: mode body, no start, the drone's old distances */
TEST(FollowCamera, Defaults) {
  shift::core::Context context;
  LoadFollow(context, "follow_camera_defaults",
             R"("follow_camera": {"body": "bob"},)");
  const auto* follow = context.get_model_parameters().get_follow_camera();
  ASSERT_NE(follow, nullptr);
  EXPECT_EQ(follow->get_body(), "bob");
  EXPECT_EQ(follow->get_mode(), "body");
  EXPECT_EQ(follow->get_start(), nullptr);
  const auto& drone = follow->get_drone();
  EXPECT_EQ(drone.get_nearest(), 15.0);
  EXPECT_EQ(drone.get_farthest(), 80.0);
  EXPECT_EQ(drone.get_pull_back(), 2.5);
  EXPECT_EQ(drone.get_pull_rise(), 0.22);
  EXPECT_EQ(drone.get_pull_periods(), (std::vector<double>{29.0, 47.0}));
  EXPECT_EQ(drone.get_establishing_shot(), 0.0);
  EXPECT_EQ(drone.get_greatest_height(), 0.0);
  EXPECT_FALSE(drone.get_tree_profile());
  EXPECT_EQ(drone.get_least_distance(), 0.0);
  EXPECT_EQ(drone.get_look_ahead(), 0.6);
  EXPECT_EQ(drone.get_pull_out_time(), 0.0);
  EXPECT_EQ(drone.get_pull_out(), 1.0);
  EXPECT_EQ(follow->get_frame_lag(), 0.0);
}

TEST(FollowCamera, Values) {
  shift::core::Context context;
  LoadFollow(context, "follow_camera_values", R"("follow_camera": {
    "body": "bob", "mode": "drone",
    "start": {"T": [-9.0, 1.0, -4.0],
              "R": [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]]},
    "drone": {"nearest": 8.0, "pull_back": 2.0,
              "pull_periods": [20.0, 33.0], "establishing_shot": 4.5,
              "greatest_height": 3.0, "tree_profile": true,
              "least_distance": 5.0, "look_ahead": 0.25,
              "pull_out_time": 30.0, "pull_out": 1.3},
    "frame_lag": 0.8},)");
  const auto* follow = context.get_model_parameters().get_follow_camera();
  ASSERT_NE(follow, nullptr);
  EXPECT_EQ(follow->get_mode(), "drone");
  const auto* start = follow->get_start();
  ASSERT_NE(start, nullptr);
  EXPECT_TRUE(start->has_orientation());
  const ksl_SE3_t& pose = start->get_pose();
  EXPECT_EQ(pose.t.x, -9.0);
  EXPECT_EQ(pose.t.y, 1.0);
  EXPECT_EQ(pose.t.z, -4.0);
  // row-major: the camera's x (its first column) is the body's +y
  EXPECT_EQ(pose.v[0].x, 0.0);
  EXPECT_EQ(pose.v[0].y, 1.0);
  EXPECT_EQ(pose.v[1].x, -1.0);
  const auto& drone = follow->get_drone();
  EXPECT_EQ(drone.get_nearest(), 8.0);
  EXPECT_EQ(drone.get_farthest(), 80.0);
  EXPECT_EQ(drone.get_pull_back(), 2.0);
  EXPECT_EQ(drone.get_pull_periods(), (std::vector<double>{20.0, 33.0}));
  EXPECT_EQ(drone.get_establishing_shot(), 4.5);
  EXPECT_EQ(drone.get_greatest_height(), 3.0);
  EXPECT_TRUE(drone.get_tree_profile());
  EXPECT_EQ(drone.get_least_distance(), 5.0);
  EXPECT_EQ(drone.get_look_ahead(), 0.25);
  EXPECT_EQ(drone.get_pull_out_time(), 30.0);
  EXPECT_EQ(drone.get_pull_out(), 1.3);
  EXPECT_EQ(follow->get_frame_lag(), 0.8);

  // a start without R looks at the body
  shift::core::Context position_only;
  LoadFollow(position_only, "follow_camera_position", R"("follow_camera": {
    "body": "bob", "start": {"T": [-9.0, 0.0, -4.0]}},)");
  const auto* start_t =
    position_only.get_model_parameters().get_follow_camera()->get_start();
  ASSERT_NE(start_t, nullptr);
  EXPECT_FALSE(start_t->has_orientation());
}

TEST(FollowCamera, Checks) {
  const std::string missing =
    FollowError(R"("follow_camera": {"mode": "drone"},)");
  EXPECT_NE(missing.find("follow_camera"), std::string::npos) << missing;
  EXPECT_NE(missing.find("\"body\" is missing"), std::string::npos) << missing;
  EXPECT_NE(FollowError(R"("follow_camera": {"body": "bob", "mode": "orbit"},)")
              .find("orbit"),
            std::string::npos);
  EXPECT_NE(FollowError(R"("follow_camera": {"body": "bob",
                             "drone": {"pull_back": 0.5}},)")
              .find("pull_back"),
            std::string::npos);
  EXPECT_NE(FollowError(R"("follow_camera": {"body": "bob",
                             "drone": {"nearest": 50.0, "farthest": 20.0}},)")
              .find("nearest"),
            std::string::npos);
  EXPECT_NE(FollowError(R"("follow_camera": {"body": "bob",
                             "drone": {"pull_periods": [10.0, 0.0]}},)")
              .find("pull_periods"),
            std::string::npos);
  EXPECT_NE(FollowError(R"("follow_camera": {"body": "bob",
                             "drone": {"establishing_shot": -1.0}},)")
              .find("establishing_shot"),
            std::string::npos);
  EXPECT_NE(FollowError(R"("follow_camera": {"body": "bob",
                             "drone": {"greatest_height": 0.0}},)")
              .find("greatest_height"),
            std::string::npos);
  EXPECT_NE(FollowError(R"("follow_camera": {"body": "bob",
                             "drone": {"least_distance": -1.0}},)")
              .find("least_distance"),
            std::string::npos);
  EXPECT_NE(FollowError(R"("follow_camera": {"body": "bob",
                             "drone": {"look_ahead": -0.5}},)")
              .find("look_ahead"),
            std::string::npos);
  EXPECT_NE(FollowError(R"("follow_camera": {"body": "bob",
                             "drone": {"pull_out": 0.5}},)")
              .find("pull_out"),
            std::string::npos);
  EXPECT_NE(FollowError(R"("follow_camera": {"body": "bob",
                             "frame_lag": -1.0},)")
              .find("frame_lag"),
            std::string::npos);
}

/* the clearances: the defaults for a drone 15 m or more from the body, in
proportion nearer, and those given as given */
TEST(FollowCamera, Clearances) {
  shift::core::Context defaults;
  LoadFollow(defaults, "follow_camera_clearances_defaults",
             R"("follow_camera": {"body": "bob"},)");
  const auto& far = defaults.get_model_parameters().get_follow_camera()
                      ->get_drone();
  EXPECT_EQ(far.get_ground_clearance(), 3.0);
  EXPECT_EQ(far.get_least_height(), 1.2);
  EXPECT_EQ(far.get_tree_clearance(), 2.5);
  // at 15 m and farther, not kept from the bodies, as before the keys
  EXPECT_LT(far.get_body_clearance(), 0.0);
  shift::core::Context near;
  LoadFollow(near, "follow_camera_clearances_near", R"("follow_camera": {
    "body": "bob", "drone": {"nearest": 1.0, "tree_clearance": 0.5}},)");
  const auto& close =
    near.get_model_parameters().get_follow_camera()->get_drone();
  EXPECT_NEAR(close.get_ground_clearance(), 0.2, 1e-12);
  EXPECT_NEAR(close.get_least_height(), 0.08, 1e-12);
  EXPECT_EQ(close.get_tree_clearance(), 0.5);
  EXPECT_EQ(close.get_body_clearance(), 0.3);
  EXPECT_FALSE(close.is_given("ground_clearance"));
  EXPECT_TRUE(close.is_given("tree_clearance"));
  EXPECT_NE(FollowError(R"("follow_camera": {"body": "bob",
                             "drone": {"least_height": 0.0}},)")
              .find("least_height"),
            std::string::npos);
}

/* the shutter angle: 180 degrees and not given unless the model gives it,
as given if it does, and 1 to 360 degrees */
TEST(FollowCamera, ShutterAngle) {
  shift::core::Context plain;
  LoadFollow(plain, "follow_camera_shutter_default",
             R"("follow_camera": {"body": "bob"},)");
  const auto* none = plain.get_model_parameters().get_follow_camera();
  EXPECT_EQ(none->get_shutter_angle(), 180.0);
  EXPECT_FALSE(none->is_given("shutter_angle"));
  shift::core::Context given;
  LoadFollow(given, "follow_camera_shutter_given",
             R"("follow_camera": {"body": "bob", "shutter_angle": 60.0},)");
  const auto* sixty = given.get_model_parameters().get_follow_camera();
  EXPECT_EQ(sixty->get_shutter_angle(), 60.0);
  EXPECT_TRUE(sixty->is_given("shutter_angle"));
  for(const char* angle : {"0.5", "400.0"}) {
    EXPECT_NE(FollowError(std::string(R"("follow_camera": {"body": "bob",
                             "shutter_angle": )") + angle + "},")
                .find("shutter_angle"),
              std::string::npos)
      << angle;
  }
}

/* the drone's groups: each key as given, its default otherwise, and a
value out of its range refused */
TEST(FollowCamera, DroneGroupsTakeEveryKey) {
  // every key of every group, given another value in its range
  std::string groups;
  std::vector<std::pair<const shift::core::FollowCameraSetting*, double>>
    expected;
  for(const std::string& group :
      shift::core::FollowCameraDrone::GroupNames()) {
    groups += ", \"" + group + "\": {";
    bool first = true;
    for(const shift::core::FollowCameraSetting& setting :
        shift::core::FollowCameraSettings()) {
      if(group != setting.group) {
        continue;
      }
      std::string value;
      double number = 0.0;
      switch(setting.kind) {
      case shift::core::FollowCameraSetting::Kind::kSwitch:
        value = setting.value != 0.0 ? "false" : "true";
        number = setting.value != 0.0 ? 0.0 : 1.0;
        break;
      case shift::core::FollowCameraSetting::Kind::kList:
        value = "[";
        for(size_t i = 0; i < setting.list.size(); i++) {
          value += (i ? ", " : "") + std::to_string(setting.list[i] + 0.5);
        }
        value += "]";
        break;
      case shift::core::FollowCameraSetting::Kind::kCount:
        number = setting.value + 1.0;
        value = std::to_string(int(number));
        break;
      case shift::core::FollowCameraSetting::Kind::kNumber:
        // halfway to the bound above for a share, else 0.75 of it again
        number = setting.proportional ? 0.25
                 : setting.most <= 1.0
                   ? 0.5 * (setting.value + setting.most) - 0.01
                   : 1.75 * setting.value + 0.125;
        number = std::min(number, setting.most - 1e-3);
        value = std::to_string(number);
        break;
      }
      groups += std::string(first ? "" : ", ") + "\"" + setting.key +
                "\": " + value;
      first = false;
      expected.push_back({&setting, number});
    }
    groups += "}";
  }
  shift::core::Context context;
  LoadFollow(context, "follow_camera_groups",
             R"("follow_camera": {"body": "bob", "frame_jump": 2.5,
                 "drone": {"nearest": 8.0)" +
               groups + "}},");
  const auto* follow = context.get_model_parameters().get_follow_camera();
  ASSERT_NE(follow, nullptr);
  EXPECT_EQ(follow->get_frame_jump(), 2.5);
  const shift::core::FollowCameraDrone& drone = follow->get_drone();
  for(const auto& [setting, number] : expected) {
    SCOPED_TRACE(std::string(setting->group) + "." + setting->key);
    const shift::core::FollowCameraDroneGroup* group =
      drone.get_group(setting->group);
    ASSERT_NE(group, nullptr);
    EXPECT_TRUE(group->is_given(setting->key));
    if(setting->kind == shift::core::FollowCameraSetting::Kind::kList) {
      const std::vector<double>& list = group->get_list(setting->key);
      ASSERT_EQ(list.size(), setting->list.size());
      for(size_t i = 0; i < list.size(); i++) {
        EXPECT_NEAR(list[i], setting->list[i] + 0.5, 1e-9);
      }
    } else {
      EXPECT_NEAR(group->get_value(setting->key), number, 1e-6);
    }
  }
  // not given: the defaults
  shift::core::Context plain;
  LoadFollow(plain, "follow_camera_groups_plain",
             R"("follow_camera": {"body": "bob"},)");
  const shift::core::FollowCameraDrone& defaults =
    plain.get_model_parameters().get_follow_camera()->get_drone();
  EXPECT_EQ(plain.get_model_parameters().get_follow_camera()->get_frame_jump(),
            5.0);
  for(const shift::core::FollowCameraSetting& setting :
      shift::core::FollowCameraSettings()) {
    const shift::core::FollowCameraDroneGroup* group =
      defaults.get_group(setting.group);
    ASSERT_NE(group, nullptr);
    EXPECT_FALSE(group->is_given(setting.key));
    if(setting.kind != shift::core::FollowCameraSetting::Kind::kList) {
      EXPECT_EQ(group->get_value(setting.key), setting.value) << setting.key;
    }
  }
  // out of range: refused, naming the key
  EXPECT_NE(FollowError(R"("follow_camera": {"body": "bob",
                             "drone": {"flight": {"max_speed": -1.0}}},)")
              .find("max_speed"),
            std::string::npos);
  EXPECT_NE(FollowError(R"("follow_camera": {"body": "bob",
                             "drone": {"sight": {"share": 1.0}}},)")
              .find("share"),
            std::string::npos);
  EXPECT_NE(FollowError(R"("follow_camera": {"body": "bob",
                             "drone": {"framing": {"side_reach": [8.0, -1.0, 3.0]}}},)")
              .find("side_reach"),
            std::string::npos);
  EXPECT_NE(FollowError(R"("follow_camera": {"body": "bob",
                             "frame_jump": 0.0},)")
              .find("frame_jump"),
            std::string::npos);
}
