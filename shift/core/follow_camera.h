#ifndef SHIFT_CORE_FOLLOW_CAMERA_H_
#define SHIFT_CORE_FOLLOW_CAMERA_H_

#include <string>
#include <vector>

#include "ksl/SE3.h"

#include "shift/core/parameter/list.h"

namespace shift {
namespace core {

/*!
@brief Where the viewer's camera starts, relative to the body it follows
(FollowCamera's "start")

T is the camera's position in the body's frame (z down, as the model's
frames). R turns the body's frame into the camera's, whose x is the
direction it looks, y its right and z down; the camera has no roll, so only
the direction of its x counts. Without R the camera looks at the body's
origin.

JSON:
\code
"start": {"T": [-9.0, 0.0, -4.0]}
\endcode
*/
class FollowCameraStart : public parameter::List {
public:
  FollowCameraStart();
  virtual ~FollowCameraStart() override {}

  /*! \brief the pose of the camera in the body's frame */
  const ksl_SE3_t& get_pose() const {
    return pose_;
  }
  /*! \brief whether R is given; else the camera looks at the body */
  bool has_orientation() const;

protected:
  void DeclareParameters() override;

private:
  ksl_SE3_t pose_;
};

/*!
@brief How the viewer's camera drone (FollowCamera's mode "drone") keeps its
distance from the body it follows (FollowCamera's "drone")

The drone starts on the camera's bearing from the body, no nearer than
nearest (m) and no farther than farthest (m). Over the run it now and then
pulls back from the body, to show the land about it: out to pull_back times
its distance, and up by pull_rise times that distance, at the times two slow
waves of periods pull_periods (s) are high together, which come unevenly and
last a few seconds to some tens of seconds. pull_back 1 holds it at its
distance. With establishing_shot (s) given, it pulls back once instead: it
opens the run pulled back all the way, holds there for establishing_shot
seconds, flies in to its distance over the next 10 s and stays there. The
defaults (15 m, 80 m, 2.5, 0.22, 29 s and 47 s, no establishing shot) suit
a car on a road through hills; a nearer drone shows a body's wheels and the
ground under them.

How near the ground and what stands on it the drone comes:
ground_clearance, the height it keeps over the ground; least_height, the
least it comes down to; tree_clearance, how far it keeps from the trees and
other upright scenery; and body_clearance, how far its camera keeps from
the boxes of the moving bodies, the body it follows among them. Those not
given are 3 m, 1.2 m and 2.5 m, as near as nearest asks: times nearest /
15 m below 15 m, so that a drone 1 m from the body flies at its wheels;
body_clearance is 0.3 m below 15 m. At nearest 15 m or more, with none of
them given, the drone flies as before the keys: its camera is not kept from
the bodies, and of the scenery it keeps from only what stands as high as a
tree (least_height 1.5 m), not the lower bushes it could come down to.

The drone climbs to keep the body in sight over the ground and the trees
between them. greatest_height (m), given, is the most it climbs for that:
no higher than greatest_height over the point it looks at on the body, nor
than where it is asked to be (which may be higher, as in the establishing
shot), the line of sight then through the crowns; over the ground and the
trees on its way it still climbs as high as it must. Not given, it climbs as
high as the line of sight asks, as before the key. tree_profile true takes
each tree as wide as its mesh is at each height, its crown up there and its
trunk under it, so that the drone flies under the crowns over a track; not
given (false), each tree is a cylinder as wide as its crown from the ground
up, as before the key. least_distance (m), given, is the least the drone
comes to the body, level: flying after a body that slows, it brakes and
stops short of that distance, and is pushed back out to it where it is
nearer; not given, it may come as near as its flight takes it, as before
the key. pull_out_time (s), given, starts a pull out after the run's
opening: from then the drone eases out over 10 s to pull_out times its
distance (and as much higher, along the line from the body), and stays
there, for a view of the way the body has come at the end of a run.
look_ahead is how far ahead of the body the camera looks, times
how far behind it the drone is: 0.6 not given; less shows more of the
ground behind and beside the body.

JSON:
\code
"drone": {"nearest": 8.0, "pull_back": 2.0}
\endcode
*/
class FollowCameraDrone : public parameter::List {
public:
  FollowCameraDrone() {
    DeclareParameters();
  }
  virtual ~FollowCameraDrone() override {}

  void Check() const;

  double get_nearest() const {
    return nearest_;
  }
  double get_farthest() const {
    return farthest_;
  }
  double get_pull_back() const {
    return pull_back_;
  }
  double get_pull_rise() const {
    return pull_rise_;
  }
  const std::vector<double>& get_pull_periods() const {
    return pull_periods_;
  }
  /*! \brief s, how long the drone opens pulled back; 0 for the periodic
   * pulls back */
  double get_establishing_shot() const {
    return establishing_shot_;
  }
  /*! \brief m, the most the drone climbs over the point it looks at to
   * keep it in sight; 0 (not given) for no limit */
  double get_greatest_height() const {
    return greatest_height_;
  }
  /*! \brief whether the trees are as wide as their meshes at each height,
   * not cylinders as wide as their crowns */
  bool get_tree_profile() const {
    return tree_profile_;
  }
  /*! \brief m, the least the drone comes to the body, level; 0 (not
   * given) for no limit */
  double get_least_distance() const {
    return least_distance_;
  }
  /*! \brief how far ahead of the body the camera looks, times how far
   * behind it the drone is */
  double get_look_ahead() const {
    return look_ahead_;
  }
  /*! \brief s, when the drone starts to pull out (0, not given: never), and
   * how far, times its distance */
  double get_pull_out_time() const {
    return pull_out_time_;
  }
  double get_pull_out() const {
    return pull_out_;
  }
  /*! \brief the clearances, as given or else as near as nearest asks
   * (Scaled) */
  double get_ground_clearance() const;
  double get_least_height() const;
  double get_tree_clearance() const;
  /*! \brief as given, else 0.3 m for nearest under 15 m and -1 (none: the
   * camera is not kept from the bodies) from 15 m */
  double get_body_clearance() const;
  /*! \brief whether key is given in the model file */
  bool is_given(const char* key) const;
  /*! \brief a clearance not given: value (for a drone 15 m or more from the
   * body), times nearest / 15 m below that */
  static double Scaled(double value, double nearest);
  /*! the clearances not given, for a drone 15 m or more from the body */
  static constexpr double kGroundClearance = 3.0;
  static constexpr double kLeastHeight = 1.2;
  static constexpr double kTreeClearance = 2.5;

protected:
  void DeclareParameters() override;

private:
  double ground_clearance_ = kGroundClearance;
  double least_height_ = kLeastHeight;
  double tree_clearance_ = kTreeClearance;
  double body_clearance_ = 0.3;
  double nearest_ = 15.0;
  double farthest_ = 80.0;
  double pull_back_ = 2.5;
  double pull_rise_ = 0.22;
  std::vector<double> pull_periods_ = {29.0, 47.0};
  double establishing_shot_ = 0.0;
  double greatest_height_ = 0.0;
  bool tree_profile_ = false;
  double least_distance_ = 0.0;
  double look_ahead_ = 0.6;
  double pull_out_time_ = 0.0;
  double pull_out_ = 1.0;
};

/*!
@brief The body the viewer's camera follows when the model opens, where the
camera starts and how it follows ("follow_camera" in model_parameters)

body is the name of the body, as the viewer's camera panel lists it. mode is
"body" (the camera moves and turns with the body), "ground" (it stays
level, at the height of the ground under the body and turning with its
heading) or "drone" (a camera drone flies after the body, see
FollowCameraDrone). start places the camera relative to the body when the
model opens (FollowCameraStart); without it the camera starts from the view
that frames the model. The viewer, its images and its videos use it; the
command-line options --follow, --follow-ground, --follow-drone, --view and
--frame, when given, take its place. shutter_angle is the share of each
frame's time, of 360 degrees, that the camera's shutter is open in the
viewer's shutter motion blur (--motion-blur shutter): not given, the
viewer's own setting (180 degrees unless changed); --shutter-angle, given,
takes its place. frame_lag (s), given, smooths the frame a "ground" camera
follows: its heading and height follow the body's over that time (first
order), so that the camera does not sway with the body's yaw and the ground
under it; not given (0), the frame follows at once. None of it acts on the
dynamics.

JSON:
\code
"model_parameters": {
  "follow_camera": {
    "body": "chassis",
    "mode": "drone",
    "start": {"T": [-9.0, 0.0, -4.0]},
    "drone": {"nearest": 8.0},
    "shutter_angle": 60.0
  }
}
\endcode
*/
class FollowCamera : public parameter::List {
public:
  FollowCamera() {
    DeclareParameters();
  }
  virtual ~FollowCamera() override {}

  /*! \brief throws if the body is missing or the mode or the drone's
   * distances are not ones the viewer takes */
  void Check() const;

  const std::string& get_body() const {
    return body_;
  }
  const std::string& get_mode() const {
    return mode_;
  }
  /*! \brief the start, nullptr if none is given */
  const FollowCameraStart* get_start() const;
  const FollowCameraDrone& get_drone() const {
    return drone_;
  }
  /*! \brief the shutter angle of the motion blur, degrees (1 to 360,
   * default 180); is_given whether the model gives it */
  double get_shutter_angle() const {
    return shutter_angle_;
  }
  /*! \brief s, how slowly the frame of a "ground" camera follows the
   * body's heading and the ground's height; 0 for at once */
  double get_frame_lag() const {
    return frame_lag_;
  }
  bool is_given(const char* key) const;

protected:
  void DeclareParameters() override;

private:
  std::string body_;
  std::string mode_ = "body";
  double shutter_angle_ = 180.0;
  double frame_lag_ = 0.0;
  FollowCameraStart start_;
  FollowCameraDrone drone_;
};

} // namespace core
} // namespace shift

#endif
