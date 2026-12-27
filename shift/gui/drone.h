#ifndef SHIFT_GUI_DRONE_H_
#define SHIFT_GUI_DRONE_H_

#include <array>
#include <cstdint>
#include <functional>
#include <unordered_map>
#include <utility>
#include <vector>

#include "ksl/SE3.h"
#include "ksl/vec3.h"
#include "shift/gui/scene.h"

namespace shift {
namespace gui {

/*! \brief how the camera drone (Drone) keeps its distance from the body:
 * the model's follow_camera drone (core::FollowCameraDrone, whose defaults
 * these are), or the viewer's camera panel */
struct DroneDistances {
  /*! m, the nearest and the farthest it starts from the body (Start) */
  float nearest = 15.f;
  float farthest = 80.f;
  /*! how far it pulls back at most (Wander): out to pull_back times its
   * distance from the point it looks at, and higher by pull_rise times
   * that distance */
  float pull_back = 2.5f;
  float pull_rise = 0.22f;
  /*! s, the periods of the two slow waves that time the pulls */
  float pull_periods[2] = {29.f, 47.f};
  /*! s, how long the drone opens the run pulled back all the way, before
   * it flies in (over Drone::kEstablishingEase) and stays at its distance,
   * without the pulls of pull_periods; 0 for those */
  float establishing_shot = 0.f;
  /*! m, the most the drone climbs over the point it looks at to keep it in
   * sight (Command), no higher than its goal either; 0 for no limit */
  float greatest_height = 0.f;
  /*! the trees as wide as their meshes are at each height (Obstacles::Build
   * with profile), not as wide as their crowns from the ground up */
  bool tree_profile = false;
  /*! m, the least the drone comes to the point it looks at, level
   * (Command: braked before it, pushed out where nearer); 0 for no limit */
  float least_distance = 0.f;
  /*! how far ahead of the body the drone looks, times how far behind it
   * the drone is (LookAhead); negative for Drone::kLead */
  float look_ahead = -1.f;
  /*! s, when the drone starts to pull out (Wander), over kEstablishingEase,
   * to pull_out times its distance; 0 for never */
  float pull_out_time = 0.f;
  float pull_out = 1.f;
  /*! m, how near the ground and what stands on it the drone comes: the
   * height it keeps over the ground (Drone::kClearance by default), the
   * least it comes down to (Drone::kFloor), how far it keeps from the trees
   * (Drone::kTreeMargin) and how far its camera keeps from the boxes of the
   * moving bodies, the one it follows too (Drone::kBodyClearance; negative,
   * the default, not kept from them, as the drone flew before). The
   * clearances over the ground and the trees asked of the line of sight and
   * of the way ahead, and the camera's from the trees, are in proportion. */
  float ground_clearance = 3.f;
  float least_height = 1.2f;
  float tree_clearance = 2.5f;
  float body_clearance = -1.f;
};

/*!
@brief A camera drone that flies after a point, clear of the ground and the
trees

The drone is a point mass flown toward a goal, the place of the camera that
the viewer's follow mode asks for (Viewport::FollowMode::kDrone), as a
quadcopter's position controller does: the acceleration of a critically
damped spring of natural frequency kNaturalFrequency toward the goal, with
the goal's velocity and acceleration fed forward, limited to
kMaxAcceleration, the speed to kMaxSpeed. Without the acceleration fed
forward, the drone would trail a goal accelerating at a (a body cornering,
the place behind it swinging with it) by a / kNaturalFrequency^2. It does not take the straight way through what stands in it:

- the ground (the height map of the terrains, a GroundQuery): the goal is
  raised to kClearance above the ground under it; where the ground along the
  way to the goal, or under where the drone will be over the next
  kLookAhead seconds, rises within kClearance of the drone's way, the drone
  climbs over it first; it keeps the point it looks at in sight, climbing
  until the line to it passes kSightClearance above the ground over the
  first kSightShare of the way, the point taken no lower than
  kSightClearance over the ground under it; and it never
  comes within kFloor of the ground;
- whatever the model fixes in place (Structures, the meshes of the fixed
  body other than terrains and scenery, as a grid of their tops): as the
  ground, the grid's top taken
  where it is higher than the terrain. The drone previews the way it will
  fly (Predict: after the goal on the arc it is turning on, its miss of the
  goal closing as the spring closes it), kPreview seconds, every
  kPreviewSpacing m and
  kCorridor m to each side, and climbs before it gets to what stands there
  with the upward acceleration that takes it kPassClearance over it in time,
  that climb taking precedence over its acceleration across; where even its
  greatest acceleration cannot, it brakes as it climbs, whatever stands there,
  thin or tall, a post or a span over the way. Where the ground
  still rises more than kStepUp from where the drone was, as against a wall,
  the drone stops at it rather than jumping up;
- the trees (Obstacles, vertical cylinders): the goal is moved out of them,
  over their tops if that is nearer, the drone is pushed away from those
  within kTreeMargin of where it is and will be over the next second, and up
  over them, and its camera never comes within kTreeCameraMargin of one; it
  keeps the point it looks at in sight of them as of the ground, climbing
  until the line to it passes kSightClearance over the top of each tree it
  crosses over the first kSightShare of the way.

- the moving bodies (set_bodies, boxes about their meshes): its camera is
  kept body_clearance out of each box, moved over its top or out to its
  side, the nearer (OutOfBox), and so is the goal; a goal in the body
  followed is held at its box.

The clearances above are the defaults; set_distances takes those of
Distances (ground_clearance for kClearance, kPassClearance and
kSightClearance in proportion; least_height for kFloor, the camera never
less than kCameraFloor over the ground; tree_clearance for kTreeMargin,
kTreeCameraMargin in proportion, and least_height for what counts as a tree,
kLeastHeight in proportion), so that a drone near the body flies near the
ground. Its camera also keeps out of the scenery lower than a tree that it
could come down to (get_obstacle_height).

The viewer looks from its camera (get_camera) and does not draw it.
Coordinates are the world's, z down.
*/
class Drone {
public:
  /*! the height z (down) of the ground at x, y; false where there is none */
  typedef std::function<bool(float x, float y, float& z)> GroundQuery;

  /*! \brief the trees and other upright things the drone keeps clear of:
   * vertical cylinders, found by a grid of kCell m squares */
  class Obstacles {
  public:
    /*! the bands of a profile (Build), from the top down */
    static constexpr int kProfileBands = 16;

    /*! the scenery of the scene, its placed instances standing at least
     * least_height high, as cylinders about their meshes' boxes; poses the
     * bodies' (those of the fixed bodies the scenery is placed on). With
     * profile, each also as wide as its mesh is at each height, in
     * kProfileBands bands from its top down: a tree as wide as its crown up
     * there and as its trunk under it */
    void Build(const Scene& scene, const std::vector<ksl_SE3f_t>& poses,
               float least_height = kLeastHeight, bool profile = false);
    bool empty() const {
      return cylinders_.empty();
    }
    /*! \brief calls visit(x, y, radius, top) for each cylinder at least
     * least high whose axis is within reach of x, y (top: the z of its top,
     * up being -z); radius the cylinder's, or, built with profile and
     * given lowest >= highest (z, down), the most it is wide from highest
     * down to lowest */
    void Visit(float x, float y, float reach,
               const std::function<void(float, float, float, float)>& visit,
               float least = 0.f, float highest = 0.f,
               float lowest = -1.f) const;

  private:
    struct Cylinder {
      float x, y, radius, top, height;
      /*! the radius in each band from the top down (Build with profile) */
      std::array<float, kProfileBands> profile;
      bool shaped = false;
    };
    static int64_t Key(int i, int j) {
      return (int64_t(i) << 32) ^ int64_t(uint32_t(j));
    }
    std::vector<Cylinder> cylinders_; /*!< sorted by cell */
    /*! the cell of each run of cylinders and its first; sorted by cell */
    std::vector<std::pair<int64_t, int>> cells_;
    float largest_ = 0.f; /*!< the largest radius */
  };

  /*! \brief what the model fixes in place, that the drone keeps clear of: the meshes of the fixed body (not the scenery placed on it,
   * nor terrains) as the top (least z) of what stands in each kGrid m
   * square, kMargin wider than they are, in tiles of kTile squares made
   * where there is something */
  class Structures {
  public:
    static constexpr float kGrid = 1.f;   /*!< m */
    static constexpr float kMargin = 1.f; /*!< m */
    static constexpr int kTile = 64;

    void Build(const Scene& scene, const std::vector<ksl_SE3f_t>& poses);
    bool empty() const {
      return tiles_.empty();
    }
    /*! \brief the top z of what stands at x, y; false if nothing */
    bool Top(float x, float y, float& z) const;

  private:
    static int64_t Key(int i, int j) {
      return (int64_t(i) << 32) ^ int64_t(uint32_t(j));
    }
    /*! kTile by kTile tops, i fastest, +infinity where nothing stands */
    std::unordered_map<int64_t, std::vector<float>> tiles_;
  };

  /*! \brief a box of a moving body, in its coordinates (min, max), at its
   * pose: the camera keeps body_clearance out of it (OutOfBox) */
  struct BodyBox {
    ksl_SE3f_t pose;
    ksl_vec3f_t min, max;
  };
  /*! \brief point moved out of box grown by clearance: over its top or out
   * to its side along the level line from the box's middle, the nearer, as
   * out of a tree, never under the body (z down in the body's coordinates);
   * false if it was not in it */
  static bool OutOfBox(const BodyBox& box, float clearance, ksl_vec3f_t& point);

  static constexpr float kNaturalFrequency = 1.2f; /*!< rad/s */
  static constexpr float kMaxAcceleration = 20.f;  /*!< m/s^2 */
  static constexpr float kMaxSpeed = 70.f;         /*!< m/s */
  static constexpr float kClearance = 3.f; /*!< m over the ground */
  static constexpr float kFloor = 1.2f;    /*!< m, the least over the ground */
  static constexpr float kLookAhead = 2.f; /*!< s */
  /*! s, how far ahead the drone looks along the way it is going for what
   * it must climb over (the ground and Structures), every
   * kPreviewSpacing m, at most kPreviewSamples points, kCorridor m to each
   * side */
  static constexpr float kPreview = 3.f;
  static constexpr float kPreviewSpacing = 0.75f; /*!< m */
  static constexpr int kPreviewSamples = 320;
  static constexpr float kCorridor = 1.f; /*!< m */
  /*! m, the least it passes over what it previews */
  static constexpr float kPassClearance = 2.f;
  /*! of kMaxAcceleration, the braking where it cannot climb in time */
  static constexpr float kBrakeShare = 0.6f;
  static constexpr float kSightClearance = 1.f; /*!< m */
  /*! the share of the line to the point looked at that is kept clear of
   * the ground, in kSightSamples points */
  static constexpr float kSightShare = 0.8f;
  static constexpr int kSightSamples = 8;
  static constexpr float kTreeMargin = 2.5f;    /*!< m */
  /*! m, the least the camera keeps from a tree's cylinder, to its side or
   * over its top: nearer, the leaves would fill the view */
  static constexpr float kTreeCameraMargin = 1.f;
  /*! m, the camera's least distance from the box of a moving body */
  static constexpr float kBodyClearance = 0.3f;
  /*! m, the least the camera comes over the ground, below the drone on its
   * gimbal however low the drone is asked to fly */
  static constexpr float kCameraFloor = 0.05f;
  static constexpr float kLeastHeight = 1.5f;   /*!< m, of an obstacle */
  static constexpr float kCell = 10.f;          /*!< m */
  static constexpr float kStep = 1.f / 120.f;   /*!< s, of the integration */
  /*! m, the rise of the ground from one step to the next taken as a wall */
  static constexpr float kStepUp = 1.f;
  /*! m below the drone's middle, the camera on its gimbal */
  static constexpr float kGimbal = 0.09f;

  /*! m, the distances out to each side of the frame followed at which the
   * ground is compared (DownhillSide) */
  static constexpr float kSideReach[3] = {8.f, 16.f, 24.f};
  /*! m, how much lower the ground on the other side must be for the drone to
   * cross to it, and s, the least time it stays on a side */
  static constexpr float kSideDrop = 2.f;
  static constexpr float kSideDwell = 4.f;
  /*! s, the longest the playback may move on between two frames (a stall)
   * for the drone to fly the time; a longer jump (the playback sought) puts
   * it where it is asked to be */
  static constexpr float kLongestFlight = 5.f;
  /*! s, the time constant with which the frame the drone flies in turns
   * after the body's heading, and rad/s, the fastest it turns: on a
   * hairpin the place asked for, behind the body, then swings around it no
   * faster than the drone flies */
  static constexpr float kHeadingLag = 1.f;
  /*! m, how far the body moves between the samples of the direction of its
   * motion, which sets the frame the drone flies in: behind is where the
   * body has come from */
  static constexpr float kMotionStep = 1.f;
  static constexpr float kTurnRate = 0.8f;
  static constexpr float kSwingSpeed = 30.f; /*!< m/s */

  /*! how far ahead of the body the drone looks (LookAhead): kLead times
   * how far behind it the drone is */
  static constexpr float kLead = 0.6f;
  /*! rad, the most the drone starts above the body's level (Start) */
  static constexpr float kStartElevation = 0.44f;

  /*! how the drone keeps its distance from the body (DroneDistances) */
  typedef DroneDistances Distances;


  /*! \brief where the drone starts, from where the camera is (eye, in the
   * frame followed, the body at target): on the camera's bearing from the
   * body, no nearer than distances.nearest nor farther than
   * distances.farthest, and
   * no more than kStartElevation above the body, so that a camera placed
   * high over the body still starts the drone where it sees the road ahead */
  static ksl_vec3f_t Start(const ksl_vec3f_t& eye, const ksl_vec3f_t& target,
                           const Distances& distances = Distances());

  /*! \brief the point the drone looks at, from eye, in the frame followed,
   * to show the road ahead with the body (at target): ahead of it by kLead
   * times how far behind it eye is (lead times as far, given lead >= 0), so
   * that the body stands in the lower part of the view and what is coming
   * up above it */
  static ksl_vec3f_t LookAhead(const ksl_vec3f_t& eye,
                               const ksl_vec3f_t& target, float lead = -1.f);

  /*! \brief the heading (rad) of the frame the drone flies in, after time
   * (s) from heading, turned toward the body's, wanted: a first order lag
   * of kHeadingLag, the shorter way around, no faster than kTurnRate, nor
   * than swings the place asked for, reach (m) from the body, around it at
   * kSwingSpeed: far from the body, the place asked for would otherwise
   * swing around it faster than the drone can fly */
  static float TurnHeading(float heading, float wanted, float time,
                           float reach);

  /*! \brief how much lower (m) the ground is on the +y side of the frame
   * followed than on its -y side, out to kSideReach along its level y axis,
   * and beside where it is 10 m ahead and behind: positive where the +y side
   * faces down the mountain. The drone keeps to that side
   * (Viewport::FollowMode::kDrone) so that the hill does not stand between
   * it and the body. */
  static float DownhillSide(const ksl_SE3f_t& frame, const GroundQuery& ground);

  /*! s, the period of the slow wave that bobs the drone up and down
   * (Wander), and how far, kBobHeight times its distance. The pull back and
   * the bob are in proportion to the distance, so that zooming (the
   * distance asked for) does not turn the view up or down. */
  static constexpr float kBobPeriod = 17.f;
  static constexpr float kBobHeight = 0.045f;
  /*! s, how long the drone takes to fly in from the establishing shot
   * (Distances::establishing_shot) */
  static constexpr float kEstablishingEase = 10.f;

  /*! \brief the place eye asked for, looking at target, moved as a camera
   * operator would over the time of the run: up and down a little, and now
   * and then pulled back and up, to show more of the road ahead and behind.
   * Two slow waves of incommensurate periods (distances.pull_periods) make
   * the pull, out to distances.pull_back times the distance,
   * so that it comes at uneven times and lasts a few seconds to some tens of
   * seconds; a third (kBobPeriod) the bob. With
   * distances.establishing_shot given, the pull is made once instead: all
   * the way from the start of the run to that time, then eased off over
   * kEstablishingEase. The same time gives the same place, so that
   * playback and rendering repeat it. z down. */
  static ksl_vec3f_t Wander(const ksl_vec3f_t& eye, const ksl_vec3f_t& target,
                            double time,
                            const Distances& distances = Distances());

  /*! \brief how near the ground, the trees and the bodies it flies
   * (Distances' clearances; the defaults those of the constants) */
  void set_distances(const Distances& distances);
  const Distances& get_distances() const {
    return distances_;
  }
  /*! \brief the least height of the scenery that its camera could reach,
   * flying as low as it may: Obstacles::Build of what it keeps clear of */
  float get_obstacle_height() const;
  /*! \brief the boxes of the moving bodies at their poses now */
  void set_bodies(std::vector<BodyBox> bodies) {
    bodies_ = std::move(bodies);
  }

  /*! \brief place the drone at position, at rest or moving at velocity */
  void Reset(const ksl_vec3f_t& position,
             const ksl_vec3f_t& velocity = ksl_vec3f(0.f, 0.f, 0.f));
  /*! \brief the goal moved clear of the ground and the trees */
  ksl_vec3f_t Clear(const ksl_vec3f_t& goal, const GroundQuery& ground,
                    const Obstacles& obstacles) const;
  /*! \brief fly for time (s) toward goal, which moves at goal_velocity and
   * speeds up at goal_acceleration (both at the end of the time), looking
   * at look_at */
  void Fly(float time, const ksl_vec3f_t& goal,
           const ksl_vec3f_t& goal_velocity,
           const ksl_vec3f_t& goal_acceleration, const ksl_vec3f_t& look_at,
           const GroundQuery& ground, const Obstacles& obstacles);

  const ksl_vec3f_t& get_position() const {
    return position_;
  }
  const ksl_vec3f_t& get_velocity() const {
    return velocity_;
  }
  /*! the camera on its gimbal under the drone */
  ksl_vec3f_t get_camera() const {
    return ksl_vec3f(position_.x, position_.y, position_.z + kGimbal);
  }

private:
  /*! rad/s, the fastest turn of the goal that Predict carries on */
  static constexpr float kMaxTurnRate = 1.5f;

  /*! where the drone will be t seconds on: the goal carried on at
   * its speed, turning at the rate its acceleration across its velocity
   * turns it (at most kMaxTurnRate), rising or falling as it does now,
   * with the drone's miss of the goal now
   * closing as the critically damped spring closes it. The way a drone
   * close behind a body around a hairpin flies, where a straight line along
   * its velocity runs into the hillside inside the bend */
  ksl_vec3f_t Predict(float t, const ksl_vec3f_t& goal,
                      const ksl_vec3f_t& goal_velocity,
                      const ksl_vec3f_t& goal_acceleration) const;

  /*! the acceleration toward goal from the state, avoiding what is in the
   * way */
  ksl_vec3f_t Command(const ksl_vec3f_t& goal,
                      const ksl_vec3f_t& goal_velocity,
                      const ksl_vec3f_t& goal_acceleration,
                      const ksl_vec3f_t& look_at, const GroundQuery& ground,
                      const Obstacles& obstacles) const;

  /*! point moved out of the bodies' boxes (OutOfBox), true if it was in
   * one */
  bool OutOfBodies(ksl_vec3f_t& point) const;

  ksl_vec3f_t position_ = ksl_vec3f(0.f, 0.f, 0.f);
  ksl_vec3f_t velocity_ = ksl_vec3f(0.f, 0.f, 0.f);
  /*! the point looked at in the last Fly, and its velocity from one Fly to
   * the next, smoothed over kLookAtLag (least_distance keeps the drone's
   * speed toward the point relative to it) */
  static constexpr float kLookAtLag = 0.3f; /*!< s */
  ksl_vec3f_t look_at_ = ksl_vec3f(0.f, 0.f, 0.f);
  ksl_vec3f_t look_at_velocity_ = ksl_vec3f(0.f, 0.f, 0.f);
  bool look_at_set_ = false;
  Distances distances_;
  /*! from distances_ (set_distances): over the ground, the least over it
   * (no less than the camera's kCameraFloor), on the way ahead, of the line
   * of sight; from the trees, its camera from them, and the least height of
   * a tree */
  float clearance_ = kClearance;
  float floor_ = kFloor;
  float pass_clearance_ = kPassClearance;
  float sight_clearance_ = kSightClearance;
  float tree_margin_ = kTreeMargin;
  float tree_camera_margin_ = kTreeCameraMargin;
  float tree_height_ = kLeastHeight;
  std::vector<BodyBox> bodies_;
};

/*! \brief the free surface of a liquid at the time shown, for the drone
 * to fly over: on a grid of cells of kLiquidSurfaceCell, the top of a
 * particle (its centre less its radius) in each cell that only
 * kLiquidSurfaceParticles - 1 others are higher than; a cell holding fewer
 * particles has no surface. Drops of spray flying over the water do not
 * count as its surface */
struct LiquidSurface {
  int particles = -1;       /*!< in Scene::particles */
  float x0 = 0.f, y0 = 0.f; /*!< the corner of the grid */
  int nx = 0, ny = 0;
  std::vector<float> z;   /*!< nx * ny, x fastest */
  std::vector<int> count; /*!< particles in each cell */
};

/*! the cells (m) of a LiquidSurface */
constexpr float kLiquidSurfaceCell = 0.5f;
/*! the particles a cell of a LiquidSurface holds for its top to count */
constexpr int kLiquidSurfaceParticles = 4;

/*! \brief builds the free surface of the particles of a liquid at centers
 * (x, y, z, 0 each, as ParticleUpdate::centers) of radius, of those in
 * domain (x0, x1, y0, y1 and the deepest z, as SceneParticles::domain)
 * where it is not null */
void BuildLiquidSurface(const std::vector<float>& centers, float radius,
                        const float* domain, LiquidSurface& out);

/*! \brief the free surface z (down) of surface at x, y; false where it has
 * none (outside its grid, or a cell of fewer than kLiquidSurfaceParticles)
 */
bool LiquidSurfaceZ(const LiquidSurface& surface, float x, float y, float& z);

} // namespace gui
} // namespace shift

#endif // SHIFT_GUI_DRONE_H_
