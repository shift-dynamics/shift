#include "gtest/gtest.h"

#include <algorithm>
#include <cmath>

#include "ksl/vec3.h"
#include "shift/core/follow_camera.h"
#include "shift/gui/camera.h"
#include "shift/gui/drone.h"

/* flat ground at z = 0 with a ridge 15 m high across x from 30 to 40 m */
static bool Ridge(float x, float, float& z) {
  z = (x > 30.f && x < 40.f) ? -15.f : 0.f;
  return true;
}

static bool Flat(float, float, float& z) {
  z = 0.f;
  return true;
}

/* the drone flies over a ridge between it and its goal, never nearer the
ground than Drone::kFloor, and reaches the goal beyond */
TEST(Drone, ClimbsOverARidge) {
  shift::gui::Drone drone;
  shift::gui::Drone::Obstacles none;
  drone.Reset(ksl_vec3f(0.f, 0.f, -3.f));
  const ksl_vec3f_t goal = ksl_vec3f(70.f, 0.f, -3.f);
  const ksl_vec3f_t still = ksl_vec3f(0.f, 0.f, 0.f);
  const ksl_vec3f_t look_at = ksl_vec3f(80.f, 0.f, 0.f);
  float least = 1e30f;
  for(int k = 0; k < 600; k++) {
    drone.Fly(0.05f, goal, still, still, look_at, Ridge, none);
    const ksl_vec3f_t& p = drone.get_position();
    float z;
    Ridge(p.x, p.y, z);
    least = std::min(least, z - p.z);
  }
  EXPECT_GE(least, shift::gui::Drone::kFloor - 1e-3f);
  ksl_vec3f_t error;
  ksl_subtract_vvf(&drone.get_position(), &goal, &error);
  EXPECT_LT(ksl_vec3f_l2norm(&error), 0.5f);
}

/* a tree 10 m high, 4 m across, between the drone and its goal: the drone
goes around or over it, never into it, and a goal in it is moved out */
TEST(Drone, KeepsClearOfATree) {
  shift::gui::Scene scene;
  shift::gui::SceneMesh tree;
  tree.bounds_min = ksl_vec3f(-2.f, -2.f, -10.f);
  tree.bounds_max = ksl_vec3f(2.f, 2.f, 0.f);
  scene.meshes.push_back(tree);
  shift::gui::SceneInstance instance;
  instance.mesh_index = 0;
  instance.body_index = 0;
  instance.placement.t = ksl_vec3f(20.f, 0.f, 0.f);
  scene.instances.push_back(instance);
  shift::gui::Drone::Obstacles trees;
  trees.Build(scene, {shift::gui::Identity()});
  ASSERT_FALSE(trees.empty());

  const ksl_vec3f_t inside = ksl_vec3f(20.f, 0.5f, -3.f);
  const ksl_vec3f_t cleared = shift::gui::Drone().Clear(inside, Flat, trees);
  const bool over = cleared.z <= -10.f + 1e-3f;
  const bool beside = std::hypot(cleared.x - 20.f, cleared.y) >= 2.f;
  EXPECT_TRUE(over || beside);

  shift::gui::Drone drone;
  drone.Reset(ksl_vec3f(0.f, 0.2f, -3.f));
  const ksl_vec3f_t goal = ksl_vec3f(40.f, 0.2f, -3.f);
  const ksl_vec3f_t still = ksl_vec3f(0.f, 0.f, 0.f);
  const float margin = shift::gui::Drone::kTreeCameraMargin;
  for(int k = 0; k < 400; k++) {
    drone.Fly(0.05f, goal, still, still, goal, Flat, trees);
    const ksl_vec3f_t c = drone.get_camera();
    // the camera kept kTreeCameraMargin from the tree, beside or over it
    const bool in = std::hypot(c.x - 20.f, c.y) < 2.f + margin - 1e-3f &&
                    c.z > -10.f - margin + 1e-3f;
    ASSERT_FALSE(in) << "near the tree at " << c.x << ", " << c.y << ", "
                     << c.z;
  }
  ksl_vec3f_t error;
  ksl_subtract_vvf(&drone.get_position(), &goal, &error);
  EXPECT_LT(ksl_vec3f_l2norm(&error), 0.5f);
}

/* the drone's camera at its eye, looking at the point, level */
TEST(Drone, CameraLooksFromTheDrone) {
  shift::gui::Camera camera;
  camera.set_direction(0.4f, 0.3f);
  const ksl_vec3f_t eye = ksl_vec3f(5.f, -3.f, -8.f);
  const ksl_vec3f_t look_at = ksl_vec3f(20.f, 4.f, 0.f);
  camera.set_follow_looking(eye, look_at);
  const ksl_vec3f_t position = camera.get_position();
  ksl_vec3f_t error;
  ksl_subtract_vvf(&position, &eye, &error);
  EXPECT_LT(ksl_vec3f_l2norm(&error), 1e-4f);
  ksl_vec3f_t toward;
  ksl_subtract_vvf(&look_at, &eye, &toward);
  ksl_vec3f_normalize(&toward);
  const ksl_vec3f_t forward = camera.get_forward();
  EXPECT_GT(ksl_dot_vvf(&forward, &toward), 1.f - 1e-5f);
  EXPECT_NEAR(camera.get_right().z, 0.f, 1e-5f);
  EXPECT_LT(camera.get_up().z, 0.f); // up is -z
}

/* a building 8 m high, 10 m square, on the fixed body between the drone and
its goal: the grid of what is built stands there, and the drone, flying on
the ground and the grid as the viewer gives them, climbs over the building,
never within Drone::kFloor of its roof */
TEST(Drone, ClimbsOverABuilding) {
  shift::gui::Scene scene;
  shift::gui::SceneMesh box;
  const float x0 = 20.f, x1 = 30.f, y0 = -5.f, y1 = 5.f, top = -8.f;
  const float corners[8][3] = {{x0, y0, 0.f}, {x1, y0, 0.f}, {x1, y1, 0.f},
                               {x0, y1, 0.f}, {x0, y0, top}, {x1, y0, top},
                               {x1, y1, top}, {x0, y1, top}};
  for(const auto& c : corners) {
    shift::gui::Vertex v = {};
    v.position[0] = c[0];
    v.position[1] = c[1];
    v.position[2] = c[2];
    box.vertices.push_back(v);
  }
  // the four walls and the roof
  box.indices = {0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6,
                 3, 0, 4, 3, 4, 7, 4, 5, 6, 4, 6, 7};
  scene.meshes.push_back(box);
  shift::gui::SceneInstance instance;
  instance.mesh_index = 0;
  instance.body_index = 0;
  scene.instances.push_back(instance);
  shift::gui::Drone::Structures built;
  built.Build(scene, {shift::gui::Identity()});
  float z = 0.f;
  ASSERT_TRUE(built.Top(25.f, 0.f, z));
  EXPECT_FLOAT_EQ(z, top);
  ASSERT_TRUE(built.Top(x0 - 0.5f, 0.f, z)); // within the margin
  EXPECT_FALSE(built.Top(x0 - 3.f, 0.f, z));

  const shift::gui::Drone::GroundQuery ground = [&](float x, float y,
                                                    float& g) {
    g = 0.f;
    float t;
    if(built.Top(x, y, t)) {
      g = std::min(g, t);
    }
    return true;
  };
  shift::gui::Drone drone;
  shift::gui::Drone::Obstacles none;
  drone.Reset(ksl_vec3f(0.f, 0.f, -3.f));
  const ksl_vec3f_t goal = ksl_vec3f(50.f, 0.f, -3.f);
  const ksl_vec3f_t still = ksl_vec3f(0.f, 0.f, 0.f);
  for(int k = 0; k < 600; k++) {
    drone.Fly(0.05f, goal, still, still, ksl_vec3f(60.f, 0.f, 0.f), ground, none);
    const ksl_vec3f_t& p = drone.get_position();
    const bool in = p.x > x0 && p.x < x1 && std::fabs(p.y) < 5.f &&
                    p.z > top - shift::gui::Drone::kFloor + 1e-3f;
    ASSERT_FALSE(in) << "in the building at " << p.x << ", " << p.y << ", "
                     << p.z;
  }
  ksl_vec3f_t error;
  ksl_subtract_vvf(&drone.get_position(), &goal, &error);
  EXPECT_LT(ksl_vec3f_l2norm(&error), 0.5f);
}

/* ground falling away toward +y, then toward -y: the +y, then the -y side,
faces down the mountain */
TEST(Drone, FindsTheDownhillSide) {
  ksl_SE3f_t frame = shift::gui::Identity();
  frame.t = ksl_vec3f(5.f, 3.f, 0.f);
  const shift::gui::Drone::GroundQuery toward_y = [](float, float y,
                                                     float& z) {
    z = 0.3f * y;
    return true;
  };
  EXPECT_GT(shift::gui::Drone::DownhillSide(frame, toward_y),
            shift::gui::Drone::kSideDrop);
  // turned half round: its +y is the world's -y, up the hill
  frame.R.at[0][0] = -1.f;
  frame.R.at[1][1] = -1.f;
  EXPECT_LT(shift::gui::Drone::DownhillSide(frame, toward_y),
            -shift::gui::Drone::kSideDrop);
  EXPECT_NEAR(shift::gui::Drone::DownhillSide(frame, Flat), 0.f, 1e-6f);
}

/* over a run the drone rises and sinks, and now and then pulls back and up,
the same at the same time */
/* the frame the drone flies in turns after the body's heading slowly, the
shorter way around (across +-pi), and settles on it */
TEST(Drone, TurnsSlowlyAfterTheHeading) {
  const float pi = float(M_PI);
  // a hairpin: the heading turned half around at once
  float heading = 0.f;
  heading = shift::gui::Drone::TurnHeading(heading, pi - 0.1f, 0.1f, 10.f);
  EXPECT_NEAR(heading, shift::gui::Drone::kTurnRate * 0.1f, 1e-5f);
  // far from the body, no faster than swings the place asked for around it
  // at kSwingSpeed
  heading = shift::gui::Drone::TurnHeading(0.f, pi - 0.1f, 0.1f, 150.f);
  EXPECT_NEAR(heading, shift::gui::Drone::kSwingSpeed / 150.f * 0.1f, 1e-5f);
  // across +-pi: from 3 rad to -3 rad is 0.28 rad on, not 6 back
  heading = shift::gui::Drone::TurnHeading(3.f, -3.f, 0.1f, 10.f);
  EXPECT_GT(heading > 0.f ? heading : heading + 2.f * pi, 3.f);
  // settled after a while
  heading = 0.f;
  for(int k = 0; k < 600; k++) {
    heading = shift::gui::Drone::TurnHeading(heading, 2.f, 1.f / 30.f, 10.f);
  }
  EXPECT_NEAR(heading, 2.f, 1e-3f);
}

/* behind the body, the drone looks ahead of it by more the farther behind
it is, the body staying in view; by the lead given, where it is given */
TEST(Drone, LooksAheadOfTheBody) {
  const ksl_vec3f_t right = ksl_vec3f(-34.f, 13.f, -17.f);
  const ksl_vec3f_t target = ksl_vec3f(0.f, 0.f, -1.f);
  const ksl_vec3f_t ahead = shift::gui::Drone::LookAhead(right, target);
  EXPECT_NEAR(ahead.x, -shift::gui::Drone::kLead * right.x, 1e-4f);
  EXPECT_EQ(ahead.y, target.y);
  // the body in the lower half of the view, within its 22.5 deg half
  // height: below the line of sight, by less than 20 deg
  ksl_vec3f_t to_ahead, to_body;
  ksl_subtract_vvf(&ahead, &right, &to_ahead);
  ksl_subtract_vvf(&target, &right, &to_body);
  const float angle = std::acos(ksl_dot_vvf(&to_ahead, &to_body) /
                                (ksl_vec3f_l2norm(&to_ahead) *
                                 ksl_vec3f_l2norm(&to_body)));
  EXPECT_GT(angle, 0.1f);
  EXPECT_LT(angle, 20.f * float(M_PI) / 180.f);
  // in front of the body, the drone looks at it
  const ksl_vec3f_t front = ksl_vec3f(30.f, 0.f, -10.f);
  EXPECT_EQ(shift::gui::Drone::LookAhead(front, target).x, target.x);
  // a lead given: that many times as far ahead; 0, at the body
  EXPECT_NEAR(shift::gui::Drone::LookAhead(right, target, 0.25f).x,
              -0.25f * right.x, 1e-4f);
  EXPECT_EQ(shift::gui::Drone::LookAhead(right, target, 0.f).x, target.x);
  EXPECT_EQ(shift::gui::Drone::LookAhead(right, target, -1.f).x, ahead.x);
}

TEST(Drone, WandersAndPullsBack) {
  const ksl_vec3f_t target = ksl_vec3f(0.f, 0.f, -1.f);
  const ksl_vec3f_t eye = ksl_vec3f(-8.f, 0.f, -4.f);
  float nearest = 1e30f, farthest = 0.f, low = -1e30f, high = 1e30f;
  for(int k = 0; k <= 3000; k++) {
    const ksl_vec3f_t p =
      shift::gui::Drone::Wander(eye, target, 0.1 * double(k));
    ksl_vec3f_t away;
    ksl_subtract_vvf(&p, &target, &away);
    away.z = 0.f;
    nearest = std::min(nearest, ksl_vec3f_l2norm(&away));
    farthest = std::max(farthest, ksl_vec3f_l2norm(&away));
    low = std::max(low, p.z);
    high = std::min(high, p.z);
  }
  EXPECT_NEAR(nearest, 8.f, 1e-3f);    // where asked, between pulls
  EXPECT_GT(farthest, 8.f * 2.f);      // pulled back
  EXPECT_GT(low - high, 0.2f * 8.6f);  // and up, for its distance
  // the same, in proportion, from twice as far: zooming does not tilt
  const ksl_vec3f_t far_eye = ksl_vec3f(-16.f, 0.f, -7.f);
  for(const double time : {3.0, 12.3, 40.0}) {
    const ksl_vec3f_t n = shift::gui::Drone::Wander(eye, target, time);
    const ksl_vec3f_t f = shift::gui::Drone::Wander(far_eye, target, time);
    EXPECT_NEAR(f.x - target.x, 2.f * (n.x - target.x), 1e-3f);
    EXPECT_NEAR(f.z - target.z, 2.f * (n.z - target.z), 1e-3f);
  }
  const ksl_vec3f_t a = shift::gui::Drone::Wander(eye, target, 12.3);
  const ksl_vec3f_t b = shift::gui::Drone::Wander(eye, target, 12.3);
  EXPECT_EQ(a.x, b.x);
  EXPECT_EQ(a.z, b.z);
}

/* with establishing_shot, the drone pulls back once: all the way from the
start to that time, flying in over Drone::kEstablishingEase, nearer each
moment, and from then on where asked, with the bob only: the periodic pulls
are not made */
TEST(Drone, PullsBackOnceForTheEstablishingShot) {
  const ksl_vec3f_t target = ksl_vec3f(0.f, 0.f, -1.f);
  const ksl_vec3f_t eye = ksl_vec3f(-4.f, 0.f, -2.f);
  shift::gui::Drone::Distances once;
  once.pull_back = 6.f;
  once.pull_rise = 2.f;
  once.establishing_shot = 3.f;
  shift::gui::Drone::Distances none;
  none.pull_back = 1.f;
  none.pull_rise = 0.f;
  const float distance = std::sqrt(4.f * 4.f + 1.f);
  auto level = [&](const ksl_vec3f_t& p) {
    return std::hypot(p.x - target.x, p.y - target.y);
  };
  for(const double time : {0.0, 1.5, 3.0}) {
    const ksl_vec3f_t p = shift::gui::Drone::Wander(eye, target, time, once);
    const ksl_vec3f_t q = shift::gui::Drone::Wander(eye, target, time, none);
    EXPECT_NEAR(level(p), 6.f * 4.f, 1e-3f) << time;
    // out 6 times as far along the line to the target (1 m up), and up
    EXPECT_NEAR(p.z - q.z, -(6.f - 1.f) * 1.f - 2.f * distance, 1e-3f) << time;
  }
  float last = 1e30f;
  const double ease = double(shift::gui::Drone::kEstablishingEase);
  for(int k = 1; k < 40; k++) {
    const ksl_vec3f_t p =
      shift::gui::Drone::Wander(eye, target, 3.0 + ease * k / 40.0, once);
    EXPECT_LT(level(p), last) << k;
    last = level(p);
  }
  for(int k = 0; k <= 400; k++) {
    const double time = 3.0 + ease + 0.5 * double(k);
    const ksl_vec3f_t p = shift::gui::Drone::Wander(eye, target, time, once);
    const ksl_vec3f_t q = shift::gui::Drone::Wander(eye, target, time, none);
    ASSERT_EQ(p.x, q.x) << time;
    ASSERT_EQ(p.y, q.y) << time;
    ASSERT_EQ(p.z, q.z) << time;
  }
}

/* a box mesh from x0, y0, z0 to x1, y1, z1 (z down: z1 its top) */
static shift::gui::SceneMesh Box(float x0, float y0, float z0, float x1,
                                 float y1, float z1) {
  shift::gui::SceneMesh box;
  const float corners[8][3] = {{x0, y0, z0}, {x1, y0, z0}, {x1, y1, z0},
                               {x0, y1, z0}, {x0, y0, z1}, {x1, y0, z1},
                               {x1, y1, z1}, {x0, y1, z1}};
  for(const auto& c : corners) {
    shift::gui::Vertex v = {};
    v.position[0] = c[0];
    v.position[1] = c[1];
    v.position[2] = c[2];
    box.vertices.push_back(v);
  }
  box.indices = {0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6,
                 3, 0, 4, 3, 4, 7, 4, 5, 6, 4, 6, 7};
  return box;
}

/* following a target at 25 m/s 3 m over flat ground, the drone meets a post
2.5 m high and a few centimetres thick in its way, at places across the
spacing of its look ahead, then a beam across its way 5.5 m high on a post: it climbs
over each before it reaches it, without stopping at either, and stays
behind its goal no further than it was */
TEST(Drone, ClimbsOverThinObstaclesAheadWithoutStopping) {
  /* the post at places across the spacing of the drone's look ahead */
  for(float shift = 0.f; shift < 7.f; shift += 0.7f) {
  /* to the side, where the drone flies */
  const float side = 6.f;
  shift::gui::Scene scene;
  const float sx = 150.f + shift;
  scene.meshes.push_back(Box(sx, side - 0.4f, 0.f, sx + 0.08f, side + 0.4f,
                             -2.5f));
  scene.meshes.push_back(Box(300.f, -8.f, -5.f, 300.3f, 8.f, -5.5f));
  scene.meshes.push_back(Box(300.f, -8.5f, 0.f, 300.3f, -8.f, -5.5f));
  for(int m = 0; m < 3; m++) {
    shift::gui::SceneInstance instance;
    instance.mesh_index = m;
    instance.body_index = 0;
    scene.instances.push_back(instance);
  }
  shift::gui::Drone::Structures built;
  built.Build(scene, {shift::gui::Identity()});
  const shift::gui::Drone::GroundQuery ground = [&](float x, float y,
                                                    float& g) {
    g = 0.f;
    float t;
    if(built.Top(x, y, t)) {
      g = std::min(g, t);
    }
    return true;
  };
  shift::gui::Drone drone;
  shift::gui::Drone::Obstacles none;
  const float speed = 25.f, lead = 20.f;
  drone.Reset(ksl_vec3f(0.f, side, -3.f));
  const ksl_vec3f_t velocity = ksl_vec3f(speed, 0.f, 0.f);
  float slowest = 1e9f;
  const float dt = 1.f / 30.f;
  for(int k = 0; k < 30 * 16; k++) {
    const float t = float(k + 1) * dt;
    const ksl_vec3f_t goal = ksl_vec3f(speed * t - lead, side, -3.f);
    const ksl_vec3f_t target = ksl_vec3f(speed * t, 0.f, 0.f);
    const ksl_vec3f_t before = drone.get_position();
    drone.Fly(dt, goal, velocity, ksl_vec3f(0.f, 0.f, 0.f), target, ground,
              none);
    const ksl_vec3f_t& p = drone.get_position();
    ASSERT_FALSE(p.x > sx - 1.f && p.x < sx + 1.f &&
                 std::fabs(p.y - side) < 1.f && p.z > -2.5f)
      << "into the post at " << p.x << ", " << p.y << ", " << p.z;
    ASSERT_FALSE(p.x > 299.f && p.x < 301.5f && std::fabs(p.y) < 8.5f &&
                 p.z > -5.5f)
      << "into the beam at " << p.x << ", " << p.y << ", " << p.z;
    if(t > 2.f) {
      slowest = std::min(slowest, (p.x - before.x) / dt);
    }
  }
  EXPECT_GT(slowest, 0.8f * speed) << "post at " << sx;
  EXPECT_GT(drone.get_position().x, speed * 16.f - lead - 3.f)
    << "post at " << sx;
  }
}

/* the target at rest just past a post, the drone waiting 3 m over the
ground behind it: as the target sets off at 4 m/s^2, the drone rises over
the post before it reaches it, never stopped at it
(no fall of its speed faster than it can brake, kMaxAcceleration) */
TEST(Drone, ClimbsOverAPostAsItsTargetSetsOff) {
  for(const float post_x : {6.f, 10.f, 14.f}) {
    const float side = 6.f;
    shift::gui::Scene scene;
    scene.meshes.push_back(Box(post_x, side - 0.4f, 0.f, post_x + 0.08f,
                               side + 0.4f, -2.5f));
    shift::gui::SceneInstance instance;
    instance.mesh_index = 0;
    instance.body_index = 0;
    scene.instances.push_back(instance);
    shift::gui::Drone::Structures built;
    built.Build(scene, {shift::gui::Identity()});
    const shift::gui::Drone::GroundQuery ground = [&](float x, float y,
                                                      float& g) {
      g = 0.f;
      float t;
      if(built.Top(x, y, t)) {
        g = std::min(g, t);
      }
      return true;
    };
    shift::gui::Drone drone;
    shift::gui::Drone::Obstacles none;
    const float lead = 12.f, start_x = post_x + 1.f, accel = 4.f;
    drone.Reset(ksl_vec3f(start_x - lead, side, -3.f));
    const float dt = 1.f / 30.f;
    float previous = 0.f;
    for(int k = 0; k < 30 * 8; k++) {
      const float t = float(k + 1) * dt;
      const float x = start_x + 0.5f * accel * t * t;
      const ksl_vec3f_t goal = ksl_vec3f(x - lead, side, -3.f);
      const ksl_vec3f_t velocity = ksl_vec3f(accel * t, 0.f, 0.f);
      const ksl_vec3f_t target = ksl_vec3f(x, 0.f, 0.f);
      drone.Fly(dt, goal, velocity, ksl_vec3f(0.f, 0.f, 0.f), target, ground,
              none);
      const ksl_vec3f_t& p = drone.get_position();
      ASSERT_FALSE(p.x > post_x - 1.f && p.x < post_x + 1.f &&
                   std::fabs(p.y - side) < 1.f && p.z > -2.5f)
        << "into the post at " << p.x << ", " << p.y << ", " << p.z;
      const ksl_vec3f_t& v = drone.get_velocity();
      const float speed = std::hypot(v.x, v.y);
      ASSERT_GT(speed, previous - 1.1f * shift::gui::Drone::kMaxAcceleration *
                                    dt)
        << "stopped at " << p.x << ", " << p.y << ", " << p.z
        << " (post at " << post_x << ")";
      previous = speed;
    }
  }
}

/* a thin span across the way 6 to 12 m up, met at 20 to 40 m/s: the drone
previews it and climbs over in time, never stopped at one (no fall
of its speed faster than it can brake) and never through one */
TEST(Drone, ClimbsOverHighSpansAtSpeed) {
  for(const float height : {6.f, 12.f}) {
    for(const float speed : {20.f, 40.f}) {
      shift::gui::Scene scene;
      scene.meshes.push_back(Box(200.f, -20.f, -height + 0.05f, 200.05f,
                                 20.f, -height));
      shift::gui::SceneInstance instance;
      instance.mesh_index = 0;
      instance.body_index = 0;
      scene.instances.push_back(instance);
      shift::gui::Drone::Structures built;
      built.Build(scene, {shift::gui::Identity()});
      const shift::gui::Drone::GroundQuery ground = [&](float x, float y,
                                                        float& g) {
        g = 0.f;
        float t;
        if(built.Top(x, y, t)) {
          g = std::min(g, t);
        }
        return true;
      };
      shift::gui::Drone drone;
      shift::gui::Drone::Obstacles none;
      drone.Reset(ksl_vec3f(0.f, 6.f, -3.f));
      const float dt = 1.f / 30.f;
      float previous = 0.f;
      for(int k = 0; k < 30 * 12; k++) {
        const float t = float(k + 1) * dt;
        const ksl_vec3f_t goal = ksl_vec3f(speed * t - 15.f, 6.f, -3.f);
        drone.Fly(dt, goal, ksl_vec3f(speed, 0.f, 0.f), ksl_vec3f(0.f, 0.f, 0.f),
                  ksl_vec3f(speed * t, 0.f, 0.f), ground, none);
        const ksl_vec3f_t& p = drone.get_position();
        ASSERT_FALSE(p.x > 199.f && p.x < 201.f && p.z > -height)
          << "through the span at " << p.x << ", " << p.z;
        const ksl_vec3f_t& v = drone.get_velocity();
        const float horizontal = std::hypot(v.x, v.y);
        ASSERT_GT(horizontal,
                  previous - 1.1f * shift::gui::Drone::kMaxAcceleration * dt)
          << "stopped at " << p.x << ", " << p.z << " (span " << height
          << " m up, " << speed << " m/s)";
        previous = horizontal;
      }
      EXPECT_GT(drone.get_position().x, 200.f);
    }
  }
}

TEST(Drone, StartsWithinItsDistancesAndElevation) {
  const ksl_vec3f_t target = ksl_vec3f(0.f, 0.f, -1.f);
  // right over the body and far: behind it, at the most elevation and the
  // farthest distance
  const ksl_vec3f_t over =
    shift::gui::Drone::Start(ksl_vec3f(-2.f, 0.f, -400.f), target);
  ksl_vec3f_t from;
  ksl_subtract_vvf(&over, &target, &from);
  EXPECT_NEAR(ksl_vec3f_l2norm(&from), shift::gui::Drone::Distances().farthest,
              1e-3f);
  EXPECT_NEAR(std::atan2(-from.z, std::hypot(from.x, from.y)),
              shift::gui::Drone::kStartElevation, 1e-4f);
  EXPECT_LT(from.x, 0.f);
  EXPECT_NEAR(from.y, 0.f, 1e-4f);
  // low and near, to the right: on its bearing, no nearer than the nearest
  const ksl_vec3f_t near =
    shift::gui::Drone::Start(ksl_vec3f(-3.f, 4.f, -1.f), target);
  ksl_subtract_vvf(&near, &target, &from);
  EXPECT_NEAR(ksl_vec3f_l2norm(&from), shift::gui::Drone::Distances().nearest,
              1e-3f);
  EXPECT_NEAR(std::atan2(from.y, from.x), std::atan2(4.f, -3.f), 1e-4f);
  EXPECT_NEAR(from.z, 0.f, 1e-4f);
  // within them: where the camera is
  const ksl_vec3f_t eye = ksl_vec3f(-30.f, 8.f, -12.f);
  const ksl_vec3f_t kept = shift::gui::Drone::Start(eye, target);
  for(int k = 0; k < 3; k++) {
    EXPECT_NEAR(kept.at[k], eye.at[k], 1e-3f);
  }
}

/* a goal going around a bend, as the place behind a cornering body does: with
its acceleration fed forward the drone keeps to it, where with its velocity
alone it trails it by about a / kNaturalFrequency^2 */
TEST(Drone, KeepsToAGoalGoingAroundABend) {
  const shift::gui::Drone::GroundQuery flat = [](float, float, float& z) {
    z = 0.f;
    return true;
  };
  shift::gui::Drone::Obstacles none;
  // 25 m/s around a 60 m radius: 10.4 m/s^2 toward the middle
  const float speed = 25.f, radius = 60.f, w = speed / radius;
  const float dt = 1.f / 30.f;
  float misses[2];
  for(int fed = 0; fed < 2; fed++) {
    shift::gui::Drone drone;
    drone.Reset(ksl_vec3f(radius, 0.f, -10.f), ksl_vec3f(0.f, speed, 0.f));
    float worst = 0.f;
    for(int k = 0; k < 30 * 8; k++) {
      const float t = float(k + 1) * dt, c = std::cos(w * t),
                  s = std::sin(w * t);
      const ksl_vec3f_t goal = ksl_vec3f(radius * c, radius * s, -10.f);
      const ksl_vec3f_t velocity = ksl_vec3f(-speed * s, speed * c, 0.f);
      const ksl_vec3f_t acceleration =
        fed ? ksl_vec3f(-speed * w * c, -speed * w * s, 0.f)
            : ksl_vec3f(0.f, 0.f, 0.f);
      drone.Fly(dt, goal, velocity, acceleration, goal, flat, none);
      if(t > 4.f) {
        const ksl_vec3f_t& p = drone.get_position();
        worst = std::max(worst, std::hypot(p.x - goal.x, p.y - goal.y));
      }
    }
    misses[fed] = worst;
  }
  EXPECT_GT(misses[0], 4.f);
  EXPECT_LT(misses[1], 0.5f);
}

/* a tree 8 m high between the drone, low behind a body, and the body: the
drone climbs until it sees the body over the tree's top, smoothly, and its
camera never comes within kTreeCameraMargin of the tree */
TEST(Drone, SeesTheBodyOverATree) {
  shift::gui::Scene scene;
  shift::gui::SceneMesh tree;
  tree.bounds_min = ksl_vec3f(-2.f, -2.f, -8.f);
  tree.bounds_max = ksl_vec3f(2.f, 2.f, 0.f);
  scene.meshes.push_back(tree);
  shift::gui::SceneInstance instance;
  instance.mesh_index = 0;
  instance.body_index = 0;
  instance.placement.t = ksl_vec3f(-6.f, 0.f, 0.f);
  scene.instances.push_back(instance);
  shift::gui::Drone::Obstacles trees;
  trees.Build(scene, {shift::gui::Identity()});
  ASSERT_FALSE(trees.empty());

  const float margin = shift::gui::Drone::kTreeCameraMargin;
  const ksl_vec3f_t body = ksl_vec3f(0.f, 0.f, -1.f);
  const ksl_vec3f_t goal = ksl_vec3f(-12.f, 0.f, -4.f);
  const ksl_vec3f_t still = ksl_vec3f(0.f, 0.f, 0.f);
  shift::gui::Drone drone;
  drone.Reset(goal);
  float last_z = drone.get_position().z, fastest = 0.f;
  for(int k = 0; k < 200; k++) {
    drone.Fly(0.05f, goal, still, still, body, Flat, trees);
    const ksl_vec3f_t c = drone.get_camera();
    ASSERT_FALSE(std::hypot(c.x + 6.f, c.y) < 2.f + margin - 1e-3f &&
                 c.z > -8.f - margin + 1e-3f)
      << "near the tree at " << c.x << ", " << c.y << ", " << c.z;
    fastest = std::max(fastest, std::fabs(drone.get_position().z - last_z) /
                                  0.05f);
    last_z = drone.get_position().z;
  }
  // the line from the camera to the body over the tree's top where it
  // crosses the tree
  const ksl_vec3f_t c = drone.get_camera();
  for(int k = 0; k <= 100; k++) {
    const float f = float(k) / 100.f;
    const float x = c.x + f * (body.x - c.x), y = c.y + f * (body.y - c.y);
    if(std::hypot(x + 6.f, y) <= 2.f) {
      EXPECT_LT(c.z + f * (body.z - c.z), -8.f) << "at " << x;
    }
  }
  // climbed, not jumped
  EXPECT_LT(fastest, 15.f);
}

/* a tree whose crown stands 20 m high between the drone and the body it
follows, 12 m behind and 3 m over it: without greatest_height the drone
climbs to see the body over the crown; with it, it climbs no more than
greatest_height over the body, smoothly, looking through the crown, and
holds the goal where that is higher still */
TEST(Drone, ClimbsNoHigherThanTheGreatestHeight) {
  shift::gui::Scene scene;
  shift::gui::SceneMesh tree;
  tree.bounds_min = ksl_vec3f(-2.f, -2.f, -20.f);
  tree.bounds_max = ksl_vec3f(2.f, 2.f, 0.f);
  scene.meshes.push_back(tree);
  shift::gui::SceneInstance instance;
  instance.mesh_index = 0;
  instance.body_index = 0;
  instance.placement.t = ksl_vec3f(-6.f, 0.f, 0.f);
  scene.instances.push_back(instance);
  shift::gui::Drone::Obstacles trees;
  trees.Build(scene, {shift::gui::Identity()});
  ASSERT_FALSE(trees.empty());

  const ksl_vec3f_t body = ksl_vec3f(0.f, 0.f, -1.f);
  const ksl_vec3f_t still = ksl_vec3f(0.f, 0.f, 0.f);
  // the highest it flies over 10 s, and its fastest climb
  const auto fly = [&](float greatest_height, const ksl_vec3f_t& goal,
                       float& fastest) {
    shift::gui::Drone drone;
    shift::gui::Drone::Distances distances;
    distances.greatest_height = greatest_height;
    drone.set_distances(distances);
    drone.Reset(goal);
    float highest = drone.get_position().z, last_z = highest;
    fastest = 0.f;
    for(int k = 0; k < 200; k++) {
      drone.Fly(0.05f, goal, still, still, body, Flat, trees);
      const float z = drone.get_position().z;
      highest = std::min(highest, z);
      fastest = std::max(fastest, std::fabs(z - last_z) / 0.05f);
      last_z = z;
    }
    return highest;
  };
  const ksl_vec3f_t low = ksl_vec3f(-12.f, 0.f, -4.f);
  float fastest;
  EXPECT_LT(fly(0.f, low, fastest), -20.f); // over the crown, as before
  const float capped = fly(4.f, low, fastest);
  EXPECT_GE(capped, body.z - 4.f - 1e-3f);
  EXPECT_LT(capped, low.z + 1e-3f);
  EXPECT_LT(fastest, 15.f);
  // a goal higher than the cap (an establishing shot): held there
  const ksl_vec3f_t high = ksl_vec3f(-12.f, 0.f, -12.f);
  const float held = fly(4.f, high, fastest);
  EXPECT_NEAR(held, high.z, 0.05f);
  // deterministic
  EXPECT_EQ(fly(4.f, low, fastest), capped);
}

/* a tree with a crown 6 m wide from 4 m to 12 m up on a trunk 0.3 m wide,
2 m to the side of a goal 2 m up, the body seen under the crown: as a
cylinder (as before tree_profile) the drone is pushed out of the crown's
width or over it; with tree_profile it flies under the crown to the goal,
clear of the trunk */
TEST(Drone, FliesUnderTheCrownsWithTreeProfiles) {
  shift::gui::Scene scene;
  shift::gui::SceneMesh tree;
  const auto vertex = [&](float x, float y, float z) {
    shift::gui::Vertex v = {};
    v.position[0] = x;
    v.position[1] = y;
    v.position[2] = z;
    tree.vertices.push_back(v);
  };
  for(int k = 0; k < 8; k++) {
    const float angle = float(M_PI) * 0.25f * float(k);
    const float c = std::cos(angle), s = std::sin(angle);
    vertex(0.15f * c, 0.15f * s, 0.f);   // the trunk
    vertex(0.15f * c, 0.15f * s, -4.f);
    vertex(3.f * c, 3.f * s, -5.f);      // the crown
    vertex(3.f * c, 3.f * s, -11.f);
  }
  vertex(0.f, 0.f, -12.f);
  tree.bounds_min = ksl_vec3f(-3.f, -3.f, -12.f);
  tree.bounds_max = ksl_vec3f(3.f, 3.f, 0.f);
  scene.meshes.push_back(tree);
  shift::gui::SceneInstance instance;
  instance.mesh_index = 0;
  instance.body_index = 0;
  instance.placement.t = ksl_vec3f(0.f, 2.f, 0.f);
  scene.instances.push_back(instance);

  const ksl_vec3f_t goal = ksl_vec3f(0.f, 0.f, -2.f);
  // the body ahead, the line of sight to it under the crown
  const ksl_vec3f_t body = ksl_vec3f(6.f, 1.f, -1.f);
  const ksl_vec3f_t still = ksl_vec3f(0.f, 0.f, 0.f);
  const auto fly = [&](bool profile, float& nearest_trunk) {
    shift::gui::Drone::Obstacles trees;
    trees.Build(scene, {shift::gui::Identity()},
                shift::gui::Drone::kLeastHeight, profile);
    shift::gui::Drone drone;
    shift::gui::Drone::Distances distances;
    distances.tree_profile = profile;
    distances.greatest_height = 3.f;
    distances.ground_clearance = 1.5f;
    distances.tree_clearance = 1.f;
    drone.set_distances(distances);
    drone.Reset(goal);
    nearest_trunk = 1e30f;
    for(int k = 0; k < 200; k++) {
      drone.Fly(0.05f, goal, still, still, body, Flat, trees);
      const ksl_vec3f_t c = drone.get_camera();
      nearest_trunk = std::min(nearest_trunk, std::hypot(c.x, c.y - 2.f));
    }
    return drone.get_position();
  };
  float nearest_trunk;
  const ksl_vec3f_t pushed = fly(false, nearest_trunk);
  EXPECT_GT(std::hypot(pushed.x - goal.x, pushed.y - goal.y) +
              std::fabs(pushed.z - goal.z),
            1.f);
  const ksl_vec3f_t under = fly(true, nearest_trunk);
  EXPECT_LT(std::hypot(under.x - goal.x, under.y - goal.y), 0.05f);
  EXPECT_NEAR(under.z, goal.z, 0.05f);
  EXPECT_GT(nearest_trunk, 1.f);
}

/* a drone flying at 8 m/s toward a body that has stopped, its goal 7 m
behind the body: the spring alone carries it on past the goal to about 4.6 m
from the body; with least_distance 5 m it brakes before it gets there,
smoothly, and stops short of it, also with the goal's velocity fed forward
toward the body */
TEST(Drone, KeepsTheLeastDistance) {
  shift::gui::Drone::Obstacles none;
  const ksl_vec3f_t body = ksl_vec3f(0.f, 0.f, -1.f);
  const ksl_vec3f_t goal = ksl_vec3f(-7.f, 0.f, -4.f);
  const ksl_vec3f_t still = ksl_vec3f(0.f, 0.f, 0.f);
  const auto nearest = [&](float least_distance, float& hardest) {
    shift::gui::Drone drone;
    shift::gui::Drone::Distances distances;
    distances.least_distance = least_distance;
    distances.ground_clearance = 1.5f;
    drone.set_distances(distances);
    drone.Reset(goal, ksl_vec3f(8.f, 0.f, 0.f));
    float least = 1e30f;
    hardest = 0.f;
    ksl_vec3f_t last = drone.get_velocity();
    for(int k = 0; k < 200; k++) {
      drone.Fly(0.05f, goal, still, still, body, Flat, none);
      const ksl_vec3f_t p = drone.get_position();
      least = std::min(least, std::hypot(p.x - body.x, p.y - body.y));
      const ksl_vec3f_t v = drone.get_velocity();
      ksl_vec3f_t change;
      ksl_subtract_vvf(&v, &last, &change);
      hardest = std::max(hardest, ksl_vec3f_l2norm(&change) / 0.05f);
      last = v;
    }
    return least;
  };
  float hardest;
  EXPECT_LT(nearest(0.f, hardest), 4.8f);
  const float kept = nearest(5.f, hardest);
  EXPECT_GT(kept, 4.95f);
  EXPECT_LE(hardest, shift::gui::Drone::kMaxAcceleration + 1e-3f);
  EXPECT_EQ(nearest(5.f, hardest), kept); // deterministic
  // the goal's velocity fed forward toward the body as it stops (as at the
  // end of the flight in from the establishing shot, the goal's velocity
  // smoothed): braked relative to the body, which is still, all the same
  shift::gui::Drone drone;
  shift::gui::Drone::Distances distances;
  distances.least_distance = 5.f;
  distances.ground_clearance = 1.5f;
  drone.set_distances(distances);
  drone.Reset(goal, ksl_vec3f(8.f, 0.f, 0.f));
  float least = 1e30f;
  for(int k = 0; k < 200; k++) {
    const ksl_vec3f_t fed =
      ksl_vec3f(k < 10 ? 8.f * (1.f - 0.1f * float(k)) : 0.f, 0.f, 0.f);
    drone.Fly(0.05f, goal, fed, still, body, Flat, none);
    const ksl_vec3f_t p = drone.get_position();
    least = std::min(least, std::hypot(p.x - body.x, p.y - body.y));
  }
  EXPECT_GT(least, 4.95f);
}

/* pull_out from pull_out_time: none before, eased out over kEstablishingEase
to pull_out times the distance (along the line from the target, so higher
too), smoothly, and held there; the same as before the keys without them */
TEST(Drone, PullsOutLateInTheRun) {
  const ksl_vec3f_t target = ksl_vec3f(0.f, 0.f, -1.f);
  const ksl_vec3f_t eye = ksl_vec3f(-9.f, -2.f, -5.f);
  shift::gui::Drone::Distances base;
  base.establishing_shot = 2.f;
  base.pull_back = 4.f;
  shift::gui::Drone::Distances out = base;
  out.pull_out_time = 30.f;
  out.pull_out = 1.3f;
  const double ease = double(shift::gui::Drone::kEstablishingEase);
  for(const double time : {0.0, 15.0, 29.9, 30.0}) {
    const ksl_vec3f_t p = shift::gui::Drone::Wander(eye, target, time, out);
    const ksl_vec3f_t q = shift::gui::Drone::Wander(eye, target, time, base);
    EXPECT_EQ(p.x, q.x) << time;
    EXPECT_EQ(p.y, q.y) << time;
    EXPECT_EQ(p.z, q.z) << time;
  }
  float last = 0.f, fastest = 0.f;
  for(int k = 0; k <= 100; k++) {
    const double time = 30.0 + ease * k / 100.0;
    const ksl_vec3f_t p = shift::gui::Drone::Wander(eye, target, time, out);
    const ksl_vec3f_t q = shift::gui::Drone::Wander(eye, target, time, base);
    const float x = (p.x - target.x) / (q.x - target.x);
    EXPECT_GE(x, last - 1e-6f) << k;
    if(k > 0) {
      fastest = std::max(fastest, (x - last) / float(ease / 100.0));
    }
    last = x;
    EXPECT_NEAR((p.y - target.y) / (q.y - target.y), x, 1e-4f);
  }
  EXPECT_NEAR(last, 1.3f, 1e-5f);
  // a smootherstep: its steepest 15/8 of the mean
  EXPECT_LT(fastest, 1.9f * 0.3f / float(ease));
  for(const double time : {45.0, 100.0}) {
    const ksl_vec3f_t p = shift::gui::Drone::Wander(eye, target, time, out);
    const ksl_vec3f_t q = shift::gui::Drone::Wander(eye, target, time, base);
    EXPECT_NEAR((p.x - target.x) / (q.x - target.x), 1.3f, 1e-5f);
  }
}

/* the distances given (the model's follow_camera drone, or the camera panel):
a nearer start, and pulls back to pull_back times the distance, timed by the
periods; pull_back 1 holds the drone at its distance */
TEST(Drone, KeepsTheDistancesGiven) {
  const ksl_vec3f_t target = ksl_vec3f(0.f, 0.f, -1.f);
  shift::gui::Drone::Distances near;
  near.nearest = 5.f;
  ksl_vec3f_t from;
  const ksl_vec3f_t start =
    shift::gui::Drone::Start(ksl_vec3f(-1.5f, 2.f, -1.f), target, near);
  ksl_subtract_vvf(&start, &target, &from);
  EXPECT_NEAR(ksl_vec3f_l2norm(&from), 5.f, 1e-3f);
  // within the defaults' nearest: kept where the camera is
  const ksl_vec3f_t eye = ksl_vec3f(-6.f, 0.f, -3.f);
  const ksl_vec3f_t kept = shift::gui::Drone::Start(eye, target, near);
  for(int k = 0; k < 3; k++) {
    EXPECT_NEAR(kept.at[k], eye.at[k], 1e-3f);
  }

  shift::gui::Drone::Distances held = near;
  held.pull_back = 1.f;
  shift::gui::Drone::Distances wide = near;
  wide.pull_back = 4.f;
  float most_held = 0.f, most_wide = 0.f;
  for(int k = 0; k <= 3000; k++) {
    const double time = 0.1 * double(k);
    for(auto [distances, most] :
        {std::make_pair(&held, &most_held), std::make_pair(&wide, &most_wide)}) {
      const ksl_vec3f_t p =
        shift::gui::Drone::Wander(eye, target, time, *distances);
      *most = std::max(*most, std::hypot(p.x - target.x, p.y - target.y));
    }
  }
  EXPECT_NEAR(most_held, 6.f, 1e-3f);
  EXPECT_GT(most_wide, 6.f * 3.5f);
  EXPECT_LE(most_wide, 6.f * 4.f + 1e-3f);
}

/* the distances of a drone 1 m from the body: its clearances as near as
nearest asks (core::FollowCameraDrone::Scaled, 1 / 15 of the defaults) */
static shift::gui::Drone::Distances Close() {
  shift::gui::Drone::Distances distances;
  distances.nearest = 1.f;
  distances.ground_clearance = 3.f / 15.f;
  distances.least_height = 1.2f / 15.f;
  distances.tree_clearance = 2.5f / 15.f;
  distances.body_clearance = shift::gui::Drone::kBodyClearance;
  return distances;
}

/* whether point is in box, grown by margin */
static bool InBox(const shift::gui::Drone::BodyBox& box, float margin,
                  const ksl_vec3f_t& point) {
  ksl_vec3f_t local;
  ksl_product_dinvvf(&box.pose, &point, &local);
  for(int k = 0; k < 3; k++) {
    if(local.at[k] <= box.min.at[k] - margin ||
       local.at[k] >= box.max.at[k] + margin) {
      return false;
    }
  }
  return true;
}

/* a body 0.8 m long driving at 5 m/s over flat ground, followed 1 m behind
at its height, 0.5 m over the ground: the drone keeps within 1 to 1.5 m of
it, its camera never in the body's box nor within body_clearance of it, nor
under the ground; asked to be in the box (0.3 m behind the body's middle),
its camera stays out of it */
TEST(Drone, FollowsWithinAMetre) {
  for(const float behind : {1.f, 0.3f}) {
    SCOPED_TRACE(behind);
    shift::gui::Drone drone;
    const shift::gui::Drone::Distances distances = Close();
    drone.set_distances(distances);
    shift::gui::Drone::Obstacles none;
    shift::gui::Drone::BodyBox box;
    box.pose = shift::gui::Identity();
    box.min = ksl_vec3f(-0.4f, -0.3f, -0.3f);
    box.max = ksl_vec3f(0.4f, 0.3f, 0.3f);
    const float speed = 5.f, height = -0.5f;
    const ksl_vec3f_t velocity = ksl_vec3f(speed, 0.f, 0.f);
    const ksl_vec3f_t still = ksl_vec3f(0.f, 0.f, 0.f);
    drone.Reset(ksl_vec3f(-behind, 0.f, height - 0.09f), velocity);
    const float h = 1.f / 30.f;
    float nearest = 1e30f, farthest = 0.f, lowest = 1e30f;
    for(int k = 1; k <= 300; k++) {
      const float t = h * float(k);
      box.pose.t = ksl_vec3f(speed * t, 0.f, height);
      drone.set_bodies({box});
      // the camera asked to be behind, the drone above it on its gimbal
      const ksl_vec3f_t goal =
        ksl_vec3f(speed * t - behind, 0.f, height - shift::gui::Drone::kGimbal);
      drone.Fly(h, goal, velocity, still, box.pose.t, Flat, none);
      const ksl_vec3f_t c = drone.get_camera();
      ASSERT_FALSE(InBox(box, distances.body_clearance - 1e-3f, c))
        << "in the body at t = " << t << ": " << c.x - box.pose.t.x << ", "
        << c.y << ", " << c.z;
      lowest = std::min(lowest, -c.z);
      if(t > 3.f) {
        ksl_vec3f_t offset;
        ksl_subtract_vvf(&c, &box.pose.t, &offset);
        const float d = ksl_vec3f_l2norm(&offset);
        nearest = std::min(nearest, d);
        farthest = std::max(farthest, d);
      }
    }
    EXPECT_GE(lowest, shift::gui::Drone::kCameraFloor - 1e-3f);
    if(behind == 1.f) {
      EXPECT_GE(nearest, 0.95f);
      EXPECT_LE(farthest, 1.5f);
    } else {
      // pushed out to the back of the box and its clearance
      EXPECT_GE(nearest, 0.4f + distances.body_clearance - 1e-3f);
      EXPECT_LE(farthest, 1.5f);
    }
  }
}

/* asked to fly into the ground, the drone's camera keeps kCameraFloor over
it however low its least height; the defaults are the constants */
TEST(Drone, CameraStaysOverTheGround) {
  shift::gui::Drone drone;
  shift::gui::Drone::Distances distances = Close();
  distances.least_height = 0.01f;
  drone.set_distances(distances);
  shift::gui::Drone::Obstacles none;
  const ksl_vec3f_t still = ksl_vec3f(0.f, 0.f, 0.f);
  drone.Reset(ksl_vec3f(0.f, 0.f, -1.f));
  for(int k = 0; k < 100; k++) {
    drone.Fly(0.05f, ksl_vec3f(5.f, 0.f, 2.f), still, still,
              ksl_vec3f(10.f, 0.f, 0.f), Flat, none);
    ASSERT_LE(drone.get_camera().z, -shift::gui::Drone::kCameraFloor + 1e-4f);
  }
  const shift::gui::Drone::Distances defaults;
  EXPECT_EQ(defaults.ground_clearance, shift::gui::Drone::kClearance);
  EXPECT_EQ(defaults.least_height, shift::gui::Drone::kFloor);
  EXPECT_EQ(defaults.tree_clearance, shift::gui::Drone::kTreeMargin);
  // not kept from the bodies, as the drone flew before body_clearance
  EXPECT_LT(defaults.body_clearance, 0.f);
}

/* a low bush, under what counts as a tree: a drone flying low keeps its
camera out of it, going over it; one flying at the defaults does not see it
at all as a tree */
TEST(Drone, CameraKeepsOutOfALowBush) {
  shift::gui::Scene scene;
  shift::gui::SceneMesh bush;
  bush.bounds_min = ksl_vec3f(-0.5f, -0.5f, -0.6f);
  bush.bounds_max = ksl_vec3f(0.5f, 0.5f, 0.f);
  scene.meshes.push_back(bush);
  shift::gui::SceneInstance instance;
  instance.mesh_index = 0;
  instance.body_index = 0;
  instance.placement.t = ksl_vec3f(5.f, 0.f, 0.f);
  scene.instances.push_back(instance);
  shift::gui::Drone drone;
  drone.set_distances(Close());
  shift::gui::Drone::Obstacles obstacles;
  obstacles.Build(scene, {shift::gui::Identity()}, drone.get_obstacle_height());
  ASSERT_FALSE(obstacles.empty());
  shift::gui::Drone::Obstacles trees;
  trees.Build(scene, {shift::gui::Identity()});
  EXPECT_TRUE(trees.empty());
  const ksl_vec3f_t still = ksl_vec3f(0.f, 0.f, 0.f);
  drone.Reset(ksl_vec3f(0.f, 0.f, -0.3f));
  const ksl_vec3f_t goal = ksl_vec3f(10.f, 0.f, -0.3f);
  for(int k = 0; k < 200; k++) {
    drone.Fly(0.05f, goal, still, still, goal, Flat, obstacles);
    const ksl_vec3f_t c = drone.get_camera();
    ASSERT_FALSE(std::hypot(c.x - 5.f, c.y) < 0.5f && c.z > -0.6f)
      << "in the bush at " << c.x << ", " << c.y << ", " << c.z;
  }
}

// the drone flies over the free surface of a liquid's particles where a
// cell holds enough of them, not over a drop of spray flying over it
TEST(Drone, FliesOverTheFreeSurfaceNotTheSpray) {
  std::vector<float> centers;
  const float radius = 0.02f;
  // a pool 2 m by 2 m, its top layer of particles at z = -0.1 (down)
  for(int i = 0; i < 40; i++) {
    for(int j = 0; j < 40; j++) {
      for(int k = 0; k < 3; k++) {
        centers.insert(centers.end(), {0.05f * float(i), 0.05f * float(j),
                                       -0.1f + 0.05f * float(k), 0.f});
      }
    }
  }
  // a wave: the cell over x 1 to 1.5 m stands 0.3 m higher
  for(int i = 20; i < 30; i++) {
    for(int j = 0; j < 10; j++) {
      centers.insert(centers.end(),
                     {0.05f * float(i), 0.05f * float(j), -0.4f, 0.f});
    }
  }
  // a drop of spray 1 m over the pool
  centers.insert(centers.end(), {0.3f, 1.6f, -1.1f, 0.f});
  shift::gui::LiquidSurface surface;
  shift::gui::BuildLiquidSurface(centers, radius, nullptr, surface);
  float z = 0.f;
  ASSERT_TRUE(shift::gui::LiquidSurfaceZ(surface, 0.2f, 0.2f, z));
  EXPECT_FLOAT_EQ(z, -0.1f - radius);
  ASSERT_TRUE(shift::gui::LiquidSurfaceZ(surface, 1.2f, 0.2f, z));
  EXPECT_FLOAT_EQ(z, -0.4f - radius);
  // under the drop: the pool's surface, not the drop
  ASSERT_TRUE(shift::gui::LiquidSurfaceZ(surface, 0.3f, 1.6f, z));
  EXPECT_FLOAT_EQ(z, -0.1f - radius);
  // off the pool: no surface (the still water's level is used there)
  EXPECT_FALSE(shift::gui::LiquidSurfaceZ(surface, 3.f, 0.2f, z));
  EXPECT_FALSE(shift::gui::LiquidSurfaceZ(surface, -0.6f, 0.2f, z));
  // particles out of the domain are left out
  const float domain[5] = {0.f, 0.9f, 0.f, 2.f, 1.f};
  shift::gui::BuildLiquidSurface(centers, radius, domain, surface);
  EXPECT_FALSE(shift::gui::LiquidSurfaceZ(surface, 1.2f, 0.2f, z));
}

/* the default distances, a drone 15 m or more from the body with none of the
clearances given, fly as the drone did before them: its camera not kept from
the bodies (a body's box about the camera changes nothing of its flight), and
of the scenery only what stands as high as a tree kept clear of */
TEST(Drone, DefaultsFlyAsBeforeTheClearances) {
  const shift::gui::Drone::Distances defaults;
  shift::gui::Drone with_body, without;
  with_body.set_distances(defaults);
  without.set_distances(defaults);
  EXPECT_EQ(with_body.get_obstacle_height(), shift::gui::Drone::kLeastHeight);
  shift::gui::Drone::Obstacles none;
  shift::gui::Drone::BodyBox box;
  box.pose = shift::gui::Identity();
  box.min = ksl_vec3f(-30.f, -30.f, -30.f);
  box.max = ksl_vec3f(30.f, 30.f, 30.f);
  with_body.set_bodies({box});
  const ksl_vec3f_t velocity = ksl_vec3f(10.f, 0.f, 0.f);
  const ksl_vec3f_t still = ksl_vec3f(0.f, 0.f, 0.f);
  with_body.Reset(ksl_vec3f(-15.f, 0.f, -6.f), velocity);
  without.Reset(ksl_vec3f(-15.f, 0.f, -6.f), velocity);
  const float h = 1.f / 30.f;
  for(int k = 1; k <= 90; k++) {
    const float t = h * float(k);
    box.pose.t = ksl_vec3f(10.f * t, 0.f, -1.f);
    with_body.set_bodies({box});
    const ksl_vec3f_t goal = ksl_vec3f(10.f * t - 15.f, 2.f, -6.f);
    with_body.Fly(h, goal, velocity, still, box.pose.t, Flat, none);
    without.Fly(h, goal, velocity, still, box.pose.t, Flat, none);
    const ksl_vec3f_t a = with_body.get_camera(), b = without.get_camera();
    ASSERT_EQ(a.x, b.x) << t;
    ASSERT_EQ(a.y, b.y) << t;
    ASSERT_EQ(a.z, b.z) << t;
  }
}

/* every setting of the model's drone groups (core::FollowCameraSettings) is
held in a field of Drone::Distances, and every field is one of them; each
field's default is the setting's, so that a model without the keys flies as
before them */
TEST(Drone, SettingFieldsCoverTheKeys) {
  const auto& settings = shift::core::FollowCameraSettings();
  const auto& fields = shift::gui::Drone::SettingFields();
  ASSERT_EQ(settings.size(), fields.size());
  const shift::gui::Drone::Distances defaults;
  for(size_t k = 0; k < settings.size(); k++) {
    const shift::core::FollowCameraSetting& setting = settings[k];
    SCOPED_TRACE(std::string(setting.group) + "." + setting.key);
    const shift::gui::Drone::SettingField* field =
      shift::gui::Drone::FindSettingField(setting.group, setting.key);
    ASSERT_NE(field, nullptr);
    EXPECT_EQ(field, &fields[k]); // in the same order
    const int held = (field->number ? 1 : 0) + (field->count ? 1 : 0) +
                     (field->flag ? 1 : 0) + (field->list ? 1 : 0);
    EXPECT_EQ(held, 1);
    switch(setting.kind) {
    case shift::core::FollowCameraSetting::Kind::kNumber:
      ASSERT_TRUE(field->number);
      EXPECT_EQ(defaults.*field->number, float(setting.value));
      break;
    case shift::core::FollowCameraSetting::Kind::kCount:
      ASSERT_TRUE(field->count);
      EXPECT_EQ(defaults.*field->count, int(setting.value));
      break;
    case shift::core::FollowCameraSetting::Kind::kSwitch:
      ASSERT_TRUE(field->flag);
      EXPECT_EQ(defaults.*field->flag, setting.value != 0.0);
      break;
    case shift::core::FollowCameraSetting::Kind::kList: {
      ASSERT_TRUE(field->list);
      const std::vector<float>& list = defaults.*field->list;
      ASSERT_EQ(list.size(), setting.list.size());
      for(size_t i = 0; i < list.size(); i++) {
        EXPECT_EQ(list[i], float(setting.list[i]));
      }
      break;
    }
    }
    // the default in its range, unless taken in proportion
    if(!setting.proportional &&
       setting.kind != shift::core::FollowCameraSetting::Kind::kList) {
      EXPECT_GE(setting.value, setting.least);
      EXPECT_LE(setting.value, setting.most);
    }
  }
  // the constants the defaults are
  EXPECT_EQ(defaults.natural_frequency, shift::gui::Drone::kNaturalFrequency);
  EXPECT_EQ(defaults.step, shift::gui::Drone::kStep);
  EXPECT_EQ(defaults.water_cell, shift::gui::kLiquidSurfaceCell);
}

/* a former constant given another value flies the drone another way: a
softer spring trails a moving goal farther; the same values given as the
defaults fly it bit for bit as the defaults */
TEST(Drone, SettingsChangeThePath) {
  shift::gui::Drone::Obstacles none;
  const ksl_vec3f_t still = ksl_vec3f(0.f, 0.f, 0.f);
  const auto fly = [&](const shift::gui::Drone::Distances& distances) {
    shift::gui::Drone drone;
    drone.set_distances(distances);
    drone.Reset(ksl_vec3f(-10.f, 0.f, -4.f));
    std::vector<ksl_vec3f_t> path;
    for(int k = 0; k < 120; k++) {
      const float t = 0.05f * float(k + 1);
      const ksl_vec3f_t goal = ksl_vec3f(-10.f + 5.f * t, 0.f, -4.f);
      const ksl_vec3f_t velocity = ksl_vec3f(5.f, 0.f, 0.f);
      drone.Fly(0.05f, goal, velocity, still, ksl_vec3f(5.f * t, 0.f, -1.f),
                Flat, none);
      path.push_back(drone.get_position());
    }
    return path;
  };
  const shift::gui::Drone::Distances defaults;
  const std::vector<ksl_vec3f_t> before = fly(defaults);
  // each setting of the table set to its default, as a model gives it
  shift::gui::Drone::Distances given;
  for(const shift::core::FollowCameraSetting& setting :
      shift::core::FollowCameraSettings()) {
    const shift::gui::Drone::SettingField* field =
      shift::gui::Drone::FindSettingField(setting.group, setting.key);
    ASSERT_NE(field, nullptr);
    if(field->number) {
      given.*field->number = float(setting.value);
    } else if(field->count) {
      given.*field->count = int(setting.value);
    } else if(field->flag) {
      given.*field->flag = setting.value != 0.0;
    } else {
      (given.*field->list).assign(setting.list.begin(), setting.list.end());
    }
  }
  const std::vector<ksl_vec3f_t> same = fly(given);
  ASSERT_EQ(same.size(), before.size());
  for(size_t k = 0; k < same.size(); k++) {
    EXPECT_EQ(same[k].x, before[k].x);
    EXPECT_EQ(same[k].z, before[k].z);
  }
  // a softer spring: farther behind the goal at the end
  shift::gui::Drone::Distances soft;
  soft.natural_frequency = 0.5f;
  const std::vector<ksl_vec3f_t> trailing = fly(soft);
  const float goal_x = -10.f + 5.f * 0.05f * 120.f;
  EXPECT_GT(goal_x - trailing.back().x, goal_x - before.back().x + 0.5f);
  // slower: no faster than max_speed
  shift::gui::Drone::Distances slow;
  slow.max_speed = 2.f;
  const std::vector<ksl_vec3f_t> held = fly(slow);
  for(size_t k = 1; k < held.size(); k++) {
    ksl_vec3f_t step;
    ksl_subtract_vvf(&held[k], &held[k - 1], &step);
    EXPECT_LE(ksl_vec3f_l2norm(&step), 2.f * 0.05f + 1e-4f);
  }
  // the bob and the pull waves of Wander, and the turn of the frame
  shift::gui::Drone::Distances still_bob;
  still_bob.bob_height = 0.f;
  const ksl_vec3f_t eye = ksl_vec3f(-9.f, 0.f, -4.f);
  const ksl_vec3f_t target = ksl_vec3f(0.f, 0.f, -1.f);
  const ksl_vec3f_t bobbed = shift::gui::Drone::Wander(eye, target, 3.0);
  const ksl_vec3f_t level =
    shift::gui::Drone::Wander(eye, target, 3.0, still_bob);
  EXPECT_NE(bobbed.z, level.z);
  shift::gui::Drone::Distances quick;
  quick.turn_rate = 0.1f;
  EXPECT_NEAR(shift::gui::Drone::TurnHeading(0.f, 1.f, 0.1f, 5.f, quick),
              0.01f, 1e-6f);
}
