#include "shift/gui/drone.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "ksl/matrix.h"

namespace shift {
namespace gui {

void shift::gui::Drone::Obstacles::Build(const Scene& scene,
                                         const std::vector<ksl_SE3f_t>& poses,
                                         float least_height, bool profile) {
  // the profile of each mesh in its coordinates: the most its vertices are
  // from the middle of its box, level, in each band from its top down
  std::unordered_map<int, std::array<float, kProfileBands>> profiles;
  const auto mesh_profile = [&](int index) {
    const auto found = profiles.find(index);
    if(found != profiles.end()) {
      return found->second;
    }
    const SceneMesh& mesh = scene.meshes[size_t(index)];
    std::array<float, kProfileBands> widths;
    widths.fill(0.f);
    const float cx = 0.5f * (mesh.bounds_min.x + mesh.bounds_max.x);
    const float cy = 0.5f * (mesh.bounds_min.y + mesh.bounds_max.y);
    const float span = mesh.bounds_max.z - mesh.bounds_min.z;
    for(const Vertex& vertex : mesh.vertices) {
      const float depth = vertex.position[2] - mesh.bounds_min.z;
      const int band = std::clamp(
        int(float(kProfileBands) * depth / std::max(span, 1e-6f)), 0,
        kProfileBands - 1);
      widths[size_t(band)] =
        std::max(widths[size_t(band)], std::hypot(vertex.position[0] - cx,
                                                  vertex.position[1] - cy));
    }
    profiles.emplace(index, widths);
    return widths;
  };
  cylinders_.clear();
  cells_.clear();
  largest_ = 0.f;
  for(const SceneInstance& instance : scene.instances) {
    if(!instance.is_placed() || instance.body_index < 0 ||
       instance.body_index >= int(poses.size()) ||
       instance.mesh_index >= int(scene.meshes.size())) {
      continue;
    }
    const SceneMesh& mesh = scene.meshes[size_t(instance.mesh_index)];
    const float height =
      instance.scale * (mesh.bounds_max.z - mesh.bounds_min.z);
    if(mesh.terrain >= 0 || height < least_height) {
      continue;
    }
    ksl_SE3f_t pose;
    ksl_product_ddf(&poses[size_t(instance.body_index)], &instance.placement,
                    &pose);
    // the middle of its box at its top, upright
    const ksl_vec3f_t top_local =
      ksl_vec3f(0.5f * instance.scale *
                  (mesh.bounds_min.x + mesh.bounds_max.x),
                0.5f * instance.scale *
                  (mesh.bounds_min.y + mesh.bounds_max.y),
                instance.scale * mesh.bounds_min.z);
    ksl_vec3f_t top;
    ksl_product_dvf(&pose, &top_local, &top);
    const float radius =
      0.5f * instance.scale *
      std::max(mesh.bounds_max.x - mesh.bounds_min.x,
               mesh.bounds_max.y - mesh.bounds_min.y);
    Cylinder cylinder = {top.x, top.y, radius, top.z, height, {}, false};
    if(profile && !mesh.vertices.empty()) {
      cylinder.profile = mesh_profile(instance.mesh_index);
      for(float& width : cylinder.profile) {
        width *= instance.scale;
      }
      cylinder.shaped = true;
    }
    cylinders_.push_back(cylinder);
    largest_ = std::max(largest_, radius);
  }
  std::vector<std::pair<int64_t, int>> keyed(cylinders_.size());
  for(size_t k = 0; k < cylinders_.size(); k++) {
    keyed[k] = {Key(int(std::floor(cylinders_[k].x / kCell)),
                    int(std::floor(cylinders_[k].y / kCell))),
                int(k)};
  }
  std::sort(keyed.begin(), keyed.end());
  std::vector<Cylinder> sorted(cylinders_.size());
  for(size_t k = 0; k < keyed.size(); k++) {
    sorted[k] = cylinders_[size_t(keyed[k].second)];
    if(k == 0 || keyed[k].first != keyed[k - 1].first) {
      cells_.push_back({keyed[k].first, int(k)});
    }
  }
  cylinders_ = std::move(sorted);
}

void shift::gui::Drone::Obstacles::Visit(
  float x, float y, float reach,
  const std::function<void(float, float, float, float)>& visit,
  float least, float highest, float lowest) const {
  if(cylinders_.empty()) {
    return;
  }
  const float r = reach + largest_;
  const int i0 = int(std::floor((x - r) / kCell)),
            i1 = int(std::floor((x + r) / kCell));
  const int j0 = int(std::floor((y - r) / kCell)),
            j1 = int(std::floor((y + r) / kCell));
  for(int i = i0; i <= i1; i++) {
    for(int j = j0; j <= j1; j++) {
      const int64_t key = Key(i, j);
      const auto it = std::lower_bound(
        cells_.begin(), cells_.end(), std::make_pair(key, -1));
      if(it == cells_.end() || it->first != key) {
        continue;
      }
      const int last = it + 1 == cells_.end() ? int(cylinders_.size())
                                              : (it + 1)->second;
      for(int k = it->second; k < last; k++) {
        const Cylinder& c = cylinders_[size_t(k)];
        if(c.height >= least && std::hypot(c.x - x, c.y - y) <= reach + c.radius) {
          float radius = c.radius;
          if(c.shaped && lowest >= highest) {
            // the bands from highest down to lowest, those under the
            // cylinder's foot taken as its lowest
            const float band = c.height / float(kProfileBands);
            const int highest_band = std::clamp(
              int(std::floor((highest - c.top) / band)), 0, kProfileBands - 1);
            const int lowest_band = std::clamp(
              int(std::floor((lowest - c.top) / band)), 0, kProfileBands - 1);
            radius = 0.f;
            for(int b = highest_band; b <= lowest_band; b++) {
              radius = std::max(radius, c.profile[size_t(b)]);
            }
          }
          visit(c.x, c.y, radius, c.top);
        }
      }
    }
  }
}

/* the distance from p to the triangle a, b, c in the plane (0 inside) */
static float TriangleDistance(const float p[2], const float a[2],
                              const float b[2], const float c[2]) {
  const float* v[3] = {a, b, c};
  // inside: on the same side of each edge (either winding)
  float sides[3];
  for(int k = 0; k < 3; k++) {
    const float* u = v[k];
    const float* w = v[(k + 1) % 3];
    sides[k] = (w[0] - u[0]) * (p[1] - u[1]) - (w[1] - u[1]) * (p[0] - u[0]);
  }
  if((sides[0] >= 0.f && sides[1] >= 0.f && sides[2] >= 0.f) ||
     (sides[0] <= 0.f && sides[1] <= 0.f && sides[2] <= 0.f)) {
    // a triangle seen edge on (a wall) has no inside but its edges
    const float area = std::fabs((b[0] - a[0]) * (c[1] - a[1]) -
                                 (b[1] - a[1]) * (c[0] - a[0]));
    if(area > 1e-6f) {
      return 0.f;
    }
  }
  float best = 1e30f;
  for(int k = 0; k < 3; k++) {
    const float* u = v[k];
    const float* w = v[(k + 1) % 3];
    const float ex = w[0] - u[0], ey = w[1] - u[1];
    const float length = ex * ex + ey * ey;
    float t = length > 0.f ? ((p[0] - u[0]) * ex + (p[1] - u[1]) * ey) / length
                           : 0.f;
    t = std::clamp(t, 0.f, 1.f);
    best = std::min(best, std::hypot(p[0] - u[0] - t * ex,
                                     p[1] - u[1] - t * ey));
  }
  return best;
}

void shift::gui::Drone::Structures::Build(
  const Scene& scene, const std::vector<ksl_SE3f_t>& poses, float grid,
  float margin) {
  tiles_.clear();
  grid_ = grid;
  // a square counts what reaches within the margin of its middle and half
  // its diagonal
  const float reach = margin + 0.5f * float(M_SQRT2) * grid;
  for(const SceneInstance& instance : scene.instances) {
    if(instance.body_index != 0 || instance.is_placed() ||
       instance.body_index >= int(poses.size()) ||
       instance.mesh_index >= int(scene.meshes.size())) {
      continue; // moving bodies, scenery and the drone
    }
    const SceneMesh& mesh = scene.meshes[size_t(instance.mesh_index)];
    if(mesh.terrain >= 0) {
      continue;
    }
    const ksl_SE3f_t& pose = poses[0];
    std::vector<ksl_vec3f_t> world(mesh.vertices.size());
    for(size_t k = 0; k < mesh.vertices.size(); k++) {
      const float* q = mesh.vertices[k].position;
      const ksl_vec3f_t local = ksl_vec3f(q[0], q[1], q[2]);
      ksl_product_dvf(&pose, &local, &world[k]);
    }
    for(size_t t = 0; t + 2 < mesh.indices.size(); t += 3) {
      const ksl_vec3f_t& a = world[mesh.indices[t]];
      const ksl_vec3f_t& b = world[mesh.indices[t + 1]];
      const ksl_vec3f_t& c = world[mesh.indices[t + 2]];
      const float top = std::min({a.z, b.z, c.z});
      const float pa[2] = {a.x, a.y}, pb[2] = {b.x, b.y}, pc[2] = {c.x, c.y};
      const int i0 = int(std::floor((std::min({a.x, b.x, c.x}) - reach) /
                                    grid));
      const int i1 = int(std::floor((std::max({a.x, b.x, c.x}) + reach) /
                                    grid));
      const int j0 = int(std::floor((std::min({a.y, b.y, c.y}) - reach) /
                                    grid));
      const int j1 = int(std::floor((std::max({a.y, b.y, c.y}) + reach) /
                                    grid));
      for(int i = i0; i <= i1; i++) {
        for(int j = j0; j <= j1; j++) {
          const float p[2] = {(float(i) + 0.5f) * grid,
                              (float(j) + 0.5f) * grid};
          if(TriangleDistance(p, pa, pb, pc) > reach) {
            continue;
          }
          const int ti = int(std::floor(float(i) / float(kTile)));
          const int tj = int(std::floor(float(j) / float(kTile)));
          std::vector<float>& tile = tiles_[Key(ti, tj)];
          if(tile.empty()) {
            tile.assign(size_t(kTile * kTile),
                        std::numeric_limits<float>::infinity());
          }
          float& cell = tile[size_t((i - ti * kTile) + kTile * (j - tj * kTile))];
          cell = std::min(cell, top);
        }
      }
    }
  }
}

bool shift::gui::Drone::Structures::Top(float x, float y, float& z) const {
  if(tiles_.empty()) {
    return false;
  }
  const int i = int(std::floor(x / grid_)), j = int(std::floor(y / grid_));
  const int ti = int(std::floor(float(i) / float(kTile)));
  const int tj = int(std::floor(float(j) / float(kTile)));
  const auto it = tiles_.find(Key(ti, tj));
  if(it == tiles_.end()) {
    return false;
  }
  const float top =
    it->second[size_t((i - ti * kTile) + kTile * (j - tj * kTile))];
  if(!std::isfinite(top)) {
    return false;
  }
  z = top;
  return true;
}

const std::vector<shift::gui::Drone::SettingField>&
shift::gui::Drone::SettingFields() {
  static const std::vector<SettingField> fields = {
    {"flight", "natural_frequency", &Distances::natural_frequency, nullptr, nullptr, nullptr},
    {"flight", "max_acceleration", &Distances::max_acceleration, nullptr, nullptr, nullptr},
    {"flight", "max_speed", &Distances::max_speed, nullptr, nullptr, nullptr},
    {"flight", "step", &Distances::step, nullptr, nullptr, nullptr},
    {"flight", "longest_flight", &Distances::longest_flight, nullptr, nullptr, nullptr},
    {"flight", "look_at_lag", &Distances::look_at_lag, nullptr, nullptr, nullptr},
    {"flight", "goal_velocity_lag", &Distances::goal_velocity_lag, nullptr, nullptr, nullptr},
    {"flight", "goal_acceleration_lag", &Distances::goal_acceleration_lag, nullptr, nullptr, nullptr},
    {"flight", "max_turn_rate", &Distances::max_turn_rate, nullptr, nullptr, nullptr},
    {"flight", "gimbal", &Distances::gimbal, nullptr, nullptr, nullptr},
    {"flight", "start_elevation", &Distances::start_elevation, nullptr, nullptr, nullptr},
    {"flight", "keep_braking", &Distances::keep_braking, nullptr, nullptr, nullptr},
    {"flight", "keep_gain", &Distances::keep_gain, nullptr, nullptr, nullptr},
    {"flight", "keep_frequency", &Distances::keep_frequency, nullptr, nullptr, nullptr},
    {"clearances", "camera_floor", &Distances::camera_floor, nullptr, nullptr, nullptr},
    {"clearances", "step_up", &Distances::step_up, nullptr, nullptr, nullptr},
    {"clearances", "floor_frequency", &Distances::floor_frequency, nullptr, nullptr, nullptr},
    {"clearances", "wall_gain", &Distances::wall_gain, nullptr, nullptr, nullptr},
    {"clearances", "wall_reach", nullptr, nullptr, nullptr, &Distances::wall_reach},
    {"clearances", "structure_grid", &Distances::structure_grid, nullptr, nullptr, nullptr},
    {"clearances", "structure_margin", &Distances::structure_margin, nullptr, nullptr, nullptr},
    {"preview", "time", &Distances::preview, nullptr, nullptr, nullptr},
    {"preview", "spacing", &Distances::preview_spacing, nullptr, nullptr, nullptr},
    {"preview", "samples", nullptr, &Distances::preview_samples, nullptr, nullptr},
    {"preview", "corridor", &Distances::corridor, nullptr, nullptr, nullptr},
    {"preview", "pass_clearance", &Distances::pass_clearance, nullptr, nullptr, nullptr},
    {"preview", "brake_share", &Distances::brake_share, nullptr, nullptr, nullptr},
    {"preview", "ground_time", &Distances::ground_preview, nullptr, nullptr, nullptr},
    {"preview", "least_speed", &Distances::preview_speed, nullptr, nullptr, nullptr},
    {"preview", "path_spacing", &Distances::path_spacing, nullptr, nullptr, nullptr},
    {"preview", "path_samples", nullptr, &Distances::path_samples, nullptr, nullptr},
    {"sight", "clearance", &Distances::sight_clearance, nullptr, nullptr, nullptr},
    {"sight", "share", &Distances::sight_share, nullptr, nullptr, nullptr},
    {"sight", "samples", nullptr, &Distances::sight_samples, nullptr, nullptr},
    {"trees", "camera_margin", &Distances::tree_camera_margin, nullptr, nullptr, nullptr},
    {"trees", "height", &Distances::tree_height, nullptr, nullptr, nullptr},
    {"trees", "push", &Distances::tree_push, nullptr, nullptr, nullptr},
    {"trees", "climb", &Distances::tree_climb, nullptr, nullptr, nullptr},
    {"trees", "times", nullptr, nullptr, nullptr, &Distances::tree_times},
    {"framing", "heading_lag", &Distances::heading_lag, nullptr, nullptr, nullptr},
    {"framing", "turn_rate", &Distances::turn_rate, nullptr, nullptr, nullptr},
    {"framing", "swing_speed", &Distances::swing_speed, nullptr, nullptr, nullptr},
    {"framing", "motion_step", &Distances::motion_step, nullptr, nullptr, nullptr},
    {"framing", "side_reach", nullptr, nullptr, nullptr, &Distances::side_reach},
    {"framing", "side_along", &Distances::side_along, nullptr, nullptr, nullptr},
    {"framing", "side_drop", &Distances::side_drop, nullptr, nullptr, nullptr},
    {"framing", "side_dwell", &Distances::side_dwell, nullptr, nullptr, nullptr},
    {"framing", "bob_period", &Distances::bob_period, nullptr, nullptr, nullptr},
    {"framing", "bob_height", &Distances::bob_height, nullptr, nullptr, nullptr},
    {"framing", "pull_threshold", &Distances::pull_threshold, nullptr, nullptr, nullptr},
    {"framing", "pull_width", &Distances::pull_width, nullptr, nullptr, nullptr},
    {"framing", "establishing_ease", &Distances::establishing_ease, nullptr, nullptr, nullptr},
    {"framing", "pull_out_ease", &Distances::pull_out_ease, nullptr, nullptr, nullptr},
    {"water", "follow", nullptr, nullptr, &Distances::water_follow, nullptr},
    {"water", "lag", &Distances::water_lag, nullptr, nullptr, nullptr},
    {"water", "over", nullptr, nullptr, &Distances::water_over, nullptr},
    {"water", "cell", &Distances::water_cell, nullptr, nullptr, nullptr},
    {"water", "particles", nullptr, &Distances::water_particles, nullptr, nullptr},
  };
  return fields;
}

const shift::gui::Drone::SettingField*
shift::gui::Drone::FindSettingField(const std::string& group,
                                    const std::string& key) {
  for(const SettingField& field : SettingFields()) {
    if(group == field.group && key == field.key) {
      return &field;
    }
  }
  return nullptr;
}

float shift::gui::Drone::DownhillSide(const ksl_SE3f_t& frame,
                                      const GroundQuery& ground) {
  return DownhillSide(frame, ground, Distances());
}

float shift::gui::Drone::DownhillSide(const ksl_SE3f_t& frame,
                                      const GroundQuery& ground,
                                      const Distances& distances) {
  // the frame's level axes in the world
  float ax = frame.R.at[0][0], ay = frame.R.at[0][1];
  float sx = frame.R.at[1][0], sy = frame.R.at[1][1];
  const float a = std::max(std::hypot(ax, ay), 1e-6f);
  const float s = std::max(std::hypot(sx, sy), 1e-6f);
  ax /= a;
  ay /= a;
  sx /= s;
  sy /= s;
  float sum[2] = {0.f, 0.f};
  int count[2] = {0, 0};
  const float side_along = distances.side_along;
  for(const float along : {-side_along, 0.f, side_along}) {
    for(const float reach : distances.side_reach) {
      for(int side = 0; side < 2; side++) {
        const float r = side == 0 ? reach : -reach;
        float z;
        if(ground(frame.t.x + along * ax + r * sx,
                  frame.t.y + along * ay + r * sy, z)) {
          sum[side] += z;
          count[side]++;
        }
      }
    }
  }
  if(count[0] == 0 || count[1] == 0) {
    return 0.f;
  }
  // z down: the larger z the lower
  return sum[0] / float(count[0]) - sum[1] / float(count[1]);
}

ksl_vec3f_t shift::gui::Drone::Wander(const ksl_vec3f_t& eye,
                                      const ksl_vec3f_t& target,
                                      double time) {
  return Wander(eye, target, time, Distances());
}

ksl_vec3f_t shift::gui::Drone::Wander(const ksl_vec3f_t& eye,
                                      const ksl_vec3f_t& target, double time,
                                      const Distances& distances) {
  const double two_pi = 2.0 * M_PI;
  float t = 0.f;
  float pull = 0.f;
  if(distances.establishing_shot > 0.f) {
    // pulled back once: all the way at the start, eased in after, with no
    // jerk where the flight in starts and ends (a smootherstep: the goal's
    // acceleration eases in and out too, so that the drone does not fly on
    // past it when it stops)
    t = std::clamp(1.f - float(time - double(distances.establishing_shot)) /
                           distances.establishing_ease,
                   0.f, 1.f);
    pull = t * t * t * (t * (6.f * t - 15.f) + 10.f);
  } else {
    // the two waves, each 0 to 1, high together now and then
    const float wave = float(
      0.25 * (2.0 +
              std::sin(two_pi * time / double(distances.pull_periods[0])) +
              std::sin(two_pi * time / double(distances.pull_periods[1]) +
                       1.0)));
    // pulled back above the middle of the waves' range, smoothly
    t = std::clamp((wave - distances.pull_threshold) / distances.pull_width,
                   0.f, 1.f);
    pull = t * t * (3.f - 2.f * t);
  }
  const float bob =
    float(std::sin(two_pi * time / double(distances.bob_period) + 2.0));
  ksl_vec3f_t away;
  ksl_subtract_vvf(&eye, &target, &away);
  ksl_vec3f_t moved = target;
  float out = 1.f;
  if(distances.pull_out_time > 0.f && distances.pull_out > 1.f) {
    // pulled out once, late in the run: eased out as the establishing shot
    // is eased in, along the line from the target (so higher as farther)
    const float u = std::clamp(
      float(time - double(distances.pull_out_time)) / distances.pull_out_ease,
      0.f, 1.f);
    out += (distances.pull_out - 1.f) * u * u * u * (u * (6.f * u - 15.f) + 10.f);
  }
  ksl_axpy_vvf(out * (1.f + (distances.pull_back - 1.f) * pull), &away,
               &moved);
  const float distance = ksl_vec3f_l2norm(&away);
  moved.z -=
    (distances.pull_rise * pull + distances.bob_height * bob) * distance;
  return moved;
}

ksl_vec3f_t shift::gui::Drone::Start(const ksl_vec3f_t& eye,
                                     const ksl_vec3f_t& target) {
  return Start(eye, target, Distances());
}

ksl_vec3f_t shift::gui::Drone::Start(const ksl_vec3f_t& eye,
                                     const ksl_vec3f_t& target,
                                     const Distances& distances) {
  // z down: up from the body is negative z
  const float x = eye.x - target.x, y = eye.y - target.y,
              z = eye.z - target.z;
  const float level = std::hypot(x, y);
  const float distance = std::clamp(std::sqrt(level * level + z * z),
                                    distances.nearest, distances.farthest);
  const float elevation =
    std::clamp(std::atan2(-z, std::max(level, 1e-3f)), 0.f,
               distances.start_elevation);
  // the camera's bearing, or behind the body when it is right over it
  const float bearing = level > 1e-3f ? std::atan2(y, x) : float(M_PI);
  const float along = distance * std::cos(elevation);
  return ksl_vec3f(target.x + along * std::cos(bearing),
                   target.y + along * std::sin(bearing),
                   target.z - distance * std::sin(elevation));
}

ksl_vec3f_t shift::gui::Drone::LookAhead(const ksl_vec3f_t& eye,
                                         const ksl_vec3f_t& target,
                                         float lead) {
  const float behind = std::max(target.x - eye.x, 0.f);
  ksl_vec3f_t ahead = target;
  ahead.x += (lead >= 0.f ? lead : kLead) * behind;
  return ahead;
}

float shift::gui::Drone::TurnHeading(float heading, float wanted,
                                     float time, float reach) {
  return TurnHeading(heading, wanted, time, reach, Distances());
}

float shift::gui::Drone::TurnHeading(float heading, float wanted,
                                     float time, float reach,
                                     const Distances& distances) {
  const float two_pi = 2.f * float(M_PI);
  float turn = std::remainder(wanted - heading, two_pi);
  turn *= 1.f - std::exp(-time / distances.heading_lag);
  const float most = std::min(distances.turn_rate,
                              distances.swing_speed / std::max(reach, 1.f)) *
                     time;
  turn = std::clamp(turn, -most, most);
  return std::remainder(heading + turn, two_pi);
}

void shift::gui::Drone::set_distances(const Distances& distances) {
  distances_ = distances;
  // the clearances asked of the way ahead and the line of sight in
  // proportion to that over the ground, the camera's from the trees to the
  // drone's, and what counts as a tree to how low it flies
  // unless given (not negative)
  clearance_ = distances.ground_clearance;
  floor_ = std::max(distances.least_height,
                    distances.gimbal + distances.camera_floor);
  pass_clearance_ = distances.pass_clearance >= 0.f
                      ? distances.pass_clearance
                      : kPassClearance * clearance_ / kClearance;
  sight_clearance_ = distances.sight_clearance >= 0.f
                       ? distances.sight_clearance
                       : kSightClearance * clearance_ / kClearance;
  tree_margin_ = distances.tree_clearance;
  tree_camera_margin_ = distances.tree_camera_margin >= 0.f
                          ? distances.tree_camera_margin
                          : kTreeCameraMargin * tree_margin_ / kTreeMargin;
  tree_height_ = distances.tree_height >= 0.f
                   ? distances.tree_height
                   : kLeastHeight * distances.least_height / kFloor;
}

float shift::gui::Drone::get_obstacle_height() const {
  // the camera, at its lowest floor_ - gimbal over the ground, reaches what
  // stands that high; and the trees, which it keeps clear of. Flying no
  // lower than kFloor, the trees only, as the drone always kept from
  if(floor_ >= kFloor) {
    return tree_height_;
  }
  return std::min(tree_height_, std::max(floor_ - distances_.gimbal,
                                         distances_.camera_floor));
}

bool shift::gui::Drone::OutOfBox(const BodyBox& box, float clearance,
                                 ksl_vec3f_t& point) {
  ksl_vec3f_t local;
  ksl_product_dinvvf(&box.pose, &point, &local);
  for(int k = 0; k < 3; k++) {
    if(local.at[k] <= box.min.at[k] - clearance ||
       local.at[k] >= box.max.at[k] + clearance) {
      return false;
    }
  }
  // out over its top (z down) or to its side, the nearer, as from a tree:
  // to the side along the level line from the box's middle, never under
  // the body
  const float over = local.z - (box.min.z - clearance);
  float from[2], half[2];
  for(int k = 0; k < 2; k++) {
    from[k] = local.at[k] - 0.5f * (box.min.at[k] + box.max.at[k]);
    half[k] = 0.5f * (box.max.at[k] - box.min.at[k]) + clearance;
  }
  if(std::fabs(from[0]) + std::fabs(from[1]) < 1e-6f) {
    from[0] = -1e-3f; // at the middle: behind it
  }
  float t = 1e30f;
  for(int k = 0; k < 2; k++) {
    if(std::fabs(from[k]) > 1e-9f) {
      t = std::min(t, half[k] / std::fabs(from[k]));
    }
  }
  const float side = (t - 1.f) * std::hypot(from[0], from[1]);
  if(over <= side) {
    local.z -= over;
  } else {
    for(int k = 0; k < 2; k++) {
      local.at[k] = 0.5f * (box.min.at[k] + box.max.at[k]) + t * from[k];
    }
  }
  ksl_product_dvf(&box.pose, &local, &point);
  return true;
}

bool shift::gui::Drone::OutOfBodies(ksl_vec3f_t& point) const {
  bool moved = false;
  if(distances_.body_clearance < 0.f) {
    return false; // not kept from the bodies
  }
  // a box pushed out of may be pushed into another: a few passes
  for(int pass = 0; pass < 4; pass++) {
    bool any = false;
    for(const BodyBox& box : bodies_) {
      any = OutOfBox(box, distances_.body_clearance, point) || any;
    }
    moved = moved || any;
    if(!any) {
      break;
    }
  }
  return moved;
}

void shift::gui::Drone::Reset(const ksl_vec3f_t& position,
                              const ksl_vec3f_t& velocity) {
  position_ = position;
  velocity_ = velocity;
  look_at_set_ = false;
}

ksl_vec3f_t shift::gui::Drone::Clear(const ksl_vec3f_t& goal,
                                     const GroundQuery& ground,
                                     const Obstacles& obstacles) const {
  ksl_vec3f_t clear = goal;
  for(int pass = 0; pass < 3; pass++) {
    float z;
    if(ground(clear.x, clear.y, z)) {
      clear.z = std::min(clear.z, z - clearance_);
    }
    // out of the trees: over the top or out to the side, the nearer
    obstacles.Visit(
      clear.x, clear.y, tree_margin_,
      [&](float x, float y, float radius, float top) {
        const float over = clear.z - (top - tree_margin_);
        if(over <= 0.f) {
          return; // above it
        }
        const float dx = clear.x - x, dy = clear.y - y;
        const float d = std::max(std::hypot(dx, dy), 1e-3f);
        const float side = radius + tree_margin_ - d;
        if(side <= 0.f) {
          return;
        }
        if(over <= side) {
          clear.z -= over;
        } else {
          clear.x += dx / d * side;
          clear.y += dy / d * side;
        }
      },
      tree_height_, clear.z - tree_margin_, clear.z + tree_margin_);
    // and out of the bodies, its camera clear of them
    ksl_vec3f_t camera = ksl_vec3f(clear.x, clear.y, clear.z + distances_.gimbal);
    if(OutOfBodies(camera)) {
      clear = ksl_vec3f(camera.x, camera.y, camera.z - distances_.gimbal);
    }
  }
  return clear;
}

ksl_vec3f_t shift::gui::Drone::Predict(
  float t, const ksl_vec3f_t& goal, const ksl_vec3f_t& goal_velocity,
  const ksl_vec3f_t& goal_acceleration) const {
  // the goal on its arc: at its speed, turning at the rate its acceleration
  // across its velocity turns it, w = (v x a) / |v|^2
  const float vx = goal_velocity.x, vy = goal_velocity.y;
  const float speed_squared = vx * vx + vy * vy;
  float along = t, across = 0.f;
  if(speed_squared > 1e-6f) {
    const float rate = std::clamp(
      (vx * goal_acceleration.y - vy * goal_acceleration.x) / speed_squared,
      -distances_.max_turn_rate, distances_.max_turn_rate);
    if(std::fabs(rate * t) > 1e-4f) {
      along = std::sin(rate * t) / rate;
      across = (1.f - std::cos(rate * t)) / rate;
    }
  }
  const float gx = goal.x + along * vx - across * vy;
  const float gy = goal.y + along * vy + across * vx;
  const float gz = goal.z + t * goal_velocity.z;
  // the drone's miss of the goal closed as the critically damped spring
  // closes it: e(t) = (e(0) (1 + w t) + e'(0) t) exp(-w t)
  const float w = distances_.natural_frequency;
  const float decay = std::exp(-w * t);
  ksl_vec3f_t at = ksl_vec3f(gx, gy, gz);
  for(int k = 0; k < 3; k++) {
    const float e = position_.at[k] - goal.at[k];
    const float r = velocity_.at[k] - goal_velocity.at[k];
    at.at[k] += (e * (1.f + w * t) + r * t) * decay;
  }
  return at;
}

ksl_vec3f_t shift::gui::Drone::Command(const ksl_vec3f_t& goal,
                                       const ksl_vec3f_t& goal_velocity,
                                       const ksl_vec3f_t& goal_acceleration,
                                       const ksl_vec3f_t& look_at,
                                       const GroundQuery& ground,
                                       const Obstacles& obstacles) const {
  const ksl_vec3f_t& p = position_;
  const ksl_vec3f_t& v = velocity_;
  ksl_vec3f_t target = goal;
  float z;
  // the ground on the way to the goal, and under where the drone is going:
  // over it, kClearance above
  ksl_vec3f_t way;
  ksl_subtract_vvf(&goal, &p, &way);
  const float length = ksl_vec3f_l2norm(&way);
  const int samples = std::min(int(length / distances_.path_spacing) + 1,
                               distances_.path_samples);
  for(int k = 1; k <= samples; k++) {
    const float f = float(k) / float(samples);
    if(ground(p.x + f * way.x, p.y + f * way.y, z)) {
      target.z = std::min(target.z, z - clearance_);
    }
  }
  // the way it will fly over the next kPreview seconds (Predict), every
  // kPreviewSpacing m along it and kCorridor to each side: over what stands
  // on it, raising the target, and the upward acceleration, more than the
  // spring's, that takes it kPassClearance over each before it gets there
  // (z down: the least c with q_z(t) + c t^2 / 2 <= top - kPassClearance,
  // where the spring alone would take it to q_z(t))
  float climb = 0.f;
  const float speed = std::hypot(v.x, v.y);
  const float goal_speed = std::hypot(goal_velocity.x, goal_velocity.y);
  if(std::max(speed, goal_speed) > distances_.preview_speed) {
    const float step =
      distances_.preview_spacing / std::max(speed, goal_speed);
    const int count = std::min(int(distances_.preview / step) + 1,
                               distances_.preview_samples);
    float last_x = p.x, last_y = p.y;
    float ux = speed > 0.f ? v.x / speed : goal_velocity.x / goal_speed;
    float uy = speed > 0.f ? v.y / speed : goal_velocity.y / goal_speed;
    for(int k = 1; k <= count; k++) {
      const float t = step * float(k);
      const ksl_vec3f_t q = Predict(t, goal, goal_velocity, goal_acceleration);
      const float cx = q.x, cy = q.y;
      const float dx = cx - last_x, dy = cy - last_y;
      const float d = std::hypot(dx, dy);
      if(d > 1e-3f) {
        ux = dx / d;
        uy = dy / d;
      }
      last_x = cx;
      last_y = cy;
      const float corridor = distances_.corridor;
      for(const float lateral : {0.f, -corridor, corridor}) {
        const float qx = cx - lateral * uy;
        const float qy = cy + lateral * ux;
        if(!ground(qx, qy, z)) {
          continue;
        }
        if(t <= distances_.ground_preview) {
          target.z = std::min(target.z, z - clearance_);
        }
        const float pass = z - pass_clearance_;
        climb = std::min(climb, 2.f * (pass - q.z) / (t * t));
      }
    }
  }
  // the point looked at in sight: the line to it kSightClearance over the
  // ground, less toward the point, which may be on it. The point no lower
  // than kSightClearance over the ground there (ahead of a body climbing a
  // road, at the body's height, it is under the road), and the line tested
  // over the first kSightShare of the way: nearer the point the clearance
  // asked of the drone grows as 1 / (1 - f), and a little ground there
  // would throw it up far over the body. The most the line of sight raises
  // it: to greatest_height over the point
  // looked at, or to the goal where that is higher; the ground and the trees
  // on its way above still raise it as far as they ask
  const float before_sight = target.z;
  ksl_vec3f_t seen = look_at;
  if(ground(look_at.x, look_at.y, z)) {
    seen.z = std::min(seen.z, z - sight_clearance_);
  }
  const float sight_share = distances_.sight_share;
  for(int k = 1; k <= distances_.sight_samples; k++) {
    const float f =
      sight_share * float(k) / float(distances_.sight_samples);
    if(ground(p.x + f * (seen.x - p.x), p.y + f * (seen.y - p.y), z)) {
      const float limit =
        (z - sight_clearance_ * (1.f - f) - f * seen.z) / (1.f - f);
      target.z = std::min(target.z, limit);
    }
  }
  // and over the trees the line crosses, as over the ground: where it leaves
  // each tree (the farthest it crosses it, no farther than kSightShare),
  // where it asks the most
  const float lx = seen.x - p.x, ly = seen.y - p.y;
  const float span = std::hypot(lx, ly);
  if(span > 1e-3f) {
    obstacles.Visit(
      p.x + 0.5f * lx, p.y + 0.5f * ly, 0.5f * span,
      [&](float x, float y, float radius, float top) {
        // |p + f l - c|^2 = r^2 in the plane
        const float ox = p.x - x, oy = p.y - y;
        const float a = lx * lx + ly * ly;
        const float b = 2.f * (ox * lx + oy * ly);
        const float c = ox * ox + oy * oy - radius * radius;
        const float discriminant = b * b - 4.f * a * c;
        if(discriminant <= 0.f) {
          return;
        }
        const float root = std::sqrt(discriminant);
        const float enters = (-b - root) / (2.f * a);
        const float leaves = (-b + root) / (2.f * a);
        if(leaves <= 0.f || enters >= sight_share) {
          return;
        }
        const float f = std::min(leaves, sight_share);
        const float limit =
          (top - sight_clearance_ * (1.f - f) - f * seen.z) / (1.f - f);
        target.z = std::min(target.z, limit);
      },
      // with profiles, as wide as the tree is between the heights of the
      // drone and the point (a line under a crown passes its trunk)
      tree_height_, std::min(p.z, seen.z) - sight_clearance_,
      std::max(p.z, seen.z));
  }
  if(distances_.greatest_height > 0.f) {
    const float ceiling = std::min(
      before_sight, std::min(goal.z, look_at.z - distances_.greatest_height));
    target.z = std::max(target.z, ceiling);
  }
  // the spring toward the target, the goal's velocity and acceleration fed
  // forward
  const float w = distances_.natural_frequency;
  ksl_vec3f_t a;
  for(int k = 0; k < 3; k++) {
    a.at[k] = w * w * (target.at[k] - p.at[k]) +
              2.f * w * (goal_velocity.at[k] - v.at[k]) +
              goal_acceleration.at[k];
  }
  // the ground right under it: up, harder the closer
  const float floor_frequency = distances_.floor_frequency;
  if(ground(p.x, p.y, z) && p.z > z - clearance_) {
    a.z -= floor_frequency * floor_frequency * (p.z - (z - clearance_)) +
           2.f * floor_frequency * std::max(v.z, 0.f);
  }
  // a hillside beside it: away from it, and up
  const float nearest_wall =
    distances_.wall_reach.empty() ? 1.f : distances_.wall_reach.front();
  for(const float r : distances_.wall_reach) {
    for(int k = 0; k < 8; k++) {
      const float angle = float(M_PI) * 0.25f * float(k);
      const float cx = std::cos(angle), cy = std::sin(angle);
      if(!ground(p.x + r * cx, p.y + r * cy, z)) {
        continue;
      }
      const float above = p.z + floor_ - z; // ground over the drone's level
      if(above > 0.f) {
        const float push = distances_.wall_gain * above * (nearest_wall / r);
        a.x -= push * cx;
        a.y -= push * cy;
        a.z -= 0.5f * push;
      }
    }
  }
  // the trees about it now and in half a second: away, and up over them
  for(const float t : distances_.tree_times) {
    const float qx = p.x + t * v.x, qy = p.y + t * v.y, qz = p.z + t * v.z;
    obstacles.Visit(qx, qy, tree_margin_,
                    [&](float x, float y, float radius, float top) {
                      if(qz < top - tree_margin_) {
                        return; // over it
                      }
                      const float dx = qx - x, dy = qy - y;
                      const float d = std::max(std::hypot(dx, dy), 1e-3f);
                      const float gap = d - radius;
                      if(gap >= tree_margin_) {
                        return;
                      }
                      const float s = std::min(
                        (tree_margin_ - gap) / std::max(tree_margin_, 1e-3f),
                        2.f);
                      a.x += distances_.tree_push * s * dx / d;
                      a.y += distances_.tree_push * s * dy / d;
                      a.z -= distances_.tree_climb * s;
                    },
                    tree_height_, qz - tree_margin_, qz + tree_margin_);
  }
  // no nearer the point looked at than least_distance, level: its speed
  // toward the point, relative to the point's (not the goal's, which flies
  // in toward it after the establishing shot), held to what it can shed at
  // kKeepBraking before it gets there, whatever else asks it in (the
  // acceleration out from the point no less than that takes), so that the
  // drone, flying after a body that slows, stops short of it rather than
  // carrying on into it; and pushed back out by a stiff spring where it is
  // nearer still
  if(distances_.least_distance > 0.f) {
    const float keep_frequency = distances_.keep_frequency;
    const float dx = p.x - look_at.x, dy = p.y - look_at.y;
    const float d = std::hypot(dx, dy);
    if(d > 1e-3f) {
      const float ux = dx / d, uy = dy / d;
      const float gap = d - distances_.least_distance;
      const float outward = (v.x - look_at_velocity_.x) * ux +
                            (v.y - look_at_velocity_.y) * uy;
      const float allowed =
        gap > 0.f ? std::sqrt(2.f * distances_.keep_braking * gap) : 0.f;
      float least = distances_.keep_gain * (-allowed - outward);
      if(gap < 0.f) {
        least -= keep_frequency * keep_frequency * gap;
      }
      const float along = a.x * ux + a.y * uy;
      if(along < least) {
        a.x += (least - along) * ux;
        a.y += (least - along) * uy;
      }
    }
  }
  // the climb first: what the way ahead asks for, the rest of the
  // acceleration across; where it cannot climb in time, it also brakes, to
  // reach the obstacle later
  a.z += climb;
  const float most = distances_.max_acceleration;
  if(a.z < -most) {
    const float brake = std::min(speed, most * distances_.brake_share);
    a.z = -std::sqrt(most * most - brake * brake);
    a.x = speed > 0.f ? -brake * v.x / speed : 0.f;
    a.y = speed > 0.f ? -brake * v.y / speed : 0.f;
    return a;
  }
  const float across = std::hypot(a.x, a.y);
  const float budget =
    std::sqrt(std::max(most * most - a.z * a.z, 0.f));
  if(across > budget) {
    a.x *= budget / across;
    a.y *= budget / across;
  }
  return a;
}

void shift::gui::Drone::Fly(float time, const ksl_vec3f_t& goal,
                            const ksl_vec3f_t& goal_velocity,
                            const ksl_vec3f_t& goal_acceleration,
                            const ksl_vec3f_t& look_at,
                            const GroundQuery& ground,
                            const Obstacles& obstacles) {
  if(time <= 0.f) {
    return;
  }
  if(look_at_set_) {
    const float blend = 1.f - std::exp(-time / distances_.look_at_lag);
    for(int k = 0; k < 3; k++) {
      look_at_velocity_.at[k] +=
        blend * ((look_at.at[k] - look_at_.at[k]) / time -
                 look_at_velocity_.at[k]);
    }
  } else {
    // not known yet: taken as still, the safer for least_distance
    look_at_velocity_ = ksl_vec3f(0.f, 0.f, 0.f);
    look_at_set_ = true;
  }
  look_at_ = look_at;
  const int steps = std::max(int(std::ceil(time / distances_.step)), 1);
  const float h = time / float(steps);
  for(int n = 1; n <= steps; n++) {
    const ksl_vec3f_t before = position_;
    // the goal where it is at this step, and its velocity then, from the
    // end of the time back: x(t - u) = x - u v + u^2 a / 2, v(t - u) =
    // v - u a
    const float u = time - h * float(n);
    ksl_vec3f_t at = goal, moving = goal_velocity;
    ksl_axpy_vvf(-u, &goal_velocity, &at);
    ksl_axpy_vvf(0.5f * u * u, &goal_acceleration, &at);
    ksl_axpy_vvf(-u, &goal_acceleration, &moving);
    const ksl_vec3f_t clear = Clear(at, ground, obstacles);
    const ksl_vec3f_t a = Command(clear, moving, goal_acceleration, look_at,
                                  ground, obstacles);
    ksl_axpy_vvf(h, &a, &velocity_);
    const float speed = ksl_vec3f_l2norm(&velocity_);
    if(speed > distances_.max_speed) {
      ksl_vec3f_scale(&velocity_, distances_.max_speed / speed);
    }
    ksl_axpy_vvf(h, &velocity_, &position_);
    // never into the ground: up over it where it rises gradually, and
    // stopped at it where it rises as a wall
    float z, z_before;
    if(ground(position_.x, position_.y, z) && position_.z > z - floor_) {
      if(ground(before.x, before.y, z_before) && z < z_before - distances_.step_up) {
        position_.x = before.x;
        position_.y = before.y;
        velocity_.x = 0.f;
        velocity_.y = 0.f;
        z = z_before;
      }
      if(position_.z > z - floor_) {
        position_.z = z - floor_;
        velocity_.z = std::min(velocity_.z, 0.f);
      }
    }
    // nor its camera near a tree: out over its top or to its side, the
    // nearer, kTreeCameraMargin from it, the velocity into it taken away
    obstacles.Visit(
      position_.x, position_.y, tree_camera_margin_,
      [&](float x, float y, float radius, float top) {
        const float over =
          position_.z + distances_.gimbal - (top - tree_camera_margin_);
        const float dx = position_.x - x, dy = position_.y - y;
        const float d = std::max(std::hypot(dx, dy), 1e-3f);
        const float side = radius + tree_camera_margin_ - d;
        if(over <= 0.f || side <= 0.f) {
          return;
        }
        if(over <= side) {
          position_.z -= over;
          velocity_.z = std::min(velocity_.z, 0.f);
        } else {
          const float nx = dx / d, ny = dy / d;
          position_.x += nx * side;
          position_.y += ny * side;
          const float in = velocity_.x * nx + velocity_.y * ny;
          if(in < 0.f) {
            velocity_.x -= in * nx;
            velocity_.y -= in * ny;
          }
        }
      },
      0.f, position_.z + distances_.gimbal - tree_camera_margin_,
      position_.z + distances_.gimbal + tree_camera_margin_);
    // nor its camera into a moving body: out of its box, the velocity into
    // it, relative to the goal's (that of the body followed, which it moves
    // with), taken away
    ksl_vec3f_t camera = get_camera();
    const ksl_vec3f_t was = camera;
    if(OutOfBodies(camera)) {
      ksl_vec3f_t out;
      ksl_subtract_vvf(&camera, &was, &out);
      const float length = ksl_vec3f_l2norm(&out);
      position_ = ksl_vec3f(camera.x, camera.y, camera.z - distances_.gimbal);
      if(length > 1e-6f) {
        ksl_vec3f_scale(&out, 1.f / length);
        ksl_vec3f_t relative;
        ksl_subtract_vvf(&velocity_, &moving, &relative);
        const float in = ksl_dot_vvf(&relative, &out);
        if(in < 0.f) {
          ksl_axpy_vvf(-in, &out, &velocity_);
        }
      }
    }
  }
}

} // namespace gui
} // namespace shift

void shift::gui::BuildLiquidSurface(const std::vector<float>& centers,
                                    float radius, const float* domain,
                                    LiquidSurface& out, float cell_size,
                                    int particles) {
  out.nx = out.ny = 0;
  out.cell = cell_size;
  out.least = std::max(particles, 1);
  out.z.clear();
  out.count.clear();
  const auto inside = [domain](const float* p) {
    return !domain || (p[0] >= domain[0] && p[0] <= domain[1] &&
                       p[1] >= domain[2] && p[1] <= domain[3] &&
                       p[2] <= domain[4]);
  };
  float lo[2] = {1e30f, 1e30f}, hi[2] = {-1e30f, -1e30f};
  for(size_t k = 0; k + 3 < centers.size(); k += 4) {
    const float* p = &centers[k];
    if(!inside(p)) {
      continue;
    }
    for(int c = 0; c < 2; c++) {
      lo[c] = std::min(lo[c], p[c]);
      hi[c] = std::max(hi[c], p[c]);
    }
  }
  if(!(hi[0] >= lo[0])) {
    return;
  }
  out.x0 = lo[0];
  out.y0 = lo[1];
  out.nx = int((hi[0] - lo[0]) / out.cell) + 1;
  out.ny = int((hi[1] - lo[1]) / out.cell) + 1;
  const size_t cells = size_t(out.nx) * size_t(out.ny);
  const size_t n = size_t(out.least);
  // the n highest tops in each cell, highest first: the surface is the
  // lowest of them, so that fewer than n drops over the water do not
  // raise it
  std::vector<float> tops(cells * n, 1e30f);
  out.count.assign(cells, 0);
  for(size_t k = 0; k + 3 < centers.size(); k += 4) {
    const float* p = &centers[k];
    if(!inside(p)) {
      continue;
    }
    const int i =
      std::min(int((p[0] - out.x0) / out.cell), out.nx - 1);
    const int j =
      std::min(int((p[1] - out.y0) / out.cell), out.ny - 1);
    const size_t cell = size_t(j) * size_t(out.nx) + size_t(i);
    float top = p[2] - radius;
    float* kept = &tops[cell * n];
    for(size_t m = 0; m < n; m++) {
      if(top < kept[m]) {
        std::swap(top, kept[m]);
      }
    }
    out.count[cell]++;
  }
  out.z.resize(cells);
  for(size_t cell = 0; cell < cells; cell++) {
    out.z[cell] = tops[cell * n + n - 1];
  }
}

bool shift::gui::LiquidSurfaceZ(const LiquidSurface& surface, float x,
                                float y, float& z) {
  if(surface.nx == 0) {
    return false;
  }
  const int i = int(std::floor((x - surface.x0) / surface.cell));
  const int j = int(std::floor((y - surface.y0) / surface.cell));
  if(i < 0 || j < 0 || i >= surface.nx || j >= surface.ny) {
    return false;
  }
  const size_t cell = size_t(j) * size_t(surface.nx) + size_t(i);
  if(surface.count[cell] < surface.least) {
    return false;
  }
  z = surface.z[cell];
  return true;
}
