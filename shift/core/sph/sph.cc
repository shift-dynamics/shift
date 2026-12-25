#include "shift/core/sph/sph.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

#include "shift/core/checkpoint.h"
#include "shift/core/exception.h"

namespace shift {
namespace core {
namespace sph {

/* the rotation vector of a rotation matrix (columns, R[3 c + r]), and the
matrix of a rotation vector */
static std::array<double, 3> RotationVector(const std::array<double, 9>& R) {
  auto at = [&](int r, int c) { return R[3 * c + r]; };
  const double trace = at(0, 0) + at(1, 1) + at(2, 2);
  const double c = std::clamp(0.5 * (trace - 1.0), -1.0, 1.0);
  const double angle = std::acos(c);
  const std::array<double, 3> axis = {at(2, 1) - at(1, 2), at(0, 2) - at(2, 0),
                                      at(1, 0) - at(0, 1)};
  if(angle < 1e-6) {
    /* R = I + [phi]x to first order */
    return {0.5 * axis[0], 0.5 * axis[1], 0.5 * axis[2]};
  }
  const double s = std::sin(angle);
  if(s > 1e-6) {
    const double f = angle / (2.0 * s);
    return {f * axis[0], f * axis[1], f * axis[2]};
  }
  /* near pi: the axis from the diagonal */
  std::array<double, 3> u;
  for(int k = 0; k < 3; k++) {
    u[k] = std::sqrt(std::max(0.0, 0.5 * (at(k, k) + 1.0)));
  }
  const int big = u[0] >= u[1] && u[0] >= u[2] ? 0 : (u[1] >= u[2] ? 1 : 2);
  for(int k = 0; k < 3; k++) {
    if(k != big) {
      u[k] = (at(k, big) + at(big, k)) / (4.0 * u[big]);
    }
  }
  return {angle * u[0], angle * u[1], angle * u[2]};
}

static std::array<double, 9> RotationMatrix(const std::array<double, 3>& phi) {
  const double angle =
    std::sqrt(phi[0] * phi[0] + phi[1] * phi[1] + phi[2] * phi[2]);
  /* R = I + a [phi]x + b [phi]x^2 */
  double a = 1.0, b = 0.5;
  if(angle > 1e-8) {
    a = std::sin(angle) / angle;
    b = (1.0 - std::cos(angle)) / (angle * angle);
  }
  const double k[3][3] = {{0.0, -phi[2], phi[1]},
                          {phi[2], 0.0, -phi[0]},
                          {-phi[1], phi[0], 0.0}};
  std::array<double, 9> R;
  for(int r = 0; r < 3; r++) {
    for(int c = 0; c < 3; c++) {
      double k2 = 0.0;
      for(int m = 0; m < 3; m++) {
        k2 += k[r][m] * k[m][c];
      }
      R[3 * c + r] = (r == c ? 1.0 : 0.0) + a * k[r][c] + b * k2;
    }
  }
  return R;
}

/* A B, and A B^T, of rotations as columns */
static std::array<double, 9> Multiply(const std::array<double, 9>& A,
                                      const std::array<double, 9>& B,
                                      bool transpose_b) {
  std::array<double, 9> C;
  for(int r = 0; r < 3; r++) {
    for(int c = 0; c < 3; c++) {
      double sum = 0.0;
      for(int m = 0; m < 3; m++) {
        sum += A[3 * m + r] * (transpose_b ? B[3 * m + c] : B[3 * c + m]);
      }
      C[3 * c + r] = sum;
    }
  }
  return C;
}

shift::core::sph::BodyPose
Interpolate(const BodyPose& a, const BodyPose& b,
            double duration, double s) {
  const double s2 = s * s, s3 = s2 * s;
  const double h00 = 2.0 * s3 - 3.0 * s2 + 1.0, h10 = s3 - 2.0 * s2 + s;
  const double h01 = -2.0 * s3 + 3.0 * s2, h11 = s3 - s2;
  const double d00 = 6.0 * s2 - 6.0 * s, d10 = 3.0 * s2 - 4.0 * s + 1.0;
  const double d01 = -6.0 * s2 + 6.0 * s, d11 = 3.0 * s2 - 2.0 * s;
  /* the second derivatives, over s */
  const double e00 = 12.0 * s - 6.0, e10 = 6.0 * s - 4.0;
  const double e01 = 6.0 - 12.0 * s, e11 = 6.0 * s - 2.0;
  const double T = duration;
  BodyPose pose;
  const std::array<double, 3> theta =
    RotationVector(Multiply(b.R, a.R, true));
  std::array<double, 3> phi;
  for(int k = 0; k < 3; k++) {
    pose.t[k] = h00 * a.t[k] + h10 * T * a.v[k] + h01 * b.t[k] +
                h11 * T * b.v[k];
    pose.v[k] = T > 0.0 ? (d00 * a.t[k] + d01 * b.t[k]) / T + d10 * a.v[k] +
                            d11 * b.v[k]
                        : a.v[k];
    phi[k] = h10 * T * a.w[k] + h01 * theta[k] + h11 * T * b.w[k];
    pose.w[k] = T > 0.0 ? d10 * a.w[k] + d01 * theta[k] / T + d11 * b.w[k]
                        : a.w[k];
    /* the second derivative of the rotation vector, for the angular
    acceleration: exact for a turn about a fixed axis */
    pose.a[k] = T > 0.0 ? (e00 * a.t[k] + e01 * b.t[k]) / (T * T) +
                            (e10 * a.v[k] + e11 * b.v[k]) / T
                        : a.a[k];
    pose.alpha[k] = T > 0.0 ? (e10 * a.w[k] + e11 * b.w[k]) / T +
                                e01 * theta[k] / (T * T)
                            : a.alpha[k];
  }
  pose.R = Multiply(RotationMatrix(phi), a.R, false);
  return pose;
}

void shift::core::sph::Solver::SetBodyPaths(const std::vector<BodyPose>& start,
                                            const std::vector<BodyPose>& end,
                                            double t0, double t1) {
  if(start.size() != bodies_ || end.size() != bodies_) {
    throw shift::core::Exception("SPH: a path for each body is needed");
  }
  path_start_ = start;
  path_end_ = end;
  path_t0_ = t0;
  path_t1_ = t1;
}

void CheckpointState(shift::core::checkpoint::Archive& archive, State& state) {
  archive.Values("position", state.position);
  archive.Values("velocity", state.velocity);
  archive.Values("density", state.density);
  archive.Values("stress", state.stress);
  archive.Values("id", state.id);
  archive.Values("kind", state.kind);
  archive.Values("body_local", state.body_local);
  archive.Value("first_body_marker", state.first_body_marker);
  archive.Values("body_offsets", state.body_offsets);
  const size_t n = state.position.size();
  if(archive.is_loading() &&
     (state.velocity.size() != n || state.density.size() != n ||
      state.stress.size() != n || state.id.size() != n ||
      state.kind.size() != n)) {
    throw shift::core::Exception("SPH: the particles of the checkpoint " +
                                 archive.get_path() +
                                 " have arrays of different lengths");
  }
}

void shift::core::sph::Solver::Checkpoint(
  shift::core::checkpoint::Archive& archive) {
  const int version = archive.Version("sph::Solver", 3);
  uint64_t table_count = table_count_;
  archive.Value("table_count", table_count);
  if(archive.is_loading() && table_count != table_count_) {
    throw shift::core::Exception(
      "SPH: the solver was made for " + std::to_string(table_count_) +
      " particles and markers, the checkpoint " + archive.get_path() +
      " for " + std::to_string(table_count));
  }
  archive.Value("time", time_);
  archive.Values("path_start", path_start_);
  archive.Values("path_end", path_end_);
  archive.Value("path_t0", path_t0_);
  archive.Value("path_t1", path_t1_);
  if(archive.is_loading() &&
     ((!path_start_.empty() && path_start_.size() != bodies_) ||
      path_end_.size() != path_start_.size())) {
    throw shift::core::Exception("SPH: the checkpoint " + archive.get_path() +
                                 " has paths of another number of bodies");
  }
  /* the height grids and the walls; version 1 had none */
  if(version < 2) {
    return;
  }
  std::vector<HeightGrid> grids = height_grids_;
  std::vector<float> levels = height_levels_;
  std::vector<WallBox> walls = walls_;
  std::vector<uint32_t> moving = height_moving_;
  double t0 = height_t0_, t1 = height_t1_;
  archive.Values("height_grids", grids);
  archive.Values("height_levels", levels);
  archive.Values("walls", walls);
  archive.Values("height_moving", moving);
  archive.Value("height_t0", t0);
  archive.Value("height_t1", t1);
  if(archive.is_loading()) {
    if(!grids.empty()) {
      SetHeightGrids(grids, levels);
    }
    SetWalls(walls);
    const size_t nodes = height_levels_.size() / 2;
    for(uint32_t n : moving) {
      if(n >= nodes) {
        throw shift::core::Exception("SPH: the checkpoint " +
                                     archive.get_path() +
                                     " moves a node of no height grid");
      }
    }
    height_moving_ = moving;
    height_t0_ = t0;
    height_t1_ = t1;
  }
  /* the stable rate of the last substep, which sets the next substeps;
  version 2 had none, and its restart takes its first substeps as long as
  the settings allow */
  if(version < 3) {
    stable_rate_ = 0.0f;
    return;
  }
  archive.Value("stable_rate", stable_rate_);
}

void shift::core::sph::Solver::PosesAt(double time,
                                       std::vector<BodyPose>& poses) const {
  if(path_end_.empty()) {
    poses.clear();
    return;
  }
  if(!(path_t1_ > path_t0_)) {
    poses = path_end_;
    return;
  }
  const double duration = path_t1_ - path_t0_;
  const double s = (time - path_t0_) / duration;
  poses.resize(bodies_);
  for(size_t b = 0; b < bodies_; b++) {
    poses[b] = Interpolate(path_start_[b], path_end_[b], duration, s);
  }
}

void shift::core::sph::State::AddBodyMarker(const std::array<float, 3>& local,
                                            uint32_t body,
                                            const Material& properties,
                                            float spacing) {
  if(body_offsets.empty()) {
    first_body_marker = static_cast<uint32_t>(id.size());
    body_offsets.push_back(0);
  }
  const size_t bodies = body_offsets.size() - 1;
  if(body == bodies) {
    body_offsets.push_back(body_offsets.back()); // the next body
  } else if(body + 1 != bodies) {
    throw shift::core::Exception("SPH: the bodies' markers must be added in "
                                 "the order of the bodies, after the rest");
  }
  AddParticle(local, 0, properties, spacing);
  kind.back() = kMarker | (body + 1);
  body_local.push_back({local[0], local[1], local[2], 0.0f});
  body_offsets.back()++;
}

void CheckBodyMarkers(const State& state) {
  const size_t markers = state.body_local.size();
  const size_t bodies = state.body_count();
  bool valid = (markers == 0) == (bodies == 0) &&
               (bodies == 0 || state.body_offsets.back() == markers);
  for(size_t i = 0; valid && i < state.size(); i++) {
    const uint32_t kind = state.kind[i];
    const bool body = (kind & State::kMarker) && (kind & ~State::kMarker);
    const bool in_range = state.id[i] >= state.first_body_marker &&
                          state.id[i] - state.first_body_marker < markers;
    if(body != (in_range && bodies > 0)) {
      valid = false;
    } else if(body) {
      const uint32_t b = (kind & ~State::kMarker) - 1;
      const uint32_t slot = state.id[i] - state.first_body_marker;
      valid = b < bodies && slot >= state.body_offsets[b] &&
              slot < state.body_offsets[b + 1];
    }
  }
  if(!valid) {
    throw shift::core::Exception("SPH: the bodies' markers are not laid out "
                                 "by State::AddBodyMarker");
  }
}

void shift::core::sph::State::RemoveParticles(
  const std::vector<uint32_t>& ids) {
  if(ids.empty()) {
    return;
  }
  std::vector<uint32_t> sorted = ids;
  std::sort(sorted.begin(), sorted.end());
  size_t kept = 0, removed = 0;
  for(size_t k = 0; k < size(); k++) {
    if(std::binary_search(sorted.begin(), sorted.end(), id[k])) {
      if(kind[k] & kMarker) {
        throw shift::core::Exception("SPH: a marker cannot be removed");
      }
      removed++;
      continue;
    }
    if(kept != k) {
      position[kept] = position[k];
      velocity[kept] = velocity[k];
      density[kept] = density[k];
      stress[kept] = stress[k];
      id[kept] = id[k];
      kind[kept] = kind[k];
    }
    kept++;
  }
  if(removed != sorted.size()) {
    throw shift::core::Exception("SPH: a particle to remove is not there");
  }
  resize(kept);
}

size_t shift::core::sph::State::LiftParticles(
  const std::vector<RaisedColumns>& raised) {
  size_t lifted = 0;
  for(const RaisedColumns& r : raised) {
    if(r.columns.empty() || !(r.spacing > 0.0)) {
      continue;
    }
    std::vector<float> lattice(size_t(r.nx) * size_t(r.ny),
                               std::numeric_limits<float>::quiet_NaN());
    std::vector<float> bottoms;
    for(size_t c = 0; c < r.columns.size(); c++) {
      lattice[size_t(r.columns[c])] = r.surface[c];
    }
    if(r.under_only) {
      bottoms.assign(lattice.size(), std::numeric_limits<float>::quiet_NaN());
      for(size_t c = 0; c < r.columns.size() && c < r.bottom.size(); c++) {
        bottoms[size_t(r.columns[c])] = r.bottom[c];
      }
    }
    /* as sph_lift.comp computes it, in float */
    const float x0 = float(r.origin[0]), y0 = float(r.origin[1]);
    const float spacing = float(r.spacing);
    const float half = 0.5f * spacing;
    for(size_t k = 0; k < size(); k++) {
      if(kind[k] & kMarker) {
        continue;
      }
      std::array<float, 4>& p = position[k];
      const float u = std::floor((p[0] - x0) / spacing);
      const float v = std::floor((p[1] - y0) / spacing);
      if(!(u >= 0.f && v >= 0.f && u < float(r.nx) && v < float(r.ny))) {
        continue;
      }
      float surface = lattice[size_t(v) * size_t(r.nx) + size_t(u)];
      if(std::isnan(surface)) {
        continue;
      }
      const float top = surface - half;
      float deepest = top;
      if(r.under_only) {
        /* through the deepest markers of its own column and the eight
        around it: beside a rut's wall, over the markers of the rut next to
        it, a particle is not in the soil, though under the wall's */
        deepest = -std::numeric_limits<float>::infinity();
        const long iu = long(u), iv = long(v);
        for(long dv = -1; dv <= 1; dv++) {
          for(long du = -1; du <= 1; du++) {
            const long cu = iu + du, cv = iv + dv;
            if(cu < 0 || cv < 0 || cu >= long(r.nx) || cv >= long(r.ny)) {
              continue;
            }
            const float b = bottoms[size_t(cv) * size_t(r.nx) + size_t(cu)];
            if(!std::isnan(b)) {
              deepest = std::max(deepest, b);
            }
          }
        }
        if(!std::isfinite(deepest)) {
          continue;
        }
      }
      if(p[2] > deepest) {
        p[2] = top;
        velocity[k][2] = std::min(velocity[k][2], 0.f);
        lifted++;
      }
    }
  }
  return lifted;
}

/*!
In O(N + M) for N particles and M markers moved: the moved markers in a
table by id over the range of their ids, and each set of raised columns in
a table of its lattice.
*/
void shift::core::sph::State::MoveMarkers(
  const std::vector<uint32_t>& ids,
  const std::vector<std::array<float, 3>>& positions,
  const std::vector<RaisedColumns>& raised) {
  if(ids.size() != positions.size()) {
    throw shift::core::Exception("SPH: a position for each marker to move");
  }
  if(ids.empty()) {
    return;
  }
  /* the particles in the columns that rose, lifted out of them */
  LiftParticles(raised);
  /* the moved markers by id */
  const auto [lowest, highest] = std::minmax_element(ids.begin(), ids.end());
  std::vector<int64_t> table(size_t(*highest - *lowest) + 1, -1);
  for(size_t k = 0; k < ids.size(); k++) {
    table[size_t(ids[k] - *lowest)] = int64_t(k);
  }
  size_t moved = 0;
  for(size_t k = 0; k < size(); k++) {
    if(id[k] < *lowest || id[k] > *highest) {
      continue;
    }
    const int64_t m = table[size_t(id[k] - *lowest)];
    if(m < 0) {
      continue;
    }
    if(kind[k] != kMarker) {
      throw shift::core::Exception("SPH: only a fixed marker can be moved");
    }
    for(int c = 0; c < 3; c++) {
      position[k][c] = positions[size_t(m)][c];
      velocity[k][c] = 0.f;
    }
    moved++;
  }
  if(moved != ids.size()) {
    throw shift::core::Exception("SPH: a marker to move is not there");
  }
}

void shift::core::sph::State::resize(size_t n) {
  position.resize(n);
  velocity.resize(n);
  density.resize(n);
  stress.resize(n);
  id.resize(n);
  kind.resize(n);
}

void shift::core::sph::State::AddParticle(const std::array<float, 3>& x,
                                          uint32_t material,
                                          const Material& properties,
                                          float spacing) {
  const float mass = properties.density * spacing * spacing * spacing;
  position.push_back({x[0], x[1], x[2], mass});
  velocity.push_back({0.0f, 0.0f, 0.0f, 0.0f});
  density.push_back(properties.density);
  stress.push_back({0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f});
  id.push_back(static_cast<uint32_t>(id.size()));
  kind.push_back(material);
}

size_t shift::core::sph::State::AddLiquidBox(
  const std::array<double, 3>& min, const std::array<double, 3>& max,
  uint32_t material, const Material& properties, const Settings& settings) {
  const double s = settings.spacing;
  long n[3];
  for(int a = 0; a < 3; a++) {
    n[a] = static_cast<long>(std::floor((max[a] - min[a]) / s + 1e-6));
    if(n[a] < 1) {
      throw shift::core::Exception("SPH: a box of liquid is thinner than the "
                                   "spacing");
    }
  }
  const size_t first = size();
  const std::array<double, 3> g = {settings.gravity[0], settings.gravity[1],
                                   settings.gravity[2]};
  const double g_norm = std::sqrt(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]);
  double top = std::numeric_limits<double>::infinity();
  for(long k = 0; k < n[2]; k++) {
    for(long j = 0; j < n[1]; j++) {
      for(long i = 0; i < n[0]; i++) {
        const double x[3] = {min[0] + (i + 0.5) * s, min[1] + (j + 0.5) * s,
                             min[2] + (k + 0.5) * s};
        AddParticle({static_cast<float>(x[0]), static_cast<float>(x[1]),
                     static_cast<float>(x[2])},
                    material, properties, static_cast<float>(s));
        if(g_norm > 0.0) {
          top = std::min(top, (g[0] * x[0] + g[1] * x[1] + g[2] * x[2]) /
                                g_norm);
        }
      }
    }
  }
  if(!(g_norm > 0.0) || !properties.fluid) {
    return size() - first;
  }
  const double rho0 = properties.density;
  const double c = settings.sound_speed;
  const double b = rho0 * c * c / 7.0;
  for(size_t p = first; p < size(); p++) {
    const std::array<float, 4>& x = position[p];
    const double depth =
      (g[0] * x[0] + g[1] * x[1] + g[2] * x[2]) / g_norm - top + 0.5 * s;
    const double pressure = rho0 * g_norm * depth;
    const double rho = rho0 * std::pow(1.0 + pressure / b, 1.0 / 7.0);
    density[p] = static_cast<float>(rho);
    position[p][3] = static_cast<float>(rho * s * s * s);
    for(int k = 0; k < 3; k++) {
      stress[p][k] = static_cast<float>(-pressure);
    }
  }
  return size() - first;
}

void shift::core::sph::State::AddMarker(const std::array<float, 3>& x,
                                        const Material& properties,
                                        float spacing) {
  AddParticle(x, 0, properties, spacing);
  kind.back() = kMarker;
}

long shift::core::sph::State::Find(uint32_t wanted) const {
  for(size_t k = 0; k < id.size(); k++) {
    if(id[k] == wanted) {
      return static_cast<long>(k);
    }
  }
  return -1;
}

float Absorbing(const Settings& settings, float x, float y, float dt) {
  const float w = settings.absorbing_width;
  if(!(w > 0.0f) || !(settings.absorbing_rate > 0.0f)) {
    return 1.0f;
  }
  const std::array<float, 4>& b = settings.absorbing_box;
  const float inward =
    std::min(std::min(x - b[0], b[1] - x), std::min(y - b[2], b[3] - y));
  const float depth = std::clamp(1.0f - inward / w, 0.0f, 1.0f);
  return std::exp(-settings.absorbing_rate * depth * depth * dt);
}

/* Wendland C2 in 3D: W = 21 / (16 pi h^3) (1 - q/2)^4 (2 q + 1), q = r / h */
float Kernel(float r, float h) {
  const float q = r / h;
  if(q >= 2.0f) {
    return 0.0f;
  }
  const float a = 1.0f - 0.5f * q;
  const float a2 = a * a;
  return 21.0f / (16.0f * 3.14159265f * h * h * h) * a2 * a2 * (2.0f * q + 1.0f);
}

float KernelDerivative(float r, float h) {
  const float q = r / h;
  if(q >= 2.0f) {
    return 0.0f;
  }
  const float a = 1.0f - 0.5f * q;
  return 21.0f / (16.0f * 3.14159265f * h * h * h) * (-5.0f * q) * a * a * a /
         h;
}

void Travel(const std::array<float, 3>& start,
            const std::array<float, 3>& target, float t0, float duration,
            float t_begin, float t_end, std::array<float, 4>& position,
            std::array<float, 4>& velocity) {
  /* the substep begins more than half of itself before the way's end, so
  that the rounding of the times does not add a substep to the way */
  const bool moving =
    duration > 0.0f && t_begin - t0 < duration - 0.5f * (t_end - t_begin);
  const float s =
    duration > 0.0f ? std::min(1.0f, std::max(0.0f, (t_end - t0) / duration))
                    : 1.0f;
  for(int k = 0; k < 3; k++) {
    const float d = target[k] - start[k];
    /* at the end of the way exactly there */
    position[k] = s < 1.0f ? start[k] + d * s : target[k];
    velocity[k] = moving ? d / duration : 0.0f;
  }
}

float StableStep(const Settings& settings,
                 const std::vector<Material>& materials) {
  float c = settings.sound_speed;
  if(!(c > 0.0f)) {
    for(const Material& m : materials) {
      if(m.fluid) {
        continue; // its sound speed is that of the settings
      }
      const float g = m.youngs_modulus / (2.0f * (1.0f + m.poisson_ratio));
      const float k = m.youngs_modulus / (3.0f * (1.0f - 2.0f * m.poisson_ratio));
      c = std::max(c, std::sqrt((k + 4.0f * g / 3.0f) / m.density));
    }
  }
  if(!(c > 0.0f)) {
    throw shift::core::Exception("SPH: no speed of sound");
  }
  return settings.cfl * settings.smoothing_ratio * settings.spacing / c;
}

float StableRate(const std::array<float, 8>& material, float density,
                 const float v[3], const float a[3], float h, float spray,
                 float cfl) {
  float c = material[3];
  if(material[7] > 0.0f) {
    const float ratio = density / material[0];
    c *= ratio * ratio * ratio;
  }
  const float speed = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
  const float acceleration = std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
  /* one that is not a number stays one */
  const float acoustic = (c + speed) / h, force = std::sqrt(acceleration / h);
  /* a spray particle's viscosity nu = alpha c h / 10 (Monaghan 2005): no
  longer than 0.125 h^2 / nu (Morris et al. 1997) */
  const float viscous = 0.8f * cfl * spray * c / h;
  const float most = std::max(acoustic, viscous);
  return most < force || std::isnan(force) ? force : most;
}

uint32_t HashTableSize(size_t count) {
  uint32_t size = 1024;
  while(size < 2 * count && size < (1u << 30)) {
    size <<= 1;
  }
  return size;
}

double shift::core::sph::Solver::get_stable_step() const {
  if(!std::isfinite(stable_rate_)) {
    throw shift::core::Exception(
      "SPH: a particle's acceleration or density is not finite");
  }
  if(!(stable_rate_ > 0.0f)) {
    return std::numeric_limits<double>::infinity();
  }
  return double(settings_.cfl) / double(stable_rate_);
}

long shift::core::sph::Solver::Advance(double duration) {
  if(!(duration > 0.0)) {
    return 0;
  }
  const double most =
    std::min(double(StableStep(settings_, materials_)), get_stable_step());
  const long steps = static_cast<long>(std::ceil(duration / most - 1e-9));
  const float dt = static_cast<float>(duration / double(steps));
  Steps(dt, steps);
  return steps;
}

std::vector<std::array<float, 8>> MaterialTable(
  const Settings& settings, const std::vector<Material>& materials) {
  std::vector<std::array<float, 8>> table;
  for(const Material& m : materials) {
    if(m.fluid) {
      if(!(m.density > 0.0f) || !(settings.sound_speed > 0.0f) ||
         m.viscosity < 0.0f || m.density_diffusion < 0.0f) {
        throw shift::core::Exception(
          "SPH: a liquid needs a positive density, a sound speed of the "
          "settings, and no negative viscosity or density diffusion");
      }
      const float c = settings.sound_speed;
      table.push_back({m.density, 0.0f, m.density * c * c / 7.0f, c, 0.0f,
                       m.density_diffusion, m.viscosity, 1.0f});
      continue;
    }
    if(!(m.density > 0.0f) || !(m.youngs_modulus > 0.0f) ||
       !(m.poisson_ratio >= 0.0f && m.poisson_ratio < 0.5f) ||
       !(m.friction_angle >= 0.0f && m.friction_angle < 1.5f) ||
       !(m.dilatancy_angle >= 0.0f && m.dilatancy_angle <= m.friction_angle) ||
       m.cohesion < 0.0f) {
      throw shift::core::Exception(
        "SPH: a material needs a positive density and Young's modulus, a "
        "Poisson's ratio from 0 to 0.5, a friction angle from 0 to 1.5 rad, "
        "a dilatancy angle from 0 to the friction angle and no negative "
        "cohesion");
    }
    const float g = m.youngs_modulus / (2.0f * (1.0f + m.poisson_ratio));
    const float k = m.youngs_modulus / (3.0f * (1.0f - 2.0f * m.poisson_ratio));
    const float c = settings.sound_speed > 0.0f
                      ? settings.sound_speed
                      : std::sqrt((k + 4.0f * g / 3.0f) / m.density);
    const float sp = std::sin(m.friction_angle);
    const float sq = std::sin(m.dilatancy_angle);
    const float root3 = std::sqrt(3.0f);
    table.push_back({m.density, g, k, c, 2.0f * sp / (root3 * (3.0f - sp)),
                     6.0f * m.cohesion * std::cos(m.friction_angle) /
                       (root3 * (3.0f - sp)),
                     2.0f * sq / (root3 * (3.0f - sq)), 0.0f});
  }
  return table;
}

std::array<int32_t, 3> Cell(const std::array<float, 4>& x,
                            float cell) {
  return {static_cast<int32_t>(std::floor(x[0] / cell)),
          static_cast<int32_t>(std::floor(x[1] / cell)),
          static_cast<int32_t>(std::floor(x[2] / cell))};
}

uint32_t CellHash(const std::array<int32_t, 3>& c,
                  uint32_t mask) {
  return ((static_cast<uint32_t>(c[0]) * 73856093u) ^
          (static_cast<uint32_t>(c[1]) * 19349663u) ^
          (static_cast<uint32_t>(c[2]) * 83492791u)) &
         mask;
}

} // namespace sph
} // namespace core
} // namespace shift

/* the level of the surface of a grid's cell (i, j) at grid coordinates u, v
(those of x, y in spacings from node (0, 0)), at the blend alpha, bilinear in
the cell even beyond its sides */
static float CellLevel(const shift::core::sph::HeightGrid& grid,
                       const float* levels, uint32_t i, uint32_t j, float u,
                       float v, float alpha) {
  const float s = u - float(i), t = v - float(j);
  const float* n00 = levels + grid.offset + 2 * (size_t(j) * grid.nx + i);
  const float* n10 = n00 + 2;
  const float* n01 = n00 + 2 * size_t(grid.nx);
  const float* n11 = n01 + 2;
  float z[2];
  for(int e = 0; e < 2; e++) {
    z[e] = (n00[e] * (1.0f - s) + n10[e] * s) * (1.0f - t) +
           (n01[e] * (1.0f - s) + n11[e] * s) * t;
  }
  return z[0] + alpha * (z[1] - z[0]);
}

/* the cell of a grid a point at grid coordinates u, v is in; false off the
grid */
static bool GridCell(const shift::core::sph::HeightGrid& grid, float u,
                     float v, uint32_t& i, uint32_t& j) {
  if(grid.nx < 2 || grid.ny < 2 ||
     !(u >= 0.0f && v >= 0.0f && u <= float(grid.nx - 1) &&
       v <= float(grid.ny - 1))) {
    return false;
  }
  i = std::min(static_cast<uint32_t>(u), grid.nx - 2);
  j = std::min(static_cast<uint32_t>(v), grid.ny - 2);
  return true;
}

bool shift::core::sph::HeightAt(const HeightGrid& grid, const float* levels,
                                float x, float y, float alpha, float& z,
                                float& z_x, float& z_y, float& z_alpha) {
  const float u = (x - grid.x0) * grid.inverse;
  const float v = (y - grid.y0) * grid.inverse;
  uint32_t i, j;
  if(!GridCell(grid, u, v, i, j)) {
    return false;
  }
  const float s = u - float(i), t = v - float(j);
  const float* n00 = levels + grid.offset + 2 * (size_t(j) * grid.nx + i);
  const float* n10 = n00 + 2;
  const float* n01 = n00 + 2 * size_t(grid.nx);
  const float* n11 = n01 + 2;
  float l[2], lx[2], ly[2];
  for(int e = 0; e < 2; e++) {
    l[e] = (n00[e] * (1.0f - s) + n10[e] * s) * (1.0f - t) +
           (n01[e] * (1.0f - s) + n11[e] * s) * t;
    lx[e] = ((n10[e] - n00[e]) * (1.0f - t) + (n11[e] - n01[e]) * t) *
            grid.inverse;
    ly[e] = ((n01[e] - n00[e]) * (1.0f - s) + (n11[e] - n10[e]) * s) *
            grid.inverse;
  }
  z = l[0] + alpha * (l[1] - l[0]);
  z_x = lx[0] + alpha * (lx[1] - lx[0]);
  z_y = ly[0] + alpha * (ly[1] - ly[0]);
  z_alpha = l[1] - l[0];
  return true;
}

/* the cubic c[0] + c[1] s + c[2] s^2 + c[3] s^3 */
static float Cubic(const float c[4], float s) {
  return c[0] + s * (c[1] + s * (c[2] + s * c[3]));
}

/* how far under the surface a point at z_a or z_b may be and be taken as on
it: 8 roundings of a float of the larger |z|, at least 1 m */
static float SurfaceTolerance(float z_a, float z_b) {
  return 8.0f * std::numeric_limits<float>::epsilon() *
         std::max(1.0f, std::max(std::fabs(z_a), std::fabs(z_b)));
}

/* the first fraction tau of the way from p0 to p1, while the blend goes
from alpha0 to alpha1, at which the point meets the surface of a grid: the
gap g(tau) = z_surface - z (z down, the liquid where g >= 0) turns negative;
-1 if it does not. In each cell the way crosses, g is a cubic in tau
(bilinear along a line, blended linearly in time): fitted through four of
its values, cut where it turns, and bisected in the first part whose ends
change sign. The fraction returned is on the liquid's side of the root.
A start under the surface, by the rounding of floats or under a surface
that rose, is no crossing: the point meets the surface only where the gap
turns from non-negative to below minus SurfaceTolerance, and Sweep's last
test lifts a point still under it at the end.
Taking such a start as a crossing, or the rounding of the gap along a short
part, would hold a point that leaves the surface in place, substep after
substep, whatever its velocity */
static float FirstCrossing(const shift::core::sph::HeightGrid& grid,
                           const float* levels, const float p0[3],
                           const float p1[3], float alpha0, float alpha1) {
  const float u0 = (p0[0] - grid.x0) * grid.inverse;
  const float v0 = (p0[1] - grid.y0) * grid.inverse;
  const float du = (p1[0] - p0[0]) * grid.inverse;
  const float dv = (p1[1] - p0[1]) * grid.inverse;
  /* where the way crosses the grid's lines, as fractions of it */
  float cuts[20];
  int n = 0;
  cuts[n++] = 0.0f;
  const float d[2] = {du, dv}, o[2] = {u0, v0};
  for(int a = 0; a < 2; a++) {
    if(d[a] == 0.0f) {
      continue;
    }
    const float lo = std::min(o[a], o[a] + d[a]);
    const float hi = std::max(o[a], o[a] + d[a]);
    for(float k = std::floor(lo) + 1.0f; k < hi && n < 18; k += 1.0f) {
      cuts[n++] = (k - o[a]) / d[a];
    }
  }
  cuts[n++] = 1.0f;
  std::sort(cuts, cuts + n);
  const float tolerance = SurfaceTolerance(p0[2], p1[2]);
  for(int piece = 0; piece + 1 < n; piece++) {
    const float ta = cuts[piece], tb = cuts[piece + 1];
    if(!(tb > ta)) {
      continue;
    }
    const float tm = 0.5f * (ta + tb);
    uint32_t i, j;
    if(!GridCell(grid, u0 + tm * du, v0 + tm * dv, i, j)) {
      continue;
    }
    float g[4];
    for(int k = 0; k < 4; k++) {
      const float tau = k == 3 ? tb : ta + (tb - ta) * float(k) / 3.0f;
      const float alpha = alpha0 + tau * (alpha1 - alpha0);
      const float z = p0[2] + tau * (p1[2] - p0[2]);
      g[k] = CellLevel(grid, levels, i, j, u0 + tau * du, v0 + tau * dv,
                       alpha) -
             z + tolerance;
    }
    /* the cubic in s = (tau - ta) / (tb - ta), from its forward
    differences at s = 0, 1/3, 2/3, 1 */
    const float d1 = g[1] - g[0];
    const float d2 = g[2] - 2.0f * g[1] + g[0];
    const float d3 = g[3] - 3.0f * g[2] + 3.0f * g[1] - g[0];
    const float c[4] = {g[0], 3.0f * d1 - 1.5f * d2 + d3,
                        4.5f * d2 - 4.5f * d3, 4.5f * d3};
    /* where it turns: 3 c3 s^2 + 2 c2 s + c1 = 0 */
    float split[4];
    int m = 0;
    split[m++] = 0.0f;
    const float qa = 3.0f * c[3], qb = 2.0f * c[2], qc = c[1];
    if(std::fabs(qa) > 1e-12f) {
      const float disc = qb * qb - 4.0f * qa * qc;
      if(disc >= 0.0f) {
        const float r = std::sqrt(disc);
        float s1 = (-qb - r) / (2.0f * qa), s2 = (-qb + r) / (2.0f * qa);
        if(s1 > s2) {
          std::swap(s1, s2);
        }
        if(s1 > 0.0f && s1 < 1.0f) {
          split[m++] = s1;
        }
        if(s2 > 0.0f && s2 < 1.0f) {
          split[m++] = s2;
        }
      }
    } else if(std::fabs(qb) > 1e-12f) {
      const float s1 = -qc / qb;
      if(s1 > 0.0f && s1 < 1.0f) {
        split[m++] = s1;
      }
    }
    split[m++] = 1.0f;
    for(int k = 0; k + 1 < m; k++) {
      float lo = split[k], hi = split[k + 1];
      if(!(Cubic(c, lo) >= 0.0f && Cubic(c, hi) < 0.0f)) {
        continue;
      }
      for(int it = 0; it < 32; it++) {
        const float mid = 0.5f * (lo + hi);
        if(Cubic(c, mid) >= 0.0f) {
          lo = mid;
        } else {
          hi = mid;
        }
      }
      return ta + lo * (tb - ta);
    }
  }
  return -1.0f;
}

/* the velocity v of a particle on the surface, its part into the surface
relative to the surface's own (z_t, along z) removed, the rest kept */
static void StopIntoSurface(float z_x, float z_y, float z_t,
                            std::array<float, 4>& v) {
  /* the normal out of the surface, into the liquid (z down) */
  const float norm = std::sqrt(z_x * z_x + z_y * z_y + 1.0f);
  const float n[3] = {z_x / norm, z_y / norm, -1.0f / norm};
  const float into = v[0] * n[0] + v[1] * n[1] + (v[2] - z_t) * n[2];
  if(into < 0.0f) {
    for(int k = 0; k < 3; k++) {
      v[k] -= into * n[k];
    }
  }
}

bool shift::core::sph::Sweep(const HeightGrid& grid, const float* levels,
                             float alpha0, float alpha1, float dt,
                             const std::array<float, 4>& start,
                             std::array<float, 4>& end,
                             std::array<float, 4>& v) {
  /* the surface's rate of rise, dz/dt = dz/dalpha dalpha/dt */
  const float rate = dt > 0.0f ? (alpha1 - alpha0) / dt : 0.0f;
  float p0[3] = {start[0], start[1], start[2]};
  float p1[3] = {end[0], end[1], end[2]};
  float a0 = alpha0;
  float left = 1.0f; // of the substep, from p0
  bool met = false;
  float z, z_x, z_y, z_a;
  for(int leg = 0; leg < 4; leg++) {
    const float tau = FirstCrossing(grid, levels, p0, p1, a0, alpha1);
    if(tau < 0.0f) {
      break;
    }
    met = true;
    float x[3];
    for(int k = 0; k < 3; k++) {
      x[k] = p0[k] + tau * (p1[k] - p0[k]);
    }
    const float alpha = a0 + tau * (alpha1 - a0);
    if(!HeightAt(grid, levels, x[0], x[1], alpha, z, z_x, z_y, z_a)) {
      break;
    }
    x[2] = std::min(x[2], z);
    StopIntoSurface(z_x, z_y, z_a * rate, v);
    left *= 1.0f - tau;
    for(int k = 0; k < 3; k++) {
      p0[k] = x[k];
      /* the rest of the substep with the velocity left, but for the last
      leg, which stops there */
      p1[k] = leg < 3 ? x[k] + left * dt * v[k] : x[k];
    }
    a0 = alpha;
  }
  /* on or above the surface at the substep's end, carried by it where it
  rose past; one within the tolerance of it is on it, and moves no faster
  into it than it */
  if(HeightAt(grid, levels, p1[0], p1[1], alpha1, z, z_x, z_y, z_a) &&
     p1[2] > z - SurfaceTolerance(p1[2], z)) {
    p1[2] = std::min(p1[2], z);
    StopIntoSurface(z_x, z_y, z_a * rate, v);
    met = true;
  }
  end[0] = p1[0];
  end[1] = p1[1];
  end[2] = p1[2];
  return met;
}

bool shift::core::sph::WallStop(const WallBox& box,
                                const std::array<float, 4>& start,
                                std::array<float, 4>& end,
                                std::array<float, 4>& v) {
  if(!(end[2] > box.top)) {
    return false;
  }
  bool met = false;
  const float lo[2] = {box.x0, box.y0}, hi[2] = {box.x1, box.y1};
  for(int a = 0; a < 2; a++) {
    if(start[a] >= lo[a] && end[a] < lo[a]) {
      end[a] = lo[a];
      v[a] = std::max(v[a], 0.0f);
      met = true;
    } else if(start[a] <= hi[a] && end[a] > hi[a]) {
      end[a] = hi[a];
      v[a] = std::min(v[a], 0.0f);
      met = true;
    }
  }
  return met;
}

void shift::core::sph::Solver::SetWalls(const std::vector<WallBox>& walls) {
  walls_ = walls;
  UploadWalls();
}

void shift::core::sph::Solver::SetHeightGrids(
  const std::vector<HeightGrid>& grids, const std::vector<float>& levels) {
  size_t nodes = 0;
  for(const HeightGrid& g : grids) {
    if(g.nx < 2 || g.ny < 2 || !(g.spacing > 0.0f) ||
       g.offset != 2 * nodes) {
      throw shift::core::Exception(
        "SPH: a height grid needs 2 by 2 nodes or more, a spacing, and its "
        "levels after those of the grids before it");
    }
    nodes += size_t(g.nx) * g.ny;
  }
  if(levels.size() != 2 * nodes) {
    throw shift::core::Exception("SPH: two levels per node of the height "
                                 "grids");
  }
  height_grids_ = grids;
  for(HeightGrid& g : height_grids_) {
    g.inverse = static_cast<float>(1.0 / double(g.spacing));
  }
  height_levels_ = levels;
  height_moving_.clear();
  height_t0_ = height_t1_ = time_;
  std::vector<uint32_t> all(nodes);
  for(size_t k = 0; k < nodes; k++) {
    all[k] = static_cast<uint32_t>(k);
  }
  UploadHeights(all);
}

void shift::core::sph::Solver::MoveHeights(const std::vector<uint32_t>& nodes,
                                           const std::vector<float>& levels,
                                           double t_begin, double t_end) {
  if(nodes.size() != levels.size()) {
    throw shift::core::Exception("SPH: a level for each node to move");
  }
  std::vector<uint32_t> changed;
  changed.reserve(height_moving_.size() + nodes.size());
  /* those of the last interval at its end */
  for(uint32_t n : height_moving_) {
    height_levels_[2 * size_t(n)] = height_levels_[2 * size_t(n) + 1];
    changed.push_back(n);
  }
  height_moving_.clear();
  for(size_t k = 0; k < nodes.size(); k++) {
    const size_t n = nodes[k];
    if(2 * n + 1 >= height_levels_.size()) {
      throw shift::core::Exception("SPH: a node of no height grid");
    }
    height_levels_[2 * n] = height_levels_[2 * n + 1];
    if(height_levels_[2 * n + 1] != levels[k]) {
      height_levels_[2 * n + 1] = levels[k];
      height_moving_.push_back(nodes[k]);
    }
    changed.push_back(nodes[k]);
  }
  height_t0_ = t_begin;
  height_t1_ = t_end;
  if(!changed.empty()) {
    UploadHeights(changed);
  }
}

float shift::core::sph::Solver::HeightBlend(double time) const {
  if(!(height_t1_ > height_t0_)) {
    return 1.0f;
  }
  const double a = (time - height_t0_) / (height_t1_ - height_t0_);
  return static_cast<float>(std::min(1.0, std::max(0.0, a)));
}

void shift::core::sph::Solver::SweepAll(
  double time, float dt, const std::vector<std::array<float, 4>>& start,
  std::vector<std::array<float, 4>>& end,
  std::vector<std::array<float, 4>>& v,
  const std::vector<uint32_t>& kind) const {
  if(height_grids_.empty() && walls_.empty()) {
    return;
  }
  const float a0 = HeightBlend(time), a1 = HeightBlend(time + dt);
  for(size_t i = 0; i < end.size(); i++) {
    if(kind[i] & State::kMarker) {
      continue;
    }
    /* the walls, the surfaces, the walls again for a leg along a surface
    that went past one, and on or above the surfaces where a wall put it */
    for(const WallBox& box : walls_) {
      WallStop(box, start[i], end[i], v[i]);
    }
    for(const HeightGrid& grid : height_grids_) {
      Sweep(grid, height_levels_.data(), a0, a1, dt, start[i], end[i], v[i]);
    }
    if(!walls_.empty()) {
      bool met = false;
      for(const WallBox& box : walls_) {
        met = WallStop(box, start[i], end[i], v[i]) || met;
      }
      if(met) {
        const std::array<float, 4> at = end[i];
        for(const HeightGrid& grid : height_grids_) {
          Sweep(grid, height_levels_.data(), a1, a1, dt, at, end[i], v[i]);
        }
      }
    }
  }
}
