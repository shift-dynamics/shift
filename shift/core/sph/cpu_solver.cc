#include "shift/core/sph/cpu_solver.h"

#include <algorithm>
#include <cmath>
#include <numeric>

#include "shift/core/checkpoint.h"
#include "shift/core/exception.h"

shift::core::sph::CpuSolver::CpuSolver(const Settings& settings,
                                       const std::vector<Material>& materials,
                                       const State& state,
                                       size_t table_count)
  : Solver(settings, materials, state.body_count(),
           table_count > 0 ? table_count : state.size()),
    state_(state) {
  CheckBodyMarkers(state);
  table_ = MaterialTable(settings, materials);
  impulse_.assign(6 * state.body_local.size(), 0.0f);
  for(uint32_t kind : state.kind) {
    if(!(kind & State::kMarker) && kind >= table_.size()) {
      throw shift::core::Exception("SPH: a particle of no material");
    }
  }
  h_ = settings.smoothing_ratio * settings.spacing;
  cell_ = 2.0f * h_;
  mask_ = HashTableSize(table_count_) - 1;
  uint32_t lowest = UINT32_MAX, highest = 0;
  for(size_t k = 0; k < state.size(); k++) {
    if(state.kind[k] == State::kMarker) {
      lowest = std::min(lowest, state.id[k]);
      highest = std::max(highest, state.id[k]);
    }
  }
  if(lowest != UINT32_MAX) {
    first_fixed_ = lowest;
    travel_slot_.assign(size_t(highest - lowest) + 1, -1);
  }
}

void shift::core::sph::CpuSolver::GetState(State& state) {
  state = state_;
}

void shift::core::sph::CpuSolver::RemoveParticles(
  const std::vector<uint32_t>& ids) {
  state_.RemoveParticles(ids);
}

void shift::core::sph::CpuSolver::MoveMarkers(
  const std::vector<uint32_t>& ids,
  const std::vector<std::array<float, 3>>& positions,
  const std::vector<RaisedColumns>& raised, double duration) {
  if(ids.size() != positions.size()) {
    throw shift::core::Exception("SPH: a position for each marker to move");
  }
  for(uint32_t id : ids) {
    if(id < first_fixed_ || id - first_fixed_ >= travel_slot_.size()) {
      throw shift::core::Exception("SPH: only a fixed marker can be moved");
    }
  }
  if(!(duration > 0.0)) {
    /* at once: no longer travelling */
    for(uint32_t id : ids) {
      const int32_t slot = travel_slot_[id - first_fixed_];
      if(slot >= 0) {
        travel_[size_t(slot)][7] = 0.0f;
      }
    }
    state_.MoveMarkers(ids, positions, raised);
    return;
  }
  state_.LiftParticles(raised);
  /* from where each is now */
  std::vector<int64_t> found(ids.size(), -1);
  std::vector<int64_t> index(travel_slot_.size(), -1);
  for(size_t k = 0; k < ids.size(); k++) {
    index[ids[k] - first_fixed_] = int64_t(k);
  }
  for(size_t i = 0; i < state_.size(); i++) {
    if(state_.kind[i] == State::kMarker && state_.id[i] >= first_fixed_ &&
       state_.id[i] - first_fixed_ < index.size()) {
      const int64_t k = index[state_.id[i] - first_fixed_];
      if(k >= 0) {
        found[size_t(k)] = int64_t(i);
      }
    }
  }
  const float t0 = static_cast<float>(time_);
  for(size_t k = 0; k < ids.size(); k++) {
    if(found[k] < 0) {
      throw shift::core::Exception("SPH: a marker to move is not there");
    }
    const std::array<float, 4>& p = state_.position[size_t(found[k])];
    int32_t& slot = travel_slot_[ids[k] - first_fixed_];
    if(slot < 0) {
      slot = static_cast<int32_t>(travel_.size());
      travel_.push_back({});
      travel_ids_.push_back(ids[k]);
    }
    travel_[size_t(slot)] = {p[0],
                             p[1],
                             p[2],
                             positions[k][0],
                             positions[k][1],
                             positions[k][2],
                             t0,
                             static_cast<float>(duration)};
  }
}

void shift::core::sph::CpuSolver::Checkpoint(
  shift::core::checkpoint::Archive& archive) {
  shift::core::sph::Solver::Checkpoint(archive);
  archive.Version("sph::CpuSolver", 1);
  std::vector<MarkerWay> ways;
  if(archive.is_saving()) {
    for(size_t k = 0; k < travel_ids_.size(); k++) {
      const std::array<float, 8>& t = travel_[k];
      ways.push_back({travel_ids_[k],
                      {t[0], t[1], t[2]},
                      {t[3], t[4], t[5]},
                      t[6],
                      t[7]});
    }
  }
  archive.Values("marker_ways", ways);
  if(archive.is_loading()) {
    travel_.clear();
    travel_ids_.clear();
    std::fill(travel_slot_.begin(), travel_slot_.end(), -1);
    for(const MarkerWay& way : ways) {
      if(way.id < first_fixed_ || way.id - first_fixed_ >= travel_slot_.size() ||
         travel_slot_[way.id - first_fixed_] >= 0) {
        throw shift::core::Exception(
          "SPH: the checkpoint " + archive.get_path() +
          " has a way of no fixed marker, or two of one");
      }
      travel_slot_[way.id - first_fixed_] =
        static_cast<int32_t>(travel_.size());
      travel_.push_back({way.start[0], way.start[1], way.start[2],
                         way.target[0], way.target[1], way.target[2], way.t0,
                         way.duration});
      travel_ids_.push_back(way.id);
    }
  }
}

void shift::core::sph::CpuSolver::TravelMarkers(float dt) {
  if(travel_ids_.empty()) {
    return;
  }
  const float t_begin = static_cast<float>(time_);
  const float t_end = static_cast<float>(time_ + dt);
  for(size_t i = 0; i < state_.size(); i++) {
    if(state_.kind[i] != State::kMarker || state_.id[i] < first_fixed_ ||
       state_.id[i] - first_fixed_ >= travel_slot_.size()) {
      continue;
    }
    const int32_t slot = travel_slot_[state_.id[i] - first_fixed_];
    if(slot < 0) {
      continue;
    }
    const std::array<float, 8>& t = travel_[size_t(slot)];
    if(!(t[7] > 0.0f)) {
      continue;
    }
    Travel({t[0], t[1], t[2]}, {t[3], t[4], t[5]}, t[6], t[7], t_begin,
           t_end, state_.position[i], state_.velocity[i]);
  }
  /* those that arrived travel no more */
  size_t kept = 0;
  for(size_t k = 0; k < travel_ids_.size(); k++) {
    const uint32_t id = travel_ids_[k];
    int32_t& slot = travel_slot_[id - first_fixed_];
    const std::array<float, 8> t = travel_[size_t(slot)];
    if(t[7] > 0.0f && t_begin - t[6] < t[7] - 0.5f * (t_end - t_begin)) {
      slot = static_cast<int32_t>(kept);
      travel_[kept] = t;
      travel_ids_[kept] = id;
      kept++;
    } else {
      slot = -1;
    }
  }
  travel_.resize(kept);
  travel_ids_.resize(kept);
}

size_t shift::core::sph::CpuSolver::LiftParticles(
  const std::vector<RaisedColumns>& raised) {
  return state_.LiftParticles(raised);
}

int shift::core::sph::CpuSolver::NeighborCells(const std::array<float, 4>& x,
                                               uint32_t hashes[27]) const {
  const std::array<int32_t, 3> c = Cell(x, cell_);
  int n = 0;
  for(int dz = -1; dz <= 1; dz++) {
    for(int dy = -1; dy <= 1; dy++) {
      for(int dx = -1; dx <= 1; dx++) {
        const uint32_t hash = CellHash({c[0] + dx, c[1] + dy, c[2] + dz}, mask_);
        bool seen = false;
        for(int k = 0; k < n; k++) {
          seen = seen || hashes[k] == hash;
        }
        if(!seen) {
          hashes[n++] = hash;
        }
      }
    }
  }
  return n;
}

void shift::core::sph::CpuSolver::ClearImpulses() {
  std::fill(impulse_.begin(), impulse_.end(), 0.0f);
}

void shift::core::sph::CpuSolver::GetImpulses(
  std::vector<std::array<double, 6>>& impulses) {
  const size_t n = state_.body_local.size();
  impulses.assign(bodies_, {0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
  for(size_t b = 0; b < bodies_; b++) {
    for(uint32_t m = state_.body_offsets[b]; m < state_.body_offsets[b + 1];
        m++) {
      for(int k = 0; k < 6; k++) {
        impulses[b][k] += impulse_[k * n + m];
      }
    }
  }
}

/* the bodies' markers on their poses, in float as the GPU's table (see
sph_bodies.comp) */
void shift::core::sph::CpuSolver::PlaceBodies() {
  PosesAt(time_, poses_);
  if(poses_.empty()) {
    return;
  }
  for(size_t i = 0; i < state_.size(); i++) {
    const uint32_t kind = state_.kind[i];
    if(!(kind & State::kMarker) || (kind & ~State::kMarker) == 0) {
      continue;
    }
    const BodyPose& pose = poses_[(kind & ~State::kMarker) - 1];
    float R[9], t[3], v[3], w[3];
    for(int k = 0; k < 9; k++) {
      R[k] = static_cast<float>(pose.R[k]);
    }
    for(int k = 0; k < 3; k++) {
      t[k] = static_cast<float>(pose.t[k]);
      v[k] = static_cast<float>(pose.v[k]);
      w[k] = static_cast<float>(pose.w[k]);
    }
    const std::array<float, 4>& l =
      state_.body_local[state_.id[i] - state_.first_body_marker];
    const float r[3] = {R[0] * l[0] + R[3] * l[1] + R[6] * l[2],
                        R[1] * l[0] + R[4] * l[1] + R[7] * l[2],
                        R[2] * l[0] + R[5] * l[1] + R[8] * l[2]};
    state_.position[i] = {r[0] + t[0], r[1] + t[1], r[2] + t[2],
                          state_.position[i][3]};
    state_.velocity[i] = {v[0] + (w[1] * r[2] - w[2] * r[1]),
                          v[1] + (w[2] * r[0] - w[0] * r[2]),
                          v[2] + (w[0] * r[1] - w[1] * r[0]), 0.0f};
  }
}

void shift::core::sph::CpuSolver::Sort() {
  const size_t n = state_.size();
  std::vector<uint32_t> hash(n);
  start_.assign(size_t(mask_) + 2, 0);
  for(size_t i = 0; i < n; i++) {
    hash[i] = CellHash(Cell(state_.position[i], cell_), mask_);
    start_[hash[i] + 1]++;
  }
  std::partial_sum(start_.begin(), start_.end(), start_.begin());
  std::vector<uint32_t> order(n);
  std::iota(order.begin(), order.end(), 0u);
  std::sort(order.begin(), order.end(), [&](uint32_t a, uint32_t b) {
    return hash[a] != hash[b] ? hash[a] < hash[b]
                              : state_.id[a] < state_.id[b];
  });
  sorted_.resize(n);
  for(size_t k = 0; k < n; k++) {
    const uint32_t i = order[k];
    sorted_.position[k] = state_.position[i];
    sorted_.velocity[k] = state_.velocity[i];
    sorted_.density[k] = state_.density[i];
    sorted_.stress[k] = state_.stress[i];
    sorted_.id[k] = state_.id[i];
    sorted_.kind[k] = state_.kind[i];
  }
}

/* the markers' stresses into state_, from the particles' new stresses and
densities around them, after Rates (Adami et al. 2012): sigma_w = (sum
sigma_f W - I ((g - a_w) . sum rho_f (x_w - x_f) W)) / sum W, with the
acceleration a_w of a body's marker, from its body's (Interpolate): a +
alpha x r + w x (w x r). From the stresses of the substep before, a marker
pushed less on a particle coming at it than on one leaving it, and a drop
left a wall 15 % faster than it came at 10 m/s */
void shift::core::sph::CpuSolver::Markers() {
  const State& s = sorted_;
  const std::array<float, 3>& g = settings_.gravity;
  uint32_t hashes[27];
  for(size_t i = 0; i < s.size(); i++) {
    if(!(s.kind[i] & State::kMarker)) {
      continue;
    }
    const std::array<float, 4>& xi = s.position[i];
    float g_w[3] = {g[0], g[1], g[2]};
    const uint32_t body = s.kind[i] & ~State::kMarker;
    if(body != 0 && !poses_.empty()) {
      const BodyPose& pose = poses_[body - 1];
      float r[3], wr[3], a[3];
      for(int k = 0; k < 3; k++) {
        r[k] = xi[k] - static_cast<float>(pose.t[k]);
      }
      const float w[3] = {static_cast<float>(pose.w[0]),
                          static_cast<float>(pose.w[1]),
                          static_cast<float>(pose.w[2])};
      const float al[3] = {static_cast<float>(pose.alpha[0]),
                           static_cast<float>(pose.alpha[1]),
                           static_cast<float>(pose.alpha[2])};
      wr[0] = w[1] * r[2] - w[2] * r[1];
      wr[1] = w[2] * r[0] - w[0] * r[2];
      wr[2] = w[0] * r[1] - w[1] * r[0];
      a[0] = static_cast<float>(pose.a[0]) + (al[1] * r[2] - al[2] * r[1]) +
             (w[1] * wr[2] - w[2] * wr[1]);
      a[1] = static_cast<float>(pose.a[1]) + (al[2] * r[0] - al[0] * r[2]) +
             (w[2] * wr[0] - w[0] * wr[2]);
      a[2] = static_cast<float>(pose.a[2]) + (al[0] * r[1] - al[1] * r[0]) +
             (w[0] * wr[1] - w[1] * wr[0]);
      for(int k = 0; k < 3; k++) {
        g_w[k] -= a[k];
      }
    }
    float weight = 0.0f, head = 0.0f, apex = 0.0f;
    bool cone = true;
    float sigma[6] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    const int cells = NeighborCells(xi, hashes);
    for(int c = 0; c < cells; c++) {
      for(uint32_t j = start_[hashes[c]]; j < start_[hashes[c] + 1]; j++) {
        if(s.kind[j] & State::kMarker) {
          continue;
        }
        const float dx = xi[0] - s.position[j][0];
        const float dy = xi[1] - s.position[j][1];
        const float dz = xi[2] - s.position[j][2];
        const float r = std::sqrt(dx * dx + dy * dy + dz * dz);
        const float w = Kernel(r, h_);
        if(w == 0.0f) {
          continue;
        }
        weight += w;
        for(int k = 0; k < 6; k++) {
          sigma[k] += state_.stress[j][k] * w;
        }
        head += state_.density[j] *
                (g_w[0] * dx + g_w[1] * dy + g_w[2] * dz) * w;
        const std::array<float, 8>& m = table_[s.kind[j]];
        if(m[7] > 0.0f) {
          /* a liquid: its apex is zero mean stress, no tension */
        } else if(m[4] > 0.0f) {
          apex += m[5] / m[4] / 3.0f * w;
        } else {
          cone = false;
        }
      }
    }
    std::array<float, 8>& out = state_.stress[i];
    for(int k = 0; k < 8; k++) {
      out[k] = 0.0f;
    }
    if(weight > 0.0f) {
      for(int k = 0; k < 6; k++) {
        out[k] = sigma[k] / weight;
      }
      for(int k = 0; k < 3; k++) {
        out[k] -= head / weight;
      }
      /* no more tension than the soil around it carries, the apex of its
      cone: above the soil, the head would put the marker in tension and
      pull the soil to it */
      const float excess = (out[0] + out[1] + out[2]) / 3.0f - apex / weight;
      if(cone && excess > 0.0f) {
        for(int k = 0; k < 3; k++) {
          out[k] -= excess;
        }
      }
    }
  }
}

/* the density and stress rates, and the return to the Drucker-Prager cone,
into state_ */
void shift::core::sph::CpuSolver::Rates(float dt) {
  const State& s = sorted_;
  const size_t n = s.size();
  state_.resize(n);
  spray_.assign(n, 0);
  uint32_t hashes[27];
  for(size_t i = 0; i < n; i++) {
    state_.density[i] = s.density[i];
    state_.stress[i] = s.stress[i];
    if(s.kind[i] & State::kMarker) {
      continue;
    }
    float sum = s.position[i][3] / s.density[i] * Kernel(0.0f, h_);
    const std::array<float, 4>& xi = s.position[i];
    const std::array<float, 4>& vi = s.velocity[i];
    float drho = 0.0f, diffusion = 0.0f;
    float l[3][3] = {{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}};
    const std::array<float, 8>& m = table_[s.kind[i]];
    const bool fluid = m[7] > 0.0f;
    const int cells = NeighborCells(xi, hashes);
    for(int c = 0; c < cells; c++) {
      for(uint32_t j = start_[hashes[c]]; j < start_[hashes[c] + 1]; j++) {
        if(j == i) {
          continue;
        }
        const float dx = xi[0] - s.position[j][0];
        const float dy = xi[1] - s.position[j][1];
        const float dz = xi[2] - s.position[j][2];
        const float r = std::sqrt(dx * dx + dy * dy + dz * dz);
        if(!(r < 2.0f * h_) || r < 1e-6f * h_) {
          continue;
        }
        const float f = KernelDerivative(r, h_) / r;
        const float grad[3] = {f * dx, f * dy, f * dz};
        /* a wall's velocity is 0, a body's its own */
        const float vj[3] = {s.velocity[j][0], s.velocity[j][1],
                             s.velocity[j][2]};
        const float mj = s.position[j][3];
        sum += mj / s.density[j] * Kernel(r, h_);
        const float dv[3] = {vi[0] - vj[0], vi[1] - vj[1], vi[2] - vj[2]};
        drho += mj * (dv[0] * grad[0] + dv[1] * grad[1] + dv[2] * grad[2]);
        const float volume = mj / s.density[j];
        for(int a = 0; a < 3; a++) {
          for(int b = 0; b < 3; b++) {
            l[a][b] -= volume * dv[a] * grad[b];
          }
        }
        /* delta-SPH: psi_ij . grad_i W V_j, psi_ij = 2 (rho_j - rho_i -
        rho^H_ji) (x_j - x_i) / r^2, among the liquid's particles, less the
        difference of the hydrostatic densities, rho^H_ji = rho0 ((1 + rho0
        g . (x_j - x_i) / B)^(1/7) - 1), so that the diffusion leaves water
        at rest at rest (Fourtakas et al. 2019) */
        if(fluid && s.kind[j] == s.kind[i]) {
          const std::array<float, 3>& g = settings_.gravity;
          const float head = -(g[0] * dx + g[1] * dy + g[2] * dz);
          const float hydrostatic =
            m[0] * (std::pow(1.0f + m[0] * head / m[2], 1.0f / 7.0f) - 1.0f);
          diffusion -=
            2.0f * (s.density[j] - s.density[i] - hydrostatic) * f * volume;
        }
      }
    }
    /* spray: its kernel sum over the particles and markers around it,
    itself included, below spray_kernel_sum (Settings) */
    spray_[i] = fluid && sum < settings_.spray_kernel_sum;
    if(fluid) {
      /* Tait's pressure of the new density, and the viscous stress of the
      deviatoric strain rate */
      const float rho0 = m[0], delta = m[5], mu = m[6];
      const float rho =
        std::max(s.density[i] + dt * (drho + delta * h_ * m[3] * diffusion),
                 rho0);
      const float ratio = rho / rho0, r2 = ratio * ratio;
      const float p = m[2] * (r2 * r2 * r2 * ratio - 1.0f);
      const float d[6] = {l[0][0], l[1][1], l[2][2], 0.5f * (l[0][1] + l[1][0]),
                          0.5f * (l[1][2] + l[2][1]), 0.5f * (l[2][0] + l[0][2])};
      const float third = (d[0] + d[1] + d[2]) / 3.0f;
      for(int k = 0; k < 3; k++) {
        state_.stress[i][k] = -p + 2.0f * mu * (d[k] - third);
        state_.stress[i][3 + k] = 2.0f * mu * d[3 + k];
      }
      state_.density[i] = rho;
      continue;
    }
    const float shear = m[1], bulk = m[2], alpha = m[4], k_c = m[5],
                beta = m[6];
    /* strain rate and spin */
    float e[3][3], w[3][3];
    for(int a = 0; a < 3; a++) {
      for(int b = 0; b < 3; b++) {
        e[a][b] = 0.5f * (l[a][b] + l[b][a]);
        w[a][b] = 0.5f * (l[a][b] - l[b][a]);
      }
    }
    const std::array<float, 8>& t = s.stress[i];
    const float sig[3][3] = {{t[0], t[3], t[5]}, {t[3], t[1], t[4]},
                             {t[5], t[4], t[2]}};
    const float trace = e[0][0] + e[1][1] + e[2][2];
    float rate[3][3];
    for(int a = 0; a < 3; a++) {
      for(int b = 0; b < 3; b++) {
        /* sigma w^T + w sigma */
        float jaumann = 0.0f;
        for(int k = 0; k < 3; k++) {
          jaumann += sig[a][k] * w[b][k] + w[a][k] * sig[k][b];
        }
        rate[a][b] = jaumann + 2.0f * shear * e[a][b];
      }
      rate[a][a] += (bulk - 2.0f * shear / 3.0f) * trace;
    }
    float out[6] = {t[0] + dt * rate[0][0], t[1] + dt * rate[1][1],
                    t[2] + dt * rate[2][2], t[3] + dt * rate[0][1],
                    t[4] + dt * rate[1][2], t[5] + dt * rate[2][0]};
    /* the return to the cone */
    const float i1 = out[0] + out[1] + out[2];
    const float mean = i1 / 3.0f;
    const float s0 = out[0] - mean, s1 = out[1] - mean, s2 = out[2] - mean;
    const float j2 = 0.5f * (s0 * s0 + s1 * s1 + s2 * s2) +
                     out[3] * out[3] + out[4] * out[4] + out[5] * out[5];
    const float root = std::sqrt(j2);
    const float yield = alpha * i1 + root - k_c;
    if(yield > 0.0f) {
      const float lambda = yield / (shear + 9.0f * bulk * alpha * beta);
      const float reduced = root - shear * lambda;
      if(reduced <= 0.0f && alpha > 0.0f) {
        /* to the apex */
        const float apex = k_c / alpha / 3.0f;
        out[0] = out[1] = out[2] = apex;
        out[3] = out[4] = out[5] = 0.0f;
      } else {
        const float scale = reduced > 0.0f ? reduced / root : 0.0f;
        const float new_mean = (i1 - 9.0f * bulk * beta * lambda) / 3.0f;
        out[0] = s0 * scale + new_mean;
        out[1] = s1 * scale + new_mean;
        out[2] = s2 * scale + new_mean;
        out[3] *= scale;
        out[4] *= scale;
        out[5] *= scale;
      }
    }
    for(int k = 0; k < 6; k++) {
      state_.stress[i][k] = out[k];
    }
    /* no less than at rest: a particle drawn away from its neighbours is
    loose soil, not lighter soil, whose volume and acceleration (m / rho,
    sigma / rho^2) would grow as it thins and blow it apart */
    state_.density[i] = std::max(s.density[i] + dt * drho, m[0]);
  }
}

/* the acceleration, from the stresses of state_ and the rest of sorted_; then
the velocity and position into state_ */
void shift::core::sph::CpuSolver::Momentum(float dt) {
  const State& s = sorted_;
  const size_t n = s.size();
  const std::array<float, 3>& g = settings_.gravity;
  const float viscosity = settings_.artificial_viscosity;
  const float spray = settings_.spray_viscosity;
  uint32_t hashes[27];
  /* the largest of c_i / h and sqrt(|a_i| / h) (Solver::get_stable_step);
  a rate that is not a number stays one */
  float most = 0.0f;
  for(size_t i = 0; i < n; i++) {
    state_.id[i] = s.id[i];
    state_.kind[i] = s.kind[i];
    state_.position[i] = s.position[i];
    state_.velocity[i] = s.velocity[i];
    if(s.kind[i] & State::kMarker) {
      if(s.kind[i] & ~State::kMarker) {
        BodyMarker(i, dt);
      }
      continue;
    }
    const std::array<float, 4>& xi = s.position[i];
    const std::array<float, 4>& vi = s.velocity[i];
    const std::array<float, 8>& ti = state_.stress[i];
    const float rhoi = state_.density[i];
    const float ci = table_[s.kind[i]][3];
    float a[3] = {g[0], g[1], g[2]};
    const int cells = NeighborCells(xi, hashes);
    for(int c = 0; c < cells; c++) {
      for(uint32_t j = start_[hashes[c]]; j < start_[hashes[c] + 1]; j++) {
        if(j == i) {
          continue;
        }
        const float dx = xi[0] - s.position[j][0];
        const float dy = xi[1] - s.position[j][1];
        const float dz = xi[2] - s.position[j][2];
        const float r2 = dx * dx + dy * dy + dz * dz;
        const float r = std::sqrt(r2);
        if(!(r < 2.0f * h_) || r < 1e-6f * h_) {
          continue;
        }
        const float f = KernelDerivative(r, h_) / r;
        const float grad[3] = {f * dx, f * dy, f * dz};
        const bool marker = (s.kind[j] & State::kMarker) != 0;
        /* a wall's velocity is 0, a body's its own */
        const float vj[3] = {s.velocity[j][0], s.velocity[j][1],
                             s.velocity[j][2]};
        const float mj = s.position[j][3];
        const float rhoj = state_.density[j];
        const std::array<float, 8>& tj = state_.stress[j];
        const float cj = marker ? ci : table_[s.kind[j]][3];
        /* Monaghan's artificial viscosity, where the two approach */
        const float approach = (vi[0] - vj[0]) * dx + (vi[1] - vj[1]) * dy +
                               (vi[2] - vj[2]) * dz;
        /* where the two approach; between a spray particle and any other,
        receding too (Monaghan 2005: a viscosity alpha h c / 10) */
        const bool sprayed = spray_[i] || spray_[j];
        float pi = 0.0f;
        if(approach < 0.0f || sprayed) {
          const float mu = h_ * approach / (r2 + 0.01f * h_ * h_);
          const float alpha =
            (approach < 0.0f ? viscosity : 0.0f) + (sprayed ? spray : 0.0f);
          pi = -alpha * 0.5f * (ci + cj) * mu / (0.5f * (rhoi + rhoj));
        }
        const float pi2 = 1.0f / (rhoi * rhoi), pj2 = 1.0f / (rhoj * rhoj);
        const float t[6] = {ti[0] * pi2 + tj[0] * pj2 - pi,
                            ti[1] * pi2 + tj[1] * pj2 - pi,
                            ti[2] * pi2 + tj[2] * pj2 - pi,
                            ti[3] * pi2 + tj[3] * pj2,
                            ti[4] * pi2 + tj[4] * pj2,
                            ti[5] * pi2 + tj[5] * pj2};
        a[0] += mj * (t[0] * grad[0] + t[3] * grad[1] + t[5] * grad[2]);
        a[1] += mj * (t[3] * grad[0] + t[1] * grad[1] + t[4] * grad[2]);
        a[2] += mj * (t[5] * grad[0] + t[4] * grad[1] + t[2] * grad[2]);
      }
    }
    /* slowed in the absorbing zone */
    const float kept = Absorbing(settings_, xi[0], xi[1], dt);
    float v[3];
    for(int k = 0; k < 3; k++) {
      v[k] = kept * (vi[k] + dt * a[k]);
      state_.velocity[i][k] = v[k];
      state_.position[i][k] = xi[k] + dt * v[k];
    }
    const float rate = StableRate(table_[s.kind[i]], rhoi, v, a, h_,
                                  spray_[i] ? spray : 0.0f, settings_.cfl);
    if(std::isnan(rate) || (!std::isnan(most) && rate > most)) {
      most = rate;
    }
  }
  stable_rate_ = most;
}

/* as sph_momentum.comp: the particles' accelerations from the marker, as
Momentum computes them, the opposite times their masses */
void shift::core::sph::CpuSolver::BodyMarker(size_t i, float dt) {
  const State& s = sorted_;
  const float viscosity = settings_.artificial_viscosity;
  const float spray = settings_.spray_viscosity;
  const std::array<float, 4>& xm = s.position[i];
  const std::array<float, 4>& vm = s.velocity[i];
  const std::array<float, 8>& tm = state_.stress[i];
  const float rhom = state_.density[i];
  const float mm = xm[3];
  float force[3] = {0.0f, 0.0f, 0.0f};
  uint32_t hashes[27];
  const int cells = NeighborCells(xm, hashes);
  for(int c = 0; c < cells; c++) {
    for(uint32_t j = start_[hashes[c]]; j < start_[hashes[c] + 1]; j++) {
      if(s.kind[j] & State::kMarker) {
        continue;
      }
      const std::array<float, 4>& xj = s.position[j];
      const float dx = xj[0] - xm[0];
      const float dy = xj[1] - xm[1];
      const float dz = xj[2] - xm[2];
      const float r2 = dx * dx + dy * dy + dz * dz;
      const float r = std::sqrt(r2);
      if(!(r < 2.0f * h_) || r < 1e-6f * h_) {
        continue;
      }
      const float f = KernelDerivative(r, h_) / r;
      const float grad[3] = {f * dx, f * dy, f * dz};
      const std::array<float, 4>& vj = s.velocity[j];
      const float rhoj = state_.density[j];
      const std::array<float, 8>& tj = state_.stress[j];
      const float cj = table_[s.kind[j]][3];
      const float approach =
        (vj[0] - vm[0]) * dx + (vj[1] - vm[1]) * dy + (vj[2] - vm[2]) * dz;
      float pi = 0.0f;
      if(approach < 0.0f || spray_[j]) {
        const float mu = h_ * approach / (r2 + 0.01f * h_ * h_);
        const float alpha = (approach < 0.0f ? viscosity : 0.0f) +
                            (spray_[j] ? spray : 0.0f);
        pi = -alpha * 0.5f * (cj + cj) * mu / (0.5f * (rhoj + rhom));
      }
      const float pj2 = 1.0f / (rhoj * rhoj), pm2 = 1.0f / (rhom * rhom);
      const float t[6] = {tj[0] * pj2 + tm[0] * pm2 - pi,
                          tj[1] * pj2 + tm[1] * pm2 - pi,
                          tj[2] * pj2 + tm[2] * pm2 - pi,
                          tj[3] * pj2 + tm[3] * pm2,
                          tj[4] * pj2 + tm[4] * pm2,
                          tj[5] * pj2 + tm[5] * pm2};
      const float a[3] = {
        mm * (t[0] * grad[0] + t[3] * grad[1] + t[5] * grad[2]),
        mm * (t[3] * grad[0] + t[1] * grad[1] + t[4] * grad[2]),
        mm * (t[5] * grad[0] + t[4] * grad[1] + t[2] * grad[2])};
      for(int k = 0; k < 3; k++) {
        force[k] -= xj[3] * a[k];
      }
    }
  }
  const size_t n = state_.body_local.size();
  const size_t slot = s.id[i] - state_.first_body_marker;
  const float moment[3] = {xm[1] * force[2] - xm[2] * force[1],
                           xm[2] * force[0] - xm[0] * force[2],
                           xm[0] * force[1] - xm[1] * force[0]};
  for(int k = 0; k < 3; k++) {
    impulse_[k * n + slot] += dt * force[k];
    impulse_[(k + 3) * n + slot] += dt * moment[k];
  }
}

void shift::core::sph::CpuSolver::Step(float dt) {
  PlaceBodies();
  TravelMarkers(dt);
  Sort();
  Rates(dt);
  Markers();
  Momentum(dt);
  /* no particle crosses the terrains' surfaces: Momentum moved particle i
  of sorted_ to i of state_ */
  SweepAll(time_, dt, sorted_.position, state_.position, state_.velocity,
           state_.kind);
  time_ += dt;
}
