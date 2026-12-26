#include "shift/core/sph/gpu_solver.h"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <limits>

#include "shift/config.h"
#include "shift/core/checkpoint.h"
#include "shift/core/exception.h"

namespace shift {
namespace core {
namespace sph {

#if SHIFT_HAVE_GPU
static const uint32_t kCount[] =
#include "shift/core/sph/sph_count.comp.inc"
  ;
static const uint32_t kScatter[] =
#include "shift/core/sph/sph_scatter.comp.inc"
  ;
static const uint32_t kCellSort[] =
#include "shift/core/sph/sph_cell_sort.comp.inc"
  ;
static const uint32_t kGather[] =
#include "shift/core/sph/sph_gather.comp.inc"
  ;
static const uint32_t kMarkers[] =
#include "shift/core/sph/sph_markers.comp.inc"
  ;
static const uint32_t kRates[] =
#include "shift/core/sph/sph_rates.comp.inc"
  ;
static const uint32_t kMomentum[] =
#include "shift/core/sph/sph_momentum.comp.inc"
  ;
static const uint32_t kBodies[] =
#include "shift/core/sph/sph_bodies.comp.inc"
  ;
static const uint32_t kMarkerTargets[] =
#include "shift/core/sph/sph_marker_targets.comp.inc"
  ;
static const uint32_t kMoveMarkers[] =
#include "shift/core/sph/sph_move_markers.comp.inc"
  ;
static const uint32_t kTravelMarkers[] =
#include "shift/core/sph/sph_travel_markers.comp.inc"
  ;
static const uint32_t kLift[] =
#include "shift/core/sph/sph_lift.comp.inc"
  ;
static const uint32_t kSweep[] =
#include "shift/core/sph/sph_sweep.comp.inc"
  ;
static const uint32_t kHeightScatter[] =
#include "shift/core/sph/sph_height_scatter.comp.inc"
  ;
#endif

/* the push constants of sph_sweep.comp */
struct SweepConstants {
  uint32_t count;
  uint32_t grid_count;
  uint32_t wall_count;
  float dt;
  float alpha0;
  float alpha1;
};

/* the push constants of the shaders (sph_common.glsl) */
struct SphConstants {
  float dt;
  float h;
  float cell;
  uint32_t count;
  uint32_t mask;
  float viscosity;
  uint32_t placed; //!< 1 if the poses of the batch are placed
  uint32_t unused1;
  float gravity[4];
  uint32_t bodies[4]; // first body marker, body markers, bodies, substep
  float absorbing_box[4]; // x0, x1, y0, y1
  float absorbing[4];     // width, greatest rate
  float spray[4]; // spray_viscosity, spray_kernel_sum, cfl
};

/* the push constants of sph_marker_targets.comp, sph_move_markers.comp and
sph_travel_markers.comp */
struct MoveConstants {
  uint32_t count;
  uint32_t first;
  uint32_t range;
  uint32_t stamp;
  float t0;       //!< the time of the move
  float duration; //!< of the way, 0 for at once
  float t_begin;  //!< of the substep (sph_travel_markers.comp)
  float t_end;
};

/* the push constants of sph_lift.comp */
struct LiftConstants {
  uint32_t count;
  uint32_t raised;
  int32_t nx;
  int32_t ny;
  float x0;
  float y0;
  float spacing;
  float half_spacing;
  uint32_t dense; // 1: a surface and a deepest marker for each column of
                  // the lattice, NaN for none
};

static const long kBatch = 64; // substeps per submission

static const uint32_t kGroup = 128; // local_size_x of the shaders

static uint32_t Groups(uint32_t n) {
  return (n + kGroup - 1) / kGroup;
}

shift::core::sph::GpuSolver::GpuSolver(gpu::Device& device,
                                       const Settings& settings,
                                       const std::vector<Material>& materials,
                                       const State& state,
                                       size_t table_count)
  : Solver(settings, materials, state.body_count(),
           table_count > 0 ? table_count : state.size()),
    device_(device) {
#if !SHIFT_HAVE_GPU
  throw shift::core::Exception("SPH: shift was built without Vulkan");
#else
  const std::vector<std::array<float, 8>> table =
    MaterialTable(settings, materials);
  if(state.size() == 0 || state.size() > (1u << 30)) {
    throw shift::core::Exception("SPH: no particles, or too many");
  }
  CheckBodyMarkers(state);
  for(uint32_t kind : state.kind) {
    if(!(kind & State::kMarker) && kind >= table.size()) {
      throw shift::core::Exception("SPH: a particle of no material");
    }
  }
  count_ = static_cast<uint32_t>(state.size());
  table_size_ = HashTableSize(table_count_);
  h_ = settings.smoothing_ratio * settings.spacing;
  const size_t n = count_;
  for(Arrays* arrays : {&a_, &b_}) {
    arrays->position = std::make_unique<gpu::Buffer>(device, n * 16);
    arrays->velocity = std::make_unique<gpu::Buffer>(device, n * 16);
    arrays->density = std::make_unique<gpu::Buffer>(device, n * 4);
    arrays->stress = std::make_unique<gpu::Buffer>(device, n * 32);
    arrays->id = std::make_unique<gpu::Buffer>(device, n * 4);
    arrays->kind = std::make_unique<gpu::Buffer>(device, n * 4);
  }
  a_.position->Upload(state.position.data(), n * 16);
  a_.velocity->Upload(state.velocity.data(), n * 16);
  a_.density->Upload(state.density.data(), n * 4);
  a_.stress->Upload(state.stress.data(), n * 32);
  a_.id->Upload(state.id.data(), n * 4);
  a_.kind->Upload(state.kind.data(), n * 4);
  materials_buffer_ =
    std::make_unique<gpu::Buffer>(device, table.size() * sizeof(table[0]));
  materials_buffer_->Upload(table.data(), table.size() * sizeof(table[0]));
  /* the grid: a count per cell and one more, 0, so that the scan gives the
  end of the last cell */
  hashes_ = std::make_unique<gpu::Buffer>(device, n * 4);
  spray_ = std::make_unique<gpu::Buffer>(device, n * 4);
  counts_ = std::make_unique<gpu::Buffer>(device, (size_t(table_size_) + 1) * 4);
  start_ = std::make_unique<gpu::Buffer>(device, (size_t(table_size_) + 1) * 4);
  cursor_ = std::make_unique<gpu::Buffer>(device, size_t(table_size_) * 4);
  order_ = std::make_unique<gpu::Buffer>(device, n * 4);
  scan_ = std::make_unique<gpu::Scan>(device, table_size_ + 1);
  const size_t constants = sizeof(SphConstants);
  count_kernel_ =
    std::make_unique<gpu::Kernel>(device, kCount, sizeof(kCount), 3, constants);
  scatter_ = std::make_unique<gpu::Kernel>(device, kScatter, sizeof(kScatter),
                                           4, constants);
  cell_sort_ = std::make_unique<gpu::Kernel>(device, kCellSort,
                                             sizeof(kCellSort), 3, constants);
  gather_ = std::make_unique<gpu::Kernel>(device, kGather, sizeof(kGather), 13,
                                          constants);
  markers_ = std::make_unique<gpu::Kernel>(device, kMarkers, sizeof(kMarkers),
                                           7, constants);
  rates_ =
    std::make_unique<gpu::Kernel>(device, kRates, sizeof(kRates), 10, constants);
  momentum_ = std::make_unique<gpu::Kernel>(device, kMomentum,
                                            sizeof(kMomentum), 15, constants);
  stable_ = std::make_unique<gpu::Buffer>(device, 4);
  bodies_kernel_ = std::make_unique<gpu::Kernel>(device, kBodies,
                                                 sizeof(kBodies), 6, constants);
  /* the bodies; without any, buffers of one element for the bindings */
  first_body_marker_ = state.first_body_marker;
  body_markers_ = static_cast<uint32_t>(state.body_local.size());
  body_local_host_ = state.body_local;
  body_offsets_host_ = state.body_offsets;
  const size_t markers = std::max<size_t>(1, body_markers_);
  body_local_ = std::make_unique<gpu::Buffer>(device, markers * 16);
  if(body_markers_ > 0) {
    body_local_->Upload(state.body_local.data(), body_markers_ * 16);
  }
  poses_ = std::make_unique<gpu::Buffer>(
    device, size_t(kBatch) * std::max<size_t>(1, bodies_) * 8 * 16);
  impulse_ = std::make_unique<gpu::Buffer>(device, 6 * markers * 4);
  sums_ = std::make_unique<gpu::Buffer>(device,
                                        6 * std::max<size_t>(1, bodies_) * 4);
  if(bodies_ > 0) {
    /* a segment per component and body, component by component */
    std::vector<uint32_t> offsets;
    for(uint32_t k = 0; k < 6; k++) {
      for(size_t b = 0; b < bodies_; b++) {
        offsets.push_back(k * body_markers_ + state.body_offsets[b]);
      }
    }
    offsets.push_back(6 * body_markers_);
    segment_sum_ = std::make_unique<gpu::SegmentSum>(device, offsets);
  }
  /* the fixed markers' ids, for MoveMarkers */
  uint32_t lowest = UINT32_MAX, highest = 0;
  for(size_t k = 0; k < state.size(); k++) {
    if(state.kind[k] == State::kMarker) {
      lowest = std::min(lowest, state.id[k]);
      highest = std::max(highest, state.id[k]);
    }
  }
  first_fixed_ = lowest == UINT32_MAX ? 0 : lowest;
  fixed_range_ = lowest == UINT32_MAX ? 0 : highest - lowest + 1;
  marker_targets_ = std::make_unique<gpu::Kernel>(
    device, kMarkerTargets, sizeof(kMarkerTargets), 2, sizeof(MoveConstants));
  move_markers_ = std::make_unique<gpu::Kernel>(
    device, kMoveMarkers, sizeof(kMoveMarkers), 5, sizeof(MoveConstants));
  travel_markers_ = std::make_unique<gpu::Kernel>(
    device, kTravelMarkers, sizeof(kTravelMarkers), 5, sizeof(MoveConstants));
  lift_ = std::make_unique<gpu::Kernel>(device, kLift, sizeof(kLift), 6,
                                        sizeof(LiftConstants));
  sweep_ = std::make_unique<gpu::Kernel>(device, kSweep, sizeof(kSweep), 7,
                                         sizeof(SweepConstants));
  height_scatter_ = std::make_unique<gpu::Kernel>(
    device, kHeightScatter, sizeof(kHeightScatter), 2, sizeof(uint32_t));
  targets_ = std::make_unique<gpu::Buffer>(
    device, std::max<size_t>(1, fixed_range_) * 48);
  commands_ = std::make_unique<gpu::Commands>(device);
  commands_->Fill(*targets_, 0u); // stamp 0: none, the first move's is 1
  ClearImpulses();
#endif
}

shift::core::sph::GpuSolver::~GpuSolver() {}

void shift::core::sph::GpuSolver::Record(float dt, uint32_t substep,
                                         double time) {
  SphConstants c{};
  c.bodies[0] = first_body_marker_;
  c.bodies[1] = body_markers_;
  c.bodies[2] = static_cast<uint32_t>(bodies_);
  c.bodies[3] = substep;
  c.dt = dt;
  c.h = h_;
  c.cell = 2.0f * h_;
  c.count = count_;
  c.mask = table_size_ - 1;
  c.viscosity = settings_.artificial_viscosity;
  c.placed = placed_ ? 1u : 0u;
  for(int k = 0; k < 3; k++) {
    c.gravity[k] = settings_.gravity[k];
  }
  for(int k = 0; k < 4; k++) {
    c.absorbing_box[k] = settings_.absorbing_box[k];
  }
  c.absorbing[0] = settings_.absorbing_width;
  c.absorbing[1] = settings_.absorbing_rate;
  c.spray[0] = settings_.spray_viscosity;
  c.spray[1] = settings_.spray_kernel_sum;
  c.spray[2] = settings_.cfl;
  const void* p = &c;
  const size_t size = sizeof(c);
  gpu::Commands& commands = *commands_;
  /* the travelling fixed markers on their way, until the substep after the
  last way's end */
  if(time - dt < travel_until_) {
    const MoveConstants travel{count_,
                               first_fixed_,
                               fixed_range_,
                               move_stamp_,
                               0.0f,
                               0.0f,
                               static_cast<float>(time),
                               static_cast<float>(time + dt)};
    commands.Dispatch(*travel_markers_,
                      {a_.position.get(), a_.velocity.get(), a_.id.get(),
                       a_.kind.get(), targets_.get()},
                      &travel, sizeof(travel), Groups(count_));
  }
  /* the bodies' markers on their poses */
  if(placed_) {
    commands.Dispatch(*bodies_kernel_,
                      {a_.position.get(), a_.velocity.get(), a_.kind.get(),
                       a_.id.get(), body_local_.get(), poses_.get()},
                      p, size, Groups(count_));
  }
  /* sort by cell, then id */
  commands.Fill(*counts_, 0u);
  commands.Fill(*cursor_, 0u);
  commands.Dispatch(*count_kernel_,
                    {a_.position.get(), hashes_.get(), counts_.get()}, p, size,
                    Groups(count_));
  scan_->Record(commands, *counts_, *start_);
  commands.Dispatch(*scatter_,
                    {hashes_.get(), start_.get(), cursor_.get(), order_.get()},
                    p, size, Groups(count_));
  commands.Dispatch(*cell_sort_, {start_.get(), order_.get(), a_.id.get()}, p,
                    size, Groups(table_size_));
  commands.Dispatch(*gather_,
                    {order_.get(), a_.position.get(), a_.velocity.get(),
                     a_.density.get(), a_.stress.get(), a_.id.get(),
                     a_.kind.get(), b_.position.get(), b_.velocity.get(),
                     b_.density.get(), b_.stress.get(), b_.id.get(),
                     b_.kind.get()},
                    p, size, Groups(count_));
  /* the rates, the markers from the particles' new stresses (CpuSolver::
  Step), the motion */
  commands.Dispatch(*rates_,
                    {b_.position.get(), b_.velocity.get(), b_.density.get(),
                     b_.stress.get(), b_.kind.get(), start_.get(),
                     materials_buffer_.get(), a_.density.get(),
                     a_.stress.get(), spray_.get()},
                    p, size, Groups(count_));
  commands.Dispatch(*markers_,
                    {b_.position.get(), a_.density.get(), a_.stress.get(),
                     b_.kind.get(), start_.get(), materials_buffer_.get(),
                     poses_.get()},
                    p, size, Groups(count_));
  commands.Dispatch(*momentum_,
                    {b_.position.get(), b_.velocity.get(), b_.kind.get(),
                     b_.id.get(), start_.get(), materials_buffer_.get(),
                     a_.density.get(), a_.stress.get(), a_.position.get(),
                     a_.velocity.get(), a_.id.get(), a_.kind.get(),
                     impulse_.get(), stable_.get(), spray_.get()},
                    p, size, Groups(count_));
  /* no particle crosses the terrains' surfaces: momentum moved particle i
  of B to i of A */
  if(!height_grids_.empty() || !walls_.empty()) {
    if(!height_levels_buffer_) {
      UploadHeights({});
    }
    if(!walls_buffer_) {
      UploadWalls();
    }
    const SweepConstants sweep{count_,
                               static_cast<uint32_t>(height_grids_.size()),
                               static_cast<uint32_t>(walls_.size()), dt,
                               HeightBlend(time), HeightBlend(time + dt)};
    commands.Dispatch(*sweep_,
                      {b_.position.get(), a_.position.get(),
                       a_.velocity.get(), a_.kind.get(),
                       height_grids_buffer_.get(),
                       height_levels_buffer_.get(), walls_buffer_.get()},
                      &sweep, sizeof(sweep), Groups(count_));
  }
}

void shift::core::sph::GpuSolver::UploadWalls() {
#if SHIFT_HAVE_GPU
  std::vector<float> table(8 * std::max<size_t>(1, walls_.size()), 0.0f);
  for(size_t b = 0; b < walls_.size(); b++) {
    const WallBox& box = walls_[b];
    table[8 * b] = box.x0;
    table[8 * b + 1] = box.x1;
    table[8 * b + 2] = box.y0;
    table[8 * b + 3] = box.y1;
    table[8 * b + 4] = box.top;
  }
  walls_buffer_ = std::make_unique<gpu::Buffer>(device_, table.size() * 4);
  walls_buffer_->Upload(table.data(), table.size() * 4);
#endif
}

void shift::core::sph::GpuSolver::UploadHeights(
  const std::vector<uint32_t>& nodes) {
#if SHIFT_HAVE_GPU
  const std::vector<float>& levels = height_levels_;
  if(!height_levels_buffer_ || height_levels_capacity_ < levels.size() * 4 ||
     2 * nodes.size() == levels.size()) {
    /* all of them (SetHeightGrids), and the grids' headers */
    std::vector<uint32_t> headers(8 * std::max<size_t>(1, height_grids_.size()),
                                  0u);
    for(size_t g = 0; g < height_grids_.size(); g++) {
      const HeightGrid& grid = height_grids_[g];
      std::memcpy(&headers[8 * g], &grid.x0, 4);
      std::memcpy(&headers[8 * g + 1], &grid.y0, 4);
      std::memcpy(&headers[8 * g + 2], &grid.spacing, 4);
      std::memcpy(&headers[8 * g + 3], &grid.inverse, 4);
      headers[8 * g + 4] = grid.nx;
      headers[8 * g + 5] = grid.ny;
      headers[8 * g + 6] = grid.offset;
    }
    height_grids_buffer_ =
      std::make_unique<gpu::Buffer>(device_, headers.size() * 4);
    height_grids_buffer_->Upload(headers.data(), headers.size() * 4);
    height_levels_capacity_ = std::max<size_t>(levels.size() * 4, 16);
    height_levels_buffer_ =
      std::make_unique<gpu::Buffer>(device_, height_levels_capacity_);
    if(!levels.empty()) {
      height_levels_buffer_->Upload(levels.data(), levels.size() * 4);
    }
    return;
  }
  if(nodes.empty()) {
    return;
  }
  std::vector<uint32_t> list(4 * nodes.size(), 0u);
  for(size_t k = 0; k < nodes.size(); k++) {
    list[4 * k] = nodes[k];
    std::memcpy(&list[4 * k + 1], &levels[2 * size_t(nodes[k])], 8);
  }
  Reserve(height_changes_, height_changes_capacity_, list.size() * 4);
  height_changes_->Upload(list.data(), list.size() * 4);
  const uint32_t count = static_cast<uint32_t>(nodes.size());
  commands_->Dispatch(*height_scatter_,
                      {height_levels_buffer_.get(), height_changes_.get()},
                      &count, sizeof(count), Groups(count));
  commands_->Submit();
#else
  (void)nodes;
#endif
}

/* the poses as sph_bodies.comp reads them: per substep and body, the
columns of R, t, v and w, as floats */
void shift::core::sph::GpuSolver::UploadPoses(float dt, long n) {
  placed_ = false;
  if(bodies_ == 0) {
    return;
  }
  std::vector<float> table(size_t(n) * bodies_ * 32, 0.0f);
  std::vector<BodyPose> poses;
  for(long k = 0; k < n; k++) {
    /* the time of the substep as the CPU solver's, a sum of the steps */
    double time = time_;
    for(long m = 0; m < k; m++) {
      time += dt;
    }
    PosesAt(time, poses);
    if(poses.empty()) {
      return;
    }
    for(size_t b = 0; b < bodies_; b++) {
      float* p = &table[(size_t(k) * bodies_ + b) * 32];
      const BodyPose& pose = poses[b];
      for(int c = 0; c < 3; c++) {
        for(int r = 0; r < 3; r++) {
          p[4 * c + r] = static_cast<float>(pose.R[3 * c + r]);
        }
        p[12 + c] = static_cast<float>(pose.t[c]);
        p[16 + c] = static_cast<float>(pose.v[c]);
        p[20 + c] = static_cast<float>(pose.w[c]);
        p[24 + c] = static_cast<float>(pose.a[c]);
        p[28 + c] = static_cast<float>(pose.alpha[c]);
      }
    }
  }
  poses_->Upload(table.data(), table.size() * 4);
  placed_ = true;
}

void shift::core::sph::GpuSolver::Step(float dt) {
  Steps(dt, 1);
}

void shift::core::sph::GpuSolver::Steps(float dt, long n) {
  /* the stable rate, the largest over the substeps of the call
  (Solver::get_stable_step), from the first submission's start */
  if(n > 0) {
    commands_->Fill(*stable_, 0u);
  }
  /* in batches, so that a submission does not run for long; the poses of
  the bodies at the substeps of each batch go up before it */
  for(long first = 0; first < n; first += kBatch) {
    const long count = std::min(kBatch, n - first);
    UploadPoses(dt, count);
    /* the time of each substep as the CPU solver's, a sum of the steps */
    double time = time_;
    for(long k = 0; k < count; k++) {
      Record(dt, static_cast<uint32_t>(k), time);
      time += dt;
    }
    commands_->Submit();
    for(long k = 0; k < count; k++) {
      time_ += dt;
    }
  }
  if(n > 0) {
    uint32_t bits = 0;
    stable_->Download(&bits, 4);
    std::memcpy(&stable_rate_, &bits, 4);
  }
}

void shift::core::sph::GpuSolver::ClearImpulses() {
  /* recorded, and run with the next submission (of Steps or GetImpulses),
  before it */
  commands_->Fill(*impulse_, 0u);
}

void shift::core::sph::GpuSolver::GetImpulses(
  std::vector<std::array<double, 6>>& impulses) {
  impulses.assign(bodies_, {0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
  if(bodies_ == 0) {
    return;
  }
  segment_sum_->Record(*commands_, *impulse_, *sums_);
  commands_->Submit();
  std::vector<float> sums(6 * bodies_);
  sums_->Download(sums.data(), sums.size() * 4);
  for(size_t b = 0; b < bodies_; b++) {
    for(int k = 0; k < 3 * 2; k++) {
      impulses[b][k] = sums[k * bodies_ + b];
    }
  }
}

void shift::core::sph::GpuSolver::RemoveParticles(
  const std::vector<uint32_t>& ids) {
  if(ids.empty()) {
    return;
  }
  State state;
  GetState(state);
  state.RemoveParticles(ids);
  if(state.size() == 0) {
    throw shift::core::Exception("SPH: no particles or markers left");
  }
  /* the buffers keep their size, and the hash table its: the grid only
  gets sparser */
  count_ = static_cast<uint32_t>(state.size());
  const size_t n = count_;
  a_.position->Upload(state.position.data(), n * 16);
  a_.velocity->Upload(state.velocity.data(), n * 16);
  a_.density->Upload(state.density.data(), n * 4);
  a_.stress->Upload(state.stress.data(), n * 32);
  a_.id->Upload(state.id.data(), n * 4);
  a_.kind->Upload(state.kind.data(), n * 4);
}

void shift::core::sph::GpuSolver::Reserve(
  std::unique_ptr<gpu::Buffer>& buffer, size_t& capacity, size_t bytes) {
  bytes = std::max<size_t>(bytes, 16);
  if(!buffer || capacity < bytes) {
    capacity = std::max(bytes, 2 * capacity);
    buffer = std::make_unique<gpu::Buffer>(device_, capacity);
  }
}

void shift::core::sph::GpuSolver::MoveMarkers(
  const std::vector<uint32_t>& ids,
  const std::vector<std::array<float, 3>>& positions,
  const std::vector<RaisedColumns>& raised, double duration) {
  if(ids.size() != positions.size()) {
    throw shift::core::Exception("SPH: a position for each marker to move");
  }
  if(ids.empty()) {
    return;
  }
  /* the bits of the position and the index in the table, as words */
  std::vector<uint32_t> list(4 * ids.size());
  for(size_t k = 0; k < ids.size(); k++) {
    const uint32_t index = ids[k] - first_fixed_;
    if(ids[k] < first_fixed_ || index >= fixed_range_) {
      throw shift::core::Exception("SPH: only a fixed marker can be moved");
    }
    std::memcpy(&list[4 * k], positions[k].data(), 12);
    list[4 * k + 3] = index;
  }
  /* the stamps of the table's entries tell this move's from older ones */
  if(++move_stamp_ == 0) {
    commands_->Fill(*targets_, 0u);
    move_stamp_ = 1;
  }
  Reserve(move_list_, move_list_capacity_, list.size() * 4);
  move_list_->Upload(list.data(), list.size() * 4);
  const float span = duration > 0.0 ? static_cast<float>(duration) : 0.0f;
  MoveConstants move{static_cast<uint32_t>(ids.size()),
                     first_fixed_,
                     fixed_range_,
                     move_stamp_,
                     static_cast<float>(time_),
                     span,
                     0.0f,
                     0.0f};
  if(span > 0.0f) {
    travel_until_ = std::max(travel_until_, time_ + duration);
  }
  commands_->Dispatch(*marker_targets_, {move_list_.get(), targets_.get()},
                      &move, sizeof(move),
                      Groups(static_cast<uint32_t>(ids.size())));
  move.count = count_;
  commands_->Dispatch(*move_markers_,
                      {a_.position.get(), a_.velocity.get(), a_.id.get(),
                       a_.kind.get(), targets_.get()},
                      &move, sizeof(move), Groups(count_));
  commands_->Submit();
  LiftParticles(raised);
}

size_t shift::core::sph::GpuSolver::LiftParticles(
  const std::vector<RaisedColumns>& raised) {
  /* the particles in the columns that rose, a set at a time */
  size_t total = 0;
  for(const RaisedColumns& r : raised) {
    if(r.columns.empty() || !(r.spacing > 0.0)) {
      continue;
    }
    /* under the soil (RaisedColumns::under_only): the lattice whole,
    sent again only when it changed */
    gpu::Buffer* surfaces = nullptr;
    if(r.under_only) {
      /* a surface and the deepest marker of each column */
      std::vector<float> lattice(2 * size_t(r.nx) * size_t(r.ny),
                                 std::numeric_limits<float>::quiet_NaN());
      for(size_t c = 0; c < r.columns.size() && c < r.bottom.size(); c++) {
        lattice[2 * size_t(r.columns[c])] = r.surface[c];
        lattice[2 * size_t(r.columns[c]) + 1] = r.bottom[c];
      }
      if(!soil_lattice_ || soil_lattice_host_.size() != lattice.size() ||
         std::memcmp(soil_lattice_host_.data(), lattice.data(),
                     lattice.size() * 4) != 0) {
        if(!soil_lattice_ || soil_lattice_host_.size() < lattice.size()) {
          soil_lattice_ = std::make_unique<gpu::Buffer>(
            device_, std::max<size_t>(lattice.size() * 4, 16));
        }
        soil_lattice_->Upload(lattice.data(), lattice.size() * 4);
        soil_lattice_host_.swap(lattice);
      }
      Reserve(lift_columns_, lift_columns_capacity_, 16);
      surfaces = soil_lattice_.get();
    } else {
      std::vector<int32_t> columns(r.columns.begin(), r.columns.end());
      Reserve(lift_columns_, lift_columns_capacity_, columns.size() * 4);
      Reserve(lift_surfaces_, lift_surfaces_capacity_, r.surface.size() * 4);
      lift_columns_->Upload(columns.data(), columns.size() * 4);
      lift_surfaces_->Upload(r.surface.data(), r.surface.size() * 4);
      surfaces = lift_surfaces_.get();
    }
    const LiftConstants lift{count_,
                             static_cast<uint32_t>(r.columns.size()),
                             static_cast<int32_t>(r.nx),
                             static_cast<int32_t>(r.ny),
                             static_cast<float>(r.origin[0]),
                             static_cast<float>(r.origin[1]),
                             static_cast<float>(r.spacing),
                             0.5f * static_cast<float>(r.spacing),
                             r.under_only ? 1u : 0u};
    if(!lift_count_) {
      lift_count_ = std::make_unique<gpu::Buffer>(device_, 16);
    }
    const uint32_t zero = 0;
    lift_count_->Upload(&zero, 4);
    commands_->Dispatch(*lift_,
                        {a_.position.get(), a_.velocity.get(), a_.kind.get(),
                         lift_columns_.get(), surfaces, lift_count_.get()},
                        &lift, sizeof(lift), Groups(count_));
    commands_->Submit();
    uint32_t lifted = 0;
    lift_count_->Download(&lifted, 4);
    total += lifted;
  }
  return total;
}

void shift::core::sph::GpuSolver::GetState(State& state) {
  const size_t n = count_;
  state.resize(n);
  a_.position->Download(state.position.data(), n * 16);
  a_.velocity->Download(state.velocity.data(), n * 16);
  a_.density->Download(state.density.data(), n * 4);
  a_.stress->Download(state.stress.data(), n * 32);
  a_.id->Download(state.id.data(), n * 4);
  a_.kind->Download(state.kind.data(), n * 4);
  state.body_local = body_local_host_;
  state.first_body_marker = first_body_marker_;
  state.body_offsets = body_offsets_host_;
}

void shift::core::sph::GpuSolver::Checkpoint(
  shift::core::checkpoint::Archive& archive) {
  shift::core::sph::Solver::Checkpoint(archive);
  archive.Version("sph::GpuSolver", 1);
  std::vector<MarkerWay> ways;
  uint32_t stamp = move_stamp_;
  double until = travel_until_;
  /* three entries of four words per fixed marker (sph_move_markers.comp):
  the target and the stamp of its move; the start and 1 while travelling;
  t0 and the duration */
  std::vector<uint32_t> table;
  if(archive.is_saving() && fixed_range_ > 0) {
    table.resize(size_t(fixed_range_) * 12);
    targets_->Download(table.data(), table.size() * 4);
    for(uint32_t k = 0; k < fixed_range_; k++) {
      const uint32_t* e = &table[12 * size_t(k)];
      if(e[7] != 1u) {
        continue;
      }
      MarkerWay way;
      way.id = first_fixed_ + k;
      std::memcpy(way.target.data(), e, 12);
      std::memcpy(way.start.data(), e + 4, 12);
      std::memcpy(&way.t0, e + 8, 4);
      std::memcpy(&way.duration, e + 9, 4);
      ways.push_back(way);
    }
  }
  archive.Values("marker_ways", ways);
  archive.Value("move_stamp", stamp);
  archive.Value("travel_until", until);
  if(archive.is_loading()) {
    /* the entries of the moves before are not read again: the next move
    has a stamp of its own */
    table.assign(std::max<size_t>(1, fixed_range_) * 12, 0u);
    for(const MarkerWay& way : ways) {
      const uint32_t k = way.id - first_fixed_;
      if(way.id < first_fixed_ || k >= fixed_range_ ||
         table[12 * size_t(k) + 7] != 0u) {
        throw shift::core::Exception(
          "SPH: the checkpoint " + archive.get_path() +
          " has a way of no fixed marker, or two of one");
      }
      uint32_t* e = &table[12 * size_t(k)];
      std::memcpy(e, way.target.data(), 12);
      std::memcpy(e + 4, way.start.data(), 12);
      e[7] = 1u;
      std::memcpy(e + 8, &way.t0, 4);
      std::memcpy(e + 9, &way.duration, 4);
    }
    /* the commands recorded before, the constructor's clearing of the
    table among them, run first: an upload is written at once, a recorded
    command at the next submission, which would clear the ways restored
    here, and the markers whose ways end at the checkpoint would keep their
    speed rather than come to rest on the next substep */
    commands_->Submit();
    targets_->Upload(table.data(), table.size() * 4);
    move_stamp_ = stamp;
    travel_until_ = until;
  }
}

void shift::core::sph::GpuSolver::GetPositions(State& state) {
  const size_t n = count_;
  state.resize(n);
  a_.position->Download(state.position.data(), n * 16);
  a_.id->Download(state.id.data(), n * 4);
  a_.kind->Download(state.kind.data(), n * 4);
}

} // namespace sph
} // namespace core
} // namespace shift
