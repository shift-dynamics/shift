#include "shift/core/dem/gpu_gravity.h"

#include <algorithm>

#include "shift/config.h"
#include "shift/core/checkpoint.h"
#include "shift/core/dem/gravity.h"
#include "shift/core/exception.h"

namespace shift {
namespace core {
namespace dem {

#if SHIFT_HAVE_GPU
static const uint32_t kDirect[] =
#include "shift/core/dem/gravity_direct.comp.inc"
  ;
static const uint32_t kBounds[] =
#include "shift/core/dem/gravity_bounds.comp.inc"
  ;
static const uint32_t kKeys[] =
#include "shift/core/dem/gravity_keys.comp.inc"
  ;
static const uint32_t kSortCount[] =
#include "shift/core/dem/gravity_sort_count.comp.inc"
  ;
static const uint32_t kSortScatter[] =
#include "shift/core/dem/gravity_sort_scatter.comp.inc"
  ;
static const uint32_t kBuild[] =
#include "shift/core/dem/gravity_build.comp.inc"
  ;
static const uint32_t kLeaves[] =
#include "shift/core/dem/gravity_leaves.comp.inc"
  ;
static const uint32_t kSummarize[] =
#include "shift/core/dem/gravity_summarize.comp.inc"
  ;
static const uint32_t kGroups[] =
#include "shift/core/dem/gravity_groups.comp.inc"
  ;
static const uint32_t kWalk[] =
#include "shift/core/dem/gravity_walk.comp.inc"
  ;
static const uint32_t kKick[] =
#include "shift/core/dem/gravity_kick.comp.inc"
  ;
#endif

/* the push constants of the shaders (gravity_common.glsl) */
struct GravityConstants {
  uint32_t particles;
  float cell;
  float constant;
  float softening2;
  float opening;
  uint32_t shift;
  uint32_t blocks;
  float dt;
};

static const uint32_t kWorkGroup = 128; // local_size_x of the shaders
static const int kSortPasses = 16;         // of 4 bits, of 64

static uint32_t GravityGroups(size_t n) {
  return static_cast<uint32_t>((n + kWorkGroup - 1) / kWorkGroup);
}

static std::unique_ptr<shift::core::gpu::Buffer> GravityBytes(
  shift::core::gpu::Device& device, size_t n) {
  return std::make_unique<shift::core::gpu::Buffer>(device,
                                                    std::max<size_t>(16, n));
}

GpuGravity::GpuGravity(gpu::Device& device,
                                         const SelfGravity& settings,
                                         uint32_t particles, float cell)
  : settings_(settings), particles_(particles), cell_(cell),
    blocks_(GravityGroups(particles)) {
#if !SHIFT_HAVE_GPU
  throw shift::core::Exception("DEM: shift was built without Vulkan");
#else
  const size_t n = std::max<uint32_t>(particles, 1);
  const size_t c = sizeof(GravityConstants);
  acceleration_ = GravityBytes(device, n * 16);
  kick_ = std::make_unique<gpu::Kernel>(device, kKick, sizeof(kKick), 5, c);
  if(settings_.opening <= 0.0f) {
    direct_ =
      std::make_unique<gpu::Kernel>(device, kDirect, sizeof(kDirect), 4, c);
    return;
  }
  bounds_ = GravityBytes(device, 8 * 4);
  for(int k = 0; k < 2; k++) {
    keys_[k] = GravityBytes(device, n * 8);
    values_[k] = GravityBytes(device, n * 4);
  }
  const uint32_t digits = 16 * std::max<uint32_t>(blocks_, 1);
  counts_ = GravityBytes(device, size_t(digits) * 4);
  starts_ = GravityBytes(device, size_t(digits) * 4);
  scan_ = std::make_unique<gpu::Scan>(device, digits);
  children_ = GravityBytes(device, n * 16);
  parents_ = GravityBytes(device, 2 * n * 4);
  leaves_ = GravityBytes(device, n * 16);
  arrivals_ = GravityBytes(device, n * 4);
  center_ = GravityBytes(device, n * 16);
  quadrupole_ = GravityBytes(device, 2 * n * 16);
  low_ = GravityBytes(device, n * 16);
  high_ = GravityBytes(device, n * 16);
  auto kernel = [&](const uint32_t* code, size_t size, int buffers) {
    return std::make_unique<gpu::Kernel>(device, code, size, buffers, c);
  };
  bounds_kernel_ = kernel(kBounds, sizeof(kBounds), 2);
  keys_kernel_ = kernel(kKeys, sizeof(kKeys), 4);
  count_ = kernel(kSortCount, sizeof(kSortCount), 2);
  scatter_ = kernel(kSortScatter, sizeof(kSortScatter), 5);
  build_ = kernel(kBuild, sizeof(kBuild), 3);
  leaves_kernel_ = kernel(kLeaves, sizeof(kLeaves), 6);
  summarize_ = kernel(kSummarize, sizeof(kSummarize), 8);
  groups_kernel_ = kernel(kGroups, sizeof(kGroups), 4);
  walk_ = kernel(kWalk, sizeof(kWalk), 10);
  groups_ = GravityBytes(device, n * 4);
  args_ = GravityBytes(device, 16);
#endif
}

GpuGravity::~GpuGravity() {}

void GpuGravity::RecordAccelerations(
  gpu::Commands& commands, const gpu::Buffer& anchor,
  const gpu::Buffer& offset, const gpu::Buffer& mass,
  const gpu::Buffer& flags) {
#if SHIFT_HAVE_GPU
  GravityConstants c{};
  c.particles = particles_;
  c.cell = cell_;
  c.constant = settings_.constant;
  c.softening2 = settings_.softening * settings_.softening;
  c.opening = settings_.opening;
  c.blocks = blocks_;
  const size_t size = sizeof(c);
  const uint32_t groups = GravityGroups(particles_);
  if(particles_ == 0) {
    return;
  }
  if(direct_) {
    commands.Dispatch(*direct_, {&anchor, &offset, &mass, acceleration_.get()},
                      &c, size, groups);
    return;
  }
  /* the bounds and the keys */
  commands.Fill(*bounds_, 0x7fffffffu, 0, 12);
  commands.Fill(*bounds_, 0x80000000u, 12, 12);
  commands.Dispatch(*bounds_kernel_, {&anchor, bounds_.get()}, &c, size,
                    groups);
  commands.Dispatch(*keys_kernel_,
                    {&anchor, bounds_.get(), keys_[0].get(), values_[0].get()},
                    &c, size, groups);
  /* the sort, from keys_[0] to keys_[1] and back each two passes */
  for(int pass = 0; pass < kSortPasses; pass++) {
    const int from = pass % 2, to = 1 - from;
    c.shift = 4u * static_cast<uint32_t>(pass);
    commands.Dispatch(*count_, {keys_[from].get(), counts_.get()}, &c, size,
                      groups);
    scan_->Record(commands, *counts_, *starts_);
    commands.Dispatch(*scatter_,
                      {keys_[from].get(), values_[from].get(), starts_.get(),
                       keys_[to].get(), values_[to].get()},
                      &c, size, groups);
  }
  static_assert(kSortPasses % 2 == 0, "the sorted keys end in keys_[0]");
  if(particles_ < 2) {
    commands.Fill(*acceleration_, 0u);
    return;
  }
  /* the tree */
  commands.Fill(*parents_, 0xffffffffu, 0, 4); // the root's
  commands.Dispatch(*build_,
                    {keys_[0].get(), children_.get(), parents_.get()}, &c,
                    size, GravityGroups(particles_ - 1));
  commands.Dispatch(*leaves_kernel_,
                    {values_[0].get(), &anchor, &offset, &mass, bounds_.get(),
                     leaves_.get()},
                    &c, size, groups);
  commands.Fill(*arrivals_, 0u);
  commands.Dispatch(*summarize_,
                    {leaves_.get(), children_.get(), parents_.get(),
                     arrivals_.get(), center_.get(), quadrupole_.get(),
                     low_.get(), high_.get()},
                    &c, size, groups);
  const uint32_t args[4] = {0u, 1u, 1u, 0u};
  commands.Update(*args_, args, sizeof(args));
  commands.Dispatch(*groups_kernel_,
                    {children_.get(), parents_.get(), args_.get(),
                     groups_.get()},
                    &c, size, GravityGroups(2 * size_t(particles_) - 1));
  commands.DispatchIndirect(*walk_,
                            {values_[0].get(), leaves_.get(), children_.get(),
                             center_.get(), quadrupole_.get(), low_.get(),
                             high_.get(), acceleration_.get(), &flags,
                             groups_.get()},
                            &c, size, *args_);
#endif
}

void GpuGravity::RecordKick(gpu::Commands& commands,
                                              float dt,
                                              const gpu::Buffer& anchor,
                                              const gpu::Buffer& mass,
                                              const gpu::Buffer& velocity,
                                              const gpu::Buffer& flags) {
#if SHIFT_HAVE_GPU
  if(particles_ == 0) {
    return;
  }
  GravityConstants c{};
  c.particles = particles_;
  c.dt = dt;
  commands.Dispatch(*kick_,
                    {&anchor, &mass, acceleration_.get(), &velocity, &flags},
                    &c, sizeof(c), GravityGroups(particles_));
#endif
}

void shift::core::dem::GpuGravity::Checkpoint(
  shift::core::checkpoint::Archive& archive) {
  archive.Version("dem::GpuGravity", 1);
#if SHIFT_HAVE_GPU
  std::vector<std::array<float, 4>> acceleration(particles_);
  if(archive.is_saving() && particles_ > 0) {
    acceleration_->Download(acceleration.data(), size_t(particles_) * 16);
  }
  archive.Values("gravity_acceleration", acceleration.data(), particles_);
  if(archive.is_loading() && particles_ > 0) {
    acceleration_->Upload(acceleration.data(), size_t(particles_) * 16);
  }
#endif
}

} // namespace dem
} // namespace core
} // namespace shift
