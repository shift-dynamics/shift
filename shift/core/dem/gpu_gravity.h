#ifndef SHIFT_CORE_DEM_GPU_GRAVITY_H_
#define SHIFT_CORE_DEM_GPU_GRAVITY_H_

#include <cstdint>
#include <memory>

#include "shift/core/dem/dem.h"
#include "shift/core/gpu/device.h"
#include "shift/core/gpu/scan.h"

namespace shift {
namespace core {
namespace dem {

/*!
@brief the gravity of the particles on each other on the GPU, for GpuSolver:
the arithmetic of SelfGravityAccelerations (gravity.h)

With an opening angle, each evaluation builds the tree again: the bounds of
the anchors (gravity_bounds.comp), the Morton keys (gravity_keys.comp), a
stable radix sort of them, 4 bits a pass in 16 passes, each counting the
digits of each workgroup's keys, scanning the counts (gpu::Scan) and
scattering the keys in order (gravity_sort_*.comp); the radix tree
(gravity_build.comp), the leaves and the nodes from the leaves up
(gravity_leaves.comp, gravity_summarize.comp), the groups of particles
(gravity_groups.comp) and the walk of each group (gravity_walk.comp). Without, every pair (gravity_direct.comp). Each step
the particles' velocities gain the accelerations (gravity_kick.comp).
*/
class GpuGravity {
public:
  GpuGravity(gpu::Device& device, const SelfGravity& settings,
             uint32_t particles, float cell);
  ~GpuGravity();

  /*! \brief record an evaluation of the accelerations of the particles
   * anchored by anchor (cell, template) with offsets offset, of the
   * templates' masses mass; a tree too deep sets 32 in flags[1] */
  void RecordAccelerations(gpu::Commands& commands, const gpu::Buffer& anchor,
                           const gpu::Buffer& offset, const gpu::Buffer& mass,
                           const gpu::Buffer& flags);
  /*! \brief record a step of dt of the accelerations on velocity, unless
   * flags[1] has 16 (the steps halted) */
  void RecordKick(gpu::Commands& commands, float dt, const gpu::Buffer& anchor,
                  const gpu::Buffer& mass, const gpu::Buffer& velocity,
                  const gpu::Buffer& flags);
  const gpu::Buffer& get_accelerations() const {
    return *acceleration_;
  }
  /*! \brief the accelerations of the last evaluation, which the steps
   * between evaluations (SelfGravity::interval) take: read from the device
   * when saving, written to it when loading */
  void Checkpoint(shift::core::checkpoint::Archive& archive);

private:
  SelfGravity settings_;
  uint32_t particles_;
  float cell_;
  uint32_t blocks_;
  std::unique_ptr<gpu::Buffer> acceleration_, bounds_, keys_[2], values_[2],
    counts_, starts_, children_, parents_, leaves_, arrivals_, center_,
    quadrupole_, low_, high_, groups_, args_;
  std::unique_ptr<gpu::Scan> scan_;
  std::unique_ptr<gpu::Kernel> direct_, bounds_kernel_, keys_kernel_,
    count_, scatter_, build_, leaves_kernel_, summarize_, groups_kernel_,
    walk_, kick_;
};

} // namespace dem
} // namespace core
} // namespace shift

#endif
