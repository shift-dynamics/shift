#ifndef SHIFT_SPH_GPU_SOLVER_H_
#define SHIFT_SPH_GPU_SOLVER_H_

#include <memory>
#include <vector>

#include "shift/core/gpu/device.h"
#include "shift/core/gpu/scan.h"
#include "shift/core/gpu/segment_sum.h"
#include "shift/core/sph/sph.h"

namespace shift {
namespace core {
namespace sph {

/*!
@brief SPH on the GPU (see sph.h), on a gpu::Device

The particles and markers stay on the device; each substep is one submission
of the passes in shift/core/sph/shaders. The sums run in the order of the
sort, by cell and then id, so a run gives the same results each time.
*/
class GpuSolver : public Solver {
public:
  /*! \brief table_count: the particles and markers the grid is sized for,
   * 0 for those of state (see Solver::get_table_count) */
  GpuSolver(gpu::Device& device, const Settings& settings,
            const std::vector<Material>& materials, const State& state,
            size_t table_count = 0);
  ~GpuSolver() override;

  void Step(float dt) override;
  /*! \brief n substeps of dt, run in submissions of up to 64 */
  void Steps(float dt, long n) override;
  void GetState(State& state) override;
  /*! \brief only the positions, ids and kinds read from the device */
  void GetPositions(State& state) override;
  /*! \brief by a round trip through the host: for occasional removals */
  void RemoveParticles(const std::vector<uint32_t>& ids) override;
  /*! \brief on the device: the targets of the markers go up as a list,
   * which a pass writes to a table of the fixed markers by id with a stamp
   * of this move; a pass over the particles moves the fixed markers whose
   * entry has it, or with a duration starts them on their way, which a pass
   * at the start of each substep follows; and one for each RaisedColumns
   * lifts the particles in its columns. Only the list and the raised
   * columns cross to the device */
  void MoveMarkers(const std::vector<uint32_t>& ids,
                   const std::vector<std::array<float, 3>>& positions,
                   const std::vector<RaisedColumns>& raised,
                   double duration) override;
  /*! \brief a pass over the particles for each RaisedColumns, its columns
   * and their surfaces sent to the device */
  size_t LiftParticles(const std::vector<RaisedColumns>& raised) override;
  size_t size() const override {
    return count_;
  }
  void ClearImpulses() override;
  void GetImpulses(std::vector<std::array<double, 6>>& impulses) override;
  /*! \brief Solver's, and the fixed markers on their way (MarkerWay), read
   * from the table of the fixed markers on the device and written back to
   * it, the stamp of the last move and the end of the last way */
  void Checkpoint(shift::core::checkpoint::Archive& archive) override;

protected:
  void UploadHeights(const std::vector<uint32_t>& nodes) override;
  void UploadWalls() override;

public:

private:
  /* the arrays of the particles and markers */
  struct Arrays {
    std::unique_ptr<gpu::Buffer> position, velocity, density, stress, id,
      kind;
  };

  /* a substep from time; substep is its index in the batch, for the
  bodies' poses */
  void Record(float dt, uint32_t substep, double time);
  /* the bodies' poses at the substeps of a batch, n from time_ */
  void UploadPoses(float dt, long n);
  /* buffer of at least bytes, made again larger if it is smaller */
  void Reserve(std::unique_ptr<gpu::Buffer>& buffer, size_t& capacity,
               size_t bytes);

  gpu::Device& device_;
  uint32_t count_ = 0;
  uint32_t table_size_ = 0;
  float h_ = 0.0f;
  Arrays a_, b_; //!< a: after a substep; b: sorted
  std::unique_ptr<gpu::Buffer> materials_buffer_;
  std::unique_ptr<gpu::Buffer> hashes_, counts_, start_, cursor_, order_;
  std::unique_ptr<gpu::Scan> scan_;
  std::unique_ptr<gpu::Kernel> count_kernel_, scatter_, cell_sort_, gather_,
    markers_, rates_, momentum_, bodies_kernel_;
  /* the bodies: their markers in them, their poses at the substeps of a
  batch, the impulses of the markers and their sums per body */
  uint32_t first_body_marker_ = 0;
  uint32_t body_markers_ = 0;
  /*! the bodies' markers in them and their offsets, as the state the
   * solver was made from gave them, for GetState */
  std::vector<std::array<float, 4>> body_local_host_;
  std::vector<uint32_t> body_offsets_host_;
  bool placed_ = false; //!< whether the poses of the batch are uploaded
  std::unique_ptr<gpu::Buffer> body_local_, poses_, impulse_, sums_;
  /*! the stable rate, the largest over the substeps of a call of Steps,
   * the bits of a float, that sph_momentum.comp finds
   * (Solver::get_stable_step) */
  std::unique_ptr<gpu::Buffer> stable_;
  /*! of each particle of the sorted order, 1 if it is spray
   * (Settings::spray_kernel_sum), from sph_rates.comp for
   * sph_momentum.comp */
  std::unique_ptr<gpu::Buffer> spray_;
  std::unique_ptr<gpu::SegmentSum> segment_sum_;
  std::unique_ptr<gpu::Commands> commands_;
  /* the moves of the fixed markers (MoveMarkers): the table of the ids
  from first_fixed_ to first_fixed_ + fixed_range_ - 1, the list of the
  moved ones, and the raised columns with their surfaces */
  uint32_t first_fixed_ = 0;
  uint32_t fixed_range_ = 0;
  uint32_t move_stamp_ = 0;
  std::unique_ptr<gpu::Kernel> marker_targets_, move_markers_,
    travel_markers_, lift_;
  /*! the end of the last way of a travelling marker; the substeps up to
   * the one after it run sph_travel_markers.comp */
  double travel_until_ = -1e300;
  std::unique_ptr<gpu::Buffer> targets_, move_list_, lift_columns_,
    lift_surfaces_, lift_count_;
  size_t move_list_capacity_ = 0, lift_columns_capacity_ = 0,
         lift_surfaces_capacity_ = 0;
  /* the surfaces of the lattice of the lift under the soil, all of it, NaN
  for none, as last sent */
  std::unique_ptr<gpu::Buffer> soil_lattice_;
  std::vector<float> soil_lattice_host_;
  /* the height grids (Sweep): their headers, the levels of their nodes,
  and the list of the changed ones that sph_height_scatter.comp writes */
  std::unique_ptr<gpu::Kernel> sweep_, height_scatter_;
  std::unique_ptr<gpu::Buffer> height_grids_buffer_, height_levels_buffer_,
    height_changes_, walls_buffer_;
  size_t height_levels_capacity_ = 0, height_changes_capacity_ = 0;
};

} // namespace sph
} // namespace core
} // namespace shift

#endif
