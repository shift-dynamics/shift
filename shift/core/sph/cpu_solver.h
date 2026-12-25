#ifndef SHIFT_SPH_CPU_SOLVER_H_
#define SHIFT_SPH_CPU_SOLVER_H_

#include <array>
#include <cstdint>
#include <vector>

#include "shift/core/sph/sph.h"

namespace shift {
namespace core {
namespace sph {

/*!
@brief SPH on the CPU, single threaded: the reference for the GPU solver on
small problems (see sph.h); the same passes, sums in the same order, float32
*/
class CpuSolver : public Solver {
public:
  /*! \brief table_count: the particles and markers the grid is sized for,
   * 0 for those of state (see Solver::get_table_count) */
  CpuSolver(const Settings& settings, const std::vector<Material>& materials,
            const State& state, size_t table_count = 0);

  void Step(float dt) override;
  void GetState(State& state) override;
  void RemoveParticles(const std::vector<uint32_t>& ids) override;
  void MoveMarkers(const std::vector<uint32_t>& ids,
                   const std::vector<std::array<float, 3>>& positions,
                   const std::vector<RaisedColumns>& raised,
                   double duration) override;
  size_t LiftParticles(const std::vector<RaisedColumns>& raised) override;
  size_t size() const override {
    return state_.size();
  }
  void ClearImpulses() override;
  void GetImpulses(std::vector<std::array<double, 6>>& impulses) override;
  /*! \brief Solver's, and the fixed markers on their way (MarkerWay) */
  void Checkpoint(shift::core::checkpoint::Archive& archive) override;

private:
  /* the neighbors' cells of a point: their hashes, each once, in the order
  the GPU visits them */
  int NeighborCells(const std::array<float, 4>& x, uint32_t hashes[27]) const;
  /* the passes of a substep, on sorted_ */
  void PlaceBodies();
  /* the travelling fixed markers on their way (Travel) over the substep */
  void TravelMarkers(float dt);
  void Sort();
  void Markers();
  void Rates(float dt);
  void Momentum(float dt);
  /* the force on body marker i of sorted_, into its impulse */
  void BodyMarker(size_t i, float dt);

  std::vector<std::array<float, 8>> table_;
  float h_ = 0.0f;
  float cell_ = 0.0f;
  uint32_t mask_ = 0;
  State state_;  //!< after the last substep
  State sorted_; //!< sorted by cell, then id
  /* of each particle of sorted_, whether it is spray (Settings::
  spray_kernel_sum), from Rates */
  std::vector<uint8_t> spray_;
  std::vector<uint32_t> start_;
  /* the bodies: their poses now, as the GPU's table, and the impulses of
  their markers, six floats each by id, component by component */
  std::vector<BodyPose> poses_;
  std::vector<float> impulse_;
  /* the fixed markers travelling (MoveMarkers with a duration), by id from
  first_fixed_: start, then target, then t0 and duration, as the GPU's
  table; travel_slot_ is the index in travel_ of each id from first_fixed_,
  or -1 */
  uint32_t first_fixed_ = 0;
  std::vector<int32_t> travel_slot_;
  std::vector<std::array<float, 8>> travel_;
  std::vector<uint32_t> travel_ids_;
};

} // namespace sph
} // namespace core
} // namespace shift

#endif
