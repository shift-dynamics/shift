#ifndef SHIFT_GUI_WET_SURFACES_H_
#define SHIFT_GUI_WET_SURFACES_H_

#include <cstdint>
#include <memory>
#include <vector>

#include <rhi/qrhi.h>

#include "ksl/SE3.h"
#include "shift/gui/scene.h"

namespace shift {
namespace gui {

/*!
@brief the wetness of the bodies, as the wetness sensors of the model
(shift::core::sensor::Wetness) track it, in the buffers the surfaces are
shaded with (wet.glsl, in mesh.frag and raytrace.comp)

The grids of the sensors (Scene::wet_grids) and the surface cell of each of
their cells (Scene::wet_slots) are uploaded once (Build); the states of the
surface cells, the soak and the drying time each was last wet, when they
change, and the grids' poses and their bodies' drying clocks each frame
(Update), from the simulation shown (Simulation::TakeWetnessUpdate): live
from the sensors, or from the changes of a log at the time shown.
*/
class WetSurfaces {
public:
  /*! \brief the most grids (WetGrids in wet_common.glsl) */
  static constexpr int kMaxGrids = 64;

  /*! \brief a grid as the shaders read it (WetGrid in wet_common.glsl) */
  struct Grid {
    float world_to_grid[16]; /*!< world to cell coordinates, column major */
    float grid_to_world[16];
    int32_t dims[4];  /*!< cells along x, y, z; w: its first slot */
    float params[4];  /*!< cell size, drying clock, run-off and evaporation
                       * times */
    float origin[4];  /*!< the grid's origin in the body */
  };

  explicit WetSurfaces(QRhi* rhi);
  ~WetSurfaces();
  WetSurfaces(const WetSurfaces&) = delete;
  WetSurfaces& operator=(const WetSurfaces&) = delete;

  /*! \brief the grids of scene, all dry */
  void Build(const Scene& scene, QRhiResourceUpdateBatch* batch);

  /*! \brief the grid of body + 1 (0: none), as the instances carry it */
  int GridOf(int body) const {
    return body >= 0 && size_t(body) < grid_of_body_.size()
             ? grid_of_body_[size_t(body)] + 1
             : 0;
  }
  bool empty() const {
    return grids_.empty();
  }

  /*! \brief the grids where their bodies are (poses, body to world, by body
   * index), their bodies' drying clocks (one a grid), and, if not null, the
   * surface cells' states (two floats each) */
  void Update(QRhiResourceUpdateBatch* batch,
              const std::vector<ksl_SE3f_t>& poses,
              const std::vector<float>& clocks,
              const std::vector<float>* cells);

  QRhiBuffer* get_grid_buffer() const {
    return grid_buffer_.get();
  }
  QRhiBuffer* get_cell_buffer() const {
    return cell_buffer_.get();
  }
  int get_cell_count() const {
    return cell_count_;
  }

private:
  QRhi* rhi_ = nullptr;
  std::vector<Grid> grids_;
  std::vector<int> grid_bodies_;  /*!< body of each grid */
  std::vector<int> grid_of_body_; /*!< grid of each body, -1 none */
  int cell_count_ = 0;
  std::unique_ptr<QRhiBuffer> grid_buffer_;
  std::unique_ptr<QRhiBuffer> cell_buffer_;
};

} // namespace gui
} // namespace shift

#endif // SHIFT_GUI_WET_SURFACES_H_
