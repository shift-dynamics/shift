#ifndef SHIFT_GUI_WET_SURFACES_H_
#define SHIFT_GUI_WET_SURFACES_H_

#include <cstdint>
#include <memory>
#include <vector>

#include <rhi/qrhi.h>

#include "ksl/vec3.h"
#include "shift/gui/scene.h"

namespace shift {
namespace gui {

/*!
@brief the wetness of the bodies that a liquid (SceneParticles::liquid)
meets, as the viewport draws it: where a body was in the liquid or in its
spray, its surfaces look wet, and they dry off over time

Each body that moves and has meshes (not the fixed body, which holds the
terrains and the scenery) gets a grid of cells over the box of its meshes,
in its own coordinates, so that the cells move with it, and the meshes'
levels of detail and the instances of a mesh shared by several bodies (the
wheels) each look up their own body's. A cell holds the wetness of the
surface through it, its soak s (1 where it was under the liquid, less where
only spray reached it), and the time a since it was last in the liquid,
which passes faster as the body moves through the air (Update).

In each frame whose time differs from the last, two compute passes update
them:
- wet_touch.comp: each particle of a liquid marks the cells within the
  reach of a particle spacing of its centre, more the nearer, so that the
  cells at the surface of a body under the liquid, a spacing or less from
  the nearest particles, are reached; flying particles mark the spray;
- wet_update.comp: a cell marked, or under still water (SceneParticles::
  still), is soaked and its time set to 0; any other's time grows.
Playing back in time (a time before the last) dries them all, and they wet
again as the time runs forward.

The surfaces look the cells up (wet.glsl, in mesh.frag and raytrace.comp)
and dry in two stages: the film of water runs off in the run-off time
(seconds), faster from steep faces than from level tops; what is left, a
damp layer, evaporates in the evaporation time (minutes), faster on faces
toward the sun and slower on the undersides, in patches where it is
thinner. A wet film makes a surface smooth; absorbent materials (rough
dielectrics: rubber, canvas, matte plastic) darken as water fills their
pores, glossy paint and metals hardly do (Jensen, Legakis and Dorsey 1999,
Lagarde 2013). Both times scale with set_drying_scale.
*/
class WetSurfaces {
public:
  /*! the run-off time of the film at a drying scale of 1 (s): on a level
   * top; a vertical face drains in 0.3 of it */
  static constexpr float kRunOffTime = 20.f;
  /*! the evaporation time of the damp layer at a drying scale of 1 (s):
   * about a quarter of an hour in the open */
  static constexpr float kEvaporationTime = 900.f;
  /*! the speed through the air (m/s) at which the cells dry twice as fast
   * as standing */
  static constexpr float kAirSpeed = 5.f;
  /*! the side of the cells (m), larger where a body's grid would hold more
   * than kMaxCells of them */
  static constexpr float kCellSize = 0.03f;
  static constexpr int kMaxCells = 1 << 22;
  /*! the most grids (bodies) */
  static constexpr int kMaxGrids = 256;

  /*! \brief a grid as the shaders read it (WetGrid in wet_common.glsl) */
  struct Grid {
    float world_to_grid[16]; /*!< world to cell coordinates, column major */
    float grid_to_world[16];
    int32_t dims[4];   /*!< cells along x, y, z; w: its first cell */
    float params[4];   /*!< x: cell size (m), y: the rate its time passes */
  };

  /*! \brief the drying times and what the update passes take, ahead of the
   * grids (WetHeader in wet_common.glsl) */
  struct Header {
    float times[4];  /*!< x: run-off (s), y: evaporation (s), z: grids, w: 1
                      * to dry all first */
    float frame[4];  /*!< x: time step (s), y: reach of a particle (m), z:
                      * cells in all */
    float still[4];  /*!< x: level (z), y: 1 if any */
    float still_extent[4];
    float still_box[4];
  };

  /*! \brief a liquid's particles for the touch pass */
  struct Source {
    QRhiBuffer* centers = nullptr; /*!< vec4 each, the centre in xyz */
    uint32_t count = 0;
  };

  explicit WetSurfaces(QRhi* rhi);
  ~WetSurfaces();
  WetSurfaces(const WetSurfaces&) = delete;
  WetSurfaces& operator=(const WetSurfaces&) = delete;

  /*! \brief the grids of the bodies of scene that move and have meshes, if
   * it has a liquid, else none; all dry */
  void Build(const Scene& scene, QRhiResourceUpdateBatch* batch);
  /*! \brief the grids of these bodies' boxes (body coordinates), in the
   * order given; all dry. A body index below 0 gets no grid */
  void Build(const std::vector<int>& bodies,
             const std::vector<ksl_vec3f_t>& box_min,
             const std::vector<ksl_vec3f_t>& box_max,
             QRhiResourceUpdateBatch* batch);

  /*! \brief the grid of body + 1 (0: none), as the instances carry it */
  int GridOf(int body) const {
    return body >= 0 && size_t(body) < grid_of_body_.size()
             ? grid_of_body_[size_t(body)] + 1
             : 0;
  }
  bool empty() const {
    return grids_.empty();
  }

  /*! \brief the drying times multiplied by scale (1: as in the open; less
   * dries faster, for a demonstration) */
  void set_drying_scale(float scale) {
    drying_scale_ = scale;
  }
  float get_drying_scale() const {
    return drying_scale_;
  }

  /*! \brief the still water around the liquids (SceneParticles::still) */
  void set_still_water(bool still, float level, const float extent[4],
                       const float box[4]);

  /*! \brief the cells at time, the bodies at poses (body to world, by body
   * index), the liquids' particles in sources, spacing apart: wet where
   * they reach, drier elsewhere. Nothing is done at the time of the last
   * update; before it, all dry first. The passes take batch; returns the
   * batch for what follows (a new one if it was taken) */
  QRhiResourceUpdateBatch* Update(QRhiCommandBuffer* cb,
                                  QRhiResourceUpdateBatch* batch, double time,
                                  const std::vector<ksl_SE3f_t>& poses,
                                  const std::vector<Source>& sources,
                                  float spacing);

  /*! \brief the grids (Header, then a Grid each) and the cells (vec2 each:
   * soak, time since last wet), for the surfaces' bindings; placeholders
   * before Build */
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
  bool MakePipelines();
  void MakeBuffers();

  QRhi* rhi_ = nullptr;
  std::vector<Grid> grids_;
  std::vector<int> grid_bodies_;     /*!< body of each grid */
  std::vector<int> grid_of_body_;    /*!< grid of each body, -1 none */
  std::vector<ksl_vec3f_t> origins_; /*!< of each grid, body coordinates */
  int cell_count_ = 0;
  float drying_scale_ = 1.f;
  Header header_ = {};
  bool known_ = false; /*!< a time was updated */
  double last_time_ = 0.0;
  std::vector<ksl_SE3f_t> last_poses_;

  std::unique_ptr<QRhiBuffer> grid_buffer_;
  std::unique_ptr<QRhiBuffer> cell_buffer_;
  std::unique_ptr<QRhiBuffer> touch_buffer_;
  std::unique_ptr<QRhiBuffer> no_centers_;
  std::unique_ptr<QRhiBuffer> update_ubo_;
  std::unique_ptr<QRhiShaderResourceBindings> update_bindings_;
  std::unique_ptr<QRhiComputePipeline> touch_pipeline_;
  std::unique_ptr<QRhiComputePipeline> update_pipeline_;
  /*! the touch pass of each source: its uniforms and bindings */
  struct SourceBindings {
    std::unique_ptr<QRhiBuffer> ubo;
    std::unique_ptr<QRhiShaderResourceBindings> bindings;
    QRhiBuffer* centers = nullptr;
  };
  std::vector<SourceBindings> source_bindings_;
};

} // namespace gui
} // namespace shift

#endif // SHIFT_GUI_WET_SURFACES_H_
