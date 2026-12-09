#ifndef SHIFT_GUI_TERRAIN_TREE_H_
#define SHIFT_GUI_TERRAIN_TREE_H_

#include <cstdint>
#include <functional>
#include <vector>

#include "shift/core/terrain/tile_grid.h"
#include "shift/gui/scene.h"

namespace shift {
namespace gui {

/*!
@brief where a sparse terrain (SceneTerrain with tile_size) has a surface, as
squares of its finest cells, to draw it in pieces of sizes that suit each
place

Node (m, a, b) is the square of 2^m by 2^m cells of the finest level from
cell (2^m a, 2^m b); its four children are the nodes of m - 1 in it. A cell
of level l of the terrain is node (l, a, b): it has a surface if the level
has the control points about it (all 4 x 4 for the bicubic surface, the 4
corners for the bilinear), and then so has every node in it, whatever finer
levels hold. A node is whole if every cell of the finest level in it (within
the extent) has a surface, partly whole if some has, and empty otherwise.

Leaves divides the terrain into whole nodes, from the largest down, as a
caller decides for each, so that nodes side by side differ by at most a
factor of 2 in size; drawn with a grid of 2n squares a side, and n along the
sides where a node is beside a larger one, the nodes meet vertex to vertex.
*/
class TerrainTree {
public:
  /*! the finest level of none */
  static constexpr int kNoLevel = 31;

  /*! \brief what is known of a node */
  struct Node {
    int state = 0;        /*!< 0 empty, 1 partly whole, 2 whole */
    int finest = kNoLevel; /*!< the finest level with a surface in it */
    /*! the finest level with a surface over all of it, kNoLevel if none */
    int cover = kNoLevel;
    float z0 = 0.f; /*!< the least z of the control points about it */
    float z1 = 0.f; /*!< the greatest */
  };

  /*! \brief a node of the division (Leaves) */
  struct Leaf {
    int m = 0;
    long a = 0, b = 0;
    /*! bit s set where the node beside side s is larger: s = 0 the side
     * of least x, 1 of least y, 2 of greatest x, 3 of greatest y */
    uint8_t larger = 0;
    Node node;
  };

  /*! \brief the nodes of terrain, which has tiles (tile_size > 0) */
  void Build(const SceneTerrain& terrain);

  bool empty() const {
    return info_.empty();
  }
  /*! \brief cells of the finest level over the extent, along x and y */
  long get_cells_x() const {
    return cells_x_;
  }
  long get_cells_y() const {
    return cells_y_;
  }

  /*!
  @brief the division of the terrain into whole nodes, of m at least least:
  from the largest nodes, those partly whole are divided, and those whole
  where split(m, a, b, node) is true; then more, until nodes side by side
  differ by at most a factor of 2. Nodes of least that are only partly
  whole are left out.
  */
  void Leaves(int least,
              const std::function<bool(int, long, long, const Node&)>& split,
              std::vector<Leaf>& leaves) const;

private:
  /*! \brief node (m, a, b) as Build found it, from the levels of m and
   * finer alone */
  Node Stored(int m, long a, long b) const;
  /*! \brief node (m, a, b) within parent, which may cover it */
  Node Within(int m, long a, long b, const Node& parent) const;

  long cells_x_ = 0;
  long cells_y_ = 0;
  int top_ = 0; /*!< m of the largest nodes */
  /*! of each m: the state of each node | 4 if a level covers it, | the
   * finest level in it << 3 (kNoLevel for none) */
  std::vector<core::terrain::TileGrid<uint8_t>> info_;
  std::vector<core::terrain::TileGrid<float>> z_min_;
  std::vector<core::terrain::TileGrid<float>> z_max_;
};

} // namespace gui
} // namespace shift

#endif
