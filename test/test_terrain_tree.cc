/* the division of a sparse terrain of levels into patches
(gui::TerrainTree): whole, without overlaps, covering the terrain, and
patches side by side at most a factor of 2 apart in size, with the sides
beside a larger patch marked */

#include <cstdlib>
#include <vector>

#include <gtest/gtest.h>

#include "shift/gui/terrain_tree.h"

/* level l of terrain, of n control points a side, with the tiles of present
(x, y of each), the others missing */
static void AddLevel(shift::gui::SceneTerrain& terrain, int n,
                     const std::vector<std::pair<int, int>>& present) {
  const int size = terrain.tile_size;
  shift::gui::SceneTerrain::Level level;
  level.width = level.height = n;
  level.tiles_x = level.tiles_y = (n + size - 1) / size;
  level.table = int(terrain.tile_table.size());
  terrain.tile_table.resize(terrain.tile_table.size() +
                              size_t(level.tiles_x) * size_t(level.tiles_y),
                            -1);
  for(const auto& [x, y] : present) {
    terrain.tile_table[size_t(level.table + y * level.tiles_x + x)] =
      int32_t(terrain.z.size() / (size_t(size) * size_t(size)));
    terrain.z.resize(terrain.z.size() + size_t(size) * size_t(size), 0.25f);
  }
  terrain.levels.push_back(level);
}

TEST(TerrainTree, BalancedLeaves) {
  shift::gui::SceneTerrain terrain;
  terrain.tile_size = 128;
  terrain.bicubic = true;
  terrain.x_scale = terrain.y_scale = 0.5f;
  // level 0: 1025 points a side, 4 tiles in the middle; level 1 empty;
  // level 2: 257 a side, whole
  AddLevel(terrain, 1025, {{3, 3}, {4, 3}, {3, 4}, {4, 4}});
  AddLevel(terrain, 513, {});
  std::vector<std::pair<int, int>> all;
  for(int y = 0; y < 3; y++) {
    for(int x = 0; x < 3; x++) {
      all.push_back({x, y});
    }
  }
  AddLevel(terrain, 257, all);
  terrain.width = terrain.height = 1025;

  shift::gui::TerrainTree tree;
  tree.Build(terrain);
  ASSERT_EQ(tree.get_cells_x(), 1024);
  ASSERT_EQ(tree.get_cells_y(), 1024);

  // divided while larger than a quarter of the distance from cell 520, 520
  std::vector<shift::gui::TerrainTree::Leaf> leaves;
  tree.Leaves(
    2,
    [](int m, long a, long b, const shift::gui::TerrainTree::Node& node) {
      if(m <= node.finest + 2) {
        return false;
      }
      const long side = 1L << m;
      const long dx = std::max({a * side - 520, 520 - (a + 1) * side, 0L});
      const long dy = std::max({b * side - 520, 520 - (b + 1) * side, 0L});
      return 4 * side > dx + dy;
    },
    leaves);
  ASSERT_FALSE(leaves.empty());

  // each cell's leaf: one each
  const long n = 1024;
  std::vector<int> owner(size_t(n * n), -1);
  for(size_t k = 0; k < leaves.size(); k++) {
    const auto& leaf = leaves[k];
    EXPECT_EQ(leaf.node.state, 2);
    EXPECT_GE(leaf.m, 2);
    const long side = 1L << leaf.m;
    for(long j = leaf.b * side; j < (leaf.b + 1) * side; j++) {
      for(long i = leaf.a * side; i < (leaf.a + 1) * side; i++) {
        ASSERT_EQ(owner[size_t(j * n + i)], -1) << "overlap at " << i << ", "
                                                << j;
        owner[size_t(j * n + i)] = int(k);
      }
    }
  }
  for(long c = 0; c < n * n; c++) {
    ASSERT_GE(owner[size_t(c)], 0) << "no leaf at " << c % n << ", " << c / n;
  }

  // the leaves beside each: at most a factor of 2 apart, the larger marked
  const long dx[4] = {-1, 0, 1, 0}, dy[4] = {0, -1, 0, 1};
  int marked = 0;
  for(const auto& leaf : leaves) {
    const long side = 1L << leaf.m;
    for(int s = 0; s < 4; s++) {
      bool larger = false;
      bool inside = false;
      for(long t = 0; t < side; t++) {
        long i = dx[s] < 0   ? leaf.a * side - 1
                 : dx[s] > 0 ? (leaf.a + 1) * side
                             : leaf.a * side + t;
        long j = dy[s] < 0   ? leaf.b * side - 1
                 : dy[s] > 0 ? (leaf.b + 1) * side
                             : leaf.b * side + t;
        if(i < 0 || j < 0 || i >= n || j >= n) {
          continue;
        }
        inside = true;
        const auto& other = leaves[size_t(owner[size_t(j * n + i)])];
        EXPECT_LE(std::abs(other.m - leaf.m), 1);
        larger = larger || other.m > leaf.m;
      }
      if(inside) {
        EXPECT_EQ(bool(leaf.larger & (1 << s)), larger)
          << "m " << leaf.m << " at " << leaf.a << ", " << leaf.b
          << " side " << s;
        marked += larger ? 1 : 0;
      }
    }
  }
  EXPECT_GT(marked, 0);

  // at the middle, the finest level, in patches of 4 cells
  const auto& middle = leaves[size_t(owner[size_t(520 * n + 520)])];
  EXPECT_EQ(middle.node.finest, 0);
  EXPECT_EQ(middle.m, 2);
  // far off, level 2 alone
  const auto& corner = leaves[size_t(owner[0])];
  EXPECT_EQ(corner.node.finest, 2);
  EXPECT_GT(corner.m, 4);
}
