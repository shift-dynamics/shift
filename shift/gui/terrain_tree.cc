#include "shift/gui/terrain_tree.h"

#include <algorithm>
#include <cmath>
#include <deque>
#include <unordered_map>

namespace shift {
namespace gui {

/* the largest nodes are at most this m: the viewer packs a patch's size in
4 bits, from 2^2 cells */
static constexpr int kTopMost = 17;

static uint8_t Pack(int state, bool covered, int finest) {
  return uint8_t(state | (covered ? 4 : 0) | (finest << 3));
}

void shift::gui::TerrainTree::Build(const SceneTerrain& terrain) {
  info_.clear();
  z_min_.clear();
  z_max_.clear();
  const int size = terrain.tile_size;
  const int levels = int(terrain.levels.size());
  if(size <= 0 || levels == 0) {
    return;
  }
  cells_x_ = cells_y_ = 0;
  for(int l = 0; l < levels; l++) {
    cells_x_ = std::max(cells_x_, long(terrain.levels[size_t(l)].width - 1) << l);
    cells_y_ = std::max(cells_y_, long(terrain.levels[size_t(l)].height - 1)
                                    << l);
  }
  if(cells_x_ <= 0 || cells_y_ <= 0) {
    return;
  }
  top_ = 0;
  while((1L << top_) < std::max(cells_x_, cells_y_) && top_ < kTopMost) {
    top_++;
  }
  info_.resize(size_t(top_ + 1));
  z_min_.resize(size_t(top_ + 1));
  z_max_.resize(size_t(top_ + 1));
  for(int m = 0; m <= top_; m++) {
    const long nx = (cells_x_ + (1L << m) - 1) >> m;
    const long ny = (cells_y_ + (1L << m) - 1) >> m;
    info_[size_t(m)].Reset(nx, ny, 0);
    z_min_[size_t(m)].Reset(nx, ny);
    z_max_[size_t(m)].Reset(nx, ny);
  }

  /* the cells of each level with a surface: those with all the control
  points about them, found a tile at a time along rows and then columns */
  const bool bicubic = terrain.bicubic;
  const int before = bicubic ? 1 : 0, after = bicubic ? 2 : 1;
  const int span = before + after + 1;
  for(int l = 0; l < levels && l <= top_; l++) {
    const SceneTerrain::Level& level = terrain.levels[size_t(l)];
    const long n_x = level.width, n_y = level.height;
    /* control point (i, j), as terrain_common.glsl reads it: beyond the
    image, those of its edge, and of the bicubic surface the two at its
    edge; kMissingZ if one is missing */
    auto point = [&](long i, long j) {
      i = std::clamp(i, 0L, n_x - 1);
      j = std::clamp(j, 0L, n_y - 1);
      const int slot =
        terrain.tile_table[size_t(level.table) +
                           size_t(j / size) * size_t(level.tiles_x) +
                           size_t(i / size)];
      if(slot < 0) {
        return SceneTerrain::kMissingZ;
      }
      return terrain.z[size_t(slot) * size_t(size) * size_t(size) +
                       size_t(j % size) * size_t(size) + size_t(i % size)];
    };
    auto control = [&](long i, long j) {
      float z = point(i, j);
      if(bicubic) {
        /* the one more beyond an edge is made from the two at the edge */
        const long i2 = i < 0 ? 1 : i >= n_x ? n_x - 2 : i;
        const long j2 = j < 0 ? 1 : j >= n_y ? n_y - 2 : j;
        if(i2 != i || j2 != j) {
          z = std::max({z, point(i2, j), point(i, j2), point(i2, j2)});
        }
      }
      return z;
    };
    const long w = size + span - 1;
    std::vector<float> lo(size_t(w) * size_t(w)), hi(lo.size());
    std::vector<float> row_lo(size_t(size) * size_t(w)), row_hi(row_lo.size());
    for(int ty = 0; ty < level.tiles_y; ty++) {
      for(int tx = 0; tx < level.tiles_x; tx++) {
        if(terrain.tile_table[size_t(level.table) +
                              size_t(ty) * size_t(level.tiles_x) +
                              size_t(tx)] < 0) {
          continue; // a cell there lacks its own corner
        }
        const long i0 = long(tx) * size, j0 = long(ty) * size;
        for(long b = 0; b < w; b++) {
          for(long a = 0; a < w; a++) {
            const float z = control(i0 - before + a, j0 - before + b);
            lo[size_t(b * w + a)] = z;
            hi[size_t(b * w + a)] = z;
          }
        }
        /* the least and greatest of the span along x, then along y; a
        missing point (kMissingZ) is the greatest */
        for(long b = 0; b < w; b++) {
          for(long a = 0; a < size; a++) {
            float l0 = INFINITY, h0 = -INFINITY;
            for(int d = 0; d < span; d++) {
              l0 = std::min(l0, lo[size_t(b * w + a + d)]);
              h0 = std::max(h0, hi[size_t(b * w + a + d)]);
            }
            row_lo[size_t(b * size + a)] = l0;
            row_hi[size_t(b * size + a)] = h0;
          }
        }
        for(long b = 0; b < size && j0 + b < n_y - 1; b++) {
          for(long a = 0; a < size && i0 + a < n_x - 1; a++) {
            float l0 = INFINITY, h0 = -INFINITY;
            for(int d = 0; d < span; d++) {
              l0 = std::min(l0, row_lo[size_t((b + d) * size + a)]);
              h0 = std::max(h0, row_hi[size_t((b + d) * size + a)]);
            }
            if(h0 >= SceneTerrain::kMissingZ) {
              continue;
            }
            const long ca = i0 + a, cb = j0 + b;
            info_[size_t(l)].Set(ca, cb, Pack(2, true, l));
            z_min_[size_t(l)].Set(ca, cb, l0);
            z_max_[size_t(l)].Set(ca, cb, h0);
          }
        }
      }
    }
  }

  /* each node from its children, from the finest up; a level that covers a
  node makes it whole */
  for(int m = 1; m <= top_; m++) {
    const shift::core::terrain::TileGrid<uint8_t>& fine = info_[size_t(m - 1)];
    shift::core::terrain::TileGrid<uint8_t>& coarse = info_[size_t(m)];
    const long fine_x = fine.get_nx(), fine_y = fine.get_ny();
    for(long ty = 0; ty < fine.get_tiles_y(); ty++) {
      for(long tx = 0; tx < fine.get_tiles_x(); tx++) {
        if(fine.Tile(tx, ty).empty()) {
          continue;
        }
        /* the parents of the tile's nodes, whose children are all in it */
        const long a0 = (tx * shift::core::terrain::TileGrid<uint8_t>::kSize) >> 1, b0 = (ty * shift::core::terrain::TileGrid<uint8_t>::kSize) >> 1;
        for(long b = b0; b < b0 + shift::core::terrain::TileGrid<uint8_t>::kSize / 2 && b < coarse.get_ny();
            b++) {
          for(long a = a0; a < a0 + shift::core::terrain::TileGrid<uint8_t>::kSize / 2 && a < coarse.get_nx();
               a++) {
            const uint8_t own = coarse.At(a, b);
            bool all = true, some = false;
            int finest = (own & 3) ? (own >> 3) : kNoLevel;
            float lo = z_min_[size_t(m)].At(a, b);
            float hi = z_max_[size_t(m)].At(a, b);
            for(int q = 0; q < 4; q++) {
              const long ca = 2 * a + (q & 1), cb = 2 * b + (q >> 1);
              if(ca >= fine_x || cb >= fine_y) {
                continue; // beyond the extent
              }
              const uint8_t child = fine.At(ca, cb);
              const int state = child & 3;
              all = all && state == 2;
              some = some || state != 0;
              if(state != 0) {
                finest = std::min(finest, int(child >> 3));
                const float c0 = z_min_[size_t(m - 1)].At(ca, cb);
                const float c1 = z_max_[size_t(m - 1)].At(ca, cb);
                lo = std::isnan(lo) ? c0 : std::min(lo, c0);
                hi = std::isnan(hi) ? c1 : std::max(hi, c1);
              }
            }
            if(!some && !(own & 3)) {
              continue;
            }
            const bool covered = (own & 4) != 0;
            const int state = covered || all ? 2 : 1;
            coarse.Set(a, b, Pack(state, covered, finest));
            z_min_[size_t(m)].Set(a, b, lo);
            z_max_[size_t(m)].Set(a, b, hi);
          }
        }
      }
    }
  }
}

shift::gui::TerrainTree::Node
shift::gui::TerrainTree::Stored(int m, long a, long b) const {
  Node node;
  const shift::core::terrain::TileGrid<uint8_t>& grid = info_[size_t(m)];
  if(a < 0 || b < 0 || a >= grid.get_nx() || b >= grid.get_ny()) {
    return node;
  }
  const uint8_t info = grid.At(a, b);
  node.state = info & 3;
  if(node.state != 0) {
    node.finest = info >> 3;
    node.cover = (info & 4) ? m : kNoLevel;
    node.z0 = z_min_[size_t(m)].At(a, b);
    node.z1 = z_max_[size_t(m)].At(a, b);
  }
  return node;
}

shift::gui::TerrainTree::Node
shift::gui::TerrainTree::Within(int m, long a, long b,
                                const Node& parent) const {
  Node node = Stored(m, a, b);
  if(parent.state == 2 && parent.cover != kNoLevel) {
    /* a level covers the parent, and so this node */
    const bool own = node.state != 0;
    node.cover = std::min(node.cover, parent.cover);
    node.finest = own ? std::min(node.finest, node.cover) : node.cover;
    if(!own || node.state != 2) {
      node.z0 = own ? std::min(node.z0, parent.z0) : parent.z0;
      node.z1 = own ? std::max(node.z1, parent.z1) : parent.z1;
    }
    node.state = 2;
  }
  return node;
}

void shift::gui::TerrainTree::Leaves(
  int least, const std::function<bool(int, long, long, const Node&)>& split,
  std::vector<Leaf>& leaves) const {
  leaves.clear();
  if(info_.empty()) {
    return;
  }
  least = std::clamp(least, 0, top_);
  struct Record {
    Node node;
    bool leaf = true;
  };
  std::unordered_map<uint64_t, Record> nodes;
  auto key = [](int m, long a, long b) {
    return (uint64_t(m) << 58) | (uint64_t(a) << 29) | uint64_t(b);
  };
  auto find = [&](int m, long a, long b) -> Record* {
    if(a < 0 || b < 0 || m > top_) {
      return nullptr;
    }
    const auto it = nodes.find(key(m, a, b));
    return it == nodes.end() ? nullptr : &it->second;
  };
  std::deque<uint64_t> queue;
  /* node (m, a, b), divided while partly whole, and, if divide, while
  split says so; its leaves queued */
  std::function<void(int, long, long, const Node&, bool)> descend =
    [&](int m, long a, long b, const Node& node, bool divide) {
      if(node.state == 0) {
        return;
      }
      const bool deeper =
        m > least && (node.state == 1 || (divide && split(m, a, b, node)));
      if(node.state == 1 && !deeper) {
        return; // partly whole at the least size: left out
      }
      Record& record = nodes[key(m, a, b)];
      record.node = node;
      record.leaf = !deeper;
      if(!deeper) {
        queue.push_back(key(m, a, b));
        return;
      }
      for(int q = 0; q < 4; q++) {
        const long ca = 2 * a + (q & 1), cb = 2 * b + (q >> 1);
        descend(m - 1, ca, cb, Within(m - 1, ca, cb, node), divide);
      }
    };
  const Node none;
  const long roots_x = (cells_x_ + (1L << top_) - 1) >> top_;
  const long roots_y = (cells_y_ + (1L << top_) - 1) >> top_;
  for(long b = 0; b < roots_y; b++) {
    for(long a = 0; a < roots_x; a++) {
      descend(top_, a, b, Within(top_, a, b, none), true);
    }
  }
  /* the sides: -x, -y, +x, +y */
  const long dx[4] = {-1, 0, 1, 0}, dy[4] = {0, -1, 0, 1};
  /* nodes beside one another at most a factor of 2 apart: a leaf beside a
  node whose children beside it are divided is divided too */
  while(!queue.empty()) {
    const uint64_t k = queue.front();
    queue.pop_front();
    const int m = int(k >> 58);
    const long a = long((k >> 29) & ((1UL << 29) - 1));
    const long b = long(k & ((1UL << 29) - 1));
    Record* record = find(m, a, b);
    if(!record || !record->leaf || m <= least) {
      continue;
    }
    bool divide = false;
    for(int s = 0; s < 4 && !divide; s++) {
      const Record* side = find(m, a + dx[s], b + dy[s]);
      if(!side || side->leaf) {
        continue;
      }
      /* its two children beside this node */
      for(int t = 0; t < 2 && !divide; t++) {
        long ca = 2 * (a + dx[s]), cb = 2 * (b + dy[s]);
        if(dx[s] != 0) {
          ca += dx[s] < 0 ? 1 : 0;
          cb += t;
        } else {
          cb += dy[s] < 0 ? 1 : 0;
          ca += t;
        }
        const Record* child = find(m - 1, ca, cb);
        divide = child && !child->leaf;
      }
    }
    if(!divide) {
      continue;
    }
    const Node node = record->node;
    record->leaf = false;
    for(int q = 0; q < 4; q++) {
      const long ca = 2 * a + (q & 1), cb = 2 * b + (q >> 1);
      descend(m - 1, ca, cb, Within(m - 1, ca, cb, node), false);
    }
    /* the larger leaves beside it may now be beside its children */
    for(int s = 0; s < 4; s++) {
      const long na = a + dx[s], nb = b + dy[s];
      if(na < 0 || nb < 0 || find(m, na, nb)) {
        continue;
      }
      const Record* larger = find(m + 1, na >> 1, nb >> 1);
      if(larger && larger->leaf) {
        queue.push_back(key(m + 1, na >> 1, nb >> 1));
      }
    }
  }
  for(const auto& [k, record] : nodes) {
    if(!record.leaf) {
      continue;
    }
    Leaf leaf;
    leaf.m = int(k >> 58);
    leaf.a = long((k >> 29) & ((1UL << 29) - 1));
    leaf.b = long(k & ((1UL << 29) - 1));
    leaf.node = record.node;
    for(int s = 0; s < 4; s++) {
      const long na = leaf.a + dx[s], nb = leaf.b + dy[s];
      if(na < 0 || nb < 0 || find(leaf.m, na, nb)) {
        continue;
      }
      const Record* larger = find(leaf.m + 1, na >> 1, nb >> 1);
      if(larger && larger->leaf) {
        leaf.larger |= uint8_t(1 << s);
      }
    }
    leaves.push_back(leaf);
  }
  /* in the same order on every run */
  std::sort(leaves.begin(), leaves.end(), [](const Leaf& p, const Leaf& q) {
    return p.m != q.m ? p.m > q.m : p.b != q.b ? p.b < q.b : p.a < q.a;
  });
}

} // namespace gui
} // namespace shift
