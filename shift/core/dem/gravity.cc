#include "shift/core/dem/gravity.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>
#include <limits>
#include <numeric>

#include "shift/core/dem/dem.h"
#include "shift/core/exception.h"

namespace shift {
namespace core {
namespace dem {

/* the arithmetic of gravity_common.glsl, on floats, in its order */

struct GravityVec {
  float x, y, z;
};

static GravityVec operator+(GravityVec a, GravityVec b) {
  return {a.x + b.x, a.y + b.y, a.z + b.z};
}
static GravityVec operator-(GravityVec a, GravityVec b) {
  return {a.x - b.x, a.y - b.y, a.z - b.z};
}
static GravityVec operator*(float s, GravityVec a) {
  return {s * a.x, s * a.y, s * a.z};
}
static float Dot(GravityVec a, GravityVec b) {
  return a.x * b.x + a.y * b.y + a.z * b.z;
}

/*! a node of the tree, or a leaf: center of mass and mass, the quadrupole
(xx, yy, zz, xy; yz, zx) and, of a node, the square of its distance of
opening; the box of its particles' centers */
struct GravityNode {
  GravityVec c;
  float m;
  float q[6];
  float open2;
  GravityVec lo, hi;
};

/* m (3 d d^T - d^2 I) */
static void QuadrupoleOf(float m, GravityVec d, float q[6]) {
  const float d2 = Dot(d, d);
  q[0] = m * (3.0f * d.x * d.x - d2);
  q[1] = m * (3.0f * d.y * d.y - d2);
  q[2] = m * (3.0f * d.z * d.z - d2);
  q[3] = m * (3.0f * d.x * d.y);
  q[4] = m * (3.0f * d.y * d.z);
  q[5] = m * (3.0f * d.z * d.x);
}

static GravityNode Combine(const GravityNode& a, const GravityNode& b,
                           float opening) {
  GravityNode n;
  n.m = a.m + b.m;
  n.c = n.m > 0.0f ? (1.0f / n.m) * (a.m * a.c + b.m * b.c)
                   : 0.5f * (a.c + b.c);
  float qa[6], qb[6];
  QuadrupoleOf(a.m, a.c - n.c, qa);
  QuadrupoleOf(b.m, b.c - n.c, qb);
  for(int k = 0; k < 6; k++) {
    n.q[k] = (a.q[k] + qa[k]) + (b.q[k] + qb[k]);
  }
  n.lo = {std::min(a.lo.x, b.lo.x), std::min(a.lo.y, b.lo.y),
          std::min(a.lo.z, b.lo.z)};
  n.hi = {std::max(a.hi.x, b.hi.x), std::max(a.hi.y, b.hi.y),
          std::max(a.hi.z, b.hi.z)};
  const GravityVec extent = n.hi - n.lo;
  const float l = std::max(std::max(extent.x, extent.y), extent.z);
  const GravityVec offset = n.c - 0.5f * (n.lo + n.hi);
  const float open = l / opening + std::sqrt(Dot(offset, offset));
  n.open2 = open * open;
  return n;
}

static uint64_t Morton(uint32_t x, uint32_t y, uint32_t z) {
  const uint32_t c[3] = {x, y, z};
  uint64_t key = 0;
  for(uint32_t k = 0; k < shift::core::dem::kMortonBits; k++) {
    for(uint32_t a = 0; a < 3; a++) {
      key |= uint64_t((c[a] >> k) & 1u) << (3 * k + a);
    }
  }
  return key;
}

static int CountLeadingZeros(uint32_t v) {
  int n = 0;
  for(uint32_t bit = 0x80000000u; bit != 0u && (v & bit) == 0u; bit >>= 1) {
    n++;
  }
  return n;
}

/* the common prefix of sorted keys i and j, with their positions as the
tie-breaker; -1 for j outside */
static int Prefix(const std::vector<uint64_t>& keys, int i, int j) {
  if(j < 0 || j >= static_cast<int>(keys.size())) {
    return -1;
  }
  const uint64_t a = keys[i], b = keys[j];
  const uint32_t ah = uint32_t(a >> 32), bh = uint32_t(b >> 32);
  if(ah != bh) {
    return CountLeadingZeros(ah ^ bh);
  }
  if(a != b) {
    return 32 + CountLeadingZeros(uint32_t(a) ^ uint32_t(b));
  }
  return 64 + CountLeadingZeros(uint32_t(i) ^ uint32_t(j));
}

static const uint32_t kLeaf = 0x80000000u;

/* the children of internal node i (Karras 2012), as gravity_build.comp */
static void Children(const std::vector<uint64_t>& keys, int i,
                     uint32_t children[4]) {
  const int d = Prefix(keys, i, i + 1) - Prefix(keys, i, i - 1) > 0 ? 1 : -1;
  const int least = Prefix(keys, i, i - d);
  int most = 2;
  while(Prefix(keys, i, i + most * d) > least) {
    most *= 2;
  }
  int l = 0;
  for(int t = most / 2; t >= 1; t /= 2) {
    if(Prefix(keys, i, i + (l + t) * d) > least) {
      l += t;
    }
  }
  const int j = i + l * d;
  const int prefix = Prefix(keys, i, j);
  int s = 0;
  for(int t = (l + 1) / 2;; t = (t + 1) / 2) {
    if(Prefix(keys, i, i + (s + t) * d) > prefix) {
      s += t;
    }
    if(t == 1) {
      break;
    }
  }
  const int split = i + s * d + std::min(d, 0);
  children[0] = std::min(i, j) == split ? kLeaf | uint32_t(split)
                                        : uint32_t(split);
  children[1] = std::max(i, j) == split + 1 ? kLeaf | uint32_t(split + 1)
                                            : uint32_t(split + 1);
  children[2] = uint32_t(std::min(i, j));
  children[3] = uint32_t(std::max(i, j));
}

void SelfGravityAccelerations(
  const SelfGravity& settings, float cell,
  const std::vector<std::array<int32_t, 4>>& anchor,
  const std::vector<std::array<float, 4>>& offset,
  const std::vector<std::array<float, 4>>& mass,
  std::vector<std::array<float, 4>>& acceleration) {
  const size_t n = anchor.size();
  acceleration.assign(n, {0.0f, 0.0f, 0.0f, 0.0f});
  const float softening2 = settings.softening * settings.softening;
  auto mass_of = [&](size_t g) {
    return std::fabs(mass[anchor[g][3]][0]);
  };
  /* a pair, from the anchors */
  auto pair = [&](size_t i, size_t j, GravityVec x) {
    const std::array<int32_t, 4>& a = anchor[i];
    const std::array<int32_t, 4>& b = anchor[j];
    const GravityVec cells = {float(b[0] - a[0]), float(b[1] - a[1]),
                              float(b[2] - a[2])};
    const GravityVec d = GravityVec{cells.x * cell, cells.y * cell,
                                    cells.z * cell} +
                         (GravityVec{offset[j][0], offset[j][1], offset[j][2]} -
                          x);
    const float r2 = Dot(d, d) + softening2;
    if(!(r2 > 0.0f)) {
      return GravityVec{0.0f, 0.0f, 0.0f};
    }
    const float inverse = 1.0f / std::sqrt(r2);
    return (mass_of(j) * inverse * inverse * inverse) * d;
  };
  if(settings.opening <= 0.0f) {
    for(size_t i = 0; i < n; i++) {
      const GravityVec x = {offset[i][0], offset[i][1], offset[i][2]};
      GravityVec sum = {0.0f, 0.0f, 0.0f};
      for(size_t j = 0; j < n; j++) {
        if(j != i) {
          sum = sum + pair(i, j, x);
        }
      }
      const GravityVec a = settings.constant * sum;
      acceleration[i] = {a.x, a.y, a.z, 0.0f};
    }
    return;
  }
  if(n < 2) {
    return;
  }
  /* the keys, the order and the leaves */
  std::array<int32_t, 3> least, most;
  least.fill(std::numeric_limits<int32_t>::max());
  most.fill(std::numeric_limits<int32_t>::min());
  for(const auto& a : anchor) {
    for(int k = 0; k < 3; k++) {
      least[k] = std::min(least[k], a[k]);
      most[k] = std::max(most[k], a[k]);
    }
  }
  uint32_t span = 0;
  for(int k = 0; k < 3; k++) {
    span = std::max(span, uint32_t(most[k] - least[k]));
  }
  uint32_t shift = 0;
  while((span >> shift) >= (1u << kMortonBits)) {
    shift++;
  }
  std::vector<uint64_t> key(n);
  std::vector<uint32_t> order(n);
  for(size_t g = 0; g < n; g++) {
    const auto& a = anchor[g];
    key[g] = Morton(uint32_t(a[0] - least[0]) >> shift,
                    uint32_t(a[1] - least[1]) >> shift,
                    uint32_t(a[2] - least[2]) >> shift);
  }
  std::iota(order.begin(), order.end(), 0u);
  std::stable_sort(order.begin(), order.end(),
                   [&key](uint32_t a, uint32_t b) { return key[a] < key[b]; });
  std::vector<uint64_t> sorted(n);
  std::vector<GravityNode> leaves(n);
  for(size_t t = 0; t < n; t++) {
    const uint32_t g = order[t];
    sorted[t] = key[g];
    const auto& a = anchor[g];
    GravityNode& leaf = leaves[t];
    leaf.c = {float(a[0] - least[0]) * cell + offset[g][0],
              float(a[1] - least[1]) * cell + offset[g][1],
              float(a[2] - least[2]) * cell + offset[g][2]};
    leaf.m = mass_of(g);
    std::fill(leaf.q, leaf.q + 6, 0.0f);
    leaf.open2 = 0.0f;
    leaf.lo = leaf.hi = leaf.c;
  }
  /* the tree, and its nodes from the leaves up */
  std::vector<std::array<uint32_t, 4>> children(n - 1);
  for(size_t i = 0; i + 1 < n; i++) {
    Children(sorted, static_cast<int>(i), children[i].data());
  }
  std::vector<GravityNode> nodes(n - 1);
  auto node_of = [&](uint32_t c) -> const GravityNode& {
    return (c & kLeaf) != 0u ? leaves[c & ~kLeaf] : nodes[c];
  };
  /* post order, without recursion */
  {
    std::vector<std::pair<uint32_t, bool>> stack = {{0u, false}};
    while(!stack.empty()) {
      const auto [i, ready] = stack.back();
      stack.pop_back();
      if(ready) {
        nodes[i] = Combine(node_of(children[i][0]), node_of(children[i][1]),
                           settings.opening);
        continue;
      }
      stack.push_back({i, true});
      for(int k = 0; k < 2; k++) {
        if((children[i][k] & kLeaf) == 0u) {
          stack.push_back({children[i][k], false});
        }
      }
    }
  }
  /* the groups: the nodes of at most kGravityGroup particles whose parent has
  more, or the root, and the leaves whose parent has more */
  auto size_of = [&](uint32_t c) {
    return (c & kLeaf) != 0u ? 1u : children[c][3] - children[c][2] + 1u;
  };
  std::vector<uint32_t> groups;
  {
    std::vector<uint32_t> pending = {0u};
    while(!pending.empty()) {
      const uint32_t c = pending.back();
      pending.pop_back();
      if(size_of(c) <= kGravityGroup) {
        groups.push_back(c);
        continue;
      }
      pending.push_back(children[c][0]);
      pending.push_back(children[c][1]);
    }
  }
  /* each group's walk, as gravity_walk.comp takes it: rounds of up to
  kGravityGroup nodes off the top of the stack, each judged against the
  group's box, their far nodes, children and pairs in the order of the
  nodes; then each particle's sums of the far nodes and of the pairs, in the
  order of the lists */
  auto leaf_pair = [&](GravityVec x, const GravityNode& y) {
    const GravityVec d = y.c - x;
    const float r2 = Dot(d, d) + softening2;
    if(!(r2 > 0.0f)) {
      return GravityVec{0.0f, 0.0f, 0.0f};
    }
    const float inverse = 1.0f / std::sqrt(r2);
    return (y.m * inverse * inverse * inverse) * d;
  };
  std::vector<uint32_t> stack, far, pairs, next;
  for(const uint32_t group : groups) {
    uint32_t first, last;
    if((group & kLeaf) != 0u) {
      first = last = group & ~kLeaf;
    } else {
      first = children[group][2];
      last = children[group][3];
    }
    GravityVec low = leaves[first].c, high = leaves[first].c;
    for(uint32_t k = first + 1; k <= last; k++) {
      const GravityVec p = leaves[k].c;
      low = {std::min(low.x, p.x), std::min(low.y, p.y), std::min(low.z, p.z)};
      high = {std::max(high.x, p.x), std::max(high.y, p.y),
              std::max(high.z, p.z)};
    }
    stack.assign(1, 0u);
    far.clear();
    pairs.clear();
    while(!stack.empty()) {
      const size_t take = std::min<size_t>(kGravityGroup, stack.size());
      const size_t base = stack.size() - take;
      next.clear();
      for(size_t k = base; k < stack.size(); k++) {
        const uint32_t c = stack[k];
        if((c & kLeaf) != 0u) {
          pairs.push_back(c & ~kLeaf);
          continue;
        }
        const GravityNode& node = nodes[c];
        const GravityVec nearest = {std::clamp(node.c.x, low.x, high.x),
                                    std::clamp(node.c.y, low.y, high.y),
                                    std::clamp(node.c.z, low.z, high.z)};
        const GravityVec apart = node.c - nearest;
        const bool overlap = node.lo.x <= high.x && node.lo.y <= high.y &&
                             node.lo.z <= high.z && node.hi.x >= low.x &&
                             node.hi.y >= low.y && node.hi.z >= low.z;
        if(!overlap && Dot(apart, apart) > node.open2) {
          far.push_back(c);
          continue;
        }
        const auto& range = children[c];
        if(range[3] - range[2] + 1 > kGravityBucket) {
          next.push_back(range[0]);
          next.push_back(range[1]);
          continue;
        }
        for(uint32_t leaf = range[2]; leaf <= range[3]; leaf++) {
          pairs.push_back(leaf);
        }
      }
      stack.resize(base);
      stack.insert(stack.end(), next.begin(), next.end());
      if(stack.size() > kGravityStackRoom) {
        throw shift::core::Exception(
          "DEM: the walk of the tree of the particles' gravity needs more room "
          "than it has (" + std::to_string(kGravityStackRoom) + " nodes)");
      }
    }
    for(uint32_t t = first; t <= last; t++) {
      const GravityVec x = leaves[t].c;
      GravityVec sum_far = {0.0f, 0.0f, 0.0f}, sum_pair = {0.0f, 0.0f, 0.0f};
      for(const uint32_t c : far) {
        const GravityNode& node = nodes[c];
        const GravityVec d = node.c - x;
        const float r2 = Dot(d, d);
        const float inverse = 1.0f / std::sqrt(r2 + softening2);
        const GravityVec monopole = (node.m * inverse * inverse * inverse) * d;
        const float inverse2 = 1.0f / r2;
        const float inverse5 = inverse2 * inverse2 / std::sqrt(r2);
        const GravityVec r = {-d.x, -d.y, -d.z};
        const float* q = node.q;
        const GravityVec qr = {q[0] * r.x + q[3] * r.y + q[5] * r.z,
                               q[3] * r.x + q[1] * r.y + q[4] * r.z,
                               q[5] * r.x + q[4] * r.y + q[2] * r.z};
        const float rqr = Dot(r, qr);
        sum_far = sum_far +
                  (monopole +
                   (inverse5 * qr + (-2.5f * rqr * inverse5 * inverse2) * r));
      }
      for(const uint32_t leaf : pairs) {
        if(leaf != t) {
          sum_pair = sum_pair + leaf_pair(x, leaves[leaf]);
        }
      }
      const GravityVec a = settings.constant * (sum_far + sum_pair);
      acceleration[order[t]] = {a.x, a.y, a.z, 0.0f};
    }
  }
}

} // namespace dem
} // namespace core
} // namespace shift
