#ifndef SHIFT_TERRAIN_TILE_GRID_H_
#define SHIFT_TERRAIN_TILE_GRID_H_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <type_traits>
#include <vector>

namespace shift {
namespace core {
namespace terrain {

/*!
@brief a grid of nx by ny values stored in square tiles of kSize by kSize,
only the tiles that hold a value

A map that covers a long, narrow area, e.g. the ground along a winding road,
fills a small part of its bounding rectangle: the tiles of the rest are not
stored. A value of a tile that is not stored, or not given in one that is,
is missing; floating point grids mark it NaN, integer grids missing().

Index (i, j) is column i along x and row j along y, x fastest within a tile.
*/
template <typename T>
class TileGrid {
public:
  static constexpr int kBits = 7;
  static constexpr long kSize = 1L << kBits; //!< values along a side of a tile
  static constexpr long kMask = kSize - 1;

  /*! \brief an empty grid of nx by ny values, all missing; missing marks
   * the values not given (ignored for floating point, which use NaN) */
  void Reset(long nx, long ny, T missing = T()) {
    nx_ = nx;
    ny_ = ny;
    tiles_x_ = (nx + kMask) >> kBits;
    tiles_y_ = (ny + kMask) >> kBits;
    missing_ = std::is_floating_point<T>::value ? T(NAN) : missing;
    tiles_.assign(size_t(tiles_x_) * size_t(tiles_y_), std::vector<T>());
  }

  void Clear() {
    Reset(0, 0, missing_);
  }

  bool empty() const {
    return nx_ == 0 || ny_ == 0;
  }

  /*! \brief whether value is the mark of a missing value */
  bool IsMissing(T value) const {
    if constexpr(std::is_floating_point<T>::value) {
      return std::isnan(value);
    } else {
      return value == missing_;
    }
  }

  /*! \brief the value at (i, j), 0 <= i < nx and 0 <= j < ny; missing if
   * its tile is not stored */
  T At(long i, long j) const {
    const std::vector<T>& tile =
      tiles_[size_t(j >> kBits) * size_t(tiles_x_) + size_t(i >> kBits)];
    return tile.empty() ? missing_
                        : tile[size_t(((j & kMask) << kBits) | (i & kMask))];
  }

  /*! \brief whether the value at (i, j) is given */
  bool Has(long i, long j) const {
    return !IsMissing(At(i, j));
  }

  /*! \brief set the value at (i, j), storing its tile if it is not */
  void Set(long i, long j, T value) {
    std::vector<T>& tile = Tile(i >> kBits, j >> kBits);
    if(tile.empty()) {
      tile.assign(size_t(kSize * kSize), missing_);
    }
    tile[size_t(((j & kMask) << kBits) | (i & kMask))] = value;
  }

  /*! \brief tile (tx, ty), empty if it is not stored: kSize by kSize
   * values, x fastest, missing beyond the grid */
  const std::vector<T>& Tile(long tx, long ty) const {
    return tiles_[size_t(ty) * size_t(tiles_x_) + size_t(tx)];
  }
  std::vector<T>& Tile(long tx, long ty) {
    return tiles_[size_t(ty) * size_t(tiles_x_) + size_t(tx)];
  }

  /*! \brief whether every value of the grid is given */
  bool IsComplete() const {
    for(long ty = 0; ty < tiles_y_; ty++) {
      for(long tx = 0; tx < tiles_x_; tx++) {
        const std::vector<T>& tile = Tile(tx, ty);
        if(tile.empty()) {
          return false;
        }
        const long w = std::min(kSize, nx_ - (tx << kBits));
        const long h = std::min(kSize, ny_ - (ty << kBits));
        for(long b = 0; b < h; b++) {
          for(long a = 0; a < w; a++) {
            if(IsMissing(tile[size_t((b << kBits) | a)])) {
              return false;
            }
          }
        }
      }
    }
    return true;
  }

  /*! \brief the number of tiles stored */
  long StoredTiles() const {
    long count = 0;
    for(const auto& tile : tiles_) {
      count += tile.empty() ? 0 : 1;
    }
    return count;
  }

  long get_nx() const {
    return nx_;
  }
  long get_ny() const {
    return ny_;
  }
  long get_tiles_x() const {
    return tiles_x_;
  }
  long get_tiles_y() const {
    return tiles_y_;
  }
  T get_missing() const {
    return missing_;
  }

private:
  long nx_ = 0;
  long ny_ = 0;
  long tiles_x_ = 0;
  long tiles_y_ = 0;
  T missing_ = std::is_floating_point<T>::value ? T(NAN) : T();
  std::vector<std::vector<T>> tiles_; //!< tiles_x_ by tiles_y_, x fastest
};

} // namespace terrain
} // namespace core
} // namespace shift

#endif
