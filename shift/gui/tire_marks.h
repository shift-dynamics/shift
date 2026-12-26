#ifndef SHIFT_GUI_TIRE_MARKS_H_
#define SHIFT_GUI_TIRE_MARKS_H_

#include <cstdint>
#include <vector>

#include "shift/gui/dust.h"

namespace shift {
namespace gui {

/*!
@brief The marks the tires leave on the ground (surface materials with
"marks", core::environment::GroundMarks), from the tires' path in the
results

Each wheel in contact with a marked ground lays a piece of mark from where
it was to where it is every kSpacing meters or more, as wide as its tread
and as strong as its load and slip make it,

\f[
s = \min\left(\frac{f_z}{f_{z,0}}, 1\right)
    \left(0.4 + 0.6 \min\left(\frac{|v_s|}{v_{s,0}}, 1\right)\right)
\f]

with \f$f_z\f$ the load, \f$f_{z,0}\f$ = kFullLoad, \f$v_s\f$ the speed of
the tread over the ground and \f$v_{s,0}\f$ = kFullSlip, and the time it
was laid. The pieces a point lies under darken it together, each by its
share 0.7 s of the material's darkening (1 - the product of 1 - 0.7 s),
those laid by time t only: the marks drawn are a function of the time shown
alone, the same after a seek as in a playback. ground.glsl (GroundMarkAt)
draws them from the pieces packed in a grid (Pack); At gives the same here.
*/
class TireMarks {
public:
  /*! m, the side of the squares of the grid */
  static constexpr float kCell = 2.f;
  /*! m, the least length of a piece */
  static constexpr float kSpacing = 0.15f;
  /*! m, a wheel that moved more between two times left the ground or was
   * set down elsewhere: no piece */
  static constexpr float kGap = 3.f;
  /*! N, the load of a mark of full strength */
  static constexpr float kFullLoad = 3500.f;
  /*! m/s, the speed of the tread over the ground of a mark of full
   * strength */
  static constexpr float kFullSlip = 3.f;
  /*! the most pieces under a point that it is darkened by */
  static constexpr int kMostUnder = 96;

  /*! a piece of mark: from x0, y0 to x1, y1 (world, m), laid at time t
   * (s), half as wide as the tread (m), of strength s (0 to 1); as eight
   * words of ground.glsl */
  struct Piece {
    float x0, y0, x1, y1;
    float t;
    float half_width;
    float strength;
    float unused;
  };

  /*! \brief no marks */
  void Clear();

  /*! \brief wheel \p index at time \p t, after its last; the ground's
   * marks of wheel.ground.marks */
  void AddWheel(int index, double t, const DustWheel& wheel);

  /*! \brief counts the changes, so that a viewer uploads them again */
  uint64_t get_version() const {
    return version_;
  }
  const std::vector<Piece>& get_pieces() const {
    return pieces_;
  }

  /*! \brief the share (0 to 1) a point x, y (world) is marked at time t, as
   * GroundMarkAt of ground.glsl */
  float At(float x, float y, double t) const;

  /*! \brief the pieces packed for ground.glsl: the grid's corner and 1 /
   * side in \p grid (x0, y0, 1 / kCell), its squares along x and y, and the
   * first word of its starts and of the pieces in \p info, counted from \p
   * first (the word of \p words[0] in the buffer). \p words gets the start
   * of each square's list in the lists, one more at the end, the lists (the
   * pieces over each square, in the order laid), and the pieces. None:
   * info[0] = 0 */
  void Pack(uint32_t first, std::vector<uint32_t>& words, float grid[3],
            int32_t info[4]) const;

private:
  struct Last {
    bool valid = false;
    float x = 0.f, y = 0.f;
    float strength = 0.f;
  };
  static float Strength(const DustWheel& wheel);
  /*! the squares of the grid of corner x0, y0 under piece p */
  static void Squares(const Piece& p, float x0, float y0, int& i0, int& j0,
                      int& i1, int& j1);
  static float SmoothStep(float e0, float e1, float x);
  /*! the share a piece darkens x, y by */
  static float Cover(const Piece& p, float x, float y);

  std::vector<Last> last_;
  std::vector<Piece> pieces_;
  uint64_t version_ = 0;
};

} // namespace gui
} // namespace shift

#endif
