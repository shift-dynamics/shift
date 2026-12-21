#ifndef SHIFT_GUI_FLAMES_H_
#define SHIFT_GUI_FLAMES_H_

#include <vector>

#include "ksl/vec3.h"

namespace shift {
namespace gui {

/*! \brief a flame at a time, as drawn (48 bytes, as Flame in dust.glsl) */
struct Flame {
  float base[3];    /*!< its end at the tailpipe */
  float radius;     /*!< m, at its widest */
  float axis[3];    /*!< the way the gas goes, a unit vector */
  float length;     /*!< m */
  float brightness; /*!< 0 to 1 */
  float age;        /*!< s since it was lit */
  float seed;       /*!< 0 to 1: the shape of its tongues */
  float unused;
};
static_assert(sizeof(Flame) == 48, "Flame in dust.glsl");

/*!
@brief the flames at the tailpipes of engines, for drawing

Fuel that burns in the exhaust (the cut of the ignition as a dog box shifts
up, and anti-lag off the throttle) bangs, and its flame shoots out of the
tailpipe. The sound of the engine (shift::core::sensor::EngineSound) tells
when and how large each bang is, so that a flame is seen as its bang is heard
next to the car.

The gas leaves as a jet that the air stops: the tip of the flame is at
\f$L (1 - e^{-a/\tau})\f$ at its age \f$a\f$, with \f$L\f$ from 0.35 m for
the smallest bang to 1.15 m for the largest. The flame lives on fuel for
kBurning, and then lets go of the tailpipe and goes out in kDuration. The
lengths and the times are estimates from the look of rally cars.

What a flame looks like follows from its bang and its age alone, so a run
can be shown at any time and in any order.
*/
class Flames {
public:
  static constexpr double kBurning = 0.035;
  static constexpr double kDuration = 0.13;
  /*! the most drawn at a time, as in dust.glsl; the brightest are kept */
  static constexpr int kMost = 8;

  void Clear() {
    bangs_.clear();
  }
  /*! \brief a bang of the engine \p engine at \p time, of the size 0 to 1;
   * in the order of their times */
  void Add(int engine, double time, double size);
  /*! \brief the flames at a time of an engine whose tailpipe is at \p pipe
   * and blows along \p axis, added to \p flames */
  void At(int engine, double time, const ksl_vec3f_t& pipe,
          const ksl_vec3f_t& axis, std::vector<Flame>& flames) const;
  /*! \brief the light of the flames of an engine at a time, 1 for a
   * large one at its brightest */
  float Light(int engine, double time) const;
  bool is_empty() const {
    return bangs_.empty();
  }

private:
  struct Bang {
    int engine;
    double time;
    float size;
    float seed;
  };
  /*! \brief the first bang that may still burn at \p time */
  std::vector<Bang>::const_iterator First(double time) const;
  static float Brightness(float size, double age);

  std::vector<Bang> bangs_;
};

} // namespace gui
} // namespace shift

#endif
