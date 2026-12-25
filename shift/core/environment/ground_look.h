#ifndef SHIFT_ENVIRONMENT_GROUND_LOOK_H_
#define SHIFT_ENVIRONMENT_GROUND_LOOK_H_

#include <string>

#include "shift/core/parameter/list.h"

namespace shift {
namespace core {
namespace environment {

/*!
@brief How the look of a surface material varies over the ground ("variation"
of a surface material): its brightness and hue over patches tens of meters
across, and patches of lighter fines (the dry silt and sand left between the
stones) a few meters across, so that a texture tiled over a long road shows
no repeats. All of it is drawn by the viewer and the ray tracer from fixed
noise (the same every time); none of it changes the dynamics.

JSON (SI units), every key optional; without "scale" there is no variation:
\code
"variation": {"scale": 40.0, "brightness": 0.15, "hue": 0.04,
              "fines": 0.35, "fines_scale": 5.0}
\endcode
*/
class GroundVariation : public parameter::List {
public:
  GroundVariation() {
    DeclareParameters();
  }
  virtual ~GroundVariation() override {}

  /*! \brief throws if a value is out of range, naming the owner */
  void Check(const std::string& owner) const;

  /*! m, the size of the patches of brightness and hue; 0: none */
  double get_scale() const {
    return scale_;
  }
  double get_brightness() const {
    return brightness_;
  }
  double get_hue() const {
    return hue_;
  }
  double get_fines() const {
    return fines_;
  }
  double get_fines_scale() const {
    return fines_scale_;
  }

protected:
  void DeclareParameters() override;

private:
  double scale_ = 0.0;
  double brightness_ = 0.0;
  double hue_ = 0.0;
  double fines_ = 0.0;
  double fines_scale_ = 5.0;
};

/*!
@brief Loose stones drawn over a surface material ("stones_layer"): each cell
of a jittered grid (Worley 1996) holds at most one stone, an ellipse of
random size, turn and shade, raised as a low dome; two sizes of cell, the
median diameter and two and a half times it, so that the stones are of mixed
sizes. Drawn by the viewer and the ray tracer from a fixed hash; not a
texture, so they never repeat. The dynamics do not see them (the stones of
the tires' sound are the material's "stones").

JSON (SI units), every key optional; without "coverage" there are none:
\code
"stones_layer": {"coverage": 0.45, "size": 0.025, "relief": 0.008,
                 "shade": 0.35}
\endcode
*/
class GroundStones : public parameter::List {
public:
  GroundStones() {
    DeclareParameters();
  }
  virtual ~GroundStones() override {}

  void Check(const std::string& owner) const;

  double get_coverage() const {
    return coverage_;
  }
  double get_size() const {
    return size_;
  }
  double get_relief() const {
    return relief_;
  }
  double get_shade() const {
    return shade_;
  }

protected:
  void DeclareParameters() override;

private:
  double coverage_ = 0.0;
  double size_ = 0.02;
  double relief_ = 0.005;
  double shade_ = 0.3;
};

/*!
@brief The marks the tires leave on a surface material ("marks"): where a
tire has rolled, the ground is darkened by up to darkening (its loose
stones pressed in and swept aside, the damp underneath bared) and its stones
smoothed away by smoothing (0 to 1), more the more load and slip the tire
had. The viewer draws them from the tires' path in the results, so that the
marks of a playback are those of the time shown, also after a seek.

JSON, every key optional; without "darkening" there are no marks:
\code
"marks": {"darkening": 0.25, "smoothing": 0.6}
\endcode
*/
class GroundMarks : public parameter::List {
public:
  GroundMarks() {
    DeclareParameters();
  }
  virtual ~GroundMarks() override {}

  void Check(const std::string& owner) const;

  double get_darkening() const {
    return darkening_;
  }
  double get_smoothing() const {
    return smoothing_;
  }

protected:
  void DeclareParameters() override;

private:
  double darkening_ = 0.0;
  double smoothing_ = 0.5;
};

/*!
@brief The stones a tire throws from a surface material ("thrown_stones"),
drawn by the viewer one by one besides the dust (gui::Debris): their
diameters follow a Rosin-Rammler distribution, the share by mass finer than
d being 1 - exp(-(d / d63)^n) (Rosin and Rammler 1933), with d63 =
median / ln(2)^(1/n), from smallest to largest; each flies with drag,
bounces off the ground with the restitution and comes to rest. Their mass
is the share of the loose layer (the material's loose_depth and
bulk_density) the tread throws, as for the dust's grit.

JSON (SI units), every key optional; without "median" none are drawn:
\code
"thrown_stones": {"median": 0.008, "spread": 1.5, "smallest": 0.003,
                  "largest": 0.03, "restitution": 0.3}
\endcode
*/
class ThrownStones : public parameter::List {
public:
  ThrownStones() {
    DeclareParameters();
  }
  virtual ~ThrownStones() override {}

  void Check(const std::string& owner) const;

  double get_median() const {
    return median_;
  }
  double get_spread() const {
    return spread_;
  }
  double get_smallest() const {
    return smallest_;
  }
  double get_largest() const {
    return largest_;
  }
  double get_restitution() const {
    return restitution_;
  }

protected:
  void DeclareParameters() override;

private:
  double median_ = 0.0;
  double spread_ = 1.5;
  double smallest_ = 0.003;
  double largest_ = 0.03;
  double restitution_ = 0.3;
};

} // namespace environment
} // namespace core
} // namespace shift

#endif
