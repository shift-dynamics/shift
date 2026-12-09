#ifndef SHIFT_OVERLAY_READOUT_H_
#define SHIFT_OVERLAY_READOUT_H_

#include <memory>
#include <string>
#include <vector>

#include "shift/core/overlay/base.h"
#include "shift/core/parameter/array.h"

namespace shift {
namespace core {
namespace overlay {

/*!
@brief Text written in place of the number of a readout where its value,
rounded, is value: "N" for gear 0, say
*/
class Label : public shift::core::parameter::List {
public:
  Label() {
    DeclareParameters();
  }
  virtual ~Label() override {}

  static const std::string get_array_key() {
    return "labels";
  }

  double value = 0.0;
  std::string text;

protected:
  virtual void DeclareParameters() override;
};

/*!
@brief A number of the model written over the viewport, with its label and
units, as the speedometer of a vehicle

\code{.json}
{"type": "readout", "name": "gear",
 "source": ["force_modules", "polo__powertrain", "gear"],
 "format": "%.0f", "label": "GEAR ",
 "labels": [{"value": 0, "text": "N"}, {"value": -1, "text": "R"}],
 "position": [0.96, 0.82], "anchor": "bottom_right", "size": 0.04,
 "interpolation": "hold"}
\endcode

The value v of the source (overlay::Base) is shown as
\f[ w = s \, v + o \f]
of the scale s and offset o, with |v| in place of v where absolute is true:
the source is in SI units, and the scale and offset convert it to those
shown, 2.2369363 for m/s to mph, 3.6 for m/s to km/h, 1.8 and -459.67 for K
to degrees Fahrenheit. Shift has no unit system of its own: units is text,
written after the number as given (" mph"), and label is text written before
it. format writes w, a printf conversion: one of %f, %e, %g or %d (%i), with
flags, width and precision, and %% for a percent sign. Where w, rounded,
equals the value of one of labels, its text is written in place of the
number; a value that is not finite is written as an em dash.

The readout is placed at position, fractions of the width and height of the
frame from its top left, by its anchor, the point of the text at position;
size is the height of the number as a fraction of the height of the frame,
so that it looks the same in a video of any size. The label and the units
are units_size and label_size of it. The number and units are drawn in
color, the label in label_color, on a rounded panel of background, or, where
background is transparent, with a shadow of color shadow. font names the
family, Inter when omitted, and weight the weight of the number.
*/
class Readout : public shift::core::overlay::Base {
public:
  Readout() {
    DeclareParameters();
  }
  virtual ~Readout() override {}

  static std::unique_ptr<Readout> Create();
  static bool is_registered() {
    return registered_;
  }

  /*! \brief the text of a value: the label, the number and the units */
  struct Text {
    std::string label;
    std::string number;
    std::string units;
  };
  /*! \brief the text of value, the value of the source */
  Text Format(double value) const;

  virtual void Check() const override;

  const std::vector<double>& get_position() const {
    return position_;
  }
  const std::string& get_anchor() const {
    return anchor_;
  }
  double get_size() const {
    return size_;
  }
  double get_units_size() const {
    return units_size_;
  }
  double get_label_size() const {
    return label_size_;
  }
  const std::string& get_font() const {
    return font_;
  }
  const std::string& get_weight() const {
    return weight_;
  }
  const std::vector<double>& get_color() const {
    return color_;
  }
  const std::vector<double>& get_label_color() const {
    return label_color_;
  }
  const std::vector<double>& get_background() const {
    return background_;
  }
  const std::vector<double>& get_shadow() const {
    return shadow_;
  }

  /*! \brief whether format is a printf conversion a readout writes (one of
   * %f, %F, %e, %E, %g, %G, %d or %i, with flags, width and precision, and
   * any %%); conversion receives it as a conversion of a double (%d as
   * %.0f, its width and flags kept) */
  static bool ParseFormat(const std::string& format, std::string& conversion);

protected:
  virtual void DeclareParameters() override;
  virtual std::vector<std::vector<std::string>> SourceNames() const override {
    return {source_};
  }

private:
  std::vector<std::string> source_;
  double scale_ = 1.0;
  double offset_ = 0.0;
  bool absolute_ = false;
  std::string format_ = "%g";
  shift::core::parameter::Array<shift::core::overlay::Label> labels_;
  std::string label_;
  std::string units_;
  std::vector<double> position_ = {0.04, 0.06};
  std::string anchor_ = "top_left";
  double size_ = 0.05;
  double units_size_ = 0.6;
  double label_size_ = 0.6;
  std::string font_;
  std::string weight_ = "semibold";
  std::vector<double> color_ = {1.0, 1.0, 1.0, 1.0};
  std::vector<double> label_color_ = {1.0, 1.0, 1.0, 0.75};
  std::vector<double> background_ = {0.0, 0.0, 0.0, 0.45};
  std::vector<double> shadow_ = {0.0, 0.0, 0.0, 0.6};
  /*! format as a conversion of a double, by Check */
  mutable std::string conversion_;

  static bool registered_;
};

} // namespace overlay
} // namespace core
} // namespace shift

#endif // SHIFT_OVERLAY_READOUT_H_
