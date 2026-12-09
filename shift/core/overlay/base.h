#ifndef SHIFT_OVERLAY_BASE_H_
#define SHIFT_OVERLAY_BASE_H_

#include <string>
#include <vector>

#include "shift/core/base.h"
#include "shift/core/parameter/list.h"

namespace shift {
namespace core {

class Context;

namespace overlay {

/*!
@brief An element of the overlay: quantities of the model that the viewer
draws over its viewport, on screen and in the video it exports

The elements are the entries of "overlay" at the root of the model file,
each created from its type (overlay::Readout, "readout", is the default):

\code{.json}
"overlay": [
  {"type": "readout", "name": "speed",
   "source": ["sensors", "polo__ground_speed", "value"],
   "scale": 2.2369363, "format": "%.0f", "units": " mph",
   "position": [0.96, 0.92], "anchor": "bottom_right", "size": 0.06}
]
\endcode

An element shows the values of its sources (get_sources), each an output of
a force module, sensor or controller, named as a logger names it
(logger::LoggedComponent): the kind of the component ("force_modules",
"sensors" or "controllers"), its name (the fully qualified name,
\<assembly\>__\<name\>, where the name alone is not unique) and the key of
the output; or the simulated time, ["time"]. The viewer records the sources
at each output time of a run, and shows them at the time shown, interpolated
linearly between the output times or, with interpolation "hold", as they were
at the last output time before it (for a gear, say). With update_rate, the
value shown changes at most that often: it is the value at the last multiple
of 1 / update_rate before the time shown, so that playback and video show the
same.
*/
class Base
  : public shift::core::Base
  , public shift::core::parameter::List {
public:
  /*! \brief a value an element shows: an output of a component, or the
   * time */
  struct Source {
    std::string kind;      /*!< "force_modules", "sensors" or "controllers" */
    std::string component; /*!< the fully qualified name of the component */
    std::string output;    /*!< the key of the output */
    bool time = false;     /*!< the simulated time rather than an output */
    const double* value = nullptr; /*!< the output, once connected */

    /*! the dataset of an HDF5 log that records it:
     * /\<kind\>/\<component\>/\<output\> */
    std::string LogPath() const {
      return "/" + kind + "/" + component + "/" + output;
    }
  };

  Base()
    : shift::core::Base("") {}
  virtual ~Base() override {}

  static const std::string get_array_key() {
    return "overlay";
  }
  static const std::string get_default_type() {
    return "readout";
  }

  const std::string& get_type() const {
    return type_;
  }
  /*! \brief whether the value shown is held from one output time to the
   * next (interpolation "hold") rather than interpolated linearly */
  bool holds() const {
    return interpolation_ == "hold";
  }
  /*! \brief Hz, the most often the value shown changes; 0: at every
   * frame */
  double get_update_rate() const {
    return update_rate_;
  }
  /*! \brief the time (s) whose values are shown at time t: t, or with
   * update_rate the last multiple of 1 / update_rate at or before it */
  double SampleTime(double t) const;

  /*! \brief the values the element shows, connected by Connect */
  const std::vector<Source>& get_sources() const {
    return sources_;
  }

  /*! \brief check the parameters that depend on each other; throws a
   * shift::core::Exception naming the element */
  virtual void Check() const;
  /*! \brief find each source among the active components of context;
   * throws if a component or an output does not exist or a name is
   * ambiguous */
  void Connect(const shift::core::Context& context);

protected:
  virtual void DeclareParameters() override;
  /*! \brief the sources as the model file names them, each ["time"] or
   * [kind, component, output] */
  virtual std::vector<std::vector<std::string>> SourceNames() const = 0;
  /*! \brief "Overlay 'name': ", for messages */
  std::string Prefix() const;

  std::string type_;
  std::string interpolation_ = "linear";
  double update_rate_ = 0.0;
  std::vector<Source> sources_;
};

} // namespace overlay
} // namespace core
} // namespace shift

#endif // SHIFT_OVERLAY_BASE_H_
