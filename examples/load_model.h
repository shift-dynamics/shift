#ifndef EXAMPLES_LOAD_MODEL_H_
#define EXAMPLES_LOAD_MODEL_H_

#include <string>

#include <json/json.h>

#include "shift/core/context.h"
#include "shift/core/parameter/include.h"

namespace shift {
namespace examples {

/*! \brief load the model of a file without its loggers, for a program that
 * reads a model and does not run it: a logger opens its file for writing as
 * the model is loaded, which would empty a recording of that name */
inline void LoadWithoutLoggers(shift::core::Context& context,
                               const std::string& filename) {
  shift::core::parameter::Origins origins;
  Json::Value model =
    shift::core::parameter::Include::ReadFile(filename, nullptr, &origins);
  if(model.isObject() && model["model_parameters"].isObject()) {
    model["model_parameters"].removeMember("loggers");
  }
  context.LoadJSON(model, filename, &origins);
}

} // namespace examples
} // namespace shift

#endif
