#include "shift/core/overlay/base.h"

#include <algorithm>
#include <cmath>

#include "shift/core/context.h"
#include "shift/core/exception.h"

void shift::core::overlay::Base::DeclareParameters() {
  DeclareParameter("name", &name_,
                   "name of the element, unique in the overlay", true);
  DeclareParameter("type", &type_,
                   "type of the element: \"readout\" (overlay::Readout), "
                   "the default",
                   false);
  DeclareParameter("interpolation", &interpolation_,
                   "how the value shown between two output times is found: "
                   "\"linear\", interpolated linearly (the default), or "
                   "\"hold\", the value at the output time before, for a "
                   "value that steps, as a gear",
                   false, {"linear", "hold"});
  DeclareParameter("update_rate", &update_rate_,
                   "Hz, the most often the value shown changes, as on a real "
                   "display: the value at the last multiple of 1 / "
                   "update_rate before the time shown; 0 (the default) "
                   "changes it at every frame",
                   false);
}

std::string shift::core::overlay::Base::Prefix() const {
  return "Overlay '" + get_name() + "': ";
}

double shift::core::overlay::Base::SampleTime(double t) const {
  if(!(update_rate_ > 0.0)) {
    return t;
  }
  /* the multiple of the period at or before t, a multiple that t reaches
  within rounding counted as reached */
  const double k = std::floor(t * update_rate_ + 1e-9);
  return std::min(t, k / update_rate_);
}

void shift::core::overlay::Base::Check() const {
  if(!(update_rate_ >= 0.0) || !std::isfinite(update_rate_)) {
    throw shift::core::Exception(Prefix() +
                                 "update_rate must be 0 or more (Hz)");
  }
}

void shift::core::overlay::Base::Connect(const shift::core::Context& context) {
  sources_.clear();
  for(const auto& names : SourceNames()) {
    Source source;
    if(names.size() == 1 && names[0] == "time") {
      source.time = true;
      sources_.push_back(source);
      continue;
    }
    if(names.size() != 3) {
      throw shift::core::Exception(
        Prefix() + "source must be [\"time\"] or [kind, component, output], "
                   "kind \"force_modules\", \"sensors\" or \"controllers\"");
    }
    source.kind = names[0];
    source.output = names[2];
    const std::string prefix =
      Prefix() + "source: " + names[0] + ": '" + names[1] + "': ";
    const shift::core::parameter::List* component = nullptr;
    try {
      component =
        context.FindActiveComponent(names[0], names[1], &source.component);
      source.value = component->GetOutputAddress(names[2]);
    } catch(const shift::core::Exception& e) {
      throw shift::core::Exception(prefix + e.what());
    }
    sources_.push_back(source);
  }
}
