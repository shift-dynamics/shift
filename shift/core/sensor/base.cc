#include "shift/core/sensor/base.h"
#include "shift/core/checkpoint.h"
#include "shift/core/context.h"
#include "shift/core/sensor/body_load.h"
#include "shift/core/sensor/frame.h"
#include "shift/core/sensor/joint.h"
#include "shift/core/sensor/marker.h"
#include "shift/core/sensor/sound.h"
#include "shift/core/sensor/tire_sound.h"
#include "shift/core/sensor/wetness.h"

/* referencing each module's registration keeps its object file, and so its
registration, in the static library */
bool shift::core::sensor::Modules::is_initialized() {
  return shift::core::sensor::BodyLoad::is_registered() &&
         shift::core::sensor::Frame::is_registered() &&
         shift::core::sensor::Joint::is_registered() &&
         shift::core::sensor::Marker::is_registered() &&
         shift::core::sensor::EngineSound::is_registered() &&
         shift::core::sensor::TireSound::is_registered() &&
         shift::core::sensor::Wetness::is_registered();
}

void shift::core::sensor::Base::Load() {}

void shift::core::sensor::Base::Connect() {}

void shift::core::sensor::Base::DeclareParameters() {
  DeclareParameter("name", &name_, "User defined descriptive sensor name",
                   true);
  DeclareParameter("type", &type_, "sensor type", true);
  DeclareParameter("active", &active_,
                   "false loads the sensor without evaluating it", false);
}

void shift::core::sensor::Base::ActivateObjects(bool parent_is_active) {
  assert(context_);
  context_->ActivateObject(this, parent_is_active && active_);
}

void shift::core::sensor::Base::DeclareSignalOutputs() {
  DeclareOutput("value", &value_, "the signal the sensor measures");
  if(has_rate_) {
    DeclareOutput("rate", &rate_, "the time derivative of the signal");
  }
}

void shift::core::sensor::Base::Checkpoint(
  shift::core::checkpoint::Archive& archive) {
  archive.Version("sensor::Base", 1);
  archive.Value("value", value_);
  archive.Value("rate", rate_);
}
