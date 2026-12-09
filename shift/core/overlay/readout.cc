#include "shift/core/overlay/readout.h"

#include <cctype>
#include <cmath>
#include <cstdio>
#include <set>

#include "shift/core/exception.h"
#include "shift/core/factory.h"

bool shift::core::overlay::Readout::registered_ =
  shift::core::Factory<shift::core::overlay::Base>::get()->RegisterModule(
    "readout", shift::core::overlay::Readout::Create);

std::unique_ptr<shift::core::overlay::Readout>
shift::core::overlay::Readout::Create() {
  return std::make_unique<shift::core::overlay::Readout>();
}

void shift::core::overlay::Label::DeclareParameters() {
  DeclareParameter("value", &value,
                   "the value, rounded, that the text stands for", true);
  DeclareParameter("text", &text, "the text written in place of the number",
                   true);
}

void shift::core::overlay::Readout::DeclareParameters() {
  shift::core::overlay::Base::DeclareParameters();
  DeclareParameter("source", &source_,
                   "the value shown: [kind, component, output], an output of "
                   "a force module, sensor or controller (kind "
                   "\"force_modules\", \"sensors\" or \"controllers\", the "
                   "component's name or fully qualified name), or [\"time\"], "
                   "the simulated time",
                   true);
  DeclareParameter("scale", &scale_,
                   "the factor of the value shown, which converts it from SI "
                   "units (2.2369363 for m/s to mph); 1 by default",
                   false);
  DeclareParameter("offset", &offset_,
                   "added to the value shown after scale (-459.67 with scale "
                   "1.8 for K to degrees Fahrenheit); 0 by default",
                   false);
  DeclareParameter("absolute", &absolute_,
                   "whether the magnitude of the value is shown; false by "
                   "default",
                   false);
  DeclareParameter("format", &format_,
                   "printf conversion of the number: one of %f, %e, %g or %d, "
                   "with flags, width and precision (\"%.0f\"); %g by default",
                   false);
  DeclareParameter("labels", &labels_,
                   "texts written in place of the number where the value, "
                   "rounded, equals theirs: [{\"value\": 0, \"text\": \"N\"}]; "
                   "optional",
                   false);
  DeclareParameter("label", &label_, "text written before the number", false);
  DeclareParameter("units", &units_,
                   "text written after the number, as given (\" mph\")",
                   false);
  DeclareParameter("position", &position_,
                   "the point the readout is placed at: fractions of the "
                   "width and height of the frame from its top left; [0.04, "
                   "0.06] by default",
                   false)
    .set_row_dim(2);
  DeclareParameter("anchor", &anchor_,
                   "the point of the readout placed at position; top_left "
                   "by default",
                   false,
                   {"top_left", "top", "top_right", "left", "center", "right",
                    "bottom_left", "bottom", "bottom_right"});
  DeclareParameter("size", &size_,
                   "the height of the number, a fraction of the height of "
                   "the frame; 0.05 by default",
                   false);
  DeclareParameter("units_size", &units_size_,
                   "the height of the units, a fraction of size; 0.6 by "
                   "default",
                   false);
  DeclareParameter("label_size", &label_size_,
                   "the height of the label, a fraction of size; 0.6 by "
                   "default",
                   false);
  DeclareParameter("font", &font_,
                   "the font family; Inter, which the viewer holds, by "
                   "default",
                   false);
  DeclareParameter("weight", &weight_,
                   "the weight of the number; semibold by default", false,
                   {"regular", "semibold", "bold"});
  DeclareParameter("color", &color_,
                   "RGBA, 0 to 1, of the number and the units; white by "
                   "default",
                   false)
    .set_row_dim(4);
  DeclareParameter("label_color", &label_color_,
                   "RGBA, 0 to 1, of the label; white at 0.75 by default",
                   false)
    .set_row_dim(4);
  DeclareParameter("background", &background_,
                   "RGBA, 0 to 1, of the rounded panel behind the readout; "
                   "black at 0.45 by default; transparent: no panel",
                   false)
    .set_row_dim(4);
  DeclareParameter("shadow", &shadow_,
                   "RGBA, 0 to 1, of the shadow of the text where there is "
                   "no panel; black at 0.6 by default",
                   false)
    .set_row_dim(4);
}

bool shift::core::overlay::Readout::ParseFormat(const std::string& format,
                                                std::string& conversion) {
  conversion.clear();
  bool found = false;
  for(size_t i = 0; i < format.size(); i++) {
    if(format[i] != '%') {
      conversion += format[i];
      continue;
    }
    if(i + 1 < format.size() && format[i + 1] == '%') {
      conversion += "%%";
      i++;
      continue;
    }
    if(found) {
      return false; // a second conversion
    }
    size_t j = i + 1;
    std::string spec = "%";
    while(j < format.size() &&
          std::string("-+ #0").find(format[j]) != std::string::npos) {
      spec += format[j++];
    }
    while(j < format.size() && std::isdigit((unsigned char)format[j])) {
      spec += format[j++];
    }
    bool precision = false;
    if(j < format.size() && format[j] == '.') {
      precision = true;
      spec += format[j++];
      while(j < format.size() && std::isdigit((unsigned char)format[j])) {
        spec += format[j++];
      }
    }
    if(j >= format.size()) {
      return false;
    }
    const char c = format[j];
    if(c == 'd' || c == 'i') {
      if(precision) {
        return false;
      }
      spec += ".0f";
    } else if(std::string("fFeEgG").find(c) != std::string::npos) {
      spec += c;
    } else {
      return false;
    }
    conversion += spec;
    found = true;
    i = j;
  }
  return found;
}

void shift::core::overlay::Readout::Check() const {
  shift::core::overlay::Base::Check();
  if(!ParseFormat(format_, conversion_)) {
    throw shift::core::Exception(
      Prefix() + "format '" + format_ +
      "' must hold one conversion: %f, %e, %g or %d, with flags, width and "
      "precision");
  }
  if(!(size_ > 0.0) || !(units_size_ > 0.0) || !(label_size_ > 0.0)) {
    throw shift::core::Exception(
      Prefix() + "size, units_size and label_size must be more than 0");
  }
  std::set<double> values;
  for(const auto& label : labels_.get_data()) {
    if(!values.insert(label->value).second) {
      throw shift::core::Exception(Prefix() + "labels: the value " +
                                   std::to_string(label->value) +
                                   " is given more than once");
    }
  }
}

shift::core::overlay::Readout::Text
shift::core::overlay::Readout::Format(double value) const {
  if(conversion_.empty() && !ParseFormat(format_, conversion_)) {
    conversion_ = "%g";
  }
  shift::core::overlay::Readout::Text text;
  text.label = label_;
  text.units = units_;
  const double v = absolute_ ? std::fabs(value) : value;
  const double w = scale_ * v + offset_;
  if(!std::isfinite(w)) {
    text.number = "—";
    return text;
  }
  for(const auto& label : labels_.get_data()) {
    if(std::round(w) == label->value) {
      text.number = label->text;
      return text;
    }
  }
  char buffer[128];
  std::snprintf(buffer, sizeof(buffer), conversion_.c_str(), w);
  text.number = buffer;
  /* no minus sign on a number written as zero */
  if(text.number.find_first_of("123456789") == std::string::npos) {
    const size_t minus = text.number.find('-');
    if(minus != std::string::npos) {
      text.number.erase(minus, 1);
    }
  }
  return text;
}
