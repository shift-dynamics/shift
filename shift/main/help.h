#ifndef SHIFT_MAIN_HELP_H_
#define SHIFT_MAIN_HELP_H_

#include "argagg/argagg.hpp"

#include <map>
#include <ostream>
#include <sstream>
#include <string>

namespace shift::main {

/**
 * The --help of a program's argagg options: each option's flags, with the
 * value it takes (values names it, e.g. {"time_span", "<seconds>"}), and
 * what it does, wrapped to 80 columns under a 26-column margin.
 */
inline void PrintOptions(std::ostream& out, const argagg::parser& parser,
                         const std::map<std::string, std::string>& values) {
  constexpr size_t kMargin = 26;
  constexpr size_t kWidth = 80;
  for(const auto& definition : parser.definitions) {
    std::string flags = "  ";
    for(size_t k = 0; k < definition.flags.size(); k++) {
      flags += (k ? ", " : "") + definition.flags[k];
    }
    const auto value = values.find(definition.name);
    if(value != values.end()) {
      flags += " " + value->second;
    }
    /* the description, word by word, in lines that fit */
    std::istringstream words(definition.help);
    std::string line = flags;
    if(line.size() + 2 > kMargin) {
      out << line << "\n";
      line.clear();
    }
    line.resize(kMargin, ' ');
    bool first = true;
    for(std::string word; words >> word;) {
      if(!first && line.size() + 1 + word.size() > kWidth) {
        out << line << "\n";
        line.assign(kMargin, ' ');
        first = true;
      }
      line += (first ? "" : " ") + word;
      first = false;
    }
    out << line << "\n";
  }
}

}  // namespace shift::main

#endif  // SHIFT_MAIN_HELP_H_
