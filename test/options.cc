#include "test/options.h"

#include <cstdlib>
#include <iostream>
#include <sstream>
#include <vector>

#include "argagg/argagg.hpp"
#include "shift/core/gpu/device.h"
#include "shift/main/help.h"

double shift::test::Options::time_span_ = 0.0;
bool shift::test::Options::gpu_required_ = false;
std::string shift::test::Options::contact_record_;

static argagg::parser OptionsParser() {
  return argagg::parser{
    {{"time_span",
      {"--time-span"},
      "run each example model (Examples/Model.Simulates) at most this long, "
      "and at least three of its output intervals, instead of its whole time "
      "span",
      1},
     {"gpu_required",
      {"--gpu-required"},
      "a test on the GPU fails, instead of being skipped, when no Vulkan "
      "device can be made",
      0},
     {"gpu_device",
      {"--gpu-device"},
      "the Vulkan device for the tests on the GPU: the first whose name "
      "contains this, e.g. llvmpipe (default: a discrete GPU, else an "
      "integrated one, else any)",
      1},
     {"vulkan_validation",
      {"--vulkan-validation"},
      "enable the Khronos Vulkan validation layer; its messages are logged as "
      "warnings",
      0},
     {"contact_record",
      {"--contact-record"},
      "write what each contact test computed to this directory, for "
      "test/contact/make_figures.py",
      1}}};
}

void shift::test::Options::PrintHelp(std::ostream& out) {
  out << "\nshift-test's own options, after googletest's:\n";
  shift::main::PrintOptions(out, OptionsParser(),
                            {{"time_span", "<seconds>"},
                             {"gpu_device", "<name>"},
                             {"contact_record", "<directory>"}});
}

bool shift::test::Options::Parse(int& argc, char** argv, std::string& error) {
  argagg::parser_results args;
  try {
    args = OptionsParser().parse(argc, argv);
  } catch(const std::exception& e) {
    error = std::string(e.what()) + " (see shift-test --help)";
    return false;
  }
  if(!args.pos.empty()) {
    error = "unexpected argument '" + std::string(args.pos[0]) +
            "' (see shift-test --help)";
    return false;
  }
  if(args["time_span"]) {
    const std::string given = args["time_span"].as<std::string>();
    char* end = nullptr;
    time_span_ = std::strtod(given.c_str(), &end);
    if(end == given.c_str() || *end != '\0' || time_span_ <= 0.0) {
      error = "--time-span takes a time (s) above 0, not '" + given + "'";
      return false;
    }
  }
  gpu_required_ = bool(args["gpu_required"]);
  if(args["gpu_device"]) {
    shift::core::gpu::Device::set_default_name(
      args["gpu_device"].as<std::string>());
  }
  shift::core::gpu::Device::set_validation(bool(args["vulkan_validation"]));
  if(args["contact_record"]) {
    contact_record_ = args["contact_record"].as<std::string>();
  }
  argc = 1;
  argv[1] = nullptr;
  return true;
}
