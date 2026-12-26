#include "argagg/argagg.hpp"

#include "shift/core/gpu/device.h"
#include "shift/main/help.h"
#include "shift/config.h"
#include "shift/core/checkpoint.h"
#include "shift/core/context.h"
#include "shift/core/integrator/base.h"
#include "shift/core/linearization.h"
#include "shift/core/exception.h"
#include "shift/core/gpu/device.h"
#include "shift/core/geometry/mesh.h"
#include "shift/core/log.h"

#include <fenv.h>
#include <signal.h>
#include <string.h>
#include <unistd.h>

#include <algorithm>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>

namespace shift::main {

#ifdef __linux__
/*! \brief Report a fatal signal on stderr, then throw so main() can print the
 * backtrace and clean up.
 *
 * The message is written with write(), which, unlike iostreams or printf,
 * is safe to call in a signal handler. Throwing out of a signal handler is
 * reliable only when the code that faulted is compiled with
 * -fnon-call-exceptions, which the build adds when fp_trap is enabled. */
static void ThrowFromSignal(const char* message) {
  const char prefix[] = "\nshift-cli: ";
  ssize_t ignored = write(STDERR_FILENO, prefix, sizeof(prefix) - 1);
  ignored = write(STDERR_FILENO, message, strlen(message));
  ignored = write(STDERR_FILENO, "\n", 1);
  (void)ignored;
  throw shift::core::Exception(message);
}

static void OnSigfpe(int) {
  // The kernel runs the handler with floating point exceptions masked and
  // restores the program's settings only if the handler returns. Throwing
  // skips that, so turn the trap back on or later divisions go untrapped.
  feenableexcept(FE_DIVBYZERO);
  ThrowFromSignal("floating point error (division by zero)");
}

static void OnSigsegv(int) {
  ThrowFromSignal("segmentation fault");
}

/*! \brief Install a handler that may throw. SA_NODEFER keeps the signal
 * unblocked: a handler that exits by throwing never returns, so the signal
 * would otherwise stay blocked and a second fault would kill the process. */
static struct sigaction InstallThrowingHandler(int signum,
                                               void (*handler)(int)) {
  struct sigaction action = {}, previous = {};
  action.sa_handler = handler;
  sigemptyset(&action.sa_mask);
  action.sa_flags = SA_NODEFER;
  sigaction(signum, &action, &previous);
  return previous;
}
#endif

} // namespace shift::main

int main(int argc, char* argv[]) {
  shift::core::gpu::ConfigureDriverEnvironment(); // before any Vulkan call

  argagg::parser argparser{
    {{"help", {"-h", "--help"}, "show this help and exit", 0},
     {"verbosity",
      {"-v", "--verbosity"},
      "the messages to print: fatal, error, warning, info, debug or trace, "
      "each including those before it (default: the level shift was built "
      "with, meson option log_level)",
      1},
     {"validate",
      {"-V", "--validate"},
      "load the model, print it as read, with every parameter's value, and "
      "exit without simulating",
      0},
     {"time_span",
      {"-t", "--time-span"},
      "simulate at most this long, and at least three time steps, instead of "
      "the model's whole time span (e.g. to check that it runs)",
      1},
     {"linearize",
      {"-l", "--linearize"},
      "simulate to this time, linearize the model there and print its "
      "fastest modes, with the coordinates that take part in them",
      1},
     {"modes",
      {"-m", "--modes"},
      "with --linearize: the number of modes to print (default: 10)",
      1},
     {"digraph",
      {"-d", "--digraph"},
      "draw the graph of the bodies and joints to <model>.png in the current "
      "directory and exit",
      0},
     {"frame_digraph",
      {"-f", "--frame-digraph"},
      "draw the graph of the frames to <model>.png in the current directory "
      "and exit",
      0},
     {"scenery",
      {"-s", "--scenery"},
      "write the items of the scenery, as placed on the terrain, to this CSV "
      "file (scenery, variant, mesh, x, y, z, scale) and exit",
      1},
     {"gpu_device",
      {"--gpu-device"},
      "the Vulkan device for GPU computation (SPH soil, DEM particles): the "
      "first whose name contains this, e.g. llvmpipe (default: a discrete "
      "GPU, else an integrated one, else any)",
      1},
     {"tire_threads",
      {"--tire-threads"},
      "the threads that evaluate the tires (Iowa, Fiala, PAC2002, ring) at "
      "once, on rigid terrains: 1 one at a time, 0 as many as save time "
      "(default 0); the results are the same for any count",
      1},
     {"restart",
      {"-r", "--restart"},
      "restart the simulation from a checkpoint of this HDF5 log (a log of "
      "the model with checkpoint set in its hdf5 logger) and continue it to "
      "the end of the time span; the log continues from the checkpoint",
      1},
     {"restart_time",
      {"--restart-time"},
      "with --restart: the latest checkpoint at or before this time "
      "(default: the last checkpoint)",
      1},
     {"migrate_checkpoint",
      {"--migrate-checkpoint"},
      "bring the checkpoints of this HDF5 log up to the versions this shift "
      "reads, in place, and quit; no model is loaded",
      1},
     {"migrate_output",
      {"--migrate-output"},
      "with --migrate-checkpoint: write the migrated log to this file and "
      "leave the log as it is",
      1},
     {"vulkan_validation",
      {"--vulkan-validation"},
      "enable the Khronos Vulkan validation layer for GPU computation; its "
      "messages are logged as warnings",
      0}}};

  argagg::parser_results args;
  try {
    args = argparser.parse(argc, argv);
  } catch(const std::exception& e) {
    std::cerr << e.what() << std::endl;
    return EXIT_FAILURE;
  }

  std::string executable(argv[0]);
  size_t last = executable.find_last_of("/\\") + 1;
  if(last < executable.length()) {
    executable = executable.substr(last);
  }

  unsigned int level = shift::core::log::stdout_log_level;
  std::string level_str;
  if(level == 0) {
    level_str = "'fatal'";
  } else if(level == 1) {
    level_str = "'error'";
  } else if(level == 2) {
    level_str = "'warning'";
  } else if(level == 3) {
    level_str = "'info'";
  } else if(level == 4) {
    level_str = "'debug'";
  } else {
    level_str = "'trace'";
  }

  std::cout << executable + " v" << std::to_string(SHIFT_VERSION_MAJOR) << "."
            << std::to_string(SHIFT_VERSION_MINOR) << "."
            << std::to_string(SHIFT_VERSION_PATCH) << ", "
            << "branch: " << SHIFT_GIT_BRANCH << ", "
            << "commit: " << SHIFT_GIT_COMMIT_HASH << ", "
            << "log level: " << level_str << std::endl
            << std::endl;

  if(args["help"]) {
    std::cout << "usage: shift-cli [options] <model.json | model.yaml | "
                 "model.yml>\n\n"
                 "Loads a Shift model file and simulates it, writing what its "
                 "loggers record.\n\noptions:\n";
    shift::main::PrintOptions(std::cout, argparser,
                              {{"verbosity", "<level>"},
                               {"time_span", "<seconds>"},
                               {"linearize", "<seconds>"},
                               {"modes", "<count>"},
                               {"scenery", "<file.csv>"},
                               {"restart", "<log.h5>"},
                               {"restart_time", "<seconds>"},
                               {"migrate_checkpoint", "<log.h5>"},
                               {"migrate_output", "<copy.h5>"},
                               {"gpu_device", "<name>"},
                               {"tire_threads", "<count>"}});
    return EXIT_SUCCESS;
  }

  if(args["migrate_output"] && !args["migrate_checkpoint"]) {
    std::cerr << "Error: --migrate-output needs --migrate-checkpoint"
              << std::endl;
    return EXIT_FAILURE;
  }
  if(args["migrate_checkpoint"]) {
    try {
      const std::string log = args["migrate_checkpoint"].as<std::string>();
      const std::string output =
        args["migrate_output"] ? args["migrate_output"].as<std::string>()
                               : std::string();
      const int applied =
        shift::core::checkpoint::Migration::Migrate(log, output);
      std::cout << "Migrated the checkpoints of " << log
                << (output.empty() ? std::string() : " into " + output)
                << ": " << applied << " migration"
                << (applied == 1 ? "" : "s") << " applied" << std::endl;
    } catch(const std::exception& e) {
      std::cerr << "Error: " << e.what() << std::endl;
      return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
  }

  if(args.pos.empty()) {
    std::cerr << "Error: missing required positional argument 'input'" << std::endl;
    return EXIT_FAILURE;
  }
 
  std::cout << "processing arguments:" << std::endl;
  std::cout << "  input: " << args.pos[0] << std::endl;
  for(const auto& arg : args.options) {
    if(arg.first != "help") {
      std::string temp(arg.first);
      std::replace(temp.begin(), temp.end(), '_', '-');
      std::cout << "  --" << temp << ": " << std::flush;
      try {
        std::cout << arg.second.as<std::string>() << std::endl;
      } catch(const std::exception&) {
        std::cout << (args[arg.first] ? "true" : "false") << std::endl;
      }
    }
  }
  std::cout << std::endl;

 
  if(args.has_option("verbosity")) {
    shift::core::log::SetLogLevel(args["verbosity"].as<std::string>());
  } else {
    shift::core::log::SetLogLevel(std::min(level, (unsigned int)3));
  }

#ifdef __APPLE__
#elif __linux__
  // Trap floating point division by zero. On by default; configure with
  // -Dfp_trap=false to drop it for maximum simulation speed.
#ifdef SHIFT_FP_TRAP
  SHIFT_INFO("Floating point error detection enabled");
  feenableexcept(FE_DIVBYZERO);
  const struct sigaction previous_sigfpe =
    shift::main::InstallThrowingHandler(SIGFPE, shift::main::OnSigfpe);
  std::shared_ptr<void> restore_sigfpe(
    nullptr, [&](void*) { sigaction(SIGFPE, &previous_sigfpe, nullptr); });
#endif
  const struct sigaction previous_sigsegv =
    shift::main::InstallThrowingHandler(SIGSEGV, shift::main::OnSigsegv);
  std::shared_ptr<void> restore_sigsegv(
    nullptr, [&](void*) { sigaction(SIGSEGV, &previous_sigsegv, nullptr); });
#endif

  shift::core::gpu::Device::set_validation(bool(args["vulkan_validation"]));
  if(args["tire_threads"]) {
    shift::core::Context::set_tire_threads(
      std::max(0, args["tire_threads"].as<int>()));
  }
  if(args["gpu_device"]) {
    shift::core::gpu::Device::set_default_name(
      args["gpu_device"].as<std::string>());
  }

  try {
    shift::core::Context context;
    if(args["restart_time"] && !args["restart"]) {
      throw shift::core::Exception("--restart-time needs --restart");
    }
    if(args["restart"]) {
      /* before the model loads, so that its loggers continue the log */
      context.set_restart(args["restart"].as<std::string>(),
                          args["restart_time"]
                            ? args["restart_time"].as<double>()
                            : std::numeric_limits<double>::quiet_NaN());
    }
    context.LoadJSON(args.pos[0]);

    if(args["time_span"]) {
      if(context.get_active_integrators().empty()) {
        throw shift::core::Exception("--time-span: the model has no "
                                     "integrator");
      }
      auto* integrator = context.get_active_integrators()[0];
      const double span = std::max(args["time_span"].as<double>(),
                                   3.0 * integrator->get_time_step());
      integrator->set_time_span(std::min(integrator->get_time_span(), span));
    }

    if(args["digraph"]) {
      context.Digraph();
      return EXIT_SUCCESS;
    }

    if(args["frame_digraph"]) {
      context.DigraphFrames();
      return EXIT_SUCCESS;
    }
    if(args["scenery"]) {
      const std::string filename = args["scenery"].as<std::string>();
      std::ofstream file(filename);
      if(!file) {
        throw shift::core::Exception("--scenery: cannot write " + filename);
      }
      file << "scenery,variant,mesh,x,y,z,scale\n" << std::setprecision(9);
      for(auto& scenery : context.get_scenery()) {
        auto& geometry = scenery->get_geometry();
        for(const auto& item : scenery->get_items()) {
          std::string mesh;
          auto* shape = dynamic_cast<shift::core::geometry::Mesh*>(
            geometry[item.variant].get());
          if(shape && !shape->get_filenames().empty()) {
            mesh = shape->get_filenames()[0];
          }
          file << scenery->get_name() << "," << item.variant << "," << mesh
               << "," << item.pose.t.x << "," << item.pose.t.y << ","
               << item.pose.t.z << "," << item.scale << "\n";
        }
      }
      return EXIT_SUCCESS;
    }

    if(args["validate"]) {
      context.Print();
    } else if(args["linearize"]) {
      const double time = args["linearize"].as<double>();
      const int count = args["modes"].as<int>(10);
      if(context.get_active_integrators().empty()) {
        throw shift::core::Exception("--linearize: the model has no "
                                     "integrator");
      }
      context.get_active_integrators()[0]->set_time_span(time);
      double state_time = 0.0;
      std::vector<double> state;
      context.set_state_observer(
        [&](const double t, const std::vector<double>& y) {
          state_time = t;
          state = y;
        });
      context.Simulate();
      if(state.empty()) {
        throw shift::core::Exception("--linearize: the simulation recorded "
                                     "no state");
      }
      shift::core::Linearization linearization(context);
      linearization.Compute(state_time, state);
      const auto modes = linearization.Modes();
      std::cout << "\nlinearized at t = " << state_time << " s: "
                << linearization.get_size() << " states, "
                << modes.size() << " modes; the fastest:\n"
                << linearization.Report(modes, count) << std::flush;
    } else {
      context.Simulate();
    }
  } catch(const shift::core::Exception& e) {
    std::cout << e.what() << std::endl;
    std::cout << e.backtrace() << std::endl;
    return EXIT_FAILURE;
  }

  return EXIT_SUCCESS;
}
