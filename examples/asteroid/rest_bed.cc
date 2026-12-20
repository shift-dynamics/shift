/* asteroid-rest: stops the rocks of a bed of asteroid-bed (see readme.rst):
reads a file of particles saved by a model of the bed, and writes it again with
every particle at rest, its velocity and angular velocity zero, for the next
model to start from. It loads a model of the same rocks with shift
(shift::core::Context) for the names of their shapes. */

#include <cstdlib>
#include <iostream>
#include <string>

#include "argagg/argagg.hpp"
#include "examples/load_model.h"
#include "shift/core/context.h"
#include "shift/core/dem/dem.h"
#include "shift/core/exception.h"
#include "shift/core/force_module/dem.h"

namespace shift {
namespace examples {

static void Rest(const std::string& model, const std::string& input,
                 const std::string& output) {
  shift::core::Context context;
  shift::examples::LoadWithoutLoggers(context, model);
  shift::core::force_module::Dem* dem = nullptr;
  for(auto module : context.get_active_force_modules()) {
    if(auto d = dynamic_cast<shift::core::force_module::Dem*>(module)) {
      dem = d;
    }
  }
  if(!dem) {
    throw shift::core::Exception(model + " has no dem force module");
  }
  shift::core::dem::State particles;
  shift::core::dem::ReadParticles(input, dem->get_particle_names(), particles);
  for(size_t g = 0; g < particles.size(); g++) {
    particles.velocity[g] = {0.0f, 0.0f, 0.0f};
    particles.angular_velocity[g] = {0.0f, 0.0f, 0.0f};
  }
  shift::core::dem::WriteParticles(output, particles,
                                   dem->get_particle_names());
}

} // namespace examples
} // namespace shift

int main(int argc, char** argv) {
  argagg::parser parser{
    {{"help", {"-h", "--help"}, "show this help message and exit", 0}}};
  argagg::parser_results args;
  try {
    args = parser.parse(argc, argv);
  } catch(const std::exception& e) {
    std::cerr << e.what() << std::endl;
    return EXIT_FAILURE;
  }
  if(args["help"] || args.pos.size() != 3) {
    std::cerr << "usage: asteroid-rest MODEL.json INPUT.csv OUTPUT.csv\n\n"
                 "writes the particles of INPUT.csv, saved by a model of the "
                 "rocks of MODEL.json, to\nOUTPUT.csv at rest\n\n"
              << parser;
    return args["help"] ? EXIT_SUCCESS : EXIT_FAILURE;
  }
  try {
    shift::examples::Rest(args.as<std::string>(0), args.as<std::string>(1),
         args.as<std::string>(2));
  } catch(const std::exception& e) {
    std::cerr << "asteroid-rest: " << e.what() << std::endl;
    return EXIT_FAILURE;
  }
  return EXIT_SUCCESS;
}
