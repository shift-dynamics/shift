/* asteroid-report: how a bed of asteroid-bed lies (see readme.rst): the
height of its surface, its solid fraction by depth, and how fast its rocks
still move. It loads a model of the bed with shift (shift::core::Context)
for the rocks' shapes, and reports on the particles it starts from, or on a
file of particles saved by another model of the same rocks. */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

#include "argagg/argagg.hpp"
#include "examples/load_model.h"
#include "shift/core/context.h"
#include "shift/core/dem/dem.h"
#include "shift/core/exception.h"
#include "shift/core/force_module/dem.h"

namespace shift {
namespace examples {

static const double kPi = 3.14159265358979323846;

static void Report(const std::string& model, const std::string& particles_file,
                   double half_x, double half_y, double cell,
                   double layer) {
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
  const auto& templates = dem->get_templates();
  shift::core::dem::State particles;
  if(particles_file.empty()) {
    particles = dem->get_initial_particles();
  } else {
    shift::core::dem::ReadParticles(particles_file, dem->get_particle_names(),
                                    particles);
  }
  /* the volume of each shape, of the tetrahedra of its mesh's triangles
  and its center (a sphere's for a shape of spheres), and its bounding
  radius */
  std::vector<double> volume(templates.size()), radius(templates.size());
  for(size_t t = 0; t < templates.size(); t++) {
    const auto& shape = templates[t];
    if(shape.mesh_triangles.empty()) {
      radius[t] = shape.spheres[0].radius;
      volume[t] = 4.0 / 3.0 * kPi * std::pow(radius[t], 3);
      continue;
    }
    radius[t] = shape.hull.BoundingRadius();
    for(const auto& tri : shape.mesh_triangles) {
      const auto& a = shape.mesh_vertices[tri[0]];
      const auto& b = shape.mesh_vertices[tri[1]];
      const auto& c = shape.mesh_vertices[tri[2]];
      volume[t] += (double(a[0]) * (b[1] * c[2] - b[2] * c[1]) +
                    double(a[1]) * (b[2] * c[0] - b[0] * c[2]) +
                    double(a[2]) * (b[0] * c[1] - b[1] * c[0])) /
                   6.0;
    }
    volume[t] = std::abs(volume[t]);
  }
  /* the motion */
  size_t frozen = 0;
  double fastest = 0.0, squares = 0.0, energy = 0.0, spin = 0.0;
  for(size_t g = 0; g < particles.size(); g++) {
    if(particles.IsFrozen(g)) {
      frozen++;
      continue;
    }
    const auto& v = particles.velocity[g];
    const auto& w = particles.angular_velocity[g];
    const double s2 = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
    fastest = std::max(fastest, std::sqrt(s2));
    squares += s2;
    const auto& t = templates[particles.template_index[g]];
    energy += 0.5 * t.mass * s2 +
              0.5 * (t.inertia[0] * w[0] * w[0] + t.inertia[1] * w[1] * w[1] +
                     t.inertia[2] * w[2] * w[2]);
    spin = std::max(spin, double(std::sqrt(w[0] * w[0] + w[1] * w[1] +
                                           w[2] * w[2])));
  }
  const size_t moving = particles.size() - frozen;
  std::printf("%zu particles, %zu frozen; speed at most %.3g m/s, rms %.3g m/s; "
              "spin at most %.3g rad/s; kinetic energy %.3g J\n",
              particles.size(), frozen, fastest,
              moving ? std::sqrt(squares / moving) : 0.0, spin, energy);
  /* the surface: in each cell of the floor, the highest top of a rock
  centered over it (its center's height, z down, and the radius of its
  volume), and their median */
  const long nx = std::max(1L, std::lround(2.0 * half_x / cell)),
             ny = std::max(1L, std::lround(2.0 * half_y / cell));
  std::vector<double> top(nx * ny, 0.0);
  double solid = 0.0;
  for(size_t g = 0; g < particles.size(); g++) {
    const auto& p = particles.position[g];
    const uint32_t t = particles.template_index[g];
    solid += volume[t];
    const long i = std::clamp(long((p[0] + half_x) / cell), 0L, nx - 1),
               j = std::clamp(long((p[1] + half_y) / cell), 0L, ny - 1);
    top[j * nx + i] = std::max(top[j * nx + i], -p[2] + radius[t]);
  }
  std::vector<double> sorted = top;
  std::sort(sorted.begin(), sorted.end());
  const double surface = sorted[sorted.size() / 2];
  const double area = 4.0 * half_x * half_y;
  std::printf("surface %.2f cm above the floor (median of %ld cells of "
              "%.0f mm, %.2f to %.2f cm); solid fraction below it %.3f\n",
              100.0 * surface, nx * ny, 1e3 * cell, 100.0 * sorted.front(),
              100.0 * sorted.back(), solid / (area * surface));
  /* the solid fraction by layers, of the particles centered in each */
  const long layers = std::max(1L, long(std::ceil(surface / layer)));
  std::vector<double> in_layer(layers, 0.0);
  for(size_t g = 0; g < particles.size(); g++) {
    const long k = long(-particles.position[g][2] / layer);
    if(k >= 0 && k < layers) {
      in_layer[k] += volume[particles.template_index[g]];
    }
  }
  std::printf("solid fraction by height above the floor:\n");
  for(long k = 0; k < layers; k++) {
    std::printf("  %5.1f to %5.1f cm  %.3f\n", 100.0 * k * layer,
                100.0 * (k + 1) * layer, in_layer[k] / (area * layer));
  }
}

} // namespace examples
} // namespace shift

int main(int argc, char** argv) {
  argagg::parser parser{
    {{"help", {"-h", "--help"}, "show this help message and exit", 0},
     {"particles", {"--particles"},
      "file of particles to report on, saved by a model of the same rocks; by "
      "default those the model starts from",
      1},
     {"fraction", {"--fraction"},
      "the fraction asteroid-bed wrote the bed with (1)", 1},
     {"cell", {"--cell"}, "width of the cells of the surface (0.02 m)", 1},
     {"layer", {"--layer"}, "thickness of the layers (0.01 m)", 1}}};
  argagg::parser_results args;
  try {
    args = parser.parse(argc, argv);
  } catch(const std::exception& e) {
    std::cerr << e.what() << std::endl;
    return EXIT_FAILURE;
  }
  if(args["help"] || args.pos.size() != 1) {
    std::cerr << "usage: asteroid-report MODEL.json [options]\n\n"
                 "reports how the bed of a model of asteroid-bed lies\n\n"
              << parser;
    return args["help"] ? EXIT_SUCCESS : EXIT_FAILURE;
  }
  try {
    const double side = std::sqrt(args["fraction"].as<double>(1.0));
    shift::examples::Report(
      args.as<std::string>(0),
      args["particles"].as<std::string>(""), 0.25 * side, 0.15 * side,
      args["cell"].as<double>(0.02), args["layer"].as<double>(0.01));
  } catch(const std::exception& e) {
    std::cerr << "asteroid-report: " << e.what() << std::endl;
    return EXIT_FAILURE;
  }
  return EXIT_SUCCESS;
}
