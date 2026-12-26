/* vegetation-fit-lobes: the lobes of the members of plants, the spheres that
hold each member's foliage and that bodies touch (the lobes key of a member
of a vegetation force module), fitted to the meshes of a model's scenery. The
vertices of each mesh with members are the foliage of the member nearest
them (shift::core::vegetation::FoliageOwner), whose lobes
shift::core::vegetation::FitLobes fits; the members are read from a file of
members by mesh, {"<mesh file name>": [members]}, which the program writes
again with their lobes. The same meshes always give the same lobes. */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <string>
#include <vector>

#include <json/json.h>

#include "argagg/argagg.hpp"
#include "shift/core/context.h"
#include "shift/core/environment/scenery.h"
#include "shift/core/exception.h"
#include "shift/core/force_module/vegetation.h"
#include "shift/core/force_module/vegetation_shape.h"
#include "shift/core/geometry/mesh.h"

namespace shift {
namespace examples {

struct FitOptions {
  std::string model;
  std::string members;
  std::string output;
  int lobes = 16;
  int points_per_lobe = 200;
  double share = 0.9;
  double min_radius = 0.05;
};

/* a length rounded to the millimeter */
static double Millimeters(double x) {
  return std::round(x * 1000.0) / 1000.0;
}

static void Fit(const FitOptions& o) {
  shift::core::Context context;
  context.LoadJSON(o.model);
  shift::core::force_module::Vegetation* vegetation = nullptr;
  for(auto* module : context.get_active_force_modules()) {
    if(auto* v =
         dynamic_cast<shift::core::force_module::Vegetation*>(module)) {
      vegetation = v;
    }
  }
  if(!vegetation) {
    throw shift::core::Exception(o.model + " has no vegetation module");
  }
  Json::Value file;
  {
    std::ifstream in(o.members);
    Json::CharReaderBuilder reader;
    std::string errors;
    if(!in || !Json::parseFromStream(reader, in, &file, &errors)) {
      throw shift::core::Exception("cannot read " + o.members + ": " +
                                   errors);
    }
  }
  /* the members of each mesh, once: those of the first item that shows it */
  const auto& plants = vegetation->get_plants();
  std::map<std::string, bool> done;
  for(size_t i = 0; i < plants.size(); i++) {
    const auto& scenery = context.get_scenery()[size_t(plants[i].scenery)];
    const auto& item = scenery->get_items()[size_t(plants[i].item)];
    auto* mesh = dynamic_cast<shift::core::geometry::Mesh*>(
      scenery->get_geometry()[size_t(item.variant)].get());
    if(!mesh || mesh->get_filenames().empty()) {
      continue;
    }
    const std::string name =
      std::filesystem::path(mesh->get_filenames()[0]).filename().string();
    if(done[name] || !file.isMember(name)) {
      continue;
    }
    done[name] = true;
    std::vector<shift::core::vegetation::Member> members;
    for(size_t j = i; j < plants.size() &&
                      plants[j].scenery == plants[i].scenery &&
                      plants[j].item == plants[i].item;
        j++) {
      members.push_back(plants[j].local);
    }
    Json::Value& listed = file[name];
    if(listed.size() != members.size()) {
      throw shift::core::Exception(
        o.members + " lists " + std::to_string(listed.size()) +
        " members of " + name + ", the model " +
        std::to_string(members.size()));
    }
    std::vector<std::vector<ksl_vec3_t>> foliage(members.size());
    for(const auto& data : mesh->get_mesh_data()) {
      for(size_t v = 0; v + 2 < data.vertices.size(); v += 3) {
        const ksl_vec3_t x = ksl_vec3(data.vertices[v], data.vertices[v + 1],
                                      data.vertices[v + 2]);
        const int owner = shift::core::vegetation::FoliageOwner(members, x);
        if(owner >= 0) {
          foliage[size_t(owner)].push_back(x);
        }
      }
    }
    std::printf("%s: %zu members\n", name.c_str(), members.size());
    for(size_t k = 0; k < members.size(); k++) {
      std::vector<shift::core::vegetation::Lobe> lobes;
      shift::core::vegetation::FitLobes(foliage[k], members[k].base, o.lobes,
                                        o.points_per_lobe, o.share,
                                        o.min_radius, lobes);
      Json::Value out(Json::arrayValue);
      double largest = 0.0;
      for(const auto& lobe : lobes) {
        Json::Value l;
        for(int c = 0; c < 3; c++) {
          l["center"].append(Millimeters(lobe.center.at[c]));
        }
        l["radius"] = Millimeters(lobe.radius);
        out.append(l);
        largest = std::max(largest, lobe.radius);
      }
      listed[Json::ArrayIndex(k)]["lobes"] = out;
      std::printf("  member %zu: %zu vertices, %zu lobes, the largest of "
                  "radius %.2f m\n",
                  k, foliage[k].size(), lobes.size(), largest);
    }
  }
  Json::StreamWriterBuilder writer;
  writer["indentation"] = " ";
  /* to the millimeter, as the lobes are rounded */
  writer["precision"] = 3;
  writer["precisionType"] = "decimal";
  std::ofstream out(o.output);
  out << Json::writeString(writer, file) << "\n";
  if(!out) {
    throw shift::core::Exception("cannot write " + o.output);
  }
}

} // namespace examples
} // namespace shift

int main(int argc, char** argv) {
  argagg::parser parser{
    {{"help", {"-h", "--help"}, "show this help message and exit", 0},
     {"lobes", {"--lobes"}, "the most lobes of a member (16)", 1},
     {"points_per_lobe", {"--points-per-lobe"},
      "the fewest vertices of foliage a lobe takes: fewer lobes for a member "
      "of little foliage (200)",
      1},
     {"share", {"--share"},
      "the share of the vertices of its cluster a lobe holds (0.9)", 1},
     {"min_radius", {"--min-radius"}, "the least radius of a lobe (0.05 m)",
      1}}};
  argagg::parser_results args;
  try {
    args = parser.parse(argc, argv);
  } catch(const std::exception& e) {
    std::cerr << e.what() << std::endl;
    return EXIT_FAILURE;
  }
  if(args["help"] || args.pos.size() != 3) {
    std::cerr << "usage: vegetation-fit-lobes MODEL MEMBERS OUTPUT "
                 "[options]\n\n"
                 "writes MEMBERS, the members of the meshes of MODEL's "
                 "vegetation module by mesh\nfile name, to OUTPUT with the "
                 "lobes of their foliage fitted to the meshes\n\n"
              << parser;
    return args["help"] ? EXIT_SUCCESS : EXIT_FAILURE;
  }
  shift::examples::FitOptions o;
  try {
    o.model = args.pos[0];
    o.members = args.pos[1];
    o.output = args.pos[2];
    o.lobes = args["lobes"].as<int>(o.lobes);
    o.points_per_lobe = args["points_per_lobe"].as<int>(o.points_per_lobe);
    o.share = args["share"].as<double>(o.share);
    o.min_radius = args["min_radius"].as<double>(o.min_radius);
    shift::examples::Fit(o);
  } catch(const std::exception& e) {
    std::cerr << e.what() << std::endl;
    return EXIT_FAILURE;
  }
  return EXIT_SUCCESS;
}
