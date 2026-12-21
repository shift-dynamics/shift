/* dem-aggregates: the aggregates of a recording of particles under their own
gravity (see readme.rst): their masses, shapes, spins and orbits about each
other, and the energy and momenta of all the particles over time. It loads the
model with shift (shift::core::Context) for the shapes of the particles and
reads their states from the HDF5 log of a run of the model. */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include <H5Cpp.h>

#include "argagg/argagg.hpp"
#include "examples/load_model.h"
#include "shift/core/context.h"
#include "shift/core/dem/aggregates.h"
#include "shift/core/dem/dem.h"
#include "shift/core/exception.h"
#include "shift/core/force_module/dem.h"

namespace shift {
namespace examples {

static const double kPi = 3.14159265358979323846;

/* the particles of a dem force module in a log, read row by row */
class Recording {
public:
  Recording(const std::string& path,
            const shift::core::force_module::Dem& dem)
      : file_(path, H5F_ACC_RDONLY), state_(dem.get_initial_particles()) {
    const std::string name = "/dem/" + dem.FullyQualifiedName(dem.get_name());
    if(!file_.nameExists("/dem") || !file_.nameExists(name)) {
      throw shift::core::Exception(path + " has no " + name);
    }
    H5::Group group = file_.openGroup(name);
    const size_t n = state_.size();
    H5::DataSet shapes = group.openDataSet("template_index");
    std::vector<uint32_t> index(shapes.getSpace().getSimpleExtentNpoints());
    shapes.read(index.data(), H5::PredType::NATIVE_UINT32);
    if(index != state_.template_index) {
      throw shift::core::Exception(path + ": " + name +
                                   " does not match the particles of the "
                                   "model");
    }
    position_ = group.openDataSet("position");
    orientation_ = group.openDataSet("orientation");
    velocity_ = group.openDataSet("velocity");
    angular_velocity_ = group.openDataSet("angular_velocity");
    H5::DataSet time = file_.openDataSet("/time");
    times_.resize(time.getSpace().getSimpleExtentNpoints());
    time.read(times_.data(), H5::PredType::NATIVE_DOUBLE);
    state_.resize(n);
  }
  const std::vector<double>& get_times() const {
    return times_;
  }
  const shift::core::dem::State& Read(size_t row) {
    ReadRow(position_, row, 3, state_.position.data(),
            H5::PredType::NATIVE_DOUBLE);
    ReadRow(orientation_, row, 4, state_.orientation.data(),
            H5::PredType::NATIVE_FLOAT);
    ReadRow(velocity_, row, 3, state_.velocity.data(),
            H5::PredType::NATIVE_FLOAT);
    ReadRow(angular_velocity_, row, 3, state_.angular_velocity.data(),
            H5::PredType::NATIVE_FLOAT);
    return state_;
  }

private:
  void ReadRow(H5::DataSet& dataset, size_t row, hsize_t columns, void* out,
               const H5::PredType& type) {
    H5::DataSpace space = dataset.getSpace();
    const hsize_t start[3] = {row, 0, 0}, size[3] = {1, state_.size(), columns};
    space.selectHyperslab(H5S_SELECT_SET, size, start);
    H5::DataSpace memory(3, size);
    dataset.read(out, type, memory, space);
  }

  H5::H5File file_;
  shift::core::dem::State state_;
  H5::DataSet position_, orientation_, velocity_, angular_velocity_;
  std::vector<double> times_;
};

struct Options {
  std::string model, recording, csv;
  double time = -1.0; //!< of the report (s); the last output when negative
  double every = 0.0; //!< between the rows of the csv (s); 0 for each output
  double link = 1.0;
  int least = 100;
  int most = 5;
};

static void Print(const std::vector<shift::core::dem::Aggregate>& aggregates,
                  const shift::core::dem::Budget& budget, size_t particles,
                  double constant, int most) {
  size_t gathered = 0;
  for(const auto& a : aggregates) {
    gathered += a.particles.size();
  }
  std::printf("%zu aggregates of %zu of the %zu particles\n\n",
              aggregates.size(), gathered, particles);
  std::printf("%3s %9s %11s %26s %5s %5s %10s %12s\n", "", "particles",
              "mass (kg)", "semi-axes a, b, c (m)", "b/a", "c/a",
              "period (h)", "internal m/s");
  const size_t shown = std::min(aggregates.size(), size_t(most));
  for(size_t k = 0; k < shown; k++) {
    const auto& a = aggregates[k];
    const double rate = ksl_vec3_l2norm(&a.angular_velocity);
    std::printf("%3zu %9zu %11.4g %8.4g %8.4g %8.4g %5.2f %5.2f %10.4g "
                "%12.3g\n",
                k + 1, a.particles.size(), a.mass, a.semi_axes[0],
                a.semi_axes[1], a.semi_axes[2],
                a.semi_axes[1] / a.semi_axes[0],
                a.semi_axes[2] / a.semi_axes[0], 2.0 * kPi / rate / 3600.0,
                a.internal_speed);
  }
  if(shown > 1) {
    std::printf("\n%7s %14s %11s %14s %6s %13s %10s\n", "pair",
                "separation (m)", "speed (m/s)", "semi-major (m)", "ecc.",
                "periapsis (m)",
                "period (h)");
  }
  for(size_t i = 0; i < shown; i++) {
    for(size_t j = i + 1; j < shown; j++) {
      const auto o =
        shift::core::dem::OrbitOf(aggregates[i], aggregates[j], constant);
      std::printf("%3zu %3zu %14.5g %11.3g ", i + 1, j + 1, o.separation,
                  o.speed);
      if(o.bound) {
        std::printf("%14.5g %6.3f %13.5g %10.4g\n", o.semi_major,
                    o.eccentricity, o.periapsis, o.period / 3600.0);
      } else {
        std::printf("%14s %6.3f %13.5g %10s\n", "not bound", o.eccentricity,
                    o.periapsis, "-");
      }
    }
  }
  std::printf("\nenergy %.6g J: %.6g of translation, %.6g of spin, %.6g of "
              "gravity\nangular momentum %.8g kg m^2/s; center of mass %.3g, "
              "%.3g, %.3g m\n",
              budget.Energy(), budget.translation, budget.rotation,
              budget.gravity, ksl_vec3_l2norm(&budget.angular_momentum),
              budget.center.at[0], budget.center.at[1], budget.center.at[2]);
}

static void Report(const Options& o) {
  shift::core::Context context;
  shift::examples::LoadWithoutLoggers(context, o.model);
  shift::core::force_module::Dem* dem = nullptr;
  for(auto module : context.get_active_force_modules()) {
    if(auto d = dynamic_cast<shift::core::force_module::Dem*>(module)) {
      dem = d;
    }
  }
  if(!dem) {
    throw shift::core::Exception(o.model + " has no dem force module");
  }
  const auto& templates = dem->get_templates();
  const auto& gravity = dem->get_settings().self_gravity;
  Recording recording(o.recording, *dem);
  const auto& times = recording.get_times();
  if(times.empty()) {
    throw shift::core::Exception(o.recording + " holds no outputs");
  }

  /* the output nearest the time asked for */
  size_t row = times.size() - 1;
  if(o.time >= 0.0) {
    for(size_t r = 0; r < times.size(); r++) {
      if(std::abs(times[r] - o.time) < std::abs(times[row] - o.time)) {
        row = r;
      }
    }
  }
  {
    const auto& state = recording.Read(row);
    std::printf("t = %.6g s: ", times[row]);
    Print(shift::core::dem::FindAggregates(state, templates, o.link, o.least),
          shift::core::dem::MeasureBudget(state, templates, gravity),
          state.size(), gravity.constant, o.most);
  }
  if(o.csv.empty()) {
    return;
  }

  std::ofstream out(o.csv);
  if(!out) {
    throw shift::core::Exception("can't write " + o.csv);
  }
  out.precision(10);
  out << "time,translation,rotation,gravity,energy,lx,ly,lz,aggregates,"
         "gathered";
  for(int k = 1; k <= o.most; k++) {
    for(const char* column : {"particles", "mass", "x", "y", "z", "vx", "vy",
                              "vz", "a", "b", "c", "wx", "wy", "wz"}) {
      out << "," << column << k;
    }
  }
  out << "\n";
  double last = -1e300;
  for(size_t r = 0; r < times.size(); r++) {
    if(times[r] < last + o.every * (1.0 - 1e-9)) {
      continue;
    }
    last = times[r];
    const auto& state = recording.Read(r);
    const auto budget =
      shift::core::dem::MeasureBudget(state, templates, gravity);
    const auto aggregates =
      shift::core::dem::FindAggregates(state, templates, o.link, o.least);
    size_t gathered = 0;
    for(const auto& a : aggregates) {
      gathered += a.particles.size();
    }
    const auto& l = budget.angular_momentum;
    out << times[r] << "," << budget.translation << "," << budget.rotation
        << "," << budget.gravity << "," << budget.Energy() << "," << l.at[0]
        << "," << l.at[1] << "," << l.at[2] << "," << aggregates.size() << ","
        << gathered;
    for(size_t k = 0; k < size_t(o.most); k++) {
      if(k >= aggregates.size()) {
        out << std::string(14, ',');
        continue;
      }
      const auto& a = aggregates[k];
      out << "," << a.particles.size() << "," << a.mass;
      for(const ksl_vec3_t* v : {&a.center, &a.velocity}) {
        out << "," << v->at[0] << "," << v->at[1] << "," << v->at[2];
      }
      for(double s : a.semi_axes) {
        out << "," << s;
      }
      const auto& w = a.angular_velocity;
      out << "," << w.at[0] << "," << w.at[1] << "," << w.at[2];
    }
    out << "\n";
  }
}

} // namespace examples
} // namespace shift

int main(int argc, char** argv) {
  argagg::parser parser{
    {{"help", {"-h", "--help"}, "show this help message and exit", 0},
     {"time", {"--time"},
      "report on the output nearest this time (s); the last by default", 1},
     {"link", {"--link"},
      "link particles whose centers are within this many times the sum of "
      "their bounding radii (1)",
      1},
     {"least", {"--least"}, "the fewest particles of an aggregate (100)", 1},
     {"most", {"--most"}, "the most aggregates listed, the heaviest (5)", 1},
     {"csv", {"--csv"},
      "also write the energy, the angular momentum and the aggregates over "
      "time to this file, as comma separated values",
      1},
     {"every", {"--every"},
      "time between the rows of the csv (s); every output by default", 1}}};
  argagg::parser_results args;
  try {
    args = parser.parse(argc, argv);
  } catch(const std::exception& e) {
    std::cerr << e.what() << std::endl;
    return EXIT_FAILURE;
  }
  if(args["help"] || args.pos.size() != 2) {
    std::cerr << "usage: dem-aggregates MODEL.json RECORDING.h5 [options]\n\n"
                 "reports the aggregates of the particles of a recording of a "
                 "model: their masses,\nshapes, spins and orbits, and the "
                 "energy of all the particles\n\n"
              << parser;
    return args["help"] ? EXIT_SUCCESS : EXIT_FAILURE;
  }
  shift::examples::Options o;
  try {
    o.model = args.pos[0];
    o.recording = args.pos[1];
    o.time = args["time"].as<double>(o.time);
    o.link = args["link"].as<double>(o.link);
    o.least = args["least"].as<int>(o.least);
    o.most = args["most"].as<int>(o.most);
    o.csv = args["csv"].as<std::string>(o.csv);
    o.every = args["every"].as<double>(o.every);
    if(o.least < 1 || o.most < 1) {
      throw shift::core::Exception("--least and --most must be at least 1");
    }
    shift::examples::Report(o);
  } catch(const H5::Exception& e) {
    std::cerr << o.recording << ": " << e.getDetailMsg() << std::endl;
    return EXIT_FAILURE;
  } catch(const std::exception& e) {
    std::cerr << e.what() << std::endl;
    return EXIT_FAILURE;
  }
  return EXIT_SUCCESS;
}
