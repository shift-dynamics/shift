#include <cassert>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>

#include "shift/core/context.h"
#include "shift/core/factory.h"
#include "shift/core/force_module/base.h"
#include "shift/core/force_module/dem.h"
#include "shift/core/force_module/sph_fluid.h"
#include "shift/core/logger/base.h"
#include "shift/core/logger/hdf5.h"

#include "shift/core/sensor/wetness.h"
#include "shift/core/terrain/scm.h"
#include "shift/core/utility.h"

namespace shift {
namespace core {
namespace logger {

bool shift::core::logger::HDF5::registered_ =
  shift::core::Factory<shift::core::logger::Base>::get()->RegisterModule(
    "hdf5", shift::core::logger::HDF5::Create);

std::unique_ptr<shift::core::logger::HDF5> shift::core::logger::HDF5::Create() {
  return std::make_unique<shift::core::logger::HDF5>();
}

void shift::core::logger::HDF5::DeclareParameters() {
  shift::core::logger::Base::DeclareParameters();
  DeclareParameter("logfile", &logfile_,
               "hdf5 log file, defaults to \"simulation.hdf5\" if "
               "not provided",
               false);
  DeclareParameter(
    "timestamp_logfile", &timestamp_logfile_,
    "indicates to append current data/time to base log file name. Time stamp "
    "will be appended before file extension, defaults to \"false\"",
    false);
}

void shift::core::logger::HDF5::Initialize() {
  if(timestamp_logfile_) {
    logfile_ = shift::core::utility::StripFileExtension(logfile_) + "-" +
               shift::core::utility::CurrentDateTime() +
               shift::core::utility::GetFileExtension(logfile_);
  }

  rows_ = 0;
  const H5std_string h5_filename(logfile_);
  hdf5_file_ = H5::H5File(h5_filename, H5F_ACC_TRUNC);

  state_meta_data_ = H5::Group(hdf5_file_.createGroup("/state_meta_data"));

  WriteHeader();
  WriteModel();
}

void shift::core::logger::HDF5::WriteHeader() {

  H5::StrType str_datatype(H5::PredType::C_S1, 1024);
  hsize_t dim = context_->get_active_joints().size();
  H5::DataSpace space(1, &dim);

  const H5std_string q_count_("q_count");
  const H5std_string dq_count_("dq_count");
  const H5std_string q_offset_("q_offset");
  const H5std_string dq_offset_("dq_offset");
  const H5std_string name_("name");
  const H5std_string fully_qualified_name_("fully_qualified_name");

  struct Joint {
    unsigned int q_count;
    unsigned int dq_count;
    int q_offset;
    int dq_offset;
    char name[1024];
    char fully_qualified_name[1024];
  };

  H5::CompType joint_type(sizeof(Joint));
  joint_type.insertMember(q_count_, HOFFSET(Joint, q_count),
                          H5::PredType::NATIVE_INT);
  joint_type.insertMember(dq_count_, HOFFSET(Joint, dq_count),
                          H5::PredType::NATIVE_INT);
  joint_type.insertMember(q_offset_, HOFFSET(Joint, q_offset),
                          H5::PredType::NATIVE_INT);
  joint_type.insertMember(dq_offset_, HOFFSET(Joint, dq_offset),
                          H5::PredType::NATIVE_INT);
  joint_type.insertMember(name_, HOFFSET(Joint, name), str_datatype);
  joint_type.insertMember(fully_qualified_name_,
                          HOFFSET(Joint, fully_qualified_name), str_datatype);

  std::vector<Joint> joint_meta_data;
// joint_meta_data.reserve(context_->activeJoints().size());
  
  for(auto& joint : context_->get_active_joints()) {

    Joint data = {
      joint->get_q_count(),
      joint->get_dq_count(),
      joint->get_q_index(),
      joint->get_dq_index(),
      {'\0'},
      {'\0'}
    };

    strcpy(data.name, joint->get_name().c_str());
    strcpy(data.fully_qualified_name,
           joint->FullyQualifiedName(joint->get_name()).c_str());

    joint_meta_data.push_back(data);
  }

  H5::Exception::dontPrint();

  const H5std_string dataset_name("/state_meta_data/generalized_variables");

  H5::DataSet dataset(hdf5_file_.createDataSet(dataset_name, joint_type, space));
  dataset.write(joint_meta_data.data(), joint_type);

#if 0
     
    H5std_string dataset_name("q");
    H5::DataSpace dataspace(2, dimsf);

    H5::IntType datatype(H5::PredType::NATIVE_DOUBLE);
    datatype.setOrder(H5T_ORDER_LE);
  
    H5::DataSet dataset = 
      generalized_variable.createDataSet(dataset_name, datatype, dataspace);
   

    dataset.write(data, H5::PredType::NATIVE_DOUBLE);
      
#endif
}

shift::core::logger::HDF5::Series shift::core::logger::HDF5::CreateSeries(
  const H5::Group& group, const std::string& name, hsize_t columns) {
  Series series;
  series.columns = columns;
  const int rank = columns > 0 ? 2 : 1;
  const hsize_t dims[2] = {0, columns};
  const hsize_t max_dims[2] = {H5S_UNLIMITED, columns};
  const hsize_t chunk[2] = {256, columns};
  H5::DataSpace space(rank, dims, max_dims);
  H5::DSetCreatPropList properties;
  properties.setChunk(rank, chunk);
  series.dataset =
    group.createDataSet(name, H5::PredType::NATIVE_DOUBLE, space, properties);
  return series;
}

void shift::core::logger::HDF5::Append(Series& series, const double* values) {
  const int rank = series.columns > 0 ? 2 : 1;
  const hsize_t dims[2] = {rows_ + 1, series.columns};
  series.dataset.extend(dims);
  H5::DataSpace file_space = series.dataset.getSpace();
  const hsize_t start[2] = {rows_, 0};
  const hsize_t count[2] = {1, series.columns};
  file_space.selectHyperslab(H5S_SELECT_SET, count, start);
  H5::DataSpace memory_space(rank, count);
  series.dataset.write(values, H5::PredType::NATIVE_DOUBLE, memory_space,
                       file_space);
}

void shift::core::logger::HDF5::WriteStates(const double t,
                                            const std::vector<double>& y) {
  if(rows_ == 0) {
    /* the datasets, on the first row, once the model's force modules are
    connected */
    H5::Group root = hdf5_file_.openGroup("/");
    time_ = CreateSeries(root, "time", 0);
    states_.clear();
    state_offsets_.clear();
    state_counts_.clear();
    if(log_all_channels_) {
      H5::Group states = hdf5_file_.createGroup("/states");
      const size_t q_count = context_->get_q_count();
      const size_t dq_count = context_->get_dq_count();
      const size_t free_count =
        context_->get_state_count() - context_->get_free_state_offset();
      const std::vector<std::pair<std::string, size_t>> blocks = {
        {"q", q_count}, {"dq", dq_count}, {"free", free_count}};
      size_t offset = 0;
      for(const auto& [name, count] : blocks) {
        if(count > 0) {
          states_.push_back(CreateSeries(states, name, count));
          state_offsets_.push_back(offset);
          state_counts_.push_back(count);
        }
        offset += count;
      }
    }
    /* /<kind>/<component>/<output> of each output the logger is connected
    to (ConnectOutputs); /force_modules is always there */
    outputs_.clear();
    std::map<std::string, H5::Group> groups;
    groups["/force_modules"] = hdf5_file_.createGroup("/force_modules");
    for(const auto& channel : channels_) {
      const std::string kind = "/" + channel.kind;
      const std::string name = kind + "/" + channel.component;
      if(!groups.count(kind)) {
        groups[kind] = hdf5_file_.createGroup(kind);
      }
      if(!groups.count(name)) {
        groups[name] = groups[kind].createGroup(channel.component);
      }
      outputs_.push_back(CreateSeries(groups[name], channel.output, 0));
    }
  }
  if(rows_ == 0) {
    CreateTerrainLogs();
    CreateDemLogs();
    CreateSphFluidLogs();
    CreateWetnessLogs();
  }
  AppendTerrainLogs();
  AppendDemLogs();
  AppendSphFluidLogs(t);
  AppendWetnessLogs();
  Append(time_, &t);
  for(size_t k = 0; k < states_.size(); k++) {
    Append(states_[k], y.data() + state_offsets_[k]);
  }
  /* the outputs of y, see Context::WriteStates */
  assert(channels_.size() == outputs_.size());
  for(size_t k = 0; k < outputs_.size(); k++) {
    Append(outputs_[k], channels_[k].value);
  }
  rows_++;
  hdf5_file_.flush(H5F_SCOPE_LOCAL);
}

/* a one-dimensional dataset of type that grows without bound */
static H5::DataSet CreateList(const H5::Group& group, const std::string& name,
                              const H5::PredType& type) {
  const hsize_t dims[1] = {0};
  const hsize_t max_dims[1] = {H5S_UNLIMITED};
  const hsize_t chunk[1] = {4096};
  H5::DataSpace space(1, dims, max_dims);
  H5::DSetCreatPropList properties;
  properties.setChunk(1, chunk);
  properties.setDeflate(1);
  return group.createDataSet(name, type, space, properties);
}

/* count values of type at the end of dataset, which holds length */
static void AppendList(H5::DataSet& dataset, hsize_t length, hsize_t count,
                       const void* values, const H5::PredType& type) {
  if(count == 0) {
    return;
  }
  const hsize_t dims[1] = {length + count};
  dataset.extend(dims);
  H5::DataSpace file_space = dataset.getSpace();
  const hsize_t start[1] = {length};
  const hsize_t counts[1] = {count};
  file_space.selectHyperslab(H5S_SELECT_SET, counts, start);
  H5::DataSpace memory_space(1, counts);
  dataset.write(values, type, memory_space, file_space);
}

void shift::core::logger::HDF5::CreateTerrainLogs() {
  terrain_logs_.clear();
  H5::Group group;
  for(auto terrain : shift::core::terrain::Base::WithRegions(
        context_->get_active_terrain())) {
    auto scm = dynamic_cast<const shift::core::terrain::Scm*>(terrain);
    if(!scm) {
      continue;
    }
    if(terrain_logs_.empty()) {
      group = hdf5_file_.createGroup("/terrain");
    }
    H5::Group node = group.createGroup(scm->get_name());
    const hsize_t nx = hsize_t(scm->get_node_count_x());
    const hsize_t ny = hsize_t(scm->get_node_count_y());
    {
      const int64_t counts[2] = {int64_t(nx), int64_t(ny)};
      const hsize_t two = 2;
      H5::Attribute a = node.createAttribute(
        "node_count", H5::PredType::NATIVE_INT64, H5::DataSpace(1, &two));
      a.write(H5::PredType::NATIVE_INT64, counts);
    }
    const std::pair<const char*, double> scalars[] = {
      {"x0", scm->NodeX(0)},
      {"y0", scm->NodeY(0)},
      {"spacing", scm->get_spacing()}};
    for(const auto& [name, value] : scalars) {
      H5::Attribute a = node.createAttribute(name, H5::PredType::NATIVE_DOUBLE,
                                             H5::DataSpace(H5S_SCALAR));
      a.write(H5::PredType::NATIVE_DOUBLE, &value);
    }
    {
      const ksl_SE3_t& d = scm->get_pose();
      double pose[4][4] = {{d.R.v0.x, d.R.v1.x, d.R.v2.x, d.t.x},
                           {d.R.v0.y, d.R.v1.y, d.R.v2.y, d.t.y},
                           {d.R.v0.z, d.R.v1.z, d.R.v2.z, d.t.z},
                           {0.0, 0.0, 0.0, 1.0}};
      const hsize_t dims[2] = {4, 4};
      H5::Attribute a = node.createAttribute(
        "pose", H5::PredType::NATIVE_DOUBLE, H5::DataSpace(2, dims));
      a.write(H5::PredType::NATIVE_DOUBLE, pose);
    }
    {
      std::vector<double> z(nx * ny);
      for(hsize_t j = 0; j < ny; j++) {
        for(hsize_t i = 0; i < nx; i++) {
          z[j * nx + i] = scm->UndisturbedZ(long(i), long(j));
        }
      }
      const hsize_t dims[2] = {ny, nx};
      const hsize_t chunk[2] = {std::min<hsize_t>(ny, 256),
                                std::min<hsize_t>(nx, 256)};
      H5::DSetCreatPropList properties;
      properties.setChunk(2, chunk);
      properties.setDeflate(1);
      H5::DataSet dataset =
        node.createDataSet("undisturbed_z", H5::PredType::NATIVE_DOUBLE,
                           H5::DataSpace(2, dims), properties);
      dataset.write(z.data(), H5::PredType::NATIVE_DOUBLE);
    }
    TerrainLog log;
    log.scm = scm;
    log.index = CreateList(node, "index", H5::PredType::NATIVE_INT32);
    log.level = CreateList(node, "level", H5::PredType::NATIVE_FLOAT);
    log.row_start = CreateList(node, "row_start", H5::PredType::NATIVE_INT64);
    terrain_logs_.push_back(std::move(log));
  }
}

void shift::core::logger::HDF5::AppendTerrainLogs() {
  for(auto& log : terrain_logs_) {
    log.indices.clear();
    log.levels.clear();
    if(rows_ == 0) {
      /* every node that is not undisturbed, whatever the terrain started
      from */
      std::vector<float> all;
      log.scm->GetLevels(all);
      for(size_t k = 0; k < all.size(); k++) {
        if(all[k] != 0.0f) {
          log.indices.push_back(int32_t(k));
          log.levels.push_back(all[k]);
        }
      }
    } else {
      for(const auto& change : log.scm->get_output_changes()) {
        log.indices.push_back(change.index);
        log.levels.push_back(change.level);
      }
    }
    const int64_t start = int64_t(log.length);
    AppendList(log.row_start, rows_, 1, &start, H5::PredType::NATIVE_INT64);
    const hsize_t count = log.indices.size();
    AppendList(log.index, log.length, count, log.indices.data(),
               H5::PredType::NATIVE_INT32);
    AppendList(log.level, log.length, count, log.levels.data(),
               H5::PredType::NATIVE_FLOAT);
    log.length += count;
  }
}

void shift::core::logger::HDF5::CreateWetnessLogs() {
  wetness_logs_.clear();
  H5::Group group;
  for(auto sensor : context_->get_active_sensors()) {
    auto wetness = dynamic_cast<const shift::core::sensor::Wetness*>(sensor);
    if(!wetness) {
      continue;
    }
    if(wetness_logs_.empty()) {
      group = hdf5_file_.createGroup("/wetness");
    }
    H5::Group node =
      group.createGroup(wetness->FullyQualifiedName(wetness->get_name()));
    const int64_t cells = wetness->get_cell_count();
    H5::Attribute a = node.createAttribute(
      "cell_count", H5::PredType::NATIVE_INT64, H5::DataSpace(H5S_SCALAR));
    a.write(H5::PredType::NATIVE_INT64, &cells);
    const std::pair<const char*, double> scalars[] = {
      {"cell_size", wetness->get_cell_size()},
      {"runoff_time", wetness->get_runoff_time()},
      {"evaporation_time", wetness->get_evaporation_time()},
      {"film_thickness", wetness->get_film_thickness()}};
    for(const auto& [name, value] : scalars) {
      H5::Attribute b = node.createAttribute(
        name, H5::PredType::NATIVE_DOUBLE, H5::DataSpace(H5S_SCALAR));
      b.write(H5::PredType::NATIVE_DOUBLE, &value);
    }
    WetnessLog log;
    log.sensor = wetness;
    log.index = CreateList(node, "index", H5::PredType::NATIVE_INT32);
    log.soak = CreateList(node, "soak", H5::PredType::NATIVE_FLOAT);
    log.wet_time = CreateList(node, "wet_time", H5::PredType::NATIVE_FLOAT);
    log.row_start = CreateList(node, "row_start", H5::PredType::NATIVE_INT64);
    log.clock = CreateSeries(node, "clock",
                             hsize_t(wetness->get_grids().size()));
    wetness_logs_.push_back(std::move(log));
  }
}

void shift::core::logger::HDF5::AppendWetnessLogs() {
  for(auto& log : wetness_logs_) {
    log.indices.clear();
    log.soaks.clear();
    log.wet_times.clear();
    if(rows_ == 0) {
      /* every cell that is not dry */
      const auto& soak = log.sensor->get_soak();
      const auto& wet_time = log.sensor->get_wet_time();
      for(size_t k = 0; k < soak.size(); k++) {
        if(soak[k] != 0.0f ||
           wet_time[k] != -shift::core::sensor::Wetness::kWetNow) {
          log.indices.push_back(int32_t(k));
          log.soaks.push_back(soak[k]);
          log.wet_times.push_back(wet_time[k]);
        }
      }
    } else {
      for(const auto& change : log.sensor->get_output_changes()) {
        log.indices.push_back(change.cell);
        log.soaks.push_back(change.soak);
        log.wet_times.push_back(change.wet_time);
      }
    }
    const int64_t start = int64_t(log.length);
    AppendList(log.row_start, rows_, 1, &start, H5::PredType::NATIVE_INT64);
    const hsize_t count = log.indices.size();
    AppendList(log.index, log.length, count, log.indices.data(),
               H5::PredType::NATIVE_INT32);
    AppendList(log.soak, log.length, count, log.soaks.data(),
               H5::PredType::NATIVE_FLOAT);
    AppendList(log.wet_time, log.length, count, log.wet_times.data(),
               H5::PredType::NATIVE_FLOAT);
    log.length += count;
    if(log.clock.columns > 0) {
      Append(log.clock, log.sensor->get_clocks().data());
    }
  }
}

/* a dataset of rows x particles x columns values of type, a row a chunk,
growing by rows */
static H5::DataSet CreateParticleSeries(const H5::Group& group,
                                        const std::string& name,
                                        hsize_t particles,
                                        hsize_t columns,
                                        const H5::DataType& type) {
  const hsize_t dims[3] = {0, particles, columns};
  const hsize_t max_dims[3] = {H5S_UNLIMITED, particles, columns};
  const hsize_t chunk[3] = {1, std::max<hsize_t>(particles, 1), columns};
  H5::DataSpace space(3, dims, max_dims);
  H5::DSetCreatPropList properties;
  properties.setChunk(3, chunk);
  return group.createDataSet(name, type, space, properties);
}

/* row of a dataset of CreateParticleSeries, from values */
static void AppendParticleRow(H5::DataSet& dataset, hsize_t row,
                              hsize_t particles,
                           hsize_t columns, const void* values,
                           const H5::PredType& type) {
  const hsize_t dims[3] = {row + 1, particles, columns};
  dataset.extend(dims);
  H5::DataSpace file_space = dataset.getSpace();
  const hsize_t start[3] = {row, 0, 0};
  const hsize_t count[3] = {1, particles, columns};
  file_space.selectHyperslab(H5S_SELECT_SET, count, start);
  H5::DataSpace memory_space(3, count);
  dataset.write(values, type, memory_space, file_space);
}

bool shift::core::logger::HDF5::IsBodyMarker(uint32_t kind) {
  return (kind & shift::core::sph::State::kMarker) &&
         kind != shift::core::sph::State::kMarker;
}

void shift::core::logger::HDF5::CreateSphFluidLogs() {
  sph_fluid_logs_.clear();
  H5::Group group;
  for(auto module : context_->get_active_force_modules()) {
    auto fluid = dynamic_cast<shift::core::force_module::SphFluid*>(module);
    if(!fluid) {
      continue;
    }
    if(sph_fluid_logs_.empty()) {
      group = hdf5_file_.createGroup("/sph_fluid");
    }
    H5::Group node =
      group.createGroup(fluid->FullyQualifiedName(fluid->get_name()));
    SphFluidLog log;
    log.fluid = fluid;
    log.particles = fluid->get_particle_count();
    const int64_t count = int64_t(log.particles);
    H5::Attribute a = node.createAttribute(
      "particle_count", H5::PredType::NATIVE_INT64, H5::DataSpace(H5S_SCALAR));
    a.write(H5::PredType::NATIVE_INT64, &count);
    log.position = CreateParticleSeries(node, "position", log.particles, 3,
                                        H5::PredType::NATIVE_FLOAT);
    log.marker_index =
      CreateList(node, "marker_index", H5::PredType::NATIVE_INT32);
    log.marker_z = CreateList(node, "marker_z", H5::PredType::NATIVE_FLOAT);
    log.marker_row_start =
      CreateList(node, "marker_row_start", H5::PredType::NATIVE_INT64);
    log.node = node;
    if(const shift::core::sph::StillWaves* waves = fluid->get_still_waves()) {
      if(waves->get_nx() > 0) {
        const int64_t dims[2] = {waves->get_nx(), waves->get_ny()};
        const hsize_t two = 2;
        node.createAttribute("wave_dims", H5::PredType::NATIVE_INT64,
                             H5::DataSpace(1, &two))
          .write(H5::PredType::NATIVE_INT64, dims);
        const std::array<double, 2> origin = waves->get_origin();
        node.createAttribute("wave_origin", H5::PredType::NATIVE_DOUBLE,
                             H5::DataSpace(1, &two))
          .write(H5::PredType::NATIVE_DOUBLE, origin.data());
        const double spacing = waves->get_resolution();
        node.createAttribute("wave_spacing", H5::PredType::NATIVE_DOUBLE,
                             H5::DataSpace(H5S_SCALAR))
          .write(H5::PredType::NATIVE_DOUBLE, &spacing);
        const double level = waves->get_level();
        node.createAttribute("wave_level", H5::PredType::NATIVE_DOUBLE,
                             H5::DataSpace(H5S_SCALAR))
          .write(H5::PredType::NATIVE_DOUBLE, &level);
        log.has_waves = true;
        log.wave_cells = hsize_t(dims[0]) * hsize_t(dims[1]);
        log.wave_elevation =
          CreateParticleSeries(node, "wave_elevation", log.wave_cells, 1,
                               H5::PredType::NATIVE_FLOAT);
      }
    }
    sph_fluid_logs_.push_back(std::move(log));
  }
}

void shift::core::logger::HDF5::AppendSphFluidLogs(double t) {
  for(auto& log : sph_fluid_logs_) {
    const shift::core::sph::State& s = log.fluid->get_positions();
    /* the particles in the order of their ids, the same particle in each
    row; the solver holds them in the order of its last sort */
    log.positions.assign(3 * log.particles, NAN);
    log.body_marker_positions.clear();
    log.body_marker_positions.reserve(3 * log.body_markers);
    size_t particles = 0;
    uint32_t first_marker = UINT32_MAX, last_marker = 0;
    for(size_t k = 0; k < s.size(); k++) {
      if(IsBodyMarker(s.kind[k])) {
        for(int c = 0; c < 3; c++) {
          log.body_marker_positions.push_back(s.position[k][c]);
        }
      } else if(s.kind[k] & shift::core::sph::State::kMarker) {
        first_marker = std::min(first_marker, s.id[k]);
        last_marker = std::max(last_marker, s.id[k]);
      } else {
        if(s.id[k] >= log.particles) {
          throw shift::core::Exception(
            "HDF5 logger: SPH liquid " + log.fluid->get_name() +
            ": a particle's id is not under the number of particles");
        }
        for(int c = 0; c < 3; c++) {
          log.positions[3 * size_t(s.id[k]) + c] = s.position[k][c];
        }
        particles++;
      }
    }
    if(particles != log.particles) {
      throw shift::core::Exception("HDF5 logger: SPH liquid " +
                                   log.fluid->get_name() +
                                   " changed its number of particles");
    }
    /* the fixed markers that moved, all of them on the first row */
    log.marker_indices.clear();
    log.marker_changes.clear();
    if(first_marker != UINT32_MAX) {
      const size_t markers = size_t(last_marker - first_marker) + 1;
      if(rows_ == 0 || log.marker_zs.empty()) {
        log.first_marker = first_marker;
        log.marker_zs.assign(markers, NAN);
        std::vector<float> xy(2 * markers, NAN);
        for(size_t k = 0; k < s.size(); k++) {
          if(s.kind[k] == shift::core::sph::State::kMarker) {
            const size_t m = s.id[k] - first_marker;
            xy[2 * m] = s.position[k][0];
            xy[2 * m + 1] = s.position[k][1];
          }
        }
        const hsize_t dims[2] = {markers, 2};
        H5::DSetCreatPropList properties;
        const hsize_t chunk[2] = {std::min<hsize_t>(markers, 65536), 2};
        properties.setChunk(2, chunk);
        properties.setDeflate(1);
        H5::DataSet dataset =
          log.node.createDataSet("marker_xy", H5::PredType::NATIVE_FLOAT,
                                 H5::DataSpace(2, dims), properties);
        dataset.write(xy.data(), H5::PredType::NATIVE_FLOAT);
      }
      if(first_marker != log.first_marker ||
         markers != log.marker_zs.size()) {
        throw shift::core::Exception("HDF5 logger: SPH liquid " +
                                     log.fluid->get_name() +
                                     " changed its fixed markers");
      }
      for(size_t k = 0; k < s.size(); k++) {
        if(s.kind[k] == shift::core::sph::State::kMarker) {
          const size_t m = s.id[k] - first_marker;
          const float z = s.position[k][2];
          if(!(z == log.marker_zs[m])) {
            log.marker_zs[m] = z;
            log.marker_indices.push_back(int32_t(m));
            log.marker_changes.push_back(z);
          }
        }
      }
      /* in the order of the index, as a row of the terrain's */
      std::vector<size_t> order(log.marker_indices.size());
      for(size_t k = 0; k < order.size(); k++) {
        order[k] = k;
      }
      std::sort(order.begin(), order.end(), [&](size_t a, size_t b) {
        return log.marker_indices[a] < log.marker_indices[b];
      });
      std::vector<int32_t> indices(order.size());
      std::vector<float> zs(order.size());
      for(size_t k = 0; k < order.size(); k++) {
        indices[k] = log.marker_indices[order[k]];
        zs[k] = log.marker_changes[order[k]];
      }
      log.marker_indices.swap(indices);
      log.marker_changes.swap(zs);
    }
    {
      const int64_t start = int64_t(log.marker_length);
      AppendList(log.marker_row_start, rows_, 1, &start,
                 H5::PredType::NATIVE_INT64);
      const hsize_t count = log.marker_indices.size();
      AppendList(log.marker_index, log.marker_length, count,
                 log.marker_indices.data(), H5::PredType::NATIVE_INT32);
      AppendList(log.marker_z, log.marker_length, count,
                 log.marker_changes.data(), H5::PredType::NATIVE_FLOAT);
      log.marker_length += count;
    }
    /* the markers on the bodies are placed when the liquid starts, which
    may be after the first row: their dataset is made on the first row that
    has them, its earlier rows as that row */
    const hsize_t markers = log.body_marker_positions.size() / 3;
    if(!log.has_body_markers && markers > 0) {
      log.body_markers = markers;
      const int64_t count = int64_t(markers);
      H5::Attribute b = log.node.createAttribute(
        "body_marker_count", H5::PredType::NATIVE_INT64,
        H5::DataSpace(H5S_SCALAR));
      b.write(H5::PredType::NATIVE_INT64, &count);
      log.body_marker_position =
        CreateParticleSeries(log.node, "body_marker_position", markers, 3,
                             H5::PredType::NATIVE_FLOAT);
      for(hsize_t r = 0; r < rows_; r++) {
        AppendParticleRow(log.body_marker_position, r, markers, 3,
                          log.body_marker_positions.data(),
                          H5::PredType::NATIVE_FLOAT);
      }
      log.has_body_markers = true;
    }
    if(log.has_body_markers && markers != log.body_markers) {
      throw shift::core::Exception("HDF5 logger: SPH liquid " +
                                   log.fluid->get_name() +
                                   " changed its number of markers on "
                                   "bodies");
    }
    AppendParticleRow(log.position, rows_, log.particles, 3,
                      log.positions.data(), H5::PredType::NATIVE_FLOAT);
    if(log.has_waves) {
      log.fluid->get_still_waves()->Elevation(t,
                                              log.elevation);
      AppendParticleRow(log.wave_elevation, rows_, log.wave_cells, 1,
                        log.elevation.data(), H5::PredType::NATIVE_FLOAT);
    }
    if(log.has_body_markers) {
      AppendParticleRow(log.body_marker_position, rows_, log.body_markers, 3,
                        log.body_marker_positions.data(),
                        H5::PredType::NATIVE_FLOAT);
    }
  }
}

void shift::core::logger::HDF5::CreateDemLogs() {
  dem_logs_.clear();
  H5::Group group;
  for(auto module : context_->get_active_force_modules()) {
    auto dem = dynamic_cast<shift::core::force_module::Dem*>(module);
    if(!dem) {
      continue;
    }
    if(dem_logs_.empty()) {
      group = hdf5_file_.createGroup("/dem");
    }
    H5::Group node =
      group.createGroup(dem->FullyQualifiedName(dem->get_name()));
    const shift::core::dem::State& initial = dem->get_initial_particles();
    DemLog log;
    log.dem = dem;
    log.particles = initial.size();
    {
      const int64_t count = int64_t(log.particles);
      H5::Attribute a = node.createAttribute(
        "particle_count", H5::PredType::NATIVE_INT64,
        H5::DataSpace(H5S_SCALAR));
      a.write(H5::PredType::NATIVE_INT64, &count);
    }
    if(log.particles > 0) {
      H5::DataSet shapes =
        node.createDataSet("template_index", H5::PredType::NATIVE_UINT32,
                           H5::DataSpace(1, &log.particles));
      shapes.write(initial.template_index.data(), H5::PredType::NATIVE_UINT32);
    }
    log.position = CreateParticleSeries(node, "position", log.particles, 3,
                                        H5::PredType::NATIVE_DOUBLE);
    log.orientation = CreateParticleSeries(node, "orientation",
                                           log.particles, 4,
                                           H5::PredType::NATIVE_FLOAT);
    log.velocity = CreateParticleSeries(node, "velocity", log.particles, 3,
                                        H5::PredType::NATIVE_FLOAT);
    log.angular_velocity = CreateParticleSeries(
      node, "angular_velocity", log.particles, 3, H5::PredType::NATIVE_FLOAT);
    dem_logs_.push_back(std::move(log));
  }
}

void shift::core::logger::HDF5::AppendDemLogs() {
  for(auto& log : dem_logs_) {
    log.dem->GetParticles(log.state);
    const shift::core::dem::State& s = log.state;
    if(s.size() != log.particles) {
      throw shift::core::Exception("HDF5 logger: DEM " +
                                   log.dem->get_name() +
                                   " changed its number of particles");
    }
    const size_t n = log.particles;
    log.positions.resize(3 * n);
    for(size_t g = 0; g < n; g++) {
      for(int k = 0; k < 3; k++) {
        log.positions[3 * g + k] = s.position[g][k];
      }
    }
    AppendParticleRow(log.position, rows_, n, 3, log.positions.data(),
                      H5::PredType::NATIVE_DOUBLE);
    log.values.resize(4 * n);
    for(size_t g = 0; g < n; g++) {
      for(int k = 0; k < 4; k++) {
        log.values[4 * g + k] = s.orientation[g][k];
      }
    }
    AppendParticleRow(log.orientation, rows_, n, 4, log.values.data(),
                      H5::PredType::NATIVE_FLOAT);
    for(size_t g = 0; g < n; g++) {
      for(int k = 0; k < 3; k++) {
        log.values[3 * g + k] = s.velocity[g][k];
      }
    }
    AppendParticleRow(log.velocity, rows_, n, 3, log.values.data(),
                      H5::PredType::NATIVE_FLOAT);
    for(size_t g = 0; g < n; g++) {
      for(int k = 0; k < 3; k++) {
        log.values[3 * g + k] = s.angular_velocity[g][k];
      }
    }
    AppendParticleRow(log.angular_velocity, rows_, n, 3, log.values.data(),
                      H5::PredType::NATIVE_FLOAT);
  }
}

void shift::core::logger::HDF5::WriteModel() {
  H5::Group model = hdf5_file_.createGroup("/model");
  const std::filesystem::path model_file =
    std::filesystem::absolute(context_->get_filename()).lexically_normal();
  auto write_string = [](H5::H5Object& object, const std::string& name,
                         const std::string& text) {
    H5::StrType type(H5::PredType::C_S1, std::max<size_t>(text.size(), 1));
    H5::Attribute attribute =
      object.createAttribute(name, type, H5::DataSpace(H5S_SCALAR));
    attribute.write(type, text.c_str());
  };
  {
    Json::StreamWriterBuilder builder;
    builder["indentation"] = "  ";
    const std::string text =
      Json::writeString(builder, context_->get_model_json());
    H5::StrType type(H5::PredType::C_S1, std::max<size_t>(text.size(), 1));
    H5::DataSet json =
      model.createDataSet("json", type, H5::DataSpace(H5S_SCALAR));
    json.write(text.c_str(), type);
    write_string(json, "filename", model_file.filename().string());
    /* where the parts of the model that come from included files come
    from, which the model, its includes expanded, does not hold */
    if(!context_->get_origins().empty()) {
      write_string(json, "origins",
                   Json::writeString(builder, context_->get_origins().ToJson()));
    }
  }
  H5::Group files = model.createGroup("files");
  int k = 0;
  for(const auto& path : context_->get_files_read()) {
    std::ifstream in(path, std::ios::binary);
    if(!in) {
      continue;
    }
    const std::vector<char> bytes((std::istreambuf_iterator<char>(in)),
                                  std::istreambuf_iterator<char>());
    const hsize_t size = bytes.size();
    H5::DataSet dataset;
    if(size > 0) {
      H5::DSetCreatPropList properties;
      const hsize_t chunk = std::min<hsize_t>(size, 1 << 20);
      properties.setChunk(1, &chunk);
      properties.setDeflate(1);
      dataset = files.createDataSet(std::to_string(k), H5::PredType::NATIVE_UINT8,
                                    H5::DataSpace(1, &size), properties);
      dataset.write(bytes.data(), H5::PredType::NATIVE_UINT8);
    } else {
      dataset = files.createDataSet(std::to_string(k), H5::PredType::NATIVE_UINT8,
                                    H5::DataSpace(H5S_NULL));
    }
    write_string(dataset, "path",
                 std::filesystem::path(path)
                   .lexically_relative(model_file.parent_path())
                   .string());
    write_string(dataset, "original", path);
    /* the names by which the model found it, one per line */
    std::string names;
    for(const auto& [name, found] : context_->get_file_names()) {
      if(found == path) {
        names += name + "\n";
      }
    }
    write_string(dataset, "names", names);
    k++;
  }
  hdf5_file_.flush(H5F_SCOPE_LOCAL);
}

} // namespace logger
} // namespace core
} // namespace shift
