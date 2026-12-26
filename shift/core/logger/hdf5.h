#ifndef SHIFT_LOGGER_HDF5_H_
#define SHIFT_LOGGER_HDF5_H_

#include <cstdint>
#include <string>
#include <vector>

#include <H5Cpp.h>

#include "shift/core/dem/dem.h"
#include "shift/core/logger/base.h"
#include "shift/core/sph/sph.h"

namespace shift {
namespace core {
namespace force_module {
namespace tire {
class Base;
}
} // namespace force_module
namespace terrain {
class Scm;
}
namespace force_module {
class Dem;
class SphFluid;
class Vegetation;
}
namespace sensor {
class Wetness;
}
namespace logger {

/*!
@brief Logs the simulation to an HDF5 file

At each output time step the logger appends a row to each of:

- /time: the time, one value per row
- /states/q, /states/dq: the generalized coordinates and velocities, one
  row per output step; /state_meta_data/generalized_variables gives each
  joint's offsets into them; /states/free: the states of the free bodies
  (body::Free), where the model has them, so that q, dq and free are the
  whole state of the integrators (Context::get_state_count)
- /force_modules/\<assembly\>__\<name\>/\<output\>: each output of a force
  module that the logger records (such as a cylinder's head_pressure or
  force; see Base::ConnectOutputs), one value per row
- /sensors/\<assembly\>__\<name\>/\<output\> and
  /controllers/\<assembly\>__\<name\>/\<output\>: the same, of the sensors
  (such as the pose of a frame of a Marker) and the controllers, where the
  logger records any
- /terrain/\<name\>, for each deformable terrain (terrain::Scm): the nodes
  whose levels changed at each output time, not the whole grid. Its
  attributes node_count ([nx, ny]), x0, y0 and spacing place node (i, j) at
  x0 + i spacing, y0 + j spacing of the terrain frame, and pose (4 x 4) is
  the terrain frame in the inertial frame. undisturbed_z (ny x nx) is z
  (down) of the undisturbed surface at each node, written once. index
  (int32, j nx + i) and level (float32, displacement down from the
  undisturbed surface) list the changes of every row in turn, and
  row_start (int64, one per row) is the first of them for each row: the
  changes of row r run from row_start[r] to row_start[r + 1], or to the end
  for the last row. The first row lists every node whose level is not 0, so
  the levels at row r are those of all the changes of rows 0 to r applied
  in order to a grid of zeros.
- /dem/\<assembly\>__\<name\>, for each DEM (force_module::Dem): its
  particles at each row, in the order of the model's
  (Dem::get_initial_particles), so that they can be played back without
  simulating them again. Its attribute particle_count is the number of
  particles n, and template_index (uint32, n) the shape of each, in the order
  of the module's particles, written once. position (float64, rows x n x 3,
  m), orientation (float32, rows x n x 4, a unit quaternion, scalar last),
  velocity (float32, rows x n x 3, m/s) and angular_velocity (float32, rows x
  n x 3, rad/s, in the particle's principal axes) are the particles' states
  (Dem::GetParticles), as a file of Dem's save holds them.
- /tire/\<assembly\>__\<name\>, for each ring tire
  (force_module::tire::RingTire): displacement (float32, rows x nodes x 3,
  m), each tread node's displacement from rest in the wheel's coordinates
  (RingTire::get_displacements), node (i, j) at i nodes_across + j; its
  attributes nodes_around and nodes_across
- /sph_fluid/\<assembly\>__\<name\>, for each SPH liquid
  (force_module::SphFluid): its particles at each row, not its markers, so
  that the liquid can be drawn again without simulating it. Its attribute
  particle_count is the number of particles n; position (float32, rows x n
  x 3, m, the inertial frame) holds their positions, as the solver computes
  them, in the order the solver holds them at that row, which changes as it
  sorts them, so a particle is not followed from row to row. Its attribute
  body_marker_count is the number m of the markers on the bodies that bound
  it (sph::State::AddBodyMarker), and body_marker_position (float32, rows x
  m x 3, m, the inertial frame) holds their positions, in the solver's
  order (both made on the first row that has them, as the liquid places
  them when it starts, its earlier rows as that one; absent for a liquid
  without bodies), with which the viewer draws the liquid up to the bodies; the
  liquid's fixed markers, of its walls and terrains, are those of the
  model. With waves on its still water (SphFluid::get_still_waves,
  sph::StillWaves), wave_elevation (float32, rows x nx ny x 1, m, up from
  the still water's level) holds their elevation at the centre of cell (i,
  j), at i + nx j, at each row, with the attributes wave_dims ([nx, ny]),
  wave_origin ([x0, y0], the corner of cell 0, inertial frame), wave_spacing
  (the side of a cell) and wave_level (z, down, of the level), so that the
  viewer draws them at any time of the run.
- /wetness/\<assembly\>__\<name\>, for each wetness sensor
  (sensor::Wetness): the changes of its surface cells at each output time,
  as /terrain's of its nodes. Its attributes cell_count, cell_size,
  runoff_time, evaporation_time and film_thickness are the sensor's.
  index (int32, the surface cell), soak (float32) and wet_time (float32,
  the drying time at which the cell was last wet, 1e30 while it is wet)
  list the changes of every row in turn, and row_start (int64, one per row)
  is the first of them for each row; the cells at row r are those of all
  the changes of rows 0 to r applied in order to dry cells (soak 0,
  wet_time -1e30). clock (float64, rows x bodies) is the drying clock of
  each of its bodies at each row.
- /vegetation/\<assembly\>__\<name\>, for each vegetation module
  (force_module::Vegetation): the bends of its members. members (int32,
  members x 3) gives each member's scenery (in the model's order), item of
  the scenery and index among the members of its mesh. index (int32, the
  member), bend_side and bend_other (float32, its bend about its side and
  other, rad) list the members of every row in turn, and row_start (int64,
  one per row) is the first of them for each row: a row lists the members
  bent then and those that came to rest since the row before (with bend
  0); a member a row does not list is at rest.

The log also holds the model, so that it can be played back without the
files it came from (the viewer opens it as it opens a model file):

- /model/json: the model file as text (a YAML model as JSON), with the
  attribute filename, the name of the model file
- /model/files/\<k\>: a copy of each file the model read
  (Context::get_files_read), such as STEP and mesh files, their textures and
  elevation maps, as bytes, with the attributes path, its path relative to
  the directory of the model file (which may start with ..), original,
  its absolute path when it was read, and names, the names by which the
  model found it (Context::FindFile), one per line; a file found only
  through another, such as the .mtl of an .obj, has none

The datasets grow as the simulation runs, and the file is flushed after
each row so it can be read while the simulation runs.

Checkpoints: with checkpoint set to true, the logger also saves the whole
state of the simulation, from which a simulation interrupted midway can be
restarted (shift-cli --restart) and continue exactly as it would have:

- /checkpoints/\<k\>, k = 0, 1, ...: the state at the first accepted
  integration step at or past each multiple of 1 / checkpoint_rate seconds
  (1 by default), with the attributes time, that of the step, row, the
  number of rows of the log at the checkpoint (the rows up to and including
  that time), and complete, written last, so that a checkpoint interrupted
  while it was written is not used. Its groups hold the state of the
  context, the Jacobian, the integrators, the solvers and each joint, body,
  force module, controller, sensor and terrain that has one, by fully
  qualified name (see Base::Checkpoint and checkpoint::Archive), each value
  a named dataset of a portable type, each object's group with the
  versions of what it saves (checkpoint::Archive::Version). /checkpoints
  carries the attributes format_version (checkpoint::kFormatVersion),
  shift_version and git_commit.

The checkpoints are only in the HDF5 log; readers of the log that do not
know them ignore the group. A restart continues the log of the checkpoint:
the logger keeps the rows of the log up to the time of the checkpoint and
the checkpoints up to it, removes the rest and appends to it, so that the
log of a restarted simulation is that of the uninterrupted one. When the
logger's file is the file restarted from, the log is continued in place;
otherwise the file restarted from is copied to the logger's file, and the
copy is continued. The log must record the same outputs.
*/
class HDF5 : public Base {

public:
  HDF5(std::string name)
    : Base(name) {
    DeclareParameters();
  }
  HDF5()
    : Base("") {
    DeclareParameters();
  }
  virtual ~HDF5() override {}

  static bool is_registered() {
    return registered_;
  }

  const std::string& get_description() {
    return description_;
  }

  virtual void Initialize() override;
  virtual void WriteHeader() override;
  virtual void WriteStates(const double t,
                           const std::vector<double>& q) override;
  /*! \brief save a checkpoint at the first accepted step at or past each
   * multiple of 1 / checkpoint_rate_, if checkpoint_ is set */
  virtual void CheckpointStep(const double t) override;

private:
  static std::unique_ptr<HDF5> Create();
  static bool registered_;
  
  virtual void DeclareParameters() override;
  const std::string description_ = "";
  std::string logfile_ = "simulation.h5";
  bool timestamp_logfile_ = false;
  bool checkpoint_ = false;     //!< save checkpoints
  double checkpoint_rate_ = 1.0; //!< checkpoints per second
  /*! \brief the multiple of 1 / checkpoint_rate_ of the next checkpoint,
   * and the index of its group */
  uint64_t next_checkpoint_ = 1;
  uint64_t checkpoint_count_ = 0;

  /*! \brief on a restart (Context::is_restarting): continue the log of the
   * checkpoint, in place or in a copy, keeping its rows and checkpoints up
   * to the time of the checkpoint */
  void ContinueLog();

  /*! \brief a dataset that grows by a row at each output step: rows x
   * columns doubles, or rows doubles if columns is 0 */
  struct Series {
    H5::DataSet dataset;
    hsize_t columns = 0;
  };
  Series CreateSeries(const H5::Group& group, const std::string& name,
                      hsize_t columns);
  void Append(Series& series, const double* values);

  H5::H5File hdf5_file_;
  H5::Group state_meta_data_;
  H5::Group generalized_variables_group_;
  std::vector<H5::Group> generalized_variables_;

  std::vector<H5std_string> dataset_names_;

  hsize_t rows_ = 0; //!< output steps written
  Series time_;
  std::vector<Series> states_;  //!< q and dq, where the model has them
  std::vector<size_t> state_offsets_, state_counts_;
  std::vector<Series> outputs_; //!< one per channel

  /*! \brief the changes of the levels of a deformable terrain */
  struct TerrainLog {
    const shift::core::terrain::Scm* scm = nullptr;
    H5::DataSet index;     //!< int32
    H5::DataSet level;     //!< float32
    H5::DataSet row_start; //!< int64
    hsize_t length = 0;    //!< changes written
    std::vector<int32_t> indices;
    std::vector<float> levels;
  };
  /*! \brief /terrain/\<name\> for each deformable terrain, on the first
   * row */
  void CreateTerrainLogs();
  /*! \brief /model: the model and the files it read */
  void WriteModel();
  void AppendTerrainLogs();
  std::vector<TerrainLog> terrain_logs_;

  /*! \brief the particles of a DEM */
  struct DemLog {
    shift::core::force_module::Dem* dem = nullptr;
    hsize_t particles = 0;
    H5::DataSet position;         //!< float64, rows x particles x 3
    H5::DataSet orientation;      //!< float32, rows x particles x 4
    H5::DataSet velocity;         //!< float32, rows x particles x 3
    H5::DataSet angular_velocity; //!< float32, rows x particles x 3
    shift::core::dem::State state;
    std::vector<double> positions;
    std::vector<float> values;
  };
  /*! \brief /dem/\<assembly\>__\<name\> for each DEM, on the first row */
  void CreateDemLogs();
  void AppendDemLogs();
  std::vector<DemLog> dem_logs_;

  /*! \brief the tread nodes of a ring tire */
  struct RingLog {
    shift::core::force_module::tire::Base* tire = nullptr;
    hsize_t nodes = 0;
    H5::DataSet displacement; //!< float32, rows x nodes x 3
    std::vector<float> values;
  };
  /*! \brief /tire/\<assembly\>__\<name\> for each ring tire, on the first
   * row */
  void CreateRingLogs();
  void AppendRingLogs();
  std::vector<RingLog> ring_logs_;

  /*! \brief the particles of an SPH liquid */
  struct SphFluidLog {
    shift::core::force_module::SphFluid* fluid = nullptr;
    hsize_t particles = 0;
    H5::DataSet position; //!< float32, rows x particles x 3
    H5::Group node; //!< /sph_fluid/<assembly>__<name>
    bool has_body_markers = false; //!< body_marker_position made
    hsize_t body_markers = 0;
    H5::DataSet body_marker_position; //!< float32, rows x body_markers x 3
    std::vector<float> positions;
    std::vector<float> body_marker_positions;
    /*! the fixed markers that moved since the last row, such as those
     * under an SCM terrain: their index from the first fixed marker's id
     * (int32) and z (float32), all of them on the first row, the first
     * change of each row at row_start (int64); marker_xy (float32, markers
     * x 2) their x and y, which do not change */
    H5::DataSet marker_index;
    H5::DataSet marker_z;
    H5::DataSet marker_row_start;
    hsize_t marker_length = 0; //!< changes written
    uint32_t first_marker = 0;  //!< the id of the first fixed marker
    std::vector<float> marker_zs; //!< of the last row, by index
    std::vector<int32_t> marker_indices;
    std::vector<float> marker_changes;
    /*! the waves on its still water (SphFluid::get_still_waves), if any:
     * wave_elevation, float32, rows x cells x 1 */
    bool has_waves = false;
    hsize_t wave_cells = 0;
    H5::DataSet wave_elevation;
    std::vector<float> elevation;
  };
  /*! \brief /sph_fluid/\<assembly\>__\<name\> for each SPH liquid, on
   * the first row */
  void CreateSphFluidLogs();
  /*! \brief the changes of the cells of a wetness sensor */
  struct WetnessLog {
    const shift::core::sensor::Wetness* sensor = nullptr;
    H5::DataSet index;     //!< int32
    H5::DataSet soak;      //!< float32
    H5::DataSet wet_time;  //!< float32
    H5::DataSet row_start; //!< int64
    Series clock;          //!< rows x grids
    hsize_t length = 0;    //!< changes written
    std::vector<int32_t> indices;
    std::vector<float> soaks;
    std::vector<float> wet_times;
  };
  /*! \brief /wetness/\<assembly\>__\<name\> for each wetness sensor, on
   * the first row */
  void CreateWetnessLogs();
  void AppendWetnessLogs();
  std::vector<WetnessLog> wetness_logs_;

  /*! \brief the bends of the members of a vegetation module */
  struct VegetationLog {
    shift::core::force_module::Vegetation* vegetation = nullptr;
    H5::DataSet index;      //!< int32
    H5::DataSet bend_side;  //!< float32
    H5::DataSet bend_other; //!< float32
    H5::DataSet row_start;  //!< int64
    hsize_t length = 0;     //!< entries written
    std::vector<int32_t> indices;
    std::vector<float> bends;
    std::vector<float> sides;
    std::vector<float> others;
  };
  /*! \brief /vegetation/\<assembly\>__\<name\> for each vegetation module,
   * on the first row */
  void CreateVegetationLogs();
  void AppendVegetationLogs();
  std::vector<VegetationLog> vegetation_logs_;

  /*! \brief whether a particle of kind (sph::State::kind) is a marker on
   * a body */
  static bool IsBodyMarker(uint32_t kind);
  /*! \brief a row of each SPH liquid at time t */
  void AppendSphFluidLogs(double t);
  std::vector<SphFluidLog> sph_fluid_logs_;
};

} // namespace logger
} // namespace core
} // namespace shift

#endif
