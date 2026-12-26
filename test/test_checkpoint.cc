/* Checkpoints of the HDF5 logger and restarts from them (logger::HDF5,
Context::set_restart): a model simulated to the end of a short time span
with checkpoints, then restarted from a checkpoint midway and simulated to
the end again, gives the same log, bit for bit: the same rows, and the same
checkpoints after the restart, which hold the whole state of the simulation
(the integrator's, the solver's partition, the histories of the force
modules, controllers, sensors and terrains). */

#include <gtest/gtest.h>

#include <H5Cpp.h>
#include <tiffio.h>

#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include <json/json.h>

#include "shift/config.h"
#include "shift/core/checkpoint.h"
#include "shift/core/context.h"
#include "shift/core/exception.h"
#include "shift/core/gpu/device.h"
#include "shift/core/parameter/include.h"

namespace shift {
namespace test {

class Checkpoints {
public:
  /*! \brief the bytes of every dataset of the log, by path, and the times of
   * its checkpoints; the model it holds is left out */
  struct Log {
    std::map<std::string, std::vector<char>> datasets;
    std::map<std::string, double> checkpoint_times;
    std::map<std::string, uint64_t> checkpoint_rows;
    std::vector<double> times;
  };

  static void Read(const H5::Group& group, const std::string& path,
                   Log& log) {
    for(hsize_t k = 0; k < group.getNumObjs(); k++) {
      const std::string name = group.getObjnameByIdx(k);
      const std::string child = path + "/" + name;
      if(child == "/model") {
        continue;
      }
      if(group.getObjTypeByIdx(k) == H5G_GROUP) {
        H5::Group sub = group.openGroup(name);
        if(path == "/checkpoints") {
          double t = 0.0;
          sub.openAttribute("time").read(H5::PredType::NATIVE_DOUBLE, &t);
          log.checkpoint_times[name] = t;
          uint64_t row = 0;
          sub.openAttribute("row").read(H5::PredType::NATIVE_UINT64, &row);
          log.checkpoint_rows[name] = row;
        }
        Read(sub, child, log);
      } else if(group.getObjTypeByIdx(k) == H5G_DATASET) {
        H5::DataSet dataset = group.openDataSet(name);
        H5::DataType type = dataset.getDataType();
        if(type.getClass() == H5T_STRING) {
          /* a string, by its characters */
          std::string text;
          dataset.read(text, dataset.getStrType());
          log.datasets[child] = std::vector<char>(text.begin(), text.end());
          continue;
        }
        const size_t size =
          size_t(dataset.getSpace().getSimpleExtentNpoints()) * type.getSize();
        std::vector<char> bytes(size);
        if(size > 0) {
          dataset.read(bytes.data(), type);
        }
        log.datasets[child] = std::move(bytes);
      }
    }
  }

  /*! \brief the datasets of group (and its groups) that are not of a
   * portable, self-describing type: opaque, bit field, reference or
   * variable-length data, the bytes of a struct (an element_size
   * attribute), or arrays of bytes */
  static void FindOpaque(const H5::Group& group, const std::string& path,
                         std::vector<std::string>& found) {
    for(hsize_t k = 0; k < group.getNumObjs(); k++) {
      const std::string name = group.getObjnameByIdx(k);
      const std::string child = path + "/" + name;
      if(group.getObjTypeByIdx(k) == H5G_GROUP) {
        FindOpaque(group.openGroup(name), child, found);
        continue;
      }
      H5::DataSet dataset = group.openDataSet(name);
      H5::DataType type = dataset.getDataType();
      const H5T_class_t kind = type.getClass();
      const bool string = kind == H5T_STRING;
      if(kind == H5T_OPAQUE || kind == H5T_BITFIELD ||
         kind == H5T_REFERENCE || kind == H5T_VLEN ||
         dataset.attrExists("element_size") ||
         (!string && kind == H5T_INTEGER && type.getSize() == 1 &&
          dataset.getSpace().getSimpleExtentNpoints() > 1)) {
        found.push_back(child);
      }
    }
  }

  /*! \brief expect the checkpoints of the log to hold only portable
   * types, and to state their format */
  static void ExpectPortable(const std::string& filename) {
    H5::H5File file(filename, H5F_ACC_RDONLY);
    ASSERT_TRUE(file.nameExists("/checkpoints")) << filename;
    H5::Group checkpoints = file.openGroup("/checkpoints");
    ASSERT_TRUE(checkpoints.attrExists("format_version"));
    int32_t format = 0;
    checkpoints.openAttribute("format_version")
      .read(H5::PredType::NATIVE_INT32, &format);
    EXPECT_EQ(format, shift::core::checkpoint::kFormatVersion);
    EXPECT_TRUE(checkpoints.attrExists("shift_version"));
    EXPECT_TRUE(checkpoints.attrExists("git_commit"));
    std::vector<std::string> found;
    FindOpaque(checkpoints, "/checkpoints", found);
    for(const auto& path : found) {
      ADD_FAILURE() << filename << ": " << path
                    << " is not of a portable type";
    }
  }

  static Log Read(const std::string& filename) {
    H5::H5File file(filename, H5F_ACC_RDONLY);
    Log log;
    Read(file.openGroup("/"), "", log);
    H5::DataSet time = file.openDataSet("/time");
    log.times.resize(time.getSpace().getSimpleExtentNpoints());
    time.read(log.times.data(), H5::PredType::NATIVE_DOUBLE);
    return log;
  }

  /*! \brief the model of an example, with an integrator time span of
   * time_span and one HDF5 logger, to logfile, that takes checkpoints at
   * rate, changed by edit if given */
  static Json::Value Model(const std::string& example, double time_span,
                           double rate, const std::string& logfile,
                           shift::core::parameter::Origins& origins,
                           const std::function<void(Json::Value&)>& edit) {
    const std::string path =
      (std::filesystem::path(SHIFT_EXAMPLES_DIR) / example).string();
    Json::Value model =
      shift::core::parameter::Include::ReadFile(path, nullptr, &origins);
    Json::Value& parameters = model["model_parameters"];
    parameters["integrators"][0]["time_span"] = time_span;
    Json::Value logger;
    logger["type"] = "hdf5";
    logger["logfile"] = logfile;
    logger["checkpoint"] = true;
    logger["checkpoint_rate"] = rate;
    parameters["loggers"] = Json::Value(Json::arrayValue);
    parameters["loggers"].append(logger);
    if(edit) {
      edit(model);
    }
    return model;
  }

  static std::string Path(const std::string& name) {
    return testing::TempDir() + "/checkpoint_" + name + ".h5";
  }

  /*! \brief simulate the example to time_span with checkpoints at rate,
   * restart it from the latest checkpoint at or before restart_time, and
   * expect the two logs to be the same; in_place restarts from the log of
   * the logger's own file, otherwise from a copy */
  static void ExpectSameRestart(
    const std::string& name, const std::string& example, double time_span,
    double rate, double restart_time, bool in_place = false,
    const std::function<void(Json::Value&)>& edit = nullptr) {
    const std::string path =
      (std::filesystem::path(SHIFT_EXAMPLES_DIR) / example).string();
    const std::string full = Path(name + "_full");
    const std::string restarted = Path(name + "_restarted");
    try {
      {
        shift::core::parameter::Origins origins;
        Json::Value model = Model(example, time_span, rate, full, origins,
                                  edit);
        shift::core::Context context;
        context.LoadJSON(model, path, &origins);
        context.Simulate();
      }
      if(in_place) {
        std::filesystem::copy_file(
          full, restarted, std::filesystem::copy_options::overwrite_existing);
      }
      {
        shift::core::parameter::Origins origins;
        Json::Value model =
          Model(example, time_span, rate, restarted, origins, edit);
        shift::core::Context context;
        context.set_restart(in_place ? restarted : full, restart_time);
        ASSERT_GT(context.get_restart_time(), 0.0);
        ASSERT_LT(context.get_restart_time(), time_span);
        context.LoadJSON(model, path, &origins);
        context.Simulate();
      }
    } catch(const shift::core::Exception& e) {
      FAIL() << example << ": " << e.what() << "\n" << e.backtrace();
    }
    ExpectPortable(full);
    const Log a = Read(full);
    const Log b = Read(restarted);
    EXPECT_EQ(a.checkpoint_times, b.checkpoint_times);
    EXPECT_EQ(a.checkpoint_rows, b.checkpoint_rows);
    EXPECT_GE(a.checkpoint_times.size(), 2u);
    for(const auto& [dataset, bytes] : a.datasets) {
      auto found = b.datasets.find(dataset);
      if(found == b.datasets.end()) {
        ADD_FAILURE() << example << ": the restart has no " << dataset;
        continue;
      }
      EXPECT_TRUE(bytes == found->second)
        << example << ": " << dataset << " differs after the restart";
    }
    for(const auto& [dataset, bytes] : b.datasets) {
      EXPECT_TRUE(a.datasets.count(dataset))
        << example << ": the restart adds " << dataset;
    }
    if(!testing::Test::HasFailure()) {
      std::filesystem::remove(full);
      std::filesystem::remove(restarted);
    }
  }

  /*! \brief the integrator of the model set to type, with step for the
   * fixed or largest step size of the implicit ones */
  static std::function<void(Json::Value&)> Integrator(const std::string& type,
                                                      double step) {
    return [type, step](Json::Value& model) {
      Json::Value& integrator =
        model["model_parameters"]["integrators"][0];
      Json::Value replaced;
      replaced["type"] = type;
      replaced["time_span"] = integrator["time_span"];
      replaced["time_step"] = integrator["time_step"];
      if(type == "rk4") {
        replaced["step_size"] = step;
      } else if(type != "ode113") {
        replaced["hmax"] = step;
      }
      integrator = replaced;
    };
  }
};

} // namespace test
} // namespace shift

/* ODE113's Adams history (differences of the past derivatives, step size,
order) continues: the double pendulum, restarted from the checkpoint at
about 1 s of 2.5 s, continued in a copy of the log */
TEST(Checkpoint, PendulumOde113) {
  shift::test::Checkpoints::ExpectSameRestart(
    "pendulum_ode113", "pendulum/double_pendulum.json", 2.5, 2.0, 1.2);
}

/* the same, the log continued in place */
TEST(Checkpoint, PendulumOde113InPlace) {
  shift::test::Checkpoints::ExpectSameRestart(
    "pendulum_in_place", "pendulum/double_pendulum.json", 2.5, 2.0, 1.2,
    true);
}

/* RK4's steps continue, and its checkpoints, at steps that land on output
times, follow the output */
TEST(Checkpoint, PendulumRk4) {
  shift::test::Checkpoints::ExpectSameRestart(
    "pendulum_rk4", "pendulum/double_pendulum.json", 1.0, 4.0, 0.6, false,
    shift::test::Checkpoints::Integrator("rk4", 0.001));
}

/* the HHT integrator's accelerations, pseudo-accelerations and iteration
matrix, which its next steps use again */
TEST(Checkpoint, PendulumHht) {
  shift::test::Checkpoints::ExpectSameRestart(
    "pendulum_hht", "pendulum/double_pendulum.json", 1.0, 4.0, 0.6, false,
    shift::test::Checkpoints::Integrator("hht", 0.01));
}

/* a checkpoint is taken at the first accepted step at or past each multiple
of 1 / checkpoint_rate, at the time of that step: ODE113 logs at the first
accepted step at or past each multiple of time_step, so with time_step =
1 / checkpoint_rate the checkpoints are at times of the log, the first ones
at or past their multiples, and record the rows of the log up to them */
TEST(Checkpoint, TimeIsThatOfAnAcceptedStep) {
  const std::string example = "pendulum/double_pendulum.json";
  const std::string path =
    (std::filesystem::path(SHIFT_EXAMPLES_DIR) / example).string();
  const std::string log = shift::test::Checkpoints::Path("accepted_step");
  const double rate = 4.0;
  {
    shift::core::parameter::Origins origins;
    Json::Value model = shift::test::Checkpoints::Model(
      example, 2.0, rate, log, origins, [&](Json::Value& model) {
        model["model_parameters"]["integrators"][0]["time_step"] = 1.0 / rate;
      });
    shift::core::Context context;
    context.LoadJSON(model, path, &origins);
    context.Simulate();
  }
  const auto read = shift::test::Checkpoints::Read(log);
  ASSERT_EQ(read.checkpoint_times.size(), 8u);
  for(const auto& [name, t] : read.checkpoint_times) {
    const uint64_t k = std::stoull(name);
    const double multiple = double(k + 1) / rate;
    const uint64_t row = read.checkpoint_rows.at(name);
    ASSERT_GE(row, 1u);
    ASSERT_LE(row, read.times.size());
    /* the last row of the log at the checkpoint is the step's */
    EXPECT_EQ(read.times[row - 1], t) << "checkpoint " << name;
    EXPECT_GE(t, multiple) << "checkpoint " << name;
    /* the output before it, a step before it, was short of the multiple */
    ASSERT_GE(row, 2u);
    EXPECT_LT(read.times[row - 2], multiple) << "checkpoint " << name;
  }
  std::filesystem::remove(log);
}

/* a restart from a log without checkpoints, or from before the first, is
refused */
TEST(Checkpoint, RestartNeedsACheckpoint) {
  const std::string log = shift::test::Checkpoints::Path("refused");
  {
    const std::string example = "pendulum/double_pendulum.json";
    const std::string path =
      (std::filesystem::path(SHIFT_EXAMPLES_DIR) / example).string();
    shift::core::parameter::Origins origins;
    Json::Value model = shift::test::Checkpoints::Model(
      example, 0.5, 4.0, log, origins, [](Json::Value& model) {
        model["model_parameters"]["loggers"][0]["checkpoint"] = false;
      });
    shift::core::Context context;
    context.LoadJSON(model, path, &origins);
    context.Simulate();
  }
  shift::core::Context context;
  EXPECT_THROW(context.set_restart(log, std::nan("")),
               shift::core::Exception);
  std::filesystem::remove(log);
}

/* contact with friction that sticks and slips: the contact pairs, their
simplices and normals, and the contact module's tangential history */
TEST(Checkpoint, StickSlipContact) {
  shift::test::Checkpoints::ExpectSameRestart(
    "stick_slip", "collision/stick_slip.json", 0.5, 8.0, 0.3);
}

/* closed loops: the partition of the Jacobian and the operations recorded
for it, chosen again when a refactor check fails. The Bricard mechanism
fails the infinity norm check at about 1.63 s, 2.44 s and 2.97 s: the restart
at about 2 s starts from a partition chosen during the run and chooses two
more */
TEST(Checkpoint, BricardLoops) {
  shift::test::Checkpoints::ExpectSameRestart(
    "bricard", "bricard/bricard.json", 3.0, 1.0, 2.2);
}

/* hydraulic cylinders driven by schedules, in closed loops */
TEST(Checkpoint, Excavator) {
  shift::test::Checkpoints::ExpectSameRestart(
    "excavator", "excavator/excavator_simple.json", 0.4, 8.0, 0.25);
}

/* a vehicle on Fiala tires, steered and driven by PID controllers that
read sensors */
TEST(Checkpoint, VehicleFialaPid) {
  shift::test::Checkpoints::ExpectSameRestart(
    "vehicle", "vehicle/vehicle_control.json", 0.4, 8.0, 0.25);
}

/* PAC2002 and Iowa tires */
TEST(Checkpoint, TirePac2002) {
  shift::test::Checkpoints::ExpectSameRestart(
    "pac2002", "vehicle/tire_pac2002.json", 0.4, 8.0, 0.25);
}

TEST(Checkpoint, TireIowa) {
  shift::test::Checkpoints::ExpectSameRestart(
    "iowa", "vehicle/tire_iowa.json", 0.4, 8.0, 0.25);
}

/* the engine, clutches, gearbox and brakes of a powertrain */
TEST(Checkpoint, Powertrain) {
  shift::test::Checkpoints::ExpectSameRestart(
    "powertrain", "force_modules/powertrain.json", 0.4, 8.0, 0.25);
}

/* a tracked frame on a deformable SCM terrain: the sinkage, plastic
history, shear of the nodes and the changes the log records */
TEST(Checkpoint, TrackOnScm) {
  shift::test::Checkpoints::ExpectSameRestart(
    "track_scm", "terramechanics/track_frame_scm.json", 0.06, 50.0, 0.035);
}

/* particles of a DEM on the CPU, with a plate resting on them: the
particles, their contact histories and the coupling with the body */
TEST(Checkpoint, DemCpu) {
  shift::test::Checkpoints::ExpectSameRestart(
    "dem", "dem/plate_on_particles.json", 0.1, 40.0, 0.06);
}

/* the SPH soil of a region of an SCM terrain, on the CPU */
TEST(Checkpoint, SphSoilCpu) {
  shift::test::Checkpoints::ExpectSameRestart(
    "sph_soil", "terramechanics/sph_blade.json", 0.004, 1000.0, 0.0025, false,
    [](Json::Value& model) {
      model["terrain"][0]["regions"][0]["device"] = "cpu";
    });
}

/* the water of a tank shaken along x, on the CPU at a coarse spacing:
the particles, the markers of the tank on its path, and the loads on it */
TEST(Checkpoint, SphFluidTankCpu) {
  shift::test::Checkpoints::ExpectSameRestart(
    "sph_tank_cpu", "fluid/tank_slosh.json", 0.05, 50.0, 0.03, false,
    [](Json::Value& model) {
      Json::Value& water = model["assemblies"][0]["force_modules"][0];
      water["device"] = "cpu";
      water["spacing"] = 0.01;
    });
}

/* the same on the GPU, at the example's spacing */
TEST(Checkpoint, SphFluidTankGpu) {
  if(!shift::core::gpu::Device::is_built()) {
    GTEST_SKIP() << "built without the GPU";
  }
  shift::test::Checkpoints::ExpectSameRestart(
    "sph_tank_gpu", "fluid/tank_slosh.json", 0.05, 50.0, 0.03);
}

/* a wheel, its height held, rolling at 1 m/s through an SCM bed under
0.3 m of water in a box with walls, the markers under the soil following
its surface with a tracking time, so that some columns are on their way at
the checkpoint, and a cube on the wheel's hanger, half in the water, that a
wetness sensor reads; the model is written to directory, with the cube's
mesh */
static std::string SphFluidOnScmModel(const std::string& directory,
                                      const std::string& device,
                                      double hmax = 0.002) {
  std::filesystem::create_directories(directory);
  {
    std::ofstream mesh(directory + "/cube.obj");
    mesh << "o cube\n"
            "v 0.04 -0.04 -0.04\nv 0.04 -0.04 0.04\nv -0.04 -0.04 0.04\n"
            "v -0.04 -0.04 -0.04\nv 0.04 0.04 -0.04\nv 0.04 0.04 0.04\n"
            "v -0.04 0.04 0.04\nv -0.04 0.04 -0.04\n"
            "f 1 2 3 4\nf 5 8 7 6\nf 1 5 6 2\nf 2 6 7 3\nf 3 7 8 4\n"
            "f 5 1 4 8\n";
  }
  const std::string inertia =
    R"("Ixx": 1, "Iyy": 1, "Izz": 1, "Ixy": 0, "Iyz": 0, "Izx": 0)";
  std::ostringstream m;
  m << R"({
  "model_parameters": {
    "version": "0.2",
    "units": {"angle": "radians", "length": "meters",
              "mass": "kilograms", "time": "seconds"},
    "gravity": [0.0, 0.0, 9.81],
    "solvers": [{"type": "rnca"}],
    "integrators": [{"type": "ode113", "time_span": 0.1, "time_step": 0.005,
                     "hmax": )" << hmax << R"(}]
  },
  "terrain": [{"type": "scm", "name": "soil", "x": [0, 1.6],
               "y": [-0.3, 0.3], "spacing": 0.02, "damping": 0.1,
               "soil": {"name": "clayey_soil_wet"},
               "bulldozing": {"enable": true}}],
  "assemblies": [{"name": "a",
    "bodies": [
      {"name": "carriage", "center_of_mass": [0, 0, 0],
       "inertia": {"mass": 100.0, )"
    << inertia << R"(}},
      {"name": "hanger", "center_of_mass": [0, 0, 0],
       "geometry": [{"name": "cube", "type": "mesh",
                     "filename": ["cube.obj"],
                     "pose": {"T": [0.3, 0, 0.25]}}],
       "inertia": {"mass": 50.0, )"
    << inertia << R"(}},
      {"name": "wheel", "center_of_mass": [0, 0, 0],
       "inertia": {"mass": 10.0, "Ixx": 0.2, "Iyy": 0.3, "Izz": 0.2,
                   "Ixy": 0, "Iyz": 0, "Izx": 0},
       "collision_geometry": [{"name": "tire", "type": "cylinder",
         "radius": 0.25, "half_length": 0.1, "contact": false,
         "pose": {"R": [[1, 0, 0], [0, 0, 1], [0, -1, 0]]}}]}],
    "joints": [
      {"name": "slide", "type": "prismatic",
       "parent": [["fixed"], "origin"], "child": [["carriage"], "origin"],
       "axis": [1, 0, 0], "initial_displacement": 0.35,
       "initial_velocity": 1.0},
      {"name": "sink", "type": "prismatic",
       "parent": [["carriage"], "origin"], "child": [["hanger"], "origin"],
       "axis": [0, 0, 1], "initial_displacement": -0.25,
       "initial_velocity": 0.0},
      {"name": "spin", "type": "revolute",
       "parent": [["hanger"], "origin"], "child": [["wheel"], "origin"],
       "axis": [0, 1, 0], "initial_velocity": -4.0}],
    "sensors": [
      {"type": "joint", "name": "carriage_speed", "joint": "slide",
       "quantity": "velocity"},
      {"type": "joint", "name": "wheel_speed", "joint": "spin",
       "quantity": "velocity"},
      {"type": "joint", "name": "sinkage", "joint": "sink",
       "quantity": "position"},
      {"type": "wetness", "name": "wet", "liquid": "water",
       "bodies": ["hanger"], "cell_size": 0.02, "runoff_time": 0.02,
       "evaporation_time": 0.05}],
    "controllers": [
      {"type": "pid", "name": "carriage_drive", "kp": 20000.0, "ki": 0.0,
       "kd": 0.0, "target": 1.0, "sensor": "carriage_speed",
       "joint": "slide"},
      {"type": "pid", "name": "wheel_drive", "kp": 500.0, "ki": 0.0,
       "kd": 0.0, "target": -4.0, "sensor": "wheel_speed", "joint": "spin"},
      {"type": "pid", "name": "hold", "kp": 2.0e6, "ki": 0.0, "kd": 2.0e4,
       "target": -0.25, "sensor": "sinkage", "joint": "sink"}],
    "force_modules": [
      {"type": "soil_contact", "name": "soil", "bodies": ["wheel"]},
      {"type": "sph_fluid", "name": "water", "device": ")"
    << device << R"(",
       "spacing": 0.03, "sound_speed": 15,
       "materials": [{"name": "water", "density": 1000,
                      "viscosity": 0.001}],
       "fill": [{"material": "water", "min": [0, -0.3, -0.3],
                 "max": [1.6, 0.3, 0]}],
       "bodies": [{"body": "wheel", "geometry": ["tire"]}],
       "terrain": [{"terrain": "soil", "x": [0, 1.6], "y": [-0.3, 0.3],
                    "top": -1.0, "walls": true,
                    "soil_tracking_time": 0.01}]}]
  }]
})";
  const std::string path = directory + "/wheel_in_water.json";
  std::ofstream(path) << m.str();
  return path;
}

/* the liquid over the soil, on the CPU: the columns under the soil, the
pending moves, the markers on their way, the height grid of the sweep and
its levels at both ends of the step, the wetness of the cube and its log */
TEST(Checkpoint, SphFluidOnScmCpu) {
  const std::string path = SphFluidOnScmModel(
    testing::TempDir() + "/checkpoint_sph_scm_cpu", "cpu");
  shift::test::Checkpoints::ExpectSameRestart("sph_scm_cpu", path, 0.06,
                                              50.0, 0.035);
}

/* the same on the GPU: the table of the markers on their way on the
device, the stamp of the last move and the height grid's levels there */
TEST(Checkpoint, SphFluidOnScmGpu) {
  if(!shift::core::gpu::Device::is_built()) {
    GTEST_SKIP() << "built without the GPU";
  }
  const std::string path = SphFluidOnScmModel(
    testing::TempDir() + "/checkpoint_sph_scm_gpu", "gpu");
  shift::test::Checkpoints::ExpectSameRestart("sph_scm_gpu", path, 0.06,
                                              50.0, 0.035, true);
}

/* the same with the integrator's steps shorter than the liquid's substep, so
that a checkpoint falls between two of the liquid's steps: the liquid has
not reached the checkpoint's time, and the moves of the markers under the
soil that bodies changed since are pending */
TEST(Checkpoint, SphFluidOnScmBetweenSubstepsCpu) {
  const std::string path = SphFluidOnScmModel(
    testing::TempDir() + "/checkpoint_sph_scm_between_cpu", "cpu", 0.0004);
  shift::test::Checkpoints::ExpectSameRestart("sph_scm_between_cpu", path,
                                              0.06, 50.0, 0.035);
}

TEST(Checkpoint, SphFluidOnScmBetweenSubstepsGpu) {
  if(!shift::core::gpu::Device::is_built()) {
    GTEST_SKIP() << "built without the GPU";
  }
  const std::string path = SphFluidOnScmModel(
    testing::TempDir() + "/checkpoint_sph_scm_between_gpu", "gpu", 0.0004);
  shift::test::Checkpoints::ExpectSameRestart("sph_scm_between_gpu", path,
                                              0.06, 50.0, 0.035, true);
}

/* a box driven at 3 m/s through a stand of saplings (force_module::Vegetation)
on a flat terrain, in directory: at the checkpoint some saplings are bent
and swinging, some are settling */
static std::string VegetationModel(const std::string& directory) {
  std::filesystem::create_directories(directory);
  const std::string tiff = directory + "/flat.tiff";
  TIFF* file = TIFFOpen(tiff.c_str(), "w");
  const int size = 21;
  TIFFSetField(file, TIFFTAG_IMAGEWIDTH, size);
  TIFFSetField(file, TIFFTAG_IMAGELENGTH, size);
  TIFFSetField(file, TIFFTAG_SAMPLESPERPIXEL, 1);
  TIFFSetField(file, TIFFTAG_BITSPERSAMPLE, 32);
  TIFFSetField(file, TIFFTAG_SAMPLEFORMAT, SAMPLEFORMAT_IEEEFP);
  TIFFSetField(file, TIFFTAG_PHOTOMETRIC, PHOTOMETRIC_MINISBLACK);
  TIFFSetField(file, TIFFTAG_PLANARCONFIG, PLANARCONFIG_CONTIG);
  TIFFSetField(file, TIFFTAG_ROWSPERSTRIP, 1);
  std::vector<float> row(size, 0.0f);
  for(int r = 0; r < size; r++) {
    TIFFWriteScanline(file, row.data(), r, 0);
  }
  TIFFClose(file);
  const std::string path = directory + "/saplings.json";
  std::ofstream(path) << R"({"model_parameters": {"version": "0.2",
  "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
            "time": "seconds"},
  "gravity": [0, 0, 9.81], "solvers": [{"type": "rnca"}],
  "integrators": [{"type": "ode113", "time_span": 1.0, "time_step": 0.01,
                   "hmax": 0.002}]},
 "terrain": [{"type": "basic", "name": "ground", "filename": "flat.tiff",
   "x_scale": 1.0, "y_scale": 1.0, "z_scale": 1.0,
   "coordinate_type": "sae"}],
 "scenery": [{"name": "saplings", "terrain": "ground",
   "geometry": [{"type": "sphere"}], "density": 0.3, "spacing": 1.2,
   "seed": 5}],
 "assemblies": [{"name": "a",
  "bodies": [{"name": "cart", "center_of_mass": [0, 0, 0],
    "inertia": {"mass": 1000, "Ixx": 100, "Iyy": 100, "Izz": 100, "Ixy": 0,
                "Iyz": 0, "Izx": 0},
    "collision_geometry": [{"name": "box", "type": "box",
      "half_extents": [0.5, 1.5, 0.3], "contact": false,
      "pose": {"T": [0, 10, -1]}}]}],
  "joints": [{"name": "drive", "type": "prismatic",
    "parent": [["fixed"], "origin"], "child": [["cart"], "origin"],
    "axis": [1, 0, 0], "initial_displacement": 2.0,
    "initial_velocity": 3.0}],
  "force_modules": [{"type": "vegetation", "name": "plants",
    "bodies": [{"body": "cart", "geometry": ["box"]}],
    "plants": [{"scenery": "saplings",
      "variants": [{"members": [{"base": [0, 0, 0],
        "direction": [0, 0, -1], "length": 1.5, "radius": 0.3,
        "diameter": 0.02}]}]}]}]}]})";
  return path;
}

/* the active members of the vegetation, their bends and rates, and the
members settled since the last row of its log */
TEST(Checkpoint, Vegetation) {
  const std::string path =
    VegetationModel(testing::TempDir() + "/checkpoint_vegetation");
  shift::test::Checkpoints::ExpectSameRestart("vegetation", path, 1.0, 10.0,
                                              0.45);
}

/* a component whose checkpoint gained a value in its version 2: the speed,
and from version 2 the history, which a checkpoint of version 1 does not
hold; loading version 1 fills it with its default, none */
class VersionedComponent {
public:
  double speed = 0.0;
  std::vector<double> history;
  int version = 2; //!< of what it saves

  void Checkpoint(shift::core::checkpoint::Archive& archive) {
    const int loaded = archive.Version("test::VersionedComponent", version);
    archive.Value("speed", speed);
    if(loaded >= 2) {
      archive.Values("history", history);
    } else {
      history.clear(); // version 1: no history, the documented default
    }
  }
};

/* the file of a test of the archive, with one group, saved or loaded */
static void ArchiveFile(const std::string& filename, bool saving,
                        VersionedComponent& component) {
  H5::H5File file(filename, saving ? H5F_ACC_TRUNC : H5F_ACC_RDONLY);
  H5::Group group =
    saving ? file.createGroup("/component") : file.openGroup("/component");
  shift::core::checkpoint::Archive archive(group, saving);
  component.Checkpoint(archive);
  archive.Finish();
}

/* an object reads the older version of its checkpoint, the value it lacks
filled in; it refuses a newer version than it knows */
TEST(Checkpoint, ReadsAnOlderVersion) {
  const std::string file = shift::test::Checkpoints::Path("versions");
  VersionedComponent old;
  old.version = 1;
  old.speed = 3.5;
  old.history = {1.0, 2.0};
  ArchiveFile(file, true, old);
  VersionedComponent current;
  current.history = {9.0};
  ArchiveFile(file, false, current);
  EXPECT_EQ(current.speed, 3.5);
  EXPECT_TRUE(current.history.empty());

  VersionedComponent newer;
  newer.version = 3;
  ArchiveFile(file, true, newer);
  VersionedComponent reader;
  try {
    ArchiveFile(file, false, reader);
    ADD_FAILURE() << "a newer version was read";
  } catch(const shift::core::Exception& e) {
    const std::string message = e.what();
    EXPECT_NE(message.find("version 3 of test::VersionedComponent"),
              std::string::npos)
      << message;
    EXPECT_NE(message.find("newer"), std::string::npos) << message;
  }
  std::filesystem::remove(file);
}

/* the double pendulum with checkpoints to time_span 1 s, in filename */
static void SimulatePendulum(const std::string& filename) {
  const std::string example = "pendulum/double_pendulum.json";
  const std::string path =
    (std::filesystem::path(SHIFT_EXAMPLES_DIR) / example).string();
  shift::core::parameter::Origins origins;
  Json::Value model = shift::test::Checkpoints::Model(
    example, 1.0, 4.0, filename, origins, nullptr);
  shift::core::Context context;
  context.LoadJSON(model, path, &origins);
  context.Simulate();
}

/* restart the double pendulum from the log at 0.6 s, continuing into
restarted; the message of the exception, empty if there was none */
static std::string RestartPendulum(const std::string& log,
                                   const std::string& restarted) {
  const std::string example = "pendulum/double_pendulum.json";
  const std::string path =
    (std::filesystem::path(SHIFT_EXAMPLES_DIR) / example).string();
  try {
    shift::core::parameter::Origins origins;
    Json::Value model = shift::test::Checkpoints::Model(
      example, 1.0, 4.0, restarted, origins, nullptr);
    shift::core::Context context;
    context.set_restart(log, 0.6);
    context.LoadJSON(model, path, &origins);
    context.Simulate();
  } catch(const shift::core::Exception& e) {
    return e.what();
  } catch(const H5::Exception& e) {
    return "HDF5: " + e.getDetailMsg();
  }
  return "";
}

/* the integrator's group in each checkpoint of the log */
static std::vector<std::string> IntegratorGroups(H5::H5File& file) {
  std::vector<std::string> groups;
  H5::Group checkpoints = file.openGroup("/checkpoints");
  for(hsize_t k = 0; k < checkpoints.getNumObjs(); k++) {
    groups.push_back("/checkpoints/" + checkpoints.getObjnameByIdx(k) +
                     "/integrators/#0");
  }
  return groups;
}

/* a value missing from a checkpoint, or one it holds that the object does
not read, is an error that names the value and the versions */
TEST(Checkpoint, MissingOrExtraValueIsNamed) {
  const std::string log = shift::test::Checkpoints::Path("named_full");
  const std::string edited = shift::test::Checkpoints::Path("named_edited");
  const std::string restarted =
    shift::test::Checkpoints::Path("named_restarted");
  SimulatePendulum(log);
  std::filesystem::copy_file(log, edited,
                             std::filesystem::copy_options::overwrite_existing);
  {
    H5::H5File file(edited, H5F_ACC_RDWR);
    for(const auto& group : IntegratorGroups(file)) {
      file.openGroup(group).unlink("hold");
    }
  }
  std::string message = RestartPendulum(edited, restarted);
  EXPECT_NE(message.find("integrators/#0/hold is missing"), std::string::npos)
    << message;
  EXPECT_NE(message.find("integrator::ODE113 version 1 in the checkpoint, 1 "
                         "in this shift"),
            std::string::npos)
    << message;

  std::filesystem::copy_file(log, edited,
                             std::filesystem::copy_options::overwrite_existing);
  {
    H5::H5File file(edited, H5F_ACC_RDWR);
    for(const auto& group : IntegratorGroups(file)) {
      const double value = 1.0;
      H5::DataSpace scalar;
      file.openGroup(group)
        .createDataSet("unknown", H5::PredType::IEEE_F64LE, scalar)
        .write(&value, H5::PredType::NATIVE_DOUBLE);
    }
  }
  message = RestartPendulum(edited, restarted);
  EXPECT_NE(message.find("integrators/#0/unknown is in the checkpoint but "
                         "not read"),
            std::string::npos)
    << message;
  if(!testing::Test::HasFailure()) {
    std::filesystem::remove(log);
    std::filesystem::remove(edited);
    std::filesystem::remove(restarted);
  }
}

/* a migration, a fixture of a version 0 of ODE113's checkpoint that called
its step size step_size: refused until it is migrated, then restarted as the
uninterrupted run continues, bit for bit */
TEST(Checkpoint, MigrationUpgradesAnOlderLayout) {
  const std::string log = shift::test::Checkpoints::Path("migrated_full");
  const std::string old = shift::test::Checkpoints::Path("migrated_old");
  const std::string migrated = shift::test::Checkpoints::Path("migrated");
  const std::string restarted =
    shift::test::Checkpoints::Path("migrated_restarted");
  SimulatePendulum(log);
  std::filesystem::copy_file(log, old,
                             std::filesystem::copy_options::overwrite_existing);
  {
    H5::H5File file(old, H5F_ACC_RDWR);
    for(const auto& path : IntegratorGroups(file)) {
      H5::Group group = file.openGroup(path);
      group.move("h", "step_size");
      const int32_t version = 0;
      group.openAttribute("version:integrator::ODE113")
        .write(H5::PredType::NATIVE_INT32, &version);
    }
  }
  std::string message = RestartPendulum(old, restarted);
  EXPECT_NE(message.find("holds version 0 of integrator::ODE113"),
            std::string::npos)
    << message;

  shift::core::checkpoint::Migration::Register(
    "integrator::ODE113", 0, [](shift::core::checkpoint::Migration& m) {
      m.Rename("step_size", "h");
    });
  int applied = 0;
  try {
    applied = shift::core::checkpoint::Migration::Migrate(old, migrated);
  } catch(const shift::core::Exception& e) {
    ADD_FAILURE() << e.what();
  }
  shift::core::checkpoint::Migration::Unregister("integrator::ODE113");
  {
    H5::H5File file(log, H5F_ACC_RDONLY);
    EXPECT_EQ(size_t(applied), IntegratorGroups(file).size());
  }
  message = RestartPendulum(migrated, restarted);
  EXPECT_EQ(message, "");
  const auto a = shift::test::Checkpoints::Read(log);
  const auto b = shift::test::Checkpoints::Read(restarted);
  EXPECT_EQ(a.checkpoint_times, b.checkpoint_times);
  for(const auto& [dataset, bytes] : a.datasets) {
    auto found = b.datasets.find(dataset);
    ASSERT_NE(found, b.datasets.end()) << dataset;
    EXPECT_TRUE(bytes == found->second) << dataset << " differs";
  }
  if(!testing::Test::HasFailure()) {
    for(const auto& file : {log, old, migrated, restarted}) {
      std::filesystem::remove(file);
    }
  }
}
