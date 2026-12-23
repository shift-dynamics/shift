/* Checkpoints of the HDF5 logger and restarts from them (logger::HDF5,
Context::set_restart): a model simulated to the end of a short time span
with checkpoints, then restarted from a checkpoint midway and simulated to
the end again, gives the same log, bit for bit: the same rows, and the same
checkpoints after the restart, which hold the whole state of the simulation
(the integrator's, the solver's partition, the histories of the force
modules, controllers, sensors and terrains). */

#include <gtest/gtest.h>

#include <H5Cpp.h>

#include <cmath>
#include <cstring>
#include <filesystem>
#include <functional>
#include <map>
#include <string>
#include <vector>

#include <json/json.h>

#include "shift/config.h"
#include "shift/core/context.h"
#include "shift/core/exception.h"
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
