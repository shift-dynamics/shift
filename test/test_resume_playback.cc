/* Resuming an interrupted run in the viewer (shift::gui::Simulation): an
HDF5 log of a run stopped midway, with checkpoints, is loaded from the log
alone, its model being the one the log holds; it plays back, and Resume
continues it from its last checkpoint, appending to the log in place, so
that the log ends as that of the run never interrupted, bit for bit. A log
that is read-only, or open in another program, is not continued. */

#include <gtest/gtest.h>

#include <H5Cpp.h>

#include <sys/stat.h>

#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <string>
#include <thread>
#include <vector>

#include <json/json.h>

#include "shift/config.h"
#include "shift/core/context.h"
#include "shift/core/exception.h"
#include "shift/core/parameter/include.h"
#include "shift/gui/simulation.h"

namespace shift {
namespace test {

class ResumePlayback {
public:
  struct Interrupted {};

  /*! \brief the double pendulum to time_span 2.5 s, with checkpoints at 2
   * per second, logged to logfile; interrupted after stop seconds if stop is
   * given, as if the computer had been switched off */
  static void Simulate(const std::string& logfile, double stop) {
    const std::string path =
      (std::filesystem::path(SHIFT_EXAMPLES_DIR) /
       "pendulum/double_pendulum.json")
        .string();
    shift::core::parameter::Origins origins;
    Json::Value model =
      shift::core::parameter::Include::ReadFile(path, nullptr, &origins);
    Json::Value& parameters = model["model_parameters"];
    parameters["integrators"][0]["time_span"] = 2.5;
    Json::Value logger;
    logger["type"] = "hdf5";
    logger["logfile"] = logfile;
    logger["checkpoint"] = true;
    logger["checkpoint_rate"] = 2.0;
    parameters["loggers"] = Json::Value(Json::arrayValue);
    parameters["loggers"].append(logger);
    shift::core::Context context;
    context.LoadJSON(model, path, &origins);
    if(!std::isnan(stop)) {
      context.set_state_observer(
        [stop](double time, const std::vector<double>&) {
          if(time > stop) {
            throw Interrupted();
          }
        });
    }
    try {
      context.Simulate();
    } catch(const Interrupted&) {
    }
  }

  /*! \brief the values of a dataset of the log, as bytes */
  static std::vector<char> Bytes(const std::string& filename,
                                 const std::string& path) {
    H5::H5File file(filename, H5F_ACC_RDONLY);
    H5::DataSet dataset = file.openDataSet(path);
    H5::DataType type = dataset.getDataType();
    std::vector<char> bytes(
      size_t(dataset.getSpace().getSimpleExtentNpoints()) * type.getSize());
    if(!bytes.empty()) {
      dataset.read(bytes.data(), type);
    }
    return bytes;
  }

  /*! \brief the times of the checkpoints of the log */
  static std::vector<double> CheckpointTimes(const std::string& filename) {
    H5::H5File file(filename, H5F_ACC_RDONLY);
    H5::Group checkpoints = file.openGroup("/checkpoints");
    std::vector<double> times(checkpoints.getNumObjs());
    for(hsize_t k = 0; k < checkpoints.getNumObjs(); k++) {
      checkpoints.openGroup(std::to_string(k))
        .openAttribute("time")
        .read(H5::PredType::NATIVE_DOUBLE, &times[k]);
    }
    return times;
  }

  static void WaitFor(shift::gui::Simulation& simulation) {
    while(simulation.is_computing()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  }
};

} // namespace test
} // namespace shift

TEST(ResumePlayback, ContinuesAnInterruptedLogFromItsCheckpoint) {
  const std::string full = testing::TempDir() + "/resume_full.h5";
  const std::string partial = testing::TempDir() + "/resume_partial.h5";
  shift::test::ResumePlayback::Simulate(full, std::nan(""));
  shift::test::ResumePlayback::Simulate(partial, 1.3);

  shift::gui::Simulation simulation;
  ASSERT_NO_THROW(simulation.Load(partial));
  /* the rows up to the interruption play back; the run is unfinished, and
  continues from its checkpoint before them */
  const double logged = simulation.get_computed_time();
  EXPECT_GT(logged, 1.3);
  EXPECT_LT(logged, 1.4);
  EXPECT_TRUE(simulation.is_resumable());
  const double checkpoint = simulation.get_resume_time();
  EXPECT_GE(checkpoint, 1.0);
  EXPECT_LT(checkpoint, logged);
  EXPECT_EQ(simulation.ResumeRefusal(), "");
  simulation.ShowTime(0.7);
  simulation.ShowTime(logged);
  const std::vector<char> rows =
    shift::test::ResumePlayback::Bytes(partial, "/time");

  /* refused, the log left as it is, while it is read-only or another
  program has it open */
  std::string error;
  ASSERT_EQ(::chmod(partial.c_str(), 0444), 0);
  EXPECT_NE(simulation.ResumeRefusal().find("read-only"), std::string::npos);
  EXPECT_FALSE(simulation.Resume(error));
  EXPECT_NE(error.find("read-only"), std::string::npos) << error;
  ASSERT_EQ(::chmod(partial.c_str(), 0644), 0);
  {
    H5::H5File writer(partial, H5F_ACC_RDWR);
    EXPECT_NE(simulation.ResumeRefusal().find("another program"),
              std::string::npos)
      << simulation.ResumeRefusal();
    EXPECT_FALSE(simulation.Resume(error));
  }
  EXPECT_TRUE(shift::test::ResumePlayback::Bytes(partial, "/time") == rows);
  EXPECT_TRUE(simulation.is_resumable());

  /* continued in place to the end of the time span */
  ASSERT_TRUE(simulation.Resume(error)) << error;
  shift::test::ResumePlayback::WaitFor(simulation);
  EXPECT_EQ(simulation.get_error(), "");
  EXPECT_GE(simulation.get_computed_time(), 2.5 - 1e-9);
  EXPECT_FALSE(simulation.is_resumable());
  for(const std::string path : {"/time", "/states/q", "/states/dq"}) {
    EXPECT_TRUE(shift::test::ResumePlayback::Bytes(full, path) ==
                shift::test::ResumePlayback::Bytes(partial, path))
      << path << " differs from the uninterrupted run";
  }
  EXPECT_EQ(shift::test::ResumePlayback::CheckpointTimes(full),
            shift::test::ResumePlayback::CheckpointTimes(partial));
  /* the knot points shown are the rows of the log */
  std::vector<double> times(
    shift::test::ResumePlayback::Bytes(full, "/time").size() /
    sizeof(double));
  std::memcpy(times.data(),
              shift::test::ResumePlayback::Bytes(full, "/time").data(),
              times.size() * sizeof(double));
  EXPECT_EQ(simulation.get_computed_time(), times.back());
  if(!testing::Test::HasFailure()) {
    std::filesystem::remove(full);
    std::filesystem::remove(partial);
  }
}
