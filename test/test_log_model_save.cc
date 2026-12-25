/* Saving edits to the model of a log (File > Save with an HDF5 log open):
the log is not written; the log names the model file it was written from
(/model/json's attribute "path"), and the edits go to that file, as they
would to the model file opened itself. */

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

#include <json/json.h>

#include "shift/config.h"
#include "shift/core/context.h"
#include "shift/core/parameter/include.h"
#include "shift/core/parameter/model_writer.h"
#include "shift/gui/simulation.h"

namespace shift {
namespace test {

class LogModelSave {
public:
  /*! \brief reads a JSON file */
  static Json::Value Read(const std::filesystem::path& path) {
    std::ifstream in(path);
    Json::Value value;
    Json::CharReaderBuilder builder;
    std::string errors;
    EXPECT_TRUE(Json::parseFromStream(builder, in, &value, &errors)) << errors;
    return value;
  }
};

TEST(LogModelSave, EditsOfALogsModelGoToTheModelFileItCameFrom) {
  const std::filesystem::path directory =
    std::filesystem::temp_directory_path() / "shift_log_model_save";
  std::filesystem::remove_all(directory);
  std::filesystem::create_directories(directory / "logs");
  // the pendulum's files beside its model, which is written there
  for(const auto& entry : std::filesystem::directory_iterator(
        std::filesystem::path(SHIFT_EXAMPLES_DIR) / "pendulum")) {
    if(entry.is_regular_file()) {
      std::filesystem::copy_file(entry.path(),
                                 directory / entry.path().filename());
    }
  }
  // the double pendulum, logged into a directory of its own (not beside
  // the model, so that only the log's "path" finds it)
  Json::Value model = shift::core::parameter::Include::ReadFile(
    (std::filesystem::path(SHIFT_EXAMPLES_DIR) /
     "pendulum/double_pendulum.json")
      .string(),
    nullptr, nullptr);
  Json::Value& parameters = model["model_parameters"];
  parameters["integrators"][0]["time_span"] = 0.2;
  Json::Value logger;
  logger["type"] = "hdf5";
  logger["logfile"] = (directory / "logs" / "pendulum.h5").string();
  parameters["loggers"] = Json::Value(Json::arrayValue);
  parameters["loggers"].append(logger);
  const std::filesystem::path model_file = directory / "pendulum.json";
  {
    std::ofstream out(model_file);
    out << Json::writeString(Json::StreamWriterBuilder(), model);
  }
  {
    shift::core::Context context;
    shift::core::parameter::Origins origins;
    Json::Value read = shift::core::parameter::Include::ReadFile(
      model_file.string(), nullptr, &origins);
    context.LoadJSON(read, model_file.string(), &origins);
    context.Simulate();
  }
  shift::gui::Simulation simulation;
  ASSERT_NO_THROW(simulation.Load((directory / "logs" / "pendulum.h5").string()));
  ASSERT_TRUE(simulation.is_log());
  EXPECT_EQ(std::filesystem::path(simulation.get_log_model_file()),
            std::filesystem::absolute(model_file).lexically_normal());
  // the edit the camera panel makes: a follow camera
  const Json::Value loaded = simulation.get_context()->get_model_json();
  Json::Value edited = loaded;
  edited["model_parameters"]["follow_camera"]["body"] = "link1";
  edited["model_parameters"]["follow_camera"]["mode"] = "drone";
  shift::core::parameter::ModelWriter::SaveInPlace(
    loaded, edited, simulation.get_log_model_file(),
    simulation.get_context()->get_origins());
  const Json::Value saved = LogModelSave::Read(model_file);
  EXPECT_EQ(saved["model_parameters"]["follow_camera"]["mode"].asString(),
            "drone");
  // nothing else of the file changed: its logger stays, which the model of
  // the log leaves out
  Json::Value without = saved;
  without["model_parameters"].removeMember("follow_camera");
  EXPECT_EQ(without, model);
  std::filesystem::remove_all(directory);
}

} // namespace test
} // namespace shift
