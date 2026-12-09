/* What a model reports while it loads (Context::set_load_observer), and a
load stopped by its observer */

#include <gtest/gtest.h>

#include <algorithm>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "shift/config.h"
#include "shift/core/context.h"

/* the Klann walker of the examples on their rally stage, with a scenery of
its legs strewn about it: geometry, collision geometry, terrain and scenery
to load. Written to the test's directory, it includes the examples by their
absolute paths; the walker's lights, named as the stage's, are renamed. */
static std::string Model() {
  const std::string path = testing::TempDir() + "/load_progress_test.json";
  const std::string examples = SHIFT_EXAMPLES_DIR;
  std::ofstream file(path);
  file << R"({
  "model_parameters": {"version": "0.2", "gravity": [0.0, 0.0, 9.81],
    "solvers": [{"type": "rnca"}],
    "integrators": [{"type": "ode113", "time_span": 0.1, "time_step": 0.02}]},
  "scenery": [{"name": "links", "terrain": "rally_stage", "density": 0.01,
    "spacing": 2.0, "scale": [0.8, 1.2], "seed": 1,
    "geometry": [{"type": "mesh", "filename": [")"
       << examples << R"(/klann_linkage/leg.obj", ")" << examples
       << R"(/klann_linkage/leg.mtl"]}]}],
  "assemblies": [{"name": "scene", "include": [")"
       << examples << R"(/environments/rally_stage/rally_stage.json",
    {"file": ")"
       << examples << R"(/klann_linkage/klann_walker.json",
    "override": {"frames": [{"name": "walker_light_1"},
                            {"name": "walker_light_2"}],
      "lights": [{"name": "walker_light_1",
                  "parent": ["fixed", "walker_light_1"]},
                 {"name": "walker_light_2",
                  "parent": ["fixed", "walker_light_2"]}]}}]}]})";
  return path;
}

static const std::string kModel = Model();

/* the stages in order, the items of a counted stage from the first to the
last */
TEST(LoadProgress, Stages) {
  shift::core::Context context;
  std::vector<std::string> stages;
  int geometry_seen = 0, geometry_total = 0;
  context.set_load_observer(
    [&](const std::string& stage, int done, int total) {
      if(stages.empty() || stages.back() != stage) {
        stages.push_back(stage);
      }
      if(stage == "Loading geometry") {
        EXPECT_EQ(done, geometry_seen) << "items in order";
        EXPECT_LT(done, total);
        geometry_seen++;
        geometry_total = total;
      }
    });
  context.LoadJSON(kModel);
  ASSERT_FALSE(stages.empty());
  EXPECT_EQ(stages.front(), "Reading the model");
  EXPECT_EQ(stages.back(), "Setting up contact detection");
  EXPECT_GT(geometry_total, 0);
  EXPECT_EQ(geometry_seen, geometry_total);
  for(const char* stage : {"Setting up the topology", "Loading terrain",
                           "Placing scenery", "Fitting collision geometry"}) {
    EXPECT_NE(std::find(stages.begin(), stages.end(), stage), stages.end())
      << stage;
  }
}

/* an observer that throws stops the load there, and LoadJSON passes the
exception on */
TEST(LoadProgress, Stopped) {
  struct Stop : std::runtime_error {
    Stop()
      : std::runtime_error("stop") {}
  };
  std::vector<std::string> after;
  bool stopped = false;
  {
    shift::core::Context context;
    context.set_load_observer([&](const std::string& stage, int, int) {
      if(stopped) {
        after.push_back(stage);
      }
      if(stage == "Loading geometry") {
        stopped = true;
        throw Stop();
      }
    });
    EXPECT_THROW(context.LoadJSON(kModel), Stop);
  }
  EXPECT_TRUE(stopped);
  EXPECT_TRUE(after.empty()) << "nothing reported after the stop";
}
