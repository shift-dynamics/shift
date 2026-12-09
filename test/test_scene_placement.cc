/* The placement of the viewer's instances (SceneInstance::placement): a
terrain's mesh is in the coordinates of the fixed body, unplaced, so that the
ray tracer, which places every instance, finds it where the rasterizer draws
it */

#include <gtest/gtest.h>

#include <string>

#include "shift/config.h"
#include "shift/core/context.h"
#include "shift/gui/simulation.h"

TEST(ScenePlacement, TerrainIsNotPlaced) {
  shift::gui::Simulation simulation;
  simulation.Load(std::string(SHIFT_EXAMPLES_DIR) +
                  "/bricard/bricard_asphalt.json");
  const shift::gui::Scene& scene = simulation.get_scene();
  int terrains = 0;
  for(const auto& instance : scene.instances) {
    if(scene.meshes[size_t(instance.mesh_index)].terrain < 0) {
      continue;
    }
    terrains++;
    EXPECT_FALSE(instance.is_placed());
    EXPECT_EQ(instance.scale, 1.f);
    for(int r = 0; r < 3; r++) {
      for(int c = 0; c < 3; c++) {
        EXPECT_EQ(instance.placement.R.at[r][c], r == c ? 1.f : 0.f);
      }
    }
  }
  EXPECT_EQ(terrains, 1);
}

/* framing a model in an environment: a car (a moving body) with a garage
beside it, on a fixed body that also has small buildings kilometres away,
each no larger than the garage: the frame takes the car and the garage, not
the buildings far off */
TEST(SceneBounds, FramesTheModelNotSmallThingsFarAway) {
  shift::gui::Scene scene;
  const auto add = [&](float x, float size, int body) {
    shift::gui::SceneMesh mesh;
    mesh.bounds_min = ksl_vec3f(x, 0.f, -size);
    mesh.bounds_max = ksl_vec3f(x + size, size, 0.f);
    scene.meshes.push_back(mesh);
    shift::gui::SceneInstance instance;
    instance.mesh_index = int(scene.meshes.size()) - 1;
    instance.body_index = body;
    scene.instances.push_back(instance);
  };
  add(0.f, 4.f, 1);      // the car
  add(10.f, 8.f, 0);     // the garage
  add(3000.f, 20.f, 0);  // buildings far away
  add(-9000.f, 20.f, 0);
  shift::gui::Poses poses;
  poses.bodies = {shift::gui::Identity(), shift::gui::Identity()};
  ksl_vec3f_t box_min, box_max;
  shift::gui::SceneBounds(scene, poses, box_min, box_max);
  EXPECT_FLOAT_EQ(box_min.x, 0.f);
  EXPECT_FLOAT_EQ(box_max.x, 18.f);
}
