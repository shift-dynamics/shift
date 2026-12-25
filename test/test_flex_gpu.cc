/* the compute shaders that deform a flexible body's mesh (FlexGpu), on an
OpenGL device without a window: the steel plate of examples/cad/
plate_hole.step on a pin, a modal body deformed 1000 times as large as its
initial elastic coordinates. The vertex buffer they write is DeformFlexMesh's
surface; the ray tracer's triangles are its triangles in the BVH's order
(with the stress drawn), their motion the change since they were last written, and the BVH's boxes
those of the triangles under them. A frame without a new deformation zeroes
the motion. The plate's CAD deforms with the mesh: the displacement of its
samples is FlexCadField's, and its ray tracer's triangles move from the
undeformed ones by the displacement interpolated at their corners. Skipped
where there is no OpenGL 4.3 device. */

#include <gtest/gtest.h>

#include <QGuiApplication>
#include <QOffscreenSurface>
#include <QSurfaceFormat>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "shift/config.h"
#include "shift/core/context.h"
#include "shift/gui/flex_gpu.h"
#include "shift/gui/simulation.h"

#if SHIFT_HAVE_FEA && SHIFT_HAVE_STEP

static std::string WriteGpuPlate() {
  const std::string path = testing::TempDir() + "/flex_gpu.json";
  std::ofstream file(path);
  file << R"({"model_parameters": {"version": "0.2",
      "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
                "time": "seconds"},
      "gravity": [0, 9.81, 0], "solvers": [{"type": "rnca"}],
      "include_directories": [")"
       << SHIFT_EXAMPLES_DIR << R"(/cad"],
      "integrators": [{"type": "ode113", "time_span": 0.001,
                       "time_step": 0.001, "hmax": 1e-4}]},
      "assemblies": [{"name": "test", "bodies": [{"name": "plate",
        "type": "modal", "mode_count": 2,
        "initial_elastic_coordinates": [1e-4, 5e-5],
        "density": 7850, "youngs_modulus": 2.1e11, "poisson_ratio": 0.3,
        "fe_geometry": "solid", "element_size": 0.02,
        "frames": [{"name": "pin", "T": [0, 0, 0.01]}],
        "geometry": [{"name": "solid", "type": "cad",
                      "filename": "plate_hole.step"}]}],
      "joints": [{"name": "hinge", "type": "revolute",
                  "parent": [["fixed"], "origin"],
                  "child": [["plate"], "pin"], "axis": [0, 0, 1]}]}]})";
  return path;
}

/* the offscreen platform needs no display */
static void EnsureGuiApplication() {
  static int argc = 1;
  static char name[] = "shift-test";
  static char* argv[] = {name, nullptr};
  if(!QGuiApplication::instance()) {
    qputenv("QT_QPA_PLATFORM", "offscreen");
    new QGuiApplication(argc, argv);
  }
}

/* a buffer's bytes as values of T */
template <class T>
static std::vector<T> Values(const QRhiReadbackResult& result) {
  std::vector<T> values(size_t(result.data.size()) / sizeof(T));
  std::memcpy(values.data(), result.data.constData(),
              values.size() * sizeof(T));
  return values;
}

/* an OpenGL 4.3 device with compute shaders, or none */
static std::unique_ptr<QRhi> MakeComputeRhi(
  std::unique_ptr<QOffscreenSurface>& surface) {
  EnsureGuiApplication();
  QSurfaceFormat format;
  format.setVersion(4, 3);
  format.setProfile(QSurfaceFormat::CoreProfile);
  surface.reset(QRhiGles2InitParams::newFallbackSurface(format));
  QRhiGles2InitParams params;
  params.format = format;
  params.fallbackSurface = surface.get();
  std::unique_ptr<QRhi> rhi(QRhi::create(QRhi::OpenGLES2, &params));
  if(!rhi || !rhi->isFeatureSupported(QRhi::Compute) ||
     !rhi->isFeatureSupported(QRhi::ReadBackNonUniformBuffer)) {
    return nullptr;
  }
  return rhi;
}

TEST(FlexGpu, DeformsTheSurfaceAndRefitsTheRayTracersBvh) {
  EnsureGuiApplication();
  QSurfaceFormat format;
  format.setVersion(4, 3);
  format.setProfile(QSurfaceFormat::CoreProfile);
  std::unique_ptr<QOffscreenSurface> surface(
    QRhiGles2InitParams::newFallbackSurface(format));
  QRhiGles2InitParams params;
  params.format = format;
  params.fallbackSurface = surface.get();
  std::unique_ptr<QRhi> rhi(QRhi::create(QRhi::OpenGLES2, &params));
  if(!rhi || !rhi->isFeatureSupported(QRhi::Compute) ||
     !rhi->isFeatureSupported(QRhi::ReadBackNonUniformBuffer)) {
    GTEST_SKIP() << "no OpenGL 4.3 device with compute shaders";
  }

  const std::string path = WriteGpuPlate();
  shift::gui::Simulation simulation;
  const std::string cache = testing::TempDir() + "/flex_gpu.test__plate.fe.h5";
  std::remove(cache.c_str());
  simulation.Load(path);
  std::remove(path.c_str());
  std::remove(cache.c_str());
  const shift::gui::Scene& scene = simulation.get_scene();
  int index = -1;
  for(size_t m = 0; m < scene.meshes.size(); m++) {
    if(scene.meshes[m].deformable) {
      index = static_cast<int>(m);
    }
  }
  ASSERT_GE(index, 0);
  const shift::gui::SceneMesh& mesh = scene.meshes[size_t(index)];
  simulation.set_deformation_scale(1000.0);
  /* its stress drawn too, from 0 to the largest */
  ASSERT_EQ(simulation.get_flex_bodies().size(), 1u);
  const int body = simulation.get_flex_bodies()[0];
  ASSERT_TRUE(simulation.has_flex_stresses(body));
  std::vector<bool> stressed(simulation.get_bodies().size(), false);
  stressed[size_t(body)] = true;
  simulation.set_flex_stresses(stressed, true, 0.0, 0.0);
  std::vector<shift::gui::FlexUpdate> updates;
  simulation.TakeFlexUpdates(updates, true);
  ASSERT_EQ(updates.size(), 1u);
  const shift::gui::FlexUpdate& update = updates[0];
  EXPECT_EQ(update.stress, shift::gui::FlexUpdate::Stress::kAutomatic);
  std::vector<shift::gui::Vertex> expected;
  const float largest_stress =
    shift::gui::DeformFlexMesh(mesh, update, expected);
  EXPECT_GT(largest_stress, 0.f);

  /* the ray tracer's triangles of the undeformed mesh and their BVH */
  std::vector<shift::gui::RtTriangle> triangles(mesh.indices.size() / 3);
  for(size_t t = 0; t < triangles.size(); t++) {
    float* positions[3] = {triangles[t].v0, triangles[t].v1, triangles[t].v2};
    for(int j = 0; j < 3; j++) {
      const shift::gui::Vertex& v = mesh.vertices[mesh.indices[3 * t + j]];
      std::copy(v.position, v.position + 3, positions[j]);
    }
  }
  /* the BVH sorts the triangles, and the tags with them: the mesh's
  triangle at each place */
  std::vector<int32_t> order(triangles.size());
  for(size_t t = 0; t < order.size(); t++) {
    order[t] = static_cast<int32_t>(t);
  }
  const std::vector<shift::gui::BvhNode> nodes =
    shift::gui::BuildBvh(triangles, &order);
  ASSERT_FALSE(nodes.empty());
  const std::vector<shift::gui::RtTriangle>& sorted = triangles;
  shift::gui::RtFlexMesh rt;
  rt.mesh = index;
  rt.node_count = static_cast<int>(nodes.size());
  rt.order = order;

  /* the buffers the viewport makes */
  auto make = [&](QRhiBuffer::UsageFlags usage, size_t bytes) {
    QRhiBuffer* buffer =
      rhi->newBuffer(QRhiBuffer::Static, usage, quint32(bytes));
    buffer->create();
    return std::unique_ptr<QRhiBuffer>(buffer);
  };
  auto vertices = make(QRhiBuffer::VertexBuffer | QRhiBuffer::StorageBuffer,
                       mesh.vertices.size() * sizeof(shift::gui::Vertex));
  auto indices = make(QRhiBuffer::IndexBuffer | QRhiBuffer::StorageBuffer,
                      mesh.indices.size() * sizeof(uint32_t));
  auto triangle_buffer =
    make(QRhiBuffer::StorageBuffer,
         sorted.size() * sizeof(shift::gui::RtTriangle));
  auto node_buffer = make(QRhiBuffer::StorageBuffer,
                          nodes.size() * sizeof(shift::gui::BvhNode));
  const size_t motion_floats = 12 * sorted.size();
  auto motion_buffer =
    make(QRhiBuffer::StorageBuffer, motion_floats * sizeof(float));
  const std::vector<float> zero(motion_floats, 0.f);
  /* boxes the refit must replace */
  std::vector<shift::gui::BvhNode> stale_nodes = nodes;
  for(auto& node : stale_nodes) {
    std::fill(node.box_min, node.box_min + 3, 0.f);
    std::fill(node.box_max, node.box_max + 3, 0.f);
  }

  shift::gui::FlexGpu flex(rhi.get());
  QRhiReadbackResult read_vertices, read_triangles, read_nodes, read_motion;
  QRhiCommandBuffer* cb = nullptr;
  ASSERT_EQ(rhi->beginOffscreenFrame(&cb), QRhi::FrameOpSuccess);
  QRhiResourceUpdateBatch* batch = rhi->nextResourceUpdateBatch();
  batch->uploadStaticBuffer(vertices.get(), mesh.vertices.data());
  batch->uploadStaticBuffer(indices.get(), mesh.indices.data());
  batch->uploadStaticBuffer(triangle_buffer.get(), sorted.data());
  batch->uploadStaticBuffer(node_buffer.get(), stale_nodes.data());
  batch->uploadStaticBuffer(motion_buffer.get(), zero.data());
  const int id = flex.Add(mesh, vertices.get(), indices.get(), batch);
  flex.AddRayTracing(id, rt, nodes, triangle_buffer.get(), node_buffer.get(),
                     motion_buffer.get(), batch);
  EXPECT_TRUE(flex.is_ray_traced(id));
  flex.Update(id, mesh, update, batch);
  batch = flex.Deform(cb, batch, true);
  batch->readBackBuffer(vertices.get(), 0, vertices->size(), &read_vertices);
  batch->readBackBuffer(triangle_buffer.get(), 0, triangle_buffer->size(),
                        &read_triangles);
  batch->readBackBuffer(node_buffer.get(), 0, node_buffer->size(),
                        &read_nodes);
  batch->readBackBuffer(motion_buffer.get(), 0, motion_buffer->size(),
                        &read_motion);
  cb->resourceUpdate(batch);
  ASSERT_EQ(rhi->endOffscreenFrame(), QRhi::FrameOpSuccess);

  /* the surface drawn: DeformFlexMesh's, to float rounding */
  const auto drawn = Values<shift::gui::Vertex>(read_vertices);
  ASSERT_EQ(drawn.size(), expected.size());
  double largest_move = 0.0;
  for(size_t v = 0; v < drawn.size(); v++) {
    for(int c = 0; c < 3; c++) {
      EXPECT_NEAR(drawn[v].position[c], expected[v].position[c], 1e-6);
      EXPECT_NEAR(drawn[v].normal[c], expected[v].normal[c], 1e-4);
      /* the stress mapped over its range */
      if(c == 0) {
        EXPECT_NEAR(drawn[v].uv[0], expected[v].uv[0], 1e-4);
      }
      largest_move = std::max(largest_move,
                              double(std::fabs(expected[v].position[c] -
                                               mesh.vertices[v].position[c])));
    }
  }
  EXPECT_GT(largest_move, 1e-3); /* a deformation the test sees */
  /* the largest stress, read back for the legend */
  EXPECT_NEAR(flex.get_stress_maximum(id), largest_stress,
              1e-5 * largest_stress);

  /* the ray tracer's triangles, their motion and the boxes */
  const auto written = Values<shift::gui::RtTriangle>(read_triangles);
  const auto motion = Values<float>(read_motion);
  ASSERT_EQ(written.size(), sorted.size());
  ASSERT_GE(motion.size(), motion_floats);
  for(size_t k = 0; k < written.size(); k++) {
    const float* positions[3] = {written[k].v0, written[k].v1, written[k].v2};
    const float* before[3] = {sorted[k].v0, sorted[k].v1, sorted[k].v2};
    for(int j = 0; j < 3; j++) {
      const shift::gui::Vertex& v =
        expected[mesh.indices[3 * size_t(rt.order[k]) + size_t(j)]];
      for(int c = 0; c < 3; c++) {
        EXPECT_NEAR(positions[j][c], v.position[c], 1e-6);
        EXPECT_NEAR(motion[12 * k + 4 * j + c], v.position[c] - before[j][c],
                    1e-6);
      }
      /* the stress drawn, mapped, which the ray tracer colors by */
      EXPECT_NEAR(positions[j][3], v.uv[0], 1e-4);
    }
  }
  const auto fitted = Values<shift::gui::BvhNode>(read_nodes);
  ASSERT_EQ(fitted.size(), nodes.size());
  for(size_t i = 0; i < fitted.size(); i++) {
    /* the triangles under the node, from the leaves under it */
    float lo[3] = {1e30f, 1e30f, 1e30f}, hi[3] = {-1e30f, -1e30f, -1e30f};
    std::vector<size_t> stack = {i};
    while(!stack.empty()) {
      const size_t n = stack.back();
      stack.pop_back();
      if(fitted[n].triangle_count < 0) {
        stack.push_back(n + 1);
        stack.push_back(size_t(fitted[n].right_or_first));
        continue;
      }
      for(int t = 0; t < fitted[n].triangle_count; t++) {
        const auto& triangle = written[size_t(fitted[n].right_or_first + t)];
        for(const float* p : {triangle.v0, triangle.v1, triangle.v2}) {
          for(int c = 0; c < 3; c++) {
            lo[c] = std::min(lo[c], p[c]);
            hi[c] = std::max(hi[c], p[c]);
          }
        }
      }
    }
    for(int c = 0; c < 3; c++) {
      EXPECT_EQ(fitted[i].box_min[c], lo[c]) << "node " << i;
      EXPECT_EQ(fitted[i].box_max[c], hi[c]) << "node " << i;
    }
    EXPECT_EQ(fitted[i].right_or_first, nodes[i].right_or_first);
    EXPECT_EQ(fitted[i].triangle_count, nodes[i].triangle_count);
  }

  /* the instance's box holds the deformed mesh */
  ksl_vec3f_t box_min, box_max;
  flex.get_bounds(id, box_min, box_max);
  for(const auto& v : expected) {
    for(int c = 0; c < 3; c++) {
      EXPECT_LE(box_min.at[c], v.position[c]);
      EXPECT_GE(box_max.at[c], v.position[c]);
    }
  }

  /* a frame without a new deformation: no motion */
  QRhiReadbackResult read_still;
  ASSERT_EQ(rhi->beginOffscreenFrame(&cb), QRhi::FrameOpSuccess);
  batch = flex.Deform(cb, rhi->nextResourceUpdateBatch(), true);
  batch->readBackBuffer(motion_buffer.get(), 0, motion_buffer->size(),
                        &read_still);
  cb->resourceUpdate(batch);
  ASSERT_EQ(rhi->endOffscreenFrame(), QRhi::FrameOpSuccess);
  const auto still = Values<float>(read_still);
  ASSERT_GE(still.size(), motion_floats);
  EXPECT_EQ(*std::max_element(still.begin(), still.begin() + motion_floats),
            0.f);
  EXPECT_EQ(*std::min_element(still.begin(), still.begin() + motion_floats),
            0.f);
}

/* each kind of quantity of the stress drawn, and the peak folded in twice,
as DeformFlexMesh draws them */
TEST(FlexGpu, DrawsEachQuantityAndItsPeak) {
  std::unique_ptr<QOffscreenSurface> surface;
  std::unique_ptr<QRhi> rhi = MakeComputeRhi(surface);
  if(!rhi) {
    GTEST_SKIP() << "no OpenGL 4.3 device with compute shaders";
  }
  const std::string path = WriteGpuPlate();
  shift::gui::Simulation simulation;
  const std::string cache = testing::TempDir() + "/flex_gpu.test__plate.fe.h5";
  std::remove(cache.c_str());
  simulation.Load(path);
  std::remove(path.c_str());
  std::remove(cache.c_str());
  const int body = simulation.get_flex_bodies().at(0);
  std::vector<bool> stressed(simulation.get_bodies().size(), false);
  stressed[size_t(body)] = true;
  simulation.set_flex_stresses(stressed, true, 0.0, 0.0);
  std::vector<shift::gui::FlexUpdate> updates;
  simulation.TakeFlexUpdates(updates, true);
  ASSERT_EQ(updates.size(), 1u);
  const shift::gui::FlexUpdate base = updates[0];
  const shift::gui::SceneMesh& mesh =
    simulation.get_scene().meshes[size_t(base.mesh)];
  const size_t n = simulation.get_bodies()[size_t(body)]->get_elastic_count();
  ASSERT_GT(n, 0u);

  auto vertices = std::unique_ptr<QRhiBuffer>(rhi->newBuffer(
    QRhiBuffer::Static, QRhiBuffer::VertexBuffer | QRhiBuffer::StorageBuffer,
    quint32(mesh.vertices.size() * sizeof(shift::gui::Vertex))));
  vertices->create();
  auto indices = std::unique_ptr<QRhiBuffer>(rhi->newBuffer(
    QRhiBuffer::Static, QRhiBuffer::IndexBuffer | QRhiBuffer::StorageBuffer,
    quint32(mesh.indices.size() * sizeof(uint32_t))));
  indices->create();
  shift::gui::FlexGpu flex(rhi.get());
  int id = -1;
  std::vector<float> peak; /* DeformFlexMesh's */
  /* a frame with update: the GPU's vertices against DeformFlexMesh's, and
  the largest magnitude read back */
  auto check = [&](const shift::gui::FlexUpdate& update, const char* what) {
    std::vector<shift::gui::Vertex> expected;
    const float largest =
      shift::gui::DeformFlexMesh(mesh, update, expected, &peak);
    QRhiReadbackResult read;
    QRhiCommandBuffer* cb = nullptr;
    ASSERT_EQ(rhi->beginOffscreenFrame(&cb), QRhi::FrameOpSuccess);
    QRhiResourceUpdateBatch* batch = rhi->nextResourceUpdateBatch();
    if(id < 0) {
      batch->uploadStaticBuffer(vertices.get(), mesh.vertices.data());
      batch->uploadStaticBuffer(indices.get(), mesh.indices.data());
      id = flex.Add(mesh, vertices.get(), indices.get(), batch);
    }
    flex.Update(id, mesh, update, batch);
    batch = flex.Deform(cb, batch, false);
    batch->readBackBuffer(vertices.get(), 0, vertices->size(), &read);
    cb->resourceUpdate(batch);
    ASSERT_EQ(rhi->endOffscreenFrame(), QRhi::FrameOpSuccess);
    const auto drawn = Values<shift::gui::Vertex>(read);
    ASSERT_EQ(drawn.size(), expected.size());
    float spread[2] = {1.f, 0.f};
    for(size_t v = 0; v < drawn.size(); v++) {
      EXPECT_NEAR(drawn[v].uv[0], expected[v].uv[0], 1e-3)
        << what << ", vertex " << v;
      spread[0] = std::min(spread[0], expected[v].uv[0]);
      spread[1] = std::max(spread[1], expected[v].uv[0]);
    }
    /* colors the test sees */
    EXPECT_GT(spread[1] - spread[0], 0.2f) << what;
    EXPECT_NEAR(flex.get_stress_maximum(id), largest, 1e-4 * largest)
      << what;
  };

  shift::gui::FlexUpdate update = base;
  update.quantity = shift::gui::FlexUpdate::Quantity::kMaxPrincipal;
  check(update, "largest principal");
  /* signed: about 0 */
  update.quantity = shift::gui::FlexUpdate::Quantity::kMinPrincipal;
  check(update, "smallest principal");
  /* over a fixed range */
  update.quantity = shift::gui::FlexUpdate::Quantity::kXy;
  update.stress = shift::gui::FlexUpdate::Stress::kRange;
  update.stress_range[0] = -0.5f * flex.get_stress_maximum(id);
  update.stress_range[1] = 0.5f * flex.get_stress_maximum(id);
  check(update, "xy");

  /* the Tresca stress's peak over two states, then a third; the state now
  smaller than either */
  update = base;
  update.quantity = shift::gui::FlexUpdate::Quantity::kTresca;
  update.peak = true;
  update.peak_columns = n;
  update.peak_first = 0;
  for(float factor : {-2.f, 0.5f}) {
    for(size_t j = 0; j < n; j++) {
      update.peak_samples.push_back(factor * base.stress_coefficients[j]);
    }
  }
  for(size_t j = 0; j < update.stress_coefficients.size(); j++) {
    update.stress_coefficients[j] *= 0.1f;
  }
  check(update, "Tresca peak");
  update.peak_first = 2;
  update.peak_samples.clear();
  for(size_t j = 0; j < n; j++) {
    /* another shape: the first coordinate only */
    update.peak_samples.push_back(j == 0 ? 3.f * base.stress_coefficients[j]
                                         : 0.f);
  }
  check(update, "Tresca peak, a state more");
  /* the safety factor of the von Mises stress's peak, which starts again */
  update.quantity = shift::gui::FlexUpdate::Quantity::kSafetyFactor;
  update.yield_strength = 0.5f * flex.get_stress_maximum(id);
  update.stress = shift::gui::FlexUpdate::Stress::kRange;
  update.stress_range[0] = 1.f;
  update.stress_range[1] = 4.f;
  update.peak_first = 0;
  check(update, "safety factor peak");
}

TEST(FlexGpu, DeformsTheCadSurface) {
  std::unique_ptr<QOffscreenSurface> surface;
  std::unique_ptr<QRhi> rhi = MakeComputeRhi(surface);
  if(!rhi) {
    GTEST_SKIP() << "no OpenGL 4.3 device with compute shaders";
  }
  const std::string path = WriteGpuPlate();
  shift::gui::Simulation simulation;
  const std::string cache = testing::TempDir() + "/flex_gpu.test__plate.fe.h5";
  std::remove(cache.c_str());
  simulation.Load(path);
  std::remove(path.c_str());
  std::remove(cache.c_str());
  const shift::gui::Scene& scene = simulation.get_scene();
  ASSERT_EQ(scene.cads.size(), 1u);
  const shift::gui::SceneCad& cad = scene.cads[0];
  ASSERT_GE(cad.flex_mesh, 0);
  const shift::gui::SceneMesh& mesh = scene.meshes[size_t(cad.flex_mesh)];
  simulation.set_deformation_scale(1000.0);
  std::vector<shift::gui::FlexUpdate> updates;
  simulation.TakeFlexUpdates(updates, true);
  ASSERT_EQ(updates.size(), 1u);
  /* with the stress drawn, over its automatic range */
  shift::gui::FlexUpdate& update = updates[0];
  update.stress = shift::gui::FlexUpdate::Stress::kAutomatic;
  shift::gui::FlexUpdate rest = update;
  rest.stress = shift::gui::FlexUpdate::Stress::kNone;
  std::fill(rest.coefficients.begin(), rest.coefficients.end(), 0.f);
  rest.translation = rest.rotation = ksl_vec3f(0.f, 0.f, 0.f);
  /* each sample's stress from 6 vertices of the mesh, their weights the
  quadratic triangle's at it (summing to 1) */
  const size_t samples = cad.sample_points.size() / 4;
  ASSERT_EQ(cad.sample_vertices.size(), 6 * samples);
  ASSERT_EQ(cad.sample_weights.size(), 6 * samples);
  for(size_t k = 0; k < samples; k++) {
    float sum = 0.f;
    for(int a = 0; a < 6; a++) {
      sum += cad.sample_weights[6 * k + size_t(a)];
      EXPECT_LT(cad.sample_vertices[6 * k + size_t(a)], mesh.vertices.size());
    }
    EXPECT_NEAR(sum, 1.f, 1e-5f) << "sample " << k;
  }

  /* the triangles of the patches' grids as cad_triangulate.comp makes them:
  the (u, v) of their corners (their points are written by the GPU) */
  std::vector<shift::gui::RtTriangle> triangles;
  auto lerp = [](float a, float b, int i, int n) {
    return i == n ? b : a + (b - a) * float(i) / float(n);
  };
  for(size_t p = 0; p < cad.patches.size(); p++) {
    const float* r = cad.patches[p].uv;
    const int nu = cad.grids[2 * p], nv = cad.grids[2 * p + 1];
    for(int j = 0; j < nv; j++) {
      for(int i = 0; i < nu; i++) {
        const float u[4] = {lerp(r[0], r[2], i, nu), lerp(r[0], r[2], i + 1, nu),
                            lerp(r[0], r[2], i + 1, nu),
                            lerp(r[0], r[2], i, nu)};
        const float v[4] = {lerp(r[1], r[3], j, nv), lerp(r[1], r[3], j, nv),
                            lerp(r[1], r[3], j + 1, nv),
                            lerp(r[1], r[3], j + 1, nv)};
        for(const auto& corners : {std::array<int, 3>{0, 1, 2},
                                   std::array<int, 3>{0, 2, 3}}) {
          shift::gui::RtTriangle t{};
          float* positions[3] = {t.v0, t.v1, t.v2};
          float* normals[3] = {t.n0, t.n1, t.n2};
          for(int c = 0; c < 3; c++) {
            positions[c][3] = u[corners[size_t(c)]];
            normals[c][3] = v[corners[size_t(c)]];
          }
          triangles.push_back(t);
        }
      }
    }
    ASSERT_EQ(triangles.size(), size_t(cad.first_triangles[p + 1]));
  }
  /* a BVH over them (its boxes are refitted) */
  shift::gui::RtFlexMesh rt;
  rt.mesh = cad.flex_mesh;
  rt.cad = 0;
  rt.order.resize(triangles.size());
  for(size_t t = 0; t < triangles.size(); t++) {
    rt.order[t] = static_cast<int32_t>(t);
  }
  std::vector<shift::gui::RtTriangle> sorted = triangles;
  for(size_t k = 0; k < sorted.size(); k++) {
    /* boxes from points spread by (u, v), refitted after */
    sorted[k].v0[0] = sorted[k].v0[3];
    sorted[k].v1[0] = sorted[k].v1[3];
    sorted[k].v2[0] = sorted[k].v2[3];
  }
  const std::vector<shift::gui::BvhNode> nodes =
    shift::gui::BuildBvh(sorted, &rt.order);
  ASSERT_FALSE(nodes.empty());
  rt.node_count = static_cast<int>(nodes.size());

  auto make = [&](QRhiBuffer::UsageFlags usage, size_t bytes,
                  const void* data, QRhiResourceUpdateBatch* batch) {
    QRhiBuffer* buffer = rhi->newBuffer(QRhiBuffer::Static, usage,
                                        quint32(std::max<size_t>(bytes, 16)));
    buffer->create();
    if(data && bytes > 0) {
      batch->uploadStaticBuffer(buffer, 0, quint32(bytes), data);
    }
    return std::unique_ptr<QRhiBuffer>(buffer);
  };
  const auto storage = QRhiBuffer::StorageBuffer;
  QRhiCommandBuffer* cb = nullptr;
  ASSERT_EQ(rhi->beginOffscreenFrame(&cb), QRhi::FrameOpSuccess);
  QRhiResourceUpdateBatch* batch = rhi->nextResourceUpdateBatch();
  auto vertices = make(QRhiBuffer::VertexBuffer | storage,
                       mesh.vertices.size() * sizeof(shift::gui::Vertex),
                       mesh.vertices.data(), batch);
  auto indices = make(QRhiBuffer::IndexBuffer | storage,
                      mesh.indices.size() * sizeof(uint32_t),
                      mesh.indices.data(), batch);
  auto faces = make(storage, cad.faces.size() * sizeof(shift::gui::CadGpuFace),
                    cad.faces.data(), batch);
  auto curves =
    make(storage, cad.curves.size() * sizeof(shift::gui::CadGpuCurve),
         cad.curves.data(), batch);
  auto patches =
    make(storage, cad.patches.size() * sizeof(shift::gui::CadGpuPatch),
         cad.patches.data(), batch);
  auto points = make(storage, cad.points.size() * sizeof(float),
                     cad.points.data(), batch);
  auto knots = make(storage, cad.knots.size() * sizeof(float),
                    cad.knots.data(), batch);
  auto triangle_buffer =
    make(storage, sorted.size() * sizeof(shift::gui::RtTriangle), sorted.data(),
         batch);
  auto node_buffer = make(storage, nodes.size() * sizeof(shift::gui::BvhNode),
                          nodes.data(), batch);
  const size_t motion_floats = 12 * sorted.size();
  const std::vector<float> zero(motion_floats, 0.f);
  auto motion_buffer =
    make(storage, motion_floats * sizeof(float), zero.data(), batch);

  shift::gui::FlexGpu flex(rhi.get());
  const int mesh_id = flex.Add(mesh, vertices.get(), indices.get(), batch);
  const int id = flex.AddCad(mesh_id, cad, batch);
  ASSERT_GE(id, 0);
  shift::gui::FlexGpu::CadSource source;
  source.cad = &cad;
  source.triangles = &triangles;
  source.faces = faces.get();
  source.curves = curves.get();
  source.patches = patches.get();
  source.points = points.get();
  source.knots = knots.get();
  flex.AddRayTracing(id, rt, nodes, triangle_buffer.get(), node_buffer.get(),
                     motion_buffer.get(), batch, &source);
  EXPECT_TRUE(flex.is_ray_traced(id));

  /* undeformed, then deformed */
  QRhiReadbackResult read_rest, read_field, read_triangles, read_nodes,
    read_motion, read_vertices;
  flex.Update(mesh_id, mesh, rest, batch);
  batch = flex.Deform(cb, batch, true);
  batch->readBackBuffer(triangle_buffer.get(), 0, triangle_buffer->size(),
                        &read_rest);
  cb->resourceUpdate(batch);
  ASSERT_EQ(rhi->endOffscreenFrame(), QRhi::FrameOpSuccess);
  ASSERT_EQ(rhi->beginOffscreenFrame(&cb), QRhi::FrameOpSuccess);
  batch = rhi->nextResourceUpdateBatch();
  flex.Update(mesh_id, mesh, update, batch);
  batch = flex.Deform(cb, batch, true);
  QRhiBuffer* field_buffer = flex.get_cad_field(id);
  batch->readBackBuffer(field_buffer, 0, field_buffer->size(), &read_field);
  batch->readBackBuffer(triangle_buffer.get(), 0, triangle_buffer->size(),
                        &read_triangles);
  batch->readBackBuffer(node_buffer.get(), 0, node_buffer->size(),
                        &read_nodes);
  batch->readBackBuffer(motion_buffer.get(), 0, motion_buffer->size(),
                        &read_motion);
  batch->readBackBuffer(vertices.get(), 0, vertices->size(), &read_vertices);
  cb->resourceUpdate(batch);
  ASSERT_EQ(rhi->endOffscreenFrame(), QRhi::FrameOpSuccess);

  /* the samples' displacement: FlexCadField's */
  std::vector<float> expected_field;
  shift::gui::FlexCadField(cad, mesh, update, expected_field);
  const auto field = Values<float>(read_field);
  ASSERT_GE(field.size(), expected_field.size());
  float largest = 0.f;
  for(size_t i = 0; i < expected_field.size(); i++) {
    if(i % 4 == 3) {
      continue; /* the stress, below */
    }
    EXPECT_NEAR(field[i], expected_field[i], 1e-6f) << "sample " << i / 4;
    largest = std::max(largest, std::fabs(expected_field[i]));
  }
  EXPECT_GT(largest, 1e-3f); /* a deformation the test sees */

  /* the samples' stress: that drawn on the mesh's vertices (mapped to
  [0, 1] over the automatic range), weighted */
  const auto drawn = Values<shift::gui::Vertex>(read_vertices);
  ASSERT_GE(drawn.size(), mesh.vertices.size());
  float stress_low = 1e30f, stress_high = -1e30f;
  for(size_t k = 0; k < samples; k++) {
    float expected = 0.f;
    for(int a = 0; a < 6; a++) {
      expected += cad.sample_weights[6 * k + size_t(a)] *
                  drawn[cad.sample_vertices[6 * k + size_t(a)]].uv[0];
    }
    EXPECT_NEAR(field[4 * k + 3], expected, 1e-5f) << "sample " << k;
    stress_low = std::min(stress_low, field[4 * k + 3]);
    stress_high = std::max(stress_high, field[4 * k + 3]);
  }
  /* spread over the range, a little past it where the quadratic
  interpolation overshoots */
  EXPECT_GT(stress_high, 0.5f);
  EXPECT_GT(stress_low, -0.1f);
  EXPECT_LT(stress_high, 1.1f);

  /* the triangles: moved from the undeformed by the displacement at their
  corners, their motion that move */
  const auto undeformed = Values<shift::gui::RtTriangle>(read_rest);
  const auto deformed = Values<shift::gui::RtTriangle>(read_triangles);
  const auto motion = Values<float>(read_motion);
  ASSERT_GE(deformed.size(), sorted.size());
  ASSERT_GE(motion.size(), motion_floats);
  for(size_t k = 0; k < sorted.size(); k++) {
    const size_t t = size_t(rt.order[k]);
    int patch = 0;
    while(size_t(cad.first_triangles[size_t(patch) + 1]) <= t) {
      patch++;
    }
    const float* before[3] = {undeformed[k].v0, undeformed[k].v1,
                              undeformed[k].v2};
    const float* after[3] = {deformed[k].v0, deformed[k].v1, deformed[k].v2};
    const float* uv_v[3] = {deformed[k].n0, deformed[k].n1, deformed[k].n2};
    for(int j = 0; j < 3; j++) {
      const ksl_vec3f_t d = shift::gui::FlexCadInterpolate(
        cad, expected_field, patch, after[j][3], uv_v[j][3], nullptr, nullptr);
      EXPECT_EQ(after[j][3], before[j][3]);
      for(int c = 0; c < 3; c++) {
        EXPECT_NEAR(after[j][c] - before[j][c], d.at[c], 2e-6f)
          << "triangle " << k << " corner " << j;
        EXPECT_NEAR(motion[12 * k + 4 * j + size_t(c)],
                    after[j][c] - before[j][c], 1e-7f);
      }
      /* and in w the stress at the corner, as the samples' */
      const float w = motion[12 * k + 4 * j + 3];
      EXPECT_GE(w, stress_low - 0.05f);
      EXPECT_LE(w, stress_high + 0.05f);
    }
  }
  /* the root's box holds them, as does the instance's */
  const auto fitted = Values<shift::gui::BvhNode>(read_nodes);
  ksl_vec3f_t box_min, box_max;
  flex.get_bounds(id, box_min, box_max);
  for(size_t k = 0; k < sorted.size(); k++) {
    for(const float* p : {deformed[k].v0, deformed[k].v1, deformed[k].v2}) {
      for(int c = 0; c < 3; c++) {
        EXPECT_LE(fitted[0].box_min[c], p[c]);
        EXPECT_GE(fitted[0].box_max[c], p[c]);
        EXPECT_LE(box_min.at[c], p[c]);
        EXPECT_GE(box_max.at[c], p[c]);
      }
    }
  }
}

/* the stress of a bicubic layered ANCF shell, a sheet clamped along x = 0
sagging under gravity, computed at its vertices by the CPU
(SceneMesh::flex_direct_stress): opposite on its two faces, largest at the
clamped edge, and colored by the compute shaders as by DeformFlexMesh */
TEST(FlexGpu, DrawsTheBicubicShellsStress) {
  std::unique_ptr<QOffscreenSurface> surface;
  std::unique_ptr<QRhi> rhi = MakeComputeRhi(surface);
  if(!rhi) {
    GTEST_SKIP() << "no OpenGL 4.3 device with compute shaders";
  }
  const std::string path = testing::TempDir() + "/flex_gpu_shell_stress.json";
  {
    std::ofstream file(path);
    file << R"({"model_parameters": {"version": "0.2",
      "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
                "time": "seconds"},
      "gravity": [0, 0, 9.81], "solvers": [{"type": "aba"}],
      "integrators": [{"type": "hht", "time_span": 0.03,
                       "time_step": 0.01}]},
      "assemblies": [{"name": "test", "bodies": [{"name": "sheet",
        "type": "ancf", "element": "layered_shell",
        "interpolation": "bicubic", "density": 1000,
        "youngs_modulus": 1e6, "poisson_ratio": 0.3, "thickness": 0.01,
        "size": [0.2, 0.1], "element_counts": [2, 1], "clamped_edge": "x0",
        "geometry": []}],
      "joints": [{"name": "clamp", "type": "rigid",
                  "parent": [["fixed"], "origin"],
                  "child": [["sheet"], "origin"]}]}]})";
  }
  shift::gui::Simulation simulation;
  simulation.Load(path);
  std::remove(path.c_str());
  ASSERT_EQ(simulation.get_flex_bodies().size(), 1u);
  const int body = simulation.get_flex_bodies()[0];
  ASSERT_TRUE(simulation.has_flex_stresses(body));
  simulation.Run();
  while(simulation.is_computing()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  ASSERT_TRUE(simulation.get_error().empty()) << simulation.get_error();
  simulation.ShowTime(simulation.get_computed_time());
  std::vector<bool> stressed(simulation.get_bodies().size(), false);
  stressed[size_t(body)] = true;
  simulation.set_flex_stresses(stressed, true, 0.0, 0.0);
  simulation.set_flex_stress_quantity(shift::gui::FlexUpdate::Quantity::kXx,
                                      1.0, 4.0);
  std::vector<shift::gui::FlexUpdate> updates;
  simulation.TakeFlexUpdates(updates, true);
  ASSERT_EQ(updates.size(), 1u);
  const shift::gui::FlexUpdate& update = updates[0];
  const shift::gui::SceneMesh& mesh =
    simulation.get_scene().meshes[size_t(update.mesh)];
  EXPECT_EQ(update.stress, shift::gui::FlexUpdate::Stress::kAutomatic);
  ASSERT_EQ(update.stress_coefficients.size(), 6 * mesh.vertices.size());
  std::vector<shift::gui::Vertex> expected;
  const float largest = shift::gui::DeformFlexMesh(mesh, update, expected);
  ASSERT_GT(largest, 0.f);
  /* along the middle of each face: tension on one, compression on the
  other, more of it at the clamp than at the free edge */
  const size_t columns = 9, rows = 5, face = columns * rows;
  for(size_t u = 0; u < columns / 2; u++) {
    const float a = update.stress_coefficients[6 * (u * rows + 2)];
    const float b = update.stress_coefficients[6 * (face + u * rows + 2)];
    EXPECT_LT(a * b, 0.f) << u;
  }
  EXPECT_GT(std::fabs(update.stress_coefficients[6 * 2]),
            2.f * std::fabs(
                    update.stress_coefficients[6 * ((columns - 1) * rows + 2)]));

  shift::gui::FlexGpu flex(rhi.get());
  auto make = [&](QRhiBuffer::UsageFlags usage, size_t bytes) {
    QRhiBuffer* buffer =
      rhi->newBuffer(QRhiBuffer::Static, usage, quint32(bytes));
    buffer->create();
    return std::unique_ptr<QRhiBuffer>(buffer);
  };
  auto vertices = make(QRhiBuffer::VertexBuffer | QRhiBuffer::StorageBuffer,
                       mesh.vertices.size() * sizeof(shift::gui::Vertex));
  auto indices = make(QRhiBuffer::IndexBuffer | QRhiBuffer::StorageBuffer,
                      mesh.indices.size() * sizeof(uint32_t));
  QRhiReadbackResult read_vertices;
  QRhiCommandBuffer* cb = nullptr;
  ASSERT_EQ(rhi->beginOffscreenFrame(&cb), QRhi::FrameOpSuccess);
  QRhiResourceUpdateBatch* batch = rhi->nextResourceUpdateBatch();
  batch->uploadStaticBuffer(vertices.get(), mesh.vertices.data());
  batch->uploadStaticBuffer(indices.get(), mesh.indices.data());
  const int id = flex.Add(mesh, vertices.get(), indices.get(), batch);
  flex.Update(id, mesh, update, batch);
  batch = flex.Deform(cb, batch, false);
  batch->readBackBuffer(vertices.get(), 0, vertices->size(), &read_vertices);
  cb->resourceUpdate(batch);
  ASSERT_EQ(rhi->endOffscreenFrame(), QRhi::FrameOpSuccess);
  const auto drawn = Values<shift::gui::Vertex>(read_vertices);
  ASSERT_EQ(drawn.size(), expected.size());
  for(size_t v = 0; v < drawn.size(); v++) {
    EXPECT_NEAR(drawn[v].uv[0], expected[v].uv[0], 1e-5) << v;
    for(int c = 0; c < 3; c++) {
      EXPECT_NEAR(drawn[v].position[c], expected[v].position[c], 1e-6);
    }
  }
}

/* an ANCF cable falling from horizontal, drawn as a tube whose vertices the
CPU places (SceneMesh::flex_direct): the compute shaders draw it as
DeformFlexMesh does, and each ring of the tube is a circle of the cable's
radius across the cable */
TEST(FlexGpu, DrawsTheCableTube) {
  std::unique_ptr<QOffscreenSurface> surface;
  std::unique_ptr<QRhi> rhi = MakeComputeRhi(surface);
  if(!rhi) {
    GTEST_SKIP() << "no OpenGL 4.3 device with compute shaders";
  }
  const std::string path = testing::TempDir() + "/flex_gpu_cable.json";
  {
    std::ofstream file(path);
    file << R"({"model_parameters": {"version": "0.2",
      "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
                "time": "seconds"},
      "gravity": [0, 0, 9.81], "solvers": [{"type": "rnca"}],
      "integrators": [{"type": "ode113", "time_span": 0.2,
                       "time_step": 0.01}]},
      "assemblies": [{"name": "test", "bodies": [{"name": "hose",
        "type": "ancf", "density": 1150, "youngs_modulus": 5e6,
        "section": {"radius": 0.01}, "path": [[0, 0, 0], [0.5, 0, 0]],
        "element_count": 3, "geometry": []}],
      "joints": [{"name": "clamp", "type": "rigid",
                  "parent": [["fixed"], "origin"],
                  "child": [["hose"], "origin"]}]}]})";
  }
  shift::gui::Simulation simulation;
  simulation.Load(path);
  std::remove(path.c_str());
  ASSERT_EQ(simulation.get_flex_bodies().size(), 1u);
  const int body = simulation.get_flex_bodies()[0];
  EXPECT_TRUE(simulation.is_cable_body(body));
  simulation.Run();
  while(simulation.is_computing()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  ASSERT_TRUE(simulation.get_error().empty()) << simulation.get_error();
  simulation.ShowTime(simulation.get_computed_time());
  std::vector<shift::gui::FlexUpdate> updates;
  simulation.TakeFlexUpdates(updates, true);
  ASSERT_EQ(updates.size(), 1u);
  const shift::gui::FlexUpdate& update = updates[0];
  const shift::gui::SceneMesh& mesh =
    simulation.get_scene().meshes[size_t(update.mesh)];
  ASSERT_TRUE(mesh.flex_direct);
  ASSERT_EQ(update.coefficients.size(), 3 * mesh.vertices.size());
  std::vector<shift::gui::Vertex> expected;
  shift::gui::DeformFlexMesh(mesh, update, expected);

  /* the rings: 8 an element and the last, 16 + 1 vertices each (the last on
  the first); each a circle of radius 0.01 across the line of the ring
  centres */
  const size_t rings = 3 * 8 + 1, row = 17;
  std::vector<ksl_vec3_t> centre(rings, ksl_vec3(0.0, 0.0, 0.0));
  for(size_t r = 0; r < rings; r++) {
    for(size_t k = 0; k < 16; k++) {
      const float* x = expected[r * row + k].position;
      ksl_vec3_t p = ksl_vec3(x[0], x[1], x[2]);
      ksl_axpy_vv(1.0 / 16.0, &p, &centre[r]);
    }
  }
  for(size_t r = 0; r < rings; r++) {
    ksl_vec3_t along;
    ksl_subtract_vv(&centre[std::min(r + 1, rings - 1)],
                    &centre[r == 0 ? 0 : r - 1], &along);
    ksl_vec3_scale(&along, 1.0 / ksl_vec3_l2norm(&along));
    /* the root ring: the clamp holds its tangent along x */
    if(r == 0) {
      along = ksl_vec3(1.0, 0.0, 0.0);
    }
    for(size_t k = 0; k < 16; k++) {
      const float* x = expected[r * row + k].position;
      ksl_vec3_t d = ksl_vec3(x[0], x[1], x[2]);
      ksl_axpy_vv(-1.0, &centre[r], &d);
      EXPECT_NEAR(ksl_vec3_l2norm(&d), 0.01, 1e-5) << r << " " << k;
      /* across the cable, to the error of the chord between rings */
      EXPECT_LT(std::fabs(ksl_dot_vv(&d, &along)), 0.01 * 0.02)
        << r << " " << k;
    }
  }
  /* it fell: the tip well below the root */
  EXPECT_GT(centre[rings - 1].z, 0.05);

  shift::gui::FlexGpu flex(rhi.get());
  auto make = [&](QRhiBuffer::UsageFlags usage, size_t bytes) {
    QRhiBuffer* buffer =
      rhi->newBuffer(QRhiBuffer::Static, usage, quint32(bytes));
    buffer->create();
    return std::unique_ptr<QRhiBuffer>(buffer);
  };
  auto vertices = make(QRhiBuffer::VertexBuffer | QRhiBuffer::StorageBuffer,
                       mesh.vertices.size() * sizeof(shift::gui::Vertex));
  auto indices = make(QRhiBuffer::IndexBuffer | QRhiBuffer::StorageBuffer,
                      mesh.indices.size() * sizeof(uint32_t));
  QRhiReadbackResult read_vertices;
  QRhiCommandBuffer* cb = nullptr;
  ASSERT_EQ(rhi->beginOffscreenFrame(&cb), QRhi::FrameOpSuccess);
  QRhiResourceUpdateBatch* batch = rhi->nextResourceUpdateBatch();
  batch->uploadStaticBuffer(vertices.get(), mesh.vertices.data());
  batch->uploadStaticBuffer(indices.get(), mesh.indices.data());
  const int id = flex.Add(mesh, vertices.get(), indices.get(), batch);
  flex.Update(id, mesh, update, batch);
  batch = flex.Deform(cb, batch, false);
  batch->readBackBuffer(vertices.get(), 0, vertices->size(), &read_vertices);
  cb->resourceUpdate(batch);
  ASSERT_EQ(rhi->endOffscreenFrame(), QRhi::FrameOpSuccess);
  const auto drawn = Values<shift::gui::Vertex>(read_vertices);
  ASSERT_EQ(drawn.size(), expected.size());
  for(size_t v = 0; v < drawn.size(); v++) {
    for(int c = 0; c < 3; c++) {
      EXPECT_NEAR(drawn[v].position[c], expected[v].position[c], 1e-6);
      EXPECT_NEAR(drawn[v].normal[c], expected[v].normal[c], 1e-4);
    }
  }
  /* the instance's box holds the deformed tube */
  ksl_vec3f_t box_min, box_max;
  flex.get_bounds(id, box_min, box_max);
  for(const auto& v : expected) {
    for(int c = 0; c < 3; c++) {
      EXPECT_LE(box_min.at[c], v.position[c]);
      EXPECT_GE(box_max.at[c], v.position[c]);
    }
  }
}

#endif

/* an ANCF shell, a sheet clamped along x = 0 sagging under gravity, is
drawn as two faces a thickness apart about its mid-surface: subdivided four
times along each element, its clamped edge where it was, its free edge
fallen; the GPU deforms it as the CPU does */
/* the layered shell is drawn as the thin shell is, its faces at +-t/2
along its interpolated r_z: they stay a thickness apart (to its small
transverse strain), the clamped edge does not move and the free edge falls */
TEST(FlexGpu, DrawsTheLayeredShell) {
  const std::string path = testing::TempDir() + "/flex_gpu_layered.json";
  {
    std::ofstream file(path);
    file << R"({"model_parameters": {"version": "0.2",
      "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
                "time": "seconds"},
      "gravity": [0, 0, 9.81], "solvers": [{"type": "aba"}],
      "integrators": [{"type": "ode113", "time_span": 0.03,
                       "time_step": 0.01}]},
      "assemblies": [{"name": "test", "bodies": [{"name": "sheet",
        "type": "ancf", "element": "layered_shell", "density": 1000,
        "youngs_modulus": 1e6, "poisson_ratio": 0.3, "thickness": 0.01,
        "size": [0.2, 0.1], "element_counts": [2, 1], "clamped_edge": "x0",
        "geometry": []}],
      "joints": [{"name": "clamp", "type": "rigid",
                  "parent": [["fixed"], "origin"],
                  "child": [["sheet"], "origin"]}]}]})";
  }
  shift::gui::Simulation simulation;
  simulation.Load(path);
  std::remove(path.c_str());
  ASSERT_EQ(simulation.get_flex_bodies().size(), 1u);
  simulation.Run();
  while(simulation.is_computing()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  ASSERT_TRUE(simulation.get_error().empty()) << simulation.get_error();
  simulation.ShowTime(simulation.get_computed_time());
  std::vector<shift::gui::FlexUpdate> updates;
  simulation.TakeFlexUpdates(updates, true);
  ASSERT_EQ(updates.size(), 1u);
  const shift::gui::FlexUpdate& update = updates[0];
  const shift::gui::SceneMesh& mesh =
    simulation.get_scene().meshes[size_t(update.mesh)];
  ASSERT_EQ(update.coefficients.size(), 3 * mesh.vertices.size());
  std::vector<shift::gui::Vertex> expected;
  shift::gui::DeformFlexMesh(mesh, update, expected);
  const size_t columns = 9, rows = 5, face = columns * rows;
  ASSERT_GT(expected.size(), 2 * face);
  double fallen = 0.0;
  for(size_t v = 0; v < face; v++) {
    const float* top = expected[v].position;
    const float* bottom = expected[face + v].position;
    const double gap =
      std::sqrt((top[0] - bottom[0]) * (top[0] - bottom[0]) +
                (top[1] - bottom[1]) * (top[1] - bottom[1]) +
                (top[2] - bottom[2]) * (top[2] - bottom[2]));
    EXPECT_NEAR(gap, 0.01, 1e-4) << v;
    const size_t u = v / rows;
    if(u == 0) {
      for(int c = 0; c < 3; c++) {
        EXPECT_NEAR(update.coefficients[3 * v + size_t(c)], 0.f, 1e-7f) << v;
      }
    }
    if(u == columns - 1) {
      fallen = std::fmax(fallen, 0.5 * (top[2] + bottom[2]));
    }
  }
  EXPECT_GT(fallen, 0.001);
}

TEST(FlexGpu, DrawsTheShell) {
  std::unique_ptr<QOffscreenSurface> surface;
  std::unique_ptr<QRhi> rhi = MakeComputeRhi(surface);
  if(!rhi) {
    GTEST_SKIP() << "no OpenGL 4.3 device with compute shaders";
  }
  const std::string path = testing::TempDir() + "/flex_gpu_shell.json";
  {
    std::ofstream file(path);
    file << R"({"model_parameters": {"version": "0.2",
      "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
                "time": "seconds"},
      "gravity": [0, 0, 9.81], "solvers": [{"type": "aba"}],
      "integrators": [{"type": "ode113", "time_span": 0.05,
                       "time_step": 0.01}]},
      "assemblies": [{"name": "test", "bodies": [{"name": "sheet",
        "type": "ancf", "element": "shell", "density": 1150,
        "youngs_modulus": 5e6, "poisson_ratio": 0.45, "thickness": 0.004,
        "size": [0.2, 0.1], "element_counts": [2, 1], "clamped_edge": "x0",
        "geometry": []}],
      "joints": [{"name": "clamp", "type": "rigid",
                  "parent": [["fixed"], "origin"],
                  "child": [["sheet"], "origin"]}]}]})";
  }
  shift::gui::Simulation simulation;
  simulation.Load(path);
  std::remove(path.c_str());
  ASSERT_EQ(simulation.get_flex_bodies().size(), 1u);
  const int body = simulation.get_flex_bodies()[0];
  EXPECT_TRUE(simulation.is_cable_body(body));
  simulation.Run();
  while(simulation.is_computing()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  ASSERT_TRUE(simulation.get_error().empty()) << simulation.get_error();
  simulation.ShowTime(simulation.get_computed_time());
  std::vector<shift::gui::FlexUpdate> updates;
  simulation.TakeFlexUpdates(updates, true);
  ASSERT_EQ(updates.size(), 1u);
  const shift::gui::FlexUpdate& update = updates[0];
  const shift::gui::SceneMesh& mesh =
    simulation.get_scene().meshes[size_t(update.mesh)];
  ASSERT_TRUE(mesh.flex_direct);
  ASSERT_EQ(update.coefficients.size(), 3 * mesh.vertices.size());
  std::vector<shift::gui::Vertex> expected;
  shift::gui::DeformFlexMesh(mesh, update, expected);

  /* each face: 2 * 4 + 1 columns along x of 1 * 4 + 1 rows along y */
  const size_t columns = 9, rows = 5, face = columns * rows;
  ASSERT_GT(expected.size(), 2 * face);
  double fallen = 0.0;
  for(size_t v = 0; v < face; v++) {
    const float* top = expected[v].position;
    const float* bottom = expected[face + v].position;
    const double gap =
      std::sqrt((top[0] - bottom[0]) * (top[0] - bottom[0]) +
                (top[1] - bottom[1]) * (top[1] - bottom[1]) +
                (top[2] - bottom[2]) * (top[2] - bottom[2]));
    EXPECT_NEAR(gap, 0.004, 1e-6) << v;
    const size_t u = v / rows;
    if(u == 0) {
      for(int c = 0; c < 3; c++) {
        EXPECT_NEAR(update.coefficients[3 * v + size_t(c)], 0.f, 1e-7f) << v;
      }
    }
    if(u == columns - 1) {
      fallen = std::fmax(fallen, 0.5 * (top[2] + bottom[2]));
    }
  }
  EXPECT_GT(fallen, 0.002);

  shift::gui::FlexGpu flex(rhi.get());
  auto make = [&](QRhiBuffer::UsageFlags usage, size_t bytes) {
    QRhiBuffer* buffer =
      rhi->newBuffer(QRhiBuffer::Static, usage, quint32(bytes));
    buffer->create();
    return std::unique_ptr<QRhiBuffer>(buffer);
  };
  auto vertices = make(QRhiBuffer::VertexBuffer | QRhiBuffer::StorageBuffer,
                       mesh.vertices.size() * sizeof(shift::gui::Vertex));
  auto indices = make(QRhiBuffer::IndexBuffer | QRhiBuffer::StorageBuffer,
                      mesh.indices.size() * sizeof(uint32_t));
  QRhiReadbackResult read_vertices;
  QRhiCommandBuffer* cb = nullptr;
  ASSERT_EQ(rhi->beginOffscreenFrame(&cb), QRhi::FrameOpSuccess);
  QRhiResourceUpdateBatch* batch = rhi->nextResourceUpdateBatch();
  batch->uploadStaticBuffer(vertices.get(), mesh.vertices.data());
  batch->uploadStaticBuffer(indices.get(), mesh.indices.data());
  const int id = flex.Add(mesh, vertices.get(), indices.get(), batch);
  flex.Update(id, mesh, update, batch);
  batch = flex.Deform(cb, batch, false);
  batch->readBackBuffer(vertices.get(), 0, vertices->size(), &read_vertices);
  cb->resourceUpdate(batch);
  ASSERT_EQ(rhi->endOffscreenFrame(), QRhi::FrameOpSuccess);
  const auto drawn = Values<shift::gui::Vertex>(read_vertices);
  ASSERT_EQ(drawn.size(), expected.size());
  for(size_t v = 0; v < drawn.size(); v++) {
    for(int c = 0; c < 3; c++) {
      EXPECT_NEAR(drawn[v].position[c], expected[v].position[c], 1e-6);
      EXPECT_NEAR(drawn[v].normal[c], expected[v].normal[c], 1e-4);
    }
  }
}

/* a layered shell's torus at rest, drawn smooth and as its facets: its
faces lie at a +- t/2 from the tube's centre circle; the smooth surface
through the nodes stays on them, the facets do not */
static double TorusDeviation(bool facets) {
  const std::string path = testing::TempDir() + "/flex_gpu_torus.json";
  const double rim = 0.25, a = 0.1, t = 0.01;
  {
    std::ofstream file(path);
    file << std::setprecision(17)
         << R"({"model_parameters": {"version": "0.2",
      "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
                "time": "seconds"},
      "gravity": [0, 0, 0], "solvers": [{"type": "aba"}],
      "integrators": [{"type": "ode113", "time_span": 0.001,
                       "time_step": 0.001}]},
      "assemblies": [{"name": "test", "bodies": [{"name": "torus",
        "type": "ancf", "element": "layered_shell", "density": 1000,
        "youngs_modulus": 1e6, "poisson_ratio": 0.3, "thickness": )"
         << t << R"(, "element_counts": [6, 16], "clamped_edge": "x",
        "surface": {"revolved": {"rim_radius": )"
         << rim << R"(, "profile": [)";
    for(int k = 0; k < 13; k++) {
      const double theta = -0.5 * M_PI + M_PI * k / 12;
      file << (k ? ", " : "") << "[" << a * std::cos(theta) << ", "
           << a * std::sin(theta) << "]";
    }
    file << R"(]}}, "geometry": []}],
      "joints": [{"name": "clamp", "type": "rigid",
                  "parent": [["fixed"], "origin"],
                  "child": [["torus"], "origin"]}]}]})";
  }
  shift::gui::Simulation simulation;
  simulation.set_shell_facets(facets);
  simulation.Load(path);
  std::remove(path.c_str());
  EXPECT_EQ(simulation.get_flex_bodies().size(), 1u);
  double largest = 0.0;
  for(const shift::gui::SceneMesh& mesh : simulation.get_scene().meshes) {
    if(mesh.flex_columns == 0) {
      continue;
    }
    for(const shift::gui::Vertex& v : mesh.vertices) {
      const double rho = std::hypot(v.position[0], v.position[2]);
      const double d = std::hypot(rho - rim, double(v.position[1]));
      largest = std::fmax(
        largest, std::fmin(std::fabs(d - (a + 0.5 * t)),
                           std::fabs(d - (a - 0.5 * t))));
    }
  }
  return largest;
}

TEST(FlexGpu, DrawsTheLayeredShellSmooth) {
  const double facets = TorusDeviation(true);
  const double smooth = TorusDeviation(false);
  /* the facets sag between the nodes, about 3 mm along the profile and
  around, and their faces' offsets along r_z interpolated bilinearly fall
  short; the smooth surface stays within a few tenths of a millimetre */
  EXPECT_GT(facets, 0.005);
  EXPECT_LT(smooth, 0.001);
}
