#include "shift/gui/wet_surfaces.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "ksl/SE3.h"
#include "ksl/matrix.h"
#include "shift/gui/flex_gpu.h"

namespace shift {
namespace gui {

/* WetUniforms of wet_touch.comp and wet_update.comp */
struct WetUniforms {
  int32_t control[4];
};

static_assert(sizeof(WetSurfaces::Grid) == 160);
static_assert(sizeof(WetSurfaces::Header) == 80);

WetSurfaces::WetSurfaces(QRhi* rhi) : rhi_(rhi) {
  MakeBuffers();
}

WetSurfaces::~WetSurfaces() = default;

void WetSurfaces::MakeBuffers() {
  auto storage = [this](std::unique_ptr<QRhiBuffer>& buffer, size_t bytes) {
    buffer.reset(rhi_->newBuffer(QRhiBuffer::Static,
                                 QRhiBuffer::StorageBuffer,
                                 quint32(std::max<size_t>(bytes, 16))));
    buffer->create();
  };
  storage(grid_buffer_, sizeof(Header) + std::max<size_t>(grids_.size(), 1) *
                                           sizeof(Grid));
  storage(cell_buffer_, size_t(std::max(cell_count_, 1)) * 8);
  storage(touch_buffer_, size_t(std::max(cell_count_, 1)) * 4);
  if(!no_centers_) {
    storage(no_centers_, 16);
  }
  if(!update_ubo_) {
    update_ubo_.reset(rhi_->newBuffer(QRhiBuffer::Dynamic,
                                      QRhiBuffer::UniformBuffer,
                                      sizeof(WetUniforms)));
    update_ubo_->create();
  }
  const auto compute = QRhiShaderResourceBinding::ComputeStage;
  update_bindings_.reset(rhi_->newShaderResourceBindings());
  update_bindings_->setBindings(
    {QRhiShaderResourceBinding::uniformBuffer(0, compute, update_ubo_.get()),
     QRhiShaderResourceBinding::bufferLoad(1, compute, grid_buffer_.get()),
     QRhiShaderResourceBinding::bufferLoadStore(2, compute,
                                                cell_buffer_.get()),
     QRhiShaderResourceBinding::bufferLoadStore(3, compute,
                                                touch_buffer_.get()),
     QRhiShaderResourceBinding::bufferLoad(4, compute, no_centers_.get())});
  update_bindings_->create();
  source_bindings_.clear();
}

bool WetSurfaces::MakePipelines() {
  if(touch_pipeline_ && update_pipeline_) {
    return true;
  }
  auto make = [this](const char* shader) {
    std::unique_ptr<QRhiComputePipeline> pipeline(
      rhi_->newComputePipeline());
    pipeline->setShaderStage({QRhiShaderStage::Compute, LoadShader(shader)});
    pipeline->setShaderResourceBindings(update_bindings_.get());
    if(!pipeline->create()) {
      pipeline.reset();
    }
    return pipeline;
  };
  touch_pipeline_ = make("wet_touch.comp.qsb");
  update_pipeline_ = make("wet_update.comp.qsb");
  return touch_pipeline_ && update_pipeline_;
}

void WetSurfaces::Build(const Scene& scene, QRhiResourceUpdateBatch* batch) {
  bool liquid = false;
  for(const SceneParticles& particles : scene.particles) {
    liquid = liquid || particles.liquid;
  }
  std::vector<int> bodies;
  std::vector<ksl_vec3f_t> box_min, box_max;
  if(liquid) {
    // the box of each moving body's meshes, in its coordinates
    std::vector<int> slot(size_t(std::max(scene.body_count, 0)), -1);
    for(const SceneInstance& instance : scene.instances) {
      const int body = instance.body_index;
      if(body <= 0 || body >= scene.body_count ||
         instance.mesh_index < 0 ||
         size_t(instance.mesh_index) >= scene.meshes.size()) {
        continue;
      }
      const SceneMesh& mesh = scene.meshes[size_t(instance.mesh_index)];
      if(mesh.vertices.empty()) {
        continue;
      }
      if(slot[size_t(body)] < 0) {
        slot[size_t(body)] = int(bodies.size());
        bodies.push_back(body);
        box_min.push_back(ksl_vec3f(1e30f, 1e30f, 1e30f));
        box_max.push_back(ksl_vec3f(-1e30f, -1e30f, -1e30f));
      }
      const size_t k = size_t(slot[size_t(body)]);
      for(const Vertex& vertex : mesh.vertices) {
        const ksl_vec3f_t local =
          ksl_vec3f(instance.scale * vertex.position[0],
                    instance.scale * vertex.position[1],
                    instance.scale * vertex.position[2]);
        ksl_vec3f_t p;
        ksl_product_dvf(&instance.placement, &local, &p);
        for(int c = 0; c < 3; c++) {
          box_min[k].at[c] = std::min(box_min[k].at[c], p.at[c]);
          box_max[k].at[c] = std::max(box_max[k].at[c], p.at[c]);
        }
      }
    }
  }
  Build(bodies, box_min, box_max, batch);
}

void WetSurfaces::Build(const std::vector<int>& bodies,
                        const std::vector<ksl_vec3f_t>& box_min,
                        const std::vector<ksl_vec3f_t>& box_max,
                        QRhiResourceUpdateBatch* batch) {
  grids_.clear();
  grid_bodies_.clear();
  grid_of_body_.clear();
  origins_.clear();
  cell_count_ = 0;
  known_ = false;
  last_poses_.clear();
  // the cells of all at kCellSize, larger if there would be too many
  double volume = 0.0;
  for(size_t k = 0; k < bodies.size() && k < size_t(kMaxGrids); k++) {
    if(bodies[k] < 0) {
      continue;
    }
    double v = 1.0;
    for(int c = 0; c < 3; c++) {
      v *= double(box_max[k].at[c] - box_min[k].at[c]) + 4.0 * kCellSize;
    }
    volume += v;
  }
  float cell = kCellSize;
  const double cells = volume / (double(cell) * cell * cell);
  if(cells > double(kMaxCells)) {
    cell *= float(std::cbrt(cells / double(kMaxCells)));
  }
  for(size_t k = 0; k < bodies.size() && k < size_t(kMaxGrids); k++) {
    const int body = bodies[k];
    if(body < 0) {
      continue;
    }
    Grid grid = {};
    // two cells about the box, where the particles next to the surface
    // are
    long long count = 1;
    ksl_vec3f_t origin;
    for(int c = 0; c < 3; c++) {
      origin.at[c] = box_min[k].at[c] - 2.f * cell;
      const float extent = box_max[k].at[c] - box_min[k].at[c] + 4.f * cell;
      grid.dims[c] = std::max(1, int(std::ceil(extent / cell)));
      count *= grid.dims[c];
    }
    grid.dims[3] = cell_count_;
    grid.params[0] = cell;
    grid.params[1] = 1.f;
    // cell coordinates (p_body - origin) / cell (Update)
    origins_.push_back(origin);
    cell_count_ += int(count);
    if(size_t(body) >= grid_of_body_.size()) {
      grid_of_body_.resize(size_t(body) + 1, -1);
    }
    grid_of_body_[size_t(body)] = int(grids_.size());
    grids_.push_back(grid);
    grid_bodies_.push_back(body);
  }
  MakeBuffers();
  if(cell_count_ > 0) {
    std::vector<float> dry(size_t(cell_count_) * 2);
    for(size_t c = 0; c < dry.size(); c += 2) {
      dry[c] = 0.f;
      dry[c + 1] = 1e6f;
    }
    batch->uploadStaticBuffer(cell_buffer_.get(), 0,
                              quint32(dry.size() * sizeof(float)),
                              dry.data());
    const std::vector<uint32_t> zero(size_t(cell_count_), 0u);
    batch->uploadStaticBuffer(touch_buffer_.get(), 0,
                              quint32(zero.size() * sizeof(uint32_t)),
                              zero.data());
  }
}

void WetSurfaces::set_still_water(bool still, float level,
                                  const float extent[4], const float box[4]) {
  header_.still[0] = level;
  header_.still[1] = still ? 1.f : 0.f;
  for(int c = 0; c < 4; c++) {
    header_.still_extent[c] = still ? extent[c] : 0.f;
    header_.still_box[c] = still ? box[c] : 0.f;
  }
}

QRhiResourceUpdateBatch* WetSurfaces::Update(
  QRhiCommandBuffer* cb, QRhiResourceUpdateBatch* batch, double time,
  const std::vector<ksl_SE3f_t>& poses, const std::vector<Source>& sources,
  float spacing) {
  if(grids_.empty() || (known_ && time == last_time_) || !MakePipelines()) {
    return batch;
  }
  const bool reset = !known_ || time < last_time_;
  const double dt = reset ? 0.0 : time - last_time_;
  // each grid where its body is, and how fast its time passes: faster as
  // the body moves through the air
  for(size_t g = 0; g < grids_.size(); g++) {
    Grid& grid = grids_[g];
    const int body = grid_bodies_[g];
    ksl_SE3f_t pose;
    std::memset(&pose, 0, sizeof(pose));
    pose.at[0][0] = pose.at[1][1] = pose.at[2][2] = 1.f;
    if(size_t(body) < poses.size()) {
      pose = poses[size_t(body)];
    }
    float speed = 0.f;
    if(!reset && dt > 0.0 && size_t(body) < last_poses_.size()) {
      const ksl_vec3f_t& a = last_poses_[size_t(body)].t;
      speed = float(std::sqrt(double(pose.t.x - a.x) * (pose.t.x - a.x) +
                              double(pose.t.y - a.y) * (pose.t.y - a.y) +
                              double(pose.t.z - a.z) * (pose.t.z - a.z)) /
                    dt);
    }
    grid.params[1] = 1.f + speed / kAirSpeed;
    const float cell = grid.params[0];
    const ksl_vec3f_t& origin = origins_[g];
    // grid to body: p = origin + cell q; grid to world: pose of that
    ksl_SE3f_t to_body;
    std::memset(&to_body, 0, sizeof(to_body));
    for(int c = 0; c < 3; c++) {
      to_body.at[c][c] = cell;
      to_body.at[3][c] = origin.at[c];
    }
    ksl_SE3f_t to_world;
    ksl_product_ddf(&pose, &to_body, &to_world);
    // its inverse, the scale undone: R^T / cell and -(R^T t) / cell
    ksl_SE3f_t inverse;
    ksl_SE3f_inverted(&pose, &inverse);
    ksl_SE3f_t from_body;
    std::memset(&from_body, 0, sizeof(from_body));
    for(int c = 0; c < 3; c++) {
      from_body.at[c][c] = 1.f / cell;
      from_body.at[3][c] = -origin.at[c] / cell;
    }
    ksl_SE3f_t to_grid;
    ksl_product_ddf(&from_body, &inverse, &to_grid);
    ksl_mat4x4f_t m;
    ksl_SE3f_toMat4x4f(&to_world, &m);
    std::memcpy(grid.grid_to_world, m.as_array, sizeof(grid.grid_to_world));
    ksl_SE3f_toMat4x4f(&to_grid, &m);
    std::memcpy(grid.world_to_grid, m.as_array, sizeof(grid.world_to_grid));
  }
  header_.times[0] = kRunOffTime * drying_scale_;
  header_.times[1] = kEvaporationTime * drying_scale_;
  header_.times[2] = float(grids_.size());
  header_.times[3] = reset ? 1.f : 0.f;
  header_.frame[0] = float(dt);
  header_.frame[1] = 2.f * spacing;
  header_.frame[2] = float(cell_count_);
  std::vector<char> bytes(sizeof(Header) + grids_.size() * sizeof(Grid));
  std::memcpy(bytes.data(), &header_, sizeof(Header));
  std::memcpy(bytes.data() + sizeof(Header), grids_.data(),
              grids_.size() * sizeof(Grid));
  if(!batch) {
    batch = rhi_->nextResourceUpdateBatch();
  }
  batch->uploadStaticBuffer(grid_buffer_.get(), 0, quint32(bytes.size()),
                            bytes.data());

  auto pass = [&](QRhiComputePipeline* pipeline,
                  QRhiShaderResourceBindings* bindings, uint32_t threads) {
    cb->beginComputePass(batch);
    batch = nullptr;
    cb->setComputePipeline(pipeline);
    cb->setShaderResources(bindings);
    cb->dispatch(int(std::max<uint32_t>((threads + 255u) / 256u, 1u)), 1, 1);
    cb->endComputePass();
  };
  // the liquids' particles mark the cells they reach
  const auto compute = QRhiShaderResourceBinding::ComputeStage;
  if(source_bindings_.size() < sources.size()) {
    source_bindings_.resize(sources.size());
  }
  for(size_t s = 0; s < sources.size(); s++) {
    const Source& source = sources[s];
    if(!source.centers || source.count == 0) {
      continue;
    }
    SourceBindings& own = source_bindings_[s];
    if(!own.ubo) {
      own.ubo.reset(rhi_->newBuffer(QRhiBuffer::Dynamic,
                                    QRhiBuffer::UniformBuffer,
                                    sizeof(WetUniforms)));
      own.ubo->create();
    }
    if(!own.bindings || own.centers != source.centers) {
      own.bindings.reset(rhi_->newShaderResourceBindings());
      own.bindings->setBindings(
        {QRhiShaderResourceBinding::uniformBuffer(0, compute, own.ubo.get()),
         QRhiShaderResourceBinding::bufferLoad(1, compute, grid_buffer_.get()),
         QRhiShaderResourceBinding::bufferLoadStore(2, compute,
                                                    cell_buffer_.get()),
         QRhiShaderResourceBinding::bufferLoadStore(3, compute,
                                                    touch_buffer_.get()),
         QRhiShaderResourceBinding::bufferLoad(4, compute, source.centers)});
      own.bindings->create();
      own.centers = source.centers;
    }
    const WetUniforms uniforms = {{int32_t(source.count), 0, 0, 0}};
    if(!batch) {
      batch = rhi_->nextResourceUpdateBatch();
    }
    batch->updateDynamicBuffer(own.ubo.get(), 0, sizeof(uniforms), &uniforms);
    pass(touch_pipeline_.get(), own.bindings.get(), source.count);
  }
  // the cells soaked or drier
  if(!batch) {
    batch = rhi_->nextResourceUpdateBatch();
  }
  const WetUniforms none = {{0, 0, 0, 0}};
  batch->updateDynamicBuffer(update_ubo_.get(), 0, sizeof(none), &none);
  pass(update_pipeline_.get(), update_bindings_.get(),
       uint32_t(cell_count_));
  known_ = true;
  last_time_ = time;
  last_poses_ = poses;
  return rhi_->nextResourceUpdateBatch();
}

} // namespace gui
} // namespace shift
