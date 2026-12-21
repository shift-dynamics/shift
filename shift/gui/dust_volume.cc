#include "shift/gui/dust_volume.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include <QFile>

namespace shift {
namespace gui {

/* as in dust_common.glsl */
static constexpr int kClusterCells = 8;
static constexpr int kViewCells[3] = {240, 136, 128};
static constexpr int kLightCells[3] = {128, 128, 64};
static constexpr int kViewClusters =
  (kViewCells[0] / kClusterCells) * (kViewCells[1] / kClusterCells) *
  (kViewCells[2] / kClusterCells);
static constexpr int kLightClusters =
  (kLightCells[0] / kClusterCells) * (kLightCells[1] / kClusterCells) *
  (kLightCells[2] / kClusterCells);
/* the longest lists of parcels, of both volumes together */
static constexpr size_t kMostIndices = size_t(1) << 21;
/* a parcel ends at so many sigma */
static constexpr float kReach = 2.5f;
static constexpr float kNearest = 0.25f;
static constexpr float kFarthest = 800.f;
/* how far from the camera the dust shades itself (m) */
static constexpr float kShadedDistance = 60.f;

static void Copy(const ksl_vec3f_t& v, float w, float out[4]) {
  out[0] = v.x;
  out[1] = v.y;
  out[2] = v.z;
  out[3] = w;
}

static float Dot(const float row[4], const float p[3]) {
  return row[0] * p[0] + row[1] * p[1] + row[2] * p[2];
}

void DustVolume::Create(QRhi* rhi) {
  Release();
  rhi_ = rhi;
  supported_ = rhi->isFeatureSupported(QRhi::Compute) &&
               rhi->isFeatureSupported(QRhi::ThreeDimensionalTextures);
  uniforms_.reset(rhi->newBuffer(QRhiBuffer::Dynamic,
                                 QRhiBuffer::UniformBuffer,
                                 sizeof(Uniforms)));
  uniforms_->create();
  /* a placeholder, not read without dust */
  for(auto* texture : {&view_cells_, &light_cells_}) {
    QRhiTexture::Flags flags = QRhiTexture::ThreeDimensional;
    if(supported_) {
      flags |= QRhiTexture::UsedWithLoadStore;
    }
    texture->reset(rhi->newTexture(QRhiTexture::RGBA16F, 1, 1, 1, 1, flags));
    (*texture)->create();
  }
  sampler_.reset(rhi->newSampler(
    QRhiSampler::Linear, QRhiSampler::Linear, QRhiSampler::None,
    QRhiSampler::ClampToEdge, QRhiSampler::ClampToEdge,
    QRhiSampler::ClampToEdge));
  sampler_->create();
}

void DustVolume::Release() {
  view_pipeline_.reset();
  light_pipeline_.reset();
  view_bindings_.reset();
  light_bindings_.reset();
  sampler_.reset();
  light_cells_.reset();
  view_cells_.reset();
  indices_.reset();
  clusters_.reset();
  parcels_.reset();
  uniforms_.reset();
  rhi_ = nullptr;
  full_size_ = false;
  filling_ = false;
}

std::array<QRhiShaderResourceBinding, 3>
DustVolume::Bindings(int first,
                     QRhiShaderResourceBinding::StageFlags stages) const {
  return {QRhiShaderResourceBinding::uniformBuffer(first, stages,
                                                   uniforms_.get()),
          QRhiShaderResourceBinding::sampledTexture(
            first + 1, stages, view_cells_.get(), sampler_.get()),
          QRhiShaderResourceBinding::sampledTexture(
            first + 2, stages, light_cells_.get(), sampler_.get())};
}

void DustVolume::CreatePasses() {
  full_size_ = true; /* tried once */
  view_cells_->setPixelSize(QSize(kViewCells[0], kViewCells[1]));
  view_cells_->setDepth(kViewCells[2]);
  light_cells_->setPixelSize(QSize(kLightCells[0], kLightCells[1]));
  light_cells_->setDepth(kLightCells[2]);
  auto storage = [this](std::unique_ptr<QRhiBuffer>& buffer, size_t size) {
    buffer.reset(rhi_->newBuffer(QRhiBuffer::Static,
                                 QRhiBuffer::StorageBuffer, quint32(size)));
    return buffer->create();
  };
  bool ok = view_cells_->create() && light_cells_->create() &&
            storage(parcels_, size_t(Dust::kMostParcels) *
                                sizeof(DustParcel)) &&
            storage(clusters_, size_t(kViewClusters + kLightClusters) * 2 *
                                 sizeof(uint32_t)) &&
            storage(indices_, kMostIndices * sizeof(uint32_t));
  const auto compute = QRhiShaderResourceBinding::ComputeStage;
  auto pass = [&](const char* name, QRhiTexture* cells, bool lit,
                  std::unique_ptr<QRhiShaderResourceBindings>& bindings,
                  std::unique_ptr<QRhiComputePipeline>& pipeline) {
    std::vector<QRhiShaderResourceBinding> list = {
      QRhiShaderResourceBinding::uniformBuffer(0, compute, uniforms_.get()),
      QRhiShaderResourceBinding::bufferLoad(1, compute, parcels_.get()),
      QRhiShaderResourceBinding::bufferLoad(2, compute, clusters_.get()),
      QRhiShaderResourceBinding::bufferLoad(3, compute, indices_.get()),
      QRhiShaderResourceBinding::imageStore(4, compute, cells, 0)};
    if(lit) {
      list.push_back(QRhiShaderResourceBinding::sampledTexture(
        5, compute, light_cells_.get(), sampler_.get()));
    }
    bindings.reset(rhi_->newShaderResourceBindings());
    bindings->setBindings(list.begin(), list.end());
    QFile file(QString(":/shaders/%1.qsb").arg(name));
    if(!bindings->create() || !file.open(QIODevice::ReadOnly)) {
      return false;
    }
    pipeline.reset(rhi_->newComputePipeline());
    pipeline->setShaderStage(
      {QRhiShaderStage::Compute, QShader::fromSerialized(file.readAll())});
    pipeline->setShaderResourceBindings(bindings.get());
    return pipeline->create();
  };
  ok = ok &&
       pass("dust_light.comp", light_cells_.get(), false, light_bindings_,
            light_pipeline_) &&
       pass("dust_view.comp", view_cells_.get(), true, view_bindings_,
            view_pipeline_);
  if(!ok) {
    qWarning("Cannot create the passes that draw dust; it is not drawn");
    supported_ = false;
  }
}

bool DustVolume::ViewRange(const Uniforms& u, const DustParcel& parcel,
                           int range[6]) {
  const float to[3] = {parcel.position[0] - u.camera[0],
                       parcel.position[1] - u.camera[1],
                       parcel.position[2] - u.camera[2]};
  const float reach = kReach * parcel.sigma;
  const float z = Dot(u.forward, to);
  const float near = u.forward[3];
  if(z + reach <= near) {
    return false;
  }
  const float z0 = std::max(z - reach, near), z1 = z + reach;
  const float* axes[2] = {u.right, u.up};
  for(int k = 0; k < 2; k++) {
    /* the box about the sphere, across the view */
    const float x = Dot(axes[k], to);
    const float a = x - reach, b = x + reach;
    const float low = (a < 0.f ? a / z0 : a / z1) / axes[k][3];
    const float high = (b > 0.f ? b / z0 : b / z1) / axes[k][3];
    const int count = kViewCells[k] / kClusterCells;
    if(low >= 1.f || high <= -1.f) {
      return false;
    }
    range[2 * k] = std::clamp(int(std::floor((0.5f * low + 0.5f) * count)),
                              0, count - 1);
    range[2 * k + 1] = std::clamp(
      int(std::floor((0.5f * high + 0.5f) * count)), 0, count - 1);
  }
  const int count = kViewCells[2] / kClusterCells;
  const float scale = float(count) / u.depth[0];
  range[4] =
    std::clamp(int(std::floor(scale * std::log(z0 / near))), 0, count - 1);
  range[5] =
    std::clamp(int(std::floor(scale * std::log(z1 / near))), 0, count - 1);
  return z0 < near * std::exp(u.depth[0]);
}

bool DustVolume::LightRange(const Uniforms& u, const DustParcel& parcel,
                            int range[6]) {
  const float* rows[3] = {u.light_u, u.light_v, u.light_w};
  for(int k = 0; k < 3; k++) {
    const float scale = std::sqrt(Dot(rows[k], rows[k]));
    const float c = Dot(rows[k], parcel.position) + rows[k][3];
    const float reach = kReach * parcel.sigma * scale;
    if(!(c + reach > 0.f) || !(c - reach < 1.f)) {
      return false;
    }
    const int count = kLightCells[k] / kClusterCells;
    range[2 * k] =
      std::clamp(int(std::floor((c - reach) * count)), 0, count - 1);
    range[2 * k + 1] =
      std::clamp(int(std::floor((c + reach) * count)), 0, count - 1);
  }
  return true;
}

void DustVolume::MakeLists(const Uniforms& u,
                           const std::vector<DustParcel>& parcels,
                           Lists& lists) {
  lists.clusters.assign(size_t(kViewClusters + kLightClusters) * 2, 0u);
  /* each parcel's clusters: counted, then listed */
  auto visit = [&](auto&& each) {
    int range[6];
    for(size_t i = 0; i < parcels.size(); i++) {
      for(int volume = 0; volume < 2; volume++) {
        const bool light = volume == 1;
        if(!(light ? LightRange(u, parcels[i], range)
                   : ViewRange(u, parcels[i], range))) {
          continue;
        }
        const int* cells = light ? kLightCells : kViewCells;
        const int nx = cells[0] / kClusterCells, ny = cells[1] / kClusterCells;
        for(int z = range[4]; z <= range[5]; z++) {
          for(int y = range[2]; y <= range[3]; y++) {
            for(int x = range[0]; x <= range[1]; x++) {
              each(uint32_t(i), size_t((light ? kViewClusters : 0) + x +
                                       nx * (y + ny * z)));
            }
          }
        }
      }
    }
  };
  visit([&](uint32_t, size_t cluster) { lists.clusters[2 * cluster + 1]++; });
  size_t total = 0;
  for(size_t c = 0; c < lists.clusters.size() / 2; c++) {
    const size_t count = std::min<size_t>(lists.clusters[2 * c + 1],
                                          kMostIndices - total);
    lists.clusters[2 * c] = uint32_t(total);
    lists.clusters[2 * c + 1] = uint32_t(count);
    total += count;
  }
  lists.indices.resize(std::max<size_t>(total, 1));
  std::vector<uint32_t> filled(lists.clusters.size() / 2, 0u);
  visit([&](uint32_t parcel, size_t cluster) {
    if(filled[cluster] < lists.clusters[2 * cluster + 1]) {
      lists.indices[lists.clusters[2 * cluster] + filled[cluster]++] = parcel;
    }
  });
}

void DustVolume::Update(QRhiResourceUpdateBatch* batch, const View& view,
                        const std::vector<DustParcel>& parcels) {
  filling_ = false;
  if(!uniforms_) {
    return;
  }
  Uniforms u{};
  /* none of the dust in view: no dust */
  const Camera& camera = *view.camera;
  const ksl_vec3f_t eye = camera.get_position();
  const ksl_vec3f_t forward = camera.get_forward();
  Copy(eye, 0.f, u.camera);
  u.counts[0] = int(std::min<size_t>(view.flames.size(), Flames::kMost));
  std::copy(view.flames.begin(), view.flames.begin() + u.counts[0], u.flames);
  u.counts[1] = int(std::min<size_t>(view.shells.size(), kMostShells));
  for(int i = 0; i < u.counts[1]; i++) {
    const auto& [shell, pose] = view.shells[size_t(i)];
    const ksl_vec3f_t* axes[3] = {&pose.R.v0, &pose.R.v1, &pose.R.v2};
    for(int k = 0; k < 3; k++) {
      Copy(*axes[k], -ksl_dot_vvf(axes[k], &pose.t), u.shells[i].rows[k]);
    }
    for(int k = 0; k < DustShell::kAxes; k++) {
      u.shells[i].planes[k / 2][2 * (k % 2)] = shell.low[k];
      u.shells[i].planes[k / 2][2 * (k % 2) + 1] = shell.high[k];
    }
  }
  float nearest = kFarthest, farthest = 0.f, closest = kFarthest;
  for(const DustParcel& p : parcels) {
    const ksl_vec3f_t position =
      ksl_vec3f(p.position[0], p.position[1], p.position[2]);
    ksl_vec3f_t to;
    ksl_subtract_vvf(&position, &eye, &to);
    const float z = ksl_dot_vvf(&to, &forward);
    const float reach = kReach * p.sigma;
    if(z + reach > kNearest) {
      nearest = std::min(nearest, z - reach);
      farthest = std::max(farthest, z + reach);
    }
    closest = std::min(closest, ksl_vec3f_l2norm(&to));
  }
  if(supported_ && farthest > kNearest && !full_size_) {
    CreatePasses();
  }
  if(supported_ && farthest > kNearest && nearest < kFarthest) {
    filling_ = true;
    nearest = std::max(nearest, kNearest);
    farthest = std::clamp(farthest, 2.f * nearest, 2.f * kFarthest);
    const float tangent =
      std::tan(0.5f * camera.get_fov_y() * float(M_PI) / 180.f);
    Copy(eye, 1.f, u.camera);
    Copy(camera.get_right(), tangent * view.aspect, u.right);
    Copy(camera.get_up(), tangent, u.up);
    Copy(forward, nearest, u.forward);
    u.depth[0] = std::log(farthest / nearest);
    /* a box along the sun about the dust near the camera */
    const ksl_vec3f_t& w = view.sun_direction;
    const ksl_vec3f_t axis = std::fabs(w.z) < 0.9f
                               ? ksl_vec3f(0.f, 0.f, 1.f)
                               : ksl_vec3f(1.f, 0.f, 0.f);
    ksl_vec3f_t a, b;
    ksl_cross_vvf(&axis, &w, &a);
    ksl_vec3f_normalize(&a);
    ksl_cross_vvf(&w, &a, &b);
    const ksl_vec3f_t* axes[3] = {&a, &b, &w};
    float low[3] = {1e30f, 1e30f, 1e30f}, high[3] = {-1e30f, -1e30f, -1e30f};
    for(const DustParcel& p : parcels) {
      const ksl_vec3f_t position =
        ksl_vec3f(p.position[0], p.position[1], p.position[2]);
      ksl_vec3f_t to;
      ksl_subtract_vvf(&position, &eye, &to);
      if(ksl_vec3f_l2norm(&to) > std::max(kShadedDistance, 2.f * closest)) {
        continue;
      }
      for(int k = 0; k < 3; k++) {
        const float c = ksl_dot_vvf(axes[k], &position);
        low[k] = std::min(low[k], c - kReach * p.sigma);
        high[k] = std::max(high[k], c + kReach * p.sigma);
      }
    }
    float* rows[3] = {u.light_u, u.light_v, u.light_w};
    float cell = 1.f;
    for(int k = 0; k < 3; k++) {
      const float size = std::max(high[k] - low[k], 0.1f);
      ksl_vec3f_t row = *axes[k];
      ksl_vec3f_scale(&row, 1.f / size);
      Copy(row, -low[k] / size, rows[k]);
      cell = size / float(kLightCells[2]);
    }
    Copy(w, cell, u.sun);
    Copy(view.sun_light, 0.f, u.sun_light);
    Copy(view.sky_light, 0.f, u.sky_light);
    Copy(view.ground_light, 0.f, u.ground_light);
    MakeLists(u, parcels, lists_);
    const size_t count =
      std::min<size_t>(parcels.size(), size_t(Dust::kMostParcels));
    batch->uploadStaticBuffer(parcels_.get(), 0,
                              quint32(count * sizeof(DustParcel)),
                              parcels.data());
    batch->uploadStaticBuffer(
      clusters_.get(), 0, quint32(lists_.clusters.size() * sizeof(uint32_t)),
      lists_.clusters.data());
    batch->uploadStaticBuffer(
      indices_.get(), 0, quint32(lists_.indices.size() * sizeof(uint32_t)),
      lists_.indices.data());
  }
  batch->updateDynamicBuffer(uniforms_.get(), 0, sizeof(u), &u);
}

QRhiResourceUpdateBatch* DustVolume::Fill(QRhiCommandBuffer* cb,
                                          QRhiResourceUpdateBatch* batch) {
  if(!filling_) {
    return batch;
  }
  cb->beginComputePass(batch);
  cb->setComputePipeline(light_pipeline_.get());
  cb->setShaderResources(light_bindings_.get());
  cb->dispatch(kLightCells[0] / 8, kLightCells[1] / 8, 1);
  cb->endComputePass();
  cb->beginComputePass();
  cb->setComputePipeline(view_pipeline_.get());
  cb->setShaderResources(view_bindings_.get());
  cb->dispatch(kViewCells[0] / 8, kViewCells[1] / 8, 1);
  cb->endComputePass();
  return rhi_->nextResourceUpdateBatch();
}

} // namespace gui
} // namespace shift
