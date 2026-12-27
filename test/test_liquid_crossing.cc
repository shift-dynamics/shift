/* where the ray tracer's rays meet the surface of a liquid (LiquidCrossing
of liquid.glsl), run on an OpenGL device without a window
(test_liquid_crossing.comp): a flat pool filling a grid of voxels far from
the origin, as a river's is in a scene, seen from a camera far from it.
Every ray aimed at the surface meets it where it crosses the plane of the
surface: the search steps past the side of each brick of the grid
by more than a float resolves at its distance along the ray. Skipped where
there is no OpenGL 4.3 device. */

#include <gtest/gtest.h>

#include <QGuiApplication>
#include <QOffscreenSurface>
#include <QSurfaceFormat>
#include <rhi/qrhi.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <vector>

#include "shift/gui/flex_gpu.h"

namespace shift {
namespace test {

/* the uniforms of test_liquid_crossing.comp, the part of raytrace.comp's
that liquid.glsl reads, and the count of the rays */
struct LiquidCrossingUniforms {
  float section[4];
  float liquid_box[4];
  int32_t liquid_dims[4];
  int32_t liquid_bricks[4];
  float liquid_optics[4];
  float liquid_absorption[4];
  float caustic_grid[4];
  int32_t liquid_control[4];
  float still_water[4];
  float still_extent[4];
  float still_box[4];
  float wave_grid[4];
  float wave_dims[4];
  float caustic_area[4];
  float sun_direction[4];
  float sun_color[4];
  int32_t rays[4];
};

class LiquidCrossing : public testing::Test {
 protected:
  /* voxels of half the spacing of a river's particles (0.065 m), bricks
  of 8^3 of them (kLiquidBrick of viewport.cc) */
  static constexpr float kVoxel = 0.0325f;
  static constexpr int kBrick = 8;
  static constexpr int kDims[3] = {64, 64, 16};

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

  void SetUp() override {
    EnsureGuiApplication();
    QSurfaceFormat format;
    format.setVersion(4, 3);
    format.setProfile(QSurfaceFormat::CoreProfile);
    surface_.reset(QRhiGles2InitParams::newFallbackSurface(format));
    QRhiGles2InitParams params;
    params.format = format;
    params.fallbackSurface = surface_.get();
    rhi_.reset(QRhi::create(QRhi::OpenGLES2, &params));
    if(!rhi_ || !rhi_->isFeatureSupported(QRhi::Compute) ||
       !rhi_->isFeatureSupported(QRhi::ReadBackNonUniformBuffer)) {
      GTEST_SKIP() << "no OpenGL 4.3 device with compute shaders";
    }
  }

  /* the field of a pool whose surface is the plane z = level (z down),
  phi = 1/2 + (z - level) / (2 dx) clamped to 0 and 1 at the voxels'
  centres, which its trilinear interpolant keeps as a plane; and each
  brick's bounds, as liquid_bricks.comp takes them: the least and the
  greatest of the voxels from one before the brick to one past it, and
  sqrt(3) times the greatest difference of neighbours over dx */
  void BuildPool(const float corner[3], float level) {
    for(int a = 0; a < 3; a++) {
      u_.liquid_box[a] = corner[a];
      u_.liquid_dims[a] = kDims[a];
      u_.liquid_bricks[a] = (kDims[a] + kBrick - 1) / kBrick;
    }
    u_.liquid_box[3] = kVoxel;
    u_.liquid_bricks[3] = kBrick;
    u_.liquid_optics[0] = 1.333f;
    field_.resize(size_t(kDims[0]) * kDims[1] * kDims[2]);
    for(int k = 0; k < kDims[2]; k++) {
      const float z = corner[2] + (k + 0.5f) * kVoxel;
      const float phi =
        std::clamp(0.5f + (z - level) / (2.f * kVoxel), 0.f, 1.f);
      for(int j = 0; j < kDims[1]; j++) {
        for(int i = 0; i < kDims[0]; i++) {
          field_[size_t(i + kDims[0] * (j + kDims[1] * k))] = phi;
        }
      }
    }
    const int* n = u_.liquid_bricks;
    bricks_.assign(size_t(n[0]) * n[1] * n[2] * 4, 0.f);
    for(int bz = 0; bz < n[2]; bz++) {
      for(int by = 0; by < n[1]; by++) {
        for(int bx = 0; bx < n[0]; bx++) {
          const int b[3] = {bx, by, bz};
          float least = 1e30f, most = -1e30f, steepest = 0.f;
          int first[3], last[3];
          for(int a = 0; a < 3; a++) {
            first[a] = b[a] * kBrick - 1;
            last[a] = b[a] * kBrick + kBrick;
          }
          for(int k = first[2]; k <= last[2]; k++) {
            for(int j = first[1]; j <= last[1]; j++) {
              for(int i = first[0]; i <= last[0]; i++) {
                const float f = Voxel(i, j, k);
                least = std::min(least, f);
                most = std::max(most, f);
                if(i < last[0]) {
                  steepest =
                    std::max(steepest, std::abs(Voxel(i + 1, j, k) - f));
                }
                if(j < last[1]) {
                  steepest =
                    std::max(steepest, std::abs(Voxel(i, j + 1, k) - f));
                }
                if(k < last[2]) {
                  steepest =
                    std::max(steepest, std::abs(Voxel(i, j, k + 1) - f));
                }
              }
            }
          }
          float* out = &bricks_[size_t(bx + n[0] * (by + n[1] * bz)) * 4];
          out[0] = least;
          out[1] = most;
          out[2] = std::sqrt(3.f) * steepest / kVoxel;
        }
      }
    }
  }

  /* beyond the grid the field is 0: no still water around it */
  float Voxel(int i, int j, int k) const {
    if(i < 0 || j < 0 || k < 0 || i >= kDims[0] || j >= kDims[1] ||
       k >= kDims[2]) {
      return 0.f;
    }
    return field_[size_t(i + kDims[0] * (j + kDims[1] * k))];
  }

  /* LiquidCrossing along each ray (origin, t1; direction): crossed and t
  for each */
  void Cross(std::vector<float>& rays, std::vector<float>& results) {
    const int count = int(rays.size() / 8);
    u_.rays[0] = count;
    std::vector<float> buffer(size_t(count) * 12, 0.f);
    for(int r = 0; r < count; r++) {
      std::copy(rays.begin() + 8 * r, rays.begin() + 8 * r + 8,
                buffer.begin() + 12 * r);
    }
    auto make = [this](QRhiBuffer::UsageFlags usage, size_t bytes,
                       QRhiBuffer::Type type = QRhiBuffer::Static) {
      std::unique_ptr<QRhiBuffer> b(
        rhi_->newBuffer(type, usage, quint32(bytes)));
      EXPECT_TRUE(b->create());
      return b;
    };
    auto ubo = make(QRhiBuffer::UniformBuffer, sizeof(u_),
                    QRhiBuffer::Dynamic);
    auto ray_buffer = make(QRhiBuffer::StorageBuffer, buffer.size() * 4);
    auto field = make(QRhiBuffer::StorageBuffer, field_.size() * 4);
    auto bricks = make(QRhiBuffer::StorageBuffer, bricks_.size() * 4);
    auto caustics = make(QRhiBuffer::StorageBuffer, 16);
    auto waves = make(QRhiBuffer::StorageBuffer, 16);
    const auto compute = QRhiShaderResourceBinding::ComputeStage;
    std::unique_ptr<QRhiShaderResourceBindings> bindings(
      rhi_->newShaderResourceBindings());
    bindings->setBindings(
      {QRhiShaderResourceBinding::uniformBuffer(0, compute, ubo.get()),
       QRhiShaderResourceBinding::bufferLoadStore(1, compute, ray_buffer.get()),
       QRhiShaderResourceBinding::bufferLoad(32, compute, field.get()),
       QRhiShaderResourceBinding::bufferLoad(33, compute, bricks.get()),
       QRhiShaderResourceBinding::bufferLoadStore(34, compute, caustics.get()),
       QRhiShaderResourceBinding::bufferLoad(37, compute, waves.get())});
    ASSERT_TRUE(bindings->create());
    std::unique_ptr<QRhiComputePipeline> pipeline(rhi_->newComputePipeline());
    pipeline->setShaderStage(
      {QRhiShaderStage::Compute,
       shift::gui::LoadShader("test_liquid_crossing.comp.qsb")});
    pipeline->setShaderResourceBindings(bindings.get());
    ASSERT_TRUE(pipeline->create());

    const std::vector<float> zeros(4, 0.f);
    QRhiReadbackResult read;
    QRhiCommandBuffer* cb = nullptr;
    ASSERT_EQ(rhi_->beginOffscreenFrame(&cb), QRhi::FrameOpSuccess);
    QRhiResourceUpdateBatch* batch = rhi_->nextResourceUpdateBatch();
    batch->updateDynamicBuffer(ubo.get(), 0, sizeof(u_), &u_);
    batch->uploadStaticBuffer(ray_buffer.get(), buffer.data());
    batch->uploadStaticBuffer(field.get(), field_.data());
    batch->uploadStaticBuffer(bricks.get(), bricks_.data());
    batch->uploadStaticBuffer(caustics.get(), zeros.data());
    batch->uploadStaticBuffer(waves.get(), zeros.data());
    cb->beginComputePass(batch);
    cb->setComputePipeline(pipeline.get());
    cb->setShaderResources(bindings.get());
    cb->dispatch((count + 63) / 64, 1, 1);
    cb->endComputePass();
    batch = rhi_->nextResourceUpdateBatch();
    batch->readBackBuffer(ray_buffer.get(), 0, ray_buffer->size(), &read);
    cb->resourceUpdate(batch);
    ASSERT_EQ(rhi_->endOffscreenFrame(), QRhi::FrameOpSuccess);
    std::memcpy(buffer.data(), read.data.constData(), buffer.size() * 4);
    results.resize(size_t(count) * 2);
    for(int r = 0; r < count; r++) {
      results[2 * r] = buffer[12 * r + 8];
      results[2 * r + 1] = buffer[12 * r + 9];
    }
  }

  std::unique_ptr<QOffscreenSurface> surface_;
  std::unique_ptr<QRhi> rhi_;
  LiquidCrossingUniforms u_ = {};
  std::vector<float> field_;
  std::vector<float> bricks_;
};

/* a pool 2 m across, 200 m out along x and 50 m along y, seen from 78 m
away, 60 m above it and level with its middle along x: past 64 m along a
ray, a step of 1e-4 dx is less than half the spacing of floats there, and
was lost. Each of 64 x 64 rays, aimed at points of the surface spread
across the bricks, meets the surface at the distance to its aim, to within
the search's least step (0.05 dx) */
TEST_F(LiquidCrossing, RaysFarFromTheOriginMeetTheSurface) {
  const float corner[3] = {200.f, 50.f, -0.26f};
  const float level = corner[2] + 8.3f * kVoxel;
  BuildPool(corner, level);
  const double width = kDims[0] * kVoxel;
  const double camera[3] = {corner[0] + 0.5 * width,
                            corner[1] + 0.5 * width - 50.0, level - 60.0};
  std::vector<float> rays;
  std::vector<double> expected;
  const int side = 64;
  for(int j = 0; j < side; j++) {
    for(int i = 0; i < side; i++) {
      /* within the grid, clear of its sides by a tenth */
      const double aim[3] = {
        corner[0] + width * (0.1 + 0.8 * (i + 0.37) / side),
        corner[1] + width * (0.1 + 0.8 * (j + 0.61) / side), level};
      double d[3];
      double length = 0.0;
      for(int a = 0; a < 3; a++) {
        d[a] = aim[a] - camera[a];
        length += d[a] * d[a];
      }
      length = std::sqrt(length);
      rays.insert(rays.end(),
                  {float(camera[0]), float(camera[1]), float(camera[2]),
                   1e30f, float(d[0] / length), float(d[1] / length),
                   float(d[2] / length), 0.f});
      expected.push_back(length);
    }
  }
  std::vector<float> results;
  Cross(rays, results);
  ASSERT_EQ(results.size(), 2 * expected.size());
  int missed = 0;
  int off = 0;
  for(size_t r = 0; r < expected.size(); r++) {
    if(results[2 * r] < 0.5f) {
      missed++;
    } else if(std::abs(results[2 * r + 1] - expected[r]) > 0.05 * kVoxel) {
      off++;
    }
  }
  EXPECT_EQ(missed, 0) << "of " << expected.size() << " rays";
  EXPECT_EQ(off, 0) << "of " << expected.size() << " rays";
}

} // namespace test
} // namespace shift
