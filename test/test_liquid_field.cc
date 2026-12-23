/* the field of a liquid that the ray tracer draws (liquid_field.glsl), built
by its four compute passes on an OpenGL device without a window: a block of
8 x 8 x 8 particles on a lattice of spacing s. Inside the block the field,
the SPH estimate of the share of space the liquid fills, is 1; on its face,
half a spacing out from the outermost particles, where the liquid's surface
is drawn, it is 1/2, as the direct sum of the kernels there; each brick's
bounds hold the trilinear field in it, and its bound on the gradient holds
between any two points in it (sphere tracing steps by it, liquid.glsl);
the caustics' table is emptied. Skipped where there is no OpenGL 4.3
device. */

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
#include <random>
#include <vector>

#include "shift/gui/flex_gpu.h"

namespace shift {
namespace test {

/* the uniforms of the passes (LiquidUniforms in viewport.cc) */
struct LiquidFieldUniforms {
  float box_min[4];
  int32_t dims[4];
  int32_t bricks[4];
  float kernel[4];
  int32_t control[4];
  float still[4];
  float still_extent[4];
  float still_box[4];
  float wave_grid[4];
  float wave_dims[4];
};

class LiquidField : public testing::Test {
 protected:
  static constexpr float kSpacing = 0.02f;
  static constexpr int kSide = 8; /* particles along each edge */
  static constexpr int kBrick = 8;
  static constexpr int kCaustics = 64;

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

  /* the Wendland C2 kernel of the passes, h = 1.3 s */
  static double Kernel(double r) {
    const double h = 1.3 * kSpacing;
    const double q = r / h;
    if(q >= 2.0) {
      return 0.0;
    }
    const double a = 1.0 - 0.5 * q;
    return 21.0 / (16.0 * M_PI * h * h * h) * a * a * a * a * (2.0 * q + 1.0);
  }

  /* the field at p as the direct sum over the particles */
  double DirectField(const double p[3]) const {
    double sum = 0.0;
    for(size_t j = 0; j < centers_.size(); j += 4) {
      const double d[3] = {p[0] - centers_[j], p[1] - centers_[j + 1],
                           p[2] - centers_[j + 2]};
      sum += Kernel(std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]));
    }
    return sum * kSpacing * kSpacing * kSpacing;
  }

  /* beyond the grid, the still water's field at the voxel's centre, if
  any, as liquid.glsl takes it */
  float Voxel(int i, int j, int k) const {
    if(i < 0 || j < 0 || k < 0 || i >= u_.dims[0] || j >= u_.dims[1] ||
       k >= u_.dims[2]) {
      if(!(u_.still[1] > 0.f)) {
        return 0.f;
      }
      const float dx = u_.box_min[3];
      const float x = u_.box_min[0] + (i + 0.5f) * dx;
      const float y = u_.box_min[1] + (j + 0.5f) * dx;
      const float z = u_.box_min[2] + (k + 0.5f) * dx;
      if(x < u_.still_extent[0] || x > u_.still_extent[1] ||
         y < u_.still_extent[2] || y > u_.still_extent[3]) {
        return 0.f;
      }
      const float d =
        std::min(std::min(x - u_.still_box[0], u_.still_box[1] - x),
                 std::min(y - u_.still_box[2], u_.still_box[3] - y));
      if(!(d < u_.still[2] || d <= 0.f)) {
        return 0.f;
      }
      const float surface = u_.still[0] - WaveElevation(x, y);
      return std::clamp(0.5f + (z - surface) / (2.f * dx), 0.f, 1.f);
    }
    return field_[size_t(i + u_.dims[0] * (j + u_.dims[1] * k))];
  }

  /* the elevation of the still water's waves at x, y, bilinear between the
  centres of their cells, as WaveElevation of still_waves.glsl */
  float WaveElevation(float x, float y) const {
    if(!(u_.wave_dims[2] > 0.5f)) {
      return 0.f;
    }
    const int nx = int(u_.wave_dims[0]), ny = int(u_.wave_dims[1]);
    const float gx = (x - u_.wave_grid[0]) / u_.wave_grid[2] - 0.5f;
    const float gy = (y - u_.wave_grid[1]) / u_.wave_grid[2] - 0.5f;
    const int i = int(std::floor(gx)), j = int(std::floor(gy));
    const float fx = gx - float(i), fy = gy - float(j);
    auto cell = [&](int a, int b) {
      return a < 0 || b < 0 || a >= nx || b >= ny
               ? 0.f
               : waves_[size_t(a + nx * b)];
    };
    return (1.f - fy) * ((1.f - fx) * cell(i, j) + fx * cell(i + 1, j)) +
           fy * ((1.f - fx) * cell(i, j + 1) + fx * cell(i + 1, j + 1));
  }

  /* the trilinear field at p, as LiquidPhi of liquid.glsl */
  double Trilinear(const double p[3]) const {
    double g[3];
    int c[3];
    for(int a = 0; a < 3; a++) {
      g[a] = (p[a] - u_.box_min[a]) / u_.box_min[3] - 0.5;
      c[a] = int(std::floor(g[a]));
      g[a] -= c[a];
    }
    double value = 0.0;
    for(int corner = 0; corner < 8; corner++) {
      const int o[3] = {corner & 1, (corner >> 1) & 1, (corner >> 2) & 1};
      double w = 1.0;
      for(int a = 0; a < 3; a++) {
        w *= o[a] ? g[a] : 1.0 - g[a];
      }
      value += w * Voxel(c[0] + o[0], c[1] + o[1], c[2] + o[2]);
    }
    return value;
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

    for(int k = 0; k < kSide; k++) {
      for(int j = 0; j < kSide; j++) {
        for(int i = 0; i < kSide; i++) {
          centers_.insert(centers_.end(), {(i + 0.5f) * kSpacing,
                                           (j + 0.5f) * kSpacing,
                                           (k + 0.5f) * kSpacing, 0.f});
        }
      }
    }
    /* the grid as UpdateLiquid places it: voxels of half the spacing, the
    kernel's support and a voxel around the particles */
    const float voxel = 0.5f * kSpacing;
    const float margin = 2.f * 1.3f * kSpacing;
    const float lo = 0.5f * kSpacing;
    const float hi = (kSide - 0.5f) * kSpacing;
    for(int a = 0; a < 3; a++) {
      u_.box_min[a] = lo - margin - voxel;
      u_.dims[a] =
        int(std::ceil((hi - lo + 2.f * (margin + voxel)) / voxel));
      u_.bricks[a] = (u_.dims[a] + kBrick - 1) / kBrick;
    }
    u_.box_min[3] = voxel;
    u_.dims[3] = kSide * kSide * kSide;
    u_.bricks[3] = kBrick;
    const float h = 1.3f * kSpacing;
    u_.kernel[0] = h;
    u_.kernel[1] = kSpacing * kSpacing * kSpacing;
    u_.kernel[2] = 21.f / (16.f * float(M_PI) * h * h * h);
    u_.kernel[3] = float(1 << 24);
    u_.control[0] = 1;
    u_.control[1] = kCaustics;
    const int voxels = u_.dims[0] * u_.dims[1] * u_.dims[2];
    const int bricks = u_.bricks[0] * u_.bricks[1] * u_.bricks[2];

    Build({});
  }

  /* the field built by the passes, as DispatchLiquid of viewport.cc runs
  them: of the particles, then of the markers of the walls (x, y, z, 0
  each), if any, each by its wetness (liquid_wet.comp) */
  void Build(const std::vector<float>& boundary) {
    const int voxels = u_.dims[0] * u_.dims[1] * u_.dims[2];
    const int bricks = u_.bricks[0] * u_.bricks[1] * u_.bricks[2];
    auto make = [this](QRhiBuffer::UsageFlags usage, size_t bytes,
                       QRhiBuffer::Type type = QRhiBuffer::Static) {
      std::unique_ptr<QRhiBuffer> buffer(
        rhi_->newBuffer(type, usage, quint32(bytes)));
      EXPECT_TRUE(buffer->create());
      return buffer;
    };
    auto ubo = make(QRhiBuffer::UniformBuffer, sizeof(u_),
                    QRhiBuffer::Dynamic);
    auto field = make(QRhiBuffer::StorageBuffer, size_t(voxels) * 4);
    auto brick_buffer = make(QRhiBuffer::StorageBuffer, size_t(bricks) * 16);
    auto centers = make(QRhiBuffer::StorageBuffer, centers_.size() * 4);
    auto caustics = make(QRhiBuffer::StorageBuffer, kCaustics * 16);
    auto waves = make(QRhiBuffer::StorageBuffer,
                      std::max<size_t>(waves_.size(), 4) * 4);
    const auto compute = QRhiShaderResourceBinding::ComputeStage;
    std::unique_ptr<QRhiShaderResourceBindings> bindings(
      rhi_->newShaderResourceBindings());
    bindings->setBindings(
      {QRhiShaderResourceBinding::uniformBuffer(0, compute, ubo.get()),
       QRhiShaderResourceBinding::bufferLoadStore(1, compute, field.get()),
       QRhiShaderResourceBinding::bufferLoadStore(2, compute,
                                                  brick_buffer.get()),
       QRhiShaderResourceBinding::bufferLoad(3, compute, centers.get()),
       QRhiShaderResourceBinding::bufferLoadStore(4, compute,
                                                  caustics.get()),
       QRhiShaderResourceBinding::bufferLoad(5, compute, waves.get())});
    ASSERT_TRUE(bindings->create());
    /* the markers': their own uniforms, and their centres written by the
    wetness pass */
    LiquidFieldUniforms walls = u_;
    walls.dims[3] = int(boundary.size() / 4);
    walls.control[0] = 0;
    walls.control[1] = 0;
    walls.control[2] = 1;
    auto walls_ubo = make(QRhiBuffer::UniformBuffer, sizeof(walls),
                          QRhiBuffer::Dynamic);
    auto markers = make(QRhiBuffer::StorageBuffer,
                        std::max<size_t>(boundary.size(), 4) * 4);
    auto walls_bindings = [&](bool write) {
      std::unique_ptr<QRhiShaderResourceBindings> b(
        rhi_->newShaderResourceBindings());
      b->setBindings(
        {QRhiShaderResourceBinding::uniformBuffer(0, compute, walls_ubo.get()),
         QRhiShaderResourceBinding::bufferLoadStore(1, compute, field.get()),
         QRhiShaderResourceBinding::bufferLoadStore(2, compute,
                                                    brick_buffer.get()),
         write ? QRhiShaderResourceBinding::bufferLoadStore(3, compute,
                                                            markers.get())
               : QRhiShaderResourceBinding::bufferLoad(3, compute,
                                                       markers.get()),
         QRhiShaderResourceBinding::bufferLoadStore(4, compute,
                                                    caustics.get()),
         QRhiShaderResourceBinding::bufferLoad(5, compute, waves.get())});
      EXPECT_TRUE(b->create());
      return b;
    };
    auto wet_bindings = walls_bindings(true);
    auto scatter_bindings = walls_bindings(false);
    std::unique_ptr<QRhiComputePipeline> wet(rhi_->newComputePipeline());
    wet->setShaderStage({QRhiShaderStage::Compute,
                         shift::gui::LoadShader("liquid_wet.comp.qsb")});
    wet->setShaderResourceBindings(wet_bindings.get());
    ASSERT_TRUE(wet->create());
    std::vector<std::unique_ptr<QRhiComputePipeline>> pipelines;
    for(const char* shader :
        {"liquid_clear.comp.qsb", "liquid_scatter.comp.qsb",
         "liquid_finalize.comp.qsb", "liquid_bricks.comp.qsb"}) {
      pipelines.emplace_back(rhi_->newComputePipeline());
      pipelines.back()->setShaderStage(
        {QRhiShaderStage::Compute, shift::gui::LoadShader(shader)});
      pipelines.back()->setShaderResourceBindings(bindings.get());
      ASSERT_TRUE(pipelines.back()->create()) << shader;
    }
    const int groups[4] = {4096, (u_.dims[3] + 255) / 256, 4096,
                           (bricks + 255) / 256};

    /* the field and the table hold stale values the passes replace */
    const std::vector<uint32_t> stale(size_t(std::max(voxels, kCaustics * 4)),
                                      12345u);
    QRhiReadbackResult read_field, read_bricks, read_caustics;
    QRhiCommandBuffer* cb = nullptr;
    ASSERT_EQ(rhi_->beginOffscreenFrame(&cb), QRhi::FrameOpSuccess);
    QRhiResourceUpdateBatch* batch = rhi_->nextResourceUpdateBatch();
    batch->updateDynamicBuffer(ubo.get(), 0, sizeof(u_), &u_);
    batch->uploadStaticBuffer(field.get(), stale.data());
    batch->uploadStaticBuffer(caustics.get(), stale.data());
    batch->uploadStaticBuffer(centers.get(), centers_.data());
    if(!waves_.empty()) {
      batch->uploadStaticBuffer(waves.get(), waves_.data());
    }
    if(!boundary.empty()) {
      batch->updateDynamicBuffer(walls_ubo.get(), 0, sizeof(walls), &walls);
      batch->uploadStaticBuffer(markers.get(), 0,
                                quint32(boundary.size() * 4),
                                boundary.data());
    }
    auto pass = [&](QRhiComputePipeline* pipeline,
                    QRhiShaderResourceBindings* b, int groups_x) {
      cb->beginComputePass(batch);
      batch = nullptr;
      cb->setComputePipeline(pipeline);
      cb->setShaderResources(b);
      cb->dispatch(std::max(groups_x, 1), 1, 1);
      cb->endComputePass();
    };
    pass(pipelines[0].get(), bindings.get(), groups[0]);
    pass(pipelines[1].get(), bindings.get(), groups[1]);
    if(!boundary.empty()) {
      const int marker_groups = (walls.dims[3] + 255) / 256;
      pass(wet.get(), wet_bindings.get(), marker_groups);
      pass(pipelines[1].get(), scatter_bindings.get(), marker_groups);
    }
    pass(pipelines[2].get(), bindings.get(), groups[2]);
    pass(pipelines[3].get(), bindings.get(), groups[3]);
    batch = rhi_->nextResourceUpdateBatch();
    batch->readBackBuffer(field.get(), 0, field->size(), &read_field);
    batch->readBackBuffer(brick_buffer.get(), 0, brick_buffer->size(),
                          &read_bricks);
    batch->readBackBuffer(caustics.get(), 0, caustics->size(),
                          &read_caustics);
    cb->resourceUpdate(batch);
    ASSERT_EQ(rhi_->endOffscreenFrame(), QRhi::FrameOpSuccess);
    field_.resize(size_t(voxels));
    std::memcpy(field_.data(), read_field.data.constData(),
                field_.size() * 4);
    bricks_.resize(size_t(bricks) * 4);
    std::memcpy(bricks_.data(), read_bricks.data.constData(),
                bricks_.size() * 4);
    caustics_.resize(size_t(kCaustics) * 4);
    std::memcpy(caustics_.data(), read_caustics.data.constData(),
                caustics_.size() * 4);
  }

  std::unique_ptr<QOffscreenSurface> surface_;
  std::unique_ptr<QRhi> rhi_;
  LiquidFieldUniforms u_ = {};
  std::vector<float> centers_;
  std::vector<float> waves_; /* the elevations of the still water's waves */
  std::vector<float> field_;
  std::vector<float> bricks_;
  std::vector<uint32_t> caustics_;
};

TEST_F(LiquidField, IsOneInsideAndOneHalfOnTheSurface) {
  const double middle = 0.5 * kSide * kSpacing;
  const double inside[3] = {middle, middle, middle};
  EXPECT_NEAR(Trilinear(inside), 1.0, 0.02);
  EXPECT_NEAR(Trilinear(inside), DirectField(inside), 0.01);
  /* the faces of the block, half a spacing beyond the outermost particles:
  the level the ray tracer draws */
  for(int a = 0; a < 3; a++) {
    double face[3] = {middle, middle, middle};
    face[a] = kSide * kSpacing;
    EXPECT_NEAR(DirectField(face), 0.5, 0.01) << "axis " << a;
    EXPECT_NEAR(Trilinear(face), 0.5, 0.03) << "axis " << a;
    face[a] = 0.0;
    EXPECT_NEAR(Trilinear(face), 0.5, 0.03) << "axis " << a;
  }
  /* beyond the kernel's support it is 0 */
  const double outside[3] = {middle, middle, kSide * kSpacing + 0.06};
  EXPECT_EQ(Trilinear(outside), 0.0);
}

TEST_F(LiquidField, BricksBoundTheFieldAndItsGradient) {
  std::mt19937 random(20261221u);
  const double brick = u_.box_min[3] * kBrick;
  int checked = 0;
  for(int b = 0; b < u_.bricks[0] * u_.bricks[1] * u_.bricks[2]; b++) {
    const int index[3] = {b % u_.bricks[0], (b / u_.bricks[0]) % u_.bricks[1],
                          b / (u_.bricks[0] * u_.bricks[1])};
    const float least = bricks_[size_t(4 * b)];
    const float most = bricks_[size_t(4 * b + 1)];
    const float bound = bricks_[size_t(4 * b + 2)];
    ASSERT_LE(least, most);
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    for(int n = 0; n < 64; n++) {
      double p[3];
      double q[3];
      for(int a = 0; a < 3; a++) {
        p[a] = u_.box_min[a] + (index[a] + unit(random)) * brick;
        q[a] = u_.box_min[a] + (index[a] + unit(random)) * brick;
      }
      const double fp = Trilinear(p);
      const double fq = Trilinear(q);
      EXPECT_GE(fp, least - 1e-6);
      EXPECT_LE(fp, most + 1e-6);
      const double d = std::sqrt((p[0] - q[0]) * (p[0] - q[0]) +
                                 (p[1] - q[1]) * (p[1] - q[1]) +
                                 (p[2] - q[2]) * (p[2] - q[2]));
      EXPECT_LE(std::abs(fp - fq), bound * d + 1e-6);
      checked += most > 0.f ? 1 : 0;
    }
  }
  EXPECT_GT(checked, 0);
}

TEST_F(LiquidField, EmptiesTheCausticsTable) {
  for(uint32_t value : caustics_) {
    EXPECT_EQ(value, 0u);
  }
}

/* markers on a wall along x = 0 and a floor along z = 0, three layers
each, the wall rising six spacings above the liquid: at the edge where the
wall meets the floor, the particles alone give the field a quarter, and the
drawn surface rounds off there; with the markers the liquid wets, it is
above the level 1/2 there and near 1 on the wall below the surface. Next to the wall above the liquid the markers are dry and add
nothing. */
TEST_F(LiquidField, WallMarkersFillTheEdgesTheLiquidWets) {
  const double middle = 0.5 * kSide * kSpacing;
  const double edge[3] = {0.0, middle, 0.0};
  const double wall[3] = {0.0, middle, middle};
  const double dry[3] = {0.0, middle, (kSide + 3.5) * kSpacing};
  EXPECT_NEAR(Trilinear(edge), 0.25, 0.04);
  EXPECT_NEAR(Trilinear(wall), 0.5, 0.03);
  std::vector<float> boundary;
  for(int k = -3; k < kSide + 6; k++) {
    for(int j = -3; j < kSide + 3; j++) {
      for(int i = -3; i < kSide + 3; i++) {
        const bool in_wall = i < 0;
        const bool in_floor = k < 0;
        if(in_wall || in_floor) {
          boundary.insert(boundary.end(),
                          {(i + 0.5f) * kSpacing, (j + 0.5f) * kSpacing,
                           (k + 0.5f) * kSpacing, 0.f});
        }
      }
    }
  }
  Build(boundary);
  EXPECT_GT(Trilinear(edge), 0.55);
  EXPECT_GT(Trilinear(wall), 0.85);
  EXPECT_LT(Trilinear(dry), 0.05);
  /* the line where the surface meets the wall stays within a spacing of
  the surface's level */
  const double above[3] = {0.0, middle, (kSide + 1.0) * kSpacing};
  EXPECT_LT(Trilinear(above), 0.5);
  /* the free surface away from the wall is where it was */
  const double top[3] = {middle + 2.0 * kSpacing, middle, kSide * kSpacing};
  EXPECT_NEAR(Trilinear(top), 0.5, 0.05);
}

/* still water around the liquid (SphFluid's still_water) at the level of
the block's top face, z = 0 (down), beyond the liquid's box, the block's
extent along x: past the box the field is the still water's, 1 under the
level and 1/2 on it; on the box's side it joins the liquid's, its face
filled under the level; the liquid's surface fades to the level across the
width inside the side (here 2 spacings) and is the liquid's own deeper in;
and the bricks still bound the field */
TEST_F(LiquidField, StillWaterBeyondTheBox) {
  const float width = 2.f * kSpacing;
  const float still[4] = {0.f, 1.f, width, 0.f};
  const float extent[4] = {-1.f, 1.f, -1.f, 1.f};
  const float box[4] = {0.f, kSide * kSpacing, -1.f, 1.f};
  for(int k = 0; k < 4; k++) {
    u_.still[k] = still[k];
    u_.still_extent[k] = extent[k];
    u_.still_box[k] = box[k];
  }
  Build({});
  const double middle = 0.5 * kSide * kSpacing;
  const double beyond = -1.5 * kSpacing;
  const double under[3] = {beyond, middle, middle};
  const double level[3] = {beyond, middle, 0.0};
  const double above[3] = {beyond, middle, -2.0 * kSpacing};
  EXPECT_NEAR(Trilinear(under), 1.0, 1e-3);
  EXPECT_NEAR(Trilinear(level), 0.5, 1e-3);
  EXPECT_NEAR(Trilinear(above), 0.0, 1e-3);
  /* across the box's side under the level, no gap */
  const double side[3] = {0.0, middle, middle};
  const double out[3] = {-0.25 * kSpacing, middle, middle};
  const double in[3] = {0.25 * kSpacing, middle, middle};
  EXPECT_GT(Trilinear(side), 0.9);
  EXPECT_NEAR(Trilinear(out), Trilinear(in), 0.1);
  /* on the side at the level, the surface goes on */
  const double edge[3] = {0.0, middle, 0.0};
  EXPECT_NEAR(Trilinear(edge), 0.5, 0.05);
  /* deeper in than the width, the liquid's own field */
  const double inside[3] = {middle, middle, middle};
  const double top[3] = {middle, middle, 0.0};
  EXPECT_NEAR(Trilinear(inside), 1.0, 0.02);
  EXPECT_NEAR(Trilinear(top), DirectField(top), 0.03);
  /* the bricks hold the field */
  const double brick = u_.box_min[3] * kBrick;
  for(int b = 0; b < u_.bricks[0] * u_.bricks[1] * u_.bricks[2]; b++) {
    const int index[3] = {b % u_.bricks[0], (b / u_.bricks[0]) % u_.bricks[1],
                          b / (u_.bricks[0] * u_.bricks[1])};
    for(int corner = 0; corner < 8; corner++) {
      double p[3];
      for(int a = 0; a < 3; a++) {
        p[a] = u_.box_min[a] +
               (index[a] + (((corner >> a) & 1) ? 0.99 : 0.01)) * brick;
      }
      const double value = Trilinear(p);
      EXPECT_GE(value, bricks_[4 * size_t(b)] - 1e-4);
      EXPECT_LE(value, bricks_[4 * size_t(b) + 1] + 1e-4);
    }
  }
}

/* waves on the still water (still_waves.glsl): beyond the box the field is
1/2 on the surface the waves raise and lower, a wave of half a spacing
along x, in the grid's margin (the passes) and past the grid (liquid.glsl's
LiquidVoxel); away from the waves' grid, the level */
TEST_F(LiquidField, StillWaterWavesBeyondTheBox) {
  const float width = 2.f * kSpacing;
  const float still[4] = {0.f, 1.f, width, 0.f};
  const float extent[4] = {-1.f, 1.f, -1.f, 1.f};
  const float box[4] = {0.f, kSide * kSpacing, -1.f, 1.f};
  for(int k = 0; k < 4; k++) {
    u_.still[k] = still[k];
    u_.still_extent[k] = extent[k];
    u_.still_box[k] = box[k];
  }
  /* cells of a spacing over x, y in [-0.4, 0.4] */
  const int n = 40;
  const float amplitude = 0.5f * kSpacing;
  const float wavelength = 10.f * kSpacing;
  waves_.assign(size_t(n * n), 0.f);
  for(int j = 0; j < n; j++) {
    for(int i = 0; i < n; i++) {
      const float x = -0.4f + (i + 0.5f) * kSpacing;
      waves_[size_t(i + n * j)] =
        amplitude * std::sin(2.f * float(M_PI) * x / wavelength);
    }
  }
  const float grid[4] = {-0.4f, -0.4f, kSpacing, amplitude};
  const float dims[4] = {float(n), float(n), 1.f, 0.f};
  for(int k = 0; k < 4; k++) {
    u_.wave_grid[k] = grid[k];
    u_.wave_dims[k] = dims[k];
  }
  Build({});
  const double middle = 0.5 * kSide * kSpacing;
  /* in the margin of the field's grid, then past it */
  for(double x : {-1.0 * kSpacing, -3.25 * kSpacing, -7.5 * kSpacing}) {
    const double elevation = WaveElevation(float(x), float(middle));
    EXPECT_GT(std::fabs(elevation), 0.2 * amplitude) << x;
    const double surface[3] = {x, middle, -elevation};
    /* within 0.03 of 1/2, the surface within 0.06 of a voxel (an eighth
    of the amplitude) of the waves': the trilinear interpolation of the
    voxels */
    EXPECT_NEAR(Trilinear(surface), 0.5, 0.03) << x;
    /* the level is not the surface there */
    const double level[3] = {x, middle, 0.0};
    EXPECT_GT(std::fabs(Trilinear(level) - 0.5), 0.15) << x;
  }
  /* beyond the waves' grid, the level */
  const double far[3] = {-0.6, middle, 0.0};
  EXPECT_NEAR(Trilinear(far), 0.5, 1e-3);
}

} // namespace test
} // namespace shift
