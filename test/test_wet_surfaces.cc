/* the wetness of a body that a liquid meets (shift::gui::WetSurfaces), by
its compute passes on an OpenGL device without a window: a block of
12 x 12 x 12 particles of spacing s, and a body, a small box, dipped into it
and taken out. In the liquid, the cells of the body's grid within the block
are soaked and their time since they were last wet is 0; out of it, their
time grows by each step times the rate of the grid, 1 + v / kAirSpeed at
the body's speed v; cells the particles never reached stay dry; and a time
before the last dries them all. Skipped where there is no OpenGL 4.3
device. */

#include <gtest/gtest.h>

#include <QGuiApplication>
#include <QOffscreenSurface>
#include <QSurfaceFormat>
#include <rhi/qrhi.h>

#include <cmath>
#include <cstring>
#include <memory>
#include <vector>

#include "ksl/SE3.h"
#include "shift/gui/wet_surfaces.h"

namespace shift {
namespace test {

class WetSurfacesTest : public testing::Test {
 protected:
  static constexpr float kSpacing = 0.05f;
  static constexpr int kSide = 12; /* particles along each edge */
  /* the body, a box of half side kHalf */
  static constexpr float kHalf = 0.06f;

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
    /* the block, from 0 to kSide s along each axis */
    std::vector<float> centers;
    for(int k = 0; k < kSide; k++) {
      for(int j = 0; j < kSide; j++) {
        for(int i = 0; i < kSide; i++) {
          centers.insert(centers.end(), {(i + 0.5f) * kSpacing,
                                         (j + 0.5f) * kSpacing,
                                         (k + 0.5f) * kSpacing, 0.f});
        }
      }
    }
    centers_.reset(rhi_->newBuffer(QRhiBuffer::Static,
                                   QRhiBuffer::StorageBuffer,
                                   quint32(centers.size() * 4)));
    ASSERT_TRUE(centers_->create());
    wet_ = std::make_unique<shift::gui::WetSurfaces>(rhi_.get());
    /* body 1, the box */
    QRhiCommandBuffer* cb = nullptr;
    ASSERT_EQ(rhi_->beginOffscreenFrame(&cb), QRhi::FrameOpSuccess);
    QRhiResourceUpdateBatch* batch = rhi_->nextResourceUpdateBatch();
    batch->uploadStaticBuffer(centers_.get(), centers.data());
    wet_->Build({1}, {ksl_vec3f(-kHalf, -kHalf, -kHalf)},
                {ksl_vec3f(kHalf, kHalf, kHalf)}, batch);
    cb->resourceUpdate(batch);
    ASSERT_EQ(rhi_->endOffscreenFrame(), QRhi::FrameOpSuccess);
  }

  /* the body at x, y, z at time; the cells read back (soak, time) */
  std::vector<float> Step(double time, float x, float y, float z) {
    std::vector<ksl_SE3f_t> poses(2);
    for(ksl_SE3f_t& pose : poses) {
      std::memset(&pose, 0, sizeof(pose));
      pose.at[0][0] = pose.at[1][1] = pose.at[2][2] = 1.f;
    }
    poses[1].t = ksl_vec3f(x, y, z);
    const std::vector<shift::gui::WetSurfaces::Source> sources = {
      {centers_.get(), uint32_t(kSide * kSide * kSide)}};
    QRhiCommandBuffer* cb = nullptr;
    EXPECT_EQ(rhi_->beginOffscreenFrame(&cb), QRhi::FrameOpSuccess);
    QRhiResourceUpdateBatch* batch = rhi_->nextResourceUpdateBatch();
    batch = wet_->Update(cb, batch, time, poses, sources, kSpacing);
    QRhiReadbackResult cells;
    QRhiReadbackResult grids;
    if(!batch) {
      batch = rhi_->nextResourceUpdateBatch();
    }
    batch->readBackBuffer(wet_->get_cell_buffer(), 0,
                          quint32(wet_->get_cell_count() * 8), &cells);
    batch->readBackBuffer(wet_->get_grid_buffer(), 0,
                          quint32(sizeof(shift::gui::WetSurfaces::Header)),
                          &grids);
    cb->resourceUpdate(batch);
    EXPECT_EQ(rhi_->endOffscreenFrame(), QRhi::FrameOpSuccess);
    std::memcpy(&header_, grids.data.constData(), sizeof(header_));
    std::vector<float> out(size_t(wet_->get_cell_count()) * 2);
    std::memcpy(out.data(), cells.data.constData(), out.size() * 4);
    return out;
  }

  std::unique_ptr<QOffscreenSurface> surface_;
  std::unique_ptr<QRhi> rhi_;
  std::unique_ptr<QRhiBuffer> centers_;
  std::unique_ptr<shift::gui::WetSurfaces> wet_;
  shift::gui::WetSurfaces::Header header_ = {};
};

TEST_F(WetSurfacesTest, WetsInTheLiquidAndDriesOutOfIt) {
  ASSERT_EQ(wet_->GridOf(1), 1);
  ASSERT_EQ(wet_->GridOf(0), 0);
  const int cells = wet_->get_cell_count();
  ASSERT_GT(cells, 0);
  const float middle = 0.5f * kSide * kSpacing;
  /* dipped: the box in the middle of the block, every cell soaked */
  std::vector<float> state = Step(1.0, middle, middle, middle);
  for(int c = 0; c < cells; c++) {
    EXPECT_GT(state[size_t(2 * c)], 0.5f) << c;
    EXPECT_EQ(state[size_t(2 * c + 1)], 0.f) << c;
  }
  /* taken out, 1 m above the block, 1.3 m in 0.5 s: v = 2.6 m/s */
  const float above = -1.f;
  state = Step(1.5, middle, middle, above);
  const float rate = 1.f + 2.6f / shift::gui::WetSurfaces::kAirSpeed;
  for(int c = 0; c < cells; c++) {
    EXPECT_NEAR(state[size_t(2 * c + 1)], 0.5f * rate, 1e-5f) << c;
  }
  /* standing, 2 s more: the clock at the rate 1 */
  state = Step(3.5, middle, middle, above);
  for(int c = 0; c < cells; c++) {
    EXPECT_GT(state[size_t(2 * c)], 0.5f) << c; /* the soak stays */
    EXPECT_NEAR(state[size_t(2 * c + 1)], 0.5f * rate + 2.f, 1e-4f) << c;
  }
  /* the drying times at the scale */
  EXPECT_FLOAT_EQ(header_.times[0], shift::gui::WetSurfaces::kRunOffTime);
  EXPECT_FLOAT_EQ(header_.times[1],
                  shift::gui::WetSurfaces::kEvaporationTime);
  /* played back to a time before: all dry */
  state = Step(0.5, middle, middle, above);
  for(int c = 0; c < cells; c++) {
    EXPECT_EQ(state[size_t(2 * c)], 0.f) << c;
    EXPECT_GE(state[size_t(2 * c + 1)], 1e5f) << c;
  }
}

TEST_F(WetSurfacesTest, OnlyTheCellsTheLiquidReaches) {
  ASSERT_GT(wet_->get_cell_count(), 0);
  wet_->set_drying_scale(0.02f);
  /* the box half in the block, its middle on the face z = 0 of it (z
  down: the block below z = 0) */
  const float middle = 0.5f * kSide * kSpacing;
  const std::vector<float> state = Step(1.0, middle, middle, 0.f);
  int wet = 0;
  int dry = 0;
  for(int c = 0; c < wet_->get_cell_count(); c++) {
    (state[size_t(2 * c)] > 0.f ? wet : dry)++;
  }
  /* the cells more than two spacings from the particles (z < -2 s + s / 2)
  are dry, those in the block wet */
  EXPECT_GT(wet, 0);
  EXPECT_GT(dry, 0);
  EXPECT_FLOAT_EQ(header_.times[0],
                  0.02f * shift::gui::WetSurfaces::kRunOffTime);
}

} // namespace test
} // namespace shift
