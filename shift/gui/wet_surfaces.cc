#include "shift/gui/wet_surfaces.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "ksl/matrix.h"

namespace shift {
namespace gui {

static_assert(sizeof(WetSurfaces::Grid) == 176);

/* the bytes before the slots: the count (ivec4) and kMaxGrids grids */
static constexpr size_t kSlotOffset =
  16 + size_t(WetSurfaces::kMaxGrids) * sizeof(WetSurfaces::Grid);

WetSurfaces::WetSurfaces(QRhi* rhi) : rhi_(rhi) {
  grid_buffer_.reset(rhi_->newBuffer(QRhiBuffer::Static,
                                     QRhiBuffer::StorageBuffer,
                                     quint32(kSlotOffset + 16)));
  grid_buffer_->create();
  cell_buffer_.reset(rhi_->newBuffer(QRhiBuffer::Static,
                                     QRhiBuffer::StorageBuffer, 16));
  cell_buffer_->create();
}

WetSurfaces::~WetSurfaces() = default;

void WetSurfaces::Build(const Scene& scene, QRhiResourceUpdateBatch* batch) {
  grids_.clear();
  grid_bodies_.clear();
  grid_of_body_.clear();
  for(const SceneWetGrid& scene_grid : scene.wet_grids) {
    if(int(grids_.size()) >= kMaxGrids || scene_grid.body < 0) {
      continue;
    }
    Grid grid = {};
    for(int c = 0; c < 3; c++) {
      grid.dims[c] = scene_grid.dims[c];
      grid.origin[c] = scene_grid.origin[c];
    }
    grid.dims[3] = int32_t(scene_grid.first_slot);
    grid.params[0] = scene_grid.cell_size;
    grid.params[2] = scene_grid.runoff_time;
    grid.params[3] = scene_grid.evaporation_time;
    const size_t body = size_t(scene_grid.body);
    if(body >= grid_of_body_.size()) {
      grid_of_body_.resize(body + 1, -1);
    }
    grid_of_body_[body] = int(grids_.size());
    grids_.push_back(grid);
    grid_bodies_.push_back(scene_grid.body);
  }
  cell_count_ = scene.wet_cell_count;
  const size_t slot_bytes = std::max<size_t>(scene.wet_slots.size(), 1) * 4;
  grid_buffer_.reset(rhi_->newBuffer(QRhiBuffer::Static,
                                     QRhiBuffer::StorageBuffer,
                                     quint32(kSlotOffset + slot_bytes)));
  grid_buffer_->create();
  cell_buffer_.reset(rhi_->newBuffer(
    QRhiBuffer::Static, QRhiBuffer::StorageBuffer,
    quint32(std::max(cell_count_, 1) * 2 * sizeof(float))));
  cell_buffer_->create();
  const int32_t count[4] = {int32_t(grids_.size()), 0, 0, 0};
  batch->uploadStaticBuffer(grid_buffer_.get(), 0, sizeof(count), count);
  if(!scene.wet_slots.empty()) {
    batch->uploadStaticBuffer(grid_buffer_.get(), quint32(kSlotOffset),
                              quint32(scene.wet_slots.size() * 4),
                              scene.wet_slots.data());
  }
  if(cell_count_ > 0) {
    std::vector<float> dry(size_t(cell_count_) * 2, 0.f);
    for(size_t c = 1; c < dry.size(); c += 2) {
      dry[c] = -1e30f;
    }
    batch->uploadStaticBuffer(cell_buffer_.get(), 0,
                              quint32(dry.size() * sizeof(float)),
                              dry.data());
  }
}

void WetSurfaces::Update(QRhiResourceUpdateBatch* batch,
                         const std::vector<ksl_SE3f_t>& poses,
                         const std::vector<float>& clocks,
                         const std::vector<float>* cells) {
  if(grids_.empty()) {
    return;
  }
  for(size_t g = 0; g < grids_.size(); g++) {
    Grid& grid = grids_[g];
    const size_t body = size_t(grid_bodies_[g]);
    ksl_SE3f_t pose;
    std::memset(&pose, 0, sizeof(pose));
    pose.at[0][0] = pose.at[1][1] = pose.at[2][2] = 1.f;
    if(body < poses.size()) {
      pose = poses[body];
    }
    grid.params[1] = g < clocks.size() ? clocks[g] : 0.f;
    const float cell = grid.params[0];
    /* grid to body: p = origin + cell q */
    ksl_SE3f_t to_body;
    std::memset(&to_body, 0, sizeof(to_body));
    ksl_SE3f_t from_body;
    std::memset(&from_body, 0, sizeof(from_body));
    for(int c = 0; c < 3; c++) {
      to_body.at[c][c] = cell;
      to_body.at[3][c] = grid.origin[c];
      from_body.at[c][c] = 1.f / cell;
      from_body.at[3][c] = -grid.origin[c] / cell;
    }
    ksl_SE3f_t to_world;
    ksl_product_ddf(&pose, &to_body, &to_world);
    ksl_SE3f_t inverse;
    ksl_SE3f_inverted(&pose, &inverse);
    ksl_SE3f_t to_grid;
    ksl_product_ddf(&from_body, &inverse, &to_grid);
    ksl_mat4x4f_t m;
    ksl_SE3f_toMat4x4f(&to_world, &m);
    std::memcpy(grid.grid_to_world, m.as_array, sizeof(grid.grid_to_world));
    ksl_SE3f_toMat4x4f(&to_grid, &m);
    std::memcpy(grid.world_to_grid, m.as_array, sizeof(grid.world_to_grid));
  }
  batch->uploadStaticBuffer(grid_buffer_.get(), 16,
                            quint32(grids_.size() * sizeof(Grid)),
                            grids_.data());
  if(cells && cell_count_ > 0 &&
     cells->size() >= size_t(cell_count_) * 2) {
    batch->uploadStaticBuffer(cell_buffer_.get(), 0,
                              quint32(size_t(cell_count_) * 2 * sizeof(float)),
                              cells->data());
  }
}

} // namespace gui
} // namespace shift
