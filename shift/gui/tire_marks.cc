#include "shift/gui/tire_marks.h"

#include <algorithm>
#include <cmath>
#include <cstring>

void shift::gui::TireMarks::Clear() {
  last_.clear();
  pieces_.clear();
  version_++;
}

float shift::gui::TireMarks::Strength(const DustWheel& wheel) {
  const float load = std::min(wheel.load / kFullLoad, 1.f);
  const float slip = std::sqrt(wheel.slip.x * wheel.slip.x +
                               wheel.slip.y * wheel.slip.y +
                               wheel.slip.z * wheel.slip.z);
  return std::max(load, 0.f) * (0.4f + 0.6f * std::min(slip / kFullSlip, 1.f));
}

void shift::gui::TireMarks::AddWheel(int index, double t,
                                     const DustWheel& wheel) {
  if(index < 0) {
    return;
  }
  if(size_t(index) >= last_.size()) {
    last_.resize(size_t(index) + 1);
  }
  Last& last = last_[size_t(index)];
  if(!wheel.contact || !(wheel.ground.marks > 0.f)) {
    last.valid = false;
    return;
  }
  const float x = wheel.position.x, y = wheel.position.y;
  const float strength = Strength(wheel);
  if(!last.valid) {
    last = {true, x, y, strength};
    return;
  }
  const float d = std::hypot(x - last.x, y - last.y);
  if(d < kSpacing) {
    return;
  }
  if(d < kGap) {
    Piece p;
    p.x0 = last.x;
    p.y0 = last.y;
    p.x1 = x;
    p.y1 = y;
    p.t = float(t);
    p.half_width = 0.5f * wheel.width;
    p.strength = std::min(0.5f * (last.strength + strength), 1.f);
    p.unused = 0.f;
    if(p.strength > 0.01f) {
      pieces_.push_back(p);
      version_++;
    }
  }
  last = {true, x, y, strength};
}

void shift::gui::TireMarks::Squares(const Piece& p, float x0, float y0,
                                    int& i0, int& j0, int& i1, int& j1) {
  const float r = p.half_width;
  i0 = int(std::floor((std::min(p.x0, p.x1) - r - x0) / kCell));
  i1 = int(std::floor((std::max(p.x0, p.x1) + r - x0) / kCell));
  j0 = int(std::floor((std::min(p.y0, p.y1) - r - y0) / kCell));
  j1 = int(std::floor((std::max(p.y0, p.y1) + r - y0) / kCell));
}

float shift::gui::TireMarks::SmoothStep(float e0, float e1, float x) {
  const float t = std::clamp((x - e0) / (e1 - e0), 0.f, 1.f);
  return t * t * (3.f - 2.f * t);
}

float shift::gui::TireMarks::Cover(const Piece& p, float x, float y) {
  const float ax = p.x1 - p.x0, ay = p.y1 - p.y0;
  const float px = x - p.x0, py = y - p.y0;
  const float h = std::clamp((px * ax + py * ay) /
                               std::max(ax * ax + ay * ay, 1e-8f),
                             0.f, 1.f);
  const float d = std::hypot(px - h * ax, py - h * ay);
  return p.strength *
         (1.f - SmoothStep(0.6f * p.half_width, p.half_width, d));
}

float shift::gui::TireMarks::At(float x, float y, double t) const {
  if(pieces_.empty()) {
    return 0.f;
  }
  /* the grid of Pack */
  float grid[3];
  int32_t info[4];
  std::vector<uint32_t> words;
  Pack(0, words, grid, info);
  const int i = int(std::floor((x - grid[0]) * grid[2]));
  const int j = int(std::floor((y - grid[1]) * grid[2]));
  if(i < 0 || j < 0 || i >= info[0] || j >= info[1]) {
    return 0.f;
  }
  const uint32_t lists = uint32_t(info[2]) + uint32_t(info[0] * info[1]) + 1;
  const uint32_t cell = uint32_t(j * info[0] + i);
  const uint32_t first = words[size_t(info[2]) + cell];
  const uint32_t end = std::min(words[size_t(info[2]) + cell + 1],
                                first + uint32_t(kMostUnder));
  float keep = 1.f;
  for(uint32_t e = first; e < end; e++) {
    const Piece& p = pieces_[words[size_t(lists + e)]];
    if(double(p.t) > float(t)) {
      break; // laid in order: the rest later
    }
    keep *= 1.f - 0.7f * Cover(p, x, y);
  }
  return 1.f - keep;
}

void shift::gui::TireMarks::Pack(uint32_t first, std::vector<uint32_t>& words,
                                 float grid[3], int32_t info[4]) const {
  words.clear();
  info[0] = info[1] = info[2] = info[3] = 0;
  grid[0] = grid[1] = 0.f;
  grid[2] = 1.f / kCell;
  if(pieces_.empty()) {
    return;
  }
  float x_min = pieces_[0].x0, x_max = x_min;
  float y_min = pieces_[0].y0, y_max = y_min;
  for(const Piece& p : pieces_) {
    x_min = std::min({x_min, p.x0 - p.half_width, p.x1 - p.half_width});
    x_max = std::max({x_max, p.x0 + p.half_width, p.x1 + p.half_width});
    y_min = std::min({y_min, p.y0 - p.half_width, p.y1 - p.half_width});
    y_max = std::max({y_max, p.y0 + p.half_width, p.y1 + p.half_width});
  }
  grid[0] = std::floor(x_min / kCell) * kCell;
  grid[1] = std::floor(y_min / kCell) * kCell;
  const int nx = int(std::floor((x_max - grid[0]) / kCell)) + 1;
  const int ny = int(std::floor((y_max - grid[1]) / kCell)) + 1;
  const size_t cells = size_t(nx) * size_t(ny);
  /* the count over each square, then the starts of their lists */
  std::vector<uint32_t> starts(cells + 1, 0);
  for(const Piece& p : pieces_) {
    int i0, j0, i1, j1;
    Squares(p, grid[0], grid[1], i0, j0, i1, j1);
    for(int j = j0; j <= j1; j++) {
      for(int i = i0; i <= i1; i++) {
        starts[size_t(j) * size_t(nx) + size_t(i) + 1]++;
      }
    }
  }
  for(size_t c = 0; c < cells; c++) {
    starts[c + 1] += starts[c];
  }
  const size_t list_words = starts[cells];
  words.resize(cells + 1 + list_words + 8 * pieces_.size());
  std::copy(starts.begin(), starts.end(), words.begin());
  std::vector<uint32_t> fill(starts.begin(), starts.end() - 1);
  for(size_t k = 0; k < pieces_.size(); k++) {
    int i0, j0, i1, j1;
    Squares(pieces_[k], grid[0], grid[1], i0, j0, i1, j1);
    for(int j = j0; j <= j1; j++) {
      for(int i = i0; i <= i1; i++) {
        words[cells + 1 + fill[size_t(j) * size_t(nx) + size_t(i)]++] =
          uint32_t(k);
      }
    }
  }
  const size_t piece_words = cells + 1 + list_words;
  std::memcpy(&words[piece_words], pieces_.data(),
              sizeof(Piece) * pieces_.size());
  static_assert(sizeof(Piece) == 32);
  info[0] = nx;
  info[1] = ny;
  info[2] = int32_t(first);
  info[3] = int32_t(first + piece_words);
}
