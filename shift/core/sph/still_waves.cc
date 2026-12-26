#include "shift/core/sph/still_waves.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "shift/core/exception.h"

void shift::core::sph::StillWaves::DeclareParameters() {
  DeclareParameter("enabled", &enabled,
                   "true (the default) for the waves of the liquid's surface "
                   "to run out across the still water; false for a level "
                   "surface",
                   false);
  DeclareParameter("resolution", &resolution,
                   "side of the cells of the waves' grid (m); default the "
                   "spacing of the particles, so that the grid carries the "
                   "short waves of the liquid's surface (with cells of the "
                   "smoothing length, 2 cm in water at 1.5 cm, they ended "
                   "at the generation zone, a visible edge)",
                   false);
  DeclareParameter("generation_width", &generation_width,
                   "width (m) of the zone inside the inner edge of the "
                   "absorbing zone over which the waves are drawn to the "
                   "liquid's surface; default the absorbing zone's width, "
                   "or 16 cells without one",
                   false);
  DeclareParameter("damping_width", &damping_width,
                   "width (m) of the zone inside the sides of the still "
                   "water's extent over which the waves are drawn to the "
                   "level, so that they leave without coming back; default "
                   "twice the absorbing zone's width, or 32 cells without "
                   "one",
                   false);
  DeclareParameter("smoothing", &smoothing,
                   "factor on the particles' smoothing length of the kernel "
                   "of the liquid's surface that drives the waves, which "
                   "averages out the jitter of the particles; default 1 "
                   "(1.5, the viewer's, smooths away short waves that the "
                   "liquid shows)",
                   false);
  DeclareParameter("caustic_reach", &caustic_reach,
                   "how far (m) beyond the sides of the liquid's box a "
                   "viewer traces the sunlight through the still water for "
                   "its caustics; default -1, all of the waves' grid",
                   false);
}

void shift::core::sph::StillWaves::Check(const std::string& prefix) const {
  if(!(resolution >= 0.0) || !(generation_width >= 0.0) ||
     !(damping_width >= 0.0) || !(smoothing > 0.0) ||
     !std::isfinite(caustic_reach)) {
    throw shift::core::Exception(
      prefix + "still_water waves: resolution, generation_width and "
               "damping_width must not be negative, smoothing must be "
               "positive, caustic_reach finite");
  }
}

double shift::core::sph::StillWaves::RelaxationWeight(double chi) {
  if(!(chi > 0.0)) {
    return 0.0;
  }
  if(chi >= 1.0) {
    return 1.0;
  }
  return std::expm1(std::pow(chi, 3.5)) / std::expm1(1.0);
}

double shift::core::sph::StillWaves::Frequency(double k, double depth,
                                               double gravity) {
  const double t = std::isfinite(depth) ? std::tanh(k * depth) : 1.0;
  return std::sqrt(gravity * k * t);
}

void shift::core::sph::StillWaves::Setup(const Region& region,
                                         const GroundZ& ground) {
  region_ = region;
  set_up_ = true;
  started_ = false;
  dx_ = resolution > 0.0 ? resolution : region.spacing;
  const double w = region.absorbing;
  generation_ = generation_width > 0.0 ? generation_width
                : w > 0.0              ? w
                                       : 16.0 * dx_;
  damping_ = damping_width > 0.0 ? damping_width
             : w > 0.0           ? 2.0 * w
                                 : 32.0 * dx_;
  const std::array<double, 4>& e = region.extent;
  const std::array<double, 4>& b = region.box;
  const long ex = std::max(1L, long(std::ceil((e[1] - e[0]) / dx_)));
  const long ey = std::max(1L, long(std::ceil((e[3] - e[2]) / dx_)));
  if(double(ex) * double(ey) > 4.0 * double(kMostCells)) {
    throw shift::core::Exception(
      "still_water waves: " + std::to_string(ex) + " by " +
      std::to_string(ey) + " cells over the still water's extent; a "
      "coarser resolution is needed");
  }
  /* the distance inside the box's sides, negative outside */
  const auto inside = [&b](double x, double y) {
    return std::min(std::min(x - b[0], b[1] - x), std::min(y - b[2], b[3] - y));
  };
  const double interior = w + 2.0 * generation_;
  /* the cells the waves reach: wet, and not deep in the box */
  std::vector<double> depth(size_t(ex) * size_t(ey));
  long i0 = ex, i1 = -1, j0 = ey, j1 = -1;
  for(long j = 0; j < ey; j++) {
    for(long i = 0; i < ex; i++) {
      const double x = e[0] + (i + 0.5) * dx_;
      const double y = e[2] + (j + 0.5) * dx_;
      const double z = ground(x, y);
      const double h = std::isfinite(z)
                         ? std::max(0.0, z - region.level)
                         : std::numeric_limits<double>::infinity();
      depth[size_t(j) * size_t(ex) + size_t(i)] = h;
      if(h > 0.0 && inside(x, y) <= interior) {
        i0 = std::min(i0, i);
        i1 = std::max(i1, i);
        j0 = std::min(j0, j);
        j1 = std::max(j1, j);
      }
    }
  }
  if(i1 < i0) {
    nx_ = ny_ = px_ = py_ = 0;
    drive_points_.clear();
    depth_cells_.clear();
    eta_.clear();
    rate_.clear();
    return;
  }
  i0 = std::max(0L, i0 - 2);
  j0 = std::max(0L, j0 - 2);
  i1 = std::min(ex - 1, i1 + 2);
  j1 = std::min(ey - 1, j1 + 2);
  nx_ = i1 - i0 + 1;
  ny_ = j1 - j0 + 1;
  x0_ = e[0] + double(i0) * dx_;
  y0_ = e[2] + double(j0) * dx_;
  /* a margin of 4 cells at least, held at the level, between the sides
  that the transforms join */
  px_ = 1;
  while(px_ < nx_ + 4) {
    px_ *= 2;
  }
  py_ = 1;
  while(py_ < ny_ + 4) {
    py_ *= 2;
  }
  if(px_ * py_ > kMostCells) {
    throw shift::core::Exception(
      "still_water waves: a grid of " + std::to_string(px_) + " by " +
      std::to_string(py_) + " cells is too large; a coarser resolution is "
      "needed");
  }
  depth_cells_.assign(size_t(nx_) * size_t(ny_), 0.0);
  for(long j = 0; j < ny_; j++) {
    for(long i = 0; i < nx_; i++) {
      depth_cells_[size_t(j) * size_t(nx_) + size_t(i)] =
        depth[size_t(j + j0) * size_t(ex) + size_t(i + i0)];
    }
  }
  const size_t n = size_t(px_) * size_t(py_);
  relax_.assign(n, 1.f);
  drive_.assign(n, -1);
  drive_points_.clear();
  /* the weights and the targets */
  double least = std::numeric_limits<double>::infinity();
  double most = 0.0;
  for(long j = 0; j < ny_; j++) {
    for(long i = 0; i < nx_; i++) {
      const size_t c = size_t(j) * size_t(px_) + size_t(i);
      const double x = x0_ + (i + 0.5) * dx_;
      const double y = y0_ + (j + 0.5) * dx_;
      const double h = depth_cells_[size_t(j) * size_t(nx_) + size_t(i)];
      const double edge =
        std::min(std::min(x - e[0], e[1] - x), std::min(y - e[2], e[3] - y));
      double r = damping_ > 0.0 ? RelaxationWeight(1.0 - edge / damping_)
                                : 0.0;
      const double d = inside(x, y);
      int32_t drive = -1;
      if(d >= w && d <= interior) {
        const double rg = RelaxationWeight((d - w) / generation_);
        if(rg >= r) {
          r = rg;
          drive = int32_t(drive_points_.size());
          drive_points_.push_back({x, y});
        }
      } else if(d > interior) {
        r = 1.0;
      }
      if(!(h > 0.0)) {
        r = 1.0;
      }
      relax_[c] = float(r);
      drive_[c] = drive;
      if(r < 1.0 && h > 0.0) {
        least = std::min(least, h);
        most = std::max(most, h);
      }
    }
  }
  /* the depths of the levels of G_h: past half the grid's longest wave,
  the water is deep for all of its waves (tanh(k h) > tanh(pi)) */
  const double deep = 0.5 * double(std::max(px_, py_)) * dx_;
  const double high = std::isfinite(most) ? std::min(most, deep) : deep;
  const double low =
    std::isfinite(least) ? std::min(std::max(least, 0.05 * dx_), high) : high;
  /* sqrt(2) apart, or wider to keep to kMostLevels */
  levels_.clear();
  const double ratio = std::max(
    std::sqrt(2.0),
    std::pow(high / low, 1.0 / double(kMostLevels - 1)) * (1.0 + 1e-12));
  for(double h = low; h < high * (1.0 - 1e-9); h *= ratio) {
    levels_.push_back(h);
  }
  levels_.push_back(high);
  lower_.assign(n, 0);
  share_.assign(n, 0.f);
  for(long j = 0; j < ny_; j++) {
    for(long i = 0; i < nx_; i++) {
      const size_t c = size_t(j) * size_t(px_) + size_t(i);
      const double h = depth_cells_[size_t(j) * size_t(nx_) + size_t(i)];
      size_t m = 0;
      while(m + 1 < levels_.size() && levels_[m + 1] <= h) {
        m++;
      }
      lower_[c] = uint8_t(m);
      if(m + 1 < levels_.size() && h > levels_[m]) {
        share_[c] = float((h - levels_[m]) / (levels_[m + 1] - levels_[m]));
      }
    }
  }
  /* the highest frequency on the grid, of the shortest wave across its
  diagonal */
  const double k_max = M_PI * std::sqrt(2.0) / dx_;
  step_ = 0.5 / Frequency(k_max, high, region.gravity);
  spectrum_.assign(n, 0.0);
  work_.assign(n, 0.0);
  g_eta_.assign(n, 0.0);
  Restart();
}

void shift::core::sph::StillWaves::Restart() {
  const size_t n = size_t(px_) * size_t(py_);
  eta_.assign(n, 0.0);
  rate_.assign(n, 0.0);
  last_target_.assign(drive_points_.size(), 0.0);
  started_ = false;
  time_ = last_time_ = 0.0;
  offset_ = 0.0;
}

void shift::core::sph::StillWaves::Advance(
  double t, const std::vector<double>& surface_z) {
  if(nx_ == 0 || surface_z.size() != drive_points_.size()) {
    time_ = t;
    started_ = true;
    return;
  }
  std::vector<double> target(surface_z.size());
  if(!started_) {
    /* the liquid's rest offset from the level, which the waves leave out */
    double sum = 0.0;
    size_t count = 0;
    for(double z : surface_z) {
      if(std::isfinite(z)) {
        sum += region_.level - z;
        count++;
      }
    }
    offset_ = count > 0 ? sum / double(count) : 0.0;
  }
  for(size_t k = 0; k < surface_z.size(); k++) {
    target[k] = std::isfinite(surface_z[k])
                  ? region_.level - surface_z[k] - offset_
                  : 0.0;
  }
  if(!started_) {
    last_target_ = target;
    last_time_ = time_ = t;
    started_ = true;
    return;
  }
  if(!Due(t)) {
    return;
  }
  const double total = t - time_;
  const long steps = std::max(1L, long(std::floor(total / step_ + 1e-9)));
  const double dt = total / double(steps);
  std::vector<double> rate(target.size());
  const double span = t - last_time_;
  for(size_t k = 0; k < target.size(); k++) {
    rate[k] = span > 0.0 ? (target[k] - last_target_[k]) / span : 0.0;
  }
  std::vector<double> now(target.size());
  for(long s = 1; s <= steps; s++) {
    const double a = double(s) / double(steps);
    for(size_t k = 0; k < target.size(); k++) {
      now[k] = last_target_[k] + a * (target[k] - last_target_[k]);
    }
    Step(dt, now, rate);
  }
  last_target_ = target;
  last_time_ = time_ = t;
}

void shift::core::sph::StillWaves::Step(
  double dt, const std::vector<double>& target,
  const std::vector<double>& target_rate) {
  const size_t n = size_t(px_) * size_t(py_);
  for(size_t c = 0; c < n; c++) {
    spectrum_[c] = std::complex<double>(eta_[c], 0.0);
  }
  Fourier(spectrum_, px_, py_, false);
  std::fill(g_eta_.begin(), g_eta_.end(), 0.0);
  const double kx_unit = 2.0 * M_PI / (double(px_) * dx_);
  const double ky_unit = 2.0 * M_PI / (double(py_) * dx_);
  /* G_h eta of two levels a and b at once: their symbols are real and
  even, so the transform back of (s_a + i s_b) times the spectrum of the
  real eta is G_a eta + i G_b eta */
  for(size_t a = 0; a < levels_.size(); a += 2) {
    const size_t b = a + 1;
    const double ha = levels_[a];
    const double hb = b < levels_.size() ? levels_[b] : 0.0;
#pragma omp parallel for schedule(static)
    for(long j = 0; j < py_; j++) {
      const long mj = j < py_ / 2 ? j : j - py_;
      const double ky = double(mj) * ky_unit;
      for(long i = 0; i < px_; i++) {
        const long mi = i < px_ / 2 ? i : i - px_;
        const double kx = double(mi) * kx_unit;
        const double k = std::sqrt(kx * kx + ky * ky);
        const double sa = k * std::tanh(k * ha);
        const double sb = b < levels_.size() ? k * std::tanh(k * hb) : 0.0;
        const size_t c = size_t(j) * size_t(px_) + size_t(i);
        work_[c] = spectrum_[c] * std::complex<double>(sa, sb);
      }
    }
    Fourier(work_, px_, py_, true);
#pragma omp parallel for schedule(static)
    for(size_t c = 0; c < n; c++) {
      const size_t m = lower_[c];
      const double s = share_[c];
      if(m == a) {
        g_eta_[c] += (1.0 - s) * work_[c].real();
      } else if(m == b) {
        g_eta_[c] += (1.0 - s) * work_[c].imag();
      }
      if(m + 1 == a) {
        g_eta_[c] += s * work_[c].real();
      } else if(m + 1 == b) {
        g_eta_[c] += s * work_[c].imag();
      }
    }
  }
  /* symplectic Euler, then the relaxation zones */
  const double g = region_.gravity;
  const double ratio = dt / step_;
  for(size_t c = 0; c < n; c++) {
    rate_[c] -= g * dt * g_eta_[c];
    eta_[c] += dt * rate_[c];
    const double r = relax_[c];
    if(r <= 0.0) {
      continue;
    }
    const double weight = r >= 1.0 ? 1.0 : 1.0 - std::pow(1.0 - r, ratio);
    const int32_t drive = drive_[c];
    const double eta_target = drive >= 0 ? target[size_t(drive)] : 0.0;
    const double rate_target = drive >= 0 ? target_rate[size_t(drive)] : 0.0;
    eta_[c] += weight * (eta_target - eta_[c]);
    rate_[c] += weight * (rate_target - rate_[c]);
  }
}

void shift::core::sph::StillWaves::Elevation(
  double t, std::vector<float>& elevation) const {
  elevation.assign(size_t(nx_) * size_t(ny_), 0.f);
  if(!started_) {
    return;
  }
  const double ahead = std::max(0.0, t - time_);
  for(long j = 0; j < ny_; j++) {
    for(long i = 0; i < nx_; i++) {
      const size_t c = size_t(j) * size_t(px_) + size_t(i);
      elevation[size_t(j) * size_t(nx_) + size_t(i)] =
        float(eta_[c] + ahead * rate_[c]);
    }
  }
}

void shift::core::sph::StillWaves::Rate(std::vector<float>& rate) const {
  rate.assign(size_t(nx_) * size_t(ny_), 0.f);
  for(long j = 0; j < ny_; j++) {
    for(long i = 0; i < nx_; i++) {
      rate[size_t(j) * size_t(nx_) + size_t(i)] =
        float(rate_[size_t(j) * size_t(px_) + size_t(i)]);
    }
  }
}

void shift::core::sph::StillWaves::SetField(double t,
                                            const std::vector<float>& elevation,
                                            const std::vector<float>& rate) {
  for(long j = 0; j < ny_; j++) {
    for(long i = 0; i < nx_; i++) {
      const size_t from = size_t(j) * size_t(nx_) + size_t(i);
      const size_t c = size_t(j) * size_t(px_) + size_t(i);
      eta_[c] = from < elevation.size() ? elevation[from] : 0.0;
      rate_[c] = from < rate.size() ? rate[from] : 0.0;
    }
  }
  time_ = last_time_ = t;
  started_ = true;
}

void shift::core::sph::StillWaves::Weights(std::vector<float>& weights) const {
  weights.assign(size_t(nx_) * size_t(ny_), 1.f);
  for(long j = 0; j < ny_; j++) {
    for(long i = 0; i < nx_; i++) {
      weights[size_t(j) * size_t(nx_) + size_t(i)] =
        relax_[size_t(j) * size_t(px_) + size_t(i)];
    }
  }
}

void shift::core::sph::StillWaves::FourierLine(std::complex<double>* data,
                                               long n, long stride,
                                               bool inverse) {
  /* the bit reversed order */
  for(long i = 1, j = 0; i < n; i++) {
    long bit = n >> 1;
    for(; j & bit; bit >>= 1) {
      j ^= bit;
    }
    j ^= bit;
    if(i < j) {
      std::swap(data[i * stride], data[j * stride]);
    }
  }
  const double sign = inverse ? 1.0 : -1.0;
  for(long length = 2; length <= n; length <<= 1) {
    const long half = length / 2;
    for(long k = 0; k < half; k++) {
      const double angle = sign * 2.0 * M_PI * double(k) / double(length);
      const std::complex<double> w(std::cos(angle), std::sin(angle));
      for(long start = 0; start < n; start += length) {
        std::complex<double>& u = data[(start + k) * stride];
        std::complex<double>& v = data[(start + k + half) * stride];
        const std::complex<double> t = w * v;
        v = u - t;
        u += t;
      }
    }
  }
}

void shift::core::sph::StillWaves::Fourier(
  std::vector<std::complex<double>>& data, long nx, long ny, bool inverse) {
#pragma omp parallel for schedule(static)
  for(long j = 0; j < ny; j++) {
    FourierLine(data.data() + j * nx, nx, 1, inverse);
  }
#pragma omp parallel for schedule(static)
  for(long i = 0; i < nx; i++) {
    FourierLine(data.data() + i, ny, nx, inverse);
  }
  if(inverse) {
    const double scale = 1.0 / (double(nx) * double(ny));
    for(auto& value : data) {
      value *= scale;
    }
  }
}

/*!
The particles within the kernel's support 2h of the points, binned in
squares of side 2h; along the vertical through each point the field rises
from 0 above the highest of them, and is followed down in steps of h / 4
until it reaches 1/2, then bisected.
*/
void shift::core::sph::StillWaves::SurfaceZ(
  const State& state, double spacing, double h,
  const std::vector<std::array<double, 2>>& points, std::vector<double>& z) {
  z.assign(points.size(), std::numeric_limits<double>::quiet_NaN());
  if(points.empty()) {
    return;
  }
  const double support = 2.0 * h;
  double x0 = points[0][0], x1 = x0, y0 = points[0][1], y1 = y0;
  for(const auto& p : points) {
    x0 = std::min(x0, p[0]);
    x1 = std::max(x1, p[0]);
    y0 = std::min(y0, p[1]);
    y1 = std::max(y1, p[1]);
  }
  x0 -= support;
  y0 -= support;
  x1 += support;
  y1 += support;
  const long bx = std::max(1L, long(std::ceil((x1 - x0) / support)));
  const long by = std::max(1L, long(std::ceil((y1 - y0) / support)));
  std::vector<std::vector<uint32_t>> bins(size_t(bx) * size_t(by));
  for(size_t k = 0; k < state.size(); k++) {
    if(state.kind[k] & State::kMarker) {
      continue;
    }
    const auto& p = state.position[k];
    if(!(p[0] >= x0 && p[0] < x1 && p[1] >= y0 && p[1] < y1)) {
      continue;
    }
    const long i = std::min(bx - 1, long((p[0] - x0) / support));
    const long j = std::min(by - 1, long((p[1] - y0) / support));
    bins[size_t(j) * size_t(bx) + size_t(i)].push_back(uint32_t(k));
  }
  const double volume = spacing * spacing * spacing;
  const double alpha = 21.0 / (16.0 * M_PI * h * h * h);
#pragma omp parallel for schedule(dynamic, 64)
  for(size_t q = 0; q < points.size(); q++) {
    std::vector<std::array<double, 2>> near; // squared r along x, y, and z
    const double px = points[q][0], py = points[q][1];
    const long i = long((px - x0) / support);
    const long j = long((py - y0) / support);
    near.clear();
    double top = std::numeric_limits<double>::infinity();
    double bottom = -top;
    for(long bj = std::max(0L, j - 1); bj <= std::min(by - 1, j + 1); bj++) {
      for(long bi = std::max(0L, i - 1); bi <= std::min(bx - 1, i + 1); bi++) {
        for(uint32_t k : bins[size_t(bj) * size_t(bx) + size_t(bi)]) {
          const auto& p = state.position[k];
          const double dx = p[0] - px, dy = p[1] - py;
          const double r2 = dx * dx + dy * dy;
          if(r2 < support * support) {
            near.push_back({r2, double(p[2])});
            top = std::min(top, double(p[2]));
            bottom = std::max(bottom, double(p[2]));
          }
        }
      }
    }
    if(near.empty()) {
      continue;
    }
    const auto phi = [&](double at) {
      double sum = 0.0;
      for(const auto& n : near) {
        const double dz = n[1] - at;
        const double r = std::sqrt(n[0] + dz * dz) / h;
        if(r < 2.0) {
          const double a = 1.0 - 0.5 * r;
          sum += (a * a) * (a * a) * (2.0 * r + 1.0);
        }
      }
      return sum * alpha * volume;
    };
    double above = top - support;
    double below = above;
    bool found = false;
    for(double at = above; at <= bottom + support; at += 0.25 * h) {
      if(phi(at) >= 0.5) {
        below = at;
        found = true;
        break;
      }
      above = at;
    }
    if(!found) {
      continue;
    }
    for(int k = 0; k < 20; k++) {
      const double mid = 0.5 * (above + below);
      if(phi(mid) >= 0.5) {
        below = mid;
      } else {
        above = mid;
      }
    }
    z[q] = 0.5 * (above + below);
  }
}
