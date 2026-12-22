#include "shift/core/sph/surface_markers.h"

#include <algorithm>
#include <cmath>
#include <vector>

#include "shift/core/exception.h"

size_t shift::core::sph::AddSurfaceMarkers(const SurfaceZ& surface_z,
                                           const std::array<double, 2>& x,
                                           const std::array<double, 2>& y,
                                           double top, double spacing,
                                           long layers,
                                           const Material& material,
                                           State& state,
                                           std::vector<uint32_t>* columns) {
  const double s = spacing;
  if(!(s > 0.0) || layers < 1) {
    throw shift::core::Exception("SPH: surface markers need a positive "
                                 "spacing and at least one layer");
  }
  const long nx = static_cast<long>(std::floor((x[1] - x[0]) / s + 1e-6));
  const long ny = static_cast<long>(std::floor((y[1] - y[0]) / s + 1e-6));
  if(columns) {
    columns->assign(size_t(std::max(nx, 0L)) * size_t(std::max(ny, 0L)), 0u);
  }
  if(nx < 1 || ny < 1) {
    return 0;
  }
  /* the surface of each column */
  std::vector<double> z(static_cast<size_t>(nx) * ny);
  for(long j = 0; j < ny; j++) {
    for(long i = 0; i < nx; i++) {
      z[static_cast<size_t>(j) * nx + i] =
        surface_z(x[0] + (i + 0.5) * s, y[0] + (j + 0.5) * s);
    }
  }
  size_t count = 0;
  for(long j = 0; j < ny; j++) {
    for(long i = 0; i < nx; i++) {
      const double zs = z[static_cast<size_t>(j) * nx + i];
      if(!std::isfinite(zs) || (!std::isnan(top) && zs < top)) {
        continue;
      }
      /* the deepest surface within layers columns */
      double deepest = zs;
      for(long jj = std::max(0L, j - layers);
          jj <= std::min(ny - 1, j + layers); jj++) {
        for(long ii = std::max(0L, i - layers);
            ii <= std::min(nx - 1, i + layers); ii++) {
          const double zn = z[static_cast<size_t>(jj) * nx + ii];
          if(std::isfinite(zn)) {
            deepest = std::max(deepest, zn);
          }
        }
      }
      const long n =
        static_cast<long>(std::ceil((deepest - zs) / s - 1e-6)) + layers;
      const float cx = static_cast<float>(x[0] + (i + 0.5) * s);
      const float cy = static_cast<float>(y[0] + (j + 0.5) * s);
      for(long k = 0; k < n; k++) {
        state.AddMarker({cx, cy, static_cast<float>(zs + (k + 0.5) * s)},
                        material, static_cast<float>(s));
        count++;
      }
      if(columns) {
        (*columns)[static_cast<size_t>(j) * nx + i] = static_cast<uint32_t>(n);
      }
    }
  }
  return count;
}

size_t shift::core::sph::AddWallMarkers(const SurfaceZ& surface_z,
                                        const std::array<double, 2>& x,
                                        const std::array<double, 2>& y,
                                        double top, double spacing,
                                        long layers, const Material& material,
                                        State& state) {
  const double s = spacing;
  if(!(s > 0.0) || layers < 1 || !std::isfinite(top)) {
    throw shift::core::Exception("SPH: wall markers need a positive "
                                 "spacing, at least one layer and a finite "
                                 "top");
  }
  const long nx = static_cast<long>(std::floor((x[1] - x[0]) / s + 1e-6));
  const long ny = static_cast<long>(std::floor((y[1] - y[0]) / s + 1e-6));
  if(nx < 1 || ny < 1) {
    return 0;
  }
  size_t count = 0;
  /* the columns i, j of the lattice outside the box, within layers of it */
  for(long j = -layers; j < ny + layers; j++) {
    for(long i = -layers; i < nx + layers; i++) {
      if(i >= 0 && i < nx && j >= 0 && j < ny) {
        continue;
      }
      const double cx = x[0] + (i + 0.5) * s;
      const double cy = y[0] + (j + 0.5) * s;
      const double zs = surface_z(cx, cy);
      if(!std::isfinite(zs) || zs < top) {
        continue;
      }
      for(double z = top + 0.5 * s; z < zs + layers * s; z += s) {
        state.AddMarker({static_cast<float>(cx), static_cast<float>(cy),
                         static_cast<float>(z)},
                        material, static_cast<float>(s));
        count++;
      }
    }
  }
  return count;
}

size_t shift::core::sph::RemoveUnderSurface(const SurfaceZ& surface_z,
                                            const std::array<double, 2>& x,
                                            const std::array<double, 2>& y,
                                            double spacing, State& state) {
  for(size_t k = 0; k < state.size(); k++) {
    if(state.kind[k] & State::kMarker) {
      throw shift::core::Exception("SPH: particles are left out under a "
                                   "surface before any marker is added");
    }
  }
  size_t kept = 0;
  for(size_t k = 0; k < state.size(); k++) {
    const std::array<float, 4>& p = state.position[k];
    bool under = false;
    if(p[0] >= x[0] && p[0] <= x[1] && p[1] >= y[0] && p[1] <= y[1]) {
      const double zs = surface_z(p[0], p[1]);
      under = std::isfinite(zs) && p[2] > zs - 0.5 * spacing;
    }
    if(under) {
      continue;
    }
    state.position[kept] = state.position[k];
    state.velocity[kept] = state.velocity[k];
    state.density[kept] = state.density[k];
    state.stress[kept] = state.stress[k];
    state.kind[kept] = state.kind[k];
    state.id[kept] = static_cast<uint32_t>(kept);
    kept++;
  }
  const size_t removed = state.size() - kept;
  state.resize(kept);
  return removed;
}
