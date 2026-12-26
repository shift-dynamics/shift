/* the waves on the still water around an SPH liquid (sph::StillWaves): a
train of waves made in the generation zone inside the liquid's box runs out
across the still water at the celerity of the linear dispersion relation,
deep, shallow and between (where G_h is interpolated between depths), meets
the liquid's surface at the inner edge of the absorbing zone, and leaves
through the damping zone at the far side without coming back. */

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <vector>

#include <gtest/gtest.h>

#include "shift/core/sph/still_waves.h"

namespace shift {
namespace test {

class StillWavesTest : public ::testing::Test {
protected:
  /*! a train of waves exp(i (k x - omega t)) of amplitude a along x */
  struct Train {
    double wavelength = 0.5;
    double amplitude = 0.005;
    double depth = 1.0;
    double dx = 0.0625;
    std::array<double, 4> box = {-1.0, 1.0, -4.0, 4.0};
    std::array<double, 4> extent = {-1.5, 4.5, -4.0, 4.0};
    double absorbing = 0.5;
    double damping = 1.0;
    /* a strip this deep along the side y = extent[2], within damping of
    it, 0 for none: shallower cells that set the lowest depth of G_h */
    double shallow = 0.0;
    double duration = 15.0;
    double sample_from = 12.0; //!< the time from which the cells are fit
    double k() const {
      return 2.0 * M_PI / wavelength;
    }
    double omega() const {
      return shift::core::sph::StillWaves::Frequency(k(), depth, 9.81);
    }
  };

  /* the complex amplitude Z (eta = Re(Z exp(-i omega t))) of each cell
  along the row nearest y = 0, fit over the samples from sample_from by
  least squares in cos, sin and a constant */
  static void Run(shift::core::sph::StillWaves& waves, const Train& train,
                  std::vector<double>& x, std::vector<std::complex<double>>& z) {
    shift::core::sph::StillWaves::Region region;
    region.level = 0.0;
    region.extent = train.extent;
    region.box = train.box;
    region.absorbing = train.absorbing;
    region.spacing = train.dx;
    region.gravity = 9.81;
    waves.resolution = train.dx;
    waves.generation_width = train.absorbing;
    waves.damping_width = train.damping;
    const double strip = train.extent[2] + 0.5 * train.damping;
    waves.Setup(region, [&train, strip](double, double y) {
      return train.shallow > 0.0 && y < strip ? train.shallow : train.depth;
    });
    ASSERT_GT(waves.get_nx(), 0);
    const long nx = waves.get_nx();
    const long row =
      long(std::floor((0.0 - waves.get_origin()[1]) / train.dx));
    x.resize(size_t(nx));
    for(long i = 0; i < nx; i++) {
      x[size_t(i)] = waves.get_origin()[0] + (i + 0.5) * train.dx;
    }
    /* the normal equations of eta = c0 cos(w t) + c1 sin(w t) + c2 */
    std::vector<std::array<double, 3>> rhs(size_t(nx), {0.0, 0.0, 0.0});
    double m[3][3] = {{0.0}};
    const double k = train.k(), omega = train.omega();
    const auto& points = waves.get_drive_points();
    std::vector<double> surface(points.size());
    std::vector<float> eta;
    const double dt = waves.get_step();
    /* the amplitude grown over two periods from rest */
    const double ramp = 4.0 * M_PI / omega;
    for(long s = 0; s * dt <= train.duration; s++) {
      const double t = s * dt;
      const double a = train.amplitude * std::min(1.0, t / ramp);
      for(size_t p = 0; p < points.size(); p++) {
        surface[p] = -a * std::cos(k * points[p][0] - omega * t);
      }
      waves.Advance(t, surface);
      if(t < train.sample_from) {
        continue;
      }
      waves.Elevation(t, eta);
      const double basis[3] = {std::cos(omega * t), std::sin(omega * t), 1.0};
      for(int a = 0; a < 3; a++) {
        for(int b = 0; b < 3; b++) {
          m[a][b] += basis[a] * basis[b];
        }
      }
      for(long i = 0; i < nx; i++) {
        const double e = eta[size_t(row) * size_t(nx) + size_t(i)];
        for(int a = 0; a < 3; a++) {
          rhs[size_t(i)][size_t(a)] += basis[a] * e;
        }
      }
    }
    /* m is the same for every cell: solve by Cramer's rule */
    const auto det3 = [](double a[3][3]) {
      return a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1]) -
             a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0]) +
             a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
    };
    const double d = det3(m);
    z.resize(size_t(nx));
    for(long i = 0; i < nx; i++) {
      double c[2];
      for(int col = 0; col < 2; col++) {
        double a[3][3];
        for(int r = 0; r < 3; r++) {
          for(int q = 0; q < 3; q++) {
            a[r][q] = q == col ? rhs[size_t(i)][size_t(r)] : m[r][q];
          }
        }
        c[col] = det3(a) / d;
      }
      /* Re(Z e^{-i w t}) = Re(Z) cos + Im(Z) sin */
      z[size_t(i)] = std::complex<double>(c[0], c[1]);
    }
  }

  /* the wavenumber of the cells from x0 to x1: the slope of the phase of
  Z, a least squares line through it unwrapped */
  static double Wavenumber(const std::vector<double>& x,
                           const std::vector<std::complex<double>>& z,
                           double x0, double x1) {
    double sx = 0.0, sy = 0.0, sxx = 0.0, sxy = 0.0, n = 0.0;
    double last = 0.0, unwrap = 0.0;
    bool first = true;
    for(size_t i = 0; i < x.size(); i++) {
      if(x[i] < x0 || x[i] > x1) {
        continue;
      }
      double phase = std::arg(z[i]);
      if(!first) {
        while(phase + unwrap - last > M_PI) {
          unwrap -= 2.0 * M_PI;
        }
        while(phase + unwrap - last < -M_PI) {
          unwrap += 2.0 * M_PI;
        }
      }
      phase += unwrap;
      last = phase;
      first = false;
      sx += x[i];
      sy += phase;
      sxx += x[i] * x[i];
      sxy += x[i] * phase;
      n += 1.0;
    }
    return (n * sxy - sx * sy) / (n * sxx - sx * sx);
  }

  /* the share of the wave that comes back, |R| / |I|, of Z = I e^{i k x} +
  R e^{-i k x} fit by least squares to the cells from x0 to x1 */
  static double Reflection(const std::vector<double>& x,
                           const std::vector<std::complex<double>>& z,
                           double k, double x0, double x1) {
    /* normal equations of the two complex unknowns */
    std::complex<double> a11 = 0.0, a12 = 0.0, a22 = 0.0, b1 = 0.0, b2 = 0.0;
    for(size_t i = 0; i < x.size(); i++) {
      if(x[i] < x0 || x[i] > x1) {
        continue;
      }
      const std::complex<double> e1 = std::polar(1.0, k * x[i]);
      const std::complex<double> e2 = std::polar(1.0, -k * x[i]);
      a11 += std::conj(e1) * e1;
      a12 += std::conj(e1) * e2;
      a22 += std::conj(e2) * e2;
      b1 += std::conj(e1) * z[i];
      b2 += std::conj(e2) * z[i];
    }
    const std::complex<double> a21 = std::conj(a12);
    const std::complex<double> det = a11 * a22 - a12 * a21;
    const std::complex<double> incident = (b1 * a22 - a12 * b2) / det;
    const std::complex<double> reflected = (a11 * b2 - a21 * b1) / det;
    return std::abs(reflected) / std::abs(incident);
  }

  /* Z of the cell nearest x */
  static std::complex<double> At(const std::vector<double>& x,
                                 const std::vector<std::complex<double>>& z,
                                 double at) {
    size_t best = 0;
    for(size_t i = 0; i < x.size(); i++) {
      if(std::fabs(x[i] - at) < std::fabs(x[best] - at)) {
        best = i;
      }
    }
    return z[best];
  }
};

TEST_F(StillWavesTest, RelaxationWeight) {
  EXPECT_EQ(shift::core::sph::StillWaves::RelaxationWeight(-0.1), 0.0);
  EXPECT_EQ(shift::core::sph::StillWaves::RelaxationWeight(0.0), 0.0);
  EXPECT_NEAR(shift::core::sph::StillWaves::RelaxationWeight(0.5),
              std::expm1(std::pow(0.5, 3.5)) / std::expm1(1.0), 1e-15);
  EXPECT_EQ(shift::core::sph::StillWaves::RelaxationWeight(1.0), 1.0);
  EXPECT_EQ(shift::core::sph::StillWaves::RelaxationWeight(2.0), 1.0);
}

/* the transforms there and back give the data again, and the transform of
a single wave is a spike at its wavenumber */
TEST_F(StillWavesTest, FourierTransform) {
  const long nx = 16, ny = 8;
  std::vector<std::complex<double>> data(size_t(nx * ny));
  for(long j = 0; j < ny; j++) {
    for(long i = 0; i < nx; i++) {
      data[size_t(j * nx + i)] =
        std::polar(1.0, 2.0 * M_PI * (3.0 * i / nx + 2.0 * j / ny));
    }
  }
  const auto original = data;
  shift::core::sph::StillWaves::Fourier(data, nx, ny, false);
  for(long j = 0; j < ny; j++) {
    for(long i = 0; i < nx; i++) {
      const double expected = i == 3 && j == 2 ? double(nx * ny) : 0.0;
      EXPECT_NEAR(std::abs(data[size_t(j * nx + i)]), expected, 1e-9);
    }
  }
  shift::core::sph::StillWaves::Fourier(data, nx, ny, true);
  for(size_t c = 0; c < data.size(); c++) {
    EXPECT_NEAR(std::abs(data[c] - original[c]), 0.0, 1e-12);
  }
}

/* deep water (k h = 12.6): the waves run out at the celerity of omega^2 = g
k, keep their height, meet the liquid's at the absorbing zone's inner edge,
and less than 3 % comes back from the damping zone */
TEST_F(StillWavesTest, DeepWaterTrain) {
  Train train;
  shift::core::sph::StillWaves waves;
  std::vector<double> x;
  std::vector<std::complex<double>> z;
  Run(waves, train, x, z);
  EXPECT_EQ(waves.get_depth_levels().size(), 1u);
  const double k = Wavenumber(x, z, 1.5, 2.5);
  EXPECT_NEAR(k / train.k(), 1.0, 0.01);
  EXPECT_NEAR(std::abs(At(x, z, 2.0)) / train.amplitude, 1.0, 0.1);
  EXPECT_LT(Reflection(x, z, train.k(), 1.0, 3.0), 0.03);
  /* at the inner edge of the absorbing zone, d = w: the liquid's wave */
  const double seam = train.box[1] - train.absorbing;
  size_t cell = 0;
  for(size_t i = 0; i < x.size(); i++) {
    if(std::fabs(x[i] - seam) < std::fabs(x[cell] - seam)) {
      cell = i;
    }
  }
  const std::complex<double> liquid =
    train.amplitude * std::polar(1.0, train.k() * x[cell]);
  EXPECT_LT(std::abs(z[cell] - liquid) / train.amplitude, 0.05);
}

/* shallow water (k h = 0.25): omega = k sqrt(g h) less a little */
TEST_F(StillWavesTest, ShallowWaterTrain) {
  Train train;
  train.wavelength = 2.0;
  train.depth = 0.08;
  train.dx = 0.25;
  train.box = {-2.0, 2.0, -8.0, 8.0};
  train.extent = {-3.0, 11.0, -8.0, 8.0};
  train.absorbing = 1.0;
  train.damping = 4.0;
  train.duration = 26.0;
  train.sample_from = 16.0;
  shift::core::sph::StillWaves waves;
  std::vector<double> x;
  std::vector<std::complex<double>> z;
  Run(waves, train, x, z);
  const double k = Wavenumber(x, z, 2.0, 6.0);
  EXPECT_NEAR(k / train.k(), 1.0, 0.02);
  /* the celerity of the shallow water equations is 1 % off */
  EXPECT_GT(std::sqrt(9.81 * train.depth) / (train.omega() / train.k()),
            1.005);
  EXPECT_NEAR(std::abs(At(x, z, 4.0)) / train.amplitude, 1.0, 0.1);
  EXPECT_LT(Reflection(x, z, train.k(), 2.0, 6.0), 0.03);
}

/* between (k h = 1), where the depth lies between two of G_h's: a
shallower strip sets the depths at 0.1, 0.141, 0.2, 0.283 and 0.4 */
TEST_F(StillWavesTest, IntermediateDepthBetweenLevels) {
  Train train;
  train.depth = 0.3;
  train.wavelength = 2.0 * M_PI * train.depth;
  train.shallow = 0.1;
  train.dx = 0.2;
  train.box = {-2.0, 2.0, -8.0, 8.0};
  train.extent = {-3.0, 11.0, -8.0, 8.0};
  train.absorbing = 1.0;
  train.damping = 4.0;
  train.duration = 26.0;
  train.sample_from = 16.0;
  shift::core::sph::StillWaves waves;
  std::vector<double> x;
  std::vector<std::complex<double>> z;
  Run(waves, train, x, z);
  ASSERT_GE(waves.get_depth_levels().size(), 5u);
  EXPECT_NEAR(waves.get_depth_levels()[0], 0.1, 1e-12);
  const double k = Wavenumber(x, z, 2.0, 6.0);
  EXPECT_NEAR(k / train.k(), 1.0, 0.01);
}

/* the same drive gives the same field */
TEST_F(StillWavesTest, Deterministic) {
  Train train;
  train.duration = 2.0;
  train.sample_from = 1.0;
  shift::core::sph::StillWaves a, b;
  std::vector<double> x;
  std::vector<std::complex<double>> za, zb;
  Run(a, train, x, za);
  Run(b, train, x, zb);
  EXPECT_EQ(za, zb);
  std::vector<float> ea, eb;
  a.Elevation(a.get_time(), ea);
  b.Elevation(b.get_time(), eb);
  EXPECT_EQ(ea, eb);
}

/* the surface of a box of particles is at its top, half a spacing over the
top layer's centres, as a viewer draws it; nothing beyond the box */
TEST_F(StillWavesTest, SurfaceOfTheParticles) {
  shift::core::sph::Settings settings;
  settings.spacing = 0.01f;
  shift::core::sph::Material water;
  water.fluid = true;
  water.density = 1000.0f;
  shift::core::sph::State state;
  state.AddLiquidBox({0.0, 0.0, 0.0}, {0.2, 0.2, 0.1}, 0, water, settings);
  std::vector<double> z;
  shift::core::sph::StillWaves::SurfaceZ(state, 0.01, 1.3 * 1.5 * 0.01,
                                         {{0.1, 0.1}, {0.5, 0.5}}, z);
  ASSERT_EQ(z.size(), 2u);
  EXPECT_NEAR(z[0], 0.0, 0.002);
  EXPECT_TRUE(std::isnan(z[1]));
}

} // namespace test
} // namespace shift
