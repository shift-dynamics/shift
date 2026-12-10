/* SparseSymmetric, EnvelopeCholesky and the supernodal factors: the pattern
holds what the cliques couple and nothing else; products agree with the
dense matrix; the envelope factor of a grid's matrix, numbered at random,
solves it as the dense Cholesky factor does while storing a narrow band; the
supernodal Cholesky factor solves it as the envelope does, with fewer
entries, and the supernodal LU solves a matrix of the same pattern whose
values are not symmetric, again after its values change; and a matrix that
is not positive definite is refused. */

#include <algorithm>
#include <cmath>
#include <vector>

#include <gtest/gtest.h>

#include "shift/core/exception.h"
#include "shift/core/sparse_symmetric.h"
#include "shift/core/supernodal.h"

#include "ksl/linalg.h"

/* a grid of nx x ny nodes with 3 coordinates each, the coordinates of
neighbouring nodes coupled, numbered by the permutation i -> (i * stride) %
n; the matrix diagonally dominant, so positive definite */
static shift::core::SparseSymmetric GridMatrix(unsigned int nx,
                                               unsigned int ny,
                                               unsigned int stride) {
  const unsigned int n = 3 * nx * ny;
  auto number = [&](unsigned int node, unsigned int c) {
    return ((3 * node + c) * stride) % n;
  };
  std::vector<std::vector<unsigned int>> cliques;
  for(unsigned int x = 0; x + 1 < nx; x++) {
    for(unsigned int y = 0; y + 1 < ny; y++) {
      std::vector<unsigned int> clique;
      for(unsigned int node : {x * ny + y, x * ny + y + 1, (x + 1) * ny + y,
                               (x + 1) * ny + y + 1}) {
        for(unsigned int c = 0; c < 3; c++) {
          clique.push_back(number(node, c));
        }
      }
      cliques.push_back(clique);
    }
  }
  shift::core::SparseSymmetric a;
  a.SetPattern(n, cliques);
  for(unsigned int i = 0; i < n; i++) {
    for(size_t k = a.row_start()[i]; k < a.row_start()[i + 1]; k++) {
      const unsigned int j = a.columns()[k];
      a.values()[k] =
        i == j ? 40.0 : -0.5 - 0.1 * std::sin(double(i + j) + 0.3);
    }
  }
  return a;
}

TEST(SparseSymmetric, PatternAndProducts) {
  shift::core::SparseSymmetric a;
  a.SetPattern(5, {{0, 2}, {2, 4, 3}});
  EXPECT_GE(a.Find(0, 2), 0);
  EXPECT_GE(a.Find(4, 3), 0);
  EXPECT_GE(a.Find(1, 1), 0); /* the diagonal is always there */
  EXPECT_LT(a.Find(0, 4), 0);
  EXPECT_LT(a.Find(1, 2), 0);
  EXPECT_THROW(a.Add(0, 4, 1.0), shift::core::Exception);
  a.Add(0, 2, 1.5);
  a.Add(2, 0, 1.5);
  a.Add(2, 4, -2.0);
  a.Add(4, 2, -2.0);
  for(unsigned int i = 0; i < 5; i++) {
    a.Add(i, i, 3.0 + i);
  }
  EXPECT_EQ(a.Value(0, 4), 0.0);
  EXPECT_EQ(a.Value(2, 4), -2.0);
  const std::vector<double> dense = a.Dense();
  const double x[5] = {0.3, -1.0, 2.0, 0.7, -0.4};
  const double z[5] = {1.0, 0.2, -0.5, 0.1, 0.9};
  double y[5], w[5] = {1.0, 1.0, 1.0, 1.0, 1.0};
  a.Multiply(x, y);
  a.SubtractProduct(x, w);
  double xz = 0.0;
  for(int i = 0; i < 5; i++) {
    double expected = 0.0;
    for(int j = 0; j < 5; j++) {
      expected += dense[5 * i + j] * x[j];
    }
    EXPECT_DOUBLE_EQ(y[i], expected);
    EXPECT_DOUBLE_EQ(w[i], 1.0 - expected);
    xz += z[i] * expected;
  }
  EXPECT_NEAR(a.Product(z, x), xz, 1e-14);
}

TEST(EnvelopeCholesky, SolvesAGridNumberedAtRandom) {
  const unsigned int nx = 30, ny = 7;
  const shift::core::SparseSymmetric a = GridMatrix(nx, ny, 97);
  const unsigned int n = a.size();
  shift::core::EnvelopeCholesky factor;
  ASSERT_TRUE(factor.Factor(a));
  /* reverse Cuthill-McKee puts the coordinates of the short side of the
  grid together: a band of a few rows of nodes */
  const size_t band = 3 * (ny + 2) * 2;
  EXPECT_LT(factor.envelope_size(), size_t(n) * band);
  EXPECT_LT(10 * factor.envelope_size(), size_t(n) * (n + 1) / 2);

  std::vector<double> dense = a.Dense();
  ASSERT_EQ(ksl_linalg_cholesky_rmo(dense.data(), int(n)), 0);
  std::vector<double> b(n), expected(n), x(n);
  for(unsigned int i = 0; i < n; i++) {
    b[i] = std::cos(0.7 * double(i)) + 0.01 * double(i % 5);
  }
  ksl_linalg_cholesky_solve_rmo(dense.data(), b.data(), expected.data(),
                                int(n));
  x = b;
  factor.Solve(x.data());
  for(unsigned int i = 0; i < n; i++) {
    EXPECT_NEAR(x[i], expected[i], 1e-12 * (1.0 + std::fabs(expected[i])));
  }
  /* and A x = b */
  std::vector<double> ax(n);
  a.Multiply(x.data(), ax.data());
  for(unsigned int i = 0; i < n; i++) {
    EXPECT_NEAR(ax[i], b[i], 1e-11);
  }
}

/* the solve of several columns in one pass gives each column's own solve */
TEST(EnvelopeCholesky, SolvesSeveralColumnsInOnePass) {
  const shift::core::SparseSymmetric a = GridMatrix(20, 6, 61);
  const unsigned int n = a.size();
  shift::core::EnvelopeCholesky factor;
  ASSERT_TRUE(factor.Factor(a));
  constexpr unsigned int count = 4;
  std::vector<double> block(size_t(n) * count);
  for(unsigned int i = 0; i < n; i++) {
    for(unsigned int c = 0; c < count; c++) {
      block[size_t(i) * count + c] = std::sin(0.3 * double(i) + double(c));
    }
  }
  std::vector<double> columns = block;
  factor.Solve(block.data(), count);
  for(unsigned int c = 0; c < count; c++) {
    std::vector<double> x(n);
    for(unsigned int i = 0; i < n; i++) {
      x[i] = columns[size_t(i) * count + c];
    }
    factor.Solve(x.data());
    for(unsigned int i = 0; i < n; i++) {
      EXPECT_NEAR(block[size_t(i) * count + c], x[i],
                  1e-13 * (1.0 + std::fabs(x[i])));
    }
  }
}

TEST(EnvelopeCholesky, OrderIsAPermutation) {
  const shift::core::SparseSymmetric a = GridMatrix(9, 4, 5);
  std::vector<unsigned int> order =
    shift::core::EnvelopeCholesky::ReverseCuthillMcKee(a);
  ASSERT_EQ(order.size(), size_t(a.size()));
  std::sort(order.begin(), order.end());
  for(unsigned int i = 0; i < a.size(); i++) {
    EXPECT_EQ(order[i], i);
  }
  /* two components: both are ordered */
  shift::core::SparseSymmetric b;
  b.SetPattern(6, {{0, 3}, {1, 4, 5}});
  order = shift::core::EnvelopeCholesky::ReverseCuthillMcKee(b);
  std::sort(order.begin(), order.end());
  EXPECT_EQ(order, (std::vector<unsigned int>{0, 1, 2, 3, 4, 5}));
}

TEST(EnvelopeCholesky, RefusesIndefinite) {
  shift::core::SparseSymmetric a;
  a.SetDense(2, {1.0, 2.0, 2.0, 1.0});
  shift::core::EnvelopeCholesky factor;
  EXPECT_FALSE(factor.Factor(a));
  EXPECT_TRUE(factor.empty());
}

/* the residual of A x = b, column by column, for n x count row-major x, b */
static double Residual(const shift::core::SparseSymmetric& a,
                       const std::vector<double>& x,
                       const std::vector<double>& b, unsigned int count) {
  const unsigned int n = a.size();
  double worst = 0.0;
  std::vector<double> column(n), product(n);
  for(unsigned int c = 0; c < count; c++) {
    for(unsigned int i = 0; i < n; i++) {
      column[i] = x[size_t(i) * count + c];
    }
    a.Multiply(column.data(), product.data());
    for(unsigned int i = 0; i < n; i++) {
      worst = std::max(worst,
                       std::fabs(product[i] - b[size_t(i) * count + c]));
    }
  }
  return worst;
}

static std::vector<double> RightHandSides(unsigned int n, unsigned int count) {
  std::vector<double> b(size_t(n) * count);
  for(unsigned int i = 0; i < n; i++) {
    for(unsigned int c = 0; c < count; c++) {
      b[size_t(i) * count + c] =
        std::cos(0.7 * double(i) + double(c)) + 0.01 * double(i % 5);
    }
  }
  return b;
}

TEST(SupernodalCholesky, SolvesAGridAsTheEnvelopeDoes) {
  const shift::core::SparseSymmetric a = GridMatrix(30, 20, 97);
  const unsigned int n = a.size();
  shift::core::SupernodalCholesky factor;
  ASSERT_TRUE(factor.Factor(a));
  shift::core::EnvelopeCholesky envelope;
  ASSERT_TRUE(envelope.Factor(a));
  /* the minimum degree order fills far less of a square grid than a band */
  EXPECT_LT(factor.factor_size(), envelope.envelope_size());
  EXPECT_LT(factor.supernode_count(), size_t(n) / 2);
  for(unsigned int count : {1u, 3u}) {
    const std::vector<double> b = RightHandSides(n, count);
    std::vector<double> x = b, expected = b;
    factor.Solve(x.data(), count);
    envelope.Solve(expected.data(), count);
    for(size_t i = 0; i < x.size(); i++) {
      EXPECT_NEAR(x[i], expected[i], 1e-12 * (1.0 + std::fabs(expected[i])));
    }
    EXPECT_LT(Residual(a, x, b, count), 1e-11);
  }
}

TEST(SupernodalCholesky, RefusesIndefinite) {
  shift::core::SparseSymmetric a;
  a.SetDense(2, {1.0, 2.0, 2.0, 1.0});
  shift::core::SupernodalCholesky factor;
  EXPECT_FALSE(factor.Factor(a));
  EXPECT_TRUE(factor.empty());
}

TEST(SupernodalLU, SolvesValuesThatAreNotSymmetric) {
  shift::core::SparseSymmetric a = GridMatrix(25, 12, 61);
  const unsigned int n = a.size();
  /* the entries above the diagonal differ from those below */
  auto unsymmetric = [&](double phase) {
    for(unsigned int i = 0; i < n; i++) {
      for(size_t k = a.row_start()[i]; k < a.row_start()[i + 1]; k++) {
        const unsigned int j = a.columns()[k];
        if(j != i) {
          a.values()[k] = (j > i ? -0.9 : -0.2) +
                          0.3 * std::sin(1.7 * double(i) + double(j) + phase);
        }
      }
    }
  };
  shift::core::SupernodalLU factor;
  for(double phase : {0.0, 1.1}) {
    /* the second factors new values of the same pattern, on its analysis */
    unsymmetric(phase);
    ASSERT_TRUE(factor.Factor(a));
    for(unsigned int count : {1u, 6u}) {
      const std::vector<double> b = RightHandSides(n, count);
      std::vector<double> x = b;
      factor.Solve(x.data(), count);
      EXPECT_LT(Residual(a, x, b, count), 1e-11);
    }
  }
  /* a new pattern is analyzed again */
  const shift::core::SparseSymmetric other = GridMatrix(9, 9, 5);
  ASSERT_TRUE(factor.Factor(other));
  EXPECT_EQ(factor.size(), other.size());
  const std::vector<double> b = RightHandSides(other.size(), 1);
  std::vector<double> x = b;
  factor.Solve(x.data());
  EXPECT_LT(Residual(other, x, b, 1), 1e-11);
}

TEST(SupernodalLU, RefusesAZeroPivot) {
  shift::core::SparseSymmetric a;
  a.SetDense(2, {0.0, 1.0, 1.0, 0.0});
  shift::core::SupernodalLU factor;
  EXPECT_FALSE(factor.Factor(a));
  EXPECT_TRUE(factor.empty());
}
