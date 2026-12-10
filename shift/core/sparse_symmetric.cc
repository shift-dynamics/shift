#include "shift/core/sparse_symmetric.h"

#include <algorithm>
#include <cmath>
#include <string>

#include "shift/core/exception.h"

void shift::core::SparseSymmetric::SetPattern(
  unsigned int n, const std::vector<std::vector<unsigned int>>& cliques) {
  n_ = n;
  std::vector<std::vector<unsigned int>> rows(n);
  for(unsigned int i = 0; i < n; i++) {
    rows[i].push_back(i);
  }
  /* each clique once: the points of an element share their coordinates,
  and their copies would only be sorted away again */
  std::vector<std::vector<unsigned int>> distinct(cliques);
  for(std::vector<unsigned int>& clique : distinct) {
    std::sort(clique.begin(), clique.end());
    clique.erase(std::unique(clique.begin(), clique.end()), clique.end());
  }
  std::sort(distinct.begin(), distinct.end());
  distinct.erase(std::unique(distinct.begin(), distinct.end()), distinct.end());
  for(const std::vector<unsigned int>& clique : distinct) {
    for(unsigned int i : clique) {
      if(i >= n) {
        throw shift::core::Exception(
          "A sparse matrix of size " + std::to_string(n) +
          " has a coordinate " + std::to_string(i));
      }
      rows[i].insert(rows[i].end(), clique.begin(), clique.end());
    }
  }
  row_start_.assign(size_t(n) + 1, 0);
  columns_.clear();
  for(unsigned int i = 0; i < n; i++) {
    std::vector<unsigned int>& row = rows[i];
    std::sort(row.begin(), row.end());
    row.erase(std::unique(row.begin(), row.end()), row.end());
    columns_.insert(columns_.end(), row.begin(), row.end());
    row_start_[size_t(i) + 1] = columns_.size();
    std::vector<unsigned int>().swap(row);
  }
  values_.assign(columns_.size(), 0.0);
}

void shift::core::SparseSymmetric::SetUnion(
  const std::vector<const SparseSymmetric*>& matrices) {
  unsigned int n = 0;
  bool sized = false;
  for(const SparseSymmetric* matrix : matrices) {
    if(!matrix) {
      continue;
    }
    if(sized && matrix->size() != n) {
      throw shift::core::Exception(
        "The union of sparse matrices of sizes " + std::to_string(n) +
        " and " + std::to_string(matrix->size()));
    }
    n = matrix->size();
    sized = true;
  }
  n_ = n;
  row_start_.assign(size_t(n) + 1, 0);
  columns_.clear();
  std::vector<unsigned int> row;
  for(unsigned int i = 0; i < n; i++) {
    row.assign(1, i);
    for(const SparseSymmetric* matrix : matrices) {
      if(matrix) {
        row.insert(row.end(), matrix->columns_.begin() + matrix->row_start_[i],
                   matrix->columns_.begin() + matrix->row_start_[size_t(i) + 1]);
      }
    }
    std::sort(row.begin(), row.end());
    row.erase(std::unique(row.begin(), row.end()), row.end());
    columns_.insert(columns_.end(), row.begin(), row.end());
    row_start_[size_t(i) + 1] = columns_.size();
  }
  values_.assign(columns_.size(), 0.0);
}

void shift::core::SparseSymmetric::SetDense(unsigned int n,
                                            const std::vector<double>& dense) {
  if(dense.size() != size_t(n) * n) {
    throw shift::core::Exception("A dense matrix of size " +
                                 std::to_string(n) + " has " +
                                 std::to_string(dense.size()) + " entries");
  }
  n_ = n;
  row_start_.resize(size_t(n) + 1);
  columns_.resize(size_t(n) * n);
  for(unsigned int i = 0; i <= n; i++) {
    row_start_[i] = size_t(i) * n;
  }
  for(unsigned int i = 0; i < n; i++) {
    for(unsigned int j = 0; j < n; j++) {
      columns_[size_t(i) * n + j] = j;
    }
  }
  values_ = dense;
}

long shift::core::SparseSymmetric::Find(unsigned int i, unsigned int j) const {
  if(i >= n_ || j >= n_) {
    return -1;
  }
  const auto begin = columns_.begin() + long(row_start_[i]);
  const auto end = columns_.begin() + long(row_start_[size_t(i) + 1]);
  const auto it = std::lower_bound(begin, end, j);
  return it != end && *it == j ? long(it - columns_.begin()) : -1;
}

double shift::core::SparseSymmetric::Value(unsigned int i,
                                           unsigned int j) const {
  const long k = Find(i, j);
  return k < 0 ? 0.0 : values_[size_t(k)];
}

void shift::core::SparseSymmetric::Add(unsigned int i, unsigned int j,
                                       double value) {
  const long k = Find(i, j);
  if(k < 0) {
    throw shift::core::Exception(
      "Entry (" + std::to_string(i) + ", " + std::to_string(j) +
      ") is not in the pattern of a sparse matrix");
  }
  values_[size_t(k)] += value;
}

void shift::core::SparseSymmetric::Scale(double scale) {
  for(double& value : values_) {
    value *= scale;
  }
}

void shift::core::SparseSymmetric::SetZero() {
  std::fill(values_.begin(), values_.end(), 0.0);
}

void shift::core::SparseSymmetric::Multiply(const double* x, double* y) const {
  for(unsigned int i = 0; i < n_; i++) {
    double sum = 0.0;
    for(size_t k = row_start_[i]; k < row_start_[size_t(i) + 1]; k++) {
      sum += values_[k] * x[columns_[k]];
    }
    y[i] = sum;
  }
}

void shift::core::SparseSymmetric::SubtractProduct(const double* x,
                                                   double* y) const {
  for(unsigned int i = 0; i < n_; i++) {
    double sum = 0.0;
    for(size_t k = row_start_[i]; k < row_start_[size_t(i) + 1]; k++) {
      sum += values_[k] * x[columns_[k]];
    }
    y[i] -= sum;
  }
}

double shift::core::SparseSymmetric::Product(const double* x,
                                             const double* y) const {
  double total = 0.0;
  for(unsigned int i = 0; i < n_; i++) {
    double sum = 0.0;
    for(size_t k = row_start_[i]; k < row_start_[size_t(i) + 1]; k++) {
      sum += values_[k] * y[columns_[k]];
    }
    total += x[i] * sum;
  }
  return total;
}

std::vector<double> shift::core::SparseSymmetric::Dense() const {
  std::vector<double> dense(size_t(n_) * n_, 0.0);
  CopyTo(dense.data());
  return dense;
}

void shift::core::SparseSymmetric::CopyTo(double* dense) const {
  std::fill(dense, dense + size_t(n_) * n_, 0.0);
  for(unsigned int i = 0; i < n_; i++) {
    for(size_t k = row_start_[i]; k < row_start_[size_t(i) + 1]; k++) {
      dense[size_t(i) * n_ + columns_[k]] = values_[k];
    }
  }
}

std::vector<unsigned int> shift::core::EnvelopeCholesky::ReverseCuthillMcKee(
  const SparseSymmetric& a) {
  const unsigned int n = a.size();
  const std::vector<size_t>& start = a.row_start();
  const std::vector<unsigned int>& columns = a.columns();
  auto degree = [&](unsigned int i) {
    return start[size_t(i) + 1] - start[i];
  };
  std::vector<unsigned int> order;
  order.reserve(n);
  std::vector<char> placed(n, 0);
  std::vector<int> level(n, -1);
  std::vector<unsigned int> queue, neighbors;
  /* the levels of a breadth-first search from root over the coordinates
  not yet placed; the last level's coordinate of least degree in *far */
  auto search = [&](unsigned int root, unsigned int* far) {
    queue.assign(1, root);
    level[root] = 0;
    int depth = 0;
    for(size_t q = 0; q < queue.size(); q++) {
      const unsigned int i = queue[q];
      depth = level[i];
      for(size_t k = start[i]; k < start[size_t(i) + 1]; k++) {
        const unsigned int j = columns[k];
        if(!placed[j] && level[j] < 0) {
          level[j] = level[i] + 1;
          queue.push_back(j);
        }
      }
    }
    *far = root;
    size_t best = ~size_t(0);
    for(unsigned int i : queue) {
      if(level[i] == depth && degree(i) < best) {
        best = degree(i);
        *far = i;
      }
      level[i] = -1;
    }
    return depth;
  };
  for(unsigned int seed = 0; seed < n; seed++) {
    if(placed[seed]) {
      continue;
    }
    /* a pseudo-peripheral root of the component (George and Liu): start
    from its coordinate of least degree and move to the far end while the
    depth grows */
    unsigned int root = seed;
    {
      unsigned int far;
      search(seed, &far);
      size_t best = ~size_t(0);
      for(unsigned int i : queue) {
        if(degree(i) < best) {
          best = degree(i);
          root = i;
        }
      }
    }
    unsigned int far;
    int depth = search(root, &far);
    for(int pass = 0; pass < 8; pass++) {
      unsigned int next;
      const int next_depth = search(far, &next);
      if(next_depth <= depth) {
        break;
      }
      root = far;
      far = next;
      depth = next_depth;
    }
    /* Cuthill-McKee from the root: neighbours by ascending degree */
    const size_t begin = order.size();
    order.push_back(root);
    placed[root] = 1;
    for(size_t q = begin; q < order.size(); q++) {
      const unsigned int i = order[q];
      neighbors.clear();
      for(size_t k = start[i]; k < start[size_t(i) + 1]; k++) {
        const unsigned int j = columns[k];
        if(!placed[j]) {
          placed[j] = 1;
          neighbors.push_back(j);
        }
      }
      std::stable_sort(neighbors.begin(), neighbors.end(),
                       [&](unsigned int x, unsigned int y) {
                         return degree(x) < degree(y);
                       });
      order.insert(order.end(), neighbors.begin(), neighbors.end());
    }
  }
  std::reverse(order.begin(), order.end());
  return order;
}

void shift::core::EnvelopeCholesky::clear() {
  n_ = 0;
  order_.clear();
  first_.clear();
  row_offset_.clear();
  values_.clear();
  work_.clear();
}

bool shift::core::EnvelopeCholesky::Factor(const SparseSymmetric& a) {
  const unsigned int n = a.size();
  n_ = n;
  order_ = ReverseCuthillMcKee(a);
  std::vector<unsigned int> position(n);
  for(unsigned int i = 0; i < n; i++) {
    position[order_[i]] = i;
  }
  const std::vector<size_t>& start = a.row_start();
  const std::vector<unsigned int>& columns = a.columns();
  const std::vector<double>& values = a.values();

  /* the envelope: row i from its first entry to the diagonal */
  first_.assign(n, 0);
  for(unsigned int i = 0; i < n; i++) {
    const unsigned int r = order_[i];
    unsigned int first = i;
    for(size_t k = start[r]; k < start[size_t(r) + 1]; k++) {
      first = std::min(first, position[columns[k]]);
    }
    first_[i] = first;
  }
  row_offset_.assign(size_t(n) + 1, 0);
  for(unsigned int i = 0; i < n; i++) {
    row_offset_[size_t(i) + 1] = row_offset_[i] + (i - first_[i] + 1);
  }
  values_.assign(row_offset_[n], 0.0);
  for(unsigned int i = 0; i < n; i++) {
    const unsigned int r = order_[i];
    for(size_t k = start[r]; k < start[size_t(r) + 1]; k++) {
      const unsigned int j = position[columns[k]];
      if(j <= i) {
        values_[row_offset_[i] + (j - first_[i])] = values[k];
      }
    }
  }

  /* row by row: L_ij = (A_ij - sum_k L_ik L_jk) / L_jj over the shared part
  of the envelopes, L_ii = sqrt(A_ii - sum_k L_ik^2); entry k of row i is
  at base_i + k, base_i = offset_i - f_i (unsigned, k >= f_i) */
  double* v = values_.data();
  for(unsigned int i = 0; i < n; i++) {
    const size_t base_i = row_offset_[i] - first_[i];
    for(unsigned int j = first_[i]; j < i; j++) {
      const size_t base_j = row_offset_[j] - first_[j];
      const unsigned int k0 = std::max(first_[i], first_[j]);
      double sum = v[base_i + j];
      for(unsigned int k = k0; k < j; k++) {
        sum -= v[base_i + k] * v[base_j + k];
      }
      v[base_i + j] = sum / v[base_j + j];
    }
    double sum = v[base_i + i];
    for(unsigned int k = first_[i]; k < i; k++) {
      sum -= v[base_i + k] * v[base_i + k];
    }
    if(!(sum > 0.0)) {
      clear();
      return false;
    }
    v[base_i + i] = std::sqrt(sum);
  }
  work_.assign(n, 0.0);
  return true;
}

void shift::core::EnvelopeCholesky::Solve(double* x) const {
  const unsigned int n = n_;
  double* y = work_.data();
  const double* v = values_.data();
  for(unsigned int i = 0; i < n; i++) {
    y[i] = x[order_[i]];
  }
  /* L y = b, then L^T x = y */
  for(unsigned int i = 0; i < n; i++) {
    const size_t base = row_offset_[i] - first_[i];
    double sum = y[i];
    for(unsigned int k = first_[i]; k < i; k++) {
      sum -= v[base + k] * y[k];
    }
    y[i] = sum / v[base + i];
  }
  for(unsigned int i = n; i-- > 0;) {
    const size_t base = row_offset_[i] - first_[i];
    y[i] /= v[base + i];
    const double value = y[i];
    for(unsigned int k = first_[i]; k < i; k++) {
      y[k] -= v[base + k] * value;
    }
  }
  for(unsigned int i = 0; i < n; i++) {
    x[order_[i]] = y[i];
  }
}

void shift::core::EnvelopeCholesky::Solve(double* x, unsigned int count) const {
  if(count == 1) {
    Solve(x);
    return;
  }
  const unsigned int n = n_;
  const size_t width = count;
  block_.resize(size_t(n) * width);
  double* y = block_.data();
  const double* v = values_.data();
  for(unsigned int i = 0; i < n; i++) {
    std::copy_n(x + size_t(order_[i]) * width, width, y + size_t(i) * width);
  }
  /* L Y = B, then L^T X = Y, each entry of the factor read once for all
  the columns */
  for(unsigned int i = 0; i < n; i++) {
    const size_t base = row_offset_[i] - first_[i];
    double* yi = y + size_t(i) * width;
    for(unsigned int k = first_[i]; k < i; k++) {
      const double l = v[base + k];
      const double* yk = y + size_t(k) * width;
      for(size_t c = 0; c < width; c++) {
        yi[c] -= l * yk[c];
      }
    }
    const double d = v[base + i];
    for(size_t c = 0; c < width; c++) {
      yi[c] /= d;
    }
  }
  for(unsigned int i = n; i-- > 0;) {
    const size_t base = row_offset_[i] - first_[i];
    double* yi = y + size_t(i) * width;
    const double d = v[base + i];
    for(size_t c = 0; c < width; c++) {
      yi[c] /= d;
    }
    for(unsigned int k = first_[i]; k < i; k++) {
      const double l = v[base + k];
      double* yk = y + size_t(k) * width;
      for(size_t c = 0; c < width; c++) {
        yk[c] -= l * yi[c];
      }
    }
  }
  for(unsigned int i = 0; i < n; i++) {
    std::copy_n(y + size_t(i) * width, width, x + size_t(order_[i]) * width);
  }
}

bool shift::core::EnvelopeLU::Factor(const SparseSymmetric& a) {
  const unsigned int n = a.size();
  n_ = n;
  order_ = EnvelopeCholesky::ReverseCuthillMcKee(a);
  std::vector<unsigned int> position(n);
  for(unsigned int i = 0; i < n; i++) {
    position[order_[i]] = i;
  }
  const std::vector<size_t>& start = a.row_start();
  const std::vector<unsigned int>& columns = a.columns();
  const std::vector<double>& values = a.values();

  /* the envelope, as EnvelopeCholesky's: row i of L and column i of U from
  f_i to the diagonal */
  first_.assign(n, 0);
  for(unsigned int i = 0; i < n; i++) {
    const unsigned int r = order_[i];
    unsigned int first = i;
    for(size_t k = start[r]; k < start[size_t(r) + 1]; k++) {
      first = std::min(first, position[columns[k]]);
    }
    first_[i] = first;
  }
  row_offset_.assign(size_t(n) + 1, 0);
  for(unsigned int i = 0; i < n; i++) {
    row_offset_[size_t(i) + 1] = row_offset_[i] + (i - first_[i] + 1);
  }
  lower_.assign(row_offset_[n], 0.0);
  upper_.assign(row_offset_[n], 0.0);
  for(unsigned int i = 0; i < n; i++) {
    const unsigned int r = order_[i];
    for(size_t k = start[r]; k < start[size_t(r) + 1]; k++) {
      const unsigned int j = position[columns[k]];
      /* A_ij below the diagonal into row i of L, on and above it into
      column j of U */
      if(j < i) {
        lower_[row_offset_[i] + (j - first_[i])] = values[k];
      } else {
        upper_[row_offset_[j] + (i - first_[j])] = values[k];
      }
    }
  }

  /* row i of L and column i of U together, j ascending:
  L_ij = (A_ij - sum_k L_ik U_kj) / U_jj and U_ji = A_ji - sum_k L_jk U_ki
  over the shared part of the envelopes, then U_ii = A_ii - sum_k L_ik U_ki;
  entry k of row (column) i is at base_i + k, base_i = offset_i - f_i */
  double* l = lower_.data();
  double* u = upper_.data();
  for(unsigned int i = 0; i < n; i++) {
    const size_t base_i = row_offset_[i] - first_[i];
    for(unsigned int j = first_[i]; j < i; j++) {
      const size_t base_j = row_offset_[j] - first_[j];
      const unsigned int k0 = std::max(first_[i], first_[j]);
      double lower = l[base_i + j];
      double upper = u[base_i + j];
      for(unsigned int k = k0; k < j; k++) {
        lower -= l[base_i + k] * u[base_j + k];
        upper -= l[base_j + k] * u[base_i + k];
      }
      l[base_i + j] = lower / u[base_j + j];
      u[base_i + j] = upper;
    }
    double pivot = u[base_i + i];
    for(unsigned int k = first_[i]; k < i; k++) {
      pivot -= l[base_i + k] * u[base_i + k];
    }
    if(pivot == 0.0 || !std::isfinite(pivot)) {
      n_ = 0;
      return false;
    }
    u[base_i + i] = pivot;
  }
  work_.assign(n, 0.0);
  return true;
}

void shift::core::EnvelopeLU::Solve(double* x) const {
  const unsigned int n = n_;
  double* y = work_.data();
  const double* l = lower_.data();
  const double* u = upper_.data();
  for(unsigned int i = 0; i < n; i++) {
    y[i] = x[order_[i]];
  }
  /* L y = b by rows, then U x = y by columns */
  for(unsigned int i = 0; i < n; i++) {
    const size_t base = row_offset_[i] - first_[i];
    double sum = y[i];
    for(unsigned int k = first_[i]; k < i; k++) {
      sum -= l[base + k] * y[k];
    }
    y[i] = sum;
  }
  for(unsigned int i = n; i-- > 0;) {
    const size_t base = row_offset_[i] - first_[i];
    y[i] /= u[base + i];
    const double value = y[i];
    for(unsigned int k = first_[i]; k < i; k++) {
      y[k] -= u[base + k] * value;
    }
  }
  for(unsigned int i = 0; i < n; i++) {
    x[order_[i]] = y[i];
  }
}
