#include "shift/core/supernodal.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

#include <amd.h>
#include <cblas.h>
#include <lapacke.h>

namespace shift {
namespace core {

/* the elimination tree of the pattern of a in the order: parent[k] of the
k-th column, -1 at a root (Liu's algorithm, with path compression) */
static void EliminationTree(const shift::core::SparseSymmetric& a,
                            const std::vector<unsigned int>& order,
                            const std::vector<unsigned int>& position,
                            std::vector<long>* parent) {
  const unsigned int n = a.size();
  parent->assign(n, -1);
  std::vector<long> ancestor(n, -1);
  for(unsigned int k = 0; k < n; k++) {
    const unsigned int c = order[k];
    for(size_t e = a.row_start()[c]; e < a.row_start()[size_t(c) + 1]; e++) {
      long r = position[a.columns()[e]];
      while(r != -1 && r < long(k)) {
        const long next = ancestor[r];
        ancestor[r] = k;
        if(next == -1) {
          (*parent)[r] = k;
        }
        r = next;
      }
    }
  }
}

bool shift::core::Supernodal::Analyze(const SparseSymmetric& a) {
  const unsigned int n = a.size();
  n_ = n;
  pattern_start_ = a.row_start();
  pattern_columns_ = a.columns();

  /* approximate minimum degree, on the pattern (both triangles) */
  std::vector<int32_t> ap(size_t(n) + 1), ai(a.columns().size()), p(n);
  for(unsigned int i = 0; i <= n; i++) {
    ap[i] = int32_t(a.row_start()[i]);
  }
  for(size_t e = 0; e < ai.size(); e++) {
    ai[e] = int32_t(a.columns()[e]);
  }
  if(n > 0) {
    const int status =
      amd_order(int32_t(n), ap.data(), ai.data(), p.data(), nullptr, nullptr);
    if(status != AMD_OK && status != AMD_OK_BUT_JUMBLED) {
      return false;
    }
  }
  std::vector<unsigned int> amd(p.begin(), p.end()), amd_position(n);
  for(unsigned int k = 0; k < n; k++) {
    amd_position[amd[k]] = k;
  }

  /* a postorder of the elimination tree, so that each supernode's columns
  are consecutive and its descendants come before it */
  std::vector<long> parent;
  EliminationTree(a, amd, amd_position, &parent);
  std::vector<long> child(n, -1), sibling(n, -1);
  for(long k = long(n) - 1; k >= 0; k--) {
    if(parent[k] != -1) {
      sibling[k] = child[parent[k]];
      child[parent[k]] = k;
    }
  }
  order_.clear();
  order_.reserve(n);
  std::vector<long> stack;
  for(unsigned int root = 0; root < n; root++) {
    if(parent[root] != -1) {
      continue;
    }
    stack.push_back(root);
    while(!stack.empty()) {
      const long top = stack.back();
      if(child[top] != -1) {
        /* descend to the first child not yet done */
        const long c = child[top];
        child[top] = sibling[c];
        stack.push_back(c);
      } else {
        stack.pop_back();
        order_.push_back(amd[top]);
      }
    }
  }
  position_.assign(n, 0);
  for(unsigned int k = 0; k < n; k++) {
    position_[order_[k]] = k;
  }
  EliminationTree(a, order_, position_, &parent);

  /* the pattern of each column of L below the diagonal: row i is in column
  j for each j on the paths up the tree from the entries of row i to i (the
  row subtrees), each column's rows found in ascending order */
  std::vector<std::vector<unsigned int>> structure(n);
  std::vector<long> mark(n, -1);
  for(unsigned int i = 0; i < n; i++) {
    mark[i] = i;
    const unsigned int c = order_[i];
    for(size_t e = a.row_start()[c]; e < a.row_start()[size_t(c) + 1]; e++) {
      long j = position_[a.columns()[e]];
      while(j != -1 && j < long(i) && mark[j] != long(i)) {
        structure[j].push_back(i);
        mark[j] = i;
        j = parent[j];
      }
    }
  }

  /* the fundamental supernodes: column j + 1 joins j's supernode when it is
  j's parent, j is its only child, and their patterns below agree */
  std::vector<unsigned int> children(n, 0);
  for(unsigned int j = 0; j < n; j++) {
    if(parent[j] != -1) {
      children[parent[j]]++;
    }
  }
  first_.clear();
  supernode_of_.assign(n, 0);
  for(unsigned int j = 0; j < n; j++) {
    const bool joins = j > 0 && parent[j - 1] == long(j) &&
                       children[j] == 1 &&
                       structure[j - 1].size() == structure[j].size() + 1;
    if(!joins) {
      first_.push_back(j);
    }
    supernode_of_[j] = unsigned(first_.size() - 1);
  }
  first_.push_back(n);
  const size_t supernodes = first_.size() - 1;

  /* each supernode's rows: its columns, then the rows below its last */
  row_start_.assign(supernodes + 1, 0);
  rows_.clear();
  block_.assign(supernodes + 1, 0);
  factor_entries_ = 0;
  for(size_t s = 0; s < supernodes; s++) {
    const unsigned int f = first_[s], l = first_[s + 1];
    for(unsigned int j = f; j < l; j++) {
      rows_.push_back(j);
    }
    const std::vector<unsigned int>& below = structure[l - 1];
    rows_.insert(rows_.end(), below.begin(), below.end());
    row_start_[s + 1] = rows_.size();
    const size_t r = row_start_[s + 1] - row_start_[s], w = l - f;
    block_[s + 1] = block_[s] + r * w;
    factor_entries_ += w * (w + 1) / 2 + (r - w) * w;
  }
  block_total_ = block_[supernodes];
  values_.assign(lu_ ? 2 * block_total_ : block_total_, 0.0);

  /* where each value goes: A(j, i), j <= i, of a supernode's column j to
  its block of L (Cholesky: L(i, j) of the symmetric value), or, for an
  LU, to the upper triangle of its diagonal block or its block of U^T, and
  the value A(i, j) to L(i, j) */
  destination_.assign(a.columns().size(), -1);
  local_.assign(n, 0);
  for(size_t s = 0; s < supernodes; s++) {
    const unsigned int f = first_[s], l = first_[s + 1];
    const size_t r = row_start_[s + 1] - row_start_[s];
    for(size_t t = 0; t < r; t++) {
      local_[rows_[row_start_[s] + t]] = unsigned(t);
    }
    for(unsigned int j = f; j < l; j++) {
      const unsigned int c = order_[j];
      for(size_t e = a.row_start()[c]; e < a.row_start()[size_t(c) + 1];
          e++) {
        const unsigned int c2 = a.columns()[e];
        const unsigned int i = position_[c2];
        if(i < j) {
          continue;
        }
        const size_t lower = block_[s] + local_[i] + size_t(j - f) * r;
        if(!lu_) {
          destination_[e] = long(lower);
          continue;
        }
        if(i < l) {
          destination_[e] = long(block_[s] + (j - f) + size_t(i - f) * r);
        } else {
          destination_[e] = long(block_total_ + lower);
        }
        const long mirror = a.Find(c2, c);
        if(mirror >= 0) {
          destination_[mirror] = long(lower);
        }
      }
    }
  }
  head_.assign(supernodes, -1);
  next_.assign(supernodes, -1);
  reached_.assign(supernodes, 0);
  return true;
}

bool shift::core::Supernodal::FactorValues(const SparseSymmetric& a) {
  factored_ = false;
  if(a.size() != n_ || a.row_start() != pattern_start_ ||
     a.columns() != pattern_columns_ || first_.empty()) {
    if(!Analyze(a)) {
      return false;
    }
  }
  const size_t supernodes = first_.size() - 1;
  std::fill(values_.begin(), values_.end(), 0.0);
  const std::vector<double>& values = a.values();
  for(size_t e = 0; e < values.size(); e++) {
    if(destination_[e] >= 0) {
      values_[destination_[e]] += values[e];
    }
  }
  std::fill(head_.begin(), head_.end(), -1);
  double* v = values_.data();

  for(size_t s = 0; s < supernodes; s++) {
    const unsigned int f = first_[s], l = first_[s + 1];
    const int w = int(l - f);
    const size_t r = row_start_[s + 1] - row_start_[s];
    const unsigned int* rows = &rows_[row_start_[s]];
    double* lower = v + block_[s];
    double* upper = lu_ ? v + block_total_ + block_[s] : nullptr;
    for(size_t t = 0; t < r; t++) {
      local_[rows[t]] = unsigned(t);
    }

    /* the updates of the supernodes d whose rows reach this one's columns:
    L_s -= L_d U_d over d's rows here (U_d = L_d^T for Cholesky), and for
    an LU, U^T_s -= U^T_d L_d^T over the rows below */
    for(long d = head_[s]; d != -1;) {
      const long following = next_[d];
      const size_t r_d = row_start_[d + 1] - row_start_[d];
      const unsigned int* rows_d = &rows_[row_start_[d]];
      const int w_d = int(first_[d + 1] - first_[d]);
      const size_t p = reached_[d];
      size_t q = p;
      while(q < r_d && rows_d[q] < l) {
        q++;
      }
      const int m = int(r_d - p), k = int(q - p);
      const double* lower_d = v + block_[d];
      const double* upper_d = lu_ ? v + block_total_ + block_[d] : lower_d;
      update_.resize(size_t(m) * k);
      cblas_dgemm(CblasColMajor, CblasNoTrans, CblasTrans, m, k, w_d, 1.0,
                  lower_d + p, int(r_d), upper_d + p, int(r_d), 0.0,
                  update_.data(), m);
      for(int jj = 0; jj < k; jj++) {
        double* column = lower + size_t(rows_d[p + jj] - f) * r;
        const double* from = &update_[size_t(jj) * m];
        for(int ii = lu_ ? 0 : jj; ii < m; ii++) {
          column[local_[rows_d[p + ii]]] -= from[ii];
        }
      }
      if(lu_ && m > k) {
        const int below = m - k;
        update_.resize(size_t(below) * k);
        cblas_dgemm(CblasColMajor, CblasNoTrans, CblasTrans, below, k, w_d,
                    1.0, upper_d + q, int(r_d), lower_d + p, int(r_d), 0.0,
                    update_.data(), below);
        for(int jj = 0; jj < k; jj++) {
          double* column = upper + size_t(rows_d[p + jj] - f) * r;
          const double* from = &update_[size_t(jj) * below];
          for(int ii = 0; ii < below; ii++) {
            column[local_[rows_d[q + ii]]] -= from[ii];
          }
        }
      }
      reached_[d] = unsigned(q);
      if(q < r_d) {
        const unsigned int target = supernode_of_[rows_d[q]];
        next_[d] = head_[target];
        head_[target] = d;
      }
      d = following;
    }

    /* the diagonal block, then the rows below it */
    const int below = int(r) - w;
    if(!lu_) {
      if(LAPACKE_dpotrf(LAPACK_COL_MAJOR, 'L', w, lower, int(r)) != 0) {
        return false;
      }
      if(below > 0) {
        cblas_dtrsm(CblasColMajor, CblasRight, CblasLower, CblasTrans,
                    CblasNonUnit, below, w, 1.0, lower, int(r), lower + w,
                    int(r));
      }
    } else {
      for(int kk = 0; kk < w; kk++) {
        const double pivot = lower[kk + size_t(kk) * r];
        if(pivot == 0.0 || !std::isfinite(pivot)) {
          return false;
        }
        double* column = lower + size_t(kk) * r;
        for(int i = kk + 1; i < w; i++) {
          column[i] /= pivot;
        }
        for(int j = kk + 1; j < w; j++) {
          double* target = lower + size_t(j) * r;
          const double u = target[kk];
          if(u != 0.0) {
            for(int i = kk + 1; i < w; i++) {
              target[i] -= column[i] * u;
            }
          }
        }
      }
      if(below > 0) {
        cblas_dtrsm(CblasColMajor, CblasRight, CblasUpper, CblasNoTrans,
                    CblasNonUnit, below, w, 1.0, lower, int(r), lower + w,
                    int(r));
        cblas_dtrsm(CblasColMajor, CblasRight, CblasLower, CblasTrans,
                    CblasUnit, below, w, 1.0, lower, int(r), upper + w,
                    int(r));
      }
    }
    if(below > 0) {
      reached_[s] = unsigned(w);
      const unsigned int target = supernode_of_[rows[w]];
      next_[s] = head_[target];
      head_[target] = long(s);
    }
  }
  factored_ = true;
  return true;
}

void shift::core::Supernodal::Solve(double* x, unsigned int count) const {
  if(!factored_ || n_ == 0 || count == 0) {
    return;
  }
  const size_t n = n_;
  const int columns = int(count);
  work_.resize(n * count);
  double* y = work_.data();
  for(size_t i = 0; i < n; i++) {
    const double* row = x + size_t(order_[i]) * count;
    for(unsigned int c = 0; c < count; c++) {
      y[c * n + i] = row[c];
    }
  }
  const size_t supernodes = first_.size() - 1;
  const double* v = values_.data();

  /* L Y = B */
  for(size_t s = 0; s < supernodes; s++) {
    const unsigned int f = first_[s];
    const int w = int(first_[s + 1] - f);
    const size_t r = row_start_[s + 1] - row_start_[s];
    const int below = int(r) - w;
    const double* lower = v + block_[s];
    cblas_dtrsm(CblasColMajor, CblasLeft, CblasLower, CblasNoTrans,
                lu_ ? CblasUnit : CblasNonUnit, w, columns, 1.0, lower,
                int(r), y + f, int(n));
    if(below > 0) {
      gathered_.resize(size_t(below) * count);
      cblas_dgemm(CblasColMajor, CblasNoTrans, CblasNoTrans, below, columns,
                  w, 1.0, lower + w, int(r), y + f, int(n), 0.0,
                  gathered_.data(), below);
      const unsigned int* rows = &rows_[row_start_[s] + w];
      for(unsigned int c = 0; c < count; c++) {
        double* target = y + c * n;
        const double* from = &gathered_[size_t(c) * below];
        for(int ii = 0; ii < below; ii++) {
          target[rows[ii]] -= from[ii];
        }
      }
    }
  }
  /* U X = Y (U = L^T for Cholesky) */
  for(size_t s = supernodes; s-- > 0;) {
    const unsigned int f = first_[s];
    const int w = int(first_[s + 1] - f);
    const size_t r = row_start_[s + 1] - row_start_[s];
    const int below = int(r) - w;
    const double* lower = v + block_[s];
    if(below > 0) {
      const double* transposed = lu_ ? v + block_total_ + block_[s] : lower;
      gathered_.resize(size_t(below) * count);
      const unsigned int* rows = &rows_[row_start_[s] + w];
      for(unsigned int c = 0; c < count; c++) {
        const double* from = y + c * n;
        double* target = &gathered_[size_t(c) * below];
        for(int ii = 0; ii < below; ii++) {
          target[ii] = from[rows[ii]];
        }
      }
      cblas_dgemm(CblasColMajor, CblasTrans, CblasNoTrans, w, columns, below,
                  -1.0, transposed + w, int(r), gathered_.data(), below, 1.0,
                  y + f, int(n));
    }
    if(lu_) {
      cblas_dtrsm(CblasColMajor, CblasLeft, CblasUpper, CblasNoTrans,
                  CblasNonUnit, w, columns, 1.0, lower, int(r), y + f, int(n));
    } else {
      cblas_dtrsm(CblasColMajor, CblasLeft, CblasLower, CblasTrans,
                  CblasNonUnit, w, columns, 1.0, lower, int(r), y + f, int(n));
    }
  }
  for(size_t i = 0; i < n; i++) {
    double* row = x + size_t(order_[i]) * count;
    for(unsigned int c = 0; c < count; c++) {
      row[c] = y[c * n + i];
    }
  }
}

} // namespace core
} // namespace shift
