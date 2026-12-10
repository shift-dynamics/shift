#ifndef SHIFT_SUPERNODAL_H_
#define SHIFT_SUPERNODAL_H_

#include <cstddef>
#include <vector>

#include "shift/core/sparse_symmetric.h"

namespace shift {
namespace core {

/*!
@brief A supernodal factorization of a SparseSymmetric: the Cholesky factor
\f$L L^T\f$ of a symmetric positive definite matrix (SupernodalCholesky), or
the factors \f$L U\f$, without pivoting, of a matrix of symmetric pattern
whose values need not be symmetric (SupernodalLU)

The coordinates are ordered by approximate minimum degree (AMD, of
SuiteSparse), which keeps the fill of the factors far below that of a band
or an envelope for the meshes of shells, then put in a postorder of the
elimination tree. Consecutive columns of the factor with the same pattern
below the diagonal block form a supernode, stored as a dense block: its
columns, and the rows of the factor that the pattern gives them. The factor
is formed supernode by supernode (left-looking): the updates of the
supernodes below it, products of dense blocks (BLAS dgemm), then the
diagonal block (LAPACK dpotrf, or an LU without pivoting) and the rows
below it (dtrsm).

The analysis is kept while the pattern stays the same, so that factoring
the values of a matrix again costs only the numeric part. Without pivoting
the LU is for matrices whose pivots stay away from zero, such as the
iteration matrix \f$M + c\,C + k\,K\f$ of an implicit integrator for short
steps, whose pivots are those of the mass matrix.
*/
class Supernodal {
public:
  /*! \brief \f$\underline{x} \leftarrow A^{-1}\underline{x}\f$, in the
   * coordinates' own order */
  void Solve(double* x) const {
    Solve(x, 1);
  }
  /*! \brief \f$X \leftarrow A^{-1}X\f$ for the \p count columns of \p x
   * (n x count, row-major: entry (i, c) at x[i * count + c]) */
  void Solve(double* x, unsigned int count) const;
  bool empty() const {
    return !factored_;
  }
  unsigned int size() const {
    return n_;
  }
  /*! \brief the number of entries of L (with the diagonal) */
  size_t factor_size() const {
    return factor_entries_;
  }
  size_t supernode_count() const {
    return first_.size() - (first_.empty() ? 0 : 1);
  }

protected:
  explicit Supernodal(bool lu) : lu_(lu) {}
  /*! \brief analyze \p a if its pattern is new, then factor its values;
   * false at a pivot that is not positive (Cholesky) or is zero or not
   * finite (LU) */
  bool FactorValues(const SparseSymmetric& a);

private:
  bool Analyze(const SparseSymmetric& a);

  const bool lu_;
  bool factored_ = false;
  unsigned int n_ = 0;
  /* the pattern analyzed */
  std::vector<size_t> pattern_start_;
  std::vector<unsigned int> pattern_columns_;
  /* the order: position k holds coordinate order_[k]; position_[i] is
  where coordinate i is */
  std::vector<unsigned int> order_, position_;
  /* supernode s: columns first_[s] to first_[s + 1] - 1, its rows
  rows_[row_start_[s]] onward (the columns first, then the rows below,
  ascending), its block of L (and of U^T, for an LU) at block_[s], rows
  by columns, column by column */
  std::vector<unsigned int> first_;
  std::vector<size_t> row_start_;
  std::vector<unsigned int> rows_;
  std::vector<size_t> block_;
  std::vector<unsigned int> supernode_of_; /*!< of each column */
  /*! where each value of the pattern goes in values_ (or -1 for the upper
   * triangle of a Cholesky factor) */
  std::vector<long> destination_;
  /*! the blocks of L, then, for an LU, those of U^T in the same layout,
   * block_total_ further on */
  std::vector<double> values_;
  size_t block_total_ = 0;
  size_t factor_entries_ = 0;
  /* work: the updates, the rows of a supernode by their place in it, and
  the lists of the supernodes that update each supernode next (head_,
  next_) with the row each has reached (reached_) */
  std::vector<double> update_;
  std::vector<unsigned int> local_;
  std::vector<long> head_, next_;
  std::vector<unsigned int> reached_;
  mutable std::vector<double> work_, gathered_;
};

/*! \brief see Supernodal */
class SupernodalCholesky : public Supernodal {
public:
  SupernodalCholesky() : Supernodal(false) {}
  /*! \brief order (once for a pattern) and factor \p a; false if it is not
   * positive definite */
  bool Factor(const SparseSymmetric& a) {
    return FactorValues(a);
  }
};

/*! \brief see Supernodal */
class SupernodalLU : public Supernodal {
public:
  SupernodalLU() : Supernodal(true) {}
  /*! \brief order (once for a pattern) and factor \p a, entry (i, j) and
   * entry (j, i) apart; false at a pivot that is zero or not finite */
  bool Factor(const SparseSymmetric& a) {
    return FactorValues(a);
  }
};

} // namespace core
} // namespace shift

#endif
