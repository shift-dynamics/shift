#ifndef SHIFT_SPARSE_SYMMETRIC_H_
#define SHIFT_SPARSE_SYMMETRIC_H_

#include <cstddef>
#include <vector>

namespace shift {
namespace core {

/*!
@brief A symmetric \f$n \times n\f$ matrix stored by its pattern: the entries
that may be other than zero, both triangles, by row (compressed sparse rows,
the columns of each row ascending, the diagonal always present)

The pattern is fixed when the matrix is set up (SetPattern, SetDense); the
values change through Add and values(). Flexible bodies keep their elastic
mass, stiffness and damping matrices in this form, so that a body with
thousands of elastic coordinates (body::Ancf) stores only the pairs of
coordinates that share an element.
*/
class SparseSymmetric {
public:
  /*! \brief the pattern of n coordinates in which each \p cliques entry
   * couples every pair of its coordinates (an element, a point); the values
   * zero */
  void SetPattern(unsigned int n,
                  const std::vector<std::vector<unsigned int>>& cliques);
  /*! \brief every pair coupled, the values of \p dense (n^2, row-major,
   * symmetric) */
  void SetDense(unsigned int n, const std::vector<double>& dense);
  /*! \brief the union of the patterns of \p matrices, all of one size
   * (nullptr entries skipped); the values zero */
  void SetUnion(const std::vector<const SparseSymmetric*>& matrices);

  unsigned int size() const {
    return n_;
  }
  bool empty() const {
    return n_ == 0;
  }
  /*! \brief the entries of row i are row_start()[i] to row_start()[i + 1] */
  const std::vector<size_t>& row_start() const {
    return row_start_;
  }
  const std::vector<unsigned int>& columns() const {
    return columns_;
  }
  const std::vector<double>& values() const {
    return values_;
  }
  std::vector<double>& values() {
    return values_;
  }

  /*! \brief the index of entry (i, j) in values(), or -1 if it is not in the
   * pattern */
  long Find(unsigned int i, unsigned int j) const;
  /*! \brief entry (i, j), zero outside the pattern */
  double Value(unsigned int i, unsigned int j) const;
  /*! \brief add \p value to entry (i, j) alone (the caller adds (j, i));
   * throws if it is not in the pattern */
  void Add(unsigned int i, unsigned int j, double value);
  /*! \brief every value times \p scale */
  void Scale(double scale);
  /*! \brief the values zero, the pattern kept */
  void SetZero();

  /*! \brief \f$\underline{y} = A\underline{x}\f$ */
  void Multiply(const double* x, double* y) const;
  /*! \brief \f$\underline{y} \mathrel{-}= A\underline{x}\f$ */
  void SubtractProduct(const double* x, double* y) const;
  /*! \brief \f$\underline{x}^T A\underline{y}\f$ */
  double Product(const double* x, const double* y) const;

  /*! \brief the matrix, n^2, row-major */
  std::vector<double> Dense() const;
  /*! \brief write the matrix into \p dense, n^2, row-major */
  void CopyTo(double* dense) const;

private:
  unsigned int n_ = 0;
  std::vector<size_t> row_start_;
  std::vector<unsigned int> columns_;
  std::vector<double> values_;
};

/*!
@brief The Cholesky factor \f$L L^T\f$ of a symmetric positive definite
SparseSymmetric, in envelope (variable band) storage

The coordinates are first put in reverse Cuthill-McKee order, which keeps
the entries of each row of the factor close to the diagonal: row i of the
reordered matrix is stored from its first entry \f$f_i\f$ to the diagonal,
and the factor keeps that envelope, with no fill outside it. For the elastic
coordinates of a shell of \f$n_x \times n_y\f$ elements the envelope is about
\f$6\min(n_x, n_y)\f$ wide, so the factor costs \f$O(n b^2)\f$ and a solve
\f$O(n b)\f$ for n coordinates and bandwidth b.
*/
class EnvelopeCholesky {
public:
  /*! \brief order and factor \p a; false if it is not positive definite */
  bool Factor(const SparseSymmetric& a);
  /*! \brief \f$\underline{x} \leftarrow A^{-1}\underline{x}\f$, in the
   * coordinates' own order */
  void Solve(double* x) const;
  /*! \brief \f$X \leftarrow A^{-1}X\f$ for the \p count columns of \p x
   * (n x count, row-major: entry (i, c) at x[i * count + c]), in one pass
   * over the factor */
  void Solve(double* x, unsigned int count) const;
  bool empty() const {
    return n_ == 0;
  }
  void clear();
  /*! \brief the number of values stored */
  size_t envelope_size() const {
    return values_.size();
  }

  /*! \brief the reverse Cuthill-McKee order of the pattern of \p a: entry
   * i is the coordinate placed i-th */
  static std::vector<unsigned int> ReverseCuthillMcKee(const SparseSymmetric& a);

private:
  unsigned int n_ = 0;
  std::vector<unsigned int> order_;    /*!< reordered i -> coordinate */
  std::vector<unsigned int> first_;    /*!< f_i */
  std::vector<size_t> row_offset_;     /*!< where row i starts, at f_i */
  std::vector<double> values_;
  mutable std::vector<double> work_;
  mutable std::vector<double> block_; /*!< of the solves of several columns */
};

/*!
@brief The factors \f$L U\f$ (L with a unit diagonal) of a SparseSymmetric
pattern whose values need not be symmetric (an entry and its transpose
stored apart), in envelope storage, without pivoting

As EnvelopeCholesky, in reverse Cuthill-McKee order: row i of L from its
first entry \f$f_i\f$ to the diagonal and, the pattern being symmetric,
column i of U over the same rows, with no fill outside the envelope. For a
matrix that is not symmetric or not positive definite, such as the iteration
matrix of an implicit integrator, \f$M + c\,C + k\,K\f$ with the tangents
of follower loads and friction, whose pivots, those of the mass matrix for
short steps, stay away from zero.
*/
class EnvelopeLU {
public:
  /*! \brief order and factor \p a; false at a pivot that is zero or not
   * finite */
  bool Factor(const SparseSymmetric& a);
  /*! \brief \f$\underline{x} \leftarrow A^{-1}\underline{x}\f$, in the
   * coordinates' own order */
  void Solve(double* x) const;
  bool empty() const {
    return n_ == 0;
  }
  /*! \brief the number of values stored, of L and of U */
  size_t envelope_size() const {
    return lower_.size() + upper_.size();
  }

private:
  unsigned int n_ = 0;
  std::vector<unsigned int> order_;   /*!< reordered i -> coordinate */
  std::vector<unsigned int> first_;   /*!< f_i */
  std::vector<size_t> row_offset_;    /*!< where row i (column i) starts */
  std::vector<double> lower_, upper_; /*!< L by rows, U by columns */
  mutable std::vector<double> work_;
};

} // namespace core
} // namespace shift

#endif
