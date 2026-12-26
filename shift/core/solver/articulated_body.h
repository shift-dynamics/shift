#ifndef SHIFT_SOLVER_ARTICULATED_BODY_H_
#define SHIFT_SOLVER_ARTICULATED_BODY_H_

#include <string>
#include <vector>

#include "ksl/coscrew.h"
#include "ksl/inertia.h"
#include "ksl/screw.h"

#include "shift/core/solver/base.h"
#include "shift/core/sparse_symmetric.h"
#include "shift/core/topology.h"

namespace shift {
namespace core {
namespace solver {

/*!
@brief Base class of the articulated-body solvers for kinematic trees (solver::ABA,
solver::DCA)

A tree has no closed loops, so its equations of motion need no constraint
Jacobian: they follow from the spatial equations of motion of each body and the
joints that connect them. All quantities are expressed in the coordinates of the
fixed frame \f$f\f$ and referred to its origin, as in the DHVA arrays.

For compressed body \f$j\f$ with parent \f$i\f$, the influence coefficient
matrix \f$H_j\f$ (\f$6 \times n_j\f$, the columns
\f$\underline{\mathbf{h}}\f$ of its joint) maps the joint velocities to the
relative velocity across the joint. The acceleration of the body is the
quadratic acceleration \f$\underline{\mathbf{a}}^q_j\f$ (computed with the
velocities, \f$\underline{\ddot{q}} = \underline{0}\f$, and including the
acceleration \f$-\underline{g}\f$ of the fixed frame that accounts for gravity)
plus the part produced by the joint accelerations,
\f[
\underline{\dot{\mathbf{v}}}_j = \underline{\mathbf{a}}^q_j +
\underline{\mathbf{a}}_j, \qquad
\underline{\mathbf{a}}_j = \underline{\mathbf{a}}_i + H_j\underline{\ddot{q}}_j,
\qquad \underline{\mathbf{a}}_f = \underline{\mathbf{0}}
\f]
The spatial equations of motion of the body then read
\f[
M_j\underline{\mathbf{a}}_j - \underline{\mathbf{z}}^*_j =
\underline{\mathbf{k}}^*_j - \sum_{c \in \mathcal{C}(j)}\underline{\mathbf{k}}^*_c,
\qquad H_j^T\underline{\mathbf{k}}^*_j = \underline{f}_j
\f]
where \f$\underline{\mathbf{k}}^*_j\f$ is the wrench that joint \f$j\f$ applies
to body \f$j\f$, \f$\mathcal{C}(j)\f$ are the child bodies of \f$j\f$,
\f$\underline{f}_j\f$ the working forces of joint \f$j\f$, and the bias wrench
\f[
\underline{\mathbf{z}}^*_j = \underline{\mathbf{g}}^*_j -
M_j\underline{\mathbf{a}}^q_j - [ad]^*_j M_j\underline{\mathbf{v}}_j
\f]
collects the applied wrench \f$\underline{\mathbf{g}}^*_j\f$, the inertia
wrench of the quadratic acceleration and the gyroscopic wrench, with
\f$[ad]^*_j\f$ formed from \f$\underline{\mathbf{v}}_j\f$.

*Implicit integration.* The solvers do not form the generalized mass matrix
\f$M\f$. Their residual (Residual) is that of the accelerations,
\f[
\underline{\rho} = \underline{\ddot{q}} -
\underline{\ddot{q}}_s(\underline{q}, \underline{\dot{q}}) =
M^{-1}\left(M\underline{\ddot{q}} - \underline{f}\right)
\f]
with \f$\underline{\ddot{q}}_s\f$ the accelerations the solver finds, and
their iteration matrix the derivative of \f$\underline{\rho}\f$ with respect
to the accelerations, \f$S = I + M^{-1}(c\, C + k\, K)\f$: the equations of
motion multiplied by \f$M^{-1}\f$, with the same solution. The columns of
\f$M^{-1}\f$ follow from the solver itself, which is linear in the working
forces of the joints: the change of the accelerations when the working force
of one generalized velocity is increased (InverseMass). The matrix is dense,
of the size of the generalized velocities of the trees, and factored by LU
decomposition. The columns found by differences of the residual are already
those of \f$S\f$.

*Implicit integration of flexible bodies.* \f$M^{-1}\f$ is dense even where
\f$M\f$ is sparse, as in the elastic coordinates of a flexible body, so for
a body of thousands of coordinates \f$S\f$ cannot be formed. When a
flexible body has nothing with mass and no body at its nodes (topology::
NodeSlot), the rows and columns of its elastic coordinates \f$e\f$ in
\f$M\f$ are \f$M_{ee}\f$ and its couplings with the frame, and the
solvers factor instead the same system multiplied by \f$M\f$,
\f[
N = M S = M + c\, C + k\, K, \qquad N\,\Delta\underline{\ddot{q}} =
M\underline{\rho}
\f]
partitioned into the elastic coordinates of such bodies, each block
\f$N_{ee} = M_{ee} + c\, C_{ee} + k\, K_{ee}\f$ sparse and factored in
its envelope (EnvelopeLU), and the other generalized velocities \f$r\f$,
a few for a tire on its wheel, whose Schur complement
\f$N_{rr} - \sum N_{re} N_{ee}^{-1} N_{er}\f$ is dense. The products with
\f$M\f$ (its columns over \f$r\f$, and \f$M\underline{\rho}\f$) follow
from the equations of motion of the bodies with the velocities zero
(MassProduct), at the state the matrix was formed at. Columns found by
differences are \f$M\f$ times those of \f$S\f$; when one is a column of
such a body's elastic coordinates, or a tangent couples two of them outside
the pattern of its block, \f$S\f$ is formed as above.
*/
class ArticulatedBody : public Base {

public:
  ArticulatedBody(std::string name)
    : Base(name) {}
  virtual ~ArticulatedBody() override {}

  virtual void Initialize() override;

  /*! \brief the factors of the iteration matrix of the implicit
   * integrators, which a step may use again: the dense factors, and the
   * Schur complement and mass state of the sparse blocks of rigid trees */
  virtual void Checkpoint(checkpoint::Archive& archive) override;

  virtual bool Solve(const double t, const std::vector<double>& y,
                     std::vector<double>& dy) override;

  virtual double
  GravitationalPotentialEnergy(shift::core::topology::DHVA& dhva) override;
  virtual double KineticEnergy(shift::core::topology::DHVA& dhva) override;

  /*! \brief restrict the solver to the trees of Context::get_trees() with
   * these indices, as solver::Auto does for the trees without closed loops;
   * by default it solves every tree. Call before Initialize(). */
  void set_trees(const std::vector<int>& trees) {
    tree_indices_ = trees;
    all_trees_ = false;
  }

  /*! \brief evaluate the bias wrenches and solve the joint accelerations of
   * the solver's trees, for the current DHVA and forces, writing them to
   * Context::get_ddq(); return true on failure */
  bool SolveAccelerations();

  /*! \name Implicit integration (see the class documentation) */
  ///@{
  virtual bool supports_implicit() const override {
    return true;
  }

  /*! \brief the residual of the accelerations of the trees at t and y for
   * ddq, \f$\underline{\ddot{q}} - \underline{\ddot{q}}_s\f$ in the rows of
   * the generalized velocities (there are no multipliers); the modules are
   * serviced at y, which sets the rates of the internal states in dy */
  virtual bool Residual(const double t, const std::vector<double>& y,
                        const std::vector<double>& ddq,
                        const std::vector<double>& la, std::vector<double>& r,
                        std::vector<double>& dy) override;

  /*! \brief form and factor \f$S = I + M^{-1}(c\, C + k\, K)\f$ at the
   * state of the last Residual, the columns of the velocities in
   * \p differenced from \p k_columns and \p c_columns, differences of the
   * residual of the accelerations */
  virtual bool FactorIterationMatrix(const Tangents& tangents, double c,
                                     double k,
                                     const std::vector<int>& differenced,
                                     const std::vector<double>& k_columns,
                                     const std::vector<double>& c_columns)
    override;

  virtual bool SolveIterationMatrix(std::vector<double>& rhs) override;

  /*! \brief the generalized velocities of the solver's trees, those of the
   * joints and the elastic coordinates of their bodies, in increasing order */
  const std::vector<int>& get_tree_dq() const {
    return tree_dq_;
  }

  /*! \brief the residual of the accelerations of the trees after
   * SolveAccelerations, \p ddq less the accelerations it found, into the
   * rows get_tree_dq() of \p r */
  void TreeResidual(const std::vector<double>& ddq,
                    std::vector<double>& r) const;

  /*! \brief \f$M^{-1}\f$ of the trees at the state of the last
   * SolveAccelerations, row major over get_tree_dq(), from the change of the
   * accelerations the solver finds for a change of the working force of
   * each generalized velocity; the accelerations of the context and the
   * working forces are left as they were. Returns true on failure. */
  bool InverseMass(std::vector<double>& inverse_mass);

  /*! \brief \f$\underline{y} = M\underline{x}\f$ over the generalized
   * velocities of the trees, at the state of the last SolveAccelerations
   * (see the class documentation) */
  void MassProduct(const std::vector<double>& x, std::vector<double>& y);

  /*! \brief factor the iteration matrix of the flexible bodies with
   * nothing at their nodes by their sparse blocks (the default), or always
   * as the dense \f$S\f$; for tests */
  void set_sparse_iteration(bool sparse) {
    sparse_iteration_ = sparse;
  }
  /*! \brief whether the last FactorIterationMatrix used the sparse blocks */
  bool get_sparse_iteration_used() const {
    return sparse_iteration_used_;
  }
  ///@}

protected:
  /*! \brief check that the solver can solve every tree of the model; throw
   * shift::core::Exception otherwise */
  virtual void CheckTrees() = 0;

  /*! \brief allocate the arrays of the solver, called once the trees pass
   * CheckTrees() */
  virtual void Setup() = 0;

  /*! \brief solve for the joint accelerations, given the inertias, bias
   * wrenches and influence coefficients of the current state, and write them
   * to Context::get_ddq(); return true on failure */
  virtual bool SolveTrees() = 0;

  /*! \brief evaluate \f$M_j\f$, \f$\underline{\mathbf{p}}^*_j\f$ and
   * \f$\underline{\mathbf{z}}^*_j\f$ for each compressed body */
  void SetupBodyWrenches();

  /*! \brief \f$M_j\f$, \f$\underline{\mathbf{p}}^*_j\f$ and
   * \f$\underline{\mathbf{z}}^*_j\f$ of compressed body j */
  void SetupBodyWrench(int j);

  /*! \brief copy the influence coefficients of compressed joint j into the
   * columns of H (column-major, 6 x n_j) and return n_j. The angular part of
   * a translational degree of freedom is zero. */
  int JointColumns(int j, double H[36]) const;

  /*! \brief the name of the root joint of a tree, for messages */
  std::string RootName(const shift::core::topology::Tree& tree) const;

  /*! \brief the dense 6 x 6 matrix (row-major) of a spatial inertia, acting
   * on a screw \f$\{\underline{v};\ \underline{\omega}\}\f$ to give a coscrew
   * \f$\{\underline{f};\ \underline{\tau}\}\f$ */
  static void InertiaMatrix(const ksl_inertia_t& inertia, double M[36]);

  /*! \brief in-place Cholesky factorization \f$A = LL^T\f$ of the symmetric
   * positive definite n x n matrix A (row-major, leading dimension n); L
   * overwrites the lower triangle. Return false if A is not positive
   * definite relative to the largest diagonal term. */
  static bool CholeskyFactor(int n, double* A);

  /*! \brief solve \f$LL^T\underline{x} = \underline{b}\f$ in place, with L
   * from CholeskyFactor */
  static void CholeskySolve(int n, const double* L, double* x);

  /*! \brief the inverse of a symmetric positive definite 6 x 6 matrix;
   * return false if it is not positive definite */
  static bool InvertSymmetric6(const double A[36], double inverse[36]);

  unsigned int q_count_ = 0;
  unsigned int dq_count_ = 0;
  unsigned int body_count_ = 0; /*!< compressed body count */

  std::vector<ksl_inertia_t> inertia_; /*!< \f$M_j\f$, in fixed coordinates */
  std::vector<ksl_coscrew_t> p_;       /*!< spatial momentum */
  std::vector<ksl_coscrew_t> z_;       /*!< bias wrenches */

  /*! the trees this solver solves; the other entries of inertia_, p_ and
   * z_ stay zero */
  std::vector<shift::core::topology::Tree> trees_;

  /*! the bodies of trees_, tree after tree, each in level-increasing order */
  std::vector<int> bodies_;

  /* see get_tree_dq and FactorIterationMatrix */
  std::vector<int> tree_dq_;
  std::vector<double> iteration_lu_;
  std::vector<int> iteration_pivots_;
  bool has_iteration_matrix_ = false;

private:
  std::vector<int> tree_indices_;
  bool all_trees_ = true;

  /*! \name The iteration matrix by sparse blocks (see the class
   * documentation) */
  ///@{
  /*! what \f$M\f$ is formed from, recorded when the matrix is */
  struct MassState {
    std::vector<ksl_inertia_t> inertia;   /*!< \f$M_j\f$, by compressed body */
    std::vector<ksl_screw_t> h;           /*!< the joints' columns, by dq */
    std::vector<ksl_screw_t> he;          /*!< DHVA::he */
    std::vector<ksl_coscrew_t> mass_be;   /*!< columns of \f$M_{be}\f$, by dq */
    /*! \f$M_{ee}\f$ by compressed body: the body's own when constant, else
     * a copy in mass_ee_copy */
    std::vector<const shift::core::SparseSymmetric*> mass_ee;
    std::vector<shift::core::SparseSymmetric> mass_ee_copy;
  };
  /*! the elastic coordinates of a flexible body, factored by its block */
  struct ElasticBlock {
    int dq = 0;       /*!< its first elastic velocity */
    int n = 0;        /*!< \f$n_e\f$ */
    int body = -1;    /*!< compressed body */
    shift::core::SparseSymmetric iteration; /*!< \f$N_{ee}\f$ */
    shift::core::EnvelopeLU factor;
    std::vector<double> er; /*!< \f$N_{er}\f$, n x n_r, row major */
    std::vector<double> re; /*!< \f$N_{re}\f$, n_r x n, row major */
  };

  /*! \brief the arrays of the tree's bodies MassProduct reads, and the
   * flexible bodies factored by their blocks; called by Initialize */
  void SetupSparseIteration();
  void RecordMassState(MassState* state) const;
  void MassProduct(const MassState& state, const double* x, double* y) const;
  /*! \brief form and factor \f$N\f$; returns true on failure, and sets
   * \p fallback when \f$S\f$ is to be formed instead */
  bool FactorSparseIteration(const Tangents& tangents, double c, double k,
                             const std::vector<int>& differenced,
                             const std::vector<double>& k_columns,
                             const std::vector<double>& c_columns,
                             bool* fallback);
  bool SolveSparseIteration(std::vector<double>& rhs);

  bool sparse_iteration_ = true;
  bool sparse_iteration_used_ = false;
  /* by compressed body */
  std::vector<int> mass_elastic_count_; /*!< \f$n_e\f$, 0 if rigid */
  std::vector<int> mass_elastic_dq_;    /*!< its first elastic velocity */
  std::vector<int> mass_slot_he_;       /*!< a node slot's DHVA::he, else -1 */
  std::vector<char> mass_constant_ee_;  /*!< \f$M_{ee}\f$ constant */
  std::vector<ElasticBlock> blocks_;
  std::vector<int> block_of_dq_; /*!< the block of a velocity, else -1 */
  std::vector<int> r_dq_;        /*!< the other velocities of the trees */
  std::vector<int> r_position_;  /*!< a velocity's place in r_dq_, else -1 */
  MassState mass_state_;
  std::vector<double> schur_lu_; /*!< the Schur complement, n_r x n_r */
  std::vector<int> schur_pivots_;
  mutable std::vector<ksl_screw_t> mass_a_;
  mutable std::vector<ksl_coscrew_t> mass_w_;
  mutable std::vector<double> mass_x_, mass_y_;
  ///@}
};

} // namespace solver
} // namespace core
} // namespace shift

#endif
