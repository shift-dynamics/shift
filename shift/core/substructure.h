#ifndef SHIFT_SUBSTRUCTURE_H_
#define SHIFT_SUBSTRUCTURE_H_

#include "shift/core/array2d.h"
#include "shift/core/base.h"
#include "shift/core/topology.h"
#include "shift/core/body/base.h"
#include "shift/core/joint/base.h"

#include <assert.h>
#include <string>
#include <vector>

namespace shift {
namespace core {

class Context;

/*!
@brief Shift Assembly datastructure
*/
class Substructure : Base {

public:
  Substructure()
    : Base("") {}
  ~Substructure() {}

  enum MoveType { TARGET, INCREMENT, TARGET_SPHERICAL, INCREMENT_SPHERICAL };

  /*! \brief what tells the run-time check to refactor the Jacobian by
   * Gaussian elimination with complete pivoting (GECP); the refactorization
   * is the same whichever is chosen, and the pivot ratio is checked with
   * each.
   *
   * The mobility numbers \f$m_i\f$ are the diagonal of the orthogonal
   * projector onto the right null space of the substructure's Jacobian; they
   * sum to the substructure's mobility \f$M\f$. */
  enum class Refactor {
    /*! the infinity norm of B exceeds a multiple of its value at the last
     * factorization */
    INFINITY_NORM,
    /*! \f$m_j / M\f$ of an independent velocity \f$j\f$ falls below
     * epsilon_mobility */
    MOBILITY_EPSILON
  };

  struct Constraint {
    struct {
      int d =
        0; /*!< offset into dhva.d for constraint's parent body displacement */
      int v =
        0; /*!< offset into dhva.v for constraint's parent body velocity */
    } parent;
    struct {
      int d =
        0; /*!< offset into dhva.d for constraint's child body displacement */
      int v = 0; /*!< offset into dhva.v for constraint's child body velocity */
    } child;
  };

  unsigned int get_constraint_equation_count() const {
    return constraint_equation_count_;
  }

  unsigned int get_q_count() const {
    return q_count_;
  }

  unsigned int get_dq_count() const {
    return dq_count_;
  }

  unsigned int get_dq_offset() const {
    return dq_offset_;
  }

  unsigned int get_joint_count() const {
    return joint_count_;
  }

  int get_b_offset() const {
    return b_offset_;
  }

  unsigned int get_chord_constraint_count() const {
    return chord_constraint_count_;
  }

  int get_rank() const {
    return rank_;
  }

  unsigned int get_index() const {
    return index_;
  }

  const std::vector<Constraint>& get_constraint_indices() const {
    return constraints_;
  }

  const std::vector<int>& get_pc12() const {
    return pc_12_;
  }

  const std::vector<int>& get_pr12() const {
    return pr_12_;
  }

  const std::vector<int>& get_pc21() const {
    return pc_21_;
  }

  const std::vector<int>& get_pr21() const {
    return pr_21_;
  }

  /*! Obtain pointer to start of substructure block sub jacobian matrix */
  const double* get_jacobian_matrix() const {
    return J_;
  }

  const double* get_e() const {
    return e_;
  }

  const double* get_constraints() const {
    return e_;
  }

  void set_context(shift::core::Context*);

  void set_chord_constraint_count(unsigned int count) {
    chord_constraint_count_ = count;
    constraint_equation_count_ = 6 * count;
    pr_12_.clear();
    pr_21_.clear();
    pr_12_.resize(constraint_equation_count_);
    pr_21_.resize(constraint_equation_count_);
  }

  void set_q_count(unsigned int count) {
    q_count_ = count;
  }

  /*! the Jacobian has dq_count columns, so the column permutations are
  sized by the number of velocity variables, not displacement variables */
  void set_dq_count(unsigned int count) {
    dq_count_ = count;
    pc_12_.clear();
    pc_21_.clear();
    pc_12_.resize(count);
    pc_21_.resize(count);
  }

  void set_q_offset(unsigned int offset, double* q) {
    q_offset_ = offset;
    q_ = q + q_offset_;
  }

  void set_dq_offset(unsigned int offset, double* dq, double* delta_q) {
    dq_offset_ = offset;
    dq_ = dq + dq_offset_;
    delta_q_ = delta_q + dq_offset_;
  }

  void set_joint_count(unsigned int count) {
    joint_count_ = count;
  }

  /*! \brief the elastic coordinates of the head's flexible child body that
   * the loops move (Jacobian::HeadElasticCount), the first of the
   * substructure's coordinates */
  void set_head_elastic_count(unsigned int count) {
    head_elastic_count_ = count;
  }
  unsigned int get_head_elastic_count() const {
    return head_elastic_count_;
  }

  void set_joint_offset(unsigned int offset) {
    joint_offset_ = offset;
  }

  void set_e(double* e) {
    e_ = e;
  }

  void set_de(double* de) {
    de_ = de;
  }

  void set_J(double* J) {
    J_ = J;
  }

  void set_Jxx(int* Jxx) {
    Jxx_ = Jxx;
  }

  void set_Jb() {
    Jb_.resize(dq_count_ * constraint_equation_count_);
    std::fill(Jb_.begin(), Jb_.end(), 0);
  }

  void set_index(unsigned int index) {
    index_ = index;
  }
  void set_loop_offset(unsigned int offset) {
    loop_offset_ = offset;
  }

  /*!
  \brief set ij mapping array and initialize to -1
  */
  void set_ij_mapping(int* ij_mapping) {
    assert(ij_mapping);
    ij_mapping_ = ij_mapping;
    for(unsigned int i = 0; i < dq_count_ * constraint_equation_count_; i++) {
      ij_mapping_[i] = -1;
    }
  }

  void set_b_offset(int offset) {
    b_offset_ = offset;
  }

  void set_right_null_space(double* right_null_space) {
    right_null_space_ = right_null_space;
  }

  void set_mobility_numbers(double* mobility_numbers) {
    mobility_numbers_ = mobility_numbers;
  }

  void set_chord_constraint_offset(unsigned int offset) {
    chord_constraint_offset_ = offset;
  }

  void
  set_positive_loop_members_compressed(std::vector<std::vector<int>>* members) {
    positive_loop_members_compressed_ = members;
  }

  void
  set_negative_loop_members_compressed(std::vector<std::vector<int>>* members) {
    negative_loop_members_compressed_ = members;
  }

  /*! \brief the sources of the members' Jacobian columns
   * (Jacobian::get_positive_loop_columns_compressed) */
  void set_loop_columns_compressed(
    const std::vector<std::vector<int>>* positive,
    const std::vector<std::vector<int>>* negative) {
    positive_loop_columns_compressed_ = positive;
    negative_loop_columns_compressed_ = negative;
  }

  /*! \brief the Jacobian column of generalized velocity \p variable from
   * its source \p column: the joint's influence coefficient dhva.h, or for
   * an elastic coordinate (column > -1) the node's dhva.he */
  static const ksl_screw_t& Column(const topology::DHVA& dhva, int variable,
                                   int column) {
    return column < 0 ? dhva.h[variable] : dhva.he[column];
  }

  /*! \brief subtract \p h from column \p column of rows \p row to \p row
   * + 5 of the row-major \p A with \p column_count columns: the negative
   * side of a loop, added to what the positive side wrote, as the elastic
   * coordinates of the body both sides hang from are on both */
  static void SubtractColumn(const ksl_screw_t& h, double* A, int row,
                             int column, int column_count) {
    for(int m = 0; m < 6; m++) {
      A[(row + m) * column_count + column] -= h.at[m];
    }
  }

  void Print() const;

  void ClearConstraintOffsets() {
    constraints_.clear();
  }

  void SetupPO1(const topology::DHVA& dhva);

  void SetupPO2(const topology::DHVA& dhva);

  void SetupBooleanPO2();

  void FactorPO2();

  void EvaluateSparsity(shift::core::Array2d<int>& rb3, std::vector<int>& cb3,
                        std::vector<int>& pv_23);

  void
  AppendConstraintOffset(shift::core::Substructure::Constraint constraint) {
    constraints_.push_back(constraint);
  }

  void NewtonRaphsonSolver();
  void Updateq();
  /*! subtract a small rotation delta_pi from a joint quaternion q and
  renormalize; delta_pi is expressed in the child frame for joints with
  sense >= 0 and in the original parent frame for inverse joints (sense < 0,
  see ksl_hsrxinv), ksl_subtract_dpiFromq expects the child frame */
  static void SubtractRotation(const double* delta_pi, double* q, int sense);
  /*! q and dq indices of the rotation (quaternion) of a spherical or float
  joint; throws for other joint types */
  static void RotationOffsets(shift::core::joint::Base* joint, int& q, int& dq);
  /*! global dq indices of the three rotation coordinates of a spherical or
  float joint */
  static std::vector<int> RotationIndices(shift::core::joint::Base* joint);
  double ComputeDeltaqError();
  /*! \brief predict the dependent coordinates to first order, delta q_d =
  -B delta q_s, for a change delta_specified (local dq indices, zero except at
  the specified coordinates) already applied to q, and apply it to q through
  Updateq; the B matrix of a specified factorization (SetupPO1Specified) must
  be current */
  void FirstOrderUpdate(const std::vector<double>& delta_specified);
  /*! \brief the q index of a specified coordinate given by its global dq
  index; throws for a coordinate without a single q entry (the rotation of a
  spherical or float joint, or the translation of a float joint) */
  int SpecifiedCoordinateQIndex(int dq_index);
  unsigned int RemoveConstraintViolations();
  unsigned int RemoveConstraintViolationsRunTime(double* q, const double* dq);
  unsigned int RemoveConstraintViolationsFast(bool);
  /*! \brief make the rates of the substructure satisfy J dq = 0, after the
  coordinates have been assembled (RemoveConstraintViolations).

  The rates of the coordinates that are given nonzero rates are kept, if
  those coordinates can be independent and their rates are compatible with
  the constraints, and the dependent rates are set to -B dq_i; otherwise the
  rates are replaced by their orthogonal projection Z Z^T dq onto the null
  space of J, the consistent rates nearest to them. Rates that already
  satisfy the constraints are left unchanged. Leaves the Jacobian factored
  with complete pivoting, as RemoveConstraintViolations does.

  \param dq [in,out] the global array of generalized velocities
  \return true if the rates were changed */
  bool MakeVelocitiesConsistent(double* dq);
  /*! \brief the largest entry of J dq for the global rate array dq */
  double VelocityResidual(const double* dq) const;
  void PrintError(double initial_error, double final_error, double* q_copy);
  void IncrementSpecifiedCoordinate(shift::core::topology::DHVA& dhva,
                                    int specified_coordinate_index,
                                    double value, MoveType move_type);
  void SetupBMatrix();
  void SetupBMatrixSparse(double* __restrict__ b3);
  void SetupPO1Specified(const shift::core::topology::DHVA& dhva, int dq_index);
  /*! \brief SetupPO1Specified with several specified coordinates, given by
   * their global dq indices */
  void SetupPO1Specified(const shift::core::topology::DHVA& dhva,
                         const std::vector<int>& dq_indices);
  double InfinityNormB();
  double PivotRatio();
  double EvaluateConstraints(const shift::core::topology::DHVA& dhva);
  double EvaluateConstraintsNewtonRaphson(const shift::core::topology::DHVA& dhva);
  void ComputeMobility();
  void CopyNullSpace();
  /*! \brief CopyNullSpace into the null space given, dq_count by dq_count */
  void CopyNullSpace(double* null_space);

  /*! \brief the mobility numbers of the substructure's velocities, in
   * local (PO1) order, from the B matrix that the run-time algorithm left in
   * J_; evaluated into buffers of the substructure's own, so that neither
   * the context's mobility numbers nor the shared null space change.
   * Requires 0 < rank < dq_count. */
  const std::vector<double>& RunTimeMobility();
  void SetupNewtonRaphsonSpecifiedCoordinate(shift::core::topology::DHVA& dhva,
                                             int specified_coordinate_index);

  /*!
  @brief drive down constraint violations, then perform an initial full
  factor with the three rotation coordinates of a spherical or float joint
  specified as independent, to set up SetSpecifiedRotation

  @param dhva displacements, influence coefficients, velocities and
  accelerations
  @param joint a spherical or float joint in this substructure
  */
  void SetupNewtonRaphsonSpecifiedRotation(shift::core::topology::DHVA& dhva,
                                           shift::core::joint::Base* joint);

  /*!
  @brief move the rotation of a spherical or float joint to a target
  quaternion while the dependent coordinates of the substructure keep the
  loop closure constraints satisfied

  All three rotation coordinates of the joint are held independent; the
  dependent coordinates are predicted to first order, -B dpi, then corrected
  by Newton-Raphson iteration with the rotation fixed.
  SetupNewtonRaphsonSpecifiedRotation must be called first. On failure the
  coordinates of the substructure are restored and an exception is thrown.

  @param dhva displacements, influence coefficients, velocities and
  accelerations
  @param joint a spherical or float joint in this substructure
  @param quaternion target joint quaternion [x, y, z, w], normalized here
  */
  void SetSpecifiedRotation(shift::core::topology::DHVA& dhva,
                            shift::core::joint::Base* joint,
                            const double* quaternion);
  /*!
  @brief call full factor again if infinity norm of B matrix
  has changed a specified threshold from initial starting value

  @param q generalized coordinates
  @param dq generalized coordinate time derivatives

  @return
  0: infinity norm check passed
  1: infinity norm check failed and newton raphson was successfully reapplied to
  determine the correct rank, the simulation can continue
  2: infinity norm check failed and newton raphson
  did not converge, the simulation should terminate
  */
  unsigned int CheckCondition();

  /*!
  @brief check pivot ratios in block jacobian matrix associated with
  substructure and call full factor if pivot ratio has changed a specified
  threshold from initial starting value

  @param infinity_norm_multiplier override the default infinity norm multiplier
  with a custom value
  @param q generalized coordinates
  @param dq generalized coordinate time derivatives

  @return
  0: infinity norm check passed
  1: infinity norm check failed and newton raphson was successfully reapplied to
  determine the correct rank, the simulation can continue
  2: infinity norm check failed and newton raphson
  did not converge, the simulation should terminate
  */
  unsigned int CheckCondition(const double infinity_norm_multiplier);

  /*!
  @brief check the factorization by the criterion given (see Refactor) and
  the pivot ratio

  @param infinity_norm_multiplier the multiple of the initial infinity norm
  of B that fails Refactor::INFINITY_NORM
  @param criterion what fails the check besides the pivot ratio
  @param epsilon_mobility the mobility number of an independent velocity
  divided by the mobility below which Refactor::MOBILITY_EPSILON fails

  @return the Jacobian::Failure flags of the checks that failed
  */
  unsigned int CheckCondition(const double infinity_norm_multiplier,
                              Refactor criterion,
                              const double epsilon_mobility);

  void Connect();

  /*! \brief the partition of the last full factorization (SetupPO1): the
   * rank, the row and column permutations and the infinity norm of B the
   * refactor check compares with */
  virtual void Checkpoint(checkpoint::Archive& archive) override;

private:
  std::vector<Constraint> constraints_;

  double* e_ = nullptr; /*!< pointer to beginning of constraint array */
  double* de_ =
    nullptr; /*!< pointer to beginning of constraint time derivative array */
  double* J_ = nullptr;
  int* Jxx_ = nullptr;
  double* dq_ = nullptr;
  double* q_ = nullptr;
  double* delta_q_ = nullptr;
  double* right_null_space_ = nullptr;
  double* mobility_numbers_ = nullptr;
  std::vector<bool> Jb_;

  /* run-time mobility numbers (RunTimeMobility) and their orthonormal null
  space, dq_count_ by dq_count_ - rank_ */
  std::vector<double> run_time_null_space_;
  std::vector<double> run_time_mobility_;

  double epsilon_rank_determination_ = 1e-9;
  double epsilon_pivot_ratio_ = 1e-8;
  double infinity_norm_multiplier_ = 2.0;
  double initial_infinity_norm_b_ =
    0.0; //<! infinity norm after an initial full factorization
  double infinity_norm_b_ = 0.0; //!< current infinity norm
  int* ij_mapping_ = nullptr;

  std::vector<std::vector<int>>* positive_loop_members_compressed_ = nullptr;
  std::vector<std::vector<int>>* negative_loop_members_compressed_ = nullptr;
  const std::vector<std::vector<int>>* positive_loop_columns_compressed_ =
    nullptr;
  const std::vector<std::vector<int>>* negative_loop_columns_compressed_ =
    nullptr;

  shift::core::Context* context_ = nullptr;
  unsigned int chord_constraint_offset_ = 0;
  unsigned int chord_constraint_count_ = 0;
  unsigned int constraint_equation_count_ = 0;
  unsigned int q_count_ = 0;
  unsigned int dq_count_ = 0;
  unsigned int joint_count_ = 0;
  unsigned int head_elastic_count_ = 0;
  unsigned int joint_offset_ = 0;
  unsigned int q_offset_ = 0;
  unsigned int dq_offset_ = 0;
  unsigned int loop_offset_ = 0;

  std::vector<int> pr_12_;
  std::vector<int> pc_12_;
  std::vector<int> pr_21_;
  std::vector<int> pc_21_;

  int b_offset_ = 0;
  unsigned int index_ = -1;
  int rank_ = -1;

  bool print_constraint_error_ = false;
};

} // namespace core
} // namespace shift

#endif
