#include "shift/core/checkpoint.h"
#include "shift/core/solver/articulated_body.h"

#include <assert.h>

#include <algorithm>
#include <cmath>

#include <lapacke.h>

#include "shift/core/context.h"
#include "shift/core/exception.h"
#include "shift/core/joint/base.h"
#include "shift/core/log.h"
#include "shift/core/tangents.h"

void shift::core::solver::ArticulatedBody::Initialize() {
  assert(context_);
  q_count_ = context_->get_q_count();
  dq_count_ = context_->get_dq_count();
  body_count_ = context_->get_non_rigid_joint_count();

  const auto& trees = context_->get_trees();
  trees_.clear();
  if(all_trees_) {
    trees_ = trees;
  } else {
    for(int index : tree_indices_) {
      trees_.push_back(trees.at(index));
    }
  }
  bodies_.clear();
  for(const auto& tree : trees_) {
    bodies_.insert(bodies_.end(), tree.bodies.begin(), tree.bodies.end());
  }

  /* the generalized velocities of the trees: each joint's, then the elastic
  coordinates of its child body */
  const auto& dq_lookup_compressed = context_->get_dq_lookup_compressed();
  const auto& joint_dof_compressed = context_->get_joint_dof_compressed();
  const auto& elastic_count_compressed =
    context_->get_elastic_count_compressed();
  tree_dq_.clear();
  for(int j : bodies_) {
    const unsigned int count =
      joint_dof_compressed[j] +
      (static_cast<size_t>(j) < elastic_count_compressed.size()
         ? elastic_count_compressed[j]
         : 0u);
    for(unsigned int k = 0; k < count; k++) {
      tree_dq_.push_back(dq_lookup_compressed[j] + static_cast<int>(k));
    }
  }
  std::sort(tree_dq_.begin(), tree_dq_.end());
  tree_dq_.erase(std::unique(tree_dq_.begin(), tree_dq_.end()),
                 tree_dq_.end());
  has_iteration_matrix_ = false;

  inertia_.assign(body_count_,
                  ksl_inertia(0.0, {{0.0, 0.0, 0.0}}, 0.0, 0.0, 0.0, 0.0, 0.0,
                              0.0));
  p_.assign(body_count_, ksl_coscrew(0.0, 0.0, 0.0, 0.0, 0.0, 0.0));
  z_.assign(body_count_, ksl_coscrew(0.0, 0.0, 0.0, 0.0, 0.0, 0.0));

  CheckTrees();
  Setup();
  SetupSparseIteration();
  context_->UpdateDHVA();
  context_->EvaluateElasticBodies();
}

bool shift::core::solver::ArticulatedBody::Solve(const double t,
                                      const std::vector<double>& y,
                                      std::vector<double>& dy) {
  assert(context_);
  assert(q_count_ == context_->get_q_count());
  const double* q = y.data();
  const double* dq = q + q_count_;

  context_->UpdateDHVA(q, dq);
  context_->SetForces(t, y, dy);
  context_->EvaluateElasticBodies(context_->get_dhva(), q, dq);
  if(SolveAccelerations()) {
    return true;
  }
  context_->ConvertdqTody(y, dy);
  return false;
}

bool shift::core::solver::ArticulatedBody::SolveAccelerations() {
  SetupBodyWrenches();
  return SolveTrees();
}

void shift::core::solver::ArticulatedBody::SetupBodyWrenches() {
  for(int j : bodies_) {
    SetupBodyWrench(j);
  }
}

void shift::core::solver::ArticulatedBody::SetupBodyWrench(int j) {
  const topology::DHVA& dhva = context_->get_dhva();
  const auto& body_loads = context_->get_body_loads();

  ksl_inertia_t& m = inertia_[j];
  if(context_->get_has_mass_array()[j]) {
    ksl_inertia_transformed(
      &context_->get_inertia_vector()[j],
      &dhva.d[context_->get_d_reference_frames()[j]], &m);
  } else {
    m = ksl_inertia(0.0, {{0.0, 0.0, 0.0}}, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  }

  const ksl_screw_t& v = dhva.v[j];
  const ksl_screw_t& aq = dhva.aq[j];

  /* p = M v, z = g - M aq - [ad]^* p */
  ksl_coscrew_t& p = p_[j];
  ksl_coscrew_t& z = z_[j];
  ksl_coscrew_t ma;
  ksl_coscrew_t ad_p;
  ksl_product_is(&m, &v, &p);
  ksl_product_is(&m, &aq, &ma);
  ksl_cross_sc(&v, &p, &ad_p);
  const bool has_loads = body_loads.size() == body_count_;
  for(int r = 0; r < 6; r++) {
    z.at[r] = (has_loads ? body_loads[j].at[r] : 0.0) - ma.at[r] - ad_p.at[r];
  }
  /* a flexible body's bias wrench on its frame, which the gyroscopic wrench
  of M_bb above leaves out */
  const auto& bias_b = context_->get_elastic_bias_b();
  if(bias_b.size() == body_count_) {
    for(int r = 0; r < 6; r++) {
      z.at[r] += bias_b[j].at[r];
    }
  }
}

int shift::core::solver::ArticulatedBody::JointColumns(int j, double H[36]) const {
  const topology::DHVA& dhva = context_->get_dhva();
  const auto& dq_lookup_compressed = context_->get_dq_lookup_compressed();
  const auto& joint_dof_compressed = context_->get_joint_dof_compressed();
  const auto& is_rotation = context_->get_is_rotation();
  const int n = static_cast<int>(joint_dof_compressed[j]);
  const int l0 = dq_lookup_compressed[j];
  for(int k = 0; k < n; k++) {
    const ksl_screw_t& h = dhva.h[l0 + k];
    for(int r = 0; r < 3; r++) {
      H[k * 6 + r] = h.at[r];
      H[k * 6 + 3 + r] = is_rotation[l0 + k] ? h.at[3 + r] : 0.0;
    }
  }
  return n;
}

std::string shift::core::solver::ArticulatedBody::RootName(
  const shift::core::topology::Tree& tree) const {
  return context_->get_active_joints()[tree.root_joint]->get_name();
}

double shift::core::solver::ArticulatedBody::GravitationalPotentialEnergy(
  shift::core::topology::DHVA& dhva) {
  double sum = 0.0;
  for(const auto& m : inertia_) {
    sum += ksl_dot_vv(&m.mt, &dhva.aq[-1].lin);
  }
  return sum;
}

double
shift::core::solver::ArticulatedBody::KineticEnergy(shift::core::topology::DHVA& dhva) {
  double sum = 0.0;
  for(size_t j = 0; j < p_.size(); j++) {
    sum += ksl_dot_cs(&p_[j], &dhva.v[j]);
  }
  return sum / 2.0 + ElasticKineticEnergy(dhva, &bodies_);
}

void shift::core::solver::ArticulatedBody::InertiaMatrix(const ksl_inertia_t& m,
                                              double M[36]) {
  /* M = [m I, -m t~; m t~, I_f], with m t~ the skew-symmetric matrix of mt */
  const double x = m.mt.x;
  const double y = m.mt.y;
  const double z = m.mt.z;
  const double matrix[36] = {
    m.m, 0.0, 0.0, 0.0, z,     -y,    //
    0.0, m.m, 0.0, -z,  0.0,   x,     //
    0.0, 0.0, m.m, y,   -x,    0.0,   //
    0.0, -z,  y,   m.Ixx, m.Ixy, m.Izx, //
    z,   0.0, -x,  m.Ixy, m.Iyy, m.Iyz, //
    -y,  x,   0.0, m.Izx, m.Iyz, m.Izz};
  for(int i = 0; i < 36; i++) {
    M[i] = matrix[i];
  }
}

bool shift::core::solver::ArticulatedBody::CholeskyFactor(int n, double* A) {
  double scale = 0.0;
  for(int i = 0; i < n; i++) {
    scale = std::fmax(scale, std::fabs(A[i * n + i]));
  }
  const double tolerance = 1e-14 * scale;
  for(int j = 0; j < n; j++) {
    double d = A[j * n + j];
    for(int k = 0; k < j; k++) {
      d -= A[j * n + k] * A[j * n + k];
    }
    if(!(d > tolerance)) {
      return false;
    }
    d = std::sqrt(d);
    A[j * n + j] = d;
    for(int i = j + 1; i < n; i++) {
      double s = A[i * n + j];
      for(int k = 0; k < j; k++) {
        s -= A[i * n + k] * A[j * n + k];
      }
      A[i * n + j] = s / d;
    }
  }
  return true;
}

void shift::core::solver::ArticulatedBody::CholeskySolve(int n, const double* L,
                                              double* x) {
  for(int i = 0; i < n; i++) {
    double s = x[i];
    for(int k = 0; k < i; k++) {
      s -= L[i * n + k] * x[k];
    }
    x[i] = s / L[i * n + i];
  }
  for(int i = n - 1; i > -1; i--) {
    double s = x[i];
    for(int k = i + 1; k < n; k++) {
      s -= L[k * n + i] * x[k];
    }
    x[i] = s / L[i * n + i];
  }
}

bool shift::core::solver::ArticulatedBody::InvertSymmetric6(const double A[36],
                                                 double inverse[36]) {
  double L[36];
  for(int i = 0; i < 36; i++) {
    L[i] = A[i];
  }
  if(!CholeskyFactor(6, L)) {
    return false;
  }
  for(int c = 0; c < 6; c++) {
    double x[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    x[c] = 1.0;
    CholeskySolve(6, L, x);
    for(int r = 0; r < 6; r++) {
      inverse[r * 6 + c] = x[r];
    }
  }
  return true;
}

bool shift::core::solver::ArticulatedBody::Residual(
  const double t, const std::vector<double>& y, const std::vector<double>& ddq,
  const std::vector<double>& la, std::vector<double>& r,
  std::vector<double>& dy) {
  assert(context_);
  (void)la;
  const double* q = y.data();
  const double* dq = q + q_count_;
  context_->UpdateDHVA(q, dq);
  context_->SetForces(t, y, dy);
  context_->EvaluateElasticBodies(context_->get_dhva(), q, dq);
  if(SolveAccelerations()) {
    return true;
  }
  /* a velocity of no tree (there is none in a model the solver accepts)
  keeps the row of the accelerations */
  r.assign(ddq.begin(), ddq.end());
  TreeResidual(ddq, r);
  return false;
}

void shift::core::solver::ArticulatedBody::TreeResidual(
  const std::vector<double>& ddq, std::vector<double>& r) const {
  const auto& solved = context_->get_ddq();
  for(const int l : tree_dq_) {
    r[l] = ddq[l] - solved[l];
  }
}

bool shift::core::solver::ArticulatedBody::InverseMass(
  std::vector<double>& inverse_mass) {
  const size_t n = tree_dq_.size();
  inverse_mass.assign(n * n, 0.0);
  auto& f = context_->get_joint_working_forces();
  auto& solved = context_->get_ddq();
  const std::vector<double> base(solved.begin(), solved.end());
  /* a change large against the forces, so that the accelerations it causes
  are well above the rounding of those of the state; the solver is linear
  in it */
  double largest = 1.0;
  for(const double value : f) {
    largest = std::max(largest, std::fabs(value));
  }
  const double change = 1e8 * largest;
  bool failed = false;
  for(size_t m = 0; m < n && !failed; m++) {
    const int l = tree_dq_[m];
    const double saved = f[l];
    f[l] = saved + change;
    failed = SolveTrees();
    f[l] = saved;
    for(size_t i = 0; i < n && !failed; i++) {
      const int row = tree_dq_[i];
      inverse_mass[i * n + m] = (solved[row] - base[row]) / change;
    }
  }
  std::copy(base.begin(), base.end(), solved.begin());
  return failed;
}

bool shift::core::solver::ArticulatedBody::FactorIterationMatrix(
  const Tangents& tangents, double c, double k,
  const std::vector<int>& differenced, const std::vector<double>& k_columns,
  const std::vector<double>& c_columns) {
  assert(context_);
  has_iteration_matrix_ = false;
  sparse_iteration_used_ = false;
  if(sparse_iteration_ && !blocks_.empty()) {
    bool fallback = false;
    if(FactorSparseIteration(tangents, c, k, differenced, k_columns, c_columns,
                             &fallback)) {
      return true;
    }
    if(!fallback) {
      sparse_iteration_used_ = true;
      has_iteration_matrix_ = true;
      return false;
    }
  }
  const int n = static_cast<int>(dq_count_);
  std::vector<double> inverse_mass;
  if(InverseMass(inverse_mass)) {
    return true;
  }
  /* the position of each velocity among those of the trees */
  std::vector<int> position(dq_count_, -1);
  for(size_t m = 0; m < tree_dq_.size(); m++) {
    position[tree_dq_[m]] = static_cast<int>(m);
  }
  std::vector<bool> is_differenced(dq_count_, false);
  for(const int l : differenced) {
    is_differenced[l] = true;
  }

  /* c C + k K of the tangents, dense, in the columns not found by
  differences */
  std::vector<double> a(size_t(n) * n, 0.0);
  ForEachTangentEntry(*context_, tangents, c, k,
                      [&](int row, int column, double value) {
                        if(row > -1 && column > -1 && row < n && column < n &&
                           !is_differenced[column]) {
                          a[size_t(row) * n + column] += value;
                        }
                      });

  /* S = I + M^-1 A in the rows of the trees; a velocity of no tree keeps
  its row of A */
  iteration_lu_.assign(size_t(n) * n, 0.0);
  const size_t tree_count = tree_dq_.size();
  for(int i = 0; i < n; i++) {
    const int p = position[i];
    for(int j = 0; j < n; j++) {
      double value = i == j ? 1.0 : 0.0;
      if(p < 0) {
        value += a[size_t(i) * n + j];
      } else {
        for(size_t m = 0; m < tree_count; m++) {
          value += inverse_mass[size_t(p) * tree_count + m] *
                   a[size_t(tree_dq_[m]) * n + j];
        }
      }
      iteration_lu_[size_t(i) * n + j] = value;
    }
  }
  const size_t differenced_count = differenced.size();
  for(size_t m = 0; m < differenced_count; m++) {
    const int j = differenced[m];
    for(int i = 0; i < n; i++) {
      double value = i == j ? 1.0 : 0.0;
      if(!k_columns.empty()) {
        value += k * k_columns[size_t(i) * differenced_count + m];
      }
      if(!c_columns.empty()) {
        value += c * c_columns[size_t(i) * differenced_count + m];
      }
      iteration_lu_[size_t(i) * n + j] = value;
    }
  }

  iteration_pivots_.resize(n);
  if(n > 0 && LAPACKE_dgetrf(LAPACK_ROW_MAJOR, n, n, iteration_lu_.data(), n,
                             iteration_pivots_.data()) != 0) {
    return true;
  }
  has_iteration_matrix_ = true;
  return false;
}

bool shift::core::solver::ArticulatedBody::SolveIterationMatrix(
  std::vector<double>& rhs) {
  const int n = static_cast<int>(dq_count_);
  if(!has_iteration_matrix_ || rhs.size() != dq_count_) {
    return true;
  }
  if(sparse_iteration_used_) {
    return SolveSparseIteration(rhs);
  }
  if(n > 0 && LAPACKE_dgetrs(LAPACK_ROW_MAJOR, 'N', n, 1,
                             iteration_lu_.data(), n, iteration_pivots_.data(),
                             rhs.data(), 1) != 0) {
    return true;
  }
  return false;
}

void shift::core::solver::ArticulatedBody::SetupSparseIteration() {
  const size_t n = body_count_;
  const auto& bodies = context_->get_active_articulated_bodies();
  const auto& pcl_compressed = context_->get_pcl_compressed();
  const auto& has_mass = context_->get_has_mass_array();
  mass_elastic_count_.assign(n, 0);
  mass_elastic_dq_.assign(n, -1);
  mass_slot_he_.assign(n, -1);
  mass_constant_ee_.assign(n, 0);
  for(int i : context_->get_elastic_bodies()) {
    const auto body = bodies[i];
    const int j = body->get_va_index();
    assert(j > -1 && j < (int)n);
    mass_elastic_count_[j] = (int)body->get_elastic_count();
    mass_elastic_dq_[j] = body->get_elastic_dq_index();
    mass_constant_ee_[j] = body->has_constant_mass_ee() ? 1 : 0;
  }
  /* a flexible body is factored by its block when nothing with mass and no
  body hangs at its node slots */
  std::vector<char> blocked(n, 0);
  for(int j : bodies_) {
    blocked[j] = mass_elastic_count_[j] > 0;
  }
  for(const auto& slot : context_->get_node_slots()) {
    mass_slot_he_[slot.index] = slot.he_offset;
    const int body = slot.body->get_va_index();
    if(has_mass[slot.index]) {
      blocked[body] = 0;
    }
  }
  for(int j : bodies_) {
    const int parent = pcl_compressed[j];
    if(parent > -1 && mass_slot_he_[parent] > -1) {
      blocked[pcl_compressed[parent]] = 0;
    }
  }
  blocks_.clear();
  block_of_dq_.assign(dq_count_, -1);
  if(tree_dq_.size() == dq_count_) {
    for(int j : bodies_) {
      if(!blocked[j]) {
        continue;
      }
      ElasticBlock block;
      block.dq = mass_elastic_dq_[j];
      block.n = mass_elastic_count_[j];
      block.body = j;
      for(int m = 0; m < block.n; m++) {
        block_of_dq_[block.dq + m] = (int)blocks_.size();
      }
      blocks_.push_back(std::move(block));
    }
  }
  r_dq_.clear();
  r_position_.assign(dq_count_, -1);
  for(const int l : tree_dq_) {
    if(block_of_dq_[l] < 0) {
      r_position_[l] = (int)r_dq_.size();
      r_dq_.push_back(l);
    }
  }
  const ksl_screw_t zero_screw = ksl_screw(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  const ksl_coscrew_t zero_coscrew = ksl_coscrew(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  mass_a_.assign(n, zero_screw);
  mass_w_.assign(n, zero_coscrew);
  sparse_iteration_used_ = false;
}

void shift::core::solver::ArticulatedBody::RecordMassState(
  MassState* state) const {
  const topology::DHVA& dhva = context_->get_dhva();
  const auto& is_rotation = context_->get_is_rotation();
  const auto& bodies = context_->get_active_articulated_bodies();
  state->inertia = inertia_;
  state->h.assign(dhva.h.begin(), dhva.h.begin() + dq_count_);
  for(unsigned int l = 0; l < dq_count_; l++) {
    if(!is_rotation[l]) {
      state->h[l].m3 = 0.0;
      state->h[l].m4 = 0.0;
      state->h[l].m5 = 0.0;
    }
  }
  state->he = dhva.he;
  state->mass_be = context_->get_elastic_mass_be();
  state->mass_ee.assign(body_count_, nullptr);
  state->mass_ee_copy.resize(body_count_);
  for(int i : context_->get_elastic_bodies()) {
    const auto body = bodies[i];
    const int j = body->get_va_index();
    if(mass_constant_ee_[j]) {
      state->mass_ee[j] = body->get_mass_ee();
    } else {
      state->mass_ee_copy[j] = *body->get_mass_ee();
      state->mass_ee[j] = &state->mass_ee_copy[j];
    }
  }
}

void shift::core::solver::ArticulatedBody::MassProduct(
  const std::vector<double>& x, std::vector<double>& y) {
  RecordMassState(&mass_state_);
  y.assign(dq_count_, 0.0);
  MassProduct(mass_state_, x.data(), y.data());
}

void shift::core::solver::ArticulatedBody::MassProduct(const MassState& state,
                                                       const double* x,
                                                       double* y) const {
  const auto& pcl_compressed = context_->get_pcl_compressed();
  const auto& dq_lookup_compressed = context_->get_dq_lookup_compressed();
  const auto& joint_dof_compressed = context_->get_joint_dof_compressed();
  const ksl_screw_t zero = ksl_screw(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  for(const int l : tree_dq_) {
    y[l] = 0.0;
  }
  /* root to tips: the accelerations of the bodies for the accelerations x
  with the velocities zero, a_j = a_i + H_j x_j (+ E_k x_e at a node slot),
  and the wrench of each body's inertia, M_j a_j + M_be x_e; the elastic
  rows M_be^T a_j + M_ee x_e */
  for(int j : bodies_) {
    const int i = pcl_compressed[j];
    ksl_screw_t& a = mass_a_[j];
    a = i > -1 ? mass_a_[i] : zero;
    const int l0 = dq_lookup_compressed[j];
    for(unsigned int k = 0; k < joint_dof_compressed[j]; k++) {
      ksl_axpy(6, x[l0 + k], state.h[l0 + k].at, a.at);
    }
    if(mass_slot_he_[j] > -1) {
      const int e = mass_elastic_dq_[i];
      const ksl_screw_t* E = &state.he[mass_slot_he_[j]];
      for(int m = 0; m < mass_elastic_count_[i]; m++) {
        ksl_axpy(6, x[e + m], E[m].at, a.at);
      }
    }
    ksl_coscrew_t& w = mass_w_[j];
    ksl_product_is(&state.inertia[j], &a, &w);
    const int n = mass_elastic_count_[j];
    if(n > 0) {
      const int e = mass_elastic_dq_[j];
      bool moving = false;
      for(int m = 0; m < n; m++) {
        ksl_axpy(6, x[e + m], state.mass_be[e + m].at, w.at);
        y[e + m] = ksl_dot_cs(&state.mass_be[e + m], &a);
        moving = moving || x[e + m] != 0.0;
      }
      if(moving) {
        mass_y_.resize(n);
        state.mass_ee[j]->Multiply(x + e, mass_y_.data());
        for(int m = 0; m < n; m++) {
          y[e + m] += mass_y_[m];
        }
      }
    }
  }
  /* tips to root: the wrench of each joint, that of its body and of the
  bodies beyond, projected on the joint's columns; at a node slot on the
  columns of its body's elastic coordinates too */
  for(auto it = bodies_.rbegin(); it != bodies_.rend(); it++) {
    const int j = *it;
    const ksl_coscrew_t& w = mass_w_[j];
    const int l0 = dq_lookup_compressed[j];
    for(unsigned int k = 0; k < joint_dof_compressed[j]; k++) {
      y[l0 + k] += ksl_dot_cs(&w, &state.h[l0 + k]);
    }
    const int i = pcl_compressed[j];
    if(i < 0) {
      continue;
    }
    if(mass_slot_he_[j] > -1) {
      const int e = mass_elastic_dq_[i];
      const ksl_screw_t* E = &state.he[mass_slot_he_[j]];
      for(int m = 0; m < mass_elastic_count_[i]; m++) {
        y[e + m] += ksl_dot_cs(&w, &E[m]);
      }
    }
    ksl_axpy(6, 1.0, w.at, mass_w_[i].at);
  }
}

bool shift::core::solver::ArticulatedBody::FactorSparseIteration(
  const Tangents& tangents, double c, double k,
  const std::vector<int>& differenced, const std::vector<double>& k_columns,
  const std::vector<double>& c_columns, bool* fallback) {
  *fallback = false;
  for(const int l : differenced) {
    if(block_of_dq_[l] > -1) {
      *fallback = true;
      return false;
    }
  }
  std::vector<bool> is_differenced(dq_count_, false);
  for(const int l : differenced) {
    is_differenced[l] = true;
  }
  RecordMassState(&mass_state_);
  const size_t nr = r_dq_.size();

  /* each block's pattern: M_ee and its tangents' */
  for(ElasticBlock& block : blocks_) {
    std::vector<const SparseSymmetric*> patterns = {
      mass_state_.mass_ee[block.body]};
    for(const auto& elastic : tangents.get_elastic_blocks()) {
      if(elastic.dq != block.dq) {
        continue;
      }
      for(const SparseSymmetric* a : {elastic.stiffness, elastic.damping}) {
        if(a && a->size() == (unsigned int)block.n) {
          patterns.push_back(a);
        }
      }
    }
    block.iteration.SetUnion(patterns);
    block.iteration.SetZero();
    std::vector<double>& values = block.iteration.values();
    const SparseSymmetric& m_ee = *mass_state_.mass_ee[block.body];
    for(unsigned int l = 0; l < m_ee.size(); l++) {
      for(size_t e = m_ee.row_start()[l]; e < m_ee.row_start()[l + 1]; e++) {
        values[block.iteration.Find(l, m_ee.columns()[e])] += m_ee.values()[e];
      }
    }
    block.er.assign(size_t(block.n) * nr, 0.0);
    block.re.assign(nr * size_t(block.n), 0.0);
  }

  /* c C + k K, in the columns not differenced */
  std::vector<double> schur(nr * nr, 0.0);
  bool outside = false;
  ForEachTangentEntry(
    *context_, tangents, c, k, [&](int row, int column, double value) {
      if(row < 0 || column < 0 || row >= (int)dq_count_ ||
         column >= (int)dq_count_ || is_differenced[column] || value == 0.0) {
        return;
      }
      const int row_block = block_of_dq_[row];
      const int column_block = block_of_dq_[column];
      if(row_block < 0 && column_block < 0) {
        schur[size_t(r_position_[row]) * nr + r_position_[column]] += value;
      } else if(column_block < 0) {
        ElasticBlock& block = blocks_[row_block];
        block.er[size_t(row - block.dq) * nr + r_position_[column]] += value;
      } else if(row_block < 0) {
        ElasticBlock& block = blocks_[column_block];
        block.re[size_t(r_position_[row]) * block.n + (column - block.dq)] +=
          value;
      } else if(row_block == column_block) {
        ElasticBlock& block = blocks_[row_block];
        const long e = block.iteration.Find(row - block.dq, column - block.dq);
        if(e < 0) {
          outside = true;
        } else {
          block.iteration.values()[e] += value;
        }
      } else {
        outside = true;
      }
    });
  if(outside) {
    SHIFT_DEBUG("ArticulatedBody: a tangent outside the blocks of the "
                "flexible bodies; the iteration matrix is formed dense");
    *fallback = true;
    return false;
  }

  /* M in the columns r (and N in the differenced ones, M times those of S),
  in the rows r and in the blocks' rows */
  std::vector<double> x(dq_count_, 0.0), y(dq_count_, 0.0);
  const size_t differenced_count = differenced.size();
  std::vector<int> differenced_index(dq_count_, -1);
  for(size_t m = 0; m < differenced_count; m++) {
    differenced_index[differenced[m]] = (int)m;
  }
  for(size_t p = 0; p < nr; p++) {
    const int column = r_dq_[p];
    /* M e_p, and, M being symmetric, M_re from M_er */
    std::fill(x.begin(), x.end(), 0.0);
    x[column] = 1.0;
    MassProduct(mass_state_, x.data(), y.data());
    for(size_t q = 0; q < nr; q++) {
      schur[q * nr + p] += y[r_dq_[q]];
    }
    for(ElasticBlock& block : blocks_) {
      for(int i = 0; i < block.n; i++) {
        block.er[size_t(i) * nr + p] += y[block.dq + i];
        block.re[p * block.n + i] += y[block.dq + i];
      }
    }
    /* a differenced column: M (k K_j + c C_j) of the residual's columns */
    const int m = differenced_index[column];
    if(m < 0) {
      continue;
    }
    for(unsigned int i = 0; i < dq_count_; i++) {
      x[i] = 0.0;
      if(!k_columns.empty()) {
        x[i] += k * k_columns[size_t(i) * differenced_count + m];
      }
      if(!c_columns.empty()) {
        x[i] += c * c_columns[size_t(i) * differenced_count + m];
      }
    }
    MassProduct(mass_state_, x.data(), y.data());
    for(size_t q = 0; q < nr; q++) {
      schur[q * nr + p] += y[r_dq_[q]];
    }
    for(ElasticBlock& block : blocks_) {
      for(int i = 0; i < block.n; i++) {
        block.er[size_t(i) * nr + p] += y[block.dq + i];
      }
    }
  }

  /* each block factored, its Schur complement taken from the rest:
  N_rr - N_re N_ee^-1 N_er */
  std::vector<double> t;
  for(ElasticBlock& block : blocks_) {
    if(!block.factor.Factor(block.iteration)) {
      SHIFT_DEBUG("ArticulatedBody: the elastic block of the iteration "
                  "matrix of a flexible body has a zero pivot");
      return true;
    }
    t.resize(block.n);
    for(size_t p = 0; p < nr; p++) {
      bool any = false;
      for(int i = 0; i < block.n; i++) {
        t[i] = block.er[size_t(i) * nr + p];
        any = any || t[i] != 0.0;
      }
      if(!any) {
        continue;
      }
      block.factor.Solve(t.data());
      for(size_t q = 0; q < nr; q++) {
        const double* re = block.re.data() + q * block.n;
        double sum = 0.0;
        for(int i = 0; i < block.n; i++) {
          sum += re[i] * t[i];
        }
        schur[q * nr + p] -= sum;
      }
    }
  }
  schur_lu_ = std::move(schur);
  schur_pivots_.resize(nr);
  if(nr > 0 && LAPACKE_dgetrf(LAPACK_ROW_MAJOR, (int)nr, (int)nr,
                              schur_lu_.data(), (int)nr,
                              schur_pivots_.data()) != 0) {
    return true;
  }
  return false;
}

bool shift::core::solver::ArticulatedBody::SolveSparseIteration(
  std::vector<double>& rhs) {
  /* N dq = M rho: the blocks eliminated, the rest solved, the blocks
  substituted back */
  const size_t nr = r_dq_.size();
  mass_x_.assign(dq_count_, 0.0);
  MassProduct(mass_state_, rhs.data(), mass_x_.data());
  std::vector<double>& b = mass_x_;
  std::vector<double> r(nr);
  for(size_t q = 0; q < nr; q++) {
    r[q] = b[r_dq_[q]];
  }
  std::vector<double> t;
  for(const ElasticBlock& block : blocks_) {
    t.assign(b.begin() + block.dq, b.begin() + block.dq + block.n);
    block.factor.Solve(t.data());
    for(size_t q = 0; q < nr; q++) {
      const double* re = block.re.data() + q * block.n;
      double sum = 0.0;
      for(int i = 0; i < block.n; i++) {
        sum += re[i] * t[i];
      }
      r[q] -= sum;
    }
  }
  if(nr > 0 && LAPACKE_dgetrs(LAPACK_ROW_MAJOR, 'N', (int)nr, 1,
                              schur_lu_.data(), (int)nr, schur_pivots_.data(),
                              r.data(), 1) != 0) {
    return true;
  }
  for(size_t q = 0; q < nr; q++) {
    rhs[r_dq_[q]] = r[q];
  }
  for(const ElasticBlock& block : blocks_) {
    t.assign(b.begin() + block.dq, b.begin() + block.dq + block.n);
    for(int i = 0; i < block.n; i++) {
      const double* er = block.er.data() + size_t(i) * nr;
      double sum = 0.0;
      for(size_t q = 0; q < nr; q++) {
        sum += er[q] * r[q];
      }
      t[i] -= sum;
    }
    block.factor.Solve(t.data());
    std::copy(t.begin(), t.end(), rhs.begin() + block.dq);
  }
  return false;
}

void shift::core::solver::ArticulatedBody::Checkpoint(
  shift::core::checkpoint::Archive& archive) {
  archive.Version("solver::ArticulatedBody", 1);
  archive.Value("has_iteration_matrix", has_iteration_matrix_);
  archive.Value("sparse_iteration_used", sparse_iteration_used_);
  archive.Values("iteration_lu", iteration_lu_);
  archive.Values("iteration_pivots", iteration_pivots_);
  archive.Values("schur_lu", schur_lu_);
  archive.Values("schur_pivots", schur_pivots_);
  archive.Values("mass_inertia", mass_state_.inertia);
  archive.Values("mass_h", mass_state_.h);
  archive.Values("mass_he", mass_state_.he);
  archive.Values("mass_be", mass_state_.mass_be);
  if(!blocks_.empty() && has_iteration_matrix_ && sparse_iteration_used_) {
    SHIFT_WARNING("checkpoint: the factors of the elastic blocks of the "
                  "iteration matrix are not saved; a restart refactors them "
                  "at its first step, so that it differs from the "
                  "uninterrupted run to within the tolerances");
    if(archive.is_loading()) {
      has_iteration_matrix_ = false;
    }
  }
}
