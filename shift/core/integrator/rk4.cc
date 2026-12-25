#include "shift/core/checkpoint.h"
#include "shift/core/integrator/rk4.h"
#include "shift/core/context.h"
#include "shift/core/exception.h"
#include "shift/core/factory.h"
#include "shift/core/log.h"

#include <math.h>
#include <sstream>

bool shift::core::integrator::RK4::registered_ =
  shift::core::Factory<shift::core::integrator::Base>::get()->RegisterModule(
    "rk4", shift::core::integrator::RK4::Create);

std::unique_ptr<shift::core::integrator::RK4>
shift::core::integrator::RK4::Create() {
  return std::make_unique<shift::core::integrator::RK4>();
}

void shift::core::integrator::RK4::DeclareParameters() {
  DeclareParameter(
    "step_size", &step_size_,
    "fixed internal step size used for numerical integration, defaults to "
    "time_step if not provided. Results are reported every time_step.",
    false);
  DeclareParameter("integral_gain", &integral_gain_,
                   "integral gain used in baumgarte constraint stabilization, "
                   "defaults to 0.0 (off) if not provided",
                   false);
}

void shift::core::integrator::RK4::Connect() {
  assert(context_);
  solver_ = (*context_)["model_parameters"]["solvers"][0]
              .get_data<shift::core::solver::Base>();
  assert(solver_);
}

void shift::core::integrator::RK4::Reset() {

  neqn_ = context_->get_state_count() + context_->get_auxiliary_state_count();
  y_.resize(neqn_);
  std::fill(y_.begin(), y_.end(), 0.0);

  /* copy initial conditions from context */
  memcpy(y_.data(), context_->get_q().data(),
         context_->get_state_count() * sizeof(double));

  /* assign state offsets and copy initial conditions of the internal
  states of force modules and controllers */
  context_->InitializeAuxiliaryStates(
    y_.data() + context_->get_state_count());

  integral_error_.resize(context_->get_constraint_equation_count());
  std::fill(integral_error_.begin(), integral_error_.end(), 0.0);

  for(auto* v : {&k1_, &k2_, &k3_, &k4_, &yt_}) {
    v->resize(neqn_);
    std::fill(v->begin(), v->end(), 0.0);
  }

  t_ = 0.0;
  h_ = step_size_ > 0.0 ? step_size_ : time_step_;
  /* no longer than the terrain allows (Context::GetStepLimit) */
  h_ = fmin(h_, context_->GetStepLimit());

  baumgarte_omega_n_ = omega_n_;
  baumgarte_omega_n_prev_ = omega_n_;
}

void shift::core::integrator::RK4::Initialize() {
  Reset();
}

void shift::core::integrator::RK4::StepFunction(const double t,
                                                const std::vector<double>& y,
                                                std::vector<double>& dy) {
  assert(solver_);
  if(solver_->Solve(t, y, dy)) {
    std::stringstream ss;
    ss << "Newton-Raphson failure at t = " << t
       << ", integration stopped. Last successfully integrated time: " << t_;
    SHIFT_ERROR(ss.str());
    throw shift::core::Exception(ss.str());
  }
}

/*!
@brief takes one classical fourth-order Runge-Kutta step of size h from
(t_, y_), where k1_ already holds the state derivatives at (t_, y_). On return
y_ and t_ are advanced and k1_ holds the state derivatives at the new states,
which also leaves the context (ddq, constraint errors) consistent with y_ for
logging.
*/
void shift::core::integrator::RK4::Step(const double h) {

  for(size_t i = 0; i < neqn_; i++) {
    yt_[i] = y_[i] + 0.5 * h * k1_[i];
  }
  StepFunction(t_ + 0.5 * h, yt_, k2_);

  for(size_t i = 0; i < neqn_; i++) {
    yt_[i] = y_[i] + 0.5 * h * k2_[i];
  }
  StepFunction(t_ + 0.5 * h, yt_, k3_);

  for(size_t i = 0; i < neqn_; i++) {
    yt_[i] = y_[i] + h * k3_[i];
  }
  StepFunction(t_ + h, yt_, k4_);

  for(size_t i = 0; i < neqn_; i++) {
    y_[i] += h * (k1_[i] + 2.0 * k2_[i] + 2.0 * k3_[i] + k4_[i]) / 6.0;
  }
  t_ += h;

  StepFunction(t_, y_, k1_);

  // evaluate integral error
  const std::vector<double>& e = context_->get_jacobian().get_constraints();
  const double rho_dt = h * integral_gain_;
  for(size_t i = 0; i < e.size(); i++) {
    integral_error_[i] += e[i] * rho_dt;
  }
}

void shift::core::integrator::RK4::Integrate() {

  Reset();
  next_progress_percent_ = 10;
  solver_->Initialize();

  if(neqn_ < 1 || time_span_ <= 0.0 || time_step_ <= 0.0 || h_ <= 0.0) {
    std::stringstream ss;
    ss << "Improper simulation parameters detected: neqn = " << neqn_
       << ", time_span = " << time_span_ << ", time_step = " << time_step_
       << ", step_size = " << h_;
    SHIFT_ERROR(ss.str());
    throw shift::core::Exception(ss.str());
  }

  /* a restart continues from the state of its checkpoint, which already
  has its output */
  if(context_->is_restarting()) {
    context_->Restore();
  } else {
    StepFunction(t_, y_, k1_);
    context_->WriteStates(t_, y_);
    report_ = 1;
  }

  /* report every time_step_, taking as many internal steps of at most h_ as
  needed to land exactly on each reporting time; a checkpoint may follow
  each step, after the output of a reporting time it lands on */
  const unsigned int report_count = ceil(time_span_ / time_step_ - 1e-9);
  while(report_ <= report_count) {
    const double t_report = fmin(report_ * time_step_, time_span_);
    if(t_report - t_ > 1e-12 * fmax(1.0, t_report)) {
      Step(fmin(h_, t_report - t_));
      context_->AcceptStep(y_);
    }
    if(!(t_report - t_ > 1e-12 * fmax(1.0, t_report))) {
      context_->WriteStates(t_, y_);
      ReportProgress(t_);
      report_++;
    }
    context_->CheckpointStep(t_);
  }

  SHIFT_INFO("Simulation finished t=" + std::to_string(t_));
}

void shift::core::integrator::RK4::Checkpoint(
  shift::core::checkpoint::Archive& archive) {
  shift::core::integrator::Base::Checkpoint(archive);
  archive.Version("integrator::RK4", 1);
  archive.Values("y", y_);
  archive.Values("k1", k1_);
  archive.Value("t", t_);
  archive.Value("h", h_);
  archive.Value("report", report_);
}

void shift::core::integrator::RK4::get_current_time(double& time,
                                                    double& delta_time) {
  time = t_;
  delta_time = h_;
}
