#include <iostream>

#include "shift/core/factory.h"
#include "shift/core/model_parameters.h"

#include "ksl/print.h"
#include "ksl/vec3.h"

void shift::core::ModelParameters::AppendSolver(
  std::unique_ptr<shift::core::solver::Base>& solver) {
  solvers_.PushBack(std::move(solver));
}

void shift::core::ModelParameters::AppendIntegrator(
  std::unique_ptr<shift::core::integrator::Base>& integrator) {
  integrators_.PushBack(std::move(integrator));
}

void shift::core::ModelParameters::AppendLogger(
  std::unique_ptr<shift::core::logger::Base>& logger) {
  loggers_.PushBack(std::move(logger));
}

void shift::core::ModelParameters::DeclareParameters() {

  DeclareParameter("version", &version_, "Requires Shift version string.", false);

  DeclareParameter("gravity", &gravity_,
               "Gravity vector, expressed in the inertial reference frame; "
               "default: [0.0, 0.0, 0.0]",
               false);

  DeclareParameter(
    "include_directories", &include_directories_,
    "External include directories, these directories will be searched when "
    "searching for external files. A relative directory is taken from the "
    "directory of the file it is written in: the model file, or an included "
    "model file, whose include directories serve only the files it names.",
    false);

  DeclareParameter("enable_contact_detection", &contact_detection_enabled_,
               "Globally enable contact detection for Shift simulation", false);

  DeclareParameter(
    "epsilon_rank_determination", &epsilon_rank_determination_,
    "Epsilon used to determine rank of Jacobian matrix in Gaussian "
    "Elimination with Complete Pivoting (GECP).",
    false);

  DeclareParameter(
    "epsilon_pivot_ratio", &epsilon_pivot_ratio_,
    "If the pivot ratio of the Jacobian matrix decreases less than epsilon, "
    "call Gaussian Elimination with Complete Pivoting (GECP) again, default: " 
    "1.e-8",
    false);

  DeclareParameter(
    "print_constraint_error", &print_constraint_error_,
    "On initial model loading, print constraint error resolution during "
    "Newton-Raphson iteration",
    false);

  DeclareParameter("units", &units_, "Specify units for simulation", false);

  DeclareParameter("solvers", &solvers_, "", false);

  DeclareParameter("integrators", &integrators_, "", false);

  DeclareParameter("loggers", &loggers_, "", false);

  DeclareParameter(
    "follow_camera", &follow_camera_,
    "the body the viewer's camera follows when the model opens, where the "
    "camera starts relative to it and how it follows (see FollowCamera); "
    "optional, without it the viewer opens with the view that frames the "
    "model, following nothing",
    false);

}

void shift::core::ModelParameters::Initialize() {}

const shift::core::FollowCamera*
shift::core::ModelParameters::get_follow_camera() const {
  const parameter::Value* value =
    const_cast<ModelParameters&>(*this).Find("follow_camera");
  return value && value->is_loaded_from_file() ? &follow_camera_ : nullptr;
}

void shift::core::ModelParameters::Check() const {
  if(get_follow_camera()) {
    follow_camera_.Check();
  }
}
