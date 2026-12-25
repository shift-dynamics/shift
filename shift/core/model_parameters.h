#ifndef SHIFT_MODELPARAMETERS_H_
#define SHIFT_MODELPARAMETERS_H_

#include <string>
#include <vector>

#include "ksl/vec3.h"

#include "shift/core/base.h"
#include "shift/core/follow_camera.h"
#include "shift/core/integrator/base.h"
#include "shift/core/logger/base.h"
#include "shift/core/parameter/list.h"
#include "shift/core/solver/base.h"
#include "shift/core/units.h"

namespace shift {
namespace core {

class Context;

/*!
\brief Shift Assembly datastructure
*/
class ModelParameters
  : public Base
  , public parameter::List {

public:
  ModelParameters(Context* context)
    : Base("") {
    context_ = context;
    DeclareParameters();
  }

  ModelParameters()
    : Base("") {
    DeclareParameters();
  }

  ~ModelParameters() {}

  FILE* get_debug_file_pointer() const {
    return debug_pointer_;
  }


  /*! \brief retrieve gravity vector */
  const ksl_vec3_t* get_gravity() const {
    return &gravity_;
  }

  /*! \brief get epsilon used for rank determination in Gaussian Elimination
   * with complete row and column pivoting */
  double get_epsilon_rank_determination() const {
    return epsilon_rank_determination_;
  }

  double get_epsilon_newton_raphson() const {
    return epsilson_newton_raphson_;
  }

  /*! \brief get infinity norm multiplier -- used as a heuristic for when to
   * reapply gaussian elimination with complete row and column pivoting */
  double get_infinity_norm_multiplier() const {
    return infinity_norm_muliplier_;
  }

  /*! \brief set gravity vector */
  void set_gravity(ksl_vec3_t);

  /*! \brief set gravity vector */
  void set_gravity(double, double, double);
  void enable_contact_detection(bool);

  /*! \brief whether contact detection between collision geometry runs while
   * simulating */
  bool is_contact_detection_enabled() const {
    return contact_detection_enabled_;
  }

  void AppendSolver(std::unique_ptr<solver::Base>&);
  void AppendIntegrator(std::unique_ptr<integrator::Base>&);
  void AppendLogger(std::unique_ptr<logger::Base>&);

  /*! \brief allocate dynamic memory in solvers, integrators and loggers */
  void Initialize();

  /*! \brief the camera the viewer follows a body with when the model opens,
   * nullptr if none is given */
  const FollowCamera* get_follow_camera() const;

  /*! \brief throws if what is given is not usable (follow_camera) */
  void Check() const;


private:
  virtual void DeclareParameters() override;

  std::string version_;
  std::vector<std::string> include_directories_;
  ksl_vec3_t gravity_ = {{0.0, 0.0, 0.0}};
  double epsilson_newton_raphson_ = 1e-7;
  double epsilon_rank_determination_ = 1e-9;
  double epsilon_pivot_ratio_ = 1e-5;
  double infinity_norm_muliplier_ = 2.0;

  bool contact_detection_enabled_ = false;
  ksl_vec3_t viewport_background_color_ = {{1.0, 1.0, 1.0}};
  bool print_constraint_error_ = false;

  parameter::FactoryArray<solver::Base> solvers_;
  parameter::FactoryArray<integrator::Base> integrators_;
  parameter::FactoryArray<logger::Base> loggers_;
  Units units_;
  FollowCamera follow_camera_;

  FILE* debug_pointer_ = nullptr;
};

} // namespace core
} // namespace shift

#endif
