#ifndef SHIFT_BASE_H_
#define SHIFT_BASE_H_

#include <any>
#include <map>
#include <string>
#include <vector>

namespace shift {
namespace core {

namespace checkpoint {
class Archive;
}

static int id__ = 0;

/*!
@brief Abstract base class for Shift C++ objects
*/
class Base {

public:
  Base(std::string name)
    : name_(name)
    , id_(id__++) {}
  virtual ~Base() {}

  const std::string& get_name() const;
  void set_name(const std::string);
  int get_id() const;
  bool verify();

  /*! \brief save or load the state of the object at a checkpoint (see
   * checkpoint::Archive): every value that changes as the simulation runs
   * and that the rest of the run depends on, which the state vector of the
   * integrator does not hold, such as the history of a contact, the sinkage
   * of a terrain or the step of a sampled controller. Called with a saving
   * archive at each checkpoint of an HDF5 logger, and with a loading one
   * when a simulation restarts from it (Context::set_restart), after the
   * model is loaded and the integrator and the solver are initialized, so
   * that the object is as it was at the checkpoint. A derived class calls
   * the Checkpoint of its base first. Nothing by default: an object whose
   * state is all in the model file and the state vector. */
  virtual void Checkpoint(checkpoint::Archive& archive);

protected:
  std::string name_ = "";
  int id_;
};

}
} // namespace shift

#endif
