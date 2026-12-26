#include "shift/core/context.h"
#include "shift/core/checkpoint.h"
#include "shift/core/tangents.h"
#include "shift/core/body/node_kinematics.h"
#include "shift/core/terrain/basic.h"
#include "shift/config.h"
#include "shift/core/utility.h"

#include <assert.h>
#include <string.h>

#ifdef SHIFT_WITH_BLAS_
#ifdef __APPLE__
#include <Accelerate/Accelerate.h>
#else
#include <cblas.h>
#endif
#endif

#include <graphviz/cgraph.h>
#include <graphviz/gvc.h>

#include <algorithm>
#include <chrono>
#include <exception>
#include <cerrno>
#include <cctype>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <omp.h>
#include <H5Cpp.h>
#include <iomanip>
#include <fstream>
#include <iostream>
#include <limits>
#include <list>
#include <queue>
#include <sstream>

#include "ksl/matrix.h"
#include "ksl/quaternion.h"
#include "shift/core/parameter/yaml.h"

#include "shift/core/exception.h"
#include "shift/core/factory.h"
#include "shift/core/topology.h"
#include "shift/core/controller/base.h"
#include "shift/core/body/base.h"
#include "shift/core/body/free.h"
#include "shift/core/body/rigid.h"
#include "shift/core/collision_geometry/base.h"
#include "shift/core/collision_geometry/cad.h"
#include "shift/core/collision_geometry/plane.h"
#include "shift/core/constraint/base.h"
#include "shift/core/constraint/chord.h"
#include "shift/core/force_module/base.h"
#include "shift/core/fea/trap_suspension.h"
#include "shift/core/force_module/tire/base.h"
#include "shift/core/geometry/base.h"
#include "shift/core/integrator/base.h"
#include "shift/core/joint/base.h"
#include "shift/core/joint/prismatic.h"
#include "shift/core/joint/revolute.h"
#include "shift/core/joint/rigid.h"
#include "shift/core/joint/spherical.h"
#include "shift/core/light/base.h"
#include "shift/core/logger/base.h"
#include "shift/core/sensor/base.h"
#include "shift/core/solver/base.h"
#include "shift/core/gpu/device.h"
#include "shift/core/terrain/base.h"
#include "shift/core/terrain/scm.h"
#include "shift/core/terrain/sph.h"
#include "shift/core/parameter/include.h"
#include "shift/core/parameter/array_base.h"

#include "shift/core/log.h"

#include "ksl/print.h"
#include "ksl/screw.h"
#include "ksl/trig.h"

namespace shift {
namespace core {

void shift::core::Context::DeclareParameters() {

  DeclareParameter("model_parameters", &model_parameters_,
                   "Parameters associated with configuring a Shift simulation.",
                   true);

  DeclareParameter(
    "assemblies", &assemblies_,
    "an array of Shift assemblies, where each assembly contains a list of "
    "bodies, joints, force modules, controllers, etc.; Each assembly at a given "
    "level must have a unique name identifier",
    true);

  DeclareParameter(
    "overlay", &overlay_,
    "quantities of the model the viewer draws over its viewport and in the "
    "video it exports, as the speed of a vehicle and its gear: an array of "
    "elements, each created from its type, \"readout\" by default (see "
    "overlay::Base, overlay::Readout); optional",
    false);
}

/* the component of the name among components, as Context::FindActiveBody
finds a body for an object outside the assemblies: the one of that fully
qualified name, else the one of that name */
template <class T>
static const shift::core::parameter::List*
FindNamed(const std::vector<T*>& components, const std::string& singular,
          const std::string& name, std::string* qualified) {
  const T* found = nullptr;
  std::vector<const T*> matches;
  for(const T* component : components) {
    if(component->FullyQualifiedName(component->get_name()) == name) {
      found = component;
    } else if(component->get_name() == name) {
      matches.push_back(component);
    }
  }
  if(found == nullptr) {
    if(matches.size() > 1) {
      std::string candidates;
      for(const T* component : matches) {
        candidates += (candidates.empty() ? "'" : ", '") +
                      component->FullyQualifiedName(component->get_name()) +
                      "'";
      }
      throw shift::core::Exception("the name is ambiguous: use the fully "
                                   "qualified name, one of " +
                                   candidates);
    }
    if(matches.empty()) {
      throw shift::core::Exception("there is no active " + singular +
                                   " of that name");
    }
    found = matches.front();
  }
  if(qualified) {
    *qualified = found->FullyQualifiedName(found->get_name());
  }
  return found;
}

const shift::core::parameter::List*
shift::core::Context::FindActiveComponent(const std::string& kind,
                                          const std::string& name,
                                          std::string* qualified) const {
  if(kind == "force_modules") {
    return FindNamed(get_active_force_modules(), "force module", name,
                     qualified);
  }
  if(kind == "sensors") {
    return FindNamed(get_active_sensors(), "sensor", name, qualified);
  }
  if(kind == "controllers") {
    return FindNamed(get_active_controllers(), "controller", name, qualified);
  }
  throw shift::core::Exception("'" + kind +
                               "' is not a kind of component with outputs: "
                               "force_modules, sensors or controllers");
}

void shift::core::Context::LoadJSON(
  const std::string filename, const shift::core::parameter::Origins* origins) {
  filename_ = filename;
  files_read_.clear();
  file_names_.clear();
  files_found_.clear();
  std::error_code error;
  if(!std::filesystem::exists(filename, error)) {
    throw shift::core::Exception("The file '" + filename +
                                 "' does not exist");
  }
  if(!std::filesystem::is_regular_file(filename, error)) {
    throw shift::core::Exception("'" + filename + "' is not a file");
  }
  /* JSON or YAML, by its extension, with the files it includes */
  std::vector<std::string> included;
  origins_ = shift::core::parameter::Origins();
  root_ = shift::core::parameter::Include::ReadFile(filename, &included,
                                                    &origins_);
  if(!root_.isObject()) {
    throw shift::core::Exception("The file '" + filename +
                                 "' must hold an object at its top level");
  }
  AddOrigins(origins, included);
  ReadModel(filename);
}

void shift::core::Context::LoadJSON(
  const Json::Value& model, const std::string& filename,
  const shift::core::parameter::Origins* origins) {
  filename_ = filename;
  files_read_.clear();
  file_names_.clear();
  files_found_.clear();
  if(!model.isObject()) {
    throw shift::core::Exception("The model of '" + filename +
                                 "' must be an object at its top level");
  }
  /* its includes taken from the directory of filename */
  std::vector<std::string> included;
  origins_ = shift::core::parameter::Origins();
  root_ = shift::core::parameter::Include::Expand(model, filename, &included,
                                                  &origins_);
  AddOrigins(origins, included);
  ReadModel(filename);
}

void shift::core::Context::AddOrigins(
  const shift::core::parameter::Origins* origins,
  const std::vector<std::string>& included) {
  /* a model expanded before has no includes left: its origins are given */
  if(origins) {
    for(const auto& [pointer, origin] : origins->get_entries()) {
      origins_.Set(pointer, origin);
    }
  }
  for(const std::string& path : included) {
    RecordFile(path);
  }
  for(const std::string& path : origins_.Files()) {
    RecordFile(path);
  }
}

void shift::core::Context::BindSources(
  Json::Value& value, const std::string& pointer,
  std::shared_ptr<const shift::core::parameter::List::Source> inherited,
  std::map<const Json::Value*, std::shared_ptr<const shift::core::parameter::List::Source>>& sources) {
  const shift::core::parameter::Origin* origin = origins_.At(pointer);
  /* an override's values are found as those of the file they patch */
  if(origin && !origin->patch) {
    /* the model file itself: found as the model's files are */
    const std::string model =
      std::filesystem::absolute(filename_).lexically_normal().string();
    if(origin->file == model) {
      inherited = nullptr;
    } else {
      auto source = std::make_shared<shift::core::parameter::List::Source>();
      source->file = origin->file;
      source->include_directories = origin->include_directories;
      inherited = std::move(source);
    }
  }
  if(value.isObject()) {
    sources[&value] = inherited;
    for(const std::string& key : value.getMemberNames()) {
      BindSources(value[key],
                  shift::core::parameter::Origins::Append(pointer, key),
                  inherited, sources);
    }
  } else if(value.isArray()) {
    for(Json::ArrayIndex i = 0; i < value.size(); i++) {
      BindSources(value[i], shift::core::parameter::Origins::Append(pointer, i),
                  inherited, sources);
    }
  }
}

void shift::core::Context::ReadModel(const std::string& filename) {
  ReportLoad("Reading the model");
  /* each object read finds its files from the file it comes from */
  std::map<const Json::Value*, std::shared_ptr<const shift::core::parameter::List::Source>> sources;
  BindSources(root_, "", nullptr, sources);
  shift::core::parameter::List::set_reading_sources(&sources);
  try {
    ReadJSON(root_);
  } catch(...) {
    shift::core::parameter::List::set_reading_sources(nullptr);
    throw;
  }
  shift::core::parameter::List::set_reading_sources(nullptr);
  AddDefaultFloor();
  set_parent(this);
  /* collision geometry given at the top level belongs to the fixed body */
  for(auto& geometry : collision_geometry_.get_data()) {
    geometry->set_parent_body(this);
  }
  PostLoad(filename);
}

void shift::core::Context::PostLoad(const std::string) {

  CheckUniqueNames();

  /* process topology */
  ReportLoad("Setting up the topology");
  ActivateObjects(true);
  Connect();
  AddFloatingJoints();
  LevelOrderSort();
  ProcessVirtualBodies();
  ProcessPCL();
  ProcessLoopMembers();
  DetectSubstructures();
  ProcessPCL();
  BuildElasticBodies();
  ProcessFrames();
  SetupFreeBodies();
  AllocateRunTimeArrays();
  SetupFixedFrameGravityVector();
  SetToInitialConditions();
  UpdateD();
  UpdateDH();
  UpdateDHVA();

  ReportLoad("Setting up the equations of motion");
  SetupLookup();
  DetectTrees();
  jacobian_.Initialize();
  InitializeMobility();
  InitializeInertia();
  InitializeElasticBodies();
  SetupQuaternionMap();

  // SetupDReferenceFrames();
  // InitializeGLReferenceFrames();

  LoadData();
  ReportLoad("Setting up contact detection");
  SetupContactDetection();

  // InitializeJointForces();
  // FlattenForceModules();
  ActivateLoggers();
  ConnectOverlay();
}

void shift::core::Context::ConnectOverlay() {
  /* every component has declared its outputs by now, as for the loggers */
  for(auto& element : overlay_.get_data()) {
    element->Check();
    element->Connect(*this);
  }
}

void shift::core::Context::ActivateLoggers() {
  /* every component has declared its outputs by now, in its Load or
  Connect */
  for(auto& logger : active_loggers_) {
    logger->ConnectOutputs();
    logger->Initialize();
  }
}

void shift::core::Context::BuildElasticBodies() {
  for(auto body : active_articulated_bodies_) {
    auto owns = [body](const shift::core::Frame* frame) {
      for(auto& f : body->get_frames()) {
        if(f.get() == frame) {
          return true;
        }
      }
      return false;
    };
    shift::core::Frame* reference = nullptr;
    std::vector<shift::core::body::Base::FrameUse> uses;
    auto use = [&](shift::core::Frame* frame,
                   shift::core::joint::Base* joint) {
      if(!frame || !owns(frame)) {
        return;
      }
      shift::core::body::Base::FrameUse u;
      u.frame = frame;
      u.user = joint ? joint->get_type() + " joint '" + joint->get_name() + "'"
                     : std::string("chord");
      if(joint) {
        if(auto revolute = dynamic_cast<shift::core::joint::Revolute*>(joint)) {
          u.joint = shift::core::body::Base::FrameUse::Joint::kRevolute;
          u.axis = revolute->get_axis();
        } else if(dynamic_cast<shift::core::joint::Spherical*>(joint)) {
          u.joint = shift::core::body::Base::FrameUse::Joint::kSpherical;
        } else if(auto prismatic =
                    dynamic_cast<shift::core::joint::Prismatic*>(joint)) {
          /* the body holds the joint's parent side: its child slides along
          the axis through the body */
          if(frame == joint->get_system_parent_frame()) {
            u.joint = shift::core::body::Base::FrameUse::Joint::kPrismatic;
            u.axis = prismatic->get_axis();
            u.child_body = joint->get_system_child_body();
            u.child_frame = joint->get_system_child_frame();
          }
        }
      }
      uses.push_back(u);
    };
    for(auto& joint : active_joints_) {
      if(joint->get_system_child_body() == body) {
        reference = joint->get_system_child_frame();
      }
      use(joint->get_parent_frame(), joint);
      use(joint->get_child_frame(), joint);
    }
    for(auto& constraint : chord_constraints_) {
      use(constraint->get_parent_frame(), nullptr);
      use(constraint->get_child_frame(), nullptr);
    }
    body->BuildElastic(reference, uses);
  }
}

void shift::core::Context::ProcessFrames() {

  /* process active frames */
  active_frames_.clear();
  auto fixed = get_fixed_body();
  for(auto& frame : fixed->get_frames()) {
    assert(frame.get());
    active_frames_.push_back(frame.get());
  }
  for(auto& body : active_articulated_bodies_) {
    for(auto& frame : body->get_frames()) {
      if(frame->is_active()) {
        active_frames_.push_back(frame.get());
      }
    }
  }

  /* identify frames in spanning tree */
  frames_in_tree_.clear();
  get_fixed_body()->ClearInTreeFlags();
  for(auto& body : active_articulated_bodies_) {
    body->ClearInTreeFlags();
  }
  for(auto& frame : fixed->get_frames()) {
    frames_in_tree_.push_back(frame.get());
  }

  /* identify frames attached to non-rigid, active joints */
  for(auto& joint : active_joints_) {
    /* parent and child frames of a joint are only added to spanning tree if
     * joint has nonzero degrees of freedom or a flexible child body (an
     * entry of the compressed tree). Other rigid joints are optimized out of
     * the spanning tree */
    auto child_body = joint->get_system_child_body();
    if(joint->get_q_count() || (child_body && child_body->get_elastic_count())) {
      auto parent_frame = joint->get_system_parent_frame();
      assert(parent_frame);
      if(std::find(frames_in_tree_.begin(), frames_in_tree_.end(),
                   parent_frame) == frames_in_tree_.end()) {
        frames_in_tree_.push_back(parent_frame);
      }
      auto child_frame = joint->get_system_child_frame();
      assert(child_frame);
      if(std::find(frames_in_tree_.begin(), frames_in_tree_.end(),
                   child_frame) == frames_in_tree_.end()) {
        frames_in_tree_.push_back(child_frame);
      }
    }
  }

  /* the nodes of the flexible bodies, which their node slots follow */
  for(auto& joint : active_joints_) {
    auto body = joint->get_system_child_body();
    if(!body || !body->get_elastic_count()) {
      continue;
    }
    for(unsigned int k = 0; k < body->get_node_count(); k++) {
      auto frame = body->get_node_frame(k);
      if(frame && std::find(frames_in_tree_.begin(), frames_in_tree_.end(),
                            frame) == frames_in_tree_.end()) {
        frames_in_tree_.push_back(frame);
      }
    }
  }

  /* identify frames attached to chord constraints */
  for(auto& constraint : chord_constraints_) {
    auto parent_frame = constraint->get_parent_frame();
    if(std::find(frames_in_tree_.begin(), frames_in_tree_.end(),
                 parent_frame) == frames_in_tree_.end()) {
      frames_in_tree_.push_back(parent_frame);
    }

    auto child_frame = constraint->get_child_frame();
    if(std::find(frames_in_tree_.begin(), frames_in_tree_.end(), child_frame) ==
       frames_in_tree_.end()) {
      frames_in_tree_.push_back(child_frame);
    }
  }

  unsigned int i = 0;
  for(auto& frame : frames_in_tree_) {
    assert(frame);
    frame->set_index(i++);
    frame->set_in_tree(true);
  }

  get_fixed_body()->SetupReferenceFrame();
  for(auto& joint : active_joints_) {
    auto body = joint->get_system_child_body();
    body->set_parent_joint(joint);
  }

  /* the reference frames are final: the flexible bodies express their
  models in them */
  for(auto body : active_articulated_bodies_) {
    if(body->get_elastic_count()) {
      body->SetupElastic();
    }
  }

  for(auto& body : active_articulated_bodies_) {
    for(auto& frame : body->get_frames()) {
      frame->set_parent_body(body);
      assert(frame->get_parent_body());
    }
  }
}

void shift::core::Context::WriteJSON() {
  WriteJSON(filename_);
}

void shift::core::Context::WriteJSON(const std::string& filename) {
  std::ofstream file(filename);
  Json::StreamWriterBuilder builder;
  builder.settings_["indentation"] = indentation_;
  builder.settings_["dropNullPlaceholders"] = false;
  std::unique_ptr<Json::StreamWriter> writer(builder.newStreamWriter());
  if(writer != nullptr) {
    writer->write(root_, &file);
    file << std::endl;
  } else {
    std::cerr << "no writer!" << std::endl;
  }
}

double shift::core::Context::GetStepLimit() const {
  double limit = std::numeric_limits<double>::infinity();
  for(const terrain::Base* terrain : active_terrain_) {
    limit = std::min(limit, terrain->StepLimitAll());
  }
  return limit;
}

void shift::core::Context::Initialize() {

  shift::core::log::SetupLogFile();

  if(!shift::core::controller::Modules::is_initialized()) {
    throw shift::core::Exception(
      "Controller modules did not properly initialize");
  }
  if(!shift::core::body::Modules::is_initialized()) {
    throw shift::core::Exception("Body modules did not properly initialize");
  }
  if(!shift::core::collision_geometry::Modules::is_initialized()) {
    throw shift::core::Exception(
      "Collision geometry modules did not properly initialize");
  }
  if(!shift::core::constraint::Modules::is_initialized()) {
    throw shift::core::Exception(
      "Constraint modules did not properly initialize");
  }
  if(!shift::core::force_module::Modules::is_initialized()) {
    throw shift::core::Exception("Force modules did not properly initialize");
  }
  if(!shift::core::geometry::Modules::is_initialized()) {
    throw shift::core::Exception(
      "Geometry modules did not properly initialize");
  }
  if(!shift::core::integrator::Modules::is_initialized()) {
    throw shift::core::Exception(
      "Integrator modules did not properly initialize");
  }
  if(!shift::core::joint::Modules::is_initialized()) {
    throw shift::core::Exception("Joint modules did not properly initialize");
  }
  if(!shift::core::light::Modules::is_initialized()) {
    throw shift::core::Exception("Light modules did not properly initialize");
  }
  if(!shift::core::logger::Modules::is_initialized()) {
    throw shift::core::Exception("Logger modules did not properly initialize");
  }
  if(!shift::core::sensor::Modules::is_initialized()) {
    throw shift::core::Exception("Sensor modules did not properly initialize");
  }
  if(!shift::core::solver::Modules::is_initialized()) {
    throw shift::core::Exception("Solver modules did not properly initialize");
  }
  if(!shift::core::terrain::Modules::is_initialized()) {
    throw shift::core::Exception("Terrain modules did not properly initialize");
  }
}

std::shared_ptr<shift::core::gpu::Device> shift::core::Context::GetGpuDevice() {
  if(!gpu_device_) {
    gpu_device_ = std::make_shared<shift::core::gpu::Device>();
  }
  return gpu_device_;
}

void shift::core::Context::ActivateObjects(bool) {
  model_parameters_.ActivateObjects(true);
  collision_geometry_.ActivateObjects(true);
  /* the fixed body's own geometry, given at the top level: drawn with it */
  for(auto& geometry : get_geometry()) {
    geometry->ActivateObjects(true);
  }
  assemblies_.ActivateObjects(true);
  for(auto& light : get_lights()) {
    light->ActivateObjects(true);
  }
  for(auto& terrain : get_terrain()) {
    terrain->ActivateObjects(true);
  }
  for(auto& scenery : get_scenery()) {
    scenery->ActivateObjects(true);
  }
  /* the contact model of the environment: overridden by a contact force
  module of an assembly, else a force module of its own */
  force_module::Contact* root_contact = get_root_contact();
  if(root_contact) {
    RemoveActiveObject(root_contact);
    force_module::Contact* module = nullptr;
    for(auto other : active_force_modules_) {
      if(auto contact = dynamic_cast<force_module::Contact*>(other)) {
        module = contact;
        break;
      }
    }
    if(module) {
      module->set_root(root_contact);
    } else {
      AppendActiveObject(root_contact);
    }
  }
}

void shift::core::Context::AddDefaultFloor() {
  for(auto& geometry : collision_geometry_.get_data()) {
    if(dynamic_cast<collision_geometry::Plane*>(geometry.get())) {
      return;
    }
  }
  auto floor = std::make_unique<collision_geometry::Plane>("floor");
  floor->set_contact_enabled(false);
  collision_geometry_.PushBack(std::move(floor));
}

void shift::core::Context::AppendActiveObject(
  shift::core::integrator::Base* integrator) {
  if(integrator->is_active()) {
    for(auto i : active_integrators_) {
      if(i == integrator) {
        return;
      }
    }
    active_integrators_.push_back(integrator);
  }
}

void shift::core::Context::AppendActiveObject(
  shift::core::logger::Base* logger) {
  if(logger->is_active()) {
    for(auto i : active_loggers_) {
      if(i == logger) {
        return;
      }
    }
    active_loggers_.push_back(logger);
  }
}

void shift::core::Context::AppendActiveObject(
  shift::core::solver::Base* solver) {
  if(solver->is_active()) {
    for(auto i : active_solvers_) {
      if(i == solver) {
        return;
      }
    }
    active_solvers_.push_back(solver);
  }
}

void shift::core::Context::AppendActiveObject(
  shift::core::controller::Base* controller) {
  if(controller->is_active()) {
    for(auto i : active_controllers_) {
      if(i == controller) {
        return;
      }
    }
    /* in the order of the model file; SortSignalChain orders them by their
    connections */
    active_controllers_.push_back(controller);
  }
}

void shift::core::Context::AppendActiveObject(shift::core::body::Base* body) {
  if(body && body->is_active()) {
    if(body->is_articulated()) {
      for(auto& i : active_articulated_bodies_) {
        if(i == body) {
          return;
        }
      }
      active_articulated_bodies_.push_back(body);
    } else {
      for(auto& i : active_free_bodies_) {
        if(i == body) {
          return;
        }
      }
      active_free_bodies_.push_back(body);
    }

    //    for(auto& geometry : (*body)["geometry"]) {
    //
    //    }
  }
}

void shift::core::Context::AppendActiveObject(
  shift::core::collision_geometry::Base* geometry) {
  if(geometry->is_active()) {
    for(auto i : active_collision_geometry_) {
      if(i == geometry) {
        return;
      }
    }
    active_collision_geometry_.push_back(geometry);
  }
}

void shift::core::Context::AppendActiveObject(
  shift::core::constraint::Base* constraint) {
  if(constraint->is_active()) {
    for(auto i : active_constraints_) {
      if(i == constraint) {
        return;
      }
    }
    active_constraints_.push_back(constraint);
  }
}

void shift::core::Context::AppendActiveObject(
  shift::core::force_module::Base* module) {
  if(module->is_active()) {
    for(auto i : active_force_modules_) {
      if(i == module) {
        return;
      }
    }
    active_force_modules_.push_back(module);
  }
}

void shift::core::Context::AppendActiveObject(
  shift::core::geometry::Base* geometry) {
  if(geometry->is_active()) {
    for(auto i : active_geometry_) {
      if(i == geometry) {
        return;
      }
    }
    active_geometry_.push_back(geometry);
  }
}

void shift::core::Context::AppendActiveObject(shift::core::joint::Base* joint) {
  if(joint->is_active()) {
    for(auto i : active_joints_) {
      if(i == joint) {
        return;
      }
    }
    active_joints_.push_back(joint);
  }
}

void shift::core::Context::AppendActiveObject(shift::core::light::Base* light) {
  if(light->is_active()) {
    for(auto i : active_lights_) {
      if(i == light) {
        return;
      }
    }
    active_lights_.push_back(light);
  }
}

void shift::core::Context::AppendActiveObject(
  shift::core::sensor::Base* sensor) {
  if(sensor->is_active()) {
    for(auto i : active_sensors_) {
      if(i == sensor) {
        return;
      }
    }
    active_sensors_.push_back(sensor);
  }
}

void shift::core::Context::AppendActiveObject(
  shift::core::terrain::Base* terrain) {
  if(terrain->is_active()) {
    for(auto i : active_terrain_) {
      if(i == terrain) {
        return;
      }
    }
    active_terrain_.push_back(terrain);
  }
}

void shift::core::Context::RemoveActiveObject(
  shift::core::logger::Base* logger) {
  for(unsigned int i = 0; i < active_loggers_.size(); i++) {
    if(active_loggers_[i] == logger) {
      active_loggers_.erase(active_loggers_.begin() + i);
      return;
    }
  }
}

void shift::core::Context::RemoveActiveObject(
  shift::core::integrator::Base* integrator) {
  for(unsigned int i = 0; i < active_integrators_.size(); i++) {
    if(active_integrators_[i] == integrator) {
      active_integrators_.erase(active_integrators_.begin() + i);
      return;
    }
  }
}

void shift::core::Context::RemoveActiveObject(
  shift::core::solver::Base* solver) {
  for(unsigned int i = 0; i < active_solvers_.size(); i++) {
    if(active_solvers_[i] == solver) {
      active_solvers_.erase(active_solvers_.begin() + i);
      return;
    }
  }
}

void shift::core::Context::RemoveActiveObject(
  shift::core::controller::Base* controller) {
  for(unsigned int i = 0; i < active_controllers_.size(); i++) {
    if(active_controllers_[i] == controller) {
      active_controllers_.erase(active_controllers_.begin() + i);
      return;
    }
  }
}

void shift::core::Context::RemoveActiveObject(shift::core::body::Base* body) {
  if(body->is_articulated()) {
    for(unsigned int i = 0; i < active_articulated_bodies_.size(); i++) {
      if(active_articulated_bodies_[i] == body) {
        active_articulated_bodies_.erase(active_articulated_bodies_.begin() +
                                         i);
        return;
      }
    }
  } else {
    for(unsigned int i = 0; i < active_free_bodies_.size(); i++) {
      if(active_free_bodies_[i] == body) {
        active_free_bodies_.erase(active_free_bodies_.begin() + i);
        return;
      }
    }
  }
}

void shift::core::Context::RemoveActiveObject(
  shift::core::collision_geometry::Base* geometry) {
  for(unsigned int i = 0; i < active_collision_geometry_.size(); i++) {
    if(active_collision_geometry_[i] == geometry) {
      active_collision_geometry_.erase(active_collision_geometry_.begin() + i);
      return;
    }
  }
}

void shift::core::Context::RemoveActiveObject(
  shift::core::constraint::Base* constraint) {
  for(unsigned int i = 0; i < active_constraints_.size(); i++) {
    if(active_constraints_[i] == constraint) {
      active_constraints_.erase(active_constraints_.begin() + i);
      return;
    }
  }
}

void shift::core::Context::RemoveActiveObject(
  shift::core::force_module::Base* module) {
  for(unsigned int i = 0; i < active_force_modules_.size(); i++) {
    if(active_force_modules_[i] == module) {
      active_force_modules_.erase(active_force_modules_.begin() + i);
      return;
    }
  }
}

void shift::core::Context::RemoveActiveObject(
  shift::core::geometry::Base* geometry) {
  for(unsigned int i = 0; i < active_geometry_.size(); i++) {
    if(active_geometry_[i] == geometry) {
      active_geometry_.erase(active_geometry_.begin() + i);
      return;
    }
  }
}

void shift::core::Context::RemoveActiveObject(shift::core::joint::Base* joint) {
  for(unsigned int i = 0; i < active_joints_.size(); i++) {
    if(active_joints_[i] == joint) {
      active_joints_.erase(active_joints_.begin() + i);
      return;
    }
  }
}

void shift::core::Context::RemoveActiveObject(shift::core::light::Base* light) {
  for(unsigned int i = 0; i < active_lights_.size(); i++) {
    if(active_lights_[i] == light) {
      active_lights_.erase(active_lights_.begin() + i);
      return;
    }
  }
}

void shift::core::Context::RemoveActiveObject(
  shift::core::sensor::Base* sensor) {
  for(unsigned int i = 0; i < active_sensors_.size(); i++) {
    if(active_sensors_[i] == sensor) {
      active_sensors_.erase(active_sensors_.begin() + i);
      return;
    }
  }
}

void shift::core::Context::RemoveActiveObject(
  shift::core::terrain::Base* terrain) {
  for(unsigned int i = 0; i < active_terrain_.size(); i++) {
    if(active_terrain_[i] == terrain) {
      active_terrain_.erase(active_terrain_.begin() + i);
      return;
    }
  }
}

void shift::core::Context::ActivateObject(shift::core::controller::Base* controller,
                                          bool active) {
  if(controller) {
    active ? AppendActiveObject(controller) : RemoveActiveObject(controller);
  }
}

void shift::core::Context::ActivateObject(shift::core::body::Base* body,
                                          bool active) {
  if(body) {
    active ? AppendActiveObject(body) : RemoveActiveObject(body);
  }
}

void shift::core::Context::ActivateObject(
  shift::core::collision_geometry::Base* geometry, bool active) {
  if(geometry) {
    active ? AppendActiveObject(geometry) : RemoveActiveObject(geometry);
  }
}

void shift::core::Context::ActivateObject(
  shift::core::constraint::Base* constraint, bool active) {
  if(constraint) {
    active ? AppendActiveObject(constraint) : RemoveActiveObject(constraint);
  }
}

void shift::core::Context::ActivateObject(
  shift::core::force_module::Base* module, bool active) {
  if(module) {
    active ? AppendActiveObject(module) : RemoveActiveObject(module);
  }
}

void shift::core::Context::ActivateObject(shift::core::geometry::Base* geometry,
                                          bool active) {
  if(geometry) {
    active ? AppendActiveObject(geometry) : RemoveActiveObject(geometry);
  }
}

void shift::core::Context::ActivateObject(shift::core::joint::Base* joint,
                                          bool active) {
  if(joint) {
    active ? AppendActiveObject(joint) : RemoveActiveObject(joint);
  }
}

void shift::core::Context::ActivateObject(shift::core::light::Base* light,
                                          bool active) {
  if(light) {
    active ? AppendActiveObject(light) : RemoveActiveObject(light);
  }
}

void shift::core::Context::ActivateObject(shift::core::sensor::Base* sensor,
                                          bool active) {
  if(sensor) {
    active ? AppendActiveObject(sensor) : RemoveActiveObject(sensor);
  }
}

void shift::core::Context::ActivateObject(shift::core::terrain::Base* terrain,
                                          bool active) {
  if(terrain) {
    active ? AppendActiveObject(terrain) : RemoveActiveObject(terrain);
  }
}

void shift::core::Context::ActivateObject(shift::core::logger::Base* logger,
                                          bool active) {
  if(logger) {
    active ? AppendActiveObject(logger) : RemoveActiveObject(logger);
  }
}

void shift::core::Context::ActivateObject(
  shift::core::integrator::Base* integrator, bool active) {
  if(integrator) {
    active ? AppendActiveObject(integrator) : RemoveActiveObject(integrator);
  }
}

void shift::core::Context::ActivateObject(shift::core::solver::Base* solver,
                                          bool active) {
  if(solver) {
    active ? AppendActiveObject(solver) : RemoveActiveObject(solver);
  }
}

void shift::core::Context::ClearActiveControllers() {
  active_controllers_.clear();
}

void shift::core::Context::ClearActiveArticulatedBodies() {
  active_articulated_bodies_.clear();
}

void shift::core::Context::ClearActiveFreeBodies() {
  active_free_bodies_.clear();
}

void shift::core::Context::ClearActiveCollisionGeometry() {
  active_collision_geometry_.clear();
}

void shift::core::Context::ClearActiveConstraints() {
  active_constraints_.clear();
}

void shift::core::Context::ClearActiveForceModules() {
  active_force_modules_.clear();
}

void shift::core::Context::ClearActiveGeometry() {
  active_geometry_.clear();
}

void shift::core::Context::ClearActiveJoints() {
  active_joints_.clear();
}

void shift::core::Context::ClearActiveLights() {
  active_lights_.clear();
}

void shift::core::Context::ClearActiveSensors() {
  active_sensors_.clear();
}

void shift::core::Context::ClearActiveTerrain() {
  active_terrain_.clear();
}

void shift::core::Context::ClearActiveArrays() {
  ClearActiveControllers();
  ClearActiveArticulatedBodies();
  ClearActiveFreeBodies();
  ClearActiveCollisionGeometry();
  ClearActiveConstraints();
  ClearActiveForceModules();
  ClearActiveGeometry();
  ClearActiveJoints();
  ClearActiveLights();
  ClearActiveSensors();
  ClearActiveTerrain();
}

void shift::core::Context::Connect() {
  for(auto& body : active_articulated_bodies_) {
    body->Connect();
  }
  for(auto& geometry : active_collision_geometry_) {
    geometry->Connect();
  }
  for(auto& constraint : active_constraints_) {
    constraint->Connect();
  }
  for(auto& module : active_force_modules_) {
    module->Connect();
  }
  for(auto& geometry : active_geometry_) {
    geometry->Connect();
  }
  for(auto& joint : active_joints_) {
    joint->Connect();
    for(auto* body : {joint->get_parent_body(), joint->get_child_body()}) {
      if(body && body != get_fixed_body() &&
         std::find(active_articulated_bodies_.begin(),
                   active_articulated_bodies_.end(),
                   body) == active_articulated_bodies_.end()) {
        throw shift::core::Exception(
          "Joint " + joint->get_name() + " connects inactive body " +
          body->get_name() + "; set \"active\": false on the joint too");
      }
    }
  }
  for(auto& light : active_lights_) {
    light->Connect();
  }
  for(auto& sensor : active_sensors_) {
    sensor->Connect();
  }
  /* after the sensors: a PID controller's derivative term needs to know
  whether its sensor provides a rate, which the sensor finds in Connect */
  for(auto& controller : active_controllers_) {
    controller->Connect();
  }
  for(auto& terrain : active_terrain_) {
    terrain->ConnectAll();
  }
  for(auto& logger : active_loggers_) {
    logger->Connect();
  }
  /* every connection between the components is known now */
  SortSignalChain();
  if(active_integrators_.size() == 0) {
    throw shift::core::Exception(
      "No integrators were specified in the model input file");
  }
  if(active_solvers_.size() == 0) {
    throw shift::core::Exception(
      "No solvers were specified in the model input file");
  }
  for(auto& integrator : active_integrators_) {
    integrator->Connect();
  }
  for(auto& solver : active_solvers_) {
    solver->Connect();
  }
}

/* with CAD geometry in the model, the exact shapes of the other geometry, once
it is all loaded, so that contact threads only read them. Geometry fitted to the
same mesh shares its hull, and so its shape */
std::string shift::core::Context::SignalNode::get_name() const {
  const shift::core::parameter::List* list =
    sensor ? static_cast<const shift::core::parameter::List*>(sensor)
    : controller ? static_cast<const shift::core::parameter::List*>(controller)
                 : force_module;
  const std::string name = sensor       ? sensor->get_name()
                           : controller ? controller->get_name()
                                        : force_module->get_name();
  return list->FullyQualifiedName(name);
}

/* the values of list and of the lists and arrays in it, to the bottom */
static void CollectValues(shift::core::parameter::List& list,
                          std::set<const shift::core::parameter::List*>& seen,
                          std::vector<shift::core::parameter::Value*>& values) {
  if(!seen.insert(&list).second) {
    return;
  }
  for(auto& entry : list.get_parameters()) {
    auto& value = const_cast<shift::core::parameter::Value&>(entry.second);
    if(!value.has_data()) {
      continue;
    }
    if(value.is_list()) {
      CollectValues(*value.get_data<shift::core::parameter::List>(), seen,
                    values);
    } else if(value.is_array()) {
      auto* array = value.get_data<shift::core::parameter::ArrayBase>();
      for(unsigned int k = 0; k < array->get_size(); k++) {
        shift::core::parameter::Value& element = (*array)[k];
        if(element.has_data() && element.is_list()) {
          CollectValues(*element.get_data<shift::core::parameter::List>(),
                        seen, values);
        }
      }
    } else {
      values.push_back(&value);
    }
  }
}

void shift::core::Context::SortSignalChain() {
  /* the nodes, in the order of the model file */
  std::vector<SignalNode> nodes;
  std::vector<shift::core::parameter::List*> lists;
  for(auto sensor : active_sensors_) {
    nodes.push_back({sensor, nullptr, nullptr});
    lists.push_back(sensor);
  }
  for(auto controller : active_controllers_) {
    nodes.push_back({nullptr, controller, nullptr});
    lists.push_back(controller);
  }
  for(size_t k = 0; k < active_force_modules_.size(); k++) {
    nodes.push_back({nullptr, nullptr, active_force_modules_[k]});
    nodes.back().force_module_index = k;
    lists.push_back(active_force_modules_[k]);
  }
  const size_t n = nodes.size();
  std::unordered_map<const shift::core::parameter::List*, size_t> index;
  for(size_t i = 0; i < n; i++) {
    index[lists[i]] = i;
  }
  /* the edges: from the component that sets a value of another, and from a
  component to those that read an output of it that depends on its inputs */
  std::vector<std::set<size_t>> children(n), parents(n);
  std::vector<bool> state_outputs(n, false);
  auto connect = [&](size_t from, size_t to) {
    if(from != to) {
      children[from].insert(to);
      parents[to].insert(from);
    }
  };
  for(size_t j = 0; j < n; j++) {
    std::set<const shift::core::parameter::List*> seen;
    std::vector<shift::core::parameter::Value*> values;
    CollectValues(*lists[j], seen, values);
    for(shift::core::parameter::Value* value : values) {
      if(value->get_driver_list() != nullptr) {
        auto writer = index.find(value->get_driver_list());
        if(writer != index.end()) {
          connect(writer->second, j);
        }
      }
      if(value->is_output()) {
        for(const shift::core::parameter::List* reader : value->get_readers()) {
          auto found = index.find(reader);
          if(found == index.end() || found->second == j) {
            continue;
          }
          if(value->is_feedthrough()) {
            connect(j, found->second);
          } else {
            state_outputs[j] = true;
          }
        }
      }
    }
  }
  /* the order: the first node, in the order of the model file, whose
  parents are all serviced, so that the file's order holds wherever the
  connections allow */
  std::vector<size_t> waiting(n);
  std::priority_queue<size_t, std::vector<size_t>, std::greater<size_t>> ready;
  for(size_t i = 0; i < n; i++) {
    waiting[i] = parents[i].size();
    if(waiting[i] == 0) {
      ready.push(i);
    }
  }
  std::vector<size_t> order;
  std::vector<int> level(n, 0);
  while(!ready.empty()) {
    const size_t i = ready.top();
    ready.pop();
    order.push_back(i);
    for(size_t child : children[i]) {
      level[child] = std::max(level[child], level[i] + 1);
      if(--waiting[child] == 0) {
        ready.push(child);
      }
    }
  }
  if(order.size() < n) {
    /* a loop among the nodes left: follow parents that are left, from one
    of them, until a node comes again */
    size_t at = 0;
    while(waiting[at] == 0) {
      at++;
    }
    std::vector<size_t> path;
    std::vector<int> position(n, -1);
    while(position[at] < 0) {
      position[at] = static_cast<int>(path.size());
      path.push_back(at);
      for(size_t parent : parents[at]) {
        if(waiting[parent] > 0) {
          at = parent;
          break;
        }
      }
    }
    /* the loop, from the parent to the child */
    std::vector<size_t> loop(path.begin() + position[at], path.end());
    std::reverse(loop.begin(), loop.end());
    std::string names;
    for(size_t i : loop) {
      names += nodes[i].get_name() + " -> ";
    }
    names += nodes[loop.front()].get_name();
    throw shift::core::Exception(
      "The connections of these components form a loop: " + names +
      ". Each sets an input of the next, or the next reads an output of it "
      "that depends on its inputs, so each would need the other's result of "
      "the same evaluation. Remove one of the connections, or read an "
      "output that depends only on the state (a sensor's signal, or an "
      "output its component marks so)");
  }
  signal_chain_.clear();
  /* the outputs that depend only on the state first, so that any component
  may read them */
  for(size_t i = 0; i < n; i++) {
    if(state_outputs[i] && !nodes[i].sensor) {
      SignalNode node = nodes[i];
      node.state_outputs = true;
      signal_chain_.push_back(node);
    }
  }
  std::string described;
  for(size_t i : order) {
    nodes[i].level = level[i];
    signal_chain_.push_back(nodes[i]);
    described += "\n  " + std::to_string(level[i]) + "  " + nodes[i].get_name();
  }
  SHIFT_DEBUG("Signal chain (level, component):" + described);
  /* the groups of tires evaluated at once: a tire joins the group of the
  last before it if none of its parents comes at or after that group's first
  tire, so that the components the group's evaluation skips past do not set
  or feed it (a tire's children all come after it) */
  tire_groups_.clear();
  tire_group_seconds_.clear();
  std::vector<int> position(n, -1);
  const size_t first = signal_chain_.size() - order.size();
  for(size_t p = 0; p < order.size(); p++) {
    position[order[p]] = static_cast<int>(first + p);
  }
  int group = -1, group_start = -1;
  for(size_t p = 0; p < order.size(); p++) {
    const size_t i = order[p];
    auto* tire = dynamic_cast<shift::core::force_module::tire::Base*>(
      nodes[i].force_module);
    if(!tire || !tire->Concurrent()) {
      continue;
    }
    bool joins = group >= 0;
    for(size_t parent : parents[i]) {
      joins = joins && position[parent] < group_start;
    }
    if(!joins) {
      group = static_cast<int>(tire_groups_.size());
      group_start = position[i];
      tire_groups_.emplace_back();
      tire_group_seconds_.push_back(0.0);
      signal_chain_[size_t(group_start)].tire_group = group;
    }
    tire_groups_[size_t(group)].push_back(tire);
  }
  signal_chain_sources_.clear();
  for(shift::core::parameter::List* list : lists) {
    signal_chain_sources_.push_back(list);
  }
}

void shift::core::Context::EnsureSignalChain() {
  size_t k = 0;
  bool same = signal_chain_sources_.size() == active_sensors_.size() +
                                                active_controllers_.size() +
                                                active_force_modules_.size();
  auto check = [&](const shift::core::parameter::List* list) {
    same = same && signal_chain_sources_[k++] == list;
  };
  if(same) {
    for(auto sensor : active_sensors_) {
      check(sensor);
    }
    for(auto controller : active_controllers_) {
      check(controller);
    }
    for(auto force_module : active_force_modules_) {
      check(force_module);
    }
  }
  if(!same) {
    SortSignalChain();
  }
}

void shift::core::Context::LoadExactShapes() {
  bool cad = false;
  for(auto geometry : active_collision_geometry_) {
    cad = cad || dynamic_cast<collision_geometry::Cad*>(geometry);
  }
  if(!cad) {
    return;
  }
  std::map<const void*, std::shared_ptr<const collision_geometry::CadContactShape>>
    shapes;
  for(auto geometry : active_collision_geometry_) {
    const void* key = geometry->ExactShapeKey();
    auto found = shapes.find(key);
    if(found == shapes.end()) {
      found = shapes.insert({key, geometry->MakeExactShape()}).first;
    }
    geometry->SetExactShape(found->second);
  }
}

void shift::core::Context::LoadEnvironment() {
  environment::Environment* environment = get_environment();
  if(!environment) {
    return;
  }
  environment->Check();
  environment::Sky& sky = environment->get_sky();
  sky.set_path("");
  if(sky.get_type() == "hdri") {
    /* the sky only changes the look: draw the gradient sky if the image is
    missing */
    if(shift::core::utility::IsResourcePath(sky.get_filename())) {
      sky.set_path(sky.get_filename());
    } else {
      sky.set_path(FindFile(sky.get_filename(), sky.get_source()));
      if(sky.get_path().empty()) {
        SHIFT_WARNING("environment: sky: file " + sky.get_filename() +
                      " not found; drawn as a gradient sky");
      }
    }
  }
  if(environment::Stars* stars = environment->get_stars()) {
    // the stars only change the look: the sky is drawn without them if the
    // catalog is missing
    if(!stars->get_catalog().empty()) {
      stars->set_path(FindFile(stars->get_catalog(), stars->get_source()));
      if(stars->get_path().empty()) {
        SHIFT_WARNING("environment: stars: catalog " + stars->get_catalog() +
                      " not found; the sky is drawn without stars");
      }
    } else {
      // the catalog the build downloaded (assets/stars), or installed
      stars->set_path("");
      for(const char* path : {SHIFT_STAR_CATALOG,
                              SHIFT_INSTALLED_STAR_CATALOG}) {
        if(path[0] != '\0' && shift::core::utility::FileExists(path)) {
          stars->set_path(path);
          break;
        }
      }
      if(stars->get_path().empty()) {
        SHIFT_WARNING("environment: stars: the build has no star catalog "
                      "(meson option stars); the sky is drawn without stars");
      }
    }
  }
}

void shift::core::Context::PlaceScenery() {
  std::vector<const environment::Scenery*> placed;
  for(auto& scenery : get_scenery()) {
    scenery->Check();
    const std::string prefix = "scenery " + scenery->get_name() + ": ";
    const terrain::Basic* ground = nullptr;
    for(auto terrain : active_terrain_) {
      if(terrain->get_name() == scenery->get_terrain_name()) {
        ground = dynamic_cast<const terrain::Basic*>(terrain);
      }
    }
    if(!ground) {
      throw shift::core::Exception(prefix + "no active terrain named '" +
                                   scenery->get_terrain_name() + "'");
    }
    for(const auto& name : scenery->get_materials()) {
      bool found = false;
      for(const auto& material : get_surface_material_data()) {
        found = found || material->get_name() == name;
      }
      if(!found) {
        throw shift::core::Exception(prefix + "no surface material named '" +
                                     name + "'");
      }
    }
    std::vector<const environment::Scenery*> avoided;
    for(const auto& name : scenery->get_avoid()) {
      auto it = std::find_if(placed.begin(), placed.end(),
                             [&](const environment::Scenery* other) {
                               return other->get_name() == name;
                             });
      if(it == placed.end()) {
        throw shift::core::Exception(prefix + "avoids '" + name +
                                     "', which is not a scenery given "
                                     "before it");
      }
      avoided.push_back(*it);
    }
    scenery->Place(*ground, avoided);
    placed.push_back(scenery.get());
  }
}

void shift::core::Context::LoadSurfaceMaterials() {
  for(auto& material : get_surface_material_data()) {
    material->Check();
    /* the images only change the look: draw without one that is missing */
    auto find = [&](const std::string& name, const char* what) {
      if(name.empty()) {
        return std::string();
      }
      if(shift::core::utility::IsResourcePath(name)) {
        return name;
      }
      const std::string path = FindFile(name, material->get_source());
      if(path.empty()) {
        SHIFT_WARNING("surface material " + material->get_name() + ": " +
                      what + " " + name + " not found; drawn without it");
      }
      return path;
    };
    material->set_paths(
      find(material->get_texture_filename(), "texture"),
      find(material->get_normal_map_filename(), "normal map"),
      find(material->get_roughness_map_filename(), "roughness map"),
      find(material->get_height_map_filename(), "height map"));
  }
}

void shift::core::Context::LoadData() {
  ReportLoad("Loading controllers, bodies and force modules");
  for(auto& controller : active_controllers_) {
    controller->Load();
  }
  for(auto& body : active_articulated_bodies_) {
    body->Load();
  }
  for(auto& constraint : active_constraints_) {
    constraint->Load();
  }
  for(auto& force_module : active_force_modules_) {
    force_module->Load();
  }
  mesh_assets_.clear();
  const int geometry_count = static_cast<int>(active_geometry_.size());
  for(int i = 0; i < geometry_count; i++) {
    ReportLoad("Loading geometry", i, geometry_count);
    active_geometry_[i]->Load();
  }
  /* mass properties from the meshes, now that they are loaded */
  bool from_density = false;
  body::Base::MassCache mass_cache;
  for(auto list : {&active_articulated_bodies_, &active_free_bodies_}) {
    for(auto body : *list) {
      /* a flexible body's density is its finite element model's */
      if(body->get_density() > 0.0 && !body->get_elastic_count()) {
        body->ComputeMassFromGeometry(mass_cache);
        from_density = true;
      }
    }
  }
  if(from_density) {
    InitializeInertia();
    InitializeElasticBodies();
    for(auto body : free_bodies_) {
      body->SetupInertia();
    }
  }
  mesh_assets_.clear();
  for(auto& joint : active_joints_) {
    joint->Load();
  }
  for(auto& light : active_lights_) {
    light->Load();
  }
  for(auto& sensor : active_sensors_) {
    sensor->Load();
  }
  LoadSurfaceMaterials();
  const int terrain_count = static_cast<int>(active_terrain_.size());
  for(int i = 0; i < terrain_count; i++) {
    ReportLoad("Loading terrain", i, terrain_count);
    active_terrain_[i]->LoadAll();
  }
  ReportLoad("Placing scenery");
  PlaceScenery();
  LoadEnvironment();
  model_parameters_.Check();
  /* collision geometry is fitted to the mesh geometry loaded above */
  collision_geometry_prototypes_.clear();
  const int collision_count =
    static_cast<int>(active_collision_geometry_.size());
  for(int i = 0; i < collision_count; i++) {
    ReportLoad("Fitting collision geometry", i, collision_count);
    active_collision_geometry_[i]->Load();
  }
  ReportLoad("Loading exact shapes");
  LoadExactShapes();
}

void shift::core::Context::AddFloatingJoints() {
  /* index the articulated bodies; joints to other bodies (a free body, which
  may have no joints, see SetupFreeBodies) are left to the checks there */
  std::unordered_map<const shift::core::body::Base*, int> index;
  for(size_t i = 0; i < active_articulated_bodies_.size(); i++) {
    index[active_articulated_bodies_[i]] = static_cast<int>(i);
  }
  index[get_fixed_body()] = -1;
  std::vector<std::array<int, 2>> joint_bodies;
  for(auto& joint : active_joints_) {
    const auto parent = index.find(joint->get_parent_body());
    const auto child = index.find(joint->get_child_body());
    if(parent != index.end() && child != index.end()) {
      joint_bodies.push_back({parent->second, child->second});
    }
  }

  const std::vector<int> roots = shift::core::topology::FindFloatingRoots(
    static_cast<int>(active_articulated_bodies_.size()), joint_bodies);
  for(const int root : roots) {
    auto* body = active_articulated_bodies_[root];
    auto joint =
      shift::core::Factory<shift::core::joint::Base>::get()->Create("float");
    joint->set_name("_float_joint[" + std::to_string(joints_.size()) + "]");
    joint->set_type("float");
    joint->set_context(this);
    joint->Attach(get_fixed_body(), get_fixed_body()->get_origin(), body,
                  body->get_origin());
    SHIFT_INFO("No joints connect body '" + body->get_name() +
               "' to the fixed body; added floating joint '" +
               joint->get_name() + "' from the origin of fixed to its origin");
    active_joints_.push_back(joint.get());
    joints_.push_back(std::move(joint));
  }
}

void shift::core::Context::LevelOrderSort() {

  std::queue<shift::core::joint::Base*> queue;
  std::vector<shift::core::joint::Base*> joints;
  std::vector<shift::core::body::Base*> bodies;

  /* find joints attached to fixed body */
  auto it = active_joints_.begin();
  while(it != active_joints_.end()) {
    assert((*it)->get_parent_body() != nullptr);
    assert((*it)->get_child_body() != nullptr);
    if((*it)->get_parent_body() == get_fixed_body()) {
      (*it)->set_sense(1);
      (*it)->set_level(1);
      queue.push(*it);
      it = active_joints_.erase(it);
    } else if((*it)->get_child_body() == get_fixed_body()) {
      (*it)->set_sense(-1);
      (*it)->set_level(1);
      queue.push(*it);
      it = active_joints_.erase(it);
    } else {
      it++;
    }
  }

  while(!queue.empty()) {
    auto joint = queue.front();
    queue.pop();
    shift::core::body::Base* body = nullptr;
    if(joint->get_sense() == 1) {
      body = joint->get_child_body();
    } else if(joint->get_sense() == -1) {
      body = joint->get_parent_body();
    }
    joints.push_back(joint);
    assert(body);

    /* find any joints attached to joint's child body */
    it = active_joints_.begin();
    while(it != active_joints_.end()) {
      if((*it)->get_parent_body() == body) {
        (*it)->set_sense(1);
        (*it)->set_level(joint->get_level() + 1);
        queue.push(*it);
        it = active_joints_.erase(it);
      } else if((*it)->get_child_body() == body) {
        (*it)->set_sense(-1);
        (*it)->set_level(joint->get_level() + 1);
        queue.push(*it);
        it = active_joints_.erase(it);
      } else {
        it++;
      }
    }
  }

  active_joints_ = joints;
}

void shift::core::Context::ProcessVirtualBodies() {

  std::vector<shift::core::body::Base*> bodies(active_joints_.size());

  // clear system child body and frame pointers
  for(auto& joint : active_joints_) {
    joint->set_system_child_body(nullptr);
    joint->set_system_child_frame(nullptr);
  }

  chord_constraints_.clear();
  int j = 0;
  for(unsigned int i = 0; i < active_joints_.size(); i++) {

    bool found = false;
    auto body = active_joints_[i]->get_system_child_body();
    for(auto it = active_articulated_bodies_.begin();
        it < active_articulated_bodies_.end(); it++) {
      if(body == (*it)) {
        active_articulated_bodies_.erase(it);
        bodies[i] = body;
        found = true;
        break;
      }
    }

    if(!found) {
      auto constraint =
        shift::core::Factory<shift::core::constraint::Base>::get()->Create(
          "chord");

      shift::core::constraint::Chord* chord_constraint =
        dynamic_cast<shift::core::constraint::Chord*>(constraint.get());

      auto virtual_body =
        shift::core::Factory<shift::core::body::Base>::get()->Create("virtual");
      virtual_body->set_name("_virtual_body[" + std::to_string(j++) + "]");

      chord_constraint->set_parent_body(virtual_body.get());
      chord_constraint->set_parent_frame(virtual_body->get_origin());

      auto chord_joint = active_joints_[i];
      chord_constraint->set_child_body(chord_joint->get_system_child_body());
      chord_constraint->set_child_frame(chord_joint->get_system_child_frame());
      chord_constraint->set_original_parent_body(
        chord_joint->get_system_parent_body());
      chord_constraint->set_original_parent_frame(
        chord_joint->get_system_parent_frame());

      /* add virtual bodies and chord constraints to active lists */
      bodies[i] = virtual_body.get();

      active_constraints_.push_back(constraint.get());
      chord_constraints_.push_back(chord_constraint);

      active_joints_[i]->set_system_child_body(virtual_body.get());
      active_joints_[i]->set_system_child_frame(
        virtual_body.get()->get_origin());

      /* transfer ownership of smart pointers for virtual bodies and chord
       * constraints to `Context` data structure */
      bodies_.push_back(std::move(virtual_body));
      constraints_.push_back(std::move(constraint));
    }
  }

  active_articulated_bodies_ = bodies;
}

void shift::core::Context::ProcessPCL() {
  for(unsigned int i = 0; i < active_articulated_bodies_.size(); i++) {
    active_articulated_bodies_[i]->set_index(i);
  }
  pcl_.clear();
  pcl_.resize(active_joints_.size());
  for(unsigned int i = 0; i < active_joints_.size(); i++) {
    auto joint = active_joints_[i];
    auto parent_body = joint->get_system_parent_body();
    if(parent_body) {
      pcl_[i] = parent_body->get_index();
    } else {
      throw shift::core::Exception("Failed to find parent body of joint: " +
                                   joint->get_name());
    }
  }

#if SHIFT_LOG_LEVEL > 4
  {
    std::stringstream ss;
    ss << "pcl: ";
    for(auto i : pcl_) {
      ss << i << " ";
    }
    SHIFT_TRACE(ss.str());
  }
#endif
}

void shift::core::Context::ProcessLoopMembers() {
  std::vector<std::vector<int>> loop_members(chord_constraints_.size());
  std::vector<std::vector<int>> negative_loop_members(
    chord_constraints_.size());
  std::vector<std::vector<int>> positive_loop_members(
    chord_constraints_.size());
  for(unsigned int i = 0; i < chord_constraints_.size(); i++) {
    loop_members[i].clear();
    negative_loop_members[i].clear();
    positive_loop_members[i].clear();

    if(!chord_constraints_[i]->get_parent_body()) {
      throw shift::core::Exception("no parent body for chord constraint: " +
                                   std::to_string(i));
    }

    if(!chord_constraints_[i]->get_child_body()) {
      throw shift::core::Exception("no child body for chord constraint: " +
                                   std::to_string(i));
    }

    int positive = chord_constraints_[i]->get_parent_body()->get_index();
    int negative = chord_constraints_[i]->get_child_body()->get_index();

    SHIFT_TRACE("Procesing chord constraint " + std::to_string(i) +
                " with parent body: '" +
                chord_constraints_[i]->get_parent_body()->get_name() +
                "' and child body: '" +
                chord_constraints_[i]->get_child_body()->get_name() + "'");

    loop_members[i].push_back(negative);
    negative_loop_members[i].push_back(negative);
    loop_members[i].push_back(positive);
    positive_loop_members[i].push_back(positive);

    while(active_joints_[positive]->get_level() >
          active_joints_[negative]->get_level()) {
      positive = pcl_[positive];
      loop_members[i].push_back(positive);
      positive_loop_members[i].push_back(positive);
    }
    while(active_joints_[negative]->get_level() >
          active_joints_[positive]->get_level()) {
      negative = pcl_[negative];
      loop_members[i].push_back(negative);
      negative_loop_members[i].push_back(negative);
    }
    while(positive != negative) {
      negative = pcl_[negative];
      positive = pcl_[positive];
      loop_members[i].push_back(positive);
      positive_loop_members[i].push_back(positive);
      loop_members[i].push_back(negative);
      negative_loop_members[i].push_back(negative);
    }
    loop_members[i].pop_back();
    negative_loop_members[i].pop_back();
    positive_loop_members[i].pop_back();
  }

  /* sort loop members in monotonically increasing level order */
  for(unsigned int i = 0; i < chord_constraints_.size(); i++) {
    std::sort(loop_members[i].begin(), loop_members[i].end(), LevelOrder(this));
  }
  loop_members_ = loop_members;

  /* sort positive and negative loop member lists to follow master loop member
   * list ordering */
  negative_loop_members_.clear();
  positive_loop_members_.clear();
  negative_loop_members_.resize(chord_constraints_.size());
  positive_loop_members_.resize(chord_constraints_.size());
  for(unsigned int i = 0; i < chord_constraints_.size(); i++) {
    negative_loop_members_[i].clear();
    for(auto j : loop_members_[i]) {
      if(std::find(negative_loop_members[i].begin(),
                   negative_loop_members[i].end(),
                   j) != negative_loop_members[i].end()) {
        negative_loop_members_[i].push_back(j);
      }
      if(std::find(positive_loop_members[i].begin(),
                   positive_loop_members[i].end(),
                   j) != positive_loop_members[i].end()) {
        positive_loop_members_[i].push_back(j);
      }
    }
  }
}

void shift::core::Context::DetectSubstructures() {

  SHIFT_TRACE("Merging chord loops into substructures");

  if(chord_constraints_.size() > 0) {

    /* contains chord constraint indices */
    std::vector<std::vector<int>> substructures;

    /* create stack of all chord_constraint indices */
    std::list<int> chord_constraint_indices;
    for(unsigned int i = 0; i < chord_constraints_.size(); i++) {
      chord_constraint_indices.push_back(i);
    }

    /* p_01 is used to permute chord loops here */
    std::vector<int> p_01(chord_constraints_.size());
    std::vector<int> p_10(chord_constraints_.size());
    int current_loop_index = 0;

    while(!chord_constraint_indices.empty()) {
      std::vector<int> substructure;
      int chord_constraint_index = chord_constraint_indices.front();
      chord_constraint_indices.pop_front();

      substructure.push_back(chord_constraint_index);
      p_01[current_loop_index++] = chord_constraint_index;

      /* append first substructure to list of substructures */
      /* merge every remaining loop that shares a joint with the
      substructure; repeat until a pass merges nothing, since a merged loop
      can overlap loops already passed over */
      int merge_count = 1;
      while(merge_count != 0) {
        merge_count = 0;
        auto it = chord_constraint_indices.begin();
        while(it != chord_constraint_indices.end()) {
          /* base node of substructure */
          /* loops that share a joint have base nodes on one path to the
          fixed body, either one above the other */
          int base_node = loop_members_[substructure[0]][0];
          int candidate_base_node = loop_members_[(*it)][0];
          if(shift::core::topology::InPath(pcl_, candidate_base_node,
                                           base_node) ||
             shift::core::topology::InPath(pcl_, base_node,
                                           candidate_base_node)) {
            for(auto loop_index : substructure) {
              for(auto loop_member = loop_members_[loop_index].begin() + 1;
                  loop_member < loop_members_[loop_index].end();
                  ++loop_member) {
                for(auto merge_candidate_member =
                      loop_members_[(*it)].begin() + 1;
                    merge_candidate_member < loop_members_[(*it)].end();
                    ++merge_candidate_member) {
                  if(*loop_member == *merge_candidate_member) {
                    substructure.push_back(*it);
                    p_01[current_loop_index++] = (*it);
                    merge_count++;
                    it = chord_constraint_indices.erase(it);
                    goto endLoopMerge;
                  }
                }
              }
            }
          }
          it++;
        endLoopMerge:
          (void)0;
        }
      }
      substructures.push_back(substructure);
    }

#if SHIFT_LOG_LEVEL > 4
    {
      std::stringstream ss;
      ss << "loop members: \n";
      int k = 0;
      for(auto& loop : loop_members_) {
        ss << "  [" << k++ << "]: ";
        for(auto& member : loop) {
          if(member < 0) {
            ss << "fixed ";
          } else {
            ss << active_joints_[member]->get_name()[0] << " ";
          }
        }
        ss << std::endl;
      }
      SHIFT_TRACE(ss.str());
    }
#endif

#if SHIFT_LOG_LEVEL > 4
    {
      std::stringstream ss;
      ss << "Substructure chord loop members:\n";
      int k = 0;
      for(auto sub : substructures) {
        ss << "  substructure [" << k++ << "]: ";
        for(auto i : sub) {
          ss << i << " ";
        }
        ss << std::endl;
      }
      SHIFT_TRACE(ss.str());
    }
#endif

    // sort loops of each substructure in monotonically increasing level order
    for(auto& substructure : substructures) {
      std::sort(substructure.begin(), substructure.end(),
                SubstructureLoopLevelOrder(this, loop_members_));
    }

#if SHIFT_LOG_LEVEL > 4
    {
      std::stringstream ss;
      ss << "Substructure members after sorting loops in monotonically "
         << "level increasing order:\n";
      int k = 0;
      for(auto sub : substructures) {
        ss << "  substructure [" << k++ << "]: ";
        for(auto i : sub) {
          ss << i << " ";
        }
        ss << std::endl;
      }
      SHIFT_TRACE(ss.str());
    }
#endif

    // sort substructures in monotonically level increasing order
    std::sort(substructures.begin(), substructures.end(),
              SubstructureLevelOrder(this, loop_members_));

#if SHIFT_LOG_LEVEL > 4
    {
      std::stringstream ss;
      ss << "Substructures after sorting substructures in monotonically "
         << "level increasing order:\n";
      int k = 0;
      for(auto& sub : substructures) {
        ss << "  substructure [" << k++ << "]: ";
        for(auto& i : sub) {
          ss << i << " ";
        }
        ss << std::endl;
      }
      SHIFT_TRACE(ss.str());
    }
#endif

    substructure_indices_ = substructures;

    substructure_members_.clear();
    substructure_members_.resize(substructures.size());
    for(unsigned int i = 0; i < substructures.size(); i++) {
      for(auto loop_index : substructures[i]) {
        for(auto loop_member : loop_members_[loop_index]) {
          substructure_members_[i].push_back(loop_member);
        }
      }

      /* remove duplicate entries */
      std::sort(substructure_members_[i].begin(),
                substructure_members_[i].end());
      substructure_members_[i].erase(unique(substructure_members_[i].begin(),
                                            substructure_members_[i].end()),
                                     substructure_members_[i].end());

      /* sort substructure members in level increasing order */
      std::sort(substructure_members_[i].begin(),
                substructure_members_[i].end(), LevelOrder(this));
    }

#if SHIFT_LOG_LEVEL > 4
    {
      std::stringstream ss;
      ss << "Substructure members:\n";
      int k = 0;
      for(auto& sub : substructure_members_) {
        ss << "  [" << k++ << "]: ";
        for(auto& i : sub) {
          if(i < 0) {
            ss << "fixed ";
          } else {
            ss << active_joints_[i]->get_name()[0] << " ";
          }
        }
        ss << std::endl;
      }
      SHIFT_TRACE(ss.str());
    }
#endif

    /* reorder loops */

    /* reorder loop members to follow substructure ordering */
    std::vector<std::vector<int>> loop_members;
    std::vector<std::vector<int>> negative_loop_members;
    std::vector<std::vector<int>> positive_loop_members;
    std::vector<shift::core::constraint::Chord*> chord_constraints;

    for(auto substructure : substructures) {
      for(auto loop : substructure) {
        loop_members.push_back(loop_members_[loop]);
        negative_loop_members.push_back(negative_loop_members_[loop]);
        positive_loop_members.push_back(positive_loop_members_[loop]);
        chord_constraints.push_back(chord_constraints_[loop]);
      }
    }

    loop_members_ = loop_members;
    negative_loop_members_ = negative_loop_members;
    positive_loop_members_ = positive_loop_members;
    chord_constraints_ = chord_constraints;

#if SHIFT_LOG_LEVEL > 4
    {
      std::stringstream ss;
      ss << "Loop members:\n";
      ss << "  all loop members:\n";
      int k = 0;
      for(auto& loop : loop_members_) {
        ss << "    [" << k++ << "]: ";
        for(auto& i : loop) {
          if(i < 0) {
            ss << "fixed ";
          } else {
            ss << active_joints_[i]->get_name()[0] << " ";
          }
        }
        ss << std::endl;
      }

      ss << "  negative loop members:\n";
      k = 0;
      for(auto& loop : negative_loop_members_) {
        ss << "    [" << k++ << "]: ";
        for(auto& i : loop) {
          ss << active_joints_[i]->get_name()[0] << " ";
        }
        ss << std::endl;
      }

      ss << "  positive loop members:\n";
      k = 0;
      for(auto& loop : positive_loop_members_) {
        ss << "    [" << k++ << "]: ";
        for(auto& i : loop) {
          if(i < 0) {
            ss << "fixed ";
          } else {
            ss << active_joints_[i]->get_name()[0] << " ";
          }
        }
        ss << std::endl;
      }
      SHIFT_TRACE(ss.str());
    }
#endif

    /* substructure body joint reorder */
    // sort substructures in monotonically increasing level order by base node
    // reorder bodies and joints according to substructure assignments
    // create a short list of indices that are either not in any
    // substructure or are the head of a substructure; the short list
    // may contain the fixed body
    std::list<int> short_list;
    for(int i = -1; i < (int)active_joints_.size(); i++) {
      if(shift::core::topology::IsSubstructureHead(i, substructure_members_) ||
         !shift::core::topology::IsSubstructureMember(i,
                                                      substructure_members_)) {
        short_list.push_back(i);
      }
    }

#if SHIFT_LOG_LEVEL > 4
    {
      std::stringstream ss;
      ss << "short list: ";
      for(auto& i : short_list) {
        if(i < 0) {
          ss << "fixed ";
        } else {
          ss << active_joints_[i]->get_name()[0] << " ";
        }
      }
      SHIFT_TRACE(ss.str());
    }
#endif

    /* expand short list */
    std::list<int> expanded_list;
    unsigned int j = 0;

    while(!short_list.empty()) {
      int value = short_list.front();
      short_list.pop_front();

      if(std::find(expanded_list.begin(), expanded_list.end(), value) ==
         expanded_list.end()) {
        expanded_list.push_back(value);
      }

      /*
        if `value` is head of a substructure, append substructure members only
        if they are not already in the list,

        check to make sure that j is less than total number of substructures

        multiple substructures may be found at the same level, so
        increment through all substructures to find all of them
      */
      while(j < substructure_members_.size() &&
            value == substructure_members_[j][0]) {
        for(unsigned int k = 1; k < substructure_members_[j].size(); k++) {
          /* append substructure members only if they are not already in
          the list */
          if(std::find(expanded_list.begin(), expanded_list.end(),
                       substructure_members_[j][k]) == expanded_list.end()) {
            expanded_list.push_back(substructure_members_[j][k]);
          }
        }
        j++;
      }
    }

    std::vector<int> expanded_array{std::begin(expanded_list),
                                    std::end(expanded_list)};

#if SHIFT_LOG_LEVEL > 4
    {
      std::stringstream ss;
      ss << "expanded array: ";
      for(auto& i : expanded_array) {
        if(i < 0) {
          ss << "fixed ";
        } else {
          ss << active_joints_[i]->get_name()[0] << " ";
        }
      }
      SHIFT_TRACE(ss.str());
    }
#endif

    /* verify that all joints were added to the expanded array */
    bool found = true;
    for(unsigned int i = 0; i < active_joints_.size(); i++) {
      found = false;
      for(auto j : expanded_array) {
        if((int)i == j) {
          found = true;
        }
      }
      if(!found) {
        SHIFT_FATAL(active_articulated_bodies_[i]->get_name() + " not found!");
      }
    }
    if(!found) {
      throw shift::core::Exception("Articulated body not found");
    }

    /* reorder bodies, joints and levels */
    std::vector<shift::core::joint::Base*> active_joints(active_joints_.size());
    std::vector<shift::core::body::Base*> active_bodies(
      active_articulated_bodies_.size());

    /* initialize permutation arrays to permute bodies and joints from order
     * originally loaded (p0) to order dictated by kinematic substructuring
     * algorithm, previous p_01 was used to permute chord constraints, here
     * we resize the vector to allow resuing it to permute bodies and joints */
    p_01.clear();
    p_01.resize(active_joints_.size());
    p_10.clear();
    p_10.resize(active_joints_.size());

    j = 0;
    for(auto& i : expanded_array) {
      if(i != -1) {
        p_01[j] = i;
        active_joints[j] = active_joints_[i];
        active_bodies[j] = active_articulated_bodies_[i];
        active_bodies[j]->set_index(j);
        j++;
      }
    }
    active_joints_ = active_joints;
    active_articulated_bodies_ = active_bodies;

#if SHIFT_LOG_LEVEL > 4
    {
      std::stringstream ss;
      ss << "reordered joints: ";
      for(auto& joint : active_joints_) {
        ss << joint->get_name()[0] << " ";
      }
      SHIFT_TRACE(ss.str());
    }
#endif

    shift::core::topology::SetInversePermutation(p_01, p_10);

    // convert loop members from permutation order 0 to 1
    for(auto& loop : loop_members_) {
      for(auto& i : loop) {
        if(i > -1) {
          i = p_10[i];
        }
      }
    }

    for(auto& loop : negative_loop_members_) {
      for(auto& i : loop) {
        if(i > -1) {
          i = p_10[i];
        }
      }
    }

    for(auto& loop : positive_loop_members_) {
      for(auto& i : loop) {
        if(i > -1) {
          i = p_10[i];
        }
      }
    }

    for(auto& substructure : substructure_members_) {
      for(auto& i : substructure) {
        if(i > -1) {
          i = p_10[i];
        }
      }
    }

#if SHIFT_LOG_LEVEL > 4
    {
      std::stringstream ss;
      ss << "active joints after sorting: ";
      for(auto& joint : active_joints_) {
        ss << joint->get_name()[0] << " ";
      }
      SHIFT_TRACE(ss.str());
    }
#endif

#if SHIFT_LOG_LEVEL > 4
    {
      std::stringstream ss;
      ss << "substructures:\n";
      ss << "  all loops:\n";
      int k = 0;
      for(auto& loop : loop_members_) {
        ss << "    [" << k++ << "]: ";
        for(auto& i : loop) {
          if(i < 0) {
            ss << "fixed ";
          } else {
            ss << active_joints_[i]->get_name()[0] << " ";
          }
        }
        ss << std::endl;
      }

      ss << "  negative loops:\n";
      k = 0;
      for(auto& loop : negative_loop_members_) {
        ss << "    [" << k++ << "]: ";
        for(auto& i : loop) {
          if(i < 0) {
            ss << "fixed ";
          } else {
            ss << active_joints_[i]->get_name()[0] << " ";
          }
        }
        ss << std::endl;
      }

      ss << "  positive loops:\n";
      k = 0;
      for(auto& loop : positive_loop_members_) {
        ss << "    [" << k++ << "]: ";
        for(auto& i : loop) {
          if(i < 0) {
            ss << "fixed ";
          } else {
            ss << active_joints_[i]->get_name()[0] << " ";
          }
        }
        ss << std::endl;
      }

      ss << "  substructures:\n";
      k = 0;
      for(auto& substructure : substructure_members_) {
        ss << "    [" << k++ << "]: ";
        for(auto& i : substructure) {
          if(i < 0) {
            ss << "fixed ";
          } else {
            ss << active_joints_[i]->get_name()[0] << " ";
          }
        }
        ss << std::endl;
      }
      SHIFT_TRACE(ss.str());
    }
#endif
  }
}

unsigned int shift::core::Context::get_q_count() {
  return q_count_;
}

unsigned int shift::core::Context::get_dq_count() {
  return dq_count_;
}

/*!
\brief compress any frames on child body attached to parent body by
series of one or more rigid joints
*/
void shift::core::Context::CompressRigidJoints(
  int i, // current body Index and parent joint index
  unsigned int& operation_count) {

  ksl_SE3_t D;
  ksl_SE3_setIdentity(&D);

  int j = i;
  auto parent_joint = active_joints_[i];
  /* the frame the chain of rigid joints hangs from: the reference frame of
  the parent body of its topmost rigid joint, or the node of a flexible body
  it is attached at; D is the displacement with respect to it */
  auto reference_body = parent_joint->get_system_parent_body();
  shift::core::Frame* reference_frame = reference_body->get_reference_frame();

  // D_p_01: transformation from proximal frame 0 to distal frame 1 on parent
  // body p
  // D_pc: relative transformation across rigid joint
  // D_c_01: transformation from proximal frame 0 to distal frame 1 on child
  // body c

  while(!IsTreeEntry(j)) { // rigid joint
    // D = D_p1_c0 * D
    ksl_SE3_t temp;
    ksl_SE3_t D_p1_c0 = parent_joint->get_transform();
    // ksl_SE3_print(stdout, &D_p1_c0, "  D_p1_c0: ");
    ksl_product_dd(&D_p1_c0, &D, &temp);
    ksl_SE3_copy(&temp, &D);
    reference_body = parent_joint->get_system_parent_body();

    /* a chain attached at a node of a flexible body hangs from the node */
    auto parent_frame = parent_joint->get_system_parent_frame();
    if(GetNodeSlot(parent_frame) > -1) {
      reference_frame = parent_frame;
      break;
    }

    // D = D_p0_p1 * D_p1_c0
    // D <- D_p0_c0
    ksl_product_dd(parent_frame->get_d_wrt_reference(), &D, &temp);
    ksl_SE3_copy(&temp, &D);
    reference_frame = reference_body->get_reference_frame();

    j = pcl_[j];
    if(j == -1) {
      break;
    }
    parent_joint = active_joints_[j];
  }

  if(!IsTreeEntry(i)) {
    // std::cout << "processing joint: " << joint->get_name() << std::endl;
    auto child_body = active_articulated_bodies_[i];
    /* its frames that are not in the tree, e.g. the origin of a body with
    no joints below it, are placed from this (get_body_origin_pose) */
    rigid_placements_[child_body] = {reference_frame->get_index(), D};

    // ksl_SE3_print(stdout, &D, "  D_p0_c0: ");

    for(auto& frame : child_body->get_frames()) {
      // std::cout << child_body->get_name() << ": " << frame.name() <<
      // std::endl;

      // d_wrt_reference = d_wrt_reference * d_wrt_reference_child
      ksl_SE3_t D_p0_c1;
      ksl_product_dd(&D, frame->get_d_wrt_reference(), &D_p0_c1);

      // ksl_SE3_print(stdout, &D_p0_c1, "  D_p0_c1: ");

      if(frame->is_in_tree() && reference_body != get_fixed_body()) {
        // std::cout << "intree && parent_body!= fixedBody: processing frame: "
        //           << child_body->get_name() << ": " << frame.name() <<
        //           std::endl;

        ksl_SE3_copy(&D_p0_c1, &d_wrt_reference_[frame->get_index()]);

        dhva_offsets_[operation_count].parent.d = reference_frame->get_index();
        dhva_offsets_[operation_count].child.d = frame->get_index();
        dhva_offsets_[operation_count].q = frame->get_index();

        d_fptr_[operation_count] = shift::core::joint::rigid_dh;
        dh_fptr_[operation_count] = shift::core::joint::rigid_dh;
        dhva_fptr_[operation_count] = shift::core::joint::rigid_dhva;
        operation_count++;
      } else if(frame->is_in_tree()) {
        // std::cout << "processing frame: " << child_body->get_name() << ": "
        //           << frame.name() << std::endl;

        // ksl_SE3_print(stdout, frame->get_d_wrt_reference(), "d_wrt_reference:
        // ");
        ksl_SE3_copy(&D_p0_c1, &d_wrt_reference_[frame->get_index()]);

        // ksl_SE3_print(
        //   stdout,
        //   dhva_.d +
        //   parent_joint->get_system_parent_body()->get_reference_frame()->get_index(),
        //   " d_parent: ");

        ksl_product_dd(&dhva_.d[reference_frame->get_index()], &D_p0_c1,
                       &dhva_.d[frame->get_index()]);
        // ksl_SE3_print(stdout, dhva_.d + frame->get_index(), "  d_absolute:
        // ");
      }
    }
  }
}

void shift::core::Context::AllocateRunTimeArrays() {
  unsigned int dc_count = 0;
  q_count_ = 0;
  dq_count_ = 0;
  unsigned int data_count = 0;
  non_rigid_joint_count_ = 0;
  for(unsigned int i = 0; i < active_joints_.size(); i++) {
    auto& joint = active_joints_[i];
    dc_count += joint->get_dc_count();
    /* the elastic coordinates of a flexible body follow those of its parent
    joint */
    const unsigned int elastic_count = GetElasticCount(i);
    q_count_ += joint->get_q_count() + elastic_count;
    dq_count_ += joint->get_dq_count() + elastic_count;
    data_count += joint->get_data_count();
    if(IsTreeEntry(i)) {
      non_rigid_joint_count_++;
    }
  }
  CheckElasticBodies();

  /* the node slots of the flexible bodies are entries of the compressed tree
  with no coordinates; their indices follow their body's (below) */
  node_slots_.clear();
  unsigned int he_count = 0;
  unsigned int slide_count = 0;
  for(unsigned int i = 0; i < active_joints_.size(); i++) {
    auto body = active_articulated_bodies_[i];
    const unsigned int elastic_count = body->get_elastic_count();
    if(!elastic_count) {
      continue;
    }
    for(unsigned int k = 0; k < body->get_node_count(); k++) {
      topology::NodeSlot slot;
      slot.body = body;
      slot.frame = body->get_node_frame(k);
      slot.node = k;
      slot.he_offset = (int)he_count;
      if(!slot.frame) {
        const std::string message = "Flexible body '" + body->get_name() +
                                    "' gives no frame for node " +
                                    std::to_string(k);
        SHIFT_ERROR(message);
        throw shift::core::Exception(message);
      }
      /* a sliding node follows the coordinate of the prismatic joint that
      slides through the body from it */
      if(body->is_sliding_node(k)) {
        for(auto& joint : active_joints_) {
          if(joint->get_system_parent_frame() == slot.frame &&
             dynamic_cast<shift::core::joint::Prismatic*>(joint)) {
            slot.slide_joint = joint;
            slot.slide_sense = joint->get_sense() >= 0 ? 1.0 : -1.0;
          }
        }
        if(!slot.slide_joint) {
          const std::string message =
            "Flexible body '" + body->get_name() + "': its sliding node '" +
            slot.frame->get_name() +
            "' is not the parent frame of a prismatic joint";
          SHIFT_ERROR(message);
          throw shift::core::Exception(message);
        }
        slot.slide_offset = (int)slide_count;
        slide_count += 2;
      }
      node_slots_.push_back(slot);
      he_count += elastic_count;
    }
  }
  non_rigid_joint_count_ += node_slots_.size();

  dhva_ = shift::core::topology::DHVA(frames_in_tree_.size(), dc_count,
                                      dq_count_, non_rigid_joint_count_);
  dhva_.free.Resize(free_bodies_.size());
  dhva_.he.assign(he_count, ksl_screw(0.0, 0.0, 0.0, 0.0, 0.0, 0.0));
  dhva_.slide.assign(slide_count, ksl_screw(0.0, 0.0, 0.0, 0.0, 0.0, 0.0));
  dhva_.dq.assign(HasElasticBodies() ? dq_count_ : 0, 0.0);

  // std::cout << "q_count: " << q_count_ << std::endl;
  // std::cout << "dq_count: " << dq_count_ << std::endl;
  // std::cout << "dc_count: " << dc_count << std::endl;

  // std::cout << "d_wrt_reference_.size(): " << frames_in_tree_.size() <<
  // std::endl;

  d_wrt_reference_.resize(frames_in_tree_.size());
  std::fill(d_wrt_reference_.begin(), d_wrt_reference_.end(),
            ksl_SE3_identity());

  d_reference_frames_.clear();
  d_reference_frames_.resize(non_rigid_joint_count_);

  dcq_.resize(dc_count);
  std::fill(dcq_.begin(), dcq_.end(), 0);

  joint_data_.resize(data_count);
  std::fill(joint_data_.begin(), joint_data_.end(), 0);

  q_copy_.resize(q_count_);
  std::fill(q_copy_.begin(), q_copy_.end(), 0);

  q_.resize(q_count_ + dq_count_ + free_state_count_);
  std::fill(q_.begin(), q_.end(), 0);

  dq_ = q_.data() + q_count_;

  delta_q_.resize(dq_count_);
  std::fill(delta_q_.begin(), delta_q_.end(), 0);

  ddq_.resize(dq_count_);
  std::fill(ddq_.begin(), ddq_.end(), 0);

  f_.resize(dq_count_);
  std::fill(f_.begin(), f_.end(), 0);

  /* bodies are in level increasing order, so the parent of a body attached
  by a rigid joint has its index already: the body moves with its parent and
  shares its velocities (-1 is the fixed body) */
  unsigned int i = 0;
  for(unsigned int b = 0; b < active_articulated_bodies_.size(); b++) {
    auto body = active_articulated_bodies_[b];
    auto joint = body->get_parent_joint();
    if(joint && IsTreeEntry(b)) {
      body->set_va_index(i++);
      /* the node slots of a flexible body follow it */
      for(auto& slot : node_slots_) {
        if(slot.body == body) {
          slot.index = (int)i++;
        }
      }
    } else if(joint && joint->get_system_parent_body()) {
      /* attached by a rigid joint: it moves with its parent's entry, or with
      the node slot it is attached at */
      body->set_va_index(GetJointParentVaIndex(active_joints_[b]));
    } else {
      body->set_va_index(-1);
    }
  }
  node_slot_at_va_.assign(non_rigid_joint_count_, -1);
  for(size_t k = 0; k < node_slots_.size(); k++) {
    node_slot_at_va_[size_t(node_slots_[k].index)] = (int)k;
  }

  // get operations count
  unsigned int operation_count = 0;
  for(unsigned int i = 0; i < active_joints_.size(); i++) {
    int j = i;
    auto joint = active_joints_[j];
    bool rigid_connection_to_fixed_frame = false;
    while(!IsTreeEntry(j)) { // rigid joint
      j = pcl_[j];
      if(j == -1) {
        // std::cout << "rigid connection to fixed frame found: ";
        // std::cout << joint->get_name() << std::endl;
        rigid_connection_to_fixed_frame = true;
        break;
      }
    }

    if(!rigid_connection_to_fixed_frame) {
      auto body = joint->get_system_child_body();
      operation_count += body->get_frame_in_tree_count();
    }
  }

  dhva_offsets_.clear();
  dhva_offsets_.resize(operation_count);
  for(auto& offset : dhva_offsets_) {
    offset.q = -1;
    offset.dq = -1;
    offset.data = -1;
    offset.parent.d = -1;
    offset.parent.v = -1;
    offset.child.d = -1;
    offset.child.v = -1;
  }

  d_fptr_.clear();
  d_fptr_.resize(operation_count);

  dh_fptr_.clear();
  dh_fptr_.resize(operation_count);

  dhva_fptr_.clear();
  dhva_fptr_.resize(operation_count);

  int q_offset = 0;
  int dq_offset = 0;
  int dc_offset = 0;
  int data_offset = 0;
  for(unsigned int i = 0; i < active_joints_.size(); i++) {
    auto& joint = active_joints_[i];
    joint->set_q_index(q_offset);
    joint->set_dq_index(dq_offset);
    joint->set_dc_index(dc_offset);
    joint->set_data_index(data_offset);
    /* constant data of the joint, e.g. an axis that is not x, y or z, read
    by its kernels at offsets.data */
    if(const double* data = joint->get_data()) {
      std::copy(data, data + joint->get_data_count(),
                joint_data_.begin() + data_offset);
    }
    q_offset += joint->get_q_count();
    dq_offset += joint->get_dq_count();
    dc_offset += joint->get_dc_count();
    data_offset += joint->get_data_count();

    /* the child body's elastic coordinates, right after the joint's */
    auto body = active_articulated_bodies_[i];
    const unsigned int elastic_count = body->get_elastic_count();
    body->set_elastic_q_index(elastic_count ? (int)q_offset : -1);
    body->set_elastic_dq_index(elastic_count ? (int)dq_offset : -1);
    q_offset += elastic_count;
    dq_offset += elastic_count;
  }

  /* one time update of frames on fixed body */
  // std::cout << "updating frames on fixed body" << std::endl;
  for(auto& frame : get_fixed_body()->get_frames()) {
    frame->set_parent_body(get_fixed_body());
    assert(frame->get_parent_body());
    // std::cout << frame->get_parent_body()->get_name() << std::endl;
    if(!frame->is_reference()) {
      // std::cout << frame->get_name() << std::endl;
      assert(frame->get_parent_body());
      // std::cout << "[" << frame.index() << "]: " <<
      // frame.parent_body()->get_name()
      //           << ":" << frame.name() << std::endl;
      ksl_SE3_copy(frame->get_d_wrt_reference(), &dhva_.d[frame->get_index()]);
      ksl_SE3_copy(frame->get_d_wrt_reference(),
                   &d_wrt_reference_[frame->get_index()]);
      // ksl_SE3_print(stdout, dhva_.d + frame.index());
    }
  }

  operation_count = 0;
  rigid_placements_.clear();
  for(unsigned int i = 0; i < active_joints_.size(); i++) {
    auto& joint = active_joints_[i];
    auto parent_frame = joint->get_system_parent_frame();
    auto child_body = active_articulated_bodies_[i];
    auto child_frame = child_body->get_reference_frame();

    if(IsTreeEntry(i)) {
      if(joint->get_dc_count()) {
        dcq_[joint->get_dc_index()] = joint->get_q_index();
        dhva_offsets_[operation_count].dc = joint->get_dc_index() * 2;
      } else if(joint->get_q_count()) {
        dhva_offsets_[operation_count].q = joint->get_q_index();
      } else {
        /* a flexible body on a rigid joint: its reference frame is placed
        from the parent frame by the joint's constant displacement, kept in
        d_wrt_reference_ at the child frame */
        ksl_SE3_t D_ij = joint->get_transform();
        if(!child_frame->is_reference()) {
          ksl_SE3_t temp;
          ksl_SE3_copy(&D_ij, &temp);
          ksl_product_ddinv(&temp, child_frame->get_d_wrt_reference(), &D_ij);
        }
        ksl_SE3_copy(&D_ij, &d_wrt_reference_[child_frame->get_index()]);
        dhva_offsets_[operation_count].q = child_frame->get_index();
      }

      dhva_offsets_[operation_count].parent.d = parent_frame->get_index();
      dhva_offsets_[operation_count].child.d = child_frame->get_index();

      /* a joint at a node of a flexible body moves with the node slot */
      dhva_offsets_[operation_count].parent.v = GetJointParentVaIndex(joint);
      dhva_offsets_[operation_count].child.v = child_body->get_va_index();
      dhva_offsets_[operation_count].dq = joint->get_dq_index();
      dhva_offsets_[operation_count].data = joint->get_data_index();

      const int parent_slot = GetNodeSlot(joint->get_system_parent_frame());
      if(joint->get_q_count() && parent_slot > -1 &&
         node_slots_[parent_slot].slide_joint == joint) {
        /* sliding through a flexible body: the joint's operations, then the
        screw and acceleration of the sliding */
        auto& slot = node_slots_[parent_slot];
        slot.slide_q = (int)joint->get_q_index();
        slot.slide_dq = (int)joint->get_dq_index();
        slot.joint_dh = joint->DHfptr();
        slot.joint_dhva = joint->DHVAfptr();
        d_fptr_[operation_count] = joint->Dfptr();
        dh_fptr_[operation_count] = shift::core::body::SlidingJointDh;
        dhva_fptr_[operation_count] = shift::core::body::SlidingJointDhva;
      } else if(joint->get_q_count()) {
        d_fptr_[operation_count] = joint->Dfptr();
        dh_fptr_[operation_count] = joint->DHfptr();
        dhva_fptr_[operation_count] = joint->DHVAfptr();
      } else {
        d_fptr_[operation_count] = shift::core::body::RigidEntryD;
        dh_fptr_[operation_count] = shift::core::body::RigidEntryD;
        dhva_fptr_[operation_count] = shift::core::body::RigidEntryDhva;
      }
      operation_count++;

      auto reference_frame = child_body->get_reference_frame();
      // std::cout << "reference_frame: " <<
      // reference_frame->get_parent_body()->get_name()
      //           << ":" << reference_frame->get_name() << std::endl;
      for(auto& frame : child_body->get_frames()) {
        /*!
          @TODO add logic to detect if transformation has zero entries
          and use appropriate sparse function evaluation
          for now, all function pointers are assigned as general SE3
          displacements
        */
        const int slot_index = GetNodeSlot(frame.get());
        if(!frame->is_reference() && frame->is_in_tree() && slot_index > -1) {
          /* a node of a flexible body follows the body's deformation */
          const auto& slot = node_slots_[slot_index];
          d_fptr_[operation_count] = shift::core::body::NodeD;
          dh_fptr_[operation_count] = shift::core::body::NodeDh;
          dhva_fptr_[operation_count] = shift::core::body::NodeDhva;
          dhva_offsets_[operation_count].parent.d =
            reference_frame->get_index();
          dhva_offsets_[operation_count].child.d = frame->get_index();
          dhva_offsets_[operation_count].parent.v = child_body->get_va_index();
          dhva_offsets_[operation_count].child.v = slot.index;
          dhva_offsets_[operation_count].q = child_body->get_elastic_q_index();
          dhva_offsets_[operation_count].dq =
            child_body->get_elastic_dq_index();
          dhva_offsets_[operation_count].data = slot_index;
          ksl_SE3_copy(frame->get_d_wrt_reference(),
                       &d_wrt_reference_[frame->get_index()]);
          operation_count++;
        } else if(!frame->is_reference() && frame->is_in_tree()) {
          d_fptr_[operation_count] = shift::core::joint::rigid_dh;
          dh_fptr_[operation_count] = shift::core::joint::rigid_dh;
          dhva_fptr_[operation_count] = shift::core::joint::rigid_dhva;
          dhva_offsets_[operation_count].parent.d =
            reference_frame->get_index();
          dhva_offsets_[operation_count].child.d = frame->get_index();
          dhva_offsets_[operation_count].q = frame->get_index();
          // std::cout << "  processing child frame[" << frame.index()
          //           << "]: " << frame.name() << std::endl;
          // ksl_SE3_print(stdout, frame.get_d_wrt_reference(), "
          // d_wrt_reference:
          // ");
          ksl_SE3_copy(frame->get_d_wrt_reference(),
                       &d_wrt_reference_[frame->get_index()]);
          operation_count++;
        }
      }
    } else {
      CompressRigidJoints(i, operation_count);
    }
  }

  // std::cout << "operation_count: " << operation_count << std::endl;
  joint_dof_.resize(active_joints_.size());

  // std::cout << "d_reference_frames: ";
  size_t j = 0;
  for(size_t i = 0; i < active_joints_.size(); i++) {
    if(IsTreeEntry(i)) {
      d_reference_frames_[j++] =
        active_articulated_bodies_[i]->get_reference_frame()->get_index();
      /* a node slot's frame is its node */
      for(auto& slot : node_slots_) {
        if(slot.body == active_articulated_bodies_[i]) {
          d_reference_frames_[j++] = slot.frame->get_index();
        }
      }
      // std::cout <<
      // active_articulated_bodies_[i]->get_reference_frame()->get_index()
      //           << " ";
    }
  }
  // std::cout << std::endl;
}

void shift::core::Context::UpdateDC(shift::core::topology::DHVA& dhva,
                                    const double* __restrict__ q) {
  for(unsigned int i = 0; i < dcq_.size(); i++) {
    ksl_dc(q[dcq_[i]], &dhva.dc[i * 2]);
  }
}

void shift::core::Context::UpdateD() {
  UpdateD(dhva_, q_.data());
}

void shift::core::Context::UpdateD(const double* q) {
  UpdateD(dhva_, q);
}

void shift::core::Context::UpdateD(shift::core::topology::DHVA& dhva,
                                   const double* __restrict__ q) {
  UpdateDC(dhva, q);
  for(unsigned int i = 0; i < d_fptr_.size(); i++) {
    (d_fptr_[i])(*this, dhva, dhva_offsets_[i], q);
  }
}

void shift::core::Context::UpdateDH() {
  UpdateDH(dhva_, q_.data());
}

void shift::core::Context::UpdateDH(const double* q) {
  UpdateDH(dhva_, q);
}

void shift::core::Context::UpdateDH(shift::core::topology::DHVA& dhva,
                                    const double* __restrict__ q) {
  UpdateDC(dhva, q);
  // std::cout << "UpdateDH()" << std::endl;
  for(unsigned int i = 0; i < dh_fptr_.size(); i++) {
    // auto parent_frame = frames_in_tree_[dhva_offsets_[i].parent.d];
    // auto child_frame = frames_in_tree_[dhva_offsets_[i].child.d];
    // std::cout << "  [" << i
    //           << "] d_parent: " <<
    //           parent_frame->get_parent_body()->get_name()
    //           << ": "
    //           << parent_frame->get_name() << std::endl;
    // std::cout << "        d_child:  " <<
    // child_frame->get_parent_body()->get_name() <<
    // ": "
    //           << child_frame->get_name() << std::endl;
    (dh_fptr_[i])(*this, dhva, dhva_offsets_[i], q);
  }
  // std::cout << std::endl;
  // FILE* f = fopen("frames.dat", "w");
  // for(auto& frame : frames_in_tree_) {
  //   fprintf(f, "[%d]: [%s, %s]\n", frame->get_index(),
  //           frame->get_parent_body()->get_name().c_str(),
  //           frame->get_name().c_str());
  //   // ksl_SE3_print(f, d_wrt_reference_ + frame->get_index(), "
  //   d_wrt_reference:
  //   "); ksl_SE3_print(f, dhva_.d + frame->get_index(), "  "); fprintf(f,
  //   "\n");
  // }
  // fclose(f);
}

void shift::core::Context::UpdateDHVA() {
  UpdateDHVA(dhva_, q_.data(), dq_);
  UpdateFreeDV(dhva_, q_.data() + get_free_state_offset());
}

void shift::core::Context::UpdateDHVA(const double* q, const double* dq) {
  UpdateDHVA(dhva_, q, dq);
}

void shift::core::Context::UpdateDHVA(shift::core::topology::DHVA& dhva,
                                      const double* __restrict__ q,
                                      const double* __restrict__ dq) {
  UpdateDC(dhva, q);
  if(!dhva.dq.empty()) {
    std::copy(dq, dq + dhva.dq.size(), dhva.dq.begin());
  }
  for(unsigned int i = 0; i < dhva_fptr_.size(); i++) {
    (dhva_fptr_[i])(*this, dhva, dhva_offsets_[i], q, dq);
  }
}

void shift::core::Context::SetupFixedFrameGravityVector() {
  assert(dhva_.aq);
  ksl_vec3_inverted(model_parameters_.get_gravity(), &dhva_.aq[-1].lin);
}

/* the generalized coordinates of a free body, see body::Free::kStateCount */
static void FreeCoordinates(const ksl_SE3_t& d, const ksl_screw_t& v,
                            double* q) {
  ksl_vec3_copy(&d.t, reinterpret_cast<ksl_vec3_t*>(q));
  ksl_mat3x3_toQuaternion(&d.R, reinterpret_cast<ksl_quaternion_t*>(q + 3));
  for(int i = 0; i < 6; i++) {
    q[7 + i] = v.at[i];
  }
}

void shift::core::Context::SetToInitialConditions() {
  // std::cout << "setting initial conditions:" << std::endl;
  /* none for a model without bodies, such as an environment on its own */
  assert(dq_ || get_state_count() == 0);
  unsigned int q_offset = 0;
  unsigned int dq_offset = 0;
  for(unsigned int i = 0; i < active_joints_.size(); i++) {
    auto& joint = active_joints_[i];
    if(joint->get_q_count()) {
      // std::cout << joint->get_name() << " " << std::flush;
      assert(joint->get_q0());
      // for(unsigned int i = 0; i < joint->get_q_count(); i++) {
      //   std::cout << joint->get_q0()[i] << " ";
      // }
      // std::cout << std::endl;
      memcpy(&q_[q_offset], joint->get_q0(),
             joint->get_q_count() * sizeof(double));
    }
    if(joint->get_dq_count()) {
      // for(unsigned int i = 0; i < joint->get_dq_count(); i++) {
      //   std::cout << joint->get_dq0()[i] << " ";
      // }
      // std::cout << std::endl;

      memcpy(&dq_[dq_offset], joint->get_dq0(),
             joint->get_dq_count() * sizeof(double));
    }
    q_offset += joint->get_q_count();
    dq_offset += joint->get_dq_count();

    /* elastic coordinates of the child body: its initial values, zero if it
    gives none */
    auto body = active_articulated_bodies_[i];
    const unsigned int elastic_count = body->get_elastic_count();
    if(elastic_count) {
      const double* eta0 = body->get_initial_elastic_coordinates();
      const double* eta_dot0 = body->get_initial_elastic_velocities();
      for(unsigned int k = 0; k < elastic_count; k++) {
        q_[q_offset + k] = eta0 ? eta0[k] : 0.0;
        dq_[dq_offset + k] = eta_dot0 ? eta_dot0[k] : 0.0;
      }
    }
    q_offset += elastic_count;
    dq_offset += elastic_count;
  }
  double* free_q = q_.data() + get_free_state_offset();
  for(auto body : free_bodies_) {
    FreeCoordinates(body->get_initial_d(), body->get_initial_v(),
                    free_q + body::Free::kStateCount * body->get_free_index());
  }
  UpdateFreeDV(dhva_, free_q);
}

void shift::core::Context::CheckUniqueNames() {
  shift::core::body::Fixed::CheckUniqueNames();
  CheckObjectNames(assemblies_.get_data(), "Assembly");
  for(auto& assembly : assemblies_.get_data()) {
    assembly->CheckUniqueNames();
  }
}

void shift::core::Context::SetupFreeBodies() {
  free_bodies_.clear();
  for(auto body : active_free_bodies_) {
    if(auto free = dynamic_cast<body::Free*>(body)) {
      free->set_free_index(static_cast<int>(free_bodies_.size()));
      if(!(free->get_density() > 0.0)) {
        free->SetupInertia(); // otherwise in LoadData, from the meshes
      }
      free_bodies_.push_back(free);
    }
  }
  for(auto joint : active_joints_) {
    for(auto body : {joint->get_parent_body(), joint->get_child_body(),
                     joint->get_system_parent_body(),
                     joint->get_system_child_body()}) {
      if(dynamic_cast<body::Free*>(body)) {
        throw shift::core::Exception(
          "Joint '" + joint->get_name() + "' connects to free body '" +
          body->get_name() + "'; a free body may not have joints");
      }
    }
  }
  free_state_count_ =
    static_cast<unsigned int>(free_bodies_.size()) * body::Free::kStateCount;
  free_loads_.assign(free_bodies_.size(), ksl_coscrew(0, 0, 0, 0, 0, 0));
}

/* free bodies below this count are evaluated by one thread, where starting
threads costs more than it saves */
static constexpr int kFreeBodyGrain = 64;

static int FreeBodyThreads(int count) {
  return std::max(1, std::min(omp_get_max_threads(), count / kFreeBodyGrain));
}

void shift::core::Context::UpdateFreeDV(topology::DHVA& dhva,
                                        const double* free_q) const {
  const int count = static_cast<int>(free_bodies_.size());
  dhva.free.d.resize(count);
  dhva.free.v.resize(count);
  dhva.free.a.resize(count);
#pragma omp parallel for schedule(static) num_threads(FreeBodyThreads(count))
  for(int k = 0; k < count; k++) {
    const double* q = free_q + body::Free::kStateCount * k;
    ksl_SE3_t& d = dhva.free.d[k];
    ksl_vec3_copy(reinterpret_cast<const ksl_vec3_t*>(q), &d.t);
    ksl_quaternion_t quaternion = {{q[3], q[4], q[5], q[6]}};
    ksl_quaternion_toMat3x3(&quaternion, &d.R); // normalizes the copy
    ksl_screw_t& v = dhva.free.v[k];
    for(int i = 0; i < 6; i++) {
      v.at[i] = q[7 + i];
    }
  }
}

void shift::core::Context::EvaluateFreeBodies(const double* y, double* dy) {
  const int count = static_cast<int>(free_bodies_.size());
  const size_t offset = get_free_state_offset();
  const ksl_vec3_t& gravity = *model_parameters_.get_gravity();
  topology::DVA& free = dhva_.free;
#pragma omp parallel for schedule(static) num_threads(FreeBodyThreads(count))
  for(int k = 0; k < count; k++) {
    free_bodies_[k]->Evaluate(free.d[k], free.v[k], free_loads_[k], gravity,
                              free.a[k]);
    /* the rates of the generalized coordinates: the velocity of the origin
    v.lin + v.ang x t, the quaternion rate and a */
    const size_t i = offset + body::Free::kStateCount * k;
    const ksl_screw_t& v = free.v[k];
    ksl_vec3_t omega_t;
    ksl_cross_vv(&v.ang, &free.d[k].t, &omega_t);
    ksl_add_vv(&v.lin, &omega_t, reinterpret_cast<ksl_vec3_t*>(dy + i));
    ksl_omega_to_dquaternion(&v.ang,
                             reinterpret_cast<const ksl_quaternion_t*>(y + i + 3),
                             reinterpret_cast<ksl_quaternion_t*>(dy + i + 3));
    for(int j = 0; j < 6; j++) {
      dy[i + 7 + j] = free.a[k].at[j];
    }
  }
}

void shift::core::Context::InitializeInertia() {

  /* create a temporary inertia array, equal in length to active_joints
  after this list is generated, it will be compressed to an array
  equal to length of non_rigid_joint_count */
  std::vector<ksl_inertia_t> inertia_temp = {};
  inertia_temp.resize(active_joints_.size());
  std::fill(inertia_temp.begin(), inertia_temp.end(),
            ksl_inertia(0, {{0, 0, 0}}, 0, 0, 0, 0, 0, 0));

  /* compute each inertia matrix with respect to reference frame on
     each body */
  for(int i = (int)active_joints_.size() - 1; i > -1; i--) {
    auto& body = active_articulated_bodies_[i];
    if(body->has_mass()) {
      inertia_temp[i] = body->get_inertia_wrt_reference();
    }
  }

  /* for bodies connected by rigid joints, merge inertias into parent body
  inertia. The joints are in level-increasing order (a parent before its
  children), so walking them backwards merges each body, with all of the
  rigid bodies already merged into it, before its parent is merged in turn;
  and every merge adds to what the parent holds so far, so that a body with
  several rigid children carries the mass of all of them */
  /* the inertias of bodies rigidly attached at a node of a flexible body,
  with respect to the node's frame */
  std::vector<ksl_inertia_t> slot_inertia(
    node_slots_.size(), ksl_inertia(0, {{0, 0, 0}}, 0, 0, 0, 0, 0, 0));
  for(int i = (int)active_joints_.size() - 1; i > -1; i--) {
    /* only perform merge if parent joint type is rigid and
       the parent body is not the fixed body */
    if(!IsTreeEntry(i) && pcl_[i] > -1) {
      assert(pcl_[i] < i);
      const int slot_index =
        GetNodeSlot(active_joints_[i]->get_system_parent_frame());
      ksl_inertia_t& parent_inertia = slot_index > -1
                                        ? slot_inertia[slot_index]
                                        : inertia_temp[pcl_[i]];
      const ksl_inertia_t& child_inertia = inertia_temp[i];
      if(!(child_inertia.m > 0.0)) {
        continue; // nothing to add
      }
      /* the centers of mass of the inertias merged so far, from their first
      moments (zero for a parent with no mass yet, which then takes the
      child's) */
      ksl_vec3_t t_ic_i = ksl_vec3(0.0, 0.0, 0.0);
      if(parent_inertia.m > 0.0) {
        ksl_product_av(1.0 / parent_inertia.m, &parent_inertia.mt, &t_ic_i);
      }
      ksl_vec3_t t_jc_j;
      ksl_product_av(1.0 / child_inertia.m, &child_inertia.mt, &t_jc_j);

      /* from the reference frame of the parent to that of the child: to the
      joint's parent frame, across the joint, and back from the joint's child
      frame to the child's reference frame */
      auto parent_frame = active_joints_[i]->get_system_parent_frame();
      auto child_frame = active_joints_[i]->get_system_child_frame();
      ksl_SE3_t D_ij;
      ksl_SE3_t temp = active_joints_[i]->get_transform();
      if(parent_frame->is_reference() || slot_index > -1) {
        /* a node slot's frame is the node itself */
        ksl_SE3_copy(&temp, &D_ij);
      } else {
        ksl_product_dd(parent_frame->get_d_wrt_reference(), &temp, &D_ij);
      }
      if(child_frame && !child_frame->is_reference()) {
        ksl_SE3_copy(&D_ij, &temp);
        ksl_product_ddinv(&temp, child_frame->get_d_wrt_reference(), &D_ij);
      }
      if(parent_inertia.m > 0.0) {
        // i = parent, j = child;
        ksl_inertia_merge(&parent_inertia, &t_ic_i, &child_inertia, &t_jc_j,
                          &D_ij);
      } else {
        /* nothing to merge with (a node slot holds no mass of its own): the
        child's inertia in the parent's frame, in the same ten-term form,
        with centroidal moments (ksl_inertia_transformed would refer them to
        the frame's origin) */
        ksl_inertia_rotated(&child_inertia, &D_ij.R, &parent_inertia);
        ksl_vec3_t m_t;
        ksl_product_av(child_inertia.m, &D_ij.t, &m_t);
        ksl_xpy_vv(&m_t, &parent_inertia.mt);
      }
    }
  }

  /* compress expanded inertia list into compressed list */
  inertia_.resize(non_rigid_joint_count_);
  for(size_t k = 0; k < node_slots_.size(); k++) {
    inertia_[node_slots_[k].index] = slot_inertia[k];
    if(slot_inertia[k].m > 0.0) {
      has_mass_[node_slots_[k].index] = true;
    }
  }
  for(unsigned int i = 0; i < active_joints_.size(); i++) {
    int j = joint_lookup_[i];
    if(j != -1) {
      memcpy(&inertia_[j], &inertia_temp[i], sizeof(ksl_inertia_t));
      /* a body without mass of its own has mass when rigid bodies with mass
      are merged into it (SetupLookup marks only the bodies' own) */
      if(inertia_[j].m > 0.0 && j < (int)has_mass_.size() && !has_mass_[j]) {
        has_mass_[j] = true;
        const int dq_index = dq_lookup_[i];
        for(size_t k = 0; k < active_joints_[i]->get_dq_count(); k++) {
          has_mass_dq_[dq_index + k] = true;
        }
      }
    }
  }
}

void shift::core::Context::InitializeElasticBodies() {
  elastic_bodies_.clear();
  for(size_t i = 0; i < active_articulated_bodies_.size(); i++) {
    if(GetElasticCount(i)) {
      elastic_bodies_.push_back((int)i);
    }
  }
  const ksl_coscrew_t zero = ksl_coscrew(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  elastic_mass_be_.assign(dq_count_, zero);
  elastic_bias_b_.assign(non_rigid_joint_count_, zero);
  elastic_bias_e_.assign(dq_count_, 0.0);
  EvaluateElasticBodies();
}

void shift::core::Context::EvaluateElasticBodies() {
  EvaluateElasticBodies(dhva_, q_.data(), dq_);
}

/* the flexible bodies are evaluated by threads that each take at least this
many floating-point operations (about 50 us; a body of n_e coordinates takes
about 40 n_e^2): starting threads costs more than it saves for less. Measured
(2026-11-17): eight bodies of 36 coordinates gain from threads, four of 16
lose. */
static constexpr double kElasticGrain = 1e5;

void shift::core::Context::EvaluateElasticBodies(
  const topology::DHVA& dhva, const double* q, const double* dq) {
  const int count = static_cast<int>(elastic_bodies_.size());
  /* without elastic bodies, nothing to evaluate: the parallel region costs
  its setup even when it runs on one thread */
  if(count == 0) {
    return;
  }
  double work = 0.0;
  for(int i : elastic_bodies_) {
    const double n = active_articulated_bodies_[i]->get_elastic_count();
    work += 40.0 * n * n;
  }
  const int threads = std::max(
    1, std::min({omp_get_max_threads(), count,
                 static_cast<int>(work / kElasticGrain)}));
#pragma omp parallel for schedule(dynamic, 1) num_threads(threads) \
  if(threads > 1)
  for(int b = 0; b < count; b++) {
    const int i = elastic_bodies_[b];
    auto body = active_articulated_bodies_[i];
    const unsigned int elastic_count = body->get_elastic_count();
    const int j = joint_lookup_[i];
    const int q_index = body->get_elastic_q_index();
    const int dq_index = body->get_elastic_dq_index();
    assert(j > -1 && q_index > -1 && dq_index > -1);

    /* the velocity of the reference frame, from fixed coordinates referred
    to the fixed origin to the coordinates of the reference frame */
    const ksl_SE3_t* D_0r = &dhva.d[d_reference_frames_[j]];
    ksl_screw_t v_r;
    ksl_product_Adinvs(D_0r, &dhva.v[body->get_va_index()], &v_r);

    body->EvaluateElastic(q + q_index, dq + dq_index, v_r);

    /* the frame-frame block is the body's inertia, which the solvers
    transform as a rigid body's */
    inertia_[j] = body->get_inertia_wrt_reference();

    const ksl_coscrew_t* mass_be = body->get_mass_be();
    const double* bias_e = body->get_bias_e();
    assert(mass_be && bias_e);
    for(unsigned int m = 0; m < elastic_count; m++) {
      ksl_product_CoAdc(D_0r, &mass_be[m], &elastic_mass_be_[dq_index + m]);
      elastic_bias_e_[dq_index + m] = bias_e[m];
    }
    const ksl_coscrew_t bias_b = body->get_bias_b();
    ksl_product_CoAdc(D_0r, &bias_b, &elastic_bias_b_[j]);
  }
}

void shift::core::Context::SetInitialConditionsToCurrentConditions() {
  assert(dq_);
  unsigned int q_offset = 0;
  unsigned int dq_offset = 0;
  for(unsigned int i = 0; i < active_joints_.size(); i++) {
    auto& joint = active_joints_[i];
    joint->set_initial_displacement(q_.data() + q_offset);
    joint->set_initial_velocity(dq_ + dq_offset);
    /* a flexible body's initial elastic coordinates are kept by the body
    (body::Flex); here only their place is skipped */
    const unsigned int elastic_count = GetElasticCount(i);
    q_offset += joint->get_q_count() + elastic_count;
    dq_offset += joint->get_dq_count() + elastic_count;
  }
  UpdateFreeDV(dhva_, q_.data() + get_free_state_offset());
  for(auto body : free_bodies_) {
    const int k = body->get_free_index();
    body->set_initial_dv(dhva_.free.d[k], dhva_.free.v[k]);
  }
}

void shift::core::Context::SetupLookup() {
  joint_lookup_.clear();
  joint_lookup_.resize(get_active_joint_count());

  dq_lookup_.clear();
  dq_lookup_.resize(get_active_joint_count());

  q_lookup_.clear();
  q_lookup_.resize(get_active_joint_count());

  dq_lookup_compressed_.clear();
  dq_lookup_compressed_.resize(get_non_rigid_joint_count());

  int joint_count = 0;
  int dq_count = 0;
  int q_count = 0;
  unsigned int i = 0;
  for(auto& joint : get_active_joints()) {
    if(IsTreeEntry(i)) {
      joint_lookup_[i] = joint_count;
      dq_lookup_[i] = dq_count;
      q_lookup_[i] = q_count;
      joint_count++;
      /* the node slots of a flexible child body take the next entries of
      the compressed tree (as in AllocateRunTimeArrays) */
      for(auto& slot : node_slots_) {
        if(slot.body == active_articulated_bodies_[i]) {
          assert(slot.index == joint_count);
          joint_count++;
        }
      }
    } else {
      joint_lookup_[i] = -1;
      dq_lookup_[i] = -1;
      q_lookup_[i] = -1;
    }
    const unsigned int elastic_count = GetElasticCount(i);
    i++;
    dq_count += joint->get_dq_count() + elastic_count;
    q_count += joint->get_q_count() + elastic_count;
  }

  for(unsigned int j = 0; j < active_joints_.size(); j++) {
    if(joint_lookup_[j] > -1) {
      dq_lookup_compressed_[joint_lookup_[j]] = dq_lookup_[j];
    }
  }

  for(size_t i = 0; i < active_joints_.size(); i++) {
    joint_dof_[i] = active_joints_[i]->get_dq_count();
  }

  joint_dof_compressed_.resize(non_rigid_joint_count_);
  elastic_count_compressed_.assign(non_rigid_joint_count_, 0);
  for(size_t i = 0; i < active_joints_.size(); i++) {
    int compressed_joint_index = joint_lookup_[i];
    if(compressed_joint_index > -1) {
      joint_dof_compressed_[compressed_joint_index] = joint_dof_[i];
      elastic_count_compressed_[compressed_joint_index] = GetElasticCount(i);
    }
  }

  pcldq_.resize(dq_count_);
  for(size_t i = 0; i < active_joints_.size(); i++) {
    /* the parent variable is the last one of the nearest joint above that is
    not rigid; a rigid joint has no variables */
    int parent_index = pcl_[i];
    while(parent_index != -1 && joint_dof_[parent_index] == 0 &&
          !GetElasticCount(parent_index)) {
      parent_index = pcl_[parent_index];
    }
    int variable_index = dq_lookup_[i];
    if(variable_index != -1) {
      if(parent_index != -1) {
        int joint_dof_offset = fmax(joint_dof_[parent_index] - 1, 0);
        pcldq_[variable_index] = dq_lookup_[parent_index] + joint_dof_offset;
        /* below a flexible body, the parent variable is the last of its
        elastic coordinates, which follow its parent joint's */
        const unsigned int parent_elastic_count = GetElasticCount(parent_index);
        if(parent_elastic_count) {
          pcldq_[variable_index] = dq_lookup_[parent_index] +
                                   joint_dof_[parent_index] +
                                   parent_elastic_count - 1;
        }
      } else {
        pcldq_[variable_index] = -1;
      }
    }
    int dof = joint_dof_[i];
    if(dof > 1) {
      for(int j = 1; j < dof; j++) {
        pcldq_[variable_index + j] = variable_index + j - 1;
      }
    }
    /* the elastic coordinates of the child body form a chain after the
    joint's last variable, so that every variable below the body is coupled
    to each of them */
    const unsigned int elastic_count = GetElasticCount(i);
    for(unsigned int k = 0; k < elastic_count; k++) {
      const int e = variable_index + dof + (int)k;
      /* the first elastic coordinate of a body on a rigid joint hangs from
      the parent's last variable, set above */
      if(dof > 0 || k > 0) {
        pcldq_[e] = e - 1;
      }
    }
  }

  has_mass_.resize(non_rigid_joint_count_);
  std::fill(has_mass_.begin(), has_mass_.end(), 0);
  has_mass_dq_.resize(dq_count_);
  std::fill(has_mass_dq_.begin(), has_mass_dq_.end(), 0);
  for(size_t i = 0; i < active_articulated_bodies_.size(); i++) {
    auto& body = active_articulated_bodies_[i];
    auto& joint = active_joints_[i];
    int joint_index = joint_lookup_[i];
    int dq_index = dq_lookup_[i];
    if(joint_index > -1) {
      if(body->has_mass()) {
        has_mass_[joint_index] = true;
        for(size_t j = 0; j < joint->get_dq_count() + GetElasticCount(i);
            j++) {
          has_mass_dq_[dq_index + j] = true;
        }
      }
    }
  }

  /* update has mass dq to set true for any variable that has mass
  projected onto it */
  for(int k = dq_count_ - 1; k > -1; k--) {
    int j = pcldq_[k];
    if(has_mass_dq_[k] && j > -1) {
      has_mass_dq_[j] = true;
    }
  }

  for(size_t i = 0; i < active_articulated_bodies_.size(); i++) {
    int compressed_joint_index = joint_lookup_[i];
    if(compressed_joint_index > -1) {
      joint_dof_compressed_[compressed_joint_index] = joint_dof_[i];
    }
  }

  is_rotation_.resize(dq_count_);
  std::fill(is_rotation_.begin(), is_rotation_.end(), 0);
  for(size_t i = 0; i < active_joints_.size(); i++) {
    auto& joint = active_joints_[i];
    int base_index = dq_lookup_[i];
    for(auto& rotation_index : joint->get_rotation_indices()) {
      is_rotation_[base_index + rotation_index] = true;
    }
  }

  pcl_compressed_.resize(non_rigid_joint_count_);
  std::fill(pcl_compressed_.begin(), pcl_compressed_.end(), 0);

  for(size_t i = 0; i < active_joints_.size(); i++) {
    if(IsTreeEntry(i)) {
      /* the entry the joint's parent frame moves with: a node slot, or the
      entry of the parent body */
      const int slot_index =
        GetNodeSlot(active_joints_[i]->get_system_parent_frame());
      pcl_compressed_[joint_lookup_[i]] =
        slot_index > -1 ? node_slots_[slot_index].index : EntryOf(pcl_[i]);
    }
  }

  /* a node slot hangs below its flexible body; it has no coordinates of its
  own and no mass */
  for(auto& slot : node_slots_) {
    pcl_compressed_[slot.index] = slot.body->get_va_index();
    joint_dof_compressed_[slot.index] = 0;
    dq_lookup_compressed_[slot.index] = slot.body->get_elastic_dq_index();
    has_mass_[slot.index] = false;
  }
}

int shift::core::Context::CompressedIndex(int i) const {
  return EntryOf(i);
}

int shift::core::Context::EntryOf(int i) const {
  while(i > -1 && joint_lookup_[i] < 0) {
    const int slot_index =
      GetNodeSlot(active_joints_[i]->get_system_parent_frame());
    if(slot_index > -1) {
      return node_slots_[slot_index].index;
    }
    i = pcl_[i];
  }
  return i < 0 ? -1 : joint_lookup_[i];
}

bool shift::core::Context::IsTreeEntry(int i) const {
  return active_joints_[i]->get_q_count() > 0 || GetElasticCount(i) > 0;
}

void shift::core::Context::DetectTrees() {
  /* a chord constraint joins the virtual body at the end of its cut joint to
  the body the joint attached to; the loop it closes runs through the trees
  of both (one tree, or two trees and the fixed body) */
  std::vector<int> loop_bodies;
  for(auto chord : chord_constraints_) {
    for(auto body : {chord->get_parent_body(), chord->get_child_body()}) {
      if(body != nullptr && body != get_fixed_body()) {
        loop_bodies.push_back(CompressedIndex(body->get_index()));
      }
    }
  }
  trees_ = topology::DetectTrees(pcl_compressed_, joint_dof_compressed_,
                                 elastic_count_compressed_, joint_lookup_,
                                 loop_bodies);

  for(auto& tree : trees_) {
    std::stringstream ss;
    ss << "Tree with root joint '" << active_joints_[tree.root_joint]->get_name()
       << "': " << topology::Tree::KindName(tree.kind) << ", "
       << tree.bodies.size() << " bodies, " << tree.dq_count
       << " degrees of freedom";
    SHIFT_DEBUG(ss.str());
  }
}

/*!
@brief Initialize quantities necessary to compute mobility numbers

This function evaluates the variable mobility numbers in
permuted order. It first forms an n by n-r matrix from the
negated submatrix -J[0:r-1][r:n-1] (that is, -B^{di}) stacked above an
(n-r) by (n-r) identity matrix. Then it calls GramSchmidt() to
orthonormalize the columns and return them in the same
matrix. Finally it returns the square of row norms of
this matrix as mobility numbers in the mn[] array.
*/
void shift::core::Context::InitializeMobility() {
  mobility_ = 0;
  if(dq_count_ > 0) {
    mobility_numbers_.resize(dq_count_);
    std::fill(mobility_numbers_.begin(), mobility_numbers_.end(), 1.0);
  } else {
    mobility_numbers_.clear();
  }
  jacobian_.InitializeMobility();
}

/*!
  @brief compute global instantaneous mobility, to be called after
  mobility has been computed within each substructure
*/
double shift::core::Context::GlobalMobility() {
#if SHIFT_WITH_BLAS_
  mobility_ = cblas_dasum(dq_count_, mobility_numbers_.data(), 1);
#else
  mobility_ = 0;
  for(unsigned int i = 0; i < dq_count_; i++) {
    mobility_ += mobility_numbers_[i];
  }
#endif
  return mobility_;
}

double shift::core::Context::ComputeMobility() {
  UpdateDH();
  for(auto& substructure : jacobian_.get_substructures()) {
    substructure.SetupPO1(dhva_); // full factor and B matrix
    substructure.ComputeMobility();
  }
  return GlobalMobility();
}

/*!
@brief Generate a directed graph using graphviz api library

@param context a pointer to a shift::core::Context data structure.

*/
int shift::core::Context::Digraph(std::string filename) {

  std::string base_filename = shift::core::topology::GetFilename(filename);
  if(base_filename.length() == 0) {
    std::cerr << "Error: could not resolve filename for: " << filename
              << std::endl;
    return -1;
  };

  std::string extension = shift::core::topology::GetExtension(base_filename);
  if(extension.length() == 0) {
    std::cerr << "Error: coud not resolve extension for: " << filename
              << std::endl;
  }

  std::string gv_ext =
    shift::core::topology::GetValidGraphvizExtension(extension);
  if(gv_ext.length() == 0) {
    std::cerr << "Error: requested extension is not supported by Shift. "
                 "Supported extensions include: \"gif\", \"jpeg\", \"jpg\", "
                 "\"png\", \"svg\", \"pdf\" and \"dot\""
              << std::endl;
    return -1;
  }

  char name[1000];
  GVC_t* gvc = gvContext();
  Agraph_t* g = agopen(const_cast<char*>("g"), Agdirected, nullptr);

  agattr(g, AGNODE, const_cast<char*>("shape"), const_cast<char*>(""));
  agattr(g, AGEDGE, const_cast<char*>("dir"), const_cast<char*>("arrowtail"));
  agattr(g, AGEDGE, const_cast<char*>("style"), const_cast<char*>(""));
  agattr(g, AGEDGE, const_cast<char*>("label"), const_cast<char*>(""));
  agattr(g, AGNODE, const_cast<char*>("penwidth"), const_cast<char*>(""));

  /* set nodes (bodies) */
  Agnode_t** nodes =
    (Agnode_t**)malloc(get_active_joint_count() * sizeof(Agnode_t*));
  for(unsigned int i = 0; i < get_active_joint_count(); i++) {
    auto body_name = get_active_articulated_bodies()[i]->get_name();
    sprintf(name, "[%d] %s", i, const_cast<char*>(body_name.c_str()));
    nodes[i] = agnode(g, name, 1);
    if(get_active_articulated_bodies()[i]->is_virtual()) {
      agset(nodes[i], const_cast<char*>("shape"), const_cast<char*>("octagon"));
    }
  }

  Agnode_t* fixed = agnode(g, (char*)"[-1] fixed", 1);
  Agedge_t* edge;
  for(unsigned int i = 0; i < get_active_joint_count(); i++) {
    std::string joint_name = get_active_joints()[i]->get_name();
    if(get_pcl()[i] == -1) {
      edge =
        agedge(g, fixed, nodes[i], const_cast<char*>(joint_name.c_str()), 1);
    } else {
      edge = agedge(g, nodes[get_pcl()[i]], nodes[i],
                    const_cast<char*>(joint_name.c_str()), 1);
    }
    sprintf(name, "[%d] %s (%s)", i, joint_name.c_str(),
            get_active_joints()[i]->get_type().c_str());
    agset(edge, const_cast<char*>("label"), name);
  }

  for(unsigned int i = 0; i < get_chord_constraint_count(); i++) {
    int parent_index =
      get_chord_constraints()[i]->get_parent_body()->get_index();
    std::string joint_name = get_chord_constraints()[i]->get_name();
    if(parent_index == -1) {
      edge =
        agedge(g, fixed,
               nodes[get_chord_constraints()[i]->get_child_body()->get_index()],
               const_cast<char*>(joint_name.c_str()), 1);
    } else {
      edge =
        agedge(g, nodes[parent_index],
               nodes[get_chord_constraints()[i]->get_child_body()->get_index()],
               const_cast<char*>(joint_name.c_str()), 1);
    }
    char label[100];
    sprintf(label, "[%d]", i);
    agset(edge, const_cast<char*>("label"), label);
    agset(edge, const_cast<char*>("style"), const_cast<char*>("dashed"));
    agset(edge, const_cast<char*>("dir"), const_cast<char*>("none"));
  }

  gvLayout(gvc, g, "dot");
  gvRenderFilename(gvc, g, const_cast<char*>(gv_ext.c_str()), filename.c_str());

  if(gv_ext != "dot") {
    std::string basename = shift::core::topology::GetBasename(filename);
    if(basename.length() == 0) {
      gvFreeLayout(gvc, g);
      agclose(g);
      gvFreeContext(gvc);
      free(nodes);
      return -1;
    }
    basename += ".dot";
    gvRenderFilename(gvc, g, "dot", const_cast<char*>(basename.c_str()));
  }

  // cleanup
  gvFreeLayout(gvc, g);
  agclose(g);
  gvFreeContext(gvc);
  free(nodes);
  return 0;

  // agclose and gvFreeContext do not free their memory;
  // up to 1MB is not properly freed at program termination.

  // @TODO find fix for memory leak or write to DOT file and call graphviz
  // using external system call
}

int shift::core::Context::Digraph() {
  std::string base_filename = shift::core::topology::GetFilename(filename_);
  std::string graph_filename =
    shift::core::topology::RemoveExtension(base_filename) + ".png";
  if(base_filename.length() == 0) {
    std::cerr << "Error: could not resolve filename for: " << filename_
              << std::endl;
    return -1;
  };
  return Digraph(graph_filename);
}

bool FindReferenceFrame(const shift::core::Context& context, int d_index,
                        int* reference_frame_index) {
  auto& bodies = context.get_active_articulated_bodies();
  for(auto& body : bodies) {
    int reference_frame = body->get_reference_frame()->get_index();
    for(auto& frame : body->get_frames()) {
      if(frame->get_index() == d_index) {
        *reference_frame_index = reference_frame;
      }
    }
  }
  return false;
}

/*!
@brief Generate a directed graph using graphviz api library

The graphviz library leaks memory:

agclose and gvFreeContext appear do not entirely free memory,
up to 1MB of memory is not properly freed at program termination.

@TODO find fix for this or just write to DOT file and call graphviz using
external system call
*/
int shift::core::Context::DigraphFrames(std::string filename) {

  std::string base_filename = shift::core::topology::GetFilename(filename);
  if(base_filename.length() == 0) {
    std::cerr << "Error: could not resolve filename for: " << filename
              << std::endl;
    return -1;
  };

  std::string extension = shift::core::topology::GetExtension(base_filename);
  if(extension.length() == 0) {
    std::cerr << "Error: coud not resolve extension for: " << filename
              << std::endl;
  }

  std::string gv_ext =
    shift::core::topology::GetValidGraphvizExtension(extension);
  if(gv_ext.length() == 0) {
    std::cerr << "Error: requested extension is not supported by Shift. "
                 "Supported extensions include: \"gif\", \"jpeg\", \"jpg\", "
                 "\"png\", \"svg\", \"pdf\" and \"dot\""
              << std::endl;
    return -1;
  }

  // FILE* DGF;
  // if((DGF = fopen(filename.c_str(), "w")) == nullptr) {
  //   std::cerr << "Cannot open " << filename << ". No file was generated."
  //             << std::endl;
  //   return (-1);
  // }

  char name[1200];
  GVC_t* gvc = gvContext();

  /* root graph */
  Agraph_t* g = agopen(const_cast<char*>("g"), Agdirected, nullptr);
  agattr(g, AGNODE, const_cast<char*>("shape"), const_cast<char*>(""));
  agattr(g, AGEDGE, const_cast<char*>("dir"), const_cast<char*>("arrowtail"));
  agattr(g, AGEDGE, const_cast<char*>("style"), const_cast<char*>(""));
  agattr(g, AGEDGE, const_cast<char*>("label"), const_cast<char*>(""));
  agattr(g, AGNODE, const_cast<char*>("penwidth"), const_cast<char*>("1"));

  int joint_counter = 0;
  for(unsigned int i = 0; i < get_dhva_offsets().size(); i++) {

    int parent_frame_index = get_dhva_offsets()[i].parent.d;
    int child_frame_index = get_dhva_offsets()[i].child.d;

    ksl_SE3_t* d_parent = &dhva_.d[parent_frame_index];
    ksl_SE3_t* d_child = &dhva_.d[child_frame_index];

    int parent_reference_frame_index = -1;
    FindReferenceFrame(*this, parent_frame_index,
                       &parent_reference_frame_index);
    bool parent_is_reference =
      (parent_frame_index == parent_reference_frame_index);

    int child_reference_frame_index = -1;
    FindReferenceFrame(*this, child_frame_index, &child_reference_frame_index);
    bool child_is_reference =
      (child_frame_index == child_reference_frame_index);

    assert(get_frames_in_tree()[parent_frame_index]->get_parent_body());
    std::string parent_body_name =
      get_frames_in_tree()[parent_frame_index]->get_parent_body()->get_name();

    char parent_frame_name[1200];
    sprintf(parent_frame_name,
            "[%d] {%d} %s: %s\n"
            "[% 2.10f % 2.10f % 2.10f % 0.10f]\n"
            "[% 2.10f % 2.10f % 2.10f % 0.10f]\n"
            "[% 2.10f % 2.10f % 2.10f % 0.10f]\n"
            "[ 0.00  0.00  0.00  1.00]",
            parent_frame_index, parent_reference_frame_index,
            get_frames_in_tree()[parent_frame_index]
              ->get_parent_body()
              ->get_name()
              .c_str(),
            get_frames_in_tree()[parent_frame_index]->get_name().c_str(),
            d_parent->R.m00, d_parent->R.m01, d_parent->R.m02, d_parent->t.x,
            d_parent->R.m10, d_parent->R.m11, d_parent->R.m12, d_parent->t.y,
            d_parent->R.m20, d_parent->R.m21, d_parent->R.m22, d_parent->t.z);

    // std::cout << child_frame_index << std::endl;
    // std::cout << get_frames_in_tree()[child_frame_index]->get_name() <<
    // std::endl; std::cout <<
    // get_frames_in_tree()[child_frame_index]->get_parent_body() << std::endl;
    assert(get_frames_in_tree()[child_frame_index]->get_parent_body());
    std::string child_body_name =
      get_frames_in_tree()[child_frame_index]->get_parent_body()->get_name();

    char child_frame_name[1200];
    sprintf(child_frame_name,
            "[%d] {%d} %s: %s\n"
            "[% 2.10f % 2.10f % 2.10f % 2.10f]\n"
            "[% 2.10f % 2.10f % 2.10f % 2.10f]\n"
            "[% 2.10f % 2.10f % 2.10f % 2.10f]\n"
            "[ 0.00  0.00  0.00  1.00]",
            child_frame_index, child_reference_frame_index,
            get_frames_in_tree()[child_frame_index]
              ->get_parent_body()
              ->get_name()
              .c_str(),
            get_frames_in_tree()[child_frame_index]->get_name().c_str(),
            d_child->R.m00, d_child->R.m01, d_child->R.m02, d_child->t.x,
            d_child->R.m10, d_child->R.m11, d_child->R.m12, d_child->t.y,
            d_child->R.m20, d_child->R.m21, d_child->R.m22, d_child->t.z);

    std::string joint_name = shift::core::topology::GetJointType(dh_fptr_[i]);

    if(joint_name == "PRISMATIC_TX") {
      sprintf(name, "[%d] {%d} Tx(% 0.10f)\n", i, joint_counter++,
              q_[dhva_offsets_[i].q]);

    } else if(joint_name == "PRISMATIC_TX_INVERSE") {
      sprintf(name, "[%d] {%d} Txinverse(% 0.10f)\n", i, joint_counter++,
              q_[dhva_offsets_[i].q]);

    } else if(joint_name == "PRISMATIC_TY") {
      sprintf(name, "[%d] {%d} Ty(% 0.10f)\n", i, joint_counter++,
              q_[dhva_offsets_[i].q]);

    } else if(joint_name == "PRISMATIC_TY_INVERSE") {
      sprintf(name, "[%d] {%d} Tyinverse(% 0.10f)\n", i, joint_counter++,
              q_[dhva_offsets_[i].q]);

    } else if(joint_name == "PRISMATIC_TZ") {
      sprintf(name, "[%d] {%d} Tz(% 0.10f)\n", i, joint_counter++,
              q_[dhva_offsets_[i].q]);

    } else if(joint_name == "PRISMATIC_TZ_INVERSE") {
      sprintf(name, "[%d] {%d} Tzinverse(% 0.10f)\n", i, joint_counter++,
              q_[dhva_offsets_[i].q]);

    } else if(joint_name == "PRISMATIC_TA") {
      sprintf(name, "[%d] {%d} Ta(% 0.10f)\n", i, joint_counter++,
              q_[dhva_offsets_[i].q]);

    } else if(joint_name == "PRISMATIC_TA_INVERSE") {
      sprintf(name, "[%d] {%d} Tainverse(% 0.10f)\n", i, joint_counter++,
              q_[dhva_offsets_[i].q]);

    } else if(joint_name == "REVOLUTE_RX") {
      sprintf(name, "[%d] {%d} Rx(%0.10f, %0.10f)\n", i, joint_counter++,
              dhva_.dc[dhva_offsets_[i].dc], dhva_.dc[dhva_offsets_[i].dc + 1]);

    } else if(joint_name == "REVOLUTE_RX_INVERSE") {
      sprintf(name, "[%d] {%d} Rxinverse(%0.10f, %0.10f)\n", i, joint_counter++,
              dhva_.dc[dhva_offsets_[i].dc], dhva_.dc[dhva_offsets_[i].dc + 1]);

    } else if(joint_name == "REVOLUTE_RY") {
      sprintf(name, "[%d] {%d} Ry(%0.10f, %0.10f)\n", i, joint_counter++,
              dhva_.dc[dhva_offsets_[i].dc], dhva_.dc[dhva_offsets_[i].dc + 1]);

    } else if(joint_name == "REVOLUTE_RY_INVERSE") {
      sprintf(name, "[%d] {%d} Ryinverse(%0.10f, %0.10f)\n", i, joint_counter++,
              dhva_.dc[dhva_offsets_[i].dc], dhva_.dc[dhva_offsets_[i].dc + 1]);

    } else if(joint_name == "REVOLUTE_RZ") {
      sprintf(name, "[%d] {%d} Rz(%f)\n", i, joint_counter++,
              q_[dhva_offsets_[i].q]);

    } else if(joint_name == "REVOLUTE_RZ_INVERSE") {
      sprintf(name, "[%d] {%d} Rzinverse(%0.10f, %0.10f)\n", i, joint_counter++,
              dhva_.dc[dhva_offsets_[i].dc], dhva_.dc[dhva_offsets_[i].dc + 1]);

    } else if(joint_name == "REVOLUTE_RA") {
      sprintf(name, "[%d] {%d} Ra(%0.10f, %0.10f)\n", i, joint_counter++,
              dhva_.dc[dhva_offsets_[i].dc], dhva_.dc[dhva_offsets_[i].dc + 1]);

    } else if(joint_name == "REVOLUTE_RA_INVERSE") {
      sprintf(name, "[%d] {%d} Rainverse(%0.10f, %0.10f)\n", i, joint_counter++,
              dhva_.dc[dhva_offsets_[i].dc], dhva_.dc[dhva_offsets_[i].dc + 1]);

    } else if(joint_name == "SPHERICAL" || joint_name == "SPHERICAL_INVERSE") {
      ksl_quaternion_t* q = (ksl_quaternion_t*)&(q_[dhva_offsets_[i].q]);
      sprintf(name, "[%d] {%d} q: [% 2.2f, % 2.2f, % 2.2f, % 2.2f]", i,
              joint_counter++, q->x, q->y, q->z, q->w);

    } else if(joint_name == "FLOAT" || joint_name == "FLOAT_INVERSE") {
      ksl_vec3_t* t = (ksl_vec3_t*)&(q_[dhva_offsets_[i].q]);
      ksl_quaternion_t* q = (ksl_quaternion_t*)&(q_[dhva_offsets_[i].q + 3]);
      sprintf(name,
              "[%d] {%d} t: [% 2.10f, % 2.10f, % 2.10f]\n"
              "     q: [% 2.10f, % 2.10f, % 2.10f, % 2.10f]",
              i, joint_counter++, t->x, t->y, t->z, q->x, q->y, q->z, q->w);
    } else if(joint_name == "RIGID" || joint_name == "RIGID_INVERSE") {
      ksl_SE3_t& d_primitive_disp = d_wrt_reference_[dhva_offsets_[i].child.d];
      sprintf(name,
              "[%d] Rigid\n"
              "[% 2.10f % 2.10f % 2.10f % 2.10f]\n"
              "[% 2.10f % 2.10f % 2.10f % 2.10f]\n"
              "[% 2.10f % 2.10f % 2.10f % 2.10f]\n"
              "[ 0.00  0.00  0.00  1.00]",
              i, d_primitive_disp.R.m00, d_primitive_disp.R.m01,
              d_primitive_disp.R.m02, d_primitive_disp.t.x,
              d_primitive_disp.R.m10, d_primitive_disp.R.m11,
              d_primitive_disp.R.m12, d_primitive_disp.t.y,
              d_primitive_disp.R.m20, d_primitive_disp.R.m21,
              d_primitive_disp.R.m22, d_primitive_disp.t.z);
    } else {
      sprintf(name, "joint type not found / unknown");
    }

    char parent_name[400];
    sprintf(parent_name, "cluster_%s", parent_body_name.c_str());
    Agraph_t* parent_body_graph = agsubg(g, parent_name, 1);
    agset(parent_body_graph, const_cast<char*>("label"),
          const_cast<char*>(parent_body_name.c_str()));
    agset(parent_body_graph, const_cast<char*>("fillcolor"),
          const_cast<char*>("lightgrey"));
    agset(parent_body_graph, const_cast<char*>("style"),
          const_cast<char*>("filled"));

    char child_name[400];
    sprintf(child_name, "cluster_%s", child_body_name.c_str());
    Agraph_t* child_body_graph = agsubg(g, child_name, 1);
    agset(child_body_graph, const_cast<char*>("fillcolor"),
          const_cast<char*>("lightgrey"));
    agset(child_body_graph, const_cast<char*>("style"),
          const_cast<char*>("filled"));
    agset(child_body_graph, const_cast<char*>("label"),
          const_cast<char*>(child_body_name.c_str()));

    Agnode_t* parent_node = agnode(parent_body_graph, parent_frame_name, 1);
    if(parent_is_reference) {
      agset(parent_node, const_cast<char*>("penwidth"), const_cast<char*>("3"));
    }

    Agnode_t* child_node = agnode(child_body_graph, child_frame_name, 1);
    if(child_is_reference) {
      agset(child_node, const_cast<char*>("penwidth"), const_cast<char*>("3"));
    }

    Agedge_t* edge = agedge(g, parent_node, child_node, name, 1);
    agset(edge, const_cast<char*>("label"), name);
  }

  gvLayout(gvc, g, "dot");

  gvRenderFilename(gvc, g, const_cast<char*>(gv_ext.c_str()), filename.c_str());

  if(gv_ext != "dot") {
    std::string basename = shift::core::topology::GetBasename(filename);
    if(basename.length() == 0) {
      gvFreeLayout(gvc, g);
      agclose(g);
      gvFreeContext(gvc);
      // fclose(DGF);
      std::cerr << "Could not generate .dot file." << std::endl;
      return -1;
    }
    basename += ".dot";
    gvRenderFilename(gvc, g, "dot", basename.c_str());
  }

  gvFreeLayout(gvc, g);
  agclose(g);
  gvFreeContext(gvc);

  // agclose and gvFreeContext appear to not entirely free memory,
  // up to 1MB of memory not properly freed at program termination.
  // fclose(DGF);
  return 0;
}

int shift::core::Context::DigraphFrames() {
  std::string base_filename = shift::core::topology::GetFilename(filename_);
  std::string graph_filename =
    shift::core::topology::RemoveExtension(base_filename) + ".png";
  if(base_filename.length() == 0) {
    std::cerr << "Error: could not resolve filename for: " << filename_
              << std::endl;
    return -1;
  };
  return DigraphFrames(graph_filename);
}

/*!
@brief computes total gravitational potential energy for system

@return gravitational potential energy
*/
double shift::core::Context::GravitationalPotentialEnergy() {
  double pe = 0.0;
  for(auto& solver : active_solvers_) {
    pe += solver->GravitationalPotentialEnergy(dhva_);
  }
  return pe;
}

/*!
@brief compute kinetic energy for system

*/
double shift::core::Context::KineticEnergy() {
  assert(dhva_.v);
  double ke = 0.0;
  for(auto& solver : active_solvers_) {
    ke += solver->KineticEnergy(dhva_);
  }
  return ke;
}

unsigned int shift::core::Context::get_auxiliary_state_count() {
  unsigned int equation_count = 0;
  for(auto& force_module : active_force_modules_) {
    equation_count += force_module->get_equation_count();
  }
  for(auto& controller : active_controllers_) {
    equation_count += controller->get_equation_count();
  }
  return equation_count;
}

void shift::core::Context::InitializeAuxiliaryStates(double* y_auxiliary) {
  size_t offset = get_state_count();
  size_t k = 0;
  for(auto& force_module : active_force_modules_) {
    force_module->set_state_offset(offset + k);
    for(double value : force_module->get_q0()) {
      y_auxiliary[k++] = value;
    }
  }
  for(auto& controller : active_controllers_) {
    controller->set_state_offset(offset + k);
    for(double value : controller->get_q0()) {
      y_auxiliary[k++] = value;
    }
  }
  assert(k == get_auxiliary_state_count());
}

shift::core::body::Base*
shift::core::Context::FindActiveBody(const std::string& name,
                                     const Assembly* assembly) {
  if(name == "fixed") {
    return get_fixed_body();
  }
  std::vector<body::Base*> matches;
  for(auto list : {&active_articulated_bodies_, &active_free_bodies_}) {
    for(auto body : *list) {
      if(body->get_name() == name) {
        if(assembly && body->get_parent_assembly() == assembly) {
          return body;
        }
        matches.push_back(body);
      }
    }
  }
  for(auto list : {&active_articulated_bodies_, &active_free_bodies_}) {
    for(auto body : *list) {
      if(body->FullyQualifiedName(body->get_name()) == name) {
        return body;
      }
    }
  }
  if(matches.size() > 1) {
    std::string candidates;
    for(auto body : matches) {
      candidates += (candidates.empty() ? "'" : ", '") +
                    body->FullyQualifiedName(body->get_name()) + "'";
    }
    throw shift::core::Exception("Body name '" + name + "' is ambiguous: use " +
                                 "the fully qualified name, one of " +
                                 candidates);
  }
  return matches.empty() ? nullptr : matches[0];
}

int shift::core::Context::GetBodyLoadIndex(const body::Base* body) const {
  if(auto free = dynamic_cast<const body::Free*>(body)) {
    return free->get_free_index() < 0
             ? -1
             : static_cast<int>(non_rigid_joint_count_) + free->get_free_index();
  }
  for(size_t i = 0; i < active_articulated_bodies_.size(); i++) {
    if(active_articulated_bodies_[i] != body) {
      continue;
    }
    /* bodies attached by rigid joints move with their nearest entry of the
    compressed tree, or with the node slot they are attached at */
    return EntryOf(static_cast<int>(i));
  }
  return -1;
}

std::vector<shift::core::Context::CoordinateOwner>
shift::core::Context::CoordinateOwners(bool velocities) const {
  std::vector<CoordinateOwner> owners(velocities ? dq_count_ : q_count_);
  auto claim = [&owners](int first, unsigned int count,
                         const std::string& name) {
    for(unsigned int i = 0; i < count; i++) {
      owners.at(size_t(first) + i) = {name, i};
    }
  };
  for(auto& joint : active_joints_) {
    claim(velocities ? joint->get_dq_index() : joint->get_q_index(),
          velocities ? joint->get_dq_count() : joint->get_q_count(),
          joint->FullyQualifiedName(joint->get_name()));
  }
  for(int b : elastic_bodies_) {
    const body::Base* body = active_articulated_bodies_[b];
    claim(velocities ? body->get_elastic_dq_index()
                     : body->get_elastic_q_index(),
          body->get_elastic_count(), body->FullyQualifiedName(body->get_name()));
  }
  return owners;
}

int shift::core::Context::GetFrameLoadIndex(const Frame* frame) const {
  /* a load at a node of a flexible body acts on its node slot; every other
  frame moves with its body group */
  const int slot_index = GetNodeSlot(frame);
  if(slot_index > -1) {
    return node_slots_[slot_index].index;
  }
  return GetBodyLoadIndex(frame->get_parent_body());
}

int shift::core::Context::GetNodeSlot(const Frame* frame) const {
  for(size_t k = 0; k < node_slots_.size(); k++) {
    if(node_slots_[k].frame == frame) {
      return (int)k;
    }
  }
  return -1;
}

int shift::core::Context::GetJointParentVaIndex(
  joint::Base* joint) const {
  const int slot_index = GetNodeSlot(joint->get_system_parent_frame());
  if(slot_index > -1) {
    return node_slots_[slot_index].index;
  }
  return joint->get_system_parent_body()->get_va_index();
}

int shift::core::Context::GetFrameVaIndex(const Frame* frame) const {
  const int slot_index = GetNodeSlot(frame);
  if(slot_index > -1) {
    return node_slots_[slot_index].index;
  }
  return frame->get_parent_body()->get_va_index();
}

unsigned int shift::core::Context::GetElasticCount(unsigned int i) const {
  return active_articulated_bodies_[i]->get_elastic_count();
}

bool shift::core::Context::HasElasticBodies() const {
  for(auto body : active_articulated_bodies_) {
    if(body->get_elastic_count()) {
      return true;
    }
  }
  return false;
}

void shift::core::Context::CheckElasticBodies() const {
  /* a joint on a flexible body must be at one of its nodes, which follow the
  deformation; any other frame would move with the undeformed body */
  for(auto& joint : active_joints_) {
    auto parent_body = joint->get_system_parent_body();
    if(!parent_body || !parent_body->get_elastic_count()) {
      continue;
    }
    auto frame = joint->get_system_parent_frame();
    bool is_node = false;
    for(unsigned int k = 0; k < parent_body->get_node_count(); k++) {
      if(parent_body->get_node_frame(k) == frame) {
        is_node = true;
      }
    }
    if(!is_node) {
      const std::string message =
        "Joint '" + joint->get_name() + "' is attached to the flexible body '" +
        parent_body->get_name() + "' at frame '" + frame->get_name() +
        "', which is not one of its nodes";
      SHIFT_ERROR(message);
      throw shift::core::Exception(message);
    }
  }
}

ksl_screw_t shift::core::Context::GetBodyVelocity(int load_index) const {
  return GetBodyVelocity(load_index, dhva_);
}

ksl_screw_t
shift::core::Context::GetBodyVelocity(int load_index,
                                      const topology::DHVA& dhva) const {
  if(load_index < 0) {
    return ksl_screw(0, 0, 0, 0, 0, 0);
  }
  if(load_index >= static_cast<int>(non_rigid_joint_count_)) {
    return dhva.free.v[load_index - non_rigid_joint_count_];
  }
  return dhva.v[load_index];
}

void shift::core::Context::AddBodyLoad(int load_index,
                                       const ksl_coscrew_t& load) {
  if(load_index < 0) {
    return;
  }
  ksl_coscrew_t& sum =
    load_index >= static_cast<int>(non_rigid_joint_count_)
      ? free_loads_[load_index - non_rigid_joint_count_]
      : body_loads_[load_index];
  for(int i = 0; i < 6; i++) {
    sum.at[i] += load.at[i];
  }
}

ksl_coscrew_t shift::core::Context::GetBodyLoad(int load_index) const {
  if(load_index < 0) {
    return ksl_coscrew(0, 0, 0, 0, 0, 0);
  }
  const size_t index = static_cast<size_t>(load_index);
  if(index >= non_rigid_joint_count_) {
    const size_t free = index - non_rigid_joint_count_;
    return free < free_loads_.size() ? free_loads_[free]
                                     : ksl_coscrew(0, 0, 0, 0, 0, 0);
  }
  return index < body_loads_.size() ? body_loads_[index]
                                    : ksl_coscrew(0, 0, 0, 0, 0, 0);
}

std::string shift::core::Context::FindFile(const std::string& name) {
  const auto mapped = file_map_.find(name);
  const std::string file =
    mapped != file_map_.end()
      ? mapped->second
      : shift::core::utility::FindFile(
          name, filename_,
          (*this)["model_parameters"]["include_directories"]
            .get<std::vector<std::string>>());
  if(!file.empty()) {
    RecordFile(file);
    std::error_code error;
    const auto absolute = std::filesystem::absolute(file, error);
    if(!error && !shift::core::utility::IsResourcePath(file)) {
      file_names_[name] = absolute.lexically_normal().string();
      files_found_[{std::string(), name}] = file_names_[name];
    }
  }
  return file;
}

std::string shift::core::Context::FindFile(
  const std::string& name,
  const shift::core::parameter::List::Source* source) {
  if(!source || name.empty() || std::filesystem::path(name).is_absolute() ||
     shift::core::utility::IsResourcePath(name)) {
    return FindFile(name);
  }
  std::vector<std::filesystem::path> candidates{
    std::filesystem::path(source->file).parent_path() / name};
  for(const std::string& directory : source->include_directories) {
    candidates.push_back(std::filesystem::path(directory) / name);
  }
  std::string file;
  for(const auto& candidate : candidates) {
    const std::string path = candidate.lexically_normal().string();
    /* a log's files are mapped by the paths they were found at */
    const auto mapped = file_map_.find(path);
    if(mapped != file_map_.end()) {
      file = mapped->second;
      break;
    }
    if(shift::core::utility::FileExists(path)) {
      file = path;
      break;
    }
  }
  if(file.empty()) {
    const auto mapped = file_map_.find(name);
    if(mapped != file_map_.end()) {
      file = mapped->second;
    }
  }
  if(!file.empty()) {
    RecordFile(file);
    std::error_code error;
    const auto absolute = std::filesystem::absolute(file, error);
    if(!error) {
      file_names_[name] = absolute.lexically_normal().string();
      files_found_[{source->file, name}] = file_names_[name];
    }
  }
  return file;
}

void shift::core::Context::RecordFile(const std::string& path) {
  if(shift::core::utility::IsResourcePath(path)) {
    return; // built into the viewer
  }
  std::error_code error;
  std::filesystem::path absolute = std::filesystem::absolute(path, error);
  if(error) {
    return;
  }
  const std::string file = absolute.lexically_normal().string();
  if(std::find(files_read_.begin(), files_read_.end(), file) ==
     files_read_.end()) {
    files_read_.push_back(file);
  }
}

void shift::core::Context::EvaluateConstraints() {
  rms_constraint_error_ = jacobian_.EvaluateConstraints();
}

void shift::core::Context::SetForces(const double t,
                                     const std::vector<double>& y,
                                     std::vector<double>& dy) {
  force_time_ = t;
  force_evaluation_++;
  std::fill(f_.begin(), f_.end(), 0);
  body_loads_.resize(non_rigid_joint_count_);
  std::fill(body_loads_.begin(), body_loads_.end(),
            ksl_coscrew(0, 0, 0, 0, 0, 0));
  std::fill(free_loads_.begin(), free_loads_.end(),
            ksl_coscrew(0, 0, 0, 0, 0, 0));
  UpdateFreeDV(dhva_, y.data() + get_free_state_offset());
  /* contact detection is performed before all other force modules */
  if(model_parameters_.is_contact_detection_enabled()) {
    DetectContacts();
  }
  for(auto& joint : active_joints_) {
    joint->Service(y);
  }
  /* signal chain: sensors measure the state, controllers read the sensors
  and drive joints, force modules (e.g. tires) apply forces, each after the
  components it reads from or is set by (SortSignalChain) */
  EnsureSignalChain();
  if(collecting_tangents_) {
    applied_forces_.resize(active_force_modules_.size());
  }
  std::vector<ksl_coscrew_t> loads_before;
  std::vector<double> forces_before;
  /* tires are evaluated together only on rigid terrains: the ring tire
  writes its sinkage into an SCM soil */
  bool rigid_terrains = !tire_groups_.empty() && !collecting_tangents_;
  for(const auto* terrain : active_terrain_) {
    rigid_terrains =
      rigid_terrains &&
      !dynamic_cast<const shift::core::terrain::Scm*>(terrain) &&
      !dynamic_cast<const shift::core::terrain::Sph*>(terrain);
  }
  for(const auto& node : signal_chain_) {
    if(node.tire_group >= 0 && rigid_terrains) {
      EvaluateTireGroup(node.tire_group, y.data(), dy.data());
    }
    if(node.state_outputs) {
      node.controller ? node.controller->UpdateStateOutputs(y.data())
                      : node.force_module->UpdateStateOutputs(y.data());
    } else if(node.sensor) {
      node.sensor->Update(y.data());
    } else if(node.controller) {
      node.controller->Service(y.data(), dy.data());
    } else if(!collecting_tangents_) {
      node.force_module->Service(y.data(), dy.data());
    } else {
      /* what each force module applies, from the loads and forces before
      and after it */
      loads_before = body_loads_;
      forces_before = f_;
      node.force_module->Service(y.data(), dy.data());
      AppliedForces& applied = applied_forces_[node.force_module_index];
      applied.loads.clear();
      applied.joints.clear();
      for(size_t b = 0; b < body_loads_.size(); b++) {
        for(int c = 0; c < 6; c++) {
          if(body_loads_[b].at[c] != loads_before[b].at[c]) {
            applied.loads.push_back(static_cast<int>(b));
            break;
          }
        }
      }
      for(size_t l = 0; l < f_.size(); l++) {
        if(f_[l] != forces_before[l]) {
          applied.joints.push_back(static_cast<int>(l));
        }
      }
    }
  }
  /* the free bodies move under the loads applied above */
  EvaluateFreeBodies(y.data(), dy.data());
  // std::cout << "f_: ";
  // for(auto& force : f_) {
  //   std::cout << force << " ";
  // }
  // std::cout << std::endl;
}

bool shift::core::Context::CollectTangents(const std::vector<double>& y,
                                           Tangents& tangents,
                                           std::vector<int>* differenced) {
  for(auto& joint : active_joints_) {
    joint->AddTangents(y, tangents);
  }
  /* the elastic and damping forces of the flexible bodies */
  for(int i : elastic_bodies_) {
    const auto& body = active_articulated_bodies_[i];
    const SparseSymmetric* stiffness = nullptr;
    const SparseSymmetric* damping = nullptr;
    if(body->ElasticTangents(y.data() + body->get_elastic_q_index(),
                             y.data() + q_count_ +
                               body->get_elastic_dq_index(),
                             &stiffness, &damping)) {
      tangents.AddElasticBlock(static_cast<int>(body->get_elastic_dq_index()),
                               stiffness, damping);
    }
  }
  bool complete = true;
  bool all = false;
  for(auto& controller : active_controllers_) {
    if(!controller->AddTangents(y.data(), tangents)) {
      complete = false;
      all = true;
    }
  }
  /* the derivatives with respect to the internal states, of the modules
  that give them */
  for(auto& force_module : active_force_modules_) {
    if(force_module->get_equation_count() > 0 &&
       force_module->AddStateTangents(y.data(), tangents)) {
      tangents.AddGivenStates(
        static_cast<int>(force_module->get_state_offset()),
        static_cast<int>(force_module->get_equation_count()));
    }
  }
  std::vector<bool> columns(dq_count_, false);
  std::vector<int> path;
  std::vector<ksl_screw_t> screws;
  for(size_t k = 0; k < active_force_modules_.size(); k++) {
    if(active_force_modules_[k]->AddTangents(y.data(), tangents)) {
      continue;
    }
    complete = false;
    if(k >= applied_forces_.size()) {
      /* no record of what it applies */
      all = true;
      continue;
    }
    for(const int load_index : applied_forces_[k].loads) {
      GetLoadPath(load_index, path, screws);
      for(const int l : path) {
        columns[l] = true;
      }
    }
    for(const int l : applied_forces_[k].joints) {
      if(l < static_cast<int>(dq_count_)) {
        columns[l] = true;
      }
    }
  }
  if(differenced) {
    differenced->clear();
    for(unsigned int l = 0; l < dq_count_; l++) {
      if(all || columns[l]) {
        differenced->push_back(static_cast<int>(l));
      }
    }
  }
  return complete;
}

void shift::core::Context::GetLoadPath(
  int load_index, std::vector<int>& velocities,
  std::vector<ksl_screw_t>& screws) const {
  velocities.clear();
  screws.clear();
  if(load_index < 0 ||
     load_index >= static_cast<int>(get_non_rigid_joint_count())) {
    return;
  }
  const auto& dhva = get_dhva();
  const auto& pcl_compressed = get_pcl_compressed();
  const auto& dq_lookup_compressed = get_dq_lookup_compressed();
  const auto& joint_dof_compressed = get_joint_dof_compressed();
  const auto& is_rotation = get_is_rotation();
  for(int i = load_index; i > -1; i = pcl_compressed[i]) {
    for(unsigned int m = 0; m < joint_dof_compressed[i]; m++) {
      const int l = dq_lookup_compressed[i] + m;
      ksl_screw_t h = dhva.h[l];
      if(!is_rotation[l]) {
        h.ang = ksl_vec3(0.0, 0.0, 0.0);
      }
      velocities.push_back(l);
      screws.push_back(h);
    }
  }
}

void shift::core::Context::ConvertdqTody(const std::vector<double>& y,
                                         std::vector<double>& dy) {
  const double* q = y.data();
  const double* dq = q + q_count_;

  /* convert angular velocities to time derivative of quaternions;
  ksl_omega_to_dquaternion expects the angular velocity in the parent frame,
  joints with sense >= 0 express it in the child frame (see ksl_hsrx) and
  inverse joints in the original parent frame (see ksl_hsrxinv) */
  for(auto& index : quaternion_indices_) {
    ksl_quaternion_t* quaternion = (ksl_quaternion_t*)(&q[index.q]);
    const ksl_vec3_t* omega = (const ksl_vec3_t*)(&dq[index.dq]);
    const bool has_translation = index.translation_q > -1;
    const ksl_vec3_t* v =
      has_translation ? (const ksl_vec3_t*)(&dq[index.translation_dq]) : nullptr;
    ksl_vec3_t* dt =
      has_translation ? (ksl_vec3_t*)(&dy[index.translation_q]) : nullptr;

    if(index.child_frame) {
      ksl_mat3x3_t R;
      ksl_quaternion_toMat3x3(quaternion, &R);
      ksl_vec3_t omega_parent;
      ksl_product_drv(&R, omega, &omega_parent);
      ksl_omega_to_dquaternion(&omega_parent, quaternion,
                               (ksl_quaternion_t*)(&dy[index.q]));
      if(has_translation) {
        ksl_product_drv(&R, v, dt);
      }
    } else {
      ksl_omega_to_dquaternion(omega, quaternion,
                               (ksl_quaternion_t*)(&dy[index.q]));
      if(has_translation) {
        ksl_vec3_copy(v, dt);
      }
    }
  }

  for(auto& index : non_quaternion_indices_) {
    // std::cout << "index.q: " << index.q << "/" << q_count_ << " ";
    // std::cout << "index.dq: " << index.dq << "/" << dq_count_ << std::endl;
    dy[index.q] = dq[index.dq];
  }

  memcpy(dy.data() + q_count_, ddq_.data(), dq_count_ * sizeof(double));
}

void shift::core::Context::IncrementPositions(const double* q,
                                             const double* delta,
                                             double* q_out) const {
  if(q_out != q) {
    memcpy(q_out, q, q_count_ * sizeof(double));
  }

  for(auto& index : non_quaternion_indices_) {
    q_out[index.q] = q[index.q] + delta[index.dq];
  }

  /* a rotation by the rotation vector delta, in the child frame
  (ksl_add_dpiToq, to first order), is q exp(delta / 2); a parent frame
  rotation vector (inverse joints) is R^T delta in the child frame. The
  translation of a float joint is rotated as ConvertdqTody rotates its
  velocity, by the rotation at the middle of the increment, so that its
  error is of third order */
  for(auto& index : quaternion_indices_) {
    /* a copy, as q and q_out may be the same array */
    ksl_quaternion_t quaternion =
      *reinterpret_cast<const ksl_quaternion_t*>(&q[index.q]);
    const ksl_vec3_t rotation =
      *reinterpret_cast<const ksl_vec3_t*>(&delta[index.dq]);
    ksl_mat3x3_t R;
    ksl_quaternion_toMat3x3(&quaternion, &R);
    ksl_vec3_t rotation_child = rotation;
    if(!index.child_frame) {
      for(int i = 0; i < 3; i++) {
        rotation_child.at[i] = ksl_dot_vv(&R.v[i], &rotation);
      }
    }

    ksl_vec3_t half;
    ksl_vec3_t quarter;
    for(int i = 0; i < 3; i++) {
      half.at[i] = 0.5 * rotation_child.at[i];
      quarter.at[i] = 0.25 * rotation_child.at[i];
    }
    ksl_quaternion_t increment;
    ksl_quaternion_exp(&half, &increment);
    ksl_quaternion_t rotated;
    ksl_product_qq(&quaternion, &increment, &rotated);
    ksl_quaternion_normalize(&rotated);

    if(index.translation_q > -1) {
      const ksl_vec3_t* translation =
        reinterpret_cast<const ksl_vec3_t*>(&delta[index.translation_dq]);
      ksl_vec3_t increment_parent = *translation;
      if(index.child_frame) {
        ksl_quaternion_t middle_increment;
        ksl_quaternion_exp(&quarter, &middle_increment);
        ksl_quaternion_t middle;
        ksl_product_qq(&quaternion, &middle_increment, &middle);
        ksl_mat3x3_t R_middle;
        ksl_quaternion_toMat3x3(&middle, &R_middle);
        ksl_product_drv(&R_middle, translation, &increment_parent);
      }
      for(int i = 0; i < 3; i++) {
        q_out[index.translation_q + i] =
          q[index.translation_q + i] + increment_parent.at[i];
      }
    }

    *reinterpret_cast<ksl_quaternion_t*>(&q_out[index.q]) = rotated;
  }
}

void shift::core::Context::SetupQuaternionMap() {
  quaternion_indices_.clear();
  non_quaternion_indices_.clear();
  unsigned int q_index = 0;
  unsigned int dq_index = 0;
  for(auto& joint : active_joints_) {
    if(joint->get_type() == "spherical") {
      QuaternionIndex index;
      index.q = q_index;
      index.dq = dq_index;
      index.child_frame = joint->get_sense() >= 0;
      quaternion_indices_.push_back(index);
      q_index += 4;
      dq_index += 3;
    } else if(joint->get_type() == "float") {
      /* q = [t, quaternion], dq = [v, omega], see joint::float_d */
      QuaternionIndex index;
      index.translation_q = q_index;
      index.translation_dq = dq_index;
      index.child_frame = joint->get_sense() >= 0;
      index.q = q_index + 3;
      index.dq = dq_index + 3;
      quaternion_indices_.push_back(index);
      q_index += 7;
      dq_index += 6;
    } else {
      assert(joint->get_q_count() == joint->get_dq_count());
      for(unsigned int i = 0; i < joint->get_q_count(); i++) {
        non_quaternion_indices_.push_back({q_index++, dq_index++});
      }
    }
    /* the elastic coordinates of the child body follow the joint's; their
    rates are their velocities */
    const unsigned int elastic_count =
      active_articulated_bodies_[&joint - active_joints_.data()]
        ->get_elastic_count();
    for(unsigned int i = 0; i < elastic_count; i++) {
      non_quaternion_indices_.push_back({q_index++, dq_index++});
    }
  }
  /* the internal states of force modules and controllers follow q and dq
  (see InitializeAuxiliaryStates); the modules set their rates themselves */
}

void shift::core::Context::Simulate() {

  // for(auto& joint : active_joints_) {
  //   std::cout << joint->get_name() << ": " << joint->get_dq_index() << std::endl;
  // }
  if(active_integrators_.size() == 0 || active_solvers_.size() == 0) {
    throw shift::core::Exception(
      "Error: no active integrators or solvers have been created");
  }
  /* such as an environment on its own: nothing moves */
  if(get_state_count() == 0) {
    throw shift::core::Exception("The model has no bodies to simulate");
  }
  assert(active_integrators_.size());
  assert(active_solvers_.size());
  auto& integrator = active_integrators_[0];
  SHIFT_INFO("Starting simulation");
  const auto wall_start = std::chrono::steady_clock::now();
  contact_detection_seconds_ = 0.0;
  contact_detection_calls_ = 0;
  broad_phase_calls_ = 0;

  /* report simulated time over elapsed wall-clock time, also when the
  integrator stops early, so the report covers the time actually simulated */
  auto report_real_time_factor = [&]() {
    const double wall_elapsed = std::chrono::duration<double>(
                                  std::chrono::steady_clock::now() - wall_start)
                                  .count();
    double sim_time = 0.0;
    double delta_time = 0.0;
    integrator->get_current_time(sim_time, delta_time);
    const double real_time_factor =
      wall_elapsed > 0.0 ? sim_time / wall_elapsed : 0.0;
    SHIFT_INFO("Simulated time: " + std::to_string(sim_time) +
               " s, wall-clock time: " + std::to_string(wall_elapsed) +
               " s, real-time factor: " + std::to_string(real_time_factor));
    if(contact_detection_calls_ > 0) {
      SHIFT_INFO("Contact detection: " +
                 std::to_string(contact_detection_seconds_) +
                 " s wall-clock in " +
                 std::to_string(contact_detection_calls_) + " calls, " +
                 std::to_string(broad_phase_calls_) + " broad phases");
    }
  };

  HoldInitialStates();
  try {
    integrator->Integrate();
  } catch(...) {
    report_real_time_factor();
    throw;
  }
  report_real_time_factor();
}

/* solve the n x n system A x = b in place by Gaussian elimination with
partial pivoting; A is row major */
static void SolveDense(std::vector<double>& A, std::vector<double>& b,
                       size_t n) {
  for(size_t c = 0; c < n; c++) {
    size_t pivot = c;
    for(size_t r = c + 1; r < n; r++) {
      if(std::fabs(A[r * n + c]) > std::fabs(A[pivot * n + c])) {
        pivot = r;
      }
    }
    for(size_t k = 0; k < n; k++) {
      std::swap(A[c * n + k], A[pivot * n + k]);
    }
    std::swap(b[c], b[pivot]);
    for(size_t r = c + 1; r < n; r++) {
      const double factor = A[r * n + c] / A[c * n + c];
      for(size_t k = c; k < n; k++) {
        A[r * n + k] -= factor * A[c * n + k];
      }
      b[r] -= factor * b[c];
    }
  }
  for(size_t c = n; c-- > 0;) {
    for(size_t k = c + 1; k < n; k++) {
      b[c] -= A[c * n + k] * b[k];
    }
    b[c] /= A[c * n + c];
  }
}

void shift::core::Context::HoldInitialStates() {
  std::vector<force_module::Base*> modules;
  for(auto& module : active_force_modules_) {
    if(module->holds()) {
      modules.push_back(module);
    }
  }
  if(modules.empty()) {
    return;
  }
  const size_t n = modules.size();
  /* the integrator and solver start as they will in Integrate: the solver
  corrects the initial coordinates to satisfy the constraints, and reads the
  integrator's integral of the constraint error */
  active_integrators_[0]->Initialize();
  auto& solver = active_solvers_[0];
  solver->Initialize();
  std::vector<double> y(get_state_count() + get_auxiliary_state_count(), 0.0);
  memcpy(y.data(), get_q().data(), get_state_count() * sizeof(double));
  InitializeAuxiliaryStates(y.data() + get_state_count());
  std::vector<double> dy(y.size(), 0.0);

  /* the accelerations of the held joints are linear in the forces on them
  at a given state: a = a0 + S f, column j of S from a unit force on joint
  j alone */
  auto accelerations = [&](const std::vector<double>& forces) {
    for(size_t j = 0; j < n; j++) {
      modules[j]->set_hold_force(true, forces[j]);
    }
    if(solver->Solve(0.0, y, dy)) {
      throw shift::core::Exception("Holding the initial states: the "
                                   "equations of motion could not be "
                                   "solved");
    }
    std::vector<double> a(n);
    for(size_t k = 0; k < n; k++) {
      a[k] = dy[get_q_count() + modules[k]->get_held_joint()->get_dq_index()];
    }
    return a;
  };
  const std::vector<double> a0 = accelerations(std::vector<double>(n, 0.0));
  std::vector<double> S(n * n);
  for(size_t j = 0; j < n; j++) {
    std::vector<double> unit(n, 0.0);
    unit[j] = 1.0;
    const std::vector<double> a = accelerations(unit);
    for(size_t k = 0; k < n; k++) {
      S[k * n + j] = a[k] - a0[k];
    }
  }

  /* the least forces with S f = -a0: f = S^T z, (S S^T + e I) z = -a0; the
  small e lets modules that share a load, such as two cylinders side by
  side, share it equally */
  std::vector<double> A(n * n, 0.0);
  double trace = 0.0;
  for(size_t r = 0; r < n; r++) {
    for(size_t c = 0; c < n; c++) {
      for(size_t k = 0; k < n; k++) {
        A[r * n + c] += S[r * n + k] * S[c * n + k];
      }
    }
    trace += A[r * n + r];
  }
  for(size_t r = 0; r < n; r++) {
    A[r * n + r] += 1e-12 * trace / n;
  }
  std::vector<double> z(a0);
  for(auto& value : z) {
    value = -value;
  }
  SolveDense(A, z, n);
  std::vector<double> forces(n, 0.0);
  for(size_t j = 0; j < n; j++) {
    for(size_t k = 0; k < n; k++) {
      forces[j] += S[k * n + j] * z[k];
    }
  }

  /* check: the held joints' accelerations with these forces */
  const std::vector<double> a = accelerations(forces);
  double residual = 0.0, scale = 0.0;
  for(size_t k = 0; k < n; k++) {
    residual = std::max(residual, std::fabs(a[k]));
    scale = std::max(scale, std::fabs(a0[k]));
  }
  if(residual > 1e-6 * scale + 1e-12) {
    SHIFT_WARNING("Holding the initial states: the held joints keep an "
                  "acceleration of " + std::to_string(residual) +
                  " (from " + std::to_string(scale) +
                  "); they may not all be able to hold the load");
  }
  for(size_t j = 0; j < n; j++) {
    modules[j]->set_hold_force(false, 0.0);
    modules[j]->Hold(forces[j], y.data());
    SHIFT_INFO("Force module " + modules[j]->get_name() + " holds joint " +
               modules[j]->get_held_joint()->get_name() + " with " +
               std::to_string(forces[j]));
  }
}

void shift::core::Context::get_current_time(double& time, double& delta_time) {
  if(active_integrators_.size() == 0) {
    time = 0.0;
    delta_time = 0.0;
    return;
  } else {
    auto& integrator = active_integrators_[0];
    integrator->get_current_time(time, delta_time);
  }
}

void shift::core::Context::WriteStates(const double time,
                                       const std::vector<double>& y) {
  /* the outputs of this state, in the order of the signal chain: the
  sensors' signals, the controllers', which read them and set the inputs
  they drive, and the force modules' (pressures, forces); then the sensors'
  other outputs, which may report the forces */
  EnsureSignalChain();
  for(const auto& node : signal_chain_) {
    if(node.state_outputs) {
      node.controller ? node.controller->UpdateStateOutputs(y.data())
                      : node.force_module->UpdateStateOutputs(y.data());
    } else if(node.sensor) {
      node.sensor->Update(y.data());
    } else if(node.controller) {
      node.controller->UpdateOutputs(time, y.data());
    } else {
      node.force_module->UpdateOutputs(time, y.data());
    }
  }
  for(auto& sensor : active_sensors_) {
    sensor->UpdateOutputs(time, y.data());
  }
  /* the changes of the terrains' surfaces since the previous output */
  for(auto& terrain : active_terrain_) {
    terrain->UpdateOutputAll();
  }
  for(auto& logger : active_loggers_) {
    logger->WriteStates(time, y);
  }
  if(state_observer_) {
    state_observer_(time, y);
  }
}

ksl_SE3_t
shift::core::Context::get_body_origin_pose(shift::core::body::Base* body) {
  return get_body_origin_pose(body, dhva_);
}

ksl_SE3_t shift::core::Context::get_body_origin_pose(
  shift::core::body::Base* body, const shift::core::topology::DHVA& dhva) {
  if(auto free = dynamic_cast<const body::Free*>(body)) {
    const int k = free->get_free_index();
    return k >= 0 && k < static_cast<int>(dhva.free.get_count())
             ? dhva.free.d[k]
             : ksl_SE3_identity();
  }
  // frames in the tree are evaluated directly, including transforms of rigid
  // joints compressed into them by CompressRigidJoints
  const shift::core::Frame* origin = body->get_origin();
  if(origin->is_in_tree() && origin->get_index() >= 0) {
    return dhva.d[origin->get_index()];
  }
  // otherwise recover the origin from any other frame of the body in the tree
  for(auto& frame : body->get_frames()) {
    if(frame->is_in_tree() && frame->get_index() >= 0) {
      ksl_SE3_t d_origin;
      ksl_product_ddinv(&dhva.d[frame->get_index()], frame->get_d_wrt_origin(),
                        &d_origin);
      return d_origin;
    }
  }
  /* a body attached by rigid joints: placed by the chain's displacement
  from the body above it, which its own reference frame, not in the tree,
  does not hold */
  ksl_SE3_t d_reference = ksl_SE3_identity();
  auto placement = rigid_placements_.find(body);
  if(placement != rigid_placements_.end()) {
    const int above = placement->second.first;
    const ksl_SE3_t d_above =
      above >= 0 ? dhva.d[above] : ksl_SE3_identity();
    ksl_product_dd(&d_above, &placement->second.second, &d_reference);
  } else {
    const shift::core::Frame* reference = body->get_reference_frame();
    if(reference->get_index() >= 0) {
      d_reference = dhva.d[reference->get_index()];
    }
  }
  ksl_SE3_t d_origin;
  ksl_product_dd(&d_reference, body->get_origin()->get_d_wrt_reference(),
                 &d_origin);
  return d_origin;
}

void shift::core::Context::RegisterLogValue(
  shift::core::parameter::Value* value) {
  for(auto& logger : active_loggers_) {
    logger->RegisterLogValue(value);
  }
}

void shift::core::Context::UnregisterLogValue(
  shift::core::parameter::Value* value) {
  for(auto& logger : active_loggers_) {
    logger->UnregisterLogValue(value);
  }
}

shift::core::collision_geometry::Base*
shift::core::Context::FindCollisionGeometryPrototype(
  const std::string& key) const {
  auto it = collision_geometry_prototypes_.find(key);
  return it == collision_geometry_prototypes_.end() ? nullptr : it->second;
}

void shift::core::Context::AddCollisionGeometryPrototype(
  const std::string& key, shift::core::collision_geometry::Base* geometry) {
  collision_geometry_prototypes_.emplace(key, geometry);
}

std::shared_ptr<const shift::core::geometry::MeshAsset>
shift::core::Context::FindMeshAsset(const std::string& key) const {
  auto it = mesh_assets_.find(key);
  return it == mesh_assets_.end() ? nullptr : it->second;
}

void shift::core::Context::AddMeshAsset(
  const std::string& key,
  std::shared_ptr<const shift::core::geometry::MeshAsset> asset) {
  mesh_assets_.emplace(key, std::move(asset));
}

void shift::core::Context::SetupContactDetection() {
  contact_geometry_.clear();
  contact_pairs_.clear();
  contacts_.clear();
  contact_candidates_.clear();
  contact_candidates_valid_ = false;
  for(auto geometry : active_collision_geometry_) {
    if(geometry->is_loaded()) {
      contact_geometry_.push_back(geometry);
    }
  }
  const size_t n = contact_geometry_.size();
  contact_group_.resize(n);
  contact_planes_.resize(n);
  broad_phase_centers_.resize(n);
  contact_margins_.resize(n);
  sweep_order_.clear();
  for(size_t i = 0; i < n; i++) {
    body::Base* body = contact_geometry_[i]->get_parent_body();
    contact_group_[i] = body->is_articulated() ? GetBodyLoadIndex(body)
                                               : -2 - static_cast<int>(i);
    contact_planes_[i] =
      dynamic_cast<const collision_geometry::Plane*>(contact_geometry_[i]);
    if(!contact_planes_[i]) {
      sweep_order_.push_back(static_cast<int>(i));
    }
  }
  if(!contact_geometry_.empty()) {
    SHIFT_INFO("Contact detection " +
               std::string(model_parameters_.is_contact_detection_enabled()
                             ? "enabled"
                             : "disabled") +
               " for " + std::to_string(contact_geometry_.size()) +
               " collision geometries");
  }
}

void shift::core::Context::ExcludeContact(const body::Base* a,
                                          const body::Base* b) {
  excluded_contacts_.insert(std::minmax(a, b));
  contact_candidates_valid_ = false;
}

/* the poses of the geometries are shared by threads with at least this many
each: a pose takes well under a microsecond, and starting threads costs more
than it saves for less */
static constexpr int kPoseGrain = 512;

/* the tests of the candidate pairs are shared by threads if the last round of
them took this long (s). The number of pairs says little: most of them end at
the bounding spheres, or are a plane and a sphere, while a mesh pair in contact
takes tens of microseconds. */
static constexpr double kParallelTestSeconds = 100e-6;

int shift::core::Context::tire_threads_ = 0;

/* a group of tires is evaluated by threads (by default) once its last
evaluation took this long on one thread: starting the threads takes some
microseconds. The Iowa, Fiala and PAC2002 tires take about one each, a ring
tire some hundred */
static constexpr double kParallelTireSeconds = 40e-6;

void shift::core::Context::EvaluateTireGroup(int group, const double* y,
                                             double* dy) {
  const std::vector<shift::core::force_module::tire::Base*>& tires =
    tire_groups_[size_t(group)];
  const int count = static_cast<int>(tires.size());
  int threads = 1;
  if(tire_threads_ > 1) {
    threads = std::min(tire_threads_, count);
  } else if(tire_threads_ == 0 &&
            tire_group_seconds_[size_t(group)] > kParallelTireSeconds) {
    threads = std::min(omp_get_max_threads(), count);
  }
  /* the time of the tires themselves, summed over the threads: with the
  threads' start and wait included, a group once on threads would look
  slow enough to stay on them */
  std::vector<double> seconds(static_cast<size_t>(count), 0.0);
  const auto evaluate = [&](int k) {
    const auto start = std::chrono::steady_clock::now();
    tires[size_t(k)]->Evaluate(y, dy);
    seconds[size_t(k)] =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - start)
        .count();
  };
  const auto total = [&]() {
    double sum = 0.0;
    for(double s : seconds) {
      sum += s;
    }
    return sum;
  };
  if(threads <= 1) {
    for(int k = 0; k < count; k++) {
      evaluate(k);
    }
    tire_group_seconds_[size_t(group)] = total();
    return;
  }
  /* an exception may not leave a parallel region: each tire's is kept, and
  the first in the group's order thrown after it */
  std::vector<std::exception_ptr> failures(static_cast<size_t>(count));
  /* the workers trap as this thread does (SHIFT_FP_TRAP): a division by
  zero in a tire throws on its worker, and comes back here */
  const int traps = shift::core::fea::FloatingPointTraps::Current();
#pragma omp parallel for schedule(dynamic, 1) num_threads(threads)
  for(int k = 0; k < count; k++) {
    try {
      const shift::core::fea::FloatingPointTraps trapping(traps);
      evaluate(k);
    } catch(...) {
      failures[size_t(k)] = std::current_exception();
    }
  }
  tire_group_seconds_[size_t(group)] = total();
  for(const auto& failure : failures) {
    if(failure) {
      std::rethrow_exception(failure);
    }
  }
}

static int ThreadCount(int work) {
  return std::max(1, std::min(omp_get_max_threads(), work / kPoseGrain));
}

/* the margin of a bounding sphere in the broad phase, as a fraction of its
radius: a larger margin repeats the broad phase less often, with more
candidates to test */
static constexpr double kBroadPhaseMargin = 0.25;

static double DistanceSquared(const ksl_vec3_t& a, const ksl_vec3_t& b) {
  const double dx = a.x - b.x;
  const double dy = a.y - b.y;
  const double dz = a.z - b.z;
  return dx * dx + dy * dy + dz * dz;
}

bool shift::core::Context::is_contact_allowed(int i, int j) const {
  const auto a = contact_geometry_[i];
  const auto b = contact_geometry_[j];
  if(contact_group_[i] == contact_group_[j] ||
     a->get_parent_body() == b->get_parent_body()) {
    return false;
  }
  return excluded_contacts_.empty() ||
         !excluded_contacts_.count(
           std::minmax<const body::Base*>(a->get_parent_body(),
                                          b->get_parent_body()));
}

void shift::core::Context::UpdateContactCandidates() {
  broad_phase_calls_++;
  const size_t n = contact_geometry_.size();
  for(size_t i = 0; i < n; i++) {
    const auto g = contact_geometry_[i];
    broad_phase_centers_[i] = g->get_d_absolute().t;
    contact_margins_[i] =
      contact_planes_[i] ? 0.0 : kBroadPhaseMargin * g->get_bounding_radius();
  }
  for(auto& entry : contact_pairs_) {
    entry.second.in_scope = false;
  }
  contact_candidates_.clear();
  auto add = [&](int i, int j) {
    const uint64_t lo = static_cast<uint64_t>(std::min(i, j));
    const uint64_t hi = static_cast<uint64_t>(std::max(i, j));
    auto [it, inserted] = contact_pairs_.try_emplace((hi << 32) | lo);
    auto& pair = it->second;
    if(inserted) {
      pair.a = contact_geometry_[lo];
      pair.b = contact_geometry_[hi];
    }
    pair.in_scope = true;
    ContactCandidate candidate;
    candidate.pair = &pair;
    candidate.a = static_cast<int>(lo);
    candidate.b = static_cast<int>(hi);
    contact_candidates_.push_back(candidate);
  };

  /* planes against all bounded geometry */
  for(size_t p = 0; p < n; p++) {
    if(!contact_planes_[p]) {
      continue;
    }
    for(int i : sweep_order_) {
      if(is_contact_allowed(static_cast<int>(p), i)) {
        add(static_cast<int>(p), i);
      }
    }
  }

  /* sweep and prune of the enlarged bounding spheres along the axis with the
  largest spread of their centers; the order changes little between calls,
  so insertion sort is nearly linear */
  const size_t count = sweep_order_.size();
  if(count >= 2) {
    double sum[3] = {0, 0, 0}, sum2[3] = {0, 0, 0};
    for(int i : sweep_order_) {
      for(int k = 0; k < 3; k++) {
        const double c = broad_phase_centers_[i].at[k];
        sum[k] += c;
        sum2[k] += c * c;
      }
    }
    int axis = 0;
    double spread = -1.0;
    for(int k = 0; k < 3; k++) {
      const double variance = sum2[k] / count - std::pow(sum[k] / count, 2);
      if(variance > spread) {
        spread = variance;
        axis = k;
      }
    }
    sweep_axis_ = axis;
    auto radius = [&](int i) {
      return contact_geometry_[i]->get_bounding_radius() + contact_margins_[i];
    };
    auto lower = [&](int i) {
      return broad_phase_centers_[i].at[axis] - radius(i);
    };
    for(size_t i = 1; i < count; i++) {
      const int index = sweep_order_[i];
      const double key = lower(index);
      size_t j = i;
      while(j > 0 && lower(sweep_order_[j - 1]) > key) {
        sweep_order_[j] = sweep_order_[j - 1];
        j--;
      }
      sweep_order_[j] = index;
    }
    for(size_t i = 0; i < count; i++) {
      const int ia = sweep_order_[i];
      const ksl_vec3_t& ca = broad_phase_centers_[ia];
      const double ra = radius(ia);
      const double upper = ca.at[axis] + ra;
      for(size_t j = i + 1; j < count && lower(sweep_order_[j]) <= upper; j++) {
        const int ib = sweep_order_[j];
        const double r = ra + radius(ib);
        if(DistanceSquared(ca, broad_phase_centers_[ib]) <= r * r &&
           is_contact_allowed(ia, ib)) {
          add(ia, ib);
        }
      }
    }
  }

  /* a pair out of scope is not in contact; one that was at the accepted
  state keeps its history until a step is accepted without it (see
  AcceptStep), since the evaluation may be of a step that is rejected */
  for(auto it = contact_pairs_.begin(); it != contact_pairs_.end();) {
    auto& pair = it->second;
    if(!pair.in_scope) {
      if(pair.collision) {
        SHIFT_DEBUG("Collision geometry '" + pair.a->get_name() + "' and '" +
                    pair.b->get_name() + "' separated");
      }
      pair.collision = false;
      const ksl_vec3_t& kept = pair.accepted_normal;
      if(kept.x == 0.0 && kept.y == 0.0 && kept.z == 0.0) {
        it = contact_pairs_.erase(it);
        continue;
      }
    }
    ++it;
  }
  contact_candidates_valid_ = true;
}

/* the narrow phase of a candidate pair: a cheap test of the bounding spheres
(or of the bounding sphere against a plane), then TestContact */
static void TestCandidate(shift::core::collision_geometry::ContactPair& pair,
                          const shift::core::collision_geometry::Plane* plane_a,
                          const shift::core::collision_geometry::Plane* plane_b) {
  const auto a = pair.a;
  const auto b = pair.b;
  bool near = a->is_contact_enabled() && b->is_contact_enabled();
  if(near && (plane_a || plane_b)) {
    const auto plane = plane_a ? plane_a : plane_b;
    const auto other = plane_a ? b : a;
    const ksl_vec3_t n = plane->get_normal();
    const ksl_vec3_t& q = plane->get_point();
    const ksl_vec3_t& c = other->get_d_absolute().t;
    const double height =
      n.x * (c.x - q.x) + n.y * (c.y - q.y) + n.z * (c.z - q.z);
    near = height <= other->get_bounding_radius();
  } else if(near) {
    const double r = a->get_bounding_radius() + b->get_bounding_radius();
    near = DistanceSquared(a->get_d_absolute().t, b->get_d_absolute().t) <=
           r * r;
  }
  if(near) {
    shift::core::collision_geometry::TestContact(pair);
  } else {
    pair.collision = false;
  }
}

void shift::core::Context::AcceptStep(const std::vector<double>&) {
  /* the contact normals and the CAD caches of the accepted state, the last
  evaluation of the step, from which the tests of the next step start (see
  DetectContacts); the pairs out of scope at it go */
  for(auto it = contact_pairs_.begin(); it != contact_pairs_.end();) {
    auto& pair = it->second;
    if(!pair.in_scope) {
      it = contact_pairs_.erase(it);
      continue;
    }
    pair.accepted_normal =
      pair.collision ? pair.normal : ksl_vec3_t{{0.0, 0.0, 0.0}};
    shift::core::collision_geometry::CopyCadCache(pair.cad_cache,
                                                  pair.accepted_cad_cache);
    ++it;
  }
  /* the changes of deformable terrain in that evaluation */
  for(auto terrain : active_terrain_) {
    terrain->AcceptStepAll();
  }
  /* the models of force modules that advance with the accepted state */
  for(auto force_module : active_force_modules_) {
    force_module->AcceptStep();
  }
}

/* the objects of a kind, each in a group of its own named by its fully
qualified name, or by its index where the name is empty or repeated */
template <typename T>
static void CheckpointObjects(shift::core::checkpoint::Archive& archive,
                              const std::string& kind,
                              const std::vector<T*>& objects) {
  shift::core::checkpoint::Archive group = archive.Group(kind);
  std::set<std::string> names;
  for(size_t i = 0; i < objects.size(); i++) {
    std::string name = objects[i]->FullyQualifiedName(objects[i]->get_name());
    if(name.empty() || names.count(name) || name.find('/') != name.npos ||
       name == ".") {
      name = "#" + std::to_string(i) + (name.empty() ? "" : " " + name);
      std::replace(name.begin(), name.end(), '/', '_');
    }
    names.insert(name);
    shift::core::checkpoint::Archive object = group.Group(name);
    objects[i]->Checkpoint(object);
    object.Finish();
  }
}

void shift::core::Context::set_restart(const std::string& filename,
                                       double time) {
  restart_filename_.clear();
  restart_group_.clear();
  if(filename.empty()) {
    return;
  }
  int index = -1;
  double found = 0.0;
  try {
    shift::core::checkpoint::FindLatest(filename, time, found, index);
  } catch(const shift::core::Exception& e) {
    throw shift::core::Exception(std::string("--restart: ") + e.what());
  }
  restart_filename_ = filename;
  restart_time_ = found;
  restart_group_ = "/checkpoints/" + std::to_string(index);
  std::ostringstream ss;
  ss << std::setprecision(17) << "Restarting from checkpoint "
     << restart_group_ << " of " << filename << " at t = " << found;
  SHIFT_INFO(ss.str());
}

void shift::core::Context::CheckpointStep(double t) {
  for(auto& logger : active_loggers_) {
    logger->CheckpointStep(t);
  }
}

void shift::core::Context::CheckpointAll(
  shift::core::checkpoint::Archive& archive) {
  shift::core::checkpoint::Archive context = archive.Group("context");
  Checkpoint(context);
  context.Finish();
  shift::core::checkpoint::Archive jacobian = archive.Group("jacobian");
  jacobian_.Checkpoint(jacobian);
  jacobian.Finish();
  CheckpointObjects(archive, "integrators", active_integrators_);
  CheckpointObjects(archive, "solvers", active_solvers_);
  CheckpointObjects(archive, "joints", active_joints_);
  CheckpointObjects(archive, "bodies", active_articulated_bodies_);
  CheckpointObjects(archive, "free_bodies", active_free_bodies_);
  CheckpointObjects(archive, "force_modules", active_force_modules_);
  CheckpointObjects(archive, "controllers", active_controllers_);
  CheckpointObjects(archive, "sensors", active_sensors_);
  CheckpointObjects(archive, "terrain", active_terrain_);
  CheckpointObjects(archive, "loggers", active_loggers_);
  /* when loading, nothing of the checkpoint is left unread, such as an
  object the model does not have */
  if(archive.is_loading()) {
    archive.Finish();
  }
}

void shift::core::Context::Restore() {
  if(!is_restarting()) {
    return;
  }
  if(!active_integrators_.empty() &&
     !(restart_time_ < active_integrators_[0]->get_time_span())) {
    throw shift::core::Exception(
      "--restart: the checkpoint at t = " + std::to_string(restart_time_) +
      " is at the end of the time span, " +
      std::to_string(active_integrators_[0]->get_time_span()) +
      " s; nothing remains to simulate (a longer time_span continues it)");
  }
  H5::Exception::dontPrint();
  try {
    H5::H5File file(restart_filename_, H5F_ACC_RDONLY);
    shift::core::checkpoint::Archive archive(file.openGroup(restart_group_),
                                             false);
    CheckpointAll(archive);
  } catch(const H5::Exception& e) {
    throw shift::core::Exception("--restart: cannot read " + restart_group_ +
                                 " of " + restart_filename_ + ": " +
                                 e.getDetailMsg());
  }
  SHIFT_INFO("Restored the state at t = " + std::to_string(restart_time_));
}

void shift::core::Context::StartLogger(shift::core::logger::Base& logger) {
  logger.set_parent(this);
  logger.ActivateObjects(true);
  try {
    logger.Connect();
    logger.ConnectOutputs();
    logger.Initialize();
  } catch(...) {
    StopLogger(logger);
    throw;
  }
}

void shift::core::Context::StopLogger(shift::core::logger::Base& logger) {
  RemoveActiveObject(&logger);
}

void shift::core::Context::Checkpoint(
  shift::core::checkpoint::Archive& archive) {
  archive.Version("Context", 1);
  archive.Values("q", q_);
  archive.Value("force_time", force_time_);
  /* the broad phase: the candidates in their order, which is that of the
  contacts and their forces, the order of the sweep, kept from one broad
  phase to the next, and the centers it was done at */
  archive.Value("contact_candidates_valid", contact_candidates_valid_);
  archive.Values("sweep_order", sweep_order_);
  archive.Value("sweep_axis", sweep_axis_);
  archive.Values("broad_phase_centers", broad_phase_centers_);
  archive.Values("contact_margins", contact_margins_);
  /* the candidates and the pairs by the indices a and b of their geometry
  in the context's contact geometry, which follows from the model */
  std::vector<std::array<uint32_t, 2>> candidates;
  std::vector<bool> was_in_contact;
  for(const auto& candidate : contact_candidates_) {
    candidates.push_back({uint32_t(candidate.a), uint32_t(candidate.b)});
    was_in_contact.push_back(candidate.was_in_contact);
  }
  archive.Values("contact_candidates", candidates);
  archive.Values("contact_candidates_in_contact", was_in_contact);
  if(was_in_contact.size() != candidates.size()) {
    throw shift::core::Exception("checkpoint: " + archive.get_path() +
                                 ": the contact candidates and whether they "
                                 "were in contact differ in number");
  }
  /* the pairs with their history: the tests of the pairs start from it */
  std::vector<uint64_t> keys;
  for(const auto& entry : contact_pairs_) {
    keys.push_back(entry.first);
  }
  std::sort(keys.begin(), keys.end());
  std::vector<std::array<uint32_t, 2>> pair_geometry;
  for(const uint64_t key : keys) {
    pair_geometry.push_back(
      {uint32_t(key & 0xffffffffu), uint32_t(key >> 32)});
  }
  archive.Values("contact_pairs", pair_geometry);
  if(archive.is_loading()) {
    contact_pairs_.clear();
    keys.clear();
    for(const auto& ab : pair_geometry) {
      keys.push_back((uint64_t(ab[1]) << 32) | uint64_t(ab[0]));
    }
  }
  std::vector<shift::core::collision_geometry::ContactPair*> pairs;
  for(const uint64_t key : keys) {
    auto& pair = contact_pairs_[key];
    const size_t lo = key & 0xffffffffu;
    const size_t hi = key >> 32;
    if(lo >= contact_geometry_.size() || hi >= contact_geometry_.size()) {
      throw shift::core::Exception("checkpoint: a contact pair of geometry " +
                                   std::to_string(hi) + " of " +
                                   std::to_string(contact_geometry_.size()));
    }
    pair.a = contact_geometry_[lo];
    pair.b = contact_geometry_[hi];
    pairs.push_back(&pair);
  }
  shift::core::checkpoint::Archive pair_group =
    archive.Group("contact_pairs_state");
  shift::core::collision_geometry::CheckpointContactPairs(pair_group, pairs);
  if(archive.is_loading()) {
    contact_candidates_.clear();
    for(size_t k = 0; k < candidates.size(); k++) {
      ContactCandidate candidate;
      candidate.a = int(candidates[k][0]);
      candidate.b = int(candidates[k][1]);
      auto it = contact_pairs_.find((uint64_t(candidates[k][1]) << 32) |
                                    uint64_t(candidates[k][0]));
      if(it == contact_pairs_.end()) {
        throw shift::core::Exception("checkpoint: a contact candidate without "
                                     "its pair");
      }
      candidate.pair = &it->second;
      candidate.was_in_contact = was_in_contact[k];
      contact_candidates_.push_back(candidate);
    }
    /* the contacts of the last evaluation, in the order of the candidates */
    contacts_.clear();
    for(const auto& candidate : contact_candidates_) {
      if(candidate.pair->collision) {
        contacts_.push_back(candidate.pair);
      }
    }
  }
}

void shift::core::Context::DetectContacts() {
  const auto start = std::chrono::steady_clock::now();
  contacts_.clear();
  const int n = static_cast<int>(contact_geometry_.size());
  if(n < 2) {
    return;
  }
#pragma omp parallel for schedule(static) num_threads(ThreadCount(n))
  for(int i = 0; i < n; i++) {
    const auto geometry = contact_geometry_[i];
    geometry->UpdatePose(get_body_origin_pose(geometry->get_parent_body()));
  }

  /* repeat the broad phase once a geometry leaves its margin */
  bool moved = !contact_candidates_valid_;
  for(int i = 0; i < n && !moved; i++) {
    const double margin = contact_margins_[i];
    moved = !contact_planes_[i] &&
            DistanceSquared(contact_geometry_[i]->get_d_absolute().t,
                            broad_phase_centers_[i]) > margin * margin;
  }
  if(moved) {
    UpdateContactCandidates();
  }

  /* a pair at a time: the pairs that take long are few, and neighbors in the
  list, so larger chunks leave them all to one thread. The pairs do not depend
  on each other, so the threads do not change the results. */
  const int m = static_cast<int>(contact_candidates_.size());
  const int threads =
    contact_test_seconds_ > kParallelTestSeconds ? omp_get_max_threads() : 1;
  const auto tests_start = std::chrono::steady_clock::now();
#pragma omp parallel for schedule(dynamic, 1) num_threads(threads)
  for(int k = 0; k < m; k++) {
    ContactCandidate& candidate = contact_candidates_[k];
    candidate.was_in_contact = candidate.pair->collision;
    /* from the CAD cache of the accepted state, not of an evaluation of a
    step that may be rejected */
    shift::core::collision_geometry::CopyCadCache(
      candidate.pair->accepted_cad_cache, candidate.pair->cad_cache);
    TestCandidate(*candidate.pair, contact_planes_[candidate.a],
                  contact_planes_[candidate.b]);
  }
  contact_test_seconds_ =
    threads * std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                            tests_start)
                .count();

  /* in the order of the candidates, the same for any number of threads */
  for(const auto& candidate : contact_candidates_) {
    auto& pair = *candidate.pair;
    if(pair.collision != candidate.was_in_contact) {
      SHIFT_DEBUG("Collision geometry '" + pair.a->get_name() + "' and '" +
                  pair.b->get_name() + "' " +
                  (pair.collision ? "in contact" : "separated"));
    }
    if(pair.collision) {
      contacts_.push_back(&pair);
    }
  }
  contact_detection_calls_++;
  contact_detection_seconds_ +=
    std::chrono::duration<double>(std::chrono::steady_clock::now() - start)
      .count();
}

} // namespace core
} // namespace shift
