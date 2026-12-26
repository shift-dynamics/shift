#include "shift/core/force_module/sph_fluid.h"

#include <algorithm>
#include <cmath>

#include "ksl/SE3.h"
#include "shift/core/checkpoint.h"
#include "shift/core/body/base.h"
#include "shift/core/collision_geometry/base.h"
#include "shift/core/context.h"
#include "shift/core/exception.h"
#include "shift/core/factory.h"
#include "shift/core/log.h"
#include "shift/core/model_parameters.h"
#include "shift/core/sph/body_markers.h"
#include "shift/core/sph/cpu_solver.h"
#include "shift/core/sph/gpu_solver.h"
#include "shift/core/sph/surface_markers.h"
#include "shift/core/terrain/base.h"
#include "shift/core/terrain/scm.h"

bool shift::core::force_module::SphFluid::registered_ =
  shift::core::Factory<shift::core::force_module::Base>::get()->RegisterModule(
    "sph_fluid", shift::core::force_module::SphFluid::Create);

std::unique_ptr<shift::core::force_module::SphFluid>
shift::core::force_module::SphFluid::Create() {
  return std::make_unique<shift::core::force_module::SphFluid>();
}

shift::core::force_module::SphFluid::~SphFluid() {
  if(substeps_ > 0) {
    SHIFT_INFO("SPH fluid " + get_name() + ": " + std::to_string(substeps_) +
               " substeps over " + std::to_string(substep_time_) +
               " s, a mean of " +
               std::to_string(substep_time_ / double(substeps_)) +
               " s, the shortest " + std::to_string(shortest_substep_) +
               " s, the longest allowed " + std::to_string(step_) + " s");
  }
}

void shift::core::force_module::SphFluidMaterial::DeclareParameters() {
  DeclareParameter("name", &name, "name of the liquid", true);
  DeclareParameter("density", &density, "density at rest (kg/m^3); default "
                   "1000", false);
  DeclareParameter("viscosity", &viscosity,
                   "dynamic viscosity (Pa s), 0.001 for water at 20 C; "
                   "default 0",
                   false);
  DeclareParameter("density_diffusion", &density_diffusion,
                   "delta of delta-SPH's diffusion of the density; default "
                   "0.1",
                   false);
  DeclareParameter("absorption", &absorption,
                   "absorption of red, green and blue light (1/m), for "
                   "drawing, such as of the dissolved matter of river "
                   "water; default that of pure water",
                   false)
    .set_row_dim(3);
}

void shift::core::force_module::SphFluidTerrain::DeclareParameters() {
  DeclareParameter("terrain", &terrain,
                   "name of a terrain whose surface bounds the liquid", true);
  DeclareParameter("x", &x,
                   "[first, last] x of the box, inertial frame (m), over "
                   "which the surface has markers and the fill under it is "
                   "left out",
                   true)
    .set_row_dim(2);
  DeclareParameter("y", &y, "[first, last] y of the box (m), as x", true)
    .set_row_dim(2);
  DeclareParameter("top", &top,
                   "z (down) of the highest surface with markers, inertial "
                   "frame (m), above the highest the liquid reaches; default "
                   "all of the box",
                   false);
  DeclareParameter("walls", &walls,
                   "true for fixed markers around the sides of the box, "
                   "outside it, from top down to the surface, where the "
                   "surface runs on under the liquid past the box; needs "
                   "top; default false",
                   false);
  DeclareParameter("absorbing", &absorbing,
                   "width (m) of a zone inside the sides of the box that "
                   "slows the particles, so that waves fade there instead "
                   "of coming back from the walls; default 0, none",
                   false);
  DeclareParameter("soil_tracking_time", &soil_tracking_time,
                   "time constant (s) with which the markers under an SCM "
                   "terrain follow its surface as bodies deform it: they "
                   "close the distance to it as a first order lag, at a "
                   "steady speed over each step; default 0, all of it in "
                   "the step. Keep it small next to the time a wheel takes "
                   "to cross a column (spacing / speed): a larger one lets "
                   "the markers lag behind the soil under a tyre",
                   false);
}

void shift::core::force_module::SphFluidStillWater::DeclareParameters() {
  DeclareParameter("level", &level,
                   "z (down) of the still water's surface, inertial frame "
                   "(m); default 0",
                   false);
  DeclareParameter("x", &x,
                   "[first, last] x of the still water, inertial frame (m)",
                   true)
    .set_row_dim(2);
  DeclareParameter("y", &y, "[first, last] y of the still water (m)", true)
    .set_row_dim(2);
  DeclareParameter("waves", &waves,
                   "the waves of the liquid's surface carried out across "
                   "the still water (sph::StillWaves); default on, every "
                   "key derived",
                   false);
}

void shift::core::force_module::SphFluidFill::DeclareParameters() {
  DeclareParameter("material", &material, "name of the liquid", true);
  DeclareParameter("min", &min, "corner of the box, inertial frame (m)",
                   true);
  DeclareParameter("max", &max, "opposite corner of the box (m)", true);
}

void shift::core::force_module::SphFluidBody::DeclareParameters() {
  DeclareParameter("body", &body, "name of the body", true);
  DeclareParameter("geometry", &geometry,
                   "names of the body's collision geometry the liquid meets; "
                   "default all of it",
                   false);
}

void shift::core::force_module::SphFluid::DeclareParameters() {
  shift::core::force_module::Base::DeclareParameters();
  DeclareParameter("spacing", &spacing_,
                   "distance between the particles (m); default 0.01", false);
  DeclareParameter("sound_speed", &sound_speed_,
                   "speed of sound of the liquid (m/s), about ten times the "
                   "fastest flow",
                   true);
  DeclareParameter("smoothing_ratio", &smoothing_ratio_,
                   "smoothing length over spacing; default 1.3", false);
  DeclareParameter("artificial_viscosity", &artificial_viscosity_,
                   "Monaghan's alpha, a kinematic viscosity of about alpha h "
                   "c / 10, which damps sloshing and raises its frequency "
                   "(by 1.4 % at 0.01); default 0: delta-SPH keeps the "
                   "pressure smooth",
                   false);
  DeclareParameter("spray_viscosity", &spray_viscosity_,
                   "Monaghan's alpha between a spray particle "
                   "(spray_kernel_sum) and any other, approaching or "
                   "receding: a viscosity of about alpha h c / 10 that makes "
                   "a drop's impact on the water inelastic, so that it "
                   "merges rather than skipping across the surface; default "
                   "0, none",
                   false);
  DeclareParameter("spray_kernel_sum", &spray_kernel_sum_,
                   "a particle is spray when its kernel sum, sum_j V_j W_ij "
                   "over the particles and markers around it, itself "
                   "included, is below this: 0.19 for a particle alone, "
                   "about 0.5 at a level free surface, 1 inside the liquid "
                   "or against a wall; default 0, none",
                   false);
  DeclareParameter("cfl", &cfl_,
                   "substep over smoothing length / sound_speed; default "
                   "0.25",
                   false);
  DeclareParameter("load_time_constant", &load_time_constant_,
                   "time constant (s) of a first order filter of the "
                   "liquid's loads on the bodies, which smooths the noise "
                   "of the particles' impulses so that the integrator's "
                   "steps stay long; default 0, no filter",
                   false);
  DeclareParameter("marker_layers", &marker_layers_,
                   "depth of the bodies' markers, in spacings; default 3",
                   false);
  DeclareParameter("device", &device_,
                   "\"gpu\" (default) or \"cpu\" (single threaded, for a few "
                   "thousand particles)",
                   false, {"gpu", "cpu"});
  DeclareParameter("materials", &materials_parameter_, "the liquids", true);
  DeclareParameter("fill", &fill_parameter_, "boxes of liquid", true);
  DeclareParameter("bodies", &bodies_parameter_,
                   "bodies that hold or meet the liquid", false);
  DeclareParameter("terrain", &terrain_parameter_,
                   "terrains whose surfaces bound the liquid", false);
  DeclareParameter("still_water", &still_water_,
                   "still water that a viewer draws around the liquid, "
                   "beyond the box of the first terrain (see SphFluid); "
                   "optional",
                   false);
  DeclareOutput("center_x", &center_x_,
                "x of the centre of mass of the liquid, inertial frame (m)");
  DeclareOutput("center_y", &center_y_,
                "y of the centre of mass of the liquid (m)");
  DeclareOutput("center_z", &center_z_,
                "z of the centre of mass of the liquid (m)");
  DeclareOutput("lost_particles", &lost_output_,
                "the particles out of the liquid's domain, lost to it "
                "(get_lost_particles)");
  DeclareOutput("particles_below_terrain", &below_output_,
                "the particles below the surface of a terrain under the "
                "liquid, 0 but for a failure of the sweep that keeps them "
                "above it (get_particles_below_terrain)");
}

void shift::core::force_module::SphFluid::Load() {
  shift::core::force_module::Base::Load();
  const std::string prefix = "SPH fluid " + get_name() + ": ";
  if(!(spacing_ > 0.0) || !(sound_speed_ > 0.0) || !(smoothing_ratio_ > 0.0) ||
     artificial_viscosity_ < 0.0 || !(cfl_ > 0.0) || marker_layers_ < 1 ||
     !(load_time_constant_ >= 0.0) || !(spray_viscosity_ >= 0.0) ||
     !(spray_kernel_sum_ >= 0.0)) {
    throw shift::core::Exception(
      prefix + "spacing, sound_speed, smoothing_ratio and cfl must be "
               "positive, artificial_viscosity, spray_viscosity, "
               "spray_kernel_sum and load_time_constant not negative, "
               "marker_layers at least 1");
  }
  if((spray_viscosity_ > 0.0) != (spray_kernel_sum_ > 0.0)) {
    throw shift::core::Exception(
      prefix + "spray_viscosity and spray_kernel_sum are given together");
  }
  if(device_ != "gpu" && device_ != "cpu") {
    throw shift::core::Exception(prefix + "device is \"gpu\" or \"cpu\", not "
                                 "\"" + device_ + "\"");
  }
  settings_ = shift::core::sph::Settings();
  settings_.spacing = static_cast<float>(spacing_);
  settings_.smoothing_ratio = static_cast<float>(smoothing_ratio_);
  settings_.artificial_viscosity = static_cast<float>(artificial_viscosity_);
  settings_.spray_viscosity = static_cast<float>(spray_viscosity_);
  settings_.spray_kernel_sum = static_cast<float>(spray_kernel_sum_);
  settings_.cfl = static_cast<float>(cfl_);
  settings_.sound_speed = static_cast<float>(sound_speed_);
  const ksl_vec3_t* g = context_->get_model_parameters().get_gravity();
  settings_.gravity = {static_cast<float>(g->x), static_cast<float>(g->y),
                       static_cast<float>(g->z)};
  materials_.clear();
  absorption_.clear();
  std::vector<std::string> names;
  for(const auto& m : materials_parameter_.get_data()) {
    shift::core::sph::Material material;
    material.fluid = true;
    material.density = static_cast<float>(m->density);
    material.viscosity = static_cast<float>(m->viscosity);
    material.density_diffusion = static_cast<float>(m->density_diffusion);
    if(!(m->density > 0.0) || m->viscosity < 0.0 ||
       m->density_diffusion < 0.0) {
      throw shift::core::Exception(prefix + "material " + m->name +
                                   ": density must be positive, viscosity "
                                   "and density_diffusion not negative");
    }
    if(!m->absorption.empty() &&
       (m->absorption.size() != 3 ||
        std::any_of(m->absorption.begin(), m->absorption.end(),
                    [](double a) { return !(a >= 0.0); }))) {
      throw shift::core::Exception(prefix + "material " + m->name +
                                   ": absorption is three coefficients, not "
                                   "negative");
    }
    materials_.push_back(material);
    absorption_.push_back(m->absorption);
    names.push_back(m->name);
  }
  if(materials_.empty()) {
    throw shift::core::Exception(prefix + "no materials");
  }
  /* the fill, at the hydrostatic pressure from its top */
  initial_state_ = shift::core::sph::State();
  for(const auto& f : fill_parameter_.get_data()) {
    const auto found = std::find(names.begin(), names.end(), f->material);
    if(found == names.end()) {
      throw shift::core::Exception(prefix + "fill of material " +
                                   f->material + ", which is not among the "
                                   "materials");
    }
    const uint32_t kind = static_cast<uint32_t>(found - names.begin());
    initial_state_.AddLiquidBox({f->min.x, f->min.y, f->min.z},
                                {f->max.x, f->max.y, f->max.z}, kind,
                                materials_[kind], settings_);
  }
  if(initial_state_.size() == 0) {
    throw shift::core::Exception(prefix + "no particles");
  }
  fill_state_ = initial_state_;
  terrain_markers_.clear();
  for(const auto& t : terrain_parameter_.get_data()) {
    if(t->x.size() != 2 || t->y.size() != 2 || !(t->x[1] > t->x[0]) ||
       !(t->y[1] > t->y[0])) {
      throw shift::core::Exception(prefix + "terrain " + t->terrain +
                                   ": x and y are [first, last], last "
                                   "greater");
    }
  }
  /* the absorbing zone, of one terrain */
  settings_.absorbing_width = 0.0f;
  settings_.absorbing_rate = 0.0f;
  for(const auto& t : terrain_parameter_.get_data()) {
    if(!(t->absorbing >= 0.0)) {
      throw shift::core::Exception(prefix + "terrain " + t->terrain +
                                   ": absorbing must not be negative");
    }
    if(t->walls && !std::isfinite(t->top)) {
      throw shift::core::Exception(prefix + "terrain " + t->terrain +
                                   ": walls need top");
    }
    if(t->absorbing > 0.0) {
      if(settings_.absorbing_width > 0.0f) {
        throw shift::core::Exception(prefix + "one terrain at most has an "
                                              "absorbing zone");
      }
      settings_.absorbing_box = {
        static_cast<float>(t->x[0]), static_cast<float>(t->x[1]),
        static_cast<float>(t->y[0]), static_cast<float>(t->y[1])};
      settings_.absorbing_width = static_cast<float>(t->absorbing);
      settings_.absorbing_rate = static_cast<float>(
        4.0 * std::sqrt(ksl_vec3_l2norm(g) / t->absorbing));
    }
  }
  if(const SphFluidStillWater* still = get_still_water()) {
    if(still->x.size() != 2 || still->y.size() != 2 ||
       !(still->x[1] > still->x[0]) || !(still->y[1] > still->y[0])) {
      throw shift::core::Exception(prefix + "still_water: x and y are "
                                            "[first, last], last greater");
    }
    still->waves.Check(prefix);
  }
  /* the bodies and their collision geometry */
  bodies_.clear();
  body_geometry_.clear();
  for(const auto& b : bodies_parameter_.get_data()) {
    auto body = context_->FindActiveBody(b->body, get_parent_assembly());
    if(!body) {
      throw shift::core::Exception(prefix + "body " + b->body +
                                   " not found among the active bodies");
    }
    bodies_.push_back(body);
    std::vector<collision_geometry::Base*> geometry;
    for(auto g : context_->get_active_collision_geometry()) {
      if(g->get_parent_body() == body &&
         (b->geometry.empty() ||
          std::find(b->geometry.begin(), b->geometry.end(), g->get_name()) !=
            b->geometry.end())) {
        geometry.push_back(g);
      }
    }
    if(geometry.empty()) {
      throw shift::core::Exception(prefix + "body " + b->body +
                                   " has no collision geometry" +
                                   (b->geometry.empty()
                                      ? ""
                                      : " of the names in geometry"));
    }
    body_geometry_.push_back(geometry);
  }
  load_indices_.assign(bodies_.size(), -2);
  body_loads_.assign(bodies_.size(), ksl_coscrew_t{});
  body_impulses_.assign(bodies_.size(), ksl_coscrew_t{});
  body_offsets_.clear();
  step_ = shift::core::sph::StableStep(settings_, materials_);
  solver_.reset();
  started_ = false;
}

const shift::core::force_module::SphFluidStillWater*
shift::core::force_module::SphFluid::get_still_water() const {
  const shift::core::parameter::Value* value =
    const_cast<SphFluid&>(*this).Find("still_water");
  return value && value->is_loaded_from_file() ? &still_water_ : nullptr;
}

bool shift::core::force_module::SphFluid::get_terrain_box(
  std::array<double, 4>& box, double& absorbing) const {
  const auto& terrains = terrain_parameter_.get_data();
  if(terrains.empty() || terrains.front()->x.size() != 2 ||
     terrains.front()->y.size() != 2) {
    return false;
  }
  const auto& t = terrains.front();
  box = {t->x[0], t->x[1], t->y[0], t->y[1]};
  absorbing = t->absorbing;
  return true;
}

void shift::core::force_module::SphFluid::Connect() {
  bounded_ = false;
  waves_set_up_ = false;
}

/*!
From the fill each time, so that bounding again after another Connect leaves
out the same particles.
*/
void shift::core::force_module::SphFluid::Bound() {
  if(bounded_) {
    return;
  }
  bounded_ = true;
  const std::string prefix = "SPH fluid " + get_name() + ": ";
  initial_state_ = fill_state_;
  terrain_markers_.clear();
  columns_.clear();
  height_grids_.clear();
  height_terrains_.clear();
  walls_.clear();
  pending_columns_.clear();
  pending_flags_.clear();
  pending_offsets_.clear();
  const auto& terrains = terrain_parameter_.get_data();
  if(terrains.empty()) {
    return;
  }
  shift::core::sph::State markers;
  for(const auto& t : terrains) {
    shift::core::terrain::Base* found = nullptr;
    for(shift::core::terrain::Base* terrain : context_->get_active_terrain()) {
      if(terrain->get_name() == t->terrain) {
        found = terrain;
        break;
      }
    }
    if(!found) {
      throw shift::core::Exception(prefix + "terrain " + t->terrain +
                                   " not found among the active terrains");
    }
    /* along the inertial z axis: the terrains of the fixed body are level
    or nearly so */
    const shift::core::sph::SurfaceZ surface_z = [found](double x,
                                                         double y) {
      const ksl_vec3_t point = {{x, y, 0.0}};
      ksl_vec3_t surface, normal;
      if(!found->Query(point, surface, normal)) {
        return static_cast<double>(NAN);
      }
      return surface.z;
    };
    const std::array<double, 2> x = {t->x[0], t->x[1]};
    const std::array<double, 2> y = {t->y[0], t->y[1]};
    const size_t removed = shift::core::sph::RemoveUnderSurface(
      surface_z, x, y, spacing_, initial_state_);
    /* the SCM terrains over the box, whose surface the markers follow */
    if(!(t->soil_tracking_time >= 0.0)) {
      throw shift::core::Exception(prefix + "terrain " + t->terrain +
                                   ": soil_tracking_time must not be "
                                   "negative");
    }
    SurfaceColumns columns;
    columns.terrain = found;
    columns.height_grid = height_grids_.size();
    columns.tracking_time = t->soil_tracking_time;
    columns.x = x;
    columns.y = y;
    std::vector<shift::core::terrain::Base*> open = {found};
    while(!open.empty()) {
      shift::core::terrain::Base* terrain = open.back();
      open.pop_back();
      for(shift::core::terrain::Base* region : terrain->get_regions()) {
        open.push_back(region);
      }
      if(auto scm = dynamic_cast<const shift::core::terrain::Scm*>(terrain)) {
        columns.scms.push_back(scm);
        columns.revisions.push_back(scm->get_revision());
      }
    }
    const std::vector<const shift::core::terrain::Scm*> entry_scms =
      columns.scms;
    const size_t first = markers.size();
    std::vector<uint32_t> counts;
    const size_t count = shift::core::sph::AddSurfaceMarkers(
      surface_z, x, y, t->top, spacing_, marker_layers_, materials_.front(),
      markers, columns.scms.empty() ? nullptr : &counts);
    if(!columns.scms.empty()) {
      columns.nx = static_cast<long>(std::floor((x[1] - x[0]) / spacing_ +
                                                1e-6));
      columns.ny = static_cast<long>(std::floor((y[1] - y[0]) / spacing_ +
                                                1e-6));
      columns.count = counts;
      columns.first.resize(counts.size());
      columns.z.resize(counts.size());
      columns.pressed.assign(counts.size(), 0);
      columns.lift.assign(counts.size(), 0.f);
      columns.marks.assign(counts.size(), 0);
      uint32_t next = static_cast<uint32_t>(first);
      for(size_t c = 0; c < counts.size(); c++) {
        columns.first[c] = next;
        next += counts[c];
        columns.z[c] =
          counts[c] > 0
            ? markers.position[columns.first[c]][2] - 0.5f * float(spacing_)
            : NAN;
      }
      pending_offsets_.push_back(pending_flags_.size());
      pending_flags_.resize(pending_flags_.size() + counts.size(), 0);
      columns_.push_back(std::move(columns));
    }
    /* the height grid of the terrain's surface, a spacing beyond the box:
    on the nodes of its SCM terrain where it has one, level in the
    inertial frame, else at half the liquid's spacing */
    {
      double h = 0.5 * spacing_;
      double gx = x[0] - spacing_, gy = y[0] - spacing_;
      const std::vector<const shift::core::terrain::Scm*>& scms =
        entry_scms;
      if(scms.size() == 1) {
        const ksl_SE3_t& pose = scms[0]->get_pose();
        const bool level = std::fabs(pose.R.v[0].at[0] - 1.0) < 1e-12 &&
                           std::fabs(pose.R.v[1].at[1] - 1.0) < 1e-12 &&
                           std::fabs(pose.R.v[2].at[2] - 1.0) < 1e-12;
        if(level) {
          h = scms[0]->get_spacing();
          const double nx0 = pose.t.x + scms[0]->NodeX(0);
          const double ny0 = pose.t.y + scms[0]->NodeY(0);
          gx = nx0 + std::floor((gx - nx0) / h) * h;
          gy = ny0 + std::floor((gy - ny0) / h) * h;
        } else {
          h = std::min(h, scms[0]->get_spacing());
        }
      }
      shift::core::sph::HeightGrid grid;
      grid.x0 = static_cast<float>(gx);
      grid.y0 = static_cast<float>(gy);
      grid.spacing = static_cast<float>(h);
      grid.nx = static_cast<uint32_t>(
        std::ceil((x[1] + spacing_ - gx) / h - 1e-9) + 1);
      grid.ny = static_cast<uint32_t>(
        std::ceil((y[1] + spacing_ - gy) / h - 1e-9) + 1);
      grid.offset = height_grids_.empty()
                      ? 0u
                      : height_grids_.back().offset +
                          2u * height_grids_.back().nx *
                            height_grids_.back().ny;
      height_grids_.push_back(grid);
      height_terrains_.push_back(found);
    }
    if(t->walls) {
      shift::core::sph::WallBox box;
      box.x0 = static_cast<float>(x[0]);
      box.x1 = static_cast<float>(x[1]);
      box.y0 = static_cast<float>(y[0]);
      box.y1 = static_cast<float>(y[1]);
      box.top = static_cast<float>(t->top);
      walls_.push_back(box);
    }
    const size_t walls =
      t->walls ? shift::core::sph::AddWallMarkers(
                   surface_z, x, y, t->top, spacing_, marker_layers_,
                   materials_.front(), markers)
               : 0;
    SHIFT_INFO(prefix + "terrain " + t->terrain + ": " +
               std::to_string(count) + " markers, " +
               (t->walls ? std::to_string(walls) + " on its walls, " : "") +
               std::to_string(removed) + " particles of the fill under it "
               "left out");
  }
  if(initial_state_.size() == 0) {
    throw shift::core::Exception(prefix + "no particles above the terrain");
  }
  terrain_markers_.reserve(markers.size());
  for(const auto& p : markers.position) {
    terrain_markers_.push_back({p[0], p[1], p[2]});
  }
  /* the domain: the markers' box, a spacing beyond them */
  has_domain_ = !terrain_markers_.empty();
  if(has_domain_) {
    const float s = float(spacing_);
    domain_ = {1e30f, -1e30f, 1e30f, -1e30f, -1e30f};
    for(const auto& p : terrain_markers_) {
      domain_[0] = std::min(domain_[0], p[0] - s);
      domain_[1] = std::max(domain_[1], p[0] + s);
      domain_[2] = std::min(domain_[2], p[1] - s);
      domain_[3] = std::max(domain_[3], p[1] + s);
      domain_[4] = std::max(domain_[4], p[2] + s);
    }
    WidenToBoxes();
  }
}

void shift::core::force_module::SphFluid::WidenToBoxes() {
  for(const auto& t : terrain_parameter_.get_data()) {
    if(t->x.size() != 2 || t->y.size() != 2) {
      continue;
    }
    domain_[0] = std::min(domain_[0], static_cast<float>(t->x[0]));
    domain_[1] = std::max(domain_[1], static_cast<float>(t->x[1]));
    domain_[2] = std::min(domain_[2], static_cast<float>(t->y[0]));
    domain_[3] = std::max(domain_[3], static_cast<float>(t->y[1]));
  }
}

void shift::core::force_module::SphFluid::BodyPoses(
  std::vector<shift::core::sph::BodyPose>& poses) {
  poses.resize(bodies_.size());
  for(size_t b = 0; b < bodies_.size(); b++) {
    if(load_indices_[b] == -2) {
      load_indices_[b] = context_->GetBodyLoadIndex(bodies_[b]);
    }
    const ksl_SE3_t pose =
      context_->get_body_origin_pose(bodies_[b], context_->get_dhva());
    const ksl_screw_t velocity = context_->GetBodyVelocity(load_indices_[b]);
    /* the velocity of the body's origin, v + w x t */
    ksl_vec3_t v;
    ksl_cross_vv(&velocity.ang, &pose.t, &v);
    shift::core::sph::BodyPose& p = poses[b];
    for(int row = 0; row < 3; row++) {
      for(int column = 0; column < 3; column++) {
        p.R[3 * column + row] = pose.R.v[column].at[row];
      }
      p.t[row] = pose.t.at[row];
      p.v[row] = v.at[row] + velocity.lin.at[row];
      p.w[row] = velocity.ang.at[row];
    }
  }
}

void shift::core::force_module::SphFluid::Start() {
  const std::string prefix = "SPH fluid " + get_name() + ": ";
  Bound();
  /* the markers under the surface as it is now, such as after a restart
  with the SCM terrains undisturbed again, raised where bodies press it */
  for(size_t c = 0; c < columns_.size(); c++) {
    UpdatePressed(c);
  }
  MoveColumns(true, 0.0);
  shift::core::sph::State state = initial_state_;
  /* the terrains' markers, after the particles and before the bodies' */
  for(const auto& p : terrain_markers_) {
    state.AddMarker(p, materials_.front(), static_cast<float>(spacing_));
  }
  body_offsets_.assign(1, 0);
  for(size_t b = 0; b < bodies_.size(); b++) {
    const ksl_SE3_t body_pose =
      context_->get_body_origin_pose(bodies_[b], context_->get_dhva());
    /* the markers have the density of the first liquid */
    const size_t count = shift::core::sph::AddBodyMarkers(
      body_pose, body_geometry_[b], static_cast<uint32_t>(b), spacing_,
      marker_layers_, materials_.front(),
      prefix + "body " + bodies_[b]->get_name() + ": ", state);
    if(count == 0) {
      throw shift::core::Exception(prefix + "body " + bodies_[b]->get_name() +
                                   " has no markers");
    }
    body_offsets_.push_back(body_offsets_.back() +
                            static_cast<uint32_t>(count));
  }
  BodyPoses(last_poses_);
  MakeSolver(state, 0);
  /* the terrains' surfaces as they are now, which no particle crosses */
  height_levels_.clear();
  for(size_t g = 0; g < height_grids_.size(); g++) {
    const shift::core::sph::HeightGrid& grid = height_grids_[g];
    for(uint32_t j = 0; j < grid.ny; j++) {
      for(uint32_t i = 0; i < grid.nx; i++) {
        const float z =
          SurfaceLevel(*height_terrains_[g],
                       double(grid.x0) + i * double(grid.spacing),
                       double(grid.y0) + j * double(grid.spacing));
        height_levels_.push_back(z);
        height_levels_.push_back(z);
      }
    }
  }
  height_pending_.clear();
  height_flags_.assign(height_levels_.size() / 2, 0);
  solver_->set_time(time_);
  solver_->SetHeightGrids(height_grids_, height_levels_);
  solver_->SetWalls(walls_);
  SHIFT_INFO(prefix + std::to_string(initial_state_.size()) +
             " particles, " + std::to_string(terrain_markers_.size()) +
             " markers of terrains, " +
             std::to_string(state.size() - initial_state_.size() -
                            terrain_markers_.size()) +
             " markers on " + std::to_string(bodies_.size()) +
             " bodies, substep " + std::to_string(step_) + " s on the " +
             device_);
}

void shift::core::force_module::SphFluid::MakeSolver(
  const shift::core::sph::State& state, size_t table_count) {
  if(device_ == "gpu") {
    device_ptr_ = context_->GetGpuDevice();
    solver_ = std::make_unique<shift::core::sph::GpuSolver>(
      *device_ptr_, settings_, materials_, state, table_count);
  } else {
    solver_ = std::make_unique<shift::core::sph::CpuSolver>(
      settings_, materials_, state, table_count);
  }
}

void shift::core::force_module::SphFluid::Checkpoint(
  shift::core::checkpoint::Archive& archive) {
  archive.Version("force_module::SphFluid", 1);
  const std::string prefix = "SPH fluid " + get_name() + ": the checkpoint " +
                             archive.get_path();
  if(archive.is_loading()) {
    Restart();
  }
  archive.Value("started", started_);
  if(!started_) {
    return;
  }
  if(archive.is_loading()) {
    /* the fill and the columns as at the start of the run */
    bounded_ = false;
    Bound();
  }
  archive.Value("time", time_);
  archive.Value("last_time", last_time_);
  uint64_t lost = lost_particles_, below = particles_below_;
  archive.Value("lost_particles", lost);
  archive.Value("particles_below_terrain", below);
  lost_particles_ = lost;
  particles_below_ = below;
  archive.Value("lost_output", lost_output_);
  archive.Value("below_output", below_output_);
  archive.Value("center_x", center_x_);
  archive.Value("center_y", center_y_);
  archive.Value("center_z", center_z_);
  archive.Values("body_loads", body_loads_.data(), body_loads_.size());
  archive.Values("body_impulses", body_impulses_.data(),
                 body_impulses_.size());
  archive.Values("body_offsets", body_offsets_);
  archive.Values("last_poses", last_poses_);
  if(archive.is_loading() && !bodies_.empty() &&
     (last_poses_.size() != bodies_.size() ||
      body_offsets_.size() != bodies_.size() + 1)) {
    throw shift::core::Exception(prefix + " is of another number of bodies");
  }
  /* the terrains' markers and the domain they bound */
  archive.Values("terrain_markers", terrain_markers_);
  archive.Value("domain", domain_);
  /* the boxes are the model's: a checkpoint of a domain of the markers
  alone takes them on */
  if(archive.is_loading() && has_domain_) {
    WidenToBoxes();
  }
  /* the columns of each terrain under which SCM terrains lie */
  uint64_t column_sets = columns_.size();
  archive.Value("column_sets", column_sets);
  if(column_sets != columns_.size()) {
    throw shift::core::Exception(prefix + " has " +
                                 std::to_string(column_sets) +
                                 " sets of columns over SCM terrains, the "
                                 "model " +
                                 std::to_string(columns_.size()));
  }
  for(size_t c = 0; c < columns_.size(); c++) {
    SurfaceColumns& columns = columns_[c];
    shift::core::checkpoint::Archive group =
      archive.Group("columns_" + std::to_string(c));
    std::vector<uint32_t> count = columns.count;
    group.Values("count", count);
    if(count != columns.count) {
      throw shift::core::Exception(
        prefix + ": the columns of terrain " + columns.terrain->get_name() +
        " have other numbers of markers than the model lays under its "
        "surface");
    }
    group.Values("z", columns.z.data(), columns.z.size());
    std::vector<bool> pressed(columns.pressed.begin(), columns.pressed.end());
    group.Values("pressed", pressed);
    if(pressed.size() != columns.pressed.size()) {
      throw shift::core::Exception(prefix + ": the columns of terrain " +
                                   columns.terrain->get_name() +
                                   " are pressed or not in another number");
    }
    std::copy(pressed.begin(), pressed.end(), columns.pressed.begin());
    group.Values("lift", columns.lift.data(), columns.lift.size());
    group.Values("pressed_list", columns.pressed_list);
    group.Values("revisions", columns.revisions.data(),
                 columns.revisions.size());
    for(size_t column : columns.pressed_list) {
      if(column >= columns.count.size()) {
        throw shift::core::Exception(prefix + ": a pressed column of none");
      }
    }
  }
  archive.Values("pending_columns", pending_columns_);
  if(archive.is_loading()) {
    std::fill(pending_flags_.begin(), pending_flags_.end(), 0);
    for(const auto& [c, column] : pending_columns_) {
      if(c >= columns_.size() || column >= columns_[c].count.size()) {
        throw shift::core::Exception(prefix + ": a pending column of none");
      }
      pending_flags_[pending_offsets_[c] + column] = 1;
    }
  }
  /* the height grids' levels as last sent, and the nodes pending */
  archive.Values("height_levels", height_levels_);
  archive.Values("height_pending", height_pending_);
  if(archive.is_loading()) {
    height_flags_.assign(height_levels_.size() / 2, 0);
    for(uint32_t node : height_pending_) {
      if(node >= height_flags_.size()) {
        throw shift::core::Exception(prefix + ": a pending node of no "
                                     "height grid");
      }
      height_flags_[node] = 1;
    }
  }
  /* the solver: its particles and markers, then its own state */
  shift::core::checkpoint::Archive group = archive.Group("solver");
  shift::core::sph::State state;
  if(archive.is_saving()) {
    solver_->GetState(state);
  }
  shift::core::sph::CheckpointState(group, state);
  if(archive.is_loading()) {
    uint64_t table_count = 0;
    group.Value("table_count", table_count);
    if(state.body_count() != bodies_.size()) {
      throw shift::core::Exception(prefix + " is of another number of bodies");
    }
    MakeSolver(state, table_count);
    positions_read_ = false;
  }
  solver_->Checkpoint(group);
}

void shift::core::force_module::SphFluid::AcceptStep() {
  const double t = context_->get_force_time();
  if(!started_) {
    Start();
    started_ = true;
    time_ = last_time_ = t;
    solver_->set_time(t);
    AdvanceWaves(t);
    return;
  }
  /* to t in equal substeps no longer than the stable step; the bodies'
  markers follow them from the last time the liquid reached to this one. An
  accepted step shorter than a substep leaves the liquid, and its loads, as
  they are until the steps since add up to a substep, so that short steps
  of the integrator cost no more of the liquid than long ones */
  FindChangedColumns();
  const double duration = t - last_time_;
  if(!(duration >= (1.0 - 1e-6) * step_)) {
    return;
  }
  MoveColumns(false, duration);
  MoveHeights(t);
  std::vector<shift::core::sph::BodyPose> poses;
  if(!bodies_.empty()) {
    BodyPoses(poses);
    solver_->SetBodyPaths(last_poses_, poses, last_time_, t);
    solver_->ClearImpulses();
  }
  /* equal substeps no longer than the stable step of the substeps of the
  step before (Solver::get_stable_step): where water is squeezed, shorter
  substeps until it is out of the gap. In one call, so that the GPU runs
  them in one submission */
  const double most = std::min(step_, solver_->get_stable_step());
  const double count = std::ceil(duration / most - 1e-9);
  if(!(count <= 1e6)) {
    throw shift::core::Exception(
      "SPH fluid " + get_name() + ": more than a million substeps for the "
      "step to t = " + std::to_string(t) +
      ": a particle is accelerated without bound");
  }
  const long n = std::max(1L, static_cast<long>(count));
  const double dt = duration / double(n);
  solver_->Steps(static_cast<float>(dt), n);
  substeps_ += n;
  shortest_substep_ = std::min(shortest_substep_, dt);
  substep_time_ += duration;
  positions_read_ = false;
  /* the float substeps sum to about duration; the time is t */
  solver_->set_time(t);
  time_ = last_time_ = t;
  if(!bodies_.empty()) {
    UpdateBodyLoads(duration);
    last_poses_.swap(poses);
  }
  AdvanceWaves(t);
}

void shift::core::force_module::SphFluid::ColumnsNear(
  const SurfaceColumns& columns, double spacing, double x, double y,
  double reach, long& i0, long& i1, long& j0, long& j1) {
  i0 = std::max(0L, static_cast<long>(std::ceil(
                      (x - reach - columns.x[0]) / spacing - 0.5)));
  i1 = std::min(columns.nx - 1,
                static_cast<long>(std::floor(
                  (x + reach - columns.x[0]) / spacing - 0.5)));
  j0 = std::max(0L, static_cast<long>(std::ceil(
                      (y - reach - columns.y[0]) / spacing - 0.5)));
  j1 = std::min(columns.ny - 1,
                static_cast<long>(std::floor(
                  (y + reach - columns.y[0]) / spacing - 0.5)));
}

void shift::core::force_module::SphFluid::FindChangedColumns() {
  std::vector<std::array<long, 2>> nodes;
  for(size_t c = 0; c < columns_.size(); c++) {
    SurfaceColumns& columns = columns_[c];
    bool changed = false;
    for(size_t s = 0; s < columns.scms.size(); s++) {
      const shift::core::terrain::Scm& scm = *columns.scms[s];
      if(scm.get_revision() == columns.revisions[s]) {
        continue;
      }
      changed = true;
      columns.revisions[s] = scm.get_revision();
      scm.ChangedNodes(nodes);
      /* the surface changes within a spacing of a node (bilinear in each
      cell); the columns whose centres lie there, in the inertial frame */
      const double h = scm.get_spacing();
      const ksl_SE3_t& pose = scm.get_pose();
      for(const auto& node : nodes) {
        const ksl_vec3_t local = {{scm.NodeX(node[0]), scm.NodeY(node[1]),
                                   0.0}};
        ksl_vec3_t p;
        ksl_product_dv(&pose, &local, &p);
        /* the height grid's nodes within a spacing of the node */
        {
          const shift::core::sph::HeightGrid& grid =
            height_grids_[columns.height_grid];
          const double gh = grid.spacing;
          const long gi0 =
            std::max(0L, long(std::floor((p.x - h - grid.x0) / gh)));
          const long gi1 = std::min(
            long(grid.nx) - 1, long(std::ceil((p.x + h - grid.x0) / gh)));
          const long gj0 =
            std::max(0L, long(std::floor((p.y - h - grid.y0) / gh)));
          const long gj1 = std::min(
            long(grid.ny) - 1, long(std::ceil((p.y + h - grid.y0) / gh)));
          for(long gj = gj0; gj <= gj1; gj++) {
            for(long gi = gi0; gi <= gi1; gi++) {
              const size_t node =
                grid.offset / 2 + size_t(gj) * grid.nx + size_t(gi);
              if(!height_flags_.empty() && !height_flags_[node]) {
                height_flags_[node] = 1;
                height_pending_.push_back(static_cast<uint32_t>(node));
              }
            }
          }
        }
        long i0, i1, j0, j1;
        ColumnsNear(columns, spacing_, p.x, p.y, h, i0, i1, j0, j1);
        for(long j = j0; j <= j1; j++) {
          for(long i = i0; i <= i1; i++) {
            const size_t column = size_t(j) * size_t(columns.nx) + size_t(i);
            uint8_t& flag = pending_flags_[pending_offsets_[c] + column];
            if(!flag && columns.count[column] > 0) {
              flag = 1;
              pending_columns_.push_back({c, column});
            }
          }
        }
      }
    }
    if(changed) {
      UpdatePressed(c);
    }
  }
}

/*!
A body on an SCM terrain stands on its surface, its markers half a spacing
inside its geometry; on a rigid terrain it presses its markers into those of
the terrain, half a spacing under the surface, and leaves no room for the
liquid between them. Under a body the column's markers rise half a spacing,
the top one at the surface, so that the body's meet them as they meet a
rigid terrain's: a column within half a spacing of the terrain's nodes of
a node a body is on is pressed.
*/
void shift::core::force_module::SphFluid::UpdatePressed(size_t c) {
  SurfaceColumns& columns = columns_[c];
  std::vector<std::array<long, 2>> nodes;
  std::vector<size_t> now;
  for(const shift::core::terrain::Scm* scm : columns.scms) {
    scm->ContactNodes(nodes);
    const double reach = 0.5 * scm->get_spacing() + 0.5 * spacing_;
    const ksl_SE3_t& pose = scm->get_pose();
    for(const auto& node : nodes) {
      const ksl_vec3_t local = {{scm->NodeX(node[0]), scm->NodeY(node[1]),
                                 0.0}};
      ksl_vec3_t p;
      ksl_product_dv(&pose, &local, &p);
      long i0, i1, j0, j1;
      ColumnsNear(columns, spacing_, p.x, p.y, reach, i0, i1, j0, j1);
      for(long j = j0; j <= j1; j++) {
        for(long i = i0; i <= i1; i++) {
          const size_t column = size_t(j) * size_t(columns.nx) + size_t(i);
          if(!columns.marks[column] && columns.count[column] > 0) {
            columns.marks[column] = 1;
            now.push_back(column);
          }
        }
      }
    }
  }
  auto pend = [&](size_t column) {
    uint8_t& flag = pending_flags_[pending_offsets_[c] + column];
    if(!flag) {
      flag = 1;
      pending_columns_.push_back({c, column});
    }
  };
  for(size_t column : columns.pressed_list) {
    if(!columns.marks[column]) {
      columns.pressed[column] = 0;
      pend(column);
    }
  }
  for(size_t column : now) {
    if(!columns.pressed[column]) {
      columns.pressed[column] = 1;
      pend(column);
    }
    columns.marks[column] = 0;
  }
  columns.pressed_list.swap(now);
}

/*!
A column keeps its number of markers: they move down into a rut and up onto
a rim by the change of the surface at its centre. The particles in a column
that rose are lifted out of it (sph::RaisedColumns).
*/
double shift::core::force_module::SphFluid::TrackingShare(double duration,
                                                         double tau) {
  return duration > 0.0 && tau > 0.0 ? -std::expm1(-duration / tau) : 1.0;
}

void shift::core::force_module::SphFluid::MoveColumns(bool all,
                                                      double duration) {
  if(all) {
    pending_columns_.clear();
    for(size_t c = 0; c < columns_.size(); c++) {
      for(size_t column = 0; column < columns_[c].count.size(); column++) {
        if(columns_[c].count[column] > 0) {
          pending_columns_.push_back({c, column});
        }
      }
    }
    duration = 0.0;
  }
  if(pending_columns_.empty()) {
    return;
  }
  const uint32_t first_id = static_cast<uint32_t>(initial_state_.size());
  std::vector<uint32_t> ids;
  std::vector<std::array<float, 3>> positions;
  std::vector<shift::core::sph::RaisedColumns> raised(columns_.size());
  for(size_t c = 0; c < columns_.size(); c++) {
    raised[c].origin = {columns_[c].x[0], columns_[c].y[0]};
    raised[c].spacing = spacing_;
    raised[c].nx = columns_[c].nx;
    raised[c].ny = columns_[c].ny;
  }
  std::vector<std::array<size_t, 2>> short_of;
  std::sort(pending_columns_.begin(), pending_columns_.end());
  for(const auto& [c, column] : pending_columns_) {
    SurfaceColumns& columns = columns_[c];
    pending_flags_[pending_offsets_[c] + column] = 0;
    const long i = long(column % size_t(columns.nx));
    const long j = long(column / size_t(columns.nx));
    const double cx = columns.x[0] + (i + 0.5) * spacing_;
    const double cy = columns.y[0] + (j + 0.5) * spacing_;
    const ksl_vec3_t point = {{cx, cy, 0.0}};
    ksl_vec3_t surface, normal;
    const float lift =
      columns.pressed[column] ? 0.5f * float(spacing_) : 0.f;
    if(!columns.terrain->Query(point, surface, normal) ||
       !std::isfinite(surface.z) ||
       (std::fabs(float(surface.z) - columns.z[column]) < 1e-5f &&
        lift == columns.lift[column])) {
      continue;
    }
    /* z down: the top of the markers' place, a spacing under the particles
    resting on it, and where it is now; the share of the way to it that
    the step closes, the first order lag of the tracking time */
    const float target = float(surface.z) - lift;
    const float from = columns.z[column] - columns.lift[column];
    const float share =
      static_cast<float>(TrackingShare(duration, columns.tracking_time));
    float base = from + share * (target - from);
    if(std::fabs(target - base) < 1e-5f) {
      base = target;
    } else {
      short_of.push_back({c, column});
    }
    /* risen, the rim of a rut, or pressed */
    if(base < from) {
      raised[c].columns.push_back(long(column));
      raised[c].surface.push_back(base);
    }
    columns.z[column] = base + lift;
    columns.lift[column] = lift;
    for(uint32_t k = 0; k < columns.count[column]; k++) {
      const uint32_t marker = columns.first[column] + k;
      std::array<float, 3>& p = terrain_markers_[marker];
      p[2] = base + float((k + 0.5) * spacing_);
      domain_[4] = std::max(domain_[4], p[2] + float(spacing_));
      ids.push_back(first_id + marker);
      positions.push_back(p);
    }
  }
  /* those short of their places follow on over the next steps */
  pending_columns_.clear();
  for(const auto& [c, column] : short_of) {
    pending_flags_[pending_offsets_[c] + column] = 1;
    pending_columns_.push_back({c, column});
  }
  if(solver_ && !ids.empty()) {
    solver_->MoveMarkers(ids, positions, raised, duration);
    positions_read_ = false;
  }
}

/*!
The impulses of the markers are about the origin of the inertial frame, the
frame of the particles; the load is their mean over duration, or with a
load_time_constant \f$\tau\f$ the output of a first order filter of it,
\f$f \leftarrow f + (1 - e^{-\Delta t / \tau}) (\bar f - f)\f$, the exact
step of \f$\tau \dot f = \bar f - f\f$ over the step \f$\Delta t\f$ for a mean
\f$\bar f\f$ held over it
*/
void shift::core::force_module::SphFluid::UpdateBodyLoads(double duration) {
  std::vector<std::array<double, 6>> impulses;
  solver_->GetImpulses(impulses);
  /* the share of the new mean load, 1 without a filter */
  const double share = load_time_constant_ > 0.0
                         ? -std::expm1(-duration / load_time_constant_)
                         : 1.0;
  for(size_t b = 0; b < bodies_.size(); b++) {
    ksl_coscrew_t& load = body_loads_[b];
    for(int k = 0; k < 3; k++) {
      load.lin.at[k] += share * (impulses[b][k] / duration - load.lin.at[k]);
      load.ang.at[k] +=
        share * (impulses[b][3 + k] / duration - load.ang.at[k]);
      body_impulses_[b].lin.at[k] += impulses[b][k];
      body_impulses_[b].ang.at[k] += impulses[b][3 + k];
    }
  }
}

void shift::core::force_module::SphFluid::Service(const double*, double*) {
  for(size_t b = 0; b < bodies_.size(); b++) {
    if(load_indices_[b] == -2) {
      load_indices_[b] = context_->GetBodyLoadIndex(bodies_[b]);
    }
    context_->AddBodyLoad(load_indices_[b], body_loads_[b]);
  }
}

void shift::core::force_module::SphFluid::UpdateOutputs(double, const double*) {
  const shift::core::sph::State& state = get_positions();
  double mass = 0.0, moment[3] = {0.0, 0.0, 0.0};
  for(size_t k = 0; k < state.size(); k++) {
    if(state.kind[k] & shift::core::sph::State::kMarker) {
      continue;
    }
    const std::array<float, 4>& p = state.position[k];
    if(has_domain_ && IsOutOfDomain(domain_, p[0], p[1], p[2])) {
      continue;
    }
    mass += p[3];
    for(int c = 0; c < 3; c++) {
      moment[c] += p[3] * p[c];
    }
  }
  if(mass > 0.0) {
    center_x_ = moment[0] / mass;
    center_y_ = moment[1] / mass;
    center_z_ = moment[2] / mass;
  }
  lost_output_ = double(lost_particles_);
  below_output_ = double(particles_below_);
}

void shift::core::force_module::SphFluid::Restart() {
  solver_.reset();
  positions_read_ = false;
  lost_particles_ = 0;
  device_ptr_.reset();
  started_ = false;
  time_ = last_time_ = 0.0;
  body_loads_.assign(bodies_.size(), ksl_coscrew_t{});
  body_impulses_.assign(bodies_.size(), ksl_coscrew_t{});
  still_water_.waves.Restart();
}

void shift::core::force_module::SphFluid::GetParticles(
  shift::core::sph::State& state) {
  if(solver_) {
    solver_->GetState(state);
  } else {
    Bound();
    state = initial_state_;
  }
}

const shift::core::sph::State&
shift::core::force_module::SphFluid::get_positions() {
  if(!solver_) {
    Bound();
    return initial_state_;
  }
  if(!positions_read_) {
    solver_->GetPositions(positions_);
    positions_read_ = true;
    if(has_domain_) {
      size_t lost = 0;
      for(size_t k = 0; k < positions_.size(); k++) {
        const std::array<float, 4>& p = positions_.position[k];
        lost += !(positions_.kind[k] & shift::core::sph::State::kMarker) &&
                IsOutOfDomain(domain_, p[0], p[1], p[2]);
      }
      if(lost > 0 && lost_particles_ == 0) {
        SHIFT_WARNING("SPH fluid " + get_name() + ": " +
                      std::to_string(lost) +
                      " particles left the domain, through the markers under "
                      "a terrain or off its sides; they are lost to the "
                      "liquid (get_lost_particles)");
      }
      lost_particles_ = lost;
    }
    /* the check of the sweep: none below a terrain's surface, beyond the
    rounding of floats */
    const std::vector<shift::core::sph::HeightGrid>& grids =
      solver_->get_height_grids();
    const float alpha = solver_->HeightBlend(solver_->get_time());
    size_t below = 0;
    for(size_t k = 0; k < positions_.size(); k++) {
      if(positions_.kind[k] & shift::core::sph::State::kMarker) {
        continue;
      }
      const std::array<float, 4>& p = positions_.position[k];
      for(const shift::core::sph::HeightGrid& grid : grids) {
        float z, z_x, z_y, z_a;
        if(shift::core::sph::HeightAt(grid,
                                      solver_->get_height_levels().data(),
                                      p[0], p[1], alpha, z, z_x, z_y, z_a) &&
           p[2] > z + 1e-6f * (1.0f + std::fabs(z))) {
          below++;
          break;
        }
      }
    }
    particles_below_ = below;
  }
  return positions_;
}

float shift::core::force_module::SphFluid::SurfaceLevel(
  const shift::core::terrain::Base& terrain, double x, double y) {
  const ksl_vec3_t point = {{x, y, 0.0}};
  ksl_vec3_t surface, normal;
  if(!terrain.Query(point, surface, normal) || !std::isfinite(surface.z)) {
    /* none: far below, so no particle meets it */
    return 1e30f;
  }
  return static_cast<float>(surface.z);
}

void shift::core::force_module::SphFluid::MoveHeights(double t) {
  if(!solver_) {
    return;
  }
  std::vector<uint32_t> nodes;
  std::vector<float> levels;
  for(uint32_t node : height_pending_) {
    height_flags_[node] = 0;
    /* the grid of the node */
    size_t g = 0;
    while(g + 1 < height_grids_.size() &&
          node >= height_grids_[g + 1].offset / 2) {
      g++;
    }
    const shift::core::sph::HeightGrid& grid = height_grids_[g];
    const uint32_t local = node - grid.offset / 2;
    const uint32_t i = local % grid.nx, j = local / grid.nx;
    const float z = SurfaceLevel(*height_terrains_[g],
                                 double(grid.x0) + i * double(grid.spacing),
                                 double(grid.y0) + j * double(grid.spacing));
    if(z != height_levels_[2 * size_t(node) + 1]) {
      height_levels_[2 * size_t(node)] = height_levels_[2 * size_t(node) + 1];
      height_levels_[2 * size_t(node) + 1] = z;
      nodes.push_back(node);
      levels.push_back(z);
    }
  }
  height_pending_.clear();
  solver_->MoveHeights(nodes, levels, last_time_, t);
}
