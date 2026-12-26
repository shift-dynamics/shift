/* the waves on the still water around an SPH liquid (SphFluid's
still_water, its waves: sph::StillWaves), apart from sph_fluid.cc */

#include <cmath>

#include "ksl/vec3.h"
#include "shift/core/context.h"
#include "shift/core/force_module/sph_fluid.h"
#include "shift/core/model_parameters.h"
#include "shift/core/terrain/base.h"

/*!
The grid lies over the still water's extent where the bed of the first
terrain (along the inertial z axis, as Bound takes it) is under the level,
the depth there its distance under it; where the terrain has no surface the
water is taken as deep.
*/
shift::core::sph::StillWaves*
shift::core::force_module::SphFluid::get_still_waves() {
  const SphFluidStillWater* still = get_still_water();
  std::array<double, 4> box;
  double absorbing = 0.0;
  if(!still || !still->waves.enabled || !get_terrain_box(box, absorbing)) {
    return nullptr;
  }
  shift::core::sph::StillWaves& waves = still_water_.waves;
  if(waves_set_up_) {
    return &waves;
  }
  Bound();
  const std::string& name = terrain_parameter_.get_data().front()->terrain;
  const shift::core::terrain::Base* ground = nullptr;
  for(shift::core::terrain::Base* terrain : context_->get_active_terrain()) {
    if(terrain->get_name() == name) {
      ground = terrain;
      break;
    }
  }
  if(!ground) {
    return nullptr;
  }
  shift::core::sph::StillWaves::Region region;
  region.level = still->level;
  region.extent = {still->x[0], still->x[1], still->y[0], still->y[1]};
  region.box = box;
  region.absorbing = absorbing;
  region.spacing = spacing_;
  region.smoothing = smoothing_ratio_ * spacing_;
  region.gravity =
    ksl_vec3_l2norm(context_->get_model_parameters().get_gravity());
  waves.Setup(region, [ground](double x, double y) {
    const ksl_vec3_t point = {{x, y, 0.0}};
    ksl_vec3_t surface, normal;
    if(!ground->Query(point, surface, normal)) {
      return static_cast<double>(NAN);
    }
    return surface.z;
  });
  waves_set_up_ = true;
  return &waves;
}

void shift::core::force_module::SphFluid::AdvanceWaves(double t) {
  shift::core::sph::StillWaves* waves = get_still_waves();
  if(!waves || !waves->Due(t)) {
    return;
  }
  std::vector<double> surface_z;
  shift::core::sph::StillWaves::SurfaceZ(
    get_positions(), spacing_, smoothing_ratio_ * spacing_ * waves->smoothing,
    waves->get_drive_points(), surface_z);
  waves->Advance(t, surface_z);
}
