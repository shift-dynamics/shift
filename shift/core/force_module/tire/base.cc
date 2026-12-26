#include "shift/core/force_module/tire/base.h"
#include "shift/core/terrain/base.h"

#include <cmath>
#include <vector>

#include "ksl/SE3.h"
#include "ksl/coscrew.h"
#include "ksl/screw.h"
#include "ksl/vec3.h"

#include "shift/core/assembly.h"
#include "shift/core/body/base.h"
#include "shift/core/checkpoint.h"
#include "shift/core/context.h"
#include "shift/core/tangents.h"
#include "shift/core/exception.h"
#include "shift/core/factory.h"
#include "shift/core/frame.h"
#include "shift/core/log.h"
#include "shift/core/utility.h"

bool shift::core::force_module::tire::Base::registered_ =
  shift::core::Factory<shift::core::force_module::Base>::get()->RegisterModule(
    "tire", shift::core::force_module::tire::Base::Create);

std::unique_ptr<shift::core::force_module::tire::Base>
shift::core::force_module::tire::Base::Create() {
  return std::make_unique<shift::core::force_module::tire::Base>();
}

void shift::core::force_module::tire::Base::DeclareParameters() {
  shift::core::force_module::Base::DeclareParameters();
  DeclareParameter("tire_type", &tire_type_,
                   "tire model: \"fiala\", \"pac2002\", \"bekker_wong\", "
                   "\"iowa\", \"ancf\" (a layered shell body of its own) or "
                   "\"ring\" (a rim and tread nodes, RingTire)",
                   true,
                   {"fiala", "pac2002", "bekker_wong", "iowa", "ancf", "ring"});
  DeclareParameter("wheel_body", &wheel_body_name_,
                   "name of the wheel body, in the same assembly; the wheel "
                   "spins about the y axis of its origin frame",
                   true);

  DeclareParameter("fiala", &fiala_, "the Fiala tire; optional", false);
  DeclareParameter("pac2002", &pac2002_, "the PAC2002 tire", false);
  DeclareParameter("bekker_wong", &bekker_wong_, "the Bekker-Wong wheel",
                   false);
  DeclareParameter("iowa", &iowa_, "the Iowa tire; optional", false);
  DeclareParameter("ancf", &ancf_,
                   "the ANCF tire: tire_body, pressure and contact", false);
  DeclareParameter("ring", &ring_,
                   "the ring tire (RingTire): rim, tread nodes, sidewalls, "
                   "pressure and contact",
                   false);
  DeclareParameter("conform", &conform_,
                   "draw the tire of a tire model conforming to the ground "
                   "(Conform): geometry, rim_radius, bulge and nodes; true is "
                   "{}; only the drawing, not the forces (optional)",
                   false);
}

std::string shift::core::force_module::tire::Base::FindFile(
  const std::string& name) const {
  const std::string file = context_->FindFile(name, get_source());
  if(!file.empty()) {
    return file;
  }
  throw shift::core::Exception("Tire " + get_name() + ": file " + name +
                               " not found");
}

void shift::core::force_module::tire::Base::ReadJSON(Json::Value& json_value) {
  /* "conform": true is "conform": {}, false none */
  conform_given_ = false;
  if(json_value.isMember("conform")) {
    Json::Value& conform = json_value["conform"];
    if(conform.isBool()) {
      if(conform.asBool()) {
        conform = Json::Value(Json::objectValue);
      } else {
        json_value.removeMember("conform");
      }
    }
    conform_given_ = json_value.isMember("conform");
  }
  for(const std::string& key : json_value.getMemberNames()) {
    if(key != "comment" && Find(key) == nullptr) {
      throw shift::core::Exception(
        "Tire: unknown member \"" + key + "\"; the parameters of a tire are "
        "in the block of its model: \"fiala\", \"pac2002\", \"bekker_wong\", "
        "\"iowa\" or \"ancf\"");
    }
  }
  force_module::Base::ReadJSON(json_value);
}

void shift::core::force_module::tire::Base::Load() {
  if(tire_type_ == "fiala") {
    model_ = &fiala_;
  } else if(tire_type_ == "pac2002") {
    const std::string prefix = "Tire " + get_name() + ": ";
    Pac2002& tire = pac2002_;
    if(tire.definition.empty()) {
      throw shift::core::Exception(prefix + "pac2002 requires a definition "
                                            "(.tir property file)");
    }
    Pac2002Coefficients coefficients =
      Pac2002Coefficients::Read(FindFile(tire.definition));
    bool mirror = coefficients.mirror;
    if(!tire.mounted_side.empty()) {
      if(tire.mounted_side != "left" && tire.mounted_side != "right") {
        throw shift::core::Exception(prefix + "mounted_side must be "
                                              "\"left\" or \"right\"");
      }
      mirror = mirror != ((tire.mounted_side == "left") !=
                          coefficients.measured_left);
    }
    if(mirror) {
      coefficients.Mirror();
    }
    if(coefficients.relaxation != tire.use_transient_slip) {
      SHIFT_INFO(prefix + "the property file " +
                 (coefficients.relaxation ? "enables" : "disables") +
                 " relaxation; use_transient_slip is " +
                 (tire.use_transient_slip ? "true" : "false"));
    }
    tire.Configure(
      coefficients,
      ksl_vec3_l2norm(context_->get_model_parameters().get_gravity()));
    model_ = &tire;
  } else if(tire_type_ == "bekker_wong") {
    bekker_wong_.ResolveSoil("Tire " + get_name());
    model_ = &bekker_wong_;
  } else if(tire_type_ == "iowa") {
    iowa_.ResolveSoil("Tire " + get_name());
    model_ = &iowa_;
  } else if(tire_type_ == "ring") {
    if(conform_given_) {
      conform_.Prepare("Tire " + get_name());
    }
    ring_.Prepare("Tire " + get_name(),
                  *context_->get_model_parameters().get_gravity());
    model_ = nullptr;
    equation_count_ = 0;
    q_0_.clear();
    force_w_ = ksl_coscrew(0, 0, 0, 0, 0, 0);
    DeclareOutputs(OutputNames(), &outputs_,
                   "an output of the tire (see the tire models)");
    return;
  } else if(tire_type_ == "ancf") {
    if(conform_given_) {
      throw shift::core::Exception(
        "Tire " + get_name() +
        ": conform is for the Fiala, Iowa and PAC2002 tires; an ancf tire "
        "deforms of itself");
    }
    ancf_.Prepare("Tire " + get_name());
    model_ = nullptr;
    equation_count_ = 0;
    q_0_.clear();
    force_w_ = ksl_coscrew(0, 0, 0, 0, 0, 0);
    DeclareOutputs(OutputNames(), &outputs_,
                   "an output of the tire (see the tire models)");
    return;
  } else {
    throw shift::core::Exception("Tire " + get_name() + ": tire_type \"" +
                                 tire_type_ + "\" is not supported");
  }
  model_->Prepare();
  if(conform_given_) {
    if(tire_type_ == "bekker_wong") {
      throw shift::core::Exception(
        "Tire " + get_name() +
        ": conform is for the Fiala, Iowa and PAC2002 tires");
    }
    conform_.Prepare("Tire " + get_name());
  }
  equation_count_ = model_->get_state_count();
  q_0_.assign(equation_count_, 0.0);
  force_w_ = ksl_coscrew(0, 0, 0, 0, 0, 0);
  DeclareOutputs(OutputNames(), &outputs_,
                 "an output of the tire (see the tire models)");
}

void shift::core::force_module::tire::Base::Connect() {
  if(parent_assembly_ptr_ == nullptr) {
    throw shift::core::Exception("No parent assembly set for tire " +
                                 get_name());
  }
  try {
    wheel_body_ = (*parent_assembly_ptr_)["bodies"][wheel_body_name_]
                    .get_data<shift::core::body::Base>();
  } catch(...) {
    wheel_body_ = nullptr;
  }
  if(wheel_body_ == nullptr) {
    throw shift::core::Exception("Tire " + get_name() + ": wheel body '" +
                                 wheel_body_name_ +
                                 "' not found in its assembly");
  }
  wheel_origin_ = nullptr;
  for(auto& frame : wheel_body_->get_frames()) {
    if(frame->is_origin()) {
      wheel_origin_ = frame.get();
    }
  }
  if(wheel_origin_ == nullptr) {
    throw shift::core::Exception("Tire " + get_name() +
                                 ": wheel body has no origin frame");
  }
  load_index_ = -2;
  if(tire_type_ == "ancf") {
    ancf_.Connect("Tire " + get_name(), parent_assembly_ptr_);
  }
}

int shift::core::force_module::tire::Base::get_wheel_frame_index() const {
  return wheel_origin_ ? int(wheel_origin_->get_index()) : -1;
}

void shift::core::force_module::tire::Base::FindContact() {
  assert(context_);
  if(!model_ || !wheel_origin_ || !wheel_body_) {
    return; // not on rigid wheels (ancf)
  }
  const ksl_SE3_t hub = context_->get_dhva().d[wheel_origin_->get_index()];
  const ksl_screw_t velocity =
    context_->GetBodyVelocity(context_->GetBodyLoadIndex(wheel_body_));
  UpdateContact(hub, velocity);
  contact_.omega = ksl_dot_vv(&hub.R.v1, &velocity.ang);
}

/* port of the contact search of the original Fiala implementation, steps
numbered as in the source */
void shift::core::force_module::tire::Base::UpdateContact(
  const ksl_SE3_t& hub, const ksl_screw_t& velocity) {

  contact_.in_contact = false;
  contact_.depth = 0.0;
  contact_.soil = nullptr;
  contact_.friction_sum = contact_.friction_share = 0.0;
  const int segments = model_->get_contact_segments();
  if(segments > 0) {
    UpdateSlicedContact(hub, velocity, segments);
    return;
  }
  const double r0 = model_->get_unloaded_radius();

  const ksl_vec3_t& center = hub.t;
  const ksl_vec3_t& wheel_normal = hub.R.v1; // spin axis: hub y axis

  /* the terrain is taken as the plane tangent to it at the contact point:
  a point on it and its normal into the terrain (+z, z down, for the flat
  ground at z = 0 without terrains). The contact point is not known until the
  plane is, so the plane is first taken under the wheel center, then under
  the contact point found with it. */
  const auto& terrains = context_->get_active_terrain();
  ksl_vec3_t plane_point = {{center.x, center.y, 0.0}};
  ksl_vec3_t terrain_normal = {{0.0, 0.0, 1.0}};
  auto query = [&](const ksl_vec3_t& p) {
    for(auto terrain : terrains) {
      if(terrain->Query(p, plane_point, terrain_normal)) {
        return;
      }
    }
    plane_point = {{p.x, p.y, 0.0}};
    terrain_normal = {{0.0, 0.0, 1.0}};
  };

  ksl_vec3_t x_direction, down, lowest;
  double sin_tilt = 0.0, depth = 0.0;
  const int passes = terrains.empty() ? 1 : 3;
  for(int pass = 0; pass < passes; pass++) {
    query(pass == 0 ? center : lowest);

    /* no contact if the disc center is below the terrain or farther above
    it than the radius */
    const ksl_vec3_t r = {{center.x - plane_point.x, center.y - plane_point.y,
                           center.z - plane_point.z}};
    const double height = -ksl_dot_vv(&r, &terrain_normal); // center above
    if(height <= 0.0 || height >= r0) {
      return;
    }

    /* 4: heading in the terrain plane; a wheel lying flat has no contact */
    ksl_cross_vv(&wheel_normal, &terrain_normal, &x_direction);
    sin_tilt = ksl_vec3_l2norm(&x_direction);
    if(sin_tilt < 0.01) {
      return;
    }

    /* 6: lowest point of the disc, toward the terrain */
    ksl_cross_vv(&x_direction, &wheel_normal, &down);
    lowest = center;
    for(int i = 0; i < 3; i++) {
      lowest.at[i] += r0 / sin_tilt * down.at[i];
    }
    const ksl_vec3_t q = {{lowest.x - plane_point.x, lowest.y - plane_point.y,
                           lowest.z - plane_point.z}};
    depth = ksl_dot_vv(&q, &terrain_normal);
  }
  /* a cambered wheel touches the terrain with the lower edge of its tread
  first: the middle of the rim is up to half the width times the tilt of the
  axle out of the terrain plane above it */
  const double margin = model_->get_half_width() *
                        std::fabs(ksl_dot_vv(&wheel_normal, &terrain_normal));
  if(depth + margin <= 0.0) {
    return;
  }

  /* the origin of the contact frame is the lowest point projected onto the
  terrain plane */
  ksl_vec3_normalize(&x_direction);
  SetContact(hub, velocity, x_direction, terrain_normal,
             {{lowest.x - depth * terrain_normal.x,
               lowest.y - depth * terrain_normal.y,
               lowest.z - depth * terrain_normal.z}},
             depth);
}

void shift::core::force_module::tire::Base::UpdateSlicedContact(
  const ksl_SE3_t& hub, const ksl_screw_t& velocity, int segments) {
  const double radius = model_->get_unloaded_radius();
  const ksl_vec3_t& axle = hub.R.v1;
  /* the lines of the slices across the tread: lines of them, each in the
  middle of an equal strip of the width, along the axle from the hub; one,
  in the wheel's plane, by default */
  const int lines = std::max(model_->get_contact_lateral_segments(), 1);
  const double width = lines > 1 ? model_->get_contact_width() : 0.0;
  ksl_vec3_t center = hub.t;

  /* the wheel's plane: the heading, level, and the direction in it that points
  most down; a wheel lying flat has no contact */
  const ksl_vec3_t z_axis = {{0.0, 0.0, 1.0}};
  ksl_vec3_t heading, down;
  ksl_cross_vv(&axle, &z_axis, &heading);
  if(ksl_vec3_l2norm(&heading) < 0.01) {
    return;
  }
  ksl_vec3_normalize(&heading);
  ksl_cross_vv(&heading, &axle, &down);

  /* a point of the lower half of the rim, the terrain beneath it, and the
  terrain's slopes there: its normal is along (slope_x, slope_y, 1) */
  struct Sample {
    ksl_vec3_t rim;
    double ground, slope_x, slope_y;
    double depth() const {
      return rim.z - ground;
    }
  };
  const auto& terrains = context_->get_active_terrain();
  auto sample = [&](int j) {
    const double along = radius * (2.0 * j / segments - 1.0);
    const double below = std::sqrt(std::max(radius * radius - along * along, 0.0));
    Sample s;
    for(int i = 0; i < 3; i++) {
      s.rim.at[i] = center.at[i] + along * heading.at[i] + below * down.at[i];
    }
    s.ground = 0.0;
    s.slope_x = s.slope_y = 0.0;
    for(auto terrain : terrains) {
      ksl_vec3_t surface, normal;
      if(terrain->Query(s.rim, surface, normal)) {
        s.ground = surface.z;
        s.slope_x = normal.x / normal.z;
        s.slope_y = normal.y / normal.z;
        break;
      }
    }
    return s;
  };

  /* the area below the terrain of each slice, a trapezoid or a triangle,
  with sums for the centroid and the mean normal, over every line */
  double area = 0.0;
  ksl_vec3_t moment = {{0.0, 0.0, 0.0}}, normal_sum = {{0.0, 0.0, 0.0}};
  for(int line = 0; line < lines; line++) {
    if(lines > 1) {
      const double offset = width * ((2.0 * line + 1.0) / (2.0 * lines) - 0.5);
      for(int i = 0; i < 3; i++) {
        center.at[i] = hub.t.at[i] + offset * axle.at[i];
      }
    }
    Sample a = sample(0);
    for(int j = 1; j <= segments; j++) {
      const Sample b = sample(j);
      const double d_a = a.depth(), d_b = b.depth();
      if(d_a > 0.0 || d_b > 0.0) {
        const double length = std::hypot(b.rim.x - a.rim.x, b.rim.y - a.rim.y);
        double part, along, height;
        if(d_a > 0.0 && d_b > 0.0) {
          part = 0.5 * (d_a + d_b) * length;
          along = (d_a + 2.0 * d_b) / (3.0 * (d_a + d_b));
          const double rim = a.rim.z * a.rim.z + a.rim.z * b.rim.z +
                             b.rim.z * b.rim.z;
          const double ground = a.ground * a.ground + a.ground * b.ground +
                                b.ground * b.ground;
          height = (rim - ground) / (3.0 * (d_a + d_b));
        } else {
          /* the rim crosses the terrain within the slice, at the fraction
          crossing; the triangle is on the side of the deeper end */
          const double crossing = d_a / (d_a - d_b);
          const double cross_z =
            a.ground + crossing * (b.ground - a.ground);
          const Sample& deep = d_a > 0.0 ? a : b;
          const double base = d_a > 0.0 ? crossing : 1.0 - crossing;
          part = 0.5 * deep.depth() * base * length;
          along = d_a > 0.0 ? base / 3.0 : 1.0 - base / 3.0;
          height = (deep.ground + deep.rim.z + cross_z) / 3.0;
        }
        const double slope_x = a.slope_x + along * (b.slope_x - a.slope_x);
        const double slope_y = a.slope_y + along * (b.slope_y - a.slope_y);
        const double size = std::sqrt(1.0 + slope_x * slope_x + slope_y * slope_y);
        area += part;
        moment.x += part * (a.rim.x + along * (b.rim.x - a.rim.x));
        moment.y += part * (a.rim.y + along * (b.rim.y - a.rim.y));
        moment.z += part * height;
        normal_sum.x += part * slope_x / size;
        normal_sum.y += part * slope_y / size;
        normal_sum.z += part / size;
      }
      a = b;
    }
  }
  if(!(area > 0.0)) {
    return;
  }

  /* the half angle of the circular segment of this area, by Newton's method
  on theta - sin(2 theta) / 2 = area / r^2, from the half disc; its
  derivative, 1 - cos(2 theta), is positive between 0 and pi */
  const double line_area = lines > 1 ? area / lines : area;
  const double target = std::min(line_area / (radius * radius), M_PI);
  double theta = 0.5 * M_PI;
  for(int i = 0; i < 50; i++) {
    const double step = (theta - 0.5 * std::sin(2.0 * theta) - target) /
                        (1.0 - std::cos(2.0 * theta));
    theta = std::min(std::max(theta - step, 0.5 * theta), M_PI);
    if(std::fabs(step) < 1e-10) {
      break;
    }
  }
  const double depth = radius * (1.0 - std::cos(theta));

  /* the heading in the terrain plane, and the frame at the centroid */
  ksl_vec3_normalize(&normal_sum);
  ksl_cross_vv(&axle, &normal_sum, &heading);
  if(ksl_vec3_l2norm(&heading) < 0.01) {
    return;
  }
  ksl_vec3_normalize(&heading);
  SetContact(hub, velocity, heading, normal_sum,
             {{moment.x / area, moment.y / area, moment.z / area}}, depth);
}

void shift::core::force_module::tire::Base::SetContact(
  const ksl_SE3_t& hub, const ksl_screw_t& velocity,
  const ksl_vec3_t& x_direction, const ksl_vec3_t& terrain_normal,
  const ksl_vec3_t& origin, double depth) {
  const ksl_vec3_t& center = hub.t;
  const ksl_vec3_t& wheel_normal = hub.R.v1;

  /* 15 */
  contact_.depth = depth;
  contact_.in_contact = true;
  /* the soil of the terrain under the contact, if one has soil there */
  contact_.soil = nullptr;
  for(auto terrain : context_->get_active_terrain()) {
    if((contact_.soil = terrain->SoilAt(origin))) {
      break;
    }
  }
  /* and the friction of its surface materials, if they give one */
  contact_.friction_sum = contact_.friction_share = 0.0;
  for(auto terrain : context_->get_active_terrain()) {
    if(terrain->FrictionAt(origin, &contact_.friction_sum,
                           &contact_.friction_share)) {
      break;
    }
  }

  /* 10 - 14: contact frame, x heading, z terrain normal, y = z x x */
  ksl_vec3_t y_direction;
  ksl_cross_vv(&terrain_normal, &x_direction, &y_direction);
  ksl_SE3_t& w = contact_.w_frame;
  w.R.v0 = x_direction;
  w.R.v1 = y_direction;
  w.R.v2 = terrain_normal;
  w.t = origin;

  /* 16 - 17: velocity of the wheel's material point at the contact point,
  in the w frame; the spatial velocity is referred to the fixed origin, so
  the velocity of a point p is v + w x p */
  ksl_vec3_t w_cross_p;
  ksl_cross_vv(&velocity.ang, &w.t, &w_cross_p);
  ksl_vec3_t contact_velocity = {{velocity.lin.x + w_cross_p.x,
                                  velocity.lin.y + w_cross_p.y,
                                  velocity.lin.z + w_cross_p.z}};
  contact_.contact_velocity_w = {{ksl_dot_vv(&w.R.v0, &contact_velocity),
                                  ksl_dot_vv(&w.R.v1, &contact_velocity),
                                  ksl_dot_vv(&w.R.v2, &contact_velocity)}};

  /* 20: hub velocity along the heading */
  ksl_vec3_t w_cross_c;
  ksl_cross_vv(&velocity.ang, &center, &w_cross_c);
  ksl_vec3_t hub_velocity = {{velocity.lin.x + w_cross_c.x,
                              velocity.lin.y + w_cross_c.y,
                              velocity.lin.z + w_cross_c.z}};
  contact_.vx = ksl_dot_vv(&hub_velocity, &x_direction);

  /* velocity of the contact center: the material velocity at the w frame
  origin less the spin, (w . a) a x (p - c) */
  const double spin = ksl_dot_vv(&velocity.ang, &wheel_normal);
  ksl_vec3_t arm = {{w.t.x - center.x, w.t.y - center.y, w.t.z - center.z}};
  ksl_vec3_t spin_velocity;
  ksl_cross_vv(&wheel_normal, &arm, &spin_velocity);
  ksl_vec3_t center_velocity = {{contact_velocity.x - spin * spin_velocity.x,
                                 contact_velocity.y - spin * spin_velocity.y,
                                 contact_velocity.z - spin * spin_velocity.z}};
  contact_.center_velocity_w = {{ksl_dot_vv(&w.R.v0, &center_velocity),
                                 ksl_dot_vv(&w.R.v1, &center_velocity),
                                 ksl_dot_vv(&w.R.v2, &center_velocity)}};

  /* hub velocity and angular velocity of the wheel in the w frame */
  contact_.hub_velocity_w = {{ksl_dot_vv(&w.R.v0, &hub_velocity),
                              ksl_dot_vv(&w.R.v1, &hub_velocity),
                              ksl_dot_vv(&w.R.v2, &hub_velocity)}};
  contact_.angular_velocity_w = {{ksl_dot_vv(&w.R.v0, &velocity.ang),
                                  ksl_dot_vv(&w.R.v1, &velocity.ang),
                                  ksl_dot_vv(&w.R.v2, &velocity.ang)}};

  /* the hub in the w frame */
  const ksl_vec3_t to_hub = {{center.x - w.t.x, center.y - w.t.y,
                              center.z - w.t.z}};
  contact_.hub_w = {{ksl_dot_vv(&w.R.v0, &to_hub),
                     ksl_dot_vv(&w.R.v1, &to_hub),
                     ksl_dot_vv(&w.R.v2, &to_hub)}};

  /* spin axis in the w frame */
  contact_.spin_axis_w = {{ksl_dot_vv(&w.R.v0, &wheel_normal),
                           ksl_dot_vv(&w.R.v1, &wheel_normal),
                           ksl_dot_vv(&w.R.v2, &wheel_normal)}};
}

bool shift::core::force_module::tire::Base::Concurrent() const {
  return tire_type_ == "ring" || tire_type_ == "iowa" ||
         tire_type_ == "fiala" || tire_type_ == "pac2002";
}

void shift::core::force_module::tire::Base::Service(const double* y,
                                                    double* dy) {
  if(tire_type_ == "ancf") {
    assert(context_);
    ancf_.Apply(context_, y);
    return;
  }
  /* evaluated already in this evaluation of the forces, with the other
  tires of its group (Context::EvaluateTireGroup) */
  if(!evaluated_ || evaluation_ != context_->get_force_evaluation()) {
    Evaluate(y, dy);
  }
  evaluated_ = false;
  if(pending_apply_) {
    context_->AddBodyLoad(load_index_, pending_load_);
  }
}

void shift::core::force_module::tire::Base::Evaluate(const double* y,
                                                     double* dy) {
  assert(tire_type_ != "ancf");
  evaluated_ = true;
  evaluation_ = context_->get_force_evaluation();
  pending_apply_ = false;
  if(load_index_ == -2) {
    load_index_ = context_->GetBodyLoadIndex(wheel_body_);
  }
  if(tire_type_ == "ring") {
    const ksl_SE3_t& hub = context_->get_dhva().d[wheel_origin_->get_index()];
    const ksl_screw_t velocity = context_->GetBodyVelocity(load_index_);
    const bool started = ring_.is_started();
    const ksl_coscrew_t load = ring_.RimLoad(context_, hub, velocity, true);
    if(!started) {
      RingOutputs(hub, velocity);
    }
    pending_load_ = load;
    pending_apply_ = load_index_ >= 0;
    return;
  }
  assert(context_ && model_ && wheel_origin_);
  const ksl_SE3_t& hub = context_->get_dhva().d[wheel_origin_->get_index()];
  const ksl_screw_t velocity = context_->GetBodyVelocity(load_index_);

  const ksl_coscrew_t load =
    WheelLoad(hub, velocity, y + state_offset_, dy + state_offset_);
  pending_load_ = load;
  pending_apply_ = contact_.in_contact;
}

std::vector<std::string>
shift::core::force_module::tire::Base::OutputNames() const {
  if(tire_type_ == "ancf") {
    return {"contact_force_x", "contact_force_y", "contact_force_z",
            "contact_nodes"};
  }
  if(tire_type_ == "ring") {
    return {"deflection",   "slip",          "slip_angle",
            "normal_force", "longitudinal_force", "lateral_force",
            "aligning_moment", "contact_nodes", "pressure"};
  }
  if(tire_type_ == "iowa" || tire_type_ == "fiala" ||
     tire_type_ == "pac2002") {
    return {"deflection",         "slip",          "slip_angle",
            "normal_force",       "longitudinal_force", "lateral_force",
            "aligning_moment"};
  }
  if(tire_type_ != "bekker_wong") {
    return {};
  }
  return {"sinkage",    "slip",   "drawbar_pull", "load",
          "shear_torque", "camber", "side_force"};
}

void shift::core::force_module::tire::Base::UpdateOutputs(double,
                                                          const double*) {
  /* in place: the outputs point into outputs_, sized in Load */
  if(tire_type_ == "ancf") {
    assert(outputs_.size() == 4);
    for(int c = 0; c < 3; c++) {
      outputs_[size_t(c)] = ancf_.get_contact_force().at[c];
    }
    outputs_[3] = ancf_.get_contact_nodes();
    return;
  }
  if(tire_type_ == "ring") {
    return; // set at each accepted step (RingOutputs)
  }
  const bool touching = contact_.in_contact;
  /* the Iowa, Fiala and PAC2002 tires: the same outputs, the forces in the
  contact (w) frame */
  const auto wheel_outputs = [&](double slip, double slip_angle) {
    assert(outputs_.size() == 7);
    outputs_[0] = touching ? contact_.depth : 0.0;
    outputs_[1] = slip;
    outputs_[2] = slip_angle;
    outputs_[3] = touching ? -force_w_.lin.z : 0.0;
    outputs_[4] = touching ? force_w_.lin.x : 0.0;
    outputs_[5] = touching ? force_w_.lin.y : 0.0;
    outputs_[6] = touching ? force_w_.ang.z : 0.0;
  };
  if(const auto* iowa = dynamic_cast<const Iowa*>(model_)) {
    wheel_outputs(iowa->get_slip(), iowa->get_slip_angle());
    return;
  }
  if(const auto* fiala = dynamic_cast<const Fiala*>(model_)) {
    wheel_outputs(fiala->get_slip(), fiala->get_slip_angle());
    return;
  }
  if(const auto* pac = dynamic_cast<const Pac2002*>(model_)) {
    wheel_outputs(pac->get_slip(), pac->get_slip_angle());
    return;
  }
  const auto* wheel = dynamic_cast<const BekkerWong*>(model_);
  if(wheel == nullptr) {
    return;
  }
  assert(outputs_.size() == 7);
  outputs_[0] = touching ? contact_.depth : 0.0;
  outputs_[1] = wheel->get_slip();
  outputs_[2] = touching ? force_w_.lin.x : 0.0;
  outputs_[3] = touching ? -force_w_.lin.z : 0.0;
  outputs_[4] = wheel->get_shear_torque();
  outputs_[5] = wheel->get_camber();
  outputs_[6] = touching ? force_w_.lin.y : 0.0;
}

ksl_coscrew_t shift::core::force_module::tire::Base::WheelLoad(
  const ksl_SE3_t& hub, const ksl_screw_t& velocity, const double* states,
  double* rates) {
  ksl_coscrew_t load = ksl_coscrew(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  UpdateContact(hub, velocity);
  /* 35: spin rate about the wheel axis */
  contact_.omega = ksl_dot_vv(&hub.R.v1, &velocity.ang);

  model_->Evaluate(contact_, states, rates, &force_w_);
  if(!contact_.in_contact) {
    return load;
  }

  /* force and moment at the contact point, in the fixed frame and referred
  to its origin: (R f, R m + p x R f) */
  const ksl_SE3_t& w = contact_.w_frame;
  for(int i = 0; i < 3; i++) {
    load.lin.at[i] = w.R.v0.at[i] * force_w_.lin.x +
                     w.R.v1.at[i] * force_w_.lin.y +
                     w.R.v2.at[i] * force_w_.lin.z;
    load.ang.at[i] = w.R.v0.at[i] * force_w_.ang.x +
                     w.R.v1.at[i] * force_w_.ang.y +
                     w.R.v2.at[i] * force_w_.ang.z;
  }
  ksl_vec3_t p_cross_f;
  ksl_cross_vv(&w.t, &load.lin, &p_cross_f);
  for(int i = 0; i < 3; i++) {
    load.ang.at[i] += p_cross_f.at[i];
  }
  return load;
}

/* forward differences of WheelLoad: a small rigid displacement exp(e s_k)
of the wheel, a twist s_k in fixed coordinates referred to the fixed origin,
with the velocity of the hub kept, and a change e of its twist; the
contact, the force and the outputs of the state at y are restored */
bool shift::core::force_module::tire::Base::AddTangents(const double* y,
                                                        Tangents& tangents) {
  if(tire_type_ == "ancf") {
    assert(context_);
    return ancf_.AddTangents(context_, y, tangents);
  }
  if(tire_type_ == "ring") {
    if(load_index_ < 0 || !ring_.is_started()) {
      return true;
    }
    /* central differences of the rim's load, the nodes held: in the hub's
    displacement exp(e s_k) and in its twist */
    const ksl_SE3_t hub = context_->get_dhva().d[wheel_origin_->get_index()];
    const ksl_screw_t velocity = context_->GetBodyVelocity(load_index_);
    double stiffness[36] = {}, damping[36] = {};
    const double epsilon = 1e-7;
    for(int k = 0; k < 6; k++) {
      ksl_coscrew_t sides[2][2];
      for(int sign = 0; sign < 2; sign++) {
        const double step = sign == 0 ? epsilon : -epsilon;
        ksl_screw_t delta = ksl_screw(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        (k < 3 ? delta.lin.at[k] : delta.ang.at[k - 3]) = step;
        ksl_SE3_t displacement, moved;
        ksl_SE3_exp(&delta, &displacement);
        ksl_product_dd(&displacement, &hub, &moved);
        sides[0][sign] = ring_.RimLoad(context_, moved, velocity, false, false);
        ksl_screw_t faster = velocity;
        for(int r = 0; r < 3; r++) {
          faster.lin.at[r] += delta.lin.at[r];
          faster.ang.at[r] += delta.ang.at[r];
        }
        sides[1][sign] = ring_.RimLoad(context_, hub, faster, false, false);
      }
      for(int which = 0; which < 2; which++) {
        double* block = which == 0 ? stiffness : damping;
        for(int r = 0; r < 3; r++) {
          block[r * 6 + k] = -(sides[which][0].lin.at[r] -
                               sides[which][1].lin.at[r]) /
                             (2.0 * epsilon);
          block[(r + 3) * 6 + k] = -(sides[which][0].ang.at[r] -
                                     sides[which][1].ang.at[r]) /
                                   (2.0 * epsilon);
        }
      }
    }
    tangents.AddBodyStiffness(load_index_, load_index_, stiffness);
    tangents.AddBodyDamping(load_index_, load_index_, damping);
    return true;
  }
  assert(context_ && model_ && wheel_origin_);
  if(load_index_ < 0) {
    return true; // not yet serviced, or fixed
  }
  const ksl_SE3_t hub = context_->get_dhva().d[wheel_origin_->get_index()];
  const ksl_screw_t velocity = context_->GetBodyVelocity(load_index_);
  const double* states = y + state_offset_;
  std::vector<double> rates(model_->get_state_count() + 1, 0.0);
  const Contact contact = contact_;
  const ksl_coscrew_t force_w = force_w_;

  WheelLoad(hub, velocity, states, rates.data());
  const unsigned int state_count = model_->get_state_count();
  const bool in_contact = contact_.in_contact;
  double stiffness[36] = {}, damping[36] = {};
  /* the derivatives of the rates of the states, a row of six for each */
  std::vector<double> state_stiffness(size_t(state_count) * 6, 0.0);
  std::vector<double> state_damping(size_t(state_count) * 6, 0.0);
  if(in_contact) {
    const double epsilon = 1e-7;
    const double scale_v = std::max(
      1.0, std::sqrt(ksl_dot_vv(&velocity.lin, &velocity.lin) +
                     ksl_dot_vv(&velocity.ang, &velocity.ang)));
    /* the load and the rates of the states for the hub displaced by the
    small twist delta, or for the wheel's twist changed by it */
    std::vector<double> rates_minus(rates.size(), 0.0);
    auto displaced = [&](const ksl_screw_t& delta, double* state_rates) {
      /* the hub keeps its velocity and the wheel its angular velocity: the
      twist referred to the fixed origin is carried with the hub,
      v' = v + w x (c - c'), which is exact for a displacement of the whole
      vehicle and for a turn of the wheel about its axle */
      ksl_SE3_t displacement, moved;
      ksl_SE3_exp(&delta, &displacement);
      ksl_product_dd(&displacement, &hub, &moved);
      ksl_screw_t moved_velocity = velocity;
      const ksl_vec3_t shift = {{hub.t.x - moved.t.x, hub.t.y - moved.t.y,
                                 hub.t.z - moved.t.z}};
      ksl_vec3_t w_cross_shift;
      ksl_cross_vv(&velocity.ang, &shift, &w_cross_shift);
      for(int r = 0; r < 3; r++) {
        moved_velocity.lin.at[r] += w_cross_shift.at[r];
      }
      return WheelLoad(moved, moved_velocity, states, state_rates);
    };
    auto faster = [&](const ksl_screw_t& delta, double* state_rates) {
      ksl_screw_t changed = velocity;
      for(int r = 0; r < 3; r++) {
        changed.lin.at[r] += delta.lin.at[r];
        changed.ang.at[r] += delta.ang.at[r];
      }
      return WheelLoad(hub, changed, states, state_rates);
    };
    /* central differences: the slip of a tire turns sharply near zero */
    auto difference = [&](int k, double step, auto&& evaluate, double* block,
                          std::vector<double>& state_block) {
      ksl_screw_t delta = ksl_screw(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
      (k < 3 ? delta.lin.at[k] : delta.ang.at[k - 3]) = step;
      const ksl_coscrew_t plus = evaluate(delta, rates.data());
      (k < 3 ? delta.lin.at[k] : delta.ang.at[k - 3]) = -step;
      const ksl_coscrew_t minus = evaluate(delta, rates_minus.data());
      for(int r = 0; r < 3; r++) {
        block[r * 6 + k] = -(plus.lin.at[r] - minus.lin.at[r]) / (2.0 * step);
        block[(r + 3) * 6 + k] =
          -(plus.ang.at[r] - minus.ang.at[r]) / (2.0 * step);
      }
      for(unsigned int i = 0; i < state_count; i++) {
        state_block[size_t(i) * 6 + k] =
          (rates[i] - rates_minus[i]) / (2.0 * step);
      }
    };
    for(int k = 0; k < 6; k++) {
      difference(k, epsilon, displaced, stiffness, state_stiffness);
      difference(k, epsilon * scale_v, faster, damping, state_damping);
    }
  }
  contact_ = contact;
  force_w_ = force_w;
  if(in_contact) {
    tangents.AddBodyStiffness(load_index_, load_index_, stiffness);
    tangents.AddBodyDamping(load_index_, load_index_, damping);
    for(unsigned int i = 0; i < state_count; i++) {
      const int state = static_cast<int>(state_offset_ + i);
      tangents.AddStateBodyStiffness(state, load_index_,
                                     &state_stiffness[size_t(i) * 6]);
      tangents.AddStateBodyDamping(state, load_index_,
                                   &state_damping[size_t(i) * 6]);
    }
  }
  return true;
}

template <>
struct shift::core::checkpoint::Layout<shift::core::force_module::tire::Contact> {
  using T = shift::core::force_module::tire::Contact;
  /* the soil, a pointer, is found again when loading */
  static void Describe(shift::core::checkpoint::Fields<T>& f) {
    f.Add("in_contact", &T::in_contact);
    f.Add("depth", &T::depth);
    f.Add("w_frame", &T::w_frame);
    f.Add("contact_velocity_w", &T::contact_velocity_w);
    f.Add("center_velocity_w", &T::center_velocity_w);
    f.Add("spin_axis_w", &T::spin_axis_w);
    f.Add("hub_w", &T::hub_w);
    f.Add("hub_velocity_w", &T::hub_velocity_w);
    f.Add("angular_velocity_w", &T::angular_velocity_w);
    f.Add("vx", &T::vx);
    f.Add("omega", &T::omega);
  }
};

void shift::core::force_module::tire::Base::Checkpoint(
  shift::core::checkpoint::Archive& archive) {
  archive.Version("force_module::tire::Base", 1);
  /* the contact without its soil, a pointer: found again when loading */
  Contact contact = contact_;
  contact.soil = nullptr;
  archive.Value("contact", contact);
  archive.Value("force_w", force_w_);
  /* in place: the outputs point into outputs_ */
  archive.Values("outputs", outputs_.data(), outputs_.size());
  if(model_) {
    shift::core::checkpoint::Archive model = archive.Group("model");
    model_->Checkpoint(model);
  } else if(tire_type_ == "ancf") {
    shift::core::checkpoint::Archive ancf = archive.Group("ancf");
    ancf_.Checkpoint(ancf);
  } else if(tire_type_ == "ring") {
    shift::core::checkpoint::Archive ring = archive.Group("ring");
    ring_.Checkpoint(ring);
  }
  if(archive.is_saving()) {
    return;
  }
  contact_ = contact;
  contact_.soil = nullptr;
  contact_.friction_sum = contact_.friction_share = 0.0;
  if(contact_.in_contact && context_) {
    /* as SetContact: the soil of the terrain under the contact frame's
    origin */
    for(auto terrain : context_->get_active_terrain()) {
      if((contact_.soil = terrain->SoilAt(contact_.w_frame.t))) {
        break;
      }
    }
    /* and its friction, which is not saved either */
    for(auto terrain : context_->get_active_terrain()) {
      if(terrain->FrictionAt(contact_.w_frame.t, &contact_.friction_sum,
                             &contact_.friction_share)) {
        break;
      }
    }
  }
}

void shift::core::force_module::tire::Base::AcceptStep() {
  if(tire_type_ != "ring" || !context_ || !wheel_origin_) {
    return;
  }
  if(load_index_ == -2) {
    load_index_ = context_->GetBodyLoadIndex(wheel_body_);
  }
  const ksl_SE3_t& hub = context_->get_dhva().d[wheel_origin_->get_index()];
  const ksl_screw_t velocity = context_->GetBodyVelocity(load_index_);
  ring_.Advance(context_, context_->get_force_time(), hub, velocity);
  RingOutputs(hub, velocity);
}

void shift::core::force_module::tire::Base::RingOutputs(
  const ksl_SE3_t& hub, const ksl_screw_t& velocity) {
  assert(outputs_.size() == 9);
  /* the w frame: x along the ground across the axle, z into the ground
  (that under the hub), y = z x x */
  ksl_vec3_t surface = ksl_vec3(hub.t.x, hub.t.y, 0.0);
  ksl_vec3_t down = ksl_vec3(0.0, 0.0, 1.0);
  for(auto terrain : context_->get_active_terrain()) {
    if(terrain->Query(hub.t, surface, down)) {
      break;
    }
  }
  const ksl_vec3_t axle = hub.v1;
  ksl_vec3_t x, y;
  ksl_cross_vv(&axle, &down, &x);
  const double length = ksl_vec3_l2norm(&x);
  if(length < 0.01) {
    std::fill(outputs_.begin(), outputs_.end(), 0.0);
    return;
  }
  ksl_vec3_scale(&x, 1.0 / length);
  ksl_cross_vv(&down, &x, &y);
  const ksl_vec3_t& force = ring_.get_ground_force();
  const ksl_vec3_t& moment = ring_.get_ground_moment();
  ksl_vec3_t center;
  ksl_cross_vv(&velocity.ang, &hub.t, &center);
  ksl_axpy_vv(1.0, &velocity.lin, &center);
  const double vx = ksl_dot_vv(&center, &x), vy = ksl_dot_vv(&center, &y);
  const double omega = ksl_dot_vv(&axle, &velocity.ang);
  const double deflection = ring_.get_deflection();
  const double touching = ring_.get_contact_nodes() > 0.0;
  /* the rolling radius about R0 - delta / 3 (Pacejka, Tire and Vehicle
  Dynamics, 3rd ed., section 2.2: between the loaded and the free radius) */
  const double rolling = ring_.unloaded_radius - deflection / 3.0;
  outputs_[0] = touching ? deflection : 0.0;
  outputs_[1] = (-omega * rolling - vx) / std::max(std::fabs(vx), 0.1);
  outputs_[2] = std::atan2(vy, std::max(std::fabs(vx), 0.1));
  outputs_[3] = -ksl_dot_vv(&force, &down);
  outputs_[4] = ksl_dot_vv(&force, &x);
  outputs_[5] = ksl_dot_vv(&force, &y);
  outputs_[6] = ksl_dot_vv(&moment, &down);
  outputs_[7] = ring_.get_contact_nodes();
  outputs_[8] = ring_.get_current_pressure();
}
