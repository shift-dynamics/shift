#include "shift/core/force_module/vegetation.h"

#include <algorithm>
#include <cmath>

#include "shift/core/body/base.h"
#include "shift/core/checkpoint.h"
#include "shift/core/collision_geometry/box.h"
#include "shift/core/collision_geometry/cylinder.h"
#include "shift/core/context.h"
#include "shift/core/environment/scenery.h"
#include "shift/core/exception.h"
#include "shift/core/factory.h"

bool shift::core::force_module::Vegetation::registered_ =
  shift::core::Factory<shift::core::force_module::Base>::get()->RegisterModule(
    "vegetation", shift::core::force_module::Vegetation::Create);

std::unique_ptr<shift::core::force_module::Vegetation>
shift::core::force_module::Vegetation::Create() {
  return std::make_unique<shift::core::force_module::Vegetation>();
}

shift::core::force_module::Vegetation::~Vegetation() {}

void shift::core::force_module::VegetationBody::DeclareParameters() {
  DeclareParameter("body", &body, "name of the body", true);
  DeclareParameter("geometry", &geometry,
                   "names of the body's collision geometry that pushes the "
                   "plants: boxes and cylinders, whether or not they take part "
                   "in contact",
                   true);
}

void shift::core::force_module::VegetationMember::DeclareParameters() {
  DeclareParameter("base", &base,
                   "where the member leaves the plant, in the mesh's "
                   "coordinates (m, z down, the origin where the mesh meets "
                   "the ground)",
                   true);
  DeclareParameter("direction", &direction,
                   "the direction of the member from its base, in the mesh's "
                   "coordinates (normalized)",
                   true);
  DeclareParameter("length", &length, "length of the member (m)", true);
  DeclareParameter("radius", &radius,
                   "reach of the member's foliage about its center line (m): "
                   "bodies touch it within, and the drawn mesh within moves "
                   "with the member as a whole (for a member with lobes, "
                   "those instead; then the depth at which its foliage gives "
                   "way)",
                   true);
  DeclareParameter("blend_radius", &blend_radius,
                   "reach about the center line of the drawn mesh that bends "
                   "with the member at all (m), falling off from radius; 0, "
                   "the default, for twice radius",
                   false);
  DeclareParameter("diameter", &diameter,
                   "diameter of the member's wood at its base (m)", true);
  DeclareParameter("youngs_modulus", &youngs_modulus,
                   "Young's modulus of the green wood (Pa); default 8e9, of "
                   "green hardwoods (the modulus of elasticity of green "
                   "wood, 7 to 12 GPa for most hardwoods: Ross, Wood "
                   "Handbook, FPL-GTR-282, USDA Forest Products Laboratory, "
                   "2021, table 5-3a)",
                   false);
  DeclareParameter("density", &density,
                   "density of the green wood (kg/m^3); default 1000, of "
                   "green hardwood near the fiber saturation point (Wood "
                   "Handbook, 2021, chapter 4: specific gravity 0.5 to 0.7 "
                   "dry, with as much water again when green)",
                   false);
  DeclareParameter("foliage", &foliage,
                   "mass of the twigs and leaves the member carries, as a "
                   "share of its wood's; default 1, an assumption of this "
                   "model, not a measured value",
                   false);
  DeclareParameter("damping_ratio", &damping_ratio,
                   "damping ratio of the member's bend; default 0.1, within "
                   "the range reviewed by Moore and Maguire, \"Natural sway "
                   "frequencies and damping ratios of trees: concepts, "
                   "review and synthesis of previous studies\", Trees "
                   "18:195-203, 2004 (about 0.05 to 0.15 for most trees "
                   "with foliage)",
                   false);
  DeclareParameter("lobes", &lobes,
                   "spheres that hold the member's foliage, which bodies "
                   "touch in place of the capsules of radius along it, to "
                   "follow foliage to one side of the member; none, the "
                   "default, for the capsules",
                   false);
}

void shift::core::force_module::VegetationLobe::DeclareParameters() {
  DeclareParameter("center", &center,
                   "center of the sphere, in the mesh's coordinates (m)",
                   true);
  DeclareParameter("radius", &radius, "radius of the sphere (m)", true);
}

void shift::core::force_module::VegetationVariant::DeclareParameters() {
  DeclareParameter("members", &members,
                   "the members that bend, in the mesh's coordinates; none "
                   "for a mesh that is not touched",
                   false);
}

void shift::core::force_module::VegetationPlants::DeclareParameters() {
  DeclareParameter("scenery", &scenery, "name of the scenery", true);
  DeclareParameter("variants", &variants,
                   "the members of each mesh of the scenery's geometry, by "
                   "its index; meshes beyond those given are not touched",
                   true);
}

void shift::core::force_module::Vegetation::DeclareParameters() {
  shift::core::force_module::Base::DeclareParameters();
  DeclareParameter("bodies", &bodies_parameter_,
                   "bodies that push the plants aside, by their collision "
                   "geometry",
                   true);
  DeclareParameter("plants", &plants_parameter_,
                   "the members of the plants of sceneries", true);
  DeclareParameter("contact_stiffness", &contact_stiffness_,
                   "stiffness of the contact of a body with a member's "
                   "foliage over its length (N/m), up to a depth of its "
                   "radius, beyond which the foliage gives way; default "
                   "2000, about ten times the tip stiffness 3EI/L^3 of a "
                   "4 cm branch 2.5 m long",
                   false);
  DeclareParameter("contact_damping", &contact_damping_,
                   "damping of the contact (N s/m); default 40", false);
  DeclareParameter("friction", &friction_,
                   "coefficient of friction of the contact; default 0.3",
                   false);
  DeclareParameter("reach", &reach_,
                   "distance beyond its sphere at which a body makes a member "
                   "active (m); default 1",
                   false);
  DeclareParameter("max_bend", &max_bend_,
                   "the largest angle a member bends to (rad); default 1.2, "
                   "at most 1.5",
                   false);
}

void shift::core::force_module::Vegetation::Load() {
  const std::string prefix = "vegetation " + get_name() + ": ";
  if(!(contact_stiffness_ > 0.0) || !(contact_damping_ >= 0.0) ||
     !(friction_ >= 0.0) || !(reach_ >= 0.0) || !(max_bend_ > 0.0) ||
     max_bend_ > 1.5) {
    throw shift::core::Exception(prefix +
                                 "contact_stiffness must be positive, "
                                 "contact_damping, friction and reach not "
                                 "negative, max_bend in (0, 1.5]");
  }
  for(const auto& plants : plants_parameter_.get_data()) {
    for(const auto& variant : plants->variants.get_data()) {
      for(const auto& m : variant->members.get_data()) {
        if(!(m->length > 0.0) || !(m->radius > 0.0) ||
           !(m->blend_radius >= 0.0) || !(m->diameter > 0.0) ||
           !(m->youngs_modulus > 0.0) || !(m->density > 0.0) ||
           !(m->foliage >= 0.0) || !(m->damping_ratio >= 0.0) ||
           !(ksl_vec3_l2norm(&m->direction) > 0.0)) {
          throw shift::core::Exception(
            prefix + "a member of the plants of " + plants->scenery +
            " needs a positive length, radius, diameter, youngs_modulus and "
            "density, a direction, and blend_radius, foliage and "
            "damping_ratio not negative");
        }
        for(const auto& lobe : m->lobes.get_data()) {
          if(!(lobe->radius > 0.0)) {
            throw shift::core::Exception(
              prefix + "a lobe of a member of the plants of " +
              plants->scenery + " needs a positive radius");
          }
        }
      }
    }
  }
  set_up_ = false;
  started_ = false;
}

/* a unit vector normal to a */
static ksl_vec3_t Normal(const ksl_vec3_t& a) {
  const ksl_vec3_t x = {{1.0, 0.0, 0.0}}, y = {{0.0, 1.0, 0.0}};
  ksl_vec3_t n;
  ksl_cross_vv(&a, std::fabs(a.x) < 0.9 ? &x : &y, &n);
  ksl_vec3_normalize(&n);
  return n;
}

static int64_t Cell(double x, double y, double cell) {
  const int64_t i = int64_t(std::floor(x / cell));
  const int64_t j = int64_t(std::floor(y / cell));
  return (i << 32) ^ (j & 0xffffffffLL);
}

void shift::core::force_module::Vegetation::Setup() {
  if(set_up_) {
    return;
  }
  const std::string prefix = "vegetation " + get_name() + ": ";
  /* the bodies and their boxes */
  bodies_.clear();
  boxes_.clear();
  for(const auto& b : bodies_parameter_.get_data()) {
    body::Base* body = context_->FindActiveBody(b->body, get_parent_assembly());
    if(!body) {
      throw shift::core::Exception(prefix + "no body " + b->body);
    }
    const size_t index = bodies_.size();
    bodies_.push_back(body);
    for(const auto& name : b->geometry) {
      bool found = false;
      for(auto g : context_->get_active_collision_geometry()) {
        if(g->get_parent_body() != body || g->get_name() != name) {
          continue;
        }
        Box box;
        box.body = index;
        box.on_body = g->get_d_wrt_body();
        if(auto cube =
             dynamic_cast<const shift::core::collision_geometry::Box*>(g)) {
          box.half = cube->get_half_extents();
        } else if(auto cylinder = dynamic_cast<
                    const shift::core::collision_geometry::Cylinder*>(g)) {
          /* its box, about its axis z */
          box.half = ksl_vec3(cylinder->get_radius(), cylinder->get_radius(),
                              cylinder->get_half_length());
        } else {
          throw shift::core::Exception(prefix + "collision geometry " + name +
                                       " of " + b->body +
                                       " is not a box or a cylinder");
        }
        box.radius = ksl_vec3_l2norm(&box.half);
        boxes_.push_back(box);
        found = true;
      }
      if(!found) {
        throw shift::core::Exception(prefix + "no collision geometry " + name +
                                     " on " + b->body);
      }
    }
  }
  load_indices_.assign(bodies_.size(), -2);
  /* the members of the items of the sceneries */
  plants_.clear();
  auto& sceneries = context_->get_scenery();
  for(const auto& p : plants_parameter_.get_data()) {
    int found = -1;
    for(size_t s = 0; s < sceneries.size(); s++) {
      if(sceneries[s]->get_name() == p->scenery) {
        found = static_cast<int>(s);
      }
    }
    if(found < 0) {
      throw shift::core::Exception(prefix + "no scenery " + p->scenery);
    }
    const auto& variants = p->variants.get_data();
    const auto& items = sceneries[size_t(found)]->get_items();
    for(size_t it = 0; it < items.size(); it++) {
      const auto& item = items[it];
      if(item.variant < 0 || size_t(item.variant) >= variants.size()) {
        continue;
      }
      const auto& members = variants[size_t(item.variant)]->members.get_data();
      for(size_t k = 0; k < members.size(); k++) {
        const VegetationMember& m = *members[k];
        Plant plant;
        plant.scenery = found;
        plant.item = static_cast<int>(it);
        plant.index = static_cast<int>(k);
        vegetation::Member& local = plant.local;
        local.base = m.base;
        ksl_vec3_normalized(&m.direction, &local.axis);
        local.side = Normal(local.axis);
        ksl_cross_vv(&local.axis, &local.side, &local.other);
        local.length = m.length;
        local.radius = m.radius;
        local.blend_radius = m.blend_radius > 0.0 ? m.blend_radius
                                                  : 2.0 * m.radius;
        /* placed and scaled with the item */
        vegetation::Member& world = plant.member;
        const double scale = item.scale;
        ksl_vec3_t scaled = local.base;
        ksl_vec3_scale(&scaled, scale);
        ksl_product_dv(&item.pose, &scaled, &world.base);
        ksl_product_drv(&item.pose.R, &local.axis, &world.axis);
        ksl_product_drv(&item.pose.R, &local.side, &world.side);
        ksl_product_drv(&item.pose.R, &local.other, &world.other);
        world.length = local.length * scale;
        world.radius = local.radius * scale;
        world.blend_radius = local.blend_radius * scale;
        plant.reach = world.length + world.radius;
        for(const auto& l : m.lobes.get_data()) {
          vegetation::Lobe lobe;
          lobe.center = l->center;
          lobe.radius = l->radius;
          local.lobes.push_back(lobe);
          ksl_vec3_t at = lobe.center;
          ksl_vec3_scale(&at, scale);
          ksl_product_dv(&item.pose, &at, &lobe.center);
          lobe.radius *= scale;
          world.lobes.push_back(lobe);
          ksl_vec3_t from;
          ksl_subtract_vv(&lobe.center, &world.base, &from);
          plant.reach =
            std::max(plant.reach, ksl_vec3_l2norm(&from) + lobe.radius);
        }
        /* a rod pinned at its base: the cantilever's tip stiffness 3EI/L^3
        times L^2, the inertia of a rod about its end */
        const double d = m.diameter * scale, L = world.length;
        const double second_moment = M_PI * d * d * d * d / 64.0;
        plant.stiffness = 3.0 * m.youngs_modulus * second_moment / L;
        const double mass =
          m.density * (1.0 + m.foliage) * M_PI * d * d / 4.0 * L;
        plant.inertia = mass * L * L / 3.0;
        plant.damping =
          2.0 * m.damping_ratio * std::sqrt(plant.stiffness * plant.inertia);
        plants_.push_back(plant);
      }
    }
  }
  /* the grid of their bases */
  grid_.clear();
  largest_reach_ = 0.0;
  for(size_t i = 0; i < plants_.size(); i++) {
    largest_reach_ = std::max(largest_reach_, plants_[i].reach);
  }
  cell_ = std::max(4.0, largest_reach_);
  for(size_t i = 0; i < plants_.size(); i++) {
    const ksl_vec3_t& b = plants_[i].member.base;
    grid_[Cell(b.x, b.y, cell_)].push_back(static_cast<int>(i));
  }
  active_.assign(plants_.size(), 0);
  theta_.assign(2 * plants_.size(), 0.0);
  omega_.assign(2 * plants_.size(), 0.0);
  active_list_.clear();
  settled_.clear();
  set_up_ = true;
}

const std::vector<shift::core::force_module::Vegetation::Plant>&
shift::core::force_module::Vegetation::get_plants() {
  Setup();
  return plants_;
}

size_t shift::core::force_module::Vegetation::get_active_count() const {
  return active_list_.size();
}

void shift::core::force_module::Vegetation::PlaceBoxes(
  std::vector<ksl_SE3_t>& poses) {
  std::vector<ksl_SE3_t> origins(bodies_.size());
  for(size_t b = 0; b < bodies_.size(); b++) {
    origins[b] = context_->get_body_origin_pose(bodies_[b],
                                                context_->get_dhva());
  }
  poses.resize(boxes_.size());
  for(size_t j = 0; j < boxes_.size(); j++) {
    ksl_product_dd(&origins[boxes_[j].body], &boxes_[j].on_body, &poses[j]);
  }
}

void shift::core::force_module::Vegetation::Near(
  const std::vector<ksl_SE3_t>& poses, double reach, std::vector<int>& near) {
  near.clear();
  for(size_t j = 0; j < boxes_.size(); j++) {
    const ksl_vec3_t& c = poses[j].t;
    const double r = boxes_[j].radius + reach;
    const double extent = r + largest_reach_;
    const int64_t i0 = int64_t(std::floor((c.x - extent) / cell_));
    const int64_t i1 = int64_t(std::floor((c.x + extent) / cell_));
    const int64_t j0 = int64_t(std::floor((c.y - extent) / cell_));
    const int64_t j1 = int64_t(std::floor((c.y + extent) / cell_));
    for(int64_t i = i0; i <= i1; i++) {
      for(int64_t k = j0; k <= j1; k++) {
        auto it = grid_.find((i << 32) ^ (k & 0xffffffffLL));
        if(it == grid_.end()) {
          continue;
        }
        for(int m : it->second) {
          const Plant& plant = plants_[size_t(m)];
          ksl_vec3_t d;
          ksl_subtract_vv(&c, &plant.member.base, &d);
          const double within = r + plant.reach;
          if(ksl_dot_vv(&d, &d) < within * within) {
            near.push_back(m);
          }
        }
      }
    }
  }
  std::sort(near.begin(), near.end());
  near.erase(std::unique(near.begin(), near.end()), near.end());
}

/* the signed distance of q (in the box's frame) from a box of half extents
half, and the point of its surface nearest q, with the outward normal there */
static double BoxDistance(const ksl_vec3_t& q, const ksl_vec3_t& half,
                          ksl_vec3_t& surface, ksl_vec3_t& normal) {
  ksl_vec3_t clamped;
  bool inside = true;
  for(int k = 0; k < 3; k++) {
    clamped.at[k] = std::clamp(q.at[k], -half.at[k], half.at[k]);
    inside = inside && clamped.at[k] == q.at[k];
  }
  if(!inside) {
    ksl_vec3_t d;
    ksl_subtract_vv(&q, &clamped, &d);
    const double distance = ksl_vec3_l2norm(&d);
    surface = clamped;
    for(int k = 0; k < 3; k++) {
      normal.at[k] = d.at[k] / distance;
    }
    return distance;
  }
  /* inside: out through the nearest face */
  int axis = 0;
  double least = HUGE_VAL;
  for(int k = 0; k < 3; k++) {
    const double gap = half.at[k] - std::fabs(q.at[k]);
    if(gap < least) {
      least = gap;
      axis = k;
    }
  }
  normal = ksl_vec3(0.0, 0.0, 0.0);
  normal.at[axis] = q.at[axis] >= 0.0 ? 1.0 : -1.0;
  surface = q;
  surface.at[axis] = normal.at[axis] * half.at[axis];
  return -least;
}

void shift::core::force_module::Vegetation::Touch(
  size_t i, const double* theta, const double* omega,
  const std::vector<ksl_SE3_t>& poses,
  std::vector<ksl_coscrew_t>* body_loads, double moment[2]) {
  moment[0] = moment[1] = 0.0;
  const Plant& plant = plants_[i];
  const vegetation::Member& member = plant.member;
  vegetation::Curve curve;
  vegetation::MakeCurve(member, theta[0], theta[1], curve);
  /* the foliage: capsules on the center line, or the lobes where the bend
  carries them */
  constexpr int kSegments = 4;
  ksl_vec3_t points[kSegments + 1];
  std::vector<ksl_vec3_t> lobe_centers;
  if(member.lobes.empty()) {
    for(int k = 0; k <= kSegments; k++) {
      double turn = 0.0;
      vegetation::CurvePoint(member, curve, double(k) / kSegments, points[k],
                             turn);
    }
  } else {
    lobe_centers.resize(member.lobes.size());
    for(size_t l = 0; l < member.lobes.size(); l++) {
      vegetation::Bent(member, curve, member.lobes[l].center, lobe_centers[l]);
    }
  }
  ksl_vec3_t rate;
  for(int k = 0; k < 3; k++) {
    rate.at[k] = omega[0] * member.side.at[k] + omega[1] * member.other.at[k];
  }
  ksl_vec3_t total_moment = {{0.0, 0.0, 0.0}};
  for(size_t j = 0; j < boxes_.size(); j++) {
    const Box& box = boxes_[j];
    const ksl_SE3_t& pose = poses[j];
    ksl_vec3_t gap;
    ksl_subtract_vv(&pose.t, &member.base, &gap);
    const double within = box.radius + plant.reach;
    if(ksl_dot_vv(&gap, &gap) > within * within) {
      continue;
    }
    /* the press of a piece of the foliage depth into the box, at the point
    of the box's surface nearest it, of outward normal there (both in the
    box's frame) */
    auto press = [&](const ksl_vec3_t& surface_local,
                     const ksl_vec3_t& normal_local, double depth) {
      /* in the inertial frame: the normal out of the box toward the member,
      the contact halfway into the overlap */
      ksl_vec3_t normal, surface, x;
      ksl_product_drv(&pose.R, &normal_local, &normal);
      ksl_product_dv(&pose, &surface_local, &surface);
      for(int c = 0; c < 3; c++) {
        x.at[c] = surface.at[c] + 0.5 * depth * normal.at[c];
      }
      /* the member's velocity relative to the body's there */
      ksl_vec3_t arm, member_velocity, relative;
      ksl_subtract_vv(&x, &member.base, &arm);
      ksl_cross_vv(&rate, &arm, &member_velocity);
      size_t body = box.body;
      if(load_indices_[body] == -2) {
        load_indices_[body] = context_->GetBodyLoadIndex(bodies_[body]);
      }
      const ksl_screw_t v = context_->GetBodyVelocity(load_indices_[body]);
      ksl_vec3_t body_velocity;
      ksl_cross_vv(&v.ang, &x, &body_velocity);
      for(int c = 0; c < 3; c++) {
        body_velocity.at[c] += v.lin.at[c];
        relative.at[c] = member_velocity.at[c] - body_velocity.at[c];
      }
      const double normal_speed = ksl_dot_vv(&relative, &normal);
      /* the stiffness and damping are the whole member's, shared by its
      capsules (each lobe presses as one of them); the foliage gives way once
      pressed through (deeper than its radius), so that a member pressed flat
      pushes no harder */
      const double pressed = std::min(depth, member.radius);
      const double pressure =
        std::max(0.0, (contact_stiffness_ * pressed -
                       contact_damping_ * normal_speed) /
                        kSegments);
      if(pressure <= 0.0) {
        return;
      }
      ksl_vec3_t tangential;
      for(int c = 0; c < 3; c++) {
        tangential.at[c] = relative.at[c] - normal_speed * normal.at[c];
      }
      constexpr double kSlip = 0.05; // m/s
      const double slip = std::sqrt(ksl_dot_vv(&tangential, &tangential) +
                                    kSlip * kSlip);
      ksl_vec3_t force; // on the member
      for(int c = 0; c < 3; c++) {
        force.at[c] = pressure * normal.at[c] -
                      friction_ * pressure * tangential.at[c] / slip;
      }
      ksl_vec3_t m, sum;
      ksl_cross_vv(&arm, &force, &m);
      ksl_add_vv(&total_moment, &m, &sum);
      total_moment = sum;
      if(body_loads) {
        /* the opposite force on the body, about the fixed origin */
        ksl_coscrew_t& load = (*body_loads)[body];
        ksl_vec3_t opposite, about;
        for(int c = 0; c < 3; c++) {
          opposite.at[c] = -force.at[c];
        }
        ksl_cross_vv(&x, &opposite, &about);
        for(int c = 0; c < 3; c++) {
          load.lin.at[c] += opposite.at[c];
          load.ang.at[c] += about.at[c];
        }
      }
    };
    if(!member.lobes.empty()) {
      for(size_t l = 0; l < member.lobes.size(); l++) {
        ksl_vec3_t from, q;
        ksl_subtract_vv(&lobe_centers[l], &pose.t, &from);
        ksl_product_drinvv(&pose.R, &from, &q);
        ksl_vec3_t surface_local, normal_local;
        const double d = BoxDistance(q, box.half, surface_local, normal_local);
        const double depth = member.lobes[l].radius - d;
        if(depth > 0.0) {
          press(surface_local, normal_local, depth);
        }
      }
      continue;
    }
    for(int k = 0; k < kSegments; k++) {
      /* the segment in the box's frame; its distance from the box is convex
      along it */
      ksl_vec3_t a, b, from;
      ksl_subtract_vv(&points[k], &pose.t, &from);
      ksl_product_drinvv(&pose.R, &from, &a);
      ksl_subtract_vv(&points[k + 1], &pose.t, &from);
      ksl_product_drinvv(&pose.R, &from, &b);
      auto at = [&](double t) {
        ksl_vec3_t q;
        for(int c = 0; c < 3; c++) {
          q.at[c] = a.at[c] + t * (b.at[c] - a.at[c]);
        }
        return q;
      };
      auto distance = [&](double t) {
        ksl_vec3_t surface, normal;
        return BoxDistance(at(t), box.half, surface, normal);
      };
      double lo = 0.0, hi = 1.0;
      for(int n = 0; n < 40; n++) {
        const double m1 = lo + (hi - lo) / 3.0, m2 = hi - (hi - lo) / 3.0;
        if(distance(m1) < distance(m2)) {
          hi = m2;
        } else {
          lo = m1;
        }
      }
      const ksl_vec3_t q = at(0.5 * (lo + hi));
      ksl_vec3_t surface_local, normal_local;
      const double d = BoxDistance(q, box.half, surface_local, normal_local);
      const double depth = member.radius - d;
      if(depth <= 0.0) {
        continue;
      }
      press(surface_local, normal_local, depth);
    }
  }
  moment[0] = ksl_dot_vv(&total_moment, &member.side);
  moment[1] = ksl_dot_vv(&total_moment, &member.other);
}

void shift::core::force_module::Vegetation::ContactLoads(
  std::vector<ksl_coscrew_t>& body_loads, std::vector<double>& member_moments) {
  Setup();
  std::vector<ksl_SE3_t> poses;
  PlaceBoxes(poses);
  body_loads.assign(bodies_.size(), ksl_coscrew_t{});
  member_moments.assign(2 * plants_.size(), 0.0);
  for(int i : active_list_) {
    Touch(size_t(i), &theta_[2 * size_t(i)], &omega_[2 * size_t(i)], poses,
          &body_loads, &member_moments[2 * size_t(i)]);
  }
}

void shift::core::force_module::Vegetation::Service(const double*, double*) {
  Setup();
  if(active_list_.empty()) {
    return;
  }
  std::vector<ksl_coscrew_t> loads;
  std::vector<double> moments;
  ContactLoads(loads, moments);
  for(size_t b = 0; b < bodies_.size(); b++) {
    if(load_indices_[b] == -2) {
      load_indices_[b] = context_->GetBodyLoadIndex(bodies_[b]);
    }
    context_->AddBodyLoad(load_indices_[b], loads[b]);
  }
}

void shift::core::force_module::Vegetation::SetBend(size_t i, double theta_1,
                                                    double theta_2,
                                                    double rate_1,
                                                    double rate_2) {
  Setup();
  if(i >= plants_.size()) {
    return;
  }
  theta_[2 * i] = theta_1;
  theta_[2 * i + 1] = theta_2;
  omega_[2 * i] = rate_1;
  omega_[2 * i + 1] = rate_2;
  if(!active_[i]) {
    active_[i] = 1;
    active_list_.push_back(static_cast<int>(i));
    std::sort(active_list_.begin(), active_list_.end());
  }
}

void shift::core::force_module::Vegetation::AcceptStep() {
  Advance(context_->get_force_time());
}

void shift::core::force_module::Vegetation::Advance(double t) {
  Setup();
  if(!started_) {
    started_ = true;
    last_time_ = t;
    return;
  }
  const double dt = t - last_time_;
  if(!(dt > 0.0)) {
    return;
  }
  last_time_ = t;
  std::vector<ksl_SE3_t> poses;
  PlaceBoxes(poses);
  std::vector<int> near;
  Near(poses, reach_, near);
  for(int i : near) {
    if(!active_[size_t(i)]) {
      active_[size_t(i)] = 1;
      active_list_.push_back(i);
    }
  }
  std::sort(active_list_.begin(), active_list_.end());
  /* the members touched, to the step's time, with the bodies where they are
  now */
  for(int i : active_list_) {
    const Plant& plant = plants_[size_t(i)];
    double* theta = &theta_[2 * size_t(i)];
    double* omega = &omega_[2 * size_t(i)];
    const double L = plant.member.length;
    const double period =
      2.0 * M_PI * std::sqrt(plant.inertia / plant.stiffness);
    const double contact_period =
      2.0 * M_PI *
      std::sqrt(plant.inertia / (contact_stiffness_ * L * L));
    const double h_max = std::min(period, contact_period) / 20.0;
    const int n = std::max(1, int(std::ceil(dt / h_max)));
    const double h = dt / n;
    for(int s = 0; s < n; s++) {
      double moment[2];
      Touch(size_t(i), theta, omega, poses, nullptr, moment);
      for(int c = 0; c < 2; c++) {
        const double acceleration =
          (moment[c] - plant.stiffness * theta[c] - plant.damping * omega[c]) /
          plant.inertia;
        omega[c] += h * acceleration;
        theta[c] += h * omega[c];
      }
      /* no further than max_bend: the rate away from the rest stops there */
      const double angle = std::hypot(theta[0], theta[1]);
      if(angle > max_bend_) {
        const double u[2] = {theta[0] / angle, theta[1] / angle};
        theta[0] = max_bend_ * u[0];
        theta[1] = max_bend_ * u[1];
        const double outward = omega[0] * u[0] + omega[1] * u[1];
        if(outward > 0.0) {
          omega[0] -= outward * u[0];
          omega[1] -= outward * u[1];
        }
      }
    }
  }
  /* those at rest with no body near go inactive */
  std::vector<int> kept;
  for(int i : active_list_) {
    const double* theta = &theta_[2 * size_t(i)];
    const double* omega = &omega_[2 * size_t(i)];
    const bool at_rest = std::hypot(theta[0], theta[1]) < 1e-4 &&
                         std::hypot(omega[0], omega[1]) < 1e-3;
    if(at_rest && !std::binary_search(near.begin(), near.end(), i)) {
      active_[size_t(i)] = 0;
      theta_[2 * size_t(i)] = theta_[2 * size_t(i) + 1] = 0.0;
      omega_[2 * size_t(i)] = omega_[2 * size_t(i) + 1] = 0.0;
      settled_.push_back(i);
    } else {
      kept.push_back(i);
    }
  }
  active_list_ = std::move(kept);
}

void shift::core::force_module::Vegetation::TakeLogRow(
  std::vector<int32_t>& ids, std::vector<float>& bends) {
  Setup();
  ids.clear();
  bends.clear();
  std::vector<int32_t> all(active_list_.begin(), active_list_.end());
  all.insert(all.end(), settled_.begin(), settled_.end());
  std::sort(all.begin(), all.end());
  all.erase(std::unique(all.begin(), all.end()), all.end());
  for(int32_t i : all) {
    ids.push_back(i);
    bends.push_back(float(theta_[2 * size_t(i)]));
    bends.push_back(float(theta_[2 * size_t(i) + 1]));
  }
  settled_.clear();
}

void shift::core::force_module::Vegetation::Checkpoint(
  shift::core::checkpoint::Archive& archive) {
  shift::core::force_module::Base::Checkpoint(archive);
  archive.Version("force_module::Vegetation", 1);
  Setup();
  archive.Value("started", started_);
  archive.Value("last_time", last_time_);
  std::vector<int32_t> active(active_list_.begin(), active_list_.end());
  std::vector<double> theta, omega;
  if(archive.is_saving()) {
    for(int i : active_list_) {
      theta.push_back(theta_[2 * size_t(i)]);
      theta.push_back(theta_[2 * size_t(i) + 1]);
      omega.push_back(omega_[2 * size_t(i)]);
      omega.push_back(omega_[2 * size_t(i) + 1]);
    }
  }
  archive.Values("active", active);
  archive.Values("bend", theta);
  archive.Values("rate", omega);
  archive.Values("settled", settled_);
  if(archive.is_loading()) {
    if(theta.size() != 2 * active.size() || omega.size() != theta.size()) {
      throw shift::core::Exception("checkpoint: vegetation " + get_name() +
                                   " has bends of other members than its "
                                   "active ones");
    }
    std::fill(active_.begin(), active_.end(), 0);
    std::fill(theta_.begin(), theta_.end(), 0.0);
    std::fill(omega_.begin(), omega_.end(), 0.0);
    active_list_.clear();
    for(size_t k = 0; k < active.size(); k++) {
      const int32_t i = active[k];
      if(i < 0 || size_t(i) >= plants_.size()) {
        throw shift::core::Exception("checkpoint: vegetation " + get_name() +
                                     " has a member the model has not");
      }
      active_[size_t(i)] = 1;
      active_list_.push_back(i);
      theta_[2 * size_t(i)] = theta[2 * k];
      theta_[2 * size_t(i) + 1] = theta[2 * k + 1];
      omega_[2 * size_t(i)] = omega[2 * k];
      omega_[2 * size_t(i) + 1] = omega[2 * k + 1];
    }
  }
}
