#include "shift/core/force_module/cable_contact.h"

#include <algorithm>
#include <array>
#include <cmath>

#include "ksl/SE3.h"
#include "ksl/coscrew.h"
#include "ksl/screw.h"
#include "ksl/vec3.h"

#include "shift/core/body/ancf.h"
#include "shift/core/collision_geometry/gjk.h"
#include "shift/core/collision_geometry/sphere.h"
#include "shift/core/context.h"
#include "shift/core/exception.h"
#include "shift/core/factory.h"
#include "shift/core/frame.h"
#include "shift/core/tangents.h"
#include "shift/core/terrain/base.h"

bool shift::core::force_module::CableContact::registered_ =
  shift::core::Factory<shift::core::force_module::Base>::get()->RegisterModule(
    "cable_contact", shift::core::force_module::CableContact::Create);

std::unique_ptr<shift::core::force_module::CableContact>
shift::core::force_module::CableContact::Create() {
  return std::make_unique<shift::core::force_module::CableContact>();
}

shift::core::force_module::CableContact::CableContact()
  : Base() {
  DeclareParameters();
}

shift::core::force_module::CableContact::CableContact(std::string name)
  : Base(name) {
  DeclareParameters();
}

shift::core::force_module::CableContact::~CableContact() {}

void shift::core::force_module::CableContact::DeclareParameters() {
  DeclareParameter("body", &body_name_,
                   "the ancf body in contact (element cable, beam or "
                   "shear_beam)",
                   true);
  DeclareParameter("bodies", &body_names_,
                   "the bodies whose collision geometry the cable touches "
                   "(default none)",
                   false);
  DeclareParameter("terrain", &terrain_,
                   "whether the cable touches the terrain, or the ground "
                   "z = 0 without terrains (default true)",
                   false);
  DeclareParameter("radius", &radius_,
                   "the radius of the spheres on the axis (default the "
                   "section's, or that of a circle of its area)",
                   false);
  DeclareParameter("samples", &samples_,
                   "the points on the axis of each element (default 4)",
                   false);
  DeclareParameter("stiffness", &stiffness_,
                   "the normal stiffness per length of cable (N/m per m)",
                   true);
  DeclareParameter("damping", &damping_,
                   "the normal damping per length of cable (N s/m per m; "
                   "default 0)",
                   false);
  DeclareParameter("friction", &friction_,
                   "the coefficient of friction (default 0)", false);
  DeclareParameter("slip_speed", &slip_speed_,
                   "the sliding speed at which the friction reaches tanh(1) "
                   "of its full value (m/s; default 0.01)",
                   false);
  DeclareOutput("normal_force", &normal_force_,
                "the sum of the normal forces on the cable");
  DeclareOutput("contacts", &contacts_, "the number of points in contact");
  DeclareOutput("depth", &depth_, "the deepest penetration of a point");
}

void shift::core::force_module::CableContact::Connect() {}

void shift::core::force_module::CableContact::Load() {
  const std::string prefix = "Cable contact " + get_name() + ": ";
  cable_ = dynamic_cast<body::Ancf*>(
    context_->FindActiveBody(body_name_, get_parent_assembly()));
  if(!cable_) {
    throw shift::core::Exception(prefix + "body " + body_name_ +
                                 " is not an active ancf body");
  }
  if(cable_->is_shell()) {
    throw shift::core::Exception(prefix + "body " + body_name_ +
                                 " is a shell; cable_contact needs a cable "
                                 "or a beam (a tire's shell touches the "
                                 "terrain through tire_type ancf)");
  }
  if(samples_ < 1) {
    throw shift::core::Exception(prefix + "samples must be at least 1");
  }
  if(!(stiffness_ > 0.0) || !(damping_ >= 0.0) || !(friction_ >= 0.0) ||
     !(radius_ >= 0.0)) {
    throw shift::core::Exception(prefix + "the stiffness must be positive, "
                                          "the damping, friction and radius "
                                          "not negative");
  }
  if(friction_ > 0.0 && !(slip_speed_ > 0.0)) {
    throw shift::core::Exception(prefix + "friction needs a positive "
                                          "slip_speed");
  }
  bodies_.clear();
  geometry_.clear();
  geometry_body_.clear();
  for(const auto& name : body_names_) {
    auto body = context_->FindActiveBody(name, get_parent_assembly());
    if(!body) {
      throw shift::core::Exception(prefix + "body " + name +
                                   " not found among the active bodies");
    }
    if(body == cable_) {
      throw shift::core::Exception(prefix + "the cable cannot touch itself");
    }
    bodies_.push_back(body);
    const size_t index = bodies_.size() - 1;
    for(auto geometry : context_->get_active_collision_geometry()) {
      if(geometry->get_parent_body() == body &&
         geometry->is_contact_enabled()) {
        geometry_.push_back(geometry);
        geometry_body_.push_back(index);
      }
    }
    if(geometry_body_.empty() || geometry_body_.back() != index) {
      throw shift::core::Exception(prefix + "body " + name +
                                   " has no collision geometry");
    }
  }
  if(!terrain_ && bodies_.empty()) {
    throw shift::core::Exception(prefix + "touches nothing: give bodies, or "
                                          "leave terrain true");
  }
  body_loads_.assign(bodies_.size(), -2);
  cable_load_ = -2;
  samples_list_.clear();
  probe_ = std::make_unique<collision_geometry::Sphere>(get_name() + "_probe");
}

void shift::core::force_module::CableContact::MakeSamples() {
  const unsigned int elements = cable_->get_element_count();
  const unsigned int n = (unsigned int)samples_;
  samples_list_.clear();
  std::vector<std::vector<unsigned int>> cliques;
  for(unsigned int k = 0; k < elements; k++) {
    for(unsigned int s = 0; s < n; s++) {
      Sample sample;
      sample.element = k;
      sample.xi = (double(s) + 0.5) / double(n);
      cable_->AxisPointMap(k, sample.xi, &sample.map);
      std::vector<unsigned int> clique;
      for(const auto& entry : sample.map) {
        clique.push_back(entry.first);
      }
      cliques.push_back(clique);
      samples_list_.push_back(std::move(sample));
    }
  }
  share_ = cable_->get_element_length() / double(n);
  sphere_radius_ = radius_ > 0.0 ? radius_ : cable_->get_draw_radius();
  probe_->set_radius(sphere_radius_);
  const unsigned int count = cable_->get_elastic_count();
  stiffness_matrix_.SetPattern(count, cliques);
  damping_matrix_.SetPattern(count, cliques);
}

void shift::core::force_module::CableContact::Evaluate(const double* y,
                                                       bool apply,
                                                       Tangents* tangents) {
  normal_force_ = contacts_ = depth_ = 0.0;
  if(cable_load_ == -2) {
    cable_load_ = context_->GetBodyLoadIndex(cable_);
    for(size_t b = 0; b < bodies_.size(); b++) {
      body_loads_[b] = context_->GetBodyLoadIndex(bodies_[b]);
    }
  }
  if(samples_list_.empty()) {
    MakeSamples();
  }
  const unsigned int count = cable_->get_elastic_count();
  const double* eta = y + cable_->get_elastic_q_index();
  const double* eta_dot =
    y + context_->get_q_count() + cable_->get_elastic_dq_index();
  const int dq_index = cable_->get_elastic_dq_index();
  const ksl_SE3_t& D =
    context_->get_dhva().d[cable_->get_reference_frame()->get_index()];
  const ksl_screw_t v_f = context_->GetBodyVelocity(cable_load_);
  const bool has_frame = cable_load_ > -1;

  /* the bodies: their geometry where it is now, and their velocities */
  std::vector<ksl_screw_t> v_b(bodies_.size());
  for(size_t b = 0; b < bodies_.size(); b++) {
    v_b[b] = context_->GetBodyVelocity(body_loads_[b]);
  }
  for(size_t g = 0; g < geometry_.size(); g++) {
    geometry_[g]->UpdatePose(context_->get_body_origin_pose(
      bodies_[geometry_body_[g]], context_->get_dhva()));
  }

  forces_.assign(count, 0.0);
  ksl_coscrew_t frame_wrench = ksl_coscrew(0, 0, 0, 0, 0, 0);
  std::vector<ksl_coscrew_t> body_wrench(bodies_.size(),
                                         ksl_coscrew(0, 0, 0, 0, 0, 0));
  /* the 6 x 6 blocks: the frame with itself, and with and of each body */
  double ff_k[36] = {}, ff_c[36] = {};
  std::vector<std::array<double, 36>> fb_k, fb_c, bf_k, bf_c, bb_k, bb_c;
  if(tangents) {
    stiffness_matrix_.SetZero();
    damping_matrix_.SetZero();
    const std::array<double, 36> zero = {};
    for(auto* blocks : {&fb_k, &fb_c, &bf_k, &bf_c, &bb_k, &bb_c}) {
      blocks->assign(bodies_.size(), zero);
    }
  }
  std::vector<ksl_vec3_t> t;
  const auto& terrains = context_->get_active_terrain();

  for(const Sample& sample : samples_list_) {
    ksl_vec3_t p_r, p_r_dot;
    cable_->AxisPoint(sample.element, sample.xi, eta, nullptr, &p_r, nullptr);
    p_r_dot = ksl_vec3(0.0, 0.0, 0.0);
    for(const auto& [j, s] : sample.map) {
      ksl_axpy_vv(eta_dot[j], &s, &p_r_dot);
    }
    ksl_vec3_t p, v_p, turned;
    ksl_product_dv(&D, &p_r, &p);
    ksl_cross_vv(&v_f.ang, &p, &v_p);
    ksl_axpy_vv(1.0, &v_f.lin, &v_p);
    ksl_product_drv(&D.R, &p_r_dot, &turned);
    ksl_axpy_vv(1.0, &turned, &v_p);
    bool mapped = false;

    /* a contact of the sphere: the normal u out of the obstacle, the depth,
    and the body (-1 for the terrain) */
    auto press = [&](const ksl_vec3_t& u, double depth, int b) {
      ksl_vec3_t v = v_p;
      ksl_vec3_t w_rel = v_f.ang;
      if(b > -1) {
        ksl_vec3_t v_o;
        ksl_cross_vv(&v_b[b].ang, &p, &v_o);
        ksl_axpy_vv(1.0, &v_b[b].lin, &v_o);
        ksl_axpy_vv(-1.0, &v_o, &v);
        ksl_axpy_vv(-1.0, &v_b[b].ang, &w_rel);
      }
      const double along = ksl_dot_vv(&u, &v);
      const double f_n = share_ * (stiffness_ * depth - damping_ * along);
      if(!(f_n > 0.0)) {
        return;
      }
      ksl_vec3_t f, sliding = v;
      ksl_product_av(f_n, &u, &f);
      ksl_axpy_vv(-along, &u, &sliding);
      const double speed = ksl_vec3_l2norm(&sliding);
      if(friction_ > 0.0 && speed > 0.0) {
        ksl_axpy_vv(-friction_ * f_n * std::tanh(speed / slip_speed_) / speed,
                    &sliding, &f);
      }
      normal_force_ += f_n;
      contacts_ += 1.0;
      depth_ = std::max(depth_, depth);

      ksl_vec3_t f_r, moment;
      ksl_product_drinvv(&D.R, &f, &f_r);
      for(const auto& [j, s] : sample.map) {
        forces_[j] += ksl_dot_vv(&s, &f_r);
      }
      ksl_cross_vv(&p, &f, &moment);
      ksl_axpy_vv(1.0, &f, &frame_wrench.lin);
      ksl_axpy_vv(1.0, &moment, &frame_wrench.ang);
      if(b > -1) {
        ksl_axpy_vv(-1.0, &f, &body_wrench[b].lin);
        ksl_axpy_vv(-1.0, &moment, &body_wrench[b].ang);
      }
      if(!tangents) {
        return;
      }

      /* f = f_n (u + t(v)) and f_n = share (k depth - c u.v), depth
      falling as the point moves along u: with n = -u, X_p = df/dp = (f /
      f_n) share k n^T, X_v = df/dv = (f / f_n) share c n^T + f_n dt/dv,
      t = -mu tanh(s / v_s) e, e the unit sliding velocity, s its speed,
      dt/dv = -mu (tanh / s (I - e e^T) + tanh' e e^T)(I - n n^T) (as
      tire::AncfTire) */
      double x_p[9], x_v[9];
      for(int r = 0; r < 3; r++) {
        for(int c = 0; c < 3; c++) {
          const double ratio = f.at[r] / f_n;
          x_p[r * 3 + c] = -ratio * share_ * stiffness_ * u.at[c];
          x_v[r * 3 + c] = -ratio * share_ * damping_ * u.at[c];
        }
      }
      if(friction_ > 0.0) {
        const double v_s = slip_speed_;
        const double g = std::tanh(speed / v_s);
        const double g_over_s = speed > 1e-12 * v_s ? g / speed : 1.0 / v_s;
        const double g_prime = (1.0 - g * g) / v_s;
        ksl_vec3_t e = ksl_vec3(0.0, 0.0, 0.0);
        if(speed > 1e-12 * v_s) {
          ksl_product_av(1.0 / speed, &sliding, &e);
        }
        double a[9], projection[9];
        for(int r = 0; r < 3; r++) {
          for(int c = 0; c < 3; c++) {
            const double ee = e.at[r] * e.at[c];
            a[r * 3 + c] =
              g_over_s * ((r == c ? 1.0 : 0.0) - ee) + g_prime * ee;
            projection[r * 3 + c] = (r == c ? 1.0 : 0.0) - u.at[r] * u.at[c];
          }
        }
        for(int r = 0; r < 3; r++) {
          for(int c = 0; c < 3; c++) {
            double sum = 0.0;
            for(int m = 0; m < 3; m++) {
              sum += a[r * 3 + m] * projection[m * 3 + c];
            }
            x_v[r * 3 + c] -= friction_ * f_n * sum;
          }
        }
      }
      /* the cable's point, moved, moves at the relative angular velocity
      across the body's velocity field: X_c = X_p + X_v [w_rel x] for the
      cable's coordinates and frame; the body's displacement moves the
      obstacle by -E delta: X_p alone */
      const double cross_w[9] = {0.0,          -w_rel.at[2], w_rel.at[1],
                                 w_rel.at[2],  0.0,          -w_rel.at[0],
                                 -w_rel.at[1], w_rel.at[0],  0.0};
      double x_c[9];
      for(int r = 0; r < 3; r++) {
        for(int c = 0; c < 3; c++) {
          double sum = x_p[r * 3 + c];
          for(int m = 0; m < 3; m++) {
            sum += x_v[r * 3 + m] * cross_w[m * 3 + c];
          }
          x_c[r * 3 + c] = sum;
        }
      }
      auto product = [](const double a[9], const ksl_vec3_t& x) {
        ksl_vec3_t out;
        for(int r = 0; r < 3; r++) {
          out.at[r] = a[r * 3] * x.at[0] + a[r * 3 + 1] * x.at[1] +
                      a[r * 3 + 2] * x.at[2];
        }
        return out;
      };
      auto product_t = [](const ksl_vec3_t& x, const double a[9]) {
        ksl_vec3_t out;
        for(int c = 0; c < 3; c++) {
          out.at[c] = x.at[0] * a[c] + x.at[1] * a[3 + c] + x.at[2] * a[6 + c];
        }
        return out;
      };
      if(!mapped) {
        t.resize(sample.map.size());
        for(size_t m = 0; m < sample.map.size(); m++) {
          ksl_product_drv(&D.R, &sample.map[m].second, &t[m]);
        }
        mapped = true;
      }
      double e_p[18];
      Tangents::PointMap(p, e_p);
      /* the 3-vector x times E_p, a row of 6 */
      auto row_of = [&e_p](const ksl_vec3_t& x, double scale, double row[6]) {
        for(int c = 0; c < 6; c++) {
          for(int m = 0; m < 3; m++) {
            row[c] += scale * x.at[m] * e_p[m * 6 + c];
          }
        }
      };
      const int lb = b > -1 ? body_loads_[b] : -1;

      /* Q_i = t_i . f: K_ij = -t_i . X_c t_j, C_ij = -t_i . X_v t_j */
      for(size_t col = 0; col < sample.map.size(); col++) {
        const ksl_vec3_t x_t = product(x_c, t[col]);
        const ksl_vec3_t x_v_t = product(x_v, t[col]);
        for(size_t row = 0; row < sample.map.size(); row++) {
          stiffness_matrix_.Add(sample.map[row].first, sample.map[col].first,
                                -ksl_dot_vv(&t[row], &x_t));
          damping_matrix_.Add(sample.map[row].first, sample.map[col].first,
                              -ksl_dot_vv(&t[row], &x_v_t));
        }
      }
      for(size_t a = 0; a < sample.map.size(); a++) {
        const int dq = dq_index + static_cast<int>(sample.map[a].first);
        const ksl_vec3_t t_x_c = product_t(t[a], x_c);
        const ksl_vec3_t t_x_p = product_t(t[a], x_p);
        const ksl_vec3_t t_x_v = product_t(t[a], x_v);
        const ksl_vec3_t x_c_t = product(x_c, t[a]);
        const ksl_vec3_t x_v_t = product(x_v, t[a]);
        ksl_vec3_t f_cross_t;
        ksl_cross_vv(&f, &t[a], &f_cross_t);
        if(has_frame) {
          /* the rows -dQ_a/d delta = -t_a^T X_c E - [0, t_a x f] (the
          frame's turn turns f into the reference frame's coordinates) and
          -dQ_a/dv = -t_a^T X_v E */
          double row_k[6] = {}, row_c[6] = {};
          row_of(t_x_c, -1.0, row_k);
          row_of(t_x_v, -1.0, row_c);
          for(int c = 0; c < 3; c++) {
            row_k[3 + c] += f_cross_t.at[c]; // -(t_a x f)
          }
          tangents->AddElasticBodyStiffness(dq, cable_load_, row_k);
          tangents->AddElasticBodyDamping(dq, cable_load_, row_c);
          /* the columns of the wrench (f, p x f): -E^T X_c t_a + [0; f x
          t_a] and -E^T X_v t_a */
          double column_k[6] = {}, column_c[6] = {};
          row_of(x_c_t, -1.0, column_k);
          row_of(x_v_t, -1.0, column_c);
          for(int c = 0; c < 3; c++) {
            column_k[3 + c] += f_cross_t.at[c];
          }
          tangents->AddBodyElasticStiffness(cable_load_, dq, column_k);
          tangents->AddBodyElasticDamping(cable_load_, dq, column_c);
        }
        if(lb > -1) {
          /* the rows against the body: +t_a^T X_p E, +t_a^T X_v E */
          double row_k[6] = {}, row_c[6] = {};
          row_of(t_x_p, 1.0, row_k);
          row_of(t_x_v, 1.0, row_c);
          tangents->AddElasticBodyStiffness(dq, lb, row_k);
          tangents->AddElasticBodyDamping(dq, lb, row_c);
          /* the columns of the body's wrench (-f, p x -f): +E^T X_c t_a -
          [0; f x t_a] and +E^T X_v t_a */
          double column_k[6] = {}, column_c[6] = {};
          row_of(x_c_t, 1.0, column_k);
          row_of(x_v_t, 1.0, column_c);
          for(int c = 0; c < 3; c++) {
            column_k[3 + c] -= f_cross_t.at[c];
          }
          tangents->AddBodyElasticStiffness(lb, dq, column_k);
          tangents->AddBodyElasticDamping(lb, dq, column_c);
        }
      }
      if(has_frame) {
        Tangents::AddPointBlock(p, x_c, p, -1.0, ff_k);
        Tangents::AddMomentArmBlock(p, f, 1.0, ff_k);
        Tangents::AddPointBlock(p, x_v, p, -1.0, ff_c);
      }
      if(lb > -1) {
        Tangents::AddPointBlock(p, x_p, p, -1.0, bb_k[b].data());
        Tangents::AddPointBlock(p, x_v, p, -1.0, bb_c[b].data());
        if(has_frame) {
          Tangents::AddPointBlock(p, x_p, p, 1.0, fb_k[b].data());
          Tangents::AddPointBlock(p, x_v, p, 1.0, fb_c[b].data());
          const ksl_vec3_t minus_f = {{-f.x, -f.y, -f.z}};
          Tangents::AddPointBlock(p, x_c, p, 1.0, bf_k[b].data());
          Tangents::AddMomentArmBlock(p, minus_f, 1.0, bf_k[b].data());
          Tangents::AddPointBlock(p, x_v, p, 1.0, bf_c[b].data());
        }
      }
    };

    if(terrain_) {
      ksl_vec3_t surface = ksl_vec3(p.x, p.y, 0.0);
      ksl_vec3_t normal = ksl_vec3(0.0, 0.0, 1.0);
      bool found = terrains.empty();
      for(auto terrain : terrains) {
        if(terrain->Query(p, surface, normal)) {
          found = true;
          break;
        }
      }
      if(found) {
        ksl_vec3_t below;
        ksl_subtract_vv(&p, &surface, &below);
        const double depth = ksl_dot_vv(&below, &normal) + sphere_radius_;
        if(depth > 0.0) {
          const ksl_vec3_t u = {{-normal.x, -normal.y, -normal.z}};
          press(u, depth, -1);
        }
      }
    }
    if(!geometry_.empty()) {
      ksl_SE3_t at = {{{1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0}}};
      at.t = p;
      probe_->UpdatePose(at);
    }
    for(size_t g = 0; g < geometry_.size(); g++) {
      collision_geometry::Base* geometry = geometry_[g];
      ksl_vec3_t apart;
      ksl_subtract_vv(&p, &geometry->get_d_absolute().t, &apart);
      const double reach = geometry->get_bounding_radius() + sphere_radius_;
      if(ksl_dot_vv(&apart, &apart) > reach * reach) {
        continue;
      }
      collision_geometry::ContactPair pair;
      pair.a = geometry;
      pair.b = probe_.get();
      if(!collision_geometry::TestContact(pair) || !(pair.depth > 0.0)) {
        continue;
      }
      press(pair.normal, pair.depth, int(geometry_body_[g]));
    }
  }

  if(apply) {
    if(contacts_ > 0.0) {
      context_->AddBodyLoad(cable_load_, frame_wrench);
      for(size_t b = 0; b < bodies_.size(); b++) {
        context_->AddBodyLoad(body_loads_[b], body_wrench[b]);
      }
    }
    std::vector<double>& q = context_->get_joint_working_forces();
    for(unsigned int j = 0; j < count; j++) {
      q[size_t(dq_index) + j] += forces_[j];
    }
  }
  if(tangents) {
    if(has_frame) {
      tangents->AddBodyStiffness(cable_load_, cable_load_, ff_k);
      tangents->AddBodyDamping(cable_load_, cable_load_, ff_c);
    }
    for(size_t b = 0; b < bodies_.size(); b++) {
      const int lb = body_loads_[b];
      if(lb < 0) {
        continue;
      }
      tangents->AddBodyStiffness(lb, lb, bb_k[b].data());
      tangents->AddBodyDamping(lb, lb, bb_c[b].data());
      if(has_frame) {
        tangents->AddBodyStiffness(cable_load_, lb, fb_k[b].data());
        tangents->AddBodyDamping(cable_load_, lb, fb_c[b].data());
        tangents->AddBodyStiffness(lb, cable_load_, bf_k[b].data());
        tangents->AddBodyDamping(lb, cable_load_, bf_c[b].data());
      }
    }
    tangents->AddElasticBlock(dq_index, &stiffness_matrix_, &damping_matrix_);
  }
}

void shift::core::force_module::CableContact::Service(const double* y,
                                                      double*) {
  Evaluate(y, true, nullptr);
}

bool shift::core::force_module::CableContact::AddTangents(
  const double* y, Tangents& tangents) {
  Evaluate(y, false, &tangents);
  return true;
}

void shift::core::force_module::CableContact::UpdateOutputs(double,
                                                            const double* y) {
  Evaluate(y, false, nullptr);
}
