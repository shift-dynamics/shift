#include "shift/core/force_module/tire/ancf.h"

#include <algorithm>
#include <cmath>

#include "ksl/SE3.h"
#include "ksl/coscrew.h"
#include "ksl/screw.h"
#include "ksl/vec3.h"

#include "shift/core/assembly.h"
#include "shift/core/body/ancf.h"
#include "shift/core/checkpoint.h"
#include "shift/core/context.h"
#include "shift/core/exception.h"
#include "shift/core/frame.h"
#include "shift/core/tangents.h"
#include "shift/core/terrain/base.h"

void shift::core::force_module::tire::AncfContact::DeclareParameters() {
  DeclareParameter("stiffness", &stiffness,
                   "the normal stiffness of each node's contact (N/m; "
                   "required)",
                   true);
  DeclareParameter("damping", &damping,
                   "the normal damping of each node's contact (N s/m; "
                   "default 0)",
                   false);
  DeclareParameter("friction", &friction,
                   "the coefficient of friction (default 0)", false);
  DeclareParameter("slip_speed", &slip_speed,
                   "the sliding speed at which the friction reaches tanh(1) "
                   "of its full value (m/s; default 0.01)",
                   false);
  DeclareParameter("samples", &samples,
                   "the contact points per element along each side: 1, the "
                   "nodes; n, a grid n times as fine on the elements' outer "
                   "face, each point with 1/n^2 of the stiffness and "
                   "damping (default 1)",
                   false);
}

void shift::core::force_module::tire::AncfTire::DeclareParameters() {
  DeclareParameter("tire_body", &tire_body,
                   "the tire's ancf body (element layered_shell), in the "
                   "same assembly (required)",
                   true);
  DeclareParameter("pressure", &pressure,
                   "the inflation pressure, on the mid-surface along r_x x "
                   "r_y (default 0)",
                   false);
  DeclareParameter("contact", &contact,
                   "the contact of the nodes with the terrain: stiffness, "
                   "damping, friction and slip_speed (required)",
                   true);
}

void shift::core::force_module::tire::AncfTire::Prepare(
  const std::string& owner) const {
  auto fail = [&](const std::string& message) {
    throw shift::core::Exception(owner + ": " + message);
  };
  if(tire_body.empty()) {
    fail("ancf needs a tire_body");
  }
  if(!(contact.stiffness > 0.0)) {
    fail("ancf's contact needs a positive stiffness");
  }
  if(!(contact.damping >= 0.0) || !(contact.friction >= 0.0)) {
    fail("ancf's contact damping and friction must not be negative");
  }
  if(contact.friction > 0.0 && !(contact.slip_speed > 0.0)) {
    fail("ancf's contact needs a positive slip_speed with friction");
  }
  if(contact.samples < 1) {
    fail("ancf's contact samples must be at least 1");
  }
  if(!std::isfinite(pressure)) {
    fail("ancf's pressure is not a number");
  }
}

void shift::core::force_module::tire::AncfTire::Connect(
  const std::string& owner, Assembly* assembly) {
  body_ = nullptr;
  try {
    body_ = dynamic_cast<body::Ancf*>(
      (*assembly)["bodies"][tire_body].get_data<body::Base>());
  } catch(...) {
    body_ = nullptr;
  }
  if(body_ == nullptr) {
    throw shift::core::Exception(owner + ": tire_body '" + tire_body +
                                 "' is not an ancf body of its assembly");
  }
  load_index_ = -2;
  samples_.clear();
}

void shift::core::force_module::tire::AncfTire::MakeSamples() {
  const body::Ancf& shell = *body_;
  const unsigned int n = (unsigned int)contact.samples;
  const unsigned int nx = shell.get_shell_count_x();
  const unsigned int ny = shell.get_shell_count_y();
  const bool closed = shell.is_shell_closed();
  const unsigned int along = n * nx + 1, around = closed ? n * ny : n * ny + 1;
  samples_.clear();
  for(unsigned int a = 0; a < along; a++) {
    for(unsigned int b = 0; b < around; b++) {
      Sample sample;
      const unsigned int i = std::min(a / n, nx - 1);
      const unsigned int j = closed ? (b / n) % ny : std::min(b / n, ny - 1);
      sample.xi = double(a - n * i) / n;
      sample.zeta = double(b - n * j) / n;
      sample.element = i * ny + j;
      /* the thickest element at the point: those it borders too */
      double half = shell.ShellThickness(sample.element);
      const bool x_edge = sample.xi == 0.0 && i > 0;
      const bool y_edge = sample.zeta == 0.0 && (closed || j > 0);
      const unsigned int j_before = (j + ny - 1) % ny;
      if(x_edge) {
        half = std::fmax(half, shell.ShellThickness((i - 1) * ny + j));
      }
      if(y_edge) {
        half = std::fmax(half, shell.ShellThickness(i * ny + j_before));
      }
      if(x_edge && y_edge) {
        half = std::fmax(half, shell.ShellThickness((i - 1) * ny + j_before));
      }
      sample.z = 0.5 * half;
      samples_.push_back(sample);
    }
  }
}

bool shift::core::force_module::tire::AncfTire::EvaluatePoint(
  Context* context, unsigned int i, const double* eta, const double* eta_dot,
  const ksl_SE3_t& D, const ksl_screw_t& v_r, PointContact* point) const {
  const body::Ancf* shell = body_;
  const bool sampled = contact.samples > 1;
  const Sample* sample = sampled ? &samples_[i] : nullptr;
  point->z = sampled ? sample->z : shell->LayeredNodeHalfThickness(i);
  ksl_vec3_t p_r, p_r_dot;
  if(sampled) {
    shell->LayeredSurfacePoint(sample->element, sample->xi, sample->zeta,
                               point->z, eta, eta_dot, &p_r, &p_r_dot);
  } else {
    shell->LayeredNodePoint(i, point->z, eta, eta_dot, &p_r, &p_r_dot);
  }
  ksl_vec3_t& p = point->p;
  ksl_product_dv(&D, &p_r, &p);

  ksl_vec3_t surface = ksl_vec3(p.x, p.y, 0.0);
  ksl_vec3_t& normal = point->normal;
  normal = ksl_vec3(0.0, 0.0, 1.0);
  for(auto terrain : context->get_active_terrain()) {
    if(terrain->Query(p, surface, normal)) {
      break;
    }
  }
  ksl_vec3_t below;
  ksl_subtract_vv(&p, &surface, &below);
  const double depth = ksl_dot_vv(&below, &normal);
  if(!(depth > 0.0)) {
    return false;
  }
  /* the point's velocity: the frame's at p and the shell's rate */
  ksl_vec3_t& velocity = point->velocity;
  ksl_vec3_t turned;
  ksl_cross_vv(&v_r.ang, &p, &velocity);
  ksl_axpy_vv(1.0, &v_r.lin, &velocity);
  ksl_product_drv(&D.R, &p_r_dot, &turned);
  ksl_axpy_vv(1.0, &turned, &velocity);
  const double share = 1.0 / (double(contact.samples) * contact.samples);
  point->share = share;
  point->rate = ksl_dot_vv(&velocity, &normal);
  point->f_n = share * (contact.stiffness * depth + contact.damping * point->rate);
  if(!(point->f_n > 0.0)) {
    return false;
  }
  ksl_vec3_t& f = point->f;
  ksl_product_av(-point->f_n, &normal, &f);
  point->sliding = velocity;
  ksl_axpy_vv(-point->rate, &normal, &point->sliding);
  point->speed = ksl_vec3_l2norm(&point->sliding);
  if(contact.friction > 0.0 && point->speed > 0.0) {
    ksl_axpy_vv(-contact.friction * point->f_n *
                  std::tanh(point->speed / contact.slip_speed) / point->speed,
                &point->sliding, &f);
  }
  return true;
}

void shift::core::force_module::tire::AncfTire::Apply(Context* context,
                                                      const double* y) {
  contact_force_ = ksl_vec3(0.0, 0.0, 0.0);
  contact_nodes_ = 0;
  body::Ancf* shell = body_;
  if(!shell->is_layered_shell()) {
    throw shift::core::Exception("Tire: tire_body '" + tire_body +
                                 "' is not a layered_shell");
  }
  if(load_index_ == -2) {
    load_index_ = context->GetBodyLoadIndex(shell);
  }
  const unsigned int n = shell->get_elastic_count();
  const double* eta = y + shell->get_elastic_q_index();
  const double* eta_dot =
    y + context->get_q_count() + shell->get_elastic_dq_index();
  forces_.assign(n, 0.0);

  if(pressure != 0.0) {
    shell->AddPressureForces(pressure, eta, forces_.data());
  }

  /* the reference frame: its displacement and its velocity, in the fixed
  frame referred to the fixed origin */
  const ksl_SE3_t& D =
    context->get_dhva().d[shell->get_reference_frame()->get_index()];
  const ksl_screw_t v_r = context->GetBodyVelocity(load_index_);
  ksl_coscrew_t wrench = ksl_coscrew(0, 0, 0, 0, 0, 0);
  const bool sampled = contact.samples > 1;
  if(sampled && samples_.empty()) {
    MakeSamples();
  }
  const unsigned int points =
    sampled ? (unsigned int)samples_.size() : shell->get_shell_node_count();
  for(unsigned int i = 0; i < points; i++) {
    PointContact point;
    if(!EvaluatePoint(context, i, eta, eta_dot, D, v_r, &point)) {
      continue;
    }
    const ksl_vec3_t& f = point.f;
    ksl_vec3_t f_r, moment;
    ksl_product_drinvv(&D.R, &f, &f_r);
    if(sampled) {
      const Sample& sample = samples_[i];
      shell->AddLayeredSurfaceForce(sample.element, sample.xi, sample.zeta,
                                    point.z, f_r, forces_.data());
    } else {
      shell->AddLayeredNodeForce(i, point.z, f_r, forces_.data());
    }
    ksl_cross_vv(&point.p, &f, &moment);
    ksl_axpy_vv(1.0, &f, &wrench.lin);
    ksl_axpy_vv(1.0, &moment, &wrench.ang);
    contact_nodes_++;
  }
  contact_force_ = wrench.lin;
  if(contact_nodes_ > 0) {
    context->AddBodyLoad(load_index_, wrench);
  }
  std::vector<double>& f = context->get_joint_working_forces();
  const int dq_index = shell->get_elastic_dq_index();
  for(unsigned int j = 0; j < n; j++) {
    f[size_t(dq_index) + j] += forces_[j];
  }
}

bool shift::core::force_module::tire::AncfTire::AddTangents(Context* context,
                                                            const double* y,
                                                            Tangents& tangents) {
  body::Ancf* shell = body_;
  if(load_index_ == -2) {
    load_index_ = context->GetBodyLoadIndex(shell);
  }
  const double* eta = y + shell->get_elastic_q_index();
  const double* eta_dot =
    y + context->get_q_count() + shell->get_elastic_dq_index();
  const int dq_index = shell->get_elastic_dq_index();

  /* the pressure's stiffness, then the contact's added */
  shell->PressureTangent(pressure, eta, &stiffness_);
  if(damping_.size() != stiffness_.size()) {
    damping_ = stiffness_;
  }
  damping_.SetZero();

  const ksl_SE3_t& D =
    context->get_dhva().d[shell->get_reference_frame()->get_index()];
  const ksl_screw_t v_r = context->GetBodyVelocity(load_index_);
  const bool sampled = contact.samples > 1;
  if(sampled && samples_.empty()) {
    MakeSamples();
  }
  const unsigned int points =
    sampled ? (unsigned int)samples_.size() : shell->get_shell_node_count();
  const bool has_body = load_index_ > -1;
  double body_stiffness[36] = {}, body_damping[36] = {};
  std::vector<std::pair<unsigned int, ksl_vec3_t>> map;
  std::vector<ksl_vec3_t> t;
  for(unsigned int i = 0; i < points; i++) {
    PointContact point;
    if(!EvaluatePoint(context, i, eta, eta_dot, D, v_r, &point)) {
      continue;
    }
    const ksl_vec3_t& n = point.normal;
    const ksl_vec3_t& f = point.f;
    /* f = f_n (-n + t(v)) and f_n = share (k depth + c n.v): X_p =
    df/dp = (f / f_n) share k n^T, X_v = df/dv = (f / f_n) share c n^T +
    f_n dt/dv, t = -mu tanh(s / v_s) u, u the unit sliding velocity, s its
    speed, dt/dv = -mu (tanh / s (I - u u^T) + tanh' u u^T)(I - n n^T) */
    double x_p[9], x_v[9];
    for(int r = 0; r < 3; r++) {
      for(int c = 0; c < 3; c++) {
        const double ratio = f.at[r] / point.f_n;
        x_p[r * 3 + c] = ratio * point.share * contact.stiffness * n.at[c];
        x_v[r * 3 + c] = ratio * point.share * contact.damping * n.at[c];
      }
    }
    if(contact.friction > 0.0) {
      const double v_s = contact.slip_speed;
      const double s = point.speed;
      const double g = std::tanh(s / v_s);
      const double g_over_s = s > 1e-12 * v_s ? g / s : 1.0 / v_s;
      const double g_prime = (1.0 - g * g) / v_s;
      ksl_vec3_t u = ksl_vec3(0.0, 0.0, 0.0);
      if(s > 1e-12 * v_s) {
        ksl_product_av(1.0 / s, &point.sliding, &u);
      }
      double a[9], projection[9];
      for(int r = 0; r < 3; r++) {
        for(int c = 0; c < 3; c++) {
          const double uu = u.at[r] * u.at[c];
          a[r * 3 + c] = g_over_s * ((r == c ? 1.0 : 0.0) - uu) + g_prime * uu;
          projection[r * 3 + c] = (r == c ? 1.0 : 0.0) - n.at[r] * n.at[c];
        }
      }
      for(int r = 0; r < 3; r++) {
        for(int c = 0; c < 3; c++) {
          double sum = 0.0;
          for(int m = 0; m < 3; m++) {
            sum += a[r * 3 + m] * projection[m * 3 + c];
          }
          x_v[r * 3 + c] -= contact.friction * point.f_n * sum;
        }
      }
    }
    /* the point moves with the frame's displacement (E delta) at the
    frame's twist, so its velocity takes w x E delta: X = X_p + X_v [w x] */
    const ksl_vec3_t& w = v_r.ang;
    const double cross_w[9] = {0.0,     -w.at[2], w.at[1], w.at[2], 0.0,
                               -w.at[0], -w.at[1], w.at[0], 0.0};
    double x[9];
    for(int r = 0; r < 3; r++) {
      for(int c = 0; c < 3; c++) {
        double sum = x_p[r * 3 + c];
        for(int m = 0; m < 3; m++) {
          sum += x_v[r * 3 + m] * cross_w[m * 3 + c];
        }
        x[r * 3 + c] = sum;
      }
    }

    /* the elastic coordinates move the point by t_j = R s_j */
    if(sampled) {
      const Sample& sample = samples_[i];
      shell->LayeredSurfacePointMap(sample.element, sample.xi, sample.zeta,
                                    point.z, &map);
    } else {
      shell->LayeredNodePointMap(i, point.z, &map);
    }
    t.resize(map.size());
    for(size_t m = 0; m < map.size(); m++) {
      ksl_product_drv(&D.R, &map[m].second, &t[m]);
    }
    auto product = [](const double a[9], const ksl_vec3_t& v) {
      ksl_vec3_t out;
      for(int r = 0; r < 3; r++) {
        out.at[r] = a[r * 3] * v.at[0] + a[r * 3 + 1] * v.at[1] +
                    a[r * 3 + 2] * v.at[2];
      }
      return out;
    };
    /* Q_i = t_i . f: K_ij = -t_i . X t_j, C_ij = -t_i . X_v t_j */
    for(size_t b = 0; b < map.size(); b++) {
      const ksl_vec3_t x_t = product(x, t[b]);
      const ksl_vec3_t x_v_t = product(x_v, t[b]);
      for(size_t a = 0; a < map.size(); a++) {
        stiffness_.Add(map[a].first, map[b].first,
                       -ksl_dot_vv(&t[a], &x_t));
        damping_.Add(map[a].first, map[b].first,
                     -ksl_dot_vv(&t[a], &x_v_t));
      }
    }
    if(!has_body) {
      continue;
    }
    /* with the frame: E = [I, -[p x]] maps its displacement and twist to
    the point's */
    double e[18];
    Tangents::PointMap(point.p, e);
    for(size_t a = 0; a < map.size(); a++) {
      const int dq = dq_index + static_cast<int>(map[a].first);
      /* the rows -dQ_a/d delta = -t_a^T X E - [0, t_a x f] (the frame's
      turn turns f into the reference frame's coordinates) and
      -dQ_a/dv = -t_a^T X_v E */
      double row_k[6], row_c[6];
      ksl_vec3_t t_x, t_x_v;
      for(int c = 0; c < 3; c++) {
        t_x.at[c] = t_x_v.at[c] = 0.0;
        for(int r = 0; r < 3; r++) {
          t_x.at[c] += t[a].at[r] * x[r * 3 + c];
          t_x_v.at[c] += t[a].at[r] * x_v[r * 3 + c];
        }
      }
      ksl_vec3_t t_cross_f;
      ksl_cross_vv(&t[a], &f, &t_cross_f);
      for(int c = 0; c < 6; c++) {
        row_k[c] = row_c[c] = 0.0;
        for(int r = 0; r < 3; r++) {
          row_k[c] -= t_x.at[r] * e[r * 6 + c];
          row_c[c] -= t_x_v.at[r] * e[r * 6 + c];
        }
      }
      for(int c = 0; c < 3; c++) {
        row_k[3 + c] -= t_cross_f.at[c];
      }
      tangents.AddElasticBodyStiffness(dq, load_index_, row_k);
      tangents.AddElasticBodyDamping(dq, load_index_, row_c);
      /* the columns of the wrench (f, p x f): -E^T X t_a + [0; f x t_a]
      and -E^T X_v t_a */
      const ksl_vec3_t x_t = product(x, t[a]);
      const ksl_vec3_t x_v_t = product(x_v, t[a]);
      double column_k[6], column_c[6];
      for(int r = 0; r < 6; r++) {
        column_k[r] = column_c[r] = 0.0;
        for(int m = 0; m < 3; m++) {
          column_k[r] -= e[m * 6 + r] * x_t.at[m];
          column_c[r] -= e[m * 6 + r] * x_v_t.at[m];
        }
      }
      ksl_vec3_t f_cross_t;
      ksl_cross_vv(&f, &t[a], &f_cross_t);
      for(int c = 0; c < 3; c++) {
        column_k[3 + c] += f_cross_t.at[c];
      }
      tangents.AddBodyElasticStiffness(load_index_, dq, column_k);
      tangents.AddBodyElasticDamping(load_index_, dq, column_c);
    }
    /* the frame with itself: -E^T X E and the moment arm, -E^T X_v E */
    Tangents::AddPointBlock(point.p, x, point.p, -1.0, body_stiffness);
    Tangents::AddMomentArmBlock(point.p, f, 1.0, body_stiffness);
    Tangents::AddPointBlock(point.p, x_v, point.p, -1.0, body_damping);
  }
  if(has_body) {
    tangents.AddBodyStiffness(load_index_, load_index_, body_stiffness);
    tangents.AddBodyDamping(load_index_, load_index_, body_damping);
  }
  tangents.AddElasticBlock(dq_index, &stiffness_, &damping_);
  return true;
}

void shift::core::force_module::tire::AncfTire::Checkpoint(
  shift::core::checkpoint::Archive& archive) {
  archive.Version("force_module::tire::AncfTire", 1);
  archive.Value("contact_force", contact_force_);
  archive.Value("contact_nodes", contact_nodes_);
}
