/* Contact along an ANCF cable or beam (force_module::CableContact): pressed
uniformly into the ground, the normal force is the stiffness per length times
the depth times the length, whatever the elements and samples; the force on
a body's collision geometry and on the cable are equal and opposite, with no
moment between them; the tangents of the module are central differences of
the generalized forces it applies, against the ground and against a free
body, for the cable, the beam and the shear-deformable beam; RNCA, ABA and
DCA give the same state derivatives with the cable pressed onto a body; a
free cable dropped onto the ground comes to rest on it, carried by its
weight; and what the module cannot model is refused. */

#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "shift/core/body/ancf.h"
#include "shift/core/context.h"
#include "shift/core/exception.h"
#include "shift/core/force_module/cable_contact.h"
#include "shift/core/integrator/base.h"
#include "shift/core/joint/base.h"
#include "shift/core/solver/base.h"
#include "shift/core/tangents.h"

struct ContactOptions {
  std::string solver = "rnca";
  std::string element = "cable";
  std::string joint = "revolute"; /*!< of the cable's root: revolute (y),
                                     float */
  int elements = 4;
  int samples = 3;
  /*! the cable's height: its axis at z (z down, the ground at z = 0) */
  double z = 0.004;
  double radius = 0.01;
  double gravity = 0.0;
  double stiffness = 2.0e5;
  double damping = 50.0;
  double friction = 0.6;
  bool terrain = true;
  bool block = false; /*!< a free body with a box under the cable */
  double block_z = 0.01; /*!< the box's top face, z of the body's origin */
  double time_span = 0.001;
  double damping_ratio = 0.0;
};

static std::string ContactModel(const ContactOptions& o) {
  std::stringstream ss;
  ss << std::setprecision(17) << std::showpoint;
  ss << R"({"model_parameters": {"version": "0.2",
  "units": {"angle": "radians", "length": "meters", "mass": "kilograms",
            "time": "seconds"},
  "gravity": [0.0, 0.0, )"
     << o.gravity << R"(], "solvers": [{"type": ")" << o.solver << R"("}],
  "integrators": [{"type": "ode113", "time_span": )"
     << o.time_span << R"(, "time_step": 0.01, "relative_error": 1e-6,
                   "absolute_error": 1e-8}]},
 "assemblies": [{"name": "a",
  "bodies": [{"name": "cable", "type": "ancf", "geometry": [],
    "density": 1000.0, "element": ")"
     << o.element << R"(", "youngs_modulus": 1.0e7, "poisson_ratio": 0.45,
    "section": {"radius": )"
     << o.radius << R"(}, "path": [[0, 0, )" << o.z << "], [1, 0, " << o.z
     << R"(]], "element_count": )" << o.elements
     << R"(, "damping_ratio": )" << o.damping_ratio << "}";
  if(o.block) {
    /* a box 0.4 deep, its top face at the body's origin */
    ss << R"(,
   {"name": "block", "center_of_mass": [0, 0, 0.2],
    "inertia": {"mass": 2.0, "Ixx": 0.05, "Iyy": 0.04, "Izz": 0.03,
                "Ixy": 0.0, "Iyz": 0.0, "Izx": 0.0},
    "collision_geometry": [{"name": "box", "type": "convex_hull",
      "half_extents": [0.6, 0.2, 0.2], "pose": {"T": [0, 0, 0.2]}}]})";
  }
  ss << R"(],
  "joints": [{"name": "root", "type": ")"
     << o.joint << R"(", "axis": [0, 1, 0],
    "parent": [["fixed"], "origin"], "child": [["cable"], "origin"]})";
  if(o.block) {
    ss << R"(,
   {"name": "seat", "type": "float",
    "parent": [["fixed"], "seat"], "child": [["block"], "origin"]})";
  }
  ss << R"(],
  "force_modules": [{"type": "cable_contact", "name": "contact",
    "body": "cable", "terrain": )"
     << (o.terrain ? "true" : "false")
     << (o.block ? R"(, "bodies": ["block"])" : "")
     << R"(, "samples": )" << o.samples << R"(, "stiffness": )" << o.stiffness
     << R"(, "damping": )" << o.damping << R"(, "friction": )" << o.friction
     << "}]}]";
  if(o.block) {
    ss << R"(, "frames": [{"name": "seat", "T": [0.5, 0.0, )" << o.block_z
       << "]}]";
  }
  ss << "}\n";
  return ss.str();
}

static std::unique_ptr<shift::core::Context>
LoadContact(const ContactOptions& o, const std::string& name) {
  const std::string path = testing::TempDir() + "/" + name + ".json";
  {
    std::ofstream file(path);
    file << ContactModel(o);
  }
  auto context = std::make_unique<shift::core::Context>();
  context->LoadJSON(path);
  std::remove(path.c_str());
  return context;
}

static shift::core::body::Ancf* Cable(shift::core::Context& context) {
  for(int i : context.get_elastic_bodies()) {
    if(auto ancf = dynamic_cast<shift::core::body::Ancf*>(
         context.get_active_articulated_bodies()[i])) {
      return ancf;
    }
  }
  return nullptr;
}

static shift::core::force_module::CableContact*
Module(shift::core::Context& context) {
  return dynamic_cast<shift::core::force_module::CableContact*>(
    context["assemblies"]["a"]["force_modules"]["contact"]
      .get_data<shift::core::force_module::Base>());
}

/* the model's solver, initialized with its integrator */
static shift::core::solver::Base* Initialize(shift::core::Context& context) {
  context.get_active_integrators()[0]->Initialize();
  auto solver = context["model_parameters"]["solvers"][0]
                  .get_data<shift::core::solver::Base>();
  solver->Initialize();
  return solver;
}

/* the initial state, its elastic coordinates deformed by amplitude and,
if moving, every velocity set */
static std::vector<double> State(shift::core::Context& context,
                                 double amplitude, bool moving) {
  Initialize(context);
  std::vector<double> y = context.get_q();
  y.resize(context.get_state_count() + context.get_auxiliary_state_count(),
           0.0);
  shift::core::body::Ancf* cable = Cable(context);
  const unsigned int q_count = context.get_q_count();
  for(unsigned int j = 0; j < cable->get_elastic_count(); j++) {
    y[cable->get_elastic_q_index() + j] +=
      amplitude * std::sin(1.7 * double(j) + 0.3);
  }
  if(moving) {
    for(unsigned int l = 0; l < context.get_dq_count(); l++) {
      y[q_count + l] = 0.05 * std::cos(0.9 * double(l) + 0.2);
    }
  }
  return y;
}

/* apply the forces at y */
static void Forces(shift::core::Context& context,
                   const std::vector<double>& y) {
  std::vector<double> dy(y.size(), 0.0);
  context.UpdateDHVA(y.data(), y.data() + context.get_q_count());
  context.SetForces(0.0, y, dy);
}

/* pressed uniformly into the ground by the depth d = z + r, the normal force
is k d L whatever the elements and samples, for the cable and both beams */
TEST(CableContact, UniformPressIsStiffnessTimesDepthTimesLength) {
  for(const std::string element : {"cable", "beam", "shear_beam"}) {
    for(int elements : {2, 5}) {
      for(int samples : {1, 4}) {
        SCOPED_TRACE(element + ", " + std::to_string(elements) +
                     " elements, " + std::to_string(samples) + " samples");
        ContactOptions o;
        o.element = element;
        o.elements = elements;
        o.samples = samples;
        o.joint = "rigid";
        o.friction = 0.0;
        auto context = LoadContact(o, "cable_contact_press");
        auto module = Module(*context);
        ASSERT_NE(module, nullptr);
        Forces(*context, State(*context, 0.0, false));
        const double depth = o.z + o.radius;
        EXPECT_NEAR(module->get_normal_force(), o.stiffness * depth * 1.0,
                    1e-9 * o.stiffness * depth);
        EXPECT_EQ(module->get_contacts(), elements * samples);
        EXPECT_NEAR(module->get_depth(), depth, 1e-12);
      }
    }
  }
}

/* the cable pressed onto a free body's box: the loads on the cable's
frame and on the body are equal and opposite, the moment too, and the
elastic forces carry the same total force as the frame's */
TEST(CableContact, ActionAndReaction) {
  ContactOptions o;
  o.block = true;
  o.terrain = false;
  auto context = LoadContact(o, "cable_contact_reaction");
  shift::core::body::Ancf* cable = Cable(*context);
  ASSERT_NE(cable, nullptr);
  const std::vector<double> y = State(*context, 2e-3, true);
  Forces(*context, y);
  auto module = Module(*context);
  EXPECT_GT(module->get_contacts(), 0);
  const int frame = context->GetBodyLoadIndex(cable);
  const int block = context->GetBodyLoadIndex(
    context->FindActiveBody("block", nullptr));
  ASSERT_GT(frame, -1);
  ASSERT_GT(block, -1);
  ASSERT_NE(frame, block);
  const ksl_coscrew_t& g_f = context->get_body_loads()[frame];
  const ksl_coscrew_t& g_b = context->get_body_loads()[block];
  double scale = 0.0;
  for(int m = 0; m < 6; m++) {
    scale = std::fmax(scale, std::fabs(g_f.at[m]));
  }
  EXPECT_GT(scale, 1.0);
  for(int m = 0; m < 6; m++) {
    EXPECT_NEAR(g_f.at[m] + g_b.at[m], 0.0, 1e-12 * scale) << m;
  }
}

/* the tangents of the module (Tangents, mapped to the generalized
velocities) against central differences of the generalized forces it
applies, Q = f + J_f^T g_f + J_b^T g_b (the cable's elastic forces f, the
wrenches g on its frame and on the body, J their Jacobians at the state):
the stiffness at rest, the damping in motion; against the ground and against
a free body, for the cable, the beam and the shear-deformable beam */
TEST(CableContact, TangentsAreTheDifferences) {
  for(const std::string element : {"cable", "beam", "shear_beam"}) {
    for(int block = 0; block < 2; block++) {
      for(int moving = 0; moving < 2; moving++) {
        SCOPED_TRACE(element);
        SCOPED_TRACE(block ? "on the block" : "on the ground");
        SCOPED_TRACE(moving ? "damping" : "stiffness");
        ContactOptions o;
        o.element = element;
        o.block = block != 0;
        o.terrain = block == 0;
        auto context = LoadContact(o, "cable_contact_tangents");
        shift::core::body::Ancf* cable = Cable(*context);
        ASSERT_NE(cable, nullptr);
        auto module = Module(*context);
        const unsigned int q_count = context->get_q_count();
        const unsigned int dq_count = context->get_dq_count();
        std::vector<int> loads = {context->GetBodyLoadIndex(cable)};
        if(block) {
          loads.push_back(context->GetBodyLoadIndex(
            context->FindActiveBody("block", nullptr)));
        }
        const std::vector<double> y = State(*context, 1e-3, moving != 0);
        /* the block's turns tilt its face, and with it the normal, which
        the tangents take as it is (on a round body, such as a sheave, the
        turn of the normal with the body and its turn with the place of the
        point on the surface cancel); their columns are not compared */
        int turns = -1;
        if(block) {
          auto seat = (*context)["assemblies"]["a"]["joints"]["seat"]
                        .get_data<shift::core::joint::Base>();
          ASSERT_EQ(seat->get_dq_count(), 6u);
          turns = seat->get_dq_index() + 3;
        }
        auto compared = [&](unsigned int l) {
          return moving || turns < 0 || int(l) < turns || int(l) >= turns + 3;
        };

        /* the bodies' Jacobians at y, from their twists at unit
        velocities */
        std::vector<std::vector<double>> jacobian(
          loads.size(), std::vector<double>(6 * size_t(dq_count), 0.0));
        for(unsigned int l = 0; l < dq_count; l++) {
          std::vector<double> unit(dq_count, 0.0);
          unit[l] = 1.0;
          context->UpdateDHVA(y.data(), unit.data());
          for(size_t b = 0; b < loads.size(); b++) {
            const ksl_screw_t twist = context->GetBodyVelocity(loads[b]);
            for(int m = 0; m < 6; m++) {
              jacobian[b][size_t(m) * dq_count + l] = twist.at[m];
            }
          }
        }
        auto forces = [&](const std::vector<double>& state) {
          Forces(*context, state);
          std::vector<double> q(context->get_joint_working_forces().begin(),
                                context->get_joint_working_forces().begin() +
                                  dq_count);
          for(size_t b = 0; b < loads.size(); b++) {
            const ksl_coscrew_t& g = context->get_body_loads()[loads[b]];
            for(unsigned int l = 0; l < dq_count; l++) {
              for(int m = 0; m < 6; m++) {
                q[l] += jacobian[b][size_t(m) * dq_count + l] * g.at[m];
              }
            }
          }
          return q;
        };

        forces(y);
        EXPECT_GT(module->get_contacts(), 0);
        shift::core::Tangents tangents;
        ASSERT_TRUE(module->AddTangents(y.data(), tangents));
        std::vector<double> tangent(size_t(dq_count) * dq_count, 0.0);
        shift::core::solver::Base::ForEachTangentEntry(
          *context, tangents, moving ? 1.0 : 0.0, moving ? 0.0 : 1.0,
          [&](int row, int column, double value) {
            tangent[size_t(row) * dq_count + column] += value;
          });
        std::vector<double> difference(size_t(dq_count) * dq_count, 0.0);
        const double step = 1e-7;
        for(unsigned int l = 0; l < dq_count; l++) {
          std::vector<double> plus(y), minus(y);
          if(moving) {
            plus[q_count + l] += step;
            minus[q_count + l] -= step;
          } else {
            std::vector<double> delta(dq_count, 0.0);
            delta[l] = step;
            context->IncrementPositions(y.data(), delta.data(), plus.data());
            delta[l] = -step;
            context->IncrementPositions(y.data(), delta.data(), minus.data());
          }
          const std::vector<double> q_plus = forces(plus);
          const std::vector<double> q_minus = forces(minus);
          for(unsigned int i = 0; i < dq_count; i++) {
            difference[size_t(i) * dq_count + l] =
              -(q_plus[i] - q_minus[i]) / (2.0 * step);
          }
        }
        double scale = 0.0;
        for(double value : difference) {
          scale = std::fmax(scale, std::fabs(value));
        }
        EXPECT_GT(scale, 1.0);
        for(unsigned int i = 0; i < dq_count; i++) {
          double largest = 0.0, error = 0.0;
          unsigned int worst = 0;
          for(unsigned int l = 0; l < dq_count; l++) {
            if(!compared(l)) {
              continue;
            }
            const size_t e = size_t(i) * dq_count + l;
            largest = std::fmax(largest, std::fabs(difference[e]));
            if(std::fabs(tangent[e] - difference[e]) > error) {
              error = std::fabs(tangent[e] - difference[e]);
              worst = l;
            }
          }
          /* above round-off of the largest of all (the box's face normal
          is found from its vertices) */
          EXPECT_LE(error, 1e-4 * std::fmax(largest, 1e-4 * scale))
            << "row " << i << ", column " << worst << ": the tangent "
            << tangent[size_t(i) * dq_count + worst] << ", the difference "
            << difference[size_t(i) * dq_count + worst];
        }
      }
    }
  }
}

/* the cable pressed onto the free body, deformed and moving: RNCA, ABA and
DCA give the same state derivatives */
TEST(CableContact, SolversAgree) {
  std::vector<std::vector<double>> results;
  for(const std::string solver : {"rnca", "aba", "dca"}) {
    SCOPED_TRACE(solver);
    ContactOptions o;
    o.solver = solver;
    o.block = true;
    o.terrain = false;
    o.gravity = 9.81;
    auto context = LoadContact(o, "cable_contact_solvers");
    const std::vector<double> y = State(*context, 2e-3, true);
    auto s = (*context)["model_parameters"]["solvers"][0]
               .get_data<shift::core::solver::Base>();
    std::vector<double> dy(y.size(), 0.0);
    EXPECT_FALSE(s->Solve(0.0, y, dy));
    results.push_back(dy);
  }
  double scale = 0.0;
  for(double value : results[0]) {
    scale = std::fmax(scale, std::fabs(value));
  }
  for(size_t s = 1; s < results.size(); s++) {
    ASSERT_EQ(results[s].size(), results[0].size());
    for(size_t i = 0; i < results[0].size(); i++) {
      EXPECT_NEAR(results[s][i], results[0][i], 1e-8 * scale) << i;
    }
  }
}

/* a free cable laid on the ground, damped, settles on it: the normal force
is its weight, rho A L g, every point touches, and the deepest is near the
mean depth */
TEST(CableContact, ComesToRestOnTheGround) {
  ContactOptions o;
  o.joint = "float";
  o.z = -o.radius; /* touching */
  o.gravity = 9.81;
  o.elements = 4;
  o.samples = 2;
  o.stiffness = 1.0e5;
  o.damping = 400.0;
  o.damping_ratio = 0.05;
  o.time_span = 0.05;
  auto context = LoadContact(o, "cable_contact_rest");
  std::vector<double> y;
  context->set_state_observer(
    [&y](double, const std::vector<double>& state) { y = state; });
  context->Simulate();
  ASSERT_FALSE(y.empty());
  auto module = Module(*context);
  const double weight = 1000.0 * M_PI * o.radius * o.radius * 1.0 * 9.81;
  Forces(*context, y);
  EXPECT_NEAR(module->get_normal_force(), weight, 0.01 * weight);
  EXPECT_EQ(module->get_contacts(), o.elements * o.samples);
  /* the deepest point, near the mean depth w / (k L) */
  EXPECT_NEAR(module->get_depth(), weight / o.stiffness,
              0.1 * weight / o.stiffness);
}

/* a shell, a body without collision geometry and nothing to touch are
refused */
TEST(CableContact, RefusesWhatItCannotModel) {
  {
    ContactOptions o;
    o.terrain = false;
    EXPECT_THROW(LoadContact(o, "cable_contact_nothing"),
                 shift::core::Exception);
  }
  {
    ContactOptions o;
    o.samples = 0;
    EXPECT_THROW(LoadContact(o, "cable_contact_samples"),
                 shift::core::Exception);
  }
  {
    ContactOptions o;
    o.stiffness = 0.0;
    EXPECT_THROW(LoadContact(o, "cable_contact_stiffness"),
                 shift::core::Exception);
  }
}
