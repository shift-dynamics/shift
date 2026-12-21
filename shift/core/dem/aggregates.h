#ifndef SHIFT_CORE_DEM_AGGREGATES_H_
#define SHIFT_CORE_DEM_AGGREGATES_H_

#include <array>
#include <cstdint>
#include <vector>

#include "ksl/ksl.h"
#include "shift/core/dem/dem.h"

namespace shift {
namespace core {
namespace dem {

/*!
@brief a group of particles that hang together, and its motion as if it were
rigid

The angular velocity is that of a rigid body of the aggregate's angular
momentum \f$\underline{h}\f$ (of the particles' motion about its center of mass
and of their own spins) and inertia \f$\bar{I}\f$,
\f$\underline{\omega} = \bar{I}^{-1} \underline{h}\f$. The semi-axes
\f$a \ge b \ge c\f$ are those of the uniform ellipsoid of its mass and
principal moments of inertia \f$I_1 \le I_2 \le I_3\f$,
\f$a^2 = \frac{5}{2m}(I_2 + I_3 - I_1)\f$ and so on: a measure of its shape
that no single particle at its surface sways.
*/
struct Aggregate {
  /*! the indices of its particles, ascending */
  std::vector<uint32_t> particles;
  double mass = 0.0;           //!< kg
  ksl_vec3_t center;           //!< center of mass (m)
  ksl_vec3_t velocity;         //!< of the center of mass (m/s)
  ksl_vec3_t angular_momentum; //!< about the center of mass (kg m^2/s)
  ksl_vec3_t angular_velocity; //!< rad/s
  std::array<double, 3> moments;   //!< principal, ascending (kg m^2)
  std::array<double, 3> semi_axes; //!< a >= b >= c (m)
  /*! the unit principal axes, along a, b and c */
  std::array<ksl_vec3_t, 3> axes;
  /*! root mean square speed of the particles' centers against the rigid
   * motion (m/s): how much the aggregate still moves within itself */
  double internal_speed = 0.0;
};

/*!
@brief the aggregates of at least least particles, the heaviest first

Two particles are linked when their centers are no farther apart than link
times the sum of their bounding radii, and an aggregate is all particles
linked to one another through others (friends of friends). At a link of 1,
particles that touch are always linked; convex hulls may be linked a little
before they touch.
*/
std::vector<Aggregate> FindAggregates(const State& state,
                                      const std::vector<Template>& templates,
                                      double link = 1.0, size_t least = 10);

/*! \brief the aggregate of the given particles (at least one) of state */
Aggregate MeasureAggregate(const State& state,
                           const std::vector<Template>& templates,
                           const std::vector<uint32_t>& particles);

/*!
@brief the mechanical energy and the momenta of all the particles, of which
a closed cloud keeps its momenta and, between collisions, its energy

The gravitational energy is that of every pair,
\f$-\sum_{i<j} g m_i m_j / \sqrt{d_{ij}^2 + \epsilon^2}\f$, in double
precision, whether the simulation sums pairs or a tree. The energy stored in
contacts pressed together is not counted.
*/
struct Budget {
  double mass = 0.0;        //!< kg
  double translation = 0.0; //!< kinetic energy of the centers of mass (J)
  double rotation = 0.0;    //!< kinetic energy of the spins (J)
  double gravity = 0.0;     //!< gravitational potential energy (J)
  ksl_vec3_t center;           //!< center of mass (m)
  ksl_vec3_t momentum;         //!< kg m/s
  ksl_vec3_t angular_momentum; //!< about the center of mass (kg m^2/s)
  double Energy() const {
    return translation + rotation + gravity;
  }
};
/*! \brief the budget of state, its pairs summed by threads threads (0 for
 * one a core); the sums do not depend on the number of threads */
Budget MeasureBudget(const State& state,
                     const std::vector<Template>& templates,
                     const SelfGravity& gravity, unsigned threads = 0);

/*! \brief the orbit of two point masses about each other that passes
 * through their present positions and velocities */
struct MutualOrbit {
  bool bound = false;
  double separation = 0.0;   //!< now (m)
  double speed = 0.0;        //!< relative, now (m/s)
  double semi_major = 0.0;   //!< m, negative when not bound
  double eccentricity = 0.0;
  double periapsis = 0.0;    //!< the least separation (m)
  double period = 0.0;       //!< s, infinite when not bound
};
MutualOrbit OrbitOf(const Aggregate& a, const Aggregate& b,
                    double gravitational_constant);

} // namespace dem
} // namespace core
} // namespace shift

#endif
