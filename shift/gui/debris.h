#ifndef SHIFT_GUI_DEBRIS_H_
#define SHIFT_GUI_DEBRIS_H_

#include <cstdint>
#include <functional>
#include <vector>

#include <ksl/ksl.h>

namespace shift {
namespace gui {

/*! \brief the sizes of the stones a ground's tires throw (the surface
 * material's thrown_stones, core::environment::ThrownStones), m; median 0:
 * none */
struct DebrisSizes {
  float median = 0.f;
  float spread = 1.5f;
  float smallest = 0.003f;
  float largest = 0.03f;
  float restitution = 0.3f;
};

/*!
@brief The stones the tires throw from loose ground, drawn one by one: a
pool of kSlots instances of kShapes low stones of kSizes sizes (Mesh), whose
poses At gives at any time

Dust::AddWheel throws a mass m of stones (the share of the grit, the loose
layer the tread throws, between the smallest and largest diameters) where
it throws its grit, at the grit's speeds. The stones are drawn one for one:
the mass of each size class (Classes), between the geometric means of
neighbouring kDiameters within the smallest and largest, follows the
distribution by mass of Rosin and Rammler (1933)

\f[
F(d) = 1 - \exp\left(-\left(\frac{d}{d_{63}}\right)^n\right), \qquad
d_{63} = \frac{d_{50}}{(\ln 2)^{1/n}}
\f]

and the number of a class is its mass over that of a stone of its
diameter of kDiameters, \f$\rho_s \pi d^3 / 6\f$: a throw holds as many
stones of each class as its mass does (the fraction left drawn at random),
at most kMostPerThrow in all, a bound on the memory that a throw of the
coarse stones of a berm does not reach. A stone flies
under gravity (against the ground's normal, as the dust) and a drag linear
in its velocity, of response time \f$\tau = v_s / g\f$, \f$v_s\f$ its
settling speed (Dust::SettlingSpeed):

\f[
\underline{p}(s) = \underline{p}_0 + \underline{v}_\infty s
  + \tau (\underline{v}_0 - \underline{v}_\infty)(1 - e^{-s / \tau}),
\qquad \underline{v}_\infty = -g \tau \underline{n}
\f]

It lands where it meets the ground (the plane of the ground where it was
thrown, then that of the ground found under the landing, twice), bounces at
most kBounces times, keeping the share e (restitution) of its speed into
the ground and kSliding of that along it, and comes to rest once it bounces
slower than kSlowest; it lies there kRest seconds and sinks into the ground
over kSink seconds. All of a stone is worked out as it is thrown, from a
fixed seed: its pose is a function of the time alone, the same after a seek
as in a playback. Slots are taken in turn within each mesh, a new stone
taking the slot of the oldest.
*/
class Debris {
public:
  static constexpr int kShapes = 4;
  static constexpr int kSizes = 4;
  static constexpr int kMeshes = kShapes * kSizes;
  static constexpr int kSlotsPerMesh = 3072;
  static constexpr int kSlots = kMeshes * kSlotsPerMesh;
  /*! m, the diameters of the stones drawn */
  static constexpr float kDiameters[kSizes] = {0.006f, 0.01f, 0.016f,
                                               0.025f};
  static constexpr int kMostPerThrow = 128;
  static constexpr int kBounces = 2;
  /*! the share of the speed along the ground a bounce keeps, an estimate */
  static constexpr float kSliding = 0.6f;
  /*! m/s: a stone bouncing off the ground slower comes to rest */
  static constexpr float kSlowest = 0.4f;
  /*! s, a stone lies at rest, then sinks into the ground over kSink */
  static constexpr float kRest = 4.f;
  static constexpr float kSink = 0.5f;
  /*! s, the longest a stone flies */
  static constexpr float kLongestFlight = 3.f;
  static constexpr float kStoneDensity = 2650.f; /*!< kg/m^3, quartz */

  /*! \brief the ground under a point: true with the point of the surface
   * under it and its normal, up */
  using Ground = std::function<bool(const ksl_vec3f_t& point,
                                    ksl_vec3f_t& surface, ksl_vec3f_t& up)>;

  /*! \brief no stones; the acceleration of gravity (m/s^2) */
  void Clear(float gravity = 9.81f);
  void set_ground(Ground ground) {
    ground_ = std::move(ground);
  }

  /*! \brief the share by mass of the stones of \p sizes from \p d0 to \p
   * d1 (m), of the distribution truncated at the largest, its top size:
   * F(d) / F(d_max), none larger */
  static float Share(const DebrisSizes& sizes, float d0, float d1);
  /*! \brief the settling speed (m/s) in air of a stone of the diameter \p
   * d (m) */
  static float SettlingSpeed(float d, float gravity);
  /*! \brief the diameter (m) by mass at \p u (0 to 1) from the smallest to
   * the largest */
  static float Diameter(const DebrisSizes& sizes, float u);
  /*! \brief the number of stones of each of the kSizes per kg of those
   * from the smallest to the largest: the share by mass of each class,
   * between the geometric means of neighbouring kDiameters within the
   * smallest and largest, over the mass of a stone of its diameter */
  static void Classes(const DebrisSizes& sizes, float per_kg[kSizes]);
  /*! \brief the mesh (of kMeshes) of slot \p slot */
  static int SlotMesh(int slot) {
    return slot / kSlotsPerMesh;
  }
  /*! \brief the size (of kSizes) of mesh \p mesh */
  static int MeshSize(int mesh) {
    return mesh / kShapes;
  }
  /*! \brief a low stone of shape \p shape (0 to kShapes - 1), about 1 m
   * across, centered: positions and triangles (counterclockwise from
   * outside), from a fixed seed */
  static void Mesh(int shape, std::vector<float>& vertices,
                   std::vector<int>& triangles);

  /*! \brief throws stones of \p mass (kg) at time \p t from \p position on
   * the ground of normal \p up (unit), across the tread along \p axle by up
   * to \p width: at the share a to b of the hub's \p velocity, c to d of
   * the tread's \p tread over the ground, and \p release (m/s) at an angle
   * of sine e to f above the ground, as the grit (Dust) */
  void Throw(double t, const ksl_vec3f_t& position, const ksl_vec3f_t& up,
             const ksl_vec3f_t& axle, float width,
             const ksl_vec3f_t& velocity, const ksl_vec3f_t& tread,
             float release, const float release_sines[2], float mass,
             const DebrisSizes& sizes);

  /*! \brief the poses of the kSlots slots at time \p t: those of the
   * stones in them, the others under the ground */
  void At(double t, ksl_SE3f_t* poses) const;

  size_t get_count() const {
    return stones_.size();
  }
  /*! \brief stone \p k at time \p t: false if not drawn then, else its
   * pose (its center) and diameter */
  bool StoneAt(size_t k, double t, ksl_SE3f_t& pose, float& diameter) const;

private:
  struct Leg {
    double t0;
    ksl_vec3f_t p0, v0;
    float spin; /*!< rad/s */
  };
  struct Stone {
    double t0;
    float diameter;
    float tau;
    int slot;
    int legs;
    Leg leg[kBounces + 1];
    double rest; /*!< when it comes to rest */
    ksl_vec3f_t rest_position;
    ksl_vec3f_t up; /*!< of the ground it lies on */
    ksl_quaternion_t q0; /*!< orientation as thrown */
    ksl_vec3f_t axis;
  };
  float Random();
  /*! the center of a stone on leg \p leg at time \p s after its start */
  ksl_vec3f_t Position(const Stone& stone, const Leg& leg, float s) const;
  ksl_vec3f_t Velocity(const Stone& stone, const Leg& leg, float s) const;
  /*! the time after the start of \p leg at which the stone's bottom meets
   * the plane through \p surface of normal \p up; < 0 if not by
   * kLongestFlight */
  float Landing(const Stone& stone, const Leg& leg, const ksl_vec3f_t& surface,
                const ksl_vec3f_t& up) const;
  /*! the turn of a stone from its orientation as thrown, at time t */
  void Orientation(const Stone& stone, double t, ksl_quaternion_t& q) const;
  static ksl_vec3f_t Axpy(float a, const ksl_vec3f_t& x,
                          const ksl_vec3f_t& y);
  static ksl_SE3f_t PoseOf(const ksl_quaternion_t& q, const ksl_vec3f_t& p);

  std::vector<Stone> stones_;
  int next_[kMeshes] = {};
  uint32_t seed_ = 11;
  float gravity_ = 9.81f;
  Ground ground_;
};

} // namespace gui
} // namespace shift

#endif
