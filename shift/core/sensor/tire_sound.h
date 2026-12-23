#ifndef SHIFT_SENSOR_TIRE_SOUND_H_
#define SHIFT_SENSOR_TIRE_SOUND_H_

#include <memory>
#include <string>
#include <vector>

#include "ksl/vec3.h"
#include "shift/core/sensor/sound.h"

namespace shift {
namespace core {
namespace force_module {
namespace tire {
class Base;
}
} // namespace force_module

namespace sensor {

/*!
@brief the sound of a tire (sound::TireSynthesizer), from its contact with
the terrain

The source is the tire's contact patch. From the tire's contact (a tire
force module, any tire_type) at the output times the sensor gives:

- rolling noise, of the speed of the contact and its load;
- squeal, of the sliding speed of the tread (the slip velocity of the
  contact);
- impacts: the contact's path between two output times (the cubic of its
  positions and velocities at both) is sampled every profile_spacing along
  its length, and the terrain asked for the height of its surface there, as
  the tire would find it (Terrain::Query, with the pavement markers and their
  recesses, joints and bumps of the elevation map). The tread follows that
  profile averaged over the contact patch's length, patch_length, as a tire
  envelopes it; the tread's vertical acceleration, \f$v^2\f$ times the
  profile's curvature over a quarter of the patch (the tread does not follow
  what is shorter), drives the impacts and the ring of the tire's cavity at
  the samples of the sound. The sensor
  needs nothing of what is on the surface: the tick of a tire over a
  marker, or the thud of a pothole, comes from the profile alone;
- loose stones, in place of the rolling noise and the squeal, where the
  ground under the tire is gravel, and to a share where it is dirt or sand:
  by the name of the surface material there, else of the soil, else of the
  terrain's texture.

JSON:
\code
{"type": "tire_sound", "name": "right_front_tire_sound",
 "tire": "right_front_tire", "reference_load": 3600}
\endcode
*/
class TireSound : public Sound {
public:
  TireSound()
    : Sound() {
    DeclareParameters();
  }
  TireSound(std::string name)
    : Sound(name) {
    DeclareParameters();
  }
  virtual ~TireSound() override {}

  static std::unique_ptr<TireSound> Create();
  static bool is_registered() {
    return registered_;
  }

  void Connect() override;
  /*! \brief the contact of the last output, the profile under the tire and
   * the synthesizer */
  virtual void Checkpoint(shift::core::checkpoint::Archive& archive) override;

protected:
  void DeclareParameters() override;
  void Synthesize(double t0, double t1, int64_t first_sample,
                  size_t n) override;
  void Restart(double t) override;
  void Locate(ksl_vec3_t* position, ksl_vec3_t* velocity) override;

private:
  /*! \brief the state of the contact at an output time */
  struct State {
    bool contact = false;
    ksl_vec3_t position = {{0.0, 0.0, 0.0}}; //!< of the contact (fixed frame)
    ksl_vec3_t velocity = {{0.0, 0.0, 0.0}}; //!< of the contact's centre
    double speed = 0.0;                      //!< rolling (m/s)
    double load = 0.0;                       //!< share of reference_load
    double slip = 0.0;                       //!< sliding speed (m/s)
    double stones = 0.0; //!< share of loose stones in the ground
  };
  State Measure() const;
  /*! \brief the share of loose stones in the ground at a point, 0 to 1 */
  double StonesAt(const ksl_vec3_t& point) const;
  /*! \brief the height (m, up) of the terrain's surface under point; false
   * where no terrain has a surface */
  bool Height(const ksl_vec3_t& point, double* height) const;
  /*! \brief a new station of the profile at arc length s with the height h:
   * the patch's average over the last patch_length of stations */
  void AddStation(double s, double h);

  std::string tire_name_;
  const force_module::tire::Base* tire_ = nullptr;
  /*! of a recorded run (set_output_finder), the load of the tire in its
   * log, null if it holds none */
  const double* recorded_load_ = nullptr;
  double reference_load_ = 3500.0;
  double profile_spacing_ = 0.004;
  double patch_length_ = 0.12;
  shift::core::sound::TireVoice voice_;
  shift::core::sound::TireSynthesizer synthesizer_;

  State last_;
  /* the profile: the heights of the last patch_length of stations and
  their sum, and the averaged profile at the stations of the interval, after
  the last of the one before */
  std::vector<double> patch_;
  size_t patch_at_ = 0;
  size_t patch_count_ = 0;
  double patch_sum_ = 0.0;
  double distance_ = 0.0;     //!< arc length of the path so far (m)
  double next_station_ = 0.0; //!< arc length of the next station
  std::vector<double> profile_s_, profile_h_;
  std::vector<double> speeds_, loads_, slips_, accelerations_, stones_;
  std::vector<double> table_s_; //!< arc length at even shares of the interval
  static bool registered_;
};

} // namespace sensor
} // namespace core
} // namespace shift

#endif
