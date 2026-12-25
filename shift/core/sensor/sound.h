#ifndef SHIFT_SENSOR_SOUND_H_
#define SHIFT_SENSOR_SOUND_H_

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "ksl/vec3.h"
#include "shift/core/sensor/base.h"
#include "shift/core/sound/synthesis.h"

namespace shift {
namespace core {

class Frame;
namespace body {
class Base;
}
namespace parameter {
class List;
}

namespace sensor {

/*!
@brief Base class of the sensors whose output is a sound: a stream of
samples of sound pressure and the place it comes from

A sound sensor listens to the model as it runs and gives, at each output
time, the samples of the sound its source made since the last output time
(get_samples), sound pressure (Pa) at 1 m from the source, at sample_rate,
and the source's position and velocity in the fixed frame (get_position,
get_velocity). The listener makes of them what is heard where it is: the
viewer plays them as heard from its camera, each source fainter as 1 / r
with the distance r, later by r / c (c the speed of sound), so that a moving
source changes pitch, and duller with the air's absorption; with file, the
sensor also writes its stream, as heard at 1 m, to a WAV file of 32-bit
floats.

The samples of an output are those of the times (t_prev, t], sample k at
time k / sample_rate, so that the streams of the outputs join without a gap.
A sound sensor reads the outputs of other components (the speed of an
engine, the contact of a tire) and interpolates them over the interval. The
source is at frame, a body and one of its frames, or where the sensor puts it
(the contact patch of a tire).

Outputs: x, y, z, the source's position in the fixed frame (m), and rms,
the rms sound pressure at 1 m of the last output's samples (Pa).

The sensors: engine_sound (EngineSound), tire_sound (TireSound).
*/
class Sound : public Base {
public:
  Sound()
    : Base() {
    DeclareParameters();
  }
  Sound(std::string name)
    : Base(name) {
    DeclareParameters();
  }
  virtual ~Sound() override {}

  void Connect() override;
  void Update(const double*) override {}
  void UpdateOutputs(double t, const double* y) override;
  /*! \brief the samples and the place of the last output, the time and the
   * sample it ended at, and the length of the WAV file; on load, the file is
   * cut to that length and written on from there */
  virtual void Checkpoint(shift::core::checkpoint::Archive& archive) override;

  /*! \brief the samples (Pa at 1 m) of the times (t_prev, t] of the last
   * output, the first of them sample get_first_sample */
  const std::vector<float>& get_samples() const {
    return samples_;
  }
  /*! \brief the index of the first of get_samples, k for the time
   * k / sample_rate */
  int64_t get_first_sample() const {
    return first_sample_;
  }
  double get_sample_rate() const {
    return sample_rate_;
  }

  /*! \brief where the output of a component is kept (its kind, its name as
   * the loggers write it, and the output), null if nowhere */
  using OutputFinder = std::function<const double*(
    const std::string& kind, const std::string& component,
    const std::string& output)>;
  /*! \brief read the outputs of other components where find has them
   * instead of in the model: the sound of a recorded run, whose outputs are
   * read from its log. Nothing is written to file then. An empty find goes
   * back to the model; either way the sound starts again */
  void set_output_finder(OutputFinder find) {
    find_ = std::move(find);
    started_ = false;
  }
  const ksl_vec3_t& get_position() const {
    return position_;
  }
  const ksl_vec3_t& get_velocity() const {
    return velocity_;
  }

protected:
  void DeclareParameters() override;

  /*! \brief the samples for the times (t0, t1]; n of them, the first at
   * first_sample. Called at every output time but the first, which has none;
   * fill samples_ (sized n) */
  virtual void Synthesize(double t0, double t1, int64_t first_sample,
                          size_t n) = 0;

  /*! \brief a run starts over (the first output, or an output earlier than
   * the last): forget what the last outputs held */
  virtual void Restart(double t) {
    (void)t;
  }

  /*! \brief the source's position and velocity in the fixed frame, at the
   * output time; by default those of frame */
  virtual void Locate(ksl_vec3_t* position, ksl_vec3_t* velocity);

  /*! \brief where the output key of the component (a force module, a
   * controller or a sensor, by name as the loggers find it) is kept; throws
   * if there is none. what names the parameter, for the message. With
   * set_output_finder, null for an output the recording does not hold */
  const double* FindOutput(const std::vector<std::string>& pair,
                           const std::string& what) const;
  bool has_output_finder() const {
    return bool(find_);
  }
  /*! \brief whether the sound has started: the first output was given */
  bool is_started() const {
    return started_;
  }

  /*! \brief the prefix of the sensor's messages */
  std::string Prefix() const {
    return "Sensor " + get_name() + ": ";
  }

  double sample_rate_ = 32000.0;
  std::vector<float> samples_;

  body::Base* body_ = nullptr;
  shift::core::Frame* frame_ = nullptr;

private:
  std::vector<std::string> body_frame_pair_;
  std::string file_;
  OutputFinder find_;
  int64_t first_sample_ = 0;
  int64_t next_sample_ = 0;
  double last_time_ = 0.0;
  bool started_ = false;
  ksl_vec3_t position_ = {{0.0, 0.0, 0.0}};
  ksl_vec3_t velocity_ = {{0.0, 0.0, 0.0}};
  double x_ = 0.0, y_ = 0.0, z_ = 0.0, level_ = 0.0;
  shift::core::sound::WavWriter wav_;
};

/*!
@brief the sound of an engine, from its speed and load (sound::EngineSynthesizer)

The firings of the cylinders into the exhaust, the intake, the valve train,
the turbocharger and, with anti_lag, the bangs in the exhaust off the
throttle, from two outputs of the model: speed, the engine's speed (rad/s),
and load, its fuel's share of full (0 to 1), e.g. those of a powertrain,
engine_speed and fuel. The source is frame, the tailpipe.

JSON:
\code
{"type": "engine_sound", "name": "engine_sound",
 "frame": ["chassis", "tailpipe"],
 "speed": ["drive", "engine_speed"], "load": ["drive", "fuel"],
 "cylinders": 4, "level": 6.0, "turbo_frequency": 6500, "anti_lag": true}
\endcode
*/
class EngineSound : public Sound {
public:
  EngineSound()
    : Sound() {
    DeclareParameters();
  }
  EngineSound(std::string name)
    : Sound(name) {
    DeclareParameters();
  }
  virtual ~EngineSound() override {}

  static std::unique_ptr<EngineSound> Create();
  static bool is_registered() {
    return registered_;
  }

  void Connect() override;
  /*! \brief the speed, the load, the ignition and the cuts of the last
   * output, the bangs since the one before, and the synthesizer; on load,
   * the outputs read are found again */
  virtual void Checkpoint(shift::core::checkpoint::Archive& archive) override;

  /*! \brief a bang in the exhaust (sound::Bang) */
  struct Bang {
    double time = 0.0; //!< s
    double size = 0.0; //!< a share of pop_level, up to 1
  };
  /*! \brief the bangs since the last output: the viewer draws the flames
   * of the fuel at the tailpipe by them */
  const std::vector<Bang>& get_bangs() const {
    return bangs_;
  }
  /*! \brief the body and the frame the sound comes from, the tailpipe */
  body::Base* get_body() const {
    return body_;
  }
  const shift::core::Frame* get_frame() const {
    return frame_;
  }

protected:
  void DeclareParameters() override;
  void Synthesize(double t0, double t1, int64_t first_sample,
                  size_t n) override;
  void Restart(double t) override;

private:
  /*! \brief where the outputs read are kept (FindOutput) */
  void FindOutputs();
  std::vector<Bang> bangs_;
  std::vector<std::string> speed_pair_, load_pair_, ignition_pair_,
    cut_time_pair_;
  const double* speed_ = nullptr;
  const double* load_ = nullptr;
  const double* ignition_ = nullptr;
  const double* cut_time_ = nullptr;
  double last_speed_ = 0.0, last_load_ = 0.0, last_ignition_ = 1.0,
         last_cut_time_ = 0.0;
  shift::core::sound::EngineVoice voice_;
  shift::core::sound::EngineSynthesizer synthesizer_;
  std::vector<double> speeds_, loads_, ignitions_;
  static bool registered_;
};

} // namespace sensor
} // namespace core
} // namespace shift

#endif
