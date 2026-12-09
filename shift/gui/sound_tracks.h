#ifndef SHIFT_GUI_SOUND_TRACKS_H_
#define SHIFT_GUI_SOUND_TRACKS_H_

#include <cstdint>
#include <mutex>
#include <vector>

#include "ksl/vec3.h"

namespace shift {
namespace core {
class Context;
namespace sensor {
class Sound;
}
} // namespace core

namespace gui {

/*!
@brief The sounds of a run, recorded from its sound sensors
(core::sensor::Sound) as it is computed, and mixed as heard from a listener

Each sensor's track keeps its samples (sound pressure at 1 m, as 16-bit
integers of kScale Pa) and its source's position at each output time. Mix
gives the stereo sound at a listener moving between two places: each source
heard at the retarded time, when the sound now arriving left it (so that a
moving source changes pitch), fainter as 1 / r with the distance, duller as
the air absorbs its high frequencies over the distance (a low pass at the
frequency the air takes 3 dB from: about 0.1 dB/m at 8 kHz, ISO 9613-1, as
\f$\alpha \approx 1.6 \cdot 10^{-9} f^2\f$ dB/m), and panned between the
listener's left and right.

Append runs on the worker thread at each output, Mix on the audio's; both
lock the tracks.
*/
class SoundTracks {
public:
  /*! \brief full scale of the 16-bit samples (Pa) */
  static constexpr double kScale = 250.0;
  /*! \brief the sound pressure (Pa) at the listener played at full scale,
   * before the soft limit: 2 Pa (100 dB) */
  static constexpr double kFullScale = 2.0;
  /*! \brief the sample rate of the sound played and of videos' sound
   * tracks (Hz) */
  static constexpr int kPlaybackRate = 48000;
  /*! \brief speed of sound (m/s), in air at 20 C */
  static constexpr double kSpeedOfSound = 343.0;

  /*! \brief one track for each active sound sensor of the context, empty */
  void Reset(core::Context* context);
  /*! \brief forget the samples, keeping the tracks */
  void Clear();
  /*! \brief the samples and positions of the sensors' last output, at time */
  void Append(double time);

  /*! \brief a track of no sensor, its samples given to Record; its index */
  size_t AddTrack(double sample_rate);
  /*! \brief samples of a track from the sample first, and its source's
   * position, at an output time */
  void Record(size_t track, double time, const std::vector<float>& samples,
              int64_t first, const ksl_vec3_t& position);

  bool empty() const {
    return tracks_.empty();
  }

  /*! \brief the listener, at a time of the run */
  struct Listener {
    ksl_vec3_t position = {{0.0, 0.0, 0.0}};
    ksl_vec3_t right = {{0.0, 1.0, 0.0}};
  };

  /*! \brief frames of stereo sound (left, right; full scale at
   * full_scale Pa) for the times of the run from time, rate frames a
   * second, the listener moving from from to to over them */
  void Mix(double time, size_t frames, double rate, const Listener& from,
           const Listener& to, double full_scale, float* stereo);

  /*! \brief forget the filters' states, as the sound starts again */
  void Restart();

private:
  struct Track {
    core::sensor::Sound* sensor = nullptr;
    double sample_rate = 32000.0;
    int64_t first = -1; //!< index of samples[0]
    std::vector<int16_t> samples;
    std::vector<double> times;
    std::vector<ksl_vec3_t> positions;
    size_t at = 0;              //!< the last interval of times Mix used
    double low[2] = {0.0, 0.0}; //!< the air's low pass, each side
  };
  static void RecordTrack(Track& track, double time,
                          const std::vector<float>& samples, int64_t first,
                          const ksl_vec3_t& position);
  /*! \brief the source's position at time, between the output times */
  static ksl_vec3_t PositionAt(Track& track, double time);
  /*! \brief the sample at time, between the samples; 0 outside them */
  static double SampleAt(const Track& track, double time);

  std::mutex mutex_;
  std::vector<Track> tracks_;
};

} // namespace gui
} // namespace shift

#endif
