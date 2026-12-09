#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "shift/gui/sound_tracks.h"

/* a tone of a source still 10 m to the listener's right: heard 10 / c late,
at a tenth of its pressure, louder on the right */
TEST(SoundTracks, DistanceDelaysAndAttenuates) {
  const double rate = 32000.0;
  shift::gui::SoundTracks tracks;
  const size_t track = tracks.AddTrack(rate);
  const ksl_vec3_t at = ksl_vec3(0.0, 10.0, 0.0);
  /* silence to 0.5 s, then a 500 Hz tone of 20 Pa at 1 m to 1 s */
  std::vector<float> samples(static_cast<size_t>(rate));
  for(size_t i = samples.size() / 2; i < samples.size(); i++) {
    samples[i] = static_cast<float>(20.0 * std::sin(2.0 * M_PI * 500.0 * i / rate));
  }
  tracks.Record(track, 0.0, {}, 0, at);
  tracks.Record(track, 1.0, samples, 0, at);

  shift::gui::SoundTracks::Listener listener;
  listener.right = ksl_vec3(0.0, 1.0, 0.0);
  const size_t frames = static_cast<size_t>(rate);
  std::vector<float> stereo(2 * frames);
  /* full scale 100 Pa: the 2 Pa heard stays far from the soft limit */
  tracks.Mix(0.0, frames, rate, listener, listener, 100.0, stereo.data());

  /* the tone starts 10 / 343 s after 0.5 s */
  const double delay = 10.0 / shift::gui::SoundTracks::kSpeedOfSound;
  size_t onset = 0;
  while(onset < frames && std::fabs(stereo[2 * onset + 1]) < 1e-4) {
    onset++;
  }
  EXPECT_NEAR(onset / rate, 0.5 + delay, 2e-3);
  double left = 0.0, right = 0.0;
  const size_t from = static_cast<size_t>((0.6 + delay) * rate);
  for(size_t i = from; i < frames - 100; i++) {
    left += stereo[2 * i] * stereo[2 * i];
    right += stereo[2 * i + 1] * stereo[2 * i + 1];
  }
  const double n = static_cast<double>(frames - 100 - from);
  /* 20 Pa / 10 m, rms of a sine, all on the right */
  EXPECT_NEAR(100.0 * std::sqrt(right / n), 2.0 / std::sqrt(2.0), 0.1);
  EXPECT_LT(left, 1e-3 * right);
}
