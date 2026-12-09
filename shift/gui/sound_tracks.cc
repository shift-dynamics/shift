#include "shift/gui/sound_tracks.h"

#include <algorithm>
#include <cmath>

#include "shift/core/context.h"
#include "shift/core/sensor/sound.h"

void shift::gui::SoundTracks::Reset(shift::core::Context* context) {
  std::lock_guard<std::mutex> lock(mutex_);
  tracks_.clear();
  if(!context) {
    return;
  }
  for(auto* sensor : context->get_active_sensors()) {
    if(auto* sound = dynamic_cast<shift::core::sensor::Sound*>(sensor)) {
      Track track;
      track.sensor = sound;
      track.sample_rate = sound->get_sample_rate();
      tracks_.push_back(std::move(track));
    }
  }
}

void shift::gui::SoundTracks::Clear() {
  std::lock_guard<std::mutex> lock(mutex_);
  for(auto& track : tracks_) {
    track.first = -1;
    track.samples.clear();
    track.times.clear();
    track.positions.clear();
    track.at = 0;
  }
}

size_t shift::gui::SoundTracks::AddTrack(double sample_rate) {
  std::lock_guard<std::mutex> lock(mutex_);
  Track track;
  track.sample_rate = sample_rate;
  tracks_.push_back(std::move(track));
  return tracks_.size() - 1;
}

void shift::gui::SoundTracks::Record(size_t track, double time,
                                     const std::vector<float>& samples,
                                     int64_t first,
                                     const ksl_vec3_t& position) {
  std::lock_guard<std::mutex> lock(mutex_);
  RecordTrack(tracks_.at(track), time, samples, first, position);
}

void shift::gui::SoundTracks::Append(double time) {
  std::lock_guard<std::mutex> lock(mutex_);
  for(auto& track : tracks_) {
    if(track.sensor) {
      RecordTrack(track, time, track.sensor->get_samples(),
                  track.sensor->get_first_sample(),
                  track.sensor->get_position());
    }
  }
}

void shift::gui::SoundTracks::RecordTrack(Track& track, double time,
                                          const std::vector<float>& samples,
                                          int64_t first,
                                          const ksl_vec3_t& position) {
  /* a run from an earlier time starts the track again */
  if(!track.times.empty() && !(time > track.times.back())) {
    track.first = -1;
    track.samples.clear();
    track.times.clear();
    track.positions.clear();
    track.at = 0;
  }
  if(track.first < 0) {
    track.first = first;
  }
  /* the samples join those before, any gap silent */
  const int64_t end = track.first + static_cast<int64_t>(track.samples.size());
  if(first > end) {
    track.samples.resize(track.samples.size() + (first - end), 0);
  }
  const int64_t skip = std::max<int64_t>(end - first, 0);
  for(size_t i = static_cast<size_t>(
        std::min<int64_t>(skip, static_cast<int64_t>(samples.size())));
      i < samples.size(); i++) {
    const double s = std::clamp(samples[i] / kScale, -1.0, 1.0);
    track.samples.push_back(static_cast<int16_t>(std::lround(32767.0 * s)));
  }
  track.times.push_back(time);
  track.positions.push_back(position);
}

void shift::gui::SoundTracks::Restart() {
  std::lock_guard<std::mutex> lock(mutex_);
  for(auto& track : tracks_) {
    track.low[0] = track.low[1] = 0.0;
    track.at = 0;
  }
}

ksl_vec3_t shift::gui::SoundTracks::PositionAt(Track& track, double time) {
  const auto& t = track.times;
  const auto& p = track.positions;
  if(t.size() < 2 || time <= t.front()) {
    return p.empty() ? ksl_vec3(0.0, 0.0, 0.0) : p.front();
  }
  if(time >= t.back()) {
    return p.back();
  }
  /* the interval of time, near the last one used */
  size_t k = std::min(track.at, t.size() - 2);
  if(!(t[k] <= time && time < t[k + 1])) {
    k = static_cast<size_t>(std::upper_bound(t.begin(), t.end(), time) -
                            t.begin()) -
        1;
  }
  track.at = k;
  const double u = (time - t[k]) / (t[k + 1] - t[k]);
  return ksl_vec3(p[k].x + u * (p[k + 1].x - p[k].x),
                  p[k].y + u * (p[k + 1].y - p[k].y),
                  p[k].z + u * (p[k + 1].z - p[k].z));
}

double shift::gui::SoundTracks::SampleAt(const Track& track, double time) {
  const double x = time * track.sample_rate - static_cast<double>(track.first);
  if(!(x >= 0.0) || x + 1.0 >= static_cast<double>(track.samples.size())) {
    return 0.0;
  }
  const size_t i = static_cast<size_t>(x);
  const double f = x - i;
  return kScale / 32767.0 *
         (track.samples[i] + f * (track.samples[i + 1] - track.samples[i]));
}

void shift::gui::SoundTracks::Mix(double time, size_t frames, double rate,
                                  const Listener& from, const Listener& to,
                                  double full_scale, float* stereo) {
  std::fill(stereo, stereo + 2 * frames, 0.0f);
  std::lock_guard<std::mutex> lock(mutex_);
  for(auto& track : tracks_) {
    if(track.samples.empty() || track.times.size() < 2) {
      continue;
    }
    for(size_t i = 0; i < frames; i++) {
      const double u = frames > 1 ? static_cast<double>(i) / (frames - 1) : 0.0;
      const double tau = time + i / rate;
      ksl_vec3_t listener, right;
      for(int k = 0; k < 3; k++) {
        listener.at[k] =
          from.position.at[k] + u * (to.position.at[k] - from.position.at[k]);
        right.at[k] = from.right.at[k] + u * (to.right.at[k] - from.right.at[k]);
      }
      /* the retarded time: the sound arriving at tau left the source r / c
      before, r its distance then */
      double emitted = tau;
      ksl_vec3_t source = PositionAt(track, emitted);
      double r = 0.0;
      for(int pass = 0; pass < 3; pass++) {
        r = std::hypot(source.x - listener.x, source.y - listener.y,
                       source.z - listener.z);
        emitted = tau - r / kSpeedOfSound;
        source = PositionAt(track, emitted);
      }
      const double p = SampleAt(track, emitted) / std::max(r, 1.0);
      /* the air's low pass at the distance, one pole */
      const double cutoff =
        std::min(0.45 * rate, std::sqrt(1.9e9 / std::max(r, 1.0)));
      const double a = 1.0 - std::exp(-2.0 * M_PI * cutoff / rate);
      /* panned by the side of the listener the sound comes from */
      const double length = std::max(
        std::sqrt(right.x * right.x + right.y * right.y + right.z * right.z),
        1e-9);
      const double side =
        r > 1e-6
          ? std::clamp(((source.x - listener.x) * right.x +
                        (source.y - listener.y) * right.y +
                        (source.z - listener.z) * right.z) /
                         (r * length),
                       -1.0, 1.0)
          : 0.0;
      const double angle = 0.25 * M_PI * (side + 1.0);
      const double gains[2] = {std::cos(angle), std::sin(angle)};
      for(int c = 0; c < 2; c++) {
        track.low[c] += a * (gains[c] * p - track.low[c]);
        stereo[2 * i + c] += static_cast<float>(track.low[c] / full_scale);
      }
    }
  }
  /* a soft limit near full scale */
  for(size_t i = 0; i < 2 * frames; i++) {
    stereo[i] = static_cast<float>(std::tanh(stereo[i]));
  }
}
