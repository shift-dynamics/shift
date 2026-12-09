#include "shift/gui/audio_player.h"

#include <QAudioDevice>
#include <QAudioSink>
#include <QMediaDevices>
#include <algorithm>
#include <cmath>
#include <cstring>

shift::gui::AudioPlayer::AudioPlayer(SoundTracks* tracks)
  : tracks_(tracks) {}

shift::gui::AudioPlayer::~AudioPlayer() {
  if(sink_) {
    sink_->stop();
  }
}

bool shift::gui::AudioPlayer::Start() {
  const QAudioDevice device = QMediaDevices::defaultAudioOutput();
  if(device.isNull()) {
    return false;
  }
  QAudioFormat format;
  format.setSampleRate(SoundTracks::kPlaybackRate);
  format.setChannelCount(2);
  format.setChannelConfig(QAudioFormat::ChannelConfigStereo);
  format.setSampleFormat(QAudioFormat::Float);
  if(!device.isFormatSupported(format)) {
    format.setSampleFormat(QAudioFormat::Int16);
    if(!device.isFormatSupported(format)) {
      return false;
    }
  }
  format_ = format;
  sink_ = std::make_unique<QAudioSink>(device, format_);
  /* a tenth of a second queued: enough for the frames the viewer draws
  between two pulls, little enough to follow the playback */
  sink_->setBufferSize(format_.bytesForDuration(100000));
  open(QIODevice::ReadOnly);
  since_update_.start();
  sink_->start(this);
  return true;
}

void shift::gui::AudioPlayer::Update(double time, bool playing, double speed,
                                     const SoundTracks::Listener& listener) {
  playback_time_ = time;
  playing_ = playing;
  speed_ = speed;
  listener_ = listener;
  since_update_.restart();
}

qint64 shift::gui::AudioPlayer::bytesAvailable() const {
  return format_.bytesForDuration(20000) + QIODevice::bytesAvailable();
}

qint64 shift::gui::AudioPlayer::readData(char* data, qint64 max_size) {
  const int frame_bytes = format_.bytesPerFrame();
  if(frame_bytes <= 0 || max_size < frame_bytes) {
    return 0;
  }
  const size_t frames = static_cast<size_t>(max_size / frame_bytes);
  const double rate = format_.sampleRate();
  mix_.assign(2 * frames, 0.0f);
  const bool live = enabled_ && playing_ && std::fabs(speed_ - 1.0) < 1e-3 &&
                    !tracks_->empty();
  if(live) {
    /* the run's time these frames are heard at: the playback's now, after
    the frames queued before them */
    const double queued =
      sink_ ? static_cast<double>(sink_->bufferSize() - sink_->bytesFree()) /
                (frame_bytes * rate)
            : 0.0;
    const double target =
      playback_time_ + 1e-3 * since_update_.elapsed() * speed_ + queued;
    if(!synced_ || std::fabs(clock_ - target) > kSlack) {
      clock_ = target;
      tracks_->Restart();
      synced_ = true;
    }
    tracks_->Mix(clock_, frames, rate, listener_, listener_, full_scale_,
                 mix_.data());
    clock_ += frames / rate;
  } else {
    synced_ = false;
  }
  if(format_.sampleFormat() == QAudioFormat::Float) {
    std::memcpy(data, mix_.data(), frames * 2 * sizeof(float));
  } else {
    int16_t* out = reinterpret_cast<int16_t*>(data);
    for(size_t i = 0; i < 2 * frames; i++) {
      out[i] = static_cast<int16_t>(
        std::lround(32767.0 * std::clamp(mix_[i], -1.0f, 1.0f)));
    }
  }
  return static_cast<qint64>(frames) * frame_bytes;
}
