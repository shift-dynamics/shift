#ifndef SHIFT_GUI_AUDIO_PLAYER_H_
#define SHIFT_GUI_AUDIO_PLAYER_H_

#include <QAudioFormat>
#include <QElapsedTimer>
#include <QIODevice>
#include <memory>
#include <vector>

#include "shift/gui/sound_tracks.h"

class QAudioSink;

namespace shift {
namespace gui {

/*!
@brief Plays the sounds of a run (SoundTracks) as heard from the viewer's
camera, in step with the playback

The default audio output pulls the sound from the player (a QIODevice in
pull mode) on the viewer's thread. The player keeps its own clock of the
run's time: the samples it gives now are heard once those already queued
have played, so the time they are for is the playback's time now plus the
queue's length. When its clock strays from that by more than kSlack (the
playback was sought, or stalled) it takes it up; it plays only while the
playback runs at real time (speed 1), and is silent otherwise.
*/
class AudioPlayer : public QIODevice {
public:
  /*! \brief the most the clock may stray from the playback's (s) */
  static constexpr double kSlack = 0.12;

  explicit AudioPlayer(SoundTracks* tracks);
  ~AudioPlayer() override;

  /*! \brief start the default output, if there is one; false otherwise */
  bool Start();

  /*! \brief the playback at this moment: its time, whether it runs and at
   * what speed, and the listener (the camera) */
  void Update(double time, bool playing, double speed,
              const SoundTracks::Listener& listener);

  void set_enabled(bool enabled) {
    enabled_ = enabled;
  }
  bool is_enabled() const {
    return enabled_;
  }
  /*! \brief sound pressure (Pa) at the listener heard at full scale */
  void set_full_scale(double pascals) {
    full_scale_ = pascals;
  }

  bool isSequential() const override {
    return true;
  }
  qint64 bytesAvailable() const override;

protected:
  qint64 readData(char* data, qint64 max_size) override;
  qint64 writeData(const char*, qint64) override {
    return 0;
  }

private:
  SoundTracks* tracks_;
  std::unique_ptr<QAudioSink> sink_;
  QAudioFormat format_;
  bool enabled_ = true;
  double full_scale_ = SoundTracks::kFullScale;

  /* the playback at the last Update, and the wall clock since */
  double playback_time_ = 0.0;
  bool playing_ = false;
  double speed_ = 1.0;
  QElapsedTimer since_update_;
  SoundTracks::Listener listener_;

  bool synced_ = false;
  double clock_ = 0.0;
  std::vector<float> mix_;
};

} // namespace gui
} // namespace shift

#endif
