#ifndef SHIFT_GUI_VIDEO_ENCODER_H_
#define SHIFT_GUI_VIDEO_ENCODER_H_

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <exception>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

struct AVCodecContext;
struct AVFormatContext;
struct AVFrame;
struct AVPacket;
struct AVStream;
struct SwsContext;

namespace shift {
namespace gui {

/*!
@brief Writes RGBA images to a video file with the FFmpeg libraries
(libavformat, libavcodec, libswscale), in process

The container follows the file name's extension (.mp4, .mkv, .mov, .webm,
.avi, ...). The encoder is H.264 (libx264) where the container takes it,
otherwise the container's default video encoder, or MPEG-4 part 2, which
FFmpeg always has. Frames are converted to the encoder's pixel format,
4:2:0 YUV where it has it, which needs an even width and height.

    VideoEncoder encoder;
    encoder.Open("run.mp4", 1920, 1080, 30);
    for(...) encoder.Write(rgba, 4 * 1920);
    encoder.Close();

With an audio_rate, the file also has a stereo sound track, in the
container's audio format (AAC in MP4 and MOV, Opus or Vorbis in WebM and
Matroska), given to WriteAudio as interleaved left and right samples from -1
to 1, as many a second of video as audio_rate.

Write and WriteAudio copy what they are given and return: a thread of the
encoder's own converts and encodes it, in the order given, while the caller
renders the next frame. At most kQueued frames wait; Write waits for room.
Errors throw std::runtime_error, with FFmpeg's message, from the call after
the one whose frame failed, or from Close.
*/
class VideoEncoder {
public:
  /*! \brief the most frames waiting for the encoder's thread */
  static constexpr size_t kQueued = 3;

  VideoEncoder() = default;
  ~VideoEncoder();
  VideoEncoder(const VideoEncoder&) = delete;
  VideoEncoder& operator=(const VideoEncoder&) = delete;

  /*! \brief create the file and set up the encoder, frame_rate frames per
   * second */
  void Open(const std::string& filename, int width, int height,
            int frame_rate, int audio_rate = 0);

  /*! \brief the next frames of the sound track, interleaved stereo; for a
   * file opened with an audio_rate */
  void WriteAudio(const float* stereo, size_t frames);

  bool has_audio() const {
    return audio_codec_ != nullptr;
  }

  /*! \brief encode the next frame, width x height RGBA pixels (8 bits per
   * channel), top row first, stride bytes between rows */
  void Write(const uint8_t* rgba, int stride);

  /*! \brief encode the frames still buffered and finish the file */
  void Close();

  /*! \brief name of the encoder in use, e.g. libx264 */
  const std::string& get_encoder_name() const {
    return encoder_name_;
  }

private:
  /*! \brief a frame, or samples of the sound track, waiting to be encoded */
  struct Task {
    std::vector<uint8_t> rgba; //!< width_ x height_, packed rows
    std::vector<float> stereo; //!< or interleaved samples
    bool audio = false;
  };
  /*! \brief queue a task, waiting for room; rethrows the thread's error */
  void Queue(Task&& task);
  /*! \brief the encoder's thread: the tasks, until stopped */
  void Work();
  /*! \brief wait for the tasks queued and stop the thread; rethrows its
   * error if rethrow */
  void Finish(bool rethrow);
  /*! \brief encode a frame, or samples, on the encoder's thread */
  void WriteNow(const uint8_t* rgba, int stride);
  void WriteAudioNow(const float* stereo, size_t frames);

  /*! \brief send a frame to an encoder, nullptr to flush it, and write the
   * packets it returns to its stream */
  void Encode(AVCodecContext* codec, AVStream* stream, AVFrame* frame);
  void Encode(AVFrame* frame) {
    Encode(codec_, stream_, frame);
  }
  /*! \brief set up the sound track's encoder and stream */
  void OpenAudio(int rate);
  /*! \brief encode the whole frames of the samples held */
  void EncodeAudio(bool flush);
  void Release();

  AVFormatContext* format_ = nullptr;
  AVCodecContext* codec_ = nullptr;
  AVStream* stream_ = nullptr;
  AVFrame* frame_ = nullptr;
  AVPacket* packet_ = nullptr;
  SwsContext* scale_ = nullptr;
  int width_ = 0;
  int height_ = 0;
  int64_t next_pts_ = 0;
  bool header_written_ = false;
  std::string encoder_name_;

  AVCodecContext* audio_codec_ = nullptr;
  AVStream* audio_stream_ = nullptr;
  AVFrame* audio_frame_ = nullptr;
  int64_t audio_pts_ = 0;
  std::vector<float> audio_held_; //!< interleaved, not yet a whole frame

  std::thread worker_;
  std::mutex mutex_;
  std::condition_variable queued_; //!< a task queued, or stop
  std::condition_variable room_;   //!< a task taken, or the thread stopped
  std::deque<Task> tasks_;
  bool stop_ = false;
  std::exception_ptr error_;
};

} // namespace gui
} // namespace shift

#endif
