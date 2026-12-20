#include "shift/gui/video_encoder.h"

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libavutil/channel_layout.h>
#include <libavutil/imgutils.h>
#include <libavutil/log.h>
#include <libavutil/opt.h>
#include <libswscale/swscale.h>
}

#include <algorithm>
#include <stdexcept>
#include <string>

namespace shift {
namespace gui {

/* FFmpeg's message for an error code */
static std::string ErrorString(int error) {
  char text[AV_ERROR_MAX_STRING_SIZE] = {};
  av_strerror(error, text, sizeof(text));
  return text;
}

static void Check(int error, const char* what) {
  if(error < 0) {
    throw std::runtime_error(std::string(what) + ": " + ErrorString(error));
  }
}

/* the encoder for a container: H.264 where it takes it, else its default,
else MPEG-4 part 2 */
static const AVCodec* ChooseEncoder(const AVOutputFormat* format) {
  const AVCodec* h264 = avcodec_find_encoder_by_name("libx264");
  if(h264 && avformat_query_codec(format, AV_CODEC_ID_H264,
                                  FF_COMPLIANCE_NORMAL) == 1) {
    return h264;
  }
  if(format->video_codec != AV_CODEC_ID_NONE) {
    if(const AVCodec* codec = avcodec_find_encoder(format->video_codec)) {
      return codec;
    }
  }
  return avcodec_find_encoder(AV_CODEC_ID_MPEG4);
}

/* the encoder's pixel format: 4:2:0 YUV if it takes it, else its first */
static AVPixelFormat ChoosePixelFormat(const AVCodecContext* context,
                                       const AVCodec* codec) {
  const void* configs = nullptr;
  int count = 0;
  if(avcodec_get_supported_config(context, codec, AV_CODEC_CONFIG_PIX_FORMAT,
                                  0, &configs, &count) < 0 ||
     !configs || count == 0) {
    return AV_PIX_FMT_YUV420P;
  }
  const auto* formats = static_cast<const AVPixelFormat*>(configs);
  for(int i = 0; i < count; i++) {
    if(formats[i] == AV_PIX_FMT_YUV420P) {
      return formats[i];
    }
  }
  return formats[0];
}

/* the audio encoder for a container: its default, the libopus encoder for
Opus (FFmpeg's own is experimental) */
static const AVCodec* ChooseAudioEncoder(const AVOutputFormat* format) {
  if(format->audio_codec == AV_CODEC_ID_NONE) {
    return nullptr;
  }
  if(format->audio_codec == AV_CODEC_ID_OPUS) {
    if(const AVCodec* opus = avcodec_find_encoder_by_name("libopus")) {
      return opus;
    }
    if(const AVCodec* vorbis = avcodec_find_encoder(AV_CODEC_ID_VORBIS)) {
      if(avformat_query_codec(format, AV_CODEC_ID_VORBIS,
                              FF_COMPLIANCE_NORMAL) == 1) {
        return vorbis;
      }
    }
  }
  return avcodec_find_encoder(format->audio_codec);
}

/* the encoder's sample format: 32-bit floats or 16-bit integers, planar or
interleaved, the first of those it takes */
static AVSampleFormat ChooseSampleFormat(const AVCodecContext* context,
                                         const AVCodec* codec) {
  const void* configs = nullptr;
  int count = 0;
  if(avcodec_get_supported_config(context, codec,
                                  AV_CODEC_CONFIG_SAMPLE_FORMAT, 0, &configs,
                                  &count) < 0 ||
     !configs || count == 0) {
    return AV_SAMPLE_FMT_FLTP;
  }
  const auto* formats = static_cast<const AVSampleFormat*>(configs);
  for(AVSampleFormat wanted : {AV_SAMPLE_FMT_FLTP, AV_SAMPLE_FMT_FLT,
                               AV_SAMPLE_FMT_S16, AV_SAMPLE_FMT_S16P}) {
    for(int i = 0; i < count; i++) {
      if(formats[i] == wanted) {
        return wanted;
      }
    }
  }
  return AV_SAMPLE_FMT_NONE;
}

shift::gui::VideoEncoder::~VideoEncoder() {
  Release();
}

void shift::gui::VideoEncoder::Open(const std::string& filename, int width,
                                    int height, int frame_rate,
                                    int audio_rate) {
  Release();
  if(width <= 0 || height <= 0 || width % 2 || height % 2) {
    throw std::runtime_error("the video size must be even and positive, not " +
                             std::to_string(width) + " x " +
                             std::to_string(height));
  }
  if(frame_rate <= 0) {
    throw std::runtime_error("the frame rate must be positive");
  }
  width_ = width;
  height_ = height;
  next_pts_ = 0;
  av_log_set_level(AV_LOG_WARNING); // not the encoders' statistics
  try {
    Check(avformat_alloc_output_context2(&format_, nullptr, nullptr,
                                         filename.c_str()),
          ("no video format for " + filename).c_str());
    const AVCodec* codec = ChooseEncoder(format_->oformat);
    if(!codec) {
      throw std::runtime_error("no video encoder for " + filename);
    }
    encoder_name_ = codec->name;

    codec_ = avcodec_alloc_context3(codec);
    if(!codec_) {
      throw std::runtime_error("out of memory");
    }
    codec_->width = width;
    codec_->height = height;
    codec_->time_base = AVRational{1, frame_rate};
    codec_->framerate = AVRational{frame_rate, 1};
    codec_->gop_size = frame_rate; // a key frame each second, for seeking
    codec_->pix_fmt = ChoosePixelFormat(codec_, codec);
    codec_->color_range = AVCOL_RANGE_MPEG;
    codec_->colorspace = AVCOL_SPC_BT709;
    codec_->color_primaries = AVCOL_PRI_BT709;
    codec_->color_trc = AVCOL_TRC_BT709;
    if(encoder_name_ == "libx264") {
      av_opt_set(codec_->priv_data, "preset", "medium", 0);
      av_opt_set(codec_->priv_data, "crf", "18", 0); // visually lossless
    } else if(encoder_name_ == "libvpx-vp9") {
      codec_->bit_rate = 0; // constant quality
      av_opt_set(codec_->priv_data, "crf", "30", 0);
    } else {
      /* about 0.2 bits per pixel, 12 Mbit/s at 1080p and 30 frames/s */
      codec_->bit_rate = static_cast<int64_t>(0.2 * width * height * frame_rate);
    }
    if(format_->oformat->flags & AVFMT_GLOBALHEADER) {
      codec_->flags |= AV_CODEC_FLAG_GLOBAL_HEADER;
    }
    Check(avcodec_open2(codec_, codec, nullptr),
          ("could not open the " + encoder_name_ + " encoder").c_str());

    stream_ = avformat_new_stream(format_, nullptr);
    if(!stream_) {
      throw std::runtime_error("out of memory");
    }
    stream_->time_base = codec_->time_base;
    stream_->avg_frame_rate = codec_->framerate;
    Check(avcodec_parameters_from_context(stream_->codecpar, codec_),
          "could not set the stream parameters");
    if(audio_rate > 0) {
      OpenAudio(audio_rate);
    }

    if(!(format_->oformat->flags & AVFMT_NOFILE)) {
      Check(avio_open(&format_->pb, filename.c_str(), AVIO_FLAG_WRITE),
            ("could not create " + filename).c_str());
    }
    Check(avformat_write_header(format_, nullptr),
          "could not write the video header");
    header_written_ = true;

    frame_ = av_frame_alloc();
    packet_ = av_packet_alloc();
    if(!frame_ || !packet_) {
      throw std::runtime_error("out of memory");
    }
    frame_->format = codec_->pix_fmt;
    frame_->width = width;
    frame_->height = height;
    Check(av_frame_get_buffer(frame_, 0), "could not allocate a frame");

    scale_ = sws_getContext(width, height, AV_PIX_FMT_RGBA, width, height,
                            codec_->pix_fmt, SWS_BICUBIC, nullptr, nullptr,
                            nullptr);
    if(!scale_) {
      throw std::runtime_error("could not convert RGBA to the encoder's "
                               "pixel format");
    }
    /* RGB to BT.709 YUV, limited range */
    const int* coefficients = sws_getCoefficients(SWS_CS_ITU709);
    sws_setColorspaceDetails(scale_, coefficients, 1, coefficients, 0, 0,
                             1 << 16, 1 << 16);
  } catch(...) {
    Release();
    throw;
  }
}

void shift::gui::VideoEncoder::OpenAudio(int rate) {
  const AVCodec* codec = ChooseAudioEncoder(format_->oformat);
  if(!codec) {
    throw std::runtime_error("the video format has no audio encoder");
  }
  audio_codec_ = avcodec_alloc_context3(codec);
  if(!audio_codec_) {
    throw std::runtime_error("out of memory");
  }
  audio_codec_->sample_fmt = ChooseSampleFormat(audio_codec_, codec);
  if(audio_codec_->sample_fmt == AV_SAMPLE_FMT_NONE) {
    throw std::runtime_error(std::string("the ") + codec->name +
                             " encoder takes no float or 16-bit samples");
  }
  audio_codec_->sample_rate = rate;
  av_channel_layout_default(&audio_codec_->ch_layout, 2);
  audio_codec_->bit_rate = 192000;
  audio_codec_->time_base = AVRational{1, rate};
  if(format_->oformat->flags & AVFMT_GLOBALHEADER) {
    audio_codec_->flags |= AV_CODEC_FLAG_GLOBAL_HEADER;
  }
  Check(avcodec_open2(audio_codec_, codec, nullptr),
        (std::string("could not open the ") + codec->name + " encoder")
          .c_str());
  audio_stream_ = avformat_new_stream(format_, nullptr);
  if(!audio_stream_) {
    throw std::runtime_error("out of memory");
  }
  audio_stream_->time_base = audio_codec_->time_base;
  Check(avcodec_parameters_from_context(audio_stream_->codecpar,
                                        audio_codec_),
        "could not set the audio stream parameters");
  audio_frame_ = av_frame_alloc();
  if(!audio_frame_) {
    throw std::runtime_error("out of memory");
  }
  audio_frame_->format = audio_codec_->sample_fmt;
  audio_frame_->sample_rate = rate;
  Check(av_channel_layout_copy(&audio_frame_->ch_layout,
                               &audio_codec_->ch_layout),
        "could not set the audio channels");
  /* an encoder of any frame size takes a fiftieth of a second at a time */
  audio_frame_->nb_samples =
    audio_codec_->frame_size > 0 ? audio_codec_->frame_size : rate / 50;
  Check(av_frame_get_buffer(audio_frame_, 0),
        "could not allocate an audio frame");
  audio_pts_ = 0;
  audio_held_.clear();
}

void shift::gui::VideoEncoder::WriteAudio(const float* stereo,
                                          size_t frames) {
  if(!audio_codec_) {
    throw std::runtime_error("the video has no sound track");
  }
  Task task;
  task.audio = true;
  task.stereo.assign(stereo, stereo + 2 * frames);
  Queue(std::move(task));
}

void shift::gui::VideoEncoder::WriteAudioNow(const float* stereo,
                                             size_t frames) {
  audio_held_.insert(audio_held_.end(), stereo, stereo + 2 * frames);
  EncodeAudio(false);
}

void shift::gui::VideoEncoder::EncodeAudio(bool flush) {
  const size_t n = static_cast<size_t>(audio_frame_->nb_samples);
  size_t at = 0;
  while(audio_held_.size() - at >= 2 * n ||
        (flush && audio_held_.size() > at)) {
    Check(av_frame_make_writable(audio_frame_),
          "could not write an audio frame");
    const size_t have = std::min(n, (audio_held_.size() - at) / 2);
    const AVSampleFormat format = audio_codec_->sample_fmt;
    for(size_t i = 0; i < n; i++) {
      for(int c = 0; c < 2; c++) {
        const float v =
          i < have ? std::clamp(audio_held_[at + 2 * i + c], -1.0f, 1.0f)
                   : 0.0f; // the last frame filled with silence
        const int16_t s16 = static_cast<int16_t>(v * 32767.0f);
        if(format == AV_SAMPLE_FMT_FLTP) {
          reinterpret_cast<float*>(audio_frame_->data[c])[i] = v;
        } else if(format == AV_SAMPLE_FMT_FLT) {
          reinterpret_cast<float*>(audio_frame_->data[0])[2 * i + c] = v;
        } else if(format == AV_SAMPLE_FMT_S16P) {
          reinterpret_cast<int16_t*>(audio_frame_->data[c])[i] = s16;
        } else {
          reinterpret_cast<int16_t*>(audio_frame_->data[0])[2 * i + c] = s16;
        }
      }
    }
    at += 2 * have;
    audio_frame_->pts = audio_pts_;
    audio_pts_ += static_cast<int64_t>(n);
    Encode(audio_codec_, audio_stream_, audio_frame_);
  }
  audio_held_.erase(audio_held_.begin(), audio_held_.begin() + at);
}

void shift::gui::VideoEncoder::Write(const uint8_t* rgba, int stride) {
  if(!codec_) {
    throw std::runtime_error("the video is not open");
  }
  Task task;
  const size_t row = 4 * size_t(width_);
  task.rgba.resize(row * size_t(height_));
  for(int y = 0; y < height_; y++) {
    std::copy(rgba + size_t(y) * size_t(stride),
              rgba + size_t(y) * size_t(stride) + row,
              task.rgba.data() + size_t(y) * row);
  }
  Queue(std::move(task));
}

void shift::gui::VideoEncoder::Queue(Task&& task) {
  std::unique_lock<std::mutex> lock(mutex_);
  if(!worker_.joinable()) {
    stop_ = false;
    worker_ = std::thread(&VideoEncoder::Work, this);
  }
  room_.wait(lock, [this] { return tasks_.size() < kQueued || error_; });
  if(error_) {
    std::exception_ptr error = error_;
    lock.unlock();
    Finish(false);
    Release();
    std::rethrow_exception(error);
  }
  tasks_.push_back(std::move(task));
  queued_.notify_one();
}

void shift::gui::VideoEncoder::Work() {
  while(true) {
    Task task;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      queued_.wait(lock, [this] { return stop_ || !tasks_.empty(); });
      if(tasks_.empty()) {
        return; // stopped, nothing left
      }
      task = std::move(tasks_.front());
      tasks_.pop_front();
    }
    try {
      if(task.audio) {
        WriteAudioNow(task.stereo.data(), task.stereo.size() / 2);
      } else {
        WriteNow(task.rgba.data(), 4 * width_);
      }
    } catch(...) {
      std::lock_guard<std::mutex> lock(mutex_);
      error_ = std::current_exception();
      tasks_.clear();
      room_.notify_all();
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    room_.notify_all();
  }
}

void shift::gui::VideoEncoder::Finish(bool rethrow) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stop_ = true;
    queued_.notify_all();
  }
  if(worker_.joinable()) {
    worker_.join();
  }
  std::exception_ptr error;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    error = error_;
    error_ = nullptr;
    tasks_.clear();
    stop_ = false;
  }
  if(rethrow && error) {
    std::rethrow_exception(error);
  }
}

void shift::gui::VideoEncoder::WriteNow(const uint8_t* rgba, int stride) {
  /* the encoder may still hold the previous frame's buffer */
  Check(av_frame_make_writable(frame_), "could not write a frame");
  const uint8_t* source[1] = {rgba};
  const int source_stride[1] = {stride};
  sws_scale(scale_, source, source_stride, 0, height_, frame_->data,
            frame_->linesize);
  frame_->pts = next_pts_++;
  Encode(frame_);
}

void shift::gui::VideoEncoder::Encode(AVCodecContext* codec,
                                      AVStream* stream, AVFrame* frame) {
  Check(avcodec_send_frame(codec, frame), "could not encode a frame");
  while(true) {
    const int result = avcodec_receive_packet(codec, packet_);
    if(result == AVERROR(EAGAIN) || result == AVERROR_EOF) {
      return;
    }
    Check(result, "could not encode a frame");
    av_packet_rescale_ts(packet_, codec->time_base, stream->time_base);
    packet_->stream_index = stream->index;
    Check(av_interleaved_write_frame(format_, packet_),
          "could not write the video");
  }
}

void shift::gui::VideoEncoder::Close() {
  if(!codec_) {
    return;
  }
  try {
    Finish(true); // the frames queued, encoded
    Encode(nullptr);
    if(audio_codec_) {
      EncodeAudio(true);
      Encode(audio_codec_, audio_stream_, nullptr);
    }
    Check(av_write_trailer(format_), "could not finish the video");
  } catch(...) {
    Release();
    throw;
  }
  header_written_ = false;
  Release();
}

void shift::gui::VideoEncoder::Release() {
  Finish(false);
  sws_freeContext(scale_);
  scale_ = nullptr;
  av_packet_free(&packet_);
  av_frame_free(&frame_);
  avcodec_free_context(&codec_);
  av_frame_free(&audio_frame_);
  avcodec_free_context(&audio_codec_);
  audio_stream_ = nullptr;
  audio_held_.clear();
  if(format_) {
    if(header_written_) {
      av_write_trailer(format_); // a file cut short is still playable
      header_written_ = false;
    }
    if(!(format_->oformat->flags & AVFMT_NOFILE)) {
      avio_closep(&format_->pb);
    }
    avformat_free_context(format_);
    format_ = nullptr;
  }
  stream_ = nullptr;
}

} // namespace gui
} // namespace shift
