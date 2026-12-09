#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <vector>

#include <unistd.h>

#include <gtest/gtest.h>

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libswscale/swscale.h>
}

#include "shift/gui/video_encoder.h"

/* the frames of a video decoded to RGBA, top row first */
static std::vector<std::vector<uint8_t>> DecodeVideo(const std::string& filename,
                                                     int& width, int& height) {
  std::vector<std::vector<uint8_t>> frames;
  AVFormatContext* format = nullptr;
  if(avformat_open_input(&format, filename.c_str(), nullptr, nullptr) < 0) {
    throw std::runtime_error("could not open " + filename);
  }
  avformat_find_stream_info(format, nullptr);
  const int index =
    av_find_best_stream(format, AVMEDIA_TYPE_VIDEO, -1, -1, nullptr, 0);
  if(index < 0) {
    avformat_close_input(&format);
    throw std::runtime_error("no video stream");
  }
  const AVCodecParameters* parameters = format->streams[index]->codecpar;
  const AVCodec* codec = avcodec_find_decoder(parameters->codec_id);
  AVCodecContext* context = avcodec_alloc_context3(codec);
  avcodec_parameters_to_context(context, parameters);
  avcodec_open2(context, codec, nullptr);
  width = context->width;
  height = context->height;
  AVPacket* packet = av_packet_alloc();
  AVFrame* frame = av_frame_alloc();
  SwsContext* scale = nullptr;
  auto receive = [&]() {
    while(avcodec_receive_frame(context, frame) == 0) {
      scale = sws_getCachedContext(scale, frame->width, frame->height,
                                   static_cast<AVPixelFormat>(frame->format),
                                   frame->width, frame->height, AV_PIX_FMT_RGBA,
                                   SWS_BICUBIC, nullptr, nullptr, nullptr);
      const int* coefficients = sws_getCoefficients(SWS_CS_ITU709);
      sws_setColorspaceDetails(scale, coefficients, 0, coefficients, 1, 0,
                               1 << 16, 1 << 16);
      std::vector<uint8_t> rgba(size_t(frame->width) * frame->height * 4);
      uint8_t* destination[1] = {rgba.data()};
      const int stride[1] = {frame->width * 4};
      sws_scale(scale, frame->data, frame->linesize, 0, frame->height,
                destination, stride);
      frames.push_back(std::move(rgba));
    }
  };
  while(av_read_frame(format, packet) >= 0) {
    if(packet->stream_index == index) {
      avcodec_send_packet(context, packet);
      receive();
    }
    av_packet_unref(packet);
  }
  avcodec_send_packet(context, nullptr);
  receive();
  sws_freeContext(scale);
  av_frame_free(&frame);
  av_packet_free(&packet);
  avcodec_free_context(&context);
  avformat_close_input(&format);
  return frames;
}

/* frames of one colour each: red, green, blue, ... */
static void SolidFrame(int i, int width, int height, std::vector<uint8_t>& rgba) {
  static const uint8_t colours[3][3] = {{200, 30, 30}, {30, 200, 30}, {30, 30, 200}};
  rgba.resize(size_t(width) * height * 4);
  for(size_t p = 0; p < rgba.size(); p += 4) {
    rgba[p + 0] = colours[i % 3][0];
    rgba[p + 1] = colours[i % 3][1];
    rgba[p + 2] = colours[i % 3][2];
    rgba[p + 3] = 255;
  }
}

static void WriteAndCheck(const std::string& extension) {
  const std::filesystem::path path =
    std::filesystem::temp_directory_path() /
    ("shift_test_video_" + std::to_string(::getpid()) + extension);
  const int width = 64, height = 48, count = 12;
  shift::gui::VideoEncoder encoder;
  encoder.Open(path.string(), width, height, 24);
  std::vector<uint8_t> rgba;
  for(int i = 0; i < count; i++) {
    SolidFrame(i, width, height, rgba);
    encoder.Write(rgba.data(), 4 * width);
  }
  encoder.Close();

  int decoded_width = 0, decoded_height = 0;
  const auto frames = DecodeVideo(path.string(), decoded_width, decoded_height);
  std::filesystem::remove(path);
  EXPECT_EQ(decoded_width, width);
  EXPECT_EQ(decoded_height, height);
  ASSERT_EQ(frames.size(), size_t(count)) << encoder.get_encoder_name();
  for(int i = 0; i < count; i++) {
    SolidFrame(i, width, height, rgba);
    const size_t centre = (size_t(height / 2) * width + width / 2) * 4;
    for(int c = 0; c < 3; c++) {
      EXPECT_NEAR(frames[i][centre + c], rgba[centre + c], 12)
        << "frame " << i << " channel " << c << " " << encoder.get_encoder_name();
    }
  }
}

/* the left and right samples of a video's sound track, decoded */
static std::vector<float> DecodeAudio(const std::string& filename, int& rate) {
  std::vector<float> stereo;
  AVFormatContext* format = nullptr;
  if(avformat_open_input(&format, filename.c_str(), nullptr, nullptr) < 0) {
    throw std::runtime_error("could not open " + filename);
  }
  avformat_find_stream_info(format, nullptr);
  const int index =
    av_find_best_stream(format, AVMEDIA_TYPE_AUDIO, -1, -1, nullptr, 0);
  if(index < 0) {
    avformat_close_input(&format);
    throw std::runtime_error("no audio stream");
  }
  const AVCodecParameters* parameters = format->streams[index]->codecpar;
  const AVCodec* codec = avcodec_find_decoder(parameters->codec_id);
  AVCodecContext* context = avcodec_alloc_context3(codec);
  avcodec_parameters_to_context(context, parameters);
  avcodec_open2(context, codec, nullptr);
  rate = context->sample_rate;
  AVPacket* packet = av_packet_alloc();
  AVFrame* frame = av_frame_alloc();
  auto receive = [&]() {
    while(avcodec_receive_frame(context, frame) == 0) {
      const auto f = static_cast<AVSampleFormat>(frame->format);
      for(int i = 0; i < frame->nb_samples; i++) {
        for(int c = 0; c < 2; c++) {
          float v = 0.0f;
          if(f == AV_SAMPLE_FMT_FLTP) {
            v = reinterpret_cast<const float*>(frame->data[c])[i];
          } else if(f == AV_SAMPLE_FMT_FLT) {
            v = reinterpret_cast<const float*>(frame->data[0])[2 * i + c];
          } else if(f == AV_SAMPLE_FMT_S16P) {
            v = reinterpret_cast<const int16_t*>(frame->data[c])[i] / 32768.0f;
          } else if(f == AV_SAMPLE_FMT_S16) {
            v = reinterpret_cast<const int16_t*>(frame->data[0])[2 * i + c] /
                32768.0f;
          }
          stereo.push_back(v);
        }
      }
    }
  };
  while(av_read_frame(format, packet) >= 0) {
    if(packet->stream_index == index) {
      avcodec_send_packet(context, packet);
      receive();
    }
    av_packet_unref(packet);
  }
  avcodec_send_packet(context, nullptr);
  receive();
  av_frame_free(&frame);
  av_packet_free(&packet);
  avcodec_free_context(&context);
  avformat_close_input(&format);
  return stereo;
}

/* a second of video with a tone on the left and silence on the right: the
sound track is as long, and the tone where it was put */
static void WriteSoundAndCheck(const std::string& extension) {
  const std::filesystem::path path =
    std::filesystem::temp_directory_path() /
    ("shift_test_sound_" + std::to_string(::getpid()) + extension);
  const int width = 64, height = 48, count = 24, rate = 48000;
  shift::gui::VideoEncoder encoder;
  encoder.Open(path.string(), width, height, 24, rate);
  ASSERT_TRUE(encoder.has_audio());
  std::vector<uint8_t> rgba;
  std::vector<float> stereo(2 * (rate / count));
  for(int i = 0; i < count; i++) {
    SolidFrame(i, width, height, rgba);
    encoder.Write(rgba.data(), 4 * width);
    for(size_t k = 0; k < stereo.size() / 2; k++) {
      const double t = (i * (rate / count) + k) / double(rate);
      stereo[2 * k] = static_cast<float>(0.5 * std::sin(2.0 * M_PI * 440.0 * t));
      stereo[2 * k + 1] = 0.0f;
    }
    encoder.WriteAudio(stereo.data(), stereo.size() / 2);
  }
  encoder.Close();
  int decoded_rate = 0;
  const auto sound = DecodeAudio(path.string(), decoded_rate);
  std::filesystem::remove(path);
  EXPECT_EQ(decoded_rate, rate);
  /* a second, with the encoder's priming and its last frame's padding */
  const double seconds = sound.size() / 2.0 / rate;
  EXPECT_GT(seconds, 0.99);
  EXPECT_LT(seconds, 1.1);
  double left = 0.0, right = 0.0;
  const size_t from = rate / 4, to = 3 * rate / 4;
  for(size_t k = from; k < to; k++) {
    left += sound[2 * k] * sound[2 * k];
    right += sound[2 * k + 1] * sound[2 * k + 1];
  }
  EXPECT_NEAR(std::sqrt(left / (to - from)), 0.5 / std::sqrt(2.0), 0.03);
  EXPECT_LT(std::sqrt(right / (to - from)), 0.01);
}

TEST(VideoEncoder, Mp4WithSound) {
  WriteSoundAndCheck(".mp4");
}

TEST(VideoEncoder, WebmWithSound) {
  WriteSoundAndCheck(".webm");
}

TEST(VideoEncoder, Mp4) {
  WriteAndCheck(".mp4");
}

TEST(VideoEncoder, Matroska) {
  WriteAndCheck(".mkv");
}

TEST(VideoEncoder, OddSizeThrows) {
  shift::gui::VideoEncoder encoder;
  const std::filesystem::path path =
    std::filesystem::temp_directory_path() / "shift_test_video_odd.mp4";
  EXPECT_THROW(encoder.Open(path.string(), 63, 48, 30), std::runtime_error);
  EXPECT_FALSE(std::filesystem::exists(path));
}
