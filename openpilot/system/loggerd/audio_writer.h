#pragma once

#include <deque>
#include <string>

extern "C" {
#include <libavformat/avformat.h>
#include <libavcodec/avcodec.h>
}

// Writes mono s16le microphone samples to an AAC-in-MPEG-TS file on its own,
// with timestamps on the same clock as the video files so they can be muxed together later
class AudioWriter {
public:
  AudioWriter(const char *path, const char *filename, int sample_rate);
  void write(uint8_t *data, int len, long long timestamp);
  ~AudioWriter();

private:
  void encode_and_write_frame(AVFrame *frame);

  std::string audio_path, lock_path;

  AVFormatContext *ofmt_ctx = nullptr;
  AVStream *stream = nullptr;
  AVCodecContext *codec_ctx = nullptr;
  AVFrame *frame = nullptr;
  int64_t pts = -1;
  std::deque<float> buffer;
};
