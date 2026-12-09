#include <algorithm>
#include <cassert>
#include <iterator>

#include "system/loggerd/audio_writer.h"
#include "common/swaglog.h"
#include "common/util.h"

AudioWriter::AudioWriter(const char *path, const char *filename, int sample_rate) {
  audio_path = util::string_format("%s/%s", path, filename);
  lock_path = util::string_format("%s/%s.lock", path, filename);

  int lock_fd = HANDLE_EINTR(open(lock_path.c_str(), O_RDWR | O_CREAT, 0664));
  assert(lock_fd >= 0);
  close(lock_fd);

  LOGD("audio_open %s", audio_path.c_str());
  avformat_alloc_output_context2(&ofmt_ctx, NULL, "mpegts", audio_path.c_str());
  assert(ofmt_ctx);

  // same settings as the audio track VideoWriter muxes into qcamera.ts
  const AVCodec *avcodec = avcodec_find_encoder(AV_CODEC_ID_AAC);
  assert(avcodec);
  codec_ctx = avcodec_alloc_context3(avcodec);
  assert(codec_ctx);
  codec_ctx->sample_fmt = AV_SAMPLE_FMT_FLTP;
  codec_ctx->sample_rate = sample_rate;
  #if LIBAVUTIL_VERSION_INT >= AV_VERSION_INT(57, 28, 100)  // FFmpeg 5.1+
  av_channel_layout_default(&codec_ctx->ch_layout, 1);
  #else
  codec_ctx->channel_layout = AV_CH_LAYOUT_MONO;
  #endif
  codec_ctx->bit_rate = 32000;
  codec_ctx->flags |= AV_CODEC_FLAG_GLOBAL_HEADER;
  codec_ctx->time_base = (AVRational){1, sample_rate};
  int err = avcodec_open2(codec_ctx, avcodec, NULL);
  assert(err >= 0);
  av_log_set_level(AV_LOG_WARNING);  // hide "QAvg" info msgs at the end of every segment

  stream = avformat_new_stream(ofmt_ctx, NULL);
  assert(stream);
  err = avcodec_parameters_from_context(stream->codecpar, codec_ctx);
  assert(err >= 0);

  err = avio_open(&ofmt_ctx->pb, audio_path.c_str(), AVIO_FLAG_WRITE);
  assert(err >= 0);
  err = avformat_write_header(ofmt_ctx, NULL);
  assert(err >= 0);

  frame = av_frame_alloc();
  assert(frame);
  frame->format = codec_ctx->sample_fmt;
  #if LIBAVUTIL_VERSION_INT >= AV_VERSION_INT(57, 28, 100)  // FFmpeg 5.1+
  av_channel_layout_copy(&frame->ch_layout, &codec_ctx->ch_layout);
  #else
  frame->channel_layout = codec_ctx->channel_layout;
  #endif
  frame->sample_rate = codec_ctx->sample_rate;
  frame->nb_samples = codec_ctx->frame_size;
  err = av_frame_get_buffer(frame, 0);
  assert(err >= 0);
}

void AudioWriter::write(uint8_t *data, int len, long long timestamp) {
  // input timestamps are in microseconds, on the same clock as the video timestamps
  if (pts < 0) {
    pts = (timestamp * codec_ctx->sample_rate) / 1000000LL;
  }

  // convert s16le samples to fltp and add to buffer
  const int16_t *raw_samples = reinterpret_cast<const int16_t *>(data);
  const int sample_count = len / sizeof(int16_t);
  constexpr float normalizer = 1.0f / 32768.0f;
  std::transform(raw_samples, raw_samples + sample_count, std::back_inserter(buffer),
                 [](int16_t sample) { return sample * normalizer; });

  while (buffer.size() >= codec_ctx->frame_size) {
    int err = av_frame_make_writable(frame);
    assert(err >= 0);
    frame->pts = pts;
    float *f_samples = reinterpret_cast<float *>(frame->data[0]);
    std::copy(buffer.begin(), buffer.begin() + codec_ctx->frame_size, f_samples);
    buffer.erase(buffer.begin(), buffer.begin() + codec_ctx->frame_size);
    encode_and_write_frame(frame);
  }
}

void AudioWriter::encode_and_write_frame(AVFrame *f) {
  int send_result = avcodec_send_frame(codec_ctx, f);  // NULL flushes the encoder
  if (send_result >= 0) {
    AVPacket *pkt = av_packet_alloc();
    while (avcodec_receive_packet(codec_ctx, pkt) == 0) {
      av_packet_rescale_ts(pkt, codec_ctx->time_base, stream->time_base);
      pkt->stream_index = stream->index;
      int err = av_interleaved_write_frame(ofmt_ctx, pkt);
      if (err < 0) {
        LOGW("AUDIO: Write frame failed - error: %d", err);
      }
      av_packet_unref(pkt);
    }
    av_packet_free(&pkt);
  } else {
    LOGW("AUDIO: Failed to send audio frame to encoder: %d", send_result);
  }
  if (f) pts += codec_ctx->frame_size;
}

AudioWriter::~AudioWriter() {
  // pad the last partial frame with silence
  if (!buffer.empty()) {
    buffer.resize(codec_ctx->frame_size, 0.0f);
    int err = av_frame_make_writable(frame);
    assert(err >= 0);
    frame->pts = pts;
    std::copy(buffer.begin(), buffer.end(), reinterpret_cast<float *>(frame->data[0]));
    encode_and_write_frame(frame);
  }
  encode_and_write_frame(NULL);

  int err = av_write_trailer(ofmt_ctx);
  if (err != 0) LOGE("av_write_trailer failed %d", err);
  avcodec_free_context(&codec_ctx);
  av_frame_free(&frame);
  err = avio_closep(&ofmt_ctx->pb);
  if (err != 0) LOGE("avio_closep failed %d", err);
  avformat_free_context(ofmt_ctx);
  unlink(lock_path.c_str());
}
