#include <cassert>
#include <algorithm>
#include <chrono>
#include <set>
#include <string>
#include <thread>
#ifdef __COMMA_HARDWARE__
#include <exception>
#include <stdexcept>
#endif

#ifdef __COMMA_HARDWARE__
#include "system/loggerd/clip_encoder.h"
#endif
#include "system/loggerd/loggerd.h"
#include "system/loggerd/encoder/jpeg_encoder.h"

#if defined(RK3588)
#include "msgq/visionipc/frame_lease.h"
#endif

#if defined(__TICI__) || defined(QCOM2)
#include "system/loggerd/encoder/v4l_encoder.h"
#define Encoder V4LEncoder
#elif defined(RK3588)
#include "system/loggerd/encoder/mpp_encoder.h"
#define Encoder MppEncoder
#else
#include "system/loggerd/encoder/ffmpeg_encoder.h"
#define Encoder FfmpegEncoder
#endif

ExitHandler do_exit;

#if defined(RK3588)
class FrameLeaseAckGuard {
public:
  FrameLeaseAckGuard(VisionIpcFrameLeaseClient *lease_client, uint32_t frame_id, uint64_t lease_generation)
      : client(lease_client), frame_id(frame_id), generation(lease_generation) {}
  ~FrameLeaseAckGuard() {
    if (client && !client->acknowledge(frame_id, generation)) {
      LOGE("failed to acknowledge camera DMA-BUF frame=%u generation=%llu",
           frame_id, static_cast<unsigned long long>(generation));
      do_exit = true;
    }
  }

private:
  VisionIpcFrameLeaseClient *client;
  uint32_t frame_id;
  uint64_t generation;
};
#endif

VisionStreamType encoder_input_stream(const LogCameraInfo &cam_info) {
  // Live streaming uses the copied camera stream so it does not compete with
  // the recording encoder for the camera's single DMA-BUF lease session.
  return cam_info.encoder_infos.front().is_live ? cam_info.stream_type : cam_info.encoder_stream_type;
}

struct EncoderdState {
  int max_waiting = 0;

  // Sync logic for startup
  std::atomic<int> encoders_ready = 0;
  std::atomic<uint32_t> start_frame_id = 0;
  bool camera_ready[VISION_STREAM_WIDE_ROAD + 1] = {};
  bool camera_synced[VISION_STREAM_WIDE_ROAD + 1] = {};
};

// Handle initial encoder syncing by waiting for all encoders to reach the same frame id
bool sync_encoders(EncoderdState *s, VisionStreamType cam_type, uint32_t frame_id) {
  if (s->camera_synced[cam_type]) return true;

  if (s->max_waiting > 1 && s->encoders_ready != s->max_waiting) {
    // add a small margin to the start frame id in case one of the encoders already dropped the next frame
    update_max_atomic(s->start_frame_id, frame_id + 2);
    if (std::exchange(s->camera_ready[cam_type], true) == false) {
      ++s->encoders_ready;
      LOGD("camera %d encoder ready", cam_type);
    }
    return false;
  } else {
    if (s->max_waiting == 1) update_max_atomic(s->start_frame_id, frame_id);
    bool synced = frame_id >= s->start_frame_id;
    s->camera_synced[cam_type] = synced;
    if (!synced) LOGD("camera %d waiting for frame %d, cur %d", cam_type, (int)s->start_frame_id, frame_id);
    return synced;
  }
}

void encoder_set_bitrate(std::unique_ptr<Encoder> &e) {
  static Params params;
  std::string val = params.get("LivestreamEncoderBitrate");
  if (val.empty()) return;
  int bitrate = std::stoi(val);
  e->set_bitrate(bitrate);
}

void encoder_request_keyframe(std::unique_ptr<Encoder> &e) {
  static Params params;
  if (!params.getBool("LivestreamRequestKeyframe")) return;
  e->request_keyframe();
}

void encoder_thread(EncoderdState *s, const LogCameraInfo &cam_info) {
  util::set_thread_name(cam_info.thread_name);

  std::vector<std::unique_ptr<Encoder>> encoders;

  const VisionStreamType input_stream_type = encoder_input_stream(cam_info);
  [[maybe_unused]] const bool frame_lease_enabled = input_stream_type != cam_info.stream_type;
  VisionIpcClient vipc_client = VisionIpcClient(cam_info.vision_ipc_server, input_stream_type, false);
  bool vipc_preconnected = false;
#if defined(RK3588)
  VisionIpcFrameLeaseClient frame_lease_client;
  if (frame_lease_enabled) {
    while (!do_exit && !vipc_client.connect(false)) util::sleep_for(100);
    if (do_exit) return;
    vipc_preconnected = true;
    for (int i = 0; i < 4; ++i) {
      VisionIpcBufExtra stale_extra = {};
      if (vipc_client.recv(&stale_extra, 10) == nullptr) break;
    }
    while (!do_exit && !frame_lease_client.connect(cam_info.stream_type)) util::sleep_for(100);
    if (do_exit) {
      (void)frame_lease_client.stop_cleanly();
      return;
    }
  }
#endif

  std::unique_ptr<JpegEncoder> jpeg_encoder;

  const bool live = std::all_of(cam_info.encoder_infos.begin(), cam_info.encoder_infos.end(), [](auto &e) { return e.is_live; });

  int cur_seg = 0;
  while (!do_exit) {
    if (vipc_preconnected) {
      vipc_preconnected = false;
    } else if (!vipc_client.connect(false)) {
      util::sleep_for(5);
      continue;
    }

    // init encoders
    if (encoders.empty()) {
      const VisionBuf &buf_info = vipc_client.buffers[0];
      LOGW("encoder %s init %zux%zu", cam_info.thread_name, buf_info.width, buf_info.height);
      assert(buf_info.width > 0 && buf_info.height > 0);

      for (const auto &encoder_info : cam_info.encoder_infos) {
        auto &e = encoders.emplace_back(new Encoder(encoder_info, buf_info.width, buf_info.height));
        e->encoder_open();
      }

      // Only one thumbnail can be generated per camera stream
      if (auto thumbnail_name = cam_info.encoder_infos[0].thumbnail_name) {
        jpeg_encoder = std::make_unique<JpegEncoder>(thumbnail_name, buf_info.width / 4, buf_info.height / 4);
      }
    }

    bool lagging = false;
    bool subscribed = false;
    int frames_waited = 0;
    auto last_frame_seen = std::chrono::steady_clock::now();
    while (!do_exit) {
      VisionIpcBufExtra extra;
      VisionBuf* buf = vipc_client.recv(&extra);
      if (buf == nullptr) {
        if (std::chrono::steady_clock::now() - last_frame_seen > std::chrono::seconds(3)) {
          LOGE("encoder %s reconnecting after camera stream stalled", cam_info.thread_name);
          break;
        }
        continue;
      }
      last_frame_seen = std::chrono::steady_clock::now();

#if defined(RK3588)
      const bool current_lease = frame_lease_enabled && extra.lease_generation == frame_lease_client.generation();
      FrameLeaseAckGuard frame_lease_ack(current_lease ? &frame_lease_client : nullptr,
                                         extra.frame_id, extra.lease_generation);
      if (frame_lease_enabled && !current_lease) continue;
#endif

      // detect loop around and drop the frames
      if (extra.valid && buf->get_frame_id() != extra.frame_id) {
        if (!lagging) {
          LOGE("encoder %s lag  buffer id: %" PRIu64 " extra id: %d", cam_info.thread_name, buf->get_frame_id(), extra.frame_id);
          lagging = true;
        }
        continue;
      }
      lagging = false;

      // creating our publishers kicked out any subscriber that was already connected (loggerd), and they lose
      // everything we send until they reconnect, like the first keyframe. so wait for them, but not forever
      if (!live && !subscribed) {
        subscribed = std::all_of(encoders.begin(), encoders.end(), [](auto &e) { return e->subscribed(); }) || ++frames_waited > MAIN_FPS * 2;
        if (!subscribed) continue;
      }

      if (!live && !sync_encoders(s, cam_info.stream_type, extra.frame_id)) {
        continue;
      }
      if (do_exit) break;

      // do rotation if required
      const int frames_per_seg = SEGMENT_LENGTH * MAIN_FPS;
      if (!live && extra.frame_id >= ((cur_seg + 1) * frames_per_seg) + s->start_frame_id) {
        for (auto &e : encoders) {
          e->encoder_close();
          e->encoder_open();
        }
        ++cur_seg;
      }

      // encode a frame
      for (int i = 0; i < encoders.size(); ++i) {
        if (cam_info.encoder_infos[i].is_live) {
          encoder_set_bitrate(encoders[i]);
          encoder_request_keyframe(encoders[i]);
        }

        int out_id = encoders[i]->encode_frame(buf, &extra);

        if (out_id == -1) {
          LOGE("Failed to encode frame. frame_id: %d", extra.frame_id);
        }
      }

      if (jpeg_encoder && (extra.frame_id % 1200 == 100)) {
        jpeg_encoder->pushThumbnail(buf, extra);
      }
    }
#if defined(RK3588)
    if (!do_exit && frame_lease_enabled && !frame_lease_client.renew_session()) {
      LOGE("encoder %s failed to renew DMA-BUF lease after VisionIPC reconnect", cam_info.thread_name);
      do_exit = true;
    }
#endif
  }
#if defined(RK3588)
  if (frame_lease_enabled && !frame_lease_client.stop_cleanly()) {
    LOGW("encoder %s could not cleanly close DMA-BUF lease session", cam_info.thread_name);
  }
#endif
}

template <size_t N>
void encoderd_thread(const LogCameraInfo (&cameras)[N]) {
  EncoderdState s;

  std::set<VisionStreamType> streams;
  while (!do_exit) {
    streams = VisionIpcClient::getAvailableStreams(cameras[0].vision_ipc_server, false);
    if (!streams.empty()) {
      break;
    }
    util::sleep_for(100);
  }

  if (!streams.empty()) {
    std::vector<std::thread> encoder_threads;
    for (const auto &camera : cameras) {
      const VisionStreamType input_stream = encoder_input_stream(camera);
      if (!streams.count(input_stream)) continue;
      if (camera.sync_cameras) ++s.max_waiting;
      encoder_threads.push_back(std::thread(encoder_thread, &s, camera));
    }

    for (auto &t : encoder_threads) t.join();
  }
}

int main(int argc, char* argv[]) {
#ifdef __COMMA_HARDWARE__
  if (argc > 1 && std::string(argv[1]) == "--clip") {
    if (argc < 6) {
      fprintf(stderr, "usage: encoderd --clip OUTPUT START DURATION [--bitrate BPS] [--speedup N] "
                      "[--metadata JSON] SEGMENT [SEGMENT ...]\n");
      return 2;
    }
    try {
      int bitrate = 5'000'000;
      int speedup = 1;
      std::string metadata;
      int input_arg = 5;
      while (input_arg < argc && std::string(argv[input_arg]).rfind("--", 0) == 0) {
        const std::string option = argv[input_arg++];
        if (option == "--") break;
        if (input_arg == argc) throw std::invalid_argument("missing clip option value");
        if (option == "--bitrate") bitrate = std::stoi(argv[input_arg++]);
        else if (option == "--speedup") speedup = std::stoi(argv[input_arg++]);
        else if (option == "--metadata") metadata = argv[input_arg++];
        else throw std::invalid_argument("unknown clip option: " + option);
      }
      if (input_arg == argc) throw std::invalid_argument("missing clip input");
      std::vector<std::string> inputs(argv + input_arg, argv + argc);
      return encode_clip(inputs, argv[2], std::stod(argv[3]), std::stod(argv[4]),
                         bitrate, speedup, metadata);
    } catch (const std::exception &e) {
      fprintf(stderr, "clip encoding failed: %s\n", e.what());
      return 1;
    }
  }
#endif
  if (!Hardware::PC()) {
    int ret;
    ret = util::set_realtime_priority(52);
    assert(ret == 0);
    ret = util::set_core_affinity({3});
    assert(ret == 0);
  }
  if (argc > 1) {
    std::string arg1(argv[1]);
    if (arg1 == "--stream") {
      encoderd_thread(stream_cameras_logged);
    } else {
      LOGE("Argument '%s' is not supported", arg1.c_str());
    }
  } else {
    std::thread side_encoder_thread([] { encoderd_thread(side_cameras_logged); });
    encoderd_thread(cameras_logged);
    side_encoder_thread.join();
  }
  return 0;
}
