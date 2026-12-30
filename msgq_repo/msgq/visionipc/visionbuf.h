#pragma once

#include "msgq/visionipc/visionipc.h"

#define VISIONBUF_SYNC_FROM_DEVICE 0
#define VISIONBUF_SYNC_TO_DEVICE 1

// Stream ids are opaque to VisionIPC. These named IDs preserve the Kommu
// camera streams while keeping the upstream uint32_t wire contract.
typedef uint32_t VisionStreamType;
constexpr VisionStreamType VISION_STREAM_LIST = 0xffffffff;
constexpr size_t VISIONIPC_MAX_STREAMS = 64;
constexpr VisionStreamType VISION_STREAM_ROAD = 0;
constexpr VisionStreamType VISION_STREAM_DRIVER = 1;
constexpr VisionStreamType VISION_STREAM_WIDE_ROAD = 2;
constexpr VisionStreamType VISION_STREAM_MAP = 3;
constexpr VisionStreamType VISION_STREAM_ENC_ROAD = 4;
constexpr VisionStreamType VISION_STREAM_ENC_DRIVER = 5;
constexpr VisionStreamType VISION_STREAM_ENC_WIDE_ROAD = 6;
constexpr VisionStreamType VISION_STREAM_SIDE_FRONT_LEFT = 7;
constexpr VisionStreamType VISION_STREAM_SIDE_FRONT_RIGHT = 8;
constexpr VisionStreamType VISION_STREAM_SIDE_BACK_LEFT = 9;
constexpr VisionStreamType VISION_STREAM_SIDE_BACK_RIGHT = 10;
constexpr VisionStreamType VISION_STREAM_MAX = VISION_STREAM_SIDE_BACK_RIGHT + 1;

inline VisionStreamType encoder_stream_for_camera(VisionStreamType stream) {
  switch (stream) {
    case VISION_STREAM_ROAD: return VISION_STREAM_ENC_ROAD;
    case VISION_STREAM_DRIVER: return VISION_STREAM_ENC_DRIVER;
    case VISION_STREAM_WIDE_ROAD: return VISION_STREAM_ENC_WIDE_ROAD;
    default: return VISION_STREAM_LIST;
  }
}

class VisionBuf {
 public:
  size_t len = 0;
  size_t mmap_len = 0;
  void * addr = nullptr;
  uint64_t *frame_id = nullptr;
  int fd = 0;

  size_t width = 0;
  size_t height = 0;
  size_t stride = 0;
  size_t uv_offset = 0;
  bool frame_id_in_buf = true;
  uint64_t frame_id_fallback = 0;

  // YUV
  uint8_t * y = nullptr;
  uint8_t * uv = nullptr;

  // Visionipc
  uint64_t server_id = 0;
  size_t idx = 0;
  VisionStreamType type;

  // ion
  int handle = 0;

  void allocate(size_t len);
  void import();
  void init_yuv(size_t width, size_t height, size_t stride, size_t uv_offset);
  int sync(int dir);
  int free();

  void set_frame_id(uint64_t id);
  uint64_t get_frame_id();
};
