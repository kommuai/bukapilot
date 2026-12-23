#include "system/camerad/camera/common.h"

#include <algorithm>
#include <cassert>
#include <chrono>
#include <cstring>
#include <time.h>
#include <string>
#include <vector>


#include "cereal/messaging/messaging.h"
#include "common/clutil.h"
#include "common/swaglog.h"
#include "system/camerad/camera/rk.h"

ExitHandler do_exit;

uint64_t monotonic_time_ns() {
  struct timespec ts = {};
  clock_gettime(CLOCK_MONOTONIC_RAW, &ts);
  return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL + static_cast<uint64_t>(ts.tv_nsec);
}

void CameraBuf::init(VisionIpcServer *v, int frame_cnt, VisionStreamType type) {
  vipc_server = v;
  stream_type = type;
  frame_buf_count = frame_cnt;

  rgb_width = 1920;
  rgb_height = 1200;
  // NV12 frame
  nv12_frame_size = (rgb_width * rgb_height * 3)/2;
  camera_bufs = std::make_unique<VisionBuf[]>(frame_buf_count);
  camera_bufs_metadata = std::make_unique<FrameMetadata[]>(frame_buf_count);
  use_external_zerocopy = false;
}

void CameraBuf::setupVipcBuffers(bool use_external, VisionStreamType encoder_stream) {
  use_external_zerocopy = use_external;
  encoder_stream_type = use_external ? encoder_stream : VISION_STREAM_MAX;

  int nv12_width = rgb_width;
  int nv12_height = rgb_height;
  size_t nv12_size = nv12_frame_size;
  size_t nv12_uv_offset = nv12_width * nv12_height;

  // Public VisionIPC buffers must remain stable for all camera readers. Only
  // the private encoder stream exposes the V4L2 DMA-BUFs directly.
  vipc_server->create_buffers_with_sizes(stream_type, YUV_BUFFER_COUNT, rgb_width, rgb_height,
                                         nv12_size, nv12_width, nv12_uv_offset);

  if (use_external_zerocopy) {
    std::vector<VisionBuf *> ext_buffers;
    ext_buffers.reserve(frame_buf_count);
    for (int i = 0; i < frame_buf_count; ++i) {
      camera_bufs[i].type = encoder_stream_type;
      camera_bufs[i].idx = i;
      ext_buffers.push_back(&camera_bufs[i]);
    }
    vipc_server->register_external_buffers(encoder_stream_type, ext_buffers);
  }
}

bool CameraBuf::acquire() {
  int idx;
  {
    std::unique_lock lk(queue_mtx);
    if (!queue_cv.wait_for(lk, std::chrono::milliseconds(100), [this] { return !frame_idx_queue.empty(); })) {
      return false;
    }
    idx = frame_idx_queue.front();
    frame_idx_queue.pop_front();
  }
  cur_buf_idx = idx;
  cur_frame_data = camera_bufs_metadata[idx];
  sendFrameToVipc();
  return true;
}

void CameraBuf::sendFrameToVipc() {
  assert(cur_buf_idx >= 0 && cur_buf_idx < frame_buf_count);
  VisionBuf *camera_buf = &camera_bufs[cur_buf_idx];
  cur_yuv_buf = vipc_server->get_buffer(stream_type);
  memcpy(cur_yuv_buf->addr, camera_buf->addr, nv12_frame_size);

  VisionIpcBufExtra extra = {
    .frame_id = cur_frame_data.frame_id,
    .timestamp_sof = cur_frame_data.timestamp_sof,
    .timestamp_eof = cur_frame_data.timestamp_eof,
    .valid = true,
    .lease_generation = 0,
  };

  cur_yuv_buf->set_frame_id(cur_frame_data.frame_id);
  vipc_server->send(cur_yuv_buf, &extra, false);

  if (use_external_zerocopy && cur_frame_data.lease_generation != 0) {
    VisionIpcBufExtra encoder_extra = extra;
    encoder_extra.valid = false;  // The camera DMA-BUF is not modified with a frame ID.
    encoder_extra.lease_generation = cur_frame_data.lease_generation;
    vipc_server->send(camera_buf, &encoder_extra, false);
  }
}

int CameraBuf::queue(size_t buf_idx) {
  int dropped_idx = -1;
  {
    std::lock_guard lk(queue_mtx);
    if (frame_idx_queue.size() >= kQueueDepth) {
      dropped_idx = frame_idx_queue.front();
      frame_idx_queue.pop_front();
      ++dropped_frames_;
    }
    frame_idx_queue.push_back((int)buf_idx);
    queue_peak_ = std::max(queue_peak_, frame_idx_queue.size());
  }
  queue_cv.notify_one();
  return dropped_idx;
}

// common functions

void fill_frame_data(cereal::FrameData::Builder &framed, const FrameMetadata &frame_data) {
  framed.setFrameId(frame_data.frame_id);
  framed.setRequestId(frame_data.request_id);
  framed.setTimestampEof(frame_data.timestamp_eof);
  framed.setTimestampSof(frame_data.timestamp_sof);
  framed.setIntegLines(frame_data.integ_lines);
  framed.setGain(frame_data.gain);
  framed.setHighConversionGain(frame_data.high_conversion_gain);
  framed.setMeasuredGreyFraction(frame_data.measured_grey_fraction);
  framed.setTargetGreyFraction(frame_data.target_grey_fraction);
  framed.setProcessingTime(frame_data.processing_time);
  framed.setSensor(cereal::FrameData::ImageSensor::OX03C10);

  const float temperature = frame_data.sensor_temp_c;
  framed.setTemperaturesC(kj::arrayPtr(&temperature, 1));
}

float calculate_exposure_value(const uint8_t *pixels, int stride, Rect ae_xywh, int x_skip, int y_skip) {
  if (!pixels || stride <= 0 || ae_xywh.w <= 0 || ae_xywh.h <= 0 || x_skip <= 0 || y_skip <= 0) {
    return 0.0f;
  }

  int lum_med;
  uint32_t lum_binning[256] = {0};

  unsigned int lum_total = 0;
  for (int y = ae_xywh.y; y < ae_xywh.y + ae_xywh.h; y += y_skip) {
    for (int x = ae_xywh.x; x < ae_xywh.x + ae_xywh.w; x += x_skip) {
      uint8_t lum = pixels[(y * stride) + x];
      lum_binning[lum]++;
      lum_total += 1;
    }
  }

  if (lum_total == 0) return 0.0f;

  // Find mean lumimance value
  unsigned int lum_cur = 0;
  for (lum_med = 255; lum_med >= 0; lum_med--) {
    lum_cur += lum_binning[lum_med];

    if (lum_cur >= lum_total / 2) {
      break;
    }
  }

  return lum_med / 256.0;
}

void *processing_thread(MultiCameraState *cameras, CameraState *cs, process_thread_cb callback) {
  const char *thread_name = nullptr;
  if (cs == &cameras->road_cam) {
    thread_name = "RoadCamera";
  } else if (cs == &cameras->driver_cam) {
    thread_name = "DriverCamera";
  } else {
    thread_name = "WideRoadCamera";
  }
  util::set_thread_name(thread_name);

  while (!do_exit) {
    if (!cs->buf.acquire()) continue;

    // Keep the dequeued V4L2 buffer owned by this worker until the VisionIPC
    // copy/send has completed. Returning it earlier allows the driver to
    // overwrite the source while the consumer is still reading it.
    const int buf_idx = cs->buf.cur_buf_idx;
    if (cs->ka2) {
      cs->ka2->enqueue_ae(cs, buf_idx, cs->buf.cur_frame_data);
    }

    callback(cameras, cs);

    if (cs->ka2) cs->ka2->wait_for_ae(buf_idx);
    cs->finish_frame_processing(buf_idx, cs->buf.cur_frame_data.frame_id,
                                cs->buf.cur_frame_data.lease_generation);
  }
  return NULL;
}

std::thread start_process_thread(MultiCameraState *cameras, CameraState *cs, process_thread_cb callback) {
  return std::thread(processing_thread, cameras, cs, callback);
}

void camerad_thread() {
  cl_context context = nullptr;

#if !defined(RK3588)
  cl_device_id device_id = nullptr;
  cl_device_id cl_device = cl_get_device_id_optional(CL_DEVICE_TYPE_DEFAULT);
  if (cl_device) {
    cl_platform_id device_platform;
    if (clGetDeviceInfo(cl_device, CL_DEVICE_PLATFORM, sizeof(cl_platform_id), &device_platform, NULL) == CL_SUCCESS) {
      const cl_context_properties props[] = {CL_CONTEXT_PLATFORM, (cl_context_properties)device_platform, 0};
      cl_int cl_err = CL_INVALID_VALUE;
      context = clCreateContext(props, 1, &cl_device, NULL, NULL, &cl_err);
      if (context && cl_err == CL_SUCCESS) {
        device_id = cl_device;
      } else {
        if (context) {
          clReleaseContext(context);
          context = nullptr;
        }
        LOGW("OpenCL context creation failed (err=%d), running without OpenCL", cl_err);
      }
    }
  } else {
    LOGW("No OpenCL device found, running without OpenCL");
  }
#else
  // KA2 camera buffers are V4L2 DMA-BUFs and image operations use RGA. Avoid
  // probing the optional Mali OpenCL driver here: on RK3588 systems without
  // loaded GPU firmware, the vendor ICD can segfault during clGetDeviceIDs.
#endif

  {
    MultiCameraState cameras = {};
#if defined(RK3588)
    VisionIpcServer vipc_server("camerad");
#else
    VisionIpcServer vipc_server("camerad", device_id, context);
#endif

    if (!cameras_open(&cameras)) {
      LOGE("camerad: camera startup failed; exiting");
      cameras_close(&cameras);
      return;
    }
    cameras_init(&vipc_server, &cameras);

    vipc_server.start_listener();

    cameras_run(&cameras);
  }
  if (context) {
    CL_CHECK(clReleaseContext(context));
  }
}

int open_v4l_by_name_and_index(const char name[], int index, int flags) {
  for (int v4l_index = 0; /**/; ++v4l_index) {
    std::string v4l_name = util::read_file(util::string_format("/sys/class/video4linux/video%d/name", v4l_index));
    if (v4l_name.empty()) return -1;
    if (v4l_name.find(name) == 0) {
      if (index == 0) {
        return HANDLE_EINTR(open(util::string_format("/dev/video%d", v4l_index).c_str(), flags));
      }
      index--;
    }
  }
}

size_t CameraBuf::queue_size() const {
  std::lock_guard lk(queue_mtx);
  return frame_idx_queue.size();
}

size_t CameraBuf::queue_peak() const {
  std::lock_guard lk(queue_mtx);
  return queue_peak_;
}

uint64_t CameraBuf::dropped_frames() const {
  std::lock_guard lk(queue_mtx);
  return dropped_frames_;
}

void CameraBuf::record_dequeue_latency(uint64_t latency_ns) {
  std::lock_guard lk(queue_mtx);
  max_dequeue_latency_ns_ = std::max(max_dequeue_latency_ns_, latency_ns);
}

uint64_t CameraBuf::max_dequeue_latency() const {
  std::lock_guard lk(queue_mtx);
  return max_dequeue_latency_ns_;
}
