#pragma once

#include "msgq/visionipc/visionbuf.h"

// Keep the upstream camera names as aliases for the legacy VisionIPC stream
// ids. msgq owns the shared IDs, including the Kommu side-camera streams.
constexpr VisionStreamType VISION_STREAM_NARROW_ROAD = VISION_STREAM_ROAD;
constexpr VisionStreamType VISION_STREAM_CABIN = VISION_STREAM_DRIVER;
