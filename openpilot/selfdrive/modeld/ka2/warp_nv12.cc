// capa 1 (KA2): ver rknn_runner.h
#include <cmath>
#include <cstring>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "rknn_runner.h"

extern "C" {

// ---------------------------------------------------------------------------
// Preparacion de la imagen para el modelo 1.0, igual que compile_warp.py de comma
// (perspectiva con vecino mas cercano, redondeo "mitad al par", coordenadas recortadas al borde)
// pero en el CPU del KA2. Sale (6, 128, 256) uint8: Y par/par, Y impar/par, Y par/impar,
// Y impar/impar, U, V, el mismo orden que frames_to_tensor.
// frame: buffer NV12 (Y con 'stride' por fila, UV intercalado desde 'uv_offset').
// M_inv: 3x3 por filas, de pixel del modelo (512x256) a pixel de la camara.
static inline int nn_clip(float v, int hi) {
  if (!(v == v)) v = 0.f;  // NaN
  v = nearbyintf(v);       // mitad al par, como Tensor.round
  if (v < 0.f) v = 0.f;
  if (v > (float)hi) v = (float)hi;
  return (int)v;
}

void rkr_warp_nv12(const uint8_t *frame, int cam_w, int cam_h, int stride, int uv_offset,
                   const float *M, uint8_t *out) {
  const int MW = 512, MH = 256, OW = MW / 2, OH = MH / 2, HW = OW * OH;
  struct WarpMap {
    bool valid = false;
    int cam_w = 0, cam_h = 0, stride = 0, uv_offset = 0;
    float matrix[9] = {};
    std::vector<uint32_t> y_source;
    std::vector<uint32_t> uv_source;
  };
  static thread_local WarpMap cache;
  const bool rebuild = !cache.valid || cache.cam_w != cam_w || cache.cam_h != cam_h ||
    cache.stride != stride || cache.uv_offset != uv_offset || std::memcmp(cache.matrix, M, sizeof(cache.matrix)) != 0;
  if (rebuild) {
    cache.y_source.resize(4 * HW);
    cache.uv_source.resize(HW);
    for (int y = 0; y < MH; y++) {
      const float fy = (float)y;
      for (int x = 0; x < MW; x++) {
        const float fx = (float)x;
        const float sx = M[0] * fx + M[1] * fy + M[2];
        const float sy = M[3] * fx + M[4] * fy + M[5];
        const float sw = M[6] * fx + M[7] * fy + M[8];
        const int ix = nn_clip(sx / sw, cam_w - 1), iy = nn_clip(sy / sw, cam_h - 1);
        const size_t channel = (size_t)((y & 1) + 2 * (x & 1));
        const size_t dst = channel * HW + (size_t)(y >> 1) * OW + (x >> 1);
        cache.y_source[dst] = (uint32_t)((size_t)iy * stride + ix);
      }
    }
    // U and V share the same projected chroma pixel; cache its interleaved source offset once.
    const float U[9] = {M[0], M[1], M[2] * 0.5f, M[3], M[4], M[5] * 0.5f, M[6] * 2.f, M[7] * 2.f, M[8]};
    const int uw = cam_w / 2, uh = cam_h / 2;
    for (int y = 0; y < OH; y++) {
      const float fy = (float)y;
      for (int x = 0; x < OW; x++) {
        const float fx = (float)x;
        const float sx = U[0] * fx + U[1] * fy + U[2];
        const float sy = U[3] * fx + U[4] * fy + U[5];
        const float sw = U[6] * fx + U[7] * fy + U[8];
        const int ix = nn_clip(sx / sw, uw - 1), iy = nn_clip(sy / sw, uh - 1);
        cache.uv_source[(size_t)y * OW + x] = (uint32_t)((size_t)uv_offset + (size_t)iy * stride + 2 * ix);
      }
    }
    cache.cam_w = cam_w;
    cache.cam_h = cam_h;
    cache.stride = stride;
    cache.uv_offset = uv_offset;
    std::memcpy(cache.matrix, M, sizeof(cache.matrix));
    cache.valid = true;
  }

  for (size_t i = 0; i < cache.y_source.size(); i++) out[i] = frame[cache.y_source[i]];
  for (size_t i = 0; i < cache.uv_source.size(); i++) {
    const uint32_t source = cache.uv_source[i];
    out[4 * HW + i] = frame[source];
    out[5 * HW + i] = frame[source + 1];
  }
}

// Monitoreo del conductor: igual que make_luma_warp de compile_warp.py con --border-fill 16 y salida
// 1440x960, pero escrita directamente reordenada como la usa el modelo: (16, 240, 360) uint8,
// canal = (fila % 4) * 4 + (columna % 4). Fuera de la imagen de la camara: 16.
void rkr_warp_dm(const uint8_t *frame, int cam_w, int cam_h, int stride, const float *M, uint8_t *out) {
  const int OW = 1440, OH = 960, QW = OW / 4, QH = OH / 4, Q = QW * QH;
  struct DmWarpMap {
    bool valid = false;
    int cam_w = 0, cam_h = 0, stride = 0;
    float matrix[9] = {};
    std::vector<uint32_t> source;
  };
  static thread_local DmWarpMap cache;
  const bool rebuild = !cache.valid || cache.cam_w != cam_w || cache.cam_h != cam_h ||
    cache.stride != stride || std::memcmp(cache.matrix, M, sizeof(cache.matrix)) != 0;
  if (rebuild) {
    cache.source.resize((size_t)OW * OH);
    for (int y = 0; y < OH; y++) {
      const float fy = (float)y;
      for (int x = 0; x < OW; x++) {
        const float fx = (float)x;
        const float sx = M[0] * fx + M[1] * fy + M[2];
        const float sy = M[3] * fx + M[4] * fy + M[5];
        const float sw = M[6] * fx + M[7] * fy + M[8];
        float rx = sx / sw, ry = sy / sw;
        if (!(rx == rx)) rx = 0.f;
        if (!(ry == ry)) ry = 0.f;
        rx = nearbyintf(rx);
        ry = nearbyintf(ry);
        const size_t dst = (size_t)((y & 3) * 4) * Q + (size_t)(y >> 2) * QW + (size_t)(x & 3) * Q + (x >> 2);
        cache.source[dst] = (rx >= 0.f && rx <= (float)(cam_w - 1) && ry >= 0.f && ry <= (float)(cam_h - 1))
          ? (uint32_t)((size_t)(int)ry * stride + (int)rx) : UINT32_MAX;
      }
    }
    cache.cam_w = cam_w;
    cache.cam_h = cam_h;
    cache.stride = stride;
    std::memcpy(cache.matrix, M, sizeof(cache.matrix));
    cache.valid = true;
  }
  for (size_t i = 0; i < cache.source.size(); i++) {
    const uint32_t source = cache.source[i];
    out[i] = source == UINT32_MAX ? 16 : frame[source];
  }
}

}  // extern "C"
