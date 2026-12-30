// capa 1 (KA2): corredor generico de modelos .rknn en el NPU del RK3588, con interfaz C simple
// para usarlo desde Python (ctypes) sin compilar enlaces aparte.
//
// Las entradas se pasan en NCHW (uint8 o float32). Se escriben DIRECTO en la memoria del NPU,
// ya en float16 y en el formato nativo del chip (NC1HWC2, NHWC o plano), sin pasar por
// rknn_inputs_set (que convertia en el CPU y costaba ~28 ms por cuadro en la vision).
// Las salidas se piden en float32 NCHW y se copian al buffer que da quien llama.
#include "rknn_runner.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cmath>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

#include "rknn_api.h"

namespace {

#if defined(__aarch64__)
typedef __fp16 f16;
#else
typedef _Float16 f16;  // solo para probar en la PC
#endif

struct Runner {
  rknn_context ctx = 0;
  rknn_input_output_num io = {};
  std::vector<rknn_tensor_attr> in_attr;    // como lo ve el modelo (NCHW logico)
  std::vector<rknn_tensor_attr> in_native;  // como lo guarda el NPU
  std::vector<rknn_tensor_attr> out_attr;
  std::vector<rknn_tensor_mem *> in_mem, out_mem;
  std::vector<float *> out_dst;
  int64_t last_run_us = 0;
  double t_set = 0, t_run = 0, t_get = 0;  // ms de la ultima corrida
};

double now_ms() {
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

const std::array<f16, 256> &u8_lut() {
  static const std::array<f16, 256> lut = [] {
    std::array<f16, 256> t = {};
    for (int i = 0; i < 256; i++) t[i] = (f16)(float)i;
    return t;
  }();
  return lut;
}

rknn_core_mask core_mask_from_int(int m) {
  switch (m) {
    case 1: return RKNN_NPU_CORE_0;
    case 2: return RKNN_NPU_CORE_1;
    case 4: return RKNN_NPU_CORE_2;
    case 3: return RKNN_NPU_CORE_0_1;
    case 7: return RKNN_NPU_CORE_0_1_2;
    default: return RKNN_NPU_CORE_AUTO;
  }
}

// Forma logica NCHW (N, C, H, W) de una entrada, a partir de su atributo normal.
void logical_nchw(const rknn_tensor_attr &a, int &N, int &C, int &H, int &W) {
  N = C = H = W = 1;
  if (a.n_dims == 4 && a.fmt == RKNN_TENSOR_NHWC) {
    N = a.dims[0]; H = a.dims[1]; W = a.dims[2]; C = a.dims[3];
  } else if (a.n_dims == 4) {
    N = a.dims[0]; C = a.dims[1]; H = a.dims[2]; W = a.dims[3];
  } else {
    C = a.n_elems;  // plano
  }
}

// Escribe src (NCHW) en dst con el formato nativo del NPU, convirtiendo cada valor con conv.
template <typename T, typename F>
void write_native(const rknn_tensor_attr &logic, const rknn_tensor_attr &nat, const T *src, f16 *dst, F conv) {
  int N, C, H, W;
  logical_nchw(logic, N, C, H, W);
  const size_t HW = (size_t)H * W;
  if (nat.fmt == RKNN_TENSOR_NC1HWC2 && nat.n_dims == 5) {
    const int C1 = nat.dims[1], C2 = nat.dims[4];
    const int ws = nat.w_stride ? nat.w_stride : W;
    const size_t per_batch = (size_t)C1 * H * ws * C2;
    for (int b = 0; b < N; b++) {
      const T *s = src + (size_t)b * C * HW;
      f16 *d = dst + (size_t)b * per_batch;
      for (int c1 = 0; c1 < C1; c1++) {
        for (int h = 0; h < H; h++) {
          f16 *row = d + ((size_t)c1 * H + h) * ws * C2;
          for (int w = 0; w < W; w++) {
            f16 *px = row + (size_t)w * C2;
            const size_t hw = (size_t)h * W + w;
            for (int c2 = 0; c2 < C2; c2++) {
              const int c = c1 * C2 + c2;
              px[c2] = c < C ? conv(s[(size_t)c * HW + hw]) : (f16)0.f;
            }
          }
        }
      }
    }
    return;
  }
  if (nat.fmt == RKNN_TENSOR_NHWC && nat.n_dims == 4 && C > 1 && HW > 1) {
    for (int b = 0; b < N; b++) {
      const T *s = src + (size_t)b * C * HW;
      f16 *d = dst + (size_t)b * C * HW;
      for (size_t hw = 0; hw < HW; hw++)
        for (int c = 0; c < C; c++) d[hw * C + c] = conv(s[(size_t)c * HW + hw]);
    }
    return;
  }
  // NCHW, plano o NHWC degenerado (C==1 o HW==1): mismo orden de memoria
  const size_t n = logic.n_elems;
  for (size_t i = 0; i < n; i++) dst[i] = conv(src[i]);
}

}  // namespace

extern "C" {

void *rkr_open(const char *path, int core_mask) {
  std::ifstream f(path, std::ios::binary);
  if (!f) { fprintf(stderr, "rkr_open: no se puede leer %s\n", path); return nullptr; }
  std::vector<char> data((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());

  Runner *r = new Runner();
  if (rknn_init(&r->ctx, data.data(), data.size(), 0, nullptr) != RKNN_SUCC) {
    fprintf(stderr, "rkr_open: rknn_init fallo con %s\n", path);
    delete r;
    return nullptr;
  }
  rknn_set_core_mask(r->ctx, core_mask_from_int(core_mask));
  rknn_query(r->ctx, RKNN_QUERY_IN_OUT_NUM, &r->io, sizeof(r->io));
  const uint32_t ni = r->io.n_input, no = r->io.n_output;
  r->in_attr.resize(ni); r->in_native.resize(ni); r->in_mem.resize(ni);
  r->out_attr.resize(no); r->out_mem.resize(no); r->out_dst.assign(no, nullptr);

  for (uint32_t i = 0; i < ni; i++) {
    memset(&r->in_attr[i], 0, sizeof(rknn_tensor_attr));
    memset(&r->in_native[i], 0, sizeof(rknn_tensor_attr));
    r->in_attr[i].index = i;
    r->in_native[i].index = i;
    rknn_query(r->ctx, RKNN_QUERY_INPUT_ATTR, &r->in_attr[i], sizeof(rknn_tensor_attr));
    rknn_query(r->ctx, RKNN_QUERY_NATIVE_INPUT_ATTR, &r->in_native[i], sizeof(rknn_tensor_attr));
    rknn_tensor_attr &nat = r->in_native[i];
    nat.type = RKNN_TENSOR_FLOAT16;
    nat.pass_through = 1;  // ya lo escribimos en el formato y tipo nativos (sin mean/std en estos modelos)
    const uint32_t bytes = std::max(nat.size_with_stride, nat.n_elems * (uint32_t)sizeof(f16));
    nat.size_with_stride = bytes;
    r->in_mem[i] = rknn_create_mem(r->ctx, bytes);
    memset(r->in_mem[i]->virt_addr, 0, bytes);
    if (rknn_set_io_mem(r->ctx, r->in_mem[i], &nat) != RKNN_SUCC) {
      fprintf(stderr, "rkr_open: no se pudo fijar la entrada %u (%s)\n", i, r->in_attr[i].name);
      rknn_destroy(r->ctx);
      delete r;
      return nullptr;
    }
  }
  for (uint32_t i = 0; i < no; i++) {
    memset(&r->out_attr[i], 0, sizeof(rknn_tensor_attr));
    r->out_attr[i].index = i;
    rknn_query(r->ctx, RKNN_QUERY_OUTPUT_ATTR, &r->out_attr[i], sizeof(rknn_tensor_attr));
    rknn_tensor_attr &oa = r->out_attr[i];
    oa.type = RKNN_TENSOR_FLOAT32;
    oa.fmt = RKNN_TENSOR_NCHW;
    const uint32_t bytes = oa.n_elems * sizeof(float);
    r->out_mem[i] = rknn_create_mem(r->ctx, bytes);
    if (rknn_set_io_mem(r->ctx, r->out_mem[i], &oa) != RKNN_SUCC) {
      fprintf(stderr, "rkr_open: no se pudo fijar la salida %u (%s)\n", i, oa.name);
      rknn_destroy(r->ctx);
      delete r;
      return nullptr;
    }
  }
  return r;
}

void rkr_close(void *h) {
  Runner *r = (Runner *)h;
  if (!r) return;
  for (auto *m : r->in_mem) if (m) rknn_destroy_mem(r->ctx, m);
  for (auto *m : r->out_mem) if (m) rknn_destroy_mem(r->ctx, m);
  if (r->ctx) rknn_destroy(r->ctx);
  delete r;
}

int rkr_num_inputs(void *h) { return ((Runner *)h)->io.n_input; }
int rkr_num_outputs(void *h) { return ((Runner *)h)->io.n_output; }
int rkr_input_elems(void *h, int i) { return ((Runner *)h)->in_attr[i].n_elems; }
int rkr_output_elems(void *h, int i) { return ((Runner *)h)->out_attr[i].n_elems; }
const char *rkr_input_name(void *h, int i) { return ((Runner *)h)->in_attr[i].name; }
const char *rkr_output_name(void *h, int i) { return ((Runner *)h)->out_attr[i].name; }
int rkr_input_fmt(void *h, int i) { return ((Runner *)h)->in_native[i].fmt; }

void rkr_set_u8(void *h, int i, const uint8_t *src) {
  Runner *r = (Runner *)h;
  const auto &lut = u8_lut();
  write_native(r->in_attr[i], r->in_native[i], src, (f16 *)r->in_mem[i]->virt_addr, [&](uint8_t v) { return lut[v]; });
}

void rkr_set_u8_lut(void *h, int i, const uint8_t *src, const uint16_t *lut_f16) {
  Runner *r = (Runner *)h;
  const f16 *lut = (const f16 *)lut_f16;  // 256 valores float16 (bits), ej. x/255 exacto como el modelo
  write_native(r->in_attr[i], r->in_native[i], src, (f16 *)r->in_mem[i]->virt_addr, [&](uint8_t v) { return lut[v]; });
}

void rkr_set_f32(void *h, int i, const float *src) {
  Runner *r = (Runner *)h;
  write_native(r->in_attr[i], r->in_native[i], src, (f16 *)r->in_mem[i]->virt_addr, [](float v) { return (f16)v; });
}

void rkr_bind_output(void *h, int i, float *dst) { ((Runner *)h)->out_dst[i] = dst; }

int rkr_run(void *h) {
  Runner *r = (Runner *)h;
  const double t0 = now_ms();
  for (auto *m : r->in_mem) rknn_mem_sync(r->ctx, m, RKNN_MEMORY_SYNC_TO_DEVICE);
  const double t1 = now_ms();
  if (rknn_run(r->ctx, nullptr) != RKNN_SUCC) return -2;
  const double t2 = now_ms();
  for (uint32_t i = 0; i < r->io.n_output; i++) {
    rknn_mem_sync(r->ctx, r->out_mem[i], RKNN_MEMORY_SYNC_FROM_DEVICE);
    if (r->out_dst[i]) memcpy(r->out_dst[i], r->out_mem[i]->virt_addr, r->out_attr[i].n_elems * sizeof(float));
  }
  r->t_set = t1 - t0; r->t_run = t2 - t1; r->t_get = now_ms() - t2;
  rknn_perf_run perf = {};
  if (rknn_query(r->ctx, RKNN_QUERY_PERF_RUN, &perf, sizeof(perf)) == RKNN_SUCC) r->last_run_us = perf.run_duration;
  return 0;
}

int64_t rkr_last_run_us(void *h) { return ((Runner *)h)->last_run_us; }

void rkr_last_times(void *h, double *set_ms, double *run_ms, double *get_ms) {
  Runner *r = (Runner *)h;
  *set_ms = r->t_set; *run_ms = r->t_run; *get_ms = r->t_get;
}

const char *rkr_driver_version(void *h) {
  static char buf[256];
  rknn_sdk_version v = {};
  if (rknn_query(((Runner *)h)->ctx, RKNN_QUERY_SDK_VERSION, &v, sizeof(v)) != RKNN_SUCC) return "";
  snprintf(buf, sizeof(buf), "%s", v.drv_version);
  return buf;
}

}  // extern "C"
