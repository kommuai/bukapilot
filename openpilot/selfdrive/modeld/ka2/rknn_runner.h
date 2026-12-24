#pragma once
// capa 1 (KA2): interfaz C del corredor de modelos en el NPU (ver rknn_runner.cc)
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// core_mask: 0 = automatico, 1/2/4 = un nucleo, 3 = nucleos 0+1, 7 = los tres
void *rkr_open(const char *path, int core_mask);
void rkr_close(void *h);
int rkr_num_inputs(void *h);
int rkr_num_outputs(void *h);
int rkr_input_elems(void *h, int i);
int rkr_output_elems(void *h, int i);
const char *rkr_input_name(void *h, int i);
const char *rkr_output_name(void *h, int i);
int rkr_input_fmt(void *h, int i);
void rkr_set_u8(void *h, int i, const uint8_t *src);   // entrada NCHW uint8
void rkr_set_f32(void *h, int i, const float *src);    // entrada NCHW float32
void rkr_set_u8_lut(void *h, int i, const uint8_t *src, const uint16_t *lut_f16);  // uint8 -> tabla de 256 float16
void rkr_bind_output(void *h, int i, float *dst);      // la salida i se escribe ahi (float32)
int rkr_run(void *h);                                  // 0 = bien
int64_t rkr_last_run_us(void *h);                      // tiempo del NPU de la ultima corrida
void rkr_last_times(void *h, double *set_ms, double *run_ms, double *get_ms);  // desglose de la ultima corrida
const char *rkr_driver_version(void *h);
// imagen de camara NV12 -> entrada del modelo 1.0 (6x128x256 uint8), igual que compile_warp.py
void rkr_warp_nv12(const uint8_t *frame, int cam_w, int cam_h, int stride, int uv_offset,
                   const float *M_inv, uint8_t *out);
// monitoreo del conductor: luma 1440x960 (borde 16) ya reordenada en (16, 240, 360) uint8
void rkr_warp_dm(const uint8_t *frame, int cam_w, int cam_h, int stride, const float *M_inv, uint8_t *out);

#ifdef __cplusplus
}
#endif
