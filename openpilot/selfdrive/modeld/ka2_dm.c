// KA2 full-graph driver monitoring. Only use pass-through for contiguous native FP16 tensors.
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "rknn_api.h"

typedef struct {
  rknn_context ctx;
  rknn_tensor_mem *inputs[2];
} DM;

void dm_close(DM *dm) {
  if (!dm) return;
  for (int i = 0; i < 2; ++i) {
    if (dm->inputs[i]) rknn_destroy_mem(dm->ctx, dm->inputs[i]);
  }
  if (dm->ctx) rknn_destroy(dm->ctx);
  free(dm);
}

static int bind_input(DM *dm, uint32_t index, const char *name, uint32_t count) {
  rknn_tensor_attr logical = {.index = index}, native = {.index = index};
  int rc = rknn_query(dm->ctx, RKNN_QUERY_INPUT_ATTR, &logical, sizeof(logical));
  if (rc) return rc;
  rc = rknn_query(dm->ctx, RKNN_QUERY_NATIVE_INPUT_ATTR, &native, sizeof(native));
  if (rc) return rc;
  if (strcmp(logical.name, name) || logical.type != RKNN_TENSOR_FLOAT16 ||
      logical.n_dims != 2 || logical.dims[0] != 1 || logical.dims[1] != count ||
      logical.n_elems != count || logical.size != count * sizeof(uint16_t) ||
      native.type != logical.type || native.fmt != logical.fmt || native.n_dims != logical.n_dims ||
      memcmp(native.dims, logical.dims, logical.n_dims * sizeof(uint32_t)) ||
      native.n_elems != count || native.size != logical.size || native.size_with_stride > native.size ||
      native.w_stride || native.h_stride) return -100 - (int)index;

  rknn_tensor_mem *mem = rknn_create_mem(dm->ctx, native.size);
  dm->inputs[index] = mem;
  if (!mem || !mem->virt_addr || mem->size < native.size) return RKNN_ERR_MALLOC_FAIL;
  native.pass_through = 1;
  return rknn_set_io_mem(dm->ctx, mem, &native);
}

int dm_open(const char *path, uint32_t image_count, uint32_t calib_count, uint32_t output_count, DM **result) {
  DM *dm = calloc(1, sizeof(DM));
  if (!dm) return RKNN_ERR_MALLOC_FAIL;
  int rc = rknn_init(&dm->ctx, (void *)path, 0, RKNN_FLAG_EXECUTE_FALLBACK_PRIOR_DEVICE_GPU, NULL);
  rknn_input_output_num io = {0};
  rknn_tensor_attr output = {0};
  if (!rc) rc = rknn_set_core_mask(dm->ctx, RKNN_NPU_CORE_0_1_2);
  if (!rc) rc = rknn_query(dm->ctx, RKNN_QUERY_IN_OUT_NUM, &io, sizeof(io));
  if (!rc && (io.n_input != 2 || io.n_output != 1)) rc = -102;
  if (!rc) rc = rknn_query(dm->ctx, RKNN_QUERY_OUTPUT_ATTR, &output, sizeof(output));
  if (!rc && (strcmp(output.name, "outputs") || output.n_dims != 2 ||
              output.dims[0] != 1 || output.dims[1] != output_count || output.n_elems != output_count)) rc = -103;
  if (!rc) rc = bind_input(dm, 0, "input_img", image_count);
  if (!rc) rc = bind_input(dm, 1, "calib", calib_count);
  if (rc) {
    dm_close(dm);
    return rc;
  }
  *result = dm;
  return 0;
}

void *dm_input(DM *dm, unsigned index) {
  return index < 2 ? dm->inputs[index]->virt_addr : NULL;
}

int dm_run(DM *dm, float *dest, uint32_t bytes, int64_t *duration_us) {
  for (int i = 0; i < 2; ++i) {
    int rc = rknn_mem_sync(dm->ctx, dm->inputs[i], RKNN_MEMORY_SYNC_TO_DEVICE);
    if (rc) return rc;
  }
  int rc = rknn_run(dm->ctx, NULL);
  if (rc) return rc;
  rknn_output out = {.want_float = 1, .is_prealloc = 1, .buf = dest, .size = bytes};
  rc = rknn_outputs_get(dm->ctx, 1, &out, NULL);
  if (rc) return rc;
  rc = rknn_outputs_release(dm->ctx, 1, &out);
  if (rc) return rc;
  rknn_perf_run perf = {0};
  *duration_us = rknn_query(dm->ctx, RKNN_QUERY_PERF_RUN, &perf, sizeof(perf)) ? 0 : perf.run_duration;
  return 0;
}
