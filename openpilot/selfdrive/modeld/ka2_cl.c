// Reuse buffer-backed OpenCL views for the fixed KA2 driving graph.
// Each cache reference keeps both its image and the backing buffer alive.
#define CL_TARGET_OPENCL_VERSION 120
#include <CL/cl.h>
#include <stdbool.h>

typedef struct {
  cl_context context;
  cl_mem_flags flags;
  cl_image_format format;
  cl_image_desc desc;
  cl_mem image;
} ImageView;

// The model loop runs on one thread. Bound memory even if the graph changes.
static _Thread_local ImageView views[512];
static _Thread_local unsigned count;
static _Thread_local bool enabled;

static bool matches(const ImageView *v, cl_context ctx, cl_mem_flags flags,
                    const cl_image_format *fmt, const cl_image_desc *d) {
  return v->desc.buffer == d->buffer && v->context == ctx && v->flags == flags &&
         v->format.image_channel_order == fmt->image_channel_order &&
         v->format.image_channel_data_type == fmt->image_channel_data_type &&
         v->desc.image_type == d->image_type && v->desc.image_width == d->image_width &&
         v->desc.image_height == d->image_height && v->desc.image_depth == d->image_depth &&
         v->desc.image_array_size == d->image_array_size && v->desc.image_row_pitch == d->image_row_pitch &&
         v->desc.image_slice_pitch == d->image_slice_pitch && v->desc.num_mip_levels == d->num_mip_levels &&
         v->desc.num_samples == d->num_samples;
}

cl_mem ka2_create_image(cl_context ctx, cl_mem_flags flags, const cl_image_format *fmt,
                        const cl_image_desc *desc, void *host, cl_int *status) {
  if (!enabled || !fmt || !desc || host || desc->image_type != CL_MEM_OBJECT_IMAGE2D || !desc->buffer) {
    return clCreateImage(ctx, flags, fmt, desc, host, status);
  }

  for (unsigned i = 0; i < count; ++i) {
    if (matches(&views[i], ctx, flags, fmt, desc)) {
      // Tinygrad releases the caller's reference after enqueueing the kernel.
      cl_int rc = clRetainMemObject(views[i].image);
      if (status) *status = rc;
      return rc == CL_SUCCESS ? views[i].image : NULL;
    }
  }
  cl_mem image = clCreateImage(ctx, flags, fmt, desc, host, status);
  if (image && count < sizeof(views) / sizeof(views[0]) && clRetainMemObject(image) == CL_SUCCESS) {
    views[count++] = (ImageView){ctx, flags, *fmt, *desc, image};
  }
  return image;
}

void ka2_cache_enable(int on) { enabled = on != 0; }

void ka2_cache_clear(void) {
  enabled = false;
  while (count) clReleaseMemObject(views[--count].image);
}
