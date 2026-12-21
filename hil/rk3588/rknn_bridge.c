#include <stdlib.h>
#include <string.h>

#include "rknn_api.h"
typedef struct {
  rknn_context ctx;
  rknn_input_output_num io;
  rknn_tensor_attr in[16], out[16];
} Model;
void* model_open(const char* path, unsigned ni, unsigned no, const size_t* ins,
                 const size_t* outs) {
  Model* m = calloc(1, sizeof(*m));
  if (!m) return NULL;
  if (rknn_init(&m->ctx, (void*)path, 0, 0, NULL) != 0) {
    free(m);
    return NULL;
  }
  const char* mask = getenv("V20_RKNN_CORE_MASK");
  if (strstr(path, "stark_transformer")) {
    const char* specific = getenv("V20_RKNN_TRANSFORMER_CORE_MASK");
    if (specific) mask = specific;
  }
  if (mask && rknn_set_core_mask(m->ctx, (rknn_core_mask)atoi(mask)) != 0)
    goto fail;
  if (rknn_query(m->ctx, RKNN_QUERY_IN_OUT_NUM, &m->io, sizeof(m->io)) ||
      m->io.n_input != ni || m->io.n_output != no || m->io.n_input > 16 ||
      m->io.n_output > 16)
    goto fail;
  for (unsigned i = 0; i < m->io.n_input; i++) {
    m->in[i].index = i;
    if (rknn_query(m->ctx, RKNN_QUERY_INPUT_ATTR, &m->in[i],
                   sizeof(m->in[i])) ||
        m->in[i].n_elems != ins[i])
      goto fail;
  }
  for (unsigned i = 0; i < m->io.n_output; i++) {
    m->out[i].index = i;
    if (rknn_query(m->ctx, RKNN_QUERY_OUTPUT_ATTR, &m->out[i],
                   sizeof(m->out[i])) ||
        m->out[i].n_elems != outs[i])
      goto fail;
  }
  return m;
fail:
  rknn_destroy(m->ctx);
  free(m);
  return NULL;
}
int model_run(void* handle, void** buf, void** dst) {
  Model* m = handle;
  rknn_input inputs[16] = {0};
  rknn_output outputs[16] = {0};
  for (unsigned i = 0; i < m->io.n_input; i++) {
    inputs[i].index = i;
    inputs[i].buf = buf[i];
    inputs[i].size = m->in[i].n_elems * sizeof(float);
    inputs[i].type = RKNN_TENSOR_FLOAT32;
    inputs[i].fmt = m->in[i].fmt;
  }
  for (unsigned i = 0; i < m->io.n_output; i++) {
    outputs[i].index = i;
    outputs[i].want_float = 1;
  }
  int code;
  if ((code = rknn_inputs_set(m->ctx, m->io.n_input, inputs)) ||
      (code = rknn_run(m->ctx, NULL)) ||
      (code = rknn_outputs_get(m->ctx, m->io.n_output, outputs, NULL)))
    return code;
  for (unsigned i = 0; i < m->io.n_output; i++) {
    if (outputs[i].size != m->out[i].n_elems * sizeof(float)) {
      code = -100;
      break;
    }
    memcpy(dst[i], outputs[i].buf, outputs[i].size);
  }
  rknn_outputs_release(m->ctx, m->io.n_output, outputs);
  return code;
}
void model_close(void* handle) {
  Model* m = handle;
  if (m) {
    rknn_destroy(m->ctx);
    free(m);
  }
}
