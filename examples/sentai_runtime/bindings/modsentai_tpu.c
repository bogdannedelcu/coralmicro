// ============== sentai.tpu — EdgeTPU inference ==============
// This file is #include'd from modsentai.c — do NOT compile separately.

// sentai.tpu.invoke() -> int (inference time in ms, -1 if not ready, -2 if invoke failed)
static mp_obj_t mod_sentai_invoke(void) {
    int result = sentai_tpu_invoke();
    return mp_obj_new_int(result);
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_invoke_obj, mod_sentai_invoke);

// sentai.tpu.ready() -> bool
static mp_obj_t mod_sentai_is_ready(void) {
    return mp_obj_new_bool(sentai_tpu_is_ready());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_is_ready_obj, mod_sentai_is_ready);

// sentai.tpu.recover() -> int (0 ok) — s240: PMIC power-cycle the wedged
// EdgeTPU + re-enumerate + reload the last model, WITHOUT reflashing the M7.
// Stop the detection pipeline first (pipeline.stop()).
extern int sentai_tpu_recover(void);
static mp_obj_t mod_sentai_tpu_recover(void) {
    return mp_obj_new_int(sentai_tpu_recover());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_tpu_recover_obj, mod_sentai_tpu_recover);

// sentai.tpu.set_mode(n) -> int (0 ok) — set Edge TPU clock at runtime:
// 0=kLow(63MHz) 1=kMedium(125) 2=kHigh(250) 3=kMax(500).  Re-opens the device
// and reloads the current model.  Stop the detection pipeline first.  applsci
// energy paper WS0 (transfer-bound test).
extern int sentai_tpu_set_mode(int mode);
static mp_obj_t mod_sentai_tpu_set_mode(mp_obj_t mode_obj) {
    return mp_obj_new_int(sentai_tpu_set_mode(mp_obj_get_int(mode_obj)));
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_sentai_tpu_set_mode_obj, mod_sentai_tpu_set_mode);

// sentai.tpu.num_outputs() -> int
static mp_obj_t mod_sentai_num_outputs(void) {
    return mp_obj_new_int(sentai_tpu_num_outputs());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_num_outputs_obj, mod_sentai_num_outputs);

// sentai.tpu.output_size(idx) -> int (bytes)
static mp_obj_t mod_sentai_output_size(mp_obj_t idx_obj) {
    int idx = mp_obj_get_int(idx_obj);
    return mp_obj_new_int(sentai_tpu_get_output_size(idx));
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_sentai_output_size_obj, mod_sentai_output_size);

// sentai.tpu.output(idx) -> bytes (raw tensor data, integers)
static mp_obj_t mod_sentai_get_output(mp_obj_t idx_obj) {
    int idx = mp_obj_get_int(idx_obj);
    int size = sentai_tpu_get_output_size(idx);
    const void* data = sentai_tpu_get_output_data(idx);
    if (!data || size <= 0) {
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("no output"));
    }
    return mp_obj_new_bytes((const byte*)data, size);
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_sentai_get_output_obj, mod_sentai_get_output);

// sentai.tpu.output_dims(idx) -> tuple (dim0, dim1, ...)
static mp_obj_t mod_sentai_output_dims(mp_obj_t idx_obj) {
    int idx = mp_obj_get_int(idx_obj);
    int ndims = sentai_tpu_get_output_num_dims(idx);
    if (ndims < 0) ndims = 0;
    mp_obj_t items[8];
    if (ndims > 8) ndims = 8;
    for (int i = 0; i < ndims; i++) {
        items[i] = mp_obj_new_int(sentai_tpu_get_output_dim(idx, i));
    }
    return mp_obj_new_tuple(ndims, items);
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_sentai_output_dims_obj, mod_sentai_output_dims);

// sentai.tpu.output_type(idx) -> int (TfLiteType enum)
static mp_obj_t mod_sentai_output_type(mp_obj_t idx_obj) {
    int idx = mp_obj_get_int(idx_obj);
    return mp_obj_new_int(sentai_tpu_get_output_type(idx));
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_sentai_output_type_obj, mod_sentai_output_type);

// sentai.tpu.row(output_idx, row) -> tuple of ints
// For tensor shape [1, 1344, 5]: row(0, 42) returns (v0, v1, v2, v3, v4)
// Handles int8 sign extension automatically.
static mp_obj_t mod_sentai_get_row(mp_obj_t oidx_obj, mp_obj_t row_obj) {
    int oidx = mp_obj_get_int(oidx_obj);
    int row = mp_obj_get_int(row_obj);
    int ndims = sentai_tpu_get_output_num_dims(oidx);
    int type = sentai_tpu_get_output_type(oidx);
    const uint8_t* data = (const uint8_t*)sentai_tpu_get_output_data(oidx);
    if (!data || ndims < 2) {
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("no output"));
    }
    // Last dimension = number of columns per row
    int cols = sentai_tpu_get_output_dim(oidx, ndims - 1);
    int total_bytes = sentai_tpu_get_output_size(oidx);
    if (row < 0 || cols <= 0 || total_bytes <= 0) {
        mp_raise_msg(&mp_type_IndexError, MP_ERROR_TEXT("row OOB"));
    }

    // Element size based on type
    uint64_t elem_size = 1u;
    if (type == 1 || type == 2) elem_size = 4u; // float32 / int32

    uint64_t row_bytes = (uint64_t)cols * elem_size;
    uint64_t byte_offset = (uint64_t)row * row_bytes;
    if (byte_offset > (uint64_t)total_bytes ||
        row_bytes > (uint64_t)total_bytes - byte_offset) {
        mp_raise_msg(&mp_type_IndexError, MP_ERROR_TEXT("row OOB"));
    }

    mp_obj_t items[64];
    int out_cols = (cols > 64) ? 64 : cols;

    if (type == 1) {
        const float* p = (const float*)(data + byte_offset);
        for (int i = 0; i < out_cols; i++) items[i] = mp_obj_new_float(p[i]);
    } else if (type == 9) {
        // int8 - sign extend
        const int8_t* p = (const int8_t*)(data + byte_offset);
        for (int i = 0; i < out_cols; i++) items[i] = mp_obj_new_int(p[i]);
    } else if (type == 2) {
        // int32
        const int32_t* p = (const int32_t*)(data + byte_offset);
        for (int i = 0; i < out_cols; i++) items[i] = mp_obj_new_int(p[i]);
    } else {
        // uint8 (type 3) or other
        const uint8_t* p = data + byte_offset;
        for (int i = 0; i < out_cols; i++) items[i] = mp_obj_new_int(p[i]);
    }
    return mp_obj_new_tuple(out_cols, items);
}
static MP_DEFINE_CONST_FUN_OBJ_2(mod_sentai_get_row_obj, mod_sentai_get_row);

// sentai.tpu.value(output_idx, flat_index) -> int
// Access a single value from the flat tensor array with proper type handling.
static mp_obj_t mod_sentai_get_value(mp_obj_t oidx_obj, mp_obj_t fi_obj) {
    int oidx = mp_obj_get_int(oidx_obj);
    int fi = mp_obj_get_int(fi_obj);
    int type = sentai_tpu_get_output_type(oidx);
    int total_bytes = sentai_tpu_get_output_size(oidx);
    const uint8_t* data = (const uint8_t*)sentai_tpu_get_output_data(oidx);
    if (!data) mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("no output"));
    if (fi < 0 || total_bytes <= 0) {
        mp_raise_msg(&mp_type_IndexError, MP_ERROR_TEXT("OOB"));
    }

    if (type == 1) {
        if ((uint64_t)fi * 4u + 4u > (uint64_t)total_bytes) {
            mp_raise_msg(&mp_type_IndexError, MP_ERROR_TEXT("OOB"));
        }
        return mp_obj_new_float(((const float*)data)[fi]);
    } else if (type == 9) {
        if ((uint64_t)fi >= (uint64_t)total_bytes) {
            mp_raise_msg(&mp_type_IndexError, MP_ERROR_TEXT("OOB"));
        }
        return mp_obj_new_int(((const int8_t*)data)[fi]);
    } else if (type == 2) {
        if ((uint64_t)fi * 4u + 4u > (uint64_t)total_bytes) {
            mp_raise_msg(&mp_type_IndexError, MP_ERROR_TEXT("OOB"));
        }
        return mp_obj_new_int(((const int32_t*)data)[fi]);
    } else {
        if ((uint64_t)fi >= (uint64_t)total_bytes) {
            mp_raise_msg(&mp_type_IndexError, MP_ERROR_TEXT("OOB"));
        }
        return mp_obj_new_int(data[fi]);
    }
}
static MP_DEFINE_CONST_FUN_OBJ_2(mod_sentai_get_value_obj, mod_sentai_get_value);

// sentai.tpu.input_quant() -> (scale, zero_point)
// Returns quantization params for the input tensor.
// scale is a float, zero_point is int.
// real_value = scale * (q - zero_point)
static mp_obj_t mod_sentai_input_quant(void) {
    float scale = 0;
    int32_t zp = 0;
    int rc = sentai_tpu_input_quant(&scale, &zp);
    if (rc != 0) {
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("model not loaded"));
    }
    mp_obj_t items[2] = {
        mp_obj_new_float(scale),
        mp_obj_new_int(zp),
    };
    return mp_obj_new_tuple(2, items);
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_input_quant_obj, mod_sentai_input_quant);

// sentai.tpu.output_quant(idx) -> (scale, zero_point)
// Returns quantization params for output tensor idx.
static mp_obj_t mod_sentai_output_quant(mp_obj_t idx_obj) {
    int idx = mp_obj_get_int(idx_obj);
    float scale = 0;
    int32_t zp = 0;
    int rc = sentai_tpu_output_quant(idx, &scale, &zp);
    if (rc != 0) {
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("invalid output idx"));
    }
    mp_obj_t items[2] = {
        mp_obj_new_float(scale),
        mp_obj_new_int(zp),
    };
    return mp_obj_new_tuple(2, items);
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_sentai_output_quant_obj, mod_sentai_output_quant);

// sentai.tpu.output_floats(idx) -> list of floats (dequantized)
// Returns output tensor idx as a list of float values.
// Automatically dequantizes int8/uint8 using scale and zero_point.
// For float32 tensors, returns values directly.
// Useful for feeding TPU features to AIfES for transfer learning.
static mp_obj_t mod_sentai_output_floats(mp_obj_t idx_obj) {
    int idx = mp_obj_get_int(idx_obj);
    int size = sentai_tpu_get_output_size(idx);
    int type = sentai_tpu_get_output_type(idx);
    const void* data = sentai_tpu_get_output_data(idx);
    
    if (!data || size <= 0) {
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("no output"));
    }
    
    float scale = 1.0f;
    int32_t zero_point = 0;
    int n_elements = 0;
    
    if (type == 1) {
        // float32 - no dequantization needed
        n_elements = size / 4;
    } else if (type == 9 || type == 3) {
        // int8 or uint8 - get quantization params
        sentai_tpu_output_quant(idx, &scale, &zero_point);
        n_elements = size;
    } else {
        mp_raise_msg(&mp_type_ValueError, MP_ERROR_TEXT("unsupported type"));
    }
    
    // Allocate list
    mp_obj_list_t *list = MP_OBJ_TO_PTR(mp_obj_new_list(n_elements, NULL));
    
    if (type == 1) {
        // float32
        const float* fdata = (const float*)data;
        for (int i = 0; i < n_elements; i++) {
            list->items[i] = mp_obj_new_float(fdata[i]);
        }
    } else if (type == 9) {
        // int8 - dequantize: real = scale * (q - zero_point)
        const int8_t* idata = (const int8_t*)data;
        for (int i = 0; i < n_elements; i++) {
            float val = scale * ((float)idata[i] - (float)zero_point);
            list->items[i] = mp_obj_new_float(val);
        }
    } else {
        // uint8 - dequantize
        const uint8_t* udata = (const uint8_t*)data;
        for (int i = 0; i < n_elements; i++) {
            float val = scale * ((float)udata[i] - (float)zero_point);
            list->items[i] = mp_obj_new_float(val);
        }
    }
    
    return MP_OBJ_FROM_PTR(list);
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_sentai_output_floats_obj, mod_sentai_output_floats);

// sentai.tpu.input_type() -> int (TfLiteType: 9=int8, 3=uint8, 1=float32)
static mp_obj_t mod_sentai_input_type(void) {
    return mp_obj_new_int(sentai_tpu_input_type());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_input_type_obj, mod_sentai_input_type);

// sentai.tpu.load(path) -> int  - Load a TFLite model from flash
static mp_obj_t mod_sentai_load_model(mp_obj_t path_obj) {
    _fs_check_usb();
    const char* path = mp_obj_str_get_str(path_obj);
    int rc = sentai_load_model(path);
    return mp_obj_new_int(rc);
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_sentai_load_model_obj, mod_sentai_load_model);

// sentai.tpu.load_image(path) -> int  - Load an image into input tensor
static mp_obj_t mod_sentai_load_image(mp_obj_t path_obj) {
    _fs_check_usb();
    const char* path = mp_obj_str_get_str(path_obj);
    int rc = sentai_load_image(path);
    return mp_obj_new_int(rc);
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_sentai_load_image_obj, mod_sentai_load_image);

// sentai.tpu.save_output(path) -> int  - Save all output tensors to CSV file
static mp_obj_t mod_sentai_save_output(mp_obj_t path_obj) {
    _fs_check_usb();
    const char* path = mp_obj_str_get_str(path_obj);
    int rc = sentai_save_output(path);
    return mp_obj_new_int(rc);
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_sentai_save_output_obj, mod_sentai_save_output);

// detect / draw / yolo_info MicroPython wrappers were retired in build
// #1100 (REPL exposes raw output bytes only; structured post-processing
// stays in C++).  The C-side functions `sentai_tpu_detect` /
// `sentai_tpu_draw` / `sentai_tpu_output_yolo_info` are still used by
// detection_task.cc internally — keeping them.  Removing the MP wrappers
// reclaims ~4 KB of ITCM/text and ~80 lines of dead Python-side glue.

// ============== sentai.tpu multi-slot API (Phase 1, 2026-04-28) ==============
extern int sentai_load_model_slot(int slot, const char* path);
extern int sentai_tpu_invoke_slot(int slot);
extern int sentai_tpu_invoke_slot_with_input(int slot, uint8_t* buf);
extern int sentai_tpu_slot_ready(int slot);
extern int sentai_tpu_slot_count(void);
extern int sentai_tpu_num_outputs_slot(int slot);
extern int sentai_tpu_get_output_size_slot(int slot, int idx);
extern const void* sentai_tpu_get_output_data_slot(int slot, int idx);
extern int sentai_tpu_set_input_slot(int slot, const uint8_t* data, int len);
extern uint32_t sentai_tpu_output_hash_slot(int slot);
extern int sentai_tpu_get_output_num_dims_slot(int slot, int idx);
extern int sentai_tpu_get_output_dim_slot(int slot, int idx, int dim);
extern int sentai_tpu_get_output_type_slot(int slot, int idx);
extern int sentai_tpu_output_quant_slot(int slot, int idx, float* scale, int32_t* zp);

static mp_obj_t mod_sentai_load_model_slot(mp_obj_t slot_obj, mp_obj_t path_obj) {
    _fs_check_usb();
    int slot = mp_obj_get_int(slot_obj);
    const char* path = mp_obj_str_get_str(path_obj);
    return mp_obj_new_int(sentai_load_model_slot(slot, path));
}
static MP_DEFINE_CONST_FUN_OBJ_2(mod_sentai_load_model_slot_obj, mod_sentai_load_model_slot);

static mp_obj_t mod_sentai_invoke_slot(mp_obj_t slot_obj) {
    return mp_obj_new_int(sentai_tpu_invoke_slot(mp_obj_get_int(slot_obj)));
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_sentai_invoke_slot_obj, mod_sentai_invoke_slot);

static mp_obj_t mod_sentai_slot_ready(mp_obj_t slot_obj) {
    return mp_obj_new_bool(sentai_tpu_slot_ready(mp_obj_get_int(slot_obj)));
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_sentai_slot_ready_obj, mod_sentai_slot_ready);

static mp_obj_t mod_sentai_slot_count(void) {
    return mp_obj_new_int(sentai_tpu_slot_count());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_slot_count_obj, mod_sentai_slot_count);

static mp_obj_t mod_sentai_set_input_slot(mp_obj_t slot_obj, mp_obj_t bytes_obj) {
    int slot = mp_obj_get_int(slot_obj);
    mp_buffer_info_t buf;
    mp_get_buffer_raise(bytes_obj, &buf, MP_BUFFER_READ);
    return mp_obj_new_int(sentai_tpu_set_input_slot(slot, (const uint8_t*)buf.buf, (int)buf.len));
}
static MP_DEFINE_CONST_FUN_OBJ_2(mod_sentai_set_input_slot_obj, mod_sentai_set_input_slot);

static mp_obj_t mod_sentai_output_hash(mp_obj_t slot_obj) {
    uint32_t h = sentai_tpu_output_hash_slot(mp_obj_get_int(slot_obj));
    return mp_obj_new_int_from_uint(h);
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_sentai_output_hash_obj, mod_sentai_output_hash);

static mp_obj_t mod_sentai_output_slot(mp_obj_t slot_obj, mp_obj_t idx_obj) {
    int slot = mp_obj_get_int(slot_obj);
    int idx  = mp_obj_get_int(idx_obj);
    int size = sentai_tpu_get_output_size_slot(slot, idx);
    if (size <= 0) return mp_const_none;
    const void* data = sentai_tpu_get_output_data_slot(slot, idx);
    if (!data) return mp_const_none;
    return mp_obj_new_bytes((const byte*)data, size);
}
static MP_DEFINE_CONST_FUN_OBJ_2(mod_sentai_output_slot_obj, mod_sentai_output_slot);

// Phase 2b raw introspection: per-slot output shape/type/quant.
// Lets a REPL caller iterate raw bytes without doing post-processing
// in MicroPython.  Real post-processing (NMS / classify / etc.)
// will live in C++ when needed.
static mp_obj_t mod_sentai_output_size_slot(mp_obj_t slot_obj, mp_obj_t idx_obj) {
    return mp_obj_new_int(sentai_tpu_get_output_size_slot(
        mp_obj_get_int(slot_obj), mp_obj_get_int(idx_obj)));
}
static MP_DEFINE_CONST_FUN_OBJ_2(mod_sentai_output_size_slot_obj, mod_sentai_output_size_slot);

static mp_obj_t mod_sentai_output_dims_slot(mp_obj_t slot_obj, mp_obj_t idx_obj) {
    int slot = mp_obj_get_int(slot_obj);
    int idx  = mp_obj_get_int(idx_obj);
    int n = sentai_tpu_get_output_num_dims_slot(slot, idx);
    if (n <= 0) return mp_obj_new_tuple(0, NULL);
    if (n > 8) n = 8;
    mp_obj_t items[8];
    for (int i = 0; i < n; i++) {
        items[i] = mp_obj_new_int(sentai_tpu_get_output_dim_slot(slot, idx, i));
    }
    return mp_obj_new_tuple(n, items);
}
static MP_DEFINE_CONST_FUN_OBJ_2(mod_sentai_output_dims_slot_obj, mod_sentai_output_dims_slot);

static mp_obj_t mod_sentai_output_type_slot(mp_obj_t slot_obj, mp_obj_t idx_obj) {
    return mp_obj_new_int(sentai_tpu_get_output_type_slot(
        mp_obj_get_int(slot_obj), mp_obj_get_int(idx_obj)));
}
static MP_DEFINE_CONST_FUN_OBJ_2(mod_sentai_output_type_slot_obj, mod_sentai_output_type_slot);

static mp_obj_t mod_sentai_output_quant_slot(mp_obj_t slot_obj, mp_obj_t idx_obj) {
    float scale = 0;
    int32_t zp = 0;
    int rc = sentai_tpu_output_quant_slot(
        mp_obj_get_int(slot_obj), mp_obj_get_int(idx_obj), &scale, &zp);
    if (rc != 0) return mp_const_none;
    mp_obj_t items[2] = { mp_obj_new_float(scale), mp_obj_new_int(zp) };
    return mp_obj_new_tuple(2, items);
}
static MP_DEFINE_CONST_FUN_OBJ_2(mod_sentai_output_quant_slot_obj, mod_sentai_output_quant_slot);

static mp_obj_t mod_sentai_num_outputs_slot(mp_obj_t slot_obj) {
    return mp_obj_new_int(sentai_tpu_num_outputs_slot(mp_obj_get_int(slot_obj)));
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_sentai_num_outputs_slot_obj, mod_sentai_num_outputs_slot);

// sentai.tpu.dump_eps() — print the USB endpoint descriptor table that
// was observed during EdgeTPU enumeration.  Safe from Python because the
// underlying printer is just printf in task context.  Useful when testing
// multi_ep firmware: lets us see how many bulk endpoints the TPU
// advertised and what their numbers/directions are.
extern void sentai_usb_edgetpu_dump_eps(void);
static mp_obj_t mod_sentai_tpu_dump_eps(void) {
    sentai_usb_edgetpu_dump_eps();
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_tpu_dump_eps_obj, mod_sentai_tpu_dump_eps);

extern void sentai_tpu_urb_stats_reset(void);
extern uint32_t sentai_tpu_urb_cycle_hz(void);
extern uint32_t sentai_tpu_urb_stats(uint64_t* out, uint32_t max_words);
extern uint32_t sentai_tpu_chunk_size_get(void);
extern void sentai_tpu_chunk_size_set(uint32_t n);
extern uint32_t sentai_tpu_urb_timeout_ms_get(void);
extern void sentai_tpu_urb_timeout_ms_set(uint32_t n);
extern int sentai_tpu_zero_copy_input_get(void);
extern void sentai_tpu_zero_copy_input_set(int enabled);
extern int sentai_tpu_async_input_get(void);
extern void sentai_tpu_async_input_set(int enabled);
extern int sentai_tpu_multi_ep_routing_get(void);
extern void sentai_tpu_multi_ep_routing_set(int enabled);
extern int sentai_tpu_desc_cache_get(void);
extern void sentai_tpu_desc_cache_set(int enabled);
extern void sentai_tpu_desc_cache_stats_reset(void);
extern uint32_t sentai_tpu_desc_cache_stats(uint32_t* out, uint32_t max_words);

// sentai.tpu.urb_stats([reset]) -> (cycle_hz, rows)
// rows order: instructions, input, parameters, output, event, unknown.
// each row: calls, callbacks, bytes_req, bytes_done, submit_cyc,
// callback_cyc, wait_cyc, errors, timeouts, submit_fail,
// submit_us, callback_us, wait_us.
static mp_obj_t mod_sentai_tpu_urb_stats(size_t n_args,
                                         const mp_obj_t* args) {
    if (n_args > 0 && mp_obj_is_true(args[0])) {
        sentai_tpu_urb_stats_reset();
    }
    enum { kRows = 6, kFields = 13, kWords = kRows * kFields };
    uint64_t values[kWords] = {0};
    uint32_t n = sentai_tpu_urb_stats(values, kWords);
    if (n > kWords) n = kWords;

    mp_obj_t rows[kRows];
    for (int r = 0; r < kRows; ++r) {
        mp_obj_t fields[kFields];
        for (int f = 0; f < kFields; ++f) {
            int idx = r * kFields + f;
            fields[f] = (idx < (int)n)
                            ? mp_obj_new_int_from_ull((unsigned long long)values[idx])
                            : mp_obj_new_int(0);
        }
        rows[r] = mp_obj_new_tuple(kFields, fields);
    }

    mp_obj_t out[2] = {
        mp_obj_new_int_from_uint(sentai_tpu_urb_cycle_hz()),
        mp_obj_new_tuple(kRows, rows),
    };
    return mp_obj_new_tuple(2, out);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(
    mod_sentai_tpu_urb_stats_obj, 0, 1, mod_sentai_tpu_urb_stats);

// sentai.tpu.chunk_size([bytes]) -> bytes
static mp_obj_t mod_sentai_tpu_chunk_size(size_t n_args,
                                          const mp_obj_t* args) {
    if (n_args > 0) {
        sentai_tpu_chunk_size_set((uint32_t)mp_obj_get_int(args[0]));
    }
    return mp_obj_new_int_from_uint(sentai_tpu_chunk_size_get());
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(
    mod_sentai_tpu_chunk_size_obj, 0, 1, mod_sentai_tpu_chunk_size);

// sentai.tpu.urb_sync_stats() -> dict  (OP-S10-W24-T6 diagnosability)
// Synchronous-URB counters from edgetpu_driver.cc: completions entered /
// semaphore gives / stale (orphaned-URB completions ignored by the sequence
// token) / waits that timed out / waits that succeeded.  stale > 0 means a
// timed-out URB completed later and was contained; take_failed counts the
// 0B6x-class frame drops.
extern volatile uint32_t g_sentai_tpu_lambda_entered, g_sentai_tpu_lambda_gave,
    g_sentai_tpu_stale_completions, g_sentai_tpu_take_failed,
    g_sentai_tpu_take_succeeded;
static mp_obj_t mod_sentai_tpu_urb_sync_stats(void) {
    mp_obj_t d = mp_obj_new_dict(0);
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_entered),
                      mp_obj_new_int_from_uint(g_sentai_tpu_lambda_entered));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_gave),
                      mp_obj_new_int_from_uint(g_sentai_tpu_lambda_gave));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_stale),
                      mp_obj_new_int_from_uint(g_sentai_tpu_stale_completions));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_take_failed),
                      mp_obj_new_int_from_uint(g_sentai_tpu_take_failed));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_take_ok),
                      mp_obj_new_int_from_uint(g_sentai_tpu_take_succeeded));
    {
        extern volatile uint32_t g_sentai_tpu_csr_timeouts, g_sentai_tpu_csr_mutex_timeouts;
        mp_obj_dict_store(d, mp_obj_new_str("csr_timeouts", 12),
                          mp_obj_new_int_from_uint(g_sentai_tpu_csr_timeouts));
        mp_obj_dict_store(d, mp_obj_new_str("csr_mutex_timeouts", 18),
                          mp_obj_new_int_from_uint(g_sentai_tpu_csr_mutex_timeouts));
    }
    {   // W24-T9 wedge evidence: desync latch, USB attach/detach, per-tag
        // worst-case URB wait (us; tags: instr, input, params, output, event,
        // unknown) and the ring of slow/failed URBs as tuples
        // (seq, kind 1=slow 2=timeout 3=error 4=submit_fail, tag, bytes,
        //  wait_us, usb_status, t_us).
        extern volatile uint32_t g_sentai_tpu_desync_pending, g_sentai_tpu_desync_count;
        extern volatile uint32_t g_sentai_tpu_usb_attach, g_sentai_tpu_usb_detach;
        extern uint32_t sentai_tpu_urb_events(uint32_t* out, uint32_t max_events);
        extern void sentai_tpu_urb_max_wait(uint32_t* out, uint32_t max_tags);
        mp_obj_dict_store(d, mp_obj_new_str("desync_pending", 14),
                          mp_obj_new_int_from_uint(g_sentai_tpu_desync_pending));
        mp_obj_dict_store(d, mp_obj_new_str("desync_count", 12),
                          mp_obj_new_int_from_uint(g_sentai_tpu_desync_count));
        mp_obj_dict_store(d, mp_obj_new_str("usb_attach", 10),
                          mp_obj_new_int_from_uint(g_sentai_tpu_usb_attach));
        mp_obj_dict_store(d, mp_obj_new_str("usb_detach", 10),
                          mp_obj_new_int_from_uint(g_sentai_tpu_usb_detach));
        uint32_t mw[6] = {0};
        sentai_tpu_urb_max_wait(mw, 6);
        mp_obj_t mwt[6];
        for (int i = 0; i < 6; ++i) mwt[i] = mp_obj_new_int_from_uint(mw[i]);
        mp_obj_dict_store(d, mp_obj_new_str("max_wait_us", 11), mp_obj_new_tuple(6, mwt));
        // events: (seq, kind, tag, bytes, wait_us, usb_status, t_us, bytes_done)
        uint32_t ev[8 * 8] = {0};
        uint32_t n = sentai_tpu_urb_events(ev, 8);
        mp_obj_t rows[8];
        for (uint32_t r = 0; r < n; ++r) {
            mp_obj_t f[8];
            for (int k = 0; k < 8; ++k) f[k] = mp_obj_new_int_from_uint(ev[r * 8 + k]);
            rows[r] = mp_obj_new_tuple(8, f);
        }
        mp_obj_dict_store(d, mp_obj_new_str("events", 6), mp_obj_new_list(n, rows));
        // ehci (SDK patch 0006): (xacterr, babble, buffer_err, missed_uf,
        // halted_only, total, last_qtd_status, last_sofar, last_len, last_t_us)
        extern void sentai_tpu_ehci_err_stats(uint32_t* out, uint32_t max_words);
        uint32_t eh[10] = {0};
        sentai_tpu_ehci_err_stats(eh, 10);
        mp_obj_t eht[10];
        for (int k = 0; k < 10; ++k) eht[k] = mp_obj_new_int_from_uint(eh[k]);
        mp_obj_dict_store(d, mp_obj_new_str("ehci", 4), mp_obj_new_tuple(10, eht));
    }
    return d;
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_tpu_urb_sync_stats_obj,
                                 mod_sentai_tpu_urb_sync_stats);

// sentai.tpu.urb_timeout_ms([ms]) -> ms
static mp_obj_t mod_sentai_tpu_urb_timeout_ms(size_t n_args,
                                              const mp_obj_t* args) {
    if (n_args > 0) {
        sentai_tpu_urb_timeout_ms_set((uint32_t)mp_obj_get_int(args[0]));
    }
    return mp_obj_new_int_from_uint(sentai_tpu_urb_timeout_ms_get());
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(
    mod_sentai_tpu_urb_timeout_ms_obj, 0, 1, mod_sentai_tpu_urb_timeout_ms);

// sentai.tpu.trace([on]) -> bool
// Toggle per-invoke TPU trace: prints each DMA hint (param/instr/input/output
// name + size) and each bulk-IN chunk outcome (S=submit, D=done, T=timeout,
// s=short, e=submit-err) to dmesg. Used to debug output-readback stalls.
extern void sentai_tpu_trace_set(int on);
extern int  sentai_tpu_trace_get(void);
static mp_obj_t mod_sentai_tpu_trace(size_t n_args, const mp_obj_t* args) {
    if (n_args > 0) {
        sentai_tpu_trace_set(mp_obj_is_true(args[0]) ? 1 : 0);
    }
    return mp_obj_new_bool(sentai_tpu_trace_get());
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(
    mod_sentai_tpu_trace_obj, 0, 1, mod_sentai_tpu_trace);

// sentai.tpu.csr_errors() -> None
// Dump TPU HIB error-status + scalar-core run-status CSRs to dmesg. Call right
// after a failed invoke to see whether the TPU latched a hardware fault.
extern void sentai_tpu_csr_errors(void);
static mp_obj_t mod_sentai_tpu_csr_errors(void) {
    sentai_tpu_csr_errors();
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_tpu_csr_errors_obj,
                                 mod_sentai_tpu_csr_errors);

// sentai.tpu.zero_copy_input([enabled]) -> bool
static mp_obj_t mod_sentai_tpu_zero_copy_input(size_t n_args,
                                               const mp_obj_t* args) {
    if (n_args > 0) {
        sentai_tpu_zero_copy_input_set(mp_obj_is_true(args[0]) ? 1 : 0);
    }
    return mp_obj_new_bool(sentai_tpu_zero_copy_input_get());
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(
    mod_sentai_tpu_zero_copy_input_obj, 0, 1,
    mod_sentai_tpu_zero_copy_input);

// sentai.tpu.async_input([enabled]) -> bool
static mp_obj_t mod_sentai_tpu_async_input(size_t n_args,
                                           const mp_obj_t* args) {
    if (n_args > 0) {
        sentai_tpu_async_input_set(mp_obj_is_true(args[0]) ? 1 : 0);
    }
    return mp_obj_new_bool(sentai_tpu_async_input_get());
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(
    mod_sentai_tpu_async_input_obj, 0, 1, mod_sentai_tpu_async_input);

// sentai.tpu.multi_ep_routing([enabled]) -> bool
static mp_obj_t mod_sentai_tpu_multi_ep_routing(size_t n_args,
                                                const mp_obj_t* args) {
    if (n_args > 0) {
        sentai_tpu_multi_ep_routing_set(mp_obj_is_true(args[0]) ? 1 : 0);
    }
    return mp_obj_new_bool(sentai_tpu_multi_ep_routing_get());
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(
    mod_sentai_tpu_multi_ep_routing_obj, 0, 1,
    mod_sentai_tpu_multi_ep_routing);

// sentai.tpu.desc_cache([enabled]) -> bool
static mp_obj_t mod_sentai_tpu_desc_cache(size_t n_args,
                                          const mp_obj_t* args) {
    if (n_args > 0) {
        sentai_tpu_desc_cache_set(mp_obj_is_true(args[0]) ? 1 : 0);
    }
    return mp_obj_new_bool(sentai_tpu_desc_cache_get());
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(
    mod_sentai_tpu_desc_cache_obj, 0, 1, mod_sentai_tpu_desc_cache);

// sentai.tpu.desc_cache_stats([reset]) -> (enabled, sent_params, sent_ins,
// skip_params, skip_ins)
static mp_obj_t mod_sentai_tpu_desc_cache_stats(size_t n_args,
                                                const mp_obj_t* args) {
    if (n_args > 0 && mp_obj_is_true(args[0])) {
        sentai_tpu_desc_cache_stats_reset();
    }
    uint32_t values[5] = {0};
    uint32_t n = sentai_tpu_desc_cache_stats(values, 5);
    if (n > 5) n = 5;
    mp_obj_t out[5];
    for (uint32_t i = 0; i < n; ++i) {
        out[i] = mp_obj_new_int_from_uint(values[i]);
    }
    return mp_obj_new_tuple(n, out);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(
    mod_sentai_tpu_desc_cache_stats_obj, 0, 1,
    mod_sentai_tpu_desc_cache_stats);

// EXP-s274 / OP-S10-W24-T13: instructions once (scalar-core loop).
extern int sentai_tpu_loop_arm(const uint8_t* prog, uint32_t size, int n);
extern int sentai_tpu_loop_arm_inplace(uint32_t size, int n);
extern uint8_t* sentai_tpu_loop_buffer(uint32_t* cap);
extern uint32_t sentai_tpu_loop_stats(uint32_t* out, uint32_t max_words, int reset);
extern int sentai_fs_size(const char* path);
extern int sentai_fs_read(const char* path, uint8_t* buf, int max_size);
extern int  sentai_fs_lock(void);
extern void sentai_fs_unlock(void);

// sentai.tpu.loop()            -> stats tuple (n, size, batches, frames,
//                                 ins_kb_skipped, events_skipped, disarms,
//                                 dirty, k, last_fail_code)
// sentai.tpu.loop(0)           -> 0, or 1 if a batch was in flight (disarmed)
// sentai.tpu.loop(path, n)     -> 0 armed | -2 bad size | -3 batch in flight
//                                 | -4 file missing | -5 read error | -6 fs busy
// sentai.tpu.loop(-1)          -> stats tuple, counters reset
static mp_obj_t mod_sentai_tpu_loop(size_t n_args, const mp_obj_t* args) {
    if (n_args == 2) {
        const char* path = mp_obj_str_get_str(args[0]);
        int n = mp_obj_get_int(args[1]);
        uint32_t cap = 0;
        uint8_t* buf = sentai_tpu_loop_buffer(&cap);
        int size = sentai_fs_size(path);
        if (size <= 0) return mp_obj_new_int(-4);
        if ((uint32_t)size > cap) return mp_obj_new_int(-2);
        if (!sentai_fs_lock()) return mp_obj_new_int(-6);
        int got = sentai_fs_read(path, buf, size);
        sentai_fs_unlock();
        if (got != size) return mp_obj_new_int(-5);
        return mp_obj_new_int(sentai_tpu_loop_arm_inplace((uint32_t)size, n));
    }
    int reset = 0;
    if (n_args == 1) {
        int v = mp_obj_get_int(args[0]);
        if (v >= 0) return mp_obj_new_int(sentai_tpu_loop_arm(NULL, 0, 0));
        reset = 1;
    }
    uint32_t vals[10] = {0};
    uint32_t n = sentai_tpu_loop_stats(vals, 10, reset);
    mp_obj_t out[10];
    for (uint32_t i = 0; i < n; ++i) out[i] = mp_obj_new_int_from_uint(vals[i]);
    return mp_obj_new_tuple(n, out);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(
    mod_sentai_tpu_loop_obj, 0, 2, mod_sentai_tpu_loop);

#if SENTAI_EMU_TPU_HOST_BRIDGE
extern int sentai_tpu_load_image_mem(const char* path, int stream_to_host);
extern uint32_t sentai_tpu_image_mem_size(void);
extern int sentai_tpu_bridge_stats(uint32_t* out, int max_words);
extern int sentai_tpu_start(void);
extern int sentai_tpu_stop(void);
extern int sentai_tpu_fps_invoke(int runs, uint32_t out[6]);
extern int sentai_tpu_fps(int runs, uint32_t out[6]);

static mp_obj_t mod_sentai_load_image_mem(size_t n_args,
                                          const mp_obj_t* args) {
    _fs_check_usb();
    size_t path_len = 0;
    const char* path = mp_obj_str_get_data(args[0], &path_len);
    int stream_to_host = (n_args < 2) ? 1 : (mp_obj_is_true(args[1]) ? 1 : 0);
    if (path_len == 0) path = "";
    return mp_obj_new_int(sentai_tpu_load_image_mem(path, stream_to_host));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(
    mod_sentai_load_image_mem_obj, 1, 2, mod_sentai_load_image_mem);

static mp_obj_t mod_sentai_image_mem_size(void) {
    return mp_obj_new_int_from_uint(sentai_tpu_image_mem_size());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_image_mem_size_obj,
                                 mod_sentai_image_mem_size);

static mp_obj_t mod_sentai_tpu_stats(void) {
    uint32_t stats[28] = {0};
    int n = sentai_tpu_bridge_stats(stats, 28);
    if (n < 0) n = 0;
    if (n > 28) n = 28;
    mp_obj_t out[28];
    for (int i = 0; i < n; ++i) {
        out[i] = mp_obj_new_int_from_uint(stats[i]);
    }
    return mp_obj_new_tuple((size_t)n, out);
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_tpu_stats_obj,
                                 mod_sentai_tpu_stats);

static mp_obj_t mod_sentai_tpu_start(void) {
    return mp_obj_new_int(sentai_tpu_start());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_tpu_start_obj,
                                 mod_sentai_tpu_start);

static mp_obj_t mod_sentai_tpu_stop(void) {
    return mp_obj_new_int(sentai_tpu_stop());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_tpu_stop_obj,
                                 mod_sentai_tpu_stop);

static mp_obj_t mod_sentai_tpu_fps_invoke(size_t n_args,
                                          const mp_obj_t* args) {
    int runs = (n_args >= 1) ? mp_obj_get_int(args[0]) : 5;
    uint32_t values[6] = {0};
    (void)sentai_tpu_fps_invoke(runs, values);
    mp_obj_t out[6];
    for (int i = 0; i < 6; ++i) {
        out[i] = mp_obj_new_int_from_uint(values[i]);
    }
    return mp_obj_new_tuple(6, out);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(
    mod_sentai_tpu_fps_invoke_obj, 0, 1, mod_sentai_tpu_fps_invoke);

static mp_obj_t mod_sentai_tpu_fps(size_t n_args, const mp_obj_t* args) {
    int runs = (n_args >= 1) ? mp_obj_get_int(args[0]) : 5;
    uint32_t values[6] = {0};
    (void)sentai_tpu_fps(runs, values);
    mp_obj_t out[6];
    for (int i = 0; i < 6; ++i) {
        out[i] = mp_obj_new_int_from_uint(values[i]);
    }
    return mp_obj_new_tuple(6, out);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(
    mod_sentai_tpu_fps_obj, 0, 1, mod_sentai_tpu_fps);
#endif

// ---- module table ----

// sentai.tpu.detect(conf=0.5, iou=0.45, max_dets=50) -> list of (x1, y1, x2, y2, conf, class_id)
// EXP-s269 (W24-T23): run the firmware's YOLO decode + NMS (sentai_tpu_detect, the same
// post-processing InferTask uses) on the CURRENT output tensors, i.e. after tpu.invoke() on
// an input loaded with tpu.load_image().  Lets a host image be scored by the on-board model
// without the camera, which separates "detector / pipeline" from "display / camera" effects.
// Boxes are in model-input pixels.  Raises on error (no model / no outputs).
extern int sentai_tpu_detect(int conf_permil, int iou_permil, int max_dets, int16_t* out_buf, int* out_count);
static mp_obj_t mod_sentai_tpu_detect(size_t n_args, const mp_obj_t *args) {
    int conf = (n_args >= 1) ? (int)(mp_obj_get_float(args[0]) * 1000.0f) : 500;
    int iou  = (n_args >= 2) ? (int)(mp_obj_get_float(args[1]) * 1000.0f) : 450;
    int maxd = (n_args >= 3) ? mp_obj_get_int(args[2]) : 50;
    if (maxd < 1) maxd = 1;
    if (maxd > 64) maxd = 64;
    static int16_t buf[64 * 6];
    int count = 0;
    int rc = sentai_tpu_detect(conf, iou, maxd, buf, &count);
    if (rc < 0) {
        mp_raise_msg_varg(&mp_type_RuntimeError, MP_ERROR_TEXT("tpu.detect failed (%d)"), rc);
    }
    mp_obj_list_t* list = MP_OBJ_TO_PTR(mp_obj_new_list(count, NULL));
    for (int i = 0; i < count; i++) {
        mp_obj_t items[6] = {
            mp_obj_new_int(buf[i * 6 + 0]), mp_obj_new_int(buf[i * 6 + 1]),
            mp_obj_new_int(buf[i * 6 + 2]), mp_obj_new_int(buf[i * 6 + 3]),
            mp_obj_new_float(buf[i * 6 + 4] / 1000.0f), mp_obj_new_int(buf[i * 6 + 5]),
        };
        list->items[i] = mp_obj_new_tuple(6, items);
    }
    return MP_OBJ_FROM_PTR(list);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_tpu_detect_obj, 0, 3, mod_sentai_tpu_detect);

static const mp_rom_map_elem_t sentai_tpu_globals_table[] = {
    { MP_ROM_QSTR(MP_QSTR___name__),    MP_ROM_QSTR(MP_QSTR_tpu) },
    { MP_ROM_QSTR(MP_QSTR_load),        MP_ROM_PTR(&mod_sentai_load_model_obj) },
    { MP_ROM_QSTR(MP_QSTR_load_image),  MP_ROM_PTR(&mod_sentai_load_image_obj) },
    { MP_ROM_QSTR(MP_QSTR_invoke),      MP_ROM_PTR(&mod_sentai_invoke_obj) },
    { MP_ROM_QSTR(MP_QSTR_ready),       MP_ROM_PTR(&mod_sentai_is_ready_obj) },
    { MP_ROM_QSTR(MP_QSTR_recover),     MP_ROM_PTR(&mod_sentai_tpu_recover_obj) },
    { MP_ROM_QSTR(MP_QSTR_set_mode),    MP_ROM_PTR(&mod_sentai_tpu_set_mode_obj) },
    { MP_ROM_QSTR(MP_QSTR_num_outputs), MP_ROM_PTR(&mod_sentai_num_outputs_obj) },
    { MP_ROM_QSTR(MP_QSTR_output_size), MP_ROM_PTR(&mod_sentai_output_size_obj) },
    { MP_ROM_QSTR(MP_QSTR_output),      MP_ROM_PTR(&mod_sentai_get_output_obj) },
    { MP_ROM_QSTR(MP_QSTR_output_dims), MP_ROM_PTR(&mod_sentai_output_dims_obj) },
    { MP_ROM_QSTR(MP_QSTR_detect), MP_ROM_PTR(&mod_sentai_tpu_detect_obj) },
    { MP_ROM_QSTR(MP_QSTR_output_type), MP_ROM_PTR(&mod_sentai_output_type_obj) },
    { MP_ROM_QSTR(MP_QSTR_row),         MP_ROM_PTR(&mod_sentai_get_row_obj) },
    { MP_ROM_QSTR(MP_QSTR_value),        MP_ROM_PTR(&mod_sentai_get_value_obj) },
    { MP_ROM_QSTR(MP_QSTR_save_output), MP_ROM_PTR(&mod_sentai_save_output_obj) },
    { MP_ROM_QSTR(MP_QSTR_input_quant), MP_ROM_PTR(&mod_sentai_input_quant_obj) },
    { MP_ROM_QSTR(MP_QSTR_output_quant),MP_ROM_PTR(&mod_sentai_output_quant_obj) },
    { MP_ROM_QSTR(MP_QSTR_output_floats),MP_ROM_PTR(&mod_sentai_output_floats_obj) },
    { MP_ROM_QSTR(MP_QSTR_input_type),  MP_ROM_PTR(&mod_sentai_input_type_obj) },
    // detect / yolo_info / draw retired from REPL surface 2026-04-28.
    // Post-processing (NMS, classify, etc.) will move to typed C++
    // helpers when needed — REPL only exposes raw output bytes + shape.
    { MP_ROM_QSTR(MP_QSTR_dump_eps),    MP_ROM_PTR(&mod_sentai_tpu_dump_eps_obj) },
    { MP_ROM_QSTR(MP_QSTR_urb_stats),   MP_ROM_PTR(&mod_sentai_tpu_urb_stats_obj) },
    { MP_ROM_QSTR(MP_QSTR_chunk_size),  MP_ROM_PTR(&mod_sentai_tpu_chunk_size_obj) },
    { MP_ROM_QSTR(MP_QSTR_urb_timeout_ms), MP_ROM_PTR(&mod_sentai_tpu_urb_timeout_ms_obj) },
    { MP_ROM_QSTR(MP_QSTR_urb_sync_stats), MP_ROM_PTR(&mod_sentai_tpu_urb_sync_stats_obj) },
    { MP_ROM_QSTR(MP_QSTR_trace),       MP_ROM_PTR(&mod_sentai_tpu_trace_obj) },
    { MP_ROM_QSTR(MP_QSTR_csr_errors),  MP_ROM_PTR(&mod_sentai_tpu_csr_errors_obj) },
    { MP_ROM_QSTR(MP_QSTR_zero_copy_input), MP_ROM_PTR(&mod_sentai_tpu_zero_copy_input_obj) },
    { MP_ROM_QSTR(MP_QSTR_async_input), MP_ROM_PTR(&mod_sentai_tpu_async_input_obj) },
    { MP_ROM_QSTR(MP_QSTR_multi_ep_routing), MP_ROM_PTR(&mod_sentai_tpu_multi_ep_routing_obj) },
    { MP_ROM_QSTR(MP_QSTR_desc_cache),  MP_ROM_PTR(&mod_sentai_tpu_desc_cache_obj) },
    { MP_ROM_QSTR(MP_QSTR_desc_cache_stats), MP_ROM_PTR(&mod_sentai_tpu_desc_cache_stats_obj) },
    { MP_ROM_QSTR(MP_QSTR_loop),        MP_ROM_PTR(&mod_sentai_tpu_loop_obj) },
    // Multi-slot extension (Phase 1).
    { MP_ROM_QSTR(MP_QSTR_load_slot),    MP_ROM_PTR(&mod_sentai_load_model_slot_obj) },
    { MP_ROM_QSTR(MP_QSTR_invoke_slot),  MP_ROM_PTR(&mod_sentai_invoke_slot_obj) },
    { MP_ROM_QSTR(MP_QSTR_slot_ready),   MP_ROM_PTR(&mod_sentai_slot_ready_obj) },
    { MP_ROM_QSTR(MP_QSTR_slot_count),   MP_ROM_PTR(&mod_sentai_slot_count_obj) },
    { MP_ROM_QSTR(MP_QSTR_set_input_slot), MP_ROM_PTR(&mod_sentai_set_input_slot_obj) },
    { MP_ROM_QSTR(MP_QSTR_output_hash),  MP_ROM_PTR(&mod_sentai_output_hash_obj) },
    { MP_ROM_QSTR(MP_QSTR_output_slot),  MP_ROM_PTR(&mod_sentai_output_slot_obj) },
    // Phase 2b raw introspection (no post-proc in MP).
    { MP_ROM_QSTR(MP_QSTR_num_outputs_slot), MP_ROM_PTR(&mod_sentai_num_outputs_slot_obj) },
    { MP_ROM_QSTR(MP_QSTR_output_size_slot), MP_ROM_PTR(&mod_sentai_output_size_slot_obj) },
    { MP_ROM_QSTR(MP_QSTR_output_dims_slot), MP_ROM_PTR(&mod_sentai_output_dims_slot_obj) },
    { MP_ROM_QSTR(MP_QSTR_output_type_slot), MP_ROM_PTR(&mod_sentai_output_type_slot_obj) },
    { MP_ROM_QSTR(MP_QSTR_output_quant_slot),MP_ROM_PTR(&mod_sentai_output_quant_slot_obj) },
#if SENTAI_EMU_TPU_HOST_BRIDGE
    { MP_ROM_QSTR(MP_QSTR_load_image_mem), MP_ROM_PTR(&mod_sentai_load_image_mem_obj) },
    { MP_ROM_QSTR(MP_QSTR_image_mem_size), MP_ROM_PTR(&mod_sentai_image_mem_size_obj) },
    { MP_ROM_QSTR(MP_QSTR_stats),          MP_ROM_PTR(&mod_sentai_tpu_stats_obj) },
    { MP_ROM_QSTR(MP_QSTR_start),          MP_ROM_PTR(&mod_sentai_tpu_start_obj) },
    { MP_ROM_QSTR(MP_QSTR_stop),           MP_ROM_PTR(&mod_sentai_tpu_stop_obj) },
    { MP_ROM_QSTR(MP_QSTR_fps_invoke),     MP_ROM_PTR(&mod_sentai_tpu_fps_invoke_obj) },
    { MP_ROM_QSTR(MP_QSTR_fps),            MP_ROM_PTR(&mod_sentai_tpu_fps_obj) },
#endif
};
static MP_DEFINE_CONST_DICT(sentai_tpu_globals, sentai_tpu_globals_table);
static const mp_obj_module_t sentai_tpu_module = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&sentai_tpu_globals,
};
