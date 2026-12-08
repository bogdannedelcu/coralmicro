// ============== sentai.camera — Camera ==============
// This file is #include'd from modsentai.c — do NOT compile separately.

#include <stdlib.h>
#include <stdio.h>

// sentai.camera.init(streaming=1, fps=<current g_runtime_fps>) -> int
// streaming=1: continuous mode, streaming=0: trigger mode
// fps: 15/30/45/60/90 (per fsl_ov5640.c VGA table).  When omitted,
// keeps the current g_runtime_fps (defaults to DEMO_CAMERA_FRAME_RATE
// at boot, but survives a sys.reset() that re-enters with a previously
// chosen rate persisted in firmware state).
// Build #980: fps argument added so the user can pick the sensor
// rate at REPL boot time without rebuilding firmware.  Calling
// init() a second time with a different fps returns -11 — the
// CSI receiver re-init path isn't re-entrant on this HAL.  To
// switch fps after a successful init, sentai.sys.reset() the
// board and call init(streaming, new_fps) again.
extern int sentai_cam_init_fps(int streaming, int fps);
extern int sentai_cam_init_full(int streaming, int fps, int hflip, int vflip);
extern int sentai_cam_stop(void);
extern int sentai_cam_capture_jpeg(uint8_t* jpeg_buf, int jpeg_buf_size,
                                   int width, int height, int quality);
extern int sentai_cam_to_tensor_ex(const char* save_path, int quality);
extern int sentai_cam_get_width(void);        // SOURCE geometry of the frame buffers (W24-T20)
extern int sentai_cam_get_height(void);
extern int sentai_cam_get_out_width(void);    // set_resolution() output size (jpeg / save_jpeg)
extern int sentai_cam_get_out_height(void);
extern int sentai_cam_set_res(int w, int h);
extern int sentai_cam_get_native_width(void);
extern int sentai_cam_get_native_height(void);
extern int sentai_cam_switch(int id);
extern int sentai_cam_rotate(int cam_id, int degrees);
extern void sentai_cam_return_raw(int idx);
extern uint32_t sentai_ticks_ms(void);
extern int sentai_fs_write(const char* path, const uint8_t* data, int size);
extern int sentai_fs_lock(void);
extern void sentai_fs_unlock(void);
extern uint32_t sentai_cam_get_frame_seq(void);
extern int sentai_virtual_camera_select(const char* path);
extern int sentai_virtual_camera_play(const char* dir, int fps, int count);
extern int sentai_virtual_camera_replay(int fps, int count);
extern int sentai_virtual_camera_play_stop(void);
extern int sentai_virtual_camera_playing(void);
extern void sentai_virtual_camera_disable(void);
extern volatile uint32_t g_runtime_fps;
// sentai.camera.init(streaming=1, fps=<runtime>, hflip=0, vflip=1)
//   Defaults reflect the FLOW BASELINE established 2026-05-07:
//   hflip=0, vflip=1 -- with this orientation cam0's image-axis
//   convention (LEFT=fw, BOTTOM=left, TOP=right, RIGHT=back) holds
//   and matches diag/_orientation_cam0_vflip.jpg.  Pass -1 to either
//   to "leave the OV5640 init driver default" (which is H-mirror ON,
//   V-flip OFF -- the original behavior, on-screen text reads correctly
//   for visualization but flow body-frame mapping breaks).
//   Both cameras receive the same orientation; cam1's body-frame
//   mapping under this default is unverified -- run
//   diag/_t_flow_to_drone.py::verify_orientation(cam_id=1) first.
static mp_obj_t mod_sentai_cam_init(size_t n_args, const mp_obj_t *args) {
    int streaming = (n_args > 0) ? mp_obj_get_int(args[0]) : 1;
    int fps       = (n_args > 1) ? mp_obj_get_int(args[1])
                                  : (int)g_runtime_fps;
    int hflip     = (n_args > 2) ? mp_obj_get_int(args[2]) : 0;
    int vflip     = (n_args > 3) ? mp_obj_get_int(args[3]) : 1;
    return mp_obj_new_int(sentai_cam_init_full(streaming, fps, hflip, vflip));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_cam_init_obj, 0, 4, mod_sentai_cam_init);

// sentai.camera.stop() -> int
static mp_obj_t mod_sentai_cam_stop(void) {
    return mp_obj_new_int(sentai_cam_stop());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_cam_stop_obj, mod_sentai_cam_stop);

// sentai.camera.power_rails(on=1) -> int
// Switch the PMIC camera LDO rails (CAM1/CAM2 1V8 + 2V8).  Board rev
// 2026-10 gates the CAM1 I2C isolation switch with VDD_1V8_CAM1.
extern int sentai_cam_rails_set(int on);
static mp_obj_t mod_sentai_cam_power_rails(size_t n_args, const mp_obj_t *args) {
    int on = (n_args > 0) ? mp_obj_get_int(args[0]) : 1;
    return mp_obj_new_int(sentai_cam_rails_set(on));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_cam_power_rails_obj, 0, 1, mod_sentai_cam_power_rails);

// sentai.camera.jpeg(quality=75, yuv=0) -> bytes (JPEG data)
// Captures a frame at camera native resolution and returns JPEG.
// yuv=1 (EXP-s256): requires camera.yuv_mode(1) before init(); the PXP
// repacks the native XYUV frame into Y + UV 4:2:0 planes (no colour math,
// the RT1176 PXP has no CSC2) and the codec takes them raw.
extern int sentai_cam_capture_jpeg_yuv(uint8_t* jpeg_buf, int jpeg_buf_size, int quality);
extern int sentai_camera_get_yuv_mode(void);
static mp_obj_t mod_sentai_cam_jpeg(size_t n_args, const mp_obj_t *args) {
    int quality = (n_args > 0) ? mp_obj_get_int(args[0]) : 75;
    int yuv = (n_args > 1) ? mp_obj_get_int(args[1]) : sentai_camera_get_yuv_mode();
    int w = sentai_cam_get_out_width();
    int h = sentai_cam_get_out_height();
    // SXGA frames are encoded at half size: the RGB staging buffer and the MicroPython
    // heap are sized for 640x480 (EXP-s266; before this every SXGA capture failed)
    if (w <= 0 || h <= 0) {
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("cam not ready"));
    }
    while ((size_t)w * (size_t)h > 640u * 480u) { w /= 2; h /= 2; }
    // Max JPEG buffer - typically much smaller than RGB; YUV path always encodes 640x480
    int max_jpeg = w * h;  // generous upper bound
    if (yuv && max_jpeg < 640 * 480) max_jpeg = 640 * 480;
    uint8_t* buf = (uint8_t*)malloc(max_jpeg);
    if (!buf) {
        mp_raise_msg(&mp_type_MemoryError, MP_ERROR_TEXT("jpeg buf alloc"));
    }
    int jpeg_size = yuv ? sentai_cam_capture_jpeg_yuv(buf, max_jpeg, quality)
                        : sentai_cam_capture_jpeg(buf, max_jpeg, w, h, quality);
    if (jpeg_size <= 0) {
        free(buf);
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("cam capture fail"));
    }
    mp_obj_t result = mp_const_none;
    nlr_buf_t nlr;
    if (nlr_push(&nlr) == 0) {
        result = mp_obj_new_bytes(buf, jpeg_size);
        nlr_pop();
    } else {
        free(buf);
        nlr_jump(nlr.ret_val);
    }
    free(buf);
    return result;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_cam_jpeg_obj, 0, 2, mod_sentai_cam_jpeg);

// sentai.camera.to_tensor([path[, quality]]) -> int
// Captures camera frame into TPU input tensor.  If path is given, also saves
// the scaled RGB frame as JPEG before int8 quantization.
static mp_obj_t mod_sentai_cam_to_tensor(size_t n_args, const mp_obj_t *args) {
    const char* path = NULL;
    int quality = 75;
    if (n_args >= 1 && args[0] != mp_const_none) {
        _fs_check_usb();
        path = mp_obj_str_get_str(args[0]);
    }
    if (n_args >= 2) {
        quality = mp_obj_get_int(args[1]);
    }
    return mp_obj_new_int(sentai_cam_to_tensor_ex(path, quality));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_cam_to_tensor_obj, 0, 2, mod_sentai_cam_to_tensor);

// sentai.camera.save_jpeg(path, quality=75) -> int (bytes written)
// Capture + JPEG + save to LFS in one call
static mp_obj_t mod_sentai_cam_save_jpeg(size_t n_args, const mp_obj_t *args) {
    _fs_check_usb();
    const char* path = mp_obj_str_get_str(args[0]);
    int quality = (n_args > 1) ? mp_obj_get_int(args[1]) : 75;
    int w = sentai_cam_get_out_width();
    int h = sentai_cam_get_out_height();
    while ((size_t)w * (size_t)h > 640u * 480u) { w /= 2; h /= 2; }   // SXGA -> VGA JPEG
    int yuv = sentai_camera_get_yuv_mode();
    int max_jpeg = w * h;
    if (yuv && max_jpeg < 640 * 480) max_jpeg = 640 * 480;
    uint8_t* buf = (uint8_t*)malloc(max_jpeg);
    if (!buf) {
        mp_raise_msg(&mp_type_MemoryError, MP_ERROR_TEXT("jpeg buf alloc"));
    }

    uint32_t t0 = sentai_ticks_ms();
    int jpeg_size = yuv ? sentai_cam_capture_jpeg_yuv(buf, max_jpeg, quality)
                        : sentai_cam_capture_jpeg(buf, max_jpeg, w, h, quality);
    uint32_t t1 = sentai_ticks_ms();

    if (jpeg_size <= 0) {
        free(buf);
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("cam capture fail"));
    }

    if (!sentai_fs_lock()) {
        free(buf);
        mp_raise_msg(&mp_type_OSError, MP_ERROR_TEXT("lfs busy"));
    }
    int ok = sentai_fs_write(path, buf, jpeg_size);
    sentai_fs_unlock();
    uint32_t t2 = sentai_ticks_ms();

    free(buf);
    if (!ok) {
        mp_raise_msg(&mp_type_OSError, MP_ERROR_TEXT("write fail"));
    }

    printf("[save_jpeg] %s: capture=%lums save=%lums total=%lums (%d bytes, q=%d)\r\n",
           path, (unsigned long)(t1 - t0), (unsigned long)(t2 - t1),
           (unsigned long)(t2 - t0), jpeg_size, quality);

    return mp_obj_new_int(jpeg_size);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_cam_save_jpeg_obj, 1, 2, mod_sentai_cam_save_jpeg);

// sentai.camera.save_raw(path, offset=0, nbytes=w*h*4) -> int (bytes written)
// EXP-s259: dump a slice of the latest raw framebuffer as stored by the CSI
// receiver (no conversion) to the user partition; the host reconstructs it.
extern int sentai_cam_save_raw(const char* path, uint32_t offset, uint32_t nbytes);
static mp_obj_t mod_sentai_cam_save_raw(size_t n_args, const mp_obj_t *args) {
    _fs_check_usb();
    const char* path = mp_obj_str_get_str(args[0]);
    uint32_t offset = (n_args > 1) ? (uint32_t)mp_obj_get_int(args[1]) : 0u;
    uint32_t nbytes = (n_args > 2) ? (uint32_t)mp_obj_get_int(args[2])
                                   : (uint32_t)(sentai_cam_get_width() * sentai_cam_get_height() * 4);
    int rc = sentai_cam_save_raw(path, offset, nbytes);
    if (rc < 0) {
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("save_raw failed"));
    }
    return mp_obj_new_int(rc);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_cam_save_raw_obj, 1, 3, mod_sentai_cam_save_raw);

// sentai.camera.resolution() -> tuple (width, height) - capture OUTPUT size
// (set_resolution()); the frame-buffer geometry is native_res().
static mp_obj_t mod_sentai_cam_resolution(void) {
    mp_obj_t items[2];
    items[0] = mp_obj_new_int(sentai_cam_get_out_width());
    items[1] = mp_obj_new_int(sentai_cam_get_out_height());
    return mp_obj_new_tuple(2, items);
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_cam_resolution_obj, mod_sentai_cam_resolution);

// sentai.camera.set_resolution(w, h) -> int (0=ok, -1=invalid)
// Set capture output resolution. Max = native sensor res.
static mp_obj_t mod_sentai_cam_set_resolution(mp_obj_t w_obj, mp_obj_t h_obj) {
    int w = mp_obj_get_int(w_obj);
    int h = mp_obj_get_int(h_obj);
    return mp_obj_new_int(sentai_cam_set_res(w, h));
}
static MP_DEFINE_CONST_FUN_OBJ_2(mod_sentai_cam_set_resolution_obj, mod_sentai_cam_set_resolution);

// sentai.camera.set_hw(w, h) -> int (0=ok, -1=unsupported geometry, -2=camera
// already initialised).  W24-T11: select the SENSOR output geometry BEFORE
// init(): (640, 480) default or (1280, 960) SXGA (15/30 fps rows only).  Needs
// a sys.reset() to change again — the receiver cannot be re-initialised.
extern int sentai_cam_set_hw(int w, int h);
static mp_obj_t mod_sentai_cam_set_hw(mp_obj_t w_obj, mp_obj_t h_obj) {
    return mp_obj_new_int(sentai_cam_set_hw(mp_obj_get_int(w_obj), mp_obj_get_int(h_obj)));
}
static MP_DEFINE_CONST_FUN_OBJ_2(mod_sentai_cam_set_hw_obj, mod_sentai_cam_set_hw);

// sentai.camera.native_res() -> tuple (width, height) - sensor native resolution
static mp_obj_t mod_sentai_cam_native_res(void) {
    mp_obj_t items[2];
    items[0] = mp_obj_new_int(sentai_cam_get_native_width());
    items[1] = mp_obj_new_int(sentai_cam_get_native_height());
    return mp_obj_new_tuple(2, items);
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_cam_native_res_obj, mod_sentai_cam_native_res);

// sentai.camera.select(id[, path]) -> int (0=ok).
// id: 0=front, 1=back, -1=virtual static image from FS.
static mp_obj_t mod_sentai_cam_select(size_t n_args, const mp_obj_t *args) {
    int id = mp_obj_get_int(args[0]);
    if (id == -1) {
        if (n_args < 2) return mp_obj_new_int(-10);
        const char* path = mp_obj_str_get_str(args[1]);
        return mp_obj_new_int(sentai_virtual_camera_select(path));
    }
    sentai_virtual_camera_disable();
    return mp_obj_new_int(sentai_cam_switch(id));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_cam_select_obj,
                                            1, 2, mod_sentai_cam_select);

// sentai.camera.yuv_mode([on]) -> int (current mode).  s240/YUV420: select the
// camera output color space.  0 = XRGB8888 (RGB detection models, default).
// 1 = native YUV (OV5640 YUYV -> CSI XYUV8888) for YUV420 models — matches the
// model's training color space; the CSI DMA stays 4 BPP (MIPI hw limit).
// Call BEFORE camera.init()/select() — read only at BOARD_InitCamera time.
extern void sentai_camera_set_yuv_mode(int on);
extern int  sentai_camera_get_yuv_mode(void);
static mp_obj_t mod_sentai_cam_yuv_mode(size_t n_args, const mp_obj_t *args) {
    if (n_args >= 1) sentai_camera_set_yuv_mode(mp_obj_is_true(args[0]) ? 1 : 0);
    return mp_obj_new_int(sentai_camera_get_yuv_mode());
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_cam_yuv_mode_obj,
                                            0, 1, mod_sentai_cam_yuv_mode);

// sentai.camera.packed420([on]) -> int (current).  EXP-s260 option B: capture
// the sensor's "YUV420 for MIPI only" stream at 2 B/px (receiver at half width)
// and let the detection pipeline run the PXP byte-drop instead of the XYUV
// repack.  Set BEFORE init(); raises if the camera is already initialised.
// Diagnostics / speed evaluation only: JPEG, flow and markers still assume XYUV.
extern int sentai_cam_set_packed420(int on);
extern int sentai_cam_get_packed420(void);
static mp_obj_t mod_sentai_cam_packed420(size_t n_args, const mp_obj_t *args) {
    if (n_args >= 1) {
        if (sentai_cam_set_packed420(mp_obj_is_true(args[0]) ? 1 : 0) != 0) {
            mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("packed420: set before init()"));
        }
    }
    return mp_obj_new_int(sentai_cam_get_packed420());
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_cam_packed420_obj, 0, 1, mod_sentai_cam_packed420);

// sentai.camera.pxp_block16(on) -> int.  EXP-s260 knob: run the packed-YUV420
// byte-drop PXP pass with 16x16 blocks instead of 8x8 (SDRAM page locality test).
extern int sentai_pxp_set_block16(int on);
static mp_obj_t mod_sentai_cam_pxp_block16(mp_obj_t on_obj) {
    return mp_obj_new_int(sentai_pxp_set_block16(mp_obj_is_true(on_obj) ? 1 : 0));
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_sentai_cam_pxp_block16_obj, mod_sentai_cam_pxp_block16);

// sentai.camera.chase_test(n_slices) -> tuple.  EXP-s261 / W24-T15 step 1: PXP
// repack that follows the CSI writer slice by slice inside one frame (pipeline
// stopped).  Tuple: (ok, n_slices, detect_us, eof_us, done_after_eof_us,
// cmp_equal, same_buffer, rows_per_slice, ready_us_0, pxp_us_0, ...).  Raises on
// a negative code (see sentai_pxp_chase_test).
extern int sentai_pxp_chase_test(int n_slices, uint32_t* out, int out_max);
static mp_obj_t mod_sentai_cam_chase_test(mp_obj_t n_obj) {
    uint32_t v[8 + 32];
    int n = sentai_pxp_chase_test(mp_obj_get_int(n_obj), v, 8 + 32);
    if (n < 0) {
        mp_raise_msg_varg(&mp_type_RuntimeError, MP_ERROR_TEXT("chase_test rc %d"), n);
    }
    mp_obj_t t[8 + 32];
    for (int i = 0; i < n; i++) t[i] = mp_obj_new_int_from_uint(v[i]);
    return mp_obj_new_tuple((size_t)n, t);
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_sentai_cam_chase_test_obj, mod_sentai_cam_chase_test);

// sentai.camera.csi_mode([bus, cr18_or]) -> (bus, cr18_or, CR1, CR3, CR18)
// EXP-s259 / W24-T14 capture-layer probe: CSI receiver bus width (24 = legacy
// 4 BPP, 16 or 8 = YUYV 2 BPP) plus raw CSICR18 bits OR'd in after CSI_Init()
// (DATA_FROM_MIPI 1<<22, MIPI_YU_SWAP 1<<21, MIPI_DOUBLE_CMPNT 1<<20,
// MIPI_DATA_FORMAT(dt) dt<<25).  Call BEFORE camera.init(); the last three
// values are the CSI registers captured at the most recent init.  Raises
// ValueError on a bus width other than 24/16/8.
// Extra optional args: cr20_or (CSICR20 bits: QRCODE_EN 1<<31, QR_DATA_FORMAT(f)
// f<<9, 10BIT_NEW_EN 1<<29) and wdiv (1 or 2: receiver width = sensor width /
// wdiv, for stream formats carrying two pixels per pixel-link cycle).  The 8-bit
// bus stores 1 byte per cycle.  Returns (bus, cr18_or, CR1, CR3, CR18, cr20_or, wdiv).
extern int  sentai_camera_set_csi_mode(uint32_t bus, uint32_t cr18_or, uint32_t cr20_or, uint32_t wdiv);
extern void sentai_camera_get_csi_mode(uint32_t* out7);
static mp_obj_t mod_sentai_cam_csi_mode(size_t n_args, const mp_obj_t *args) {
    if (n_args >= 1) {
        uint32_t bus  = (uint32_t)mp_obj_get_int(args[0]);
        uint32_t b18  = (n_args >= 2) ? (uint32_t)mp_obj_get_int_truncated(args[1]) : 0u;
        uint32_t b20  = (n_args >= 3) ? (uint32_t)mp_obj_get_int_truncated(args[2]) : 0u;
        uint32_t wdiv = (n_args >= 4) ? (uint32_t)mp_obj_get_int(args[3]) : 1u;
        if (sentai_camera_set_csi_mode(bus, b18, b20, wdiv) != 0) {
            mp_raise_ValueError(MP_ERROR_TEXT("bus must be 24, 16 or 8; wdiv 1 or 2"));
        }
    }
    uint32_t v[7];
    sentai_camera_get_csi_mode(v);
    mp_obj_t t[7];
    for (int i = 0; i < 7; i++) t[i] = mp_obj_new_int_from_uint(v[i]);
    return mp_obj_new_tuple(7, t);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_cam_csi_mode_obj,
                                            0, 4, mod_sentai_cam_csi_mode);

// sentai.camera.csi_geom(w_cycles, h_lines) -> int.  EXP-s259: receiver-only
// geometry override (0, 0 = derive from the sensor geometry); set before init().
extern int sentai_camera_set_csi_geom(uint32_t w, uint32_t h);
static mp_obj_t mod_sentai_cam_csi_geom(mp_obj_t w_obj, mp_obj_t h_obj) {
    return mp_obj_new_int(sentai_camera_set_csi_geom((uint32_t)mp_obj_get_int(w_obj),
                                                     (uint32_t)mp_obj_get_int(h_obj)));
}
static MP_DEFINE_CONST_FUN_OBJ_2(mod_sentai_cam_csi_geom_obj, mod_sentai_cam_csi_geom);

// sentai.camera.csi_settle(v) -> int.  EXP-s259: MIPI D-PHY T-HSSETTLE override
// for the next init() (0 = table lookup keyed on resolution/fps).
extern int sentai_camera_set_csi_settle(uint32_t v);
static mp_obj_t mod_sentai_cam_csi_settle(mp_obj_t v_obj) {
    return mp_obj_new_int(sentai_camera_set_csi_settle((uint32_t)mp_obj_get_int(v_obj)));
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_sentai_cam_csi_settle_obj, mod_sentai_cam_csi_settle);

// sentai.camera.yuv420_test(y_path, uv_path) -> int (0 ok).  s240/YUV420 Phase-3
// diagnostic: split the current XYUV camera frame into Y + UV planes via PXP and
// dump both raw to FS.  Requires yuv_mode(1) + a live frame.
extern int sentai_yuv420_extract_test(const char* y_path, const char* uv_path);
static mp_obj_t mod_sentai_cam_yuv420_test(size_t n_args, const mp_obj_t *args) {
    _fs_check_usb();
    const char* yp = mp_obj_str_get_str(args[0]);
    const char* uvp = (n_args > 1) ? mp_obj_str_get_str(args[1]) : NULL;
    return mp_obj_new_int(sentai_yuv420_extract_test(yp, uvp));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_cam_yuv420_test_obj,
                                            1, 2, mod_sentai_cam_yuv420_test);

// sentai.camera.play(dir, fps=10, count=0) -> number of BMP frames loaded.
// Starts VirtualCameraTask.  Files are read from dir in lexicographic order;
// convention for deterministic missions: frame_000.bmp, frame_001.bmp, ...
// count=0 loops forever, count>0 publishes exactly count frames and leaves
// the last frame active.
static mp_obj_t mod_sentai_cam_play(size_t n_args, const mp_obj_t *args) {
    const char* dir = mp_obj_str_get_str(args[0]);
    int fps = (n_args > 1) ? mp_obj_get_int(args[1]) : 10;
    int count = (n_args > 2) ? mp_obj_get_int(args[2]) : 0;
    return mp_obj_new_int(sentai_virtual_camera_play(dir, fps, count));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_cam_play_obj,
                                            1, 3, mod_sentai_cam_play);

// sentai.camera.replay(fps=10, count=0) -> 1 if replay task started.
// Re-publishes the already-selected virtual frame from RAM.  This avoids
// filesystem reads during deterministic scheduler/prep diagnostics.
static mp_obj_t mod_sentai_cam_replay(size_t n_args, const mp_obj_t *args) {
    int fps = (n_args > 0) ? mp_obj_get_int(args[0]) : 10;
    int count = (n_args > 1) ? mp_obj_get_int(args[1]) : 0;
    return mp_obj_new_int(sentai_virtual_camera_replay(fps, count));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_cam_replay_obj,
                                            0, 2, mod_sentai_cam_replay);

// sentai.camera.play_stop() -> int
static mp_obj_t mod_sentai_cam_play_stop(void) {
    return mp_obj_new_int(sentai_virtual_camera_play_stop());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_cam_play_stop_obj,
                                  mod_sentai_cam_play_stop);

// sentai.camera.playing() -> bool
static mp_obj_t mod_sentai_cam_playing(void) {
    return mp_obj_new_bool(sentai_virtual_camera_playing() != 0);
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_cam_playing_obj,
                                  mod_sentai_cam_playing);

// sentai.camera.current_id() -> 0 (front) or 1 (back).
// MUX state for the NEXT capture (post-flip).
extern int sentai_cam_current_id(void);
static mp_obj_t mod_sentai_cam_current_id(void) {
    return mp_obj_new_int(sentai_cam_current_id());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_cam_current_id_obj, mod_sentai_cam_current_id);

// sentai.camera.last_capture_id() -> 0/1.
// Source camera that wrote the MOST RECENTLY COMPLETED buffer (pre-flip
// snapshot).  Use this to label captures correctly under alt-mode.
extern int sentai_cam_last_capture_id(void);
static mp_obj_t mod_sentai_cam_last_capture_id(void) {
    return mp_obj_new_int(sentai_cam_last_capture_id());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_cam_last_capture_id_obj, mod_sentai_cam_last_capture_id);

// sentai.camera.stats() -> dict of camera-switch fault counters.
//
// These were historically exposed as sentai.diag.cam_stats().  They belong
// with the camera owner: persistent monotonic breadcrumbs for switch/grab
// degraded paths since boot.
extern void sentai_cam_stats_get(uint32_t* ok_eof, uint32_t* fallback,
                                 uint32_t* drain_timeout,
                                 uint32_t* grab_retry, uint32_t* grab_fatal);
extern void sentai_cam_stall_get(uint32_t* count, uint32_t* stalled);
extern void sentai_cam_genlock_stats(int32_t* phase_us, uint32_t* valid,
                                     uint32_t* ok, uint32_t* steps,
                                     uint32_t* stale_skips, uint32_t* drift);
static mp_obj_t mod_sentai_cam_stats(void) {
    uint32_t ok_eof = 0, fallback = 0, drain_timeout = 0,
             grab_retry = 0, grab_fatal = 0, stall_count = 0, stalled = 0;
    int32_t phase_us = 0; uint32_t pvalid = 0, gl_ok = 0, gl_steps = 0, stale = 0, drift = 0;
    sentai_cam_stats_get(&ok_eof, &fallback, &drain_timeout,
                         &grab_retry, &grab_fatal);
    sentai_cam_stall_get(&stall_count, &stalled);
    sentai_cam_genlock_stats(&phase_us, &pvalid, &gl_ok, &gl_steps, &stale, &drift);
    mp_obj_t d = mp_obj_new_dict(21);
    // EXP-s251 genlock / phase monitor / stale guard
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_phase_us),
                      pvalid ? mp_obj_new_int(phase_us) : mp_const_none);
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_genlock_ok), mp_obj_new_int_from_uint(gl_ok));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_genlock_steps), mp_obj_new_int_from_uint(gl_steps));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_stale_skips), mp_obj_new_int_from_uint(stale));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_phase_drift), mp_obj_new_int_from_uint(drift));
    {
        extern void sentai_cam_autotune_stats(uint32_t* pretrim_lines, uint32_t* trims);
        uint32_t pl = 0, tr = 0;
        sentai_cam_autotune_stats(&pl, &tr);
        mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_pretrim_lines), mp_obj_new_int_from_uint(pl));
        mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_autotrims), mp_obj_new_int_from_uint(tr));
    }
    {
        extern void sentai_cam_flip_stats(uint32_t* deferred, uint32_t* executed);
        uint32_t fd = 0, fe = 0;
        sentai_cam_flip_stats(&fd, &fe);
        mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_flips_deferred), mp_obj_new_int_from_uint(fd));
        mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_flips_executed), mp_obj_new_int_from_uint(fe));
    }
    {
        extern void sentai_cam_timing_stats(uint32_t* vblank_us, uint32_t* period_us, uint32_t* vts);
        uint32_t vb = 0, T = 0, vts = 0;
        sentai_cam_timing_stats(&vb, &T, &vts);
        mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_vblank_us), mp_obj_new_int_from_uint(vb));
        mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_period_us), mp_obj_new_int_from_uint(T));
        mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_vts_lines), mp_obj_new_int_from_uint(vts));
    }
    {
        extern int sentai_cam_ratio_unit(int set);
        mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_ratio_unit), mp_obj_new_int(sentai_cam_ratio_unit(-1)));
    }
    {
        extern uint32_t sentai_cam_csi_queue_faults(void);
        mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_csi_queue_faults),
                          mp_obj_new_int_from_uint(sentai_cam_csi_queue_faults()));
    }
    // Watchdog liveness observer (audit camera-M5): stalls since boot and
    // whether one is in progress right now.
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_stall_count),
                      mp_obj_new_int_from_uint(stall_count));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_stalled),
                      mp_obj_new_int_from_uint(stalled));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_switch_ok_eof),
                      mp_obj_new_int_from_uint(ok_eof));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_switch_fallback),
                      mp_obj_new_int_from_uint(fallback));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_drain_timeout),
                      mp_obj_new_int_from_uint(drain_timeout));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_grab_retry),
                      mp_obj_new_int_from_uint(grab_retry));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_grab_fatal),
                      mp_obj_new_int_from_uint(grab_fatal));
    return d;
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_cam_stats_obj,
                                  mod_sentai_cam_stats);

// Build #980: sentai.camera.set_fps() removed — runtime fps switch
// is blocked by the second-init wedge in CAMERA_RECEIVER_Init.
// Use sentai.camera.init(streaming, fps) at first init instead.
// To switch fps after that, sentai.sys.reset() then init(s, new_fps).

// sentai.camera.fps() -> int (current sensor framerate).
// Reads g_runtime_fps which BOARD_InitCamera honoured at the most
// recent init.  Returns the boot default (30) if init has not yet
// run.  Cheap one-line getter; useful for the REPL idiom:
//   if sentai.camera.fps() != target: sentai.sys.reset()
extern volatile uint32_t g_runtime_fps;
static mp_obj_t mod_sentai_cam_fps(void) {
    return mp_obj_new_int_from_uint(g_runtime_fps);
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_cam_fps_obj, mod_sentai_cam_fps);

// sentai.camera.peek5_b40() -> (cam_tag, b0, b1, b2, b3, b4)
// Build #935 — single dequeue, 5 B-channel samples at col 40 from
// rows {0, H/4, H/2, 3H/4, H-1} of the SAME buffer, plus the
// per-buffer cam_tag.  Detects mid-frame-mix scrambling without the
// "5 different buffers" false positive that
// peek_row_at-in-a-loop has.
extern int sentai_cam_peek5_b40(uint8_t* dst5);
static mp_obj_t mod_sentai_cam_peek5_b40(void) {
    uint8_t b[5];
    int tag = sentai_cam_peek5_b40(b);
    if (tag < -1) {
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("peek5_b40 failed"));
    }
    mp_obj_t items[6] = {
        mp_obj_new_int(tag),
        mp_obj_new_int(b[0]),
        mp_obj_new_int(b[1]),
        mp_obj_new_int(b[2]),
        mp_obj_new_int(b[3]),
        mp_obj_new_int(b[4]),
    };
    return mp_obj_new_tuple(6, items);
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_cam_peek5_b40_obj,
                                  mod_sentai_cam_peek5_b40);

// sentai.camera.peek5_tags() -> (idx, tag_task, tag_isr, tag_csi, b0..b4)
// EXP-s246 iter4.  Same single-dequeue 5-row sampling as peek5_b40, but also
// reports EVERY per-buffer tag source for the buffer actually grabbed, so
// content can be scored against each instead of trusting one.  See the C
// implementation in sentai_runtime.cc for what the three arrays mean and why
// they disagree.
extern int sentai_cam_peek5_tags(uint8_t* dst5, int32_t* out4);
static mp_obj_t mod_sentai_cam_peek5_tags(void) {
    uint8_t b[5];
    int32_t o[4];
    if (sentai_cam_peek5_tags(b, o) != 0) {
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("peek5_tags failed"));
    }
    mp_obj_t items[9] = {
        mp_obj_new_int(o[0]), mp_obj_new_int(o[1]),
        mp_obj_new_int(o[2]), mp_obj_new_int(o[3]),
        mp_obj_new_int(b[0]), mp_obj_new_int(b[1]), mp_obj_new_int(b[2]),
        mp_obj_new_int(b[3]), mp_obj_new_int(b[4]),
    };
    return mp_obj_new_tuple(9, items);
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_cam_peek5_tags_obj,
                                  mod_sentai_cam_peek5_tags);

// sentai.camera.genlock(sync_start=0) -> int
// Bring the two sensors in phase (EXP-s251): measure phi from the FB-done
// log while alternating, apply one-frame TIMING_VTS tweaks (<= 3), return
// the residual phase in us; negative = error (-10 pipeline running, -20
// sensors did not restart, -30 not measurable, -40 not converged, -50 SCCB,
// -51 VTS restore failed).
// sync_start=1 first restarts both sensors from standby back-to-back.
// Runs automatically (sync_start=0) at camera.init() when both sensors are
// detected AND genlock_auto(1) was set (default off, audit F16).  Blocking; typically 2-3 s, worst case ~20 s.
extern int sentai_cam_genlock(int sync_start);
static mp_obj_t mod_sentai_cam_genlock(size_t n_args, const mp_obj_t *args) {
    int sync = (n_args >= 1) ? mp_obj_get_int(args[0]) : 0;
    return mp_obj_new_int(sentai_cam_genlock(sync));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_cam_genlock_obj, 0, 1,
                                            mod_sentai_cam_genlock);

// sentai.camera.genlock_auto([mode]) -> int
// What camera.init() does when both sensors are detected: 0 nothing,
// 1 (default) open-loop pre-trim only (no MUX flip, audit F16), 2 pre-trim
// followed by the measured genlock (flips at an already-aligned phase).
extern int sentai_cam_genlock_auto(int set);
static mp_obj_t mod_sentai_cam_genlock_auto(size_t n_args, const mp_obj_t *args) {
    int set = (n_args >= 1) ? mp_obj_get_int(args[0]) : -1;
    return mp_obj_new_int(sentai_cam_genlock_auto(set));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_cam_genlock_auto_obj, 0, 1,
                                            mod_sentai_cam_genlock_auto);

// sentai.camera.autotune([on]) -> int
// Query / set the on-the-fly phase re-alignment (cam_tune task, default 1).
extern int sentai_cam_autotune(int set);
static mp_obj_t mod_sentai_cam_autotune(size_t n_args, const mp_obj_t *args) {
    int set = (n_args >= 1) ? (mp_obj_get_int(args[0]) ? 1 : 0) : -1;
    return mp_obj_new_int(sentai_cam_autotune(set));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_cam_autotune_obj, 0, 1,
                                            mod_sentai_cam_autotune);

// sentai.camera.ratio_unit([n]) -> int
// Granularity of ratio(a,b): 1 = per sensor frame (cam0,cam1,cam0,...),
// 2 = legacy FB2 pairs (cam0,cam0,cam1,cam1,...).  Set to 1 automatically
// when the sensors are phase-aligned (pre-trim / genlock), back to 2 while
// the drift monitor protects.  (OP-S10-W23-T14)
extern int sentai_cam_ratio_unit(int set);
static mp_obj_t mod_sentai_cam_ratio_unit(size_t n_args, const mp_obj_t *args) {
    int set = (n_args >= 1) ? mp_obj_get_int(args[0]) : -1;
    return mp_obj_new_int(sentai_cam_ratio_unit(set));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_cam_ratio_unit_obj, 0, 1,
                                            mod_sentai_cam_ratio_unit);

// sentai.camera.flip_delay_us([us]) -> int
// Delay between CSI FB-done and the MUX flip (GPT1 output compare).
// Default VBLANK/2 (271 us at VGA45, follows the frame rate, EXP-s289); a value set here holds until the next
// camera init.  0 = legacy immediate flip in the CSI ISR (races the old
// sensor's Frame-End packet -> CSI2RX wedge, audit F16; diagnostics only).
extern int sentai_cam_flip_delay_us(int set);
static mp_obj_t mod_sentai_cam_flip_delay_us(size_t n_args, const mp_obj_t *args) {
    int set = (n_args >= 1) ? mp_obj_get_int(args[0]) : -1;
    return mp_obj_new_int(sentai_cam_flip_delay_us(set));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_cam_flip_delay_us_obj, 0, 1,
                                            mod_sentai_cam_flip_delay_us);

// sentai.camera.pretrim() -> lines applied (>0) or negative code
// Open-loop removal of the start-order phase offset on cam0 (no MUX flip).
extern int sentai_cam_pretrim(void);
static mp_obj_t mod_sentai_cam_pretrim(void) {
    return mp_obj_new_int(sentai_cam_pretrim());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_cam_pretrim_obj, mod_sentai_cam_pretrim);

// sentai.camera.phase() -> (phi_us, T_us) or negative int
// One ~1.6 s measurement of the inter-sensor phase (alternates 1:1 while
// dequeuing; restores the caller's ratio and camera).  Errors: -1 camera
// off, -10 detection pipeline running, -30 not measurable.
extern int sentai_cam_phase_measure(int32_t* phi_us, uint32_t* T_us);
static mp_obj_t mod_sentai_cam_phase(void) {
    int32_t phi = 0; uint32_t T = 0;
    int rc = sentai_cam_phase_measure(&phi, &T);
    if (rc != 0) return mp_obj_new_int(rc);
    mp_obj_t it[2] = { mp_obj_new_int(phi), mp_obj_new_int_from_uint(T) };
    return mp_obj_new_tuple(2, it);
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_cam_phase_obj, mod_sentai_cam_phase);

// sentai.camera.peek_col(x=40) -> (tag_task, tag_isr, bytes[480], idx, ts_us, now_us)
// EXP-s251: B-channel profile of column x over every row of ONE dequeued
// buffer, plus the two per-buffer camera tags.  Roll/seam-sensitive oracle
// for the dual-camera alternation work (pair with test patterns 0x84/0x8C).
extern int sentai_cam_peek_col_byte(int x, int byte, uint8_t* dst, int rows, int32_t* out3);
extern volatile uint32_t g_runtime_cam_h;   // 480 or 960 (W24-T11)
// sentai.camera.peek_col(x=40, byte=0): byte 0 = B/X of the XYUV pixel (legacy),
// byte 1 = Y1 of a packed YUV420 pixel pair (EXP-s266)
static mp_obj_t mod_sentai_cam_peek_col(size_t n_args, const mp_obj_t *args) {
    int x = (n_args >= 1) ? mp_obj_get_int(args[0]) : 40;
    int byte = (n_args >= 2) ? mp_obj_get_int(args[1]) : 0;
    static uint8_t col[1024];
    int rows = (int)g_runtime_cam_h;
    if (rows <= 0 || rows > 1024) rows = 480;
    int32_t o[5];
    int rc = sentai_cam_peek_col_byte(x, byte, col, rows, o);
    if (rc != 0) {
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("peek_col failed"));
    }
    mp_obj_t items[6] = {
        mp_obj_new_int(o[1]), mp_obj_new_int(o[2]),
        mp_obj_new_bytes(col, rows),
        mp_obj_new_int(o[0]),
        mp_obj_new_int_from_uint((uint32_t)o[3]),
        mp_obj_new_int_from_uint((uint32_t)o[4]),
    };
    return mp_obj_new_tuple(6, items);
}

// sentai.camera.frame_log(n=64) -> list of (ts_us, idx, cam, seq), oldest
// first: the last n CSI FB-done events as recorded by the frame-complete
// hook (EXP-s251).  ts is GPT1 microseconds (wraps at 2^32).
extern int sentai_cam_frame_log(int n, uint32_t* ts, uint8_t* idx,
                                uint8_t* cam, uint16_t* seq);
static mp_obj_t mod_sentai_cam_frame_log(size_t n_args, const mp_obj_t *args) {
    int n = (n_args >= 1) ? mp_obj_get_int(args[0]) : 64;
    if (n < 1) n = 1;
    if (n > 64) n = 64;
    static uint32_t ts[64]; static uint8_t idx[64]; static uint8_t cam[64];
    static uint16_t seq[64];
    int got = sentai_cam_frame_log(n, ts, idx, cam, seq);
    mp_obj_t lst = mp_obj_new_list(0, NULL);
    for (int k = 0; k < got; k++) {
        mp_obj_t it[4] = { mp_obj_new_int_from_uint(ts[k]), mp_obj_new_int(idx[k]),
                           mp_obj_new_int(cam[k]), mp_obj_new_int(seq[k]) };
        mp_obj_list_append(lst, mp_obj_new_tuple(4, it));
    }
    return lst;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_cam_frame_log_obj, 0, 1,
                                            mod_sentai_cam_frame_log);
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_cam_peek_col_obj, 0, 2,
                                            mod_sentai_cam_peek_col);

// sentai.camera.peek_row(len=64) -> bytes
// Grab the latest frame and return the first `len` bytes of its
// XRGB8888 framebuffer.  Used to inspect OV5640 embedded data
// lines (when 0x501F bit 7 is set) — the per-frame metadata
// (frame counter, AGC, exposure, etc.) lands at byte 0.
extern int sentai_cam_peek_first_row(uint8_t* dst, int len);
#ifdef __arm__
static uint8_t s_peek_row_buf[4096] __attribute__((section(".sdram_bss"), aligned(4)));
#else
static uint8_t s_peek_row_buf[4096];
#endif
static mp_obj_t mod_sentai_cam_peek_row(size_t n_args, const mp_obj_t *args) {
    int len = (n_args >= 1) ? mp_obj_get_int(args[0]) : 64;
    if (len < 1)    len = 1;
    if (len > 4096) len = 4096;
    int got = sentai_cam_peek_first_row(s_peek_row_buf, len);
    if (got <= 0) {
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("peek_row failed"));
    }
    return mp_obj_new_bytes(s_peek_row_buf, got);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_cam_peek_row_obj,
                                            0, 1, mod_sentai_cam_peek_row);

// sentai.camera.buf_id_dump() -> tuple of 18 ints
//   (isr0..isr3, isr_writes, isr_idx_miss, isr_skip_both,
//    task0..task3, task_writes, task_unknown,
//    csi0..csi3, csi_hook_fires)
//
// CSI = build #893+ authoritative path: NXP fsl_csi.c calls
// coralmicro_csi_on_frame_complete(addr) at the EXACT moment a
// real frame is queued for the consumer.  csi_hook_fires increments
// only on accepted frames, so it should match sensor frame count.
extern volatile uint8_t  g_cam_buf_id[];
extern volatile uint8_t  g_cam_buf_id_task[];
extern volatile uint8_t  g_cam_buf_id_csi[];
extern volatile uint32_t g_cam_buf_tag_writes;
extern volatile uint32_t g_cam_buf_tag_idx_miss;
extern volatile uint32_t g_cam_buf_tag_skip_both;
extern volatile uint32_t g_cam_buf_task_writes;
extern volatile uint32_t g_cam_buf_task_unknown;
extern volatile uint32_t g_cam_csi_hook_fires;
static mp_obj_t mod_sentai_cam_buf_id_dump(void) {
    mp_obj_t items[18] = {
        mp_obj_new_int(g_cam_buf_id[0]),
        mp_obj_new_int(g_cam_buf_id[1]),
        mp_obj_new_int(g_cam_buf_id[2]),
        mp_obj_new_int(g_cam_buf_id[3]),
        mp_obj_new_int_from_uint(g_cam_buf_tag_writes),
        mp_obj_new_int_from_uint(g_cam_buf_tag_idx_miss),
        mp_obj_new_int_from_uint(g_cam_buf_tag_skip_both),
        mp_obj_new_int(g_cam_buf_id_task[0]),
        mp_obj_new_int(g_cam_buf_id_task[1]),
        mp_obj_new_int(g_cam_buf_id_task[2]),
        mp_obj_new_int(g_cam_buf_id_task[3]),
        mp_obj_new_int_from_uint(g_cam_buf_task_writes),
        mp_obj_new_int_from_uint(g_cam_buf_task_unknown),
        mp_obj_new_int(g_cam_buf_id_csi[0]),
        mp_obj_new_int(g_cam_buf_id_csi[1]),
        mp_obj_new_int(g_cam_buf_id_csi[2]),
        mp_obj_new_int(g_cam_buf_id_csi[3]),
        mp_obj_new_int_from_uint(g_cam_csi_hook_fires),
    };
    return mp_obj_new_tuple(18, items);
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_cam_buf_id_dump_obj, mod_sentai_cam_buf_id_dump);

// sentai.camera.dirty_skip_n(n) -> int (returns previous value)
// Build #952 — set the count of consecutive FB-done buffers to mark
// dirty after each MUX flip.  N=1 = only the in-flight buffer.
// Sweep N=1..6 to find the sweet spot for a given ratio.
extern volatile uint32_t g_cam_dirty_consecutive_n;
static mp_obj_t mod_sentai_cam_dirty_skip_n(mp_obj_t n_o) {
    int n = mp_obj_get_int(n_o);
    if (n < 0) n = 0;
    if (n > 8) n = 8;
    uint32_t prev = g_cam_dirty_consecutive_n;
    g_cam_dirty_consecutive_n = (uint32_t)n;
    return mp_obj_new_int_from_uint(prev);
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_sentai_cam_dirty_skip_n_obj,
                                  mod_sentai_cam_dirty_skip_n);

// sentai.camera.flip_stats() -> tuple
//   (vblank_flips, deferred, deferred_streak, forced,
//    isr_count, isr_us_last, isr_us_max, isr_us_avg,
//    h_lt50, h_50_99, h_100_199, h_200_499, h_500_999, h_ge1000)
//
// Build #924 — measure CSI ISR latency + VBLANK gate behaviour.
// Used by diag/_t_pattern_31.py post-test to decide whether the
// 10 % residual mistag rate is bound by ISR latency (gate would
// help) or by tag-write race (gate is irrelevant — see
// agent.md §9.2).
/* Build #958: flip_stats() removed to free m_text for the new
 * sentai_cam_set_fps path.  The diagnostic counters
 * (g_cam_vblank_flips, g_cam_buf_dirty_marks, etc.) remain in DTCM
 * and can be exposed again later if needed. */

// sentai.camera.grabbed_id() -> 0/1 / -1 if not yet set.
// Per-buffer tagged source of the buffer returned by the most recent
// grab call (cam_grab_latest).  Tag was written by CSI ISR at the
// buffer's FB-done event, so it reflects which camera actually wrote
// the bytes — independent of any subsequent MUX flips.
extern int sentai_cam_grabbed_id(void);
static mp_obj_t mod_sentai_cam_grabbed_id(void) {
    return mp_obj_new_int(sentai_cam_grabbed_id());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_cam_grabbed_id_obj, mod_sentai_cam_grabbed_id);

// sentai.camera.frame_count() -> int
// Monotonic counter gated on the CSI fb2_done flag alone
// (camera_support.c:432), NOT raw ISR entries.
//
// CORRECTED 2026-09-04 (EXP-s246 iter2 PHASE0): this ticks at HALF the
// sensor rate — measured 22.0 Hz against a 45 fps sensor over a 2 s
// window.  The previous comment here claimed "one tick = one actual
// sensor frame captured", which is wrong and is the false claim
// [[csi-isr-is-timing-sensitive]] flagged.  For a true per-frame count
// use sentai.camera.sensor_frames() below.
//
// Consequence worth knowing: the ratio-alternate scheduler keys its
// modulo off this counter, so ratio(1,1) flips the MUX once per TWO
// sensor frames.
static mp_obj_t mod_sentai_cam_frame_count(void) {
    return mp_obj_new_int(sentai_cam_get_frame_seq());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_cam_frame_count_obj, mod_sentai_cam_frame_count);

// sentai.camera.sensor_frames() -> int
// True per-sensor-frame counter: the CSI ISR bumps it on fb1_done OR
// fb2_done (camera_support.c:434), so one tick = one frame off the
// sensor.  This is the counter to dedup on when every frame matters —
// EXP-s246 needs it to tell a DROPPED frame from a merely unobserved one.
extern uint32_t sentai_cam_get_sensor_frames(void);
static mp_obj_t mod_sentai_cam_sensor_frames(void) {
    return mp_obj_new_int_from_uint(sentai_cam_get_sensor_frames());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_cam_sensor_frames_obj,
                                  mod_sentai_cam_sensor_frames);

// sentai.camera.rotate(cam_id, degrees) -> int (0=ok)
// cam_id: 0=front, 1=back.  degrees: 0, 90, 180, 270.
static mp_obj_t mod_sentai_cam_rotate(mp_obj_t cam_obj, mp_obj_t deg_obj) {
    int cam_id = mp_obj_get_int(cam_obj);
    int degrees = mp_obj_get_int(deg_obj);
    return mp_obj_new_int(sentai_cam_rotate(cam_id, degrees));
}
static MP_DEFINE_CONST_FUN_OBJ_2(mod_sentai_cam_rotate_obj, mod_sentai_cam_rotate);

// sentai.camera.aec_set(cam_id, high, low) -> int
//
// Tune the OV5640 auto-exposure target luminance range:
//   high: stable-range target high (0x10..0xF0; ≈target/255)
//   low:  stable-range target low  (0x10..high)
// Fast-zone thresholds scaled around the same target.
//
// Reference points (write with either preset for A/B testing):
//   NXP default  : high=0x30 low=0x28  → ≈18% target (dim indoors)
//   OmniVision AN: high=0x78 low=0x68  → ≈45% target (general)
//   Bright room  : high=0x60 low=0x50  → ≈35% target (mid)
extern int sentai_cam_aec_set(int cam_id, int high, int low);
static mp_obj_t mod_sentai_cam_aec_set(mp_obj_t cam_o, mp_obj_t hi_o, mp_obj_t lo_o) {
    return mp_obj_new_int(sentai_cam_aec_set(
        mp_obj_get_int(cam_o), mp_obj_get_int(hi_o), mp_obj_get_int(lo_o)));
}
static MP_DEFINE_CONST_FUN_OBJ_3(mod_sentai_cam_aec_set_obj, mod_sentai_cam_aec_set);

// sentai.camera.gain_ceiling_set(cam_id, ceiling_u10)
// 10-bit cap for AGC (0x010..0x3FF, units of 1/16× gain).
//   0x07C = NXP default ≈ 7.75× (too low for dim indoor)
//   0x0F8 = 15.5×
//   0x1F0 = 31× (recommended for low-light; noisier)
//   0x3FF = max (62.9×)
extern int sentai_cam_gain_ceiling_set(int cam_id, int ceiling);
static mp_obj_t mod_sentai_cam_gain_ceiling_set(mp_obj_t cam_o, mp_obj_t c_o) {
    return mp_obj_new_int(sentai_cam_gain_ceiling_set(
        mp_obj_get_int(cam_o), mp_obj_get_int(c_o)));
}
static MP_DEFINE_CONST_FUN_OBJ_2(mod_sentai_cam_gain_ceiling_set_obj,
                                 mod_sentai_cam_gain_ceiling_set);

// sentai.camera.test_pattern(cam_id, mode) — synthetic-pattern mode
//   0 = OFF  (restore AEC/AGC auto, normal capture)
//   1 = BLACK (force minimum exposure + gain → near-zero pixels)
//   2 = WHITE (force max exposure + gain → near-saturated pixels)
// Used by sentai.pipeline.calibrate(synthetic=True) to verify
// cam_id ground-truth via pixel content (cam0=BLACK, cam1=WHITE).
extern int sentai_cam_test_pattern(int cam_id, int mode);
static mp_obj_t mod_sentai_cam_test_pattern(mp_obj_t cam_o, mp_obj_t mode_o) {
    return mp_obj_new_int(sentai_cam_test_pattern(
        mp_obj_get_int(cam_o), mp_obj_get_int(mode_o)));
}
static MP_DEFINE_CONST_FUN_OBJ_2(mod_sentai_cam_test_pattern_obj,
                                  mod_sentai_cam_test_pattern);

// sentai.camera.isp_preset(cam_id, name) — apply a bundled set of
// OV5640 ISP registers tuned for a specific scene type.
// name: "nxp_stock" | "bright_indoor" | "daylight" | "low_light"
extern int sentai_cam_isp_preset(int cam_id, const char* name);
static mp_obj_t mod_sentai_cam_isp_preset(mp_obj_t cam_o, mp_obj_t name_o) {
    const char* name = mp_obj_str_get_str(name_o);
    return mp_obj_new_int(sentai_cam_isp_preset(mp_obj_get_int(cam_o), name));
}
static MP_DEFINE_CONST_FUN_OBJ_2(mod_sentai_cam_isp_preset_obj,
                                 mod_sentai_cam_isp_preset);

// sentai.camera.reg_read(cam_id, reg) -> int value (0..255) or -1 on fail
// sentai.camera.reg_write(cam_id, reg, val) -> 0 ok, neg on fail
// Raw SCCB access for debugging the ISP — verify that writes stick,
// read current exposure/gain values, etc.
extern int sentai_cam_reg_read(int cam_id, int reg);
extern int sentai_cam_reg_write(int cam_id, int reg, int val);
static mp_obj_t mod_sentai_cam_reg_read(mp_obj_t cam_o, mp_obj_t reg_o) {
    return mp_obj_new_int(sentai_cam_reg_read(mp_obj_get_int(cam_o),
                                              mp_obj_get_int(reg_o)));
}
static MP_DEFINE_CONST_FUN_OBJ_2(mod_sentai_cam_reg_read_obj,
                                 mod_sentai_cam_reg_read);
static mp_obj_t mod_sentai_cam_reg_write(mp_obj_t cam_o, mp_obj_t reg_o,
                                          mp_obj_t val_o) {
    return mp_obj_new_int(sentai_cam_reg_write(mp_obj_get_int(cam_o),
                                               mp_obj_get_int(reg_o),
                                               mp_obj_get_int(val_o)));
}
static MP_DEFINE_CONST_FUN_OBJ_3(mod_sentai_cam_reg_write_obj,
                                 mod_sentai_cam_reg_write);

// sentai.camera.load_regs(cam[, path]) -> int.  W24-T22: apply a per-module
// register set ("ADDR VAL" hex lines) from the user partition to the sensor on
// connector `cam`, in group-hold batches.  Default path /cam/cam<N>.regs (the
// file camera.init() applies automatically).  Returns registers written, 0 if
// the file is absent, <0 on error (see sentai_cam_apply_regs_file).
extern int sentai_cam_apply_regs_file(int cam_id, const char* path);
static mp_obj_t mod_sentai_cam_load_regs(size_t n_args, const mp_obj_t *args) {
    int cam = mp_obj_get_int(args[0]);
    char dflt[20];
    snprintf(dflt, sizeof(dflt), "/cam/cam%d.regs", cam);
    const char* path = (n_args > 1) ? mp_obj_str_get_str(args[1]) : dflt;
    return mp_obj_new_int(sentai_cam_apply_regs_file(cam, path));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_cam_load_regs_obj, 1, 2,
                                            mod_sentai_cam_load_regs);

// sentai.camera.ratio([a, b]) -> (a, b)
//
// Read/write the stateless auto-alternate schedule.  When both `a` and
// `b` are > 0, the CSI ISR flips the MUX so that cam0 owns `a` frames
// per (a+b)-frame cycle and cam1 owns the other `b` frames — all with
// the glitch-free EOF-VBLANK timing.  Either zero disables the
// scheduler; manual `sentai.camera.select()` continues to work and
// always wins.  Values are clamped to [0, 1000]; out-of-range raises
// ValueError.
extern int  sentai_cam_ratio_set(uint32_t a, uint32_t b);
extern void sentai_cam_ratio_get(uint32_t* a, uint32_t* b);
static mp_obj_t mod_sentai_cam_ratio(size_t n_args, const mp_obj_t *args) {
    uint32_t a = 0, b = 0;
    sentai_cam_ratio_get(&a, &b);
    mp_obj_t prev[2] = { mp_obj_new_int(a), mp_obj_new_int(b) };
    if (n_args == 2) {
        int na = mp_obj_get_int(args[0]);
        int nb = mp_obj_get_int(args[1]);
        if (na < 0 || nb < 0 ||
            sentai_cam_ratio_set((uint32_t)na, (uint32_t)nb) != 0) {
            mp_raise_ValueError(MP_ERROR_TEXT("ratio requires 0..1000 each"));
        }
    } else if (n_args != 0) {
        mp_raise_ValueError(MP_ERROR_TEXT("ratio() takes 0 or 2 args"));
    }
    return mp_obj_new_tuple(2, prev);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_cam_ratio_obj,
                                            0, 2, mod_sentai_cam_ratio);

// sentai.camera.switch_drain([n]) -> int (previous value)
//
// Read/write the post-switch drain threshold: number of fresh ISR frames
// required after a MUX flip before get_raw_with_recovery returns a frame.
// Default 2 (one possibly-mixed frame + one fully-new frame).  Accepts
// n in [1,10]; raises ValueError otherwise.  A/B runtime toggle used by
// experiment E17 to inspect post-switch image artifacts at threshold=1.
extern uint32_t sentai_cam_switch_drain_get(void);
extern int      sentai_cam_switch_drain_set(uint32_t n);
static mp_obj_t mod_sentai_cam_switch_drain(size_t n_args, const mp_obj_t *args) {
    int prev = (int) sentai_cam_switch_drain_get();
    if (n_args >= 1) {
        int v = mp_obj_get_int(args[0]);
        if (sentai_cam_switch_drain_set((uint32_t) v) != 0) {
            mp_raise_ValueError(MP_ERROR_TEXT("switch_drain must be 1..10"));
        }
    }
    return mp_obj_new_int(prev);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_cam_switch_drain_obj,
                                            0, 1, mod_sentai_cam_switch_drain);

// ───────────────────────────────────────────────────────────────────
// sentai_camera_grab_gray_zerocopy — C-side hook used by sentai.aruco
// (OP-S6-W3) so the ArUco detector runs on the latest CSI frame
// WITHOUT copying the 76 KB image buffer across the MicroPython
// binding boundary.  Per CLAUDE.md compute-in-C principle.
//
// Phase 1b dual-path (2026-05-17):
//   1. FAST: read from sentai_prep SLOT_GRAY_NATIVE if the slot is
//      enabled by a consumer (refcount > 0) AND the pipeline is
//      running.  Returns the latest slot pointer + seq — ZERO PXP
//      work on this call path (PXP already ran in PrepTask).
//   2. FALLBACK: on-demand PXP via sentai_pxp_xrgb_to_y8 if no slot
//      is published yet (pipeline not started, or first frame).
//      Same logic as the original implementation.
//
// Why dual-path: the operator architecture expects continuous slot
// publishing once pipeline starts ([[no-heavy-data-through-mp]]).
// But consumer code (sentai.aruco mission scripts) shouldn't break
// when pipeline isn't running — that's why fallback exists.
// ───────────────────────────────────────────────────────────────────
extern int sentai_cam_grab_latest_cam(uint8_t** raw, int* cam);
extern int sentai_detection_is_running(void);
extern int sentai_cam_get_width(void);
extern int sentai_cam_get_height(void);
extern int sentai_camera_backend_publish_prep_once(void);
extern int sentai_pxp_xrgb_to_y8(const uint8_t* src, int src_w, int src_h,
                                  uint8_t* dst, int dst_w, int dst_h);

#include "sentai_prep.h"

// sentai.camera.prep_enable(slot_id) -> new refcount.
// Debug/experiment hook: enables a shared prep slot without starting the TPU
// detection pipeline.  Slot ids are sentai_prep_slot_id_t values.
static mp_obj_t mod_sentai_cam_prep_enable(mp_obj_t slot_obj) {
    int slot = mp_obj_get_int(slot_obj);
    return mp_obj_new_int(sentai_prep_slot_enable((sentai_prep_slot_id_t)slot));
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_sentai_cam_prep_enable_obj,
                                  mod_sentai_cam_prep_enable);

// sentai.camera.prep_disable(slot_id) -> new refcount.
static mp_obj_t mod_sentai_cam_prep_disable(mp_obj_t slot_obj) {
    int slot = mp_obj_get_int(slot_obj);
    return mp_obj_new_int(sentai_prep_slot_disable((sentai_prep_slot_id_t)slot));
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_sentai_cam_prep_disable_obj,
                                  mod_sentai_cam_prep_disable);

// sentai.camera.prep_once() -> int.
// Publishes enabled prep slots from the latest camera/virtual-camera frame.
// No TPU model, no InferTask, no detection queue.
static mp_obj_t mod_sentai_cam_prep_once(void) {
    return mp_obj_new_int(sentai_camera_backend_publish_prep_once());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_cam_prep_once_obj,
                                  mod_sentai_cam_prep_once);

// sentai.camera.prep_reset() -> None.
static mp_obj_t mod_sentai_cam_prep_reset(void) {
    sentai_prep_reset_stats();
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_cam_prep_reset_obj,
                                  mod_sentai_cam_prep_reset);

// sentai.camera.prep_stats() -> dict.
static mp_obj_t mod_sentai_cam_prep_stats(void) {
    sentai_prep_stats_t st;
    sentai_prep_get_stats(&st);
    mp_obj_t d = mp_obj_new_dict(6);
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_frames_total),
                      mp_obj_new_int_from_uint(st.frames_total));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_frames_with_aux),
                      mp_obj_new_int_from_uint(st.frames_with_aux));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_producer_overruns),
                      mp_obj_new_int_from_uint(st.producer_overruns));
    mp_obj_t refs[SENTAI_PREP_SLOT_COUNT];
    mp_obj_t seqs[SENTAI_PREP_SLOT_COUNT];
    for (int i = 0; i < SENTAI_PREP_SLOT_COUNT; ++i) {
        refs[i] = mp_obj_new_int(st.slot_refcount[i]);
        seqs[i] = mp_obj_new_int_from_uint(st.slot_seq[i]);
    }
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_slot_refcount),
                      mp_obj_new_tuple(SENTAI_PREP_SLOT_COUNT, refs));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_slot_seq),
                      mp_obj_new_tuple(SENTAI_PREP_SLOT_COUNT, seqs));
    return d;
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_cam_prep_stats_obj,
                                  mod_sentai_cam_prep_stats);

#define SENTAI_ARUCO_GRAY_W 320
#define SENTAI_ARUCO_GRAY_H 240

// Ping-pong [2] scratch used only by the FALLBACK on-demand path.  When the
// slot path is active, these buffers are dormant.  64-byte aligned for PXP DMA.
static uint8_t s_aruco_gray_buf[2][SENTAI_ARUCO_GRAY_W * SENTAI_ARUCO_GRAY_H]
    __attribute__((section(".sdram_bss"), aligned(64)));
static uint32_t s_aruco_gray_idx = 0;

int sentai_camera_grab_gray_zerocopy(const uint8_t** out_buf,
                                      int* out_w, int* out_h,
                                      uint32_t* out_seq,
                                      uint32_t* out_ts_ms) {
    if (!out_buf || !out_w || !out_h) return -1;

    // Fast path: slot already populated by PrepTask.
    {
        const uint8_t* slot_buf = NULL;
        int sw = 0, sh = 0;
        uint32_t sseq = 0;
        if (sentai_prep_slot_get(SENTAI_PREP_SLOT_GRAY_NATIVE,
                                  &slot_buf, &sw, &sh, &sseq) == 0) {
            *out_buf = slot_buf;
            *out_w   = sw;
            *out_h   = sh;
            *out_seq = sseq;
            if (out_ts_ms) *out_ts_ms = (uint32_t)xTaskGetTickCount();
            return 0;
        }
    }

    // Fallback: pipeline not running OR slot not enabled.  Refuse if the
    // detection pipeline owns DEMO_PXP so fallback never races PrepTask.
    if (sentai_detection_is_running()) return -10;
    // W24-T20: packed YUV420 frames are not XRGB; the PXP Y8 pass would
    // return a garbage grey image with rc 0.  Refuse (aruco/whycon report -1).
    if (sentai_cam_get_packed420()) return -1;
    uint8_t* xrgb = NULL;
    int idx = sentai_cam_grab_latest_cam(&xrgb, NULL);
    if (idx < 0 || !xrgb) return -1;
    const int W = sentai_cam_get_width();     // SOURCE geometry (runtime)
    const int H = sentai_cam_get_height();
    if (W <= 0 || H <= 0) {
        sentai_cam_return_raw(idx);
        return -1;
    }
    uint8_t* dst = s_aruco_gray_buf[s_aruco_gray_idx++ & 1u];
    if (sentai_pxp_xrgb_to_y8(xrgb, W, H,
                                dst,
                                SENTAI_ARUCO_GRAY_W,
                                SENTAI_ARUCO_GRAY_H) != 0) {
        sentai_cam_return_raw(idx);
        return -1;
    }
    sentai_cam_return_raw(idx);
    *out_buf = dst;
    *out_w   = SENTAI_ARUCO_GRAY_W;
    *out_h   = SENTAI_ARUCO_GRAY_H;
    *out_seq = sentai_cam_get_frame_seq();
    if (out_ts_ms) *out_ts_ms = (uint32_t)xTaskGetTickCount();
    return 0;
}

// ---- module table ----
static const mp_rom_map_elem_t sentai_camera_globals_table[] = {
    { MP_ROM_QSTR(MP_QSTR___name__),   MP_ROM_QSTR(MP_QSTR_camera) },
    { MP_ROM_QSTR(MP_QSTR_init),       MP_ROM_PTR(&mod_sentai_cam_init_obj) },
    { MP_ROM_QSTR(MP_QSTR_stop),       MP_ROM_PTR(&mod_sentai_cam_stop_obj) },
    { MP_ROM_QSTR(MP_QSTR_power_rails), MP_ROM_PTR(&mod_sentai_cam_power_rails_obj) },
    { MP_ROM_QSTR(MP_QSTR_jpeg),       MP_ROM_PTR(&mod_sentai_cam_jpeg_obj) },
    { MP_ROM_QSTR(MP_QSTR_to_tensor),  MP_ROM_PTR(&mod_sentai_cam_to_tensor_obj) },
    { MP_ROM_QSTR(MP_QSTR_save_jpeg),  MP_ROM_PTR(&mod_sentai_cam_save_jpeg_obj) },
    { MP_ROM_QSTR(MP_QSTR_save_raw),   MP_ROM_PTR(&mod_sentai_cam_save_raw_obj) },
    { MP_ROM_QSTR(MP_QSTR_resolution),     MP_ROM_PTR(&mod_sentai_cam_resolution_obj) },
    { MP_ROM_QSTR(MP_QSTR_set_resolution), MP_ROM_PTR(&mod_sentai_cam_set_resolution_obj) },
    { MP_ROM_QSTR(MP_QSTR_set_hw),         MP_ROM_PTR(&mod_sentai_cam_set_hw_obj) },
    { MP_ROM_QSTR(MP_QSTR_native_res), MP_ROM_PTR(&mod_sentai_cam_native_res_obj) },
    { MP_ROM_QSTR(MP_QSTR_select),     MP_ROM_PTR(&mod_sentai_cam_select_obj) },
    { MP_ROM_QSTR(MP_QSTR_yuv_mode),   MP_ROM_PTR(&mod_sentai_cam_yuv_mode_obj) },
    { MP_ROM_QSTR(MP_QSTR_csi_mode),   MP_ROM_PTR(&mod_sentai_cam_csi_mode_obj) },
    { MP_ROM_QSTR(MP_QSTR_packed420),  MP_ROM_PTR(&mod_sentai_cam_packed420_obj) },
    { MP_ROM_QSTR(MP_QSTR_pxp_block16), MP_ROM_PTR(&mod_sentai_cam_pxp_block16_obj) },
    { MP_ROM_QSTR(MP_QSTR_chase_test), MP_ROM_PTR(&mod_sentai_cam_chase_test_obj) },
    { MP_ROM_QSTR(MP_QSTR_csi_geom),   MP_ROM_PTR(&mod_sentai_cam_csi_geom_obj) },
    { MP_ROM_QSTR(MP_QSTR_csi_settle), MP_ROM_PTR(&mod_sentai_cam_csi_settle_obj) },
    { MP_ROM_QSTR(MP_QSTR_yuv420_test), MP_ROM_PTR(&mod_sentai_cam_yuv420_test_obj) },
    { MP_ROM_QSTR(MP_QSTR_play),       MP_ROM_PTR(&mod_sentai_cam_play_obj) },
    { MP_ROM_QSTR(MP_QSTR_replay),     MP_ROM_PTR(&mod_sentai_cam_replay_obj) },
    { MP_ROM_QSTR(MP_QSTR_play_stop),  MP_ROM_PTR(&mod_sentai_cam_play_stop_obj) },
    { MP_ROM_QSTR(MP_QSTR_playing),    MP_ROM_PTR(&mod_sentai_cam_playing_obj) },
    { MP_ROM_QSTR(MP_QSTR_prep_enable),  MP_ROM_PTR(&mod_sentai_cam_prep_enable_obj) },
    { MP_ROM_QSTR(MP_QSTR_prep_disable), MP_ROM_PTR(&mod_sentai_cam_prep_disable_obj) },
    { MP_ROM_QSTR(MP_QSTR_prep_once),    MP_ROM_PTR(&mod_sentai_cam_prep_once_obj) },
    { MP_ROM_QSTR(MP_QSTR_prep_reset),   MP_ROM_PTR(&mod_sentai_cam_prep_reset_obj) },
    { MP_ROM_QSTR(MP_QSTR_prep_stats),   MP_ROM_PTR(&mod_sentai_cam_prep_stats_obj) },
    { MP_ROM_QSTR(MP_QSTR_current_id),      MP_ROM_PTR(&mod_sentai_cam_current_id_obj) },
    { MP_ROM_QSTR(MP_QSTR_last_capture_id), MP_ROM_PTR(&mod_sentai_cam_last_capture_id_obj) },
    { MP_ROM_QSTR(MP_QSTR_stats),           MP_ROM_PTR(&mod_sentai_cam_stats_obj) },
    { MP_ROM_QSTR(MP_QSTR_grabbed_id),      MP_ROM_PTR(&mod_sentai_cam_grabbed_id_obj) },
    { MP_ROM_QSTR(MP_QSTR_buf_id_dump),     MP_ROM_PTR(&mod_sentai_cam_buf_id_dump_obj) },
    { MP_ROM_QSTR(MP_QSTR_dirty_skip_n),    MP_ROM_PTR(&mod_sentai_cam_dirty_skip_n_obj) },
    { MP_ROM_QSTR(MP_QSTR_peek_row),        MP_ROM_PTR(&mod_sentai_cam_peek_row_obj) },
    { MP_ROM_QSTR(MP_QSTR_peek5_b40),       MP_ROM_PTR(&mod_sentai_cam_peek5_b40_obj) },
    { MP_ROM_QSTR(MP_QSTR_peek5_tags),      MP_ROM_PTR(&mod_sentai_cam_peek5_tags_obj) },
    { MP_ROM_QSTR(MP_QSTR_peek_col),        MP_ROM_PTR(&mod_sentai_cam_peek_col_obj) },
    { MP_ROM_QSTR(MP_QSTR_genlock),         MP_ROM_PTR(&mod_sentai_cam_genlock_obj) },
    { MP_ROM_QSTR(MP_QSTR_genlock_auto),    MP_ROM_PTR(&mod_sentai_cam_genlock_auto_obj) },
    { MP_ROM_QSTR(MP_QSTR_autotune),        MP_ROM_PTR(&mod_sentai_cam_autotune_obj) },
    { MP_ROM_QSTR(MP_QSTR_pretrim),         MP_ROM_PTR(&mod_sentai_cam_pretrim_obj) },
    { MP_ROM_QSTR(MP_QSTR_flip_delay_us),   MP_ROM_PTR(&mod_sentai_cam_flip_delay_us_obj) },
    { MP_ROM_QSTR(MP_QSTR_ratio_unit),      MP_ROM_PTR(&mod_sentai_cam_ratio_unit_obj) },
    { MP_ROM_QSTR(MP_QSTR_phase),           MP_ROM_PTR(&mod_sentai_cam_phase_obj) },
    { MP_ROM_QSTR(MP_QSTR_frame_log),       MP_ROM_PTR(&mod_sentai_cam_frame_log_obj) },
    { MP_ROM_QSTR(MP_QSTR_fps),             MP_ROM_PTR(&mod_sentai_cam_fps_obj) },
    { MP_ROM_QSTR(MP_QSTR_frame_count),  MP_ROM_PTR(&mod_sentai_cam_frame_count_obj) },
    { MP_ROM_QSTR(MP_QSTR_sensor_frames), MP_ROM_PTR(&mod_sentai_cam_sensor_frames_obj) },
    { MP_ROM_QSTR(MP_QSTR_rotate),     MP_ROM_PTR(&mod_sentai_cam_rotate_obj) },
    { MP_ROM_QSTR(MP_QSTR_aec_set),    MP_ROM_PTR(&mod_sentai_cam_aec_set_obj) },
    { MP_ROM_QSTR(MP_QSTR_gain_ceiling_set), MP_ROM_PTR(&mod_sentai_cam_gain_ceiling_set_obj) },
    { MP_ROM_QSTR(MP_QSTR_isp_preset), MP_ROM_PTR(&mod_sentai_cam_isp_preset_obj) },
    { MP_ROM_QSTR(MP_QSTR_test_pattern), MP_ROM_PTR(&mod_sentai_cam_test_pattern_obj) },
    { MP_ROM_QSTR(MP_QSTR_reg_read),   MP_ROM_PTR(&mod_sentai_cam_reg_read_obj) },
    { MP_ROM_QSTR(MP_QSTR_reg_write),  MP_ROM_PTR(&mod_sentai_cam_reg_write_obj) },
    { MP_ROM_QSTR(MP_QSTR_load_regs),  MP_ROM_PTR(&mod_sentai_cam_load_regs_obj) },
    { MP_ROM_QSTR(MP_QSTR_switch_drain), MP_ROM_PTR(&mod_sentai_cam_switch_drain_obj) },
    { MP_ROM_QSTR(MP_QSTR_ratio),      MP_ROM_PTR(&mod_sentai_cam_ratio_obj) },
};
static MP_DEFINE_CONST_DICT(sentai_camera_globals, sentai_camera_globals_table);
static const mp_obj_module_t sentai_camera_module = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&sentai_camera_globals,
};
