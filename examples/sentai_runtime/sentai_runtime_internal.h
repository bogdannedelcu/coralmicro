// Internal cross-TU declarations for the modularized sentai_runtime sources.
// NOT included by bindings/modsentai_*.c, sim/, or emu/.
#pragma once

#include <cstdint>

extern "C" {
extern volatile uint32_t g_sentai_pxp_deadline_ms;

int sentai_pxp_scale(const uint8_t* src, int sw, int sh, uint8_t* dst, int dw, int dh);
int sentai_pxp_xrgb_to_y8(const uint8_t* src, int src_w, int src_h,
                          uint8_t* dst, int dst_w, int dst_h);
int sentai_pxp_xyuv_to_yuv420(const uint8_t* src, int src_w, int src_h,
                              uint8_t* y_dst, uint8_t* uv_dst);
int sentai_pxp_pack420_drop(const uint8_t* src, int w2, int h, uint8_t* dst);
int sentai_camera_get_yuv_mode(void);
}
