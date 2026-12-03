# EXP-s278 — RGB vs YUV420 on the same architecture, and what the PXP costs in each (2026-12-02)

Board rev 1.1 (58eb), build 1783 (PrepTask stage timers in GPT1 us, `prep_stats()['us_*']`).
Thesis configuration (Appendix A17): 640×480, camera 45 fps, loop off, InferTask throttle 45.
Models: RGB = `c2f_thick_rgb_relu_int8_edgetpu.tflite` (the ReLU export behind the thesis s241 RGB row,
copied from /data/Data/sentai_human/review/exports/edgetpu_relu/, md5 8a28ecd9…); YUV420 = the champion
`c2f_thick_yuv420_int8_edgetpu.tflite`. (A first trial with the SiLU RGB export ran a 57 ms invoke and is
not comparable; that file is kept on the card as `c2f_thick_rgb_silu_int8_edgetpu.tflite`.)
Arms alternate rgb, yuv, rgb, yuv; fresh boot each; 20 s windows; power from the FNB48S logger.

| full pipeline (run 2) | RGB | YUV420 |
|---|---:|---:|
| det/s | 27.9 | 45.0 |
| invoke (GPT1) | 34.23 ms | 21.27 ms |
| PXP per frame | 7.80 ms | 7.11 ms |
| after PXP (quant + overhead) | 0.36 ms | 0.38 ms |
| NMS | 0.80 ms | 0.68 ms |
| input bytes to the TPU | 921,600 | 460,800 |
| board power (both cameras on) | 2.03 W | 2.30 W |

- The PXP stage does not disappear in YUV mode: it still splits Y and UV planes (7.1 vs 7.8 ms). Only the
  colour conversion is gone. Thesis A17/§8.2.3 wording ("removes the PXP conversion stage") is imprecise.
- The speed-up (1.61×) comes from the invoke, i.e. half the bytes over USB. YUV runs at the camera rate.
- Run 1 (`rgb_vs_yuv_run1.json`) divided a reset-to-read count by the 20 s sleep: rates ~4 % high
  (28.8 / 46.4). Fixed in run 2 by reading the counter at the window edges (review R5, 2 Dec).
- The "prep only" phase does not time the PXP (prep_start runs a PrepTask branch without stage timers);
  its PXP columns are 0 and are not used.
