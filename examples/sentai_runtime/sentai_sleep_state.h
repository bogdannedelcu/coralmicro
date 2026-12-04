// OP-S10-W27 — Persist-on-Sleep Peripheral Snapshot & Two-Wave Wakeup Restore.
//
// Two-tier storage (system SPI NAND stays 100% read-only at runtime):
//   Tier 1: SNVS->LPGPR[0] free bits (12 bits, zero flash wear, instant at boot)
//           carries the one-shot restore flag + exact camera hardware mode so
//           Wave 1 can start camera.init() at ~263 ms in parallel with TPU DFU.
//   Tier 2: microSD FAT32 via FileX fault-tolerant journal (/sys/sleep_state.bin)
//           carries the full peripheral snapshot (camera details, all 3 TPU slots
//           + clock mode, mutually-exclusive UART2 owner, IMU tap, USB HTTP, LED,
//           verbose), protected by magic + schema version + IEEE CRC32, with
//           write-on-change (memcmp) and atomic temp+flush+rename.
//
// Safety invariants (embeded.md §1.4 & §10):
//   - Cold boot, sys.reset(), flashtool, recovery mode, and storage mode NEVER
//     auto-restore peripherals (kRestoreSnapshot == 0 -> clean slate).
//   - kRestoreSnapshot is one-shot (cleared immediately at boot -> no boot loops).
//   - Active actuators (servo, crazy.fly) and active capture loops (pipeline.start,
//     mic.start) are NEVER auto-started on wakeup.

#ifndef EXAMPLES_SENTAI_RUNTIME_SENTAI_SLEEP_STATE_H_
#define EXAMPLES_SENTAI_RUNTIME_SENTAI_SLEEP_STATE_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SENTAI_SLEEP_STATE_MAGIC    0x534C5031u  /* "SLP1" */
#define SENTAI_SLEEP_STATE_VERSION  1u
#define SENTAI_SLEEP_TPU_SLOTS      3
#define SENTAI_SLEEP_PATH_MAX       160

/* LPGPR[0] bit allocation (within the 12 already-free bits: 3..7 and 9..15):
 *   bits 31:16 : kMagic (0x5A79)
 *   bit  15    : cam_yuv_mode
 *   bit  14    : cam_streaming
 *   bits 13:11 : cam_mode (0..7: VGA 15/30/45/60/90, SXGA 15/22/30)
 *   bit  10    : cam_en (launch Wave-1 camera init at 263 ms)
 *   bit   9    : kRestoreSnapshot (one-shot wakeup restore enable)
 *   bit   8    : kFastBoot (cleared by apps/elf_loader)
 *   bits  7:6  : cam_genlock_auto (0/1/2)
 *   bits  5:4  : cam_flip ((hflip<<1)|vflip)
 *   bit   3    : cam_packed420
 *   bits  2:0  : armed wake sources (kArmRtc|kArmMotion|kArmSound)
 */
#define SENTAI_LPGPR_RESTORE_BIT    (1u << 9)
#define SENTAI_LPGPR_HINT_MASK      0xFEFAu      /* bits 3..7 and 9..15 */

typedef enum {
  SENTAI_UART_OWNER_NONE  = 0,
  SENTAI_UART_OWNER_CRAZY = 1,
  SENTAI_UART_OWNER_LINK  = 2,
  SENTAI_UART_OWNER_MESH  = 3,
  SENTAI_UART_OWNER_RAW   = 4,
} sentai_uart_owner_t;

typedef struct {
  uint32_t magic;
  uint16_t version;
  uint16_t struct_size;

  /* Camera */
  uint8_t  cam_initialized;
  uint8_t  cam_streaming;
  uint8_t  cam_yuv_mode;
  uint8_t  cam_packed420;
  int8_t   cam_hflip;
  int8_t   cam_vflip;
  uint8_t  cam_genlock_auto;
  uint8_t  cam_active_id;
  uint16_t cam_hw_w;
  uint16_t cam_hw_h;
  uint16_t cam_out_w;
  uint16_t cam_out_h;
  uint16_t cam_fps;
  uint16_t cam_ratio_a;
  uint16_t cam_ratio_b;
  uint16_t cam_reserved;

  /* Edge TPU (all slots: 0..SENTAI_SLEEP_TPU_SLOTS-1) */
  uint8_t  tpu_mode;            /* 0=kLow 1=kMedium 2=kHigh 3=kMax */
  uint8_t  tpu_slots_mask;      /* bit i = slot i loaded & ready */
  uint16_t tpu_reserved;
  char     tpu_slot_path[SENTAI_SLEEP_TPU_SLOTS][SENTAI_SLEEP_PATH_MAX];

  /* UART2 (LPUART6, mutually exclusive owner) */
  uint8_t  uart_owner;          /* sentai_uart_owner_t */
  uint8_t  link_sysid;
  uint8_t  link_compid;
  uint8_t  link_debug;
  uint32_t uart_baudrate;

  /* IMU / USB / IO / System */
  uint8_t  imu_tap_active;
  uint8_t  usb_httpd_active;
  uint8_t  io_led_on;
  uint8_t  sys_verbose;

  uint32_t crc32;               /* IEEE 802.3 CRC32 over bytes [0..offsetof(crc32)) */
} sentai_sleep_state_t;

typedef struct {
  uint8_t  active;              /* 1 if wakeup restore ran on this boot */
  uint8_t  from_lp;             /* 1 if Wave 1 (LPGPR0) ran */
  uint8_t  from_sd;             /* 1 if Wave 2 (/sys/sleep_state.bin) succeeded */
  uint8_t  crc_ok;              /* 1 if SD snapshot passed magic/version/CRC32 */
  uint8_t  camera_ok;           /* 1 if camera was restored */
  uint8_t  tpu_slots_mask;      /* bit i = slot i restored & ready */
  uint8_t  tpu_mode;            /* restored TPU mode (0..3) */
  uint8_t  imu_tap_ok;          /* 1 if IMU double-tap restored */
  uint8_t  uart_owner;          /* restored sentai_uart_owner_t */
  uint8_t  usb_ip_ok;           /* 1 if USB IP / httpd restored */
  uint8_t  led_on;              /* restored LED state */
  uint8_t  verbose;             /* restored verbose flag */
  uint32_t restore_ms;          /* elapsed ms for restore work */
} sentai_sleep_restored_t;

/* Called by sentai_power_boot_snapshot() on real sleep wake (armed != 0). */
void sentai_sleep_boot_latch(uint32_t boot_gpr0);

/* Returns 1 if this boot is a sleep wake with persist restore armed. */
int  sentai_sleep_restore_pending(void);

/* Wave 1 (~263 ms, app_main): launches background camera init from LPGPR0 hint. */
void sentai_sleep_start_wave1(void);

/* Wave 2 (~739 ms, fs_boot after SD+IMU): loads /sys/sleep_state.bin, finishes
 * camera regs/switch/ratio, restores UART2/IMU/USB/IO/TPU (all slots). */
void sentai_sleep_run_wave2(void);

/* Bounded wait for Wave-1 camera task if running on another FreeRTOS task.
 * Returns 1 when Wave 1 has completed (or was not running), 0 on timeout. */
int  sentai_sleep_wait_camera(uint32_t timeout_ms);

/* Capture live peripheral state into *out (with magic/version/size/CRC32). */
void sentai_sleep_capture_live(sentai_sleep_state_t* out);

/* Pack LPGPR[0] hint bits (bits 3..7 and 9..15) for a captured snapshot. */
uint32_t sentai_sleep_pack_lpgpr_hint(const sentai_sleep_state_t* st);

/* Persist live state to microSD (write-on-change, atomic temp+sync+rename) and
 * return LPGPR[0] hint bits.  dry != 0 prints what would be saved without I/O. */
uint32_t sentai_sleep_save_before_poweroff(int dry);

/* Query what was restored on this boot (always valid; active==0 on cold boot). */
void sentai_sleep_get_restored(sentai_sleep_restored_t* out);

/* Read and CRC-verify the persisted /sys/sleep_state.bin from microSD.
 * Returns 1 if valid, 0 if absent/unmounted/corrupt. */
int  sentai_sleep_read_persisted(sentai_sleep_state_t* out);

/* Remove /sys/sleep_state.bin from microSD and invalidate RAM cache.
 * Returns 1 if removed (or absent), 0 on error. */
int  sentai_sleep_clear_persisted(void);

/* Human-readable UART2 owner name ("none", "crazy", "link", "mesh", "uart"). */
const char* sentai_sleep_uart_owner_name(uint8_t owner);

#ifdef __cplusplus
}
#endif

#endif  /* EXAMPLES_SENTAI_RUNTIME_SENTAI_SLEEP_STATE_H_ */
