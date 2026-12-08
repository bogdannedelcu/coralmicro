// ============== sentai.sys — System control & anti-brick status ==============
// This file is #include'd from modsentai.c — do NOT compile separately.
//
// Provides:
//   sentai.sys.reset()          — flush crash log then NVIC_SystemReset
//   sentai.sys.recovery_mode()  — True if boot loop detected, running minimal REPL
//   sentai.sys.boot_attempts()  — Current SRC_GPR boot attempt counter value
//   sentai.sys.peek32(addr)     — Read one 32-bit word (diagnostics; ARM only)

// C API implemented in sentai_runtime.cc (extern "C" linkage)
extern bool    sentai_is_recovery_mode(void);
extern unsigned int sentai_get_boot_attempts(void);
extern void    sentai_sys_do_reset(void);

// sentai.sys.reset() → None
// Flushes crash log and triggers a clean software reset.
static mp_obj_t mod_sentai_sys_reset(void) {
    sentai_sys_do_reset();  // logs + NVIC_SystemReset — never returns
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_sys_reset_obj, mod_sentai_sys_reset);

// sentai.sys.recovery_mode() → bool
// Returns True when the board entered recovery mode due to 3+ consecutive boot crashes.
// In recovery mode: REPL works, USB visible, can reflash; no bridges/HTTP/detection.
static mp_obj_t mod_sentai_sys_recovery_mode(void) {
    return mp_obj_new_bool(sentai_is_recovery_mode());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_sys_recovery_mode_obj, mod_sentai_sys_recovery_mode);

// sentai.sys.boot_attempts() → int
// Returns current boot attempt counter from SRC_GPR (survives warm reset).
// Cleared to 0 by a healthy boot that reaches boot_complete().
// >= 3 triggers automatic recovery mode on next reboot.
static mp_obj_t mod_sentai_sys_boot_attempts(void) {
    return mp_obj_new_int((mp_int_t)sentai_get_boot_attempts());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_sys_boot_attempts_obj, mod_sentai_sys_boot_attempts);

// sentai.sys.peek32(addr) → int
// Volatile 32-bit read of an arbitrary address — peripheral registers
// (SRC_SBMR*, CCM, IOMUXC …) or memory.  Read-only diagnostic; the address
// must be word-aligned.  EXP-s248 added it to read the boot-mode straps
// latched in SRC_SBMR1/2 when neither J-Link nor the flashloader could.
// SIM has no MMIO: raises OSError.
// sentai.sys.uid() -> str
// 64-bit chip UNIQUE_ID from OCOTP (fuse words 0x900/0x910) as 16 lower-case
// hex digits; identical to the USB iSerial descriptor, so
// /dev/serial/by-id/*_<uid>-if00 names the same board.  SIM: "sim".
#ifndef SENTAI_PLATFORM_SIM
extern const char *sentai_board_serial(void);
#endif
static mp_obj_t mod_sentai_sys_uid(void) {
#ifdef SENTAI_PLATFORM_SIM
    return mp_obj_new_str("sim", 3);
#else
    const char *s = sentai_board_serial();
    return mp_obj_new_str(s, strlen(s));
#endif
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_sys_uid_obj, mod_sentai_sys_uid);

static mp_obj_t mod_sentai_sys_peek32(mp_obj_t addr_obj) {
#ifdef SENTAI_PLATFORM_SIM
    (void)addr_obj;
    mp_raise_msg(&mp_type_OSError, MP_ERROR_TEXT("peek32 not available on SIM"));
#else
    uint32_t addr = (uint32_t)mp_obj_get_int_truncated(addr_obj);
    if (addr & 3u) {
        mp_raise_ValueError(MP_ERROR_TEXT("peek32: address must be 4-byte aligned"));
    }
    return mp_obj_new_int_from_uint(*(volatile uint32_t *)addr);
#endif
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_sentai_sys_peek32_obj, mod_sentai_sys_peek32);

// sentai.sys.health() -> dict: per-peripheral presence (True/False/None =
// not probed yet), the missing-code list the STAT LED blinks (1 SD, 2 cam0,
// 3 cam1, 4 IMU, 5 TPU) and the remaining indication window in ms.
extern void     sentai_health_periph(int id, int present);
extern uint32_t sentai_health_periph_missing_mask(void);
extern uint32_t sentai_health_periph_known_mask(void);
extern uint32_t sentai_health_led_remaining_ms(void);
static mp_obj_t mod_sentai_sys_health(void) {
    uint32_t miss = sentai_health_periph_missing_mask(), known = sentai_health_periph_known_mask();
    static const char* names[6] = {"", "sd", "cam0", "cam1", "imu", "tpu"};
    mp_obj_t d = mp_obj_new_dict(8);
    mp_obj_t codes = mp_obj_new_list(0, NULL);
    for (int id = 1; id <= 5; ++id) {
        mp_obj_t v = !(known & (1u << id)) ? mp_const_none : ((miss & (1u << id)) ? mp_const_false : mp_const_true);
        mp_obj_dict_store(d, mp_obj_new_str(names[id], strlen(names[id])), v);
        if (miss & (1u << id)) mp_obj_list_append(codes, mp_obj_new_int(id));
    }
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_led_codes), codes);
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_led_ms_left), mp_obj_new_int_from_uint(sentai_health_led_remaining_ms()));
    return d;
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_sys_health_obj, mod_sentai_sys_health);

// System LittleFS (NAND boot partition) diagnostics -- see sentai_runtime.cc.
// sentai.sys.sysfs_size(path) -> int (bytes, or negative error)
// sentai.sys.sysfs_read(path, off, n) -> bytes (n <= 512)
// sentai.sys.sysfs_find(path, needle, start=0) -> int offset or -1
extern int sentai_sysfs_size(const char* path);
extern int sentai_sysfs_read(const char* path, uint32_t off, uint8_t* buf, uint32_t n);
extern int sentai_sysfs_find(const char* path, const uint8_t* needle, uint32_t nlen, uint32_t start);
static mp_obj_t mod_sentai_sys_sysfs_size(mp_obj_t path_o) {
    return mp_obj_new_int(sentai_sysfs_size(mp_obj_str_get_str(path_o)));
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_sentai_sys_sysfs_size_obj, mod_sentai_sys_sysfs_size);
static mp_obj_t mod_sentai_sys_sysfs_read(mp_obj_t path_o, mp_obj_t off_o, mp_obj_t n_o) {
    extern uint8_t g_sysfs_read_buf[512];   // SDRAM, sentai_runtime.cc
    uint8_t* buf = g_sysfs_read_buf;
    mp_int_t n = mp_obj_get_int(n_o);
    if (n < 0 || n > 512) mp_raise_ValueError(MP_ERROR_TEXT("n must be 0..512"));
    int r = sentai_sysfs_read(mp_obj_str_get_str(path_o), (uint32_t)mp_obj_get_int(off_o), buf, (uint32_t)n);
    if (r < 0) mp_raise_msg(&mp_type_OSError, MP_ERROR_TEXT("sysfs read failed"));
    return mp_obj_new_bytes(buf, (size_t)r);
}
static MP_DEFINE_CONST_FUN_OBJ_3(mod_sentai_sys_sysfs_read_obj, mod_sentai_sys_sysfs_read);
static mp_obj_t mod_sentai_sys_sysfs_find(size_t n_args, const mp_obj_t *args) {
    mp_buffer_info_t nb;
    mp_get_buffer_raise(args[1], &nb, MP_BUFFER_READ);
    uint32_t start = (n_args >= 3) ? (uint32_t)mp_obj_get_int(args[2]) : 0u;
    return mp_obj_new_int(sentai_sysfs_find(mp_obj_str_get_str(args[0]), (const uint8_t*)nb.buf, (uint32_t)nb.len, start));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_sys_sysfs_find_obj, 2, 3, mod_sentai_sys_sysfs_find);

// sentai.sys.poke32(addr, value) → None
// Volatile 32-bit write.  BRING-UP DIAGNOSTIC ONLY (board rev 2026-10 pad /
// GPIO polarity checks); it can crash or brick the running image if misused.
// Not available on SIM.
static mp_obj_t mod_sentai_sys_poke32(mp_obj_t addr_obj, mp_obj_t val_obj) {
#ifdef SENTAI_PLATFORM_SIM
    (void)addr_obj; (void)val_obj;
    mp_raise_msg(&mp_type_OSError, MP_ERROR_TEXT("poke32 not available on SIM"));
#else
    uint32_t addr = (uint32_t)mp_obj_get_int_truncated(addr_obj);
    if (addr & 3u) {
        mp_raise_ValueError(MP_ERROR_TEXT("poke32: address must be 4-byte aligned"));
    }
    *(volatile uint32_t *)addr = (uint32_t)mp_obj_get_int_truncated(val_obj);
    return mp_const_none;
#endif
}
static MP_DEFINE_CONST_FUN_OBJ_2(mod_sentai_sys_poke32_obj, mod_sentai_sys_poke32);

// sentai.sys.power_off(wake_s=10, motion_mg=0, sound_db=0, dry=0, persist=1) -> int.
// SNVS deep power-down (PMIC rails off, ~0.03 W at the USB input); the wake is a cold boot from
// flash.  Wake sources, any combination: wake_s = SRTC alarm in seconds, motion_mg = IMU wake-up
// threshold in mg (0 = off), sound_db = microphone AAD threshold 60..95 dB SPL (0 = off).
// wake_s = 0 means "motion / sound only"; the board then still wakes after 1 h, so it can never
// stay off for good.  persist=1 (default) snapshots active hardware peripherals to microSD
// (/sys/sleep_state.bin, write-on-change) + SNVS LPGPR0 fast camera hint so C restores them
// automatically on wakeup; persist=0 wakes with a clean peripheral slate.
// Does not return when it powers off.  Negative = refused, nothing changed (also logged as
// E:0F21): -1 nothing armed, -2 IMU, -3 microphone, -4 SRTC alarm, -5 WAKEUP pin already low,
// -6 SNVS register write did not synchronise.
// sentai.sys.power_off(wake_s=10, motion_mg=0, sound_db=0, dry=0, persist=1, tap=0) -> int
// Enters SNVS deep power-down (PMIC rails off, ~0.03 W). Does not return on success.
// wake_s: SRTC alarm delay in seconds (max 86400; 0 = sensor-only with 3600 s liveness bound).
// motion_mg: LIS2DUX12 wake-up threshold in mg (0 = off; mutually exclusive with tap).
// sound_db: T5838 AAD threshold (40..87 dB = clockless AAD-D2 adaptive; 88..95 dB = AAD-A parking).
// dry: 1 = arm sources, print state, restore PDMCLK; 2 = leave sensors armed for WAKEUP pin debug.
// persist: 1 = snapshot active peripherals to /sys/sleep_state.bin + LPGPR[0] for auto-restore.
// tap: LIS2DUX12 Z-axis hardware tap wake (0 = off, 1 = single, 2 = double, 3 = triple).
#ifndef SENTAI_PLATFORM_SIM
#include "sentai_sleep_state.h"
extern int sentai_power_off(uint32_t wake_s, int motion_mg, int sound_db, int dry, int persist, int tap);
extern const char *sentai_wake_reason(void);
#endif
static mp_obj_t mod_sentai_sys_power_off(size_t n_args, const mp_obj_t *args) {
#ifdef SENTAI_PLATFORM_SIM
    (void)n_args; (void)args;
    mp_raise_msg(&mp_type_OSError, MP_ERROR_TEXT("power_off not available on SIM"));
#else
    uint32_t s = n_args > 0 ? (uint32_t)mp_obj_get_int(args[0]) : 10u;
    int mg = n_args > 1 ? mp_obj_get_int(args[1]) : 0;
    int db = n_args > 2 ? mp_obj_get_int(args[2]) : 0;
    int dry = n_args > 3 ? mp_obj_get_int(args[3]) : 0;
    int persist = n_args > 4 ? (mp_obj_is_true(args[4]) ? 1 : 0) : 1;
    int tap = n_args > 5 ? mp_obj_get_int(args[5]) : 0;
    return mp_obj_new_int(sentai_power_off(s, mg, db, dry, persist, tap));
#endif
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_sys_power_off_obj, 0, 6, mod_sentai_sys_power_off);

// Helper to store a C-string key into a MicroPython dict (avoids extra QSTR churn).
static void sys_dict_set(mp_obj_t d, const char* key, mp_obj_t val) {
    mp_obj_dict_store(d, mp_obj_new_str(key, strlen(key)), val);
}

// sentai.sys.sleep_restored() -> dict
// Reports which hardware peripherals were automatically restored in C on this wakeup.
// On cold boot / sys.reset() / persist=0: active=False, all flags False.
static mp_obj_t mod_sentai_sys_sleep_restored(void) {
    mp_obj_t d = mp_obj_new_dict(12);
#ifdef SENTAI_PLATFORM_SIM
    sys_dict_set(d, "active", mp_const_false);
    sys_dict_set(d, "source", mp_obj_new_str("none", 4));
    sys_dict_set(d, "crc_ok", mp_const_false);
    sys_dict_set(d, "camera", mp_const_false);
    sys_dict_set(d, "tpu", mp_const_false);
    sys_dict_set(d, "tpu_slots", mp_obj_new_int(0));
    sys_dict_set(d, "tpu_mode", mp_obj_new_int(3));
    sys_dict_set(d, "imu_tap", mp_const_false);
    sys_dict_set(d, "uart_owner", mp_obj_new_str("none", 4));
    sys_dict_set(d, "usb_ip", mp_const_false);
    sys_dict_set(d, "led", mp_const_false);
    sys_dict_set(d, "verbose", mp_const_false);
    sys_dict_set(d, "restore_ms", mp_obj_new_int(0));
#else
    sentai_sleep_restored_t r;
    sentai_sleep_get_restored(&r);
    const char* src = "none";
    if (r.from_lp && r.from_sd) src = "lp+sd";
    else if (r.from_lp) src = "lp";
    else if (r.from_sd) src = "sd";
    const char* uo = sentai_sleep_uart_owner_name(r.uart_owner);
    sys_dict_set(d, "active", mp_obj_new_bool(r.active != 0));
    sys_dict_set(d, "source", mp_obj_new_str(src, strlen(src)));
    sys_dict_set(d, "crc_ok", mp_obj_new_bool(r.crc_ok != 0));
    sys_dict_set(d, "camera", mp_obj_new_bool(r.camera_ok != 0));
    sys_dict_set(d, "tpu", mp_obj_new_bool(r.tpu_slots_mask != 0));
    sys_dict_set(d, "tpu_slots", mp_obj_new_int(r.tpu_slots_mask));
    sys_dict_set(d, "tpu_mode", mp_obj_new_int(r.tpu_mode));
    sys_dict_set(d, "imu_tap", mp_obj_new_bool(r.imu_tap_ok != 0));
    sys_dict_set(d, "uart_owner", mp_obj_new_str(uo, strlen(uo)));
    sys_dict_set(d, "usb_ip", mp_obj_new_bool(r.usb_ip_ok != 0));
    sys_dict_set(d, "led", mp_obj_new_bool(r.led_on != 0));
    sys_dict_set(d, "verbose", mp_obj_new_bool(r.verbose != 0));
    sys_dict_set(d, "restore_ms", mp_obj_new_int_from_uint(r.restore_ms));
#endif
    return d;
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_sys_sleep_restored_obj, mod_sentai_sys_sleep_restored);

// sentai.sys.sleep_state() -> dict or None
// Reads and CRC-verifies /sys/sleep_state.bin from microSD (diagnostic inspection).
static mp_obj_t mod_sentai_sys_sleep_state(void) {
#ifdef SENTAI_PLATFORM_SIM
    return mp_const_none;
#else
    sentai_sleep_state_t st;
    if (!sentai_sleep_read_persisted(&st)) return mp_const_none;
    mp_obj_t d = mp_obj_new_dict(16);
    sys_dict_set(d, "version", mp_obj_new_int(st.version));
    sys_dict_set(d, "crc32", mp_obj_new_int_from_uint(st.crc32));
    sys_dict_set(d, "cam_init", mp_obj_new_bool(st.cam_initialized != 0));
    sys_dict_set(d, "cam_hw", mp_obj_new_tuple(2, (mp_obj_t[]){
        mp_obj_new_int(st.cam_hw_w), mp_obj_new_int(st.cam_hw_h) }));
    sys_dict_set(d, "cam_out", mp_obj_new_tuple(2, (mp_obj_t[]){
        mp_obj_new_int(st.cam_out_w), mp_obj_new_int(st.cam_out_h) }));
    sys_dict_set(d, "cam_fps", mp_obj_new_int(st.cam_fps));
    sys_dict_set(d, "cam_streaming", mp_obj_new_bool(st.cam_streaming != 0));
    sys_dict_set(d, "cam_yuv", mp_obj_new_bool(st.cam_yuv_mode != 0));
    sys_dict_set(d, "cam_packed420", mp_obj_new_bool(st.cam_packed420 != 0));
    sys_dict_set(d, "cam_flip", mp_obj_new_tuple(2, (mp_obj_t[]){
        mp_obj_new_int(st.cam_hflip), mp_obj_new_int(st.cam_vflip) }));
    sys_dict_set(d, "cam_genlock", mp_obj_new_int(st.cam_genlock_auto));
    sys_dict_set(d, "cam_active", mp_obj_new_int(st.cam_active_id));
    sys_dict_set(d, "cam_ratio", mp_obj_new_tuple(2, (mp_obj_t[]){
        mp_obj_new_int(st.cam_ratio_a), mp_obj_new_int(st.cam_ratio_b) }));
    sys_dict_set(d, "tpu_mode", mp_obj_new_int(st.tpu_mode));
    sys_dict_set(d, "tpu_slots_mask", mp_obj_new_int(st.tpu_slots_mask));
    mp_obj_t slots = mp_obj_new_list(0, NULL);
    for (int i = 0; i < SENTAI_SLEEP_TPU_SLOTS; ++i) {
        if ((st.tpu_slots_mask & (1u << i)) && st.tpu_slot_path[i][0]) {
            size_t len = strnlen(st.tpu_slot_path[i], SENTAI_SLEEP_PATH_MAX);
            mp_obj_list_append(slots, mp_obj_new_str(st.tpu_slot_path[i], len));
        } else {
            mp_obj_list_append(slots, mp_const_none);
        }
    }
    sys_dict_set(d, "tpu_slots", slots);
    const char* uo = sentai_sleep_uart_owner_name(st.uart_owner);
    sys_dict_set(d, "uart_owner", mp_obj_new_str(uo, strlen(uo)));
    sys_dict_set(d, "uart_baud", mp_obj_new_int_from_uint(st.uart_baudrate));
    sys_dict_set(d, "imu_tap", mp_obj_new_bool(st.imu_tap_active != 0));
    sys_dict_set(d, "usb_ip", mp_obj_new_bool(st.usb_httpd_active != 0));
    sys_dict_set(d, "led", mp_obj_new_bool(st.io_led_on != 0));
    sys_dict_set(d, "verbose", mp_obj_new_bool(st.sys_verbose != 0));
    return d;
#endif
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_sys_sleep_state_obj, mod_sentai_sys_sleep_state);

// sentai.sys.sleep_state_clear() -> bool
// Deletes /sys/sleep_state.bin from microSD and clears the in-RAM cache.
static mp_obj_t mod_sentai_sys_sleep_state_clear(void) {
#ifdef SENTAI_PLATFORM_SIM
    return mp_const_true;
#else
    return mp_obj_new_bool(sentai_sleep_clear_persisted() != 0);
#endif
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_sys_sleep_state_clear_obj, mod_sentai_sys_sleep_state_clear);

// sentai.sys.wake_reason() -> str: "rtc", "motion", "single_tap", "double_tap", "triple_tap",
// "sound" (woken from power_off by that source), "unknown" (woken, source not identified)
// or "power" (ordinary power-up or reset).
static mp_obj_t mod_sentai_sys_wake_reason(void) {
#ifdef SENTAI_PLATFORM_SIM
    return mp_obj_new_str("power", 5);
#else
    const char *r = sentai_wake_reason();
    return mp_obj_new_str(r, strlen(r));
#endif
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_sys_wake_reason_obj, mod_sentai_sys_wake_reason);

// sentai.sys.wake_info() -> (reason, loader_ms, jump_ms, app_ms, ready_ms, now_ms): milliseconds
// after the reference at which the boot loader started, jumped into the application, app_main was
// entered, boot completed, and now.  Reference: the alarm second for "rtc", the loader start for
// every other reason (so loader_ms is 0 there).
#ifndef SENTAI_PLATFORM_SIM
extern void sentai_wake_times_ms(int32_t out[5]);
#endif
static mp_obj_t mod_sentai_sys_wake_info(void) {
    int32_t t[5] = {0, 0, 0, 0, 0};
    const char *r = "power";
#ifndef SENTAI_PLATFORM_SIM
    r = sentai_wake_reason();
    sentai_wake_times_ms(t);
#endif
    mp_obj_t items[6] = { mp_obj_new_str(r, strlen(r)), mp_obj_new_int(t[0]), mp_obj_new_int(t[1]),
                          mp_obj_new_int(t[2]), mp_obj_new_int(t[3]), mp_obj_new_int(t[4]) };
    return mp_obj_new_tuple(6, items);
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_sys_wake_info_obj, mod_sentai_sys_wake_info);

// sentai.sys.boot_stamps() -> tuple of 20 ints: milliseconds (same reference as wake_info) at which
// app_main reached each profiling point; -1 = not reached.  0 boot log init, 1 before SD mount,
// 2 SD mounted, 3 boot log on the card, 4 crash record handled, 5 before REPL task, 6 REPL task
// created, 7 IMU probed, 8 card-dependent boot steps finished (fs_boot task).  main() in libs/base:
// 9 entered, 10 BOARD_InitHardware done, 11 LittleFS mounted, 12 USB device+host up, 13 EdgeTpuTask
// up, 14 scheduler start.  Boot loader: 15 LittleFS mounted, 16 ELF read started, 17 ELF read done.
#ifndef SENTAI_PLATFORM_SIM
extern int sentai_boot_stamp_ms(int i);
#endif
static mp_obj_t mod_sentai_sys_boot_stamps(void) {
    mp_obj_t items[20];
    for (int i = 0; i < 20; i++) {
#ifdef SENTAI_PLATFORM_SIM
        items[i] = mp_obj_new_int(-1);
#else
        items[i] = mp_obj_new_int(sentai_boot_stamp_ms(i));
#endif
    }
    return mp_obj_new_tuple(20, items);
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_sys_boot_stamps_obj, mod_sentai_sys_boot_stamps);

// sentai.sys.fs_wait(timeout_ms=20000) -> bool.  The SD card mounts in the background at boot
// (~1.6 s); True once the mount and the boot steps that depend on it have finished.
#ifndef SENTAI_PLATFORM_SIM
extern int sentai_fs_boot_wait(uint32_t timeout_ms);
#endif
static mp_obj_t mod_sentai_sys_fs_wait(size_t n_args, const mp_obj_t *args) {
#ifdef SENTAI_PLATFORM_SIM
    (void)n_args; (void)args; return mp_const_true;
#else
    uint32_t ms = n_args > 0 ? (uint32_t)mp_obj_get_int(args[0]) : 20000u;
    return mp_obj_new_bool(sentai_fs_boot_wait(ms));
#endif
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_sys_fs_wait_obj, 0, 1, mod_sentai_sys_fs_wait);

// sentai.sys.cfg([mode]) -> dict
// Reads unified HIL/REAL configuration + 6-DOF camera extrinsics from /sys/sentai.ini
// (optional, auto-selects [hil] vs [real] from PX4 HEARTBEAT.base_mode).
// Optional arg mode: 'auto' (0), 'hil' (1), 'real' (2).
#include "sentai_cfg.h"
static mp_obj_t mod_sentai_sys_cfg(size_t n_args, const mp_obj_t *args) {
    int mode_ovr = -1;
    if (n_args >= 1 && args[0] != mp_const_none) {
        if (mp_obj_is_str(args[0])) {
            const char *ms = mp_obj_str_get_str(args[0]);
            if (strcmp(ms, "hil") == 0) mode_ovr = 1;
            else if (strcmp(ms, "real") == 0) mode_ovr = 2;
            else if (strcmp(ms, "auto") == 0) mode_ovr = 0;
            else mp_raise_ValueError(MP_ERROR_TEXT("mode must be 'auto', 'hil', or 'real'"));
        } else {
            mode_ovr = mp_obj_get_int(args[0]);
        }
    }
    sentai_cfg_t c;
    sentai_cfg_load(&c, mode_ovr);
    mp_obj_t d = mp_obj_new_dict(24);
    const char *prof = c.active_profile ? "hil" : "real";
    const char *mstr = (c.mode == 1) ? "hil" : ((c.mode == 2) ? "real" : "auto");
    sys_dict_set(d, "profile", mp_obj_new_str(prof, strlen(prof)));
    sys_dict_set(d, "mode", mp_obj_new_str(mstr, strlen(mstr)));
    sys_dict_set(d, "ini", mp_obj_new_int(c.ini_loaded));
    sys_dict_set(d, "cam_fps", mp_obj_new_int(c.cam_fps));
    sys_dict_set(d, "cam_vts", mp_obj_new_int(c.cam_vts));
    sys_dict_set(d, "cam_yuv", mp_obj_new_int(c.cam_yuv));
    sys_dict_set(d, "cam_ratio", mp_obj_new_tuple(2, (mp_obj_t[]){
        mp_obj_new_int(c.cam_ratio_a), mp_obj_new_int(c.cam_ratio_b) }));
    sys_dict_set(d, "cam_flip", mp_obj_new_tuple(2, (mp_obj_t[]){
        mp_obj_new_int(c.cam_hflip), mp_obj_new_int(c.cam_vflip) }));
    sys_dict_set(d, "tpu_model", mp_obj_new_str(c.tpu_model, strlen(c.tpu_model)));
    for (int i = 0; i < 2; ++i) {
        mp_obj_t p[6] = {
            mp_obj_new_float(c.cam[i].x),         mp_obj_new_float(c.cam[i].y),
            mp_obj_new_float(c.cam[i].z),         mp_obj_new_float(c.cam[i].roll_deg),
            mp_obj_new_float(c.cam[i].pitch_deg), mp_obj_new_float(c.cam[i].yaw_deg),
        };
        sys_dict_set(d, i == 0 ? "cam0_pose" : "cam1_pose", mp_obj_new_tuple(6, p));
    }
    sys_dict_set(d, "pose_lag_ms", mp_obj_new_int_from_uint(c.pose_lag_ms));
    sys_dict_set(d, "cam0_uv_off", mp_obj_new_tuple(2, (mp_obj_t[]){
        mp_obj_new_float(c.cam0_u_off), mp_obj_new_float(c.cam0_v_off) }));
    sys_dict_set(d, "relief_adaptive", mp_obj_new_bool(c.relief_adaptive != 0));
    sys_dict_set(d, "relief_step_min", mp_obj_new_float(c.relief_step_min));
    sys_dict_set(d, "relief_max_omega_dps", mp_obj_new_float(c.relief_max_omega_dps));
    sys_dict_set(d, "relief_min_gap_ms", mp_obj_new_int_from_uint(c.relief_min_gap_ms));
    sys_dict_set(d, "relief_dense", mp_obj_new_bool(c.relief_dense != 0));
    sys_dict_set(d, "takeoff_alt_m", mp_obj_new_float(c.takeoff_alt_m));
    sys_dict_set(d, "cruise_speed_mps", mp_obj_new_float(c.cruise_speed_mps));
    sys_dict_set(d, "ped_excl_m", mp_obj_new_float(c.ped_excl_m));
    return d;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_sys_cfg_obj, 0, 1, mod_sentai_sys_cfg);

// ---- module table ----
static const mp_rom_map_elem_t sentai_sys_globals_table[] = {
    { MP_ROM_QSTR(MP_QSTR___name__),       MP_ROM_QSTR(MP_QSTR_sys) },
    { MP_ROM_QSTR(MP_QSTR_reset),          MP_ROM_PTR(&mod_sentai_sys_reset_obj) },
    { MP_ROM_QSTR(MP_QSTR_recovery_mode),  MP_ROM_PTR(&mod_sentai_sys_recovery_mode_obj) },
    { MP_ROM_QSTR(MP_QSTR_boot_attempts),  MP_ROM_PTR(&mod_sentai_sys_boot_attempts_obj) },
    { MP_ROM_QSTR(MP_QSTR_uid),            MP_ROM_PTR(&mod_sentai_sys_uid_obj) },
    { MP_ROM_QSTR(MP_QSTR_peek32),         MP_ROM_PTR(&mod_sentai_sys_peek32_obj) },
    { MP_ROM_QSTR(MP_QSTR_health),         MP_ROM_PTR(&mod_sentai_sys_health_obj) },
    { MP_ROM_QSTR(MP_QSTR_sysfs_size),     MP_ROM_PTR(&mod_sentai_sys_sysfs_size_obj) },
    { MP_ROM_QSTR(MP_QSTR_sysfs_read),     MP_ROM_PTR(&mod_sentai_sys_sysfs_read_obj) },
    { MP_ROM_QSTR(MP_QSTR_sysfs_find),     MP_ROM_PTR(&mod_sentai_sys_sysfs_find_obj) },
    { MP_ROM_QSTR(MP_QSTR_poke32),         MP_ROM_PTR(&mod_sentai_sys_poke32_obj) },
    { MP_ROM_QSTR(MP_QSTR_power_off),      MP_ROM_PTR(&mod_sentai_sys_power_off_obj) },
    { MP_ROM_QSTR(MP_QSTR_wake_reason),    MP_ROM_PTR(&mod_sentai_sys_wake_reason_obj) },
    { MP_ROM_QSTR(MP_QSTR_wake_info),      MP_ROM_PTR(&mod_sentai_sys_wake_info_obj) },
    { MP_ROM_QSTR(MP_QSTR_boot_stamps),    MP_ROM_PTR(&mod_sentai_sys_boot_stamps_obj) },
    { MP_ROM_QSTR(MP_QSTR_fs_wait),        MP_ROM_PTR(&mod_sentai_sys_fs_wait_obj) },
    { MP_ROM_QSTR(MP_QSTR_sleep_restored),    MP_ROM_PTR(&mod_sentai_sys_sleep_restored_obj) },
    { MP_ROM_QSTR(MP_QSTR_sleep_state),       MP_ROM_PTR(&mod_sentai_sys_sleep_state_obj) },
    { MP_ROM_QSTR(MP_QSTR_sleep_state_clear), MP_ROM_PTR(&mod_sentai_sys_sleep_state_clear_obj) },
    { MP_ROM_QSTR(MP_QSTR_cfg),               MP_ROM_PTR(&mod_sentai_sys_cfg_obj) },
};
static MP_DEFINE_CONST_DICT(sentai_sys_globals, sentai_sys_globals_table);
static const mp_obj_module_t sentai_sys_module = {
    .base    = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&sentai_sys_globals,
};
