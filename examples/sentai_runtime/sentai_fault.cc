// SentAI Fault Management — HardFault handler + crash breadcrumb API
//
// This file provides:
//   1. sentai_fault_save/read/clear  — SRC GPR breadcrumb API
//   2. HardFault_Handler             — naked trampoline → HardFault_C
//   3. BusFault_Handler, UsageFault_Handler, MemManage_Handler
//      — redirect to the same C handler with fault type code
//   4. vApplicationMallocFailedHook  — strong override: save + reset

#include "sentai_fault.h"
#include "sentai_error.h"

#include "third_party/nxp/rt1176-sdk/devices/MIMXRT1176/drivers/fsl_soc_src.h"

#include "third_party/freertos_kernel/include/FreeRTOS.h"
#include "third_party/freertos_kernel/include/task.h"
#include <stdint.h>
#include <stddef.h>

// ---------------------------------------------------------------------------
// Fault-context text output (2026-10-31 audit base-M1).
//
// printf is NOT usable here: the console path takes RTOS locks and
// allocates, and FreeRTOS asserts when a task-level critical section is
// entered from handler mode -- the assert then re-entered the fault path
// and clobbered the breadcrumb.  _write() already drops text inside
// interrupts, so the decoded crash record never reached anyone.
//
// Instead the record goes straight into the .sdram_boot_log NOLOAD ring
// through sentai_fault_text() (sentai_runtime.cc): plain stores, no libc,
// no RTOS.  The next boot rescues that ring to /log/boot_prev.log, where
// `*** CRASH ...` lines are found exactly as the console used to show
// them.  Formatting below is hand-rolled so the handler runs with a few
// dozen bytes of stack and no newlib state.
// ---------------------------------------------------------------------------
static size_t fault_strlen(const char *s) {
    size_t n = 0;
    while (s[n] != '\0' && n < 64u) n++;
    return n;
}
static void fault_puts(const char *s) { sentai_fault_text(s, fault_strlen(s)); }
static void fault_puthex(uint32_t v) {
    char buf[11];
    buf[0] = '0'; buf[1] = 'x';
    for (int i = 0; i < 8; i++) {
        uint32_t nib = (v >> (28 - 4 * i)) & 0xFu;
        buf[2 + i] = (char)(nib < 10u ? ('0' + nib) : ('A' + nib - 10u));
    }
    buf[10] = '\0';
    sentai_fault_text(buf, 10);
}
static void fault_putdec(uint32_t v) {
    char buf[11];
    int i = 10;
    buf[i] = '\0';
    do { buf[--i] = (char)('0' + (v % 10u)); v /= 10u; } while (v != 0u && i > 0);
    sentai_fault_text(buf + i, (size_t)(10 - i));
}
static void fault_field(const char *name, uint32_t v) {
    fault_puts(name); fault_puthex(v);
}

// ---------------------------------------------------------------------------
// Uptime hint — updated externally by health/watchdog task each cycle.
// The HardFault handler reads this without any RTOS calls.
// ---------------------------------------------------------------------------
volatile uint32_t g_sentai_uptime_ms = 0;

// ---------------------------------------------------------------------------
// Cortex-M fault status register addresses (ARM Cortex-M7 architecture)
// ---------------------------------------------------------------------------
#define CFSR_ADDR   ((volatile uint32_t*)0xE000ED28UL)  // Configurable Fault Status
#define HFSR_ADDR   ((volatile uint32_t*)0xE000ED2CUL)  // HardFault Status
#define BFAR_ADDR   ((volatile uint32_t*)0xE000ED38UL)  // Bus Fault Address Register
#define MMFAR_ADDR  ((volatile uint32_t*)0xE000ED34UL)  // MemManage Fault Address
#define AIRCR_ADDR  ((volatile uint32_t*)0xE000ED0CUL)  // Application Interrupt/Reset Control

// CFSR bit fields used for decoding
#define CFSR_MSTKERR    (1UL << 4)   // MemManage fault on exception entry stacking
#define CFSR_MMARVALID  (1UL << 7)   // MMFAR valid
#define CFSR_BSTKERR    (1UL << 12)  // Bus fault on exception entry stacking
#define CFSR_BFARVALID  (1UL << 15)  // BFAR valid

// Immediate system reset preserving SCB->AIRCR.PRIGROUP with DSB barrier (FLT-H2).
static __attribute__((noreturn)) void fault_system_reset(void) {
    __asm volatile("dsb 0xF" ::: "memory");
    uint32_t prigroup = (*AIRCR_ADDR) & 0x00000700UL;
    *AIRCR_ADDR = (0x5FAUL << 16U) | prigroup | (1UL << 2U);
    __asm volatile("dsb 0xF" ::: "memory");
    for (;;) {}
}

// Return the [start, end) bounds of the valid stack-bearing RAM region
// containing `addr` (DTCM, OCRAM1+2, or SDRAM heap+sdram), or false if `addr`
// is outside all valid stack regions.  Prevents nested HardFault / CPU lockup
// on a corrupted PSP/MSP or stack dump crossing a region boundary (FLT-C1, C-04).
static bool fault_ram_region_bounds(uint32_t addr, bool sdram_ok,
                                    uint32_t *start, uint32_t *end) {
    if (addr >= 0x20000000UL && addr < 0x20040000UL) {
        *start = 0x20000000UL; *end = 0x20040000UL; return true;  // DTCM (__StackTop)
    }
    if (addr >= 0x20240000UL && addr < 0x20340000UL) {
        *start = 0x20240000UL; *end = 0x20340000UL; return true;  // OCRAM1+2
    }
    if (sdram_ok && addr >= 0x80000000UL && addr < 0x82000000UL) {
        *start = 0x80000000UL; *end = 0x82000000UL; return true;  // SDRAM heap + m_sdram
    }
    *start = 0UL; *end = 0UL;
    return false;
}

// ---------------------------------------------------------------------------
// sentai_fault_save — write crash breadcrumb to SRC GPR2-8
// Safe to call from any context: fault handlers, ISRs, task.
// Writes payload registers GPR3..8 BEFORE publishing the magic word in GPR2
// so a mid-write reset cannot leave valid magic paired with stale data (FLT-H2).
// ---------------------------------------------------------------------------
void sentai_fault_save(uint16_t err_code, uint32_t pc, uint32_t lr,
                       uint32_t cfsr, uint32_t fault_addr,
                       uint32_t uptime_ms, uint32_t r0) {
    SRC_SetGeneralPurposeRegister(SRC, kSRC_GeneralPurposeRegister3, pc);
    SRC_SetGeneralPurposeRegister(SRC, kSRC_GeneralPurposeRegister4, lr);
    SRC_SetGeneralPurposeRegister(SRC, kSRC_GeneralPurposeRegister5, cfsr);
    SRC_SetGeneralPurposeRegister(SRC, kSRC_GeneralPurposeRegister6, fault_addr);
    SRC_SetGeneralPurposeRegister(SRC, kSRC_GeneralPurposeRegister7, uptime_ms);
    SRC_SetGeneralPurposeRegister(SRC, kSRC_GeneralPurposeRegister8, r0);
    __asm volatile("dsb 0xF" ::: "memory");
    SRC_SetGeneralPurposeRegister(SRC, kSRC_GeneralPurposeRegister2,
                                  SENTAI_FAULT_MAGIC | (uint32_t)err_code);
    __asm volatile("dsb 0xF" ::: "memory");
}

// ---------------------------------------------------------------------------
// sentai_fault_read — read crash breadcrumb from SRC GPR2-8
// ---------------------------------------------------------------------------
bool sentai_fault_read(sentai_crash_record_t *out) {
    uint32_t gpr2 = SRC_GetGeneralPurposeRegister(SRC, kSRC_GeneralPurposeRegister2);
    if ((gpr2 & 0xFF000000UL) != SENTAI_FAULT_MAGIC) {
        return false;
    }
    out->code       = (uint16_t)(gpr2 & 0x0000FFFFUL);
    out->pc         = SRC_GetGeneralPurposeRegister(SRC, kSRC_GeneralPurposeRegister3);
    out->lr         = SRC_GetGeneralPurposeRegister(SRC, kSRC_GeneralPurposeRegister4);
    out->cfsr       = SRC_GetGeneralPurposeRegister(SRC, kSRC_GeneralPurposeRegister5);
    out->fault_addr = SRC_GetGeneralPurposeRegister(SRC, kSRC_GeneralPurposeRegister6);
    out->uptime_ms  = SRC_GetGeneralPurposeRegister(SRC, kSRC_GeneralPurposeRegister7);
    out->r0         = SRC_GetGeneralPurposeRegister(SRC, kSRC_GeneralPurposeRegister8);
    return true;
}

// ---------------------------------------------------------------------------
// sentai_fault_clear — zero GPR2-8
// ---------------------------------------------------------------------------
void sentai_fault_clear(void) {
    SRC_SetGeneralPurposeRegister(SRC, kSRC_GeneralPurposeRegister2, 0);
    SRC_SetGeneralPurposeRegister(SRC, kSRC_GeneralPurposeRegister3, 0);
    SRC_SetGeneralPurposeRegister(SRC, kSRC_GeneralPurposeRegister4, 0);
    SRC_SetGeneralPurposeRegister(SRC, kSRC_GeneralPurposeRegister5, 0);
    SRC_SetGeneralPurposeRegister(SRC, kSRC_GeneralPurposeRegister6, 0);
    SRC_SetGeneralPurposeRegister(SRC, kSRC_GeneralPurposeRegister7, 0);
    SRC_SetGeneralPurposeRegister(SRC, kSRC_GeneralPurposeRegister8, 0);
}

// ---------------------------------------------------------------------------
// sentai_assert_fail — called by configASSERT before the AIRCR reset.
// Saves SERR_SYS_ASSERT breadcrumb with the call site LR.
// ---------------------------------------------------------------------------
// W24-T6 (2026-10-31): configASSERT / CHECK store the address of the failing
// expression text ("file:expr" literal in flash/ITCM) here before calling;
// it travels in the r0 field of the breadcrumb so the next boot's crash
// record names the assert (map with the ELF: x/s <r0>).  Without it the
// only clue was a caller LR, which was 0 for the kernel asserts seen.
extern "C" {
volatile const char* g_sentai_assert_expr = nullptr;
volatile const char* g_sentai_assert_file = nullptr;   // -> BFAR field
}

extern "C" void sentai_assert_fail(uint32_t caller_lr) {
    sentai_fault_save(SERR_SYS_ASSERT, /*pc=*/0, caller_lr,
                      /*cfsr=*/0,
                      /*fault_addr=*/(uint32_t)(uintptr_t)g_sentai_assert_file,
                      g_sentai_uptime_ms,
                      /*r0=*/(uint32_t)(uintptr_t)g_sentai_assert_expr);
}

// ---------------------------------------------------------------------------
// Fault C handler — called from naked assembly trampolines below.
//   frame     : pointer to the auto-saved exception frame on PSP or MSP
//   fault_code: SERR code identifying which fault handler was entered
//
// Exception frame layout (pushed by hardware, sp points at r0):
//   sp[0]=r0  sp[1]=r1  sp[2]=r2  sp[3]=r3
//   sp[4]=r12 sp[5]=lr  sp[6]=pc  sp[7]=xpsr
//
// extern "C" is required so the naked assembly trampolines can branch here
// by unmangled name.
// ---------------------------------------------------------------------------
extern "C" void sentai_fault_c(uint32_t *frame, uint16_t fault_code, uint32_t exc_return) {
    // Mask interrupts immediately so no ISR can preempt crash logging (FLT-H2).
    __asm volatile("cpsid i" ::: "memory");

    // Read fault status registers BEFORE dereferencing `frame` (FLT-C1).
    uint32_t cfsr = *CFSR_ADDR;
    uint32_t hfsr = *HFSR_ADDR;

    // Determine precise fault address: BFAR for bus faults, MMFAR for MPU faults
    uint32_t fault_addr = 0;
    if (cfsr & CFSR_BFARVALID) {
        fault_addr = *BFAR_ADDR;
    } else if (cfsr & CFSR_MMARVALID) {
        fault_addr = *MMFAR_ADDR;
    }

    const bool sdram_bus_fault =
        (cfsr & CFSR_BFARVALID) &&
        fault_addr >= 0x80000000UL && fault_addr <= 0x8FFFFFFFUL;

    // Validate exception frame pointer alignment, RAM bounds, and stacking
    // status before reading frame[0..7] so a corrupted PSP/MSP never triggers
    // a nested HardFault / CPU lockup (FLT-C1).
    const uint32_t sp = (uint32_t)(uintptr_t)frame;
    const bool stack_err = (cfsr & (CFSR_MSTKERR | CFSR_BSTKERR)) != 0UL;
    uint32_t region_start = 0UL, region_end = 0UL;
    const bool in_ram = fault_ram_region_bounds(sp, !sdram_bus_fault,
                                                &region_start, &region_end);
    const bool frame_ok = !stack_err && ((sp & 3UL) == 0UL) &&
                          in_ram && ((region_end - sp) >= 32UL);

    uint32_t pc = 0, lr = 0, r0 = sp, r1 = 0, r2 = 0, r3 = 0;
    if (frame_ok) {
        r0 = frame[0];
        r1 = frame[1];
        r2 = frame[2];
        r3 = frame[3];
        lr = frame[5];
        pc = frame[6];
    }

    // --- Persist to SRC GPR (survives warm reset, readable on next boot) ---
    sentai_fault_save(fault_code, pc, lr, cfsr, fault_addr,
                      g_sentai_uptime_ms, r0);

    // --- Crash record into the persistent crash-text slot (no printf) ---
    if (sdram_bus_fault) {
        fault_system_reset();
    }
    fault_puts("\r\n*** CRASH: code="); fault_puthex(fault_code);
    fault_field(" PC=", pc);  fault_field(" LR=", lr);
    fault_field(" CFSR=", cfsr); fault_field(" HFSR=", hfsr);
    fault_field(" BFAR=", fault_addr);
    fault_puts(" up="); fault_putdec(g_sentai_uptime_ms); fault_puts("ms\r\n");
    if (frame_ok) {
        fault_field("  r0=", r0); fault_field(" r1=", r1);
        fault_field(" r2=", r2);  fault_field(" r3=", r3);
        fault_puts("\r\n");
    } else {
        fault_field("  frame INVALID SP=", sp);
        fault_puts("\r\n");
    }

    // Decode CFSR bits (ARM DDI0403D): MMFSR[7:0] | BFSR[15:8] | UFSR[31:16]
    // MMFSR — MemManage Fault Status
    if (cfsr & 0x00000001UL) fault_puts("  IACCVIOL: MPU instruction access violation\r\n");
    if (cfsr & 0x00000002UL) fault_puts("  DACCVIOL: MPU data access violation\r\n");
    if (cfsr & 0x00000008UL) fault_puts("  MUNSTKERR: MPU fault on exception return\r\n");
    if (cfsr & 0x00000010UL) fault_puts("  MSTKERR: MPU fault on exception entry\r\n");
    // BFSR — Bus Fault Status
    if (cfsr & 0x00000100UL) fault_puts("  IBUSERR: instruction bus error\r\n");
    if (cfsr & 0x00000200UL) fault_puts("  PRECISERR: precise data bus error @ BFAR\r\n");
    if (cfsr & 0x00000400UL) fault_puts("  IMPRECISERR: imprecise data bus error\r\n");
    if (cfsr & 0x00000800UL) fault_puts("  BUNSTKERR: bus fault on exception return\r\n");
    if (cfsr & 0x00001000UL) fault_puts("  BSTKERR: bus fault on exception entry\r\n");
    // UFSR — UsageFault Status
    if (cfsr & 0x00010000UL) fault_puts("  UNDEFINSTR: undefined instruction\r\n");
    if (cfsr & 0x00020000UL) fault_puts("  INVSTATE: invalid CPU state (bad EPSR.T)\r\n");
    if (cfsr & 0x00040000UL) fault_puts("  INVPC: invalid exception return value\r\n");
    if (cfsr & 0x00080000UL) fault_puts("  NOCP: coprocessor access (FPU disabled?)\r\n");
    if (cfsr & 0x01000000UL) fault_puts("  UNALIGNED: unaligned memory access\r\n");
    if (cfsr & 0x02000000UL) fault_puts("  DIVBYZERO: integer divide by zero\r\n");
    // HFSR
    if (hfsr & 0x00000002UL) fault_puts("  VECTTBL: vector table read fault\r\n");
    if (hfsr & 0x40000000UL) fault_puts("  FORCED: hard fault escalated from lower fault\r\n");

    // Faulting context: EXC_RETURN (bit 4 clear = extended FP frame, bit 2 = PSP), xPSR, r12 and the task
    // name, then the raw words above the 8-word frame.  A wrong return address taken from the stack
    // (INVSTATE with a data pointer as PC) can only be explained from these.
    fault_field("  EXC=", exc_return);
    if (frame_ok) { fault_field(" xPSR=", frame[7]); fault_field(" r12=", frame[4]); }
    fault_field(" SP=", sp);
    if ((exc_return & 4UL) != 0UL) {
        const char* tn = pcTaskGetName(nullptr);
        if (tn != nullptr) { fault_puts(" task="); sentai_fault_text(tn, fault_strlen(tn) > 15 ? 15 : fault_strlen(tn)); }
    }
    fault_puts("\r\n");
    // Raw words around the frame: 8 below it (stale saves of the last switch), the frame, 16 above.
    // Strictly require [sp - 32, sp + 96) to remain within [region_start, region_end) (C-04).
    if (frame_ok && (sp >= region_start + 32UL) && ((region_end - sp) >= 96UL)) {
        fault_puts("  raw-8..+23:");
        for (int32_t i = -8; i < 24; i++) {
            char b[10]; uint32_t n = 0; b[n++] = (i == 0 || i == 8) ? '|' : ' ';
            const uint32_t v = frame[i];
            for (int h = 0; h < 8; h++) { const uint32_t nib = (v >> (28 - 4 * h)) & 0xFu; b[n++] = (char)(nib < 10u ? ('0' + nib) : ('A' + nib - 10u)); }
            sentai_fault_text(b, n);
        }
        fault_puts("\r\n");
    }

    // Scan stack above exception frame for potential return addresses, clamped
    // strictly to the containing RAM region's end (never cross __StackTop) and
    // covering ITCM, OCRAM (.usb_host), and SDRAM code sections (FLT-H1).
    fault_puts("  Stack hint (possible callers):");
    int found = 0;
    if (frame_ok) {
        uint32_t max_words = (region_end - sp) / 4UL;
        uint32_t limit = (max_words < 40UL) ? max_words : 40UL;
        for (uint32_t i = 8; i < limit && found < 5; i++) {
            uint32_t word = frame[i];
            if ((word & 1UL) &&
                ((word >= 0x00000C00UL && word <= 0x0003FFFFUL) ||
                 (word >= 0x20240000UL && word <= 0x2033FFFFUL) ||
                 (word >= 0x80E00000UL && word <= 0x81FFFFFFUL))) {
                fault_puts(" "); fault_puthex(word & ~1UL);
                found++;
            }
        }
    }
    if (found == 0) fault_puts(" (none in range)");
    fault_puts("\r\n");

    // --- Immediate system reset (triggers watchdog path, increments boot counter) ---
    fault_system_reset();
}

// ---------------------------------------------------------------------------
// HardFault_Handler — naked trampoline
// Determines whether MSP or PSP was active, passes frame pointer to C handler.
// ---------------------------------------------------------------------------
extern "C" __attribute__((naked)) void HardFault_Handler(void) {
    __asm volatile(
        "tst  lr, #4       \n\t"   // check EXC_RETURN bit 2: 0=MSP, 1=PSP
        "ite  eq           \n\t"
        "mrseq r0, msp     \n\t"   // r0 = MSP (fault in ISR or main stack)
        "mrsne r0, psp     \n\t"   // r0 = PSP (fault in FreeRTOS task)
        "movw r1, #0x0FFF  \n\t"   // r1 = SERR_SYS_HARDFAULT (low 16 bits)
        "mov  r2, lr       \n\t"   // r2 = EXC_RETURN (frame type, stack used)
        "b    sentai_fault_c\n\t"
    );
}

// BusFault, UsageFault, MemManage — redirect to same handler with own SERR code.
// These are escalated to HardFault by default (SHCSR not explicitly enabled),
// so these handlers fire only if the caller enables them in SCB->SHCSR.
// Providing them here ensures correct SERR codes if they're ever enabled.
extern "C" __attribute__((naked)) void BusFault_Handler(void) {
    __asm volatile(
        "tst  lr, #4       \n\t"
        "ite  eq           \n\t"
        "mrseq r0, msp     \n\t"
        "mrsne r0, psp     \n\t"
        "movw r1, #0x0FF4  \n\t"   // r1 = SERR_SYS_BUS_FAULT
        "mov  r2, lr       \n\t"   // r2 = EXC_RETURN (frame type, stack used)
        "b    sentai_fault_c\n\t"
    );
}

extern "C" __attribute__((naked)) void UsageFault_Handler(void) {
    __asm volatile(
        "tst  lr, #4       \n\t"
        "ite  eq           \n\t"
        "mrseq r0, msp     \n\t"
        "mrsne r0, psp     \n\t"
        "movw r1, #0x0FF5  \n\t"   // r1 = SERR_SYS_USAGE_FAULT
        "mov  r2, lr       \n\t"   // r2 = EXC_RETURN (frame type, stack used)
        "b    sentai_fault_c\n\t"
    );
}

// DebugMon_Handler -- fires when a DWT comparator armed from the REPL (sentai.sys.poke32 on DWT_COMPn /
// DWT_MASKn / DWT_FUNCTIONn, with DEMCR.MON_EN set) sees the watched access.  Diagnostic for memory
// corruption without a debugger: the saved PC is the instruction right after the offending access.
extern "C" __attribute__((naked)) void DebugMon_Handler(void) {
    __asm volatile(
        "tst  lr, #4       \n\t"
        "ite  eq           \n\t"
        "mrseq r0, msp     \n\t"
        "mrsne r0, psp     \n\t"
        "movw r1, #0x0FF7  \n\t"   // r1 = SERR_SYS_WATCHPOINT
        "mov  r2, lr       \n\t"   // r2 = EXC_RETURN (frame type, stack used)
        "b    sentai_fault_c\n\t"
    );
}

extern "C" __attribute__((naked)) void MemManage_Handler(void) {
    __asm volatile(
        "tst  lr, #4       \n\t"
        "ite  eq           \n\t"
        "mrseq r0, msp     \n\t"
        "mrsne r0, psp     \n\t"
        "movw r1, #0x0FF6  \n\t"   // r1 = SERR_SYS_MEMMANAGE
        "mov  r2, lr       \n\t"   // r2 = EXC_RETURN (frame type, stack used)
        "b    sentai_fault_c\n\t"
    );
}

// ---------------------------------------------------------------------------
// sentai_fault_stack_overflow_record -- called from vApplicationStackOverflowHook
// (PendSV / handler context: no printf, no SERR_LOG, no dmesg).
// ---------------------------------------------------------------------------
extern "C" void sentai_fault_stack_overflow_record(const char *task_name,
                                                   uint32_t name_hash,
                                                   uint32_t caller_lr) {
    __asm volatile("cpsid i" ::: "memory");
    sentai_fault_save(SERR_SYS_STACK_OVF, /*pc=*/0, caller_lr,
                      /*cfsr=*/0, /*fault_addr=*/name_hash,
                      g_sentai_uptime_ms, /*r0=*/0);
    fault_puts("\r\n*** STACK OVERFLOW in task '");
    if (task_name) {
        size_t n = fault_strlen(task_name);
        sentai_fault_text(task_name, n > 16u ? 16u : n);
    }
    fault_puts("' LR="); fault_puthex(caller_lr);
    fault_puts(" up="); fault_putdec(g_sentai_uptime_ms);
    fault_puts("ms -- resetting\r\n");
}

// ---------------------------------------------------------------------------
// vApplicationMallocFailedHook — strong override of the weak version in
// libs/FreeRTOS/app_callbacks.c.  Saves breadcrumb and resets.
// ---------------------------------------------------------------------------
extern "C" void vApplicationMallocFailedHook(void) {
    __asm volatile("cpsid i" ::: "memory");
    // __builtin_return_address(0) gives the call site (who called malloc)
    uint32_t caller_lr = (uint32_t)__builtin_return_address(0);
    sentai_fault_save(SERR_SYS_MALLOC_FAIL, 0, caller_lr, 0, 0,
                      g_sentai_uptime_ms, 0);
    fault_puts("\r\n*** MALLOC FAILED caller LR="); fault_puthex(caller_lr);
    fault_puts(" -- resetting\r\n");
    // Immediate reset preserving PRIGROUP + DSB (FLT-H2)
    fault_system_reset();
}
