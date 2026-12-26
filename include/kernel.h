/*
 * DualSensePS4 - Shared PS4 Ring-0 Kernel Layout & Symbol Helpers
 *
 * All functions in this module are compiled for Ring-0 execution
 * (general-regs-only, -mno-red-zone, zero libc calls).
 */

#ifndef KERNEL_H
#define KERNEL_H

#include <stdbool.h>
#include <stdint.h>

#define RING0_FN __attribute__((target("general-regs-only")))

typedef struct {
    uint64_t kbase;
    uint64_t rx_lo;
    uint64_t rx_hi;
    uint64_t ro_lo;
    uint64_t ro_hi;
    uint64_t rw_lo;
    uint64_t rw_file_hi; // end of initialized .data (pva + pfsz)
    uint64_t rw_hi;      // end of .data + .bss (pva + pmsz)
} KernelLayout;

RING0_FN static inline bool kernel_is_ptr(uint64_t addr) {
    return (addr >> 48) == 0xFFFFULL;
}

RING0_FN static inline bool kernel_in_range(uint64_t addr, uint64_t lo, uint64_t hi) {
    return addr >= lo && addr < hi;
}

// Resolve kernel base and ELF PT_LOAD segments (.text, .rodata, .data/.bss).
RING0_FN bool kernel_get_layout(KernelLayout *out);

// Clamp [anchor - before, anchor + after] safely inside [kl->rx_lo, kl->rx_hi].
RING0_FN void kernel_make_rx_window(const KernelLayout *kl, uint64_t anchor,
                                    uint64_t before, uint64_t after,
                                    uint64_t *out_lo, uint64_t *out_hi);

// Locate a FreeBSD character device cdevsw by d_name (e.g. "bt", "hid").
RING0_FN bool kernel_find_cdevsw(const KernelLayout *kl, const char *name,
                                 uint64_t *out_cdevsw, uint64_t *out_ioctl);

// Locate an exact NUL-terminated string inside kernel read-only memory.
RING0_FN uint64_t kernel_find_ro_str(const KernelLayout *kl, const char *needle);

// Locate SceBtDriver's bt_hid_send_report capacity check (0x1574 + 0x802F3709).
// Returns the start address of the `mov $0x802f3709, reg` instruction.
RING0_FN uint64_t kernel_find_bt_send_anchor(const KernelLayout *kl, uint64_t bt_ioctl);

// Disable / restore CR0 write protection and interrupts around kernel .text patches.
RING0_FN void kernel_wp_begin(uint64_t *out_flags, uint64_t *out_cr0);
RING0_FN void kernel_wp_end(uint64_t flags, uint64_t cr0);

#endif // KERNEL_H
