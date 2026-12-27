/*
 * DualSensePS4 - Shared PS4 Ring-0 Kernel Layout, Symbol & Allocator Helpers
 *
 * All functions in this module are compiled for Ring-0 execution
 * (general-regs-only, -mno-red-zone, zero libc calls).
 */

#ifndef KERNEL_H
#define KERNEL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define RING0_DECL __attribute__((target("general-regs-only")))
#define RING0_FN   __attribute__((target("general-regs-only"), no_builtin))

typedef struct {
    void *function;
    void *request;
} KernelExecArgs;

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

typedef struct {
    uint64_t copyin_fn;      // int copyin(const void *uaddr, void *kaddr, size_t len)
    uint64_t copyout_fn;     // int copyout(const void *kaddr, void *uaddr, size_t len)
    uint64_t kernel_map_ptr; // &kernel_map
    uint64_t kmem_alloc_fn;  // vm_offset_t kmem_alloc(vm_map_t map, vm_size_t size)
    uint64_t kmem_free_fn;   // void kmem_free(vm_map_t map, vm_offset_t addr, vm_size_t size)
} KernelMemHelpers;

typedef int      (*kernel_copyin_fn_t)(const void *uaddr, void *kaddr, uint64_t len);
typedef int      (*kernel_copyout_fn_t)(const void *kaddr, void *uaddr, uint64_t len);
typedef uint64_t (*kernel_kmem_alloc_fn_t)(void *map, uint64_t size);
typedef void     (*kernel_kmem_free_fn_t)(void *map, uint64_t addr, uint64_t size);

RING0_FN static inline bool kernel_is_ptr(uint64_t addr) {
    return (addr >> 48) == 0xFFFFULL;
}

RING0_FN static inline bool kernel_in_range(uint64_t addr, uint64_t lo, uint64_t hi) {
    return addr >= lo && addr < hi;
}

RING0_FN static inline bool kernel_is_fn_prologue(uint64_t addr, uint64_t lo, uint64_t hi) {
    return addr >= lo && addr + 4ULL <= hi &&
           (addr & 0xFULL) == 0 &&
           *(const volatile uint32_t *)addr == 0xE5894855U; // push rbp; mov rsp, rbp
}

RING0_FN static inline uint64_t kernel_find_prologue_back(uint64_t addr, uint64_t max_back,
                                                        uint64_t lo, uint64_t hi) {
    for (uint64_t d = 0; d <= max_back && addr >= lo + d; ++d) {
        uint64_t p = addr - d;
        if (kernel_is_fn_prologue(p, lo, hi)) return p;
    }
    return 0;
}

// Resolve kernel base and ELF PT_LOAD segments (.text, .rodata, .data/.bss).
RING0_DECL bool kernel_get_layout(KernelLayout *out);

// Clamp [anchor - before, anchor + after] safely inside [kl->rx_lo, kl->rx_hi].
RING0_DECL void kernel_make_rx_window(const KernelLayout *kl, uint64_t anchor,
                                      uint64_t before, uint64_t after,
                                      uint64_t *out_lo, uint64_t *out_hi);

// Locate a FreeBSD character device cdevsw by d_name (e.g. "bt", "hid").
RING0_DECL bool kernel_find_cdevsw(const KernelLayout *kl, const char *name,
                                   uint64_t *out_cdevsw, uint64_t *out_ioctl);

// Locate an exact NUL-terminated string inside kernel read-only memory.
RING0_DECL uint64_t kernel_find_ro_str(const KernelLayout *kl, const char *needle);

// Locate SceBtDriver's bt_hid_send_report capacity check (0x1574 + 0x802F3709).
RING0_DECL uint64_t kernel_find_bt_send_anchor(const KernelLayout *kl, uint64_t bt_ioctl);

// Resolve raw FreeBSD copyin, copyout, &kernel_map, kmem_alloc, and kmem_free.
RING0_DECL bool kernel_find_mem_helpers(const KernelLayout *kl, KernelMemHelpers *out);

// Disable / restore CR0 write protection and interrupts around kernel .text patches.
RING0_DECL void kernel_wp_begin(uint64_t *out_flags, uint64_t *out_cr0);
RING0_DECL void kernel_wp_end(uint64_t flags, uint64_t cr0);

#endif // KERNEL_H
