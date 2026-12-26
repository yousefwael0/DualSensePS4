/*
 * DualSensePS4 - Shared PS4 Ring-0 Kernel Layout & Symbol Helpers
 */

#include "kernel.h"

RING0_FN bool kernel_get_layout(KernelLayout *out) {
    if (!out) return false;
    out->kbase      = 0;
    out->rx_lo      = 0;
    out->rx_hi      = 0;
    out->ro_lo      = 0;
    out->ro_hi      = 0;
    out->rw_lo      = 0;
    out->rw_file_hi = 0;
    out->rw_hi      = 0;

    uint32_t lo, hi;
    __asm__ volatile("rdmsr" : "=a"(lo), "=d"(hi) : "c"(0xC0000082));
    uint64_t base = (((uint64_t)hi << 32) | lo) - 0x1C0ULL;
    if (!kernel_is_ptr(base) || (base & 0x3FFFULL) != 0) return false;
    if (*(const volatile uint32_t *)base != 0x464C457FU) return false; // "\x7FELF"

    uint64_t phoff = *(const volatile uint64_t *)(base + 0x20);
    uint16_t phent = *(const volatile uint16_t *)(base + 0x36);
    uint16_t phnum = *(const volatile uint16_t *)(base + 0x38);
    if (phoff != 0x40ULL || phent != 0x38U || phnum == 0 || phnum > 32U) return false;

    uint64_t rx_lo = 0, rx_hi = 0;
    uint64_t ro_lo = 0, ro_hi = 0;
    uint64_t rw_lo = 0, rw_file_hi = 0, rw_hi = 0;

    for (uint16_t i = 0; i < phnum; ++i) {
        uint64_t ph     = base + phoff + (uint64_t)i * phent;
        uint32_t ptype  = *(const volatile uint32_t *)(ph);
        uint32_t pflags = *(const volatile uint32_t *)(ph + 4);
        uint64_t pva    = *(const volatile uint64_t *)(ph + 16);
        uint64_t pfsz   = *(const volatile uint64_t *)(ph + 32);
        uint64_t pmsz   = *(const volatile uint64_t *)(ph + 40);
        if (ptype != 1U || pva < base || pmsz == 0 || pmsz > 0x10000000ULL) continue;

        if ((pflags & 1U) && pfsz > 0) {
            if (!rx_lo || pva < rx_lo) rx_lo = pva;
            if (pva + pfsz > rx_hi) rx_hi = pva + pfsz;
        }
        if (!(pflags & 2U) && pfsz > 0) {
            if (!ro_lo || pva < ro_lo) ro_lo = pva;
            if (pva + pfsz > ro_hi) ro_hi = pva + pfsz;
        }
        if (pflags & 2U) {
            if (!rw_lo || pva < rw_lo) rw_lo = pva;
            if (pva + pfsz > rw_file_hi) rw_file_hi = pva + pfsz;
            if (pva + pmsz > rw_hi) rw_hi = pva + pmsz;
        }
    }

    if (!rx_lo || rx_hi <= rx_lo || !ro_lo || ro_hi <= ro_lo || !rw_lo || rw_hi <= rw_lo) {
        return false;
    }
    if (rw_file_hi <= rw_lo) rw_file_hi = rw_hi;

    out->kbase      = base;
    out->rx_lo      = rx_lo;
    out->rx_hi      = rx_hi;
    out->ro_lo      = ro_lo;
    out->ro_hi      = ro_hi;
    out->rw_lo      = rw_lo;
    out->rw_file_hi = rw_file_hi;
    out->rw_hi      = rw_hi;
    return true;
}

RING0_FN void kernel_make_rx_window(const KernelLayout *kl, uint64_t anchor,
                                    uint64_t before, uint64_t after,
                                    uint64_t *out_lo, uint64_t *out_hi) {
    uint64_t lo = kl->rx_lo;
    uint64_t hi = kl->rx_hi;
    if (anchor >= kl->rx_lo && anchor < kl->rx_hi) {
        lo = (anchor > kl->rx_lo + before) ? (anchor - before) : kl->rx_lo;
        hi = (kl->rx_hi - anchor > after)  ? (anchor + after)  : kl->rx_hi;
    }
    *out_lo = lo;
    *out_hi = hi;
}

RING0_FN bool kernel_find_cdevsw(const KernelLayout *kl, const char *name,
                                 uint64_t *out_cdevsw, uint64_t *out_ioctl) {
    if (!kl || !name || !name[0]) return false;
    uint64_t nlen = 0;
    while (name[nlen]) nlen++;
    nlen++; // include NUL

    uint64_t scan_end = kl->rw_file_hi;
    if (scan_end <= kl->rw_lo + 0x48ULL) scan_end = kl->rw_hi;

    for (uint64_t a = kl->rw_lo; a + 0x48ULL <= scan_end; a += 8ULL) {
        if (*(const volatile uint32_t *)a != 0x17122009U) continue; // FreeBSD D_VERSION
        uint64_t name_ptr  = *(const volatile uint64_t *)(a + 0x08);
        uint64_t ioctl_ptr = *(const volatile uint64_t *)(a + 0x38);
        if (!kernel_in_range(name_ptr, kl->ro_lo, kl->ro_hi - nlen)) continue;
        if (!kernel_is_ptr(ioctl_ptr)) continue;

        // Pick an in-.text driver function as anchor (falls back to d_read/d_write/d_open/d_close
        // if d_ioctl is already hooked by bt_audio's kernel wrapper).
        uint64_t anchor = 0;
        if (kernel_in_range(ioctl_ptr, kl->rx_lo, kl->rx_hi - 16ULL)) {
            anchor = ioctl_ptr;
        } else {
            static const uint32_t s_fn_offs[4] = { 0x28, 0x30, 0x10, 0x20 };
            for (int f = 0; f < 4; ++f) {
                uint64_t fp = *(const volatile uint64_t *)(a + s_fn_offs[f]);
                if (kernel_in_range(fp, kl->rx_lo, kl->rx_hi - 16ULL)) {
                    anchor = fp;
                    break;
                }
            }
        }
        if (!anchor) continue;

        const volatile char *nm = (const volatile char *)name_ptr;
        bool eq = true;
        for (uint64_t i = 0; i < nlen; ++i) {
            if (nm[i] != name[i]) { eq = false; break; }
        }
        if (eq) {
            if (out_cdevsw) *out_cdevsw = a;
            if (out_ioctl)  *out_ioctl  = anchor;
            return true;
        }
    }
    return false;
}

RING0_FN uint64_t kernel_find_ro_str(const KernelLayout *kl, const char *needle) {
    if (!kl || !needle || !needle[0]) return 0;
    uint64_t nlen = 0;
    while (needle[nlen]) nlen++;
    nlen++; // include NUL

    uint64_t len = kl->ro_hi - kl->ro_lo;
    if (len < nlen) return 0;
    const volatile uint8_t *p = (const volatile uint8_t *)kl->ro_lo;
    for (uint64_t k = 0; k + nlen <= len; ++k) {
        if (p[k] != (uint8_t)needle[0]) continue;
        bool eq = true;
        for (uint64_t j = 1; j < nlen; ++j) {
            if (p[k + j] != (uint8_t)needle[j]) { eq = false; break; }
        }
        if (eq) return kl->ro_lo + k;
    }
    return 0;
}

RING0_FN uint64_t kernel_find_bt_send_anchor(const KernelLayout *kl, uint64_t bt_ioctl) {
    if (!kl) return 0;
    uint64_t lo = 0, hi = 0;
    kernel_make_rx_window(kl, bt_ioctl, 0x30000ULL, 0x30000ULL, &lo, &hi);
    if (hi <= lo + 32ULL) return 0;

    // Locate `mov $0x802f3709, r32` (B8..BF or 41 B8..BF) next to link+0x1574 capacity read
    for (uint64_t a = lo + 16ULL; a + 20ULL <= hi; ++a) {
        const volatile uint8_t *p = (const volatile uint8_t *)a;
        if (p[0] != 0x09 || p[1] != 0x37 || p[2] != 0x2F || p[3] != 0x80) continue;

        uint64_t insn = 0;
        if (p[-1] >= 0xB8 && p[-1] <= 0xBF) {
            insn = (p[-2] == 0x41) ? (a - 2ULL) : (a - 1ULL);
        } else {
            continue;
        }

        // Confirm link+0x1574 displacement sits right next to the 0x802F3709 check
        bool has_cap_off = false;
        for (int d = -16; d <= 16; ++d) {
            const volatile uint8_t *q = (const volatile uint8_t *)(insn + (int64_t)d);
            if (q[0] == 0x74 && q[1] == 0x15 && q[2] == 0x00 && q[3] == 0x00) {
                has_cap_off = true;
                break;
            }
        }
        if (has_cap_off) return insn;
    }
    return 0;
}

RING0_FN void kernel_wp_begin(uint64_t *out_flags, uint64_t *out_cr0) {
    uint64_t flags, cr0;
    __asm__ volatile("pushfq; popq %0; cli; mov %%cr0, %1" : "=r"(flags), "=r"(cr0) :: "memory");
    uint64_t writable = cr0 & ~(1ULL << 16);
    __asm__ volatile("mov %0, %%cr0" :: "r"(writable) : "memory");
    *out_flags = flags;
    *out_cr0   = cr0;
}

RING0_FN void kernel_wp_end(uint64_t flags, uint64_t cr0) {
    __asm__ volatile("mov %0, %%cr0; pushq %1; popfq" :: "r"(cr0), "r"(flags) : "memory", "cc");
}
