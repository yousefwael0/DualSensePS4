/*
 * DualSensePS4 - SceBtDriver Ring-0 Kernel Operations
 */

#include "bt_kernel.h"
#include "daemon_syscalls.h"
#include "kernel.h"
#include "log.h"
#include <string.h>

#define ALLOWLIST_PAIRS 5

// -------------------------------------------------------------
// Firmware-Agnostic 5-Pair Bluetooth Allowlist Patch
// -------------------------------------------------------------

struct AllowlistReq {
    int      restore;
    int      use_cached;
    uint32_t offsets[ALLOWLIST_PAIRS * 2];
    uint32_t pair_count;
    int      detail_code;
};

static uint32_t s_allowlist_offsets[ALLOWLIST_PAIRS * 2];
static bool     s_allowlist_cached = false;

RING0_FN static inline bool aob_is_cmp_imm(const volatile uint8_t *p) {
    uint8_t b1 = p[-1];
    uint8_t b2 = p[-2];
    uint8_t b3 = p[-3];
    if (b1 == 0x3D) return true;
    if (b2 == 0x81 && ((b1 >> 3) & 7) == 7) return true;
    if (b3 == 0x81 && ((b2 >> 3) & 7) == 7) return true;
    return false;
}

RING0_FN static uint64_t aob_find_cmp_near(uint64_t target, uint64_t radius,
                                           uint64_t lo, uint64_t hi, uint32_t imm) {
    if (lo + 4ULL > hi) return 0;
    for (uint64_t d = 0; d <= radius; ++d) {
        if (target + d >= lo + 3ULL && target + d + 4ULL <= hi) {
            uint64_t a = target + d;
            if (*(const volatile uint32_t *)a == imm && aob_is_cmp_imm((const volatile uint8_t *)a)) {
                return a;
            }
        }
        if (d > 0 && target >= d && target - d >= lo + 3ULL && target - d + 4ULL <= hi) {
            uint64_t a = target - d;
            if (*(const volatile uint32_t *)a == imm && aob_is_cmp_imm((const volatile uint8_t *)a)) {
                return a;
            }
        }
    }
    return 0;
}

RING0_FN static bool aob_match_allowlist_cluster(uint64_t kbase, uint64_t scan_lo, uint64_t scan_hi,
                                                 uint32_t vid_imm, uint32_t pid_imm,
                                                 uint32_t out_offsets[ALLOWLIST_PAIRS * 2]) {
    for (uint64_t v0 = scan_lo + 3ULL; v0 + 4ULL <= scan_hi; ++v0) {
        if (*(const volatile uint32_t *)v0 != vid_imm) continue;
        if (!aob_is_cmp_imm((const volatile uint8_t *)v0)) continue;

        uint64_t p0 = aob_find_cmp_near(v0 + 0x30ULL, 0x30ULL, scan_lo, scan_hi, pid_imm);
        if (!p0) continue;

        uint64_t v1 = aob_find_cmp_near(v0 + 0x870ULL, 0x200ULL, scan_lo, scan_hi, vid_imm);
        if (!v1 || v1 == v0) continue;
        uint64_t p1 = aob_find_cmp_near(v1 + 0x33ULL, 0x30ULL, scan_lo, scan_hi, pid_imm);
        if (!p1 || p1 == p0) continue;

        uint64_t v2 = aob_find_cmp_near(v0 + 0x4632ULL, 0x600ULL, scan_lo, scan_hi, vid_imm);
        if (!v2 || v2 == v1) continue;
        uint64_t p2 = aob_find_cmp_near(v2 + 0xBF2ULL, 0x300ULL, scan_lo, scan_hi, pid_imm);
        if (!p2 || p2 == p1 || p2 == p0) continue;

        uint64_t v3 = aob_find_cmp_near(v2 + 0x3B5ULL, 0x200ULL, scan_lo, scan_hi, vid_imm);
        if (!v3 || v3 == v2) continue;
        uint64_t p3 = aob_find_cmp_near(v3 + 0x4E1ULL, 0x300ULL, scan_lo, scan_hi, pid_imm);
        if (!p3 || p3 == p2 || p3 == p1 || p3 == p0) continue;

        uint64_t v4 = aob_find_cmp_near(v3 + 0x7EULL, 0x100ULL, scan_lo, scan_hi, vid_imm);
        if (!v4 || v4 == v3) continue;
        uint64_t p4 = aob_find_cmp_near(v4 + 0x4F3ULL, 0x300ULL, scan_lo, scan_hi, pid_imm);
        if (!p4 || p4 == p3 || p4 == p2 || p4 == p1 || p4 == p0) continue;

        out_offsets[0] = (uint32_t)(v0 - kbase);
        out_offsets[1] = (uint32_t)(p0 - kbase);
        out_offsets[2] = (uint32_t)(v1 - kbase);
        out_offsets[3] = (uint32_t)(p1 - kbase);
        out_offsets[4] = (uint32_t)(v2 - kbase);
        out_offsets[5] = (uint32_t)(p2 - kbase);
        out_offsets[6] = (uint32_t)(v3 - kbase);
        out_offsets[7] = (uint32_t)(p3 - kbase);
        out_offsets[8] = (uint32_t)(v4 - kbase);
        out_offsets[9] = (uint32_t)(p4 - kbase);
        return true;
    }
    return false;
}

RING0_FN static int patch_allowlist_cb(void *thread, KernelExecArgs *args) {
    (void)thread;
    if (!args || !args->request) return 22;
    struct AllowlistReq *req = (struct AllowlistReq *)args->request;

    int restore = req->restore;
    if (restore != 0 && restore != 1) return 22;

    KernelLayout kl;
    if (!kernel_get_layout(&kl)) { req->detail_code = -1; return 22; }

    uint32_t active_offsets[ALLOWLIST_PAIRS * 2];
    if (req->use_cached) {
        for (unsigned i = 0; i < ALLOWLIST_PAIRS * 2; ++i) active_offsets[i] = req->offsets[i];
    } else {
        uint64_t bt_anchor = 0;
        if (!kernel_find_cdevsw(&kl, "bt", NULL, &bt_anchor)) { req->detail_code = -2; return 45; }
        uint64_t scan_lo = 0, scan_hi = 0;
        kernel_make_rx_window(&kl, bt_anchor, 0x20000ULL, 0x20000ULL, &scan_lo, &scan_hi);

        bool found = aob_match_allowlist_cluster(kl.kbase, scan_lo, scan_hi,
                                                 0x0000044FU, 0x00001000U, active_offsets);
        if (!found) {
            found = aob_match_allowlist_cluster(kl.kbase, scan_lo, scan_hi,
                                                0x0000054CU, 0x00000CE6U, active_offsets);
        }
        if (!found) { req->detail_code = -3; return 45; }
        for (unsigned i = 0; i < ALLOWLIST_PAIRS * 2; ++i) req->offsets[i] = active_offsets[i];
    }

    req->pair_count = ALLOWLIST_PAIRS;

    unsigned original_count = 0, patched_count = 0;
    for (unsigned i = 0; i < ALLOWLIST_PAIRS * 2; ++i) {
        uint64_t addr = kl.kbase + active_offsets[i];
        if (!kernel_in_range(addr, kl.rx_lo, kl.rx_hi - 4ULL)) { req->detail_code = 0x180 + (int)i; return 22; }
        uint32_t old_val = (i & 1U) ? 0x1000U : 0x044FU;
        uint32_t new_val = (i & 1U) ? 0x0CE6U : 0x054CU;
        uint32_t cur     = *(const volatile uint32_t *)addr;
        if (cur == old_val)      ++original_count;
        else if (cur == new_val) ++patched_count;
        else { req->detail_code = 0x100 + (int)i; return 0x100 + (int)i; }
    }

    if (original_count && patched_count) { req->detail_code = 0x200 + (int)original_count; return 0x200 + (int)original_count; }
    if ((!restore && patched_count == ALLOWLIST_PAIRS * 2) ||
        (restore && original_count == ALLOWLIST_PAIRS * 2)) {
        req->detail_code = 0;
        return 0;
    }

    uint64_t flags, cr0;
    kernel_wp_begin(&flags, &cr0);
    for (unsigned i = 0; i < ALLOWLIST_PAIRS * 2; ++i) {
        uint32_t old_val = (i & 1U) ? 0x1000U : 0x044FU;
        uint32_t new_val = (i & 1U) ? 0x0CE6U : 0x054CU;
        *(volatile uint32_t *)(kl.kbase + active_offsets[i]) = restore ? old_val : new_val;
    }
    kernel_wp_end(flags, cr0);

    req->detail_code = 0;
    return 0;
}

int bt_kernel_patch_allowlist(bool restore) {
    struct AllowlistReq req;
    memset(&req, 0, sizeof(req));
    req.restore = restore ? 1 : 0;
    if (s_allowlist_cached) {
        req.use_cached = 1;
        memcpy(req.offsets, s_allowlist_offsets, sizeof(s_allowlist_offsets));
    }

    long ret = daemon_sys_kexec(patch_allowlist_cb, &req);
    daemon_log(LOG_LEVEL_INFO, "DualSense BT Kernel Allowlist Patch (restore=%d, pairs=%u, detail=%d) = %ld",
               req.restore, req.pair_count, req.detail_code, ret);

    if (ret == 0 && !s_allowlist_cached && req.pair_count == ALLOWLIST_PAIRS) {
        memcpy(s_allowlist_offsets, req.offsets, sizeof(s_allowlist_offsets));
        s_allowlist_cached = true;
    }
    return (int)ret;
}

// -------------------------------------------------------------
// Deterministic SceBtDriver Symbol Resolution
// -------------------------------------------------------------

typedef struct {
    bool     resolved;
    uint64_t kbase;
    uint64_t bt_anchor;
    uint64_t send_hit;
    uint64_t l2cap_fn;      // bt_l2cap_send
    uint64_t l2cap_fmt;     // exact format string passed by bt_hid_send_report to bt_l2cap_send
    uint64_t copyin_fn;     // FreeBSD copyin(uaddr, kaddr, len)
    uint64_t g_bt_ctx_ptr;  // &g_bt_ctx
    uint64_t lock_fn;       // bt_sdio_lock
    uint64_t unlock_fn;     // bt_sdio_unlock
    uint64_t cmd_fn;        // SceBtDriver HCI command sender
    uint64_t fmt22_str;     // "22\0" format string in .rodata
    uint32_t ctx_src;
    char     l2cap_fmt_preview[16];
} BtKernelSyms;

static BtKernelSyms s_bt_syms;

struct BtResolveReq {
    BtKernelSyms syms;
    int          rc;
};

RING0_FN static uint64_t bt_find_lock_wrapper(const KernelLayout *kl, uint64_t bt_lo, uint64_t bt_hi,
                                              const char *name) {
    uint64_t str = kernel_find_ro_str(kl, name);
    if (!str) return 0;

    uint64_t ref = 0;
    for (uint64_t a = bt_lo + 1ULL; a + 6ULL <= bt_hi; ++a) {
        const volatile uint8_t *p = (const volatile uint8_t *)a;
        if (p[0] != 0x8D || (p[1] & 0xC7) != 0x05) continue;
        if ((p[-1] & 0xF0) != 0x40) continue;
        int32_t disp = *(const volatile int32_t *)(a + 2);
        if (a + 6ULL + (uint64_t)(int64_t)disp == str) { ref = a - 1ULL; break; }
    }
    if (!ref) return 0;

    uint64_t helper = kernel_find_prologue_back(ref, 0xA0ULL, bt_lo, bt_hi);
    if (!helper) return 0;

    uint64_t wlo = (helper > bt_lo + 0x100ULL) ? (helper - 0x100ULL) : bt_lo;
    uint64_t whi = (helper + 0x100ULL < bt_hi) ? (helper + 0x100ULL) : bt_hi;
    for (uint64_t a = wlo; a + 5ULL <= whi; ++a) {
        if (a >= helper && a < helper + 0x20ULL) continue;
        if (*(const volatile uint8_t *)a != 0xE8) continue;
        int32_t disp = *(const volatile int32_t *)(a + 1);
        if (a + 5ULL + (uint64_t)(int64_t)disp == helper) {
            uint64_t wrap = kernel_find_prologue_back(a, 0x30ULL, bt_lo, bt_hi);
            if (wrap && wrap != helper) return wrap;
        }
    }
    return 0;
}

RING0_FN static uint64_t bt_extract_ctx_before_loop(const KernelLayout *kl, uint64_t loop_hit) {
    if (!kl || loop_hit < kl->rx_lo + 0x60ULL) return 0;
    for (uint64_t d = 7ULL; d <= 0x60ULL; ++d) {
        uint64_t a = loop_hit - d;
        const volatile uint8_t *p = (const volatile uint8_t *)a;
        if ((p[0] != 0x48 && p[0] != 0x4C) || (p[1] != 0x8B && p[1] != 0x8D) || (p[2] & 0xC7) != 0x05) {
            continue;
        }
        int32_t disp = *(const volatile int32_t *)(a + 3);
        uint64_t cand = (a + 7ULL) + (uint64_t)(int64_t)disp;
        if (cand >= kl->rw_lo && cand + 8ULL <= kl->rw_hi && (cand & 7ULL) == 0) {
            uint64_t val = *(const volatile uint64_t *)cand;
            if (kernel_is_ptr(val)) return cand;
        }
    }
    return 0;
}

RING0_FN static uint64_t bt_find_ctx_in_l2cap_fn(const KernelLayout *kl, uint64_t l2cap_fn, uint64_t bt_hi) {
    uint64_t end = l2cap_fn + 0x120ULL;
    if (end > bt_hi) end = bt_hi;
    for (uint64_t a = l2cap_fn + 0x20ULL; a + 4ULL <= end; ++a) {
        uint32_t v = *(const volatile uint32_t *)a;
        if (v == 0x000042F2U || v == 0x00001588U) {
            uint64_t ctx = bt_extract_ctx_before_loop(kl, a);
            if (ctx) return ctx;
        }
    }
    return 0;
}

RING0_FN static int find_bt_cmd_fn(const KernelLayout *kl, uint64_t bt_lo, uint64_t bt_hi,
                                   uint64_t *out_cmd, uint64_t *out_fmt22) {
    uint64_t cmd_fn = 0;
    for (uint64_t a = bt_lo + 2ULL; a + 4ULL <= bt_hi; ++a) {
        const volatile uint8_t *p = (const volatile uint8_t *)a;
        if (p[0] == 0x02 && p[1] == 0x0B && p[2] == 0x2F && p[3] == 0x80 &&
            p[-1] >= 0xB8 && p[-1] <= 0xBF) {
            cmd_fn = kernel_find_prologue_back(a, 0x120ULL, bt_lo, bt_hi);
            if (cmd_fn) break;
        }
    }
    if (!cmd_fn) return -1;

    uint64_t fmt = 0;
    for (uint64_t a = bt_lo + 0x30ULL; a + 0x38ULL <= bt_hi; ++a) {
        const volatile uint8_t *p = (const volatile uint8_t *)a;
        if (p[0] != 0xBE || p[1] != 0x0F || p[2] != 0x04 || p[3] != 0x00 || p[4] != 0x00) continue;

        bool has_3c18 = false;
        for (int d = -0x30; d <= 0x30; ++d) {
            const volatile uint8_t *q = (const volatile uint8_t *)(a + (int64_t)d);
            if (q[0] == 0x18 && q[1] == 0x3C && q[2] == 0x00 && q[3] == 0x00) {
                has_3c18 = true;
                break;
            }
        }
        if (!has_3c18) continue;

        for (int d = -0x30; d <= 0x30; ++d) {
            uint64_t r = a + (int64_t)d;
            const volatile uint8_t *q = (const volatile uint8_t *)r;
            if ((q[0] == 0x48 || q[0] == 0x4C) && q[1] == 0x8D && (q[2] & 0xC7) == 0x05) {
                int32_t disp = *(const volatile int32_t *)(r + 3);
                uint64_t cand = (r + 7ULL) + (uint64_t)(int64_t)disp;
                if (kernel_in_range(cand, kl->ro_lo, kl->ro_hi - 3ULL) &&
                    *(const volatile uint8_t *)cand == '2' &&
                    *(const volatile uint8_t *)(cand + 1) == '2' &&
                    *(const volatile uint8_t *)(cand + 2) == 0) {
                    fmt = cand;
                    break;
                }
            }
        }
        if (fmt) break;
    }
    if (!fmt) return -2;

    *out_cmd   = cmd_fn;
    *out_fmt22 = fmt;
    return 0;
}

RING0_FN static int bt_resolve_syms_cb(void *thread, KernelExecArgs *args) {
    (void)thread;
    if (!args || !args->request) return 22;
    struct BtResolveReq *req = (struct BtResolveReq *)args->request;

    KernelLayout kl;
    if (!kernel_get_layout(&kl)) { req->rc = -1; return 0; }
    req->syms.kbase = kl.kbase;

    uint64_t bt_anchor = 0;
    if (!kernel_find_cdevsw(&kl, "bt", NULL, &bt_anchor)) { req->rc = -2; return 0; }
    req->syms.bt_anchor = bt_anchor;

    uint64_t bt_lo = 0, bt_hi = 0;
    kernel_make_rx_window(&kl, bt_anchor, 0x30000ULL, 0x30000ULL, &bt_lo, &bt_hi);
    if (bt_hi <= bt_lo + 0x1000ULL) { req->rc = -3; return 0; }

    uint64_t send_hit = kernel_find_bt_send_anchor(&kl, bt_anchor);
    req->syms.send_hit = send_hit;

    KernelMemHelpers mem;
    if (kernel_find_mem_helpers(&kl, &mem)) {
        req->syms.copyin_fn = mem.copyin_fn;
    }

    uint64_t lock_fn   = bt_find_lock_wrapper(&kl, bt_lo, bt_hi, "bt_sdio_lock");
    uint64_t unlock_fn = bt_find_lock_wrapper(&kl, bt_lo, bt_hi, "bt_sdio_unlock");

    if (send_hit && (!lock_fn || !unlock_fn)) {
        uint64_t send_fn = kernel_find_prologue_back(send_hit, 0x280ULL, bt_lo, bt_hi);
        if (send_fn && !lock_fn) {
            uint64_t lim = (send_fn + 0x60ULL < send_hit) ? (send_fn + 0x60ULL) : send_hit;
            for (uint64_t a = send_fn + 8ULL; a + 5ULL <= lim; ++a) {
                if (*(const volatile uint8_t *)a != 0xE8) continue;
                int32_t rel = *(const volatile int32_t *)(a + 1);
                uint64_t tgt = (a + 5ULL) + (uint64_t)(int64_t)rel;
                if (kernel_is_fn_prologue(tgt, bt_lo, bt_hi)) { lock_fn = tgt; break; }
            }
        }
        if (!unlock_fn && send_hit > bt_lo + 0x40ULL) {
            for (uint64_t a = send_hit - 0x40ULL; a + 5ULL <= send_hit; ++a) {
                if (*(const volatile uint8_t *)a != 0xE8) continue;
                int32_t rel = *(const volatile int32_t *)(a + 1);
                uint64_t tgt = (a + 5ULL) + (uint64_t)(int64_t)rel;
                if (kernel_is_fn_prologue(tgt, bt_lo, bt_hi) && tgt != lock_fn) { unlock_fn = tgt; break; }
            }
        }
    }

    // Resolve bt_l2cap_send, its exact format string (leaq fmt(%rip), %rdx), and &g_bt_ctx
    uint64_t l2cap_fn  = 0;
    uint64_t l2cap_fmt = 0;
    uint64_t ctx_ptr   = 0;
    uint32_t ctx_src   = 0;

    if (send_hit) {
        uint64_t err0a = 0;
        uint64_t slim = (send_hit + 0x80ULL < bt_hi) ? (send_hit + 0x80ULL) : bt_hi;
        for (uint64_t a = send_hit + 8ULL; a + 4ULL <= slim; ++a) {
            const volatile uint8_t *p = (const volatile uint8_t *)a;
            if (p[0] == 0x0A && p[1] == 0x37 && p[2] == 0x2F && p[3] == 0x80) {
                err0a = a + 4ULL;
                break;
            }
        }
        if (err0a) {
            uint64_t clim = (err0a + 0x60ULL < bt_hi) ? (err0a + 0x60ULL) : bt_hi;
            for (uint64_t a = err0a; a + 5ULL <= clim; ++a) {
                if (*(const volatile uint8_t *)a != 0xE8) continue;
                int32_t rel = *(const volatile int32_t *)(a + 1);
                uint64_t tgt = (a + 5ULL) + (uint64_t)(int64_t)rel;
                if (kernel_is_fn_prologue(tgt, bt_lo, bt_hi)) {
                    l2cap_fn = tgt;
                    // Grab `leaq fmt(%rip), %rdx` (48 8D 15 disp32) right before `call bt_l2cap_send`
                    for (uint64_t b = err0a; b + 7ULL <= a; ++b) {
                        const volatile uint8_t *q = (const volatile uint8_t *)b;
                        if (q[0] == 0x48 && q[1] == 0x8D && q[2] == 0x15) {
                            int32_t disp = *(const volatile int32_t *)(b + 3);
                            uint64_t cand = (b + 7ULL) + (uint64_t)(int64_t)disp;
                            if (kernel_in_range(cand, kl.ro_lo, kl.ro_hi - 4ULL)) {
                                l2cap_fmt = cand;
                                for (int k = 0; k < 15; ++k) {
                                    uint8_t ch = *(const volatile uint8_t *)(cand + (uint64_t)k);
                                    req->syms.l2cap_fmt_preview[k] = (char)ch;
                                    if (ch == 0) break;
                                }
                            }
                        }
                    }
                    break;
                }
            }
        }
        if (l2cap_fn) {
            ctx_ptr = bt_find_ctx_in_l2cap_fn(&kl, l2cap_fn, bt_hi);
            if (ctx_ptr) ctx_src = 1;
        }
    }

    if (!ctx_ptr) {
        for (uint64_t a = bt_lo + 0x60ULL; a + 0x44ULL <= bt_hi; ++a) {
            if (*(const volatile uint32_t *)a != 0x000042F2U) continue;
            bool has_stride = false;
            for (uint64_t k = 4ULL; k <= 0x40ULL; ++k) {
                if (*(const volatile uint32_t *)(a + k) == 0x00001588U) { has_stride = true; break; }
            }
            if (!has_stride) continue;
            uint64_t cand = bt_extract_ctx_before_loop(&kl, a);
            if (cand) {
                ctx_ptr = cand;
                ctx_src = 2;
                if (!l2cap_fn) l2cap_fn = kernel_find_prologue_back(a, 0xC0ULL, bt_lo, bt_hi);
                break;
            }
        }
    }

    uint64_t cmd_fn = 0, fmt22 = 0;
    find_bt_cmd_fn(&kl, bt_lo, bt_hi, &cmd_fn, &fmt22);

    req->syms.l2cap_fn     = l2cap_fn;
    req->syms.l2cap_fmt    = l2cap_fmt;
    req->syms.g_bt_ctx_ptr = ctx_ptr;
    req->syms.lock_fn      = lock_fn;
    req->syms.unlock_fn    = unlock_fn;
    req->syms.cmd_fn       = cmd_fn;
    req->syms.fmt22_str    = fmt22;
    req->syms.ctx_src      = ctx_src;
    req->syms.resolved     = (ctx_ptr != 0);
    req->rc                = (ctx_ptr != 0) ? 0 : -4;
    return 0;
}

void bt_kernel_resolve_syms_once(void) {
    if (s_bt_syms.resolved) return;
    struct BtResolveReq req;
    memset(&req, 0, sizeof(req));
    long rc = daemon_sys_kexec(bt_resolve_syms_cb, &req);
    uint64_t b = req.syms.kbase;
    if (rc == 0 && req.rc == 0 && req.syms.resolved) {
        s_bt_syms = req.syms;
        daemon_log(LOG_LEVEL_INFO,
                   "bt_kernel: syms ok (src=%u l2cap=+0x%llX fmt=+0x%llX(\"%s\") ctx=+0x%llX lock=+0x%llX unlock=+0x%llX cmd=+0x%llX)",
                   s_bt_syms.ctx_src,
                   (unsigned long long)(s_bt_syms.l2cap_fn     ? s_bt_syms.l2cap_fn     - b : 0),
                   (unsigned long long)(s_bt_syms.l2cap_fmt    ? s_bt_syms.l2cap_fmt    - b : 0),
                   s_bt_syms.l2cap_fmt_preview,
                   (unsigned long long)(s_bt_syms.g_bt_ctx_ptr ? s_bt_syms.g_bt_ctx_ptr - b : 0),
                   (unsigned long long)(s_bt_syms.lock_fn      ? s_bt_syms.lock_fn      - b : 0),
                   (unsigned long long)(s_bt_syms.unlock_fn    ? s_bt_syms.unlock_fn    - b : 0),
                   (unsigned long long)(s_bt_syms.cmd_fn       ? s_bt_syms.cmd_fn       - b : 0));
    } else {
        daemon_log(LOG_LEVEL_WARN, "bt_kernel: sym resolve failed (ret=%ld rc=%d)", rc, req.rc);
    }
}

bool bt_kernel_has_l2cap_send(void) {
    return s_bt_syms.resolved && s_bt_syms.l2cap_fn && s_bt_syms.l2cap_fmt &&
           s_bt_syms.lock_fn && s_bt_syms.unlock_fn && s_bt_syms.copyin_fn;
}

// -------------------------------------------------------------
// Shared Link Lookup, Capacity, Audio Link Tuning & Direct L2CAP Send
// -------------------------------------------------------------

RING0_FN static uint8_t *bt_find_link_entry(uint64_t g_bt_ctx_ptr, uint64_t mac, uint8_t **out_ctx) {
    if (!g_bt_ctx_ptr || !kernel_is_ptr(g_bt_ctx_ptr)) return NULL;
    uint8_t *ctx = *(void *const volatile *)g_bt_ctx_ptr;
    if (!ctx || !kernel_is_ptr((uint64_t)ctx)) return NULL;

    for (uint32_t offset = 0x42A8U; offset < 0x185A0U; offset += 0x1588U) {
        uint8_t *link = ctx + offset;
        if (*(const volatile uint64_t *)(link + 0x30) != mac) continue;
        uint8_t *device = *(void *const volatile *)(link + 0x638);
        if (!device || !kernel_is_ptr((uint64_t)device) ||
            *(const volatile uint16_t *)(device + 0x28) != 0x054CU ||
            (*(const volatile uint16_t *)(device + 0x2A) != 0x0CE6U &&
             *(const volatile uint16_t *)(device + 0x2A) != 0x0DF2U)) {
            break;
        }
        if (out_ctx) *out_ctx = ctx;
        return link;
    }
    return NULL;
}

RING0_FN static uint8_t *bt_find_intr_chan(uint8_t *link) {
    for (uint32_t ch = 0x650U; ch < 0xAD0U; ch += 0x90U) {
        uint8_t *c = link + ch;
        if (*(const volatile uint16_t *)(c + 0x3C) == 0x0013U) {
            return c;
        }
    }
    return NULL;
}

struct CapacityReq {
    BtKernelSyms syms;
    uint64_t     address;
    uint32_t     restore;
    uint32_t     original;
};

RING0_FN static int controller_capacity_cb(void *thread, KernelExecArgs *args) {
    (void)thread;
    if (!args || !args->request) return 22;
    struct CapacityReq *r = (struct CapacityReq *)args->request;
    if (!r->address || (r->address >> 48) || r->restore > 1 || !r->syms.g_bt_ctx_ptr) return 22;

    int (*lock)(void)  = (r->syms.lock_fn && r->syms.unlock_fn) ? (int (*)(void))r->syms.lock_fn : NULL;
    int (*unlock)(int) = (r->syms.lock_fn && r->syms.unlock_fn) ? (int (*)(int))r->syms.unlock_fn : NULL;

    uint64_t flags = 0;
    if (lock) {
        int lrc = lock();
        if (lrc) return lrc;
    } else {
        __asm__ volatile("pushfq; popq %0; cli" : "=r"(flags) :: "memory");
    }

    int rc = 2;
    uint8_t *link = bt_find_link_entry(r->syms.g_bt_ctx_ptr, r->address, NULL);
    if (link) {
        volatile uint32_t *capacity = (volatile uint32_t *)(link + 0x1574);
        uint32_t cur = *capacity;
        if (cur != 22 && cur != 49 && cur != 78 && cur != 398 && cur != 547) {
            rc = 22;
        } else if (r->restore) {
            if (r->original != 22 && r->original != 49 && r->original != 78) {
                rc = 22;
            } else {
                *capacity = r->original;
                rc = 0;
            }
        } else {
            r->original = cur;
            *capacity   = 547;
            rc = 0;
        }
    }

    if (unlock) unlock(0);
    else __asm__ volatile("pushq %0; popfq" :: "r"(flags) : "memory", "cc");
    return rc;
}

int bt_kernel_set_capacity(uint64_t mac, bool restore, uint32_t *io_original) {
    if (!mac) return -1;
    if (!s_bt_syms.resolved) bt_kernel_resolve_syms_once();
    if (!s_bt_syms.resolved) return -2;

    struct CapacityReq req;
    memset(&req, 0, sizeof(req));
    req.syms     = s_bt_syms;
    req.address  = mac;
    req.restore  = restore ? 1U : 0U;
    req.original = (restore && io_original) ? *io_original : 0U;

    long rc = daemon_sys_kexec(controller_capacity_cb, &req);
    if (rc == 0 && !restore && io_original) {
        if ((req.original != 78 && req.original != 398 && req.original != 547) || *io_original == 0) {
            *io_original = (req.original == 398 || req.original == 547) ? 22U : req.original;
        }
    }
    return (int)rc;
}

struct BtTuneReq {
    BtKernelSyms syms;
    uint64_t     address;
    uint32_t     enable_audio;
    uint32_t     out_policy_before;
    uint32_t     out_policy_after;
    uint16_t     out_handle;
    uint32_t     out_mtu;
    int          out_pkt_rc;
    int          out_lps_rc;
    int          out_sniff_rc;
    int          out_stage;
};

RING0_FN static int bt_tune_link_cb(void *thread, KernelExecArgs *args) {
    (void)thread;
    if (!args || !args->request) return 22;
    struct BtTuneReq *r = (struct BtTuneReq *)args->request;
    if (!r->address || (r->address >> 48)) return 22;

    if (!r->syms.g_bt_ctx_ptr || !r->syms.lock_fn || !r->syms.unlock_fn ||
        !r->syms.cmd_fn || !r->syms.fmt22_str) {
        r->out_stage = -10;
        return 0;
    }

    int (*lock)(void)   = (int (*)(void))r->syms.lock_fn;
    int (*unlock)(int)  = (int (*)(int))r->syms.unlock_fn;
    int (*cmd)(void *, unsigned, const char *, ...) = (int (*)(void *, unsigned, const char *, ...))r->syms.cmd_fn;

    int lrc = lock();
    if (lrc) { r->out_stage = -20; return lrc; }

    uint8_t *context = NULL;
    uint8_t *link    = bt_find_link_entry(r->syms.g_bt_ctx_ptr, r->address, &context);
    if (link && context) {
        r->out_policy_before = *(const volatile uint32_t *)(link + 0x1564);
        r->out_policy_after  = r->out_policy_before;
        r->out_handle        = *(const volatile uint16_t *)(link + 0x48);
        uint8_t *chan        = bt_find_intr_chan(link);
        if (chan) r->out_mtu = *(const volatile uint32_t *)(chan + 0x0C);

        if (r->out_handle != 0) {
            const char *fmt22 = (const char *)r->syms.fmt22_str;
            const char *fmt2  = fmt22 + 1; // "2\0"
            if (r->enable_audio) {
                // Sony PS5 exact audio link tuning: 0x3C18 (3-slot 2-DH3/3-DH3 <= 552B) + exit Sniff
                r->out_pkt_rc = cmd(context, 0x040FU, fmt22, (unsigned)r->out_handle, 0x3C18U);
                if (r->out_pkt_rc >= 0) {
                    *(volatile uint32_t *)(link + 0x1564) = 0x3C18U;
                    r->out_policy_after = 0x3C18U;
                }
                r->out_lps_rc   = cmd(context, 0x080DU, fmt22, (unsigned)r->out_handle, 0x0000U);
                r->out_sniff_rc = cmd(context, 0x0804U, fmt2,  (unsigned)r->out_handle);
            } else {
                // Restore standard PS4 packet types (0x3318) + Sniff power-save
                r->out_pkt_rc = cmd(context, 0x040FU, fmt22, (unsigned)r->out_handle, 0x3318U);
                if (r->out_pkt_rc >= 0) {
                    *(volatile uint32_t *)(link + 0x1564) = 0x3318U;
                    r->out_policy_after = 0x3318U;
                }
                r->out_lps_rc   = cmd(context, 0x080DU, fmt22, (unsigned)r->out_handle, 0x0005U);
                r->out_sniff_rc = 0;
            }
            r->out_stage = 1;
        } else {
            r->out_stage = -30;
        }
    }

    unlock(0);
    return 0;
}

void bt_kernel_set_audio_link_mode(uint64_t mac, bool audio_active) {
    if (!mac) return;
    if (!s_bt_syms.resolved) bt_kernel_resolve_syms_once();

    struct BtTuneReq treq;
    memset(&treq, 0, sizeof(treq));
    treq.syms         = s_bt_syms;
    treq.address      = mac;
    treq.enable_audio = audio_active ? 1U : 0U;
    long trc = daemon_sys_kexec(bt_tune_link_cb, &treq);
    daemon_log(LOG_LEVEL_INFO,
               "bt_kernel: link mode (%s, rc=%ld stage=%d): policy=0x%X->0x%X hdl=0x%X mtu=%u pkt=%d lps=%d sniff=%d",
               audio_active ? "AUDIO" : "POWER_SAVE",
               trc, treq.out_stage,
               treq.out_policy_before, treq.out_policy_after,
               (unsigned)treq.out_handle, treq.out_mtu,
               treq.out_pkt_rc, treq.out_lps_rc, treq.out_sniff_rc);
}

// -------------------------------------------------------------
// Direct Kernel L2CAP Audio/HID Send (flags = 0x10000000)
// Matches PS4 native DS4 BT audio (0x5C0CDA) & PS5 DualSense audio (0x6CF6E0 -> 0x8CC0D0).
// Bypasses userspace 0x80206232's single-slot link+0x1B bit0 busy gate (up to 30 in-flight).
// -------------------------------------------------------------

struct BtL2capSendReq {
    BtKernelSyms   syms;
    uint64_t       address;
    const uint8_t *u_buf;
    uint64_t       len;
    int            out_rc;
};

typedef int (*bt_l2cap_send_fn_t)(void *link, uint32_t cid, const char *fmt, ...);

RING0_FN static int bt_l2cap_send_cb(void *thread, KernelExecArgs *args) {
    (void)thread;
    if (!args || !args->request) return 22;
    struct BtL2capSendReq *r = (struct BtL2capSendReq *)args->request;
    if (!r->address || (r->address >> 48) || !r->u_buf || r->len == 0 || r->len > 560ULL) {
        r->out_rc = -1;
        return 0;
    }
    if (!r->syms.g_bt_ctx_ptr || !r->syms.l2cap_fn || !r->syms.l2cap_fmt ||
        !r->syms.lock_fn || !r->syms.unlock_fn || !r->syms.copyin_fn) {
        r->out_rc = -2;
        return 0;
    }

    uint8_t kbuf[560];
    kernel_copyin_fn_t cpy = (kernel_copyin_fn_t)r->syms.copyin_fn;
    if (cpy(r->u_buf, kbuf, r->len) != 0) {
        r->out_rc = (int)0x802F370AU;
        return 0;
    }

    int (*lock)(void)  = (int (*)(void))r->syms.lock_fn;
    int (*unlock)(int) = (int (*)(int))r->syms.unlock_fn;
    int lrc = lock();
    if (lrc != 0) {
        r->out_rc = lrc;
        return 0;
    }

    int rc = (int)0x802F3708U;
    uint8_t *link = bt_find_link_entry(r->syms.g_bt_ctx_ptr, r->address, NULL);
    if (link) {
        uint8_t *chan = bt_find_intr_chan(link);
        if (chan && (*(const volatile uint8_t *)(chan + 0x09) & 0x10U)) {
            uint32_t cid = *(const volatile uint16_t *)(chan + 0x40);
            bt_l2cap_send_fn_t send_fn = (bt_l2cap_send_fn_t)r->syms.l2cap_fn;
            const char *fmt = (const char *)r->syms.l2cap_fmt;
            rc = send_fn(link, cid, fmt, 0x10000000U, 1U, 0xA2U, (const void *)kbuf, r->len);
        } else {
            rc = (int)0x802F370BU;
        }
    }

    unlock(0);
    r->out_rc = rc;
    return 0;
}

long bt_kernel_l2cap_send(uint64_t mac, const uint8_t *buf, size_t len) {
    if (!bt_kernel_has_l2cap_send() || !mac || !buf || len == 0 || len > 560) {
        return -1;
    }
    struct BtL2capSendReq req;
    memset(&req, 0, sizeof(req));
    req.syms    = s_bt_syms;
    req.address = mac;
    req.u_buf   = buf;
    req.len     = (uint64_t)len;
    long krc = daemon_sys_kexec(bt_l2cap_send_cb, &req);
    if (krc != 0) return krc;
    return (long)req.out_rc;
}
