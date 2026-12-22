/*
 * DualSensePS4 - PS4 Headphone PCM Capture & Opus CELT Encoder
 *
 * Pure audio source used by bt_driver's unified Bluetooth TX loop:
 * - Intercepts orbis_audiod's /dev/bt ioctl 0x80206216 PCM stream ONLY for our
 *   active virtual DualShock 4 handle (48 kHz stereo int16, 768 B every 4 ms).
 * - Buffers into a 6144-frame FIFO with click-free fade ramps on underrun/trim
 *   and gentle crystal-lock pacing (+-50 us).
 * - Resamples 512 -> 480 frames via phase-continuous 4-tap Catmull-Rom cubic
 *   interpolation and encodes 2x200-byte Opus CELT CBR 160 kbps frames.
 */

#include "bt_audio.h"
#include "daemon_syscalls.h"
#include "log.h"
#include <string.h>

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-const-variable"
#pragma GCC diagnostic ignored "-Wunused-function"
#include "celt.h"
#pragma GCC diagnostic pop

#define SYS_KEXEC 11

#define BT_IOCTL_AUDIO_OUT   0x80206216UL
#define BT_AUDIO_CHUNK_BYTES 768U      // 192 stereo int16 frames @ 48 kHz = 4.0 ms
#define BT_AUDIO_CHUNK_FRMS  192U
#define BT_AUDIO_RING_SLOTS  32U       // 32 * 4 ms = 128 ms capacity
#define BT_AUDIO_RING_MASK   (BT_AUDIO_RING_SLOTS - 1U)
#define BT_AUDIO_ALLOC_SIZE  0x8000ULL // 32 KB (2 PS4 16 KB pages)
#define BT_AUDIO_MAGIC_PTR   0x1122334455667788ULL

#define DS_AUDIO_PAIR_FRAMES 1024U     // 2 * 512 input frames = 21.333 ms @ 48 kHz
#define DS_AUDIO_PREFILL_FRM 1536U     // 32.0 ms startup fill (~10.7 ms cushion after first pop)
#define DS_AUDIO_MAX_FIFO    (BT_AUDIO_RING_SLOTS * BT_AUDIO_CHUNK_FRMS) // 6144 frames (128 ms)
#define DS_AUDIO_TRIM_HIGH   3840U     // 80 ms emergency trim threshold
#define DS_AUDIO_TRIM_TARGET 640U      // 13.3 ms target after emergency trim
#define DS_AUDIO_FADE_FRAMES 64U       // 1.33 ms ramp to avoid waveform cliffs

#define RING0_FN __attribute__((target("general-regs-only")))

typedef int (*bt_d_ioctl_fn_t)(void *dev, uint64_t cmd, void *data, int fflag, void *td);
typedef int (*bt_raw_copyin_fn_t)(const void *uaddr, void *kaddr, size_t len);
typedef uint64_t (*kmem_alloc_fn_t)(void *map, uint64_t size);
typedef void (*kmem_free_fn_t)(void *map, uint64_t addr, uint64_t size);

typedef struct {
    uint64_t orig_d_ioctl;        // +0x00 Sony original /dev/bt d_ioctl
    uint64_t copyin_fn;           // +0x08 FreeBSD raw copyin(uaddr, kaddr, len)
    volatile uint64_t target_id;  // +0x10 48-bit virtual DS4 handle (0 = inactive)
    volatile uint32_t write_idx;  // +0x18 monotonic chunks written by orbis_audiod
    volatile uint32_t read_idx;   // +0x1C monotonic chunks drained by daemon
    volatile uint32_t active_cnt; // +0x20 in-flight matching calls (safe unload)
    uint8_t  pad[0x100 - 0x24];
    uint8_t  code[0xF00];         // +0x100 relocated d_ioctl wrapper
    uint8_t  ring[BT_AUDIO_RING_SLOTS][BT_AUDIO_CHUNK_BYTES]; // +0x1000..0x7000
} BtAudioShared;

// -------------------------------------------------------------
// Relocatable /dev/bt d_ioctl wrapper (copied into kmem_alloc page)
// Zero globals, zero RIP-relative loads, tail-calls orig_d_ioctl on fast path.
// -------------------------------------------------------------

RING0_FN __attribute__((noinline, used))
static int bt_ioctl_wrapper_template(void *dev, uint64_t cmd, void *data, int fflag, void *td) {
    uint64_t sh_addr;
    __asm__ volatile("movabsq $0x1122334455667788, %0" : "=r"(sh_addr));
    BtAudioShared *sh = (BtAudioShared *)sh_addr;

    if (cmd == BT_IOCTL_AUDIO_OUT && data != NULL) {
        uint64_t tid = sh->target_id;
        if (tid != 0 && ((*(const volatile uint64_t *)data) & 0xFFFFFFFFFFFFULL) == tid) {
            __sync_add_and_fetch(&sh->active_cnt, 1);
            uint64_t u_samples = *(const volatile uint64_t *)((const uint8_t *)data + 0x08);
            uint64_t len       = *(const volatile uint64_t *)((const uint8_t *)data + 0x10);
            uint32_t mode      = *(const volatile uint32_t *)((const uint8_t *)data + 0x18);
            if (u_samples != 0 && len == BT_AUDIO_CHUNK_BYTES && mode != 0) {
                uint32_t slot = sh->write_idx & BT_AUDIO_RING_MASK;
                bt_raw_copyin_fn_t cpy = (bt_raw_copyin_fn_t)sh->copyin_fn;
                if (cpy((const void *)u_samples, &sh->ring[slot][0], BT_AUDIO_CHUNK_BYTES) == 0) {
                    __asm__ volatile("" ::: "memory");
                    sh->write_idx = sh->write_idx + 1;
                }
            }
            __sync_sub_and_fetch(&sh->active_cnt, 1);
            return 0;
        }
    }

    bt_d_ioctl_fn_t orig = (bt_d_ioctl_fn_t)sh->orig_d_ioctl;
    __attribute__((musttail)) return orig(dev, cmd, data, fflag, td);
}

RING0_FN __attribute__((noinline, used))
static void bt_ioctl_wrapper_end(void) {
    __asm__ volatile("nop");
}

// -------------------------------------------------------------
// Kernel State & Install / Uninstall / Direct-to-FIFO Drain
// -------------------------------------------------------------

typedef struct {
    bool     installed;
    uint64_t kbase;
    uint64_t bt_cdevsw;
    uint64_t orig_d_ioctl;
    uint64_t copyin_fn;
    uint64_t kernel_map_ptr;
    uint64_t kmem_alloc_fn;
    uint64_t kmem_free_fn;
    uint64_t shared_kaddr;
    uint32_t wrapper_size;
} BtAudioKernelState;

static BtAudioKernelState s_kern;

struct AudioInstallReq {
    BtAudioKernelState st;
    const uint8_t     *wrapper_src;
    uint32_t           wrapper_len;
    int                rc;
};

struct AudioInstallArgs {
    void                   *function;
    struct AudioInstallReq *request;
};

static inline int in_range(uint64_t addr, uint64_t lo, uint64_t hi) {
    return addr >= lo && addr < hi;
}

RING0_FN static int kernel_audio_install(void *thread, struct AudioInstallArgs *args) {
    (void)thread;
    if (!args || !args->request) return 22;
    struct AudioInstallReq *req = args->request;

    uint32_t lo, hi;
    __asm__ volatile("rdmsr" : "=a"(lo), "=d"(hi) : "c"(0xC0000082));
    uint64_t base = (((uint64_t)hi << 32) | lo) - 0x1C0;
    if ((base >> 48) != 0xFFFF || (base & 0x3FFF)) { req->rc = -1; return 0; }

    uint64_t phoff = *(const volatile uint64_t *)(base + 0x20);
    uint16_t phent = *(const volatile uint16_t *)(base + 0x36);
    uint16_t phnum = *(const volatile uint16_t *)(base + 0x38);
    if (phoff != 0x40 || phent != 0x38 || phnum == 0 || phnum > 32) { req->rc = -2; return 0; }

    uint64_t rx_lo = 0, rx_hi = 0, ro_lo = 0, ro_hi = 0, rw_lo = 0, rw_hi = 0;
    for (uint16_t i = 0; i < phnum; ++i) {
        uint64_t ph = base + phoff + (uint64_t)i * phent;
        uint32_t ptype  = *(const volatile uint32_t *)(ph);
        uint32_t pflags = *(const volatile uint32_t *)(ph + 4);
        uint64_t pva    = *(const volatile uint64_t *)(ph + 16);
        uint64_t pfsz   = *(const volatile uint64_t *)(ph + 32);
        if (ptype != 1U || pva < base || pfsz > 0x10000000ULL) continue;
        if ((pflags & 1U) && !rx_lo) { rx_lo = pva; rx_hi = pva + pfsz; }
        if (!(pflags & 2U)) {
            if (!ro_lo || pva < ro_lo) ro_lo = pva;
            if (pva + pfsz > ro_hi) ro_hi = pva + pfsz;
        }
        if ((pflags & 2U) && !rw_lo) { rw_lo = pva; rw_hi = pva + pfsz; }
    }
    if (!rx_lo || !rw_lo) { req->rc = -3; return 0; }

    // 1. Locate /dev/bt struct cdevsw (`d_version == 0x17122009`, `d_name == "bt"`)
    uint64_t bt_cdevsw = 0, orig_d_ioctl = 0;
    for (uint64_t a = rw_lo; a + 0x48 <= rw_hi; a += 8) {
        if (*(const volatile uint32_t *)a != 0x17122009U) continue;
        uint64_t name_ptr  = *(const volatile uint64_t *)(a + 0x08);
        uint64_t ioctl_ptr = *(const volatile uint64_t *)(a + 0x38);
        if (in_range(name_ptr, ro_lo, ro_hi - 4) && in_range(ioctl_ptr, rx_lo, rx_hi - 16)) {
            const volatile char *nm = (const volatile char *)name_ptr;
            if (nm[0] == 'b' && nm[1] == 't' && nm[2] == '\0') {
                bt_cdevsw    = a;
                orig_d_ioctl = ioctl_ptr;
                break;
            }
        }
    }
    if (!bt_cdevsw || !orig_d_ioctl) { req->rc = -4; return 0; }

    // 2. Locate raw FreeBSD copyin via SceBtDriver's bt_copyin (called after 0x802F3709 check)
    uint64_t copyin_fn = 0;
    uint64_t bt_lo = base + 0x580000ULL;
    uint64_t bt_hi = base + 0x5E0000ULL;
    if (bt_hi > rx_hi) bt_hi = rx_hi;
    for (uint64_t a = bt_lo; a + 64 <= bt_hi; ++a) {
        const volatile uint8_t *p = (const volatile uint8_t *)a;
        if (p[0] == 0x48 && p[1] == 0x63 && p[2] == 0x89 &&
            p[3] == 0x74 && p[4] == 0x15 && p[5] == 0x00 && p[6] == 0x00 &&
            p[7] == 0x41 && p[8] == 0xBF &&
            p[9] == 0x09 && p[10] == 0x37 && p[11] == 0x2F && p[12] == 0x80) {
            for (uint32_t k = 16; k < 64; ++k) {
                if (p[k] != 0xE8) continue;
                int32_t rel = *(const volatile int32_t *)(a + k + 1);
                uint64_t bt_ci = (a + k + 5) + (int64_t)rel;
                if (in_range(bt_ci, rx_lo, rx_hi - 96)) {
                    for (uint32_t j = 32; j < 88; ++j) {
                        const volatile uint8_t *q = (const volatile uint8_t *)(bt_ci + j);
                        if (q[0] == 0x48 && q[1] == 0x89 && q[2] == 0xDF &&
                            q[3] == 0x4C && q[4] == 0x89 && q[5] == 0xF6 &&
                            q[6] == 0x4C && q[7] == 0x89 && q[8] == 0xFA &&
                            q[9] == 0xE8) {
                            int32_t crel = *(const volatile int32_t *)(bt_ci + j + 10);
                            uint64_t cand = (bt_ci + j + 14) + (int64_t)crel;
                            if (in_range(cand, rx_lo, rx_hi - 16)) copyin_fn = cand;
                            break;
                        }
                    }
                }
                break;
            }
            break;
        }
    }
    if (!copyin_fn) { req->rc = -5; return 0; }

    // 3. Locate kernel_map, kmem_alloc, kmem_free via "kmem_alloc_contig error" anchor
    uint64_t s_kaf = 0;
    {
        const volatile uint8_t *p = (const volatile uint8_t *)ro_lo;
        uint64_t len = ro_hi - ro_lo;
        for (uint64_t i = 0; i + 23 <= len; ++i) {
            if (p[i]=='k' && p[i+1]=='m' && p[i+2]=='e' && p[i+3]=='m' &&
                p[i+4]=='_' && p[i+5]=='a' && p[i+6]=='l' && p[i+7]=='l' &&
                p[i+8]=='o' && p[i+9]=='c' && p[i+10]=='_' && p[i+11]=='c' &&
                p[i+12]=='o' && p[i+13]=='n' && p[i+14]=='t' && p[i+15]=='i' &&
                p[i+16]=='g' && p[i+17]==' ' && p[i+18]=='e' && p[i+19]=='r') {
                s_kaf = ro_lo + i;
                break;
            }
        }
    }
    if (!s_kaf) { req->rc = -6; return 0; }

    uint64_t t_end = rx_lo + 0x760000ULL;
    if (t_end > rx_hi) t_end = rx_hi;
    uint64_t kernel_map_ptr = 0;
    for (uint64_t a = rx_lo; a + 7 <= t_end; ++a) {
        const volatile uint8_t *p = (const volatile uint8_t *)a;
        if ((p[0] == 0x48 || p[0] == 0x4C) && p[1] == 0x8D && (p[2] & 0xC7) == 0x05) {
            int32_t disp = *(const volatile int32_t *)(a + 3);
            uint64_t tgt = (a + 7) + (int64_t)disp;
            if (tgt >= s_kaf - 64 && tgt <= s_kaf) {
                for (uint64_t c = a - 280; c + 7 <= a - 96; ++c) {
                    const volatile uint8_t *q = (const volatile uint8_t *)c;
                    if (q[0] == 0x4C && q[1] == 0x8D && q[2] == 0x35) {
                        int32_t kdisp = *(const volatile int32_t *)(c + 3);
                        uint64_t ktgt = (c + 7) + (int64_t)kdisp;
                        if (ktgt >= rw_lo && ktgt < base + 0x3000000ULL) kernel_map_ptr = ktgt;
                    }
                }
                break;
            }
        }
    }
    if (!kernel_map_ptr) { req->rc = -7; return 0; }

    uint64_t kmem_alloc_fn = 0, kmem_free_fn = 0;
    for (uint64_t c = rx_lo; c + 24 <= t_end; ++c) {
        const volatile uint8_t *q = (const volatile uint8_t *)c;
        if ((q[0] != 0x48 && q[0] != 0x4C) || (q[1] != 0x8D && q[1] != 0x8B) || (q[2] & 0xC7) != 0x05) continue;
        int32_t disp = *(const volatile int32_t *)(c + 3);
        if ((c + 7) + (int64_t)disp != kernel_map_ptr) continue;
        for (int k = 7; k <= 24; ++k) {
            if (q[k] != 0xE8) continue;
            int32_t rel = *(const volatile int32_t *)(c + k + 1);
            uint64_t ct = (c + k + 5) + (int64_t)rel;
            if (!in_range(ct, rx_lo, t_end - 48) || *(const volatile uint8_t *)ct != 0x55) break;
            const volatile uint8_t *f = (const volatile uint8_t *)ct;
            if (!kmem_alloc_fn) {
                for (int b = 12; b <= 32; ++b) {
                    if (f[b]==0x48 && f[b+1]==0x81 && f[b+2]==0xFE &&
                        f[b+3]==0xFF && f[b+4]==0x7F && f[b+5]==0xFF && f[b+6]==0xFF) {
                        if (f[4] == 0x41 && f[5] == 0x57 && f[6] == 0x41 && f[7] == 0x56) {
                            kmem_alloc_fn = ct;
                        }
                        break;
                    }
                }
            }
            if (!kmem_free_fn &&
                f[0]==0x55 && f[1]==0x48 && f[2]==0x89 && f[3]==0xE5 &&
                f[4]==0x48 && f[5]==0x8D && f[6]==0x94 && f[7]==0x16 &&
                f[8]==0xFF && f[9]==0x3F && f[10]==0x00 && f[11]==0x00) {
                kmem_free_fn = ct;
            }
            break;
        }
        if (kmem_alloc_fn && kmem_free_fn) break;
    }
    if (!kmem_alloc_fn || !kmem_free_fn) { req->rc = -8; return 0; }

    void *kmap = *(void *const volatile *)kernel_map_ptr;
    if (!kmap || ((uint64_t)kmap >> 48) != 0xFFFF) { req->rc = -9; return 0; }
    if (req->wrapper_len == 0 || req->wrapper_len > sizeof(((BtAudioShared *)0)->code)) { req->rc = -10; return 0; }

    // 4. Allocate 32 KB RWX kernel page via FreeBSD kmem_alloc(kernel_map, 0x8000)
    kmem_alloc_fn_t kalloc = (kmem_alloc_fn_t)kmem_alloc_fn;
    uint64_t kaddr = kalloc(kmap, BT_AUDIO_ALLOC_SIZE);
    if (!kaddr || (kaddr >> 48) != 0xFFFF) { req->rc = -11; return 0; }

    volatile uint8_t *kp = (volatile uint8_t *)kaddr;
    for (uint64_t i = 0; i < BT_AUDIO_ALLOC_SIZE; ++i) kp[i] = 0;

    BtAudioShared *sh = (BtAudioShared *)kaddr;
    sh->orig_d_ioctl = orig_d_ioctl;
    sh->copyin_fn    = copyin_fn;

    int patched_magic = 0;
    volatile uint8_t *code_dst = sh->code;
    for (uint32_t i = 0; i < req->wrapper_len; ++i) code_dst[i] = req->wrapper_src[i];
    for (uint32_t i = 0; i + 8 <= req->wrapper_len; ++i) {
        uint64_t v = 0;
        for (int b = 0; b < 8; ++b) v |= ((uint64_t)code_dst[i + b]) << (b * 8);
        if (v == BT_AUDIO_MAGIC_PTR) {
            for (int b = 0; b < 8; ++b) code_dst[i + b] = (uint8_t)((kaddr >> (b * 8)) & 0xFF);
            patched_magic++;
        }
    }
    if (patched_magic != 1) {
        ((kmem_free_fn_t)kmem_free_fn)(kmap, kaddr, BT_AUDIO_ALLOC_SIZE);
        req->rc = -12;
        return 0;
    }

    // 5. Atomically swap /dev/bt cdevsw->d_ioctl (in writable .data)
    __asm__ volatile("mfence" ::: "memory");
    *(volatile uint64_t *)(bt_cdevsw + 0x38) = (uint64_t)&sh->code[0];
    __asm__ volatile("mfence" ::: "memory");

    req->st.installed      = true;
    req->st.kbase          = base;
    req->st.bt_cdevsw      = bt_cdevsw;
    req->st.orig_d_ioctl   = orig_d_ioctl;
    req->st.copyin_fn      = copyin_fn;
    req->st.kernel_map_ptr = kernel_map_ptr;
    req->st.kmem_alloc_fn  = kmem_alloc_fn;
    req->st.kmem_free_fn   = kmem_free_fn;
    req->st.shared_kaddr   = kaddr;
    req->st.wrapper_size   = req->wrapper_len;
    req->rc = 0;
    return 0;
}

struct AudioCtlReq {
    BtAudioKernelState st;
    uint32_t           op;         // 0=set_target, 1=drain_to_fifo, 2=unhook, 3=free
    uint64_t           target_id;
    uint8_t           *fifo_base;  // userspace 32 * 768B ring (aligned to chunk boundaries)
    uint32_t           fifo_chunk; // current chunk head index (mod 32)
    uint32_t           out_chunks;
    uint32_t           active_cnt;
    int                rc;
};

struct AudioCtlArgs {
    void               *function;
    struct AudioCtlReq *request;
};

RING0_FN static int kernel_audio_ctl(void *thread, struct AudioCtlArgs *args) {
    (void)thread;
    if (!args || !args->request) return 22;
    struct AudioCtlReq *req = args->request;
    if (!req->st.installed || !req->st.shared_kaddr) { req->rc = -1; return 0; }

    BtAudioShared *sh = (BtAudioShared *)req->st.shared_kaddr;

    if (req->op == 0) {
        sh->target_id = req->target_id;
        if (req->target_id != 0) sh->read_idx = sh->write_idx;
        req->rc = 0;
        return 0;
    }

    if (req->op == 1) {
        uint32_t w = sh->write_idx;
        uint32_t r = sh->read_idx;
        uint32_t avail = w - r;
        if (avail > BT_AUDIO_RING_SLOTS) {
            r = w - BT_AUDIO_RING_SLOTS;
            avail = BT_AUDIO_RING_SLOTS;
        }
        if (avail > 0 && req->fifo_base) {
            for (uint32_t i = 0; i < avail; ++i) {
                const volatile uint64_t *src = (const volatile uint64_t *)&sh->ring[(r + i) & BT_AUDIO_RING_MASK][0];
                uint32_t dslot = (req->fifo_chunk + i) & BT_AUDIO_RING_MASK;
                volatile uint64_t *dst = (volatile uint64_t *)(req->fifo_base + (uint64_t)dslot * BT_AUDIO_CHUNK_BYTES);
                for (uint32_t q = 0; q < BT_AUDIO_CHUNK_BYTES / 8; ++q) {
                    dst[q] = src[q];
                }
            }
            sh->read_idx = r + avail;
        }
        req->out_chunks = avail;
        req->rc = 0;
        return 0;
    }

    if (req->op == 2) {
        sh->target_id = 0;
        __asm__ volatile("mfence" ::: "memory");
        *(volatile uint64_t *)(req->st.bt_cdevsw + 0x38) = req->st.orig_d_ioctl;
        __asm__ volatile("mfence" ::: "memory");
        req->active_cnt = sh->active_cnt;
        req->rc = 0;
        return 0;
    }

    if (req->op == 3) {
        req->active_cnt = sh->active_cnt;
        if (sh->active_cnt != 0) { req->rc = -2; return 0; }
        void *kmap = *(void *const volatile *)req->st.kernel_map_ptr;
        ((kmem_free_fn_t)req->st.kmem_free_fn)(kmap, req->st.shared_kaddr, BT_AUDIO_ALLOC_SIZE);
        req->rc = 0;
        return 0;
    }

    req->rc = -3;
    return 0;
}

// -------------------------------------------------------------
// PCM FIFO, 4-Tap Cubic Resampler & Opus CELT Encoder
// -------------------------------------------------------------

static uint8_t      s_celt_mem[12288] __attribute__((aligned(16)));
static CELTEncoder *s_celt_enc = NULL;
static uint8_t      s_silent_opus[200];

static int16_t      s_pcm_fifo[DS_AUDIO_MAX_FIFO * 2] __attribute__((aligned(8)));
static uint32_t     s_fifo_head = 0; // monotonic frames pushed (multiple of 192)
static uint32_t     s_fifo_tail = 0; // monotonic frames popped

static int16_t      s_resamp_hist[2 * 2]; // last 2 stereo frames for continuous cubic phase
static uint32_t     s_frac_acc = 0;
static uint32_t     s_silent_streak = 0;
static bool         s_need_fade_in = false;
static bool         s_active = false;
static uint64_t     s_active_tid = 0;
static BtAudioStats s_stats;

// Precomputed Q14 (scale 16384) Catmull-Rom 4-tap cubic weights for rem/15 (rem = 0..14)
static const int16_t s_cubic_q14[15][4] = {
    {     0, 16384,     0,     0 },
    {  -476, 16210,   684,   -34 },
    {  -820, 15713,  1617,  -126 },
    { -1049, 14942,  2753,  -262 },
    { -1175, 13937,  4049,  -427 },
    { -1214, 12744,  5461,  -607 },
    { -1180, 11403,  6947,  -786 },
    { -1087,  9961,  8461,  -951 },
    {  -951,  8461,  9961, -1087 },
    {  -786,  6947, 11403, -1180 },
    {  -607,  5462, 12743, -1214 },
    {  -427,  4049, 13937, -1175 },
    {  -262,  2753, 14942, -1049 },
    {  -126,  1616, 15714,  -820 },
    {   -34,   685, 16209,  -476 }
};

static void stats_reset(void) {
    memset(&s_stats, 0, sizeof(s_stats));
    s_stats.fifo_min = 0xFFFFFFFFU;
}

static void celt_configure(void) {
    if (!s_celt_enc) return;
    celt_encoder_ctl(s_celt_enc, OPUS_RESET_STATE);
    celt_encoder_ctl(s_celt_enc, CELT_SET_SIGNALLING(0));
    celt_encoder_ctl(s_celt_enc, CELT_SET_START_BAND(0));
    celt_encoder_ctl(s_celt_enc, CELT_SET_END_BAND(21)); // Fullband (20 kHz)
    celt_encoder_ctl(s_celt_enc, CELT_SET_CHANNELS(2));
    celt_encoder_ctl(s_celt_enc, OPUS_SET_VBR(0));       // Strict CBR
    celt_encoder_ctl(s_celt_enc, OPUS_SET_BITRATE(160000));
    celt_encoder_ctl(s_celt_enc, OPUS_SET_COMPLEXITY(5));
    celt_encoder_ctl(s_celt_enc, OPUS_SET_LSB_DEPTH(16));
}

static inline int16_t clamp_i16_counted(int32_t v, uint32_t *clips) {
    if (v > 32767)  { (*clips)++; return 32767; }
    if (v < -32768) { (*clips)++; return -32768; }
    return (int16_t)v;
}

static bool is_pcm_silent_512(const int16_t *pcm) {
    const uint64_t *p = (const uint64_t *)pcm;
    for (int i = 0; i < (512 * 4) / 8; ++i) {
        if (p[i] != 0) return false;
    }
    return true;
}

// Phase-continuous 512 -> 480 stereo 4-tap Catmull-Rom cubic resampler (1-sample latency)
static void resample_512_to_480_cubic(const int16_t *in_512, int16_t *out_480) {
    static int16_t s_pad[(512 + 2) * 2];
    memcpy(s_pad, s_resamp_hist, sizeof(s_resamp_hist));
    memcpy(s_pad + 4, in_512, 512 * 2 * sizeof(int16_t));
    memcpy(s_resamp_hist, in_512 + 510 * 2, sizeof(s_resamp_hist));

    uint32_t peak = s_stats.in_peak;
    for (int i = 0; i < 512 * 2; ++i) {
        int32_t v = in_512[i];
        uint32_t av = (uint32_t)(v < 0 ? -v : v);
        if (av > peak) peak = av;
    }
    if (peak > 32767U) peak = 32767U;
    s_stats.in_peak = (uint16_t)peak;

    uint32_t clips = 0;
    int idx = 1;
    int rem = 0;
    for (int i = 0; i < 480; ++i) {
        const int16_t *w = s_cubic_q14[rem];
        const int16_t *p0 = s_pad + (idx - 1) * 2;
        const int16_t *p1 = s_pad + (idx + 0) * 2;
        const int16_t *p2 = s_pad + (idx + 1) * 2;
        const int16_t *p3 = s_pad + (idx + 2) * 2;

        int32_t l = (int32_t)p0[0] * w[0] + (int32_t)p1[0] * w[1] +
                    (int32_t)p2[0] * w[2] + (int32_t)p3[0] * w[3];
        int32_t r = (int32_t)p0[1] * w[0] + (int32_t)p1[1] * w[1] +
                    (int32_t)p2[1] * w[2] + (int32_t)p3[1] * w[3];

        out_480[i * 2 + 0] = clamp_i16_counted((l + 8192) >> 14, &clips);
        out_480[i * 2 + 1] = clamp_i16_counted((r + 8192) >> 14, &clips);

        idx += 1;
        rem += 1;
        if (rem >= 15) {
            rem -= 15;
            idx += 1;
        }
    }
    s_stats.clips += clips;
}

static void encode_opus_frame_200(const int16_t *pcm_512, uint8_t *out_200) {
    if (is_pcm_silent_512(pcm_512)) {
        // Encode 2 trailing silent frames normally so CELT's MDCT overlap fades cleanly to zero,
        // then reuse the pre-encoded silence frame without resetting encoder state mid-stream.
        if (s_silent_streak >= 2) {
            memset(s_resamp_hist, 0, sizeof(s_resamp_hist));
            memcpy(out_200, s_silent_opus, 200);
            return;
        }
        s_silent_streak++;
    } else {
        s_silent_streak = 0;
    }

    static int16_t s_pcm_480[480 * 2];
    resample_512_to_480_cubic(pcm_512, s_pcm_480);

    out_200[0] = 0xF4; // Fullband CELT-only (config 30), 10 ms, stereo, 1 frame
    int ret = celt_encode_with_ec(s_celt_enc, s_pcm_480, 480, out_200 + 1, 199, NULL);
    if (ret < 0) {
        memcpy(out_200, s_silent_opus, 200);
    } else if (ret < 199) {
        memset(out_200 + 1 + ret, 0, (size_t)(199 - ret));
    }
}

static inline uint32_t fifo_count(void) {
    return s_fifo_head - s_fifo_tail;
}

static void fifo_pop_frames(int16_t *out, uint32_t n) {
    uint32_t pos = s_fifo_tail % DS_AUDIO_MAX_FIFO;
    uint32_t first = DS_AUDIO_MAX_FIFO - pos;
    if (first > n) first = n;
    memcpy(out, s_pcm_fifo + pos * 2, (size_t)first * 2 * sizeof(int16_t));
    if (first < n) {
        memcpy(out + first * 2, s_pcm_fifo, (size_t)(n - first) * 2 * sizeof(int16_t));
    }
    s_fifo_tail += n;
}

static void apply_fade_in(int16_t *pcm, uint32_t frames) {
    for (uint32_t i = 0; i < frames; ++i) {
        pcm[i * 2 + 0] = (int16_t)(((int32_t)pcm[i * 2 + 0] * (int32_t)i) / (int32_t)frames);
        pcm[i * 2 + 1] = (int16_t)(((int32_t)pcm[i * 2 + 1] * (int32_t)i) / (int32_t)frames);
    }
}

static void apply_fade_out(int16_t *pcm, uint32_t frames) {
    for (uint32_t i = 0; i < frames; ++i) {
        int32_t gain = (int32_t)(frames - 1 - i);
        pcm[i * 2 + 0] = (int16_t)(((int32_t)pcm[i * 2 + 0] * gain) / (int32_t)frames);
        pcm[i * 2 + 1] = (int16_t)(((int32_t)pcm[i * 2 + 1] * gain) / (int32_t)frames);
    }
}

static uint32_t drain_kernel_pcm_direct(void) {
    if (!s_kern.installed) return 0;
    struct AudioCtlReq req;
    memset(&req, 0, sizeof(req));
    req.st         = s_kern;
    req.op         = 1;
    req.fifo_base  = (uint8_t *)s_pcm_fifo;
    req.fifo_chunk = (s_fifo_head / BT_AUDIO_CHUNK_FRMS) & BT_AUDIO_RING_MASK;
    if (daemon_syscall(SYS_KEXEC, (long)kernel_audio_ctl, (long)&req, 0) != 0 || req.rc != 0) {
        return 0;
    }
    if (req.out_chunks > 0) {
        uint32_t pushed = req.out_chunks * BT_AUDIO_CHUNK_FRMS;
        uint32_t free_sp = DS_AUDIO_MAX_FIFO - fifo_count();
        if (pushed > free_sp) {
            s_fifo_tail += (pushed - free_sp);
            s_stats.trims++;
            s_need_fade_in = true;
        }
        s_fifo_head += pushed;
    }
    return req.out_chunks;
}

// -------------------------------------------------------------
// Public API
// -------------------------------------------------------------

int bt_audio_init(void) {
    if (s_kern.installed) return 0;

    // Fault all pages of the userspace PCM FIFO into RAM once up front
    memset(s_pcm_fifo, 0, sizeof(s_pcm_fifo));
    stats_reset();

    int celt_sz = celt_encoder_get_size(2);
    if (celt_sz <= 0 || celt_sz > (int)sizeof(s_celt_mem)) {
        daemon_log(LOG_LEVEL_ERROR, "bt_audio: invalid CELT encoder size %d (cap %zu)",
                   celt_sz, sizeof(s_celt_mem));
        return -1;
    }
    memset(s_celt_mem, 0, sizeof(s_celt_mem));
    s_celt_enc = (CELTEncoder *)s_celt_mem;
    int cerr = celt_encoder_init(s_celt_enc, 48000, 2, 0);
    if (cerr != OPUS_OK) {
        daemon_log(LOG_LEVEL_ERROR, "bt_audio: celt_encoder_init failed (%d)", cerr);
        s_celt_enc = NULL;
        return -1;
    }
    celt_configure();

    // Pre-encode one silent 200-byte Opus frame so sustained silence takes zero CPU
    static int16_t s_zero_480[480 * 2];
    memset(s_zero_480, 0, sizeof(s_zero_480));
    s_silent_opus[0] = 0xF4;
    int sret = celt_encode_with_ec(s_celt_enc, s_zero_480, 480, s_silent_opus + 1, 199, NULL);
    if (sret < 199 && sret >= 0) {
        memset(s_silent_opus + 1 + sret, 0, (size_t)(199 - sret));
    }
    celt_configure();

    daemon_log(LOG_LEVEL_INFO, "bt_audio: Opus CELT encoder ready (size=%dB, 48kHz stereo 160kbps CBR)", celt_sz);

    uintptr_t fn_start = (uintptr_t)bt_ioctl_wrapper_template;
    uintptr_t fn_end   = (uintptr_t)bt_ioctl_wrapper_end;
    uint32_t  wlen     = (fn_end > fn_start) ? (uint32_t)(fn_end - fn_start) : 0;
    if (wlen == 0 || wlen > 1024) {
        daemon_log(LOG_LEVEL_ERROR, "bt_audio: invalid wrapper span (%u bytes)", wlen);
        return -1;
    }

    struct AudioInstallReq req;
    memset(&req, 0, sizeof(req));
    req.wrapper_src = (const uint8_t *)fn_start;
    req.wrapper_len = wlen;

    long ret = daemon_syscall(SYS_KEXEC, (long)kernel_audio_install, (long)&req, 0);
    if (ret != 0 || req.rc != 0 || !req.st.installed) {
        daemon_log(LOG_LEVEL_WARN, "bt_audio: install failed (ret=%ld rc=%d wlen=%u)", ret, req.rc, wlen);
        return -1;
    }
    s_kern = req.st;
    daemon_log(LOG_LEVEL_INFO,
               "bt_audio: installed ok (cdevsw=+0x%llX orig=+0x%llX copyin=+0x%llX kaddr=0x%llX wrap=%uB)",
               (unsigned long long)(s_kern.bt_cdevsw - s_kern.kbase),
               (unsigned long long)(s_kern.orig_d_ioctl - s_kern.kbase),
               (unsigned long long)(s_kern.copyin_fn - s_kern.kbase),
               (unsigned long long)s_kern.shared_kaddr,
               s_kern.wrapper_size);
    return 0;
}

void bt_audio_shutdown(void) {
    bt_audio_stop();
    if (!s_kern.installed) return;

    struct AudioCtlReq req;
    memset(&req, 0, sizeof(req));
    req.st = s_kern;
    req.op = 2; // unhook
    daemon_syscall(SYS_KEXEC, (long)kernel_audio_ctl, (long)&req, 0);

    daemon_sys_usleep(50000);

    for (int tries = 0; tries < 20; ++tries) {
        memset(&req, 0, sizeof(req));
        req.st = s_kern;
        req.op = 3; // free
        long ret = daemon_syscall(SYS_KEXEC, (long)kernel_audio_ctl, (long)&req, 0);
        if (ret == 0 && req.rc == 0) {
            daemon_log(LOG_LEVEL_INFO, "bt_audio: cleanly unhooked and freed 0x%llX",
                       (unsigned long long)s_kern.shared_kaddr);
            memset(&s_kern, 0, sizeof(s_kern));
            return;
        }
        daemon_sys_usleep(10000);
    }

    daemon_log(LOG_LEVEL_WARN, "bt_audio: unhooked (active_cnt=%u, skipped free)", req.active_cnt);
    memset(&s_kern, 0, sizeof(s_kern));
}

void bt_audio_start(uint64_t vpad_bt_id) {
    uint64_t tid = vpad_bt_id & 0xFFFFFFFFFFFFULL;
    s_active_tid    = tid;
    s_fifo_head     = 0;
    s_fifo_tail     = 0;
    s_frac_acc      = 0;
    s_silent_streak = 2;
    s_need_fade_in  = true;
    memset(s_resamp_hist, 0, sizeof(s_resamp_hist));
    stats_reset();
    celt_configure();

    if (s_kern.installed) {
        struct AudioCtlReq req;
        memset(&req, 0, sizeof(req));
        req.st        = s_kern;
        req.op        = 0;
        req.target_id = tid;
        daemon_syscall(SYS_KEXEC, (long)kernel_audio_ctl, (long)&req, 0);
    }
    s_active = (tid != 0 && s_kern.installed);
    daemon_log(LOG_LEVEL_INFO, "bt_audio: capture -> bt_id=0x%llX (%s)",
               (unsigned long long)tid, s_active ? "ACTIVE" : "OFF");
}

void bt_audio_flush(void) {
    if (!s_active || !s_kern.installed || !s_active_tid) return;
    struct AudioCtlReq req;
    memset(&req, 0, sizeof(req));
    req.st        = s_kern;
    req.op        = 0;
    req.target_id = s_active_tid; // resets kernel read_idx = write_idx
    daemon_syscall(SYS_KEXEC, (long)kernel_audio_ctl, (long)&req, 0);

    s_fifo_head     = 0;
    s_fifo_tail     = 0;
    s_frac_acc      = 0;
    s_silent_streak = 2;
    s_need_fade_in  = true;
    memset(s_resamp_hist, 0, sizeof(s_resamp_hist));
    stats_reset();
    celt_configure();
}

void bt_audio_stop(void) {
    if (!s_active && !s_kern.installed) return;
    if (s_kern.installed) {
        struct AudioCtlReq req;
        memset(&req, 0, sizeof(req));
        req.st        = s_kern;
        req.op        = 0;
        req.target_id = 0;
        daemon_syscall(SYS_KEXEC, (long)kernel_audio_ctl, (long)&req, 0);
    }
    if (s_active) {
        daemon_log(LOG_LEVEL_INFO, "bt_audio: capture -> OFF");
    }
    s_active = false;
    s_active_tid = 0;
    s_fifo_head = s_fifo_tail = 0;
}

bool bt_audio_is_active(void) {
    return s_active;
}

bool bt_audio_prefill_ready(void) {
    if (!s_active) return false;
    drain_kernel_pcm_direct();
    return fifo_count() >= DS_AUDIO_PREFILL_FRM;
}

uint64_t bt_audio_produce_pair(uint8_t out_frame0[200], uint8_t out_frame1[200]) {
    static int16_t s_pair_pcm[DS_AUDIO_PAIR_FRAMES * 2] __attribute__((aligned(8)));
    static int16_t s_xfade_old[DS_AUDIO_FADE_FRAMES * 2];

    drain_kernel_pcm_direct();

    uint32_t avail = fifo_count();
    bool trimmed = false;
    if (avail > DS_AUDIO_TRIM_HIGH) {
        // Save a short slice from the old read head so we crossfade instead of snapping
        fifo_pop_frames(s_xfade_old, DS_AUDIO_FADE_FRAMES);
        avail = fifo_count();
        if (avail > DS_AUDIO_TRIM_TARGET) {
            s_fifo_tail += (avail - DS_AUDIO_TRIM_TARGET);
        }
        avail = fifo_count();
        s_stats.trims++;
        trimmed = true;
    }

    if (avail >= DS_AUDIO_PAIR_FRAMES) {
        fifo_pop_frames(s_pair_pcm, DS_AUDIO_PAIR_FRAMES);
        if (trimmed) {
            for (uint32_t i = 0; i < DS_AUDIO_FADE_FRAMES; ++i) {
                int32_t w_new = (int32_t)i;
                int32_t w_old = (int32_t)(DS_AUDIO_FADE_FRAMES - i);
                s_pair_pcm[i * 2 + 0] = (int16_t)(((int32_t)s_xfade_old[i * 2 + 0] * w_old +
                                                   (int32_t)s_pair_pcm[i * 2 + 0]  * w_new) / (int32_t)DS_AUDIO_FADE_FRAMES);
                s_pair_pcm[i * 2 + 1] = (int16_t)(((int32_t)s_xfade_old[i * 2 + 1] * w_old +
                                                   (int32_t)s_pair_pcm[i * 2 + 1]  * w_new) / (int32_t)DS_AUDIO_FADE_FRAMES);
            }
            s_need_fade_in = false;
        } else if (s_need_fade_in) {
            apply_fade_in(s_pair_pcm, DS_AUDIO_FADE_FRAMES);
            s_need_fade_in = false;
        }
    } else {
        s_stats.underruns++;
        if (avail > 0) {
            fifo_pop_frames(s_pair_pcm, avail);
            if (s_need_fade_in) {
                uint32_t fin = (avail < DS_AUDIO_FADE_FRAMES) ? avail : DS_AUDIO_FADE_FRAMES;
                apply_fade_in(s_pair_pcm, fin);
            }
            uint32_t fout = (avail < DS_AUDIO_FADE_FRAMES) ? avail : DS_AUDIO_FADE_FRAMES;
            apply_fade_out(s_pair_pcm + (avail - fout) * 2, fout);
        }
        memset(s_pair_pcm + avail * 2, 0, (size_t)(DS_AUDIO_PAIR_FRAMES - avail) * 2 * sizeof(int16_t));
        s_need_fade_in = true;
    }

    uint32_t post_fifo = fifo_count();
    s_stats.pkts++;
    if (post_fifo < s_stats.fifo_min) s_stats.fifo_min = post_fifo;
    if (post_fifo > s_stats.fifo_max) s_stats.fifo_max = post_fifo;

    encode_opus_frame_200(&s_pair_pcm[0],       out_frame0);
    encode_opus_frame_200(&s_pair_pcm[512 * 2], out_frame1);

    // Gentle closed-loop pacing: target ~13 ms PS4 cushion (480..768 frames) with +-50 us cap
    // Keeping PS4-side cushion tight saves ~15 ms latency so the DualSense 0x91 buffer absorbs BT jitter.
    uint64_t step_ns = 21333333ULL;
    if (++s_frac_acc >= 3) {
        s_frac_acc = 0;
        step_ns += 1ULL;
    }
    if (post_fifo > 768U) {
        int32_t excess = (int32_t)(post_fifo - 768U);
        int32_t nudge  = (excess * 50000) / 768;
        if (nudge > 50000) nudge = 50000;
        step_ns -= (uint64_t)nudge;
    } else if (post_fifo < 480U) {
        int32_t deficit = (int32_t)(480U - post_fifo);
        int32_t nudge   = (deficit * 50000) / 768;
        if (nudge > 50000) nudge = 50000;
        step_ns += (uint64_t)nudge;
    }
    return step_ns;
}

void bt_audio_take_stats(BtAudioStats *out) {
    if (out) *out = s_stats;
    stats_reset();
}
