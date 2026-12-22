/*
 * DualSensePS4 - DualSense Bluetooth Driver (/dev/bt)
 */

#include "bt_driver.h"
#include "bt_audio.h"
#include "daemon_syscalls.h"
#include "vpad.h"
#include "log.h"
#include <string.h>
#include <stdio.h>

#define RING0_FN __attribute__((target("general-regs-only")))

// PS4 Registry key for Settings > Power Save Settings > Set Time Until Controllers Turn Off
#define SCE_REGMGR_KEY_CONTROLLER_OFF 0x02820400

typedef int (*sceRegMgrGetInt_t)(int32_t key, int32_t *out_val);
static int s_hRegMgr = 0;
static sceRegMgrGetInt_t p_sceRegMgrGetInt = NULL;
static int s_ps4_idle_raw = -999;
static int s_ps4_idle_seconds = 600; // fallback 10 min (PS4 stores seconds: 0, 600, 1800, 3600)

// Verified /dev/bt ioctls from 13.52 SceShellUI & libSceBluetoothHid
#define BT_IOCTL_START_DISCONNECT 0x8008620BUL
#define BT_IOCTL_GET_FEATURE      0x8010622FUL

// Sony DualSense Identifiers
#define SONY_VID                 0x054C
#define SONY_DUALSENSE_PID       0x0CE6
#define SONY_DUALSENSE_EDGE_PID  0x0DF2

// Syscall Numbers for FreeBSD / Orbis OS
#define SYS_READ      3
#define SYS_WRITE     4
#define SYS_OPEN      5
#define SYS_CLOSE     6
#define SYS_KEXEC     11
#define SYS_IOCTL     54
#define SYS_KQUEUE    362
#define SYS_KEVENT    363

// FreeBSD / Orbis kqueue filter & vnode note constants
#define KQ_EVFILT_READ  (-1)
#define KQ_EVFILT_VNODE (-4)
#define KQ_EV_ADD       0x0001U
#define KQ_EV_CLEAR     0x0020U
#define KQ_NOTE_WRITE   0x0002U
#define KQ_NOTE_EXTEND  0x0004U
#define KQ_NOTE_RENAME  0x0020U

// Per-field output dirty flags (matches Sony hid-playstation.c dualsense_output_worker)
#define DS_DIRTY_RUMBLE   (1U << 0)
#define DS_DIRTY_LIGHTBAR (1U << 1)
#define DS_DIRTY_LEDS     (1U << 2)
#define DS_DIRTY_AUDIO    (1U << 3)
#define DS_DIRTY_INIT_CFG (1U << 4)
#define DS_DIRTY_VOL      (1U << 5)
#define DS_DIRTY_ALL_BASE (DS_DIRTY_LIGHTBAR | DS_DIRTY_LEDS | DS_DIRTY_INIT_CFG)

static volatile bool s_bt_running = false;
static volatile bool s_tx_running = false;
static void *s_tx_thread = NULL;
static void *s_tx_mtx = NULL;
static void *s_tx_cond = NULL;
static bool  s_tx_sync_ok = false;
static volatile bool s_tx_signaled = false;
static int s_bt_fd = -1;
static int s_bt_queue = -1;
static int s_stop_dir_fd = -1;
static bool s_stop_watch_ok = false;
static bool s_bt_registered = false;
static int s_bt_reg_count = 0;
static int s_bt_edge_reg_count = 0;
static uint32_t s_current_fw_bcd = 0x1352;

// DualSense IMU Calibration & 3D Motion Orientation State
typedef struct {
    float gyro_scale[3];
    float gyro_bias[3];
    float accel_scale[3];
    float accel_bias[3];
} DualSenseCalibration;

typedef struct {
    uint8_t  large;
    uint8_t  small;
    uint8_t  color[3];
    uint8_t  led_brightness;   // 0=Bright, 1=Medium, 2=Dim
    uint8_t  hp_vol;           // 0..127 PS4 native headphone volume gain
    bool     hp_audio_en;      // true while 3.5mm headphone audio is active
} BtOutState;

#define BT_EXTENDED_TIMEOUT_US   3000000ULL   // 3s silence in 250 Hz mode = disconnected
#define BT_BASIC_TIMEOUT_US      30000000ULL  // 30s fallback if stuck in 10-byte basic mode
#define BT_RECONNECT_COOLDOWN_US 3000000ULL   // Ignore trailing packets for 3s after idle power-off

typedef struct {
    uint64_t address;               // Bluetooth MAC address (0 = free entry)
    int      vpad_slot;             // virtual pad slot index (0..3, or -1)
    volatile bool connected;        // reports currently arriving
    bool     extended_mode;         // true once 78-byte 0x31 reports are active
    uint64_t last_input_time;       // timestamp of last packet received
    uint64_t last_active_time;      // timestamp of last real user input (for idle auto-off)
    uint64_t disconnect_until;      // suppress reconnect briefly after idle power-off
    uint32_t reports_seen;
    uint32_t decode_drops;
    uint8_t  rumble_seq;            // owned strictly by unified TX thread
    float    orientation[4];        // x, y, z, w
    uint64_t last_motion_time;
    DualSenseCalibration calibration;
    bool     calibration_valid;
    uint8_t  calibration_attempts;
    uint64_t last_calibration_attempt;
    volatile uint8_t init_fade_step; // Sony PS5 0xBC1958 connect fade: 0->1->2->3 (done)
    volatile bool applied_initial_leds;
    volatile bool capacity_patched;
    uint32_t original_capacity;
    uint32_t output_errors;
    volatile bool output_unsupported;
    uint8_t  jack_state;
    bool     jack_seen_init;
    bool     jack_reported;

    // Unified outgoing state (written by main loop under state_seq seqlock, sent by TX thread)
    volatile uint32_t state_seq;
    BtOutState        out;
    bool              out_has_base;
    volatile uint32_t pending_dirty;
    uint64_t          tx_last_init_us;

    // Audio & disconnect lifecycle flags shared with TX thread
    volatile bool     want_audio;
    volatile uint32_t audio_gen;
    volatile bool     tx_flush_off;
    volatile bool     tx_in_use;

    // Rumble telemetry counters
    volatile uint32_t rmb_in;
    uint32_t          tx_last_rmb_in;

    // DualSense-side RX telemetry (owned by main loop; snapshotted on 30s audio log)
    uint32_t          rx_pkts;
    uint32_t          rx_gap_max_us;
    uint32_t          rx_ds_gap_max_us;
    uint32_t          rx_miss;
    uint32_t          rx_dup;
    uint32_t          rx_crc;
    uint64_t          rx_prev_host_us;
    uint8_t           rx_prev_seq;
    bool              rx_has_prev;
    uint32_t          rx_ts_first;
    uint32_t          rx_ts_last;
    uint64_t          rx_host_first_us;
    uint64_t          rx_host_last_us;
    bool              rx_has_ts;
} BtDevice;

static BtDevice s_devices[BT_MAX_DEVICES];

static int  apply_controller_capacity(BtDevice* dev, int restore);
static void bt_set_audio_link_mode_internal(BtDevice *dev, bool audio_active);
static void *bt_tx_thread_main(void *arg);

static void bt_tx_wake(void) {
    if (s_tx_sync_ok) {
        daemon_kernel_mutex_lock(&s_tx_mtx);
        s_tx_signaled = true;
        daemon_kernel_cond_signal(&s_tx_cond);
        daemon_kernel_mutex_unlock(&s_tx_mtx);
    }
}

static void bt_out_snapshot(const BtDevice *dev, BtOutState *dst) {
    uint32_t s1, s2;
    do {
        s1 = dev->state_seq;
        while (s1 & 1U) {
            __asm__ volatile("pause");
            s1 = dev->state_seq;
        }
        __asm__ volatile("" ::: "memory");
        *dst = dev->out;
        __asm__ volatile("" ::: "memory");
        s2 = dev->state_seq;
    } while (s1 != s2);
}

static void bt_out_update_rumble_led(BtDevice *dev, uint8_t large, uint8_t small,
                                     const uint8_t color[3], uint8_t led_brightness) {
    uint8_t br = (led_brightness <= 2) ? led_brightness : 0;
    bool rmb_changed = (large != dev->out.large || small != dev->out.small);
    bool col_changed = color && (color[0] != dev->out.color[0] ||
                                 color[1] != dev->out.color[1] ||
                                 color[2] != dev->out.color[2]);
    bool br_changed  = (br != dev->out.led_brightness);

    uint32_t dirty = 0;
    if (!dev->out_has_base) {
        dirty |= DS_DIRTY_ALL_BASE;
        if (large > 0 || small > 0) dirty |= DS_DIRTY_RUMBLE;
        dev->out_has_base = true;
    } else {
        if (rmb_changed || large > 0 || small > 0) dirty |= DS_DIRTY_RUMBLE;
        if (col_changed || br_changed)             dirty |= DS_DIRTY_LIGHTBAR;
        if (br_changed)                            dirty |= DS_DIRTY_LEDS;
    }

    if (dev->want_audio && rmb_changed) {
        dev->rmb_in++;
    }

    dev->state_seq++;
    __asm__ volatile("" ::: "memory");
    dev->out.large = large;
    dev->out.small = small;
    if (color) {
        dev->out.color[0] = color[0];
        dev->out.color[1] = color[1];
        dev->out.color[2] = color[2];
    }
    dev->out.led_brightness = br;
    __asm__ volatile("" ::: "memory");
    dev->state_seq++;

    if (dirty) {
        __sync_fetch_and_or(&dev->pending_dirty, dirty);
        bt_tx_wake();
    }
}

static void bt_out_update_audio_cfg(BtDevice *dev, bool set_en, bool hp_audio_en,
                                    bool set_vol, uint8_t hp_vol) {
    uint8_t clamped_vol = (hp_vol <= 0x7F) ? hp_vol : 0x7F;
    bool log_vol = (set_vol && dev->out.hp_vol != clamped_vol);

    dev->state_seq++;
    __asm__ volatile("" ::: "memory");
    if (set_en)  dev->out.hp_audio_en = hp_audio_en;
    if (set_vol) dev->out.hp_vol = clamped_vol;
    __asm__ volatile("" ::: "memory");
    dev->state_seq++;

    // While audio is streaming, bt_tx_thread_main ramps HP volume and embeds volume-only 0x90 (0x70) + 0x91;
    // only flag full DS_DIRTY_AUDIO routing setup when enabling/disabling audio or when not streaming.
    if (set_en || !dev->want_audio) {
        __sync_fetch_and_or(&dev->pending_dirty, DS_DIRTY_AUDIO | DS_DIRTY_INIT_CFG);
        bt_tx_wake();
    }

    if (log_vol) {
        daemon_log(LOG_LEVEL_INFO, "DualSense BT (0x%llX): headphone volume -> %u/127",
                   (unsigned long long)dev->address, (unsigned)clamped_vol);
    }
}

void bt_driver_refresh_ps4_idle_setting(void) {
    if (s_hRegMgr == 0) {
        if (daemon_sys_load_prx("/system/common/lib/libSceRegMgr.sprx", &s_hRegMgr) == 0 && s_hRegMgr != 0) {
            daemon_sys_dlsym(s_hRegMgr, "sceRegMgrGetInt", (void **)&p_sceRegMgrGetInt);
        }
    }
    if (!p_sceRegMgrGetInt) return;

    int32_t raw = -1;
    int rc = p_sceRegMgrGetInt(SCE_REGMGR_KEY_CONTROLLER_OFF, &raw);
    if (rc == 0 && raw != s_ps4_idle_raw) {
        s_ps4_idle_raw = raw;
        s_ps4_idle_seconds = (raw > 0) ? raw : 0;
        daemon_log(LOG_LEVEL_INFO, "PS4 native controller_off (0x%08X) = %d sec (%d min)",
                   SCE_REGMGR_KEY_CONTROLLER_OFF, s_ps4_idle_seconds, s_ps4_idle_seconds / 60);
    } else if (rc != 0 && s_ps4_idle_raw == -999) {
        s_ps4_idle_raw = -2;
        daemon_log(LOG_LEVEL_WARN, "sceRegMgrGetInt(0x%08X) failed: 0x%08X (using default %d sec)",
                   SCE_REGMGR_KEY_CONTROLLER_OFF, rc, s_ps4_idle_seconds);
    }
}

static uint64_t bt_get_effective_idle_timeout_us(void) {
    if (s_ps4_idle_seconds <= 0) return 0;
    return (uint64_t)s_ps4_idle_seconds * 1000000ULL;
}

static void bt_device_init_entry(BtDevice *dev) {
    if (!dev) return;
    memset(dev, 0, sizeof(*dev));
    dev->vpad_slot = -1;
    dev->out.hp_vol = 0x7F;
    dev->orientation[3] = 1.0f;
    for (int a = 0; a < 3; ++a) {
        dev->calibration.gyro_scale[a] = (2000.0f * 0.01745329252f) / 32768.0f;
        dev->calibration.gyro_bias[a] = 0.0f;
        dev->calibration.accel_scale[a] = 1.0f / 8192.0f;
        dev->calibration.accel_bias[a] = 0.0f;
    }
}

static void bt_devices_reset(void) {
    for (int i = 0; i < BT_MAX_DEVICES; ++i) {
        bt_device_init_entry(&s_devices[i]);
    }
}

static void bt_wait_tx_idle(BtDevice *dev, bool wait_flush) {
    if (!dev || !s_tx_running) return;
    for (int i = 0; i < 40; ++i) {
        if (!dev->tx_in_use && (!wait_flush || !dev->tx_flush_off)) return;
        daemon_sys_usleep(2000);
    }
}

static void bt_dev_release(BtDevice *dev, bool restore_capacity) {
    if (!dev) return;
    dev->want_audio = false;
    dev->connected = false;
    __sync_synchronize();
    bt_wait_tx_idle(dev, false);

    if (restore_capacity && dev->capacity_patched && dev->original_capacity != 0) {
        apply_controller_capacity(dev, 1);
    }
    if (dev->vpad_slot >= 0) {
        vpad_slot_close(dev->vpad_slot);
    }
    bt_device_init_entry(dev);
}

static void bt_disconnect_device(BtDevice *dev, const char *reason) {
    if (!dev || !dev->address) return;
    uint64_t addr = dev->address;
    int player = (dev->vpad_slot >= 0) ? vpad_get_assigned_slot_num(dev->vpad_slot) : 1;

    daemon_log(LOG_LEVEL_INFO, "DualSense BT (0x%llX): disconnecting (%s)",
               (unsigned long long)addr, reason);

    // Ask unified TX thread to stop audio and flush zero rumble / LEDs off before dropping BT link
    dev->want_audio = false;
    dev->tx_flush_off = true;
    __sync_synchronize();
    bt_tx_wake();
    bt_wait_tx_idle(dev, true);

    // Native /dev/bt sceBtStartDisconnect(uint64_t mac) ioctl 0x8008620B (verified in 13.52 SceShellUI)
    if (s_bt_fd >= 0) {
        uint64_t mac_arg = addr;
        long drc = daemon_syscall(SYS_IOCTL, s_bt_fd, BT_IOCTL_START_DISCONNECT, (long)&mac_arg);
        daemon_log(LOG_LEVEL_INFO, "DualSense BT: sceBtStartDisconnect(0x%llX) = %ld",
                   (unsigned long long)mac_arg, drc);
    }

    bt_dev_release(dev, false);
    dev->address = addr;
    dev->disconnect_until = daemon_sys_time_us() + BT_RECONNECT_COOLDOWN_US;

    daemon_notify("DualSense (Player %d) Disconnected", player);
}

static BtDevice* bt_dev_find(uint64_t address) {
    if (!address) return NULL;
    for (int i = 0; i < BT_MAX_DEVICES; ++i) {
        if (s_devices[i].address == address) return &s_devices[i];
    }
    return NULL;
}

static BtDevice* bt_dev_acquire(uint64_t address) {
    BtDevice *dev = bt_dev_find(address);
    if (dev) {
        if (dev->disconnect_until != 0) {
            if (daemon_sys_time_us() < dev->disconnect_until) {
                return NULL; // Ignore trailing packets during power-off cooldown
            }
            bt_device_init_entry(dev);
            dev->address = address;
            dev->last_input_time = daemon_sys_time_us();
            dev->last_active_time = dev->last_input_time;
        }
        return dev;
    }
    if (!address) return NULL;

    for (int i = 0; i < BT_MAX_DEVICES; ++i) {
        if (s_devices[i].address == 0) {
            bt_device_init_entry(&s_devices[i]);
            s_devices[i].address = address;
            s_devices[i].last_input_time = daemon_sys_time_us();
            s_devices[i].last_active_time = s_devices[i].last_input_time;
            daemon_log(LOG_LEVEL_INFO, "DualSense BT: new device 0x%llX (entry %d)",
                       (unsigned long long)address, i);
            return &s_devices[i];
        }
    }

    daemon_log(LOG_LEVEL_WARN,
               "DualSense BT: all %d device entries in use, ignoring address 0x%llX",
               BT_MAX_DEVICES, (unsigned long long)address);
    return NULL;
}

static long bt_register_pair(uint16_t vid, uint16_t pid, const char *what) {
    struct {
        uint16_t vendor;
        uint16_t product;
    } device = { vid, pid };
    long rc = daemon_syscall(SYS_IOCTL, s_bt_fd, 0x8004622BUL, (long)&device);
    daemon_log(LOG_LEVEL_INFO, "register %s (%04X:%04X) = %ld", what, vid, pid, rc);
    return rc;
}

static long bt_unregister_pair(uint16_t vid, uint16_t pid) {
    struct {
        uint16_t vendor;
        uint16_t product;
    } device = { vid, pid };
    long rc = daemon_syscall(SYS_IOCTL, s_bt_fd, 0x8004622CUL, (long)&device);
    daemon_log(LOG_LEVEL_INFO, "unregister (%04X:%04X) = %ld", vid, pid, rc);
    return rc;
}

// -------------------------------------------------------------
// CRC32 Calculation for DualSense Bluetooth Reports (256-entry LUT)
// -------------------------------------------------------------

static uint32_t s_crc32_table[256];
static bool     s_crc32_ready = false;

static void bt_crc32_init(void) {
    if (s_crc32_ready) return;
    for (uint32_t i = 0; i < 256; ++i) {
        uint32_t c = i;
        for (unsigned b = 0; b < 8; ++b) {
            c = (c >> 1) ^ (0xEDB88320U & (0U - (c & 1U)));
        }
        s_crc32_table[i] = c;
    }
    s_crc32_ready = true;
}

static uint32_t bt_calc_crc32(uint8_t prefix, const uint8_t* data, size_t len) {
    uint32_t crc = 0xFFFFFFFFU;
    crc = (crc >> 8) ^ s_crc32_table[(crc ^ prefix) & 0xFFU];
    for (size_t i = 0; i < len; ++i) {
        crc = (crc >> 8) ^ s_crc32_table[(crc ^ data[i]) & 0xFFU];
    }
    return ~crc;
}

// -------------------------------------------------------------
// Kernel Allowlist Patching (Multi-Firmware Hybrid: Verified Table + Safe AOB SigScan)
// -------------------------------------------------------------

struct PatchRequest {
    int restore;
    uint32_t fw_version;             // BCD (e.g. 0x1250, 0x1100, 0x0900, 0x1352)
    int is_dynamic;                  // Output: 0 for static table, 1 for dynamic resolution
    int detail_code;                 // Output: internal diagnostic code
    uint32_t pair_count;             // Output: number of pairs patched (5 or 6)
    uint32_t n_vid_found;
    uint32_t n_pid_found;
    uint32_t discovered_vids[8];
    uint32_t discovered_pids[8];
    uint32_t discovered_offsets[12]; // Output: Discovered offsets for future static tables (up to 6 pairs)
    uint32_t discovered_lock;        // Output: Discovered lock offset
    uint32_t discovered_unlock;      // Output: Discovered unlock offset
};

struct PatchArgs {
    void* function;
    struct PatchRequest* request;
};

// -------------------------------------------------------------
// Dynamic AOB Scanner Cache
// -------------------------------------------------------------
static uint32_t s_dyn_offsets[12];
static uint32_t s_dyn_offsets_count = 0;
static bool     s_dyn_offsets_valid = false;

// Helper: Check if p points to a CMP immediate operand
RING0_FN static inline bool aob_is_cmp_imm(const uint8_t* p) {
    uint8_t b1 = p[-1];
    uint8_t b2 = p[-2];
    uint8_t b3 = p[-3];
    // 3D id (CMP eax, id)
    if (b1 == 0x3D) return true;
    // 81 /7 id (CMP r/m32, id) -> ModR/M byte has reg field == 7 ((b >> 3) & 7 == 7)
    if (b2 == 0x81 && ((b1 >> 3) & 7) == 7) return true;
    if (b3 == 0x81 && ((b2 >> 3) & 7) == 7) return true;
    return false;
}

#define AOB_SAFE_SCAN_START 0x004E0000UL
#define AOB_SAFE_SCAN_END   0x00660000UL

RING0_FN static int aob_find_allowlist_offsets(uint64_t base, uint32_t out_offsets[12], uint32_t* out_count, uint32_t* out_lock, uint32_t* out_unlock, struct PatchRequest* req) {
    uint32_t raw_vids[12];
    uint32_t vids[8];
    uint32_t pids[8];
    int n_raw_vid = 0, n_vid = 0, n_pid = 0;

    // 1. VID Phase: Scan safe kernel window for CMP imm32 == 0x044F (Thrustmaster VID)
    for (uint64_t a = base + AOB_SAFE_SCAN_START; a + 4 <= base + AOB_SAFE_SCAN_END; ++a) {
        if (*(const volatile uint32_t*)a == 0x0000044FUL) {
            if (aob_is_cmp_imm((const uint8_t*)a)) {
                if (n_raw_vid < 12) raw_vids[n_raw_vid++] = (uint32_t)(a - base);
            }
        }
    }

    // Locate the 5-VID bthid allowlist cluster (spanning ~0x4A65 bytes, <= 0x8000 bytes).
    // On FW 12.00..13.52 an isolated 0x044F comparison exists ~85 KB earlier at 0x59xxxx;
    // selecting the compact 5-VID cluster skips any isolated pre/post false positives.
    int cluster_start = -1;
    for (int s = 0; s + 4 < n_raw_vid; ++s) {
        uint32_t span = raw_vids[s + 4] - raw_vids[s];
        uint32_t d01  = raw_vids[s + 1] - raw_vids[s];
        if (span <= 0x8000UL && d01 >= 0x400UL && d01 <= 0x1000UL) {
            cluster_start = s;
            break;
        }
    }

    if (cluster_start >= 0) {
        for (int i = 0; i < 5; ++i) {
            vids[i] = raw_vids[cluster_start + i];
        }
        n_vid = 5;
    } else {
        for (int i = 0; i < n_raw_vid && i < 8; ++i) {
            vids[i] = raw_vids[i];
        }
        n_vid = (n_raw_vid < 8) ? n_raw_vid : 8;
    }

    if (req) {
        req->n_vid_found = n_vid;
        for (int i = 0; i < n_vid && i < 8; ++i) req->discovered_vids[i] = vids[i];
    }

    // Accept 5 or 6 VIDs
    if (n_vid < 5 || n_vid > 6) {
        return 0x310 + n_vid; // Unexpected VID count
    }

    // 2. PID Phase: Search inside the cluster window around the detected VIDs.
    // In Orbis OS bthid, all VIDs and PIDs reside within a compact span.
    uint64_t pid_win_start = (base + vids[0] > 0x800) ? (base + vids[0] - 0x800) : (base + vids[0]);
    uint64_t pid_win_end   = base + vids[n_vid - 1] + 0x8000;
    if (pid_win_end > base + AOB_SAFE_SCAN_END) pid_win_end = base + AOB_SAFE_SCAN_END;

    for (uint64_t a = pid_win_start; a + 4 <= pid_win_end; ++a) {
        if (*(const volatile uint32_t*)a == 0x00001000UL) {
            if (aob_is_cmp_imm((const uint8_t*)a)) {
                if (n_pid < 8) pids[n_pid++] = (uint32_t)(a - base);
            }
        }
    }

    if (req) {
        req->n_pid_found = n_pid;
        for (int i = 0; i < n_pid && i < 8; ++i) req->discovered_pids[i] = pids[i];
    }

    if (n_pid < 5) {
        return 0x320 + n_pid; // Expected at least 5 Thrustmaster PIDs
    }

    // 3. Structural Delta Matching: assign each VID to its architectural companion PID
    // Sony compiler produces invariant deltas across PS4 kernels:
    // Pair 0: +0x30, Pair 1: +0x33, Pair 2: +0xBF2, Pair 3: +0x4E1, Pair 4: +0x4F3
    static const uint32_t s_arch_deltas[5] = { 0x30, 0x33, 0xBF2, 0x4E1, 0x4F3 };
    bool pid_used[8] = {false};
    uint32_t pairs = 0;

    for (int i = 0; i < n_vid && pairs < 5; ++i) {
        uint32_t v = vids[i];
        int best_idx = -1;

        // Pass A: Exact architectural delta match (within +- 16 bytes for padding)
        if (i < 5) {
            uint32_t target = v + s_arch_deltas[i];
            for (int j = 0; j < n_pid; ++j) {
                if (pid_used[j]) continue;
                uint32_t p = pids[j];
                uint32_t diff = (p > target) ? (p - target) : (target - p);
                if (diff <= 16) {
                    best_idx = j;
                    break;
                }
            }
        }

        // Pass B Fallback: Prefer forward PID within 4096 bytes
        if (best_idx < 0) {
            uint32_t best_dist = 0xFFFFFFFFU;
            for (int j = 0; j < n_pid; ++j) {
                if (pid_used[j]) continue;
                uint32_t p = pids[j];
                if (p > v && (p - v) < 4096) {
                    uint32_t dist = p - v;
                    if (dist < best_dist) {
                        best_dist = dist;
                        best_idx = j;
                    }
                }
            }
        }

        // Pass C Fallback: Closest available overall
        if (best_idx < 0) {
            uint32_t best_dist = 0xFFFFFFFFU;
            for (int j = 0; j < n_pid; ++j) {
                if (pid_used[j]) continue;
                uint32_t p = pids[j];
                uint32_t dist = (p > v) ? (p - v) : (v - p);
                if (dist < best_dist) {
                    best_dist = dist;
                    best_idx = j;
                }
            }
        }

        if (best_idx >= 0) {
            pid_used[best_idx] = true;
            out_offsets[2 * pairs]     = v;
            out_offsets[2 * pairs + 1] = pids[best_idx];
            ++pairs;
        }
    }

    if (pairs < 5) {
        return 0x330 + pairs;
    }

    *out_count = pairs;

    // 4. Resolve lock / unlock mutexes relative to the first VID anchor (12.50 delta = -0xA226 and -0xA1A6)
    int64_t delta = (int64_t)((base + vids[0]) - (base + 0x5B0DA6));
    uint64_t lock_cand   = (base + 0x5A6B80) + delta;
    uint64_t unlock_cand = (base + 0x5A6C00) + delta;

    if ((*(const volatile uint32_t*)lock_cand & 0x00FFFFFF) == 0x00E58948 ||
        *(const volatile uint8_t*)lock_cand == 0x55) {
        *out_lock   = (uint32_t)(lock_cand - base);
        *out_unlock = (uint32_t)(unlock_cand - base);
    } else {
        *out_lock   = 0;
        *out_unlock = 0;
    }

    return 0;
}

/**
 * Ring 0 Kernel Execution callback (invoked via syscall 11 / kexec)
 * Hybrid Multi-Firmware: Verified Table (12.50) + Safe Contextual AOB Scanner (Other FW)
 */
RING0_FN static int patch_allowlist(void* thread, struct PatchArgs* args) {
    (void)thread;
    uint32_t low, high;
    __asm__ volatile("rdmsr" : "=a"(low), "=d"(high) : "c"(0xC0000082));
    uint64_t base = (((uint64_t)high << 32) | low) - 0x1C0;

    if ((base >> 48) != 0xFFFF || (base & 0x3FFF) || !args || !args->request) {
        return 22; // EINVAL
    }

    struct PatchRequest* req = args->request;
    int restore = req->restore;
    if (restore != 0 && restore != 1) return 22;

    // Defense-in-depth: Never touch kernel memory or execute AOB scans on firmwares older than 9.00
    if (req->fw_version < 0x0900) {
        req->detail_code = 0x0505;
        return 22; // EINVAL
    }

    uint32_t lock_off = 0;
    uint32_t unlock_off = 0;
    uint32_t active_offsets[12];
    uint32_t total_offsets = 10;

    // Path 1: Verified Static Table (FW 12.50)
    if (req->fw_version == 0x1250) {
        if (*(volatile uint64_t*)(base + 0x5B6D00) != 0x56415741E5894855UL) {
            req->detail_code = 0x1250;
            return 22;
        }
        lock_off = 0x5A6B80;
        unlock_off = 0x5A6C00;
        const uint32_t static_1250[10] = {
            0x5B0DA6, 0x5B0DD6, 0x5B1616, 0x5B1649, 0x5B53D8,
            0x5B5FCA, 0x5B578D, 0x5B5C6E, 0x5B580B, 0x5B5CFE
        };
        for (int i = 0; i < 10; ++i) active_offsets[i] = static_1250[i];
        total_offsets = 10;
        req->is_dynamic = 0;
        req->pair_count = 5;
    }
    // Path 2: Verified Static Table (FW 11.00)
    else if (req->fw_version == 0x1100) {
        uint32_t v = *(volatile uint32_t*)(base + 0x5A4206);
        if (v != 0x0000044FUL && v != 0x0000054CUL) {
            req->detail_code = 0x1100;
            return 22;
        }
        lock_off = 0;
        unlock_off = 0;
        const uint32_t static_1100[10] = {
            0x5A4206, 0x5A4236, // Pair 0 (diff +0x30)
            0x5A4A76, 0x5A4AA9, // Pair 1 (diff +0x33)
            0x5A8838, 0x5A942A, // Pair 2 (diff +0xBF2)
            0x5A8BED, 0x5A90CE, // Pair 3 (diff +0x4E1)
            0x5A8C6B, 0x5A915E  // Pair 4 (diff +0x4F3)
        };
        for (int i = 0; i < 10; ++i) active_offsets[i] = static_1100[i];
        total_offsets = 10;
        req->is_dynamic = 0;
        req->pair_count = 5;
    }
    // Path 3: Verified Static Table (FW 9.00)
    else if (req->fw_version == 0x0900) {
        uint32_t v = *(volatile uint32_t*)(base + 0x5A5E56);
        if (v != 0x0000044FUL && v != 0x0000054CUL) {
            req->detail_code = 0x0900;
            return 22;
        }
        lock_off = 0;
        unlock_off = 0;
        const uint32_t static_0900[10] = {
            0x5A5E56, 0x5A5E86, // Pair 0 (diff +0x30)
            0x5A66C6, 0x5A66F9, // Pair 1 (diff +0x33)
            0x5AA498, 0x5AB08A, // Pair 2 (diff +0xBF2)
            0x5AA84D, 0x5AAD2E, // Pair 3 (diff +0x4E1)
            0x5AA8CB, 0x5AADBE  // Pair 4 (diff +0x4F3)
        };
        for (int i = 0; i < 10; ++i) active_offsets[i] = static_0900[i];
        total_offsets = 10;
        req->is_dynamic = 0;
        req->pair_count = 5;
    }
    // Path 4: Verified Static Table (FW 13.52)
    else if (req->fw_version == 0x1352) {
        uint32_t v = *(volatile uint32_t*)(base + 0x5B1616);
        if (v != 0x0000044FUL && v != 0x0000054CUL) {
            req->detail_code = 0x1352;
            return 22;
        }
        lock_off = 0;
        unlock_off = 0;
        const uint32_t static_1352[12] = {
            0x59C869, 0x59C8C0,
            0x5B1616, 0x5B1646,
            0x5B1E86, 0x5B1EB9,
            0x5B5C48, 0x5B64DE,
            0x5B5FFD, 0x5B656E,
            0x5B607B, 0x5B348A
        };
        for (int i = 0; i < 12; ++i) active_offsets[i] = static_1352[i];
        total_offsets = 12;
        req->is_dynamic = 0;
        req->pair_count = 6;
    }
    // Path 3: Safe Contextual AOB Scanner for unlisted firmwares (11.00, 9.00, 10.xx, etc.)
    else {
        // Path 2: Safe Contextual AOB Scanner for unlisted firmwares (13.52, 9.00, etc.)
        if (restore && s_dyn_offsets_valid) {
            total_offsets = s_dyn_offsets_count;
            for (uint32_t i = 0; i < total_offsets; ++i) active_offsets[i] = s_dyn_offsets[i];
            req->is_dynamic = 1;
            req->pair_count = total_offsets / 2;
        } else {
            uint32_t pair_count = 0;
            int aob_rc = aob_find_allowlist_offsets(base, active_offsets, &pair_count, &lock_off, &unlock_off, req);
            req->detail_code = aob_rc;
            if (aob_rc != 0) {
                return 45; // Safe abort: no memory touched, fallback cleanly to USB
            }
            total_offsets = pair_count * 2;
            for (uint32_t i = 0; i < total_offsets; ++i) s_dyn_offsets[i] = active_offsets[i];
            s_dyn_offsets_count = total_offsets;
            s_dyn_offsets_valid = true;
            req->is_dynamic = 1;
            req->pair_count = pair_count;
        }
    }

    for (uint32_t i = 0; i < total_offsets; ++i) req->discovered_offsets[i] = active_offsets[i];
    req->discovered_lock = lock_off;
    req->discovered_unlock = unlock_off;

    int (*lock)(void) = lock_off ? (void*)(base + lock_off) : NULL;
    int (*unlock)(int) = unlock_off ? (void*)(base + unlock_off) : NULL;

    if (lock) {
        int rc = lock();
        if (rc) return rc;
    }

    unsigned original_count = 0, patched_count = 0;
    for (unsigned i = 0; i < total_offsets; ++i) {
        uint32_t old_value = (i & 1) ? 0x1000 : 0x044F;
        uint32_t new_value = (i & 1) ? 0x0CE6 : 0x054C;
        uint32_t current = *(volatile uint32_t*)(base + active_offsets[i]);
        if (current == old_value) ++original_count;
        else if (current == new_value) ++patched_count;
        else {
            if (unlock) unlock(0);
            return 0x100 + (int)i;
        }
    }

    if (original_count && patched_count) {
        if (unlock) unlock(0);
        return 0x200 + (int)original_count;
    }

    if ((!restore && patched_count == total_offsets) || (restore && original_count == total_offsets)) {
        if (unlock) unlock(0);
        return 0;
    }

    uint64_t flags, cr0;
    __asm__ volatile("pushfq; popq %0; cli; mov %%cr0, %1" : "=r"(flags), "=r"(cr0) :: "memory");
    uint64_t writable = cr0 & ~(1UL << 16);
    __asm__ volatile("mov %0, %%cr0" :: "r"(writable) : "memory");

    for (unsigned i = 0; i < total_offsets; ++i) {
        uint32_t old_value = (i & 1) ? 0x1000 : 0x044F;
        uint32_t new_value = (i & 1) ? 0x0CE6 : 0x054C;
        *(volatile uint32_t*)(base + active_offsets[i]) = restore ? old_value : new_value;
    }

    __asm__ volatile("mov %0, %%cr0; pushq %1; popfq" :: "r"(cr0), "r"(flags) : "memory", "cc");
    if (unlock) unlock(0);
    return 0;
}

static int apply_kernel_allowlist_patch(int restore, uint32_t fw_version) {
    struct PatchRequest req;
    memset(&req, 0, sizeof(req));
    req.restore = restore;
    req.fw_version = fw_version;

    long ret = daemon_syscall(SYS_KEXEC, (long)patch_allowlist, (long)&req, 0);
    daemon_log(LOG_LEVEL_INFO, "DualSense BT Kernel Allowlist Patch (restore=%d, fw=0x%04X, dynamic=%d, detail=0x%X) = %ld",
               restore, fw_version, req.is_dynamic, req.detail_code, ret);

    if (req.n_vid_found > 0) {
        daemon_log(LOG_LEVEL_INFO, "[FW 0x%04X] AOB Scan detected %u VIDs and %u PIDs:", fw_version, req.n_vid_found, req.n_pid_found);
        for (uint32_t i = 0; i < req.n_vid_found && i < 8; ++i) {
            daemon_log(LOG_LEVEL_INFO, "  VID[%u] = 0x%06X", i, req.discovered_vids[i]);
        }
        for (uint32_t i = 0; i < req.n_pid_found && i < 8; ++i) {
            daemon_log(LOG_LEVEL_INFO, "  PID[%u] = 0x%06X", i, req.discovered_pids[i]);
        }
    }

    if (ret == 0 && req.is_dynamic && !restore) {
        daemon_log(LOG_LEVEL_INFO, "[FW 0x%04X] Successfully paired and patched %u Pairs (%u Offsets) for DualSense Wireless Pairing:",
                   fw_version, req.pair_count, req.pair_count * 2);
        for (uint32_t i = 0; i < req.pair_count; ++i) {
            daemon_log(LOG_LEVEL_INFO, "  Pair[%u]: VID=0x%06X, PID=0x%06X",
                       i, req.discovered_offsets[2 * i], req.discovered_offsets[2 * i + 1]);
        }
        daemon_log(LOG_LEVEL_INFO, "  Lock/Unlock: lock=0x%06X, unlock=0x%06X",
                   req.discovered_lock, req.discovered_unlock);
    }
    return (int)ret;
}

// -------------------------------------------------------------
// Output Report Capacity Patch (Universal Link Capacity)
// -------------------------------------------------------------
// In Orbis OS bthid, the Thrustmaster 044F:1000 allowlist entry initializes the per-link
// output and input report capacity (link + 0x1574) to 22 bytes.
// Raising *capacity to 78 bytes allows extended 78-byte 0x31 input and output reports.
// If capacity cannot be patched on unmapped firmwares, the controller remains safely
// in 10-byte 0x01 report mode where it operates cleanly without exceeding 22 bytes.

typedef struct {
    bool     resolved;
    uint64_t kbase;
    uint64_t g_bt_ctx_ptr;  // address of global SceBtDriver context pointer (&g_bt_ctx)
    uint64_t lock_fn;       // bt_sdio_lock
    uint64_t unlock_fn;     // bt_sdio_unlock
    uint64_t cmd_fn;        // SceBtDriver HCI command sender
    uint64_t fmt22_str;     // "22\0" format string in .rodata
    uint32_t ctx_votes;     // number of independent SceBtDriver anchors matching g_bt_ctx_ptr
} BtKernelSyms;

static BtKernelSyms s_bt_syms;

struct BtResolveRequest {
    BtKernelSyms syms;
    uint32_t     runner_up;
    int          rc;
};

struct BtResolveArgs {
    void*                    function;
    struct BtResolveRequest* request;
};

struct CapacityRequest {
    BtKernelSyms syms;
    uint64_t     address;
    uint32_t     restore;
    uint32_t     original;
};

struct BtTuneRequest {
    BtKernelSyms syms;
    uint64_t     address;
    uint32_t     enable_audio;
    uint32_t     out_conn_state;
    uint32_t     out_conn_policy_before;
    uint32_t     out_conn_policy_after;
    uint16_t     out_handle;
    uint16_t     out_l2cap_cid;
    uint32_t     out_l2cap_mtu;
    int          out_pkt_rc;
    int          out_lps_rc;
    int          out_sniff_rc;
    int          out_stage;
};

struct BtTuneArgs {
    void* function;
    struct BtTuneRequest* request;
};

struct CapacityArgs {
    void* function;
    struct CapacityRequest* request;
};

// Helpers: locate SceBtDriver's g_bt_ctx, bt_sdio_lock/unlock, HCI cmd_fn, `"22"` format string, and link entry
RING0_FN static uint64_t bt_find_ro_str(uint64_t ro_lo, uint64_t ro_hi, const char* needle) {
    if (!ro_lo || ro_hi <= ro_lo) return 0;
    uint64_t nlen = 0;
    while (needle[nlen]) nlen++;
    nlen++; // include NUL

    uint64_t len = ro_hi - ro_lo;
    if (len < nlen) return 0;
    const volatile uint8_t* p = (const volatile uint8_t*)ro_lo;
    for (uint64_t k = 0; k + nlen <= len; ++k) {
        if (p[k] != (uint8_t)needle[0]) continue;
        bool eq = true;
        for (uint64_t j = 1; j < nlen; ++j) {
            if (p[k + j] != (uint8_t)needle[j]) { eq = false; break; }
        }
        if (eq) return ro_lo + k;
    }
    return 0;
}

RING0_FN static uint64_t bt_find_lock_wrapper(uint64_t bt_lo, uint64_t bt_hi,
                                              uint64_t ro_lo, uint64_t ro_hi, const char* name) {
    uint64_t str = bt_find_ro_str(ro_lo, ro_hi, name);
    if (!str) return 0;
    uint64_t ref = 0;
    for (uint64_t a = bt_lo + 1; a + 6 <= bt_hi; ++a) {
        const volatile uint8_t* p = (const volatile uint8_t*)a;
        if (p[0] != 0x8D || (p[1] & 0xC7) != 0x05) continue;
        if ((p[-1] & 0xF0) != 0x40) continue;
        int32_t disp = *(const volatile int32_t*)(a + 2);
        if (a + 6 + (uint64_t)(int64_t)disp == str) { ref = a - 1; break; }
    }
    if (!ref) return 0;

    uint64_t helper = 0;
    for (uint64_t d = 0; d <= 0x80ULL && ref >= bt_lo + d; ++d) {
        uint64_t p = ref - d;
        if (*(const volatile uint32_t*)p == 0xE5894855U && ((p & 0xFULL) == 0)) {
            helper = p;
            break;
        }
    }
    if (!helper) return 0;

    uint64_t wstart = (helper > bt_lo + 0x60ULL) ? (helper - 0x60ULL) : bt_lo;
    for (uint64_t a = wstart; a + 5 <= helper; ++a) {
        if (*(const volatile uint8_t*)a != 0xE8) continue;
        int32_t disp = *(const volatile int32_t*)(a + 1);
        if (a + 5 + (uint64_t)(int64_t)disp == helper) {
            for (uint64_t d = 0; d <= 0x20ULL && a >= wstart + d; ++d) {
                uint64_t p = a - d;
                if (*(const volatile uint32_t*)p == 0xE5894855U && ((p & 0xFULL) == 0)) return p;
            }
        }
    }
    return 0;
}

RING0_FN static int find_bt_cmd_fn(uint64_t bt_lo, uint64_t bt_hi,
                                   uint64_t* out_cmd, uint64_t* out_fmt22, uint64_t* out_chit) {
    // 1. Find `mov $0x802f0b02, %r13d` (41 bd 02 0b 2f 80) inside cmd_fn
    uint64_t err_hit = 0;
    for (uint64_t a = bt_lo; a + 6 <= bt_hi; ++a) {
        const volatile uint8_t* p = (const volatile uint8_t*)a;
        if (p[0] == 0x41 && p[1] == 0xbd && p[2] == 0x02 &&
            p[3] == 0x0b && p[4] == 0x2f && p[5] == 0x80) {
            err_hit = a;
            break;
        }
    }
    if (!err_hit) return -1;

    uint64_t cmd_fn = 0;
    for (uint64_t d = 0; d <= 0xE0ULL && err_hit >= bt_lo + d; ++d) {
        uint64_t p = err_hit - d;
        if (*(const volatile uint32_t*)p == 0xE5894855U && ((p & 0xFULL) == 0)) {
            cmd_fn = p;
            break;
        }
    }
    if (!cmd_fn) return -2;

    // 2. Find `mov $0x40f, %esi; mov $0x3c18, %r8d` (or swapped) and nearby `lea "22"(%rip), %rdx`
    uint64_t c_hit = 0;
    for (uint64_t a = bt_lo; a + 11 <= bt_hi; ++a) {
        const volatile uint8_t* p = (const volatile uint8_t*)a;
        bool m1 = (p[0] == 0xbe && p[1] == 0x0f && p[2] == 0x04 && p[3] == 0x00 && p[4] == 0x00 &&
                   p[5] == 0x41 && p[6] == 0xb8 && p[7] == 0x18 && p[8] == 0x3c && p[9] == 0x00 && p[10] == 0x00);
        bool m2 = (p[0] == 0x41 && p[1] == 0xb8 && p[2] == 0x18 && p[3] == 0x3c && p[4] == 0x00 && p[5] == 0x00 &&
                   p[6] == 0xbe && p[7] == 0x0f && p[8] == 0x04 && p[9] == 0x00 && p[10] == 0x00);
        if (m1 || m2) { c_hit = a; break; }
    }
    if (!c_hit) return -3;

    uint64_t fmt = 0;
    for (uint64_t a = c_hit - 0x24ULL; a + 7 <= c_hit + 0x24ULL; ++a) {
        const volatile uint8_t* p = (const volatile uint8_t*)a;
        if (p[0] == 0x48 && p[1] == 0x8d && p[2] == 0x15) {
            int32_t disp = *(const volatile int32_t*)(a + 3);
            uint64_t cand = (a + 7) + (uint64_t)(int64_t)disp;
            if ((cand >> 48) == 0xFFFFU &&
                *(const volatile uint8_t*)cand == '2' &&
                *(const volatile uint8_t*)(cand + 1) == '2' &&
                *(const volatile uint8_t*)(cand + 2) == 0) {
                fmt = cand;
                break;
            }
        }
    }
    if (!fmt) return -4;

    *out_cmd = cmd_fn;
    *out_fmt22 = fmt;
    if (out_chit) *out_chit = c_hit;
    return 0;
}

RING0_FN static uint64_t bt_find_ctx_ptr(uint64_t s_lo, uint64_t s_hi,
                                         uint64_t rw_lo, uint64_t rw_hi,
                                         uint32_t* out_votes, uint32_t* out_runner_up) {
    uint64_t cands[128];
    uint32_t total[128];
    uint32_t nc = 0;
    for (int i = 0; i < 128; ++i) { cands[i] = 0; total[i] = 0; }

    for (uint64_t a = s_lo; a + 7 <= s_hi; ++a) {
        const volatile uint8_t* p = (const volatile uint8_t*)a;
        if ((p[0] == 0x48 || p[0] == 0x4C) && (p[1] == 0x8B || p[1] == 0x8D) && (p[2] & 0xC7) == 0x05) {
            int32_t disp = *(const volatile int32_t*)(a + 3);
            uint64_t cand = (a + 7) + (uint64_t)(int64_t)disp;
            if (cand >= rw_lo && cand + 8 <= rw_hi && (cand & 7ULL) == 0) {
                uint64_t val = *(const volatile uint64_t*)cand;
                // SceBtDriver allocates its ~100 KB context struct page-aligned on the kernel heap
                if ((val >> 48) == 0xFFFFULL && (val & 0xFFFULL) == 0) {
                    bool found = false;
                    for (uint32_t j = 0; j < nc; ++j) {
                        if (cands[j] == cand) { total[j]++; found = true; break; }
                    }
                    if (!found && nc < 128) {
                        cands[nc] = cand;
                        total[nc] = 1;
                        nc++;
                    }
                }
            }
        }
    }

    uint64_t best = 0;
    uint32_t best_votes = 0, second_votes = 0;
    for (uint32_t j = 0; j < nc; ++j) {
        if (total[j] > best_votes) {
            second_votes = best_votes;
            best_votes   = total[j];
            best         = cands[j];
        } else if (total[j] > second_votes) {
            second_votes = total[j];
        }
    }
    if (out_votes)     *out_votes     = best_votes;
    if (out_runner_up) *out_runner_up = second_votes;
    return best;
}

RING0_FN static int bt_resolve_kernel_syms_cb(void* thread, struct BtResolveArgs* args) {
    (void)thread;
    if (!args || !args->request) return 22;
    struct BtResolveRequest* req = args->request;

    uint32_t low, high;
    __asm__ volatile("rdmsr" : "=a"(low), "=d"(high) : "c"(0xC0000082));
    uint64_t base = (((uint64_t)high << 32) | low) - 0x1C0;
    if ((base >> 48) != 0xFFFF || (base & 0x3FFF)) { req->rc = -1; return 0; }

    uint64_t phoff = *(const volatile uint64_t*)(base + 0x20);
    uint16_t phent = *(const volatile uint16_t*)(base + 0x36);
    uint16_t phnum = *(const volatile uint16_t*)(base + 0x38);
    if (phoff != 0x40 || phent != 0x38 || phnum == 0 || phnum > 32) { req->rc = -2; return 0; }

    uint64_t rx_lo = 0, rx_hi = 0, ro_lo = 0, ro_hi = 0, rw_lo = 0, rw_hi = 0;
    for (uint16_t i = 0; i < phnum; ++i) {
        uint64_t ph     = base + phoff + (uint64_t)i * phent;
        uint32_t ptype  = *(const volatile uint32_t*)(ph);
        uint32_t pflags = *(const volatile uint32_t*)(ph + 4);
        uint64_t pva    = *(const volatile uint64_t*)(ph + 16);
        uint64_t pfsz   = *(const volatile uint64_t*)(ph + 32);
        uint64_t pmsz   = *(const volatile uint64_t*)(ph + 40);
        if (ptype != 1U || pva < base || pmsz > 0x10000000ULL) continue;
        if ((pflags & 1U) && !rx_lo) { rx_lo = pva; rx_hi = pva + pfsz; }
        if (!(pflags & 2U)) {
            if (!ro_lo || pva < ro_lo) ro_lo = pva;
            if (pva + pfsz > ro_hi) ro_hi = pva + pfsz;
        }
        if ((pflags & 2U)) {
            if (!rw_lo || pva < rw_lo) rw_lo = pva;
            if (pva + pmsz > rw_hi) rw_hi = pva + pmsz;
        }
    }
    if (!rx_lo || !ro_lo || !rw_lo) { req->rc = -3; return 0; }

    uint64_t bt_lo = base + 0x560000ULL;
    uint64_t bt_hi = base + 0x620000ULL;
    if (bt_lo < rx_lo) bt_lo = rx_lo;
    if (bt_hi > rx_hi) bt_hi = rx_hi;
    if (bt_hi <= bt_lo + 0x1000ULL) { req->rc = -4; return 0; }

    uint64_t lock_fn   = bt_find_lock_wrapper(bt_lo, bt_hi, ro_lo, ro_hi, "bt_sdio_lock");
    uint64_t unlock_fn = bt_find_lock_wrapper(bt_lo, bt_hi, ro_lo, ro_hi, "bt_sdio_unlock");
    uint64_t cmd_fn = 0, fmt22 = 0, c_hit = 0;
    find_bt_cmd_fn(bt_lo, bt_hi, &cmd_fn, &fmt22, &c_hit);

    // Scope g_bt_ctx scan tightly to SceBtDriver's own code range anchored by lock_fn / c_hit
    uint64_t s_lo = bt_lo, s_hi = bt_hi;
    if (lock_fn) {
        s_lo = lock_fn;
        s_hi = (c_hit && c_hit > lock_fn) ? (c_hit + 0x10000ULL) : (lock_fn + 0x30000ULL);
        if (s_hi > bt_hi) s_hi = bt_hi;
    }

    uint32_t ctx_votes = 0, runner_up = 0;
    uint64_t ctx_ptr = bt_find_ctx_ptr(s_lo, s_hi, rw_lo, rw_hi, &ctx_votes, &runner_up);
    if (ctx_votes < 16 || ctx_votes <= runner_up) {
        ctx_ptr = 0;
    }

    req->syms.kbase        = base;
    req->syms.g_bt_ctx_ptr = ctx_ptr;
    req->syms.lock_fn      = lock_fn;
    req->syms.unlock_fn    = unlock_fn;
    req->syms.cmd_fn       = cmd_fn;
    req->syms.fmt22_str    = fmt22;
    req->syms.ctx_votes    = ctx_votes;
    req->syms.resolved     = (ctx_ptr != 0);
    req->runner_up         = runner_up;
    req->rc = (ctx_ptr != 0) ? 0 : -5;
    return 0;
}

RING0_FN static uint8_t* bt_find_link_entry(uint64_t g_bt_ctx_ptr, uint64_t mac, uint8_t** out_ctx) {
    if (!g_bt_ctx_ptr || (g_bt_ctx_ptr >> 48) != 0xFFFFULL) return NULL;
    uint8_t* ctx = *(void* const volatile*)g_bt_ctx_ptr;
    if (!ctx || ((uint64_t)ctx >> 48) != 0xFFFFULL) return NULL;

    for (uint32_t offset = 0x42A8U; offset < 0x185A0U; offset += 0x1588U) {
        uint8_t* link = ctx + offset;
        if (*(const volatile uint64_t*)(link + 0x30) != mac) continue;
        uint8_t* device = *(void* const volatile*)(link + 0x638);
        if (!device || ((uint64_t)device >> 48) != 0xFFFFULL ||
            *(const volatile uint16_t*)(device + 0x28) != 0x054CU ||
            (*(const volatile uint16_t*)(device + 0x2A) != 0x0CE6U &&
             *(const volatile uint16_t*)(device + 0x2A) != 0x0DF2U)) {
            break;
        }
        if (out_ctx) *out_ctx = ctx;
        return link;
    }
    return NULL;
}

RING0_FN static int controller_capacity(void* thread, struct CapacityArgs* args) {
    (void)thread;
    uint32_t low, high;
    __asm__ volatile("rdmsr" : "=a"(low), "=d"(high) : "c"(0xC0000082));
    uint64_t base = (((uint64_t)high << 32) | low) - 0x1C0;
    if ((base >> 48) != 0xFFFF || (base & 0x3FFF) || !args || !args->request) return 22;

    struct CapacityRequest* r = args->request;
    if (!r->address || (r->address >> 48) || r->restore > 1 || !r->syms.g_bt_ctx_ptr) return 22;

    int (*lock)(void)   = (r->syms.lock_fn && r->syms.unlock_fn) ? (int (*)(void))r->syms.lock_fn : NULL;
    int (*unlock)(int)  = (r->syms.lock_fn && r->syms.unlock_fn) ? (int (*)(int))r->syms.unlock_fn : NULL;

    uint64_t flags = 0;
    if (lock) {
        int lrc = lock();
        if (lrc) return lrc;
    } else {
        __asm__ volatile("pushfq; popq %0; cli" : "=r"(flags) :: "memory");
    }

    int rc = 2; // Link not found
    uint8_t* link = bt_find_link_entry(r->syms.g_bt_ctx_ptr, r->address, NULL);
    if (link) {
        volatile uint32_t* capacity = (volatile uint32_t*)(link + 0x1574);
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
            *capacity = 547;
            rc = 0;
        }
    }

    if (unlock) {
        unlock(0);
    } else {
        __asm__ volatile("pushq %0; popfq" :: "r"(flags) : "memory", "cc");
    }
    return rc;
}

RING0_FN static int bt_tune_link_cb(void* thread, struct BtTuneArgs* args) {
    (void)thread;
    if (!args || !args->request) return 22;

    struct BtTuneRequest* r = args->request;
    if (!r->address || (r->address >> 48)) return 22;

    if (!r->syms.g_bt_ctx_ptr || !r->syms.lock_fn || !r->syms.unlock_fn ||
        !r->syms.cmd_fn || !r->syms.fmt22_str) {
        r->out_stage = -10;
        return 0;
    }

    int (*lock)(void)   = (int (*)(void))r->syms.lock_fn;
    int (*unlock)(int)  = (int (*)(int))r->syms.unlock_fn;
    int (*cmd)(void*, unsigned, const char*, ...) = (int (*)(void*, unsigned, const char*, ...))r->syms.cmd_fn;

    int lrc = lock();
    if (lrc) { r->out_stage = -20; return lrc; }

    uint8_t* context = NULL;
    uint8_t* link = bt_find_link_entry(r->syms.g_bt_ctx_ptr, r->address, &context);
    if (link && context) {
        r->out_conn_state         = *(const volatile uint32_t*)(link + 0x1560);
        r->out_conn_policy_before = *(const volatile uint32_t*)(link + 0x1564);
        r->out_conn_policy_after  = r->out_conn_policy_before;
        r->out_handle             = *(const volatile uint16_t*)(link + 0x48);
        for (uint32_t ch = 0x650; ch < 0xad0; ch += 0x90) {
            if (*(const volatile uint16_t*)(link + ch + 0x3c) == 0x0013) {
                r->out_l2cap_cid = *(const volatile uint16_t*)(link + ch + 0x40);
                r->out_l2cap_mtu = *(const volatile uint32_t*)(link + ch + 0x0c);
                break;
            }
        }
        if (r->out_handle != 0) {
            const char* fmt22 = (const char*)r->syms.fmt22_str;
            const char* fmt2  = fmt22 + 1; // "2\0"
            if (r->enable_audio) {
                // Sony PS5 exact audio link tuning: 0x3C18 (3-slot 2-DH3/3-DH3 <= 552B, forbids 5-slot)
                // + 0x080D=0x0000 (disable Role Switch, Hold, Sniff, Park) + exit Sniff
                r->out_pkt_rc = cmd(context, 0x040FU, fmt22, (unsigned)r->out_handle, 0x3C18U);
                if (r->out_pkt_rc >= 0) {
                    *(volatile uint32_t*)(link + 0x1564) = 0x3C18U;
                    r->out_conn_policy_after = 0x3C18U;
                }
                r->out_lps_rc   = cmd(context, 0x080DU, fmt22, (unsigned)r->out_handle, 0x0000U);
                r->out_sniff_rc = cmd(context, 0x0804U, fmt2,  (unsigned)r->out_handle);
            } else {
                // Restore standard PS4 packet types (0x3318) + re-enable Sniff power-save mode
                r->out_pkt_rc = cmd(context, 0x040FU, fmt22, (unsigned)r->out_handle, 0x3318U);
                if (r->out_pkt_rc >= 0) {
                    *(volatile uint32_t*)(link + 0x1564) = 0x3318U;
                    r->out_conn_policy_after = 0x3318U;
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

static void bt_resolve_kernel_syms_once(void) {
    if (s_bt_syms.resolved) return;
    struct BtResolveRequest req;
    memset(&req, 0, sizeof(req));
    long rc = daemon_syscall(SYS_KEXEC, (long)bt_resolve_kernel_syms_cb, (long)&req, 0);
    if (rc == 0 && req.rc == 0 && req.syms.resolved) {
        s_bt_syms = req.syms;
        uint64_t b = s_bt_syms.kbase;
        daemon_log(LOG_LEVEL_INFO,
                   "DualSense BT: kernel syms resolved (ctx=+0x%llX[%u vs %u] lock=+0x%llX unlock=+0x%llX cmd=+0x%llX fmt22=+0x%llX)",
                   (unsigned long long)(s_bt_syms.g_bt_ctx_ptr - b),
                   s_bt_syms.ctx_votes, req.runner_up,
                   (unsigned long long)(s_bt_syms.lock_fn   ? s_bt_syms.lock_fn   - b : 0),
                   (unsigned long long)(s_bt_syms.unlock_fn ? s_bt_syms.unlock_fn - b : 0),
                   (unsigned long long)(s_bt_syms.cmd_fn    ? s_bt_syms.cmd_fn    - b : 0),
                   (unsigned long long)(s_bt_syms.fmt22_str ? s_bt_syms.fmt22_str - b : 0));
    } else {
        daemon_log(LOG_LEVEL_WARN, "DualSense BT: kernel sym resolve failed (ret=%ld rc=%d votes=%u runner_up=%u)",
                   rc, req.rc, req.syms.ctx_votes, req.runner_up);
    }
}

static void bt_set_audio_link_mode_internal(BtDevice *dev, bool audio_active) {
    if (!dev || !dev->address) return;
    if (!s_bt_syms.resolved) bt_resolve_kernel_syms_once();

    struct BtTuneRequest treq;
    memset(&treq, 0, sizeof(treq));
    treq.syms         = s_bt_syms;
    treq.address      = dev->address;
    treq.enable_audio = audio_active ? 1U : 0U;
    long trc = daemon_syscall(SYS_KEXEC, (long)bt_tune_link_cb, (long)&treq, 0);
    daemon_log(LOG_LEVEL_INFO,
               "DualSense BT link mode (%s, rc=%ld stage=%d): policy=0x%X->0x%X hdl=0x%X mtu=%u pkt=%d lps=%d sniff=%d",
               audio_active ? "AUDIO" : "POWER_SAVE",
               trc, treq.out_stage,
               treq.out_conn_policy_before, treq.out_conn_policy_after,
               (unsigned)treq.out_handle, treq.out_l2cap_mtu,
               treq.out_pkt_rc, treq.out_lps_rc, treq.out_sniff_rc);
}

static int apply_controller_capacity(BtDevice* dev, int restore) {
    if (!dev || !dev->address) return -1;
    if (!s_bt_syms.resolved) bt_resolve_kernel_syms_once();
    if (!s_bt_syms.resolved) return -2;

    struct CapacityRequest req = {
        .syms = s_bt_syms,
        .address = dev->address,
        .restore = restore ? 1U : 0U,
        .original = restore ? dev->original_capacity : 0U
    };
    long rc = daemon_syscall(SYS_KEXEC, (long)controller_capacity, (long)&req, 0);
    if (rc == 0) {
        if (!restore) {
            if ((req.original != 78 && req.original != 398 && req.original != 547) || dev->original_capacity == 0) {
                dev->original_capacity = (req.original == 398 || req.original == 547) ? 22U : req.original;
            }
            dev->capacity_patched = true;
        } else {
            dev->capacity_patched = false;
        }
    }
    return (int)rc;
}

// -------------------------------------------------------------
// Helper Routines for IMU Calibration & Motion Processing
// -------------------------------------------------------------

static inline int16_t read_signed_le16(const uint8_t *data) {
    return (int16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

static int dualsense_calibration_bluetooth(const uint8_t *report, size_t length, DualSenseCalibration *calibration) {
    if (!report || !calibration || length != 41 || report[0] != 5) return -1;
    uint32_t crc = bt_calc_crc32(0xA3, report, 37);
    uint32_t expected = (uint32_t)report[37] | ((uint32_t)report[38] << 8) |
                        ((uint32_t)report[39] << 16) | ((uint32_t)report[40] << 24);
    if (crc != expected) return -2;

    int speed = (int)read_signed_le16(report + 19) + (int)read_signed_le16(report + 21);
    if (speed <= 0 || speed > 10000) return -3;

    DualSenseCalibration result;
    for (unsigned i = 0; i < 3; ++i) {
        int bias = read_signed_le16(report + 1 + i * 2);
        int plus = (int)read_signed_le16(report + 7 + i * 4) - bias;
        int minus = (int)read_signed_le16(report + 9 + i * 4) - bias;
        int denominator = (plus < 0 ? -plus : plus) + (minus < 0 ? -minus : minus);
        int accel_plus = read_signed_le16(report + 23 + i * 4);
        int accel_minus = read_signed_le16(report + 25 + i * 4);
        int range = accel_plus - accel_minus;
        if (!denominator || range <= 0) return -3;
        result.gyro_scale[i] = (float)speed * 0.01745329252f / (float)denominator;
        result.gyro_bias[i] = (float)bias;
        result.accel_scale[i] = 2.0f / (float)range;
        result.accel_bias[i] = (float)accel_plus - (float)range / 2.0f;
    }
    *calibration = result;
    return 0;
}

static inline float root_positive(float value) {
    if (value <= 0.0f) return 0.0f;
    float result = value > 1.0f ? value : 1.0f;
    for (unsigned i = 0; i < 12; ++i) {
        result = (result + value / result) * 0.5f;
    }
    return result;
}

static void extended_sample(BtDevice* dev, OrbisPadData* ds4, const uint8_t* report, float dt) {
    if (!dev) return;
    const uint8_t* data = report + 2;

    // 1. Touchpad Multitouch (2 contact points)
    // Points start at data[32] (report[34])
    memset(&ds4->touch, 0, sizeof(ds4->touch));
    uint8_t contacts = 0;
    for (unsigned i = 0; i < 2; ++i) {
        const uint8_t* point = data + 32 + (i * 4);
        bool active = !(point[0] & 0x80);
        if (!active) continue;

        uint8_t id = point[0] & 0x7F;
        uint16_t raw_x = (uint16_t)point[1] | (((uint16_t)(point[2] & 0x0F)) << 8);
        uint16_t raw_y = (uint16_t)(point[2] >> 4) | (((uint16_t)point[3]) << 4);

        uint16_t x = (raw_x < 1920) ? raw_x : 1919;
        // DualSense resolution is 1920x1080. DualShock 4 is 1920x942.
        uint16_t y = (raw_y < 1080) ? (uint16_t)(((uint32_t)raw_y * 942ULL) / 1080ULL) : 941;

        ds4->touch.touch[contacts].x = x;
        ds4->touch.touch[contacts].y = y;
        ds4->touch.touch[contacts].finger = id;
        contacts++;
    }
    ds4->touch.fingers = contacts;

    // 2. Gyroscope and Accelerometer (16-bit signed LE)
    int16_t raw_gyro[3];
    int16_t raw_accel[3];
    for (unsigned i = 0; i < 3; ++i) {
        raw_gyro[i]  = (int16_t)((uint16_t)data[15 + i * 2] | ((uint16_t)data[16 + i * 2] << 8));
        raw_accel[i] = (int16_t)((uint16_t)data[21 + i * 2] | ((uint16_t)data[22 + i * 2] << 8));
    }

    float omega[3];
    // In Sony ScePadData layout:
    // - offset 0x20 ('vel')   = acceleration in g (accelerometer)
    // - offset 0x2C ('acell') = angularVelocity in rad/s (gyroscope)
    ds4->acell.x = ((float)raw_gyro[0] - dev->calibration.gyro_bias[0]) * dev->calibration.gyro_scale[0];
    ds4->acell.y = ((float)raw_gyro[1] - dev->calibration.gyro_bias[1]) * dev->calibration.gyro_scale[1];
    ds4->acell.z = ((float)raw_gyro[2] - dev->calibration.gyro_bias[2]) * dev->calibration.gyro_scale[2];
    omega[0] = ds4->acell.x;
    omega[1] = ds4->acell.y;
    omega[2] = ds4->acell.z;

    // Acceleration in g (Sony offset 0x20, OpenOrbis 'vel')
    ds4->vel.x = ((float)raw_accel[0] - dev->calibration.accel_bias[0]) * dev->calibration.accel_scale[0];
    ds4->vel.y = ((float)raw_accel[1] - dev->calibration.accel_bias[1]) * dev->calibration.accel_scale[1];
    ds4->vel.z = ((float)raw_accel[2] - dev->calibration.accel_bias[2]) * dev->calibration.accel_scale[2];

    // 3. 3D Orientation Quaternion Integration (Diram1x complementary filter)
    if (dt > 0.0f && dt <= 0.1f) {
        float x = dev->orientation[0];
        float y = dev->orientation[1];
        float z = dev->orientation[2];
        float w = dev->orientation[3];

        float magnitude = root_positive(ds4->vel.x * ds4->vel.x +
                                        ds4->vel.y * ds4->vel.y +
                                        ds4->vel.z * ds4->vel.z);
        if (magnitude > 0.8f && magnitude < 1.2f) {
            float ax = ds4->vel.x / magnitude;
            float ay = ds4->vel.y / magnitude;
            float az = ds4->vel.z / magnitude;
            float gx = 2.0f * (x * y + w * z);
            float gy = 1.0f - 2.0f * (x * x + z * z);
            float gz = 2.0f * (y * z - w * x);
            omega[0] += 2.0f * (ay * gz - az * gy);
            omega[1] += 2.0f * (az * gx - ax * gz);
            omega[2] += 2.0f * (ax * gy - ay * gx);
        }

        float half = dt * 0.5f;
        dev->orientation[0] += ( w * omega[0] + y * omega[2] - z * omega[1]) * half;
        dev->orientation[1] += ( w * omega[1] + z * omega[0] - x * omega[2]) * half;
        dev->orientation[2] += ( w * omega[2] + x * omega[1] - y * omega[0]) * half;
        dev->orientation[3] += (-x * omega[0] - y * omega[1] - z * omega[2]) * half;

        float norm = dev->orientation[0] * dev->orientation[0] +
                     dev->orientation[1] * dev->orientation[1] +
                     dev->orientation[2] * dev->orientation[2] +
                     dev->orientation[3] * dev->orientation[3];
        norm = root_positive(norm);
        if (norm > 0.0001f) {
            dev->orientation[0] /= norm;
            dev->orientation[1] /= norm;
            dev->orientation[2] /= norm;
            dev->orientation[3] /= norm;
        }
    }

    ds4->quat.x = dev->orientation[0];
    ds4->quat.y = dev->orientation[1];
    ds4->quat.z = dev->orientation[2];
    ds4->quat.w = dev->orientation[3];
}

// -------------------------------------------------------------
// Bluetooth Report 0x31 / 0x01 Decoder
// -------------------------------------------------------------

static void decode_dualsense_bt_report(BtDevice* dev, const uint8_t* report, size_t length) {
    static const uint32_t dpad_map[9] = {
        DS4_BUTTON_DPAD_UP,
        DS4_BUTTON_DPAD_UP | DS4_BUTTON_DPAD_RIGHT,
        DS4_BUTTON_DPAD_RIGHT,
        DS4_BUTTON_DPAD_DOWN | DS4_BUTTON_DPAD_RIGHT,
        DS4_BUTTON_DPAD_DOWN,
        DS4_BUTTON_DPAD_DOWN | DS4_BUTTON_DPAD_LEFT,
        DS4_BUTTON_DPAD_LEFT,
        DS4_BUTTON_DPAD_UP | DS4_BUTTON_DPAD_LEFT,
        0
    };

    if (!dev || !report) return;

    uint8_t simple[10] = {0};
    const uint8_t* data = NULL;

    if ((length == 10 || length == 9) && report[0] == 0x01) {
        // Remap simple report to match 78-byte payload indices (Diram1x logic)
        for (unsigned i = 0; i < 4; ++i) simple[i] = report[i + 1];
        if (length == 10) {
            simple[4] = report[8];       // L2 analog trigger
            simple[5] = report[9];       // R2 analog trigger
        } else {
            simple[4] = (report[6] & 0x04) ? 255 : 0; // L2 digital trigger fallback
            simple[5] = (report[6] & 0x08) ? 255 : 0; // R2 digital trigger fallback
        }
        simple[7] = report[5];       // D-Pad + Face buttons
        simple[8] = report[6];       // Bumpers, triggers, options, L3, R3
        simple[9] = report[7] & 3;   // PS and touchpad buttons
        data = simple;
        dev->extended_mode = false;
    } else if (length == 78 && report[0] == 0x31) {
        // Extended 78-byte Bluetooth report with CRC32
        uint32_t expected_crc = (uint32_t)report[74] |
                                ((uint32_t)report[75] << 8) |
                                ((uint32_t)report[76] << 16) |
                                ((uint32_t)report[77] << 24);
        uint32_t computed_crc = bt_calc_crc32(0xA1, report, 74);
        if (computed_crc != expected_crc) {
            if (dev->decode_drops < 5 || (dev->decode_drops % 250 == 0)) {
                daemon_log(LOG_LEVEL_WARN, "DualSense BT (0x%llX): CRC mismatch on 0x31 (calc=0x%08X, exp=0x%08X, drops=%u)",
                           (unsigned long long)dev->address, computed_crc, expected_crc, dev->decode_drops);
            }
            dev->decode_drops++;
            dev->rx_crc++;
            return; // CRC mismatch: corrupted Bluetooth packet
        }
        data = report + 2; // Data payload begins at offset 2
        if (!dev->extended_mode) {
            dev->extended_mode = true;
        }
    } else {
        if (dev->decode_drops < 5 || (dev->decode_drops % 250 == 0)) {
            daemon_log(LOG_LEVEL_WARN, "DualSense BT (0x%llX): unexpected packet (len=%zu, id=0x%02X, drops=%u)",
                       (unsigned long long)dev->address, length, report[0], dev->decode_drops);
        }
        dev->decode_drops++;
        return;
    }

    if (!data) return;

    unsigned direction = data[7] & 0x0F;
    if (direction > 8) {
        if (dev->decode_drops < 5 || (dev->decode_drops % 250 == 0)) {
            daemon_log(LOG_LEVEL_WARN, "DualSense BT (0x%llX): invalid dpad direction=%u (drops=%u)",
                       (unsigned long long)dev->address, direction, dev->decode_drops);
        }
        dev->decode_drops++;
        return;
    }

    if (!dev->connected) {
        if (vpad_slot_open_dev(VPAD_SOURCE_BT, dev->address, &dev->vpad_slot) != 0 || dev->vpad_slot < 0) {
            daemon_log(LOG_LEVEL_WARN, "DualSense BT 0x%llX: no virtual pad slot available",
                       (unsigned long long)dev->address);
            dev->vpad_slot = -1;
            return;
        }
        uint64_t conn_us = daemon_sys_time_us();
        dev->connected = true;
        dev->last_calibration_attempt = conn_us;
        dev->last_active_time = conn_us;
        int slot_num = vpad_get_assigned_slot_num(dev->vpad_slot);
        daemon_notify("DualSense Connected (Player %d)", slot_num);
        daemon_log(LOG_LEVEL_INFO, "controller_connected: DualSense BT 0x%llX (Slot %d, Player %d)",
                   (unsigned long long)dev->address, dev->vpad_slot, slot_num);

        int cap_rc = apply_controller_capacity(dev, 0);
        if (cap_rc == 0) {
            daemon_log(LOG_LEVEL_INFO, "DualSense BT (0x%llX): kernel link capacity patched to 547 bytes (orig=%u)",
                       (unsigned long long)dev->address, dev->original_capacity);
            bt_tx_wake();
        } else {
            daemon_log(LOG_LEVEL_INFO, "DualSense BT (0x%llX): kernel link capacity patch unavailable (rc=%d), 10-byte mode",
                       (unsigned long long)dev->address, cap_rc);
        }
    }

    uint64_t now_us = daemon_sys_time_us();
    dev->last_input_time = now_us;

    OrbisPadData ds4;
    memset(&ds4, 0, sizeof(ds4));

    // Analog Sticks (pure 1:1 raw passthrough)
    uint8_t lx = data[0];
    uint8_t ly = data[1];
    uint8_t rx = data[2];
    uint8_t ry = data[3];
    ds4.leftStick.x  = lx;
    ds4.leftStick.y  = ly;
    ds4.rightStick.x = rx;
    ds4.rightStick.y = ry;

    // Analog Triggers (pure 1:1 raw passthrough)
    ds4.analogButtons.l2 = data[4];
    ds4.analogButtons.r2 = data[5];

    // D-Pad
    ds4.buttons = dpad_map[direction];

    // Face Buttons
    if (data[7] & 0x10) ds4.buttons |= DS4_BUTTON_SQUARE;
    if (data[7] & 0x20) ds4.buttons |= DS4_BUTTON_CROSS;
    if (data[7] & 0x40) ds4.buttons |= DS4_BUTTON_CIRCLE;
    if (data[7] & 0x80) ds4.buttons |= DS4_BUTTON_TRIANGLE;

    // Bumpers, Triggers, Create/Options, Stick Clicks (pure 1:1 hardware bits)
    if (data[8] & 0x01) ds4.buttons |= DS4_BUTTON_L1;
    if (data[8] & 0x02) ds4.buttons |= DS4_BUTTON_R1;
    if (data[8] & 0x04) ds4.buttons |= DS4_BUTTON_L2;
    if (data[8] & 0x08) ds4.buttons |= DS4_BUTTON_R2;
    if (data[8] & 0x10) ds4.buttons |= DS4_BUTTON_SHARE;   // Create
    if (data[8] & 0x20) ds4.buttons |= DS4_BUTTON_OPTIONS; // Options
    if (data[8] & 0x40) ds4.buttons |= DS4_BUTTON_L3;
    if (data[8] & 0x80) ds4.buttons |= DS4_BUTTON_R3;

    // System Buttons (pure 1:1 native passthrough)
    if (data[9] & 0x01) ds4.buttons |= DS4_BUTTON_PS;
    if (data[9] & 0x02) ds4.buttons |= DS4_BUTTON_TOUCHPAD;

    // Sony PS5/PS4 0xBC0E50 exact user-activity detection for native idle auto power-off:
    // any button (includes digital L2/R2) OR |stick - 128| > 32 (0x20) OR active touchpad touch
    int dlx = (int)lx - 128; if (dlx < 0) dlx = -dlx;
    int dly = (int)ly - 128; if (dly < 0) dly = -dly;
    int drx = (int)rx - 128; if (drx < 0) drx = -drx;
    int dry = (int)ry - 128; if (dry < 0) dry = -dry;
    if (ds4.buttons != 0 || dlx > 32 || dly > 32 || drx > 32 || dry > 32) {
        dev->last_active_time = now_us;
    }

    ds4.connected = 1;
    ds4.timestamp = dev->last_input_time;

    if (length == 78) {
        // DualSense-side RX telemetry: arrival gap, sequence misses, and 3 MHz sensor_timestamp drift
        uint8_t seq = data[6];
        uint32_t ds_ts = (uint32_t)data[27] | ((uint32_t)data[28] << 8) |
                         ((uint32_t)data[29] << 16) | ((uint32_t)data[30] << 24);
        dev->rx_pkts++;
        if (dev->rx_has_prev) {
            if (now_us > dev->rx_prev_host_us) {
                uint32_t g = (uint32_t)(now_us - dev->rx_prev_host_us);
                if (g > dev->rx_gap_max_us) dev->rx_gap_max_us = g;
            }
            if (dev->rx_has_ts) {
                uint32_t dg = (uint32_t)(ds_ts - dev->rx_ts_last) / 3U; // 3 MHz -> us
                if (dg < 2000000U && dg > dev->rx_ds_gap_max_us) dev->rx_ds_gap_max_us = dg;
            }
            uint8_t dseq = (uint8_t)(seq - dev->rx_prev_seq);
            if (dseq == 0) {
                dev->rx_dup++;
            } else if (dseq > 1) {
                dev->rx_miss += (uint32_t)(dseq - 1);
            }
        }
        dev->rx_prev_host_us = now_us;
        dev->rx_prev_seq     = seq;
        dev->rx_has_prev     = true;
        if (!dev->rx_has_ts) {
            dev->rx_ts_first      = ds_ts;
            dev->rx_host_first_us = now_us;
            dev->rx_has_ts        = true;
        }
        dev->rx_ts_last      = ds_ts;
        dev->rx_host_last_us = now_us;

        // Battery status & level from report 0x31 (data[52])
        uint8_t raw_battery = data[52] & 0x0F;
        uint8_t battery_status = (data[52] >> 4) & 0x0F;
        uint8_t battery_pct = (battery_status == 2) ? 100 : (raw_battery < 10 ? (raw_battery * 10 + 5) : 100);

        if (!dev->jack_seen_init || dev->jack_state != data[53]) {
            dev->jack_seen_init = true;
            dev->jack_state = data[53];
            daemon_log(LOG_LEVEL_INFO, "DualSense BT (0x%llX): 3.5mm jack_state=0x%02X (hp=%d mic=%d mute=%d)",
                       (unsigned long long)dev->address, dev->jack_state,
                       (dev->jack_state & 0x01) ? 1 : 0,
                       (dev->jack_state & 0x02) ? 1 : 0,
                       (dev->jack_state & 0x04) ? 1 : 0);
        }
        if (dev->vpad_slot >= 0) {
            uint8_t ps4_charge_status = (battery_status <= 2) ? battery_status : 5;
            vpad_set_battery_slot(dev->vpad_slot, ps4_charge_status, battery_pct);
        }

        float dt = 0.0f;
        if (dev->last_motion_time > 0 && dev->last_input_time > dev->last_motion_time) {
            dt = (float)(dev->last_input_time - dev->last_motion_time) / 1000000.0f;
        }
        dev->last_motion_time = dev->last_input_time;

        extended_sample(dev, &ds4, report, dt);
        if (ds4.touch.fingers > 0) {
            dev->last_active_time = now_us;
        }
    } else {
        ds4.quat.w = 1.0f;
    }

    // Send translated controller packet to Virtual DualShock 4
    if (dev->vpad_slot >= 0) {
        vpad_send_data_slot(dev->vpad_slot, &ds4);
    }
}

static void bt_check_timeouts(void) {
    uint64_t now = daemon_sys_time_us();
    uint64_t idle_limit_us = bt_get_effective_idle_timeout_us();

    for (int i = 0; i < BT_MAX_DEVICES; ++i) {
        BtDevice *dev = &s_devices[i];
        if (!dev->address) continue;

        // Clear expired post-disconnect cooldown entry
        if (dev->disconnect_until != 0) {
            if (now >= dev->disconnect_until) {
                bt_device_init_entry(dev);
            }
            continue;
        }

        // 1. Link-loss silence timeout (3s in 250 Hz extended mode, 30s in 10-byte basic mode)
        uint64_t silence_limit = dev->extended_mode ? BT_EXTENDED_TIMEOUT_US : BT_BASIC_TIMEOUT_US;
        if (now - dev->last_input_time > silence_limit) {
            int player = dev->vpad_slot >= 0 ? vpad_get_assigned_slot_num(dev->vpad_slot) : 1;
            daemon_log(LOG_LEVEL_INFO,
                       "controller_disconnected: DualSense BT 0x%llX silent %llu ms, closing Slot %d",
                       (unsigned long long)dev->address,
                       (unsigned long long)((now - dev->last_input_time) / 1000ULL),
                       dev->vpad_slot);
            bt_dev_release(dev, false);
            daemon_notify("DualSense (Player %d) Disconnected", player);
            continue;
        }

        // 2. Native PS4 idle auto power-off (matches Settings > Power Save > Controller Off)
        if (dev->connected && idle_limit_us > 0 && dev->last_active_time > 0 &&
            (now - dev->last_active_time >= idle_limit_us)) {
            bt_disconnect_device(dev, "idle auto power-off");
            continue;
        }
    }
}

// -------------------------------------------------------------
// Shared Input Report Dispatch & Non-Blocking Polling (250 Hz)
// -------------------------------------------------------------

static void bt_handle_input_packet(BtDevice *dev, const uint8_t *report, long result,
                                   const char *src_tag, uint32_t *drop_counter) {
    if (result == 43 && report[0] == 41 && report[2] == 5) {
        int rc = dualsense_calibration_bluetooth(report + 2, 41, &dev->calibration);
        if (rc == 0) {
            dev->calibration_valid = true;
            daemon_log(LOG_LEVEL_INFO, "DualSense BT (0x%llX): factory calibration loaded",
                       (unsigned long long)dev->address);
        } else {
            daemon_log(LOG_LEVEL_WARN, "DualSense BT (0x%llX): calibration decode failed (rc=%d)",
                       (unsigned long long)dev->address, rc);
        }
        return;
    }

    if (result >= 2 && result <= 80 && report[0] + 2 == result &&
        (report[1] == 0x1F || report[2] == 0x01 || report[2] == 0x31)) {
        dev->reports_seen++;
        if (dev->reports_seen <= 5) {
            daemon_log(LOG_LEVEL_INFO, "DualSense BT (0x%llX): input packet #%u (res=%ld, id=0x%02X, len=%zu)",
                       (unsigned long long)dev->address, dev->reports_seen, result,
                       (report + 2)[0], (size_t)(result - 2));
        }
        decode_dualsense_bt_report(dev, report + 2, (size_t)(result - 2));
        return;
    }

    if (*drop_counter < 5 || (*drop_counter % 500 == 0)) {
        daemon_log(LOG_LEVEL_INFO, "DualSense BT (0x%llX): %s packet skipped (res=%ld, rep[0]=%u, rep[1]=0x%02X, rep[2]=0x%02X)",
                   (unsigned long long)dev->address, src_tag, result,
                   (unsigned)report[0], report[1], report[2]);
    }
    (*drop_counter)++;
}

static void bt_flush_pending_audio_log(void);

bool bt_driver_stop_watch_active(void) {
    return s_stop_watch_ok;
}

void bt_driver_wait_and_poll(int timeout_ms, bool *out_stop_changed) {
    if (out_stop_changed) *out_stop_changed = false;
    if (!s_bt_running || s_bt_fd < 0 || s_bt_queue < 0) return;

    struct {
        long seconds;
        long nanoseconds;
    } timeout;
    if (timeout_ms < 0) timeout_ms = 0;
    timeout.seconds     = timeout_ms / 1000;
    timeout.nanoseconds = (long)(timeout_ms % 1000) * 1000000L;

    struct {
        uint64_t ident;
        short    filter;
        uint16_t flags;
        uint32_t fflags;
        long     data;
        void*    udata;
    } events[4];

    static uint32_t s_kevent_drop_cnt = 0;

    long ready = daemon_sys_call6(SYS_KEVENT, s_bt_queue, 0, 0, (long)events, 4, (long)&timeout);

    bool bt_readable = false;
    for (long e = 0; e < ready; ++e) {
        if (events[e].filter == KQ_EVFILT_VNODE) {
            if (out_stop_changed) *out_stop_changed = true;
        } else if (events[e].filter == KQ_EVFILT_READ && events[e].ident == (uint64_t)s_bt_fd) {
            bt_readable = true;
        }
    }

    if (bt_readable) {
        uint8_t buffer[256];
        long count = daemon_sys_read(s_bt_fd, buffer, sizeof(buffer));
        if (count > 0 && count <= (long)sizeof(buffer)) {
            for (long pos = 0; pos + 16 <= count; pos += 16) {
                uint8_t ev_type = buffer[pos];
                if (ev_type < 0x18 || ev_type > 0x20) continue;

                uint64_t address = 0;
                for (unsigned i = 0; i < 8; ++i) {
                    address |= ((uint64_t)buffer[pos + 8 + i]) << (8 * i);
                }

                if (ev_type == 0x19) {
                    // Instant kernel Bluetooth disconnect event (verified in 13.52 libSceBluetoothHid.sprx)
                    BtDevice *existing = bt_dev_find(address);
                    if (existing && existing->disconnect_until == 0) {
                        int player = existing->vpad_slot >= 0 ? vpad_get_assigned_slot_num(existing->vpad_slot) : 1;
                        daemon_log(LOG_LEVEL_INFO, "DualSense BT (0x%llX): instant disconnect event (0x19), closing Slot %d",
                                   (unsigned long long)address, existing->vpad_slot);
                        bt_dev_release(existing, false);
                        daemon_notify("DualSense (Player %d) Disconnected", player);
                    }
                    continue;
                }

                if (ev_type == 0x18) {
                    BtDevice *existing = bt_dev_find(address);
                    if (existing && existing->disconnect_until == 0) {
                        existing->calibration_attempts = 0;
                        existing->calibration_valid = false;
                        existing->extended_mode = false;
                        existing->init_fade_step = 0;
                        existing->applied_initial_leds = false;
                        existing->capacity_patched = false;
                        existing->output_errors = 0;
                        existing->output_unsupported = false;
                        existing->want_audio = false;
                        existing->jack_reported = false;
                        existing->jack_seen_init = false;
                        existing->out_has_base = false;
                        existing->pending_dirty = 0;
                    }
                    continue;
                }

                // Sony PS4 libSceBluetoothHid.sprx (0x17b5..0x1829) exact event dispatch:
                // Only fetch 0x80206233 ONCE on 0x1F (interrupt input) or 0x1B/0x1C with status 0x80.
                // Never fetch on 0x1A/0x1D/0x1E/0x20 (TX-complete) and never loop-drain 8x.
                bool should_read = (ev_type == 0x1F) ||
                                   ((ev_type == 0x1B || ev_type == 0x1C) && buffer[pos + 1] == 0x80);
                if (!should_read) continue;

                uint8_t report[80];
                memset(report, 0, sizeof(report));
                struct {
                    uint64_t address;
                    void*    buffer;
                    uint64_t capacity;
                    uint64_t reserved;
                } req = { address, report, sizeof(report), 0 };

                long result = daemon_syscall(SYS_IOCTL, s_bt_fd, 0x80206233UL, (long)&req);
                if (result <= 0 || result > (long)sizeof(report)) continue;

                BtDevice* dev = bt_dev_acquire(address);
                if (!dev) continue;

                bt_handle_input_packet(dev, report, result, "kevent", &s_kevent_drop_cnt);
            }
        }
    }

    bt_flush_pending_audio_log();
    bt_check_timeouts();

    uint64_t now_us = daemon_sys_time_us();
    for (int i = 0; i < BT_MAX_DEVICES; ++i) {
        BtDevice *dev = &s_devices[i];

        // Request factory IMU (gyro/accel) calibration (Feature Report 0x05) once after init
        if (dev->connected && dev->address && dev->capacity_patched && dev->applied_initial_leds &&
            !dev->calibration_valid && dev->calibration_attempts < 3 &&
            (now_us - dev->last_calibration_attempt >= 250000ULL)) {
            dev->last_calibration_attempt = now_us;
            dev->calibration_attempts++;
            struct {
                uint64_t address;
                uint8_t  report_id;
                uint8_t  reserved[7];
            } freq;
            memset(&freq, 0, sizeof(freq));
            freq.address = dev->address;
            freq.report_id = 0x05;
            long frc = daemon_syscall(SYS_IOCTL, s_bt_fd, BT_IOCTL_GET_FEATURE, (long)&freq);
            daemon_log(LOG_LEVEL_INFO, "DualSense BT (0x%llX): GET_FEATURE 0x05 attempt #%u = %ld",
                       (unsigned long long)dev->address, (unsigned)dev->calibration_attempts, frc);
        }

        // Sync native PS4 3.5mm jack state once SceShellCore finishes user binding (raw RGB leaves unbound 12,23,29)
        if (dev->connected && dev->vpad_slot >= 0 && dev->applied_initial_leds &&
            dev->jack_seen_init && vpad_is_user_bound_slot(dev->vpad_slot)) {
            bool want_jack = (dev->jack_state & 0x01) != 0;
            if (want_jack && !dev->jack_reported && !bt_audio_is_active()) {
                uint64_t bt_id = vpad_get_bt_id_slot(dev->vpad_slot);
                if (bt_id != 0) {
                    bt_audio_start(bt_id);
                    if (vpad_set_jack_slot(dev->vpad_slot, 1) == 0) {
                        dev->jack_reported = true;
                        dev->rx_pkts          = 0;
                        dev->rx_gap_max_us    = 0;
                        dev->rx_ds_gap_max_us = 0;
                        dev->rx_miss          = 0;
                        dev->rx_dup           = 0;
                        dev->rx_crc           = 0;
                        dev->rx_has_ts        = false;
                        bt_out_update_audio_cfg(dev, true, true, false, 0);
                        dev->audio_gen++;
                        __sync_synchronize();
                        dev->want_audio = true;
                        bt_tx_wake();
                    } else {
                        bt_audio_stop();
                    }
                }
            } else if (!want_jack && dev->jack_reported) {
                vpad_set_jack_slot(dev->vpad_slot, 0);
                dev->jack_reported = false;
                bt_out_update_audio_cfg(dev, true, false, false, 0);
                dev->want_audio = false;
                __sync_synchronize();
                bt_tx_wake();
            }
        }
    }
}

// -------------------------------------------------------------
// Public Subsystem API
// -------------------------------------------------------------

int bt_driver_init(void) {
    daemon_log(LOG_LEVEL_INFO, "Initializing DualSense Bluetooth Subsystem (up to %d controllers)...", BT_MAX_DEVICES);
    bt_crc32_init();
    bt_devices_reset();

    // 1. Verify firmware version (sceKernelGetSystemSwVersion)
    struct {
        uint64_t size;
        char     text[28];
        uint32_t version;
    } sw_info = { .size = 40 };

    int (*get_sw_version)(void*) = NULL;
    int hKernel = daemon_kernel_get_handle();
    if (hKernel != 0) {
        daemon_sys_dlsym(hKernel, "sceKernelGetSystemSwVersion", (void**)&get_sw_version);
    }
    if (!get_sw_version) {
        daemon_syscall(591, 0x2001, (long)"sceKernelGetSystemSwVersion", (long)&get_sw_version);
    }

    if (get_sw_version) {
        int v_rc = get_sw_version(&sw_info);
        daemon_log(LOG_LEVEL_INFO, "resolve_version: rc=%d, firmware=0x%08X (%s)",
                   v_rc, sw_info.version, sw_info.text);
        if (v_rc == 0) {
            s_current_fw_bcd = (sw_info.version >> 16);
        }
    } else {
        daemon_log(LOG_LEVEL_WARN, "DualSense BT: sceKernelGetSystemSwVersion unresolved, defaulting to FW 0x1250 / dynamic.");
    }

    // FW Guard: DualSense Bluetooth stack and allowlist patches require FW 9.00 - 13.52.
    if (s_current_fw_bcd != 0 && s_current_fw_bcd < 0x0900) {
        daemon_log(LOG_LEVEL_INFO, "DualSense BT Subsystem skipped: FW 0x%04X < 0x0900 (BT requires FW 9.00+).",
                   s_current_fw_bcd);
        return -1;
    }

    // 2. Open /dev/bt device node
    s_bt_fd = daemon_sys_open("/dev/bt", 2 /* O_RDWR */, 0);
    daemon_log(LOG_LEVEL_INFO, "open_hid (/dev/bt) = %d", s_bt_fd);
    if (s_bt_fd < 0) {
        daemon_log(LOG_LEVEL_WARN, "Failed to open /dev/bt (fd=%d)", s_bt_fd);
        return -2;
    }

    // 3. Create kqueue
    s_bt_queue = daemon_syscall(SYS_KQUEUE, 0, 0, 0);
    daemon_log(LOG_LEVEL_INFO, "kqueue = %d", s_bt_queue);
    if (s_bt_queue < 0) {
        daemon_sys_close(s_bt_fd);
        s_bt_fd = -1;
        return -3;
    }

    // 4. Watch EVFILT_READ on s_bt_fd and EVFILT_VNODE on /data/dualsenseps4 via kqueue
    struct {
        uint64_t ident;
        short    filter;
        uint16_t flags;
        uint32_t fflags;
        long     data;
        void*    udata;
    } change = {
        (uint64_t)s_bt_fd, KQ_EVFILT_READ, KQ_EV_ADD, 0, 0, NULL
    };
    long kevent_rc = daemon_sys_call6(SYS_KEVENT, s_bt_queue, (long)&change, 1, 0, 0, 0);
    daemon_log(LOG_LEVEL_INFO, "watch_read = %ld", kevent_rc);
    if (kevent_rc != 0) {
        daemon_sys_close(s_bt_queue);
        s_bt_queue = -1;
        daemon_sys_close(s_bt_fd);
        s_bt_fd = -1;
        return -4;
    }

    s_stop_watch_ok = false;
    s_stop_dir_fd = daemon_sys_open("/data/dualsenseps4", 0 /* O_RDONLY */, 0);
    if (s_stop_dir_fd < 0) {
        s_stop_dir_fd = daemon_sys_open("/user/data/dualsenseps4", 0 /* O_RDONLY */, 0);
    }
    if (s_stop_dir_fd >= 0) {
        struct {
            uint64_t ident;
            short    filter;
            uint16_t flags;
            uint32_t fflags;
            long     data;
            void*    udata;
        } vchange = {
            (uint64_t)s_stop_dir_fd, KQ_EVFILT_VNODE,
            (uint16_t)(KQ_EV_ADD | KQ_EV_CLEAR),
            KQ_NOTE_WRITE | KQ_NOTE_EXTEND | KQ_NOTE_RENAME,
            0, NULL
        };
        long vrc = daemon_sys_call6(SYS_KEVENT, s_bt_queue, (long)&vchange, 1, 0, 0, 0);
        s_stop_watch_ok = (vrc == 0);
        daemon_log(LOG_LEVEL_INFO, "watch_stop_dir (EVFILT_VNODE) = %ld (fd=%d)", vrc, s_stop_dir_fd);
        if (!s_stop_watch_ok) {
            daemon_sys_close(s_stop_dir_fd);
            s_stop_dir_fd = -1;
        }
    }

    // 5. Subscribe ONLY to events we consume (0x18 connect, 0x19 disconnect, 0x1B/0x1C GET reply, 0x1F input)
    //    Excludes 0x20 (interrupt output TX-complete) so 0x39 audio sends never wake the input thread.
    uint64_t mask = (1ULL << 0x18) | (1ULL << 0x19) | (1ULL << 0x1B) | (1ULL << 0x1C) | (1ULL << 0x1F);
    long sub_rc = daemon_sys_write(s_bt_fd, &mask, sizeof(mask));
    daemon_log(LOG_LEVEL_INFO, "subscribe = %ld (expected 8)", sub_rc);
    if (sub_rc != (long)sizeof(mask)) {
        daemon_sys_close(s_bt_queue);
        s_bt_queue = -1;
        daemon_sys_close(s_bt_fd);
        s_bt_fd = -1;
        return -5;
    }

    // 6. Apply temporary kernel allowlist patch (Ring 0)
    int patch_rc = apply_kernel_allowlist_patch(0 /* patch */, s_current_fw_bcd);
    if (patch_rc != 0) {
        daemon_log(LOG_LEVEL_WARN, "DualSense BT: Kernel allowlist patch failed or FW 0x%04X not supported (rc=%d)",
                   s_current_fw_bcd, patch_rc);
        daemon_sys_close(s_bt_queue);
        s_bt_queue = -1;
        daemon_sys_close(s_bt_fd);
        s_bt_fd = -1;
        return -6;
    }

    // 7. Register DualSense devices with Bluetooth driver (ioctl 0x8004622B)
    // Register the (VID, PID) filter on s_bt_fd once (multiplexing up to 4 controllers by MAC address)
    s_bt_reg_count = 0;
    if (bt_register_pair(SONY_VID, SONY_DUALSENSE_PID, "dualsense") == 0) {
        s_bt_reg_count = 1;
    }

    s_bt_edge_reg_count = 0;
    if (bt_register_pair(SONY_VID, SONY_DUALSENSE_EDGE_PID, "dualsense_edge") == 0) {
        s_bt_edge_reg_count = 1;
    }

    if (s_bt_reg_count == 0 && s_bt_edge_reg_count == 0) {
        apply_kernel_allowlist_patch(1 /* restore */, s_current_fw_bcd);
        daemon_sys_close(s_bt_queue);
        s_bt_queue = -1;
        daemon_sys_close(s_bt_fd);
        s_bt_fd = -1;
        return -7;
    }

    s_bt_registered = true;
    s_bt_running = true;

    // Resolve SceBtDriver kernel symbols once (g_bt_ctx, bt_sdio_lock/unlock, HCI cmd_fn, fmt22)
    memset(&s_bt_syms, 0, sizeof(s_bt_syms));
    bt_resolve_kernel_syms_once();

    // Initialize condvar/mutex for event-driven TX wakeup when headphones are off
    s_tx_sync_ok = false;
    s_tx_signaled = false;
    if (daemon_kernel_mutex_init(&s_tx_mtx, "ds_tx_m") == 0 &&
        daemon_kernel_cond_init(&s_tx_cond, "ds_tx_c") == 0) {
        s_tx_sync_ok = true;
        daemon_log(LOG_LEVEL_INFO, "DualSense BT: event-driven TX condvar ready");
    } else {
        daemon_kernel_cond_destroy(&s_tx_cond);
        daemon_kernel_mutex_destroy(&s_tx_mtx);
    }

    // Start the single unified Bluetooth TX thread (owns all 0x31 and 0x39 sends)
    s_tx_running = true;
    int trc = daemon_kernel_thread_create(&s_tx_thread, bt_tx_thread_main, NULL, "ds_bt_tx");
    if (trc != 0) {
        daemon_log(LOG_LEVEL_ERROR, "DualSense BT: scePthreadCreate(ds_bt_tx) failed (0x%X)", trc);
        s_tx_running = false;
        s_tx_thread = NULL;
    } else {
        int prc = daemon_kernel_thread_setprio(s_tx_thread, 256);
        daemon_log(LOG_LEVEL_INFO, "DualSense BT: ds_bt_tx prio=256 rc=0x%X", (unsigned)prc);
    }

    // Read PS4 native Settings > Power Save > Set Time Until Controllers Turn Off
    bt_driver_refresh_ps4_idle_setting();

    daemon_log(LOG_LEVEL_INFO, "DualSense Bluetooth Subsystem initialized (FW 0x%04X, reg_count=%d)",
               s_current_fw_bcd, s_bt_reg_count);
    return 0;
}

void bt_driver_shutdown(void) {
    if (!s_bt_running && s_bt_fd < 0 && !s_bt_registered) return;

    daemon_log(LOG_LEVEL_INFO, "Shutting down DualSense Bluetooth Subsystem...");
    s_bt_running = false;

    if (s_tx_running) {
        for (int i = 0; i < BT_MAX_DEVICES; ++i) {
            s_devices[i].want_audio = false;
        }
        s_tx_running = false;
        bt_tx_wake();
        if (s_tx_thread) {
            daemon_kernel_thread_join(s_tx_thread);
            s_tx_thread = NULL;
        }
    }

    if (s_tx_sync_ok) {
        daemon_kernel_cond_destroy(&s_tx_cond);
        daemon_kernel_mutex_destroy(&s_tx_mtx);
        s_tx_sync_ok = false;
    }

    if (s_bt_registered && s_bt_fd >= 0) {
        for (int i = 0; i < s_bt_reg_count; ++i) {
            bt_unregister_pair(SONY_VID, SONY_DUALSENSE_PID);
        }
        for (int i = 0; i < s_bt_edge_reg_count; ++i) {
            bt_unregister_pair(SONY_VID, SONY_DUALSENSE_EDGE_PID);
        }
        s_bt_reg_count = 0;
        s_bt_edge_reg_count = 0;
        s_bt_registered = false;
    }

    apply_kernel_allowlist_patch(1 /* restore */, s_current_fw_bcd);

    if (s_stop_dir_fd >= 0) {
        daemon_sys_close(s_stop_dir_fd);
        s_stop_dir_fd = -1;
        s_stop_watch_ok = false;
    }

    if (s_bt_queue >= 0) {
        daemon_sys_close(s_bt_queue);
        s_bt_queue = -1;
    }

    if (s_bt_fd >= 0) {
        daemon_sys_close(s_bt_fd);
        s_bt_fd = -1;
    }

    for (int i = 0; i < BT_MAX_DEVICES; ++i) {
        if (s_devices[i].address) {
            bt_dev_release(&s_devices[i], true);
        }
    }
    bt_devices_reset();
}

int bt_driver_connected_count(void) {
    int count = 0;
    for (int i = 0; i < BT_MAX_DEVICES; ++i) {
        if (s_devices[i].connected) count++;
    }
    return count;
}

// -------------------------------------------------------------
// Unified Bluetooth Output Pipeline (Single TX Thread)
// Owns 100% of /dev/bt 0x80206232 sends (both 0x31 and combined 0x39).
// Per-field valid_flag0/1/2 matching Sony hid-playstation.c dualsense_output_worker().
// -------------------------------------------------------------

static void pack_dualsense_state(const BtDevice *dev, const BtOutState *st,
                                 uint8_t fade_cmd, uint32_t dirty_mask,
                                 bool clear_all, uint8_t dst[63]) {
    memset(dst, 0, 63);

    if (fade_cmd != 0) {
        // Sony PS5 0xBC1958 connect lightbar fade exit: 1 (fade out) -> 2 (fade in) -> 3 (done)
        dst[38] |= 0x02;
        dst[41]  = fade_cmd;
    }

    if (dirty_mask & DS_DIRTY_RUMBLE) {
        dst[0]  |= 0x03; // PS5 Mode 3 (0xBC1540): bit0 + bit1 (COMPATIBLE_VIBRATION | Haptics select)
        dst[38] |= 0x04; // COMPATIBLE_VIBRATION2
        dst[2]   = clear_all ? 0 : st->small;
        dst[3]   = clear_all ? 0 : st->large;
    }

    if (dirty_mask & DS_DIRTY_INIT_CFG) {
        dst[0]  |= 0x0C; // Trigger effects (off -> smooth standard DS4 feel)
        dst[1]  |= 0x42; // Power Save Control (0x02) + Motor Power Reduction (0x40, full power = 0)
        dst[9]   = 0x10; // Keep unused onboard mic muted for battery savings
        dst[10]  = 0x05;
        dst[21]  = 0x05;
        dst[36]  = 0x00; // Full trigger + rumble power (matches PS5 0xBC1FC1)
    }

    if (dirty_mask & DS_DIRTY_AUDIO) {
        dst[0] |= 0xF0;  // Mic vol + HP vol + Spk vol + audio routing path
        dst[1] |= 0x80;  // Speaker preamp / beamforming control
        if (st->hp_audio_en && !clear_all) {
            dst[4]  = (st->hp_vol <= 0x7F) ? st->hp_vol : 0x7F;
            dst[5]  = 0x00; // Controller speaker volume OFF (matches PS5 0xBC1540)
            dst[6]  = 0x00; // Mic volume OFF
            dst[7]  = 0x00; // HP stereo path (0x00), mic select OFF, echo/noise cancel OFF
            dst[37] = 0x00; // Speaker preamp OFF, beamforming OFF
        } else {
            dst[4]  = 0x00;
            dst[5]  = 0x00;
            dst[6]  = 0x00;
            dst[7]  = 0x00;
            dst[37] = 0x00;
        }
    } else if (dirty_mask & DS_DIRTY_VOL) {
        // Sony PS5 0x6CFBA0 exact live volume update: dst[0] |= 0x70 ONLY (HP/SPK/MIC vol),
        // without re-triggering audio path routing (0x80) or preamp (dst[1] |= 0x80).
        dst[0] |= 0x70;
        dst[4]  = (st->hp_audio_en && !clear_all && st->hp_vol <= 0x7F) ? st->hp_vol : 0x00;
        dst[5]  = 0x00;
        dst[6]  = 0x00;
    }

    if (dirty_mask & DS_DIRTY_LEDS) {
        dst[1]  |= 0x10; // Player indicator LEDs
        dst[38] |= 0x01; // LED_BRIGHTNESS_CONTROL_ENABLE
        dst[42]  = st->led_brightness;

        int slot = vpad_get_assigned_slot_num(dev->vpad_slot);
        if (slot == 2)      dst[43] = 0x0A;
        else if (slot == 3) dst[43] = 0x15;
        else if (slot == 4) dst[43] = 0x1B;
        else                dst[43] = 0x04;
    }

    if (dirty_mask & DS_DIRTY_LIGHTBAR) {
        dst[1] |= 0x04; // Lightbar RGB
        if (!clear_all) {
            dst[44] = st->color[0];
            dst[45] = st->color[1];
            dst[46] = st->color[2];
        }
    }

    // PS5 0x6CFBA0 writes 32-bit LE timestamp at state[32..35]
    uint32_t ts32 = (uint32_t)daemon_sys_time_us();
    dst[32] = (uint8_t)(ts32 & 0xFFU);
    dst[33] = (uint8_t)((ts32 >> 8) & 0xFFU);
    dst[34] = (uint8_t)((ts32 >> 16) & 0xFFU);
    dst[35] = (uint8_t)((ts32 >> 24) & 0xFFU);
}

static long bt_tx_send_raw(BtDevice *dev, uint8_t report_id, uint8_t *buf, size_t len) {
    if (!dev || s_bt_fd < 0 || !dev->address || len < 8) return -1;

    buf[0] = report_id;
    buf[1] = (dev->rumble_seq & 0x0F) << 4;

    uint32_t crc = bt_calc_crc32(0xA2, buf, len - 4);
    for (unsigned i = 0; i < 4; ++i) {
        buf[len - 4 + i] = (uint8_t)(crc >> (8 * i));
    }

    struct {
        uint64_t address;
        void    *buffer;
        uint64_t size;
        uint64_t report_id;
    } req = { dev->address, buf, (uint64_t)len, (uint64_t)report_id };

    long rc = daemon_syscall(SYS_IOCTL, s_bt_fd, 0x80206232UL, (long)&req);
    if (rc == 0) {
        dev->rumble_seq = (dev->rumble_seq + 1) & 0x0F;
    }
    return rc;
}

static long bt_tx_send_state_0x31(BtDevice *dev, const BtOutState *st,
                                  uint8_t fade_cmd, uint32_t dirty_mask,
                                  bool clear_all, int max_busy_tries) {
    uint8_t out[78];
    memset(out, 0, sizeof(out));
    // Sony PS5 0x6CF619 exact standalone 0x31 framing: [0x31, seq<<4, 0x90, 0x3F, <63B state>]
    out[2] = 0x90;
    out[3] = 0x3F;
    pack_dualsense_state(dev, st, fade_cmd, dirty_mask, clear_all, &out[4]);

    long rc = -1;
    for (int tries = 0; tries < max_busy_tries; ++tries) {
        rc = bt_tx_send_raw(dev, 0x31, out, sizeof(out));
        if (rc == 0 || (uint32_t)rc != 0x802F3707U) break;
        daemon_sys_usleep(1000);
    }

    if (rc == 0) {
        dev->output_errors = 0;
    } else if ((uint32_t)rc != 0x802F3707U) {
        if (++dev->output_errors >= 3) {
            dev->output_unsupported = true;
            daemon_log(LOG_LEVEL_WARN, "DualSense BT (0x%llX): disabling output reports after error 0x%lX",
                       (unsigned long long)dev->address, rc);
        }
    }
    return rc;
}

typedef struct {
    uint32_t busy_retries;
    uint32_t drops;
    uint32_t state_embedded;
    uint32_t rmb_tx;
    uint32_t enc_max_us;
    uint32_t send_max_us;
    uint32_t gap_max_us;
    uint32_t gaps_over_30ms;
    long     last_err;
} BtTxAudioStats;

typedef struct {
    volatile bool  ready;
    int            dev_idx;
    char           tag[16];
    BtAudioStats   as;
    BtTxAudioStats txs;
    uint32_t       rmb_in;
    uint8_t        hp_vol;
} BtPendingAudioLog;

static BtPendingAudioLog s_pending_log;

static void bt_log_audio_stats_line(const char *tag, int dev_idx, bool reset_rx,
                                    const BtAudioStats *as, const BtTxAudioStats *txs,
                                    uint32_t rmb_in, uint8_t hp_vol) {
    uint32_t fmin = (as->fifo_min == 0xFFFFFFFFU) ? 0 : as->fifo_min;
    uint32_t rx_pkts = 0, rx_gap_us = 0, rx_ds_gap_us = 0, rx_miss = 0, rx_dup = 0, rx_crc = 0;
    int32_t  ds_ppm = 0;
    bool     has_ppm = false;

    if (dev_idx >= 0 && dev_idx < BT_MAX_DEVICES) {
        BtDevice *d = &s_devices[dev_idx];
        rx_pkts      = d->rx_pkts;
        rx_gap_us    = d->rx_gap_max_us;
        rx_ds_gap_us = d->rx_ds_gap_max_us;
        rx_miss      = d->rx_miss;
        rx_dup       = d->rx_dup;
        rx_crc       = d->rx_crc;
        if (d->rx_has_ts && d->rx_host_last_us > d->rx_host_first_us + 500000ULL) {
            int64_t dt_us  = (int64_t)(d->rx_host_last_us - d->rx_host_first_us);
            int64_t dt_ds  = (int64_t)(uint32_t)(d->rx_ts_last - d->rx_ts_first);
            int64_t exp_ds = dt_us * 3LL; // DualSense sensor_timestamp = 3 MHz (3 ticks/us)
            ds_ppm  = (int32_t)(((dt_ds - exp_ds) * 1000000LL) / exp_ds);
            has_ppm = true;
        }
        if (reset_rx) {
            d->rx_pkts          = 0;
            d->rx_gap_max_us    = 0;
            d->rx_ds_gap_max_us = 0;
            d->rx_miss          = 0;
            d->rx_dup           = 0;
            d->rx_crc           = 0;
            d->rx_has_ts        = false;
        }
    }

    daemon_log(LOG_LEVEL_INFO,
               "bt_audio [%s]: pkts=%u vol=%u trim=%u busy=%u drop=%u(err=0x%lX) state90=%u rmb=%u/%u fifo=%u..%u peak=%u clip=%u enc_max=%uus send_max=%uus gap_max=%u.%ums(g30=%u) ds_rx=%u(hgap=%u.%ums dgap=%u.%ums miss=%u dup=%u crc=%u ppm=%d%s)",
               tag, as->pkts, (unsigned)hp_vol, as->trims,
               txs->busy_retries, txs->drops, txs->last_err, txs->state_embedded,
               txs->rmb_tx, rmb_in,
               fmin, as->fifo_max, (unsigned)as->in_peak, as->clips,
               txs->enc_max_us, txs->send_max_us,
               txs->gap_max_us / 1000U, (txs->gap_max_us % 1000U) / 100U,
               txs->gaps_over_30ms,
               rx_pkts,
               rx_gap_us / 1000U, (rx_gap_us % 1000U) / 100U,
               rx_ds_gap_us / 1000U, (rx_ds_gap_us % 1000U) / 100U,
               rx_miss, rx_dup, rx_crc, ds_ppm, has_ppm ? "" : "?");
}

static void bt_flush_pending_audio_log(void) {
    if (!s_pending_log.ready) return;
    __sync_synchronize();
    BtPendingAudioLog p = s_pending_log;
    __sync_synchronize();
    s_pending_log.ready = false;

    bt_log_audio_stats_line(p.tag, p.dev_idx, true, &p.as, &p.txs, p.rmb_in, p.hp_vol);
}

static void bt_tx_publish_audio_stats(const char *tag, BtDevice *sdev, BtTxAudioStats *txs, bool direct_log) {
    BtAudioStats as;
    bt_audio_take_stats(&as);

    int      dev_idx = sdev ? (int)(sdev - s_devices) : -1;
    uint32_t cur_in  = sdev ? sdev->rmb_in : 0;
    uint32_t d_in    = sdev ? (cur_in - sdev->tx_last_rmb_in) : 0;
    uint8_t  hp_vol  = sdev ? sdev->out.hp_vol : 0;
    if (sdev) {
        sdev->tx_last_rmb_in = cur_in;
    }

    if (as.pkts == 0 && txs->drops == 0) {
        memset(txs, 0, sizeof(*txs));
        return;
    }

    if (direct_log) {
        bt_log_audio_stats_line(tag, dev_idx, false, &as, txs, d_in, hp_vol);
    } else if (!s_pending_log.ready) {
        // Always publish every 30s window off-thread so full diagnostics stay on with zero TX I/O
        size_t i = 0;
        for (; tag[i] && i < sizeof(s_pending_log.tag) - 1; ++i) s_pending_log.tag[i] = tag[i];
        s_pending_log.tag[i]  = '\0';
        s_pending_log.dev_idx = dev_idx;
        s_pending_log.as      = as;
        s_pending_log.txs     = *txs;
        s_pending_log.rmb_in  = d_in;
        s_pending_log.hp_vol  = hp_vol;
        __sync_synchronize();
        s_pending_log.ready = true;
    }
    memset(txs, 0, sizeof(*txs));
}

static void *bt_tx_thread_main(void *arg) {
    (void)arg;
    daemon_log(LOG_LEVEL_INFO, "bt_driver: unified TX thread started");

    static uint8_t s_pkt[547];
    static uint8_t s_opus0[200];
    static uint8_t s_opus1[200];

    int            stream_idx    = -1;
    uint64_t       stream_mac    = 0;
    uint32_t       seen_agen     = 0;
    uint8_t        audio_pkt_ctr = 0;
    uint8_t        cur_hp_vol    = 0;
    uint8_t        sent_hp_vol   = 0xFF;
    uint64_t       vol_next_us   = 0;
    uint64_t       last_send_ns  = 0;
    uint64_t       stats_next_ns = 0;
    BtTxAudioStats txs;
    memset(&txs, 0, sizeof(txs));

    while (s_tx_running) {
        uint64_t now_us = daemon_sys_time_us();

        // 1. Service non-streaming devices (init, state updates, disconnect flush) and audio stop transitions
        if (stream_idx >= 0) {
            BtDevice *sdev = &s_devices[stream_idx];
            bool still_valid = sdev->connected && sdev->want_audio &&
                               sdev->address == stream_mac &&
                               sdev->audio_gen == seen_agen &&
                               !sdev->tx_flush_off;
            if (!still_valid) {
                bt_tx_publish_audio_stats("final", sdev, &txs, true);
                bt_audio_stop();
                if (sdev->connected && sdev->address == stream_mac &&
                    sdev->capacity_patched && !sdev->output_unsupported) {
                    sdev->tx_in_use = true;
                    __sync_synchronize();
                    BtOutState snap;
                    bt_out_snapshot(sdev, &snap);
                    snap.hp_audio_en = false;
                    uint32_t stop_mask = sdev->tx_flush_off ? (DS_DIRTY_ALL_BASE | DS_DIRTY_RUMBLE | DS_DIRTY_AUDIO)
                                                            : (DS_DIRTY_AUDIO | DS_DIRTY_INIT_CFG);
                    bt_tx_send_state_0x31(sdev, &snap, 0, stop_mask, sdev->tx_flush_off, 25);
                    if (!sdev->tx_flush_off) {
                        bt_set_audio_link_mode_internal(sdev, false);
                    }
                    __sync_fetch_and_and(&sdev->pending_dirty, ~stop_mask);
                    sdev->tx_in_use = false;
                }
                stream_idx = -1;
                stream_mac = 0;
            }
        }

        bool need_init_timer = false;
        for (int i = 0; i < BT_MAX_DEVICES; ++i) {
            BtDevice *dev = &s_devices[i];
            if (!dev->address) continue;

            if (dev->tx_flush_off) {
                dev->tx_in_use = true;
                __sync_synchronize();
                if (dev->connected && dev->capacity_patched && !dev->output_unsupported) {
                    BtOutState snap;
                    bt_out_snapshot(dev, &snap);
                    snap.hp_audio_en = false;
                    bt_tx_send_state_0x31(dev, &snap, 0, DS_DIRTY_ALL_BASE | DS_DIRTY_RUMBLE | DS_DIRTY_AUDIO, true, 15);
                    dev->pending_dirty = 0;
                }
                dev->tx_flush_off = false;
                dev->tx_in_use = false;
                continue;
            }

            if (!dev->connected || !dev->capacity_patched || dev->output_unsupported) continue;

            // Start streaming if this device requested audio and no stream is active
            if (stream_idx < 0 && dev->want_audio && dev->applied_initial_leds) {
                dev->tx_in_use = true;
                __sync_synchronize();
                uint32_t dmask = (__sync_fetch_and_or(&dev->pending_dirty, 0) | DS_DIRTY_AUDIO | DS_DIRTY_INIT_CFG) & ~DS_DIRTY_RUMBLE;
                BtOutState snap;
                bt_out_snapshot(dev, &snap);
                bt_set_audio_link_mode_internal(dev, true);
                bool init_sent_ok = (bt_tx_send_state_0x31(dev, &snap, 0, dmask, false, 25) == 0);
                if (init_sent_ok) {
                    __sync_fetch_and_and(&dev->pending_dirty, ~dmask);
                }
                bt_audio_flush();
                dev->tx_last_rmb_in = dev->rmb_in;
                stream_idx    = i;
                stream_mac    = dev->address;
                seen_agen     = dev->audio_gen;
                audio_pkt_ctr = 0;
                cur_hp_vol    = (snap.hp_vol <= 0x7FU) ? snap.hp_vol : 0x7FU;
                sent_hp_vol   = init_sent_ok ? cur_hp_vol : 0xFFU;
                vol_next_us   = 0;
                last_send_ns  = 0;
                stats_next_ns = daemon_sys_time_ns() + 30000000000ULL;
                memset(&txs, 0, sizeof(txs));
                daemon_log(LOG_LEVEL_INFO, "bt_driver: unified 0x39 audio+state active on 0x%llX (vol=%u)",
                           (unsigned long long)stream_mac, (unsigned)snap.hp_vol);
                dev->tx_in_use = false;
                continue;
            }

            // Streaming device gets its state updates embedded inside 0x39 below
            if (i == stream_idx) continue;

            // Non-streaming device: Sony PS5 0xBC1958 3-step connect fade (32ms = 0x7D01 us per step) & dirty 0x31
            bool in_init = !dev->applied_initial_leds;
            bool init_ready = in_init && (dev->init_fade_step == 0 || (now_us - dev->tx_last_init_us >= 32001ULL));
            uint32_t dmask = __sync_fetch_and_or(&dev->pending_dirty, 0);
            if (in_init && !init_ready) need_init_timer = true;

            if (init_ready || (!in_init && dmask != 0)) {
                dev->tx_in_use = true;
                __sync_synchronize();
                BtOutState snap;
                bt_out_snapshot(dev, &snap);
                uint8_t fade_cmd = in_init ? (uint8_t)(dev->init_fade_step + 1U) : 0U;
                uint32_t send_mask = (!in_init) ? dmask
                                   : (fade_cmd == 3U ? (dmask | DS_DIRTY_ALL_BASE) : 0U);
                if (bt_tx_send_state_0x31(dev, &snap, fade_cmd, send_mask, false, 3) == 0) {
                    if (in_init) {
                        dev->init_fade_step++;
                        if (dev->init_fade_step >= 3U) {
                            dev->applied_initial_leds = true;
                            if (send_mask) __sync_fetch_and_and(&dev->pending_dirty, ~send_mask);
                        }
                    } else if (send_mask) {
                        __sync_fetch_and_and(&dev->pending_dirty, ~send_mask);
                    }
                }
                dev->tx_last_init_us = now_us;
                if (!dev->applied_initial_leds) need_init_timer = true;
                dev->tx_in_use = false;
            }
        }

        // 2. If no audio stream is active, sleep event-driven on condvar (0 wakeups/sec when idle)
        if (stream_idx < 0) {
            if (s_tx_sync_ok) {
                daemon_kernel_mutex_lock(&s_tx_mtx);
                if (!s_tx_signaled && s_tx_running) {
                    if (need_init_timer) {
                        daemon_kernel_cond_timedwait(&s_tx_cond, &s_tx_mtx, 32001);
                    } else {
                        daemon_kernel_cond_wait(&s_tx_cond, &s_tx_mtx);
                    }
                }
                s_tx_signaled = false;
                daemon_kernel_mutex_unlock(&s_tx_mtx);
            } else {
                daemon_sys_usleep(4000);
            }
            continue;
        }

        // 3. Driven directly by orbis_audiod's hardware 48 kHz clock (Sony PS5 0x6CE7E0 -> 0x6CE4A0):
        //    Wait until 2 frames (1024 samples) arrive; zero synthetic clock bending, prefill, or anti-burst clamps.
        BtDevice *sdev = &s_devices[stream_idx];
        if (!sdev->connected || !sdev->want_audio || sdev->address != stream_mac ||
            sdev->audio_gen != seen_agen || sdev->tx_flush_off) {
            continue;
        }

        uint32_t wait_us = 1000U;
        uint64_t enc_start_ns = daemon_sys_time_ns();
        if (!bt_audio_try_produce_pair(s_opus0, s_opus1, &wait_us)) {
            daemon_sys_usleep(wait_us);
            continue;
        }
        uint32_t enc_us = (uint32_t)((daemon_sys_time_ns() - enc_start_ns) / 1000ULL);
        if (enc_us > txs.enc_max_us) txs.enc_max_us = enc_us;

        BtOutState snap;
        bt_out_snapshot(sdev, &snap);

        // Sony PS5 0x6CF804 exact HP volume ramp: step by at most +-1 every 33.3 ms (0x8235 us) when >= 50
        // Prevents audible zipper/pop when PS4 Quick Menu jumps volume by +-5 per click.
        uint8_t target_vol = (snap.hp_vol <= 0x7FU) ? snap.hp_vol : 0x7FU;
        uint64_t vol_now_us = daemon_sys_time_us();
        if (cur_hp_vol < 50U) {
            cur_hp_vol  = target_vol;
            vol_next_us = 0;
        } else if (cur_hp_vol != target_vol) {
            if (vol_next_us == 0 || vol_now_us >= vol_next_us) {
                if (cur_hp_vol < target_vol) cur_hp_vol++;
                else                         cur_hp_vol--;
                uint64_t base_us = (vol_next_us != 0 && vol_now_us - vol_next_us < 100000ULL)
                                   ? vol_next_us : vol_now_us;
                vol_next_us = base_us + 33333ULL;
            }
        } else {
            vol_next_us = 0;
        }
        snap.hp_vol = cur_hp_vol;

        uint32_t pending_mask = __sync_fetch_and_or(&sdev->pending_dirty, 0);
        uint32_t state90_mask = pending_mask;
        if (cur_hp_vol != sent_hp_vol || state90_mask != 0) {
            state90_mask |= DS_DIRTY_VOL;
        }
        bool embed_90 = (state90_mask != 0);

        memset(s_pkt, 0, sizeof(s_pkt));
        size_t off = 2;

        // 1. Sony PS5 0x6CF6E0 order: 0x90 (63-byte controller state) FIRST when dirty
        if (embed_90) {
            s_pkt[off++] = 0x90;
            s_pkt[off++] = 63;
            pack_dualsense_state(sdev, &snap, 0, state90_mask, false, &s_pkt[off]);
            off += 63;
        }

        // 2. Sony PS5 0x6CF6E0 exact 2-frame 0x91 header for DualSense headphones (no mic):
        //    [0x91, len=4, flags=0x66 (base 0x02 | hp_vol 0x04 | buf_depth 0x20 | seq 0x40),
        //     ramped hp_vol, 0x50 (80 = 0x28 << 1 for 2-frame 0x39), audio_seq]
        s_pkt[off++] = 0x91;
        s_pkt[off++] = 4;
        s_pkt[off++] = 0x66;
        s_pkt[off++] = cur_hp_vol;
        s_pkt[off++] = 0x50;
        s_pkt[off++] = audio_pkt_ctr;

        // 3. Sony PS5 0x6CF9E0 + 0x6CE4A0: 0xD6 double Opus CELT frame (2 x 200 B)
        s_pkt[off++] = 0xD6;
        s_pkt[off++] = 200;
        memcpy(&s_pkt[off],       s_opus0, 200);
        memcpy(&s_pkt[off + 200], s_opus1, 200);

        uint64_t send_start_ns = daemon_sys_time_ns();
        long send_rc = -1;
        sdev->tx_in_use = true;
        __sync_synchronize();
        for (int tries = 0; tries < 30; ++tries) {
            send_rc = bt_tx_send_raw(sdev, 0x39, s_pkt, sizeof(s_pkt));
            if (send_rc == 0) {
                audio_pkt_ctr = (uint8_t)(audio_pkt_ctr + 2);
                if (embed_90) {
                    if (pending_mask) {
                        __sync_fetch_and_and(&sdev->pending_dirty, ~pending_mask);
                        if (pending_mask & DS_DIRTY_RUMBLE) txs.rmb_tx++;
                    }
                    sent_hp_vol = cur_hp_vol;
                    txs.state_embedded++;
                }
                break;
            }
            if ((uint32_t)send_rc == 0x802F3707U) {
                txs.busy_retries++;
                daemon_sys_usleep(500);
            } else {
                break;
            }
        }
        sdev->tx_in_use = false;
        uint64_t send_end_ns = daemon_sys_time_ns();

        if (send_rc != 0) {
            txs.drops++;
            txs.last_err = send_rc;
        }

        uint32_t send_us = (uint32_t)((send_end_ns - send_start_ns) / 1000ULL);
        if (send_us > txs.send_max_us) txs.send_max_us = send_us;
        if (last_send_ns != 0) {
            uint32_t gap_us = (uint32_t)((send_end_ns - last_send_ns) / 1000ULL);
            if (gap_us > txs.gap_max_us) txs.gap_max_us = gap_us;
            if (gap_us >= 30000U) txs.gaps_over_30ms++;
        }
        last_send_ns = send_end_ns;

        if (send_end_ns >= stats_next_ns) {
            bt_tx_publish_audio_stats("30s", sdev, &txs, false);
            stats_next_ns = send_end_ns + 30000000000ULL;
        }
    }

    if (stream_idx >= 0) {
        bt_tx_publish_audio_stats("shutdown", &s_devices[stream_idx], &txs, true);
        bt_audio_stop();
        BtDevice *sdev = &s_devices[stream_idx];
        if (sdev->connected && sdev->address == stream_mac &&
            sdev->capacity_patched && !sdev->output_unsupported) {
            BtOutState snap;
            bt_out_snapshot(sdev, &snap);
            snap.hp_audio_en = false;
            bt_tx_send_state_0x31(sdev, &snap, 0, DS_DIRTY_ALL_BASE | DS_DIRTY_AUDIO, true, 15);
            bt_set_audio_link_mode_internal(sdev, false);
        }
    }
    daemon_log(LOG_LEVEL_INFO, "bt_driver: unified TX thread stopped");
    return NULL;
}

void bt_driver_send_rumble_slot(int vpad_slot, uint8_t large, uint8_t small, const uint8_t color[3], uint8_t led_brightness) {
    if (vpad_slot < 0) return;
    for (int i = 0; i < BT_MAX_DEVICES; ++i) {
        if (s_devices[i].connected && s_devices[i].vpad_slot == vpad_slot) {
            bt_out_update_rumble_led(&s_devices[i], large, small, color, led_brightness);
            return;
        }
    }
}

void bt_driver_set_hp_volume_slot(int vpad_slot, uint8_t raw_ps4_vol) {
    if (vpad_slot < 0) return;
    for (int i = 0; i < BT_MAX_DEVICES; ++i) {
        if (s_devices[i].connected && s_devices[i].vpad_slot == vpad_slot) {
            bt_out_update_audio_cfg(&s_devices[i], false, false, true, raw_ps4_vol);
            return;
        }
    }
}

void bt_driver_disconnect_slot(int vpad_slot, const char *reason) {
    if (vpad_slot < 0) return;
    for (int i = 0; i < BT_MAX_DEVICES; ++i) {
        if (s_devices[i].connected && s_devices[i].vpad_slot == vpad_slot) {
            bt_disconnect_device(&s_devices[i], reason);
            return;
        }
    }
}
