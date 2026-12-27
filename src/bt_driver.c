/*
 * DualSensePS4 - /dev/bt DualSense Driver & Unified Real-Time TX Thread
 *
 * Owns:
 *  - /dev/bt kqueue RX loop (matching Sony libSceBluetoothHid.sprx event dispatch)
 *  - Mutex-protected DualSense device lifecycle (connect, calibration, jack sync, idle power-off)
 *  - Single unified real-time (256) TX thread owning 100% of Bluetooth output sends
 *    (direct kernel bt_l2cap_send flags=0x10000000 with /dev/bt 0x80206232 fallback)
 *    and exclusively owning bt_audio_start/flush/stop/produce.
 */

#include "bt_driver.h"
#include "bt_audio.h"
#include "bt_kernel.h"
#include "daemon_syscalls.h"
#include "dualsense_proto.h"
#include "log.h"
#include "vpad.h"
#include <string.h>

// FreeBSD / Orbis syscall & kqueue constants
#define SYS_IOCTL        54

#define KQ_EVFILT_READ   (-1)
#define KQ_EVFILT_VNODE  (-4)
#define KQ_EV_ADD        0x0001U
#define KQ_EV_CLEAR      0x0020U
#define KQ_NOTE_WRITE    0x0002U
#define KQ_NOTE_EXTEND   0x0004U
#define KQ_NOTE_RENAME   0x0020U

// Sony DualSense IDs
#define SONY_VID                0x054CU
#define SONY_DUALSENSE_PID      0x0CE6U
#define SONY_DUALSENSE_EDGE_PID 0x0DF2U

// /dev/bt ioctls (verified in PS4 FW 13.52 libSceBluetoothHid.sprx)
#define BT_IOCTL_REGISTER_PAIR   0x8004622BUL
#define BT_IOCTL_UNREGISTER_PAIR 0x8004622CUL
#define BT_IOCTL_START_DISCONN   0x8008620BUL // Clean physical power-off (NEVER call 0x80086202!)
#define BT_IOCTL_GET_FEATURE     0x8010622FUL
#define BT_IOCTL_SEND_REPORT     0x80206232UL
#define BT_IOCTL_READ_REPORT     0x80206233UL

// Timeouts
#define BT_EXTENDED_TIMEOUT_US      3000000ULL   // 3s silence in 250 Hz extended mode
#define BT_BASIC_TIMEOUT_US         30000000ULL  // 30s silence in 10-byte basic mode
#define BT_DISCONNECT_COOLDOWN_US   5000000ULL   // 5s cooldown after explicit disconnect

typedef struct {
    uint64_t             address;
    int                  vpad_slot;
    bool                 connected;
    bool                 releasing;
    bool                 tx_busy;
    bool                 extended_mode;
    bool                 capacity_patched;
    uint32_t             original_capacity;
    uint64_t             last_input_time;
    uint64_t             last_active_time;
    uint64_t             disconnect_until;
    uint8_t              rumble_seq;
    bool                 applied_initial_leds;
    uint8_t              init_fade_step;
    uint64_t             tx_last_init_us;
    uint32_t             output_errors;
    bool                 output_unsupported;
    bool                 calibration_valid;
    uint8_t              calibration_attempts;
    uint64_t             last_calibration_attempt;
    uint32_t             reports_seen;
    uint32_t             decode_drops;
    uint8_t              jack_state;
    bool                 jack_seen_init;
    bool                 jack_reported;

    DualSenseCalibration calibration;
    DualSenseMotionState motion;
    bool                 motion_tilt_corr;
    bool                 motion_gyro_deadband;

    // Output state (protected by s_dev_mtx)
    DualSenseOutState    out;
    bool                 out_has_base;
    volatile uint32_t    pending_dirty;
    volatile uint32_t    rmb_in;
    uint32_t             tx_last_rmb_in;

    // Audio stream handshake (main thread requests -> TX thread solely owns bt_audio_*)
    volatile bool        want_audio;
    uint64_t             want_audio_bt_id;
    volatile bool        audio_armed;
    volatile bool        audio_start_failed;
    volatile uint32_t    audio_gen;
    volatile uint8_t     tx_flush_mode;   // 0=none, 1=disconnect (skip Sniff), 2=shutdown (restore Sniff)

    // DualSense-side RX telemetry (updated on RX thread, read & reset on main thread)
    uint32_t             rx_pkts;
    uint32_t             rx_gap_max_us;
    uint32_t             rx_ds_gap_max_us;
    uint32_t             rx_miss;
    uint32_t             rx_dup;
    uint32_t             rx_crc;
    uint64_t             rx_prev_host_us;
    uint8_t              rx_prev_seq;
    bool                 rx_has_prev;
    uint32_t             rx_ts_first;
    uint32_t             rx_ts_last;
    uint64_t             rx_host_first_us;
    uint64_t             rx_host_last_us;
    bool                 rx_has_ts;
} BtDevice;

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

static int      s_bt_fd         = -1;
static int      s_bt_queue      = -1;
static bool     s_stop_watch_ok = false;
static bool     s_bt_registered = false;
static volatile bool s_bt_running = false;
static int      s_bt_reg_count      = 0;
static int      s_bt_edge_reg_count = 0;

static BtDevice s_devices[BT_MAX_DEVICES];
static void    *s_dev_mtx       = NULL;
static bool     s_dev_mtx_ok    = false;
static int      s_tx_stream_idx = -1; // protected by s_dev_mtx (checked by bt_wait_tx_idle)

static void            *s_tx_thread   = NULL;
static volatile bool    s_tx_running  = false;
static void            *s_tx_mtx      = NULL;
static void            *s_tx_cond     = NULL;
static bool             s_tx_sync_ok  = false;
static volatile bool    s_tx_signaled = false;

static volatile uint32_t s_ps4_idle_timeout_sec = 0;
static BtPendingAudioLog s_pending_log;

static void *bt_tx_thread_main(void *arg);

// -------------------------------------------------------------
// Locking & TX Wakeup Helpers
// -------------------------------------------------------------

static inline void dev_lock(void) {
    if (s_dev_mtx_ok) daemon_kernel_mutex_lock(&s_dev_mtx);
}

static inline void dev_unlock(void) {
    if (s_dev_mtx_ok) daemon_kernel_mutex_unlock(&s_dev_mtx);
}

static void bt_tx_wake(void) {
    if (s_tx_sync_ok) {
        daemon_kernel_mutex_lock(&s_tx_mtx);
        s_tx_signaled = true;
        daemon_kernel_cond_signal(&s_tx_cond);
        daemon_kernel_mutex_unlock(&s_tx_mtx);
    }
}

static void bt_device_reset_rx_stats(BtDevice *dev) {
    dev->rx_pkts          = 0;
    dev->rx_gap_max_us    = 0;
    dev->rx_ds_gap_max_us = 0;
    dev->rx_miss          = 0;
    dev->rx_dup           = 0;
    dev->rx_crc           = 0;
    dev->rx_prev_host_us  = 0;
    dev->rx_prev_seq      = 0;
    dev->rx_has_prev      = false;
    dev->rx_ts_first      = 0;
    dev->rx_ts_last       = 0;
    dev->rx_host_first_us = 0;
    dev->rx_host_last_us  = 0;
    dev->rx_has_ts        = false;
}

static void bt_device_init_entry(BtDevice *dev) {
    memset(dev, 0, sizeof(*dev));
    dev->vpad_slot            = -1;
    dev->out.player_slot      = 1;
    dev->motion_tilt_corr     = true;
    dev->motion_gyro_deadband = true;
    ds_calibration_set_defaults(&dev->calibration);
    ds_motion_reset(&dev->motion);
}

static void bt_device_reset_session(BtDevice *dev) {
    dev->calibration_attempts = 0;
    dev->calibration_valid    = false;
    dev->extended_mode        = false;
    dev->init_fade_step       = 0;
    dev->applied_initial_leds = false;
    dev->capacity_patched     = false;
    dev->output_errors        = 0;
    dev->output_unsupported   = false;
    dev->want_audio           = false;
    dev->want_audio_bt_id     = 0;
    dev->audio_armed          = false;
    dev->audio_start_failed   = false;
    dev->jack_reported        = false;
    dev->jack_seen_init       = false;
    dev->out.hp_audio_en      = false;
    dev->out_has_base         = false;
    __sync_fetch_and_and(&dev->pending_dirty, 0);
    ds_calibration_set_defaults(&dev->calibration);
    ds_motion_reset(&dev->motion);
    bt_device_reset_rx_stats(dev);
}

static void bt_devices_reset(void) {
    for (int i = 0; i < BT_MAX_DEVICES; ++i) {
        bt_device_init_entry(&s_devices[i]);
    }
}

static BtDevice *bt_dev_find_locked(uint64_t address) {
    for (int i = 0; i < BT_MAX_DEVICES; ++i) {
        if (s_devices[i].address == address) return &s_devices[i];
    }
    return NULL;
}

static BtDevice *bt_dev_acquire(uint64_t address) {
    dev_lock();
    for (int i = 0; i < BT_MAX_DEVICES; ++i) {
        if (s_devices[i].address == address) {
            BtDevice *d = &s_devices[i];
            if (d->releasing || d->disconnect_until != 0) {
                dev_unlock();
                return NULL;
            }
            dev_unlock();
            return d;
        }
    }
    for (int i = 0; i < BT_MAX_DEVICES; ++i) {
        if (s_devices[i].address == 0) {
            bt_device_init_entry(&s_devices[i]);
            s_devices[i].address         = address;
            s_devices[i].last_input_time = daemon_sys_time_us();
            dev_unlock();
            return &s_devices[i];
        }
    }
    dev_unlock();
    return NULL;
}

static void bt_wait_tx_idle(BtDevice *dev) {
    int dev_idx = (int)(dev - s_devices);
    for (int w = 0; w < 200; ++w) {
        dev_lock();
        bool busy = dev->tx_busy || (s_tx_stream_idx == dev_idx);
        dev_unlock();
        if (!busy) return;
        daemon_sys_usleep(2000);
    }
}

static void bt_dev_release(BtDevice *dev, bool restore_capacity) {
    if (!dev) return;

    dev_lock();
    if (!dev->address || dev->releasing) {
        dev_unlock();
        return;
    }
    dev->releasing          = true;
    dev->want_audio         = false;
    dev->audio_armed        = false;
    dev->audio_start_failed = false;
    int      vslot          = dev->vpad_slot;
    uint64_t mac            = dev->address;
    bool     cap_patched    = dev->capacity_patched;
    uint32_t orig_cap       = dev->original_capacity;
    dev_unlock();

    bt_tx_wake();
    bt_wait_tx_idle(dev);

    if (restore_capacity && cap_patched && mac != 0) {
        bt_kernel_set_capacity(mac, true, &orig_cap);
    }
    if (vslot >= 0) {
        vpad_slot_close(vslot);
    }

    dev_lock();
    bt_device_init_entry(dev);
    dev_unlock();
}

static void bt_disconnect_device(BtDevice *dev, const char *reason) {
    if (!dev) return;

    dev_lock();
    if (!dev->address || !dev->connected || dev->releasing) {
        dev_unlock();
        return;
    }
    uint64_t mac   = dev->address;
    int      vslot = dev->vpad_slot;
    bool     bound  = (vslot >= 0) && vpad_is_user_bound_slot(vslot);
    int      player = (vslot >= 0) ? vpad_get_assigned_slot_num(vslot) : 1;
    dev->want_audio    = false;
    dev->tx_flush_mode = 1; // disconnect: skip BT Sniff restore since radio is powering off
    dev_unlock();

    daemon_log(LOG_LEVEL_INFO, "DualSense BT (0x%llX): disconnecting (%s), closing Slot %d",
               (unsigned long long)mac, reason ? reason : "requested", vslot);

    bt_tx_wake();
    for (int w = 0; w < 40; ++w) {
        if (dev->tx_flush_mode == 0) break;
        daemon_sys_usleep(5000);
    }

    bt_dev_release(dev, false);

    // Park slot in 5s cooldown so late packets during radio teardown don't reopen a ghost pad
    dev_lock();
    bt_device_init_entry(dev);
    dev->address          = mac;
    dev->disconnect_until = daemon_sys_time_us() + BT_DISCONNECT_COOLDOWN_US;
    dev_unlock();

    // Clean physical power-off WITHOUT unpairing (0x8008620B ONLY — never 0x80086202!)
    if (s_bt_fd >= 0 && mac != 0) {
        uint64_t dmac = mac;
        long rc = daemon_syscall(SYS_IOCTL, s_bt_fd, BT_IOCTL_START_DISCONN, (long)&dmac);
        daemon_log(LOG_LEVEL_INFO, "DualSense BT (0x%llX): sceBtStartDisconnect(0x8008620B) = %ld",
                   (unsigned long long)mac, rc);
    }

    if (bound) {
        daemon_notify("DualSense (Player %d) Turned Off", player);
    } else {
        daemon_notify("DualSense Turned Off");
    }
}

// -------------------------------------------------------------
// Output State Updates (from Main Thread / vpad Callbacks)
// -------------------------------------------------------------

void bt_driver_set_idle_timeout_sec(uint32_t seconds) {
    if (s_ps4_idle_timeout_sec != seconds) {
        s_ps4_idle_timeout_sec = seconds;
        daemon_log(LOG_LEVEL_INFO, "bt_driver: PS4 idle auto power-off = %u s (%u min)",
                   seconds, seconds / 60U);
    }
}

void bt_driver_send_output_slot(int vpad_slot, uint8_t large, uint8_t small,
                                const uint8_t color[3], uint8_t led_brightness,
                                uint8_t player_slot, bool is_keepalive) {
    if (vpad_slot < 0) return;

    dev_lock();
    BtDevice *dev = NULL;
    for (int i = 0; i < BT_MAX_DEVICES; ++i) {
        if (s_devices[i].connected && !s_devices[i].releasing && s_devices[i].vpad_slot == vpad_slot) {
            dev = &s_devices[i];
            break;
        }
    }
    if (!dev || !dev->capacity_patched || dev->output_unsupported) {
        dev_unlock();
        return;
    }

    uint32_t mask = 0;
    if (!dev->out_has_base) {
        mask |= DS_DIRTY_ALL_BASE | DS_DIRTY_RUMBLE;
        dev->out_has_base = true;
    } else {
        if (large != dev->out.large || small != dev->out.small) {
            mask |= DS_DIRTY_RUMBLE;
            if (!is_keepalive) dev->rmb_in++;
        } else if (is_keepalive && (large > 0 || small > 0)) {
            mask |= DS_DIRTY_RUMBLE;
        }
        if (color[0] != dev->out.color[0] || color[1] != dev->out.color[1] || color[2] != dev->out.color[2]) {
            mask |= DS_DIRTY_LIGHTBAR;
        }
        if (led_brightness != dev->out.led_brightness || player_slot != dev->out.player_slot) {
            mask |= DS_DIRTY_LEDS;
        }
    }

    dev->out.large          = large;
    dev->out.small          = small;
    dev->out.color[0]       = color[0];
    dev->out.color[1]       = color[1];
    dev->out.color[2]       = color[2];
    dev->out.led_brightness = led_brightness;
    dev->out.player_slot    = (player_slot >= 1 && player_slot <= 4) ? player_slot : 1;

    if (mask != 0) {
        __sync_fetch_and_or(&dev->pending_dirty, mask);
    }
    dev_unlock();

    if (mask != 0) bt_tx_wake();
}

void bt_driver_set_hp_volume_slot(int vpad_slot, uint8_t raw_ps4_vol) {
    if (vpad_slot < 0) return;

    dev_lock();
    BtDevice *dev = NULL;
    for (int i = 0; i < BT_MAX_DEVICES; ++i) {
        if (s_devices[i].connected && !s_devices[i].releasing && s_devices[i].vpad_slot == vpad_slot) {
            dev = &s_devices[i];
            break;
        }
    }
    if (!dev) {
        dev_unlock();
        return;
    }

    uint8_t clamped = (raw_ps4_vol <= 0x7FU) ? raw_ps4_vol : 0x7FU;
    bool changed = (dev->out.hp_vol != clamped);
    dev->out.hp_vol = clamped;
    if (changed && dev->out.hp_audio_en) {
        __sync_fetch_and_or(&dev->pending_dirty, DS_DIRTY_VOL);
    }
    dev_unlock();

    if (changed) {
        daemon_log(LOG_LEVEL_INFO, "bt_driver: Slot %d headphone volume -> %u/127",
                   vpad_slot, (unsigned)clamped);
        bt_tx_wake();
    }
}

void bt_driver_set_motion_config_slot(int vpad_slot, bool reset_orient,
                                      bool tilt_corr, bool gyro_deadband) {
    if (vpad_slot < 0) return;
    // Called on the same main thread that runs bt_process_decoded_report
    for (int i = 0; i < BT_MAX_DEVICES; ++i) {
        BtDevice *dev = &s_devices[i];
        if (dev->connected && !dev->releasing && dev->vpad_slot == vpad_slot) {
            if (reset_orient) ds_motion_reset(&dev->motion);
            dev->motion_tilt_corr     = tilt_corr;
            dev->motion_gyro_deadband = gyro_deadband;
            break;
        }
    }
}

void bt_driver_disconnect_slot(int vpad_slot, const char *reason) {
    if (vpad_slot < 0) return;
    BtDevice *target = NULL;
    dev_lock();
    for (int i = 0; i < BT_MAX_DEVICES; ++i) {
        if (s_devices[i].connected && !s_devices[i].releasing && s_devices[i].vpad_slot == vpad_slot) {
            target = &s_devices[i];
            break;
        }
    }
    dev_unlock();
    if (target) bt_disconnect_device(target, reason);
}

// -------------------------------------------------------------
// /dev/bt VID/PID Registration & RX Packet Handling
// -------------------------------------------------------------

static int bt_ioctl_pair(unsigned long ioctl_cmd, uint16_t vid, uint16_t pid, const char *label) {
    struct { uint16_t vendor; uint16_t product; } pair = { vid, pid };
    long rc = daemon_syscall(SYS_IOCTL, s_bt_fd, ioctl_cmd, (long)&pair);
    daemon_log(LOG_LEVEL_INFO, "bt_driver: %s %s (0x%04X:0x%04X) = %ld",
               (ioctl_cmd == BT_IOCTL_REGISTER_PAIR) ? "register" : "unregister",
               label, vid, pid, rc);
    return (int)rc;
}

static void bt_process_decoded_report(BtDevice *dev, const uint8_t *raw_report, size_t raw_len) {
    uint64_t now_us = daemon_sys_time_us();
    DualSenseDecodedReport dec;
    int rc = ds_decode_bt_report(raw_report, raw_len, &dev->calibration, &dev->motion,
                                 dev->motion_tilt_corr, dev->motion_gyro_deadband,
                                 now_us, &dec);
    if (rc != 0) {
        if (rc == -1) dev->rx_crc++;
        if (dev->decode_drops < 5 || (dev->decode_drops % 250 == 0)) {
            daemon_log(LOG_LEVEL_WARN, "DualSense BT (0x%llX): decode failed (rc=%d len=%zu id=0x%02X drops=%u)",
                       (unsigned long long)dev->address, rc, raw_len, raw_report[0], dev->decode_drops);
        }
        dev->decode_drops++;
        return;
    }

    if (!dev->connected) {
        int slot = -1;
        if (vpad_slot_open_dev(VPAD_SOURCE_BT, dev->address, &slot) != 0 || slot < 0) {
            daemon_log(LOG_LEVEL_WARN, "DualSense BT 0x%llX: no virtual pad slot available",
                       (unsigned long long)dev->address);
            return;
        }

        dev_lock();
        dev->vpad_slot                = slot;
        dev->connected                = true;
        dev->last_calibration_attempt = now_us;
        dev->last_active_time         = now_us;
        dev->out.player_slot          = (uint8_t)vpad_get_assigned_slot_num(slot);
        dev_unlock();

        daemon_notify("DualSense Connected");
        daemon_log(LOG_LEVEL_INFO, "controller_connected: DualSense BT 0x%llX (Slot %d)",
                   (unsigned long long)dev->address, slot);

        uint32_t orig_cap = dev->original_capacity;
        int cap_rc = bt_kernel_set_capacity(dev->address, false, &orig_cap);
        if (cap_rc == 0) {
            dev_lock();
            dev->original_capacity = orig_cap;
            dev->capacity_patched  = true;
            dev_unlock();
            daemon_log(LOG_LEVEL_INFO, "DualSense BT (0x%llX): kernel link capacity -> 547B (orig=%u)",
                       (unsigned long long)dev->address, orig_cap);
            bt_tx_wake();
        } else {
            daemon_log(LOG_LEVEL_INFO, "DualSense BT (0x%llX): capacity patch unavailable (rc=%d), basic mode",
                       (unsigned long long)dev->address, cap_rc);
        }
    }

    dev->last_input_time = now_us;
    dev->extended_mode   = dec.extended;
    if (dec.user_active) dev->last_active_time = now_us;

    if (dec.extended) {
        // RX telemetry: arrival gap, sequence continuity, and 3 MHz hardware clock drift
        uint8_t seq = dec.rx_seq;
        dev->rx_pkts++;
        if (dev->rx_has_prev) {
            if (now_us > dev->rx_prev_host_us) {
                uint32_t g = (uint32_t)(now_us - dev->rx_prev_host_us);
                if (g > dev->rx_gap_max_us) dev->rx_gap_max_us = g;
            }
            if (dev->rx_has_ts) {
                uint32_t dg = (uint32_t)(dec.sensor_ts - dev->rx_ts_last) / 3U;
                if (dg < 2000000U && dg > dev->rx_ds_gap_max_us) dev->rx_ds_gap_max_us = dg;
            }
            uint8_t dseq = (uint8_t)(seq - dev->rx_prev_seq);
            if (dseq == 0) dev->rx_dup++;
            else if (dseq > 1) dev->rx_miss += (uint32_t)(dseq - 1);
        }
        dev->rx_prev_host_us = now_us;
        dev->rx_prev_seq     = seq;
        dev->rx_has_prev     = true;
        if (!dev->rx_has_ts) {
            dev->rx_ts_first      = dec.sensor_ts;
            dev->rx_host_first_us = now_us;
            dev->rx_has_ts        = true;
        }
        dev->rx_ts_last      = dec.sensor_ts;
        dev->rx_host_last_us = now_us;

        if (!dev->jack_seen_init || dev->jack_state != dec.jack_state) {
            dev->jack_seen_init = true;
            dev->jack_state     = dec.jack_state;
            daemon_log(LOG_LEVEL_INFO, "DualSense BT (0x%llX): 3.5mm jack_state=0x%02X (hp=%d mic=%d mute=%d)",
                       (unsigned long long)dev->address, dev->jack_state,
                       (dev->jack_state & 0x01) ? 1 : 0,
                       (dev->jack_state & 0x02) ? 1 : 0,
                       (dev->jack_state & 0x04) ? 1 : 0);
        }
        if (dev->vpad_slot >= 0) {
            vpad_set_battery_slot(dev->vpad_slot, dec.battery_status, dec.battery_pct);
        }
    }

    if (dev->vpad_slot >= 0) {
        vpad_send_data_slot(dev->vpad_slot, &dec.pad);
    }
}

static void bt_handle_input_packet(BtDevice *dev, const uint8_t *report, long result,
                                   uint32_t *drop_counter) {
    if (result == 43 && report[0] == 41 && report[2] == 5) {
        int rc = ds_parse_bt_calibration(report + 2, 41, &dev->calibration);
        if (rc == 0) {
            dev->calibration_valid = true;
            daemon_log(LOG_LEVEL_INFO, "DualSense BT (0x%llX): factory IMU calibration loaded",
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
        if (dev->reports_seen <= 3) {
            daemon_log(LOG_LEVEL_INFO, "DualSense BT (0x%llX): input packet #%u (id=0x%02X, len=%zu)",
                       (unsigned long long)dev->address, dev->reports_seen,
                       report[2], (size_t)(result - 2));
        }
        bt_process_decoded_report(dev, report + 2, (size_t)(result - 2));
        return;
    }

    if (*drop_counter < 5 || (*drop_counter % 500 == 0)) {
        daemon_log(LOG_LEVEL_INFO, "DualSense BT (0x%llX): packet skipped (res=%ld r0=%u r1=0x%02X r2=0x%02X)",
                   (unsigned long long)dev->address, result, (unsigned)report[0], report[1], report[2]);
    }
    (*drop_counter)++;
}

// -------------------------------------------------------------
// Audio Telemetry Publishing (Off-Thread Main-Loop Flush)
// -------------------------------------------------------------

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
            int64_t exp_ds = dt_us * 3LL;
            ds_ppm  = (int32_t)(((dt_ds - exp_ds) * 1000000LL) / exp_ds);
            has_ppm = true;
        }
        if (reset_rx) bt_device_reset_rx_stats(d);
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
    if (sdev) sdev->tx_last_rmb_in = cur_in;

    if (as.pkts == 0 && txs->drops == 0) {
        memset(txs, 0, sizeof(*txs));
        return;
    }

    if (direct_log) {
        bt_log_audio_stats_line(tag, dev_idx, false, &as, txs, d_in, hp_vol);
    } else if (!s_pending_log.ready) {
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

// -------------------------------------------------------------
// Blocking kevent RX & Periodic Housekeeping (Called from Main Loop)
// -------------------------------------------------------------

bool bt_driver_stop_watch_active(void) {
    return s_stop_watch_ok;
}

bool bt_driver_has_pending_idle_work(void) {
    if (s_pending_log.ready) return true;
    for (int i = 0; i < BT_MAX_DEVICES; ++i) {
        if (s_devices[i].disconnect_until != 0) return true;
    }
    return false;
}

void bt_driver_wait_and_poll(int timeout_ms, bool *out_stop_changed) {
    if (out_stop_changed) *out_stop_changed = false;
    if (!s_bt_running || s_bt_fd < 0 || s_bt_queue < 0) return;

    struct { long seconds; long nanoseconds; } timeout;
    const void *timeout_ptr = NULL; // NULL timespec = infinite wait (true 0 wakeups/sec idle)
    if (timeout_ms >= 0) {
        timeout.seconds     = timeout_ms / 1000;
        timeout.nanoseconds = (long)(timeout_ms % 1000) * 1000000L;
        timeout_ptr         = &timeout;
    }

    struct {
        uint64_t ident;
        short    filter;
        uint16_t flags;
        uint32_t fflags;
        long     data;
        void    *udata;
    } events[4];

    static uint32_t s_kevent_drop_cnt = 0;
    long ready = daemon_sys_kevent(s_bt_queue, NULL, 0, events, 4, timeout_ptr);

    bool bt_readable = false;
    for (long e = 0; e < ready; ++e) {
        if (events[e].filter == KQ_EVFILT_VNODE) {
            if (out_stop_changed) *out_stop_changed = true;
        } else if (events[e].filter == KQ_EVFILT_READ && events[e].ident == (uint64_t)s_bt_fd) {
            bt_readable = true;
        }
    }

    if (!bt_readable) return;

    uint8_t buffer[256];
    long count = daemon_sys_read(s_bt_fd, buffer, sizeof(buffer));
    if (count <= 0 || count > (long)sizeof(buffer)) return;

    for (long pos = 0; pos + 16 <= count; pos += 16) {
        uint8_t ev_type = buffer[pos];
        if (ev_type < 0x18 || ev_type > 0x20) continue;

        uint64_t address = 0;
        for (unsigned i = 0; i < 8; ++i) {
            address |= ((uint64_t)buffer[pos + 8 + i]) << (8 * i);
        }

        if (ev_type == 0x19) {
            dev_lock();
            BtDevice *existing = bt_dev_find_locked(address);
            bool active = (existing && existing->disconnect_until == 0 && !existing->releasing);
            int  vslot  = active ? existing->vpad_slot : -1;
            bool bound  = (vslot >= 0) && vpad_is_user_bound_slot(vslot);
            int  player = (vslot >= 0) ? vpad_get_assigned_slot_num(vslot) : 1;
            dev_unlock();

            if (active) {
                daemon_log(LOG_LEVEL_INFO, "DualSense BT (0x%llX): instant disconnect event (0x19), closing Slot %d",
                           (unsigned long long)address, vslot);
                bt_dev_release(existing, false);
                if (bound) daemon_notify("DualSense (Player %d) Disconnected", player);
                else       daemon_notify("DualSense Disconnected");
            }
            continue;
        }

        if (ev_type == 0x18) {
            dev_lock();
            BtDevice *existing = bt_dev_find_locked(address);
            if (existing && existing->disconnect_until == 0 && !existing->releasing) {
                bt_device_reset_session(existing);
            }
            dev_unlock();
            continue;
        }

        // Sony libSceBluetoothHid.sprx exact dispatch: read ONCE on 0x1F or 0x1B/0x1C with status 0x80
        bool should_read = (ev_type == 0x1F) ||
                           ((ev_type == 0x1B || ev_type == 0x1C) && buffer[pos + 1] == 0x80);
        if (!should_read) continue;

        uint8_t report[80];
        memset(report, 0, sizeof(report));
        struct {
            uint64_t address;
            void    *buffer;
            uint64_t capacity;
            uint64_t reserved;
        } req = { address, report, sizeof(report), 0 };

        long result = daemon_syscall(SYS_IOCTL, s_bt_fd, BT_IOCTL_READ_REPORT, (long)&req);
        if (result <= 0 || result > (long)sizeof(report)) continue;

        BtDevice *dev = bt_dev_acquire(address);
        if (!dev) continue;

        bt_handle_input_packet(dev, report, result, &s_kevent_drop_cnt);
    }
}

void bt_driver_housekeeping(void) {
    bt_flush_pending_audio_log();

    uint64_t now_us        = daemon_sys_time_us();
    uint64_t idle_limit_us = (uint64_t)s_ps4_idle_timeout_sec * 1000000ULL;

    bool any_want_audio = false;
    for (int i = 0; i < BT_MAX_DEVICES; ++i) {
        if (s_devices[i].connected && s_devices[i].want_audio) any_want_audio = true;
    }

    for (int i = 0; i < BT_MAX_DEVICES; ++i) {
        BtDevice *dev = &s_devices[i];
        if (!dev->address) continue;

        // Clear expired post-disconnect cooldown entry
        if (dev->disconnect_until != 0) {
            if (now_us >= dev->disconnect_until) {
                dev_lock();
                bt_device_init_entry(dev);
                dev_unlock();
            }
            continue;
        }

        if (dev->releasing) continue;

        // 1. Link-loss silence timeout
        uint64_t silence_limit = dev->extended_mode ? BT_EXTENDED_TIMEOUT_US : BT_BASIC_TIMEOUT_US;
        if (now_us - dev->last_input_time > silence_limit) {
            bool bound  = (dev->vpad_slot >= 0) && vpad_is_user_bound_slot(dev->vpad_slot);
            int  player = (dev->vpad_slot >= 0) ? vpad_get_assigned_slot_num(dev->vpad_slot) : 1;
            daemon_log(LOG_LEVEL_INFO,
                       "controller_disconnected: DualSense BT 0x%llX silent %llu ms, closing Slot %d",
                       (unsigned long long)dev->address,
                       (unsigned long long)((now_us - dev->last_input_time) / 1000ULL),
                       dev->vpad_slot);
            bt_dev_release(dev, false);
            if (bound) daemon_notify("DualSense (Player %d) Disconnected", player);
            else       daemon_notify("DualSense Disconnected");
            continue;
        }

        // 2. Native PS4 idle auto power-off (Settings > Power Save > Controller Off)
        if (dev->connected && idle_limit_us > 0 && dev->last_active_time > 0 &&
            (now_us - dev->last_active_time >= idle_limit_us)) {
            bt_disconnect_device(dev, "idle auto power-off");
            continue;
        }

        // 3. Request factory IMU calibration (Feature Report 0x05) once after init
        if (dev->connected && dev->capacity_patched && dev->applied_initial_leds &&
            !dev->calibration_valid && dev->calibration_attempts < 3 &&
            (now_us - dev->last_calibration_attempt >= 250000ULL)) {
            dev->last_calibration_attempt = now_us;
            dev->calibration_attempts++;
            struct { uint64_t address; uint8_t report_id; uint8_t reserved[7]; } freq;
            memset(&freq, 0, sizeof(freq));
            freq.address   = dev->address;
            freq.report_id = 0x05;
            long frc = daemon_syscall(SYS_IOCTL, s_bt_fd, BT_IOCTL_GET_FEATURE, (long)&freq);
            daemon_log(LOG_LEVEL_INFO, "DualSense BT (0x%llX): GET_FEATURE 0x05 attempt #%u = %ld",
                       (unsigned long long)dev->address, (unsigned)dev->calibration_attempts, frc);
        }

        // 4. Sync native PS4 3.5mm jack state once real PS4 SetUserColor binding completes
        if (dev->connected && dev->vpad_slot >= 0 && dev->applied_initial_leds &&
            dev->jack_seen_init && vpad_is_user_bound_slot(dev->vpad_slot)) {
            bool want_jack = (dev->jack_state & 0x01) != 0;

            if (want_jack && !dev->jack_reported) {
                if (!dev->want_audio && !any_want_audio && bt_audio_is_installed()) {
                    uint64_t bt_id = vpad_get_bt_id_slot(dev->vpad_slot);
                    if (bt_id != 0) {
                        bt_device_reset_rx_stats(dev);
                        dev_lock();
                        dev->out.hp_audio_en    = true;
                        dev->want_audio_bt_id   = bt_id;
                        dev->audio_armed        = false;
                        dev->audio_start_failed = false;
                        dev->audio_gen++;
                        dev->want_audio         = true;
                        __sync_fetch_and_or(&dev->pending_dirty, DS_DIRTY_AUDIO);
                        dev_unlock();
                        any_want_audio = true;
                        bt_tx_wake();
                    }
                } else if (dev->want_audio && dev->audio_armed) {
                    if (vpad_set_jack_slot(dev->vpad_slot, 1) == 0) {
                        dev->jack_reported = true;
                    } else {
                        dev_lock();
                        dev->out.hp_audio_en = false;
                        dev->want_audio      = false;
                        __sync_fetch_and_or(&dev->pending_dirty, DS_DIRTY_AUDIO);
                        dev_unlock();
                        bt_tx_wake();
                    }
                } else if (dev->want_audio && dev->audio_start_failed) {
                    dev_lock();
                    dev->out.hp_audio_en    = false;
                    dev->want_audio         = false;
                    dev->audio_start_failed = false;
                    dev_unlock();
                }
            } else if (!want_jack && (dev->jack_reported || dev->want_audio)) {
                if (dev->jack_reported) {
                    vpad_set_jack_slot(dev->vpad_slot, 0);
                    dev->jack_reported = false;
                }
                dev_lock();
                dev->out.hp_audio_en = false;
                dev->want_audio      = false;
                dev->audio_armed     = false;
                __sync_fetch_and_or(&dev->pending_dirty, DS_DIRTY_AUDIO);
                dev_unlock();
                bt_tx_wake();
            }
        }
    }
}

// -------------------------------------------------------------
// Unified Bluetooth TX Thread (Direct Kernel L2CAP Send + Fallback)
// -------------------------------------------------------------

static inline bool bt_rc_is_busy(long rc) {
    uint32_t u = (uint32_t)rc;
    return u == 0x802F3707U || u == 0x802F0B03U || u == 0x802F0B04U;
}

static long bt_tx_send_raw(BtDevice *dev, uint8_t report_id, const uint8_t *buf, size_t len) {
    if (!dev || !dev->address || len < 8) return -1;

    long rc;
    if (bt_kernel_has_l2cap_send()) {
        rc = bt_kernel_l2cap_send(dev->address, buf, len);
    } else {
        if (s_bt_fd < 0) return -1;
        struct {
            uint64_t    address;
            const void *buffer;
            uint64_t    size;
            uint64_t    report_id;
        } req = { dev->address, buf, (uint64_t)len, (uint64_t)report_id };
        rc = daemon_syscall(SYS_IOCTL, s_bt_fd, BT_IOCTL_SEND_REPORT, (long)&req);
    }

    if (rc == 0) {
        dev->rumble_seq = (uint8_t)((dev->rumble_seq + 1U) & 0x0FU);
    }
    return rc;
}

static long bt_tx_send_state_0x31(BtDevice *dev, const DualSenseOutState *st,
                                  uint8_t fade_cmd, uint32_t dirty_mask,
                                  bool clear_all, int max_busy_tries) {
    uint8_t out[78];
    ds_build_bt_0x31(dev->rumble_seq, st, fade_cmd, dirty_mask, clear_all,
                     (uint32_t)daemon_sys_time_us(), out);

    long rc = -1;
    for (int tries = 0; tries < max_busy_tries; ++tries) {
        rc = bt_tx_send_raw(dev, 0x31, out, sizeof(out));
        if (rc == 0 || !bt_rc_is_busy(rc)) break;
        daemon_sys_usleep(1000);
    }

    if (rc == 0) {
        dev->output_errors = 0;
    } else if (!bt_rc_is_busy(rc)) {
        if (++dev->output_errors >= 3) {
            dev->output_unsupported = true;
            daemon_log(LOG_LEVEL_WARN, "DualSense BT (0x%llX): disabling output reports after error 0x%lX",
                       (unsigned long long)dev->address, rc);
        }
    }
    return rc;
}

static bool bt_tx_begin_use(BtDevice *dev, uint64_t expected_mac, DualSenseOutState *out_snap) {
    dev_lock();
    if (dev->releasing || !dev->connected || dev->address == 0 ||
        (expected_mac != 0 && dev->address != expected_mac)) {
        dev_unlock();
        return false;
    }
    dev->tx_busy = true;
    if (out_snap) *out_snap = dev->out;
    dev_unlock();
    return true;
}

static void bt_tx_end_use(BtDevice *dev) {
    dev_lock();
    dev->tx_busy = false;
    dev_unlock();
}

static void *bt_tx_thread_main(void *arg) {
    (void)arg;
    daemon_log(LOG_LEVEL_INFO, "bt_driver: unified TX thread started (l2cap_direct=%d)",
               bt_kernel_has_l2cap_send() ? 1 : 0);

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

        // 1. Handle active audio stream stop transition
        if (stream_idx >= 0) {
            BtDevice *sdev = &s_devices[stream_idx];
            bool still_valid = sdev->connected && !sdev->releasing && sdev->want_audio &&
                               sdev->address == stream_mac && sdev->audio_gen == seen_agen &&
                               sdev->tx_flush_mode == 0;
            if (!still_valid) {
                bt_tx_publish_audio_stats("final", sdev, &txs, true);
                bt_audio_stop();
                DualSenseOutState snap;
                if (bt_tx_begin_use(sdev, stream_mac, &snap)) {
                    if (sdev->capacity_patched && !sdev->output_unsupported) {
                        snap.hp_audio_en = false;
                        uint8_t fmode = sdev->tx_flush_mode;
                        bool clear_all = (fmode != 0);
                        uint32_t stop_mask = clear_all ? (DS_DIRTY_ALL_BASE | DS_DIRTY_RUMBLE | DS_DIRTY_AUDIO)
                                                       : (DS_DIRTY_AUDIO | DS_DIRTY_INIT_CFG);
                        bt_tx_send_state_0x31(sdev, &snap, 0, stop_mask, clear_all, 25);
                        // Restore BT Sniff on normal unplug OR daemon shutdown (fmode==2); skip only on power-off (fmode==1)
                        if (fmode != 1U) {
                            bt_kernel_set_audio_link_mode(stream_mac, false);
                        }
                        __sync_fetch_and_and(&sdev->pending_dirty, ~stop_mask);
                    }
                    bt_tx_end_use(sdev);
                }
                if (sdev->tx_flush_mode != 0) sdev->tx_flush_mode = 0;
                dev_lock();
                s_tx_stream_idx = -1;
                dev_unlock();
                stream_idx = -1;
                stream_mac = 0;
            }
        }

        // 2. Service non-streaming devices (flush-off, audio start, PS5 connect fade, dirty 0x31)
        bool need_init_timer = false;
        for (int i = 0; i < BT_MAX_DEVICES; ++i) {
            BtDevice *dev = &s_devices[i];

            if (dev->tx_flush_mode != 0) {
                DualSenseOutState snap;
                if (bt_tx_begin_use(dev, 0, &snap)) {
                    if (dev->capacity_patched && !dev->output_unsupported) {
                        snap.hp_audio_en = false;
                        bt_tx_send_state_0x31(dev, &snap, 0,
                                              DS_DIRTY_ALL_BASE | DS_DIRTY_RUMBLE | DS_DIRTY_AUDIO,
                                              true, 15);
                        __sync_fetch_and_and(&dev->pending_dirty, 0);
                    }
                    bt_tx_end_use(dev);
                }
                dev->tx_flush_mode = 0;
                continue;
            }

            if (!dev->connected || dev->releasing || !dev->capacity_patched || dev->output_unsupported) {
                continue;
            }

            // Start streaming when requested and no other stream is active (TX thread solely owns bt_audio)
            if (stream_idx < 0 && dev->want_audio && !dev->audio_armed &&
                !dev->audio_start_failed && dev->applied_initial_leds) {
                DualSenseOutState snap;
                if (bt_tx_begin_use(dev, 0, &snap)) {
                    uint64_t bt_id = dev->want_audio_bt_id;
                    if (!bt_audio_start(bt_id)) {
                        dev->audio_start_failed = true;
                        bt_tx_end_use(dev);
                        continue;
                    }
                    uint32_t dmask = (__sync_fetch_and_or(&dev->pending_dirty, 0) | DS_DIRTY_AUDIO | DS_DIRTY_INIT_CFG) & ~DS_DIRTY_RUMBLE;
                    bt_kernel_set_audio_link_mode(dev->address, true);
                    bool init_ok = (bt_tx_send_state_0x31(dev, &snap, 0, dmask, false, 25) == 0);
                    if (init_ok) {
                        __sync_fetch_and_and(&dev->pending_dirty, ~dmask);
                    }
                    bt_audio_flush();
                    dev->tx_last_rmb_in = dev->rmb_in;
                    dev_lock();
                    s_tx_stream_idx = i;
                    dev_unlock();
                    stream_idx          = i;
                    stream_mac          = dev->address;
                    seen_agen           = dev->audio_gen;
                    audio_pkt_ctr       = 0;
                    cur_hp_vol          = (snap.hp_vol <= 0x7FU) ? snap.hp_vol : 0x7FU;
                    sent_hp_vol         = init_ok ? cur_hp_vol : 0xFFU;
                    vol_next_us         = 0;
                    last_send_ns        = 0;
                    stats_next_ns       = daemon_sys_time_ns() + 30000000000ULL;
                    memset(&txs, 0, sizeof(txs));
                    dev->audio_armed    = true;
                    daemon_log(LOG_LEVEL_INFO, "bt_driver: unified 0x39 audio+state active on 0x%llX (vol=%u)",
                               (unsigned long long)stream_mac, (unsigned)snap.hp_vol);
                    bt_tx_end_use(dev);
                }
                continue;
            }

            if (i == stream_idx) continue;

            // Non-streaming device: Sony PS5 0xBC1958 3-step connect fade (32001 us) & dirty 0x31
            bool in_init    = !dev->applied_initial_leds;
            bool init_ready = in_init && (dev->init_fade_step == 0 || (now_us - dev->tx_last_init_us >= 32001ULL));
            uint32_t dmask  = __sync_fetch_and_or(&dev->pending_dirty, 0);
            if (in_init && !init_ready) need_init_timer = true;

            if (init_ready || (!in_init && dmask != 0)) {
                DualSenseOutState snap;
                if (bt_tx_begin_use(dev, 0, &snap)) {
                    uint8_t fade_cmd   = in_init ? (uint8_t)(dev->init_fade_step + 1U) : 0U;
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
                    bt_tx_end_use(dev);
                }
            }
        }

        // 3. Sleep event-driven on condvar when headphones are off (0 wakeups/sec idle)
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

        // 4. Driven directly by orbis_audiod's hardware 48 kHz clock (Sony PS5 0x6CE7E0 -> 0x6CE4A0)
        BtDevice *sdev = &s_devices[stream_idx];
        if (!sdev->connected || sdev->releasing || !sdev->want_audio ||
            sdev->address != stream_mac || sdev->audio_gen != seen_agen || sdev->tx_flush_mode != 0) {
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

        DualSenseOutState snap;
        if (!bt_tx_begin_use(sdev, stream_mac, &snap)) continue;

        // Sony PS5 0x6CF804 HP volume ramp: +-1 per 33333 us when >= 50
        uint8_t  target_vol = (snap.hp_vol <= 0x7FU) ? snap.hp_vol : 0x7FU;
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

        ds_build_bt_0x39(sdev->rumble_seq, &snap, state90_mask, cur_hp_vol, audio_pkt_ctr,
                         s_opus0, s_opus1, (uint32_t)vol_now_us, s_pkt);

        uint64_t send_start_ns = daemon_sys_time_ns();
        long send_rc = -1;
        for (int tries = 0; tries < 30; ++tries) {
            send_rc = bt_tx_send_raw(sdev, 0x39, s_pkt, sizeof(s_pkt));
            if (send_rc == 0) {
                audio_pkt_ctr = (uint8_t)(audio_pkt_ctr + 2U);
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
            if (bt_rc_is_busy(send_rc)) {
                txs.busy_retries++;
                daemon_sys_usleep(500);
            } else {
                break;
            }
        }
        bt_tx_end_use(sdev);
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
        BtDevice *sdev = &s_devices[stream_idx];
        bt_tx_publish_audio_stats("shutdown", sdev, &txs, true);
        bt_audio_stop();
        DualSenseOutState snap;
        if (bt_tx_begin_use(sdev, stream_mac, &snap)) {
            if (sdev->capacity_patched && !sdev->output_unsupported) {
                snap.hp_audio_en = false;
                bt_tx_send_state_0x31(sdev, &snap, 0, DS_DIRTY_ALL_BASE | DS_DIRTY_AUDIO, true, 15);
                bt_kernel_set_audio_link_mode(stream_mac, false);
            }
            bt_tx_end_use(sdev);
        }
        dev_lock();
        s_tx_stream_idx = -1;
        dev_unlock();
    }

    daemon_log(LOG_LEVEL_INFO, "bt_driver: unified TX thread stopped");
    return NULL;
}

// -------------------------------------------------------------
// Public Subsystem Lifecycle
// -------------------------------------------------------------

int bt_driver_init(int stop_dir_fd) {
    daemon_log(LOG_LEVEL_INFO, "bt_driver: initializing DualSense Bluetooth subsystem (max %d controllers)",
               BT_MAX_DEVICES);
    ds_crc32_init();
    bt_devices_reset();

    s_dev_mtx_ok = (daemon_kernel_mutex_init(&s_dev_mtx, "ds_dev_m") == 0);

    s_bt_fd = daemon_sys_open("/dev/bt", 2 /* O_RDWR */, 0);
    daemon_log(LOG_LEVEL_INFO, "bt_driver: open(/dev/bt) = %d", s_bt_fd);
    if (s_bt_fd < 0) return -2;

    s_bt_queue = daemon_sys_kqueue();
    if (s_bt_queue < 0) {
        daemon_log(LOG_LEVEL_ERROR, "bt_driver: kqueue() failed (%d)", s_bt_queue);
        daemon_sys_close(s_bt_fd);
        s_bt_fd = -1;
        return -3;
    }

    struct {
        uint64_t ident;
        short    filter;
        uint16_t flags;
        uint32_t fflags;
        long     data;
        void    *udata;
    } change = { (uint64_t)s_bt_fd, KQ_EVFILT_READ, KQ_EV_ADD, 0, 0, NULL };
    long krc = daemon_sys_kevent(s_bt_queue, &change, 1, NULL, 0, NULL);
    if (krc != 0) {
        daemon_log(LOG_LEVEL_ERROR, "bt_driver: kevent(bt_fd=%d) failed (%ld)", s_bt_fd, krc);
        daemon_sys_close(s_bt_queue); s_bt_queue = -1;
        daemon_sys_close(s_bt_fd);    s_bt_fd = -1;
        return -4;
    }

    s_stop_watch_ok = false;
    if (stop_dir_fd >= 0) {
        struct {
            uint64_t ident;
            short    filter;
            uint16_t flags;
            uint32_t fflags;
            long     data;
            void    *udata;
        } vchange = {
            (uint64_t)stop_dir_fd, KQ_EVFILT_VNODE,
            (uint16_t)(KQ_EV_ADD | KQ_EV_CLEAR),
            KQ_NOTE_WRITE | KQ_NOTE_EXTEND | KQ_NOTE_RENAME,
            0, NULL
        };
        long vrc = daemon_sys_kevent(s_bt_queue, &vchange, 1, NULL, 0, NULL);
        s_stop_watch_ok = (vrc == 0);
        daemon_log(LOG_LEVEL_INFO, "bt_driver: stop-dir EVFILT_VNODE = %ld (fd=%d)", vrc, stop_dir_fd);
    }

    // Subscribe ONLY to events we consume (excludes 0x20 TX-complete)
    uint64_t mask = (1ULL << 0x18) | (1ULL << 0x19) | (1ULL << 0x1B) | (1ULL << 0x1C) | (1ULL << 0x1F);
    long wrc = daemon_sys_write(s_bt_fd, &mask, sizeof(mask));
    if (wrc != (long)sizeof(mask)) {
        daemon_log(LOG_LEVEL_ERROR, "bt_driver: write(bt_fd mask) failed (%ld)", wrc);
        daemon_sys_close(s_bt_queue); s_bt_queue = -1;
        daemon_sys_close(s_bt_fd);    s_bt_fd = -1;
        return -5;
    }

    if (bt_kernel_patch_allowlist(false) != 0) {
        daemon_sys_close(s_bt_queue); s_bt_queue = -1;
        daemon_sys_close(s_bt_fd);    s_bt_fd = -1;
        return -6;
    }

    s_bt_reg_count      = (bt_ioctl_pair(BT_IOCTL_REGISTER_PAIR, SONY_VID, SONY_DUALSENSE_PID, "dualsense") == 0) ? 1 : 0;
    s_bt_edge_reg_count = (bt_ioctl_pair(BT_IOCTL_REGISTER_PAIR, SONY_VID, SONY_DUALSENSE_EDGE_PID, "dualsense_edge") == 0) ? 1 : 0;
    if (s_bt_reg_count == 0 && s_bt_edge_reg_count == 0) {
        bt_kernel_patch_allowlist(true);
        daemon_sys_close(s_bt_queue); s_bt_queue = -1;
        daemon_sys_close(s_bt_fd);    s_bt_fd = -1;
        return -7;
    }

    s_bt_registered = true;
    s_bt_running    = true;

    bt_kernel_resolve_syms_once();

    s_tx_sync_ok  = false;
    s_tx_signaled = false;
    if (daemon_kernel_mutex_init(&s_tx_mtx, "ds_tx_m") == 0 &&
        daemon_kernel_cond_init(&s_tx_cond, "ds_tx_c") == 0) {
        s_tx_sync_ok = true;
    } else {
        daemon_kernel_cond_destroy(&s_tx_cond);
        daemon_kernel_mutex_destroy(&s_tx_mtx);
    }

    s_tx_running = true;
    int trc = daemon_kernel_thread_create(&s_tx_thread, bt_tx_thread_main, NULL, "ds_bt_tx");
    if (trc != 0) {
        daemon_log(LOG_LEVEL_ERROR, "bt_driver: scePthreadCreate(ds_bt_tx) failed (0x%X)", (unsigned)trc);
        s_tx_running = false;
        s_tx_thread  = NULL;
    } else {
        int prc = daemon_kernel_thread_setprio(s_tx_thread, 256);
        daemon_log(LOG_LEVEL_INFO, "bt_driver: ds_bt_tx prio=256 rc=0x%X", (unsigned)prc);
    }

    return 0;
}

void bt_driver_shutdown(void) {
    if (!s_bt_running && s_bt_fd < 0 && !s_bt_registered) return;

    daemon_log(LOG_LEVEL_INFO, "bt_driver: shutting down...");
    s_bt_running = false;

    // Flush rumble/LED/audio clear_all to ALL connected controllers before stopping TX thread
    if (s_tx_running) {
        bool any_flush = false;
        dev_lock();
        for (int i = 0; i < BT_MAX_DEVICES; ++i) {
            if (s_devices[i].connected && !s_devices[i].releasing) {
                s_devices[i].want_audio    = false;
                s_devices[i].tx_flush_mode = 2; // shutdown: clear state AND restore BT Sniff
                any_flush = true;
            }
        }
        dev_unlock();

        if (any_flush) {
            bt_tx_wake();
            for (int w = 0; w < 50; ++w) {
                bool still_pending = false;
                for (int i = 0; i < BT_MAX_DEVICES; ++i) {
                    if (s_devices[i].tx_flush_mode != 0) { still_pending = true; break; }
                }
                if (!still_pending) break;
                daemon_sys_usleep(5000);
            }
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
        if (s_bt_reg_count)      bt_ioctl_pair(BT_IOCTL_UNREGISTER_PAIR, SONY_VID, SONY_DUALSENSE_PID, "dualsense");
        if (s_bt_edge_reg_count) bt_ioctl_pair(BT_IOCTL_UNREGISTER_PAIR, SONY_VID, SONY_DUALSENSE_EDGE_PID, "dualsense_edge");
        s_bt_reg_count      = 0;
        s_bt_edge_reg_count = 0;
        s_bt_registered     = false;
    }

    bt_kernel_patch_allowlist(true);

    if (s_bt_queue >= 0) { daemon_sys_close(s_bt_queue); s_bt_queue = -1; }
    if (s_bt_fd >= 0)    { daemon_sys_close(s_bt_fd);    s_bt_fd = -1; }
    s_stop_watch_ok = false;

    for (int i = 0; i < BT_MAX_DEVICES; ++i) {
        if (s_devices[i].address) {
            bt_dev_release(&s_devices[i], true);
        }
    }
    bt_devices_reset();

    if (s_dev_mtx_ok) {
        daemon_kernel_mutex_destroy(&s_dev_mtx);
        s_dev_mtx_ok = false;
    }
}

int bt_driver_connected_count(void) {
    int count = 0;
    for (int i = 0; i < BT_MAX_DEVICES; ++i) {
        if (s_devices[i].connected && !s_devices[i].releasing) count++;
    }
    return count;
}
