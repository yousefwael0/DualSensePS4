/*
 * DualSensePS4 - Native DualSense daemon for PS4 (GoldHEN)
 */

#include "bt_audio.h"
#include "bt_driver.h"
#include "daemon_syscalls.h"
#include "log.h"
#include "vpad.h"
#include <stdbool.h>
#include <stdint.h>

#define DUALSENSEPS4_VERSION "1.3.0"

#define PS4_REG_CONTROLLER_OFF_KEY 0x02820400U // Settings > Power Save > Set Time Until Controllers Turn Off (seconds)

static volatile bool g_running = true;

static bool check_stop_signal(void) {
    int stop_fd = daemon_sys_open("/data/dualsenseps4/stop", 0 /* O_RDONLY */, 0);
    if (stop_fd < 0) {
        stop_fd = daemon_sys_open("/user/data/dualsenseps4/stop", 0 /* O_RDONLY */, 0);
    }
    if (stop_fd >= 0) {
        daemon_sys_close(stop_fd);
        daemon_sys_unlink("/data/dualsenseps4/stop");
        daemon_sys_unlink("/user/data/dualsenseps4/stop");
        daemon_log(LOG_LEVEL_INFO, "Stop signal received, shutting down cleanly...");
        daemon_notify("DualSensePS4 Stopped");
        return true;
    }
    return false;
}

static uint32_t read_initial_ps4_idle_setting(void) {
    int hRegMgr = 0;
    int (*get_int)(uint32_t key, int32_t *val) = NULL;
    if (daemon_sys_load_prx_common("libSceRegMgr.sprx", &hRegMgr) != 0 || hRegMgr == 0) {
        return 0;
    }
    if (daemon_sys_dlsym(hRegMgr, "sceRegMgrGetInt", (void **)&get_int) != 0 || !get_int) {
        return 0;
    }
    int32_t sec = 0;
    if (get_int(PS4_REG_CONTROLLER_OFF_KEY, &sec) == 0 && sec >= 0) {
        return (uint32_t)sec;
    }
    return 0;
}

int main(int argc, char *argv[]) {
    (void)argc;
    (void)argv;

    daemon_log_init();
    daemon_log(LOG_LEVEL_INFO, "=== DualSensePS4 v" DUALSENSEPS4_VERSION " Starting ===");

    daemon_kernel_init();
    daemon_log_enable_lock();

    int main_prc = daemon_kernel_self_setprio(256);
    daemon_log(LOG_LEVEL_INFO, "Main input thread prio=256 rc=0x%X", (unsigned)main_prc);

    daemon_sys_ensure_data_dirs();
    daemon_sys_unlink("/data/dualsenseps4/stop");
    daemon_sys_unlink("/user/data/dualsenseps4/stop");

    // Verify PS4 firmware BEFORE touching any kernel hooks or patches
    char fw_text[32] = {0};
    uint32_t fw_bcd = daemon_kernel_get_fw_bcd(fw_text, sizeof(fw_text));
    daemon_log(LOG_LEVEL_INFO, "PS4 firmware: 0x%04X (%s)", fw_bcd, fw_text[0] ? fw_text : "unknown");
    if (fw_bcd != 0 && fw_bcd < 0x0900U) {
        daemon_log(LOG_LEVEL_ERROR, "Unsupported firmware 0x%04X (requires FW 9.00+)", fw_bcd);
        daemon_notify("DualSensePS4: Requires FW 9.00+");
        daemon_log_close();
        return -1;
    }

    int stop_dir_fd = daemon_sys_open("/data/dualsenseps4", 0 /* O_RDONLY */, 0);
    if (stop_dir_fd < 0) {
        stop_dir_fd = daemon_sys_open("/user/data/dualsenseps4", 0 /* O_RDONLY */, 0);
    }

    // Read PS4 Power Save controller-off setting ONCE at boot; live changes come via /dev/hid observer
    bt_driver_set_idle_timeout_sec(read_initial_ps4_idle_setting());

    if (bt_audio_init() != 0) {
        daemon_log(LOG_LEVEL_WARN, "Headphone audio subsystem unavailable; controller input will still work");
    }

    VPadCallbacks cbs = {
        .on_output         = bt_driver_send_output_slot,
        .on_hp_volume      = bt_driver_set_hp_volume_slot,
        .on_motion_config  = bt_driver_set_motion_config_slot,
        .on_disconnect     = bt_driver_disconnect_slot,
        .on_auto_power_off = bt_driver_set_idle_timeout_sec,
    };
    if (vpad_init(&cbs) != 0) {
        daemon_log(LOG_LEVEL_ERROR, "Virtual DualShock 4 subsystem failed to initialize");
        daemon_notify("DualSensePS4: Pad Init Failed");
        bt_audio_shutdown();
        if (stop_dir_fd >= 0) daemon_sys_close(stop_dir_fd);
        daemon_log_close();
        return -1;
    }

    if (bt_driver_init(stop_dir_fd) != 0) {
        daemon_log(LOG_LEVEL_ERROR, "DualSense Bluetooth subsystem failed to initialize");
        daemon_notify("DualSensePS4: BT Init Failed");
        vpad_shutdown();
        bt_audio_shutdown();
        if (stop_dir_fd >= 0) daemon_sys_close(stop_dir_fd);
        daemon_log_close();
        return -1;
    }

    daemon_notify("DualSensePS4 Active");
    daemon_log(LOG_LEVEL_INFO, "=== Ready - Entering Event-Driven kqueue Loop ===");

    uint64_t last_vpad_poll_us = 0;
    uint64_t last_housekeep_us = 0;
    uint64_t last_stop_poll_us = 0;

    while (g_running) {
        int  connected = bt_driver_connected_count();
        // Match Sony PS4 Remote Play (NPXS21006 @ 0x3032D8): 10 ms cadence when active,
        // infinite block (-1 -> NULL timespec = 0 wakeups/sec) when completely idle.
        int  wait_ms;
        if (connected > 0) {
            wait_ms = 10;
        } else if (bt_driver_stop_watch_active() && !bt_driver_has_pending_idle_work()) {
            wait_ms = -1;
        } else {
            wait_ms = 250;
        }
        bool stop_hint = false;

        bt_driver_wait_and_poll(wait_ms, &stop_hint);

        uint64_t now_us = daemon_sys_time_us();

        if (connected > 0 || bt_driver_connected_count() > 0) {
            // Strictly rate-gated to 100 Hz (10 ms), never fired on every 4 ms BT input packet
            if (now_us - last_vpad_poll_us >= 10000ULL) {
                last_vpad_poll_us = now_us;
                vpad_poll_remote_settings();
            }
            if (now_us - last_housekeep_us >= 50000ULL) {
                last_housekeep_us = now_us;
                bt_driver_housekeeping();
            }
        } else if (now_us - last_housekeep_us >= 250000ULL) {
            // Expire disconnect cooldowns & flush final audio stats while idle
            last_housekeep_us = now_us;
            bt_driver_housekeeping();
        }

        if (stop_hint || (!bt_driver_stop_watch_active() && (now_us - last_stop_poll_us >= 250000ULL))) {
            last_stop_poll_us = now_us;
            if (check_stop_signal()) {
                g_running = false;
                break;
            }
        }
    }

    daemon_log(LOG_LEVEL_INFO, "Shutting down DualSensePS4...");
    bt_driver_shutdown();
    bt_audio_shutdown();
    vpad_shutdown();
    if (stop_dir_fd >= 0) daemon_sys_close(stop_dir_fd);
    daemon_log_close();

    return 0;
}
