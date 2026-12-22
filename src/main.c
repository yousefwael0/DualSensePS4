/*
 * DualSensePS4 - Native DualSense daemon for PS4 (GoldHEN)
 */

#include "vpad.h"
#include "bt_driver.h"
#include "bt_audio.h"
#include "log.h"
#include "daemon_syscalls.h"
#include <stdbool.h>
#include <stdint.h>

#define DUALSENSEPS4_VERSION "1.2.3"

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

int main(int argc, char *argv[]) {
    (void)argc;
    (void)argv;

    daemon_log_init();
    daemon_log(LOG_LEVEL_INFO, "=== DualSensePS4 v" DUALSENSEPS4_VERSION " Starting ===");
    daemon_kernel_init();
    int main_prc = daemon_kernel_self_setprio(256);
    daemon_log(LOG_LEVEL_INFO, "Main input thread prio=256 rc=0x%X", (unsigned)main_prc);

    daemon_sys_mkdir("/data", 0777);
    daemon_sys_mkdir("/data/dualsenseps4", 0777);
    daemon_sys_mkdir("/user", 0777);
    daemon_sys_mkdir("/user/data", 0777);
    daemon_sys_mkdir("/user/data/dualsenseps4", 0777);

    // Clear any stale stop flag from a previous deploy cycle
    daemon_sys_unlink("/data/dualsenseps4/stop");
    daemon_sys_unlink("/user/data/dualsenseps4/stop");

    bt_audio_init();

    if (bt_driver_init() != 0) {
        daemon_log(LOG_LEVEL_ERROR, "DualSense Bluetooth Subsystem failed to initialize");
        daemon_notify("DualSensePS4: BT Init Failed");
        bt_audio_shutdown();
        daemon_log_close();
        return -1;
    }

    daemon_notify("DualSensePS4 Active");
    daemon_log(LOG_LEVEL_INFO, "=== Ready - Entering Event-Driven kqueue Loop ===");

    uint64_t last_logout_us    = 0;
    uint64_t last_idle_cfg_us  = 0;
    uint64_t last_stop_poll_us = 0;

    while (g_running) {
        int connected = bt_driver_connected_count();
        int wait_ms   = (connected > 0) ? 16 : 1000;
        bool stop_hint = false;

        bt_driver_wait_and_poll(wait_ms, &stop_hint);

        uint64_t now_us = daemon_sys_time_us();

        if (connected > 0 || bt_driver_connected_count() > 0) {
            vpad_poll_rumble();

            if (now_us - last_logout_us >= 1000000ULL) {
                last_logout_us = now_us;
                vpad_check_logout();
            }
            if (now_us - last_idle_cfg_us >= 2000000ULL) {
                last_idle_cfg_us = now_us;
                bt_driver_refresh_ps4_idle_setting();
            }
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
    daemon_log_close();

    return 0;
}
