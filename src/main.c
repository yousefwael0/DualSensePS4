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

#define DUALSENSEPS4_VERSION "1.2.0"

static volatile bool g_running = true;

int main(int argc, char *argv[]) {
    (void)argc;
    (void)argv;

    daemon_log_init();
    daemon_log(LOG_LEVEL_INFO, "=== DualSensePS4 v" DUALSENSEPS4_VERSION " Starting ===");
    daemon_kernel_init();

    daemon_sys_mkdir("/data", 0777);
    daemon_sys_mkdir("/data/dualsenseps4", 0777);
    daemon_sys_mkdir("/user", 0777);
    daemon_sys_mkdir("/user/data", 0777);
    daemon_sys_mkdir("/user/data/dualsenseps4", 0777);

    // Clear any stale stop flag from a previous deploy cycle
    daemon_sys_unlink("/data/dualsenseps4/stop");
    daemon_sys_unlink("/user/data/dualsenseps4/stop");

    if (bt_driver_init() != 0) {
        daemon_log(LOG_LEVEL_ERROR, "DualSense Bluetooth Subsystem failed to initialize");
        daemon_notify("DualSensePS4: BT Init Failed");
        daemon_log_close();
        return -1;
    }

    bt_audio_init();

    daemon_notify("DualSensePS4 Active");
    daemon_log(LOG_LEVEL_INFO, "=== Ready - Entering DualSense BT Loop (250 Hz) ===");

    uint32_t loop_count = 0;

    while (g_running) {
        uint64_t loop_start_us = daemon_sys_time_us();

        bt_driver_poll_step();
        vpad_poll_rumble();

        // Check stop signal for clean Wi-Fi redeploy (~10 Hz = every 25 loops)
        if (++loop_count % 25 == 0) {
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
                g_running = false;
                break;
            }
        }

        // Check PS4 user logout (~every 1s) and PS4 native auto-off setting (~every 2s)
        if (loop_count % 250 == 0) {
            vpad_check_logout();
        }
        if (loop_count % 500 == 0) {
            bt_driver_refresh_ps4_idle_setting();
        }

        // Precision sleep to pace at 250 Hz (4000 us)
        uint64_t elapsed_us = daemon_sys_time_us() - loop_start_us;
        if (elapsed_us < 4000ULL) {
            daemon_sys_usleep((uint32_t)(4000ULL - elapsed_us));
        }
    }

    daemon_log(LOG_LEVEL_INFO, "Shutting down DualSensePS4...");
    bt_audio_shutdown();
    bt_driver_shutdown();
    vpad_shutdown();
    daemon_log_close();

    return 0;
}
