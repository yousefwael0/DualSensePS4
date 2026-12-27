#ifndef DUALSENSEPS4_BT_DRIVER_H
#define DUALSENSEPS4_BT_DRIVER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define BT_MAX_DEVICES 4

#ifdef __cplusplus
extern "C" {
#endif

int  bt_driver_init(int stop_dir_fd);
void bt_driver_wait_and_poll(int timeout_ms, bool *out_stop_changed);
void bt_driver_housekeeping(void);
bool bt_driver_stop_watch_active(void);
bool bt_driver_has_pending_idle_work(void);
void bt_driver_shutdown(void);
int  bt_driver_connected_count(void);

void bt_driver_set_idle_timeout_sec(uint32_t seconds);
void bt_driver_send_output_slot(int vpad_slot, uint8_t large, uint8_t small,
                                const uint8_t color[3], uint8_t led_brightness,
                                uint8_t player_slot, bool is_keepalive);
void bt_driver_set_hp_volume_slot(int vpad_slot, uint8_t raw_ps4_vol);
void bt_driver_set_motion_config_slot(int vpad_slot, bool reset_orient,
                                      bool tilt_corr, bool gyro_deadband);
void bt_driver_disconnect_slot(int vpad_slot, const char *reason);

#ifdef __cplusplus
}
#endif

#endif // DUALSENSEPS4_BT_DRIVER_H
