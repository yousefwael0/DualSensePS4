#ifndef DUALSENSEPS4_BT_DRIVER_H
#define DUALSENSEPS4_BT_DRIVER_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define BT_MAX_DEVICES 4

#ifdef __cplusplus
extern "C" {
#endif

int  bt_driver_init(void);
void bt_driver_wait_and_poll(int timeout_ms, bool *out_stop_changed);
bool bt_driver_stop_watch_active(void);
void bt_driver_shutdown(void);
int  bt_driver_connected_count(void);
void bt_driver_send_rumble_slot(int vpad_slot, uint8_t large, uint8_t small, const uint8_t color[3], uint8_t led_brightness);
void bt_driver_set_hp_volume_slot(int vpad_slot, uint8_t raw_ps4_vol);
void bt_driver_disconnect_slot(int vpad_slot, const char *reason);
void bt_driver_refresh_ps4_idle_setting(void);

#ifdef __cplusplus
}
#endif

#endif // DUALSENSEPS4_BT_DRIVER_H
