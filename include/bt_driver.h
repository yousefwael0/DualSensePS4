#ifndef DUALSENSEPS4_BT_DRIVER_H
#define DUALSENSEPS4_BT_DRIVER_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define BT_MAX_DEVICES 4

#ifdef __cplusplus
extern "C" {
#endif

int      bt_driver_init(void);
void     bt_driver_poll_step(void);
void     bt_driver_shutdown(void);
int      bt_driver_connected_count(void);
void     bt_driver_send_rumble_slot(int vpad_slot, uint8_t large, uint8_t small, const uint8_t color[3], uint8_t led_brightness);
void     bt_driver_disconnect_slot(int vpad_slot, const char *reason);
void     bt_driver_refresh_ps4_idle_setting(void);
uint64_t bt_driver_get_mac_for_slot(int vpad_slot);
long     bt_driver_send_audio_report(uint64_t mac, uint8_t report_id, uint8_t *buf, size_t len);
void     bt_driver_set_audio_link_mode(uint64_t mac, bool audio_active);

#ifdef __cplusplus
}
#endif

#endif // DUALSENSEPS4_BT_DRIVER_H
