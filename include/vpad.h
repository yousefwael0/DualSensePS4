#ifndef VPAD_H
#define VPAD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "ds4.h"

#define VPAD_MAX_SLOTS 4

typedef enum {
    VPAD_SOURCE_NONE = 0,
    VPAD_SOURCE_BT
} VPadSource;

typedef struct {
    void (*on_output)(int vpad_slot, uint8_t large, uint8_t small,
                      const uint8_t color[3], uint8_t brightness,
                      uint8_t player_slot, bool is_keepalive);
    void (*on_hp_volume)(int vpad_slot, uint8_t raw_ps4_vol);
    void (*on_motion_config)(int vpad_slot, bool reset_orient,
                             bool tilt_corr, bool gyro_deadband);
    void (*on_disconnect)(int vpad_slot, const char *reason);
    void (*on_auto_power_off)(uint32_t seconds);
} VPadCallbacks;

#ifdef __cplusplus
extern "C" {
#endif

int      vpad_init(const VPadCallbacks *cbs);
void     vpad_shutdown(void);

int      vpad_slot_open_dev(VPadSource source, uint64_t device_key, int *out_slot);
void     vpad_slot_close(int slot);
int      vpad_send_data_slot(int slot, const OrbisPadData *data);
int      vpad_set_battery_slot(int slot, uint8_t charge_status, uint8_t battery_pct);
int      vpad_set_jack_slot(int slot, uint8_t jack_type);
uint64_t vpad_get_bt_id_slot(int slot);
int      vpad_get_assigned_slot_num(int slot);
bool     vpad_is_user_bound_slot(int slot);

// Polls PS4 RemoteSetting (10 ms cadence, matching Sony NPXS21006) and drains
// observed /dev/hid events (SetUserColor, SetJediVolumeGain, SetAutoPowerOffCount)
// plus push-driven libSceUserService logout events.
void     vpad_poll_remote_settings(void);

#ifdef __cplusplus
}
#endif

#endif // VPAD_H
