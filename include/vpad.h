#ifndef VPAD_H
#define VPAD_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "ds4.h"

#define VPAD_MAX_SLOTS 4

typedef enum {
    VPAD_SOURCE_NONE = 0,
    VPAD_SOURCE_BT
} VPadSource;

#ifdef __cplusplus
extern "C" {
#endif

int  vpad_slot_open_dev(VPadSource source, uint64_t device_key, int *out_slot);
void vpad_slot_close(int slot);
int  vpad_send_data_slot(int slot, const OrbisPadData *data);
int      vpad_set_battery_slot(int slot, uint8_t charge_status, uint8_t battery_pct);
int      vpad_set_jack_slot(int slot, uint8_t jack_type);
uint64_t vpad_get_bt_id_slot(int slot);
int      vpad_get_assigned_slot_num(int slot);
bool     vpad_is_user_bound_slot(int slot);
void vpad_shutdown(void);
void vpad_poll_rumble(void);
void vpad_check_logout(void);

#ifdef __cplusplus
}
#endif

#endif // VPAD_H
