#ifndef BT_AUDIO_H
#define BT_AUDIO_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

int  bt_audio_init(void);
void bt_audio_shutdown(void);
void bt_audio_set_target(uint64_t vpad_bt_id, uint64_t ds_mac, bool active);
void bt_audio_set_volume(uint8_t raw_ps4_vol);

#ifdef __cplusplus
}
#endif

#endif // BT_AUDIO_H
