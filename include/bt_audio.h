#ifndef BT_AUDIO_H
#define BT_AUDIO_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t pkts;
    uint32_t underruns;
    uint32_t trims;
    uint32_t fifo_min;
    uint32_t fifo_max;
    uint32_t clips;
    uint16_t in_peak;
} BtAudioStats;

int      bt_audio_init(void);
void     bt_audio_shutdown(void);
void     bt_audio_start(uint64_t vpad_bt_id);
void     bt_audio_flush(void);
void     bt_audio_stop(void);
bool     bt_audio_is_active(void);
bool     bt_audio_prefill_ready(void);
uint64_t bt_audio_produce_pair(uint8_t out_frame0[200], uint8_t out_frame1[200]);
void     bt_audio_take_stats(BtAudioStats *out);

#ifdef __cplusplus
}
#endif

#endif // BT_AUDIO_H
