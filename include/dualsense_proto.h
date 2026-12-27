/*
 * DualSensePS4 - Transport-Agnostic DualSense Protocol Codec & Sony IMU Fusion
 */

#ifndef DUALSENSE_PROTO_H
#define DUALSENSE_PROTO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "ds4.h"

// Per-field output dirty flags (matches Sony hid-playstation.c dualsense_output_worker)
#define DS_DIRTY_RUMBLE   (1U << 0)
#define DS_DIRTY_LIGHTBAR (1U << 1)
#define DS_DIRTY_LEDS     (1U << 2)
#define DS_DIRTY_AUDIO    (1U << 3)
#define DS_DIRTY_INIT_CFG (1U << 4)
#define DS_DIRTY_VOL      (1U << 5)
#define DS_DIRTY_ALL_BASE (DS_DIRTY_LIGHTBAR | DS_DIRTY_LEDS | DS_DIRTY_INIT_CFG)

typedef struct {
    float gyro_scale[3];
    float gyro_bias[3];
    float accel_scale[3];
    float accel_bias[3];
} DualSenseCalibration;

typedef struct {
    float    quat[4];         // x, y, z, w
    uint32_t last_sensor_ts;  // DualSense 3 MHz hardware sensor timestamp
    bool     has_sensor_ts;
} DualSenseMotionState;

typedef struct {
    uint8_t large;
    uint8_t small;
    uint8_t color[3];
    uint8_t led_brightness;   // 0=Bright, 1=Medium, 2=Dim
    uint8_t player_slot;      // 1..4 (from PS4 SceSysCore SetUserColor)
    uint8_t hp_vol;           // 0..127 PS4 native headphone volume gain
    bool    hp_audio_en;      // true while 3.5mm headphone audio is active
} DualSenseOutState;

typedef struct {
    OrbisPadData pad;
    bool         extended;       // true for 78-byte 0x31 report, false for 9/10-byte 0x01
    bool         user_active;    // Sony PS5/PS4 0xBC0E50 idle activity rule
    uint8_t      battery_status; // PS4 chargeStatus: 0=discharging, 1=charging, 2=full, 5=invalid
    uint8_t      battery_pct;    // 0..100
    uint8_t      jack_state;     // DualSense data[53]: 0x01=HP, 0x02=MIC, 0x04=mute
    uint8_t      rx_seq;         // DualSense BT report counter byte
    uint32_t     sensor_ts;      // DualSense 3 MHz hardware sensor timestamp
} DualSenseDecodedReport;

void     ds_crc32_init(void);
uint32_t ds_crc32(uint8_t prefix, const uint8_t *data, size_t len);

void     ds_calibration_set_defaults(DualSenseCalibration *cal);
int      ds_parse_bt_calibration(const uint8_t *report, size_t length, DualSenseCalibration *out_cal);
void     ds_motion_reset(DualSenseMotionState *motion);

// Decode a DualSense Bluetooth report (0x31 78-byte or 0x01 9/10-byte).
// Returns 0 on success, -1 on CRC mismatch, -2 on unsupported/malformed report.
int      ds_decode_bt_report(const uint8_t *report, size_t length,
                             const DualSenseCalibration *cal,
                             DualSenseMotionState *motion,
                             bool tilt_correction,
                             bool gyro_deadband,
                             uint64_t host_time_us,
                             DualSenseDecodedReport *out);

// Pack the shared 63-byte DualSense output state payload (used by both 0x31 and 0x39).
void     ds_pack_state(const DualSenseOutState *st, uint8_t fade_cmd,
                       uint32_t dirty_mask, bool clear_all,
                       uint32_t timestamp_us, uint8_t dst[63]);

// Build a complete 78-byte Bluetooth 0x31 output report (including header and CRC-32).
void     ds_build_bt_0x31(uint8_t seq, const DualSenseOutState *st,
                          uint8_t fade_cmd, uint32_t dirty_mask, bool clear_all,
                          uint32_t timestamp_us, uint8_t out[78]);

// Build a complete 547-byte Bluetooth 0x39 audio+state report (including header and CRC-32).
void     ds_build_bt_0x39(uint8_t seq, const DualSenseOutState *st,
                          uint32_t state90_mask, uint8_t audio_vol, uint8_t audio_seq,
                          const uint8_t opus0[200], const uint8_t opus1[200],
                          uint32_t timestamp_us, uint8_t out[547]);

#endif // DUALSENSE_PROTO_H
