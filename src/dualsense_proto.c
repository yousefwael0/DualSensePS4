/*
 * DualSensePS4 - Transport-Agnostic DualSense Protocol Codec & Sony IMU Fusion
 */

#include "dualsense_proto.h"
#include <math.h>
#include <string.h>

static uint32_t s_crc32_table[256];
static bool     s_crc32_ready = false;

void ds_crc32_init(void) {
    if (s_crc32_ready) return;
    for (uint32_t i = 0; i < 256; ++i) {
        uint32_t c = i;
        for (unsigned b = 0; b < 8; ++b) {
            c = (c >> 1) ^ (0xEDB88320U & (0U - (c & 1U)));
        }
        s_crc32_table[i] = c;
    }
    s_crc32_ready = true;
}

uint32_t ds_crc32(uint8_t prefix, const uint8_t *data, size_t len) {
    uint32_t crc = 0xFFFFFFFFU;
    crc = (crc >> 8) ^ s_crc32_table[(crc ^ prefix) & 0xFFU];
    for (size_t i = 0; i < len; ++i) {
        crc = (crc >> 8) ^ s_crc32_table[(crc ^ data[i]) & 0xFFU];
    }
    return ~crc;
}

static inline int16_t read_le16s(const uint8_t *p) {
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

void ds_calibration_set_defaults(DualSenseCalibration *cal) {
    if (!cal) return;
    for (int a = 0; a < 3; ++a) {
        cal->gyro_scale[a]  = (2000.0f * 0.01745329252f) / 32768.0f;
        cal->gyro_bias[a]   = 0.0f;
        cal->accel_scale[a] = 1.0f / 8192.0f;
        cal->accel_bias[a]  = 0.0f;
    }
}

void ds_motion_reset(DualSenseMotionState *motion) {
    if (!motion) return;
    motion->quat[0]        = 0.0f;
    motion->quat[1]        = 0.0f;
    motion->quat[2]        = 0.0f;
    motion->quat[3]        = 1.0f;
    motion->last_sensor_ts = 0;
    motion->has_sensor_ts  = false;
}

int ds_parse_bt_calibration(const uint8_t *report, size_t length, DualSenseCalibration *out_cal) {
    if (!report || !out_cal || length != 41 || report[0] != 5) return -1;

    uint32_t crc = ds_crc32(0xA3, report, 37);
    uint32_t expected = (uint32_t)report[37] | ((uint32_t)report[38] << 8) |
                        ((uint32_t)report[39] << 16) | ((uint32_t)report[40] << 24);
    if (crc != expected) return -2;

    int speed = (int)read_le16s(report + 19) + (int)read_le16s(report + 21);
    if (speed <= 0 || speed > 10000) return -3;

    DualSenseCalibration result;
    for (unsigned i = 0; i < 3; ++i) {
        int bias        = read_le16s(report + 1 + i * 2);
        int plus        = (int)read_le16s(report + 7 + i * 4) - bias;
        int minus       = (int)read_le16s(report + 9 + i * 4) - bias;
        int denominator = (plus < 0 ? -plus : plus) + (minus < 0 ? -minus : minus);
        int accel_plus  = read_le16s(report + 23 + i * 4);
        int accel_minus = read_le16s(report + 25 + i * 4);
        int range       = accel_plus - accel_minus;
        if (!denominator || range <= 0) return -3;
        result.gyro_scale[i]  = (float)speed * 0.01745329252f / (float)denominator;
        result.gyro_bias[i]   = (float)bias;
        result.accel_scale[i] = 2.0f / (float)range;
        result.accel_bias[i]  = (float)accel_plus - (float)range / 2.0f;
    }
    *out_cal = result;
    return 0;
}

// Sony PS4 libScePad.sprx @ 0x8700..0x8BD0 exact DS4 orientation fusion solver:
// Driven by DualSense's hardware 3 MHz sensor_timestamp (zero Bluetooth/kevent jitter).
static void ds_motion_update_sony(DualSenseMotionState *m,
                                  float gx, float gy, float gz,
                                  float ax, float ay, float az,
                                  uint32_t sensor_ts,
                                  bool tilt_correction) {
    float dt = 0.0f;
    if (m->has_sensor_ts) {
        uint32_t d_ticks = sensor_ts - m->last_sensor_ts;
        dt = (float)((double)d_ticks * (1.0 / 3000000.0));
    }
    m->last_sensor_ts = sensor_ts;
    m->has_sensor_ts  = true;

    if (dt <= 0.0f || dt > 0.1f) return;

    float qx = m->quat[0];
    float qy = m->quat[1];
    float qz = m->quat[2];
    float qw = m->quat[3];

    // 1. Gyroscope quaternion integration: q_new = normalize(q + 0.5 * q * (gx, gy, gz, 0) * dt)
    float half_dt = 0.5f * dt;
    float nx = qx + ( qw * gx + qy * gz - qz * gy) * half_dt;
    float ny = qy + ( qw * gy + qz * gx - qx * gz) * half_dt;
    float nz = qz + ( qw * gz + qx * gy - qy * gx) * half_dt;
    float nw = qw + (-qx * gx - qy * gy - qz * gz) * half_dt;

    float n_len = sqrtf(nx * nx + ny * ny + nz * nz + nw * nw);
    if (n_len > 1e-6f) {
        float inv = 1.0f / n_len;
        nx *= inv; ny *= inv; nz *= inv; nw *= inv;
    }

    // 2. Accelerometer tilt correction (Sony gate: | |a| - 1.0 | < 0.08 -> 0.92g..1.08g)
    float amag = sqrtf(ax * ax + ay * ay + az * az);
    if (tilt_correction && fabsf(amag - 1.0f) < 0.08f) {
        // Rotate body-frame accel into world frame: v = q_new * (ax, ay, az, 0) * conj(q_new)
        float tx = 2.0f * (ny * az - nz * ay);
        float ty = 2.0f * (nz * ax - nx * az);
        float tz = 2.0f * (nx * ay - ny * ax);

        float vx = ax + nw * tx + (ny * tz - nz * ty);
        float vy = ay + nw * ty + (nz * tx - nx * tz);
        float vz = az + nw * tz + (nx * ty - ny * tx);

        float vlen = sqrtf(vx * vx + vy * vy + vz * vz);
        if (vlen > 1e-6f) {
            float vinv = 1.0f / vlen;
            vx *= vinv; vy *= vinv; vz *= vinv;

            // Cross product with world +Y (0, 1, 0): (-vz, 0, +vx)
            float cross_len = sqrtf(vx * vx + vz * vz);
            if (cross_len > 0.01f) {
                float angle = atan2f(cross_len, vy);
                float rate  = (float)((double)dt / 0.008);
                if (rate > 2.0f) rate = 2.0f;
                float half_corr = 0.5f * (rate * 0.04f) * angle;

                float s = sinf(half_corr) / cross_len;
                float c = cosf(half_corr);
                float cx = -vz * s;
                float cz =  vx * s;

                // Left-multiply world-frame correction: q_out = (cx, 0, cz, c) * (nx, ny, nz, nw)
                float fx = c * nx + cx * nw - cz * ny;
                float fy = c * ny + cz * nx - cx * nz;
                float fz = c * nz + cz * nw + cx * ny;
                float fw = c * nw - cx * nx - cz * nz;

                float flen = sqrtf(fx * fx + fy * fy + fz * fz + fw * fw);
                if (flen > 1e-6f) {
                    float finv = 1.0f / flen;
                    nx = fx * finv; ny = fy * finv; nz = fz * finv; nw = fw * finv;
                }
            }
        }
    }

    m->quat[0] = nx;
    m->quat[1] = ny;
    m->quat[2] = nz;
    m->quat[3] = nw;
}

int ds_decode_bt_report(const uint8_t *report, size_t length,
                        const DualSenseCalibration *cal,
                        DualSenseMotionState *motion,
                        bool tilt_correction,
                        bool gyro_deadband,
                        uint64_t host_time_us,
                        DualSenseDecodedReport *out) {
    static const uint32_t dpad_map[9] = {
        DS4_BUTTON_DPAD_UP,
        DS4_BUTTON_DPAD_UP | DS4_BUTTON_DPAD_RIGHT,
        DS4_BUTTON_DPAD_RIGHT,
        DS4_BUTTON_DPAD_DOWN | DS4_BUTTON_DPAD_RIGHT,
        DS4_BUTTON_DPAD_DOWN,
        DS4_BUTTON_DPAD_DOWN | DS4_BUTTON_DPAD_LEFT,
        DS4_BUTTON_DPAD_LEFT,
        DS4_BUTTON_DPAD_UP | DS4_BUTTON_DPAD_LEFT,
        0
    };

    if (!report || !out) return -2;
    memset(out, 0, sizeof(*out));

    uint8_t simple[10];
    const uint8_t *data = NULL;
    bool extended = false;

    if ((length == 10 || length == 9) && report[0] == 0x01) {
        memset(simple, 0, sizeof(simple));
        for (unsigned i = 0; i < 4; ++i) simple[i] = report[i + 1];
        if (length == 10) {
            simple[4] = report[8];
            simple[5] = report[9];
        } else {
            simple[4] = (report[6] & 0x04) ? 255 : 0;
            simple[5] = (report[6] & 0x08) ? 255 : 0;
        }
        simple[7] = report[5];
        simple[8] = report[6];
        simple[9] = report[7] & 0x03;
        data = simple;
    } else if (length == 78 && report[0] == 0x31) {
        uint32_t expected_crc = (uint32_t)report[74] |
                                ((uint32_t)report[75] << 8) |
                                ((uint32_t)report[76] << 16) |
                                ((uint32_t)report[77] << 24);
        if (ds_crc32(0xA1, report, 74) != expected_crc) {
            return -1;
        }
        data     = report + 2;
        extended = true;
    } else {
        return -2;
    }

    unsigned direction = data[7] & 0x0F;
    if (direction > 8) return -2;

    OrbisPadData *ds4 = &out->pad;
    uint8_t lx = data[0], ly = data[1], rx = data[2], ry = data[3];
    ds4->leftStick.x     = lx;
    ds4->leftStick.y     = ly;
    ds4->rightStick.x    = rx;
    ds4->rightStick.y    = ry;
    ds4->analogButtons.l2 = data[4];
    ds4->analogButtons.r2 = data[5];

    ds4->buttons = dpad_map[direction];
    if (data[7] & 0x10) ds4->buttons |= DS4_BUTTON_SQUARE;
    if (data[7] & 0x20) ds4->buttons |= DS4_BUTTON_CROSS;
    if (data[7] & 0x40) ds4->buttons |= DS4_BUTTON_CIRCLE;
    if (data[7] & 0x80) ds4->buttons |= DS4_BUTTON_TRIANGLE;

    if (data[8] & 0x01) ds4->buttons |= DS4_BUTTON_L1;
    if (data[8] & 0x02) ds4->buttons |= DS4_BUTTON_R1;
    if (data[8] & 0x04) ds4->buttons |= DS4_BUTTON_L2;
    if (data[8] & 0x08) ds4->buttons |= DS4_BUTTON_R2;
    if (data[8] & 0x10) ds4->buttons |= DS4_BUTTON_SHARE;
    if (data[8] & 0x20) ds4->buttons |= DS4_BUTTON_OPTIONS;
    if (data[8] & 0x40) ds4->buttons |= DS4_BUTTON_L3;
    if (data[8] & 0x80) ds4->buttons |= DS4_BUTTON_R3;

    if (data[9] & 0x01) ds4->buttons |= DS4_BUTTON_PS;
    if (data[9] & 0x02) ds4->buttons |= DS4_BUTTON_TOUCHPAD;

    // Sony PS5/PS4 0xBC0E50 exact idle auto-off user-activity rule
    int dlx = (int)lx - 128; if (dlx < 0) dlx = -dlx;
    int dly = (int)ly - 128; if (dly < 0) dly = -dly;
    int drx = (int)rx - 128; if (drx < 0) drx = -drx;
    int dry = (int)ry - 128; if (dry < 0) dry = -dry;
    bool active = (ds4->buttons != 0 || dlx > 32 || dly > 32 || drx > 32 || dry > 32);

    ds4->connected = 1;
    ds4->timestamp = host_time_us;
    out->extended  = extended;

    if (extended) {
        out->rx_seq    = data[11];
        out->sensor_ts = (uint32_t)data[27] | ((uint32_t)data[28] << 8) |
                         ((uint32_t)data[29] << 16) | ((uint32_t)data[30] << 24);

        uint8_t raw_batt = data[52] & 0x0F;
        uint8_t batt_st  = (data[52] >> 4) & 0x0F;
        out->battery_status = (batt_st <= 2) ? batt_st : 5;
        out->battery_pct    = (batt_st == 2) ? 100 : (raw_batt < 10 ? (uint8_t)(raw_batt * 10 + 5) : 100);
        out->jack_state     = data[53];

        // Touchpad multitouch (DualSense 1920x1080 -> DS4 1920x942)
        uint8_t contacts = 0;
        for (unsigned i = 0; i < 2; ++i) {
            const uint8_t *pt = data + 32 + (i * 4);
            if (pt[0] & 0x80) continue;
            uint16_t raw_x = (uint16_t)pt[1] | (((uint16_t)(pt[2] & 0x0F)) << 8);
            uint16_t raw_y = (uint16_t)(pt[2] >> 4) | (((uint16_t)pt[3]) << 4);
            ds4->touch.touch[contacts].x      = (raw_x < 1920) ? raw_x : 1919;
            ds4->touch.touch[contacts].y      = (raw_y < 1080) ? (uint16_t)(((uint32_t)raw_y * 942ULL) / 1080ULL) : 941;
            ds4->touch.touch[contacts].finger = pt[0] & 0x7F;
            contacts++;
        }
        ds4->touch.fingers = contacts;
        if (contacts > 0) active = true;

        // IMU: OpenOrbis 'vel' (+0x1C) = accelerometer (g, +Y up), 'acell' (+0x28) = gyro (rad/s)
        int16_t raw_gyro[3], raw_accel[3];
        for (unsigned i = 0; i < 3; ++i) {
            raw_gyro[i]  = read_le16s(data + 15 + i * 2);
            raw_accel[i] = read_le16s(data + 21 + i * 2);
        }
        if (cal) {
            float gx = ((float)raw_gyro[0] - cal->gyro_bias[0]) * cal->gyro_scale[0];
            float gy = ((float)raw_gyro[1] - cal->gyro_bias[1]) * cal->gyro_scale[1];
            float gz = ((float)raw_gyro[2] - cal->gyro_bias[2]) * cal->gyro_scale[2];
            // Sony PS4 libScePad.sprx @ 0x865b..0x86c3: 1.0 deg/s per-axis angular velocity deadband
            if (gyro_deadband) {
                const float db = 0.017453292519943295f;
                if (fabsf(gx) < db) gx = 0.0f;
                if (fabsf(gy) < db) gy = 0.0f;
                if (fabsf(gz) < db) gz = 0.0f;
            }
            ds4->acell.x = gx;
            ds4->acell.y = gy;
            ds4->acell.z = gz;
            ds4->vel.x   = ((float)raw_accel[0] - cal->accel_bias[0]) * cal->accel_scale[0];
            ds4->vel.y   = ((float)raw_accel[1] - cal->accel_bias[1]) * cal->accel_scale[1];
            ds4->vel.z   = ((float)raw_accel[2] - cal->accel_bias[2]) * cal->accel_scale[2];
        }
        if (motion) {
            ds_motion_update_sony(motion,
                                  ds4->acell.x, ds4->acell.y, ds4->acell.z,
                                  ds4->vel.x,   ds4->vel.y,   ds4->vel.z,
                                  out->sensor_ts, tilt_correction);
            ds4->quat.x = motion->quat[0];
            ds4->quat.y = motion->quat[1];
            ds4->quat.z = motion->quat[2];
            ds4->quat.w = motion->quat[3];
        } else {
            ds4->quat.w = 1.0f;
        }
    } else {
        ds4->quat.w = 1.0f;
        ds4->vel.y  = 1.0f;
    }

    out->user_active = active;
    return 0;
}

void ds_pack_state(const DualSenseOutState *st, uint8_t fade_cmd,
                   uint32_t dirty_mask, bool clear_all,
                   uint32_t timestamp_us, uint8_t dst[63]) {
    memset(dst, 0, 63);

    if (fade_cmd != 0) {
        // Sony PS5 0xBC1958 connect lightbar fade exit: 1 (fade out) -> 2 (fade in) -> 3 (done)
        dst[38] |= 0x02;
        dst[41]  = fade_cmd;
    }

    if (dirty_mask & DS_DIRTY_RUMBLE) {
        dst[0]  |= 0x03; // PS5 Mode 3 (0xBC1540): COMPATIBLE_VIBRATION | Haptics select
        dst[38] |= 0x04; // COMPATIBLE_VIBRATION2
        dst[2]   = clear_all ? 0 : st->small;
        dst[3]   = clear_all ? 0 : st->large;
    }

    if (dirty_mask & DS_DIRTY_INIT_CFG) {
        dst[0]  |= 0x0C; // Trigger effects off (smooth standard DS4 feel)
        dst[1]  |= 0x42; // Power Save Control (0x02) + Motor Power Reduction (0x40, full power = 0)
        dst[9]   = 0x10; // Mute unused onboard mic for battery savings
        dst[10]  = 0x05;
        dst[21]  = 0x05;
        dst[36]  = 0x00; // Full trigger + rumble power (matches PS5 0xBC1FC1)
    }

    if (dirty_mask & DS_DIRTY_AUDIO) {
        dst[0] |= 0xF0;  // Mic vol + HP vol + Spk vol + audio routing path
        dst[1] |= 0x80;  // Speaker preamp / beamforming control
        if (st->hp_audio_en && !clear_all) {
            dst[4]  = (st->hp_vol <= 0x7F) ? st->hp_vol : 0x7F;
            dst[5]  = 0x00; // Controller speaker OFF (matches PS5 0xBC1540)
            dst[6]  = 0x00; // Mic volume OFF
            dst[7]  = 0x00; // HP stereo path, mic/EC/NR OFF
            dst[37] = 0x00; // Speaker preamp & beamforming OFF
        } else {
            dst[4] = dst[5] = dst[6] = dst[7] = dst[37] = 0x00;
        }
    } else if (dirty_mask & DS_DIRTY_VOL) {
        // Sony PS5 0x6CFBA0 live volume update: volume bits only (0x70), no routing/preamp reset
        dst[0] |= 0x70;
        dst[4]  = (st->hp_audio_en && !clear_all && st->hp_vol <= 0x7F) ? st->hp_vol : 0x00;
        dst[5]  = 0x00;
        dst[6]  = 0x00;
    }

    if (dirty_mask & DS_DIRTY_LEDS) {
        dst[1]  |= 0x10; // Player indicator LEDs
        dst[38] |= 0x01; // LED_BRIGHTNESS_CONTROL_ENABLE
        dst[42]  = (st->led_brightness <= 2) ? st->led_brightness : 0;

        uint8_t slot = st->player_slot;
        if (slot == 2)      dst[43] = 0x0A;
        else if (slot == 3) dst[43] = 0x15;
        else if (slot == 4) dst[43] = 0x1B;
        else                dst[43] = 0x04;
    }

    if (dirty_mask & DS_DIRTY_LIGHTBAR) {
        dst[1] |= 0x04; // Lightbar RGB
        if (!clear_all) {
            dst[44] = st->color[0];
            dst[45] = st->color[1];
            dst[46] = st->color[2];
        }
    }

    // PS5 0x6CFBA0 writes 32-bit LE timestamp at state[32..35]
    dst[32] = (uint8_t)(timestamp_us & 0xFFU);
    dst[33] = (uint8_t)((timestamp_us >> 8) & 0xFFU);
    dst[34] = (uint8_t)((timestamp_us >> 16) & 0xFFU);
    dst[35] = (uint8_t)((timestamp_us >> 24) & 0xFFU);
}

static void ds_finalize_bt_report(uint8_t report_id, uint8_t seq, uint8_t *buf, size_t len) {
    buf[0] = report_id;
    buf[1] = (uint8_t)((seq & 0x0FU) << 4);
    uint32_t crc = ds_crc32(0xA2, buf, len - 4);
    buf[len - 4] = (uint8_t)(crc & 0xFFU);
    buf[len - 3] = (uint8_t)((crc >> 8) & 0xFFU);
    buf[len - 2] = (uint8_t)((crc >> 16) & 0xFFU);
    buf[len - 1] = (uint8_t)((crc >> 24) & 0xFFU);
}

void ds_build_bt_0x31(uint8_t seq, const DualSenseOutState *st,
                      uint8_t fade_cmd, uint32_t dirty_mask, bool clear_all,
                      uint32_t timestamp_us, uint8_t out[78]) {
    memset(out, 0, 78);
    // Sony PS5 0x6CF619 standalone 0x31 framing: [0x31, seq<<4, 0x90, 0x3F, <63B state>]
    out[2] = 0x90;
    out[3] = 0x3F;
    ds_pack_state(st, fade_cmd, dirty_mask, clear_all, timestamp_us, &out[4]);
    ds_finalize_bt_report(0x31, seq, out, 78);
}

void ds_build_bt_0x39(uint8_t seq, const DualSenseOutState *st,
                      uint32_t state90_mask, uint8_t audio_vol, uint8_t audio_seq,
                      const uint8_t opus0[200], const uint8_t opus1[200],
                      uint32_t timestamp_us, uint8_t out[547]) {
    memset(out, 0, 547);
    size_t off = 2;

    // 1. Sony PS5 0x6CF6E0 order: optional 0x90 (63-byte controller state) FIRST
    if (state90_mask != 0) {
        out[off++] = 0x90;
        out[off++] = 63;
        ds_pack_state(st, 0, state90_mask, false, timestamp_us, &out[off]);
        off += 63;
    }

    // 2. Sony PS5 0x6CF6E0 exact 2-frame 0x91 header (no mic):
    //    [0x91, len=4, flags=0x66, ramped_vol, 0x50 (2-frame buf depth), audio_seq]
    out[off++] = 0x91;
    out[off++] = 4;
    out[off++] = 0x66;
    out[off++] = audio_vol;
    out[off++] = 0x50;
    out[off++] = audio_seq;

    // 3. Sony PS5 0x6CF9E0 + 0x6CE4A0: 0xD6 double Opus CELT frame (2 x 200 B)
    out[off++] = 0xD6;
    out[off++] = 200;
    memcpy(&out[off],       opus0, 200);
    memcpy(&out[off + 200], opus1, 200);

    ds_finalize_bt_report(0x39, seq, out, 547);
}
