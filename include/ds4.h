/*
 * DualShock 4 Controller Data Structures
 * Uses OpenOrbis definitions from orbis/_types/pad.h
 */

#ifndef DS4_H
#define DS4_H

#include <stdint.h>

// Include the actual OpenOrbis pad types
#include <orbis/_types/pad.h>

/*
 * Re-export OrbisPadButton values with DS4_ prefix for clarity
 * These match the actual PS4 SDK values
 */
#define DS4_BUTTON_L3           ORBIS_PAD_BUTTON_L3         // 0x0002
#define DS4_BUTTON_R3           ORBIS_PAD_BUTTON_R3         // 0x0004
#define DS4_BUTTON_OPTIONS      ORBIS_PAD_BUTTON_OPTIONS    // 0x0008
#define DS4_BUTTON_DPAD_UP      ORBIS_PAD_BUTTON_UP         // 0x0010
#define DS4_BUTTON_DPAD_RIGHT   ORBIS_PAD_BUTTON_RIGHT      // 0x0020
#define DS4_BUTTON_DPAD_DOWN    ORBIS_PAD_BUTTON_DOWN       // 0x0040
#define DS4_BUTTON_DPAD_LEFT    ORBIS_PAD_BUTTON_LEFT       // 0x0080
#define DS4_BUTTON_L2           ORBIS_PAD_BUTTON_L2         // 0x0100
#define DS4_BUTTON_R2           ORBIS_PAD_BUTTON_R2         // 0x0200
#define DS4_BUTTON_L1           ORBIS_PAD_BUTTON_L1         // 0x0400
#define DS4_BUTTON_R1           ORBIS_PAD_BUTTON_R1         // 0x0800
#define DS4_BUTTON_TRIANGLE     ORBIS_PAD_BUTTON_TRIANGLE   // 0x1000
#define DS4_BUTTON_CIRCLE       ORBIS_PAD_BUTTON_CIRCLE     // 0x2000
#define DS4_BUTTON_CROSS        ORBIS_PAD_BUTTON_CROSS      // 0x4000
#define DS4_BUTTON_SQUARE       ORBIS_PAD_BUTTON_SQUARE     // 0x8000
#define DS4_BUTTON_TOUCHPAD     ORBIS_PAD_BUTTON_TOUCH_PAD  // 0x100000

// Share button - not in enum, typically 0x01
#define DS4_BUTTON_SHARE        0x0001

// PS button - not in standard enum
#define DS4_BUTTON_PS           0x010000

/*
 * DS4 Analog stick constants
 */
#define DS4_STICK_MIN       0
#define DS4_STICK_CENTER    128
#define DS4_STICK_MAX       255

/*
 * DS4 Trigger constants
 */
#define DS4_TRIGGER_MIN     0
#define DS4_TRIGGER_MAX     255

#endif // DS4_H
