# DualSensePS4

A lightweight (~106 KB) GoldHEN background payload for jailbroken PS4 consoles (FW 9.00 – 13.52) that makes a PS5 DualSense work wirelessly over Bluetooth as close to a native DualShock 4 as the PS4 allows.

No companion app. No INI files. No custom button combos or fake overrides. Just 5 C files doing 1:1 passthrough and obeying PS4's own system settings.

## What works natively

- **250 Hz 1:1 input:** Sticks, D-pad, face buttons, L1/R1, analog + digital L2/R2, PS button, Create/Options, and 2-finger touchpad (remapped from 1920x1080 to DS4's 1920x942).
- **Factory-calibrated motion:** 6-axis gyro + accelerometer + 3D orientation quaternion using the DualSense's factory calibration (`GET_FEATURE 0x05`, including gyro bias subtraction).
- **Natural DS4 rumble:** Raw 0..255 passthrough using DualSense's v2 DS4-compatible vibration mode (`valid_flag2 |= 0x04`). No artificial caps or 4-second cutoffs.
- **Native lightbar & brightness:** Raw 1:1 PS4 RGB passthrough (games get full 0..255 colors) plus PS4's sidebar **Bright / Medium / Dim** setting (`setting[12]`) applied to both the lightbar and DualSense's white player LED.
- **Account switching & Log Out:** PS4 owns user binding natively. Switch User works across accounts, and logging out physically powers off the DualSense cleanly via Sony's `/dev/bt` `sceBtStartDisconnect` (`0x8008620B`) without unpairing.
- **Native idle auto-off:** Reads PS4's own **Settings > Power Save > Set Time Until Controllers Turn Off** (`0x02820400` via `libSceRegMgr.sprx`) dynamically and powers off the DualSense when idle.
- **Native battery bars, charging & low-battery alerts:** Feeds DualSense's real percentage and charging state into PS4's own `/dev/hid` battery path (`jedi_get_battery_state` + `jedi_notify_mbus_status`), so the Quick Menu battery bars, charging animation, and PS4's native low-battery notification all work without any extra `.prx` plugin.
- **Instant disconnect:** Handles `/dev/bt` disconnect events (`0x19`) immediately.

## Why this exists (what changed from OneFamily)

This started as a fork of [OneFamily](https://github.com/ChiricoG/OneFamily), which supports dozens of USB controllers and ships a companion `.pkg` app, hundreds of INI profiles, and custom translation layers.

I only wanted my DualSense to feel like a real DualShock 4 on PS4 without fighting extra software, so I stripped the repo down to 5 C files and replaced the custom logic with native PS4 behavior:

1. **Removed the companion app, INI config layer, and all non-DualSense drivers.** Everything you'd want to configure (vibration, lightbar brightness, controller auto-off, button assignments) already exists in PS4 Settings. Binary shrank from ~256 KB + `.pkg` app to ~106 KB standalone.
2. **Made input and output pure 1:1 passthrough.** Removed stick deadzone math, trigger thresholds/swaps, fake `Create+Options` / `Create+D-Pad` combos, Mute-to-Touchpad remapping, fake touchpad click coordinates, 4-second rumble cutoffs, lightbar `* 4` color clipping, the unwanted virtual PS press on connect, and 500 ms Bluetooth output spam.
3. **Switched rumble to DualSense v2 DS4-compatible mode.** Old v1 haptics made light rumbles feel harsh/maxed out; enabling `COMPATIBLE_VIBRATION2` (`out[41] |= 0x04`) with raw 0..255 values matches a real DS4's vibration feel.
4. **Stopped interfering with PS4 account ownership.** Removed forced `sceMbusBindDeviceWithUserId` / `scePadSetConnection(1)` calls that broke Switch User, and added clean physical Bluetooth power-off on user Log Out and idle timeout using Sony's verified `sceBtStartDisconnect` ioctl (`0x8008620B`).
5. **Wired directly into PS4's own settings.** Replaced hardcoded timeouts and manual brightness overrides by reading Sony's real registry key (`0x02820400`) for controller auto-off and `setting[12]` from `scePadVirtualDeviceGetRemoteSetting` for per-controller Bright / Medium / Dim.
6. **Fixed kernel and motion bugs.** Fixed the FW 9.00 / 11.00 / 13.52 allowlist patch guard so clean shutdown/restore works without rebooting, fixed resting gyro being overwritten with gravity, and added the missing `/dev/bt` `GET_FEATURE 0x05` (`0x8010622F`) request + gyro bias subtraction.

## Install on PS4 (GoldHEN)

1. Copy `bin/dualsenseps4.bin` to `/data/payloads/dualsenseps4.bin` on your PS4.
2. Add `/data/payloads/dualsenseps4.bin` to `/data/GoldHEN/payloads.ini` (or enable AutoRun in GoldHEN Settings).
3. Pair your DualSense once in **PS4 Settings > Devices > Bluetooth Devices** (hold **Create + PS** until it flashes).

## Build & live Wi-Fi deploy (Windows)

Requires LLVM (`clang`, `ld.lld`) and the [OpenOrbis PS4 Toolchain](https://github.com/OpenOrbis/OpenOrbis-PS4-Toolchain) (`OO_PS4_TOOLCHAIN`).

```powershell
# Compile bin/dualsenseps4.bin
.\build.ps1

# Hot-redeploy over Wi-Fi (stops running daemon cleanly, pushes to GoldHEN BinLoader, tails log)
.\scripts\deploy.ps1 -Ps4Ip 192.168.1.54

# Also install permanently to /data/payloads/dualsenseps4.bin
.\scripts\deploy.ps1 -Ps4Ip 192.168.1.54 -Install
```

You can save your PS4 IP in a gitignored `.ps4ip` file in the repo root to skip `-Ps4Ip`.

## Known PS4 limits

- **No wake from Rest Mode / Cold Off via PS button:** Handled by PS4's separate standby chip while GoldHEN isn't running.
- **No Bluetooth speaker / 3.5 mm audio:** DualSense uses proprietary HID audio packets over BT (wired USB speaker audio is tracked in Issues).
- **Quick Menu "Turn Off Device":** Use the DualSense ("Wireless Controller") entry — `/dev/hid` ignores disconnect requests on the virtual DS4 entry.

## Credits

- [ChiricoG / OneFamily](https://github.com/ChiricoG/OneFamily) — original PS4 virtual-pad daemon and firmware allowlist foundation this project started from.
- **Diram1x** — DualSense Bluetooth protocol and Orbis `bthid` link-capacity research.
