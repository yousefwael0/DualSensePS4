# DualSensePS4

A lightweight (~280 KB) GoldHEN background payload forked from [OneFamily](https://github.com/ChiricoG/OneFamily) for jailbroken PS4 consoles (FW 9.00 – 13.52) that makes a PS5 DualSense work wirelessly over Bluetooth as close to a native DualShock 4 as the PS4 allows, including wireless 3.5 mm headphone jack audio.

Removed companion app, INI files and custom button combos.

## What works natively

- **1:1 input (250 Hz):** Sticks, D-pad, face buttons, L1/R1, analog + digital L2/R2, PS button, Create/Options, and 2-finger touchpad (mapped to match the DualShock 4's touchpad area).
- **Factory-calibrated motion:** 6-axis gyro and accelerometer using the DualSense's built-in factory calibration.
- **Natural DS4 rumble:** Full 1:1 vibration using DualSense's DualShock 4-compatible rumble mode. No artificial caps or 4-second cutoffs.
- **Native lightbar, player LEDs & brightness:** Full 1:1 PS4 lightbar colors in games, white player indicator LEDs matching the PS4's actual player slot (even alongside real DualShock 4 controllers), and PS4's Quick Menu **Bright / Medium / Dim** setting applied to both. (You'll notice low lightbar brightness on the home screen, that's expected.)
- **Account switching & per-user Log Out:** PS4 handles user switching across accounts natively, and logging out of an account cleanly powers off only that user's DualSense without unpairing it.
- **Native idle auto-off:** Follows PS4's own **Settings > Power Save > Set Time Until Controllers Turn Off** or the Quick Menu (Hold PS button) settings and powers off the DualSense when idle.
- **Native battery bars, charging & low-battery alerts:** Feeds the DualSense's real battery level and charging state directly into the PS4, so the Quick Menu battery bars, charging animation, and PS4's native low-battery notification all work without any extra plugins.
- **Wireless 3.5 mm headphone jack audio:** Plug stereo headphones straight into the DualSense over Bluetooth. The PS4 handles TV mute and unmute, Quick Menu **Volume Control (Headphones)**, and **Output to Headphones** (**All Audio** / **Chat Audio**) natively while audio streams to the DualSense's headphone jack.
- **Instant disconnect:** Detects when the DualSense powers off or disconnects right away.

## Why this exists (what changed from OneFamily)

This started as a fork of the great work done at [OneFamily](https://github.com/ChiricoG/OneFamily), which supports dozens of USB controllers and ships a companion `.pkg` app, hundreds of INI profiles, and custom translation layers.

I went for a different approach of perfecting only the DualSense to provide as close to a native DualShock 4 experience as possible on PS4 without fighting extra software, so I stripped the repo down to 9 focused C files (plus a minimal bundled Opus encoder for wireless headphone audio) and replaced the custom logic with native PS4 behavior:

1. **Removed the companion app, INI config layer, and all non-DualSense drivers.** Everything you'd want to configure (vibration, lightbar brightness, headphone volume, controller auto-off, button assignments) already exists in PS4 Settings. Standalone ~280 KB payload with no companion `.pkg` app.
2. **Made input and output pure 1:1 passthrough.** Removed artificial stick deadzones, trigger swaps, fake button combos, Mute-to-Touchpad remapping, fake touchpad clicks, 4-second rumble cutoffs, clipped lightbar colors, the extra virtual PS press on connect, and constant Bluetooth keepalive spam.
3. **Switched rumble to DualSense's DS4-compatible mode.** Old haptics mode made light rumbles feel harsh and maxed out; switching to DualSense's DualShock 4-compatible vibration mode matches a real DS4's feel.
4. **Stopped interfering with PS4 account ownership.** Removed forced account-binding overrides that broke Switch User, and added clean physical Bluetooth power-off on Log Out and idle timeout without unpairing.
5. **Wired directly into PS4's own settings.** Replaced hardcoded timeouts and manual brightness overrides by reading PS4's real controller auto-off setting and per-controller Bright / Medium / Dim setting directly.
6. **Fixed kernel and motion bugs.** Fixed the Bluetooth patch cleanup so the payload can stop and reload without rebooting, fixed resting gyro drift, and added proper DualSense factory motion calibration.

## Install/Update on PS4 (GoldHEN)

1. Download `dualsenseps4.bin` from [Releases](https://github.com/yousefwael0/DualSensePS4/releases/latest) (or compile it yourself) and copy it to `/data/payloads/dualsenseps4.bin` on your PS4.
2. Add `/data/payloads/dualsenseps4.bin` to `/data/GoldHEN/payloads.ini` (or enable AutoRun in GoldHEN Settings).
3. Pair your DualSense once in **PS4 Settings > Devices > Bluetooth Devices** (hold **Create + PS** until it flashes).

**Currently working on a more user-friendly installation/auto-update feature.**

## Build & live Wi-Fi deploy (Windows)

Requires LLVM (`clang`, `ld.lld`) and the [OpenOrbis PS4 Toolchain](https://github.com/OpenOrbis/OpenOrbis-PS4-Toolchain) (`OO_PS4_TOOLCHAIN`).

```powershell
# Compile bin/dualsenseps4.bin
.\build.ps1

# Hot-redeploy over Wi-Fi (stops running daemon cleanly, pushes to GoldHEN BinLoader, tails log)
.\scripts\deploy.ps1 -Ps4Ip [PS4_LOCAL_IP]

# Also install permanently to /data/payloads/dualsenseps4.bin
.\scripts\deploy.ps1 -Ps4Ip [PS4_LOCAL_IP] -Install
```

You can save your PS4 IP in a gitignored `.ps4ip` file in the repo root to skip `-Ps4Ip`.

## Known PS4 limits

- **No wake from Rest Mode / Cold Off via PS button:** Handled by PS4's separate standby chip while GoldHEN isn't running.
- **No Bluetooth 3.5 mm microphone or controller speaker:** Stereo headphone output works wirelessly over Bluetooth (one active headset at a time). 3.5 mm microphone input over Bluetooth is not supported, and controller speaker audio is planned for wired USB.
- **Quick Menu "Turn Off Device":** Use the DualSense ("Wireless Controller") entry — PS4 ignores disconnect requests on the virtual DualShock 4 entry.
- **No haptic triggers:** PS4 games do not support them. Adding support through an extra app only locks the triggers to one mode, which defeats the whole immersion idea.

## Contribution

I'm open and happy to review any pull requests and issues you may open. However, do note that I intended DualSensePS4 to be lightweight and provide as native of an experience as possible, so if I don't merge or implement your idea, you're always welcome to fork the project and tweak it to your liking.

## Credits

- [ChiricoG / OneFamily](https://github.com/ChiricoG/OneFamily) — original PS4 virtual-pad daemon and firmware allowlist foundation this project started from.
- **Diram1x** — DualSense Bluetooth protocol and PS4 Bluetooth packet research.
- [GeorgLegato / LinuxAudio4Dualsense5](https://github.com/GeorgLegato/LinuxAudio4Dualsense5) & [awalol / DS5Dongle](https://github.com/awalol/DS5Dongle) — DualSense Bluetooth Opus audio packet format research.
- [Xiph.Org libopus](https://opus-codec.org/) — BSD-licensed Opus CELT encoder used for wireless headphone audio.
