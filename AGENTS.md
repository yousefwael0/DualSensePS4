# AGENTS.md — DualSensePS4

Minimal, DualSense-only GoldHEN background payload (~264 KB, 6 C files + minimal Xiph Opus CELT encoder) for jailbroken PS4 consoles (FW 9.00–13.52) that makes a PS5 DualSense (`054C:0CE6`, Edge `054C:0DF2`) behave over Bluetooth as close to a native DualShock 4 as the PS4 allows, including native wireless 3.5 mm headphone jack stereo audio.

## Repo Layout
- `src/main.c` — entry point, event-driven `kqueue` main loop (`bt_driver_wait_and_poll`), instant `EVFILT_VNODE` `/data/dualsenseps4/stop` clean-shutdown hook, connected-only logout & idle-setting checks.
- `src/bt_driver.c` + `include/bt_driver.h` — `/dev/bt` DualSense Bluetooth driver: blocking `kevent()` RX + `EVFILT_VNODE` stop-dir watch, kernel allowlist, boot-time dynamic `SceBtDriver` symbol resolution (`g_bt_ctx`, `bt_sdio_lock`/`bt_sdio_unlock`, HCI `cmd_fn`, `"22"` — zero hardcoded context offsets), 547-byte link capacity (restored only on daemon shutdown, never on dead-link disconnect) & on-demand audio ACL/Sniff tuning (full-EDR `0xCC18`), 256-entry CRC32 LUT, `0x31` report decoding, factory IMU calibration (`GET_FEATURE 0x05`), quaternion orientation, idle-only keep-alive, native PS4 idle auto-off, battery & 3.5 mm jack passthrough, and the **single unified real-time (`256`) event-driven Bluetooth TX thread** (`ds_bt_tx`, sleeping on `scePthreadCond` when headphones are off) owning 100% of `/dev/bt` `0x80206232` writes via one shared 63-byte `pack_dualsense_state()` builder with Sony `hid-playstation.c` per-field dirty flags (`0x31` when headphones are off; combined `0x39` with `0x91` buffer depth `96` + optional `0x90` state + `0xD6` Opus audio when headphones are on, plus always-on off-thread 30s detailed audio stats).
- `src/bt_audio.c` + `include/bt_audio.h` — pure PS4 headphone PCM capture & Opus CELT encoder (zero dependency on `bt_driver`): dynamically resolves `/dev/bt` `cdevsw`, raw `copyin`, `kernel_map`, `kmem_alloc`/`kmem_free`; installs a 176 B relocatable `d_ioctl` catcher (matching ONLY `0x80206216` for our virtual DS4 handle); drains into a 6144-frame FIFO (`10–16 ms` steady cushion `480..768` frames) with click-free 64-frame fade/crossfade ramps, peak/clip tracking, and gentle `±50 µs` pacing; resamples 512→480 via phase-continuous 4-tap Q14 Catmull-Rom cubic interpolation; encodes 2×200 B Opus CELT CBR 160 kbps (`complexity=5`) frames.
- `src/vpad.c` + `include/vpad.h` — virtual DualShock 4 bridge (`libScePad` / `libSceMbus` / `libSceUserService`), 1:1 input forwarding, rumble + raw RGB + `setting[12]` brightness polling, native `/dev/hid` kernel battery bridge (`vpad_set_battery_slot`), native `bus=8` MBus 3.5 mm jack notifications (`vpad_set_jack_slot`), native `jedi_set_volume_gain` Quick Menu headphone volume passthrough (per-slot polling), logout disconnect trigger. Zero dependency on `bt_audio`.
- `src/log.c` + `include/log.h` — syscall logging to `/data/dualsenseps4/dualsenseps4.log` (capped/truncated on boot if `> 256 KB`) and PS4 toast notifications.
- `src/daemon_syscalls.c` + `include/daemon_syscalls.h` — direct FreeBSD/Orbis syscalls, dynamic PRX loader (reusing host `libkernel` via syscall 592 for safe `scePthreadCreate`/`Join`/`Setprio` and `scePthreadMutex*`/`scePthreadCond*`), monotonic nanosecond clock.
- `third_party/opus/` — untouched minimal Xiph `libopus` v1.4 (BSD-3-Clause, `celt/` fixed-point encoder only; unused decoder code stripped via `--gc-sections`).
- `include/ds4.h` — OpenOrbis `OrbisPadData` / DS4 button flag definitions.
- `build.ps1` — compiles `src/*.c` and `third_party/opus/celt/*.c` into `bin/dualsenseps4.bin` (`-mno-red-zone`, `--gc-sections --strip-all`, 0 warnings with `-Wall`).
- `scripts/deploy.ps1` — builds, cleanly stops running daemon via `/data/dualsenseps4/stop`, pushes via GoldHEN BinLoader (`9090`), optionally installs to `/data/payloads/dualsenseps4.bin` (`-Install`), and tails `/data/dualsenseps4/dualsenseps4.log`.

## Native-First Design Rules
- Keep every input and output pure 1:1 passthrough. Never add INI configs, companion apps, stick deadzones, trigger thresholds/swaps, button combos, controller shortcuts, rumble caps/cutoffs, lightbar RGB scaling/clamping (`* 4`), fake touchpad click coordinates, virtual PS presses on connect, or periodic Bluetooth output keepalive spam.
- Always read PS4's own system settings (`libSceRegMgr`, `scePadVirtualDeviceGetRemoteSetting`) instead of inventing daemon-side settings.
- Keep zero compiler warnings (`-Wall`). Whenever adding or removing `.c` files, update both `build.ps1` and gitignored `compile_commands.json` so VS Code `clangd` stays green.

## Hard Safety & Regression Guardrails
- **NEVER call `/dev/bt` `ioctl 0x80086202`** (`sceBtDeleteRegisteredInfo`) — it unpairs the DualSense. Only use **`0x8008620B`** (`sceBtStartDisconnect(uint64_t mac)`).
- **NEVER call `sceMbusBindDeviceWithUserId` or `scePadSetConnection(1)` on connect** — breaks `SceShellCore` native Switch User ownership (lightbar turns red, buttons stop working on Account 2). Let PS4 own user binding; only disconnect physically when logged-in user count decreases (Log Out).
- **NEVER overwrite `OrbisPadData.acell` with resting gravity** — in OpenOrbis `OrbisPadData`, `vel` (offset `0x20`) is accelerometer/gravity and `acell` (offset `0x2C`) is gyroscope angular velocity.
- **DualSense output report `0x31`:** Keep v2 DS4-compatible rumble (`out[41] |= 0x04`) with raw `0..255` values. Always set `out[41] |= 0x01` whenever setting `out[45]` (`led_brightness` `0/1/2`), including `0` (Bright), so switching Medium/Dim back to Bright works.
- **Kernel patch guards & Ring-0 ABI:** Always compile with `-O2 -mno-red-zone` and mark every Ring-0 `SYS_KEXEC` callback (and every helper it calls) with `__attribute__((target("general-regs-only")))` so Clang never emits SSE/XMM instructions or external `memcpy`/`memset` calls inside Ring-0. Every `SYS_KEXEC` (`syscall 11`) callback receives `struct { void *function; struct Req *request; } *args` as arg 2. Always accept both unpatched and patched bytes (`0x044F`/`0x054C` allowlist, `24 FE`/`90 90` battery filter) so clean shutdown (`restore=1`) and live Wi-Fi hot-redeploy succeed without rebooting.
- **Measure live before guessing undocumented PS4 fields:** Temporary diagnostic builds must deploy via `.\scripts\deploy.ps1 -NoBuild` **without `-Install`** so `/data/payloads/dualsenseps4.bin` on the PS4 stays clean.

## Build & Live Wi-Fi Dev Loop (Windows)
- Toolchain: OpenOrbis (`OO_PS4_TOOLCHAIN=C:\OpenOrbis`) + LLVM (`C:\Program Files\LLVM\bin`). Shell is PowerShell 5.1 (use `;`, not `&&`).
- Target PS4: FW 13.52 (GoldHEN), IP stored in gitignored `.ps4ip`, FTP `2121`, BinLoader `9090`, AutoRun via `/data/GoldHEN/payloads.ini` (`/data/payloads/dualsenseps4.bin = 1`).
- Build locally (sandboxed): `.\build.ps1`
- Test live without touching installed payload (unsandboxed for LAN): `.\scripts\deploy.ps1 -NoBuild`
- Install permanently (only after live verification): `.\scripts\deploy.ps1 -NoBuild -Install`
- Tail log only: `.\scripts\deploy.ps1 -LogOnly`
- GitHub repo: `https://github.com/yousefwael0/DualSensePS4` (`origin`), `ChiricoG/OneFamily` (`upstream`). GitHub CLI is at `C:\Program Files\GitHub CLI\gh.exe`.

## Verified PS4 FW 13.52 Internals
- **`/dev/bt` ioctls & read events** (verified in `SceShellUI/eboot.bin` and `libSceBluetoothHid.sprx`):
  - `0x8004622B` / `0x8004622C`: register / unregister `{ uint16_t vid, pid }` filter
  - `0x8008620B`: `sceBtStartDisconnect(uint64_t mac)` — clean physical power-off without unpairing
  - `0x80086202`: `sceBtDeleteRegisteredInfo` — **UNPAIRS, NEVER CALL**
  - `0x8010622E` / `0x8010622F`: `GET_INPUT_REPORT` / `GET_FEATURE_REPORT` `{ uint64_t mac; uint8_t report_id; uint8_t pad[7]; }` (`0x05` = 41-byte factory IMU calibration)
  - `0x80206232`: send HID output report (`0x31`, 78 bytes + CRC32 seed `0xA2`; returns `0x802F3707` when busy and `0x802F3709` if size > link capacity, e.g. `0x36` 398B when cap=78)
  - `0x80206233`: read HID input / feature report (`report[0]=len`, `report[2]=id`)
  - `ev_type == 0x18` / `0x19`: instant BT connect / disconnect read event (16-byte record, MAC at bytes `8..15`)
- **`scePadVirtualDeviceGetRemoteSetting`** (20-byte struct, `libScePad.sprx @ 0x60a0`):
  - `setting[3..4]`: rumble `large` (strong), `small` (weak), raw `0..255`
  - `setting[5..7]`: raw logical RGB (`(12, 23, 29)` unbound, `(0, 0, 64)` Player 1 blue, `(64, 0, 0)` Player 2 red, full `0..255` in games)
  - `setting[12]`: per-controller `LightBarBaseBrightness` (`0` = Bright, `1` = Medium, `2` = Dim) — updates live from Quick Menu
  - `setting[16]`: `remote_active` bool
- **`/dev/hid` native battery pipeline** (verified in FW 13.52 kernel, `libSceHidControl.sprx`, `SceSysCore.elf`, `SceShellUI/eboot.bin`):
  - `scePadVirtualDeviceAddDevice` (`param.type = 1`) registers a virtual DS4 with `busType = 1`, `devType = 2`, `VID = 0x054C`, `PID = 0x05C4`, and `dev[0x18] = 3` (`conn_type = 3`, vs `2` for Remote Play).
  - `SceSysCore` queries `/dev/hid` `ioctl 0x8010480C` (`sceHidControlGetBatteryState`) → kernel `jedi_get_battery_state` (`+0x5F4C60` on 13.52) and fills `SceMbusDeviceInfo` offsets `0xD8` (`chargeStatus`) and `0xDC` (`batteryLevel`).
  - `jedi_get_battery_state` checks `(dev[0x18] & 0xFE) == 2` (`24 FE` at `+0x5F4CAD`); patching `24 FE` → `90 90` keeps Remote Play (`2`) skipped while letting virtual DS4 (`3`) return the 8-byte `{ uint32_t chargeStatus; uint8_t level; }` at `dev->state (+0x130) + 0x5EA0`.
  - Calling `jedi_notify_mbus_status(dev, 0, NULL)` (`+0x5FD9D0` on 13.52; self-locking) pushes `BATTERY_STATUS_CHANGED` to `SceSysCore` → `SceShellUI` (`onBatteryStatusChanged`), enabling native low-battery alerts at `chargeStatus == 0 && level <= 5`.
  - All offsets (`patch_addr`, `jedi_table`, `find_device`, `notify_status`, `dev_state_off`, `batt_off`) are resolved dynamically by AOB scan in `src/vpad.c` and restored on shutdown.
- **3.5 mm jack, native volume & Bluetooth Opus audio pipeline** (verified live on FW 13.52):
  - DualSense BT `0x31` input byte `data[53]` (`report[55]`) reports live 3.5 mm plug state (`0x01` = HP detect, `0x02` = MIC detect, `0x04` = mute).
  - Virtual DS4 synthetic `btAddr` (`0x4000000000000000 | handle` at `+0x5E8069`) has bit 62 cleared (`0x40` → `0x00`) so `SceSysCore` matches `bus=8` BT `JACK_CONNECTED`/`JACK_DISCONNECTED` events from `mbus_bt_notify` (`+0x5D47B0`, `jack_cmd=18`, `off=0`, `hp=1`), natively muting/unmuting TV HDMI and unlocking Quick Menu headphone controls.
  - `orbis_audiod` calls `/dev/bt` `ioctl 0x80206216` (`{ uint64_t addr, samples, len=768; uint32_t mode; }`) every 4.000 ms (192 stereo int16 frames @ 48 kHz) and ignores the return value. Our relocatable `cdevsw->d_ioctl` wrapper (allocated via `kmem_alloc(kernel_map, 0x8000)`, freed on stop) intercepts ONLY `req.addr == vpad_bt_id` via raw `copyin` (`+0x2BD790`), tail-calling Sony's original `bt_ioctl` (`+0x5B5860`) for everything else.
  - Quick Menu **Volume Control (Headphones)** calls `sceHidControlSetJediVolumeGain` → `jedi_set_volume_gain` (`+0x5F7B70`). Allowing `conn_type == 3` writes PS4's linear `0..127` byte into `JediState + 0x299` (dirty bit `0x04` at `+0x274`), forwarded 1:1 into DualSense hardware headphone DAC `r[7]`.
  - DualSense `0x39` double-packets (547 B, 2×200 B Opus CELT CBR 160 kbps, TOC `0xF4`, `0x7E` no-mic mask, `0xD6` jack sub-packet, optional `0x90` 63-byte state sub-packet, `0xA2` CRC-32) require link capacity `547` (`link+0x1574`) and active-audio HCI tuning (`0x040F -> 0xCC18` enabling 2-DH5/3-DH5, `0x080D -> 0x0001`, `0x0804` exit Sniff; restored to `0x3318`/`0x0005` on unplug). Keep `-ffunction-sections` off `src/*.c` so `bt_ioctl_wrapper_template` and `bt_ioctl_wrapper_end` stay contiguous.
- **PS4 Registry** (`libSceRegMgr.sprx`, `sceRegMgrGetInt`):
  - `0x02820400` (`SCE_REGMGR_ENT_KEY_SYSTEM_POWER_controller_off`): stored in **seconds** (`0`, `600`, `1800`, `3600`).
- **Disassembly & NID lookup:** Use `C:\Program Files\LLVM\bin\llvm-objdump.exe` on decrypted `.sprx`/`.elf` dumps; PS4 NIDs are `sha1(name + 518D64A635DED8C1E6B039B1C3E55230)` → first 8 bytes reversed → URL-safe base64 without `=`.

## Confirmed PS4 OS / Hardware Walls & Open Roadmap
- **Quick Menu "Turn Off Device" on PS4 controller icon:** `/dev/hid` ignores `scePadDisconnectPort` (`0x80084806`) on virtual pads; only the DualSense `/dev/bt` entry fires `ev_type == 0x19`.
- **Wake from Rest Mode / Cold Off via PS button:** Handled by PS4's separate standby chip while GoldHEN isn't running.
- **Bluetooth 3.5 mm microphone & controller speaker:** 3.5 mm headphone stereo output over Bluetooth is implemented and live-verified (single active headset at a time). 3.5 mm microphone input over BT remains out of scope (enabling DualSense BT mic duplex changes incoming report format/size), and controller speaker audio stays scoped to wired USB UAC1 (`#1`/`#2`).
- **Adaptive / haptic triggers:** Intentional non-goal — PS4 games don't support them, and locking triggers to one static mode via an external app defeats immersion.
- **Open GitHub Issues & Architecture Backlog:**
  - `#1` Wired USB DualSense support (`054C:0CE6`/`0DF2`, report `0x01`/`0x02`, clean BT ↔ USB handoff, check Feature Report `0x09` cable pairing).
  - **Backlog (do alongside `#1` USB):** Extract shared PS4 kernel-patcher helpers (kernel base `rdmsr`, ELF PHDR segment discovery, CR0 write-protect helper, and split `kernel_patch_jedi_battery` in `src/vpad.c`) into a clean shared `kernel.c` module.
  - **Backlog (future event-driven polish):**
    - Replace 25 ms `kernel_read_jedi_hp_vol` `SYS_KEXEC` poll (active only while headphones are plugged in) with a push-driven notification from `jedi_set_volume_gain` if we ever want zero volume polling.
    - Replace 1 Hz `sceUserServiceGetLoginUserIdList` logout poll with `sceUserServiceGetEvent` / `sceUserServiceRegisterEventCallback` (`SCE_USER_SERVICE_EVENT_TYPE_LOGOUT`) once its private callback ABI on FW 13.52 is reversed.
  - `#2` Controller speaker audio over USB (GoldHEN `.prx` hooking `libSceAudioOut` `PORT_TYPE_PADSPK` + DualSense UAC1 isochronous audio).
  - `#3` Match DualSense white player LEDs (`out[46]`) to PS4's actual player slot when paired alongside a real DS4.
  - `#5` User-friendly installation and auto-update flow (no manual FTP / `payloads.ini` editing; preserve other AutoRun entries).
- **Docs split:** Keep `README.md` plain and user-facing (no raw ioctls, offsets, or internal Sony function names); keep technical internals here in `AGENTS.md`.
