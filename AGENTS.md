# AGENTS.md — DualSensePS4

Minimal, DualSense-only GoldHEN background payload (~280 KB, 9 C files + minimal Xiph Opus CELT encoder) for jailbroken PS4 consoles (FW 9.00–13.52) that makes a PS5 DualSense (`054C:0CE6`, Edge `054C:0DF2`) behave over Bluetooth as close to a native DualShock 4 as the PS4 allows, including native wireless 3.5 mm headphone jack stereo audio.

## Repo Layout
- `src/main.c` — entry point, upfront FW 9.00+ guard, one-time boot read of PS4 `0x02820400` auto-off timer, real-time (`256`) event-driven `kqueue` main loop matching Sony Remote Play (`NPXS21006 @ 0x3032D8`) with strict 10 ms (`100 Hz`) `vpad_poll_remote_settings()` gating, 50 ms (`20 Hz`) `bt_driver_housekeeping()` gating, true 0-wakeup infinite `kevent` idle sleep when no controllers are connected, and `EVFILT_VNODE` `/data/dualsenseps4/stop` watcher.
- `src/daemon_syscalls.c` + `include/daemon_syscalls.h` — direct FreeBSD/Orbis syscalls (including typed 64-bit `daemon_sys_kqueue`/`daemon_sys_kevent` wrappers so variadic 7th-arg `NULL` never leaves upper-32-bit stack garbage), `daemon_sys_kexec`, `daemon_sys_load_prx_common`, `daemon_sys_ensure_data_dirs`, dynamic host `libkernel` wrappers (threads, mutexes, condvars, firmware BCD, notifications), monotonic nanosecond clock.
- `src/log.c` + `include/log.h` — mutex-protected syscall logging to `/data/dualsenseps4/dualsenseps4.log` (truncated on boot if `> 256 KB`) and PS4 toast notifications.
- `src/kernel.c` + `include/kernel.h` — shared Ring-0 (`RING0_FN` = `target("general-regs-only"), no_builtin`) PS4 kernel helpers: ELF64 `PT_LOAD` layout discovery, FreeBSD `cdevsw` anchor lookup (`"bt"`, `"hid"`), `.rodata` string lookup, `bt_hid_send_report` (`0x1574` + `0x802F3709`) anchor finder, shared `kernel_find_mem_helpers()` (`copyin`, `copyout`, `&kernel_map`, `kmem_alloc`, `kmem_free`), and CR0 write-protect toggle. Zero hardcoded firmware tables or scan windows.
- `src/dualsense_proto.c` + `include/dualsense_proto.h` — transport-agnostic DualSense codec: 256-entry CRC-32 LUT, factory `0x05` IMU calibration parser, exact Sony PS4 `libScePad.sprx @ 0x8700..0x8BD0` orientation fusion solver driven by DualSense's hardware 3 MHz `sensor_timestamp`, BT `0x31`/`0x01` report decoder (`data[11]` BT RX counter, `data[52]` battery, `data[53]` 3.5 mm jack, Sony PS5/PS4 `0xBC0E50` idle activity rule), unified 63-byte `ds_pack_state()`, and standalone `0x31` / combined `0x39` packet builders.
- `src/bt_kernel.c` + `include/bt_kernel.h` — `SceBtDriver` Ring-0 operations: firmware-agnostic dynamic 5-pair allowlist patch, deterministic symbol resolution (`bt_hid_send_report` → `bt_l2cap_send` + exact `"C1#"` format string → `&g_bt_ctx`, `bt_sdio_lock`/`bt_sdio_unlock`, `copyin`, HCI `cmd_fn` + `"22"`), 547-byte link capacity, PS5 on-demand HCI audio link tuning (`0x040F -> 0x3C18`, `0x080D -> 0x0000`, `0x0804` exit Sniff; restored to `0x3318`/`0x0005` on unplug), and direct kernel `bt_kernel_l2cap_send()` (`flags = 0x10000000`, up to 30 in-flight, bypassing userspace `0x80206232`'s single-slot busy gate).
- `src/bt_audio.c` + `include/bt_audio.h` — pure PS4 headphone PCM capture & Opus CELT encoder (zero dependency on `bt_driver`): installs a 176 B relocatable `/dev/bt` `d_ioctl` catcher (matching ONLY `0x80206216` for our virtual DS4 handle); drains via raw `copyout` into a 6144-frame FIFO driven directly by `orbis_audiod`'s hardware 48 kHz clock with Sony PS5's exact 6→5 frame backlog cap (`0x6CE9C0`) and 2-frame ready trigger (`0x6CE4DA`); resamples 512→480 via 4-tap Q14 Catmull-Rom cubic interpolation; encodes continuous 2×200 B Opus CELT CBR 160 kbps frames. Owned exclusively by `bt_driver`'s TX thread.
- `src/vpad.c` + `include/vpad.h` — virtual DualShock 4 bridge (`libScePad` / `libSceMbus` / `libSceUserService`), decoupled from `bt_driver` via `VPadCallbacks`: pure 1:1 input forwarding, 1:1 rumble + RGB + `setting[12]` brightness polling (PS5 `0xBC230F`/`0xBCC9E0` 100%/50%/25% scaling, 1 s active-rumble refresh `0xBC18B6`), minimal 3-byte `/dev/hid` patch (2 B battery filter + 1 B virtual `btAddr` bit 62) + native `bus=8` MBus 3.5 mm jack notifications, 680 B relocatable `/dev/hid` `d_ioctl` observer (`0x80084824` `SetUserColor` → real user binding & P1–P4 white LEDs, `0x8010483D` `SetJediVolumeGain` → native Quick Menu headphone volume via `copyin`, `0x80044828` `SetAutoPowerOffCount` → live Power Save timer, `0x80384830` → zero-`SYS_KEXEC` `copyout` snapshot back to daemon), and push-driven `libSceUserService` event callback for per-user logout disconnect.
- `src/bt_driver.c` + `include/bt_driver.h` — `/dev/bt` DualSense Bluetooth driver: blocking `kevent()` RX matching PS4 `libSceBluetoothHid.sprx` (`0x18`/`0x19`/`0x1B`/`0x1C`/`0x1F` subscribe mask, single `0x80206233` read per input or `status==0x80` feature reply), mutex-protected (`s_dev_mtx`) device lifecycle, and the single unified real-time (`256`) event-driven Bluetooth TX thread (`ds_bt_tx`, sleeping on `scePthreadCond` when headphones are off) owning 100% of Bluetooth TX (direct `bt_kernel_l2cap_send` with `0x80206232` fallback, PS5 `0xBC1958` 3-step `32001 µs` connect fade, PS5 `0x6CF804`/`0x6CFBA0` `±1/33.3 ms` HP volume ramp and volume-only `0x70` live updates, always-on off-thread 30s telemetry) and exclusively owning `bt_audio_start/flush/stop/produce`.
- `third_party/opus/` — untouched minimal Xiph `libopus` v1.4 (BSD-3-Clause, `celt/` fixed-point encoder only; unused decoder code stripped via `--gc-sections`).
- `include/ds4.h` — OpenOrbis `OrbisPadData` / DS4 button flag definitions.
- `build.ps1` — compiles `src/*.c` and `third_party/opus/celt/*.c` into `bin/dualsenseps4.bin` (`-mno-red-zone`, `--gc-sections --strip-all`, 0 warnings with `-Wall`).
- `scripts/deploy.ps1` — builds, cleanly stops running daemon via `/data/dualsenseps4/stop`, pushes via GoldHEN BinLoader (`9090`), optionally installs to `/data/payloads/dualsenseps4.bin` (`-Install`), and tails `/data/dualsenseps4/dualsenseps4.log`.

## Native-First Design Rules
- **Dump-backed logic only (zero invented shortcuts):** Every timing, flag, byte value, buffer rule, rate-limit, filter, and optimization must be backed by what Sony's PS4/PS5 dumps actually do. Never silently invent shortcuts (like silence-skipping Opus frames, custom pacing/trim hacks, or made-up intervals). If a PS4-side bridge genuinely has no Sony equivalent, flag it explicitly to Yousef before adding it.
- Keep every input and output pure 1:1 passthrough. Never add INI configs, companion apps, stick deadzones, trigger thresholds/swaps, button combos, controller shortcuts, rumble caps/cutoffs, lightbar RGB scaling/clamping (`* 4`), fake touchpad click coordinates, virtual PS presses on connect, or periodic Bluetooth output keepalive spam.
- Always use PS4's own system state and events (`libSceRegMgr`, `/dev/hid` observer, `libSceUserService`, `scePadVirtualDeviceGetRemoteSetting`) instead of inventing heuristics or daemon-side settings.
- Keep zero compiler warnings (`-Wall`). Whenever adding or removing `.c` files, update both `build.ps1` and gitignored `compile_commands.json` so VS Code `clangd` stays green.

## Hard Safety & Regression Guardrails
- **NEVER call `/dev/bt` `ioctl 0x80086202`** (`sceBtDeleteRegisteredInfo`) — it unpairs the DualSense. Only use **`0x8008620B`** (`sceBtStartDisconnect(uint64_t mac)`).
- **NEVER call `sceMbusBindDeviceWithUserId` or `scePadSetConnection(1)` on connect** — breaks `SceShellCore` native Switch User ownership. Let PS4 own user binding; only disconnect physically when that user logs out.
- **NEVER overwrite `OrbisPadData.acell` with resting gravity** — in OpenOrbis `OrbisPadData`, `vel` (`+0x1C`) is accelerometer/gravity (resting `+Y = 1.0f`, matching `NPXS21006` and `libScePad.sprx`) and `acell` (`+0x28`) is gyroscope angular velocity.
- **DualSense output report `0x31`:** Keep v2 DS4-compatible rumble (`dst[38] |= 0x04`) with raw `0..255` values. Always set `dst[38] |= 0x01` whenever setting `dst[42]` (`led_brightness` `0/1/2`), including `0` (Bright).
- **Kernel patch guards & Ring-0 ABI:** Always compile with `-O2 -mno-red-zone`, keep `-ffunction-sections` OFF `src/*.c` (so `bt_ioctl_wrapper_template..end` and `hid_ioctl_wrapper_template..end` stay contiguous), and mark every Ring-0 function definition with `RING0_FN` (`target("general-regs-only"), no_builtin`) so Clang never emits SSE/XMM instructions or `libc` (`strlen`/`memcpy`/`memset`) calls inside Ring-0. Always accept both unpatched and patched bytes (`0x044F`/`0x054C` allowlist, `24 FE`/`90 90` battery filter, `0x40`/`0x00` vaddr bit62) so clean shutdown and live Wi-Fi hot-redeploy succeed without rebooting.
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
- **`/dev/bt` ioctls, events & direct kernel L2CAP send** (`libSceBluetoothHid.sprx`, `SceBtDriver`):
  - `0x8004622B` / `0x8004622C`: register / unregister `{ uint16_t vid, pid }` filter
  - `0x8008620B`: `sceBtStartDisconnect(uint64_t mac)` — clean physical power-off without unpairing
  - `0x80086202`: `sceBtDeleteRegisteredInfo` — **UNPAIRS, NEVER CALL**
  - `0x8010622E` / `0x8010622F`: `GET_INPUT_REPORT` / `GET_FEATURE_REPORT` (`0x05` = 41-byte factory IMU calibration)
  - `0x80206232`: userspace HID output report (single-slot `link+0x1B bit0` busy gate returning `0x802F3707`; replaced by direct kernel `bt_l2cap_send`)
  - `0x80206233`: read HID input / feature report (`report[0]=len`, `report[2]=id`)
  - Event mask: `0x18` connect, `0x19` disconnect, `0x1B`/`0x1C` `GET` reply (`ev[1] == 0x80`), `0x1F` interrupt input; exclude `0x20` TX-complete.
  - Direct kernel `bt_l2cap_send(link, cid, "C1#", 0x10000000U, 1U, 0xA2U, kbuf, len)` (`+0x5AEB60` on 13.52, matching native DS4 audio & PS5 `0x6CFA30 -> 0x8CC0D0`): allows up to 30 (`0x1E`) in-flight packets into the SDIO ring. Live-verified on 13.52: `busy=0`, `send_max=0.29..0.35 ms`, `gap_max=25.8..26.1 ms`, `g30=0`.
- **`scePadVirtualDeviceGetRemoteSetting`** (`libScePad.sprx @ 0x60a0`, `kdump_jedi.elf @ 0x5f88e0..0x5f8a8e`, polled every `10 ms` matching `NPXS21006 @ 0x3032D8`):
  - `setting[0]`: one-shot `resetOrientation` (auto-cleared on read)
  - `setting[1]`: `tiltCorrectionEnabled`
  - `setting[2]`: `angularVelocityDeadbandEnabled` (`libScePad.sprx @ 0x865b..0x86c3`: `1.0 deg/s` = `0.017453292519943295` rad/s per-axis deadband)
  - `setting[3..4]`: rumble `large`, `small` (`0..255`)
  - `setting[5..7]`: raw logical RGB (`0..255`)
  - `setting[12]`: per-controller `LightBarBaseBrightness` (`0` = Bright, `1` = Medium, `2` = Dim)
  - `setting[16]`: `vibrationEnabled` (PS4 Settings > Devices > Controllers > Enable Vibration; `1` = enabled, `0` = disabled)
- **`/dev/hid` native observer & battery/jack bridge** (`kdump_hid.elf`, `SceSysCore.elf`, `SceShellUI`):
  - `0x80084824` (`sceHidControlSetUserColor`, from `SceSysCore @ 0x48280 -> 0x5B870`): `{ int32_t devId; int32_t userColor; }` (`1..4` = Blue/P1..Pink/P4) — drives real `user_bound` and DualSense white player LEDs.
  - `0x8010483D` (`sceHidControlSetJediVolumeGain`, from `orbis_audiod`): `{ int32_t devId; uint32_t pad; const uint8_t *gain_ptr; }` — `copyin` 4 bytes, `gain[1]` (`0..127` when `(int8_t)gain[1] >= 0`) drives DualSense headphone DAC.
  - `0x80044828` (`scePadSetAutoPowerOffCount`, from `SceShellUI`): `{ uint32_t seconds; }` — live updates to Power Save controller-off timer (initial value read once at boot from `libSceRegMgr` key `0x02820400`).
  - `0x80384830` (`GetRemoteSetting`): when `*(void**)(td + 0x08) == daemon_proc`, `copyout(&sh->obs, u_obs_ptr, sizeof(sh->obs))` delivers all observed state to userspace with zero extra syscalls or `SYS_KEXEC` traps.
  - Battery (`24 FE -> 90 90` at `+0x5F4CAD` + `jedi_notify_mbus_status`) and 3.5 mm jack (`vaddr` bit62 `0x40 -> 0x00` at `+0x5E8069` + `mbus_bt_notify` `bus=8`) remain minimal and dynamically resolved.
- **Push-driven per-user logout** (`libSceUserService.sprx`):
  - `sceUserServiceInitialize(NULL)` starts Sony's background event thread (`0x2360`).
  - `sceUserServiceRegisterEventCallback(cb, userdata)` / `UnregisterEventCallback(cb, userdata)` delivers `{ int32_t event; int32_t userId; }` (`0=LOGIN`, `1=LOGOUT`). Because Sony removes `userId` from its active list before invoking callbacks (`0x2045..0x2151`), `vpad.c` caches `userId` per PS4 color (`1..4`, from `sceUserServiceGetUserColor` `0..3` + `1`) at boot and on `LOGIN`, and on `LOGOUT` disconnects only the matching DualSense on the main thread.
- **Motion orientation solver** (`libScePad.sprx @ 0x8700..0x8BD0`):
  - Gyro quaternion integration driven by DualSense's 3 MHz hardware `sensor_timestamp` (`data[27..30]`), with Sony's exact `| |a| - 1.0 | < 0.08` accel gate and `+Y` world-up tilt correction (`gain = min(dt / 0.008, 2.0) * 0.04`).
- **Disassembly & NID lookup:** Use `C:\Program Files\LLVM\bin\llvm-objdump.exe` on decrypted `.sprx`/`.elf` dumps; PS4 NIDs are `sha1(name + 518D64A635DED8C1E6B039B1C3E55230)` → first 8 bytes reversed → standard base64 with `/` replaced by `-` and `=` stripped.

## Confirmed PS4 OS / Hardware Walls & Open Roadmap
- **Quick Menu "Turn Off Device" on PS4 controller icon:** `/dev/hid` ignores `scePadDisconnectPort` (`0x80084806`) on virtual pads; only the DualSense `/dev/bt` entry fires `ev_type == 0x19`.
- **Wake from Rest Mode / Cold Off via PS button:** Handled by PS4's separate standby chip while GoldHEN isn't running.
- **Bluetooth 3.5 mm microphone & controller speaker:** 3.5 mm headphone stereo output over Bluetooth is implemented and live-verified (single active headset at a time). 3.5 mm microphone input over BT remains parked (low priority for offline jailbroken PS4; duplex also changes incoming report format). Bluetooth controller speaker (`PADSPK`) is parked for future research: `orbis_audiod` streams `mode = 3` silence continuously whenever a BT controller connects, `scePadVirtualDeviceAddDevice` sets virtual pad `deviceCapability = 0x37` (grays out Quick Menu speaker slider), and `SetJediVolumeGain` (`kdump_jedi @ 0x5f7c29`, `gain[3]` = speaker) skips `dev->type == 3`. For future DualSense Edge (`054C:0DF2`) allowlist work, `0x06F8` (Guillemot) sits 11 bytes after `0x044F` (`+0x5B1616 -> +0x5B1621`) in `SceBtDriver`.
- **Adaptive / haptic triggers:** Intentional non-goal — PS4 games don't support them, and locking triggers to one static mode via an external app defeats immersion.
- **Open GitHub Issues:**
  - `#1` Wired USB DualSense support (`054C:0CE6`/`0DF2`, report `0x01`/`0x02`), USB 3.5 mm headphone audio, clean BT ↔ USB handoff, and native cable pairing (`0x09`).
  - `#2` Controller speaker audio over Bluetooth (PS4 `0x37` virtual-pad speaker capability + non-silence gating + `0x39` `0x72`/`0xD3`) and USB (UAC1).
  - `#5` User-friendly installation and auto-update flow (no manual FTP / `payloads.ini` editing; preserve other AutoRun entries).
  - `#8` Microphone input (3.5 mm headset mic with fallback to built-in DualSense mic) + physical Mute button and amber LED.
  - `#9` DualSense Edge (`054C:0DF2`) Bluetooth allowlist support (second entry via `0x06F8` lead in `SceBtDriver`).
  - `#10` Multi-headset Bluetooth 3.5 mm headphone audio (2+ simultaneous headsets).
- **Docs split:** Keep `README.md` plain and user-facing (no raw ioctls, offsets, or internal Sony function names); keep technical internals here in `AGENTS.md`.
