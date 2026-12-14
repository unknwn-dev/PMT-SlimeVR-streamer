# PICO Motion Tracker Bridge — SlimeVR / SteamVR Full-Body Tracking

# IT WAS VIBECODED AND TESTED ONLY ON PICO 4 ULTRA

Stream body-pose data from a **PICO 4 Ultra** headset's Motion Trackers to a PC
over local Wi-Fi and inject it into **SlimeVR Server** as virtual Vive Trackers,
giving you full-body tracking in SteamVR — **without Steam Link carrying the
tracking data**.

## Overview

**Who it is for:** PICO 4 Ultra owners who want full-body tracking in
SteamVR/VRChat using the official PICO Motion Trackers, without buying SteamVR
trackers or relying on Steam Link's streaming pipeline.

**The problem it solves:** PICO Motion Trackers feed PICO's proprietary
body-tracking stack. There is no supported path to get that data into SteamVR
on the same PC. This project bridges it:

```
PICO Motion Trackers ──> PICO 4 Ultra (Kotlin sender, OpenXR body tracking)
        │                        │  UDP 9500 (binary "PTR1" packets)
        ▼                        ▼
   PICO OS 5.15.7          PC receiver (C# / .NET 9)
                                 │  OSC 127.0.0.1:9001
                                 ▼
                          SlimeVR Server ──> SteamVR (virtual Vive Trackers)
```

## Features

- **6 tracker points** streamed live: waist (pelvis), chest (SPINE2),
  left/right upper leg (hip joints), left/right lower leg (knee joints) —
  using PICO's documented rule that a bone's pose is stored in its *parent*
  joint.
- **OpenXR capture backend** using the `XR_BD_body_tracking` extension on a
  pbuffer surface, coexisting with other VR apps; pose locating keeps working
  while the session is paused/IDLE.
- **Mock backend** on the sender (`--es backend mock`) and a **mock tracker
  simulator** on the receiver — the whole pipeline can be validated with no
  headset and no SlimeVR running.
- **Binary UDP wire protocol** (little-endian, magic `PTR1`): 20-byte header
  with timestamp + sequence, optional 28-byte head pose, 32 bytes per tracker
  (id, PICO joint index, confidence, status, position, quaternion).
- **OSC conversion** that exactly inverts SlimeVR's VRC OSC receive path
  (euler YXZ, mirror, 180° yaw offset) — verified against SlimeVR's own
  `VRCOSCHandler` bytecode.
- **Live instrumentation** in the receiver console: packet rate, travel,
  rotation and euler-range meters per tracker, and a **knee-bend meter**
  (relative thigh↔shin rotation; reads ~78–111° while seated after the
  hip/knee joint fix).
- **Self-test mode** (`--selftest`) on the receiver to validate conversion
  math offline.
- **Probe tooling** in `tools/`: `probe-pico.ps1` / `probe-pico.md`
  (read-only ADB probes of PICO system services) and `osc_listener.py`
  (stdlib-only OSC packet sniffer).

## Repository Layout

| Path | Contents |
|---|---|
| `android-pico-sender/` | Kotlin/Android sender app (`com.picosender`), native `probe.cpp` OpenXR probe, Gradle build |
| `android-pico-sender/third_party/OpenXR-SDK-main/` | Khronos OpenXR SDK (headers + loader, built via CMake) |
| `pc-steamvr-receiver/` | C#/.NET 9 receiver: `Program.cs`, `Protocol/`, `SlimeVr/`, `Math3D/`, `Sim/` |
| `tools/` | ADB probe script + docs, OSC listener |
| `README.md` | This file |

## Prerequisites

- **PC:** Windows, **.NET 9 SDK** (`dotnet --version` → 9.x), **JDK 17**,
  **Android SDK** (compileSdk 34) with **NDK 27.2.12479018** and
  **CMake 3.22.1**, **Gradle 8.10.2** on PATH.
  > Note: `android-pico-sender/gradle/wrapper/gradle-wrapper.properties`
  > pins Gradle 8.10.2, but the `gradlew` scripts and wrapper JAR are **not
  > committed** — use a locally installed Gradle of that version (or add the
  > wrapper with `gradle wrapper`).
- **Headset:** PICO 4 Ultra (tested: PICO OS 5.15.7), Developer Mode + USB
  debugging enabled, 5–6 PICO Motion Trackers charged and paired.
- **PC software:** [Verify] SlimeVR Server (tested: v21.1.0) with **VRChat
  OSC input enabled on port 9001**, and SteamVR.
- **Network:** PC and headset on the same LAN (PC on Ethernet, headset on
  Wi-Fi; use your own LAN addresses, e.g. `192.168.1.x`).

## Installation & Setup

1. **Allow the firewall** for the receiver's UDP port on the PC:
   ```powershell
   New-NetFirewallRule -DisplayName "PicoSteamVrBridge UDP 9500" `
     -Direction Inbound -Protocol UDP -LocalPort 9500 -Action Allow
   ```
2. **SlimeVR:** enable VRChat OSC input (port in `9001`, out `9000`,
   address `127.0.0.1`) and assign tracker designations:
   `#1 = waist`, `#2 = left_lower_leg`, `#3 = right_lower_leg`,
   `#4 = left_upper_leg`, `#5 = right_upper_leg`, `#6 = chest`.
3. **Build and start the receiver** (see below).
4. **Install and start the sender** (see below).

## Build Instructions

### Android sender (APK)

```powershell
# Debug APK (the variant used for testing)
gradle -p android-pico-sender :app:assembleDebug
# Release variant also exists (minify disabled); it is unsigned by default —
# sign it manually before distribution:
gradle -p android-pico-sender :app:assembleRelease
```

Output: `android-pico-sender/app/build/outputs/apk/debug/app-debug.apk`

Install and launch over ADB (replace with your own device serial from
`adb devices` and your PC's LAN IP):
```powershell
$adb = "$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb.exe"
$s = "<YOUR_ADB_SERIAL>"   # output of `adb devices`
$pc = "192.168.1.100"      # your PC's LAN IP
& $adb -s $s install -r android-pico-sender\app\build\outputs\apk\debug\app-debug.apk
& $adb -s $s shell am force-stop com.picosender
& $adb -s $s shell am start -n com.picosender/.MainActivity `
    --ez autostart true --es pc_ip $pc --ei pc_port 9500 --es backend openxr
```

Intent extras: `autostart` (bool), `pc_ip` / `pc_port` (UDP target),
`backend` (`openxr` | `mock`).

### PC receiver

```powershell
# Build (0 warnings / 0 errors expected)
dotnet build pc-steamvr-receiver/PicoSteamVrBridge.csproj -v q --nologo

# Offline check first (conversion math self-test)
dotnet run --project pc-steamvr-receiver/PicoSteamVrBridge.csproj --no-build -- --selftest

# Run: listens on UDP 9500, forwards OSC to 127.0.0.1:9001
dotnet run --project pc-steamvr-receiver/PicoSteamVrBridge.csproj --no-build
```

Expected console output: `[recv] listening ... udp/9500`,
`[osc ] forwarding to slimevr at 127.0.0.1:9001`, then periodic
`[stats]` / `[move]` meter lines.

### Optional probes

```powershell
.\tools\probe-pico.ps1      # read-only ADB system-service probes
python tools\osc_listener.py  # stdlib-only OSC sniffer (dev tool)
```

## Wire Protocol (sender → receiver, UDP 9500)

Little-endian datagram, magic `PTR1`:

| Offset | Size | Field |
|---|---|---|
| 0 | 4 | magic `P`,`T`,`R`,`1` |
| 4 | 1 | protocol version (1) |
| 5 | 1 | flags (bit0 = head pose valid) |
| 6 | 1 | tracker count (6) |
| 7 | 1 | reserved |
| 8 | 8 | sender monotonic timestamp (µs, u64) |
| 16 | 4 | sequence number (u32, wraps) |
| 20 | 28 | head pose: pos[3]f32 + quat[4]f32 (w,x,y,z) *(if flags&1)* |
| 48 | 32×N | per tracker: u8 id, u8 PICO joint, u8 confidence, u8 status, f32[3] pos, f32[4] quat |

Tracker id → PICO joint: `1←pelvis(0)`, `2←L knee(4)`, `3←R knee(5)`,
`4←L hip(1)`, `5←R hip(2)`, `6←spine2(6)`.

## Diagnostics

- Sender logs: `adb logcat -d -v time -s XrProbe:V PicoSender:V *:S`
  (1 Hz joint positions, `locate -> 0, allTracked=1`, fps stats).
- System health: `adb shell dumpsys pvrtracking`
  (tracker online/bound state, `mAlgRuningBodyTracking`).
  > The `battery N` field in `TrackerInfo` is a coarse status enum, **not** a
  > percentage — per-tracker battery % is only shown in the headset UI.
- SlimeVR resets: yaw `Ctrl+Alt+Shift+U`, full `Ctrl+Alt+Shift+Y`,
  mounting `Ctrl+Alt+Shift+I`.
- Firewall: UDP 9500 must be reachable on the PC (sender targets
  `<pc_ip>:9500`).

## Dependency & License Audit (GPL-3.0 compatibility)

Every dependency that is **linked or redistributed** with this project was
checked for an OSI-approved license compatible with GPL-3.0.

| Dependency | Version / constraint | SPDX license | GPL-3.0 OK | Notes |
|---|---|---|---|---|
| OpenXR SDK (Khronos) — `third_party/OpenXR-SDK-main` | bundled snapshot | Apache-2.0 | ✅ PASS | Headers + `openxr_loader`, built by CMake; declares the `XR_BD_body_tracking` extension |
| ↳ jsoncpp (bundled in OpenXR SDK) | bundled | MIT | ✅ PASS | Compiled into the loader; license file present in tree |
| ↳ jnipp (bundled in OpenXR SDK) | bundled | MIT | ✅ PASS | Android JNI helper, compiled into the loader |
| ↳ sanitizers-cmake (bundled in OpenXR SDK) | bundled | MIT | ✅ PASS | Build helper only |
| ↳ android-jni-wrappers (referenced by loader CMake) | [Verify] | [Verify] | [Verify] | Referenced in `src/loader/CMakeLists.txt`, but the directory is not present in this snapshot — confirm license if re-added |
| Android Gradle Plugin | 8.7.3 | Apache-2.0 | ✅ PASS | Build-time only |
| Kotlin / kotlin-stdlib | 2.0.21 | Apache-2.0 | ✅ PASS | `kotlin-stdlib` is auto-added by the Kotlin Gradle plugin (no explicit `dependencies` entries exist) |
| Gradle | 8.10.2 (wrapper `distributionUrl`) | Apache-2.0 | ✅ PASS | Build-time only; wrapper JAR/scripts not committed |
| Android SDK / NDK / CMake / JDK | SDK 34, NDK 27.2.12479018, CMake 3.22.1, JDK 17 | Apache-2.0 (NDK: Apache-2.0 WITH LLVM-exception) | ✅ PASS | Build-time toolchain |
| .NET 9 SDK / runtime | `net9.0` TFM | MIT | ✅ PASS | **No NuGet `PackageReference` exists** — zero third-party packages |
| Python 3 (tools/osc_listener.py) | stdlib only (`socket`, `struct`, `sys`, `time`) | PSF-2.0 | ✅ PASS | Dev tool, not distributed with the app |

**Runtime integrations (not linked, not redistributed):**

| Software | License | GPL-3.0 OK | Notes |
|---|---|---|---|
| SlimeVR Server | [Verify] (GPL-3.0 per upstream) | ✅ PASS | Talked to via OSC on `127.0.0.1:9001` — no code linkage |
| SteamVR | [Verify] proprietary (Valve) | ⚠️ N/A | Integration *target* only; no SteamVR SDK or header is linked or redistributed |
| PICO OS / Motion Tracker firmware | [Verify] proprietary | ⚠️ N/A | The app uses only the Khronos OpenXR API surface published in the bundled `openxr.h` — no proprietary PICO SDK is vendored |

**Flags:** No proprietary, source-available, or GPL-incompatible dependency is
linked or redistributed. The only proprietary components (SteamVR, PICO OS)
are external runtime targets with no code linkage. Items marked `[Verify]`
could not be confirmed from files in this repository and must be checked
manually before a release.

## License

This project is licensed under the **GNU General Public License v3.0
(GPL-3.0)**. See the `LICENSE` file for the full text.
