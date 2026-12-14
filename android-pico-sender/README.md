# PICO Tracker Sender (Android)

Foreground service on the PICO 4 Ultra that streams the 5 PICO Motion Tracker
poses (+ head pose) to the PC over UDP using the binary protocol shared with
`pc-steamvr-receiver`.

## Status

| Backend | State | Notes |
|---|---|---|
| `mock` | works today | synthetic walking figure; validates the whole pipe (phone → PC → SlimeVR) over real Wi-Fi |
| `openxr` | not yet built | `XR_BD_body_tracking` via native OpenXR session (backend B) — pending the focus/background probe |
| `system` | not yet built | read `pvrtracking` / `pxrmemoryboxservice` shared memory (backend A) — pending probe |

## Build

Requires: JDK 17+, Android SDK (compileSdk 34), Gradle 8.10+ (the wrapper
downloads it automatically on first run).

```powershell
cd android-pico-sender
.\gradlew.bat :app:assembleDebug
adb install -r app\build\outputs\apk\debug\app-debug.apk
```

## Run

1. On the PC: `dotnet run --project pc-steamvr-receiver` (SlimeVR must have
   VRChat OSC input enabled on port 9001).
2. On the headset: open **PICO Tracker Bridge**, enter the PC's LAN IP
   (your own address, e.g. `192.168.1.100`), pick a backend, tap **Start streaming**.
3. Allow the notification permission when prompted. The service shows a
   persistent notification while streaming.
4. Watch PC-side logs: `[stats] sent=... rate=90.0/s ...`, and SlimeVR should
   list the OSC trackers with status OK.

## ADB debugging

```powershell
adb logcat -s PicoSender            # bridge logs (fps, send errors)
adb shell dumpsys activity services com.picosender   # service state
```

## Architecture

```
MainActivity ──start──> SenderService (foreground, specialUse)
                            │  worker thread @ ~90 Hz
                            ├─ PoseBackend.poll() -> PoseFrame
                            ├─ FrameWriter.write() -> binary datagram
                            └─ UdpSender -> PC:9500
```

The wire format is documented in `app/src/main/java/com/picosender/protocol/Protocol.kt`
and must stay byte-identical to `pc-steamvr-receiver/Protocol/TrackerFrame.cs`.
