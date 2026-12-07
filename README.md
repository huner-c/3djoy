# joy3d — Futuristic 3D Switch Pro Gyro Visualizer

A lightweight Windows desktop application in Rust that reads a gamepad running in Nintendo Switch Input mode (such as the **MOJHON Storm** over 2.4GHz USB dongle or USB-C cable) directly via Windows HID and visualizes its real-time 3D orientation in a futuristic Bevy scene.

## Highlights

- **Zero External Build Dependencies:** Pure-Rust `hidapi` (`windows-native` backend) — no CMake or extra DLLs required.
- **Zero-Latency Tracking & Rendering:** Non-blocking HID queue draining with crystal-rate packet interval estimation (`PacketRateEstimator`), direct orientation updates without artificial slerp smoothing, and `PresentMode::AutoNoVsync`.
- **Switch Pro HID & SPI Calibration:** Sends the `0x80` USB handshake, reads SPI factory (`0x6020`) and user (`0x8026`) IMU calibration before streaming (merging user origin offsets onto factory sensitivities like SDL3), processes 3-frame `0x30` packets chronologically (`[2] -> [1] -> [0]`), and auto-recovers on hot-plug/sleep or zero-IMU stalls.
- **Flight-Grade 6-DOF Sensor Fusion:** Mahony PI AHRS filter with exact axis-angle exponential quaternion integration, clean-gravity gating (`±0.25g`), motion-rejected 1-second startup gyro bias calibration, orientation-independent accel-delta ZUPT bias tracking, and horizon-preserving yaw-only recentering.
- **Futuristic 3D Scene:** Stylized primitive-built gamepad with dark metallic PBR materials, HDR + Bloom neon accents, holographic reference grid/gizmos, idle floating animation, and a minimalist HUD.

## Requirements

- Windows 10 / 11
- Rust toolchain (`rustc` + `cargo`, `x86_64-pc-windows-msvc`)

## Build & Run

Run directly in release mode:

```powershell
cargo run --release
```

Or build the standalone release executable:

```powershell
cargo build --release
.\target\release\joy3d.exe
```

### CLI Options

By default, `joy3d` looks for the Nintendo Switch Pro Controller (`VID=0x057E`, `PID=0x2009`). If it is not found, connected HID gamepads with their `VID`, `PID`, and product names are printed to the console.

```powershell
cargo run --release -- --vid 0x057E --pid 0x2009 --gyro-scale 1.0 --debug
```

- `--vid <hex>`: Target USB Vendor ID (default `0x057E`).
- `--pid <hex>`: Target USB Product ID (default `0x2009`).
- `--gyro-scale <f32>`: Gyroscope sensitivity multiplier applied on top of SPI/default scaling (default `1.0`).
- `--debug`: Prints calibration source, effective gyro scale, live HID packet rate (`pkt/s`, `unique`/`dup`, estimated `dt`), accelerometer magnitude/tilt, Mahony Euler angles, live gyro bias, and ZUPT status once per second.
- `-h`, `--help`: Show CLI help.

## Keyboard Shortcuts

| Key | Action |
| --- | --- |
| `Space` or `R` | Recenter yaw around Y axis while preserving the true gravity horizon |
| `C` | Start a ~1 second stationary gyro bias calibration (rest controller flat) |
| `M` | Flip display view 180° (mirror mode) |

## Windows & Steam Input Note

If **Steam** is running on Windows, Steam Input may take exclusive control of Nintendo Switch Pro HID devices and prevent `joy3d` from receiving IMU reports. If the controller is connected but no motion data arrives:

1. Quit Steam completely, **or**
2. Disable *Switch Pro Configuration Support* in Steam Settings → Controller.

## Axis Mapping

If your controller's IMU mounting differs in orientation or sign, you can adjust `map_switch_imu_to_bevy` in [`src/imu.rs`](src/imu.rs) in one place.
