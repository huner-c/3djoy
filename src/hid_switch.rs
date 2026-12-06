use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use bevy::math::Quat;
use hidapi::{DeviceInfo, HidApi, HidDevice, HidResult};

use crate::imu::{CalibrationStatus, ImuProcessor, RawImuFrame};

/// Default Nintendo Switch Pro Controller USB Vendor ID.
pub const DEFAULT_VID: u16 = 0x057E;

/// Default Nintendo Switch Pro Controller USB Product ID.
pub const DEFAULT_PID: u16 = 0x2009;

const REPORT_ID_USB_HANDSHAKE: u8 = 0x80;
const REPORT_ID_SUBCOMMAND: u8 = 0x01;
const REPORT_ID_STANDARD_FULL: u8 = 0x30;

const SUBCMD_SET_INPUT_MODE: u8 = 0x03;
const SUBCMD_ENABLE_IMU: u8 = 0x40;

const READ_TIMEOUT_MS: i32 = 100;
const IDLE_TIMEOUT_LIMIT: u32 = 25;
const RECONNECT_RETRY_MS: u64 = 800;

/// Configuration for selecting the target HID gamepad.
#[derive(Debug, Clone, Copy)]
pub struct HidConfig {
    pub vid: u16,
    pub pid: u16,
}

impl Default for HidConfig {
    fn default() -> Self {
        Self {
            vid: DEFAULT_VID,
            pid: DEFAULT_PID,
        }
    }
}

/// Current controller connection and calibration status shared with the render thread.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ConnectionStatus {
    Disconnected,
    Calibrating { progress: f32 },
    Connected,
}

/// Latest IMU orientation and status snapshot published by the HID worker thread.
#[derive(Debug, Clone)]
pub struct ImuSnapshot {
    pub orientation: Quat,
    pub status: ConnectionStatus,
    pub device_name: Option<String>,
    pub calibration_generation: u64,
}

impl Default for ImuSnapshot {
    fn default() -> Self {
        Self {
            orientation: Quat::IDENTITY,
            status: ConnectionStatus::Disconnected,
            device_name: None,
            calibration_generation: 0,
        }
    }
}

/// Lock-light shared state bridging the high-frequency HID thread and Bevy UI/render loop.
pub struct SharedImuState {
    snapshot: Mutex<ImuSnapshot>,
    recalibrate_requested: AtomicBool,
    shutdown: AtomicBool,
}

impl Default for SharedImuState {
    fn default() -> Self {
        Self {
            snapshot: Mutex::new(ImuSnapshot::default()),
            recalibrate_requested: AtomicBool::new(false),
            shutdown: AtomicBool::new(false),
        }
    }
}

impl SharedImuState {
    pub fn snapshot(&self) -> ImuSnapshot {
        self.snapshot
            .lock()
            .expect("IMU state mutex poisoned")
            .clone()
    }

    pub fn request_recalibration(&self) {
        self.recalibrate_requested.store(true, Ordering::Release);
    }

    pub fn request_shutdown(&self) {
        self.shutdown.store(true, Ordering::Release);
    }

    fn update_snapshot(&self, update: impl FnOnce(&mut ImuSnapshot)) {
        let mut guard = self.snapshot.lock().expect("IMU state mutex poisoned");
        update(&mut guard);
    }

    fn set_disconnected(&self) {
        self.update_snapshot(|s| {
            s.status = ConnectionStatus::Disconnected;
            s.device_name = None;
        });
    }
}

/// Parses a Switch Pro Standard Full Mode (`0x30`) input report into 3 sequential IMU frames.
///
/// Bytes `13..49` hold 3 frames of 12 bytes each (`accel_x, accel_y, accel_z, gyro_x, gyro_y, gyro_z`
/// as little-endian `i16`).
pub fn parse_input_report_0x30(buf: &[u8]) -> Option<[RawImuFrame; 3]> {
    if buf.len() < 49 || buf[0] != REPORT_ID_STANDARD_FULL {
        return None;
    }

    let read_i16 = |offset: usize| -> i16 { i16::from_le_bytes([buf[offset], buf[offset + 1]]) };

    let mut frames = [RawImuFrame {
        accel_raw: [0; 3],
        gyro_raw: [0; 3],
    }; 3];

    for (idx, frame) in frames.iter_mut().enumerate() {
        let base = 13 + idx * 12;
        frame.accel_raw = [read_i16(base), read_i16(base + 2), read_i16(base + 4)];
        frame.gyro_raw = [
            read_i16(base + 6),
            read_i16(base + 8),
            read_i16(base + 10),
        ];
    }

    Some(frames)
}

/// Spawns the background HID reader & Madgwick fusion thread.
pub fn spawn_hid_thread(config: HidConfig) -> (Arc<SharedImuState>, JoinHandle<()>) {
    let shared = Arc::new(SharedImuState::default());
    let thread_state = Arc::clone(&shared);

    let handle = thread::Builder::new()
        .name("switch-hid-imu".to_string())
        .spawn(move || hid_worker_loop(config, thread_state))
        .expect("Failed to spawn HID IMU worker thread");

    (shared, handle)
}

fn hid_worker_loop(config: HidConfig, state: Arc<SharedImuState>) {
    let mut api = match HidApi::new() {
        Ok(api) => api,
        Err(err) => {
            eprintln!("[HID] HidApi başlatılamadı: {err}");
            return;
        }
    };

    let mut printed_diagnostics = false;

    while !state.shutdown.load(Ordering::Acquire) {
        if let Err(err) = api.refresh_devices() {
            eprintln!("[HID] Cihaz listesi yenilenemedi: {err}");
            thread::sleep(Duration::from_millis(RECONNECT_RETRY_MS));
            continue;
        }

        match open_target_controller(&api, config) {
            Some((device, device_name)) => {
                printed_diagnostics = false;
                println!(
                    "[HID] Cihaz açıldı: {device_name} (VID=0x{:04X}, PID=0x{:04X})",
                    config.vid, config.pid
                );

                if let Err(err) = initialize_switch_pro_usb(&device) {
                    eprintln!("[HID] Başlatma dizisi başarısız: {err}");
                    state.set_disconnected();
                    thread::sleep(Duration::from_millis(RECONNECT_RETRY_MS));
                    continue;
                }

                run_connected_session(&device, &device_name, &state);
                state.set_disconnected();
            }
            None => {
                if !printed_diagnostics {
                    print_diagnostic_devices(&api, config);
                    printed_diagnostics = true;
                }
                state.set_disconnected();
            }
        }

        sleep_interruptible(&state.shutdown, Duration::from_millis(RECONNECT_RETRY_MS));
    }
}

fn open_target_controller(api: &HidApi, config: HidConfig) -> Option<(HidDevice, String)> {
    let mut candidates: Vec<&DeviceInfo> = api
        .device_list()
        .filter(|dev| dev.vendor_id() == config.vid && dev.product_id() == config.pid)
        .collect();

    if candidates.is_empty() {
        return None;
    }

    candidates.sort_by_key(|dev| {
        let is_gamepad_usage =
            dev.usage_page() == 0x01 && (dev.usage() == 0x05 || dev.usage() == 0x04);
        let is_primary_iface = dev.interface_number() == 0;
        (!is_gamepad_usage, !is_primary_iface, dev.interface_number())
    });

    for dev in candidates {
        match api.open_path(dev.path()) {
            Ok(handle) => {
                let name = dev
                    .product_string()
                    .filter(|s| !s.trim().is_empty())
                    .unwrap_or("Switch Pro Controller")
                    .to_string();
                return Some((handle, name));
            }
            Err(err) => {
                eprintln!(
                    "[HID] Aday cihaz açılamadı (interface={}, usage_page=0x{:04X}, usage=0x{:04X}): {err}",
                    dev.interface_number(),
                    dev.usage_page(),
                    dev.usage()
                );
            }
        }
    }

    None
}

fn print_diagnostic_devices(api: &HidApi, config: HidConfig) {
    println!(
        "[HID] Hedef cihaz bulunamadı (VID=0x{:04X}, PID=0x{:04X}).",
        config.vid, config.pid
    );

    let gamepads: Vec<&DeviceInfo> = api
        .device_list()
        .filter(|d| d.usage_page() == 0x01 && (d.usage() == 0x04 || d.usage() == 0x05))
        .collect();

    let list_to_show: Vec<&DeviceInfo> = if !gamepads.is_empty() {
        gamepads
    } else {
        api.device_list()
            .filter(|d| d.product_string().is_some_and(|s| !s.trim().is_empty()))
            .collect()
    };

    if list_to_show.is_empty() {
        println!("[HID] Bağlı HID oyun kumandası bulunamadı. Bağlantı bekleniyor...");
    } else {
        println!("[HID] Tespit edilen HID cihazları:");
        for dev in list_to_show {
            let name = dev.product_string().unwrap_or("<İsimsiz Cihaz>");
            println!(
                "  - VID=0x{:04X}  PID=0x{:04X}  [if={}]  {}",
                dev.vendor_id(),
                dev.product_id(),
                dev.interface_number(),
                name
            );
        }
    }

    println!(
        "[HID] Farklı bir VID/PID kullanmak için: --vid 0xXXXX --pid 0xYYYY ile başlatabilirsiniz."
    );
}

fn initialize_switch_pro_usb(device: &HidDevice) -> HidResult<()> {
    // 1. USB / 2.4GHz handshake sequence (0x80 report ID)
    let handshakes: [[u8; 2]; 4] = [
        [REPORT_ID_USB_HANDSHAKE, 0x02], // Handshake
        [REPORT_ID_USB_HANDSHAKE, 0x03], // 3 Mbit baudrate
        [REPORT_ID_USB_HANDSHAKE, 0x02], // Handshake
        [REPORT_ID_USB_HANDSHAKE, 0x04], // Disable USB timeout / stay in HID mode
    ];

    let mut drain = [0u8; 64];
    for cmd in handshakes {
        device.write(&cmd)?;
        thread::sleep(Duration::from_millis(20));
        // 2.4GHz dongles do not always answer every 0x80 handshake packet; ignore timeouts.
        let _ = device.read_timeout(&mut drain, 40);
    }

    // 2. Subcommands (0x01 report ID, counter + 8 zero rumble bytes + subcommand + arg)
    let mut counter: u8 = 0;
    send_subcommand(device, &mut counter, SUBCMD_ENABLE_IMU, 0x01)?;
    send_subcommand(device, &mut counter, SUBCMD_SET_INPUT_MODE, REPORT_ID_STANDARD_FULL)?;

    Ok(())
}

fn send_subcommand(
    device: &HidDevice,
    counter: &mut u8,
    subcommand: u8,
    arg: u8,
) -> HidResult<()> {
    let mut pkt = [0u8; 49];
    pkt[0] = REPORT_ID_SUBCOMMAND;
    pkt[1] = *counter & 0x0F;
    // pkt[2..10] = 8 bytes neutral rumble (zeros)
    pkt[10] = subcommand;
    pkt[11] = arg;

    *counter = counter.wrapping_add(1) & 0x0F;
    device.write(&pkt)?;
    thread::sleep(Duration::from_millis(25));

    let mut drain = [0u8; 64];
    let _ = device.read_timeout(&mut drain, 50);
    Ok(())
}

fn run_connected_session(device: &HidDevice, device_name: &str, state: &Arc<SharedImuState>) {
    let mut processor = ImuProcessor::new();
    state.recalibrate_requested.store(false, Ordering::Release);
    state.update_snapshot(|s| {
        s.status = ConnectionStatus::Calibrating { progress: 0.0 };
        s.device_name = Some(device_name.to_string());
    });

    let mut buf = [0u8; 64];
    let mut idle_timeouts: u32 = 0;
    let mut last_imu_packet: Option<Instant> = None;

    while !state.shutdown.load(Ordering::Acquire) {
        if state.recalibrate_requested.swap(false, Ordering::AcqRel) {
            processor.start_calibration();
            state.update_snapshot(|s| {
                s.status = ConnectionStatus::Calibrating { progress: 0.0 };
            });
        }

        match device.read_timeout(&mut buf, READ_TIMEOUT_MS) {
            Ok(0) => {
                idle_timeouts = idle_timeouts.saturating_add(1);
                // On 2.4GHz USB dongles, the receiver remains enumerated when the controller
                // sleeps/disconnects; reset session after ~2.5s of silence so we re-handshake cleanly.
                if idle_timeouts >= IDLE_TIMEOUT_LIMIT {
                    println!("[HID] Veri akışı durdu; yeniden bağlantı bekleniyor...");
                    break;
                }
            }
            Ok(n) => {
                idle_timeouts = 0;
                if let Some(frames) = parse_input_report_0x30(&buf[..n]) {
                    let now = Instant::now();
                    let dt_per_frame = match last_imu_packet {
                        Some(prev) => {
                            (now.saturating_duration_since(prev).as_secs_f32() / 3.0)
                                .clamp(0.001, 0.02)
                        }
                        None => 0.005,
                    };
                    last_imu_packet = Some(now);

                    let mut last_result = None;
                    let mut cal_finished = false;
                    for frame in frames {
                        let res = processor.process_frame_at(frame, dt_per_frame, now);
                        if res.calibration_just_finished {
                            cal_finished = true;
                        }
                        last_result = Some(res);
                    }

                    if let Some(res) = last_result {
                        let conn_status = match res.status {
                            CalibrationStatus::Calibrating { progress } => {
                                ConnectionStatus::Calibrating { progress }
                            }
                            CalibrationStatus::Ready => ConnectionStatus::Connected,
                        };
                        state.update_snapshot(|s| {
                            s.orientation = res.orientation;
                            s.status = conn_status;
                            s.device_name = Some(device_name.to_string());
                            if cal_finished {
                                s.calibration_generation = s.calibration_generation.wrapping_add(1);
                            }
                        });
                    }
                }
            }
            Err(err) => {
                eprintln!("[HID] Okuma hatası (bağlantı kesildi): {err}");
                break;
            }
        }
    }
}

fn sleep_interruptible(shutdown: &AtomicBool, total: Duration) {
    let step = Duration::from_millis(50);
    let mut elapsed = Duration::ZERO;
    while elapsed < total && !shutdown.load(Ordering::Acquire) {
        let chunk = step.min(total - elapsed);
        thread::sleep(chunk);
        elapsed += chunk;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_valid_0x30_report_frames() {
        let mut pkt = [0u8; 49];
        pkt[0] = 0x30;

        // Frame 0 starts at offset 13
        let f0: [i16; 6] = [100, -200, 4096, 15, -30, 45];
        for (i, val) in f0.iter().enumerate() {
            let bytes = val.to_le_bytes();
            pkt[13 + i * 2] = bytes[0];
            pkt[13 + i * 2 + 1] = bytes[1];
        }

        // Frame 1 starts at offset 25
        let f1: [i16; 6] = [-10, 20, 4000, -100, 200, -300];
        for (i, val) in f1.iter().enumerate() {
            let bytes = val.to_le_bytes();
            pkt[25 + i * 2] = bytes[0];
            pkt[25 + i * 2 + 1] = bytes[1];
        }

        // Frame 2 starts at offset 37 (ends at 49)
        let f2: [i16; 6] = [0, 0, 4096, 1, 2, 3];
        for (i, val) in f2.iter().enumerate() {
            let bytes = val.to_le_bytes();
            pkt[37 + i * 2] = bytes[0];
            pkt[37 + i * 2 + 1] = bytes[1];
        }

        let frames = parse_input_report_0x30(&pkt).expect("valid 0x30 packet should parse");
        assert_eq!(frames[0].accel_raw, [100, -200, 4096]);
        assert_eq!(frames[0].gyro_raw, [15, -30, 45]);
        assert_eq!(frames[1].accel_raw, [-10, 20, 4000]);
        assert_eq!(frames[1].gyro_raw, [-100, 200, -300]);
        assert_eq!(frames[2].accel_raw, [0, 0, 4096]);
        assert_eq!(frames[2].gyro_raw, [1, 2, 3]);
    }

    #[test]
    fn rejects_invalid_or_short_reports() {
        let mut wrong_id = [0u8; 49];
        wrong_id[0] = 0x21;
        assert!(parse_input_report_0x30(&wrong_id).is_none());

        let mut short = [0u8; 48];
        short[0] = 0x30;
        assert!(parse_input_report_0x30(&short).is_none());
    }
}
