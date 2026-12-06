use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use bevy::math::Quat;
use hidapi::{DeviceInfo, HidApi, HidDevice, HidResult};

use crate::imu::{
    CalibrationSource, CalibrationStatus, ImuCalibration, ImuProcessor, ImuStepResult, RawImuFrame,
    accel_pitch_roll_deg, quat_pitch_roll_yaw_deg,
};

/// Default Nintendo Switch Pro Controller USB Vendor ID.
pub const DEFAULT_VID: u16 = 0x057E;

/// Default Nintendo Switch Pro Controller USB Product ID.
pub const DEFAULT_PID: u16 = 0x2009;

const REPORT_ID_USB_HANDSHAKE: u8 = 0x80;
const REPORT_ID_SUBCOMMAND: u8 = 0x01;
const REPORT_ID_SUBCMD_REPLY: u8 = 0x21;
const REPORT_ID_STANDARD_FULL: u8 = 0x30;

const SUBCMD_SET_INPUT_MODE: u8 = 0x03;
const SUBCMD_SPI_FLASH_READ: u8 = 0x10;
const SUBCMD_ENABLE_IMU: u8 = 0x40;

const SPI_ADDR_FACTORY_IMU_CAL: u32 = 0x6020;
const SPI_ADDR_USER_IMU_CAL: u32 = 0x8026;
const SPI_FACTORY_CAL_LEN: u8 = 24;
const SPI_USER_CAL_LEN: u8 = 26;

const READ_TIMEOUT_MS: i32 = 100;
const IDLE_TIMEOUT_LIMIT: u32 = 25;
const RECONNECT_RETRY_MS: u64 = 800;
const MAX_DRAIN_PACKETS: usize = 64;

/// Configuration for selecting the target HID gamepad and IMU processing options.
#[derive(Debug, Clone, Copy)]
pub struct HidConfig {
    pub vid: u16,
    pub pid: u16,
    pub gyro_scale: f32,
    pub debug: bool,
}

impl Default for HidConfig {
    fn default() -> Self {
        Self {
            vid: DEFAULT_VID,
            pid: DEFAULT_PID,
            gyro_scale: 1.0,
            debug: false,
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

/// Spawns the background HID reader & Mahony fusion thread.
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
            eprintln!("[HID] Failed to initialize HidApi: {err}");
            return;
        }
    };

    let mut printed_diagnostics = false;

    while !state.shutdown.load(Ordering::Acquire) {
        if let Err(err) = api.refresh_devices() {
            eprintln!("[HID] Failed to refresh HID device list: {err}");
            thread::sleep(Duration::from_millis(RECONNECT_RETRY_MS));
            continue;
        }

        match open_target_controller(&api, config) {
            Some((device, device_name)) => {
                printed_diagnostics = false;
                println!(
                    "[HID] Device opened: {device_name} (VID=0x{:04X}, PID=0x{:04X})",
                    config.vid, config.pid
                );

                let mut counter = match initialize_switch_pro_usb(&device) {
                    Ok(next_counter) => next_counter,
                    Err(err) => {
                        eprintln!("[HID] Initialization sequence failed: {err}");
                        state.set_disconnected();
                        thread::sleep(Duration::from_millis(RECONNECT_RETRY_MS));
                        continue;
                    }
                };

                let calibration = read_imu_calibration(&device, &mut counter);
                run_connected_session(&device, &device_name, calibration, config, &state);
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
                    "[HID] Failed to open candidate device (interface={}, usage_page=0x{:04X}, usage=0x{:04X}): {err}",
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
        "[HID] Target device not found (VID=0x{:04X}, PID=0x{:04X}).",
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
        println!("[HID] No connected HID gamepads detected. Waiting for connection...");
    } else {
        println!("[HID] Detected HID devices:");
        for dev in list_to_show {
            let name = dev.product_string().unwrap_or("<Unnamed Device>");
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
        "[HID] To select a different VID/PID, launch with: --vid 0xXXXX --pid 0xYYYY"
    );
}

fn initialize_switch_pro_usb(device: &HidDevice) -> HidResult<u8> {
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

    Ok(counter)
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

/// Parses a Switch Pro `0x21` SPI flash read response (`subcmd = 0x10`) for the requested
/// `(addr, len)`.
pub fn parse_spi_flash_reply(buf: &[u8], addr: u32, len: u8) -> Option<&[u8]> {
    let payload_end = 20 + len as usize;
    if buf.len() < payload_end
        || buf[0] != REPORT_ID_SUBCMD_REPLY
        || (buf[13] & 0x80) == 0
        || buf[14] != SUBCMD_SPI_FLASH_READ
    {
        return None;
    }

    let reply_addr = u32::from_le_bytes([buf[15], buf[16], buf[17], buf[18]]);
    if reply_addr != addr || buf[19] != len {
        return None;
    }

    Some(&buf[20..payload_end])
}

fn read_spi_flash(device: &HidDevice, counter: &mut u8, addr: u32, len: u8) -> Option<Vec<u8>> {
    let mut pkt = [0u8; 49];
    pkt[0] = REPORT_ID_SUBCOMMAND;
    pkt[1] = *counter & 0x0F;
    pkt[10] = SUBCMD_SPI_FLASH_READ;
    pkt[11..15].copy_from_slice(&addr.to_le_bytes());
    pkt[15] = len;

    *counter = counter.wrapping_add(1) & 0x0F;
    if device.write(&pkt).is_err() {
        return None;
    }

    let deadline = Instant::now() + Duration::from_millis(250);
    let mut buf = [0u8; 64];
    while Instant::now() < deadline {
        match device.read_timeout(&mut buf, 25) {
            Ok(n) if n > 0 => {
                if let Some(payload) = parse_spi_flash_reply(&buf[..n], addr, len) {
                    return Some(payload.to_vec());
                }
            }
            Ok(_) => {}
            Err(_) => break,
        }
    }

    None
}

fn read_imu_calibration(device: &HidDevice, counter: &mut u8) -> ImuCalibration {
    if let Some(user_bytes) = read_spi_flash(device, counter, SPI_ADDR_USER_IMU_CAL, SPI_USER_CAL_LEN)
        && let Some(cal) = ImuCalibration::from_spi_user_bytes(&user_bytes)
    {
        return cal;
    }

    if let Some(factory_bytes) =
        read_spi_flash(device, counter, SPI_ADDR_FACTORY_IMU_CAL, SPI_FACTORY_CAL_LEN)
        && let Some(cal) = ImuCalibration::from_spi_bytes(&factory_bytes, CalibrationSource::SpiFactory)
    {
        return cal;
    }

    ImuCalibration::default()
}

/// Result of integrating one `0x30` HID packet's IMU payload.
#[derive(Debug, Clone, Copy)]
pub struct PacketProcessOutcome {
    pub result: ImuStepResult,
    pub calibration_just_finished: bool,
    pub is_duplicate_frames: bool,
    #[cfg(test)]
    pub integrated_dt: f32,
}

/// Processes 3 IMU frames extracted from a `0x30` packet using the real packet
/// duration `dt_packet` without any artificial lower clamp.
///
/// If all 3 slots contain identical samples (common on high-polling third-party
/// dongles), only a single frame is integrated over `dt_packet`; otherwise the 3
/// unique samples are integrated sequentially with `dt_packet / 3.0`.
pub fn process_imu_packet(
    processor: &mut ImuProcessor,
    frames: [RawImuFrame; 3],
    dt_packet: f32,
    now: Instant,
) -> PacketProcessOutcome {
    let dt_clamped = if dt_packet.is_finite() {
        dt_packet.clamp(0.0, 0.05)
    } else {
        0.0
    };
    let is_duplicate_frames = frames[0] == frames[1] && frames[1] == frames[2];

    if is_duplicate_frames {
        let res = processor.process_frame_at(frames[0], dt_clamped, now);
        return PacketProcessOutcome {
            result: res,
            calibration_just_finished: res.calibration_just_finished,
            is_duplicate_frames: true,
            #[cfg(test)]
            integrated_dt: dt_clamped,
        };
    }

    let dt_per_frame = dt_clamped / 3.0;
    let mut cal_finished = false;
    let mut last_result = None;
    for frame in frames {
        let res = processor.process_frame_at(frame, dt_per_frame, now);
        cal_finished |= res.calibration_just_finished;
        last_result = Some(res);
    }

    PacketProcessOutcome {
        result: last_result.expect("frames array always has 3 elements"),
        calibration_just_finished: cal_finished,
        is_duplicate_frames: false,
        #[cfg(test)]
        integrated_dt: dt_per_frame * 3.0,
    }
}

/// Summary of processing a batch of queued `0x30` packets over a shared wall-clock interval.
#[derive(Debug, Clone, Copy)]
pub struct BatchProcessOutcome {
    pub latest: PacketProcessOutcome,
    pub any_calibration_finished: bool,
    pub dup_count: u32,
    #[cfg(test)]
    pub total_integrated_dt: f32,
}

/// Processes a batch of `0x30` packets collected during one blocking read + non-blocking
/// buffer drain, dividing `dt_total` evenly across all packets so trailing drained
/// packets retain accurate integration timing.
pub fn process_imu_packet_batch(
    processor: &mut ImuProcessor,
    packets: &[[RawImuFrame; 3]],
    dt_total: f32,
    now: Instant,
) -> Option<BatchProcessOutcome> {
    if packets.is_empty() {
        return None;
    }

    let dt_clamped = if dt_total.is_finite() {
        dt_total.clamp(0.0, 0.05)
    } else {
        0.0
    };
    let dt_each = dt_clamped / packets.len() as f32;

    let mut latest = None;
    let mut any_calibration_finished = false;
    let mut dup_count: u32 = 0;
    #[cfg(test)]
    let mut total_integrated_dt = 0.0_f32;

    for &frames in packets {
        let outcome = process_imu_packet(processor, frames, dt_each, now);
        any_calibration_finished |= outcome.calibration_just_finished;
        if outcome.is_duplicate_frames {
            dup_count = dup_count.saturating_add(1);
        }
        #[cfg(test)]
        {
            total_integrated_dt += outcome.integrated_dt;
        }
        latest = Some(outcome);
    }

    latest.map(|latest| BatchProcessOutcome {
        latest,
        any_calibration_finished,
        dup_count,
        #[cfg(test)]
        total_integrated_dt,
    })
}

fn run_connected_session(
    device: &HidDevice,
    device_name: &str,
    calibration: ImuCalibration,
    config: HidConfig,
    state: &Arc<SharedImuState>,
) {
    if config.debug {
        let eff = calibration.effective_gyro_deg_per_lsb(config.gyro_scale);
        println!(
            "[DEBUG] Calibration source: {} | gyro scale: [{:.5}, {:.5}, {:.5}] deg/s/LSB (multiplier={:.3})",
            calibration.source.label(),
            eff[0],
            eff[1],
            eff[2],
            config.gyro_scale
        );
    }

    let mut processor = ImuProcessor::with_config(calibration, config.gyro_scale);
    state.recalibrate_requested.store(false, Ordering::Release);
    state.update_snapshot(|s| {
        s.status = ConnectionStatus::Calibrating { progress: 0.0 };
        s.device_name = Some(device_name.to_string());
    });

    let mut buf = [0u8; 64];
    let mut drained_packets: Vec<[RawImuFrame; 3]> = Vec::with_capacity(MAX_DRAIN_PACKETS + 1);
    let mut idle_timeouts: u32 = 0;
    let mut last_imu_packet: Option<Instant> = None;
    let mut debug_window_start = Instant::now();
    let mut debug_packet_count: u32 = 0;
    let mut debug_dup_count: u32 = 0;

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
                    println!("[HID] Input stream stalled; waiting to reconnect...");
                    break;
                }
            }
            Ok(n) => {
                idle_timeouts = 0;
                drained_packets.clear();

                if let Some(frames) = parse_input_report_0x30(&buf[..n]) {
                    drained_packets.push(frames);
                }

                // Non-blocking drain of any additional queued HID reports so Bevy always
                // receives the freshest controller orientation without queue lag.
                let mut drain_err = None;
                for _ in 0..MAX_DRAIN_PACKETS {
                    match device.read_timeout(&mut buf, 0) {
                        Ok(0) => break,
                        Ok(m) => {
                            if let Some(frames) = parse_input_report_0x30(&buf[..m]) {
                                drained_packets.push(frames);
                            }
                        }
                        Err(err) => {
                            drain_err = Some(err);
                            break;
                        }
                    }
                }

                if !drained_packets.is_empty() {
                    let now = Instant::now();
                    let dt_total = match last_imu_packet {
                        Some(prev) => now.saturating_duration_since(prev).as_secs_f32().min(0.05),
                        None => 0.0,
                    };
                    last_imu_packet = Some(now);

                    if let Some(batch) =
                        process_imu_packet_batch(&mut processor, &drained_packets, dt_total, now)
                    {
                        let res = batch.latest.result;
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
                            if batch.any_calibration_finished {
                                s.calibration_generation = s.calibration_generation.wrapping_add(1);
                            }
                        });

                        if config.debug {
                            debug_packet_count =
                                debug_packet_count.saturating_add(drained_packets.len() as u32);
                            debug_dup_count = debug_dup_count.saturating_add(batch.dup_count);
                            let dbg_elapsed = now.saturating_duration_since(debug_window_start);
                            if dbg_elapsed >= Duration::from_secs(1) {
                                let elapsed_secs = dbg_elapsed.as_secs_f32().max(1e-3);
                                let pkt_rate = debug_packet_count as f32 / elapsed_secs;
                                let frame_kind = if debug_dup_count * 2 >= debug_packet_count {
                                    "dup"
                                } else {
                                    "unique"
                                };
                                let accel_mag = res.accel_bevy.length();
                                let (accel_pitch, accel_roll) =
                                    accel_pitch_roll_deg(res.accel_bevy);
                                let (pitch, roll, yaw) = quat_pitch_roll_yaw_deg(res.orientation);
                                println!(
                                    "[DEBUG] {pkt_rate:.1} pkt/s ({frame_kind}) | |a|={accel_mag:.2}g accel(pitch={accel_pitch:+.1}°, roll={accel_roll:+.1}°) | mahony(pitch={pitch:+.1}°, roll={roll:+.1}°, yaw={yaw:+.1}°)"
                                );
                                debug_window_start = now;
                                debug_packet_count = 0;
                                debug_dup_count = 0;
                            }
                        }
                    }
                }

                if let Some(err) = drain_err {
                    eprintln!("[HID] Read error (disconnected): {err}");
                    break;
                }
            }
            Err(err) => {
                eprintln!("[HID] Read error (disconnected): {err}");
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

    fn finish_stationary_calibration(proc: &mut ImuProcessor, t0: Instant) -> Instant {
        let flat = RawImuFrame {
            accel_raw: [0, 0, 4096],
            gyro_raw: [0, 0, 0],
        };
        proc.start_calibration_at(t0);
        process_imu_packet(proc, [flat; 3], 0.0, t0);
        let t_cal = t0 + Duration::from_millis(1000);
        let done = process_imu_packet(proc, [flat; 3], 0.001, t_cal);
        assert!(done.calibration_just_finished);
        t_cal
    }

    #[test]
    fn high_frequency_1000hz_unique_frames_integrate_exact_90_deg() {
        let t0 = Instant::now();
        let mut proc = ImuProcessor::new();
        let t_start = finish_stationary_calibration(&mut proc, t0);

        // 1286 * (936 / 13371) deg/s = 90.023 deg/s around Switch +Z (Bevy +Y)
        let f0 = RawImuFrame {
            accel_raw: [0, 0, 4096],
            gyro_raw: [0, 0, 1285],
        };
        let f1 = RawImuFrame {
            accel_raw: [0, 0, 4096],
            gyro_raw: [0, 0, 1286],
        };
        let f2 = RawImuFrame {
            accel_raw: [0, 0, 4096],
            gyro_raw: [0, 0, 1287],
        };

        let mut total_dt = 0.0_f32;
        let mut last_q = Quat::IDENTITY;
        for i in 1..=1000 {
            let now = t_start + Duration::from_millis(i);
            let out = process_imu_packet(&mut proc, [f0, f1, f2], 0.001, now);
            assert!(!out.is_duplicate_frames);
            total_dt += out.integrated_dt;
            last_q = out.result.orientation;
        }

        assert!(
            total_dt <= 1.001,
            "integrated dt must not exceed wall clock: {total_dt}"
        );
        let (_, _, yaw_deg) = quat_pitch_roll_yaw_deg(last_q);
        assert!(
            (yaw_deg - 90.0).abs() < 1.0,
            "expected ~90 deg yaw at 1000Hz unique frames, got {yaw_deg}"
        );
    }

    #[test]
    fn high_frequency_1000hz_duplicate_frames_integrate_exact_90_deg() {
        let t0 = Instant::now();
        let mut proc = ImuProcessor::new();
        let t_start = finish_stationary_calibration(&mut proc, t0);

        let dup_frame = RawImuFrame {
            accel_raw: [0, 0, 4096],
            gyro_raw: [0, 0, 1286],
        };

        let mut total_dt = 0.0_f32;
        let mut last_q = Quat::IDENTITY;
        for i in 1..=1000 {
            let now = t_start + Duration::from_millis(i);
            let out = process_imu_packet(&mut proc, [dup_frame; 3], 0.001, now);
            assert!(out.is_duplicate_frames);
            total_dt += out.integrated_dt;
            last_q = out.result.orientation;
        }

        assert!(
            total_dt <= 1.001,
            "integrated dt must not exceed wall clock: {total_dt}"
        );
        let (_, _, yaw_deg) = quat_pitch_roll_yaw_deg(last_q);
        assert!(
            (yaw_deg - 90.0).abs() < 1.0,
            "expected ~90 deg yaw at 1000Hz duplicate frames, got {yaw_deg}"
        );
    }

    #[test]
    fn parses_spi_reply_packet_0x21() {
        let mut pkt = [0u8; 49];
        pkt[0] = 0x21;
        pkt[13] = 0x90; // ACK + SPI read reply flag
        pkt[14] = 0x10; // SUBCMD_SPI_FLASH_READ
        pkt[15..19].copy_from_slice(&0x6020_u32.to_le_bytes());
        pkt[19] = 24;
        pkt[20] = 0x2A;
        pkt[43] = 0x7F;

        let payload = parse_spi_flash_reply(&pkt, 0x6020, 24).expect("valid 0x21 SPI reply");
        assert_eq!(payload.len(), 24);
        assert_eq!(payload[0], 0x2A);
        assert_eq!(payload[23], 0x7F);

        assert!(parse_spi_flash_reply(&pkt, 0x8026, 24).is_none());
        assert!(parse_spi_flash_reply(&pkt, 0x6020, 26).is_none());
    }

    #[test]
    fn drained_batch_distributes_dt_evenly_without_losing_trailing_packets() {
        let t0 = Instant::now();
        let mut proc = ImuProcessor::new();
        let t_start = finish_stationary_calibration(&mut proc, t0);

        let zero_pkt = [RawImuFrame {
            accel_raw: [0, 0, 4096],
            gyro_raw: [0, 0, 0],
        }; 3];
        let active_pkt = [RawImuFrame {
            accel_raw: [0, 0, 4096],
            gyro_raw: [0, 0, 1929], // 135 deg/s; 2 of 3 packets active => 90 deg/s average
        }; 3];
        let batch = [zero_pkt, active_pkt, active_pkt];

        let mut total_dt = 0.0_f32;
        let mut last_q = Quat::IDENTITY;
        for i in 1..=200 {
            let now = t_start + Duration::from_millis(i * 5);
            let out = process_imu_packet_batch(&mut proc, &batch, 0.005, now)
                .expect("non-empty batch should return outcome");
            assert_eq!(out.dup_count, 3);
            total_dt += out.total_integrated_dt;
            last_q = out.latest.result.orientation;
        }

        assert!(
            total_dt <= 1.001,
            "batch integrated dt must not exceed wall clock: {total_dt}"
        );
        let (_, _, yaw_deg) = quat_pitch_roll_yaw_deg(last_q);
        assert!(
            (yaw_deg - 90.0).abs() < 1.0,
            "expected ~90 deg yaw with evenly distributed drained dt, got {yaw_deg}"
        );
    }
}
