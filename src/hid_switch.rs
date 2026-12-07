use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use bevy::math::Quat;
use hidapi::{DeviceInfo, HidApi, HidDevice, HidResult};

use crate::imu::{
    CalibrationStatus, ImuCalibration, ImuProcessor, ImuStepResult, RawImuFrame,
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

                let (counter, calibration) = match initialize_switch_pro_usb(&device) {
                    Ok(res) => res,
                    Err(err) => {
                        eprintln!("[HID] Initialization sequence failed: {err}");
                        state.set_disconnected();
                        thread::sleep(Duration::from_millis(RECONNECT_RETRY_MS));
                        continue;
                    }
                };

                run_connected_session(&device, &device_name, counter, calibration, config, &state);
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

fn initialize_switch_pro_usb(device: &HidDevice) -> HidResult<(u8, ImuCalibration)> {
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

    // 2. Read SPI factory/user IMU calibration BEFORE enabling 0x30 full streaming
    // (mirrors SDL3's LoadIMUCalibration ordering so 0x30 traffic doesn't collide with 0x21 replies).
    let mut counter: u8 = 0;
    let calibration = read_imu_calibration(device, &mut counter);

    // 3. Subcommands (0x01 report ID, counter + 8 zero rumble bytes + subcommand + arg)
    send_subcommand(device, &mut counter, SUBCMD_ENABLE_IMU, 0x01)?;
    send_subcommand(device, &mut counter, SUBCMD_SET_INPUT_MODE, REPORT_ID_STANDARD_FULL)?;

    Ok((counter, calibration))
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
    let factory_bytes =
        read_spi_flash(device, counter, SPI_ADDR_FACTORY_IMU_CAL, SPI_FACTORY_CAL_LEN);
    let user_bytes = read_spi_flash(device, counter, SPI_ADDR_USER_IMU_CAL, SPI_USER_CAL_LEN);

    if let Some(factory) = factory_bytes.as_deref()
        && let Some(cal) = ImuCalibration::from_spi_factory_and_user(factory, user_bytes.as_deref())
    {
        return cal;
    }

    if let Some(user) = user_bytes.as_deref()
        && let Some(cal) = ImuCalibration::from_spi_user_bytes(user)
    {
        return cal;
    }

    ImuCalibration::default()
}

/// Estimates the true hardware IMU packet period from sustained packet windows,
/// filtering out Windows USB/HID scheduling jitter (inspired by SDL3 `m_ulIMUUpdateIntervalNS`).
#[derive(Debug, Clone)]
pub struct PacketRateEstimator {
    last_batch_time: Option<Instant>,
    window_start: Option<Instant>,
    window_packets: u32,
    estimated_pkt_dt: Option<f32>,
}

impl Default for PacketRateEstimator {
    fn default() -> Self {
        Self::new()
    }
}

impl PacketRateEstimator {
    const GAP_RESET_SECS: f32 = 0.05;
    const WARMUP_PACKETS: u32 = 32;
    const WINDOW_PACKETS: u32 = 200;
    const MIN_PKT_DT: f32 = 0.0004; // 2500 Hz cap
    const MAX_PKT_DT: f32 = 0.05;

    pub fn new() -> Self {
        Self {
            last_batch_time: None,
            window_start: None,
            window_packets: 0,
            estimated_pkt_dt: None,
        }
    }

    pub fn estimated_pkt_dt_ms(&self) -> Option<f32> {
        self.estimated_pkt_dt.map(|dt| dt * 1000.0)
    }

    /// Returns the total integration duration (`dt_total`) for a batch of `packet_count`
    /// HID packets arriving at `now`.
    pub fn compute_batch_dt(&mut self, packet_count: usize, now: Instant) -> f32 {
        if packet_count == 0 {
            return 0.0;
        }

        let Some(prev) = self.last_batch_time else {
            self.last_batch_time = Some(now);
            self.window_start = Some(now);
            return 0.0;
        };

        let raw_dt = now.saturating_duration_since(prev).as_secs_f32();
        self.last_batch_time = Some(now);

        if raw_dt > Self::GAP_RESET_SECS {
            self.window_start = Some(now);
            self.window_packets = 0;
            return raw_dt.min(Self::MAX_PKT_DT);
        }

        self.window_packets = self.window_packets.saturating_add(packet_count as u32);
        let threshold = if self.estimated_pkt_dt.is_none() {
            Self::WARMUP_PACKETS
        } else {
            Self::WINDOW_PACKETS
        };

        if self.window_packets >= threshold {
            if let Some(w_start) = self.window_start {
                let elapsed = now.saturating_duration_since(w_start).as_secs_f32();
                if elapsed > 0.0 {
                    let measured =
                        (elapsed / self.window_packets as f32).clamp(Self::MIN_PKT_DT, Self::MAX_PKT_DT);
                    self.estimated_pkt_dt = Some(match self.estimated_pkt_dt {
                        Some(prev_est) => 0.25 * measured + 0.75 * prev_est,
                        None => measured,
                    });
                }
            }
            self.window_start = Some(now);
            self.window_packets = 0;
        }

        match self.estimated_pkt_dt {
            Some(est) => (est * packet_count as f32).min(Self::MAX_PKT_DT),
            None => raw_dt.min(Self::MAX_PKT_DT),
        }
    }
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
/// unique samples are integrated in chronological order (`[2] -> [1] -> [0]`,
/// oldest to newest, matching Switch HID specification & SDL3) with `dt_packet / 3.0`.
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
    for frame in [frames[2], frames[1], frames[0]] {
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
    mut counter: u8,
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
    let mut rate_estimator = PacketRateEstimator::new();
    let mut idle_timeouts: u32 = 0;
    let mut zero_imu_since: Option<Instant> = None;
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

                    // Zero-IMU watchdog (SDL3 pattern): if IMU stops outputting nonzero samples for 3s, re-enable IMU.
                    let all_zero = drained_packets.iter().all(|frames| {
                        frames
                            .iter()
                            .all(|f| f.accel_raw == [0, 0, 0] && f.gyro_raw == [0, 0, 0])
                    });
                    if all_zero {
                        let since = *zero_imu_since.get_or_insert(now);
                        if now.saturating_duration_since(since) >= Duration::from_secs(3) {
                            println!("[HID] Zero IMU samples detected; re-enabling IMU...");
                            if send_subcommand(device, &mut counter, SUBCMD_ENABLE_IMU, 0x01).is_err()
                            {
                                break;
                            }
                            zero_imu_since = None;
                        }
                    } else {
                        zero_imu_since = None;
                    }

                    let dt_total = rate_estimator.compute_batch_dt(drained_packets.len(), now);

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
                                let dt_ms = rate_estimator
                                    .estimated_pkt_dt_ms()
                                    .unwrap_or_else(|| 1000.0 / pkt_rate.max(1.0));
                                let accel_mag = res.accel_bevy.length();
                                let (accel_pitch, accel_roll) =
                                    accel_pitch_roll_deg(res.accel_bevy);
                                let (pitch, roll, yaw) = quat_pitch_roll_yaw_deg(res.orientation);
                                let bias = res.gyro_bias_deg_s;
                                let zupt = if res.zupt_active { "ON" } else { "off" };
                                println!(
                                    "[DEBUG] {pkt_rate:.1} pkt/s ({frame_kind}, dt={dt_ms:.2}ms) | |a|={accel_mag:.2}g accel(p={accel_pitch:+.1}°, r={accel_roll:+.1}°) | mahony(p={pitch:+.1}°, r={roll:+.1}°, y={yaw:+.1}°) | bias=({:+.2},{:+.2},{:+.2})°/s zupt={zupt}",
                                    bias.x, bias.y, bias.z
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

    #[test]
    fn chronological_order_processes_oldest_frame_2_to_newest_frame_0() {
        let t0 = Instant::now();
        let mut proc = ImuProcessor::new();
        let t_start = finish_stationary_calibration(&mut proc, t0);

        // Switch 0x30 places newest at [0] and oldest at [2]
        let newest_tilted = RawImuFrame {
            accel_raw: [0, -2896, 2896], // tilted in Switch +Y -> Bevy +X
            gyro_raw: [0, 0, 0],
        };
        let middle = RawImuFrame {
            accel_raw: [0, -1000, 3972],
            gyro_raw: [0, 0, 0],
        };
        let oldest_flat = RawImuFrame {
            accel_raw: [0, 0, 4096],
            gyro_raw: [0, 0, 0],
        };

        let out = process_imu_packet(
            &mut proc,
            [newest_tilted, middle, oldest_flat],
            0.006,
            t_start + Duration::from_millis(6),
        );
        assert!(!out.is_duplicate_frames);
        // The returned result must correspond to the newest sample (`frames[0]`), NOT `frames[2]`.
        assert!(
            out.result.accel_bevy.x > 0.5,
            "expected newest frame[0] accel_bevy.x > 0.5, got {:?}",
            out.result.accel_bevy
        );
    }

    #[test]
    fn packet_rate_estimator_filters_usb_jitter_for_accurate_90_deg() {
        let t0 = Instant::now();
        let mut proc = ImuProcessor::new();
        let mut est = PacketRateEstimator::new();

        let flat = RawImuFrame {
            accel_raw: [0, 0, 4096],
            gyro_raw: [0, 0, 0],
        };
        let turn_90_dps = RawImuFrame {
            accel_raw: [0, 0, 4096],
            gyro_raw: [0, 0, 1286], // ~90.02 deg/s
        };

        // 1.0s warmup + calibration at 500 Hz (2ms nominal) with heavy +/-1.4ms OS arrival jitter
        proc.start_calibration_at(t0);
        for i in 0..=500 {
            let jitter_us: i64 = if i == 0 || i == 500 {
                0
            } else if i % 2 == 0 {
                1400
            } else {
                -1400
            };
            let arrival_us = (i as i64) * 2000 + jitter_us;
            let now = t0 + Duration::from_micros(arrival_us.max(0) as u64);
            let dt = est.compute_batch_dt(1, now);
            process_imu_packet(&mut proc, [flat; 3], dt, now);
        }

        let est_ms = est
            .estimated_pkt_dt_ms()
            .expect("estimator should lock during warmup");
        assert!(
            (est_ms - 2.0).abs() < 0.05,
            "expected ~2.00ms estimated packet period, got {est_ms}"
        );

        // 1.0s turn at 500 Hz with +/-1.4ms arrival jitter
        let t_turn_start = t0 + Duration::from_millis(1000);
        let mut last_q = Quat::IDENTITY;
        for i in 1..=500 {
            let jitter_us: i64 = if i == 500 {
                0
            } else if i % 2 == 0 {
                1400
            } else {
                -1400
            };
            let arrival_us = (i as i64) * 2000 + jitter_us;
            let now = t_turn_start + Duration::from_micros(arrival_us.max(0) as u64);
            let dt = est.compute_batch_dt(1, now);
            last_q = process_imu_packet(&mut proc, [turn_90_dps; 3], dt, now)
                .result
                .orientation;
        }

        let (_, _, yaw_deg) = quat_pitch_roll_yaw_deg(last_q);
        assert!(
            (yaw_deg - 90.0).abs() < 1.0,
            "expected ~90 deg yaw under USB jitter, got {yaw_deg}"
        );
    }
}
