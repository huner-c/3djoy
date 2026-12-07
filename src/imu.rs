use std::f32::consts::PI;
use std::time::Instant;

use bevy::math::{Quat, Vec3};

/// Default Switch Pro accelerometer scale: raw counts per 1g = 4096.
pub const ACCEL_SCALE_G: f32 = 1.0 / 4096.0;

/// Default Switch Pro gyroscope scale: 936 deg/s / 13371 LSB (~0.07000 deg/s/LSB -> rad/s).
pub const GYRO_SCALE_RAD_S: f32 = (936.0_f32 / 13371.0_f32).to_radians();

/// Stationary gyro bias sampling duration.
pub const CALIBRATION_DURATION_SECS: f32 = 1.0;

/// Default Mahony proportional gain for clean gravity alignment.
pub const DEFAULT_KP: f32 = 1.2;

/// Default Mahony integral gain for continuous in-flight gyro bias compensation.
pub const DEFAULT_KI: f32 = 0.05;

/// Maximum deviation from 1.0g where accelerometer gravity correction is trusted.
pub const GRAVITY_GATE_TOLERANCE_G: f32 = 0.25;

/// Maximum accel delta squared (g²) allowed between consecutive packets during startup calibration.
pub const CAL_MOTION_ACCEL_DELTA_SQ: f32 = 0.08 * 0.08;

/// Maximum angular deviation (rad/s) from running mean allowed during startup calibration.
pub const CAL_MOTION_GYRO_DEV_RAD_S: f32 = 0.25;

/// Continuous stationary duration required before Zero-Velocity Update (ZUPT) adapts gyro bias.
pub const ZUPT_HOLD_SECS: f32 = 0.5;

/// Maximum unbiased gyro angular speed (rad/s) considered stationary for ZUPT.
pub const ZUPT_GYRO_THRESHOLD_RAD_S: f32 = 0.025;

/// Maximum orientation-independent accel delta squared (g²) considered stationary for ZUPT.
pub const ZUPT_ACCEL_DELTA_SQ: f32 = 0.035 * 0.035;

/// Exponential moving average smoothing factor for live ZUPT gyro bias adaptation.
pub const ZUPT_EMA_ALPHA: f32 = 0.005;

/// Origin of the active IMU scaling calibration parameters.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CalibrationSource {
    Default,
    SpiFactory,
    SpiUser,
}

impl CalibrationSource {
    pub fn label(self) -> &'static str {
        match self {
            CalibrationSource::Default => "Default (standard Switch Pro)",
            CalibrationSource::SpiFactory => "SPI Factory (0x6020)",
            CalibrationSource::SpiUser => "SPI User (0x8026)",
        }
    }
}

/// Per-axis IMU offset and sensitivity coefficients parsed from Switch Pro SPI flash
/// or initialized to standard defaults.
///
/// Matches SDL3 (`SDL_hidapi_switch.c`): `accel_origin` is used solely to compute the
/// accelerometer sensitivity denominator (`4.0 / (accel_sens - accel_origin)`), while
/// runtime `accel_raw` is NOT offset-subtracted; `gyro_origin` IS subtracted from
/// runtime `gyro_raw` before multiplying by `gyro_coeff`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuCalibration {
    pub gyro_origin: [i16; 3],
    pub accel_coeff: [f32; 3],
    pub gyro_coeff: [f32; 3],
    pub source: CalibrationSource,
}

impl Default for ImuCalibration {
    fn default() -> Self {
        Self {
            gyro_origin: [0; 3],
            accel_coeff: [ACCEL_SCALE_G; 3],
            gyro_coeff: [GYRO_SCALE_RAD_S; 3],
            source: CalibrationSource::Default,
        }
    }
}

impl ImuCalibration {
    /// Parses factory SPI calibration (`0x6020`, 24 bytes) and optionally merges user SPI
    /// origin offsets (`0x8026`, 26 bytes with `0xB2, 0xA1` magic) while preserving factory
    /// sensitivities, matching SDL3 `LoadIMUCalibration`.
    pub fn from_spi_factory_and_user(factory: &[u8], user: Option<&[u8]>) -> Option<Self> {
        if factory.len() < 24 {
            return None;
        }
        let block = &factory[..24];
        if block.iter().all(|&b| b == 0x00) || block.iter().all(|&b| b == 0xFF) {
            return None;
        }

        let read_i16 = |src: &[u8], byte_offset: usize| -> i16 {
            i16::from_le_bytes([src[byte_offset], src[byte_offset + 1]])
        };

        let mut accel_origin = [read_i16(block, 0), read_i16(block, 2), read_i16(block, 4)];
        let accel_sens = [read_i16(block, 6), read_i16(block, 8), read_i16(block, 10)];
        let mut gyro_origin = [read_i16(block, 12), read_i16(block, 14), read_i16(block, 16)];
        let gyro_sens = [read_i16(block, 18), read_i16(block, 20), read_i16(block, 22)];
        let mut source = CalibrationSource::SpiFactory;

        if let Some(u) = user
            && u.len() >= 26
            && u[0] == 0xB2
            && u[1] == 0xA1
        {
            accel_origin = [read_i16(u, 2), read_i16(u, 4), read_i16(u, 6)];
            gyro_origin = [read_i16(u, 14), read_i16(u, 16), read_i16(u, 18)];
            source = CalibrationSource::SpiUser;
        }

        let mut accel_coeff = [0.0_f32; 3];
        let mut gyro_coeff = [0.0_f32; 3];

        for i in 0..3 {
            if accel_origin[i] == -1
                || accel_sens[i] == -1
                || accel_sens[i] == 0
                || accel_sens[i] == accel_origin[i]
            {
                return None;
            }
            if gyro_origin[i] == -1
                || gyro_sens[i] == -1
                || gyro_sens[i] == 0
                || gyro_sens[i] == gyro_origin[i]
            {
                return None;
            }

            let a_delta = (accel_sens[i] as i32 - accel_origin[i] as i32) as f32;
            let g_delta = (gyro_sens[i] as i32 - gyro_origin[i] as i32) as f32;

            let a_c = 4.0 / a_delta;
            let g_deg = 936.0 / g_delta;

            if !a_c.is_finite()
                || !(1e-5..=1e-2).contains(&a_c)
                || !g_deg.is_finite()
                || !(0.005..=0.5).contains(&g_deg)
            {
                return None;
            }

            accel_coeff[i] = a_c;
            gyro_coeff[i] = g_deg.to_radians();
        }

        Some(Self {
            gyro_origin,
            accel_coeff,
            gyro_coeff,
            source,
        })
    }

    /// Parses a standalone 26-byte user calibration block (`0x8026`) when factory SPI is unavailable.
    pub fn from_spi_user_bytes(data: &[u8]) -> Option<Self> {
        if data.len() < 26 || data[0] != 0xB2 || data[1] != 0xA1 {
            return None;
        }
        let mut cal = Self::from_spi_factory_and_user(&data[2..26], None)?;
        cal.source = CalibrationSource::SpiUser;
        Some(cal)
    }

    pub fn effective_gyro_deg_per_lsb(&self, gyro_scale: f32) -> [f32; 3] {
        [
            self.gyro_coeff[0].to_degrees() * gyro_scale,
            self.gyro_coeff[1].to_degrees() * gyro_scale,
            self.gyro_coeff[2].to_degrees() * gyro_scale,
        ]
    }
}

/// Single IMU frame decoded from a Switch Pro `0x30` input report.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RawImuFrame {
    pub accel_raw: [i16; 3],
    pub gyro_raw: [i16; 3],
}

impl RawImuFrame {
    /// Converts raw integer samples to physical Switch IMU units:
    /// accelerometer in `g` and gyroscope in `rad/s`, applying SPI/default calibration and `gyro_scale`.
    pub fn to_scaled_vectors_with_calibration(
        self,
        cal: &ImuCalibration,
        gyro_scale: f32,
    ) -> (Vec3, Vec3) {
        let accel = Vec3::new(
            self.accel_raw[0] as f32 * cal.accel_coeff[0],
            self.accel_raw[1] as f32 * cal.accel_coeff[1],
            self.accel_raw[2] as f32 * cal.accel_coeff[2],
        );

        let gyro = Vec3::new(
            (self.gyro_raw[0] as i32 - cal.gyro_origin[0] as i32) as f32
                * cal.gyro_coeff[0]
                * gyro_scale,
            (self.gyro_raw[1] as i32 - cal.gyro_origin[1] as i32) as f32
                * cal.gyro_coeff[1]
                * gyro_scale,
            (self.gyro_raw[2] as i32 - cal.gyro_origin[2] as i32) as f32
                * cal.gyro_coeff[2]
                * gyro_scale,
        );

        (accel, gyro)
    }
}

/// Maps a 3D vector (accelerometer or gyroscope) from the Nintendo Switch Pro IMU
/// coordinate frame to Bevy's right-handed Y-up world coordinate system.
///
/// Switch Pro IMU frame (right-handed):
/// - `+X`: forward (toward USB-C / top triggers)
/// - `+Y`: left (toward left grip)
/// - `+Z`: up (out of face buttons)
///
/// Bevy world frame (right-handed Y-up, camera looking along `-Z` from `+Z`):
/// - `+X`: right
/// - `+Y`: up
/// - `+Z`: toward viewer (back of gamepad)
///
/// Note: If a third-party Switch-mode controller mounts its IMU rotated differently,
/// adjust the component order or signs right here in this single function.
#[inline]
pub fn map_switch_imu_to_bevy(v: Vec3) -> Vec3 {
    Vec3::new(-v.y, v.z, -v.x)
}

/// Extracts only the Y-axis yaw rotation from `q` via twist-swing decomposition.
#[inline]
pub fn extract_yaw_quat(q: Quat) -> Quat {
    let yaw_twist = Quat::from_xyzw(0.0, q.y, 0.0, q.w);
    if yaw_twist.length_squared() > 1e-12 {
        yaw_twist.normalize()
    } else {
        Quat::IDENTITY
    }
}

/// Applies yaw-only recentering (preserving the true gravity horizon) and optional
/// 180-degree view flip.
#[inline]
pub fn apply_recenter_and_flip(current: Quat, offset: Quat, flipped: bool) -> Quat {
    let yaw_offset = extract_yaw_quat(offset);
    let recentered = (yaw_offset.inverse() * current).normalize();
    if flipped {
        (Quat::from_rotation_y(PI) * recentered).normalize()
    } else {
        recentered
    }
}

/// Flight-grade 6-DOF Mahony PI AHRS filter operating in Bevy's right-handed Y-up frame
/// (gravity reference direction `+Y`), using exact axis-angle quaternion exponential integration.
#[derive(Debug, Clone)]
pub struct MahonyFilter {
    q: Quat,
    kp: f32,
    ki: f32,
    integral_err: Vec3,
    initialized_gravity: bool,
}

impl Default for MahonyFilter {
    fn default() -> Self {
        Self::new(DEFAULT_KP, DEFAULT_KI)
    }
}

impl MahonyFilter {
    pub fn new(kp: f32, ki: f32) -> Self {
        Self {
            q: Quat::IDENTITY,
            kp,
            ki,
            integral_err: Vec3::ZERO,
            initialized_gravity: false,
        }
    }

    pub fn reset(&mut self) {
        self.q = Quat::IDENTITY;
        self.integral_err = Vec3::ZERO;
        self.initialized_gravity = false;
    }

    #[cfg(test)]
    pub fn orientation(&self) -> Quat {
        self.q
    }

    /// Advances the filter by `dt` seconds using Bevy-mapped `accel_g` (in `g`)
    /// and `gyro_rad_s` (in `rad/s`).
    pub fn update(&mut self, accel_g: Vec3, gyro_rad_s: Vec3, dt: f32) -> Quat {
        // Snap pitch/roll to the gravity vector on the first valid sample even when
        // `dt == 0.0` (e.g. the very first packet), so initial tilt is immediate without
        // fabricating elapsed integration time.
        let accel_len_sq = accel_g.length_squared();
        if !self.initialized_gravity && accel_len_sq > 1e-4 {
            let a_norm = accel_g / accel_len_sq.sqrt();
            self.q = Quat::from_rotation_arc(a_norm, Vec3::Y).normalize();
            self.initialized_gravity = true;
            return self.q;
        }

        if dt <= 0.0 || !dt.is_finite() {
            return self.q;
        }

        let mut omega_corr = gyro_rad_s + self.integral_err;

        // Apply PI accelerometer gravity correction ONLY when |a| is close to 1g;
        // during hard rotations or shakes, rely 100% on pure gyro integration.
        let accel_len = accel_len_sq.sqrt();
        if accel_len_sq > 1e-6 && (accel_len - 1.0).abs() < GRAVITY_GATE_TOLERANCE_G {
            let a_meas = accel_g / accel_len;
            let v_est = self.q.conjugate() * Vec3::Y;
            let err = a_meas.cross(v_est);

            self.integral_err =
                (self.integral_err + err * (self.ki * dt)).clamp(Vec3::splat(-0.5), Vec3::splat(0.5));
            omega_corr = gyro_rad_s + self.kp * err + self.integral_err;
        }

        // Exact axis-angle exponential quaternion integration: q_{k+1} = q_k * exp(0.5 * omega * dt)
        self.q = (self.q * Quat::from_scaled_axis(omega_corr * dt)).normalize();
        self.q
    }
}

/// Computes pure accelerometer pitch and roll angles in degrees (YXZ Bevy convention).
#[inline]
pub fn accel_pitch_roll_deg(accel_bevy: Vec3) -> (f32, f32) {
    let pitch = (-accel_bevy.z)
        .atan2((accel_bevy.x * accel_bevy.x + accel_bevy.y * accel_bevy.y).sqrt())
        .to_degrees();
    let roll = accel_bevy.x.atan2(accel_bevy.y).to_degrees();
    (pitch, roll)
}

/// Computes `(pitch, roll, yaw)` in degrees from an orientation quaternion (YXZ Bevy convention).
#[inline]
pub fn quat_pitch_roll_yaw_deg(q: Quat) -> (f32, f32, f32) {
    let (yaw, pitch, roll) = q.to_euler(bevy::math::EulerRot::YXZ);
    (pitch.to_degrees(), roll.to_degrees(), yaw.to_degrees())
}

/// Calibration phase reported by [`ImuProcessor`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CalibrationStatus {
    Calibrating { progress: f32 },
    Ready,
}

/// Result produced after feeding one raw IMU frame into [`ImuProcessor`].
#[derive(Debug, Clone, Copy)]
pub struct ImuStepResult {
    pub orientation: Quat,
    pub accel_bevy: Vec3,
    pub gyro_bias_deg_s: Vec3,
    pub zupt_active: bool,
    pub status: CalibrationStatus,
    pub calibration_just_finished: bool,
}

/// Stateful IMU processor handling Switch->Bevy axis mapping, motion-rejected stationary
/// gyro bias calibration (~1 s), orientation-independent accel-delta ZUPT, and 6-DOF Mahony fusion.
pub struct ImuProcessor {
    filter: MahonyFilter,
    calibration: ImuCalibration,
    gyro_scale: f32,
    gyro_bias: Vec3,
    bias_sum: Vec3,
    bias_samples: u32,
    calibration_start: Option<Instant>,
    stationary_secs: f32,
    prev_accel_bevy: Option<Vec3>,
}

impl Default for ImuProcessor {
    fn default() -> Self {
        Self::new()
    }
}

impl ImuProcessor {
    pub fn new() -> Self {
        Self::with_config(ImuCalibration::default(), 1.0)
    }

    pub fn with_config(calibration: ImuCalibration, gyro_scale: f32) -> Self {
        let mut proc = Self {
            filter: MahonyFilter::default(),
            calibration,
            gyro_scale,
            gyro_bias: Vec3::ZERO,
            bias_sum: Vec3::ZERO,
            bias_samples: 0,
            calibration_start: None,
            stationary_secs: 0.0,
            prev_accel_bevy: None,
        };
        proc.start_calibration_at(Instant::now());
        proc
    }

    /// Starts (or restarts) a ~1 second stationary gyro bias calibration window.
    pub fn start_calibration(&mut self) {
        self.start_calibration_at(Instant::now());
    }

    pub fn start_calibration_at(&mut self, now: Instant) {
        self.bias_sum = Vec3::ZERO;
        self.bias_samples = 0;
        self.stationary_secs = 0.0;
        self.prev_accel_bevy = None;
        self.calibration_start = Some(now);
    }

    /// Feeds one raw IMU frame with an explicit timestamp (useful for deterministic tests).
    pub fn process_frame_at(
        &mut self,
        frame: RawImuFrame,
        dt: f32,
        now: Instant,
    ) -> ImuStepResult {
        let (accel_switch, gyro_switch) =
            frame.to_scaled_vectors_with_calibration(&self.calibration, self.gyro_scale);
        let accel_bevy = map_switch_imu_to_bevy(accel_switch);
        let gyro_bevy = map_switch_imu_to_bevy(gyro_switch);

        let accel_delta_sq = match self.prev_accel_bevy {
            Some(prev) => (accel_bevy - prev).length_squared(),
            None => 0.0,
        };
        self.prev_accel_bevy = Some(accel_bevy);

        if let Some(start) = self.calibration_start {
            let dev_exceeded = if self.bias_samples >= 8 {
                let running_avg = self.bias_sum / self.bias_samples as f32;
                (gyro_bevy - running_avg).length() > CAL_MOTION_GYRO_DEV_RAD_S
            } else {
                false
            };

            if accel_delta_sq > CAL_MOTION_ACCEL_DELTA_SQ || dev_exceeded {
                self.bias_sum = Vec3::ZERO;
                self.bias_samples = 0;
                self.calibration_start = Some(now);
                let orientation = self.filter.update(accel_bevy, gyro_bevy - self.gyro_bias, dt);
                return ImuStepResult {
                    orientation,
                    accel_bevy,
                    gyro_bias_deg_s: self.gyro_bias * (180.0 / PI),
                    zupt_active: false,
                    status: CalibrationStatus::Calibrating { progress: 0.0 },
                    calibration_just_finished: false,
                };
            }

            self.bias_sum += gyro_bevy;
            self.bias_samples = self.bias_samples.saturating_add(1);

            let elapsed = now.saturating_duration_since(start).as_secs_f32();
            let progress = (elapsed / CALIBRATION_DURATION_SECS).clamp(0.0, 1.0);

            if elapsed >= CALIBRATION_DURATION_SECS && self.bias_samples > 0 {
                self.gyro_bias = self.bias_sum / self.bias_samples as f32;
                self.calibration_start = None;
                self.stationary_secs = 0.0;
                self.filter.reset();
                let orientation = self.filter.update(accel_bevy, Vec3::ZERO, dt);
                return ImuStepResult {
                    orientation,
                    accel_bevy,
                    gyro_bias_deg_s: self.gyro_bias * (180.0 / PI),
                    zupt_active: false,
                    status: CalibrationStatus::Ready,
                    calibration_just_finished: true,
                };
            }

            let orientation = self
                .filter
                .update(accel_bevy, gyro_bevy - self.gyro_bias, dt);
            return ImuStepResult {
                orientation,
                accel_bevy,
                gyro_bias_deg_s: self.gyro_bias * (180.0 / PI),
                zupt_active: false,
                status: CalibrationStatus::Calibrating { progress },
                calibration_just_finished: false,
            };
        }

        // Orientation-independent Zero-Velocity Update (ZUPT): adapt gyro bias gently via
        // EMA when gyro is quiet and consecutive accel delta is tiny for >= 0.5s.
        let mut gyro_unbiased = gyro_bevy - self.gyro_bias;
        let mut zupt_active = false;
        if gyro_unbiased.length() < ZUPT_GYRO_THRESHOLD_RAD_S && accel_delta_sq < ZUPT_ACCEL_DELTA_SQ {
            if dt > 0.0 && dt.is_finite() {
                self.stationary_secs += dt;
                if self.stationary_secs >= ZUPT_HOLD_SECS {
                    self.gyro_bias = self.gyro_bias.lerp(gyro_bevy, ZUPT_EMA_ALPHA);
                    gyro_unbiased = gyro_bevy - self.gyro_bias;
                    zupt_active = true;
                }
            }
        } else {
            self.stationary_secs = 0.0;
        }

        let orientation = self.filter.update(accel_bevy, gyro_unbiased, dt);
        ImuStepResult {
            orientation,
            accel_bevy,
            gyro_bias_deg_s: self.gyro_bias * (180.0 / PI),
            zupt_active,
            status: CalibrationStatus::Ready,
            calibration_just_finished: false,
        }
    }
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use super::*;

    #[test]
    fn mahony_converges_to_tilted_gravity() {
        // Gravity at 45 deg pitch (tilted around +X so accel points in (0, cos45, -sin45))
        let mut filter = MahonyFilter::default();
        let pitch_45 = Quat::from_rotation_x(45.0_f32.to_radians());
        let accel_sensor = pitch_45.inverse() * Vec3::Y;

        // First call snaps; subsequent calls remain stable.
        for _ in 0..10 {
            filter.update(accel_sensor, Vec3::ZERO, 0.005);
        }

        let rotated_up = filter.orientation() * accel_sensor;
        assert!((rotated_up - Vec3::Y).length() < 1e-3);

        // Also test slewing from flat to 45 deg roll without snapping using default PI gains
        let mut slew_filter = MahonyFilter::default();
        slew_filter.update(Vec3::Y, Vec3::ZERO, 0.005);
        let roll_45 = Quat::from_rotation_z(45.0_f32.to_radians());
        let rolled_accel = roll_45.inverse() * Vec3::Y;
        for _ in 0..1000 {
            slew_filter.update(rolled_accel, Vec3::ZERO, 0.005);
        }
        let aligned_5s = slew_filter.orientation() * rolled_accel;
        assert!(
            (aligned_5s - Vec3::Y).length() < 0.03,
            "expected near-convergence to +Y after 5s, got {aligned_5s:?}"
        );

        // Allow PI integral term to fully settle
        for _ in 0..12_000 {
            slew_filter.update(rolled_accel, Vec3::ZERO, 0.005);
        }
        let aligned_settled = slew_filter.orientation() * rolled_accel;
        assert!(
            (aligned_settled - Vec3::Y).length() < 0.005,
            "expected full PI convergence to +Y, got {aligned_settled:?}"
        );
    }

    #[test]
    fn mahony_integrates_90_deg_yaw_around_y() {
        let mut filter = MahonyFilter::default();
        filter.update(Vec3::Y, Vec3::ZERO, 0.005);

        let yaw_rate = PI / 2.0; // 90 deg/s
        let dt = 0.005;
        for _ in 0..200 {
            filter.update(Vec3::Y, Vec3::new(0.0, yaw_rate, 0.0), dt);
        }

        let expected = Quat::from_rotation_y(PI / 2.0);
        let dot = filter.orientation().dot(expected).abs();
        assert!(dot > 0.9999, "expected exact 90 deg yaw, dot={dot}");
    }

    #[test]
    fn gyro_bias_calibration_removes_constant_drift() {
        let t0 = Instant::now();
        let mut proc = ImuProcessor::new();
        proc.start_calibration_at(t0);

        // Flat in Switch frame: accel +Z = +4096 (1g), constant gyro bias on Z = 200 counts
        let bias_frame = RawImuFrame {
            accel_raw: [0, 0, 4096],
            gyro_raw: [12, -18, 200],
        };

        let mut finished = false;
        for i in 1..=250 {
            let now = t0 + Duration::from_millis(i * 5);
            let res = proc.process_frame_at(bias_frame, 0.005, now);
            if res.calibration_just_finished {
                finished = true;
            }
        }
        assert!(finished, "calibration should complete after 1s");

        // Feed the same stationary biased frame for another second; orientation should stay near identity.
        let mut last = Quat::IDENTITY;
        for i in 251..=450 {
            let now = t0 + Duration::from_millis(i * 5);
            last = proc.process_frame_at(bias_frame, 0.005, now).orientation;
        }
        assert!(
            last.dot(Quat::IDENTITY).abs() > 0.9999,
            "expected zero drift after calibration, got {last:?}"
        );
    }

    #[test]
    fn yaw_only_recenter_preserves_true_horizon() {
        // Recenter while tilted 30 deg pitch + 60 deg yaw
        let tilted_offset = Quat::from_euler(
            bevy::math::EulerRot::YXZ,
            60.0_f32.to_radians(),
            30.0_f32.to_radians(),
            0.0,
        );
        let at_recenter = apply_recenter_and_flip(tilted_offset, tilted_offset, false);
        let (p0, r0, y0) = quat_pitch_roll_yaw_deg(at_recenter);
        assert!(y0.abs() < 0.05, "yaw should recenter to 0, got {y0}");
        assert!((p0 - 30.0).abs() < 0.05, "true 30 deg pitch must remain, got {p0}");
        assert!(r0.abs() < 0.05, "roll must remain 0, got {r0}");

        // Now place controller flat and rotate to 150 deg yaw -> pure 90 deg yaw with zero phantom tilt
        let rotated_flat = Quat::from_rotation_y(150.0_f32.to_radians());
        let relative = apply_recenter_and_flip(rotated_flat, tilted_offset, false);
        let (p1, r1, y1) = quat_pitch_roll_yaw_deg(relative);
        assert!(p1.abs() < 0.05, "no phantom pitch expected, got {p1}");
        assert!(r1.abs() < 0.05, "no phantom roll expected, got {r1}");
        assert!((y1 - 90.0).abs() < 0.05, "expected 90 deg yaw, got {y1}");

        // Mirror flip rotates 180 deg around Y without corrupting horizon
        let flat_yaw = Quat::from_rotation_y(60.0_f32.to_radians());
        let flipped = apply_recenter_and_flip(flat_yaw, tilted_offset, true);
        let expected_flip = Quat::from_rotation_y(PI);
        assert!(flipped.dot(expected_flip).abs() > 0.9999);
    }

    #[test]
    fn accel_and_quat_euler_angles_match() {
        let q = Quat::from_euler(bevy::math::EulerRot::YXZ, 0.25, 45.0_f32.to_radians(), 30.0_f32.to_radians());
        let accel_bevy = q.inverse() * Vec3::Y;

        let (ap, ar) = accel_pitch_roll_deg(accel_bevy);
        let (qp, qr, qy) = quat_pitch_roll_yaw_deg(q);

        assert!((ap - 45.0).abs() < 0.05, "accel pitch={ap}");
        assert!((ar - 30.0).abs() < 0.05, "accel roll={ar}");
        assert!((qp - 45.0).abs() < 0.05, "quat pitch={qp}");
        assert!((qr - 30.0).abs() < 0.05, "quat roll={qr}");
        assert!((qy - 0.25_f32.to_degrees()).abs() < 0.05, "quat yaw={qy}");
    }

    #[test]
    fn gyro_scale_scales_integration_proportionally() {
        let cal = ImuCalibration::default();
        let frame = RawImuFrame {
            accel_raw: [0, 0, 4096],
            gyro_raw: [0, 0, 1000],
        };
        let (accel, gyro_half) = frame.to_scaled_vectors_with_calibration(&cal, 0.5);
        let (_, gyro_full) = frame.to_scaled_vectors_with_calibration(&cal, 1.0);
        assert!((accel.z - 1.0).abs() < 1e-5);
        assert!((gyro_half.z - gyro_full.z * 0.5).abs() < 1e-6);
    }

    #[test]
    fn parses_spi_factory_and_user_calibration() {
        let mut factory_raw = [0u8; 24];
        let vals: [i16; 12] = [
            -710, 0, 0, // accel_origin (Switch Pro horizontal trap!)
            16384 - 710, 16384, 16384, // accel_sens (delta = 16384 -> 4/16384 = 1/4096)
            5, -5, 12, // gyro_origin
            13376, 13366, 13383, // gyro_sens (delta = 13371)
        ];
        for (idx, val) in vals.iter().enumerate() {
            let bytes = val.to_le_bytes();
            factory_raw[idx * 2] = bytes[0];
            factory_raw[idx * 2 + 1] = bytes[1];
        }

        let factory = ImuCalibration::from_spi_factory_and_user(&factory_raw, None)
            .expect("valid SPI factory calibration");
        assert_eq!(factory.source, CalibrationSource::SpiFactory);
        assert_eq!(factory.gyro_origin, [5, -5, 12]);
        for c in factory.accel_coeff {
            assert!((c - ACCEL_SCALE_G).abs() < 1e-7);
        }
        for c in factory.gyro_coeff {
            assert!((c - GYRO_SCALE_RAD_S).abs() < 1e-7);
        }

        // User cal overrides origins ONLY while keeping factory sensitivities (even if user sens bytes are 0)
        let mut user_buf = [0u8; 26];
        user_buf[0] = 0xB2;
        user_buf[1] = 0xA1;
        user_buf[14..16].copy_from_slice(&25_i16.to_le_bytes()); // user gyro_origin[0]
        user_buf[16..18].copy_from_slice(&(-15_i16).to_le_bytes()); // user gyro_origin[1]
        user_buf[18..20].copy_from_slice(&40_i16.to_le_bytes()); // user gyro_origin[2]

        let merged = ImuCalibration::from_spi_factory_and_user(&factory_raw, Some(&user_buf))
            .expect("valid merged factory+user SPI cal");
        assert_eq!(merged.source, CalibrationSource::SpiUser);
        assert_eq!(merged.gyro_origin, [25, -15, 40]);
        let expected_merged_gyro = [
            (936.0_f32 / (13376.0 - 25.0)).to_radians(),
            (936.0_f32 / (13366.0 - (-15.0))).to_radians(),
            (936.0_f32 / (13383.0 - 40.0)).to_radians(),
        ];
        for (c, exp) in merged.gyro_coeff.iter().zip(expected_merged_gyro.iter()) {
            assert!((c - exp).abs() < 1e-7);
        }

        // Verify runtime scaling subtracts gyro_origin but NOT accel_origin
        let sample = RawImuFrame {
            accel_raw: [0, 0, 4096],
            gyro_raw: [25, -15, 40],
        };
        let (accel, gyro) = sample.to_scaled_vectors_with_calibration(&merged, 1.0);
        assert!((accel.x).abs() < 1e-6);
        assert!((accel.z - 1.0).abs() < 1e-5);
        assert!(gyro.length() < 1e-6);

        user_buf[0] = 0x00;
        assert!(ImuCalibration::from_spi_user_bytes(&user_buf).is_none());
        assert!(ImuCalibration::from_spi_factory_and_user(&[0xFF; 24], None).is_none());
        assert!(ImuCalibration::from_spi_factory_and_user(&[0x00; 24], None).is_none());
    }

    #[test]
    fn gravity_gating_ignores_strong_linear_acceleration() {
        let mut filter = MahonyFilter::default();
        filter.update(Vec3::Y, Vec3::ZERO, 0.005);

        // Apply 2.5g and 1.35g sideways linear acceleration with zero gyro; both exceed 0.25g gate.
        for _ in 0..200 {
            filter.update(Vec3::new(2.5, 0.0, 0.0), Vec3::ZERO, 0.005);
            filter.update(Vec3::new(1.35, 0.0, 0.0), Vec3::ZERO, 0.005);
        }

        assert!(
            filter.orientation().dot(Quat::IDENTITY).abs() > 0.9999,
            "expected no rotation from gated linear accel, got {:?}",
            filter.orientation()
        );

        // A tilted 1.14g vector IS within the 0.25g gate and must pull orientation toward +Y.
        let tilted_114g = (Quat::from_rotation_z(30.0_f32.to_radians()).inverse() * Vec3::Y) * 1.14;
        for _ in 0..400 {
            filter.update(tilted_114g, Vec3::ZERO, 0.005);
        }
        let residual = (filter.orientation() * tilted_114g.normalize() - Vec3::Y).length();
        assert!(
            residual < 0.1,
            "expected 1.14g inside 0.25g gate to correct toward +Y, residual={residual}"
        );
    }

    #[test]
    fn zupt_tracks_and_eliminates_stationary_thermal_drift() {
        let t0 = Instant::now();
        let mut proc = ImuProcessor::new();
        proc.start_calibration_at(t0);

        let zero_frame = RawImuFrame {
            accel_raw: [0, 0, 4096],
            gyro_raw: [0, 0, 0],
        };
        proc.process_frame_at(zero_frame, 0.0, t0);
        let t_ready = t0 + Duration::from_millis(1000);
        let cal_done = proc.process_frame_at(zero_frame, 0.005, t_ready);
        assert!(cal_done.calibration_just_finished);

        // First test that fast movement (> 0.025 rad/s, e.g. 500 counts = ~0.61 rad/s) does NOT alter gyro_bias.
        let moving_frame = RawImuFrame {
            accel_raw: [0, 0, 4096],
            gyro_raw: [0, 0, 500],
        };
        let mut now = t_ready;
        for _ in 0..150 {
            now += Duration::from_millis(5);
            proc.process_frame_at(moving_frame, 0.005, now);
        }
        assert!(
            proc.gyro_bias.length() < 1e-6,
            "ZUPT must not adapt bias while moving, got {:?}",
            proc.gyro_bias
        );

        // Now inject small constant thermal drift (12 counts ≈ 0.0147 rad/s < 0.025 rad/s threshold)
        // at stationary 1g; after 0.5s hold + EMA adaptation, gyro_bias must converge toward it.
        let thermal_drift_frame = RawImuFrame {
            accel_raw: [0, 0, 4096],
            gyro_raw: [0, 0, 12],
        };
        let expected_drift_y = 12.0 * GYRO_SCALE_RAD_S;
        for _ in 0..1200 {
            now += Duration::from_millis(5);
            proc.process_frame_at(thermal_drift_frame, 0.005, now);
        }
        assert!(
            (proc.gyro_bias.y - expected_drift_y).abs() < 5e-4,
            "ZUPT should adapt gyro_bias.y toward {expected_drift_y}, got {}",
            proc.gyro_bias.y
        );
    }

    #[test]
    fn calibration_rejects_motion_and_restarts() {
        let t0 = Instant::now();
        let mut proc = ImuProcessor::new();
        proc.start_calibration_at(t0);

        let quiet = RawImuFrame {
            accel_raw: [0, 0, 4096],
            gyro_raw: [0, 0, 30],
        };
        let shake = RawImuFrame {
            accel_raw: [1200, -900, 4096],
            gyro_raw: [0, 0, 800],
        };

        // 500ms quiet, then a sudden shake at 505ms
        let mut now = t0;
        for _ in 0..100 {
            now += Duration::from_millis(5);
            let res = proc.process_frame_at(quiet, 0.005, now);
            assert!(!res.calibration_just_finished);
        }

        now += Duration::from_millis(5);
        let shaken = proc.process_frame_at(shake, 0.005, now);
        assert!(!shaken.calibration_just_finished);
        assert_eq!(shaken.status, CalibrationStatus::Calibrating { progress: 0.0 });

        // First quiet sample after shake starts the fresh 1.0s window; 600ms later must NOT finish yet
        for _ in 0..120 {
            now += Duration::from_millis(5);
            let res = proc.process_frame_at(quiet, 0.005, now);
            assert!(!res.calibration_just_finished);
        }

        // Complete the remaining 405ms quietly
        let mut finished = false;
        for _ in 0..90 {
            now += Duration::from_millis(5);
            let res = proc.process_frame_at(quiet, 0.005, now);
            if res.calibration_just_finished {
                finished = true;
                break;
            }
        }
        assert!(finished, "calibration should complete after 1s of pure stillness");
        let expected_y = 30.0 * GYRO_SCALE_RAD_S;
        assert!(
            (proc.gyro_bias.y - expected_y).abs() < 1e-4,
            "shake must not pollute gyro_bias: expected {expected_y}, got {}",
            proc.gyro_bias.y
        );
    }

    #[test]
    fn zupt_works_even_at_114g_vertical_orientation() {
        let t0 = Instant::now();
        let mut proc = ImuProcessor::new();
        proc.start_calibration_at(t0);

        // Vertical MOJHON Storm reading |a| ≈ 1.14g (4669 / 4096 = 1.1399g)
        let vertical_flat = RawImuFrame {
            accel_raw: [4669, 0, 0],
            gyro_raw: [0, 0, 0],
        };
        proc.process_frame_at(vertical_flat, 0.0, t0);
        let t_ready = t0 + Duration::from_millis(1000);
        let done = proc.process_frame_at(vertical_flat, 0.005, t_ready);
        assert!(done.calibration_just_finished);

        // Hold stationary at 1.14g with 12 counts thermal drift; accel-delta ZUPT must activate
        let vertical_drift = RawImuFrame {
            accel_raw: [4669, 0, 0],
            gyro_raw: [0, 0, 12],
        };
        let mut now = t_ready;
        let mut last = done;
        for _ in 0..1200 {
            now += Duration::from_millis(5);
            last = proc.process_frame_at(vertical_drift, 0.005, now);
        }
        assert!(last.zupt_active, "accel-delta ZUPT must activate at stationary 1.14g");
        let expected_drift_y = 12.0 * GYRO_SCALE_RAD_S;
        assert!(
            (proc.gyro_bias.y - expected_drift_y).abs() < 5e-4,
            "ZUPT at 1.14g should adapt gyro_bias.y toward {expected_drift_y}, got {}",
            proc.gyro_bias.y
        );
    }
}
