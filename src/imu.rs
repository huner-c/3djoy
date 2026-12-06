use std::f32::consts::PI;
use std::time::Instant;

use bevy::math::{Quat, Vec3};

/// Default Switch Pro accelerometer scale: raw counts per 1g = 4096.
pub const ACCEL_SCALE_G: f32 = 1.0 / 4096.0;

/// Default Switch Pro gyroscope scale: 936 deg/s / 13371 LSB (~0.07000 deg/s/LSB -> rad/s).
pub const GYRO_SCALE_RAD_S: f32 = (936.0_f32 / 13371.0_f32).to_radians();

/// Stationary gyro bias sampling duration.
pub const CALIBRATION_DURATION_SECS: f32 = 1.0;

/// Madgwick gradient-descent gain balancing quiet stationary pitch/roll lock with smooth gyro integration.
pub const DEFAULT_BETA: f32 = 0.08;

/// Maximum deviation from 1.0g where accelerometer gravity correction is trusted.
pub const GRAVITY_GATE_TOLERANCE_G: f32 = 0.15;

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
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuCalibration {
    pub accel_origin: [i16; 3],
    pub accel_coeff: [f32; 3],
    pub gyro_coeff: [f32; 3],
    pub source: CalibrationSource,
}

impl Default for ImuCalibration {
    fn default() -> Self {
        Self {
            accel_origin: [0; 3],
            accel_coeff: [ACCEL_SCALE_G; 3],
            gyro_coeff: [GYRO_SCALE_RAD_S; 3],
            source: CalibrationSource::Default,
        }
    }
}

impl ImuCalibration {
    /// Parses 24 bytes of Switch Pro IMU SPI calibration (`accel_origin[3]`, `accel_sens[3]`,
    /// `gyro_origin[3]`, `gyro_sens[3]` as little-endian `i16`).
    pub fn from_spi_bytes(data: &[u8], source: CalibrationSource) -> Option<Self> {
        if data.len() < 24 {
            return None;
        }
        let block = &data[..24];
        if block.iter().all(|&b| b == 0x00) || block.iter().all(|&b| b == 0xFF) {
            return None;
        }

        let read_i16 = |idx: usize| -> i16 {
            let off = idx * 2;
            i16::from_le_bytes([block[off], block[off + 1]])
        };

        let accel_origin = [read_i16(0), read_i16(1), read_i16(2)];
        let accel_sens = [read_i16(3), read_i16(4), read_i16(5)];
        let gyro_origin = [read_i16(6), read_i16(7), read_i16(8)];
        let gyro_sens = [read_i16(9), read_i16(10), read_i16(11)];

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
            accel_origin,
            accel_coeff,
            gyro_coeff,
            source,
        })
    }

    /// Parses 26 bytes of Switch Pro user IMU calibration (`0x8026`), requiring magic `0xB2, 0xA1`.
    pub fn from_spi_user_bytes(data: &[u8]) -> Option<Self> {
        if data.len() < 26 || data[0] != 0xB2 || data[1] != 0xA1 {
            return None;
        }
        Self::from_spi_bytes(&data[2..26], CalibrationSource::SpiUser)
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
            (self.accel_raw[0] as i32 - cal.accel_origin[0] as i32) as f32 * cal.accel_coeff[0],
            (self.accel_raw[1] as i32 - cal.accel_origin[1] as i32) as f32 * cal.accel_coeff[1],
            (self.accel_raw[2] as i32 - cal.accel_origin[2] as i32) as f32 * cal.accel_coeff[2],
        );

        let gyro = Vec3::new(
            self.gyro_raw[0] as f32 * cal.gyro_coeff[0] * gyro_scale,
            self.gyro_raw[1] as f32 * cal.gyro_coeff[1] * gyro_scale,
            self.gyro_raw[2] as f32 * cal.gyro_coeff[2] * gyro_scale,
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

/// Applies the user's recenter offset and optional 180-degree view flip.
#[inline]
pub fn apply_recenter_and_flip(current: Quat, offset: Quat, flipped: bool) -> Quat {
    let recentered = (offset.inverse() * current).normalize();
    if flipped {
        (Quat::from_rotation_y(PI) * recentered).normalize()
    } else {
        recentered
    }
}

/// 6-axis Madgwick AHRS filter operating directly in Bevy's right-handed Y-up frame
/// (gravity reference direction `+Y`).
#[derive(Debug, Clone)]
pub struct MadgwickFilter {
    q: Quat,
    beta: f32,
    initialized_gravity: bool,
}

impl Default for MadgwickFilter {
    fn default() -> Self {
        Self::new(DEFAULT_BETA)
    }
}

impl MadgwickFilter {
    pub fn new(beta: f32) -> Self {
        Self {
            q: Quat::IDENTITY,
            beta,
            initialized_gravity: false,
        }
    }

    pub fn reset(&mut self) {
        self.q = Quat::IDENTITY;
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

        let (mut x, mut y, mut z, mut w) = (self.q.x, self.q.y, self.q.z, self.q.w);
        let (gx, gy, gz) = (gyro_rad_s.x, gyro_rad_s.y, gyro_rad_s.z);

        // Rate of change of orientation from gyroscope: 0.5 * q ⊗ (0, gx, gy, gz)
        let mut dq_w = 0.5 * (-x * gx - y * gy - z * gz);
        let mut dq_x = 0.5 * (w * gx + y * gz - z * gy);
        let mut dq_y = 0.5 * (w * gy - x * gz + z * gx);
        let mut dq_z = 0.5 * (w * gz + x * gy - y * gx);

        // Gradient descent correction against measured gravity ONLY when accelerometer
        // magnitude is close to 1g; during rapid shakes or linear motion, trust 100% pure gyro.
        let accel_len = accel_len_sq.sqrt();
        if accel_len_sq > 1e-6 && (accel_len - 1.0).abs() < GRAVITY_GATE_TOLERANCE_G {
            let inv_len = accel_len.recip();
            let ax = accel_g.x * inv_len;
            let ay = accel_g.y * inv_len;
            let az = accel_g.z * inv_len;

            // Objective f(q) = q* ⊗ (0, 0, 1, 0) ⊗ q - a
            let fx = 2.0 * (x * y + w * z) - ax;
            let fy = 1.0 - 2.0 * (x * x + z * z) - ay;
            let fz = 2.0 * (y * z - w * x) - az;

            // Gradient s = J^T * f
            let sw = 2.0 * z * fx - 2.0 * x * fz;
            let sx = 2.0 * y * fx - 4.0 * x * fy - 2.0 * w * fz;
            let sy = 2.0 * x * fx + 2.0 * z * fz;
            let sz = 2.0 * w * fx - 4.0 * z * fy + 2.0 * y * fz;

            let s_norm_sq = sw * sw + sx * sx + sy * sy + sz * sz;
            if s_norm_sq > 1e-12 {
                let s_inv = s_norm_sq.sqrt().recip();
                dq_w -= self.beta * sw * s_inv;
                dq_x -= self.beta * sx * s_inv;
                dq_y -= self.beta * sy * s_inv;
                dq_z -= self.beta * sz * s_inv;
            }
        }

        w += dq_w * dt;
        x += dq_x * dt;
        y += dq_y * dt;
        z += dq_z * dt;

        let q_next = Quat::from_xyzw(x, y, z, w);
        if q_next.length_squared() > 1e-12 {
            self.q = q_next.normalize();
        }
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
    pub status: CalibrationStatus,
    pub calibration_just_finished: bool,
}

/// Stateful IMU processor handling Switch->Bevy axis mapping, stationary gyro bias
/// calibration (~1 s), and 6-axis Madgwick fusion.
pub struct ImuProcessor {
    filter: MadgwickFilter,
    calibration: ImuCalibration,
    gyro_scale: f32,
    gyro_bias: Vec3,
    bias_sum: Vec3,
    bias_samples: u32,
    calibration_start: Option<Instant>,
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
            filter: MadgwickFilter::default(),
            calibration,
            gyro_scale,
            gyro_bias: Vec3::ZERO,
            bias_sum: Vec3::ZERO,
            bias_samples: 0,
            calibration_start: None,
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

        if let Some(start) = self.calibration_start {
            self.bias_sum += gyro_bevy;
            self.bias_samples = self.bias_samples.saturating_add(1);

            let elapsed = now.saturating_duration_since(start).as_secs_f32();
            let progress = (elapsed / CALIBRATION_DURATION_SECS).clamp(0.0, 1.0);

            if elapsed >= CALIBRATION_DURATION_SECS && self.bias_samples > 0 {
                self.gyro_bias = self.bias_sum / self.bias_samples as f32;
                self.calibration_start = None;
                self.filter.reset();
                let orientation = self.filter.update(accel_bevy, Vec3::ZERO, dt);
                return ImuStepResult {
                    orientation,
                    accel_bevy,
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
                status: CalibrationStatus::Calibrating { progress },
                calibration_just_finished: false,
            };
        }

        let orientation = self
            .filter
            .update(accel_bevy, gyro_bevy - self.gyro_bias, dt);
        ImuStepResult {
            orientation,
            accel_bevy,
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
    fn madgwick_converges_to_tilted_gravity() {
        // Gravity at 45 deg pitch (tilted around +X so accel points in (0, cos45, -sin45))
        let mut filter = MadgwickFilter::new(0.15);
        let pitch_45 = Quat::from_rotation_x(45.0_f32.to_radians());
        let accel_sensor = pitch_45.inverse() * Vec3::Y;

        // First call snaps; subsequent calls remain stable.
        for _ in 0..10 {
            filter.update(accel_sensor, Vec3::ZERO, 0.005);
        }

        let rotated_up = filter.orientation() * accel_sensor;
        assert!((rotated_up - Vec3::Y).length() < 1e-3);

        // Also test slewing from flat to 45 deg roll without snapping
        let mut slew_filter = MadgwickFilter::new(0.4);
        slew_filter.update(Vec3::Y, Vec3::ZERO, 0.005);
        let roll_45 = Quat::from_rotation_z(45.0_f32.to_radians());
        let rolled_accel = roll_45.inverse() * Vec3::Y;
        for _ in 0..600 {
            slew_filter.update(rolled_accel, Vec3::ZERO, 0.005);
        }
        let aligned = slew_filter.orientation() * rolled_accel;
        assert!(
            (aligned - Vec3::Y).length() < 0.02,
            "expected convergence to +Y, got {aligned:?}"
        );
    }

    #[test]
    fn madgwick_integrates_90_deg_yaw_around_y() {
        let mut filter = MadgwickFilter::new(0.06);
        filter.update(Vec3::Y, Vec3::ZERO, 0.005);

        let yaw_rate = PI / 2.0; // 90 deg/s
        let dt = 0.005;
        for _ in 0..200 {
            filter.update(Vec3::Y, Vec3::new(0.0, yaw_rate, 0.0), dt);
        }

        let expected = Quat::from_rotation_y(PI / 2.0);
        let dot = filter.orientation().dot(expected).abs();
        assert!(dot > 0.999, "expected 90 deg yaw, dot={dot}");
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
    fn recenter_and_flip_behave_as_expected() {
        let current = Quat::from_euler(bevy::math::EulerRot::YXZ, 0.4, -0.25, 0.15);
        let centered = apply_recenter_and_flip(current, current, false);
        assert!(centered.dot(Quat::IDENTITY).abs() > 0.9999);

        let flipped = apply_recenter_and_flip(current, current, true);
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
        let mut raw = [0u8; 24];
        let vals: [i16; 12] = [
            10, -20, 30, // accel_origin
            16394, 16364, 16414, // accel_sens (delta = 16384 -> 4/16384 = 1/4096)
            5, -5, 12, // gyro_origin
            13376, 13366, 13383, // gyro_sens (delta = 13371)
        ];
        for (idx, val) in vals.iter().enumerate() {
            let bytes = val.to_le_bytes();
            raw[idx * 2] = bytes[0];
            raw[idx * 2 + 1] = bytes[1];
        }

        let factory = ImuCalibration::from_spi_bytes(&raw, CalibrationSource::SpiFactory)
            .expect("valid SPI factory calibration");
        assert_eq!(factory.source, CalibrationSource::SpiFactory);
        assert_eq!(factory.accel_origin, [10, -20, 30]);
        for c in factory.accel_coeff {
            assert!((c - ACCEL_SCALE_G).abs() < 1e-7);
        }
        for c in factory.gyro_coeff {
            assert!((c - GYRO_SCALE_RAD_S).abs() < 1e-7);
        }

        let mut user_buf = [0u8; 26];
        user_buf[0] = 0xB2;
        user_buf[1] = 0xA1;
        user_buf[2..26].copy_from_slice(&raw);
        let user = ImuCalibration::from_spi_user_bytes(&user_buf).expect("valid user SPI cal");
        assert_eq!(user.source, CalibrationSource::SpiUser);

        user_buf[0] = 0x00;
        assert!(ImuCalibration::from_spi_user_bytes(&user_buf).is_none());
        assert!(ImuCalibration::from_spi_bytes(&[0xFF; 24], CalibrationSource::SpiFactory).is_none());
        assert!(ImuCalibration::from_spi_bytes(&[0x00; 24], CalibrationSource::SpiFactory).is_none());
    }

    #[test]
    fn gravity_gating_ignores_strong_linear_acceleration() {
        let mut filter = MadgwickFilter::new(0.25);
        filter.update(Vec3::Y, Vec3::ZERO, 0.005);

        // Apply 2.5g sideways linear acceleration with zero gyro; gravity gating must suppress drift.
        for _ in 0..200 {
            filter.update(Vec3::new(2.5, 0.0, 0.0), Vec3::ZERO, 0.005);
        }

        assert!(
            filter.orientation().dot(Quat::IDENTITY).abs() > 0.9999,
            "expected no rotation from 2.5g linear accel, got {:?}",
            filter.orientation()
        );
    }
}
