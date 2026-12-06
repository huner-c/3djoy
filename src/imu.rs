use std::f32::consts::PI;
use std::time::Instant;

use bevy::math::{Quat, Vec3};

/// Switch Pro accelerometer scale: raw counts per 1g = 4096.
pub const ACCEL_SCALE_G: f32 = 1.0 / 4096.0;

/// Switch Pro gyroscope scale: raw counts -> deg/s (0.06103) -> rad/s.
pub const GYRO_SCALE_RAD_S: f32 = 0.06103_f32.to_radians();

/// Stationary gyro bias sampling duration.
pub const CALIBRATION_DURATION_SECS: f32 = 1.0;

/// Madgwick gradient-descent gain balancing gyro responsiveness and accel drift correction.
pub const DEFAULT_BETA: f32 = 0.12;

/// Single IMU frame decoded from a Switch Pro `0x30` input report.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RawImuFrame {
    pub accel_raw: [i16; 3],
    pub gyro_raw: [i16; 3],
}

impl RawImuFrame {
    /// Converts raw integer samples to physical Switch IMU units:
    /// accelerometer in `g` and gyroscope in `rad/s`, scaled by `gyro_scale`.
    pub fn to_scaled_vectors_with_gyro_scale(self, gyro_scale: f32) -> (Vec3, Vec3) {
        let accel = Vec3::new(
            self.accel_raw[0] as f32,
            self.accel_raw[1] as f32,
            self.accel_raw[2] as f32,
        ) * ACCEL_SCALE_G;

        let gyro = Vec3::new(
            self.gyro_raw[0] as f32,
            self.gyro_raw[1] as f32,
            self.gyro_raw[2] as f32,
        ) * (GYRO_SCALE_RAD_S * gyro_scale);

        (accel, gyro)
    }

    #[cfg(test)]
    pub fn to_scaled_vectors(self) -> (Vec3, Vec3) {
        self.to_scaled_vectors_with_gyro_scale(1.0)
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

        // Gradient descent correction against measured gravity when accelerometer is valid.
        if accel_len_sq > 1e-6 {
            let inv_len = accel_len_sq.sqrt().recip();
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
        Self::with_gyro_scale(1.0)
    }

    pub fn with_gyro_scale(gyro_scale: f32) -> Self {
        let mut proc = Self {
            filter: MadgwickFilter::default(),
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
        let (accel_switch, gyro_switch) = frame.to_scaled_vectors_with_gyro_scale(self.gyro_scale);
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
        let frame = RawImuFrame {
            accel_raw: [0, 0, 4096],
            gyro_raw: [0, 0, 1000],
        };
        let (accel, gyro_half) = frame.to_scaled_vectors_with_gyro_scale(0.5);
        let (_, gyro_full) = frame.to_scaled_vectors();
        assert!((accel.z - 1.0).abs() < 1e-5);
        assert!((gyro_half.z - gyro_full.z * 0.5).abs() < 1e-6);
    }
}
