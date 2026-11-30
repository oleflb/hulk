use std::time::Duration;

use coordinate_systems::Robot;
use linear_algebra::Vector3;
use ros_z::Message;
use serde::{Deserialize, Serialize};

/// Restart-required timing and interpolation policy. Durations are seconds/nanoseconds.
#[derive(Clone, Debug, Deserialize, Serialize, Message, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct TimingParameters {
    /// Allow this long for exposure/source-time announcements to reach the EKF.
    pub announcement_lag: Duration,
    pub max_imu_gap: Duration,
    pub max_camera_gap: Duration,
    pub startup_kinematics_freshness: Duration,
}

impl Default for TimingParameters {
    fn default() -> Self {
        Self {
            announcement_lag: Duration::from_millis(40),
            max_imu_gap: Duration::from_millis(20),
            max_camera_gap: Duration::from_millis(20),
            startup_kinematics_freshness: Duration::from_millis(100),
        }
    }
}

/// Restart-required motion and observation parameters.
#[derive(Clone, Debug, Deserialize, Serialize, Message, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct ModelParameters {
    /// Sole height observation standard deviation, metres.
    pub foot_sigma: f64,
    /// VO standard deviation, metres/radians.
    pub visual_odometry_sigma: f64,
    /// Gravitational acceleration, m/s².
    pub gravity: f64,
    /// Unmodelled planar odometry drift absorbed by Local → Field, m/sqrt(s).
    pub alignment_translation_random_walk: f64,
    /// Unmodelled heading drift about the robot origin, rad/sqrt(s).
    pub alignment_yaw_random_walk: f64,
}

impl Default for ModelParameters {
    fn default() -> Self {
        Self {
            foot_sigma: 0.01,
            visual_odometry_sigma: 0.1,
            gravity: 9.81,
            alignment_translation_random_walk: 0.1,
            alignment_yaw_random_walk: 0.05,
        }
    }
}

/// Live visual admission/validation gates, also used during alignment and recovery.
#[derive(Clone, Debug, Deserialize, Serialize, Message, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct VisualParameters {
    pub min_associations: usize,
    pub max_associations: usize,
    /// Metres in front of the camera.
    pub min_reprojection_depth: f64,
    pub min_detection_separation_px: f32,
    pub min_landmark_separation_m: f32,
    pub max_rms_px: f64,
    /// Minimum downward component of the rotated pinhole bearing for ground-plane seeding.
    pub min_downward_ray: f64,
}

impl Default for VisualParameters {
    fn default() -> Self {
        Self {
            min_associations: 3,
            max_associations: 32,
            min_reprojection_depth: 0.01,
            min_detection_separation_px: 1.0,
            min_landmark_separation_m: 1e-4,
            max_rms_px: 10.0,
            min_downward_ray: 1e-6,
        }
    }
}

/// Restart-required queue/cache capacities, in messages.
#[derive(Clone, Debug, Deserialize, Serialize, Message, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct InputParameters {
    pub imu_queue: usize,
    pub camera_cache: usize,
    pub field_cache: usize,
}

impl Default for InputParameters {
    fn default() -> Self {
        Self {
            imu_queue: 500,
            camera_cache: 1500,
            field_cache: 1,
        }
    }
}

#[derive(Clone, Debug, Deserialize, Serialize, Message, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct ImuParameters {
    /// Continuous gyro noise density, rad/s sqrt(s).
    pub gyroscope_noise_density: f64,
    /// Position integration/model-error density, m/sqrt(s).
    pub integration_noise_density: f64,
    /// SDK up-direction sigma for reference_duration of covered measurements.
    pub tilt_sigma: f64,
    /// Reference exposure duration for tilt information, independent of interval partitioning.
    pub reference_duration: Duration,
}

impl Default for ImuParameters {
    fn default() -> Self {
        Self {
            gyroscope_noise_density: (2e-5_f64).sqrt(),
            integration_noise_density: 1e-4,
            tilt_sigma: 0.02,
            reference_duration: Duration::from_millis(100),
        }
    }
}

#[derive(Clone, Debug, Deserialize, Serialize, Message, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct ImuBiasParameters {
    pub accelerometer_initial_sigma: f64,
    pub gyroscope_initial_sigma: f64,
    /// Bias random-walk standard deviation per sqrt(second).
    pub accelerometer_random_walk: f64,
    pub gyroscope_random_walk: f64,
}

impl Default for ImuBiasParameters {
    fn default() -> Self {
        Self {
            accelerometer_initial_sigma: 1.0,
            gyroscope_initial_sigma: 0.02,
            accelerometer_random_walk: 0.002,
            gyroscope_random_walk: 0.0002,
        }
    }
}

#[derive(Clone, Debug, Deserialize, Serialize, Message, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct AccelerometerParameters {
    /// SDK specific force is already expressed in Robot axes, in m/s².
    pub bias: Vector3<Robot, f64>,
    /// Per-axis multiplicative calibration, applied after subtracting bias.
    pub scale: nalgebra::Vector3<f64>,
    /// Robot origin to IMU, expressed in Robot, in metres.
    pub position: Vector3<Robot, f64>,
    /// Specific-force white-noise density in m/s² sqrt(s), including model error.
    pub noise_density: f64,
}

impl Default for AccelerometerParameters {
    fn default() -> Self {
        Self {
            bias: Vector3::zeros(),
            scale: nalgebra::Vector3::repeat(1.0),
            position: Vector3::zeros(),
            noise_density: 0.3,
        }
    }
}

#[derive(Clone, Debug, Deserialize, Serialize, Message, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct KinematicOdometryNoise {
    /// Forward/lateral displacement noise floor per delta, in metres.
    pub position_sigma: nalgebra::Vector2<f64>,
    /// Forward/lateral displacement variance growth, in m²/s.
    pub translation_variance_per_second: nalgebra::Vector2<f64>,
}

impl Default for KinematicOdometryNoise {
    fn default() -> Self {
        Self {
            position_sigma: nalgebra::Vector2::repeat(0.005),
            translation_variance_per_second: nalgebra::Vector2::repeat(0.001),
        }
    }
}

/// Runtime parameters for the 3D localization node.
#[derive(Clone, Debug, Deserialize, Serialize, Message, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Localization3dParameters {
    pub timing: TimingParameters,
    pub model: ModelParameters,
    pub diagnostic_interval: Duration,
    pub visual: VisualParameters,
    pub inputs: InputParameters,
    pub kinematic_odometry_noise: Option<KinematicOdometryNoise>,
    pub accelerometer: Option<AccelerometerParameters>,
    pub imu_bias: ImuBiasParameters,
    pub imu: ImuParameters,
    /// Broad initialization distributions, not measured standing height or zero velocity.
    pub initial_height_sigma: f64,
    pub initial_velocity_sigma: f64,
    /// Squared normalized innovation allowed between old and candidate height predictions.
    pub recovery_height_gate: f64,
    /// Maximum discrepancy between estimated and measured up directions, in radians.
    pub max_tilt_error: f64,
    /// Translational white-noise-on-acceleration spectral density.
    pub accelerometer_process_noise_variance: f64,
    /// Pixel-noise variance for accepted visual associations.
    pub visual_feature_noise_variance: f64,
    /// Maximum field-heading innovation against propagated IMU heading, in radians (< pi/2).
    pub max_heading_error: f64,
    /// Maximum correction of the IMU-to-field reference during visual tracking, in rad/s.
    pub max_heading_reference_drift_per_second: f64,
    /// Time without a fresh filter estimate before localization is declared lost.
    pub tracking_timeout: Duration,
    /// Time without a newly acknowledged, valid visual reprojection before tracking is lost.
    pub visual_tracking_timeout: Duration,
}

impl Localization3dParameters {
    /// Diagnostic cadence and runtime acceptance/lifecycle gates can change live.
    pub(crate) fn validate_update(&self, candidate: &Self) -> Result<(), String> {
        candidate.validate()?;
        let mut live = self.clone();
        live.diagnostic_interval = candidate.diagnostic_interval;
        live.visual = candidate.visual.clone();
        live.recovery_height_gate = candidate.recovery_height_gate;
        live.max_tilt_error = candidate.max_tilt_error;
        live.max_heading_error = candidate.max_heading_error;
        live.max_heading_reference_drift_per_second =
            candidate.max_heading_reference_drift_per_second;
        live.tracking_timeout = candidate.tracking_timeout;
        live.visual_tracking_timeout = candidate.visual_tracking_timeout;
        if &live != candidate {
            return Err(
                "localization timing, model, calibration, noise and input changes require restart"
                    .into(),
            );
        }
        Ok(())
    }

    pub(crate) fn validate(&self) -> std::result::Result<(), String> {
        let t = &self.timing;
        for duration in [
            t.announcement_lag,
            t.max_imu_gap,
            t.max_camera_gap,
            t.startup_kinematics_freshness,
            self.diagnostic_interval,
            self.imu.reference_duration,
        ] {
            if duration.is_zero() || duration.as_nanos() > i64::MAX as u128 {
                return Err(
                    "timing durations must be positive and representable in signed nanoseconds"
                        .into(),
                );
            }
        }
        let m = &self.model;
        let v = &self.visual;
        if ![
            m.gravity,
            v.min_reprojection_depth,
            f64::from(v.min_detection_separation_px),
            v.min_downward_ray,
            self.recovery_height_gate,
        ]
        .into_iter()
        .all(positive_finite)
        {
            return Err("gravity and visual gates must be finite and positive".into());
        }
        if v.min_landmark_separation_m <= 0.0 || !v.min_landmark_separation_m.powi(2).is_normal() {
            return Err(
                "landmark separation must be positive with a representable f32 square".into(),
            );
        }
        let imu = &self.imu;
        if ![
            m.foot_sigma,
            m.visual_odometry_sigma,
            m.alignment_translation_random_walk,
            m.alignment_yaw_random_walk,
            v.max_rms_px,
            self.initial_height_sigma,
            self.initial_velocity_sigma,
            imu.gyroscope_noise_density,
            imu.integration_noise_density,
            imu.tilt_sigma,
            self.imu_bias.accelerometer_initial_sigma,
            self.imu_bias.gyroscope_initial_sigma,
            self.imu_bias.accelerometer_random_walk,
            self.imu_bias.gyroscope_random_walk,
        ]
        .into_iter()
        .all(positive_with_normal_square)
        {
            return Err(
                "uncertainties and maximum RMS must be positive with representable squares".into(),
            );
        }
        if v.min_associations < 3 || v.max_associations < v.min_associations {
            return Err("invalid visual association limits".into());
        }
        let i = &self.inputs;
        if [i.imu_queue, i.camera_cache, i.field_cache].contains(&0) {
            return Err("input queue/cache capacities must be positive".into());
        }
        if ![self.max_heading_error, self.max_tilt_error]
            .into_iter()
            .all(|angle| angle > 0.0 && angle < std::f64::consts::FRAC_PI_2)
        {
            return Err("heading and tilt errors must be in (0, pi/2)".into());
        }
        if !self.max_heading_reference_drift_per_second.is_finite()
            || self.max_heading_reference_drift_per_second < 0.0
        {
            return Err("heading drift must be finite and >= 0".into());
        }
        if let Some(noise) = &self.kinematic_odometry_noise
            && (!noise
                .position_sigma
                .iter()
                .copied()
                .all(positive_with_normal_square)
                || !noise
                    .translation_variance_per_second
                    .iter()
                    .copied()
                    .all(positive_finite))
        {
            return Err("kinematic odometry noise must be finite and > 0".into());
        }
        if let Some(accel) = &self.accelerometer
            && (!accel
                .bias
                .inner
                .iter()
                .chain(accel.position.inner.iter())
                .all(|v| v.is_finite())
                || !accel.scale.iter().copied().all(positive_finite)
                || !positive_with_normal_square(accel.noise_density))
        {
            return Err("invalid accelerometer calibration or noise density".into());
        }
        if !positive_finite(self.accelerometer_process_noise_variance) {
            return Err("accelerometer_process_noise_variance must be finite and > 0".to_string());
        }
        if !positive_finite(self.visual_feature_noise_variance) {
            return Err("visual_feature_noise_variance must be finite and > 0".to_string());
        }
        for (name, timeout) in [
            ("tracking_timeout", self.tracking_timeout),
            ("visual_tracking_timeout", self.visual_tracking_timeout),
        ] {
            if timeout.is_zero() || timeout.as_nanos() > i64::MAX as u128 {
                return Err(format!(
                    "{name} must be positive and representable in signed nanoseconds"
                ));
            }
        }
        Ok(())
    }
}

fn positive_finite(value: f64) -> bool {
    value > 0.0 && value.is_finite()
}

fn positive_with_normal_square(value: f64) -> bool {
    value > 0.0 && value.powi(2).is_normal()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn deployed_config_and_restart_required_settings() {
        let configured: Localization3dParameters = json5::from_str(include_str!(
            "../../../../etc/parameters/base/localization3d.json5"
        ))
        .unwrap();
        configured.validate().unwrap();
        assert_eq!(
            configured.timing.announcement_lag,
            Duration::from_millis(40)
        );
        let mut update = configured.clone();
        update.diagnostic_interval = Duration::from_millis(50);
        assert!(configured.validate_update(&update).is_ok());
        update.timing.announcement_lag = Duration::from_millis(50);
        assert!(configured.validate_update(&update).is_err());
        let mut invalid = configured.clone();
        invalid.visual.min_associations = 2;
        assert!(invalid.validate().is_err());
        invalid = configured.clone();
        invalid.inputs.imu_queue = 0;
        assert!(invalid.validate().is_err());
        let mut long_timeout = configured;
        long_timeout.tracking_timeout = Duration::from_secs(48 * 3600);
        assert!(long_timeout.validate().is_ok());
        long_timeout.tracking_timeout = Duration::MAX;
        assert!(long_timeout.validate().is_err());
    }

    #[test]
    fn validation_rejects_invalid_noise_and_timer_ranges() {
        let mut parameters: Localization3dParameters = json5::from_str(include_str!(
            "../../../../etc/parameters/base/localization3d.json5"
        ))
        .unwrap();
        parameters.timing = TimingParameters::default();
        parameters.kinematic_odometry_noise = Some(Default::default());
        parameters.accelerometer = None;
        parameters.visual_feature_noise_variance = 10000.0;
        assert!(parameters.validate().is_ok());
        for value in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            let mut invalid = parameters.clone();
            invalid.imu_bias.accelerometer_initial_sigma = value;
            assert!(invalid.validate().is_err());
            invalid = parameters.clone();
            invalid.imu_bias.gyroscope_random_walk = value;
            assert!(invalid.validate().is_err());
        }
        let mut calibrated = parameters.clone();
        calibrated.accelerometer = Some(AccelerometerParameters::default());
        assert!(calibrated.validate().is_ok());
        calibrated.accelerometer.as_mut().unwrap().scale.x = 0.0;
        assert!(calibrated.validate().is_err());
        calibrated.accelerometer = Some(AccelerometerParameters {
            noise_density: f64::NAN,
            ..Default::default()
        });
        assert!(calibrated.validate().is_err());
        for error in [0.0, f64::NAN, std::f64::consts::FRAC_PI_2] {
            let mut invalid = parameters.clone();
            invalid.max_heading_error = error;
            assert!(invalid.validate().is_err());
        }
        for drift in [-1.0, f64::INFINITY, f64::NAN] {
            let mut invalid = parameters.clone();
            invalid.max_heading_reference_drift_per_second = drift;
            assert!(invalid.validate().is_err());
        }
        let mut tiny_noise = parameters.clone();
        tiny_noise.accelerometer_process_noise_variance = 1.0e-250;
        assert!(tiny_noise.validate().is_ok());
        tiny_noise.imu.integration_noise_density = 1.0e-250;
        assert!(tiny_noise.validate().is_err());
        let mut invalid = parameters.clone();
        invalid.visual_feature_noise_variance = f64::INFINITY;
        assert!(invalid.validate().is_err());
        for timeout in [Duration::ZERO, Duration::MAX] {
            invalid = parameters.clone();
            invalid.diagnostic_interval = timeout;
            assert!(invalid.validate().is_err());
            invalid = parameters.clone();
            invalid.tracking_timeout = timeout;
            assert!(invalid.validate().is_err());
            invalid = parameters.clone();
            invalid.visual_tracking_timeout = timeout;
            assert!(invalid.validate().is_err());
        }
    }
}
