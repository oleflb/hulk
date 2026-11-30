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
