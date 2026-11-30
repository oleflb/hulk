use std::time::Duration;

use crate::Localization3dParameters;

pub(crate) fn parameters() -> Localization3dParameters {
    Localization3dParameters {
        timing: Default::default(),
        model: Default::default(),
        diagnostic_interval: Duration::from_millis(25),
        visual: Default::default(),
        inputs: Default::default(),
        imu: Default::default(),
        imu_bias: Default::default(),
        kinematic_odometry_noise: Some(Default::default()),
        accelerometer: None,
        initial_height_sigma: 1.0,
        initial_velocity_sigma: 5.0,
        recovery_height_gate: 9.0,
        max_tilt_error: 20.0_f64.to_radians(),
        accelerometer_process_noise_variance: 10.0,
        visual_feature_noise_variance: 100.0,
        max_heading_error: 20.0_f64.to_radians(),
        max_heading_reference_drift_per_second: 0.5_f64.to_radians(),
        tracking_timeout: Duration::from_secs(2),
        visual_tracking_timeout: Duration::from_secs(2),
    }
}
