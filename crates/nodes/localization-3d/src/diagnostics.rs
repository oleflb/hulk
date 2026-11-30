use ros_z::{Message, time::Time};
use serde::{Deserialize, Serialize};
use std::time::Duration;

#[derive(Debug, Clone, Serialize, Deserialize, Message)]
pub struct ImuBiasEstimate {
    pub gyroscope: linear_algebra::Vector3<coordinate_systems::Robot, f64>,
    pub accelerometer: linear_algebra::Vector3<coordinate_systems::Robot, f64>,
    /// Rows of the 6×6 covariance, ordered gyroscope then accelerometer.
    pub covariance: [[f64; 6]; 6],
}

#[derive(Debug, Clone, Serialize, Deserialize, Message)]
pub struct EkfDiagnostics {
    pub time: Time,
    pub epoch: u64,
    pub duration: Duration,
    pub state_count: usize,
    pub measurement_count: usize,
    pub imu_bias: ImuBiasEstimate,
}
