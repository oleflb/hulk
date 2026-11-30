use coordinate_systems::{Local, Robot};
use linear_algebra::Isometry3;
use nalgebra::{Isometry3 as Pose, SMatrix, SVector, Translation3, UnitQuaternion};
use ros_z::time::Time;
use types::localization::PoseEstimate;

use super::lie;
use crate::Localization3dParameters;

pub(super) const ROTATION: usize = 0;
pub(super) const VELOCITY: usize = 3;
pub(super) const POSITION: usize = 6;
pub(super) const GYRO_BIAS: usize = 9;
pub(super) const ACCEL_BIAS: usize = 12;
pub(super) const DIM: usize = 30;
pub(super) type Covariance = SMatrix<f64, DIM, DIM>;

/// Local inertial navigation, two stochastic pose clones and a planar field alignment.
/// Pose coefficients are scaled axes and ordinary translations, not logarithms.
/// Covariance uses left perturbations (`true * estimate.inverse()`), not additive
/// perturbations of these coefficients. IMU biases use additive Robot-frame errors.
#[derive(Clone)]
pub struct State {
    /// Rotation, velocity, position, gyro bias, accel bias, leg pose, camera pose,
    /// field alignment. Each pose clone is [rotation, position]; alignment is [yaw, x, y].
    pub(super) values: SVector<f64, DIM>,
    /// Joint tangent covariance in the same block order; inactive slots are zero.
    pub(super) covariance: Covariance,
    /// Committed source time of the live navigation state.
    pub(super) time: Time,
}

impl State {
    pub fn new(
        time: Time,
        pose: Isometry3<Robot, Local, f64>,
        p: &Localization3dParameters,
    ) -> Self {
        let mut state = Self {
            values: SVector::zeros(),
            covariance: Covariance::zeros(),
            time,
        };
        state.write_pose(ROTATION, POSITION, pose.inner);
        for (offset, sigma) in [
            (ROTATION, 0.1),
            (POSITION, 0.1),
            (VELOCITY, p.initial_velocity_sigma),
            (GYRO_BIAS, p.imu_bias.gyroscope_initial_sigma),
            (ACCEL_BIAS, p.imu_bias.accelerometer_initial_sigma),
        ] {
            state
                .covariance
                .fixed_view_mut::<3, 3>(offset, offset)
                .fill_diagonal(sigma * sigma);
        }
        state.covariance[(POSITION + 2, POSITION + 2)] = p.initial_height_sigma.powi(2);
        // The initial position uncertainty is independent of the physical attitude.
        let mut lift = Covariance::identity();
        lift.fixed_view_mut::<3, 3>(POSITION, ROTATION)
            .copy_from(&pose.inner.translation.vector.cross_matrix());
        state.covariance = lift * state.covariance * lift.transpose();
        state
    }

    fn triplet(&self, offset: usize) -> nalgebra::Vector3<f64> {
        self.values.fixed_rows::<3>(offset).into_owned()
    }

    fn pose(&self, rotation: usize, position: usize) -> Pose<f64> {
        Pose::from_parts(
            Translation3::from(self.triplet(position)),
            UnitQuaternion::from_scaled_axis(self.triplet(rotation)),
        )
    }

    fn write_pose(&mut self, rotation: usize, position: usize, pose: Pose<f64>) {
        self.values
            .fixed_rows_mut::<3>(rotation)
            .copy_from(&pose.rotation.scaled_axis());
        self.values
            .fixed_rows_mut::<3>(position)
            .copy_from(&pose.translation.vector);
    }

    /// Current Robot → Local orientation and position (metres); valid before field acquisition.
    pub fn robot_to_local(&self) -> Isometry3<Robot, Local, f64> {
        Isometry3::wrap(self.pose(ROTATION, POSITION))
    }

    /// Source timestamp shared by the live pose, velocity, biases and covariance.
    pub fn time(&self) -> Time {
        self.time
    }

    fn local_pose_map() -> SMatrix<f64, 6, DIM> {
        let mut map = SMatrix::<f64, 6, DIM>::zeros();
        map.fixed_view_mut::<3, 3>(0, ROTATION).fill_with_identity();
        map.fixed_view_mut::<3, 3>(3, POSITION).fill_with_identity();
        map
    }

    pub fn local_estimate(&self) -> PoseEstimate<Robot, Local> {
        let pose = self.robot_to_local();
        let map = lie::adjoint(&pose.inner.inverse()) * Self::local_pose_map();
        PoseEstimate {
            pose,
            covariance: map * self.covariance * map.transpose(),
        }
    }
}
