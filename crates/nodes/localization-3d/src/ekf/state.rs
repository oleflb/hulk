use coordinate_systems::{Field, Local, Robot};
use linear_algebra::{Isometry2, Isometry3, Vector3};
use nalgebra::{Isometry3 as Pose, SMatrix, SVector, Translation3, UnitQuaternion, Vector6};
use ros_z::time::Time;
use types::{camera_geometry::CameraGeometry, localization::PoseEstimate};

use super::lie;
use crate::Localization3dParameters;

pub(super) const ROTATION: usize = 0;
pub(super) const VELOCITY: usize = 3;
pub(super) const POSITION: usize = 6;
pub(super) const GYRO_BIAS: usize = 9;
pub(super) const ACCEL_BIAS: usize = 12;
pub(super) const LEG: usize = 15;
pub(super) const CAMERA: usize = 21;
pub(super) const ALIGNMENT: usize = 27;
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
    /// Starting time for the next leg delta, absent until the first endpoint.
    pub(super) leg_time: Option<Time>,
    /// Exposure time and geometry of the last camera clone; absent across a camera gap.
    pub(super) camera_endpoint: Option<(Time, CameraGeometry)>,
    /// Latest visual odometer epoch, retained even when no camera pose was available.
    pub(super) camera_epoch: u64,
    /// A provisional alignment can exist before a second exposure confirms tracking.
    pub(super) aligned: bool,
    /// Fixed calibration and process/measurement noise for this filter instance.
    pub(super) parameters: Localization3dParameters,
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
            leg_time: None,
            camera_endpoint: None,
            camera_epoch: 0,
            aligned: false,
            parameters: p.clone(),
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

    pub(super) fn triplet(&self, offset: usize) -> nalgebra::Vector3<f64> {
        self.values.fixed_rows::<3>(offset).into_owned()
    }

    pub(super) fn pose(&self, rotation: usize, position: usize) -> Pose<f64> {
        Pose::from_parts(
            Translation3::from(self.triplet(position)),
            UnitQuaternion::from_scaled_axis(self.triplet(rotation)),
        )
    }

    pub(super) fn write_pose(&mut self, rotation: usize, position: usize, pose: Pose<f64>) {
        self.values
            .fixed_rows_mut::<3>(rotation)
            .copy_from(&pose.rotation.scaled_axis());
        self.values
            .fixed_rows_mut::<3>(position)
            .copy_from(&pose.translation.vector);
    }

    /// Current Robot → Local orientation and position (metres); valid before field acquisition.
    pub(crate) fn robot_to_local(&self) -> Isometry3<Robot, Local, f64> {
        Isometry3::wrap(self.pose(ROTATION, POSITION))
    }

    /// Source timestamp shared by the live pose, velocity, biases and covariance.
    pub(crate) fn time(&self) -> Time {
        self.time
    }

    /// Robot-origin velocity in Local axes, m/s.
    pub(crate) fn velocity(&self) -> Vector3<Local, f64> {
        Vector3::wrap(self.triplet(VELOCITY))
    }

    /// Additive gyro offset in Robot axes, rad/s, subtracted before integration.
    pub(crate) fn gyroscope_bias(&self) -> Vector3<Robot, f64> {
        Vector3::wrap(self.triplet(GYRO_BIAS))
    }

    /// Residual specific-force offset in Robot axes, m/s², after fixed calibration.
    pub(crate) fn accelerometer_bias(&self) -> Vector3<Robot, f64> {
        Vector3::wrap(self.triplet(ACCEL_BIAS))
    }

    /// Robot → Local pose (metres) at the last kinematic odometry endpoint.
    pub(crate) fn kinematic_clone(&self) -> Option<Isometry3<Robot, Local, f64>> {
        self.leg_time
            .map(|_| Isometry3::wrap(self.pose(LEG, LEG + 3)))
    }

    /// Robot → Local pose (metres) at the last valid camera odometry endpoint.
    pub(crate) fn visual_clone(&self) -> Option<Isometry3<Robot, Local, f64>> {
        self.camera_endpoint
            .as_ref()
            .map(|_| Isometry3::wrap(self.pose(CAMERA, CAMERA + 3)))
    }

    /// Local → Field planar yaw (radians) and translation (metres), if initialized.
    pub(crate) fn local_to_field(&self) -> Option<Isometry2<Local, Field, f64>> {
        self.aligned.then(|| {
            Isometry2::wrap(nalgebra::Isometry2::new(
                self.values.fixed_rows::<2>(ALIGNMENT + 1).into_owned(),
                self.values[ALIGNMENT],
            ))
        })
    }

    pub(super) fn local_pose_map() -> SMatrix<f64, 6, DIM> {
        let mut map = SMatrix::<f64, 6, DIM>::zeros();
        map.fixed_view_mut::<3, 3>(0, ROTATION).fill_with_identity();
        map.fixed_view_mut::<3, 3>(3, POSITION).fill_with_identity();
        map
    }

    pub(super) fn field_pose_map(&self) -> Option<(Pose<f64>, SMatrix<f64, 6, DIM>)> {
        let a = self.local_to_field()?.to_3d().inner;
        let pose = a * self.robot_to_local().inner;
        let mut map = lie::adjoint(&a) * Self::local_pose_map();
        for (i, row) in [2, 3, 4].into_iter().enumerate() {
            map[(row, ALIGNMENT + i)] = 1.0;
        }
        Some((pose, lie::adjoint(&pose.inverse()) * map))
    }

    /// Left alignment increment giving the same robot field heading and xy change as a state error.
    pub(super) fn planar_correction_map(
        pose: &Pose<f64>,
        map: &SMatrix<f64, 6, DIM>,
    ) -> Option<SMatrix<f64, 3, DIM>> {
        let rotation = pose.rotation.to_rotation_matrix().into_inner();
        let forward = rotation.column(0);
        let horizontal_squared = forward.xy().norm_squared();
        if horizontal_squared < 1e-12 {
            return None; // Heading is undefined for a vertical forward axis.
        }
        // Differentiate atan2(forward.y, forward.x) under a right-local rotation.
        let heading = nalgebra::RowVector3::new(
            -forward.x * forward.z / horizontal_squared,
            -forward.y * forward.z / horizontal_squared,
            1.0,
        ) * rotation;
        let mut projection = SMatrix::<f64, 3, 6>::zeros();
        projection.fixed_view_mut::<1, 3>(0, 0).copy_from(&heading);
        // Cancel the displacement from rotating the robot about the field origin.
        projection.fixed_view_mut::<2, 3>(1, 0).copy_from(
            &(nalgebra::Vector2::new(pose.translation.y, -pose.translation.x) * heading),
        );
        projection
            .fixed_view_mut::<2, 3>(1, 3)
            .copy_from(&rotation.fixed_rows::<2>(0));
        Some(projection * map)
    }

    /// Robot → Field with a right-local covariance including alignment correlations.
    pub fn field_estimate(&self) -> Option<PoseEstimate<Robot, Field>> {
        let (pose, map) = self.field_pose_map()?;
        Some(PoseEstimate {
            pose: Isometry3::wrap(pose),
            covariance: map * self.covariance * map.transpose(),
        })
    }

    pub(crate) fn local_estimate(&self) -> PoseEstimate<Robot, Local> {
        let pose = self.robot_to_local();
        let map = lie::adjoint(&pose.inner.inverse()) * Self::local_pose_map();
        PoseEstimate {
            pose,
            covariance: map * self.covariance * map.transpose(),
        }
    }

    /// Reset covariance into the tangent at the updated nominal value.
    fn reset<const N: usize>(&mut self, offset: usize, jacobian: SMatrix<f64, N, N>) {
        let rows = jacobian * self.covariance.fixed_rows::<N>(offset);
        self.covariance.fixed_rows_mut::<N>(offset).copy_from(&rows);
        let cols = self.covariance.fixed_columns::<N>(offset) * jacobian.transpose();
        self.covariance
            .fixed_columns_mut::<N>(offset)
            .copy_from(&cols);
    }

    pub(super) fn inject(&mut self, delta: &SVector<f64, DIM>) {
        let theta = delta.fixed_rows::<3>(ROTATION).into_owned();
        if delta.fixed_rows::<9>(0).norm_squared() != 0.0 {
            let twist = |i| {
                Vector6::from_iterator(theta.iter().chain(delta.fixed_rows::<3>(i).iter()).copied())
            };
            let p = twist(POSITION);
            let v = twist(VELOCITY);
            let inc = lie::exp(&p);
            let velocity = inc.rotation * self.velocity().inner + lie::exp(&v).translation.vector;
            self.write_pose(ROTATION, POSITION, inc * self.robot_to_local().inner);
            self.values
                .fixed_rows_mut::<3>(VELOCITY)
                .copy_from(&velocity);
            let jp = lie::right_jacobian(&-p);
            let jv = lie::right_jacobian(&-v);
            let mut reset = SMatrix::<f64, 9, 9>::zeros();
            reset.fixed_view_mut::<6, 6>(0, 0).copy_from(&jv);
            reset
                .fixed_view_mut::<3, 3>(6, 0)
                .copy_from(&jp.fixed_view::<3, 3>(3, 0));
            reset
                .fixed_view_mut::<3, 3>(6, 6)
                .copy_from(&jp.fixed_view::<3, 3>(3, 3));
            self.reset(0, reset);
        }
        for i in GYRO_BIAS..LEG {
            self.values[i] += delta[i];
        }
        for offset in [LEG, CAMERA] {
            let step = delta.fixed_rows::<6>(offset).into_owned();
            if step.norm_squared() != 0.0 {
                self.write_pose(
                    offset,
                    offset + 3,
                    lie::exp(&step) * self.pose(offset, offset + 3),
                );
                self.reset(offset, lie::right_jacobian(&-step));
            }
        }
        self.inject_alignment(delta.fixed_rows::<3>(ALIGNMENT).into_owned());
    }

    pub(super) fn inject_alignment(&mut self, delta: nalgebra::Vector3<f64>) {
        if let Some(a) = self.local_to_field() {
            let step = Vector6::new(0., 0., delta.x, delta.y, delta.z, 0.);
            if step.norm_squared() != 0.0 {
                let pose = lie::exp(&step) * a.to_3d().inner;
                self.values[ALIGNMENT] = pose.rotation.euler_angles().2;
                self.values
                    .fixed_rows_mut::<2>(ALIGNMENT + 1)
                    .copy_from(&pose.translation.vector.xy());
                let jac = lie::right_jacobian(&-step);
                let axes = [2, 3, 4];
                self.reset(
                    ALIGNMENT,
                    nalgebra::Matrix3::from_fn(|r, c| jac[(axes[r], axes[c])]),
                );
            }
        }
    }

    pub(super) fn clone_pose(&mut self, offset: usize) {
        self.values
            .as_mut_slice()
            .copy_within(ROTATION..ROTATION + 3, offset);
        self.values
            .as_mut_slice()
            .copy_within(POSITION..POSITION + 3, offset + 3);
        // Copy rows first: the subsequent column copies also set clone/clone.
        for (source, target) in [(ROTATION, offset), (POSITION, offset + 3)] {
            let rows = self.covariance.fixed_rows::<3>(source).into_owned();
            self.covariance.fixed_rows_mut::<3>(target).copy_from(&rows);
        }
        for (source, target) in [(ROTATION, offset), (POSITION, offset + 3)] {
            let columns = self.covariance.fixed_columns::<3>(source).into_owned();
            self.covariance
                .fixed_columns_mut::<3>(target)
                .copy_from(&columns);
        }
    }
}
