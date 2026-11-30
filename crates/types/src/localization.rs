use std::time::Duration;

use nalgebra::SMatrix;
use ros_z::Message;
use ros_z::cache::Cache;
use ros_z::time::Time;
use serde::{Deserialize, Serialize};

use coordinate_systems::{Field, Ground, ImuReference, Local, Robot};
use linear_algebra::{Isometry2, Isometry3, Orientation2, Rotation2};

use crate::time_wrapper::TimeWrapper;

#[derive(Clone, Copy, Debug, Deserialize, Serialize, Message, PartialEq)]
pub struct PoseEstimate<From, To> {
    pub pose: Isometry3<From, To, f64>,
    /// Right-local tangent covariance, ordered [rotation xyz, translation xyz].
    pub covariance: SMatrix<f64, 6, 6>,
}

#[derive(Clone, Copy, Debug, Deserialize, Serialize, Message, PartialEq)]
pub struct LocalizationEstimate {
    pub time: Time,
    pub epoch: u64,
    /// Changes when the local trajectory resets or a new field alignment is confirmed.
    pub generation: u64,
    pub state: LocalizationState,
    pub robot_to_local: PoseEstimate<Robot, Local>,
    /// Pose from the last confirmed alignment, including during visual dead reckoning.
    pub robot_to_field: Option<PoseEstimate<Robot, Field>>,
}

impl LocalizationEstimate {
    /// A field pose is available but no longer confirmed by recent field observations.
    pub fn degraded(&self) -> bool {
        self.state == LocalizationState::LostTrack && self.robot_to_field.is_some()
    }
}

#[derive(Clone, Copy, Debug, Deserialize, Serialize, Message, PartialEq, Eq)]
pub enum LocalizationState {
    Startup,
    Tracking,
    LostTrack,
}

/// An exposure-time robot heading constraint, independent of optimized Local.
#[derive(Clone, Copy, Debug, Deserialize, Serialize, Message, PartialEq)]
pub struct HeadingConstraint {
    pub expected: Orientation2<Field, f64>,
    /// Absolute angular error in radians, strictly between zero and pi/2.
    pub max_error: f64,
}

impl HeadingConstraint {
    pub fn is_valid(&self) -> bool {
        (self.expected.inner.norm_sqr() - 1.0).abs() < 1e-6
            && self.max_error > 0.0
            && self.max_error < std::f64::consts::FRAC_PI_2
    }

    pub fn angular_error(&self, heading: Orientation2<Field, f64>) -> f64 {
        self.expected.rotation_to(heading).inner.angle().abs()
    }

    pub fn accepts(&self, heading: Orientation2<Field, f64>) -> bool {
        self.is_valid() && self.angular_error(heading) <= self.max_error
    }
}

/// Read-only snapshot of localization's trusted IMU-to-field reference.
#[derive(Clone, Copy, Debug, Deserialize, Serialize, Message, PartialEq)]
pub struct FieldHeadingReference {
    pub time: Time,
    pub imu_to_field: Rotation2<ImuReference, Field, f64>,
    pub max_error: f64,
}

impl FieldHeadingReference {
    pub fn at(
        &self,
        time: Time,
        imu_yaw: Orientation2<ImuReference, f64>,
    ) -> Option<HeadingConstraint> {
        let constraint = HeadingConstraint {
            expected: self.imu_to_field * imu_yaw,
            max_error: self.max_error,
        };
        (time >= self.time && constraint.is_valid()).then_some(constraint)
    }
}

#[derive(Clone, Copy, Debug, Deserialize, Serialize, Message, PartialEq)]
pub struct LocalizationStatus {
    pub time: Time,
    pub epoch: u64,
    pub generation: u64,
    pub state: LocalizationState,
    pub heading: Option<FieldHeadingReference>,
}

pub fn project_ground_to_field(
    robot_to_field: Isometry3<Robot, Field, f64>,
    robot_to_ground: Isometry3<Robot, Ground>,
) -> Isometry2<Ground, Field> {
    let ground_to_field = robot_to_field.inner.cast::<f32>() * robot_to_ground.inner.inverse();
    let (_, _, yaw) = ground_to_field.rotation.euler_angles();
    let translation = ground_to_field.translation.vector;

    Isometry2::wrap(nalgebra::Isometry2::new(
        nalgebra::vector![translation.x, translation.y],
        yaw,
    ))
}

pub const MAX_GROUND_POSE_TIME_DISTANCE: Duration = Duration::from_millis(100);

/// Ground geometry for the same source time as the pose being projected.
pub fn robot_to_ground_at(
    cache: &Cache<TimeWrapper<Option<Isometry3<Robot, Ground>>>>,
    time: Time,
) -> Option<Isometry3<Robot, Ground>> {
    let (stamp, ground) = cache.get_nearest_with_stamp(time)?;
    (stamp.abs_diff(time) <= MAX_GROUND_POSE_TIME_DISTANCE)
        .then_some(ground.inner)
        .flatten()
}

#[cfg(test)]
mod tests {
    use linear_algebra::IntoTransform;

    use super::*;

    #[test]
    fn localization_output_schemas_are_valid() {
        LocalizationEstimate::schema();
        LocalizationStatus::schema();
    }

    #[test]
    fn project_ground_to_field_flattens_robot_pose() {
        let robot_to_field = nalgebra::Isometry3::from_parts(
            nalgebra::Translation3::new(1.5, -2.0, 0.4),
            nalgebra::UnitQuaternion::from_euler_angles(0.0, 0.0, 0.7),
        );
        let robot_to_field = robot_to_field.cast::<f64>().framed_transform();
        let robot_to_ground = Isometry3::identity();

        let ground_to_field = project_ground_to_field(robot_to_field, robot_to_ground);

        assert!((ground_to_field.translation().x() - 1.5).abs() < 1.0e-6);
        assert!((ground_to_field.translation().y() + 2.0).abs() < 1.0e-6);
        assert!((ground_to_field.orientation().angle() - 0.7).abs() < 1.0e-6);
    }

    #[test]
    fn ground_to_field_cancels_consistent_body_tilt() {
        let robot_to_field = nalgebra::Isometry3::from_parts(
            nalgebra::Translation3::new(1.5, -2.0, 0.4),
            nalgebra::UnitQuaternion::from_euler_angles(0.2, 0.3, 0.7),
        );
        let robot_to_field = robot_to_field.cast::<f64>().framed_transform();
        let robot_to_ground: Isometry3<Robot, Ground> = nalgebra::Isometry3::from_parts(
            nalgebra::Translation3::new(0.0, 0.0, 0.523),
            nalgebra::UnitQuaternion::from_euler_angles(0.2, 0.3, 0.0),
        )
        .framed_transform();

        let ground_to_field = project_ground_to_field(robot_to_field, robot_to_ground);

        assert!((ground_to_field.orientation().angle() - 0.7).abs() < 1.0e-6);
    }
}
