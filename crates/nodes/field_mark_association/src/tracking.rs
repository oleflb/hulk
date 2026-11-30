use coordinate_systems::{Field, Pixel, Robot};
use linear_algebra::{Isometry3, Point2, Point3};
use nalgebra::{
    Matrix2, Matrix2x3, Matrix2x6, Matrix3, Matrix3x6, Matrix6, SMatrix, SVector, Vector3,
};
use ndarray::Array2;
use types::visual_localization::FieldMarkAssociation;

use crate::{
    AssociationResult, DetectedVisualFeature, FieldMarkAssociationParameters,
    api::{PreparedAssociation, TrackingAssociationInput as AssociationInput},
    assignment::unique_assignment,
    map::LandmarkMap,
};

const COVARIANCE_SYMMETRY_TOLERANCE: f32 = 1.0e-5;
const COVARIANCE_PSD_TOLERANCE: f32 = 1.0e-6;

#[derive(Clone, Copy)]
struct Prediction {
    pixel: Point2<Pixel>,
    covariance: Matrix2<f64>,
    jacobian: Matrix2x6<f64>,
}

struct PredictionNoise {
    pose: Matrix6<f64>,
    pixel_variance: f64,
}

pub(crate) fn validated_age(
    input: AssociationInput<'_>,
    tracking: crate::TrackingAssociationParameters,
) -> Option<f32> {
    let last_successful_solve = input.geometry.last_successful_solve;
    if !valid_geometry(input) || !valid_covariance(input.geometry.estimate.covariance, tracking) {
        return None;
    }
    if input.time < last_successful_solve {
        return None;
    }
    let age = input.time.duration_since(last_successful_solve);
    if age > tracking.max_age {
        return None;
    }
    Some(age.as_secs_f32())
}

fn valid_geometry(input: AssociationInput<'_>) -> bool {
    [
        input.geometry.estimate.pose.inner.to_homogeneous(),
        input.robot_to_camera.inner.to_homogeneous().cast::<f64>(),
    ]
    .iter()
    .all(|matrix| matrix.iter().all(|x| x.is_finite()))
        && input.camera_intrinsic.is_valid()
}

fn valid_covariance(
    covariance: Matrix6<f64>,
    parameters: crate::TrackingAssociationParameters,
) -> bool {
    if !covariance.iter().all(|x| x.is_finite())
        || (covariance - covariance.transpose()).amax() > f64::from(COVARIANCE_SYMMETRY_TOLERANCE)
    {
        return false;
    }
    covariance
        .try_symmetric_eigen(f64::EPSILON, parameters.covariance_eigen_max_iterations)
        .is_some_and(|eigen| {
            eigen
                .eigenvalues
                .iter()
                .all(|value| value.is_finite() && *value >= -f64::from(COVARIANCE_PSD_TOLERANCE))
        })
}

fn process_covariance(
    robot_to_field: Isometry3<Robot, Field, f64>,
    age: f32,
    parameters: &FieldMarkAssociationParameters,
) -> Matrix6<f64> {
    let config = parameters.global_localizer;
    let tracking = parameters.tracking;
    // Horizontal isotropy makes these floors invariant to the Local-to-Field yaw.
    let field_to_robot = robot_to_field.inner.rotation.inverse().to_rotation_matrix();
    let rotation_noise = Matrix3::from_diagonal(&Vector3::new(
        f64::from(config.imu_tilt_sigma).powi(2),
        f64::from(config.imu_tilt_sigma).powi(2),
        (f64::from(age) * f64::from(tracking.yaw_sigma_per_second)).powi(2),
    ));
    let position_variance =
        (f64::from(age) * f64::from(tracking.position_sigma_per_second)).powi(2);
    let translation_noise = Matrix3::from_diagonal(&Vector3::new(
        position_variance,
        position_variance,
        position_variance + f64::from(config.height_sigma).powi(2),
    ));
    let mut current_covariance = Matrix6::zeros();
    current_covariance.fixed_view_mut::<3, 3>(0, 0).copy_from(
        &(field_to_robot.matrix() * rotation_noise * field_to_robot.matrix().transpose()),
    );
    current_covariance.fixed_view_mut::<3, 3>(3, 3).copy_from(
        &(field_to_robot.matrix() * translation_noise * field_to_robot.matrix().transpose()),
    );
    current_covariance
}

fn project_landmark(
    point: Point3<Field>,
    input: AssociationInput<'_>,
    noise: &PredictionNoise,
) -> Option<Prediction> {
    let point_robot = Isometry3::<Robot, Field>::wrap(input.geometry.estimate.pose.inner.cast())
        .inverse()
        * point;
    let camera = input.robot_to_camera * point_robot;
    if camera.z() <= 0.0 || !camera.coords().inner.iter().all(|x| x.is_finite()) {
        return None;
    }
    let intrinsic = input.camera_intrinsic;
    let pixel = intrinsic.project(camera.coords());
    let projection = Matrix2x3::new(
        intrinsic.focals.x / camera.z(),
        0.0,
        -intrinsic.focals.x * camera.x() / camera.z().powi(2),
        0.0,
        intrinsic.focals.y / camera.z(),
        -intrinsic.focals.y * camera.y() / camera.z().powi(2),
    );
    let inverse_point = |p: Vector3<f32>| {
        Matrix3x6::from_columns(&[
            p.cross(&Vector3::x()),
            p.cross(&Vector3::y()),
            p.cross(&Vector3::z()),
            -Vector3::x(),
            -Vector3::y(),
            -Vector3::z(),
        ])
    };
    // Right-local pose perturbation: J_camera = R_rc [skew(point_robot), -I].
    let jacobian = projection
        * input
            .robot_to_camera
            .inner
            .rotation
            .to_rotation_matrix()
            .matrix()
        * inverse_point(point_robot.coords().inner);
    let jacobian = jacobian.cast::<f64>();
    let covariance =
        jacobian * noise.pose * jacobian.transpose() + Matrix2::identity() * noise.pixel_variance;
    (pixel.coords().inner.iter().all(|x| x.is_finite()) && covariance.iter().all(|x| x.is_finite()))
        .then_some(Prediction {
            pixel,
            covariance,
            jacobian,
        })
}
