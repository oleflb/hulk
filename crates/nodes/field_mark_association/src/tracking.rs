use coordinate_systems::{Field, Pixel, Robot};
use linear_algebra::{Isometry3, Point2, Point3};
use nalgebra::{
    Matrix2, Matrix2x3, Matrix2x6, Matrix3, Matrix3x6, Matrix6, SMatrix, SVector, Vector3,
};
use ndarray::Array2;
use types::object_detection::RobocupObjectLabel;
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

pub(crate) fn associate(
    input: AssociationInput<'_>,
    parameters: &FieldMarkAssociationParameters,
    prepared: &PreparedAssociation,
    age: f32,
) -> Option<AssociationResult> {
    let map = &prepared.map;
    let config = parameters.global_localizer;
    let detections = prepared
        .detections
        .iter()
        .map(|&(_, class, feature)| (class, feature))
        .collect::<Vec<_>>();
    if detections.is_empty() {
        return None;
    }
    let estimate = input.geometry.estimate;
    let noise = PredictionNoise {
        pose: estimate.covariance + process_covariance(estimate.pose, age, parameters),
        pixel_variance: f64::from(config.detection_pixel_sigma).powi(2),
    };
    let predictions = map
        .landmarks
        .iter()
        .map(|point| project_landmark(point.xy.extend(0.0), input, &noise))
        .collect::<Vec<_>>();
    match_predictions(&detections, map, &predictions, &noise, parameters)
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

fn match_predictions(
    detections: &[(RobocupObjectLabel, DetectedVisualFeature)],
    map: &LandmarkMap,
    predictions: &[Option<Prediction>],
    noise: &PredictionNoise,
    parameters: &FieldMarkAssociationParameters,
) -> Option<AssociationResult> {
    let log_likelihoods = prediction_log_likelihoods(
        detections,
        map,
        predictions,
        parameters.global_localizer.mahalanobis_gate,
    )?;
    let pairs = match detections.len() {
        1 => joint_assignment::<2>(detections, predictions, &log_likelihoods, noise, parameters),
        2 => joint_assignment::<4>(detections, predictions, &log_likelihoods, noise, parameters),
        3 => joint_assignment::<6>(detections, predictions, &log_likelihoods, noise, parameters),
        4 => joint_assignment::<8>(detections, predictions, &log_likelihoods, noise, parameters),
        5 => joint_assignment::<10>(detections, predictions, &log_likelihoods, noise, parameters),
        _ => {
            // ponytail: more than five features retain marginal assignment, not a joint likelihood.
            // Extend joint search only with a measured real-time bound. Row normalization bounds weights.
            let mut benefits = log_likelihoods;
            let m = map.landmarks.len();
            for (row, (_, detection)) in detections.iter().enumerate() {
                let maximum = benefits
                    .row(row)
                    .iter()
                    .take(m)
                    .copied()
                    .fold(f32::NEG_INFINITY, f32::max);
                for column in 0..benefits.ncols() {
                    let likelihood = benefits[(row, column)];
                    benefits[(row, column)] = if column < m && likelihood.is_finite() {
                        detection.confidence * (likelihood - maximum).exp()
                    } else {
                        0.0
                    };
                }
            }
            unique_assignment(
                &mut benefits,
                map.landmarks.len(),
                parameters.tracking.score_ratio,
            )
        }
    }?;
    certify(detections, map, predictions, &pairs, parameters)
}

fn prediction_log_likelihoods(
    detections: &[(RobocupObjectLabel, DetectedVisualFeature)],
    map: &LandmarkMap,
    predictions: &[Option<Prediction>],
    mahalanobis_gate: f32,
) -> Option<Array2<f32>> {
    let n = detections.len();
    let m = map.landmarks.len();
    // The extra n columns become zero-benefit unassignment slots after normalization.
    let mut log_likelihoods = Array2::from_elem((n, m + n), f32::NEG_INFINITY);
    for (landmark, prediction) in predictions.iter().enumerate() {
        let Some(prediction) = prediction else {
            continue;
        };
        let cholesky = prediction.covariance.cholesky()?;
        let log_determinant = 2.0 * cholesky.l().diagonal().iter().map(|x| x.ln()).sum::<f64>();
        let information = cholesky.inverse();
        for (row, (_, detection)) in detections
            .iter()
            .enumerate()
            .filter(|(_, (class, _))| *class == map.landmarks[landmark].class)
        {
            let error = (prediction.pixel - detection.pixel).inner.cast::<f64>();
            let mahalanobis = error.dot(&(information * error));
            // The hard output distance must not hide a statistically plausible rival.
            if (0.0..f64::from(mahalanobis_gate)).contains(&mahalanobis) {
                log_likelihoods[(row, landmark)] = (-0.5 * (mahalanobis + log_determinant)) as f32;
            }
        }
    }
    Some(log_likelihoods)
}

fn joint_assignment<const D: usize>(
    detections: &[(RobocupObjectLabel, DetectedVisualFeature)],
    predictions: &[Option<Prediction>],
    gated: &Array2<f32>,
    noise: &PredictionNoise,
    parameters: &FieldMarkAssociationParameters,
) -> Option<Vec<(usize, usize)>> {
    let n = detections.len();
    debug_assert_eq!(D, 2 * n);
    if detections
        .iter()
        .any(|(_, detection)| detection.confidence == 0.0)
    {
        return None;
    }
    let candidates = (0..n)
        .map(|row| {
            (0..predictions.len())
                .filter(|&column| gated[(row, column)].is_finite())
                .collect::<Vec<_>>()
        })
        .collect::<Vec<_>>();
    if candidates.iter().any(Vec::is_empty) {
        return None;
    }
    let mut best = None;
    let mut best_score = f64::NEG_INFINITY;
    let mut rival_score = f64::NEG_INFINITY;
    let mut best_error = f64::INFINITY;
    let mut remaining_work = parameters.global_localizer.max_work;
    let mut columns = [0; 5];
    let mut next_candidate_index = [0; 5];
    let mut depth = 0;
    // Only columns[..depth] and its covariance prefix are valid; deeper entries
    // are stale until overwritten. Each depth retains its next candidate cursor.
    let mut covariance = SMatrix::<f64, D, D>::zeros();
    let mut error = SVector::<f64, D>::zeros();
    // Iterative depth-first enumeration. Charge every attempted extension, even duplicate IDs;
    // exhaustion after a candidate still rejects. Each complete assignment needs one <=10D solve.
    loop {
        if next_candidate_index[depth] == candidates[depth].len() {
            if depth == 0 {
                break;
            }
            next_candidate_index[depth] = 0;
            depth -= 1;
            continue;
        }
        remaining_work = remaining_work.checked_sub(1)?;
        let column = candidates[depth][next_candidate_index[depth]];
        next_candidate_index[depth] += 1;
        if columns[..depth].contains(&column) {
            continue;
        }
        columns[depth] = column;
        let prediction = predictions[column]?;
        let projected_covariance = prediction.jacobian * noise.pose;
        // Reuse the prefix covariance when extending/backtracking. Only the new row and column
        // change: C_ij = J_i (P + Q) J_j^T, with the pixel floor on diagonal blocks.
        // This is covariance caching, not pruning; every admitted distinct rival is still scored.
        for (row, &other) in columns[..depth].iter().enumerate() {
            let other = predictions[other]?;
            let block = projected_covariance * other.jacobian.transpose();
            covariance
                .fixed_view_mut::<2, 2>(2 * depth, 2 * row)
                .copy_from(&block);
            covariance
                .fixed_view_mut::<2, 2>(2 * row, 2 * depth)
                .copy_from(&block.transpose());
        }
        covariance
            .fixed_view_mut::<2, 2>(2 * depth, 2 * depth)
            .copy_from(&prediction.covariance);
        error.fixed_rows_mut::<2>(2 * depth).copy_from(
            &(prediction.pixel - detections[depth].1.pixel)
                .inner
                .cast::<f64>(),
        );
        if depth + 1 < n {
            depth += 1;
            continue;
        }
        // f64 preserves the pixel floor when large shared uncertainties nearly cancel.
        // A numerical failure cannot silently remove an unscored rival.
        let cholesky = covariance.cholesky()?;
        let mahalanobis = error.dot(&cholesky.solve(&error));
        let log_determinant = 2.0 * cholesky.l().diagonal().iter().map(|x| x.ln()).sum::<f64>();
        let score = -0.5 * (mahalanobis + log_determinant);
        if !score.is_finite() || mahalanobis < 0.0 {
            return None;
        }
        // Confidence and the Gaussian normalizer are constant across complete assignments.
        if score > best_score {
            rival_score = best_score;
            best_score = score;
            best_error = mahalanobis;
            best = Some(columns);
        } else {
            rival_score = rival_score.max(score);
        }
    }
    let best = best?;
    // Keep the marginal gates, but test the full 2nD residual at the same tail probability
    // as the configured 2D gate, without changing scores or hiding rivals.
    let joint_gate = joint_mahalanobis_gate(parameters.global_localizer.mahalanobis_gate, n);
    if best_error >= joint_gate
        || best_score - rival_score <= f64::from(parameters.tracking.score_ratio).ln()
    {
        return None;
    }
    Some(best[..n].iter().copied().enumerate().collect())
}

fn joint_mahalanobis_gate(marginal_gate: f32, features: usize) -> f64 {
    let gate = f64::from(marginal_gate);
    debug_assert!((1..=5).contains(&features));
    if features == 1 {
        return gate;
    }
    // P(chi^2_2 > g) = exp(-g/2). For 2n degrees of freedom, the log survival is
    // -x/2 + ln(sum_{k=0}^{n-1} (x/2)^k/k!). No parameters are fitted by association.
    let log_tail = |x: f64| {
        let half = x / 2.0;
        if half < 1.0 {
            // The survival formula cancels near zero. Instead compute the small CDF as
            // exp(-x/2) * sum_{k=n}^{infinity} (x/2)^k/k!, then use log1p(-CDF).
            let mut term = 1.0;
            for k in 1..=features {
                term *= half / k as f64;
            }
            let mut sum = term;
            for k in features + 1..=features + 32 {
                term *= half / k as f64;
                sum += term;
            }
            (-(sum * (-half).exp())).ln_1p()
        } else {
            let mut term = 1.0;
            let mut sum = term;
            for k in 1..features {
                term *= half / k as f64;
                sum += term;
            }
            sum.ln() - half
        }
    };
    let mut lower = gate;
    // Laurent-Massart: P(chi^2_2n > 2n + 2*sqrt(n*g) + g) <= exp(-g/2).
    // This is only a finite bisection bracket, not a scaled acceptance threshold.
    let mut upper = gate + 2.0 * (features as f64 * gate).sqrt() + 2.0 * features as f64;
    for _ in 0..128 {
        let midpoint = lower + (upper - lower) / 2.0;
        if midpoint == lower || midpoint == upper {
            break;
        }
        if log_tail(midpoint) > -gate / 2.0 {
            lower = midpoint;
        } else {
            upper = midpoint;
        }
    }
    // Choose the conservative side of the final floating-point bracket.
    lower
}

fn certify(
    detections: &[(RobocupObjectLabel, DetectedVisualFeature)],
    map: &LandmarkMap,
    predictions: &[Option<Prediction>],
    pairs: &[(usize, usize)],
    parameters: &FieldMarkAssociationParameters,
) -> Option<AssociationResult> {
    let config = parameters.global_localizer;
    let tracking = parameters.tracking;
    if pairs.len() < config.min_inliers.min(detections.len())
        || pairs.iter().any(|&(row, column)| {
            predictions[column].is_none_or(|prediction| {
                (prediction.pixel - detections[row].1.pixel)
                    .inner
                    .norm_squared()
                    > tracking.max_pixel_distance.powi(2)
            })
        })
    {
        return None;
    }
    Some(AssociationResult {
        associations: pairs
            .iter()
            .map(|&(row, column)| FieldMarkAssociation {
                detection: detections[row].1.pixel,
                field_point: map.landmarks[column].xy.extend(0.0),
            })
            .collect(),
        source: types::visual_localization::VisualAssociationSource::Tracking,
        // GlobalLocalizationDebug has a metric residual, not an image-space residual.
        debug: None,
    })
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
