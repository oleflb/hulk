#![allow(dead_code, unused_imports)]
use coordinate_systems::{Camera, Field, Robot};
use linear_algebra::{Isometry3, Point2, point};
use nalgebra::{SMatrix, UnitQuaternion, vector};
use projection::intrinsic::Intrinsic;
use ros_z::time::Time;
use types::object_detection::RobocupObjectLabel;
use types::{
    field_dimensions::{FieldDimensions, Half, Side},
    localization::{LocalizationState, LocalizationStatus, PoseEstimate},
    visual_localization::AssociationGeometry,
};

use super::{GlobalAssociationConfig, solver};
use crate::{
    AssociationInput, AssociationResult, DetectedVisualFeature, DetectedVisualFeatures,
    FieldMarkAssociationParameters, GlobalAssociationInput, associate_global_visual_features,
    associate_visual_features, map::LandmarkMap,
};

fn geometry() -> AssociationGeometry {
    AssociationGeometry {
        epoch: 0,
        generation: 0,
        estimate: tracking_estimate(0.0),
        last_successful_solve: Time::from_nanos(1_000_000_000),
    }
}

fn intrinsic() -> Intrinsic {
    Intrinsic::new(vector![500.0, 500.0], point![320.0, 240.0])
}

fn robot_to_camera() -> Isometry3<Robot, Camera> {
    Isometry3::wrap(
        nalgebra::Isometry3::from_parts(
            nalgebra::Translation3::new(0.0, 0.0, 0.1),
            UnitQuaternion::from_euler_angles(std::f32::consts::PI, 0.0, 0.0),
        )
        .inverse(),
    )
}

fn input<'a>(
    features: &'a DetectedVisualFeatures,
    geometry: &'a AssociationGeometry,
) -> AssociationInput<'a> {
    static STATUS: std::sync::LazyLock<LocalizationStatus> =
        std::sync::LazyLock::new(|| LocalizationStatus {
            time: Time::zero(),
            epoch: 0,
            generation: 0,
            state: LocalizationState::Tracking,
            heading: None,
        });
    AssociationInput {
        status: &STATUS,
        attitude: None,
        visual_features: features,
        robot_to_camera: robot_to_camera(),
        tracking: Some(geometry),
        camera_intrinsic: intrinsic(),
        field_dimensions: &FieldDimensions::SPL_2025,
        time: Time::from_nanos(1_000_000_000),
    }
}

fn global_input<'a>(
    input: AssociationInput<'a>,
    parameters: &'a GlobalAssociationConfig,
) -> GlobalAssociationInput<'a> {
    let (roll, pitch, _) = input
        .tracking
        .map_or((f64::NAN, f64::NAN, f64::NAN), |geometry| {
            geometry.estimate.pose.inner.rotation.euler_angles()
        });
    GlobalAssociationInput {
        visual_features: input.visual_features,
        robot_to_ground: linear_algebra::Rotation3::from_euler_angles(
            roll as f32,
            pitch as f32,
            0.0,
        ),
        robot_to_camera: input.robot_to_camera,
        camera_intrinsic: input.camera_intrinsic,
        field_dimensions: input.field_dimensions,
        parameters,
        heading: None,
    }
}

fn calibrated_parameters() -> FieldMarkAssociationParameters {
    let mut parameters = FieldMarkAssociationParameters::default();
    parameters.global_localizer.imu_tilt_sigma = 0.001;
    parameters.global_localizer.height_sigma = 0.001;
    parameters
}

fn project(
    landmarks: impl IntoIterator<Item = (RobocupObjectLabel, Point2<Field>)>,
    geometry: &AssociationGeometry,
) -> DetectedVisualFeatures {
    let field_to_camera = robot_to_camera()
        * Isometry3::<Robot, Field>::wrap(geometry.estimate.pose.inner.cast()).inverse();
    let mut features = DetectedVisualFeatures::default();
    for (class, landmark) in landmarks {
        let pixel = intrinsic().project((field_to_camera * landmark.extend(0.0)).coords());
        let feature = DetectedVisualFeature {
            pixel,
            confidence: 0.95,
        };
        match class {
            RobocupObjectLabel::GoalPost => &mut features.goalposts,
            RobocupObjectLabel::LSpot => &mut features.l_spots,
            RobocupObjectLabel::TSpot => &mut features.t_spots,
            RobocupObjectLabel::XSpot => &mut features.x_spots,
            RobocupObjectLabel::PenaltySpot => &mut features.penalty_spots,
            RobocupObjectLabel::Ball | RobocupObjectLabel::Robot => continue,
        }
        .push(feature);
    }
    features
}

fn stationary_three() -> [(RobocupObjectLabel, Point2<Field>); 3] {
    let field = FieldDimensions::SPL_2025;
    [
        (
            RobocupObjectLabel::GoalPost,
            field.goal_post(Half::Opponent, Side::Left),
        ),
        (
            RobocupObjectLabel::GoalPost,
            field.goal_post(Half::Opponent, Side::Right),
        ),
        (
            RobocupObjectLabel::PenaltySpot,
            field.penalty_spot(Half::Opponent),
        ),
    ]
}

#[test]
fn only_tracking_can_use_the_motion_posterior_without_imu() {
    use types::localization::{LocalizationState, LocalizationStatus};
    let geometry = geometry();
    let features = project(stationary_three(), &geometry);
    let parameters = calibrated_parameters();
    let mut status = LocalizationStatus {
        time: Time::from_nanos(900_000_000),
        epoch: 0,
        generation: 0,
        state: LocalizationState::LostTrack,
        heading: None,
    };
    let associate = |status: &LocalizationStatus| {
        crate::associate_visual_features(
            crate::AssociationInput {
                status,
                attitude: None,
                tracking: Some(&geometry),
                visual_features: &features,
                robot_to_camera: robot_to_camera(),
                camera_intrinsic: intrinsic(),
                field_dimensions: &FieldDimensions::SPL_2025,
                time: Time::from_nanos(1_000_000_000),
            },
            &parameters,
        )
    };
    assert!(associate(&status).is_none());
    status.state = LocalizationState::Tracking;
    let result = associate(&status).unwrap();
    assert_eq!(
        result.source,
        types::visual_localization::VisualAssociationSource::Tracking
    );
    assert_eq!(result.associations.len(), 3);
    for count in 1..=2 {
        let sparse = project(stationary_three().into_iter().take(count), &geometry);
        let result = associate_visual_features(input(&sparse, &geometry), &parameters).unwrap();
        assert_eq!(result.associations.len(), count);
    }
    status.generation += 1;
    assert!(associate(&status).is_none());
    status.generation = 0;
    status.state = LocalizationState::LostTrack;
    status.time = Time::from_nanos(1_000_000_000);
    assert!(associate(&status).is_none());
    status.state = LocalizationState::Startup;
    assert!(associate(&status).is_none());
}

fn key(result: &AssociationResult) -> Vec<([f32; 2], [f32; 2])> {
    result
        .associations
        .iter()
        .map(|a| {
            (
                [a.detection.x(), a.detection.y()],
                [a.field_point.x(), a.field_point.y()],
            )
        })
        .collect()
}

fn tracking_estimate(covariance: f64) -> PoseEstimate<Robot, Field> {
    PoseEstimate {
        pose: Isometry3::wrap(nalgebra::Isometry3::translation(2.0, 0.0, 0.45)),
        covariance: SMatrix::identity() * covariance,
    }
}

#[derive(serde::Deserialize)]
pub(super) struct RecordedStartup {
    time_ns: u64,
    imu_before: (u64, [f32; 3]),
    imu_after: (u64, [f32; 3]),
    robot_to_camera: Isometry3<Robot, Camera>,
    camera_intrinsic: Intrinsic,
    field_dimensions: FieldDimensions,
    goalposts: Vec<[f32; 3]>,
    l_spots: Vec<[f32; 3]>,
    t_spots: Vec<[f32; 3]>,
    #[serde(default)]
    penalty_spots: Vec<[f32; 3]>,
}

impl RecordedStartup {
    pub(super) fn epoch4() -> Self {
        serde_json::from_str(include_str!("robot45_epoch4_startup.json")).unwrap()
    }

    pub(super) fn load() -> Self {
        serde_json::from_str(include_str!("robot45_startup.json")).unwrap()
    }

    pub(super) fn features(&self) -> DetectedVisualFeatures {
        let features = |values: &[[f32; 3]]| {
            values
                .iter()
                .map(|&[x, y, confidence]| DetectedVisualFeature {
                    pixel: point![x, y],
                    confidence,
                })
                .collect()
        };
        DetectedVisualFeatures {
            goalposts: features(&self.goalposts),
            l_spots: features(&self.l_spots),
            t_spots: features(&self.t_spots),
            penalty_spots: features(&self.penalty_spots),
            ..Default::default()
        }
    }

    pub(super) fn input<'a>(
        &'a self,
        features: &'a DetectedVisualFeatures,
        parameters: &'a GlobalAssociationConfig,
    ) -> GlobalAssociationInput<'a> {
        let rotation = |(_, [r, p, y]): (u64, [f32; 3])| UnitQuaternion::from_euler_angles(r, p, y);
        let fraction = (self.time_ns - self.imu_before.0) as f32
            / (self.imu_after.0 - self.imu_before.0) as f32;
        let (roll, pitch, _) = rotation(self.imu_before)
            .slerp(&rotation(self.imu_after), fraction)
            .euler_angles();
        GlobalAssociationInput {
            visual_features: features,
            robot_to_ground: linear_algebra::Rotation3::from_euler_angles(roll, pitch, 0.0),
            robot_to_camera: self.robot_to_camera,
            camera_intrinsic: self.camera_intrinsic,
            field_dimensions: &self.field_dimensions,
            parameters,
            heading: None,
        }
    }
}

#[test]
fn recorded_epoch4_later_crossing_consensus_remains_available() {
    let frame: RecordedStartup =
        serde_json::from_str(include_str!("robot45_epoch4_good.json")).unwrap();
    let features = frame.features();
    let result = associate_global_visual_features(
        frame.input(&features, &GlobalAssociationConfig::default()),
    )
    .unwrap();
    assert_eq!(
        key(&result),
        vec![
            ([496.75, 140.84375], [-6.045, -3.95]),
            ([305.5, 90.53125], [-9.035, -2.45]),
            ([48.140625, 130.53125], [-10.955, -6.965]),
            ([200.4375, 96.3125], [-10.955, -3.95]),
            ([245.75, 85.90625], [-10.955, -2.45]),
        ]
    );
}

fn sparse_retained_covariance() -> nalgebra::Matrix6<f64> {
    // Retained diagonal from the real sparse simulator immediately before loss at 7.9 s.
    SMatrix::from_diagonal(&nalgebra::Vector6::new(
        0.00066995865,
        0.000579513,
        0.002903463,
        1.0588479,
        0.9564871,
        0.9908409,
    ))
}
