use std::collections::HashSet;
use types::object_detection::RobocupObjectLabel;

use crate::ground_alignment::{GravityCamera, GroundPose};
use coordinate_systems::{Field, Pixel};
use linear_algebra::{Orientation2, Point2};
use nalgebra::{Matrix2, Vector2, Vector3};
use ndarray::Array2;
use types::visual_localization::{
    FieldMarkAssociation, GlobalLocalizationDebug, VisualAssociationSource,
};

use super::GlobalAssociationConfig;
use crate::{
    AssociationResult, DetectedVisualFeature, GlobalAssociationInput, api::PreparedAssociation,
    assignment::unique_assignment, map::LandmarkMap,
};

#[derive(Clone, Debug)]
pub(crate) struct Detection {
    pub id: usize,
    pub class: RobocupObjectLabel,
    pub pixel: Point2<Pixel>,
    pub confidence: f32,
    pub xy: Vector2<f32>,
}

/// Exposure-time tilt only: no optimizer translation or assumed standing height.
fn project_detections(
    input: GlobalAssociationInput<'_>,
    prepared: &PreparedAssociation,
) -> Option<Vec<Detection>> {
    if !input.camera_intrinsic.is_valid()
        || !input
            .robot_to_camera
            .inner
            .to_homogeneous()
            .iter()
            .all(|x| x.is_finite())
        || !input
            .robot_to_ground
            .inner
            .coords
            .iter()
            .all(|x| x.is_finite())
    {
        return None;
    }
    Some(
        prepared
            .detections
            .iter()
            .filter_map(|&(id, class, feature)| project_detection(input, id, class, feature))
            .collect(),
    )
}

fn project_detection(
    input: GlobalAssociationInput<'_>,
    id: usize,
    class: RobocupObjectLabel,
    feature: DetectedVisualFeature,
) -> Option<Detection> {
    let config = *input.parameters;
    let rotation = (input.robot_to_ground * input.robot_to_camera.rotation().inverse()).inner;
    let ray = rotation * input.camera_intrinsic.bearing(feature.pixel).inner;
    let pixel_rays = [
        (rotation * Vector3::x()) / input.camera_intrinsic.focals.x,
        (rotation * Vector3::y()) / input.camera_intrinsic.focals.y,
    ];
    let ray_z_sigma = config.detection_pixel_sigma * pixel_rays[0].z.hypot(pixel_rays[1].z)
        + config.imu_tilt_sigma * ray.xy().norm();
    if !ray.iter().all(|x| x.is_finite())
        || -ray.z
            <= (config.mahalanobis_gate.sqrt() * ray_z_sigma)
                .max(config.min_downward_ray_fraction * ray.norm())
    {
        return None;
    }
    let detection = Detection {
        id,
        class,
        pixel: feature.pixel,
        confidence: feature.confidence,
        xy: -ray.xy() / ray.z,
    };
    detection
        .xy
        .iter()
        .all(|x| x.is_finite())
        .then_some(detection)
}
