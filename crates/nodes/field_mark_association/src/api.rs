use coordinate_systems::{Camera, Ground, Robot};
use linear_algebra::{Isometry3, Rotation3};
use projection::intrinsic::Intrinsic;
use ros_z::time::Time;
pub use types::localization::HeadingConstraint;
use types::object_detection::RobocupObjectLabel;
use types::{
    field_dimensions::FieldDimensions,
    visual_localization::{
        AssociationGeometry, FieldMarkAssociation, GlobalLocalizationDebug, VisualAssociationSource,
    },
};

use crate::{
    DetectedVisualFeature, DetectedVisualFeatures, GlobalLocalizerParameters,
    features::filter_detections, global_association::solver, map::LandmarkMap,
};

pub(crate) struct PreparedAssociation {
    pub map: LandmarkMap,
    pub detections: Vec<(usize, RobocupObjectLabel, DetectedVisualFeature)>,
}

impl PreparedAssociation {
    pub fn new(
        features: &DetectedVisualFeatures,
        field: &FieldDimensions,
        config: GlobalLocalizerParameters,
    ) -> Option<Self> {
        if features.supported_feature_count() > config.max_input_detections {
            return None;
        }
        let map = LandmarkMap::new(field);
        if map
            .landmarks
            .iter()
            .any(|landmark| !landmark.xy.coords().inner.iter().all(|x| x.is_finite()))
        {
            return None;
        }
        let detections = filter_detections(features, &map, config)?;
        Some(Self { map, detections })
    }
}

#[derive(Clone, Copy)]
#[allow(dead_code)]
pub(crate) struct TrackingAssociationInput<'a> {
    pub robot_to_camera: Isometry3<Robot, Camera>,
    pub geometry: &'a AssociationGeometry,
    pub camera_intrinsic: Intrinsic,
    pub time: Time,
}

#[derive(Clone, Copy)]
pub struct GlobalAssociationInput<'a> {
    pub visual_features: &'a DetectedVisualFeatures,
    /// Exposure-time leveling rotation, with robot heading removed.
    pub robot_to_ground: Rotation3<Robot, Ground>,
    pub robot_to_camera: Isometry3<Robot, Camera>,
    pub camera_intrinsic: Intrinsic,
    pub field_dimensions: &'a FieldDimensions,
    pub parameters: &'a GlobalLocalizerParameters,
    pub heading: Option<HeadingConstraint>,
}

/// Fixed correspondences only; pose estimation belongs to localization.
pub struct AssociationResult {
    pub associations: Vec<FieldMarkAssociation>,
    pub source: VisualAssociationSource,
    pub debug: Option<GlobalLocalizationDebug>,
}

/// Guided two-point hypotheses and pixel-space refinement. Crossing substitutions
/// require a trusted heading; uncorroborated startup uses exact classes.
/// Reject near-tied sampled poses, ambiguous fixed-pose assignments and exhausted work.
/// Without heading, return a representative modulo field half-turn symmetry;
/// bounded sampling is not an exhaustive uniqueness proof.
pub fn associate_global_visual_features(
    input: GlobalAssociationInput<'_>,
) -> Option<AssociationResult> {
    input.parameters.validate().ok()?;
    let prepared = PreparedAssociation::new(
        input.visual_features,
        input.field_dimensions,
        *input.parameters,
    )?;
    solver::associate(input, &prepared)
}
