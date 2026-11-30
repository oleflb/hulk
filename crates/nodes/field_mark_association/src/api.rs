use coordinate_systems::{Camera, Ground, Robot};
use linear_algebra::{Isometry3, Rotation3};
use projection::intrinsic::Intrinsic;
pub use types::localization::HeadingConstraint;
use types::object_detection::RobocupObjectLabel;
use types::{
    field_dimensions::FieldDimensions,
    visual_localization::{FieldMarkAssociation, GlobalLocalizationDebug, VisualAssociationSource},
};

use crate::{
    DetectedVisualFeature, DetectedVisualFeatures, GlobalLocalizerParameters,
    features::filter_detections, map::LandmarkMap,
};

pub struct PreparedAssociation {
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
