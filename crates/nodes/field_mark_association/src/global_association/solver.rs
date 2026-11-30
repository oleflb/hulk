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

#[derive(Clone)]
struct Candidate {
    pose: GroundPose,
    pairs: Vec<(usize, usize)>,
    score: f64,
    rms: f64,
}

struct Prediction {
    pixel: Vector2<f64>,
    information: Matrix2<f64>,
}

#[derive(Clone, Copy)]
struct Edge {
    detection: usize,
    landmark: usize,
    benefit: f64,
    squared_error: f64,
}

struct Search<'a> {
    input: GlobalAssociationInput<'a>,
    map: &'a LandmarkMap,
    detections: &'a [Detection],
    observation_count: usize,
    camera: GravityCamera,
    body_offset_z: f64,
    remaining_work: usize,
    predictions: Vec<Option<Prediction>>,
    edges: Vec<Edge>,
    used_detections: Vec<bool>,
    used_landmarks: Vec<bool>,
}

impl<'a> Search<'a> {
    fn new(
        input: GlobalAssociationInput<'a>,
        map: &'a LandmarkMap,
        detections: &'a [Detection],
        observation_count: usize,
    ) -> Option<Self> {
        let camera_to_level = (input.robot_to_ground.inner
            * input.robot_to_camera.inner.rotation.inverse())
        .cast::<f64>();
        let body_offset_z = (input.robot_to_ground.inner.cast::<f64>()
            * input
                .robot_to_camera
                .inner
                .inverse()
                .translation
                .vector
                .cast::<f64>())
        .z;
        Some(Self {
            input,
            map,
            detections,
            observation_count,
            camera: GravityCamera::new(
                camera_to_level.to_rotation_matrix().into_inner(),
                input.camera_intrinsic.focals.cast(),
                input.camera_intrinsic.optical_center.inner.coords.cast(),
                f64::from(input.parameters.min_reprojection_depth),
            )?,
            body_offset_z,
            remaining_work: input.parameters.max_work,
            predictions: (0..map.landmarks.len()).map(|_| None).collect(),
            edges: Vec::with_capacity(detections.len() * map.landmarks.len()),
            used_detections: vec![false; detections.len()],
            used_landmarks: vec![false; map.landmarks.len()],
        })
    }

    fn spend(&mut self, work: usize) -> Option<()> {
        self.remaining_work = self.remaining_work.checked_sub(work)?;
        Some(())
    }

    fn valid_pose(&self, pose: GroundPose) -> bool {
        let config = self.input.parameters;
        pose.height > self.body_offset_z
            && (f64::from(config.min_camera_height)..=f64::from(config.max_camera_height))
                .contains(&pose.height)
            && self.input.heading.is_none_or(|heading| {
                heading.angular_error(Orientation2::<Field, f64>::new(pose.yaw))
                    <= heading.max_error
            })
    }

    fn predict(&mut self, pose: GroundPose) -> Option<()> {
        self.spend(self.map.landmarks.len())?;
        let config = self.input.parameters;
        for (slot, landmark) in self.predictions.iter_mut().zip(&self.map.landmarks) {
            *slot = self
                .camera
                .project(pose, landmark.xy.inner.coords.cast())
                .and_then(|projection| {
                    let covariance = Matrix2::identity()
                        * f64::from(config.detection_pixel_sigma).powi(2)
                        + projection.tilt_jacobian
                            * projection.tilt_jacobian.transpose()
                            * f64::from(config.imu_tilt_sigma).powi(2);
                    Some(Prediction {
                        pixel: projection.pixel,
                        information: covariance.try_inverse()?,
                    })
                });
        }
        Some(())
    }

    fn edge(&self, detection: usize, landmark: usize) -> Option<Edge> {
        let observation = &self.detections[detection];
        let prediction = self.predictions[landmark].as_ref()?;
        let config = self.input.parameters;
        let penalty = class_penalty(
            observation.class,
            self.map.landmarks[landmark].class,
            config,
            self.input.heading.is_some(),
        )?;
        let error = prediction.pixel - observation.pixel.inner.coords.cast::<f64>();
        let distance = error.dot(&(prediction.information * error)) + penalty;
        let gate = f64::from(config.mahalanobis_gate);
        if !(0.0..gate).contains(&distance) {
            return None;
        }
        Some(Edge {
            detection,
            landmark,
            // Reuse the seed sampler's class-rarity heuristic; unmatched detections still score zero.
            benefit: (gate - distance)
                * f64::from(observation.confidence * self.map.rarity_weight(observation.class)),
            squared_error: error.norm_squared(),
        })
    }

    fn score(&mut self, pose: GroundPose) -> Option<Candidate> {
        self.predict(pose)?;
        // Each assignment row scans the fixed field map; iteration counts are bounded separately.
        self.spend(self.detections.len())?;
        self.edges.clear();
        for detection in 0..self.detections.len() {
            for landmark in 0..self.map.landmarks.len() {
                if let Some(edge) = self.edge(detection, landmark) {
                    self.edges.push(edge);
                }
            }
        }
        self.edges.sort_unstable_by(|a, b| {
            b.benefit
                .total_cmp(&a.benefit)
                .then_with(|| (a.detection, a.landmark).cmp(&(b.detection, b.landmark)))
        });
        self.used_detections.fill(false);
        self.used_landmarks.fill(false);
        let mut pairs = Vec::new();
        // ponytail: greedy assignment screens hypotheses; exact assignment certifies the final pose.
        for edge in &self.edges {
            if self.used_detections[edge.detection] || self.used_landmarks[edge.landmark] {
                continue;
            }
            self.used_detections[edge.detection] = true;
            self.used_landmarks[edge.landmark] = true;
            pairs.push((edge.detection, edge.landmark));
        }
        pairs.sort_unstable();
        self.candidate(pose, pairs)
    }

    fn candidate(&self, pose: GroundPose, pairs: Vec<(usize, usize)>) -> Option<Candidate> {
        let mut score = 0.0;
        let mut squared = 0.0;
        for &(d, m) in &pairs {
            let edge = self.edge(d, m)?;
            score += edge.benefit;
            squared += edge.squared_error;
        }
        let rms = if pairs.is_empty() {
            f64::INFINITY
        } else {
            (squared / pairs.len() as f64).sqrt()
        };
        let mut candidate = Candidate {
            pose,
            pairs,
            score,
            rms,
        };
        self.canonicalize(&mut candidate);
        Some(candidate)
    }

    fn canonicalize(&self, candidate: &mut Candidate) {
        if self.input.heading.is_some() {
            return;
        }
        let flip = candidate
            .pairs
            .iter()
            .filter_map(|&(d, m)| {
                let point = self.map.landmarks[m].xy;
                (point.x() != 0.0 || point.y() != 0.0).then_some((self.detections[d].id, point))
            })
            .min_by_key(|&(id, _)| id)
            .is_some_and(|(_, p)| {
                if p.x() != 0.0 {
                    p.x() > 0.0
                } else {
                    p.y() > 0.0
                }
            });
        if flip {
            candidate.pose.position = -candidate.pose.position;
            candidate.pose.yaw += std::f64::consts::PI;
            for (_, m) in &mut candidate.pairs {
                *m = self.map.symmetric_id(*m);
            }
        }
    }
}

fn class_penalty(
    observed: RobocupObjectLabel,
    landmark: RobocupObjectLabel,
    config: &GlobalAssociationConfig,
    allow_substitution: bool,
) -> Option<f64> {
    use RobocupObjectLabel::{LSpot, TSpot, XSpot};
    if observed == landmark {
        Some(0.0)
    } else if allow_substitution
        && matches!(observed, LSpot | TSpot | XSpot)
        && matches!(landmark, LSpot | TSpot | XSpot)
    {
        Some(f64::from(config.class_mismatch_penalty))
    } else {
        None
    }
}
