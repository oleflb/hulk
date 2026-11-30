use booster::ImuState;
use color_eyre::{Result, eyre::ensure};
use coordinate_systems::{Field, ImuReference, Local, Robot};
use linear_algebra::{Orientation2, Orientation3};
use nalgebra::{Isometry3, UnitQuaternion, Vector3};
use ros_z::time::Time;
use types::{
    localization::{LocalizationEstimate, LocalizationState, LocalizationStatus},
    visual_localization::{VisualAssociationSource, VisualLocalizationFrame},
};

use crate::{Localization3dParameters, alignment, ekf::State, heading::HeadingReference};

pub(super) struct Motion {
    pub imu_time: Time,
    imu: ImuState,
    angular_acceleration: linear_algebra::Vector3<Robot, f64>,
    pub filter: State,
}

impl Motion {
    pub fn new(
        time: Time,
        imu: ImuState,
        pose: Isometry3<f64>,
        p: &Localization3dParameters,
    ) -> Self {
        Self {
            imu_time: time,
            imu,
            angular_acceleration: linear_algebra::Vector3::zeros(),
            filter: State::new(time, linear_algebra::Isometry3::wrap(pose), p),
        }
    }

    pub fn advance(
        &mut self,
        time: Time,
        next: Option<ImuState>,
        p: &Localization3dParameters,
    ) -> Result<()> {
        ensure!(
            time.abs_diff(self.imu_time) <= p.timing.max_imu_gap,
            "held IMU sample exceeded maximum gap"
        );
        self.filter
            .predict(time, &self.imu, self.angular_acceleration)?;
        if let Some(next) = next {
            let dt = time.abs_diff(self.imu_time).as_secs_f64();
            if dt > 0.0 {
                self.angular_acceleration = linear_algebra::Vector3::wrap(
                    (next.angular_velocity.inner.cast::<f64>()
                        - self.imu.angular_velocity.inner.cast::<f64>())
                        / dt,
                );
                let rpy = next.roll_pitch_yaw.inner.cast::<f64>();
                let up =
                    UnitQuaternion::from_euler_angles(rpy.x, rpy.y, rpy.z).inverse() * Vector3::z();
                self.filter.observe_up(up, dt);
            }
            self.imu = next;
            self.imu_time = time;
        }
        Ok(())
    }

    pub fn attitude(&self) -> Orientation3<ImuReference, f64> {
        let rpy = self.imu.roll_pitch_yaw.inner.cast::<f64>();
        Orientation3::wrap(
            UnitQuaternion::from_euler_angles(rpy.x, rpy.y, rpy.z)
                * UnitQuaternion::from_scaled_axis(
                    self.imu.angular_velocity.inner.cast::<f64>()
                        * self.filter.time().abs_diff(self.imu_time).as_secs_f64(),
                ),
        )
    }

    pub fn estimate(&self, status: &LocalizationStatus) -> LocalizationEstimate {
        LocalizationEstimate {
            time: self.filter.time(),
            epoch: status.epoch,
            generation: status.generation,
            state: status.state,
            robot_to_local: self.filter.local_estimate(),
            robot_to_field: self.filter.field_estimate(),
        }
    }
}

pub(super) struct Tracking {
    pub status: LocalizationStatus,
    pub motion: Option<Motion>,
    heading: Option<HeadingReference>,
    // First fit is only a consistency check; it never replaces the published alignment.
    candidate: Option<(Time, linear_algebra::Isometry2<Local, Field, f64>)>,
    last_visual: Option<Time>,
}

impl Tracking {
    pub fn new(time: Time, epoch: u64) -> Self {
        Self {
            status: LocalizationStatus {
                time,
                epoch,
                generation: 0,
                state: LocalizationState::Startup,
                heading: None,
            },
            motion: None,
            heading: None,
            candidate: None,
            last_visual: None,
        }
    }

    pub fn lost(&mut self, time: Time) {
        self.candidate = None;
        if self.status.state == LocalizationState::Tracking {
            self.status.time = time;
            self.status.state = LocalizationState::LostTrack;
            if let Some(reference) = &mut self.heading {
                reference.interrupt_tracking();
            }
        }
    }

    pub fn deadline(&self, p: &Localization3dParameters) -> Option<Time> {
        if self.status.state != LocalizationState::Tracking {
            return None;
        }
        Some(
            self.last_visual?
                .saturating_add(p.visual_tracking_timeout)
                .min(
                    self.motion
                        .as_ref()?
                        .imu_time
                        .saturating_add(p.tracking_timeout),
                ),
        )
    }

    pub fn visual(&mut self, mut frame: VisualLocalizationFrame, p: &Localization3dParameters) {
        let Some(motion) = &mut self.motion else {
            return;
        };
        if frame.epoch != self.status.epoch
            || frame.generation != self.status.generation
            || !alignment::valid_visual_frame(&frame, &p.visual)
        {
            return;
        }
        let attitude = motion.attitude();
        motion.filter.set_visual_parameters(&p.visual);
        let time = motion.filter.time();
        let heading = self
            .status
            .heading
            .and_then(|reference| reference.at(time, Orientation2::new(attitude.euler_angles().2)));
        let acquiring = self.status.state != LocalizationState::Tracking;
        let informative = alignment::informative_landmarks(&frame.associations, &p.visual);
        let reprojects = |frame: &VisualLocalizationFrame, pose: Isometry3<f64>| {
            alignment::valid_visual_rms(
                alignment::reprojection_rms(
                    &frame.associations,
                    &(frame.robot_to_camera.inner.cast::<f64>() * pose.inverse()),
                    frame.camera_intrinsic.focals.cast(),
                    frame.camera_intrinsic.optical_center.inner.cast(),
                    &p.visual,
                ),
                &p.visual,
            )
        };
        let trial = if acquiring {
            if frame.source != VisualAssociationSource::Global
                || (self.status.state == LocalizationState::LostTrack
                    && (time <= self.status.time || heading.is_none()))
            {
                return;
            }
            if !informative {
                return;
            }
            let (roll, pitch, _) = attitude.euler_angles();
            let Some((pose, alignment)) = alignment::seed_recovery_alignment(
                &mut frame,
                linear_algebra::Rotation3::from_euler_angles(roll as f32, pitch as f32, 0.0),
                heading,
                &p.visual,
            ) else {
                return;
            };
            let field_pose = (alignment.to_3d().inner * pose.inner).cast::<f64>();
            if self.status.state == LocalizationState::Startup {
                let local = motion.filter.local_estimate();
                let up = local.pose.inner.rotation.inverse() * Vector3::z();
                let variance = up.dot(&(local.covariance.fixed_view::<3, 3>(3, 3) * up));
                let difference = field_pose.translation.z - local.pose.inner.translation.z;
                if difference.powi(2)
                    > p.recovery_height_gate * (variance + p.model.foot_sigma.powi(2))
                {
                    return;
                }
            }
            let consistent = self.candidate.is_some_and(|(first, alignment)| {
                let prior = (alignment.to_3d() * motion.filter.robot_to_local()).inner;
                time > first
                    && time.abs_diff(first) < p.visual_tracking_timeout
                    && prior.rotation.angle_to(&field_pose.rotation) <= p.max_heading_error
                    && reprojects(&frame, prior)
            });
            let Some(trial) = motion
                .filter
                .with_alignment(linear_algebra::Isometry3::wrap(field_pose), &frame)
            else {
                return;
            };
            if !consistent {
                self.candidate = trial.local_to_field().map(|alignment| (time, alignment));
                return;
            }
            trial
        } else {
            let Some(trial) = motion.filter.corrected_by_validated_marks(&frame) else {
                return;
            };
            trial
        };
        let Some(estimate) = trial.field_estimate() else {
            return;
        };
        let pose = estimate.pose.inner;
        let yaw = Orientation2::new(pose.rotation.euler_angles().2);
        if heading.map_or(!acquiring, |constraint| !constraint.accepts(yaw))
            || (pose.rotation.inverse() * Vector3::z())
                .angle(&(attitude.inner.inverse() * Vector3::z()))
                > p.max_tilt_error
            || !reprojects(&frame, pose)
        {
            return;
        }
        motion.filter = trial;
        if acquiring {
            // Invalidate field-pose hints from the previous alignment, not Local motion.
            self.status.generation = self.status.generation.wrapping_add(1);
            self.status.state = LocalizationState::Tracking;
            self.heading
                .get_or_insert_with(|| HeadingReference::new(time, yaw, attitude));
            self.candidate = None;
        } else if frame.source == VisualAssociationSource::Tracking
            && informative
            && let Some(reference) = &mut self.heading
        {
            reference.observe_tracking(
                time,
                yaw,
                attitude,
                p.max_heading_reference_drift_per_second,
            );
        }
        self.last_visual = Some(time);
        self.status.time = time;
        self.status.heading = self
            .heading
            .map(|reference| reference.snapshot(p.max_heading_error));
    }
}
