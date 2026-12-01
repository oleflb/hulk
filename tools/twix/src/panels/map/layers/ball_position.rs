use std::{sync::Arc, time::Duration};

use color_eyre::Result;
use eframe::epaint::Color32;

use coordinate_systems::{Field, Ground, Robot};
use linear_algebra::{Isometry2, Isometry3};
use ros_z::time::Time;
use ros_z_debug::{RetentionPolicy, SampleRecord, TopicObservation};
use types::field_dimensions::FieldDimensions;
use types::localization::{
    LocalizationEstimate, MAX_GROUND_POSE_TIME_DISTANCE, project_ground_to_field,
};
use types::time_wrapper::TimeWrapper;
use types::world_state::{BallSource, BallState};

use crate::{backend::RobotBackend, panels::map::layer::Layer};
use twix_visualization::twix_painter::TwixPainter;

pub struct BallPosition {
    ball_state: TopicObservation<Option<BallState>>,
    localization: TopicObservation<LocalizationEstimate>,
    ground: TopicObservation<TimeWrapper<Option<Isometry3<Ground, Robot>>>>,
    ball_position: TopicObservation<Option<types::ball_position::BallPosition<Ground>>>,
    team_ball: TopicObservation<Option<types::ball_position::BallPosition<Field>>>,
}

impl BallPosition {
    fn ground_to_field_at(&self, time: Time) -> Option<Isometry2<Ground, Field>> {
        let estimate = &self.localization.get_nearest(time)?.value;
        let ground = &self.ground.get_nearest(estimate.time)?.value;
        if estimate.time.abs_diff(time) > MAX_GROUND_POSE_TIME_DISTANCE
            || ground.time.abs_diff(estimate.time) > MAX_GROUND_POSE_TIME_DISTANCE
        {
            return None;
        }
        Some(project_ground_to_field(
            estimate.robot_to_field?.pose,
            ground.inner?.inverse(),
        ))
    }
}

impl Layer<Field> for BallPosition {
    const NAME: &'static str = "Ball Position";

    fn new(backend: Arc<RobotBackend>) -> Self {
        let _runtime_handle = backend.runtime_handle().enter();

        let ball_state = backend
            .observer()
            .observe_typed("ball_state")
            .expect("failed to construct ball_state observer")
            .spawn();
        let localization = backend
            .observer()
            .observe_typed("localization/estimate")
            .expect("failed to construct localization observer")
            .retention(RetentionPolicy::time_window(Duration::from_secs(2)).unwrap())
            .spawn();
        let ground = backend
            .observer()
            .observe_typed("ground_to_robot")
            .expect("failed to construct ground_to_robot observer")
            .retention(RetentionPolicy::time_window(Duration::from_secs(2)).unwrap())
            .spawn();

        let ball_position = backend
            .observer()
            .observe_typed("ball_filter/ball_position")
            .expect("failed to construct ball_position observer")
            .retention(RetentionPolicy::time_window(Duration::from_secs(2)).unwrap())
            .spawn();

        let team_ball = backend
            .observer()
            .observe_typed("team_ball")
            .expect("failed to construct team_ball observer")
            .spawn();

        Self {
            ball_state,
            localization,
            ground,
            ball_position,
            team_ball,
        }
    }

    fn paint(
        &self,
        painter: &TwixPainter<Field>,
        field_dimensions: &FieldDimensions,
    ) -> Result<()> {
        if self.ball_position.latest().is_none()
            && self.team_ball.latest().is_none()
            && let Some(sample) = self.ball_state.latest()
        {
            if let Some(ball) = &sample.value {
                painter.ball(
                    ball.ball_in_field,
                    field_dimensions.ball_radius,
                    if ball.source == BallSource::Team {
                        Color32::RED
                    } else {
                        Color32::WHITE
                    },
                );
            }
            return Ok(());
        }
        for ball_position_sample in self.ball_position.get_all() {
            let SampleRecord {
                value: Some(ball),
                source_time,
                ..
            } = *ball_position_sample
            else {
                continue;
            };

            let Some(ground_to_field) = self.ground_to_field_at(source_time) else {
                continue;
            };

            painter.circle_filled(
                ground_to_field * ball.position,
                field_dimensions.ball_radius,
                Color32::from_white_alpha(10),
            );
        }

        if let Some(SampleRecord {
            value: Some(ball), ..
        }) = self.team_ball.latest().as_deref()
        {
            painter.ball(ball.position, field_dimensions.ball_radius, Color32::RED);
        }

        if let Some(SampleRecord {
            value: Some(ball),
            source_time,
            ..
        }) = self.ball_position.latest().as_deref()
            && let Some(ground_to_field) = self.ground_to_field_at(*source_time)
        {
            painter.ball(
                ground_to_field * ball.position,
                field_dimensions.ball_radius,
                Color32::WHITE,
            );
        }
        Ok(())
    }
}
