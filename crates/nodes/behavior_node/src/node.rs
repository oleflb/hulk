use std::time::Duration;

use coordinate_systems::{Field, Ground};
use hsl_network_messages::PlayerNumber;
use linear_algebra::{Point2, Pose2, Vector2};
use ros_z::{Message, time::Time};
use serde::{Deserialize, Serialize};
use types::{
    ball_position::BallPosition,
    controller_input::ControllerInput,
    field_dimensions::{FieldDimensions, Side},
    motion_command::{BodyMotion, HeadMotion, MotionCommand},
    motion_type::MotionType,
    parameters::BehaviorParameters,
    path_obstacles::PathObstacle,
    walking_velocity_limits::WalkingVelocityLimits,
    world_state::{BallSource, WorldState},
};
use voronoi::VoronoiGrid;

#[derive(Debug, Clone, Serialize, Deserialize, Message)]
pub struct LastBall {
    pub position: Point2<Field>,
    pub velocity: Vector2<Field>,
    pub age: Time,
    pub field_side: Side,
    pub source: BallSource,
}

#[derive(Debug, Clone, Serialize, Deserialize, Message)]
pub struct Blackboard {
    pub field_dimensions: FieldDimensions,
    pub player_number: PlayerNumber,
    pub head_yaw: f32,
    pub parameters: BehaviorParameters,
    pub walking_velocity_limits: WalkingVelocityLimits,
    pub search_cell_size: Option<Vector2<Field>>,
    pub world_state: WorldState,
    pub controller_input: Option<ControllerInput>,
    pub remote_control_enabled: bool,

    pub path_obstacles_output: Vec<PathObstacle>,
    pub time_since_last_switch: Duration,
    pub direction_difference: f32,
    pub voronoi_inputs: Vec<Pose2<Field>>,

    pub ball: Option<LastBall>,
    pub visual_kick_ball_position: Option<BallPosition<Ground>>,
    pub last_ball: Option<LastBall>,
    pub last_close_enough_to_kick: bool,
    /// Target selected for this tick, used to choose kick strength.
    pub kick_target: Option<Point2<Ground>>,
    pub last_kick_target: Option<Point2<Field>>,
    pub last_motion_command: Option<MotionCommand>,
    pub last_motion_switch_time: Time,
    pub last_motion_type: Option<MotionType>,
    pub last_sent_game_controller_return_message_time: Option<Time>,
    pub last_sent_hsl_message_time: Option<Time>,
    pub last_closest_to_ball: bool,
    pub closest_to_ball_entered_area_since: Option<Time>,
    pub closest_to_ball_left_area_since: Option<Time>,

    pub is_injected_motion_command: bool,
    pub walk_position: Option<Point2<Ground>>,
    pub body_motion: Option<BodyMotion>,
    pub head_motion: Option<HeadMotion>,
    pub voronoi_map: Option<VoronoiGrid>,
}

pub fn ball_timeout(parameters: &BehaviorParameters, source: BallSource) -> Duration {
    match source {
        BallSource::Own => parameters.ball.last_ball_timeout,
        BallSource::Team => parameters.ball.team_ball_timeout,
        BallSource::Rule => Duration::ZERO, // A rule hypothesis is not a remembered observation.
    }
}

#[cfg(not(target_arch = "wasm32"))]
mod runtime;
#[cfg(not(target_arch = "wasm32"))]
pub use runtime::{run, run_boxed};
