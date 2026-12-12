use std::{sync::Arc, time::Duration};

use bevy::{camera_controller::pan_orbit_camera::prelude::PanOrbitCamera, prelude::*};
use color_eyre::Result;
use coordinate_systems::{Field, Robot};
use eframe::egui::Ui;
use egui_bevy::BevyWidget;
use kinematics::robot_kinematics::RobotKinematics;
use linear_algebra::Isometry3;
use projection::camera_matrix::CameraMatrix;
use ros_z::qos::{QosDurability, QosProfile};
use ros_z_debug::{
    ObservationPolicy, SampleRecord, TargetIdentity,
    query::{
        TimeEncoding, TimeProjection,
        plan::{self, Frame, InputSpec, Selection, Source},
    },
};
use ros2::sensor_msgs::image::Image as RosImage;
use serde::{Deserialize, Serialize};
use serde_json::Value;
use types::{
    camera_geometry::CameraGeometry,
    field_dimensions::FieldDimensions,
    localization::{LocalizationEstimate, LocalizationStatus},
    time_wrapper::TimeWrapper,
    visual_localization::VisualLocalizationFrame as FieldMarkAssociations,
    world_state::BallState,
};

use super::{
    localized_image::{CAMERA_GAP, camera_at, live_image, localization_at},
    map_observation::{MapObservation, input, nearest, source},
};
use crate::{
    panel::{Panel, PanelCreationContext, PanelUiContext},
    repaint::ObservationContext,
};
use transforms::*;

mod associations;
mod ball;
mod camera;
mod field;
#[cfg(test)]
mod gpu_test;
mod robot;
mod transforms;

#[derive(Clone, PartialEq, Eq, Resource, Serialize, Deserialize)]
#[serde(default)]
struct Settings {
    field: bool,
    robot: bool,
    camera: bool,
    associations: bool,
    ball: bool,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            field: true,
            robot: true,
            camera: true,
            associations: false,
            ball: true,
        }
    }
}

#[derive(Default, Resource)]
struct ViewerData {
    field_dimensions: Option<Arc<SampleRecord<FieldDimensions>>>,
    localization: Option<Isometry3<Field, Robot>>,
    robot_kinematics: Option<Arc<SampleRecord<TimeWrapper<RobotKinematics>>>>,
    camera_matrix: Option<CameraMatrix>,
    camera: Option<(CameraGeometry, [u32; 2])>,
    camera_frame: Option<Arc<SampleRecord<RosImage>>>,
    field_mark_associations: Option<Arc<SampleRecord<TimeWrapper<FieldMarkAssociations>>>>,
    ball: Option<BallState>,
}

struct Observations {
    settings: Settings,
    live: bool,
    frame: MapObservation,
}

impl Observations {
    fn live(context: &impl ObservationContext) -> bool {
        context
            .backend()
            .query_connection()
            .cursor
            .position()
            .cursor
            == ros_z_debug::query::Cursor::Live
    }

    fn new(context: &impl ObservationContext, settings: &Settings) -> Result<Self> {
        let target = TargetIdentity::new(context.backend().namespace())?;
        let payload_time = TimeProjection::field(".time", TimeEncoding::RosZTime)?;
        let estimate =
            source::<LocalizationEstimate>(&target, "localization/estimate", payload_time.clone())?;
        let mut dimensions =
            source::<FieldDimensions>(&target, "field_dimensions", TimeProjection::SourceTime)?;
        let mut status =
            source::<LocalizationStatus>(&target, "localization/status", payload_time.clone())?;
        let latched = ObservationPolicy::default().with_subscriber_qos(QosProfile {
            durability: QosDurability::TransientLocal,
            ..Default::default()
        });
        dimensions.live_policy = latched;
        status.live_policy = latched;
        let mut primary = Source::from(estimate.clone())
            .latest(plan::cursor())
            .or_else(Source::from(dimensions.clone()).latest(plan::cursor()));
        let live = Self::live(context);
        let mut inputs = vec![
            InputSpec {
                source: dimensions.into(),
                selection: Selection::latest(),
            },
            InputSpec {
                source: status.into(),
                selection: if live {
                    Selection::LatestAtCursor
                } else {
                    Selection::latest()
                },
            },
            InputSpec {
                source: estimate.into(),
                selection: Selection::Bracket {
                    max_gap: Duration::from_secs(2),
                },
            },
            InputSpec {
                source: source::<TimeWrapper<RobotKinematics>>(
                    &target,
                    "robot_kinematics",
                    payload_time.clone(),
                )?
                .into(),
                selection: Selection::Bracket {
                    max_gap: Duration::from_millis(200),
                },
            },
        ];
        if settings.camera {
            let geometry = InputSpec {
                source: source::<TimeWrapper<CameraGeometry>>(
                    &target,
                    "camera_geometry",
                    payload_time.clone(),
                )?
                .into(),
                selection: Selection::Bracket {
                    max_gap: CAMERA_GAP,
                },
            };
            let images = Source::from(source::<RosImage>(
                &target,
                "inputs/left_image",
                TimeProjection::field(".header.stamp", TimeEncoding::RosTime)?,
            )?);
            primary = if live {
                live_image(
                    &images,
                    &[inputs[2].clone(), geometry.clone()],
                    Duration::from_millis(500),
                    primary,
                )
            } else {
                images.latest(plan::cursor()).or_else(primary)
            };
            inputs.push(geometry);
        }
        if settings.associations {
            inputs.push(InputSpec {
                source: source::<TimeWrapper<CameraMatrix>>(
                    &target,
                    "camera_matrix",
                    payload_time.clone(),
                )?
                .into(),
                selection: Selection::Bracket {
                    max_gap: Duration::from_millis(200),
                },
            });
            inputs.push(InputSpec {
                source: source::<TimeWrapper<FieldMarkAssociations>>(
                    &target,
                    "field_mark_association/visual_localization",
                    payload_time,
                )?
                .into(),
                selection: Selection::Exact,
            });
        }
        if settings.ball {
            inputs.push(InputSpec {
                source: source::<Option<BallState>>(
                    &target,
                    "ball_state",
                    TimeProjection::SourceTime,
                )?
                .into(),
                selection: Selection::latest(),
            });
        }
        Ok(Self {
            live,
            settings: settings.clone(),
            frame: MapObservation::new(context, primary.attach(inputs))?,
        })
    }
}

impl ViewerData {
    fn from_frame(frame: &Frame, settings: &Settings) -> Result<Self> {
        let time = frame.primary.record.time;
        let status = input::<LocalizationStatus>(frame, 1)?;
        let frame_id = status
            .last()
            .map(|record| (record.value.epoch, record.value.generation));
        let estimates = input::<LocalizationEstimate>(frame, 2)?;
        let robot_kinematics = nearest(
            input::<TimeWrapper<RobotKinematics>>(frame, 3).unwrap_or_default(),
            time,
            Duration::from_millis(100),
            |record| record.value.time,
        );
        let mut slot = 4;
        let geometry = if settings.camera {
            slot += 1;
            camera_at(frame.inputs.get(slot - 1), time).ok().flatten()
        } else {
            None
        };
        let camera_matrix = if settings.associations {
            slot += 1;
            nearest(
                input::<TimeWrapper<CameraMatrix>>(frame, slot - 1).unwrap_or_default(),
                time,
                Duration::from_millis(100),
                |record| record.value.time,
            )
            .map(|record| record.value.inner.clone())
        } else {
            None
        };
        let field_mark_associations = if settings.associations {
            slot += 1;
            input::<TimeWrapper<FieldMarkAssociations>>(frame, slot - 1)
                .unwrap_or_default()
                .pop()
                .filter(|record| {
                    Some((record.value.inner.epoch, record.value.inner.generation)) == frame_id
                })
        } else {
            None
        };
        let ball = if settings.ball {
            input::<Option<BallState>>(frame, slot)
                .unwrap_or_default()
                .last()
                .and_then(|record| record.value)
        } else {
            None
        };
        let camera_frame: Option<Arc<SampleRecord<RosImage>>> =
            if frame.primary.topic.type_info == <RosImage as ros_z::Message>::type_info() {
                Some(ros_z_debug::query::decode_record(
                    &frame.primary.record,
                    &frame.primary.topic,
                )?)
            } else {
                None
            };
        Ok(Self {
            field_dimensions: input::<FieldDimensions>(frame, 0).unwrap_or_default().pop(),
            localization: localization_at(
                estimates.iter().map(|record| &record.value),
                time,
                frame_id,
            ),
            robot_kinematics,
            camera_matrix,
            camera: geometry.zip(
                camera_frame
                    .as_ref()
                    .map(|image| [image.value.width, image.value.height]),
            ),
            camera_frame,
            field_mark_associations,
            ball,
        })
    }
}

pub struct Map3DPanel {
    settings: Settings,
    widget: Option<BevyWidget>,
    observations: Result<Observations, String>,
}

impl Panel for Map3DPanel {
    const STORAGE_ID: &'static str = "map_3d";
    const DISPLAY_NAME: &'static str = "3D Map";
    const ICON: &'static str = egui_material_icons::icons::ICON_MAP.codepoint;

    fn new(context: PanelCreationContext<'_>) -> Self {
        let settings: Settings = context
            .value
            .and_then(|value| serde_json::from_value(value.clone()).ok())
            .unwrap_or_default();
        let observations =
            Observations::new(&context, &settings).map_err(|error| error.to_string());
        let widget = context.render_state.clone().map(|render_state| {
            let mut widget = BevyWidget::new(render_state);
            widget
                .bevy_app
                .insert_resource(ViewerData::default())
                .insert_resource(settings.clone())
                .insert_resource(GlobalAmbientLight {
                    color: Color::WHITE,
                    brightness: 600.0,
                    ..default()
                })
                .add_systems(
                    Startup,
                    (
                        field::setup,
                        robot::setup,
                        camera::setup,
                        associations::setup,
                        ball::setup,
                    ),
                )
                .add_systems(
                    Update,
                    (
                        position_camera_once,
                        field::update,
                        robot::update,
                        (camera::update_camera_image, camera::update_camera_viewport).chain(),
                        associations::update,
                        ball::update,
                    ),
                );
            widget.bevy_app.finish();
            widget.bevy_app.cleanup();
            widget
        });
        Self {
            settings,
            widget,
            observations,
        }
    }

    fn save(&self) -> Value {
        serde_json::to_value(&self.settings).expect("settings serialize")
    }

    fn header_ui(&mut self, ui: &mut Ui, _context: PanelUiContext<'_>) {
        ui.menu_button("Layers", |ui| {
            ui.checkbox(&mut self.settings.field, "Field");
            ui.checkbox(&mut self.settings.robot, "Robot");
            ui.checkbox(&mut self.settings.camera, "Camera");
            ui.checkbox(&mut self.settings.associations, "Associations");
            ui.checkbox(&mut self.settings.ball, "Ball");
        });
    }

    fn ui(&mut self, ui: &mut Ui, context: PanelUiContext<'_>) {
        let Some(widget) = &mut self.widget else {
            ui.label("3D rendering requires the WGPU renderer.");
            return;
        };
        let binding_changed = self
            .observations
            .as_ref()
            .is_ok_and(|observations| !observations.frame.is_bound(&context));
        if binding_changed {
            widget
                .bevy_app
                .world_mut()
                .insert_resource(ViewerData::default());
        }
        if self.observations.as_ref().map_or(true, |observations| {
            binding_changed
                || observations.settings != self.settings
                || observations.live != Observations::live(&context)
        }) {
            self.observations =
                Observations::new(&context, &self.settings).map_err(|error| error.to_string());
        }
        let result = match &mut self.observations {
            Ok(observations) => {
                let mut data = widget.bevy_app.world_mut().resource_mut::<ViewerData>();
                observations
                    .frame
                    .update(&mut *data, observations.live, |frame| {
                        ViewerData::from_frame(frame, &self.settings)
                    })
            }
            Err(error) => Err(color_eyre::eyre::eyre!("{error}")),
        };
        if let Err(error) = result {
            ui.colored_label(ui.visuals().error_fg_color, error.to_string());
        }
        widget
            .bevy_app
            .world_mut()
            .insert_resource(self.settings.clone());
        if ui.available_width() >= 1.0 && ui.available_height() >= 1.0 {
            ui.add(widget);
        }
    }
}

fn position_camera_once(
    mut positioned: Local<bool>,
    mut cameras: Query<(&mut Transform, &mut PanOrbitCamera), With<Camera3d>>,
) {
    if *positioned {
        return;
    }
    for (mut transform, mut camera) in &mut cameras {
        *transform = Transform::from_xyz(4.0, 6.0, 7.0).looking_at(Vec3::ZERO, Vec3::Y);
        camera.last_anchor_depth = -(transform.translation.length() as f64);
        *positioned = true;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::panels::map_observation::{commit, tests::sample};
    use ros_z::time::Time;
    use ros_z_debug::query::plan::State;
    use types::localization::LocalizationState;
    use types::localization::PoseEstimate;

    fn frame(time: i64, x: f64) -> Frame {
        let estimate = LocalizationEstimate {
            state: types::localization::LocalizationState::Tracking,
            time: Time::from_nanos(time),
            epoch: 1,
            generation: 2,
            robot_to_local: PoseEstimate {
                pose: Isometry3::identity(),
                covariance: default(),
            },
            robot_to_field: Some(PoseEstimate {
                pose: Isometry3::wrap(nalgebra::Isometry3::translation(x, 0.0, 0.0)),
                covariance: default(),
            }),
        };
        let status = LocalizationStatus {
            time: estimate.time,
            epoch: 1,
            generation: 2,
            state: LocalizationState::Tracking,
            heading: None,
        };
        let ball = Some(BallState {
            ball_in_field: linear_algebra::point![x as f32, 1.0],
            ball_in_ground: linear_algebra::Point2::origin(),
            ball_in_ground_velocity: linear_algebra::Vector2::zeros(),
            last_seen_ball: std::time::UNIX_EPOCH,
            field_side: types::field_dimensions::Side::Left,
            source: types::world_state::BallSource::Own,
        });
        Frame {
            primary: sample("/image", time as u64, time, &RosImage::default()),
            inputs: vec![
                State::Ready(vec![sample(
                    "/dimensions",
                    1,
                    0,
                    &FieldDimensions::SPL_2025,
                )]),
                State::Ready(vec![sample("/status", 2, time, &status)]),
                State::Ready(vec![sample("/estimate", 3, time, &estimate)]),
                State::Ready(vec![]),
                State::Ready(vec![]),
                State::Ready(vec![sample("/ball", 4, time, &ball)]),
            ],
        }
    }

    #[test]
    fn seeks_replace_the_scene_only_with_a_resolved_frame() {
        let settings = Settings::default();
        let decode = |frame: &Frame| ViewerData::from_frame(frame, &settings);
        let mut data = ViewerData::default();
        commit(&mut data, State::Ready(Some(frame(100, 3.0))), decode).unwrap();
        let previous_image = data.camera_frame.as_ref().unwrap().clone();
        let mut incomplete = frame(10, 1.0);
        incomplete.inputs[2] = State::Pending;
        for (state, fails) in [
            (State::Pending, false),
            (State::Failed("query failed".into()), true),
            (State::Ready(Some(incomplete)), true),
        ] {
            assert_eq!(commit(&mut data, state, decode).is_err(), fails);
            assert_eq!(data.localization.unwrap().inner.translation.x, -3.0);
            assert_eq!(data.ball.unwrap().ball_in_field.x(), 3.0);
            assert!(Arc::ptr_eq(
                &previous_image,
                data.camera_frame.as_ref().unwrap()
            ));
        }
        commit(&mut data, State::Ready(Some(frame(10, 1.0))), decode).unwrap();
        assert_eq!(data.localization.unwrap().inner.translation.x, -1.0);
        assert_eq!(data.ball.unwrap().ball_in_field.x(), 1.0);
        assert_eq!(
            data.camera_frame.as_ref().unwrap().effective_time,
            Time::from_nanos(10)
        );
        let mut without_pose = frame(20, 2.0);
        without_pose.inputs[2] = State::Ready(vec![]);
        commit(&mut data, State::Ready(Some(without_pose)), decode).unwrap();
        assert!(data.localization.is_none());

        commit(&mut data, State::Ready(None), decode).unwrap();
        assert!(data.camera_frame.is_none());
    }
}
