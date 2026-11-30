use std::{future::Future, num::NonZeroUsize, pin::Pin, sync::Arc, time::Duration};

use booster::ImuState;
use color_eyre::{Result, eyre::eyre};
use field_mark_association::{
    AssociationInput, FieldMarkAssociationParameters, associate_visual_features,
    find_detected_visual_features,
};
use kinematics::robot_kinematics::RobotKinematics;
use ros_z::{
    context::Context,
    node::Node,
    parameter::NodeParametersExt,
    qos::{QosDurability, QosHistory, QosProfile},
    time::Time,
};
use ros_z_streams::{CreateFutureMapBuilder, FutureMap, FutureQueueSubscriber, FutureResult};
use tokio::{sync::mpsc, task::JoinSet};
use types::{
    camera_geometry::{CameraGeometry, camera_geometry_at},
    field_dimensions::FieldDimensions,
    localization::{LocalizationEstimate, LocalizationStatus},
    object_detection::{Object, RobocupObjectLabel},
    odometry::{KINEMATIC_ODOMETRY_TOPIC, KinematicOdometryDelta},
    primary_state::PrimaryState,
    time_wrapper::TimeWrapper,
    visual_localization::{AssociationGeometry, GlobalLocalizationDebug, VisualLocalizationFrame},
    visual_odometry::VisualOdometer,
};

use crate::{
    Localization3dParameters,
    ekf_tracking::{Motion, Tracking},
    initial_robot_to_local_from_imu,
};

type Detections = Vec<Object<RobocupObjectLabel>>;
type Inputs = FutureMap<(
    FutureQueueSubscriber<ImuState>,
    FutureQueueSubscriber<Detections>,
    FutureQueueSubscriber<KinematicOdometryDelta>,
    FutureQueueSubscriber<VisualOdometer>,
    FutureQueueSubscriber<TimeWrapper<RobotKinematics>>,
)>;
type Batch = FutureResult<(
    Option<ImuState>,
    Option<Detections>,
    Option<KinematicOdometryDelta>,
    Option<VisualOdometer>,
    Option<TimeWrapper<RobotKinematics>>,
)>;

async fn inputs(node: &Node, lag: Duration) -> Result<Inputs> {
    Ok(node
        .create_future_map_builder()
        .create_future_subscriber("inputs/imu_state", lag)
        .await?
        .create_future_subscriber("detected_objects", lag)
        .await?
        .create_future_subscriber(KINEMATIC_ODOMETRY_TOPIC, lag)
        .await?
        .create_future_subscriber(
            "visual_odometry/current_left_camera_to_visual_odometer",
            lag,
        )
        .await?
        .create_future_subscriber("robot_kinematics", lag)
        .await?
        .build())
}

pub fn run_boxed(ctx: Arc<Context>) -> Pin<Box<dyn Future<Output = Result<()>> + Send>> {
    Box::pin(run(ctx))
}

// Consume announcements even while a global association is using the compute worker.
async fn collect(
    node: Arc<Node>,
    mut source: Inputs,
    lag: Duration,
    timeout: Duration,
    sender: mpsc::Sender<Batch>,
) -> Result<()> {
    let mut deadline = node.clock().now().saturating_add(timeout);
    loop {
        tokio::select! {
            biased;
            _ = node.clock().sleep_until(deadline) => {
                // A publisher can disappear after announcing. Discard the entire
                // ordering window together; the consumer handles the resulting IMU gap.
                tracing::warn!("localization input watermark stalled; reconnecting");
                source = inputs(&node,lag).await?;
                deadline = node.clock().now().saturating_add(timeout);
            }
            item = source.recv() => {
                let batch = item?.persistent;
                if !batch.is_empty() {
                    sender.send(batch).await?;
                    deadline = node.clock().now().saturating_add(timeout);
                }
            }
        }
    }
}

pub async fn run(ctx: Arc<Context>) -> Result<()> {
    let node = Arc::new(ctx.create_node("localization3d").build().await?);
    let settings = node.bind_parameter_as::<Localization3dParameters>("localization3d")?;
    let startup = settings.snapshot().typed().clone();
    startup.validate().map_err(|error| eyre!(error))?;
    let baseline = startup.clone();
    settings.add_validation_hook(move |candidate| baseline.validate_update(candidate))?;
    // Association runs directly on finalized detections, at the EKF's exposure-time state.
    let association = ctx.create_node("field_mark_association").build().await?;
    let association_settings = association
        .bind_parameter_as::<FieldMarkAssociationParameters>("field_mark_association")?;
    association_settings.add_validation_hook(FieldMarkAssociationParameters::validate)?;
    let visual = association
        .publisher::<TimeWrapper<VisualLocalizationFrame>>(
            "field_mark_association/visual_localization",
        )
        .build()
        .await?;
    let debug = association
        .publisher::<Option<GlobalLocalizationDebug>>("debug/global_localization")
        .build()
        .await?;
    let cameras = node
        .subscriber::<TimeWrapper<CameraGeometry>>("camera_geometry")
        .cache(startup.inputs.camera_cache)
        .with_stamp(|v| v.time)
        .build()
        .await?;
    let latched = QosProfile {
        durability: QosDurability::TransientLocal,
        history: QosHistory::KeepLast(NonZeroUsize::MIN),
        ..Default::default()
    };
    let field = node
        .subscriber::<FieldDimensions>("field_dimensions")
        .qos(latched)
        .cache(startup.inputs.field_cache)
        .build()
        .await?;
    let primary = node
        .subscriber::<PrimaryState>("primary_state")
        .qos(latched)
        .build()
        .await?;
    let estimates = node
        .publisher::<LocalizationEstimate>("localization/estimate")
        .build()
        .await?;
    let diagnostics = node
        .publisher::<crate::EkfDiagnostics>("debug/ekf_diagnostics")
        .build()
        .await?;
    let statuses = node
        .publisher::<LocalizationStatus>("localization/status")
        .qos(latched)
        .build()
        .await?;
    let source = inputs(&node, startup.timing.announcement_lag).await?;
    let (sender, mut batches) = mpsc::channel(startup.inputs.imu_queue);
    let mut collector = JoinSet::new();
    collector.spawn(collect(
        node.clone(),
        source,
        startup.timing.announcement_lag,
        startup.tracking_timeout,
        sender,
    ));
    let mut epoch_start = node.clock().now();
    let mut tracker = Tracking::new(epoch_start, 0);
    let mut published = tracker.status;
    statuses.publish(node.clock().now(), &published).await?;
    let mut damping = true;
    let mut committed = None;
    let mut last_foot = None;
    let mut latest_feet = None;
    let mut late = 0_u64;
    let mut last_diagnostic = None;
    tracing::info!("localization3d running ordered invariant EKF");
    loop {
        let config = settings.snapshot();
        let p = config.typed();
        let deadline = tracker.deadline(p);
        let batch = tokio::select! {
            biased;
            state = primary.recv() => {
                let next = state? == PrimaryState::Damping;
                if damping && !next {
                    epoch_start = node.clock().now();
                    tracker = Tracking::new(epoch_start,tracker.status.epoch.wrapping_add(1));
                    last_foot = None;
                    latest_feet = None;
                }
                damping = next;
                None
            }
            _ = async { match deadline { Some(t) => node.clock().sleep_until(t).await, None => std::future::pending().await } } => {
                tracker.lost(node.clock().now());
                None
            }
            result = collector.join_next() => return result.ok_or_else(||eyre!("missing input collector"))??,
            item = batches.recv() => Some(item.ok_or_else(||eyre!("input collector stopped"))?),
        };
        let mut estimate = None;
        let started = std::time::Instant::now();
        let mut measurements = 0;
        for (time, (imu, objects, legs, vo, feet)) in batch.into_iter().flatten() {
            let now = node.clock().now();
            if time < epoch_start || time > now {
                continue;
            }
            if committed.is_some_and(|last| time <= last) {
                late += 1;
                if late.is_power_of_two() {
                    tracing::warn!(?time, ?committed, late, "input arrived after EKF watermark");
                }
                continue;
            }
            committed = Some(time);
            if time.saturating_add(p.tracking_timeout) <= now {
                continue;
            }
            if tracker.deadline(p).is_some_and(|deadline| deadline <= now) {
                tracker.lost(now);
            }
            let imu = imu.filter(|imu| {
                imu.angular_velocity
                    .inner
                    .iter()
                    .chain(imu.roll_pitch_yaw.inner.iter())
                    .chain(imu.linear_acceleration.inner.iter())
                    .all(|v| v.is_finite())
            });
            let feet = feet.filter(|feet| feet.time == time);
            measurements += [
                imu.is_some(),
                objects.is_some(),
                legs.is_some(),
                vo.is_some(),
                feet.is_some(),
            ]
            .into_iter()
            .filter(|present| *present)
            .count();
            if let Some(feet) = feet {
                latest_feet = Some(feet);
            }
            if let Some(motion) = &mut tracker.motion
                && let Err(error) = motion.advance(time, imu, p)
            {
                tracing::warn!(%error, ?time, imu_time = ?motion.imu_time, "restarting local trajectory");
                tracker.lost(time);
                tracker.motion = None;
                tracker.status.generation = tracker.status.generation.wrapping_add(1);
                last_foot = None;
                estimate = None;
            }
            if tracker.motion.is_none()
                && let Some(imu) = imu
                && let Some(feet) = &latest_feet
                && time.abs_diff(feet.time) <= p.timing.startup_kinematics_freshness
            {
                let pose = initial_robot_to_local_from_imu(&imu, &feet.inner)
                    .inner
                    .cast::<f64>();
                if pose.to_homogeneous().iter().all(|v| v.is_finite()) {
                    tracker.motion = Some(Motion::new(time, imu, pose, p));
                }
            }
            let Some(motion) = &mut tracker.motion else {
                continue;
            };
            let supported = legs
                .is_some_and(|delta| delta.time == time && delta.previous_time < time)
                && p.kinematic_odometry_noise.is_some();
            if (supported
                || last_foot.is_none_or(|t: Time| time.abs_diff(t) >= Duration::from_millis(50)))
                && let Some(feet) = &latest_feet
                && feet.time == time
            {
                let feet = [
                    feet.inner.left_leg.sole_to_robot.inner.translation.vector,
                    feet.inner.right_leg.sole_to_robot.inner.translation.vector,
                ];
                motion
                    .filter
                    .observe_feet(feet.map(|foot| foot.cast()), supported);
                last_foot = Some(time);
            }
            if let Some(legs) = legs {
                motion.filter.observe_kinematic_odometry(legs);
            }
            let camera = (objects.is_some() || vo.is_some())
                .then(|| camera_geometry_at(&cameras, time, p.timing.max_camera_gap))
                .flatten();
            if let Some(vo) = vo {
                motion.filter.observe_visual_odometry(vo, camera);
            }
            if let (Some(objects), Some(camera)) = (objects, camera)
                && let Some(field) = field.get_latest()
                && now.abs_diff(time) <= association_settings.snapshot().typed().max_pose_hint_age
            {
                let parameters = association_settings.snapshot();
                let features = find_detected_visual_features(&objects);
                let geometry = AssociationGeometry::from_estimate(
                    &motion.estimate(&tracker.status),
                    &tracker.status,
                );
                let input = AssociationInput {
                    status: &tracker.status,
                    attitude: Some(linear_algebra::Orientation3::wrap(
                        motion.attitude().inner.cast(),
                    )),
                    tracking: geometry.as_ref(),
                    visual_features: &features,
                    robot_to_camera: camera.robot_to_camera,
                    camera_intrinsic: camera.intrinsics,
                    field_dimensions: &field,
                    time,
                };
                let result = tokio::task::block_in_place(|| {
                    associate_visual_features(input, parameters.typed())
                });
                let mut debug_value = None;
                if let Some(result) = result {
                    debug_value = result.debug;
                    let frame = VisualLocalizationFrame {
                        epoch: tracker.status.epoch,
                        generation: tracker.status.generation,
                        source: result.source,
                        robot_to_camera: camera.robot_to_camera,
                        camera_intrinsic: camera.intrinsics,
                        associations: result.associations,
                    };
                    let message = TimeWrapper { time, inner: frame };
                    visual.publish(association.clock().now(), &message).await?;
                    tracker.visual(message.inner, p);
                }
                debug
                    .publish(association.clock().now(), &debug_value)
                    .await?;
            }
            if tracker
                .motion
                .as_ref()
                .is_some_and(|motion| !motion.filter.finite())
            {
                tracing::warn!("nonfinite EKF state; restarting local trajectory");
                tracker.lost(time);
                tracker.motion = None;
                tracker.status.generation = tracker.status.generation.wrapping_add(1);
                last_foot = None;
            }
            estimate = tracker
                .motion
                .as_ref()
                .map(|motion| motion.estimate(&tracker.status));
        }
        let now = node.clock().now();
        if tracker.deadline(p).is_some_and(|deadline| deadline <= now) {
            tracker.lost(now);
        }
        if estimate.map_or(published.state, |estimate| estimate.state) != tracker.status.state {
            estimate = tracker
                .motion
                .as_ref()
                .filter(|motion| motion.imu_time.saturating_add(p.tracking_timeout) > now)
                .map(|motion| motion.estimate(&tracker.status));
        }
        if published != tracker.status {
            statuses
                .publish(node.clock().now(), &tracker.status)
                .await?;
            published = tracker.status;
        }
        if let Some(estimate) = estimate {
            estimates.publish(estimate.time, &estimate).await?;
            if last_diagnostic
                .is_none_or(|last: Time| estimate.time.abs_diff(last) >= p.diagnostic_interval)
                && let Some(motion) = &tracker.motion
            {
                last_diagnostic = Some(estimate.time);
                let duration = started.elapsed();
                diagnostics
                    .publish_if_subscribed(node.clock().now(), || {
                        std::future::ready(crate::EkfDiagnostics {
                            time: estimate.time,
                            epoch: estimate.epoch,
                            duration,
                            state_count: crate::ekf::State::DIMENSION,
                            measurement_count: measurements,
                            imu_bias: motion.filter.bias(),
                        })
                    })
                    .await?;
            }
        }
    }
}
