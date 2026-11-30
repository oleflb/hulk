use super::*;
use linear_algebra::{IntoTransform, point, vector};
use types::{visual_localization::VisualAssociationSource, visual_odometry::VisualOdometryDelta};

fn ms(value: i64) -> Time {
    Time::from_nanos(value * 1_000_000)
}

fn filter(pose: Isometry3<f64>) -> State {
    let mut p = crate::test_support::parameters();
    p.accelerometer = Some(Default::default());
    State::new(ms(0), pose.framed_transform(), &p)
}

fn rest() -> ImuState {
    ImuState {
        linear_acceleration: vector![0., 0., 9.81],
        ..Default::default()
    }
}

fn image() -> VisualLocalizationFrame {
    VisualLocalizationFrame {
        epoch: 0,
        generation: 0,
        source: VisualAssociationSource::Global,
        robot_to_camera: Isometry3::rotation(Vector3::x() * std::f32::consts::PI)
            .framed_transform(),
        camera_intrinsic: projection::intrinsic::Intrinsic::new(
            Vector2::repeat(400.),
            point![320., 240.],
        ),
        associations: [(-0.5, -0.4), (0.5, -0.4), (0.5, 0.4), (-0.5, 0.4)]
            .map(|(x, y)| FieldMarkAssociation {
                detection: point![320. + 400. * x, 240. - 400. * y],
                field_point: point![x, y, 0.],
            })
            .to_vec(),
    }
}

fn camera_sample(t: i64, previous: i64, epoch: u64, delta: Isometry3<f64>) -> VisualOdometer {
    VisualOdometer {
        time: ms(t),
        epoch,
        delta: Some(VisualOdometryDelta {
            previous_time: ms(previous),
            current_left_camera_to_previous_left_camera: delta.cast(),
        }),
        current_left_camera_to_visual_odometer: Isometry3::identity(),
    }
}

fn kinematic(t: i64, prev: i64) -> KinematicOdometryDelta {
    KinematicOdometryDelta {
        time: ms(t),
        previous_time: ms(prev),
        current_to_previous: linear_algebra::Isometry2::identity(),
    }
}

#[test]
fn right_jacobian_matches_exponential_perturbations() {
    for a in [
        0.,
        1e-10,
        0.099999,
        0.100001,
        0.499999,
        0.500001,
        std::f64::consts::PI - 1e-4,
    ] {
        let step = Vector6::new(a, 0., 0., 1.2, -2.3, 0.7);
        let inverse = lie::exp(&step).inverse();
        let j = lie::right_jacobian(&step);
        for i in 0..6 {
            let mut e = Vector6::zeros();
            e[i] = 1e-6;
            let plus = inverse * lie::exp(&(step + e));
            let minus = inverse * lie::exp(&(step - e));
            let r = (plus.rotation.scaled_axis() - minus.rotation.scaled_axis()) / 2e-6;
            let t = (plus.translation.vector - minus.translation.vector) / 2e-6;
            assert!(
                (Vector6::from_iterator(r.iter().chain(t.iter()).copied()) - j.column(i)).norm()
                    < 1e-8
            );
        }
    }
}

#[test]
fn held_imu_transition_matches_invariant_perturbations() {
    let mut state = filter(Isometry3::new(
        Vector3::new(1., -2., 0.5),
        Vector3::new(-0.2, 0.3, 1.1),
    ));
    state.parameters.accelerometer.as_mut().unwrap().position = vector![0.1, -0.2, 0.05];
    state.values.fixed_rows_mut::<3>(VELOCITY).fill(0.4);
    let imu = ImuState {
        angular_velocity: vector![0.4, -0.5, 1.4],
        linear_acceleration: vector![2., 4., 8.],
        ..Default::default()
    };
    // Probe the live transition through a live/clone cross block. Process noise
    // cannot enter this block; no assumptions about the noise discretization.
    state
        .covariance
        .fixed_view_mut::<15, 15>(0, 15)
        .fill_with_identity();
    let advance = |s: &mut State| s.predict(ms(10), &imu, vector![-1., 2., 0.3]).unwrap();
    let mut nominal = state.clone();
    advance(&mut nominal);
    for i in 0..15 {
        let epsilon = 1e-7;
        let mut perturbed = state.clone();
        let mut e = SVector::zeros();
        e[i] = epsilon;
        perturbed.inject(&e);
        advance(&mut perturbed);
        let error = perturbed.robot_to_local().inner * nominal.robot_to_local().inner.inverse();
        let dv = perturbed.velocity().inner - error.rotation * nominal.velocity().inner;
        let mut numerical = SVector::<f64, 15>::zeros();
        numerical
            .fixed_rows_mut::<3>(0)
            .copy_from(&error.rotation.scaled_axis());
        numerical.fixed_rows_mut::<3>(3).copy_from(&dv);
        numerical
            .fixed_rows_mut::<3>(6)
            .copy_from(&error.translation.vector);
        numerical
            .fixed_rows_mut::<6>(9)
            .copy_from(&(perturbed.values - nominal.values).fixed_rows::<6>(9));
        let analytic = nominal.covariance.fixed_view::<15, 1>(0, 15 + i);
        assert!((numerical / epsilon - analytic).amax() < 1e-6, "column {i}");
    }
}

#[test]
fn observation_jacobians_match_left_group_perturbations() {
    fn check<const M: usize>(
        s: &State,
        model: impl Fn(&State) -> Option<(SMatrix<f64, M, DIM>, SVector<f64, M>)>,
    ) {
        let (analytic, _) = model(s).unwrap();
        for axis in 0..DIM {
            let residual = |epsilon| {
                let mut shifted = s.clone();
                let mut step = SVector::zeros();
                step[axis] = epsilon;
                shifted.inject(&step);
                model(&shifted).unwrap().1
            };
            let numeric = (residual(-1e-6) - residual(1e-6)) / 2e-6;
            assert!(
                (numeric - analytic.column(axis)).amax() < 2e-6,
                "observation column {axis}"
            );
        }
    }
    let previous = Isometry3::new(Vector3::new(1.2, -1.5, 0.9), Vector3::new(-0.2, 0.3, 1.3));
    let mut s = filter(previous);
    s.clone_pose(LEG);
    s.clone_pose(CAMERA);
    s.leg_time = Some(ms(0));
    s.camera_endpoint = Some((ms(0), CameraGeometry::default()));
    let delta = Isometry3::new(
        Vector3::new(0.2, -0.04, 0.05),
        Vector3::new(0.05, 0.12, -0.2),
    );
    s.write_pose(ROTATION, POSITION, previous * delta);
    let frame = image();
    s.aligned = true;
    s.values[ALIGNMENT] = 0.1;
    check(&s, |s| s.leg_model(Vector2::new(0.2, -0.04)));
    check(&s, |s| {
        s.camera_model(delta * Isometry3::rotation(Vector3::new(0.04, -0.06, 0.1)))
    });
    check(&s, |s| {
        let (pose, map) = s.field_pose_map()?;
        let (j, residual) = s.mark_model(&pose, &frame, &frame.associations[0])?;
        Some((j * map, residual))
    });
}

#[test]
fn projected_alignment_matches_robot_field_motion() {
    let mut s = filter(Isometry3::new(
        Vector3::new(2., -1., 0.5),
        Vector3::new(0.2, -0.3, 0.7),
    ));
    s.aligned = true;
    s.inject_alignment(Vector3::new(0.4, -1., 3.));
    let (pose, field_map) = s.field_pose_map().unwrap();
    let map = State::planar_correction_map(&pose, &field_map).unwrap();
    for axis in 0..DIM {
        let mut step = SVector::zeros();
        step[axis] = 1e-6;
        let mut full = s.clone();
        full.inject(&step);
        let mut planar = s.clone();
        planar.inject_alignment(map * step);
        let pose = |s: &State| {
            let pose = s.field_estimate().unwrap().pose.inner;
            Vector3::new(
                pose.rotation.euler_angles().2,
                pose.translation.x,
                pose.translation.y,
            )
        };
        assert!((pose(&full) - pose(&planar)).amax() < 1e-11, "axis {axis}");
    }
}

#[test]
fn projected_mark_covariance_matches_dense_joseph_update() {
    let mut s = filter(Isometry3::translation(0., 0., 1.));
    let frame = image();
    assert!(s.initialize_alignment(s.robot_to_local().inner.framed_transform(), &frame));
    s.clone_pose(LEG);
    let (pose, map) = s.field_pose_map().unwrap();
    let (j, _) = s.mark_model(&pose, &frame, &frame.associations[0]).unwrap();
    let h = j * map;
    let planar = State::planar_correction_map(&pose, &map).unwrap();
    let noise = Matrix2::identity() * s.parameters.visual_feature_noise_variance;
    let cross = s.covariance * h.transpose();
    let innovation = h * cross + noise;
    let mut gain = SMatrix::<f64, DIM, 2>::zeros();
    gain.fixed_rows_mut::<3>(ALIGNMENT)
        .copy_from(&(planar * cross * innovation.try_inverse().unwrap()));
    let remaining = Covariance::identity() - gain * h;
    let expected =
        remaining * s.covariance * remaining.transpose() + gain * noise * gain.transpose();
    // Zero innovation isolates the covariance update from the tangent reset.
    assert!(s.correct_alignment(h, Vector2::zeros(), planar));
    assert!((s.covariance - expected).amax() < 1e-12);
}

#[test]
fn clone_covariance_and_interleaved_stream_gaps() {
    let mut s = filter(Isometry3::translation(1., 2., 0.5));
    let camera = Some(CameraGeometry::default());
    s.predict(ms(5), &rest(), linear_algebra::Vector3::zeros())
        .unwrap();
    s.observe_visual_odometry(camera_sample(5, 0, 1, Isometry3::identity()), camera);
    s.predict(ms(10), &rest(), linear_algebra::Vector3::zeros())
        .unwrap();
    s.observe_kinematic_odometry(kinematic(10, 5));
    let map = State::local_pose_map();
    assert_eq!(s.covariance.fixed_rows::<6>(LEG), map * s.covariance);
    s.predict(ms(15), &rest(), linear_algebra::Vector3::zeros())
        .unwrap();
    let before = s.local_estimate();
    // New epoch: never apply even an apparently continuous delta.
    s.observe_visual_odometry(
        camera_sample(15, 5, 2, Isometry3::translation(0.1, 0., 0.)),
        camera,
    );
    assert_eq!(before, s.local_estimate());
    assert_eq!(s.leg_time, Some(ms(10)));
    s.predict(ms(20), &rest(), linear_algebra::Vector3::zeros())
        .unwrap();
    s.observe_kinematic_odometry(kinematic(20, 10));
    let before = s.local_estimate();
    s.observe_visual_odometry(
        camera_sample(20, 15, 2, Isometry3::translation(0.04, 0., 0.)),
        camera,
    );
    assert_ne!(before.pose, s.robot_to_local());
    assert!(s.covariance.symmetric_eigen().eigenvalues.min() > -1e-9);
    s.observe_visual_odometry(camera_sample(20, 15, 3, Isometry3::identity()), None);
    s.observe_visual_odometry(camera_sample(20, 15, 2, Isometry3::identity()), camera);
    assert!(s.visual_clone().is_none());
}

#[test]
fn field_updates_are_gauge_independent_and_never_move_local() {
    let field = Isometry3::translation(0.02, 0., 1.);
    let image = image();
    let mut reference: Option<(nalgebra::Matrix4<f64>, Matrix6<f64>)> = None;
    for local in [
        Isometry3::translation(0., 0., 1.),
        Isometry3::new(Vector3::new(2., 3., 1.), Vector3::z() * 3.13),
    ] {
        let mut s = filter(local);
        let local_before = s.local_estimate();
        let mut startup = image.clone();
        for mark in &mut startup.associations {
            mark.detection.inner.x -= 8.0;
        }
        assert!(s.initialize_alignment(field.framed_transform(), &startup));
        let mut updated = s.corrected_by_marks(&image).unwrap();
        assert_eq!(local_before, updated.local_estimate());
        let estimate = updated.field_estimate().unwrap();
        assert!(estimate.pose.inner.translation.x.abs() < 0.02);
        if let Some((pose, covariance)) = reference {
            assert!((estimate.pose.inner.to_homogeneous() - pose).amax() < 1e-9);
            assert!((estimate.covariance - covariance).amax() < 1e-9);
        }
        reference = Some((estimate.pose.inner.to_homogeneous(), estimate.covariance));
        let mut bad = image.clone();
        bad.associations.last_mut().unwrap().detection = point![1e6, 0.];
        assert!(updated.corrected_by_marks(&bad).is_none());
        assert!(updated.initialize_alignment(field.framed_transform(), &image));
        assert_eq!(local_before, updated.local_estimate());
    }
}

#[test]
fn field_correction_rejects_duplicate_marks() {
    let field = Isometry3::translation(0., 0., 1.);
    let mut s = filter(field);
    let mut frame = image();
    assert!(s.initialize_alignment(field.framed_transform(), &frame));

    frame.source = VisualAssociationSource::Tracking;
    frame.associations.truncate(1);
    assert!(s.corrected_by_marks(&frame).is_some());

    frame.associations.push(frame.associations[0]);
    assert!(s.corrected_by_marks(&frame).is_none());
}

#[test]
fn rotations_cross_pi_without_discontinuity() {
    let mut s = filter(Isometry3::rotation(
        Vector3::z() * (std::f64::consts::PI - 0.001),
    ));
    let before = s.robot_to_local().inner.rotation;
    s.predict(
        ms(10),
        &ImuState {
            angular_velocity: vector![0., 0., 0.2],
            ..rest()
        },
        linear_algebra::Vector3::zeros(),
    )
    .unwrap();
    assert!(s.values[2] < 0.);
    assert!((s.robot_to_local().inner.rotation.angle_to(&before) - 0.002).abs() < 1e-9);
    assert!(s.local_estimate().covariance.cholesky().is_some());
}

#[test]
fn height_uses_ground_contact_only_on_supported_intervals() {
    let mut state = filter(Isometry3::translation(0., 0., 0.7));
    let feet = [Vector3::new(0., 0.05, -0.5), Vector3::new(0., -0.05, -0.4)];
    let before = state.robot_to_local();
    state.observe_feet(feet, false);
    assert_eq!(before, state.robot_to_local());
    state.observe_feet(feet, true);
    assert!((state.robot_to_local().inner.translation.z - 0.5).abs() < 0.001);
}

#[test]
fn two_exposure_recovery_keeps_local_navigation_biases_and_clones() {
    use crate::ekf_tracking::{Motion, Tracking};
    use types::localization::LocalizationState;

    let mut p = crate::test_support::parameters();
    p.visual_tracking_timeout = std::time::Duration::from_millis(15);
    let mut tracker = Tracking::new(ms(0), 0);
    let mut motion = Motion::new(ms(0), rest(), Isometry3::translation(1., 2., 1.), &p);
    motion.filter.values[GYRO_BIAS] = 0.01;
    motion.filter.values[ACCEL_BIAS] = 0.1;
    motion.filter.observe_visual_odometry(
        camera_sample(0, 0, 1, Isometry3::identity()),
        Some(CameraGeometry::default()),
    );
    tracker.motion = Some(motion);
    for t in [10, 20, 30, 40] {
        if t == 30 {
            tracker.lost(ms(25));
            let estimate = tracker.motion.as_ref().unwrap().estimate(&tracker.status);
            assert!(estimate.degraded());
            assert!(estimate.robot_to_field.is_some());
        }
        let mut frame = image();
        frame.generation = tracker.status.generation;
        let motion = tracker.motion.as_mut().unwrap();
        motion.advance(ms(t), Some(rest()), &p).unwrap();
        motion
            .filter
            .observe_kinematic_odometry(kinematic(t, t - 10));
        let before = motion.filter.clone();
        tracker.visual(frame, &p);
        let motion = tracker.motion.as_ref().unwrap();
        let after = &motion.filter;
        let estimate = motion.estimate(&tracker.status);
        assert_eq!(estimate.degraded(), t == 30);
        assert_eq!(estimate.robot_to_field.is_some(), t != 10);
        if t == 30 {
            assert_eq!(estimate.robot_to_field, before.field_estimate());
        }
        assert_eq!(
            before.values.fixed_rows::<ALIGNMENT>(0),
            after.values.fixed_rows::<ALIGNMENT>(0)
        );
        assert_eq!(
            before.covariance.fixed_view::<ALIGNMENT, ALIGNMENT>(0, 0),
            after.covariance.fixed_view::<ALIGNMENT, ALIGNMENT>(0, 0)
        );
        assert!(after.kinematic_clone().is_some() && after.visual_clone().is_some());
        assert_eq!(
            tracker.status.state == LocalizationState::Tracking,
            t == 20 || t == 40
        );
    }
    assert_eq!(tracker.status.generation, 2);

    tracker
        .motion
        .as_mut()
        .unwrap()
        .advance(ms(50), Some(rest()), &p)
        .unwrap();
    assert_eq!(tracker.deadline(&p), Some(ms(55)));
    tracker.lost(ms(55));
    let motion = tracker.motion.as_mut().unwrap();
    let before = motion.estimate(&tracker.status);
    motion.filter.observe_kinematic_odometry(kinematic(50, 40));
    motion.advance(ms(60), Some(rest()), &p).unwrap();
    let mut delta = kinematic(60, 50);
    delta.current_to_previous = linear_algebra::Isometry2::new(vector![0.01, 0.], 0.);
    motion.filter.observe_kinematic_odometry(delta);
    let after = motion.estimate(&tracker.status);
    assert!(after.degraded());
    assert_ne!(
        before.robot_to_field.unwrap().pose,
        after.robot_to_field.unwrap().pose
    );

    let restarted = Motion::new(ms(65), rest(), Isometry3::translation(0., 0., 1.), &p)
        .estimate(&tracker.status);
    assert!(restarted.robot_to_field.is_none());
    assert!(!restarted.degraded());
}

#[test]
fn relative_motion_observations_recover_injected_bias() {
    let mut s = filter(Isometry3::identity());
    s.parameters.model.visual_odometry_sigma = 0.002;
    let gyro = Vector3::new(0.015, -0.012, 0.018);
    let accel = Vector3::new(0.12, -0.08, 0.16);
    let mut truth = filter(Isometry3::identity());
    let camera = Some(CameraGeometry::default());
    let mut previous = Isometry3::identity();
    s.observe_visual_odometry(camera_sample(0, 0, 0, previous), camera);
    for i in 1..=1800 {
        let t = i as f64 * 0.01;
        let w = Vector3::new(0.4 * t.cos(), 0.6 * (0.7 * t).sin(), 0.3);
        let force = truth.robot_to_local().inner.rotation.inverse()
            * Vector3::new(t.cos(), (0.7 * t).sin(), 9.81);
        let sample = |w: Vector3<f64>, a: Vector3<f64>| ImuState {
            angular_velocity: linear_algebra::Vector3::wrap(w.cast()),
            linear_acceleration: linear_algebra::Vector3::wrap(a.cast()),
            ..Default::default()
        };
        truth
            .predict(
                ms(i * 10),
                &sample(w, force),
                linear_algebra::Vector3::zeros(),
            )
            .unwrap();
        s.predict(
            ms(i * 10),
            &sample(w + gyro, force + accel),
            linear_algebra::Vector3::zeros(),
        )
        .unwrap();
        if i % 5 == 0 {
            let pose = truth.robot_to_local().inner;
            s.observe_visual_odometry(
                camera_sample(i * 10, (i - 5) * 10, 0, previous.inverse() * pose),
                camera,
            );
            previous = pose;
        }
    }
    assert!((s.gyroscope_bias().inner - gyro).norm() < 0.004);
    assert!(
        (s.accelerometer_bias().inner - accel).norm() < 0.025,
        "{:?}",
        s.accelerometer_bias()
    );
}
