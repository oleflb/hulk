use super::*;
use linear_algebra::{IntoTransform, vector};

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
