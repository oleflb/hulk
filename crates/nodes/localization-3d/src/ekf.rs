use booster::ImuState;
use color_eyre::{Result, eyre::ensure};
use nalgebra::{Isometry3, Matrix3, SMatrix, UnitQuaternion, Vector3};
use ros_z::time::Time;

pub mod lie;
mod state;
#[cfg(test)]
mod tests;

pub use state::State;
use state::*;

impl State {
    /// Propagate to a source timestamp using the IMU sample held from the previous time.
    pub fn predict(
        &mut self,
        time: Time,
        imu: &ImuState,
        angular_acceleration: linear_algebra::Vector3<coordinate_systems::Robot, f64>,
    ) -> Result<()> {
        ensure!(
            time >= self.time && time.abs_diff(self.time) <= self.parameters.timing.max_imu_gap,
            "unsupported IMU interval"
        );
        let dt = time.abs_diff(self.time).as_secs_f64();
        let pose = self.robot_to_local().inner;
        let rotation = pose.rotation.to_rotation_matrix().into_inner();
        let omega = imu.angular_velocity.inner.cast::<f64>() - self.gyroscope_bias().inner;
        let mut gravity = Vector3::zeros();
        let mut acceleration = Vector3::zeros();
        let mut lever_j = Matrix3::zeros();
        if let Some(cal) = &self.parameters.accelerometer {
            let arm = cal.position.inner;
            let force = (imu.linear_acceleration.inner.cast::<f64>() - cal.bias.inner)
                .component_mul(&cal.scale)
                - self.accelerometer_bias().inner
                - angular_acceleration.inner.cross(&arm)
                - omega.cross(&omega.cross(&arm));
            gravity.z = -self.parameters.model.gravity;
            acceleration = rotation * force + gravity;
            lever_j = rotation
                * ((omega.cross(&arm)).cross_matrix() + omega.cross_matrix() * arm.cross_matrix());
        }
        ensure!(
            omega
                .iter()
                .chain(acceleration.iter())
                .all(|v| v.is_finite()),
            "nonfinite IMU"
        );
        let velocity = self.velocity().inner;
        let position = pose.translation.vector + dt * velocity + 0.5 * dt * dt * acceleration;
        let velocity = velocity + dt * acceleration;
        let angle = omega * dt;
        let attitude = pose.rotation * UnitQuaternion::from_scaled_axis(angle);
        // A constant bias perturbation acts throughout the held-sample interval.
        let gyro = attitude.to_rotation_matrix().into_inner() * lie::rotation_right_jacobian(angle);
        let mut input = SMatrix::<f64, 9, 9>::zeros();
        input.fixed_view_mut::<3, 3>(ROTATION, 0).copy_from(&gyro);
        input
            .fixed_view_mut::<3, 3>(VELOCITY, 0)
            .copy_from(&(velocity.cross_matrix() * gyro + lever_j));
        input
            .fixed_view_mut::<3, 3>(POSITION, 0)
            .copy_from(&(position.cross_matrix() * gyro + 0.5 * dt * lever_j));
        input
            .fixed_view_mut::<3, 3>(POSITION, 3)
            .copy_from(&rotation);
        input
            .fixed_view_mut::<3, 3>(VELOCITY, 6)
            .copy_from(&rotation);
        input
            .fixed_view_mut::<3, 3>(POSITION, 6)
            .copy_from(&(0.5 * dt * rotation));
        // Biases, clones and alignment have identity transition. Only these nine
        // rows of F need multiplying, including their correlations with the rest.
        let mut transition = SMatrix::<f64, 9, 15>::zeros();
        transition.fixed_view_mut::<9, 9>(0, 0).fill_with_identity();
        transition
            .fixed_view_mut::<3, 3>(VELOCITY, ROTATION)
            .copy_from(&(dt * gravity.cross_matrix()));
        transition
            .fixed_view_mut::<3, 3>(POSITION, ROTATION)
            .copy_from(&(0.5 * dt * dt * gravity.cross_matrix()));
        transition
            .fixed_view_mut::<3, 3>(POSITION, VELOCITY)
            .copy_from(&(Matrix3::identity() * dt));
        transition
            .fixed_view_mut::<9, 3>(0, GYRO_BIAS)
            .copy_from(&(-dt * input.fixed_view::<9, 3>(0, 0)));
        if self.parameters.accelerometer.is_some() {
            transition
                .fixed_view_mut::<9, 3>(0, ACCEL_BIAS)
                .copy_from(&(-dt * input.fixed_view::<9, 3>(0, 6)));
        }
        self.propagate_covariance(&transition, &input, dt);
        self.write_pose(
            ROTATION,
            POSITION,
            Isometry3::from_parts(position.into(), attitude),
        );
        self.values
            .fixed_rows_mut::<3>(VELOCITY)
            .copy_from(&velocity);
        self.time = time;
        Ok(())
    }

    fn propagate_covariance(
        &mut self,
        transition: &SMatrix<f64, 9, 15>,
        input: &SMatrix<f64, 9, 9>,
        dt: f64,
    ) {
        let p = &self.parameters;
        let cross = transition * self.covariance.fixed_rows::<15>(0);
        let mut live = cross.fixed_columns::<15>(0) * transition.transpose();
        for (i, variance) in [
            p.imu.gyroscope_noise_density.powi(2),
            p.imu.integration_noise_density.powi(2),
            p.accelerometer
                .as_ref()
                .map_or(p.accelerometer_process_noise_variance, |cal| {
                    cal.noise_density.powi(2)
                }),
        ]
        .into_iter()
        .enumerate()
        {
            let g = input.fixed_view::<9, 3>(0, 3 * i);
            live += g * g.transpose() * (variance * dt);
        }
        for (offset, sigma) in [
            (GYRO_BIAS, p.imu_bias.gyroscope_random_walk),
            (ACCEL_BIAS, p.imu_bias.accelerometer_random_walk),
        ] {
            for axis in 0..3 {
                self.covariance[(offset + axis, offset + axis)] += dt * sigma * sigma;
            }
        }
        let unchanged = cross.fixed_columns::<21>(9);
        self.covariance
            .fixed_view_mut::<9, 9>(0, 0)
            .copy_from(&live.symmetric_part());
        self.covariance
            .fixed_view_mut::<9, 21>(0, 9)
            .copy_from(&unchanged);
        self.covariance
            .fixed_view_mut::<21, 9>(9, 0)
            .copy_from(&unchanged.transpose());
    }
}
