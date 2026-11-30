use std::ops::AddAssign;

use booster::ImuState;
use color_eyre::{Result, eyre::ensure};
use nalgebra::{
    Isometry3, Matrix2, Matrix2x3, Matrix3, Matrix6, Rotation2, SMatrix, SVector, UnitQuaternion,
    Vector2, Vector3, Vector6,
};
use ros_z::time::Time;
use types::{
    camera_geometry::CameraGeometry,
    odometry::KinematicOdometryDelta,
    visual_localization::{FieldMarkAssociation, VisualLocalizationFrame},
    visual_odometry::VisualOdometer,
};

mod lie;
mod state;
#[cfg(test)]
mod tests;

pub use state::State;
use state::*;

// Chi-squared gates for squared normalized innovations: residual dimension and quantile.
const CHI_SQUARED_1D_999: f64 = 10.83;
const CHI_SQUARED_2D_99: f64 = 9.21;
const CHI_SQUARED_3D_999: f64 = 16.3;
const CHI_SQUARED_6D_99: f64 = 16.81;

struct Innovation<const M: usize> {
    cross: SMatrix<f64, DIM, M>,
    covariance: SMatrix<f64, M, M>,
    factor: nalgebra::Cholesky<f64, nalgebra::Const<M>>,
}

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
        if let Some(alignment) = self.local_to_field() {
            // Map-to-odometry alignment absorbs drift while Local is never moved
            // by landmarks. Yaw noise pivots about the robot, not the field origin.
            let xy = alignment.inner * nalgebra::Point2::from(position.xy());
            let pivot = Vector3::new(1.0, xy.y, -xy.x);
            let model = &self.parameters.model;
            let mut diffusion = pivot * pivot.transpose() * model.alignment_yaw_random_walk.powi(2);
            for axis in [1, 2] {
                diffusion[(axis, axis)] += model.alignment_translation_random_walk.powi(2);
            }
            self.covariance
                .fixed_view_mut::<3, 3>(ALIGNMENT, ALIGNMENT)
                .add_assign(dt * diffusion);
        }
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

    fn gated_innovation<const M: usize>(
        &self,
        h: SMatrix<f64, M, DIM>,
        residual: SVector<f64, M>,
        noise: SMatrix<f64, M, M>,
        gate: f64,
    ) -> Option<Innovation<M>> {
        let cross = self.covariance * h.transpose();
        let covariance = h * cross + noise;
        let factor = covariance.cholesky()?;
        if !residual.iter().all(|v| v.is_finite()) || residual.dot(&factor.solve(&residual)) > gate
        {
            return None;
        }
        Some(Innovation {
            cross,
            covariance,
            factor,
        })
    }

    fn correct_alignment(
        &mut self,
        h: SMatrix<f64, 2, DIM>,
        residual: Vector2<f64>,
        planar: SMatrix<f64, 3, DIM>,
    ) -> bool {
        let noise = Matrix2::identity() * self.parameters.visual_feature_noise_variance;
        let Some(Innovation {
            cross,
            covariance,
            factor,
        }) = self.gated_innovation(h, residual, noise, CHI_SQUARED_2D_99)
        else {
            return false;
        };
        let gain = factor.solve(&(planar * cross).transpose()).transpose();
        let step = gain * residual;
        if !step.iter().all(|x| x.is_finite()) {
            return false;
        }
        let reduction = gain * cross.transpose();
        // Joseph update with nonzero gain only in alignment rows. The local
        // marginal is unchanged, but its correlations with alignment are not.
        let alignment_reduction = reduction.fixed_columns::<3>(ALIGNMENT);
        let variance = self.covariance.fixed_view::<3, 3>(ALIGNMENT, ALIGNMENT)
            - alignment_reduction
            - alignment_reduction.transpose()
            + gain * covariance * gain.transpose();
        self.covariance
            .fixed_rows_mut::<3>(ALIGNMENT)
            .add_assign(-reduction);
        let updated = self
            .covariance
            .fixed_view::<3, ALIGNMENT>(ALIGNMENT, 0)
            .transpose();
        self.covariance
            .fixed_view_mut::<ALIGNMENT, 3>(0, ALIGNMENT)
            .copy_from(&updated);
        self.covariance
            .fixed_view_mut::<3, 3>(ALIGNMENT, ALIGNMENT)
            .copy_from(&variance.symmetric_part());
        self.inject_alignment(step);
        true
    }

    fn correct<const M: usize>(
        &mut self,
        h: SMatrix<f64, M, DIM>,
        residual: SVector<f64, M>,
        noise: SMatrix<f64, M, M>,
        gate: f64,
    ) {
        let Some(Innovation { cross, factor, .. }) =
            self.gated_innovation(h, residual, noise, gate)
        else {
            return;
        };
        let gain = factor.solve(&cross.transpose()).transpose();
        let step = gain * residual;
        if !step.iter().all(|x| x.is_finite()) {
            return;
        }
        self.covariance = (self.covariance - gain * cross.transpose()).symmetric_part();
        self.inject(&step);
    }

    pub(crate) fn observe_up(&mut self, up: Vector3<f64>, dt: f64) {
        let inverse = self
            .robot_to_local()
            .inner
            .rotation
            .inverse()
            .to_rotation_matrix();
        let mut h = SMatrix::<f64, 3, DIM>::zeros();
        h.fixed_view_mut::<3, 3>(0, ROTATION)
            .copy_from(&(inverse.matrix() * Vector3::z().cross_matrix()));
        let p = &self.parameters.imu;
        self.correct(
            h,
            up - inverse * Vector3::z(),
            Matrix3::identity() * (p.tilt_sigma.powi(2) * p.reference_duration.as_secs_f64() / dt),
            CHI_SQUARED_3D_999,
        );
    }

    /// A kinematic delta certifies a continuous support interval. At its endpoint
    /// use the lower sole to constrain height in both directions. Without contact
    /// evidence, soles only constrain penetration (the robot may be airborne).
    pub(crate) fn observe_feet(&mut self, feet: [Vector3<f64>; 2], supported: bool) {
        let pose = self.robot_to_local().inner;
        if supported {
            let [left, right] = feet.map(|foot| pose.rotation * foot + pose.translation.vector);
            let contact = if left.z < right.z { left } else { right };
            self.correct_foot_height(contact, CHI_SQUARED_1D_999);
        } else {
            for foot in feet {
                let pose = self.robot_to_local().inner;
                let point = pose.rotation * foot + pose.translation.vector;
                if point.z < 0.0 {
                    self.correct_foot_height(point, f64::INFINITY);
                }
            }
        }
    }

    fn correct_foot_height(&mut self, point: Vector3<f64>, gate: f64) {
        let mut h = SMatrix::<f64, 1, DIM>::zeros();
        h.fixed_view_mut::<1, 3>(0, ROTATION)
            .copy_from(&(-point.cross_matrix().row(2)));
        h[(0, POSITION + 2)] = 1.0;
        self.correct(
            h,
            nalgebra::vector![-point.z],
            nalgebra::Matrix1::new(self.parameters.model.foot_sigma.powi(2)),
            gate,
        );
    }

    fn leg_model(&self, measured: Vector2<f64>) -> Option<(SMatrix<f64, 2, DIM>, Vector2<f64>)> {
        let previous = self.kinematic_clone()?;
        let current = self.robot_to_local().inner.translation.vector;
        let previous = previous.inner;
        let forward = previous.rotation * Vector3::x();
        let horizontal = forward.xy().norm_squared();
        if horizontal < 1e-6 {
            return None;
        }
        let yaw = Rotation2::new(-forward.y.atan2(forward.x));
        let d = current - previous.translation.vector;
        let predicted = yaw * d.xy();
        let yaw_j = Vector3::new(
            -forward.z * forward.x / horizontal,
            -forward.z * forward.y / horizontal,
            1.0,
        );
        let mut h = SMatrix::<f64, 2, DIM>::zeros();
        let xy = yaw.matrix();
        h.fixed_view_mut::<2, 3>(0, ROTATION)
            .copy_from(&(-xy * current.cross_matrix().fixed_rows::<2>(0)));
        h.fixed_view_mut::<2, 2>(0, POSITION).copy_from(xy);
        h.fixed_view_mut::<2, 3>(0, LEG).copy_from(
            &(xy * previous
                .translation
                .vector
                .cross_matrix()
                .fixed_rows::<2>(0)
                - Vector2::new(-predicted.y, predicted.x) * yaw_j.transpose()),
        );
        h.fixed_view_mut::<2, 2>(0, LEG + 3).copy_from(&-xy);
        Some((h, measured - predicted))
    }

    fn observe_leg_delta(&mut self, measured: Vector2<f64>, noise: Matrix2<f64>) {
        if let Some((h, residual)) = self.leg_model(measured) {
            self.correct(h, residual, noise, CHI_SQUARED_2D_99);
        }
    }

    pub(crate) fn observe_kinematic_odometry(&mut self, sample: KinematicOdometryDelta) {
        let Some(p) = &self.parameters.kinematic_odometry_noise else {
            return;
        };
        if sample.time != self.time || sample.previous_time >= self.time {
            return;
        }
        if self.leg_time == Some(sample.previous_time) {
            let variance = p.position_sigma.map(|s| s * s)
                + p.translation_variance_per_second
                    * self.time.abs_diff(sample.previous_time).as_secs_f64();
            self.observe_leg_delta(
                sample.current_to_previous.inner.translation.vector.cast(),
                Matrix2::from_diagonal(&variance),
            );
        }
        self.clone_pose(LEG);
        self.leg_time = Some(self.time);
    }

    fn camera_model(
        &self,
        measured: Isometry3<f64>,
    ) -> Option<(SMatrix<f64, 6, DIM>, Vector6<f64>)> {
        let previous = self.visual_clone()?;
        let inverse = self.robot_to_local().inner.inverse();
        let error = inverse * previous.inner * measured;
        let angle = error.rotation.scaled_axis();
        if std::f64::consts::PI - angle.norm() < 1e-8 {
            return None;
        }
        let mut j = Matrix6::identity();
        j.fixed_view_mut::<3, 3>(0, 0)
            .copy_from(&lie::rotation_right_jacobian_inverse(-angle));
        j.fixed_view_mut::<3, 3>(3, 0)
            .copy_from(&-error.translation.vector.cross_matrix());
        let j = j * lie::adjoint(&inverse);
        let mut h = j * Self::local_pose_map();
        h.fixed_view_mut::<6, 6>(0, CAMERA).copy_from(&-j);
        let residual =
            Vector6::from_iterator(angle.iter().chain(error.translation.vector.iter()).copied());
        Some((h, residual))
    }

    fn observe_camera_delta(&mut self, measured: Isometry3<f64>, noise: Matrix6<f64>) {
        if let Some((h, residual)) = self.camera_model(measured) {
            self.correct(h, residual, noise, CHI_SQUARED_6D_99);
        }
    }

    pub(crate) fn observe_visual_odometry(
        &mut self,
        sample: VisualOdometer,
        camera: Option<CameraGeometry>,
    ) {
        if sample.time != self.time || self.camera_epoch > sample.epoch {
            return;
        }
        if let (Some((previous_time, old)), Some(new), Some(delta)) =
            (&self.camera_endpoint, &camera, sample.delta)
            && *previous_time == delta.previous_time
            && self.camera_epoch == sample.epoch
            && *previous_time < self.time
        {
            let measured = old.robot_to_camera.inner.cast::<f64>().inverse()
                * delta
                    .current_left_camera_to_previous_left_camera
                    .cast::<f64>()
                * new.robot_to_camera.inner.cast::<f64>();
            self.observe_camera_delta(
                measured,
                Matrix6::identity() * self.parameters.model.visual_odometry_sigma.powi(2),
            );
        }
        if camera.is_some() {
            self.clone_pose(CAMERA)
        } else {
            self.covariance.fixed_rows_mut::<6>(CAMERA).fill(0.);
            self.covariance.fixed_columns_mut::<6>(CAMERA).fill(0.);
        }
        self.camera_endpoint = camera.map(|c| (self.time, c));
        self.camera_epoch = sample.epoch;
    }

    fn mark_model(
        &self,
        pose: &Isometry3<f64>,
        frame: &VisualLocalizationFrame,
        mark: &FieldMarkAssociation,
    ) -> Option<(SMatrix<f64, 2, 6>, Vector2<f64>)> {
        let camera = frame.robot_to_camera.inner.cast::<f64>();
        let robot = pose.inverse_transform_point(&mark.field_point.inner.cast());
        let point = camera * robot;
        let intrinsic = frame.camera_intrinsic;
        if !point.iter().all(|v| v.is_finite())
            || point.z <= self.parameters.visual.min_reprojection_depth
        {
            return None;
        }
        let normalized = point.coords.xy() / point.z;
        let f = intrinsic.focals.cast::<f64>();
        let projection = Matrix2x3::new(f.x, 0., -f.x * normalized.x, 0., f.y, -f.y * normalized.y)
            / point.z
            * camera.rotation.to_rotation_matrix().into_inner();
        let mut j = SMatrix::<f64, 2, 6>::zeros();
        j.fixed_view_mut::<2, 3>(0, 0)
            .copy_from(&(projection * robot.coords.cross_matrix()));
        j.fixed_view_mut::<2, 3>(0, 3).copy_from(&-projection);
        Some((
            j,
            mark.detection.inner.coords.cast::<f64>()
                - f.component_mul(&normalized)
                - intrinsic.optical_center.inner.coords.cast(),
        ))
    }

    /// Initialize planar alignment from an independently fitted field pose. The
    /// image normal equations give both the fit noise and dependence on Local.
    pub fn initialize_alignment(
        &mut self,
        field_pose: linear_algebra::Isometry3<
            coordinate_systems::Robot,
            coordinate_systems::Field,
            f64,
        >,
        frame: &VisualLocalizationFrame,
    ) -> bool {
        if !crate::alignment::valid_visual_frame(frame, &self.parameters.visual) {
            return false;
        }
        let Some(trial) = self.with_alignment(field_pose, frame) else {
            return false;
        };
        *self = trial;
        true
    }

    pub(crate) fn with_alignment(
        &self,
        field_pose: linear_algebra::Isometry3<
            coordinate_systems::Robot,
            coordinate_systems::Field,
            f64,
        >,
        frame: &VisualLocalizationFrame,
    ) -> Option<Self> {
        let field_pose = field_pose.inner;
        let local = self.robot_to_local().inner;
        let yaw = field_pose.rotation.euler_angles().2 - local.rotation.euler_angles().2;
        let xy = field_pose.translation.vector.xy()
            - Rotation2::new(yaw) * local.translation.vector.xy();
        let mut trial = self.clone();
        trial
            .values
            .fixed_rows_mut::<3>(ALIGNMENT)
            .copy_from(&Vector3::new(yaw, xy.x, xy.y));
        trial.aligned = true;
        trial.fit_alignment(frame).then_some(trial)
    }

    fn fit_alignment(&mut self, frame: &VisualLocalizationFrame) -> bool {
        // The global seed also fits height. Hold the actual local height and tilt
        // fixed when fitting the three parameters whose covariance we initialize.
        for iteration in 0..5 {
            let Some((pose, map)) = self.field_pose_map() else {
                return false;
            };
            let mut normal = Matrix3::zeros();
            let mut coupled = SMatrix::<f64, 3, DIM>::zeros();
            let mut gradient = Vector3::zeros();
            let mut squared_error = 0.0;
            for mark in &frame.associations {
                let Some((j, residual)) = self.mark_model(&pose, frame, mark) else {
                    return false;
                };
                if !residual.iter().all(|v| v.is_finite()) {
                    return false;
                }
                let mut h = j * map;
                let a = h.fixed_columns::<3>(ALIGNMENT).into_owned();
                h.fixed_columns_mut::<3>(ALIGNMENT).fill(0.);
                normal += a.transpose() * a;
                coupled += a.transpose() * h;
                gradient += a.transpose() * residual;
                squared_error += residual.norm_squared();
            }
            let Some(factor) = normal.cholesky() else {
                return false;
            };
            let step = factor.solve(&gradient);
            if !step.iter().all(|v| v.is_finite()) {
                return false;
            }
            if iteration < 4 && step.norm_squared() > 1e-12 {
                self.inject_alignment(step);
                continue;
            }
            if squared_error
                > frame.associations.len() as f64 * self.parameters.visual.max_rms_px.powi(2)
            {
                return false;
            }
            let j = -factor.solve(&coupled);
            let cross = j * self.covariance;
            let variance = cross * j.transpose()
                + factor.inverse() * self.parameters.visual_feature_noise_variance;
            self.covariance
                .fixed_rows_mut::<3>(ALIGNMENT)
                .copy_from(&cross);
            self.covariance
                .fixed_columns_mut::<3>(ALIGNMENT)
                .copy_from(&cross.transpose());
            self.covariance
                .fixed_view_mut::<3, 3>(ALIGNMENT, ALIGNMENT)
                .copy_from(&variance);
            return self.finite();
        }
        false
    }

    fn observe_mark(
        &mut self,
        frame: &VisualLocalizationFrame,
        mark: &FieldMarkAssociation,
    ) -> bool {
        let Some((pose, map)) = self.field_pose_map() else {
            return false;
        };
        let Some((j, residual)) = self.mark_model(&pose, frame, mark) else {
            return false;
        };
        let Some(planar) = Self::planar_correction_map(&pose, &map) else {
            return false;
        };
        self.correct_alignment(j * map, residual, planar)
    }

    /// Attempt all correspondences on a copy; callers can apply lifecycle gates
    /// before committing. A rejected mark cannot partially update an exposure.
    pub fn corrected_by_marks(&self, frame: &VisualLocalizationFrame) -> Option<Self> {
        if !crate::alignment::valid_visual_frame(frame, &self.parameters.visual) {
            return None;
        }
        self.corrected_by_validated_marks(frame)
    }

    pub(crate) fn corrected_by_validated_marks(
        &self,
        frame: &VisualLocalizationFrame,
    ) -> Option<Self> {
        let mut trial = self.clone();
        frame
            .associations
            .iter()
            .all(|mark| trial.observe_mark(frame, mark))
            .then_some(trial)
    }

    pub(crate) const DIMENSION: usize = DIM;

    pub(crate) fn set_visual_parameters(&mut self, visual: &crate::parameters::VisualParameters) {
        self.parameters.visual.clone_from(visual);
    }

    pub(crate) fn finite(&self) -> bool {
        self.values
            .iter()
            .chain(self.covariance.iter())
            .all(|x| x.is_finite())
    }

    pub(crate) fn bias(&self) -> crate::ImuBiasEstimate {
        crate::ImuBiasEstimate {
            gyroscope: self.gyroscope_bias(),
            accelerometer: self.accelerometer_bias(),
            covariance: std::array::from_fn(|r| {
                std::array::from_fn(|c| self.covariance[(GYRO_BIAS + r, GYRO_BIAS + c)])
            }),
        }
    }
}
