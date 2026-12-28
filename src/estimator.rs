use crate::{
    Attitude, GRAVITY, Matrix3, Result, Vec3, finite,
    magnetometer::{CompassSettings, MagneticCalibration},
    telemetry::{Estimate, Health, Imu, Observation, State, valid_imu},
};
use nalgebra::{SMatrix, SVector};
use serde::{Deserialize, Serialize};

type Covariance = SMatrix<f32, 15, 15>;
type ErrorState = SVector<f32, 15>;
const INITIAL_SAMPLES: u32 = 50;
const IMU_TIMEOUT_US: u64 = 50_000;
const AID_TIMEOUT_US: u64 = 1_000_000;

#[derive(Default)]
struct Startup {
    count: u32,
    gyro: Vec3,
    acceleration: Vec3,
    gps_sum: Vec3,
    gps_count: u32,
    altitude_sum: f32,
    altitude_count: u32,
    magnetic_sum: Vec3,
    magnetic_count: u32,
}

#[derive(Clone, Copy, Debug)]
pub struct EstimatorSettings {
    pub initial_yaw_rad: Option<f32>,
    pub compass: CompassSettings,
    pub gps_std_m: Vec3,
    pub baro_std_m: f32,
    pub gyro_noise_density: f32,
    pub accel_noise_density: f32,
    pub initial_velocity_std: f32,
    pub initial_tilt_std: f32,
    pub initial_gyro_bias_std: f32,
    pub initial_horizontal_accel_bias_std: f32,
}

impl Default for EstimatorSettings {
    fn default() -> Self {
        Self {
            initial_yaw_rad: Some(0.),
            compass: CompassSettings::default(),
            gps_std_m: Vec3::new(1.5, 1.5, 3.),
            baro_std_m: 0.5,
            gyro_noise_density: 0.003,
            accel_noise_density: 0.045,
            initial_velocity_std: 0.15,
            initial_tilt_std: 0.025,
            initial_gyro_bias_std: 0.002,
            initial_horizontal_accel_bias_std: 0.05,
        }
    }
}

/// Filter settings shared by live processing and recording replay.
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct FilterSettings {
    pub compass: CompassSettings,
    pub noise: Option<FilterNoise>,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct FilterNoise {
    pub gps_std_m: Vec3,
    pub baro_std_m: f32,
    pub gyro_noise_density: f32,
    pub accel_noise_density: f32,
}

impl Default for FilterNoise {
    fn default() -> Self {
        let settings = EstimatorSettings::default();
        Self {
            gps_std_m: settings.gps_std_m,
            baro_std_m: settings.baro_std_m,
            gyro_noise_density: settings.gyro_noise_density,
            accel_noise_density: settings.accel_noise_density,
        }
    }
}

impl FilterSettings {
    pub fn for_simulation() -> Self {
        let mut settings = Self::default();
        settings.compass.calibration = Some(MagneticCalibration::default());
        settings
    }

    pub fn validate(self) -> Result<()> {
        let mut settings = EstimatorSettings {
            compass: self.compass,
            ..EstimatorSettings::default()
        };
        self.apply(&mut settings);
        Estimator::new(settings).map(|_| ())
    }

    pub(crate) fn apply(self, settings: &mut EstimatorSettings) {
        settings.compass = self.compass;
        if let Some(noise) = self.noise {
            settings.gps_std_m = noise.gps_std_m;
            settings.baro_std_m = noise.baro_std_m;
            settings.gyro_noise_density = noise.gyro_noise_density;
            settings.accel_noise_density = noise.accel_noise_density;
        }
    }
}

pub struct Estimator {
    settings: EstimatorSettings,
    state: State,
    covariance: Covariance,
    gyro_bias: Vec3,
    accel_bias: Vec3,
    startup: Option<Startup>,
    gps_std: Vec3,
    baro_std: f32,
    gyro_noise_density: f32,
    accel_noise_density: f32,
    last_frame: Option<u64>,
    last_imu: Option<(u64, Imu)>,
    last_gps: Option<u64>,
    last_baro: Option<u64>,
    last_magnetic_aid: Option<u64>,
}

fn skew(v: Vec3) -> Matrix3<f32> {
    Matrix3::new(0., -v.z, v.y, v.z, 0., -v.x, -v.y, v.x, 0.)
}

impl Estimator {
    pub fn new(settings: EstimatorSettings) -> Result<Self> {
        let EstimatorSettings {
            initial_yaw_rad: initial_yaw,
            compass,
            gps_std_m: gps_std,
            baro_std_m: baro_std,
            gyro_noise_density,
            accel_noise_density,
            initial_velocity_std: velocity_std,
            initial_tilt_std: tilt_std,
            initial_gyro_bias_std: gyro_bias_std,
            initial_horizontal_accel_bias_std: horizontal_bias_std,
        } = settings;
        if initial_yaw.is_some_and(|yaw| !yaw.is_finite())
            || !compass.valid()
            || !gps_std
                .iter()
                .copied()
                .chain([
                    baro_std,
                    gyro_noise_density,
                    accel_noise_density,
                    velocity_std,
                    tilt_std,
                    gyro_bias_std,
                    horizontal_bias_std,
                ])
                .all(|value| value.is_finite() && value > 0.)
        {
            return Err("invalid estimator heading or noise settings".into());
        }
        let mut covariance = Covariance::zeros();
        for (index, std) in [
            gps_std.x,
            gps_std.y,
            gps_std.z,
            velocity_std,
            velocity_std,
            velocity_std,
            tilt_std,
            tilt_std,
            0.08,
            gyro_bias_std,
            gyro_bias_std,
            gyro_bias_std,
            horizontal_bias_std,
            horizontal_bias_std,
            0.05,
        ]
        .into_iter()
        .enumerate()
        {
            covariance[(index, index)] = std * std;
        }
        Ok(Self {
            settings,
            state: State::default(),
            covariance,
            gyro_bias: Vec3::zeros(),
            accel_bias: Vec3::zeros(),
            startup: Some(Startup::default()),
            gps_std,
            baro_std,
            gyro_noise_density,
            accel_noise_density,
            last_frame: None,
            last_imu: None,
            last_gps: None,
            last_baro: None,
            last_magnetic_aid: None,
        })
    }

    pub(crate) fn set_magnetic_field(&mut self, field: crate::magnetometer::MagneticField) {
        self.settings.compass.field = field;
        self.last_magnetic_aid = None;
        if let Some(startup) = &mut self.startup {
            startup.magnetic_sum = Vec3::zeros();
            startup.magnetic_count = 0;
        }
    }

    pub(crate) fn set_magnetic_calibration(&mut self, calibration: MagneticCalibration) {
        self.settings.compass.calibration = Some(calibration);
        self.last_magnetic_aid = None;
        if let Some(startup) = &mut self.startup {
            startup.magnetic_sum = Vec3::zeros();
            startup.magnetic_count = 0;
        }
    }

    pub(crate) fn reinitialize(&mut self) -> Result<()> {
        let mut reset = Self::new(self.settings)?;
        reset.last_frame = self.last_frame;
        *self = reset;
        Ok(())
    }

    pub fn is_initialized(&self) -> bool {
        self.startup.is_none()
    }

    pub(crate) fn clear_gps_aiding(&mut self) {
        self.last_gps = None;
    }

    pub fn step(&mut self, frame: &Observation) -> Result<Option<Estimate>> {
        let t = frame.t_us;
        if self.last_frame.is_some_and(|last| t <= last)
            || frame.imu.is_some_and(|imu| !valid_imu(imu))
            || frame
                .gps_position_m
                .is_some_and(|position| !finite(&position))
            || frame
                .baro_altitude_m
                .is_some_and(|altitude| !altitude.is_finite())
        {
            return Err("invalid or out-of-order estimator observation".into());
        }
        let altitude = frame.baro_altitude_m;
        let compass = self.settings.compass;
        let magnetic = frame
            .imu
            .and_then(|imu| imu.magnetometer_ut)
            .and_then(|raw| compass.corrected(raw));
        if let Some(startup) = &mut self.startup {
            if let Some(imu) = frame.imu {
                let interrupted = self
                    .last_imu
                    .is_some_and(|(last, _)| t.saturating_sub(last) > IMU_TIMEOUT_US);
                let moving =
                    (imu.accel_m_s2.norm() - GRAVITY).abs() > 0.6 || imu.gyro_rad_s.norm() > 0.15;
                if interrupted || moving {
                    *startup = Startup::default();
                }
                if !moving {
                    startup.count += 1;
                    startup.gyro += imu.gyro_rad_s;
                    startup.acceleration += imu.accel_m_s2;
                    if let Some(magnetic) = magnetic {
                        startup.magnetic_sum += magnetic;
                        startup.magnetic_count += 1;
                    }
                }
            }
            if let Some(gps) = frame.gps_position_m {
                startup.gps_count += 1;
                startup.gps_sum += gps;
                self.last_gps = Some(t);
            }
            if let Some(altitude) = altitude {
                startup.altitude_count += 1;
                startup.altitude_sum += altitude;
                self.last_baro = Some(t);
            }
            if startup.count >= INITIAL_SAMPLES && startup.gps_count > 0 {
                let acceleration = startup.acceleration / startup.count as f32;
                let tilt =
                    Attitude::rotation_between(&acceleration, &Vec3::z()).unwrap_or_else(|| {
                        Attitude::from_axis_angle(&Vec3::x_axis(), std::f32::consts::PI)
                    });
                let magnetic_yaw = (startup.magnetic_count > 0)
                    .then(|| startup.magnetic_sum / startup.magnetic_count as f32)
                    .and_then(|mean| compass.heading_error(tilt, mean));
                let rotation = magnetic_yaw.or_else(|| {
                    self.settings
                        .initial_yaw_rad
                        .map(|yaw| yaw - tilt.euler_angles().2)
                });
                if let Some(rotation) = rotation {
                    let initial = self.startup.take().unwrap();
                    self.state.attitude =
                        Attitude::from_axis_angle(&Vec3::z_axis(), rotation) * tilt;
                    if magnetic_yaw.is_some() {
                        self.last_magnetic_aid = Some(t);
                        let up = self.state.attitude.inverse() * Vec3::z();
                        let tilt_variance = self.settings.initial_tilt_std.powi(2);
                        let heading_variance = compass.heading_std_deg.to_radians().powi(2);
                        let attitude_covariance = Matrix3::identity() * tilt_variance
                            + (up * up.transpose()) * (heading_variance - tilt_variance);
                        self.covariance
                            .fixed_view_mut::<3, 3>(6, 6)
                            .copy_from(&attitude_covariance);
                    }
                    self.state.position_m = initial.gps_sum / initial.gps_count as f32;
                    for axis in 0..3 {
                        self.covariance[(axis, axis)] /= initial.gps_count as f32;
                    }
                    if initial.altitude_count > 0 {
                        self.state.position_m.z =
                            initial.altitude_sum / initial.altitude_count as f32;
                        self.covariance[(2, 2)] =
                            self.baro_std.powi(2) / initial.altitude_count as f32;
                    }
                    self.gyro_bias = initial.gyro / initial.count as f32;
                }
            }
        } else {
            if let (Some(previous), Some((sample, imu))) = (self.last_frame, self.last_imu) {
                let valid_end = t.min(sample.saturating_add(IMU_TIMEOUT_US));
                let usable_us = valid_end.saturating_sub(previous);
                if usable_us > 0 {
                    self.propagate(imu, usable_us as f32 * 1e-6);
                }
                let missing = (t - previous - usable_us) as f32 * 1e-6;
                if missing > 0. {
                    self.state.position_m += self.state.velocity_m_s * missing;
                    for axis in 0..3 {
                        self.covariance[(axis, axis)] += missing * missing;
                        self.covariance[(axis + 3, axis + 3)] += missing;
                        self.covariance[(axis + 6, axis + 6)] += 0.05 * missing;
                    }
                }
            }
            if let Some(gps) = frame.gps_position_m {
                let accepted = (0..3)
                    .map(|axis| self.correct_position(axis, gps[axis], self.gps_std[axis]))
                    .fold(false, |any, new| any | new);
                if accepted {
                    self.last_gps = Some(t);
                }
            }
            if let Some(altitude) = altitude
                && self.correct_position(2, altitude, self.baro_std)
            {
                self.last_baro = Some(t);
            }
            if let Some(magnetic) = magnetic
                && let Some(residual) = compass.heading_error(self.state.attitude, magnetic)
            {
                // Fuse heading about world up in the filter's body-frame error coordinates.
                let derivative = self.state.attitude.inverse() * Vec3::z();
                let mut jacobian = ErrorState::zeros();
                jacobian.fixed_rows_mut::<3>(6).copy_from(&derivative);
                let column = self.covariance * jacobian;
                let variance = jacobian.dot(&column) + compass.heading_std_deg.to_radians().powi(2);
                if self.correct_scalar(residual, column, variance) {
                    self.last_magnetic_aid = Some(t);
                }
            }
        }
        self.last_frame = Some(t);
        if let Some(imu) = frame.imu {
            self.last_imu = Some((t, imu));
        }
        if self.startup.is_some() {
            return Ok(None);
        }
        let recent =
            |time: Option<u64>, window| time.is_some_and(|previous| t - previous <= window);
        let health = if !recent(self.last_imu.map(|(t, _)| t), IMU_TIMEOUT_US) {
            Health::Stale
        } else if recent(self.last_gps, AID_TIMEOUT_US) && recent(self.last_baro, AID_TIMEOUT_US) {
            Health::Tracking
        } else {
            Health::Inertial
        };
        if let Some((_, imu)) = self.last_imu {
            self.state.angular_velocity_rad_s = imu.gyro_rad_s - self.gyro_bias;
        }
        let std =
            |index| Vec3::from_fn(|i, _| self.covariance[(index + i, index + i)].max(0.).sqrt());
        let rotation = self.state.attitude.to_rotation_matrix();
        let forward = rotation * Vec3::x();
        let horizontal_length_sq = forward.xy().norm_squared();
        let yaw_std_rad = if horizontal_length_sq < 1e-6 {
            std::f32::consts::PI
        } else {
            let gradient = Vec3::new(-forward.y, forward.x, 0.) / horizontal_length_sq;
            let jacobian = skew(Vec3::x()) * (rotation.inverse() * gradient);
            jacobian
                .dot(&(self.covariance.fixed_view::<3, 3>(6, 6) * jacobian))
                .max(0.)
                .sqrt()
        };
        Ok(Some(Estimate {
            state: self.state,
            position_std_m: std(0),
            velocity_std_m_s: std(3),
            attitude_error_std_rad: std(6),
            yaw_std_rad,
            gyro_bias_rad_s: self.gyro_bias,
            accel_bias_m_s2: self.accel_bias,
            health,
            magnetic_heading_aiding: recent(self.last_magnetic_aid, AID_TIMEOUT_US),
        }))
    }

    fn propagate(&mut self, imu: Imu, dt: f32) {
        let omega = imu.gyro_rad_s - self.gyro_bias;
        let specific_force = imu.accel_m_s2 - self.accel_bias;
        let mid_attitude = self.state.attitude * Attitude::from_scaled_axis(omega * (dt / 2.));
        let world_acceleration = mid_attitude * specific_force - GRAVITY * Vec3::z();
        self.state.position_m += self.state.velocity_m_s * dt + world_acceleration * (dt * dt / 2.);
        self.state.velocity_m_s += world_acceleration * dt;
        self.state.attitude *= Attitude::from_scaled_axis(omega * dt);
        self.state.attitude.renormalize();

        // Error ordering is position, velocity, local attitude, gyro bias, accelerometer bias.
        let rotation = mid_attitude.to_rotation_matrix().into_inner();
        let attitude_to_velocity = -rotation * skew(specific_force);
        let mut transition = Covariance::identity();
        transition
            .fixed_view_mut::<3, 3>(0, 3)
            .copy_from(&(Matrix3::identity() * dt));
        transition
            .fixed_view_mut::<3, 3>(0, 6)
            .copy_from(&(attitude_to_velocity * (dt * dt / 2.)));
        transition
            .fixed_view_mut::<3, 3>(0, 12)
            .copy_from(&(-rotation * (dt * dt / 2.)));
        transition
            .fixed_view_mut::<3, 3>(3, 6)
            .copy_from(&(attitude_to_velocity * dt));
        transition
            .fixed_view_mut::<3, 3>(3, 12)
            .copy_from(&(-rotation * dt));
        transition
            .fixed_view_mut::<3, 3>(6, 6)
            .copy_from(&(Matrix3::identity() - skew(omega) * dt));
        transition
            .fixed_view_mut::<3, 3>(6, 9)
            .copy_from(&(-Matrix3::identity() * dt));
        self.covariance = transition * self.covariance * transition.transpose();
        let accel_var = self.accel_noise_density.powi(2);
        for axis in 0..3 {
            self.covariance[(axis, axis)] += accel_var * dt.powi(3) / 3.;
            self.covariance[(axis, axis + 3)] += accel_var * dt * dt / 2.;
            self.covariance[(axis + 3, axis)] += accel_var * dt * dt / 2.;
            self.covariance[(axis + 3, axis + 3)] += accel_var * dt;
            self.covariance[(axis + 6, axis + 6)] += self.gyro_noise_density.powi(2) * dt;
            self.covariance[(axis + 9, axis + 9)] += 0.00015_f32.powi(2) * dt;
            self.covariance[(axis + 12, axis + 12)] += 0.003_f32.powi(2) * dt;
        }
    }

    fn correct_position(&mut self, axis: usize, measurement: f32, std: f32) -> bool {
        let residual = measurement - self.state.position_m[axis];
        let variance = self.covariance[(axis, axis)] + std.powi(2);
        let column = self.covariance.column(axis).into_owned();
        self.correct_scalar(residual, column, variance)
    }

    fn correct_scalar(&mut self, residual: f32, column: ErrorState, variance: f32) -> bool {
        if residual.powi(2) > 36. * variance {
            return false;
        }
        let correction: ErrorState = column * (residual / variance);
        self.covariance -= (column * column.transpose()) / variance;
        self.state.position_m += correction.fixed_rows::<3>(0);
        self.state.velocity_m_s += correction.fixed_rows::<3>(3);
        let angle = correction.fixed_rows::<3>(6).into_owned();
        self.state.attitude *= Attitude::from_scaled_axis(angle);
        self.state.attitude.renormalize();
        self.gyro_bias += correction.fixed_rows::<3>(9);
        self.accel_bias += correction.fixed_rows::<3>(12);
        let mut reset = Covariance::identity();
        reset
            .fixed_view_mut::<3, 3>(6, 6)
            .copy_from(&(Matrix3::identity() - 0.5 * skew(angle)));
        self.covariance = reset * self.covariance * reset.transpose();
        self.covariance = (self.covariance + self.covariance.transpose()) * 0.5;
        true
    }
}
