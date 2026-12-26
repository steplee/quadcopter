use crate::{Attitude, Vec3, finite};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq)]
pub struct Imu {
    pub gyro_rad_s: Vec3,
    pub accel_m_s2: Vec3,
    /// A fresh raw body-FLU magnetometer sample, in microtesla.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub magnetometer_ut: Option<Vec3>,
}

#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize, PartialEq)]
pub struct State {
    pub position_m: Vec3,
    pub velocity_m_s: Vec3,
    pub attitude: Attitude,
    pub angular_velocity_rad_s: Vec3,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq)]
pub struct Setpoint {
    pub position_m: Vec3,
    pub yaw_rad: f32,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Health {
    Initializing,
    Tracking,
    Inertial,
    Stale,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq)]
pub struct Estimate {
    pub state: State,
    pub position_std_m: Vec3,
    pub velocity_std_m_s: Vec3,
    pub attitude_error_std_rad: Vec3,
    pub yaw_std_rad: f32,
    pub gyro_bias_rad_s: Vec3,
    pub accel_bias_m_s2: Vec3,
    pub health: Health,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub magnetic_heading_aiding: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FlightStatus {
    Off { launch_epoch: u64, ready: bool },
    LaunchPending,
    Flying,
    Landing,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq)]
pub struct Control {
    pub rotor_thrust_fraction: [f32; 4],
    pub saturated: bool,
}

pub(crate) fn valid_imu(imu: Imu) -> bool {
    finite(&imu.gyro_rad_s)
        && finite(&imu.accel_m_s2)
        && imu.magnetometer_ut.is_none_or(|sample| finite(&sample))
}

pub fn valid_state(state: State) -> bool {
    finite(&state.position_m)
        && finite(&state.velocity_m_s)
        && finite(&state.angular_velocity_rad_s)
        && (state.attitude.as_ref().norm_squared() - 1.).abs() < 1e-6
}

/// Sensor measurements in physical units and local ENU coordinates.
#[derive(Clone, Copy, Debug, Default)]
pub struct Observation {
    pub t_us: u64,
    pub imu: Option<Imu>,
    pub gps_position_m: Option<Vec3>,
    pub baro_altitude_m: Option<f32>,
}
