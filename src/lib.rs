pub mod airframe;
pub mod controller;
pub mod estimator;
pub mod flight;
pub mod geodesy;
mod geofence;
pub mod landing_navigation;
pub mod link;
pub mod magnetometer;
pub mod mission;
pub mod mission_file;
pub mod pipeline;
pub mod pwm;
pub mod recording;
pub mod runtime;
pub mod sim;
pub mod telemetry;
pub mod wind;
pub mod wmm;

pub use nalgebra::{Matrix3, UnitQuaternion, Vector3};
pub type Vec3 = Vector3<f32>;
pub type Attitude = UnitQuaternion<f32>;
pub type Result<T> = std::result::Result<T, Box<dyn std::error::Error + Send + Sync>>;
pub const GRAVITY: f32 = 9.80665;
pub const STEP_US: u64 = 2_000;
pub const FRAME_US: u64 = 10_000;

pub fn finite(v: &Vec3) -> bool {
    v.iter().all(|value| value.is_finite())
}
