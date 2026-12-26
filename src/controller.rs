use crate::{
    Attitude, GRAVITY, Matrix3, Result, Vec3,
    airframe::Airframe,
    finite,
    telemetry::{Control, Estimate, Health, Setpoint, valid_state},
};
use nalgebra::{Matrix4, Rotation3, Vector4};

// The allocation solve can round a feasible command just past an endpoint.
const FRACTION_TOLERANCE: f32 = 8. * f32::EPSILON;

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct ControllerSettings {
    pub position_p: Vec3,
    pub velocity_d: Vec3,
    pub position_i: Vec3,
    pub attitude_p: Vec3,
    pub body_rate_p: Vec3,
    /// Maximum horizontal target speed in metres per second.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_ground_speed_m_s: Option<f32>,
    pub max_tilt_deg: f32,
    pub max_rate_rad_s: f32,
    pub acceleration_time_constant_s: f32,
}

impl Default for ControllerSettings {
    fn default() -> Self {
        Self {
            position_p: Vec3::new(0.63, 0.63, 2.15),
            velocity_d: Vec3::new(1.45, 1.45, 2.55),
            position_i: Vec3::new(0.025, 0.025, 0.34),
            attitude_p: Vec3::new(4.2, 4.2, 2.7),
            body_rate_p: Vec3::new(9., 9., 6.5),
            max_ground_speed_m_s: None,
            max_tilt_deg: 0.32_f32.to_degrees(),
            max_rate_rad_s: 2.,
            acceleration_time_constant_s: 0.16,
        }
    }
}

impl ControllerSettings {
    pub fn validate(&self) -> Result<()> {
        let gains = [
            self.position_p,
            self.velocity_d,
            self.position_i,
            self.attitude_p,
            self.body_rate_p,
        ];
        if gains
            .iter()
            .any(|g| !g.iter().all(|&v| v.is_finite() && v >= 0.))
            || self.max_ground_speed_m_s.is_some_and(|speed| {
                !speed.is_finite()
                    || speed <= 0.
                    || self.velocity_d.x <= 0.
                    || self.velocity_d.y <= 0.
            })
            || !(0. ..90.).contains(&self.max_tilt_deg)
            || !self.max_rate_rad_s.is_finite()
            || self.max_rate_rad_s <= 0.
            || !self.acceleration_time_constant_s.is_finite()
            || self.acceleration_time_constant_s < 0.
        {
            return Err("invalid controller gains, limits, or smoothing time".into());
        }
        Ok(())
    }
}

pub struct Controller {
    airframe: Airframe,
    settings: ControllerSettings,
    allocation: Matrix4<f32>,
    inverse_allocation: Matrix4<f32>,
    position_integral: Vec3,
    acceleration_request: Vec3,
    previous_us: Option<u64>,
}

impl Controller {
    pub fn new(airframe: Airframe) -> Result<Self> {
        Self::with_settings(airframe, ControllerSettings::default())
    }

    pub fn with_settings(airframe: Airframe, settings: ControllerSettings) -> Result<Self> {
        airframe.validate()?;
        settings.validate()?;
        let allocation = Matrix4::from_fn(|row, index| {
            let max_thrust = airframe.motors[index].max_thrust_n;
            if row == 0 {
                max_thrust
            } else {
                max_thrust * airframe.torque_per_newton(index)[row - 1]
            }
        });
        let inverse_allocation = allocation
            .try_inverse()
            .ok_or("motor layout cannot allocate all four control axes")?;
        Ok(Self {
            airframe,
            settings,
            allocation,
            inverse_allocation,
            position_integral: Vec3::zeros(),
            acceleration_request: GRAVITY * Vec3::z(),
            previous_us: None,
        })
    }

    pub(crate) fn reset_guidance(&mut self) {
        self.position_integral = Vec3::zeros();
        self.acceleration_request = GRAVITY * Vec3::z();
    }

    pub fn hover_trim(&self) -> Result<[f32; 4]> {
        let fractions =
            self.inverse_allocation * Vector4::new(self.airframe.mass_kg * GRAVITY, 0., 0., 0.);
        if !fractions
            .iter()
            .all(|v| (-FRACTION_TOLERANCE..=1. + FRACTION_TOLERANCE).contains(v))
        {
            return Err("the airframe cannot produce a level hover within rotor limits".into());
        }
        Ok(fractions.map(|v| v.clamp(0., 1.)).into())
    }

    pub fn step(
        &mut self,
        t_us: u64,
        estimate: Option<&Estimate>,
        setpoint: Option<&Setpoint>,
    ) -> Result<Option<Control>> {
        if self.previous_us.is_some_and(|previous| t_us <= previous) {
            return Err("controller timestamps must increase".into());
        }
        if estimate.is_some_and(|v| !valid_state(v.state))
            || setpoint.is_some_and(|v| !finite(&v.position_m) || !v.yaw_rad.is_finite())
        {
            return Err("invalid controller input".into());
        }
        let dt = self
            .previous_us
            .replace(t_us)
            .map_or(0., |previous| ((t_us - previous) as f32 * 1e-6).min(0.05));
        let (Some(estimate), Some(setpoint)) = (estimate, setpoint) else {
            self.reset_guidance();
            return Ok(None);
        };
        if !matches!(estimate.health, Health::Tracking | Health::Inertial) {
            self.reset_guidance();
            return Ok(None);
        }
        let state = estimate.state;
        let position_error = setpoint.position_m - state.position_m;
        let integral = (self.position_integral + position_error * dt).map(|v| v.clamp(-1.5, 1.5));
        let position_drive = self.settings.position_p.component_mul(&position_error);
        let integral_drive = self.settings.position_i.component_mul(&integral);
        let mut acceleration = position_drive
            - self.settings.velocity_d.component_mul(&state.velocity_m_s)
            + integral_drive;
        let mut speed_limited = false;
        if let Some(limit) = self.settings.max_ground_speed_m_s {
            let damping = self.settings.velocity_d.xy();
            let drive = position_drive.xy() + integral_drive.xy();
            let mut target_velocity = drive.component_div(&damping);
            let speed = target_velocity.norm();
            if speed > limit {
                target_velocity *= limit / speed;
                speed_limited = true;
            }
            let correction = damping.component_mul(&(target_velocity - state.velocity_m_s.xy()));
            acceleration.fixed_rows_mut::<2>(0).copy_from(&correction);
        }
        let raw_vertical = acceleration.z + GRAVITY;
        acceleration.z = raw_vertical.clamp(GRAVITY * 0.25, GRAVITY * 1.55);
        let vertical_limited = raw_vertical != acceleration.z;
        let horizontal = acceleration.xy().norm();
        let limit = acceleration.z * self.settings.max_tilt_deg.to_radians().tan();
        if horizontal > limit {
            acceleration.x *= limit / horizontal;
            acceleration.y *= limit / horizontal;
        }

        // Filter the acceleration request before converting it into tilt and collective.
        let time_constant = self.settings.acceleration_time_constant_s;
        let blend = if time_constant == 0. {
            1.
        } else {
            -(-dt / time_constant).exp_m1()
        };
        self.acceleration_request += (acceleration - self.acceleration_request) * blend;

        let z_axis = self.acceleration_request.normalize();
        let heading = Vec3::new(setpoint.yaw_rad.cos(), setpoint.yaw_rad.sin(), 0.);
        let y_axis = z_axis.cross(&heading).normalize();
        let desired = Attitude::from_rotation_matrix(&Rotation3::from_matrix_unchecked(
            Matrix3::from_columns(&[y_axis.cross(&z_axis), y_axis, z_axis]),
        ));
        let body_error = (state.attitude.inverse() * desired).scaled_axis();
        let rates = self
            .settings
            .attitude_p
            .component_mul(&body_error)
            .map(|v| v.clamp(-self.settings.max_rate_rad_s, self.settings.max_rate_rad_s));
        let omega = state.angular_velocity_rad_s;
        let target_alpha = self.settings.body_rate_p.component_mul(&(rates - omega));
        let inertia = self.airframe.inertia_kg_m2;
        let torque = inertia * target_alpha + omega.cross(&(inertia * omega));
        let thrust = (self.airframe.mass_kg
            * self.acceleration_request.dot(&(state.attitude * Vec3::z())))
        .max(0.);
        let target = Vector4::new(thrust, torque.x, torque.y, torque.z);
        let free = self.inverse_allocation * target;
        let allocation_limited = !free.iter().all(|x| (0. ..=1.).contains(x));
        let bounded = if allocation_limited {
            self.allocate_bounded(target)
        } else {
            free
        };
        let saturated = allocation_limited || horizontal > limit || vertical_limited;
        if !saturated {
            self.position_integral.z = integral.z;
            if !speed_limited {
                self.position_integral
                    .fixed_rows_mut::<2>(0)
                    .copy_from(&integral.xy());
            }
        }
        Ok(Some(Control {
            rotor_thrust_fraction: bounded.into(),
            saturated,
        }))
    }

    fn allocate_bounded(&self, target: Vector4<f32>) -> Vector4<f32> {
        // Enumerate free, minimum and maximum states for each of the four motors.
        // Collective, roll and pitch get higher priority than yaw.
        let weights = Matrix4::from_diagonal(&Vector4::new(1., 6., 6., 1.8));
        let allocation = weights * self.allocation;
        let target = weights * target;
        let mut best = Vector4::zeros();
        let mut best_cost = f32::INFINITY;
        for combination in 1..81 {
            let mut status = combination;
            let mut fixed = Vector4::zeros();
            let mut free_columns = allocation;
            let mut free = [false; 4];
            for i in 0..4 {
                free[i] = status % 3 == 0;
                if !free[i] {
                    fixed[i] = f32::from(status % 3 == 2);
                    free_columns.column_mut(i).fill(0.);
                }
                status /= 3;
            }
            let mut normal = free_columns.transpose() * free_columns;
            for i in 0..4 {
                if !free[i] {
                    normal[(i, i)] = 1.;
                }
            }
            let Some(solver) = normal.cholesky() else {
                continue;
            };
            let candidate =
                fixed + solver.solve(&(free_columns.transpose() * (target - allocation * fixed)));
            if !candidate
                .iter()
                .all(|v| (-FRACTION_TOLERANCE..=1. + FRACTION_TOLERANCE).contains(v))
            {
                continue;
            }
            let candidate = candidate.map(|v| v.clamp(0., 1.));
            let cost = (allocation * candidate - target).norm_squared();
            if cost < best_cost {
                best = candidate;
                best_cost = cost;
            }
        }
        best
    }
}
