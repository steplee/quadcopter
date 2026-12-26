use crate::wind::WindSettings;
use crate::{
    FRAME_US, GRAVITY, Matrix3, Result, STEP_US, Vec3,
    airframe::Airframe,
    finite,
    magnetometer::MagneticField,
    recording::{
        Frame, Imu, PRESSURE_SCALE_HEIGHT_M, REFERENCE_PRESSURE_PA, State, Truth, valid_state,
    },
};
use rand::{Rng, SeedableRng};
use rand_chacha::ChaCha8Rng;
use rand_distr::{Distribution, StandardNormal};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct ImuErrors {
    pub bias: Vec3,
    pub noise_std: f32,
    pub resolution: f32,
    pub limit: f32,
}
impl ImuErrors {
    fn validate(self) -> bool {
        finite(&self.bias)
            && [self.noise_std, self.resolution]
                .iter()
                .all(|&x| x.is_finite() && x >= 0.)
            && self.limit.is_finite()
            && self.limit > 0.
    }
    fn observe(self, value: Vec3, rng: &mut ChaCha8Rng) -> Vec3 {
        (value + self.bias).map(|value| {
            let noisy = value + noise(rng, self.noise_std);
            let rounded = if self.resolution > 0. {
                (noisy / self.resolution).round() * self.resolution
            } else {
                noisy
            };
            rounded.clamp(-self.limit, self.limit)
        })
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct MagnetometerSim {
    pub field: MagneticField,
    pub noise_std_ut: f32,
    pub offset_ut: Vec3,
    pub gain: Vec3,
}

impl Default for MagnetometerSim {
    fn default() -> Self {
        Self {
            field: MagneticField::default(),
            noise_std_ut: 0.2,
            offset_ut: Vec3::zeros(),
            gain: Vec3::repeat(1.),
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct SimConfig {
    pub seed: u64,
    #[serde(default)]
    pub wind: WindSettings,
    pub gyro: ImuErrors,
    pub accelerometer: ImuErrors,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub magnetometer: Option<MagnetometerSim>,
    /// Per-axis standard deviation of Gaussian GPS noise, in metres.
    pub gps_std_m: Vec3,
    /// Per-axis half-width of independent uniform GPS noise, in metres.
    #[serde(default)]
    pub gps_uniform_half_width_m: Vec3,
    pub pressure_std_pa: f32,
    pub reference_pressure_pa: f32,
}

impl Default for SimConfig {
    fn default() -> Self {
        Self {
            seed: 7,
            wind: WindSettings::default(),
            gyro: ImuErrors {
                bias: Vec3::new(0.0008, -0.0006, 0.001),
                noise_std: 0.0015,
                resolution: 0.0001,
                limit: 35.,
            },
            accelerometer: ImuErrors {
                bias: Vec3::new(0.01, -0.01, 0.025),
                noise_std: 0.035,
                resolution: 0.001,
                limit: 160.,
            },
            magnetometer: Some(MagnetometerSim::default()),
            gps_std_m: Vec3::new(0.10, 0.10, 0.30),
            gps_uniform_half_width_m: Vec3::zeros(),
            pressure_std_pa: 1.0,
            reference_pressure_pa: REFERENCE_PRESSURE_PA,
        }
    }
}

impl SimConfig {
    pub fn gps_combined_std_m(&self) -> Vec3 {
        self.gps_std_m
            .zip_map(&self.gps_uniform_half_width_m, |sigma, half_width| {
                sigma.hypot(half_width / 3_f32.sqrt())
            })
    }

    pub fn validate(&self) -> Result<()> {
        self.wind.validate()?;
        if !self.gyro.validate()
            || !self.accelerometer.validate()
            || self.magnetometer.is_some_and(|mag| {
                !mag.field.valid()
                    || !mag.noise_std_ut.is_finite()
                    || mag.noise_std_ut < 0.
                    || !finite(&mag.offset_ut)
                    || !mag.gain.iter().all(|&gain| gain.is_finite() && gain > 0.)
            })
            || !self
                .gps_std_m
                .iter()
                .chain(self.gps_uniform_half_width_m.iter())
                .all(|&x| x.is_finite() && x >= 0.)
            || !self.pressure_std_pa.is_finite()
            || self.pressure_std_pa < 0.
            || !self.reference_pressure_pa.is_finite()
            || self.reference_pressure_pa <= 0.
        {
            return Err("invalid simulator sensor configuration".into());
        }
        Ok(())
    }
}

fn noise(rng: &mut ChaCha8Rng, sigma: f32) -> f32 {
    let draw: f32 = StandardNormal.sample(rng);
    draw * sigma
}

pub struct Simulator {
    airframe: Airframe,
    inverse_inertia: Matrix3<f32>,
    config: SimConfig,
    rng: ChaCha8Rng,
    gps_uniform_rng: ChaCha8Rng,
    magnetometer_rng: ChaCha8Rng,
    state: State,
    t_us: u64,
    ground_plane: bool,
    contact_since_observation: bool,
    specific_force: Vec3,
    wind_velocity_m_s: Option<Vec3>,
}

impl Simulator {
    pub fn new(
        airframe: Airframe,
        state: State,
        config: SimConfig,
        rotors: [f32; 4],
    ) -> Result<Self> {
        airframe.validate()?;
        config.validate()?;
        if !valid_state(state) {
            return Err("invalid initial state".into());
        }
        let inverse_inertia = airframe
            .inertia_kg_m2
            .cholesky()
            .ok_or("invalid inertia")?
            .inverse();
        let thrust_n = Self::wrench(&airframe, rotors)?.0;
        let specific_force = Vec3::z() * (thrust_n / airframe.mass_kg);
        let wind_velocity_m_s = config
            .wind
            .enabled()
            .then(|| config.wind.velocity_at(config.seed, 0., state.position_m));
        let specific_force = specific_force
            + state.attitude.inverse()
                * wind_velocity_m_s.map_or(Vec3::zeros(), |wind| {
                    let relative = wind - state.velocity_m_s;
                    relative
                        * (config.wind.drag_coefficient_kg_m * relative.norm() / airframe.mass_kg)
                });
        let rng = ChaCha8Rng::seed_from_u64(config.seed);
        let mut gps_uniform_rng = rng.clone();
        // Independent draws preserve the seeded Gaussian and other sensor samples.
        gps_uniform_rng.set_stream(1);
        let mut magnetometer_rng = rng.clone();
        magnetometer_rng.set_stream(2);
        Ok(Self {
            rng,
            gps_uniform_rng,
            magnetometer_rng,
            airframe,
            inverse_inertia,
            config,
            state,
            t_us: 0,
            ground_plane: false,
            contact_since_observation: false,
            specific_force,
            wind_velocity_m_s,
        })
    }

    /// Enable an inelastic, no-slip ground plane at local altitude zero.
    pub fn with_ground_plane(mut self) -> Result<Self> {
        if self.state.position_m.z < 0. {
            return Err("initial vehicle position is below the ground plane".into());
        }
        self.ground_plane = true;
        self.contact_since_observation = self.state.position_m.z == 0.;
        if self.state.position_m.z == 0.
            && self.state.velocity_m_s == Vec3::zeros()
            && (self.state.attitude * self.specific_force).z <= GRAVITY
        {
            self.specific_force = self.state.attitude.inverse() * Vec3::z() * GRAVITY;
        }
        Ok(self)
    }

    fn wrench(airframe: &Airframe, rotors: [f32; 4]) -> Result<(f32, Vec3)> {
        if !rotors.iter().all(|r| (0. ..=1.).contains(r)) {
            return Err("rotor fraction outside [0, 1]".into());
        }
        let mut thrust_n = 0.;
        let mut torque = Vec3::zeros();
        for (i, rotor) in rotors.into_iter().enumerate() {
            let thrust = rotor * airframe.motors[i].max_thrust_n;
            thrust_n += thrust;
            torque += airframe.torque_per_newton(i) * thrust;
        }
        Ok((thrust_n, torque))
    }

    pub fn step(&mut self, rotors: [f32; 4]) -> Result<Option<Frame>> {
        let (thrust_n, torque) = Self::wrench(&self.airframe, rotors)?;
        let dt = STEP_US as f32 * 1e-6;
        let alpha = |omega: Vec3| {
            self.inverse_inertia * (torque - omega.cross(&(self.airframe.inertia_kg_m2 * omega)))
        };
        let omega = self.state.angular_velocity_rad_s;
        let mid_omega = omega + alpha(omega) * (dt / 2.);
        let midpoint =
            self.state.attitude * crate::Attitude::from_scaled_axis(mid_omega * (dt / 2.));
        let rotor_accel = Vec3::z() * (thrust_n / self.airframe.mass_kg);
        self.wind_velocity_m_s = self.config.wind.enabled().then(|| {
            self.config.wind.velocity_at(
                self.config.seed,
                (self.t_us + STEP_US) as f64 * 1e-6,
                self.state.position_m,
            )
        });
        let wind_accel = self.wind_velocity_m_s.map_or(Vec3::zeros(), |wind| {
            let relative = wind - self.state.velocity_m_s;
            relative
                * (self.config.wind.drag_coefficient_kg_m * relative.norm() / self.airframe.mass_kg)
        });
        let acceleration = midpoint * rotor_accel + wind_accel - Vec3::z() * GRAVITY;
        let initial_velocity = self.state.velocity_m_s;
        self.state.position_m += self.state.velocity_m_s * dt + acceleration * (0.5 * dt * dt);
        self.state.velocity_m_s += acceleration * dt;
        self.state.angular_velocity_rad_s += alpha(mid_omega) * dt;
        self.state.attitude *= crate::Attitude::from_scaled_axis(mid_omega * dt);
        self.state.attitude.renormalize();
        self.t_us += STEP_US;
        self.specific_force = rotor_accel + self.state.attitude.inverse() * wind_accel;
        if self.ground_plane && self.state.position_m.z <= 0. {
            self.contact_since_observation = true;
            self.state.position_m.z = 0.;
            self.state.velocity_m_s = Vec3::zeros();
            self.state.angular_velocity_rad_s = Vec3::zeros();
            let (_, _, yaw) = self.state.attitude.euler_angles();
            self.state.attitude = crate::Attitude::from_axis_angle(&Vec3::z_axis(), yaw);
            self.specific_force =
                self.state.attitude.inverse() * (Vec3::z() * GRAVITY - initial_velocity / dt);
        }
        Ok(self.t_us.is_multiple_of(FRAME_US).then(|| {
            let frame = self.observe();
            // Touchdown can happen and end between two 100 Hz observations.
            self.contact_since_observation = false;
            frame
        }))
    }

    pub fn initial_frame(&mut self) -> Result<Frame> {
        if self.t_us != 0 {
            return Err("initial frame must precede physics steps".into());
        }
        // Keep time-zero sampling idempotent.
        self.rng.set_word_pos(0);
        self.gps_uniform_rng.set_word_pos(0);
        self.magnetometer_rng.set_word_pos(0);
        Ok(self.observe())
    }

    fn observe(&mut self) -> Frame {
        let ideal_magnetic = self
            .config
            .magnetometer
            .map(|mag| self.state.attitude.inverse() * mag.field.enu_ut());
        let ideal = Imu {
            magnetometer_ut: ideal_magnetic,
            gyro_rad_s: self.state.angular_velocity_rad_s,
            accel_m_s2: self.specific_force,
        };
        let magnetic = if self.t_us.is_multiple_of(40_000) {
            self.config
                .magnetometer
                .zip(ideal_magnetic)
                .map(|(mag, truth)| {
                    let error =
                        Vec3::from_fn(|_, _| noise(&mut self.magnetometer_rng, mag.noise_std_ut));
                    truth.component_mul(&mag.gain) + mag.offset_ut + error
                })
        } else {
            None
        };
        let imu = Imu {
            magnetometer_ut: magnetic,
            gyro_rad_s: self.config.gyro.observe(ideal.gyro_rad_s, &mut self.rng),
            accel_m_s2: self
                .config
                .accelerometer
                .observe(ideal.accel_m_s2, &mut self.rng),
        };
        let gps_position_m = self.t_us.is_multiple_of(200_000).then(|| {
            let gaussian = self.config.gps_std_m.map(|s| noise(&mut self.rng, s));
            let uniform = self
                .config
                .gps_uniform_half_width_m
                .map(|width| width * self.gps_uniform_rng.random_range(-1. ..1.));
            self.state.position_m + gaussian + uniform
        });
        let pressure_pa = self.t_us.is_multiple_of(40_000).then(|| {
            let ideal = self.config.reference_pressure_pa
                * (-self.state.position_m.z / PRESSURE_SCALE_HEIGHT_M).exp();
            (ideal + noise(&mut self.rng, self.config.pressure_std_pa)).max(1.)
        });
        Frame {
            t_us: self.t_us,
            imu: Some(imu),
            gps_position_m,
            pressure_pa,
            truth: Some(Truth {
                state: self.state,
                imu: ideal,
                wind_velocity_m_s: self.wind_velocity_m_s,
                ground_contact: self.contact_since_observation,
            }),
            ..Frame::default()
        }
    }
}
