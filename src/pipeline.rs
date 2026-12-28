use crate::{
    FRAME_US, Result,
    controller::Controller,
    estimator::{Estimator, EstimatorSettings},
    landing_navigation::LandingNavigation,
    mission::LandingReason,
    recording::{Frame, Header, PRESSURE_SCALE_HEIGHT_M},
    telemetry::{Control, Estimate, Observation, Setpoint},
};

pub struct Pipeline {
    estimator: Estimator,
    landing_navigation: LandingNavigation,
    last_landing_reason: Option<LandingReason>,
    reference_pressure_pa: f32,
    controller: Option<Controller>,
    setpoint: Option<Setpoint>,
    next_control_us: Option<u64>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Output {
    pub estimate: Option<Estimate>,
    /// Present only when a control tick runs and the controller has enough inputs.
    pub control: Option<Control>,
    pub control_tick: bool,
    pub motors_inhibited: bool,
}

impl Pipeline {
    pub fn new(header: &Header, enable_control: bool) -> Result<Self> {
        header.validate()?;
        let mut settings = EstimatorSettings {
            initial_yaw_rad: header.initial_yaw_rad,
            ..EstimatorSettings::default()
        };
        if let Some(sim) = &header.simulation {
            settings.gps_std_m = sim.gps_combined_std_m().map(|x| x.max(0.03));
            settings.baro_std_m = (PRESSURE_SCALE_HEIGHT_M * sim.pressure_std_pa
                / header.reference_pressure_pa)
                .max(0.03);
            settings.gyro_noise_density = (sim.gyro.noise_std * 0.1).max(0.0001);
            settings.accel_noise_density = (sim.accelerometer.noise_std * 0.1).max(0.002);
            settings.initial_velocity_std = 0.025;
            settings.initial_tilt_std = 0.006;
            settings.initial_gyro_bias_std = 0.00035;
            settings.initial_horizontal_accel_bias_std = 0.02;
        }
        if let Some(filter) = header.filter {
            filter.apply(&mut settings);
        }
        if let Some(sample) = header.wmm_sample {
            settings.compass.field = sample.field();
        }
        Ok(Self {
            estimator: Estimator::new(settings)?,
            landing_navigation: LandingNavigation::default(),
            last_landing_reason: None,
            reference_pressure_pa: header.reference_pressure_pa,
            controller: if enable_control {
                Some(Controller::with_settings(
                    header.airframe.clone(),
                    header.controller.clone().unwrap_or_default(),
                )?)
            } else {
                None
            },
            setpoint: None,
            next_control_us: None,
        })
    }

    /// Reprocess a frame using its recorded setpoint and actuator inhibit.
    pub fn step(&mut self, frame: &Frame) -> Result<Output> {
        let estimate = self.estimate(frame)?;
        self.control(frame, estimate)
    }

    pub fn landing_navigation(&self) -> &LandingNavigation {
        &self.landing_navigation
    }

    pub fn estimator_ready(&self) -> bool {
        self.estimator.is_initialized()
    }

    /// Read sensors before the caller selects the command for this timestamp.
    pub fn estimate(&mut self, frame: &Frame) -> Result<Option<Estimate>> {
        frame.validate(None)?;
        let observation = Observation {
            t_us: frame.t_us,
            imu: frame.imu,
            gps_position_m: frame.gps_position_m,
            baro_altitude_m: frame.pressure_pa.map(|pressure| {
                let ratio = f64::from(pressure) / f64::from(self.reference_pressure_pa);
                -PRESSURE_SCALE_HEIGHT_M * ratio.ln() as f32
            }),
        };
        if let Some(sample) = frame.wmm_sample {
            self.estimator.set_magnetic_field(sample.field());
        }
        if let Some(calibration) = frame.magnetic_calibration {
            self.estimator.set_magnetic_calibration(calibration);
        }
        if frame.estimator_reset {
            self.estimator.reinitialize()?;
        }
        let mut filter_input = observation;
        if frame.gps_fusion_disabled {
            self.estimator.clear_gps_aiding();
            filter_input.gps_position_m = None;
        }
        let estimate = self.estimator.step(&filter_input)?;
        self.landing_navigation.observe(&observation);
        Ok(estimate)
    }

    /// Apply a recorded or freshly planned setpoint to this tick's estimate.
    pub fn control(&mut self, frame: &Frame, estimate: Option<Estimate>) -> Result<Output> {
        if let Some(setpoint) = frame.setpoint {
            self.setpoint = Some(setpoint);
        }
        let mut output = Output {
            estimate,
            motors_inhibited: frame.motors_inhibited,
            ..Output::default()
        };
        if let Some(controller) = &mut self.controller
            && self.next_control_us.is_none_or(|next| frame.t_us >= next)
        {
            if frame.landing_reason != self.last_landing_reason {
                controller.reset_guidance();
                self.last_landing_reason = frame.landing_reason;
            }
            let wait = FRAME_US - frame.t_us % FRAME_US;
            self.next_control_us = Some(frame.t_us.saturating_add(wait));
            output.control_tick = true;
            output.control = if frame.motors_inhibited {
                controller.step(frame.t_us, None, None)?;
                Some(Control {
                    rotor_thrust_fraction: [0.; 4],
                    saturated: false,
                })
            } else {
                let feedback = match (frame.landing_reason, estimate, self.setpoint) {
                    (Some(reason), Some(estimate), Some(target)) => {
                        Some(self.landing_navigation.feedback(
                            frame.t_us,
                            estimate,
                            target,
                            reason != LandingReason::GpsTimeout,
                        ))
                    }
                    _ => estimate,
                };
                controller.step(frame.t_us, feedback.as_ref(), self.setpoint.as_ref())?
            };
        } else if self.controller.is_some() && frame.motors_inhibited {
            // Inhibit must be observable even between scheduled control ticks.
            output.control = Some(Control {
                rotor_thrust_fraction: [0.; 4],
                saturated: false,
            });
        }
        Ok(output)
    }
}
