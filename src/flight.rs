use crate::{
    Attitude, FRAME_US, Result, STEP_US, Vec3,
    airframe::Project,
    controller::{Controller, ControllerSettings},
    estimator::FilterSettings,
    mission::{LandingReason, Mission, MissionSettings},
    pipeline::Pipeline,
    recording::{Control, FlightStatus, Frame, Header, Setpoint, State},
    runtime::MissionRuntime,
    sim::{SimConfig, Simulator},
};

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Scenario {
    Hover,
    Roll,
    FreeFall,
    ClosedHover,
    Waypoint,
    Mission,
}

impl Scenario {
    pub fn parse(name: &str) -> Result<Self> {
        match name {
            "hover" => Ok(Self::Hover),
            "roll" => Ok(Self::Roll),
            "free-fall" => Ok(Self::FreeFall),
            "closed-hover" => Ok(Self::ClosedHover),
            "waypoint" => Ok(Self::Waypoint),
            "mission" => Ok(Self::Mission),
            _ => Err("unknown simulation scenario".into()),
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Hover => "hover",
            Self::Roll => "roll",
            Self::FreeFall => "free-fall",
            Self::ClosedHover => "closed-hover",
            Self::Waypoint => "waypoint",
            Self::Mission => "mission",
        }
    }

    fn closed_loop(self) -> bool {
        matches!(self, Self::ClosedHover | Self::Waypoint | Self::Mission)
    }
}

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct FlightSettings {
    pub seconds: f64,
    pub simulation: SimConfig,
    pub controller: ControllerSettings,
    pub filter: FilterSettings,
    pub mission: MissionSettings,
}

impl Default for FlightSettings {
    fn default() -> Self {
        Self {
            seconds: 120.,
            simulation: SimConfig::default(),
            controller: ControllerSettings::default(),
            filter: FilterSettings::for_simulation(),
            mission: MissionSettings::default(),
        }
    }
}

pub struct Flight {
    header: Header,
    sim: Simulator,
    scenario: Scenario,
    seconds: f64,
    pipeline: Option<Pipeline>,
    mission: Option<MissionRuntime>,
    launch_requested: bool,
    hover: [f32; 4],
    rotors: [f32; 4],
}

#[derive(Clone, Copy, Debug)]
pub struct FlightSummary {
    pub elapsed_s: f64,
    pub completed: bool,
    pub landing_reason: Option<LandingReason>,
}

impl Flight {
    pub fn new(scenario: Scenario, project: Project, settings: FlightSettings) -> Result<Self> {
        let FlightSettings {
            seconds,
            simulation: mut config,
            controller: controller_settings,
            filter,
            mission: mission_settings,
        } = settings;
        if !seconds.is_finite() || !(0. ..=86_400.).contains(&seconds) {
            return Err("duration must be between 0 and 86400 seconds".into());
        }
        controller_settings.validate()?;
        let airframe = project.airframe()?;
        let hover = if scenario == Scenario::FreeFall {
            [0.; 4]
        } else {
            Controller::new(airframe.clone())?.hover_trim()?
        };
        let mission = (scenario == Scenario::Mission)
            .then(|| Mission::new(&mission_settings))
            .transpose()?;
        let rotors = if mission.is_some() { [0.; 4] } else { hover };
        let initial_yaw = if mission.is_some() {
            mission_settings.initial_yaw_deg.to_radians()
        } else {
            0.
        };
        let state = State {
            attitude: Attitude::from_axis_angle(&Vec3::z_axis(), initial_yaw),
            position_m: mission
                .as_ref()
                .map_or(Vec3::new(0., 0., 2.), Mission::takeoff_position),
            ..State::default()
        };
        let mut header = Header::new(airframe.clone());
        header.initial_yaw_rad = Some(initial_yaw);
        header.geographic_origin = mission.as_ref().and_then(Mission::geographic_origin);
        // A fixed date keeps geographic simulation fixtures reproducible.
        if let Some(origin) = header.geographic_origin
            && let Some(mag) = &mut config.magnetometer
        {
            let date = time::Date::from_calendar_date(2025, time::Month::January, 1)?;
            let sample = crate::wmm::WmmSample::sample(origin, date)?;
            if sample.valid() {
                mag.field = sample.field();
                header.wmm_sample = Some(sample);
            }
        }
        header.reference_pressure_pa = config.reference_pressure_pa;
        header.scenario = Some(scenario.name().into());
        header.filter = Some(filter);
        header.controller = scenario.closed_loop().then_some(controller_settings);
        header.mission = mission.as_ref().map(|_| mission_settings);
        header.project = Some(project);
        header.simulation = Some(config.clone());
        let pipeline = (scenario.closed_loop() && mission.is_none())
            .then(|| Pipeline::new(&header, true))
            .transpose()?;
        let mission = mission
            .map(|mission| MissionRuntime::with_mission(&header, mission))
            .transpose()?;
        let mut sim = Simulator::new(airframe, state, config, rotors)?;
        if mission.is_some() {
            sim = sim.with_ground_plane()?;
        }
        Ok(Self {
            header,
            sim,
            scenario,
            seconds,
            pipeline,
            mission,
            launch_requested: false,
            hover,
            rotors,
        })
    }

    pub fn header(&self) -> &Header {
        &self.header
    }

    /// Run synchronously, forwarding each observation to storage or a caller-owned buffer.
    pub fn run(mut self, mut observe: impl FnMut(Frame) -> Result<()>) -> Result<FlightSummary> {
        let mut frame = self.sim.initial_frame()?;
        self.update(&mut frame)?;
        observe(frame)?;
        let steps_per_frame = FRAME_US / STEP_US;
        let steps = (self.seconds * 1e6 / FRAME_US as f64).floor() as u64 * steps_per_frame;
        let mut final_us = 0;
        for _ in 0..steps {
            if let Some(mut frame) = self.sim.step(self.rotors)? {
                self.update(&mut frame)?;
                final_us = frame.t_us;
                observe(frame)?;
                if self
                    .mission
                    .as_ref()
                    .and_then(MissionRuntime::touchdown_us)
                    .is_some_and(|time| final_us - time >= 1_000_000)
                {
                    break;
                }
            }
        }
        Ok(FlightSummary {
            elapsed_s: final_us as f64 * 1e-6,
            landing_reason: self
                .mission
                .as_ref()
                .and_then(MissionRuntime::landing_reason),
            completed: self.mission.is_none()
                || self
                    .mission
                    .as_ref()
                    .and_then(MissionRuntime::touchdown_us)
                    .is_some_and(|time| final_us - time >= 1_000_000),
        })
    }

    fn update(&mut self, frame: &mut Frame) -> Result<()> {
        if let Some(mission) = &mut self.mission {
            let ground_contact = frame.truth.is_some_and(|truth| truth.ground_contact);
            let output = mission.step(frame, ground_contact)?;
            // Running a simulation mission explicitly authorizes one launch.
            if !self.launch_requested
                && let FlightStatus::Off {
                    launch_epoch,
                    ready: true,
                } = mission.status()
            {
                self.launch_requested = mission.request_launch(launch_epoch).is_ok();
            }
            if let Some(command) = output.control {
                self.rotors = command.rotor_thrust_fraction;
            } else if output.control_tick {
                self.rotors = [0.; 4];
            }
        } else if let Some(pipeline) = &mut self.pipeline {
            let x = if self.scenario == Scenario::Waypoint && frame.t_us >= 5_000_000 {
                2.
            } else {
                0.
            };
            frame.setpoint = Some(Setpoint {
                position_m: Vec3::new(x, 0., 2.),
                yaw_rad: 0.,
            });
            let result = pipeline.step(frame)?;
            frame.estimate = result.estimate;
            if let Some(command) = result.control {
                self.rotors = command.rotor_thrust_fraction;
                frame.control = Some(command);
            } else if frame.estimate.is_none() {
                frame.control = Some(Control {
                    rotor_thrust_fraction: self.rotors,
                    saturated: false,
                });
            } else if result.control_tick {
                self.rotors = [0.; 4];
            }
        } else {
            if self.scenario == Scenario::Roll {
                let delta = match frame.t_us {
                    100_000..300_000 => 0.02,
                    300_000..500_000 => -0.02,
                    _ => 0.,
                };
                self.rotors = std::array::from_fn(|i| {
                    (self.hover[i] + if i < 2 { delta } else { -delta }).clamp(0., 1.)
                });
            }
            frame.control = Some(Control {
                rotor_thrust_fraction: self.rotors,
                saturated: false,
            });
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gps_loss_in_flight_triggers_landing_and_replays() {
        let settings = FlightSettings {
            mission: MissionSettings {
                gps_timeout_s: 1.5,
                ..Default::default()
            },
            ..Default::default()
        };
        let mut flight = Flight::new(Scenario::Mission, Project::default(), settings).unwrap();
        let mut replay = Pipeline::new(flight.header(), true).unwrap();
        let mut first = flight.sim.initial_frame().unwrap();
        flight.update(&mut first).unwrap();
        replay.step(&first).unwrap();
        let mut triggered = None;
        for _ in 0..12_500 {
            let Some(mut frame) = flight.sim.step(flight.rotors).unwrap() else {
                continue;
            };
            if frame.t_us >= 2_000_000 {
                frame.gps_position_m = None;
            }
            flight.update(&mut frame).unwrap();
            let output = replay.step(&frame).unwrap();
            assert_eq!(output.estimate, frame.estimate);
            if frame.estimate.is_some() {
                assert_eq!(output.control, frame.control);
            }
            if frame.landing_reason == Some(LandingReason::GpsTimeout) {
                triggered.get_or_insert(frame.t_us);
            }
            if frame.motors_inhibited && triggered.is_some() {
                assert_eq!(triggered, Some(3_300_000));
                assert_eq!(frame.control.unwrap().rotor_thrust_fraction, [0.; 4]);
                return;
            }
        }
        panic!("GPS timeout did not end in simulated ground contact");
    }
}
