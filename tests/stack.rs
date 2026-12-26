use quadcopter::{
    GRAVITY, Vec3,
    airframe::{Component, Project},
    pipeline::Pipeline,
    recording::{Frame, Header, Health, Reader, State, Writer},
    sim::{SimConfig, Simulator},
};
use std::{
    fs,
    io::{BufReader, Cursor},
    path::PathBuf,
    process::Command,
};

#[test]
fn mass_properties_follow_the_parallel_axis_theorem() {
    let project = Project {
        components: [-1., 1.]
            .map(|x| Component {
                name: "Unit box".into(),
                mass_kg: 1.,
                center_m: Vec3::new(x, 0., 0.),
                dimensions_m: Vec3::repeat(1.),
            })
            .to_vec(),
        ..Project::default()
    };
    let airframe = project.airframe().unwrap();
    assert_eq!(airframe.mass_kg, 2.);
    assert_eq!(airframe.center_of_mass_m, Vec3::zeros());
    let expected = Vec3::new(1. / 3., 7. / 3., 7. / 3.);
    assert!((airframe.inertia_kg_m2.diagonal() - expected).norm() < 1e-6);
}

fn sample(rotors: [f32; 4]) -> (Header, Vec<Frame>) {
    let airframe = Project::default().airframe().unwrap();
    let config = SimConfig::default();
    let initial = State {
        position_m: Vec3::z() * 2.,
        ..State::default()
    };
    let mut header = Header::new(airframe.clone());
    header.simulation = Some(config.clone());
    header.initial_yaw_rad = Some(0.);
    let mut sim = Simulator::new(airframe, initial, config, rotors).unwrap();
    let mut frames = vec![sim.initial_frame().unwrap()];
    for _ in 0..500 {
        if let Some(frame) = sim.step(rotors).unwrap() {
            frames.push(frame);
        }
    }
    (header, frames)
}

#[test]
fn simulator_rates_physics_and_recording() {
    let (header, frames) = sample([0.; 4]);
    assert_eq!(frames.len(), 101);
    assert_eq!(
        frames.iter().skip(1).filter(|f| f.imu.is_some()).count(),
        100
    );
    assert_eq!(
        frames
            .iter()
            .skip(1)
            .filter(|f| f.pressure_pa.is_some())
            .count(),
        25
    );
    assert_eq!(
        frames
            .iter()
            .skip(1)
            .filter(|f| f.gps_position_m.is_some())
            .count(),
        5
    );
    assert_eq!(frames.last().unwrap().t_us, 1_000_000);
    let end = frames.last().unwrap();
    let truth = end.truth.unwrap();
    assert!((truth.state.position_m.z - (2. - GRAVITY / 2.)).abs() < 1e-4);
    assert!((truth.state.velocity_m_s.z + GRAVITY).abs() < 1e-4);
    assert!(truth.imu.accel_m_s2.norm() < 1e-10);
    assert!(end.pressure_pa > frames[0].pressure_pa);
    assert_eq!(frames, sample([0.; 4]).1);

    let mut bytes = Vec::new();
    let mut writer = Writer::new(&mut bytes, &header).unwrap();
    for frame in &frames {
        writer.write_frame(frame).unwrap();
    }
    assert!(writer.write_frame(end).is_err());
    writer.finish().unwrap();
    assert!(bytes.starts_with(b"QUADLOG\x01"));
    assert!(Reader::new(Cursor::new(b"QUADLOG\x02")).is_err());
    let mut truncated = Reader::new(Cursor::new(&bytes[..bytes.len() - 1])).unwrap();
    for _ in 1..frames.len() {
        assert!(truncated.next_frame().unwrap().is_some());
    }
    assert!(truncated.next_frame().is_err());
    let mut reader = Reader::new(Cursor::new(&bytes)).unwrap();
    for frame in frames {
        assert_eq!(reader.next_frame().unwrap(), Some(frame));
    }
    assert!(reader.next_frame().unwrap().is_none());

    let (_, hovered) = sample([GRAVITY / 20.; 4]);
    let hover = hovered.last().unwrap().truth.unwrap();
    assert!((hover.state.position_m.z - 2.).abs() < 1e-5);
    assert!((hover.imu.accel_m_s2.z - GRAVITY).abs() < 1e-5);
    let (_, rolled) = sample([0.51, 0.51, 0.49, 0.49]);
    assert!(rolled[10].truth.unwrap().state.angular_velocity_rad_s.x > 0.);
}

#[test]
fn estimator_exposes_yaw_uncertainty_and_stale_imu() {
    let (header, frames) = sample([GRAVITY / 20.; 4]);
    let mut pipeline = Pipeline::new(&header, true).unwrap();
    let mut estimates = Vec::new();
    for frame in frames {
        if let Some(estimate) = pipeline.step(&frame).unwrap().estimate {
            estimates.push(estimate);
        }
    }
    assert_eq!(estimates.last().unwrap().health, Health::Tracking);
    assert!(estimates.last().unwrap().yaw_std_rad > estimates[0].yaw_std_rad);
    let stale = Frame {
        t_us: 1_100_000,
        ..Default::default()
    };
    let processed = pipeline.step(&stale).unwrap();
    assert_eq!(processed.estimate.unwrap().health, Health::Stale);
    assert!(processed.control.is_none());
    assert!(pipeline.step(&stale).is_err());
}

struct Files(PathBuf);
impl Files {
    fn new() -> Self {
        let path = std::env::temp_dir().join(format!("quadcopter-test-{}", std::process::id()));
        fs::create_dir(&path).unwrap();
        Self(path)
    }
}
impl Drop for Files {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

#[test]
fn cli_replay_reproduces_live_outputs_and_tracks_a_waypoint() {
    let files = Files::new();
    let path = files.0.join("live.qlog");
    let replayed = files.0.join("replayed.qlog");
    let quad = env!("CARGO_BIN_EXE_quad");
    assert!(
        Command::new(quad)
            .args(["simulate", "waypoint"])
            .arg(&path)
            .arg("25")
            .status()
            .unwrap()
            .success()
    );
    assert!(
        Command::new(quad)
            .arg("replay")
            .arg(&path)
            .arg(&replayed)
            .status()
            .unwrap()
            .success()
    );
    let mut reader = Reader::new(BufReader::new(fs::File::open(replayed).unwrap())).unwrap();
    let mut valid_count = 0;
    while let Some(frame) = reader.next_frame().unwrap() {
        assert_eq!(frame.estimate, frame.replay_estimate);
        if frame.estimate.is_some() {
            assert_eq!(frame.control, frame.replay_control);
            valid_count += 1;
        }
        if frame.t_us >= 15_000_000 {
            let error = frame.truth.unwrap().state.position_m - frame.setpoint.unwrap().position_m;
            assert!(
                error.norm() < 0.25,
                "waypoint error at {}: {}",
                frame.t_us,
                error.norm()
            );
        }
    }
    assert!(valid_count > 2_000);
}

#[test]
fn controller_bounds_saturation_and_withholds_stale_commands() {
    use quadcopter::{controller::Controller, recording::Setpoint};
    let (header, frames) = sample([GRAVITY / 20.; 4]);
    let mut pipeline = Pipeline::new(&header, false).unwrap();
    let mut estimate = frames
        .iter()
        .filter_map(|frame| pipeline.step(frame).unwrap().estimate)
        .last()
        .unwrap();
    let mut controller = Controller::new(header.airframe).unwrap();
    let target = Setpoint {
        position_m: Vec3::new(20., -20., 100.),
        yaw_rad: std::f32::consts::PI,
    };
    let result = controller
        .step(1_000_000, Some(&estimate), Some(&target))
        .unwrap()
        .unwrap();
    assert!(result.saturated);
    assert!(
        result
            .rotor_thrust_fraction
            .iter()
            .all(|x| (0. ..=1.).contains(x))
    );
    estimate.health = Health::Stale;
    assert!(
        controller
            .step(1_010_000, Some(&estimate), Some(&target))
            .unwrap()
            .is_none()
    );
}

#[test]
fn default_mission_lifts_off_visits_waypoints_and_lands_with_motors_off() {
    let files =
        std::env::temp_dir().join(format!("quadcopter-mission-test-{}", std::process::id()));
    fs::create_dir(&files).unwrap();
    let files = Files(files);
    let path = files.0.join("mission.qlog");
    let quad = env!("CARGO_BIN_EXE_quad");
    assert!(
        Command::new(quad)
            .arg("simulate")
            .arg(&path)
            .status()
            .unwrap()
            .success()
    );
    let mut reader = Reader::new(BufReader::new(fs::File::open(path).unwrap())).unwrap();
    let origin = reader.header.geographic_origin.unwrap();
    assert_eq!(
        (origin.latitude_deg, origin.longitude_deg, origin.altitude_m),
        (-77.102876, 39.01, 0.)
    );
    let first = reader.next_frame().unwrap().unwrap();
    assert_eq!(first.truth.unwrap().state.position_m, Vec3::zeros());
    assert_eq!(first.control.unwrap().rotor_thrust_fraction, [0.; 4]);
    assert!((first.truth.unwrap().imu.accel_m_s2.z - GRAVITY).abs() < 1e-9);
    let mut pipeline = Pipeline::new(&reader.header, true).unwrap();
    pipeline.step(&first).unwrap();
    let mut visited = vec![first.setpoint.unwrap().position_m];
    let mut previous = first;
    while let Some(frame) = reader.next_frame().unwrap() {
        let recomputed = pipeline.step(&frame).unwrap();
        assert_eq!(recomputed.estimate, frame.estimate);
        if frame.estimate.is_some() {
            assert_eq!(recomputed.control, frame.control);
        }
        let target = frame.setpoint.unwrap().position_m;
        assert!(frame.truth.unwrap().state.position_m.z >= 0.);
        if target.z == 5. && visited.last() != Some(&target) {
            let position = previous.truth.unwrap().state.position_m;
            assert!((position - visited.last().unwrap()).norm() < 0.55);
            visited.push(target);
        }
        previous = frame;
    }
    assert_eq!(
        visited,
        [
            Vec3::new(0., 0., 5.),
            Vec3::new(20., 0., 5.),
            Vec3::new(20., 10., 5.),
            Vec3::new(0., 10., 5.),
            Vec3::new(0., 2., 5.),
        ]
    );
    let final_state = previous.truth.unwrap().state;
    let landing_site = Vec3::new(0., 2., 0.);
    assert_eq!(previous.setpoint.unwrap().position_m, landing_site);
    assert!((final_state.position_m - landing_site).norm() < 0.3);
    assert_eq!(final_state.position_m.z, 0.);
    assert_eq!(final_state.velocity_m_s, Vec3::zeros());
    assert!(previous.motors_inhibited);
    assert_eq!(previous.control.unwrap().rotor_thrust_fraction, [0.; 4]);
}

#[test]
fn turbulence_is_seeded_smooth_and_applies_aerodynamic_load() {
    use quadcopter::wind::WindSettings;
    let settings = WindSettings {
        mean_m_s: Vec3::new(2., 0., 0.),
        gust_strength_m_s: 2.,
        ..Default::default()
    };
    let point = Vec3::new(-2., 3., 1.);
    let at = settings.velocity_at(7, 1.2, point);
    assert_eq!(at, settings.velocity_at(7, 1.2, point));
    assert_ne!(at, settings.velocity_at(8, 1.2, point));
    let next = settings.velocity_at(7, 1.202, point + Vec3::new(0.004, 0., 0.));
    assert!((at - next).norm() < 0.025);
    assert!((at - settings.velocity_at(7, 4., point)).norm() > 0.025);
    let config = SimConfig {
        wind: WindSettings {
            gust_strength_m_s: 0.,
            ..settings
        },
        ..SimConfig::default()
    };
    let airframe = Project::default().airframe().unwrap();
    let mut sim = Simulator::new(airframe, State::default(), config, [GRAVITY / 20.; 4]).unwrap();
    let initial = sim.initial_frame().unwrap().truth.unwrap();
    assert!(initial.imu.accel_m_s2.x > 0.2);
    assert_eq!(initial.wind_velocity_m_s.unwrap(), Vec3::new(2., 0., 0.));
    let mut end = None;
    for _ in 0..500 {
        if let Some(frame) = sim.step([GRAVITY / 20.; 4]).unwrap() {
            end = frame.truth;
        }
    }
    assert!(end.unwrap().state.position_m.x > 0.05);
}

#[test]
fn configured_windy_flight_replays_with_its_recorded_controller() {
    use quadcopter::{
        controller::ControllerSettings,
        flight::{Flight, FlightSettings, Scenario},
        mission::MissionSettings,
        wind::WindSettings,
    };
    let controller = ControllerSettings {
        acceleration_time_constant_s: 0.22,
        max_tilt_deg: 16.,
        ..Default::default()
    };
    let mission = MissionSettings {
        plan: quadcopter::mission::FlightPlan::Relative(quadcopter::mission::RelativePlan {
            legs_m: vec![Vec3::new(0., 0., 2.), Vec3::new(3., 1., 0.)],
            ..Default::default()
        }),
        ..Default::default()
    };
    let config = SimConfig {
        wind: WindSettings {
            mean_m_s: Vec3::new(0.9, -0.2, 0.),
            gust_strength_m_s: 2.,
            ..Default::default()
        },
        ..Default::default()
    };
    let flight = Flight::new(
        Scenario::Mission,
        Project::default(),
        FlightSettings {
            seconds: 50.,
            simulation: config,
            controller: controller.clone(),
            mission: mission.clone(),
            ..Default::default()
        },
    )
    .unwrap();
    let mut bytes = Vec::new();
    let mut writer = Writer::new(&mut bytes, flight.header()).unwrap();
    let summary = flight.run(|frame| writer.write_frame(&frame)).unwrap();
    writer.finish().unwrap();
    assert!(summary.completed);
    let mut reader = Reader::new(Cursor::new(bytes)).unwrap();
    assert_eq!(reader.header.controller.as_ref(), Some(&controller));
    assert_eq!(reader.header.mission.as_ref(), Some(&mission));
    let mut pipeline = Pipeline::new(&reader.header, true).unwrap();
    let mut end = None;
    while let Some(frame) = reader.next_frame().unwrap() {
        assert!(frame.truth.unwrap().wind_velocity_m_s.is_some());
        let result = pipeline.step(&frame).unwrap();
        assert_eq!(result.estimate, frame.estimate);
        if frame.estimate.is_some() {
            assert_eq!(result.control, frame.control);
        }
        end = Some(frame);
    }
    let end = end.unwrap();
    assert!(end.motors_inhibited);
    assert!((end.truth.unwrap().state.position_m - Vec3::new(3., 1., 0.)).norm() < 0.45);
}

#[test]
fn gps_adds_independent_gaussian_and_uniform_noise() {
    let samples = |gps_std_m, gps_uniform_half_width_m| {
        let config = SimConfig {
            gps_std_m,
            gps_uniform_half_width_m,
            ..SimConfig::default()
        };
        let airframe = Project::default().airframe().unwrap();
        let rotors = [GRAVITY / 20.; 4];
        let mut sim = Simulator::new(airframe, State::default(), config, rotors).unwrap();
        let mut frames = vec![sim.initial_frame().unwrap()];
        for _ in 0..500 {
            if let Some(frame) = sim.step(rotors).unwrap()
                && frame.gps_position_m.is_some()
            {
                frames.push(frame);
            }
        }
        frames
    };
    let sigma = Vec3::new(0.1, 0.2, 0.3);
    let half_width = Vec3::new(0.4, 0.8, 1.2);
    let gaussian = samples(sigma, Vec3::zeros());
    let uniform = samples(Vec3::zeros(), half_width);
    let combined = samples(sigma, half_width);
    assert_eq!(combined, samples(sigma, half_width));
    for ((gaussian, uniform), combined) in gaussian.iter().zip(&uniform).zip(&combined) {
        let position = combined.truth.unwrap().state.position_m;
        let gaussian_error = gaussian.gps_position_m.unwrap() - position;
        let uniform_error = uniform.gps_position_m.unwrap() - position;
        let combined_error = combined.gps_position_m.unwrap() - position;
        assert!(
            uniform_error
                .iter()
                .zip(half_width.iter())
                .all(|(error, width)| error.abs() <= *width)
        );
        assert!((combined_error - gaussian_error - uniform_error).norm() < 1e-6);
        assert_eq!(combined.imu, gaussian.imu);
        assert_eq!(combined.pressure_pa, gaussian.pressure_pa);
    }
    assert!(uniform[0].gps_position_m.unwrap().norm() > 0.);
    let config = SimConfig {
        gps_std_m: sigma,
        gps_uniform_half_width_m: half_width,
        ..SimConfig::default()
    };
    let variance = config.gps_combined_std_m().map(|s| s * s);
    assert!(
        (variance - sigma.component_mul(&sigma) - half_width.component_mul(&half_width) / 3.)
            .norm()
            < 1e-6
    );

    let mut legacy = serde_json::to_value(&config).unwrap();
    legacy
        .as_object_mut()
        .unwrap()
        .remove("gps_uniform_half_width_m");
    let legacy: SimConfig = serde_json::from_value(legacy).unwrap();
    assert_eq!(legacy.gps_uniform_half_width_m, Vec3::zeros());
}

#[test]
fn configured_ground_speed_limits_diagonal_target_and_commands_braking() {
    use quadcopter::{
        controller::{Controller, ControllerSettings},
        telemetry::{Estimate, Setpoint},
    };

    let settings = ControllerSettings {
        max_ground_speed_m_s: Some(1.),
        acceleration_time_constant_s: 0.,
        ..Default::default()
    };
    let airframe = Project::default().airframe().unwrap();
    let mut limited = Controller::with_settings(airframe.clone(), settings.clone()).unwrap();
    let mut legacy = Controller::with_settings(
        airframe.clone(),
        ControllerSettings {
            max_ground_speed_m_s: None,
            ..settings
        },
    )
    .unwrap();
    let mut estimate = Estimate {
        state: State {
            velocity_m_s: Vec3::new(1., 1., 0.) / 2_f32.sqrt(),
            ..Default::default()
        },
        position_std_m: Vec3::zeros(),
        velocity_std_m_s: Vec3::zeros(),
        attitude_error_std_rad: Vec3::zeros(),
        yaw_std_rad: 0.,
        gyro_bias_rad_s: Vec3::zeros(),
        accel_bias_m_s2: Vec3::zeros(),
        health: Health::Tracking,
        magnetic_heading_aiding: false,
    };
    let target = Setpoint {
        position_m: Vec3::new(100., 100., 0.),
        yaw_rad: 0.,
    };
    let output = limited
        .step(0, Some(&estimate), Some(&target))
        .unwrap()
        .unwrap();
    let trim = limited.hover_trim().unwrap();
    assert!(
        output
            .rotor_thrust_fraction
            .iter()
            .zip(trim)
            .all(|(motor, hover)| (motor - hover).abs() < 1e-5)
    );
    let unrestricted = legacy
        .step(0, Some(&estimate), Some(&target))
        .unwrap()
        .unwrap();
    assert_ne!(
        unrestricted.rotor_thrust_fraction,
        output.rotor_thrust_fraction
    );
    estimate.state.velocity_m_s *= 1.8;
    let braking = limited
        .step(10_000, Some(&estimate), Some(&target))
        .unwrap()
        .unwrap();
    let mut torque = Vec3::zeros();
    for (index, motor) in braking.rotor_thrust_fraction.into_iter().enumerate() {
        torque += airframe.torque_per_newton(index) * motor * airframe.motors[index].max_thrust_n;
    }
    assert!(torque.x > 0. && torque.y < 0.);
}
