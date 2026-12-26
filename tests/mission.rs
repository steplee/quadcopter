use quadcopter::{
    Vec3,
    airframe::Project,
    flight::{Flight, FlightSettings, Scenario},
    geodesy::{GeographicOrigin, GeographicPoint},
    landing_navigation::LandingNavigation,
    mission::{AbsolutePlan, FlightPlan, LandingReason, Mission, MissionSettings, RelativePlan},
    pwm::{Pwm, PwmSettings},
    telemetry::{Control, Estimate, Health, Observation, State},
};

fn estimate(position_m: Vec3) -> Estimate {
    Estimate {
        state: State {
            position_m,
            ..State::default()
        },
        position_std_m: Vec3::zeros(),
        velocity_std_m_s: Vec3::zeros(),
        attitude_error_std_rad: Vec3::zeros(),
        yaw_std_rad: 0.,
        gyro_bias_rad_s: Vec3::zeros(),
        accel_bias_m_s2: Vec3::zeros(),
        health: Health::Tracking,
        magnetic_heading_aiding: false,
    }
}

#[test]
fn relative_legs_accumulate_from_takeoff_and_fence_is_centered_there() {
    let settings = MissionSettings {
        plan: FlightPlan::Relative(RelativePlan {
            takeoff_en_m: [0., -100.],
            legs_m: vec![Vec3::new(100., 0., 5.), Vec3::new(-40., 12., 1.)],
            geofence_radius_m: Some(250.),
            reference_origin: None,
        }),
        ..Default::default()
    };
    let mut mission = Mission::new(&settings).unwrap();
    assert_eq!(mission.takeoff_position(), Vec3::new(0., -100., 0.));
    assert!(mission.geographic_origin().is_none());
    let first = Vec3::new(100., -100., 5.);
    assert_eq!(mission.setpoint(0).position_m, first);
    mission.observe(0, Some(estimate(first)));
    mission.observe(500_000, Some(estimate(first)));
    assert_eq!(
        mission.setpoint(500_000).position_m,
        Vec3::new(60., -88., 6.)
    );

    let edge = Vec3::new(0., -350., 6.);
    let outside = Vec3::new(0., -351., 6.);
    let mut navigation = LandingNavigation::default();
    navigation.observe(&Observation {
        t_us: 600_000,
        gps_position_m: Some(edge),
        ..Default::default()
    });
    mission.check_safety(600_000, &navigation, Some(estimate(outside)));
    assert_eq!(mission.landing_reason(), None);
    navigation.observe(&Observation {
        t_us: 610_000,
        gps_position_m: Some(outside),
        ..Default::default()
    });
    mission.check_safety(610_000, &navigation, Some(estimate(first)));
    assert_eq!(
        mission.landing_reason(),
        Some(LandingReason::GeofenceBreach)
    );
    assert_eq!(mission.setpoint(610_000).position_m, outside);
    navigation.observe(&Observation {
        t_us: 710_000,
        gps_position_m: Some(edge),
        ..Default::default()
    });
    mission.check_safety(710_000, &navigation, Some(estimate(edge)));
    assert_eq!(
        mission.landing_reason(),
        Some(LandingReason::GeofenceBreach)
    );
    let target = mission.setpoint(1_610_000).position_m;
    assert_eq!(target.xy(), outside.xy());
    assert!((target.z - 5.4).abs() < 1e-6);
}

fn absolute_plan() -> AbsolutePlan {
    let takeoff = GeographicOrigin {
        latitude_deg: 40.,
        longitude_deg: 179.99999,
        altitude_m: 80.,
    };
    let point = |lat: f64, lon: f64| GeographicPoint {
        latitude_deg: takeoff.latitude_deg + lat,
        longitude_deg: (takeoff.longitude_deg + lon + 180_f64).rem_euclid(360.) - 180.,
    };
    AbsolutePlan {
        takeoff,
        waypoints: vec![
            GeographicOrigin {
                altitude_m: 83.,
                ..takeoff
            },
            GeographicOrigin {
                longitude_deg: point(0., 0.00016).longitude_deg,
                altitude_m: 83.,
                ..takeoff
            },
        ],
        geofence: Some(vec![
            point(-0.00005, -0.00006),
            point(-0.00005, 0.00006),
            point(0.00005, 0.00006),
            point(0.00005, -0.00006),
        ]),
    }
}

#[test]
fn absolute_plan_crosses_antimeridian_and_rejects_crossed_polygon() {
    let mut settings = MissionSettings {
        plan: FlightPlan::Absolute(absolute_plan()),
        ..Default::default()
    };
    let mut mission = Mission::new(&settings).unwrap();
    let first = Vec3::new(0., 0., 3.);
    assert!((mission.setpoint(0).position_m - first).norm() < 1e-9);
    mission.observe(0, Some(estimate(first)));
    mission.observe(500_000, Some(estimate(first)));
    let point = mission.setpoint(500_000).position_m;
    assert!((point.x - 13.66).abs() < 0.06);
    assert!(point.y.abs() < 0.01);
    assert_eq!(point.z, 3.);
    let FlightPlan::Absolute(plan) = &mut settings.plan else {
        unreachable!()
    };
    plan.geofence.as_mut().unwrap().swap(1, 2);
    assert!(Mission::new(&settings).is_err());
}

fn check_flight_lands_after_breach(plan: FlightPlan) {
    let settings = FlightSettings {
        seconds: 40.,
        mission: MissionSettings {
            plan,
            ..Default::default()
        },
        ..Default::default()
    };
    let flight = Flight::new(Scenario::Mission, Project::default(), settings).unwrap();
    let mut frames = Vec::new();
    let summary = flight
        .run(|frame| {
            frames.push(frame);
            Ok(())
        })
        .unwrap();
    assert!(summary.completed);
    assert_eq!(summary.landing_reason, Some(LandingReason::GeofenceBreach));
    let breach = frames
        .iter()
        .position(|frame| frame.geofence_landing)
        .unwrap();
    let first = &frames[breach];
    let starting_target = first.setpoint.unwrap().position_m;
    assert_eq!(first.landing_reason, Some(LandingReason::GeofenceBreach));
    assert_eq!(starting_target.xy(), first.gps_position_m.unwrap().xy());
    assert!(starting_target.z > 2.);
    assert!(!first.motors_inhibited);
    for frame in &frames[breach..] {
        assert!(frame.geofence_landing);
        assert_eq!(
            frame.setpoint.unwrap().position_m.xy(),
            starting_target.xy()
        );
    }
    let last = frames.last().unwrap();
    assert_eq!(last.truth.unwrap().state.position_m.z, 0.);
    assert_eq!(last.setpoint.unwrap().position_m.z, 0.);
    assert!(last.motors_inhibited);
    assert_eq!(last.control.unwrap().rotor_thrust_fraction, [0.; 4]);
}

#[test]
fn relative_geofence_lands_in_sim() {
    check_flight_lands_after_breach(FlightPlan::Relative(RelativePlan {
        takeoff_en_m: [0., -100.],
        legs_m: vec![Vec3::new(0., 0., 3.), Vec3::new(14., 0., 0.)],
        geofence_radius_m: Some(5.),
        reference_origin: None,
    }));
}

#[test]
fn absolute_geofence_lands_in_sim() {
    check_flight_lands_after_breach(FlightPlan::Absolute(absolute_plan()));
}

#[test]
fn plan_json_round_trips_and_legacy_local_waypoints_keep_their_meaning() {
    let absolute = MissionSettings {
        plan: FlightPlan::Absolute(absolute_plan()),
        ..Default::default()
    };
    let json = serde_json::to_vec(&absolute).unwrap();
    assert_eq!(
        serde_json::from_slice::<MissionSettings>(&json).unwrap(),
        absolute
    );
    let legacy: MissionSettings = serde_json::from_str(
        r#"{"waypoints":[[0,0,5],[100,0,5]],"origin":{"latitude_deg":40,"longitude_deg":-2,"altitude_m":0}}"#,
    ).unwrap();
    let FlightPlan::Relative(plan) = legacy.plan else {
        panic!("expected a relative plan")
    };
    assert_eq!(
        plan.legs_m,
        [Vec3::new(0., 0., 5.), Vec3::new(100., 0., 0.)]
    );
    assert_eq!(plan.geofence_radius_m, None);
}

#[test]
fn pwm_translation_is_configurable_and_disarming_overrides_commands() {
    let pwm = Pwm::new(PwmSettings {
        minimum_us: 1100,
        maximum_us: 1900,
        disarmed_us: 1000,
    })
    .unwrap();
    let command = Some(Control {
        rotor_thrust_fraction: [0., 0.25, 0.5, 1.],
        saturated: false,
    });
    assert_eq!(
        pwm.pulse_widths_us(command, true).unwrap(),
        [1100, 1300, 1500, 1900]
    );
    assert_eq!(pwm.pulse_widths_us(command, false).unwrap(), [1000; 4]);
    assert_eq!(pwm.pulse_widths_us(None, true).unwrap(), [1000; 4]);
}

#[test]
fn gps_timeout_is_configurable_and_latched_when_fixes_resume() {
    let mut navigation = LandingNavigation::default();
    let mut default_mission = Mission::new(&MissionSettings::default()).unwrap();
    default_mission.check_safety(12_000_000, &navigation, None);
    default_mission.check_safety(21_999_999, &navigation, None);
    assert_eq!(default_mission.landing_reason(), None);
    default_mission.check_safety(22_000_000, &navigation, None);
    assert_eq!(
        default_mission.landing_reason(),
        Some(LandingReason::GpsTimeout)
    );

    let settings = MissionSettings {
        gps_timeout_s: 2.5,
        ..Default::default()
    };
    let mut mission = Mission::new(&settings).unwrap();
    let position = Vec3::new(2., 3., 5.);
    navigation.observe(&Observation {
        t_us: 1_000_000,
        gps_position_m: Some(position),
        ..Default::default()
    });
    mission.check_safety(1_000_000, &navigation, None);
    mission.check_safety(3_499_999, &navigation, None);
    assert_eq!(mission.landing_reason(), None);
    navigation.observe(&Observation {
        t_us: 3_500_000,
        baro_altitude_m: Some(6.),
        ..Default::default()
    });
    mission.check_safety(
        3_500_000,
        &navigation,
        Some(estimate(Vec3::new(500., 500., 20.))),
    );
    assert_eq!(mission.landing_reason(), Some(LandingReason::GpsTimeout));
    let target = mission.setpoint(3_500_000);
    assert_eq!(target.position_m, Vec3::new(2., 3., 6.));
    navigation.observe(&Observation {
        t_us: 3_600_000,
        gps_position_m: Some(position),
        ..Default::default()
    });
    mission.check_safety(3_600_000, &navigation, None);
    assert_eq!(mission.landing_reason(), Some(LandingReason::GpsTimeout));
}

#[test]
fn landing_feedback_does_not_follow_diverging_position_estimate() {
    let mut navigation = LandingNavigation::default();
    navigation.observe(&Observation {
        t_us: 200_000,
        gps_position_m: Some(Vec3::new(3., 8., 5.)),
        baro_altitude_m: Some(4.5),
        ..Default::default()
    });
    let mut divergent = estimate(Vec3::new(700., 700., 70.));
    divergent.state.velocity_m_s = Vec3::repeat(40.);
    let target = quadcopter::telemetry::Setpoint {
        position_m: Vec3::new(2., 8., 4.),
        yaw_rad: 0.,
    };
    let direct = navigation.feedback(200_000, divergent, target, true);
    assert_eq!(direct.state.position_m, Vec3::new(3., 8., 4.5));
    assert_eq!(direct.state.velocity_m_s, Vec3::zeros());
    let stale = navigation.feedback(1_200_001, divergent, target, false);
    assert_eq!(stale.state.position_m.xy(), target.position_m.xy());
    assert_eq!(stale.state.velocity_m_s.xy(), nalgebra::Vector2::zeros());
}
