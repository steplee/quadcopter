use quadcopter::{
    Attitude, GRAVITY, Vec3,
    airframe::Project,
    estimator::{Estimator, EstimatorSettings, FilterSettings},
    magnetometer::{MagneticCalibration, MagneticField},
    recording::{Frame, Header, Reader, Writer},
    sim::{SimConfig, Simulator},
    telemetry::{Imu, Observation, State},
};

#[test]
fn calibrated_tilted_start_and_live_heading_updates_use_true_north_reference() {
    let field = MagneticField {
        declination_deg: 19.,
        ..Default::default()
    };
    let calibration = MagneticCalibration {
        offset_ut: Vec3::new(8., -4., 12.),
        scale: Vec3::new(0.9, 1.2, 0.8),
        ..Default::default()
    };
    let mut settings = EstimatorSettings {
        initial_yaw_rad: None,
        ..Default::default()
    };
    settings.compass.field = field;
    settings.compass.calibration = Some(calibration);
    let mut estimator = Estimator::new(settings).unwrap();
    settings.initial_yaw_rad = Some(0.8);
    settings.compass.enabled = false;
    let mut unaided = Estimator::new(settings).unwrap();
    let pose = Attitude::from_euler_angles(0.27, -0.34, 0.8);
    let raw =
        (pose.inverse() * field.enu_ut()).component_div(&calibration.scale) + calibration.offset_ut;

    let mut final_estimate = None;
    for i in 0..400 {
        let gyro_bias = if i >= 60 { 0.025 } else { 0. };
        let observation = Observation {
            t_us: i * 10_000,
            imu: Some(Imu {
                accel_m_s2: pose.inverse() * (Vec3::z() * GRAVITY),
                gyro_rad_s: pose.inverse() * (Vec3::z() * gyro_bias),
                magnetometer_ut: (i % 4 == 0).then_some(raw),
            }),
            gps_position_m: (i == 0).then_some(Vec3::zeros()),
            baro_altitude_m: None,
        };
        let estimate = estimator.step(&observation).unwrap();
        let disabled = unaided.step(&observation).unwrap();
        if i == 49 {
            let initialized = estimate.unwrap();
            assert!(initialized.magnetic_heading_aiding);
            assert!(pose.angle_to(&initialized.state.attitude) < 0.001);
            assert!(!disabled.unwrap().magnetic_heading_aiding);
        }
        if i == 399 {
            assert!(pose.angle_to(&disabled.unwrap().state.attitude) > 0.07);
        }
        final_estimate = estimate;
    }
    let estimate = final_estimate.unwrap();
    assert!(estimate.magnetic_heading_aiding);
    let yaw = estimate.state.attitude.euler_angles().2;
    assert!((yaw - 0.8).abs() < 0.045, "aided yaw was {yaw} rad");

    // An implausibly strong field must not continue to count as heading aid.
    let mut stale = None;
    for i in 400..520 {
        stale = estimator
            .step(&Observation {
                t_us: i * 10_000,
                imu: Some(Imu {
                    accel_m_s2: pose.inverse() * (Vec3::z() * GRAVITY),
                    gyro_rad_s: Vec3::zeros(),
                    magnetometer_ut: Some(raw * 100.),
                }),
                ..Default::default()
            })
            .unwrap();
    }
    assert!(!stale.unwrap().magnetic_heading_aiding);
}

#[test]
fn recording_preserves_raw_samples_and_sim_cadence() {
    let airframe = Project::default().airframe().unwrap();
    let mut config = SimConfig::default();
    let mag = config.magnetometer.as_mut().unwrap();
    mag.noise_std_ut = 0.;
    mag.offset_ut = Vec3::new(1., 2., 3.);
    mag.gain = Vec3::new(1.1, 1.2, 0.9);
    let expected = mag.field.enu_ut().component_mul(&mag.gain) + mag.offset_ut;
    let mut header = Header::new(airframe.clone());
    header.filter = Some(FilterSettings::for_simulation());
    let mut sim = Simulator::new(airframe, State::default(), config, [0.; 4]).unwrap();
    let first = sim.initial_frame().unwrap();
    assert_eq!(first.imu.unwrap().magnetometer_ut, Some(expected));
    let mut frames = vec![first];
    for _ in 0..40 {
        if let Some(frame) = sim.step([0.; 4]).unwrap() {
            assert_eq!(
                frame.imu.unwrap().magnetometer_ut.is_some(),
                frame.t_us % 40_000 == 0
            );
            assert!(frame.truth.unwrap().imu.magnetometer_ut.is_some());
            frames.push(frame);
        }
    }

    let mut bytes = Vec::new();
    let mut writer = Writer::new(&mut bytes, &header).unwrap();
    for frame in &frames {
        writer.write_frame(frame).unwrap();
    }
    writer.finish().unwrap();
    let mut reader = Reader::new(bytes.as_slice()).unwrap();
    assert!(reader.header.filter.unwrap().compass.calibration.is_some());
    for frame in frames {
        assert_eq!(reader.next_frame().unwrap(), Some(frame));
    }

    // Read an IMU payload written before the magnetic field was introduced.
    let old_imu: Frame =
        serde_json::from_str(r#"{"t_us":0,"imu":{"gyro_rad_s":[0,0,0],"accel_m_s2":[0,0,9.8]}}"#)
            .unwrap();
    assert_eq!(old_imu.imu.unwrap().magnetometer_ut, None);
}
