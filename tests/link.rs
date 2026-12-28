use quadcopter::{
    GRAVITY, Vec3,
    airframe::Project,
    link::{
        Arrival, ClientEvent, Command, CommandClient, CommandId, CommandInbox, CommandOutcome,
        CommandReceipt, CommandRequest, CommandResult, FlightEvent, FlightLink, ReceiptStatus,
        Rejection, RetryPolicy, Telemetry, TelemetryPayload,
    },
    mission::{LandingReason, MissionSettings},
    pipeline::Pipeline,
    recording::{Frame, Header, State},
    runtime::MissionRuntime,
    sim::{SimConfig, Simulator},
    telemetry::{FlightStatus, Health, Imu},
};

const SESSION: u64 = 32;

fn next_request(client: &mut CommandClient, t_us: u64) -> CommandRequest {
    let events = client.poll(t_us);
    let [ClientEvent::Send(request)] = events.as_slice() else {
        panic!("expected one request, got {events:?}");
    };
    *request
}

fn request(sequence: u64, command: Command) -> CommandRequest {
    CommandRequest {
        id: CommandId {
            session: SESSION,
            sequence,
        },
        command,
    }
}

fn mission_header() -> Header {
    let mut header = Header::new(Project::default().airframe().unwrap());
    header.initial_yaw_rad = Some(0.);
    header.mission = Some(MissionSettings::default());
    header
}

#[test]
fn commands_retry_through_request_and_receipt_loss_without_executing_twice() {
    let policy = RetryPolicy {
        interval_us: 10,
        timeout_us: 100,
    };
    let mut client = CommandClient::new(SESSION, policy).unwrap();
    let mut inbox = CommandInbox::new(SESSION);
    let id = client.submit(Command::LandNow, 0).unwrap();
    let first = next_request(&mut client, 0);
    // Discard the first request.
    assert_eq!(first.id, id);
    assert!(client.poll(9).is_empty());
    let retry = next_request(&mut client, 10);
    assert_eq!(retry, first);
    assert_eq!(inbox.receive(retry), Some(Arrival::Execute(first)));
    let duplicate = next_request(&mut client, 20);
    let Some(Arrival::Reply(pending)) = inbox.receive(duplicate) else {
        panic!("duplicate was dispatched");
    };
    assert_eq!(pending.status, ReceiptStatus::Pending);
    assert_eq!(client.receive(pending), None);
    // Complete an asynchronous command and discard its first final receipt.
    assert!(inbox.finish(id, CommandOutcome::Applied).is_some());
    let duplicate = next_request(&mut client, 30);
    let Some(Arrival::Reply(receipt)) = inbox.receive(duplicate) else {
        panic!("duplicate was dispatched");
    };
    let report = client.receive(receipt).unwrap();
    assert_eq!(report.request, first);
    assert_eq!(
        report.result,
        CommandResult::Confirmed(CommandOutcome::Applied)
    );
    assert!(client.receive(receipt).is_none());
    assert!(client.poll(90).is_empty());
}

#[test]
fn command_timeout_does_not_claim_the_command_was_rejected() {
    let mut client = CommandClient::new(
        SESSION,
        RetryPolicy {
            interval_us: 10,
            timeout_us: 40,
        },
    )
    .unwrap();
    let id = client.submit(Command::LandNow, 100).unwrap();
    let first = next_request(&mut client, 100);
    assert_eq!(first.id, id);
    assert_eq!(next_request(&mut client, 120), first);
    let wrong_session = CommandReceipt {
        id: CommandId { session: 33, ..id },
        status: ReceiptStatus::Finished(CommandOutcome::Applied),
    };
    assert!(client.receive(wrong_session).is_none());
    let events = client.poll(140);
    let [ClientEvent::Report(report)] = events.as_slice() else {
        panic!("expected timeout report");
    };
    assert_eq!(report.request, first);
    assert_eq!(report.result, CommandResult::TimedOut);
    assert!(client.poll(150).is_empty());
}

#[test]
fn receiver_accepts_reordering_but_never_reexecutes_an_expired_id() {
    let mut inbox = CommandInbox::new(SESSION);
    let later = request(8, Command::SetGpsFusion { enabled: true });
    let earlier = request(2, Command::LandNow);
    assert_eq!(inbox.receive(later), Some(Arrival::Execute(later)));
    assert_eq!(inbox.receive(earlier), Some(Arrival::Execute(earlier)));
    inbox.finish(earlier.id, CommandOutcome::Applied).unwrap();
    let changed = CommandRequest {
        command: Command::CalibrateMagnetometer,
        ..earlier
    };
    assert!(inbox.receive(changed).is_none());
    let far_later = request(500, Command::CalibrateMagnetometer);
    assert_eq!(inbox.receive(far_later), Some(Arrival::Execute(far_later)));
    assert_eq!(
        inbox.receive(earlier),
        Some(Arrival::Reply(CommandReceipt {
            id: earlier.id,
            status: ReceiptStatus::OutcomeUnavailable,
        }))
    );
    assert!(inbox.finish(later.id, CommandOutcome::Applied).is_some());
    assert!(inbox.finish(later.id, CommandOutcome::Applied).is_none());
}

#[test]
fn inbox_reserves_a_dispatch_slot_for_landing() {
    let mut inbox = CommandInbox::new(SESSION);
    for sequence in 0..31 {
        let calibration = request(sequence, Command::CalibrateMagnetometer);
        assert_eq!(
            inbox.receive(calibration),
            Some(Arrival::Execute(calibration))
        );
    }
    let extra = request(31, Command::CalibrateMagnetometer);
    assert_eq!(
        inbox.receive(extra),
        Some(Arrival::Reply(CommandReceipt {
            id: extra.id,
            status: ReceiptStatus::Finished(CommandOutcome::Rejected(Rejection::Busy)),
        }))
    );
    let land = request(32, Command::LandNow);
    assert_eq!(inbox.receive(land), Some(Arrival::Execute(land)));
}

#[test]
fn built_in_runtime_lands_after_lossy_delivery_and_reports_touchdown() {
    let header = mission_header();
    let mut runtime = MissionRuntime::new(&header).unwrap();
    let mut link = FlightLink::new(SESSION);
    let mut client = CommandClient::new(SESSION, RetryPolicy::default()).unwrap();
    let mut sim = Simulator::new(
        header.airframe.clone(),
        State::default(),
        SimConfig::default(),
        [0.; 4],
    )
    .unwrap()
    .with_ground_plane()
    .unwrap();
    let mut replay = Pipeline::new(&header, true).unwrap();
    let mut rotors = [0.; 4];
    let mut first = sim.initial_frame().unwrap();
    link.step(&mut runtime, &mut first, true).unwrap();
    replay.step(&first).unwrap();

    let mut attempts = 0;
    let mut receipt_seen = false;
    let mut touchdown = false;
    let mut land_events = 0;
    let mut launch_queued = false;
    let mut launch_confirmed = false;
    for _ in 0..10_000 {
        let Some(mut frame) = sim.step(rotors).unwrap() else {
            continue;
        };
        if !launch_queued
            && let FlightStatus::Off {
                launch_epoch,
                ready: true,
            } = runtime.status()
        {
            client
                .submit(Command::Launch { launch_epoch }, frame.t_us)
                .unwrap();
            launch_queued = true;
        }
        if frame.t_us == 3_000_000 {
            assert!(frame.truth.unwrap().state.position_m.z > 1.);
            client.submit(Command::LandNow, frame.t_us).unwrap();
        }
        for event in client.poll(frame.t_us) {
            let ClientEvent::Send(request) = event else {
                panic!("land command timed out");
            };
            if matches!(request.command, Command::Launch { .. }) {
                let receipt = link.receive(&mut runtime, request).unwrap();
                assert_eq!(receipt.status, ReceiptStatus::Pending);
                assert!(client.receive(receipt).is_none());
                continue;
            }
            attempts += 1;
            if attempts == 1 {
                continue;
            } // Drop request.
            let receipt = link.receive(&mut runtime, request).unwrap();
            if attempts == 2 {
                continue;
            } // Drop acknowledgement.
            let report = client.receive(receipt).unwrap();
            assert_eq!(
                report.result,
                CommandResult::Confirmed(CommandOutcome::Applied)
            );
            receipt_seen = true;
        }
        let ground = frame.truth.unwrap().ground_contact;
        let tick = link.step(&mut runtime, &mut frame, ground).unwrap();
        for receipt in tick.receipts {
            let report = client.receive(receipt).unwrap();
            assert!(matches!(report.request.command, Command::Launch { .. }));
            assert_eq!(
                report.result,
                CommandResult::Confirmed(CommandOutcome::Applied)
            );
            launch_confirmed = true;
        }
        let recomputed = replay.step(&frame).unwrap();
        if frame.estimate.is_some() {
            assert_eq!(recomputed.control, tick.flight.control);
        }
        rotors = tick.flight.control.unwrap().rotor_thrust_fraction;
        // Ignore every sensor or estimate packet in this delivery test.
        for telemetry in tick.telemetry {
            match telemetry.payload {
                TelemetryPayload::Event(FlightEvent::LandingStarted(
                    LandingReason::RemoteCommand,
                )) => land_events += 1,
                TelemetryPayload::Event(FlightEvent::Touchdown) => touchdown = true,
                _ => {}
            }
        }
        if touchdown {
            assert!(frame.motors_inhibited);
            assert_eq!(rotors, [0.; 4]);
            break;
        }
    }
    assert_eq!(attempts, 3);
    assert!(launch_confirmed && receipt_seen && touchdown);
    assert_eq!(land_events, 1);
}

#[test]
fn touchdown_latches_off_even_when_carried_and_requires_a_fresh_launch() {
    let header = mission_header();
    let mut runtime = MissionRuntime::new(&header).unwrap();
    let mut link = FlightLink::new(SESSION);

    let premature = request(0, Command::Launch { launch_epoch: 0 });
    assert_eq!(
        link.receive(&mut runtime, premature).unwrap().status,
        ReceiptStatus::Finished(CommandOutcome::Rejected(Rejection::LaunchNotReady))
    );
    for index in 0..60 {
        let mut frame = stationary_frame(index * 10_000);
        let tick = link.step(&mut runtime, &mut frame, true).unwrap();
        assert!(tick.flight.motors_inhibited && frame.motors_inhibited);
        assert_eq!(frame.control.unwrap().rotor_thrust_fraction, [0.; 4]);
    }
    assert_eq!(
        runtime.status(),
        FlightStatus::Off {
            launch_epoch: 0,
            ready: true
        }
    );
    let launch = request(1, Command::Launch { launch_epoch: 0 });
    assert_eq!(
        link.receive(&mut runtime, launch).unwrap().status,
        ReceiptStatus::Pending
    );
    assert_eq!(runtime.status(), FlightStatus::LaunchPending);
    let mut frame = stationary_frame(600_000);
    let tick = link.step(&mut runtime, &mut frame, true).unwrap();
    assert_eq!(
        tick.receipts[0].status,
        ReceiptStatus::Finished(CommandOutcome::Applied)
    );
    assert_eq!(runtime.status(), FlightStatus::Flying);
    assert!(!tick.flight.motors_inhibited);
    assert!(
        frame
            .control
            .unwrap()
            .rotor_thrust_fraction
            .iter()
            .all(|&r| r > 0.)
    );

    assert_eq!(
        link.receive(&mut runtime, request(2, Command::LandNow))
            .unwrap()
            .status,
        ReceiptStatus::Finished(CommandOutcome::Applied)
    );
    let mut descending = stationary_frame(610_000);
    link.step(&mut runtime, &mut descending, false).unwrap();
    let mut touchdown = stationary_frame(620_000);
    let tick = link.step(&mut runtime, &mut touchdown, true).unwrap();
    assert!(tick.flight.motors_inhibited);
    assert_eq!(runtime.touchdown_us(), Some(touchdown.t_us));
    assert_eq!(
        runtime.status(),
        FlightStatus::Off {
            launch_epoch: 1,
            ready: false
        }
    );

    // A repeated successful launch receipt and a new packet with the old epoch
    // must both leave the motors off.
    assert_eq!(
        link.receive(&mut runtime, launch).unwrap().status,
        ReceiptStatus::Finished(CommandOutcome::Applied)
    );
    assert_eq!(
        link.receive(
            &mut runtime,
            request(3, Command::Launch { launch_epoch: 0 })
        )
        .unwrap()
        .status,
        ReceiptStatus::Finished(CommandOutcome::Rejected(Rejection::StaleLaunchEpoch))
    );

    for index in 63..95 {
        let mut carried = stationary_frame(index * 10_000);
        carried.imu.as_mut().unwrap().gyro_rad_s.x = 0.7;
        carried.gps_position_m = Some(Vec3::new(300., 12., 1.));
        let tick = link.step(&mut runtime, &mut carried, false).unwrap();
        assert!(tick.flight.motors_inhibited);
        assert_eq!(carried.control.unwrap().rotor_thrust_fraction, [0.; 4]);
        assert_eq!(
            runtime.status(),
            FlightStatus::Off {
                launch_epoch: 1,
                ready: false
            }
        );
    }
    assert_eq!(
        link.receive(
            &mut runtime,
            request(4, Command::Launch { launch_epoch: 1 })
        )
        .unwrap()
        .status,
        ReceiptStatus::Finished(CommandOutcome::Rejected(Rejection::LaunchNotReady))
    );

    let mut replay = Pipeline::new(&header, true).unwrap();
    for index in 95..145 {
        let mut grounded = stationary_frame(index * 10_000);
        grounded.gps_position_m = Some(Vec3::new(300., 12., 0.));
        let tick = link.step(&mut runtime, &mut grounded, true).unwrap();
        assert!(tick.flight.motors_inhibited);
        assert_eq!(grounded.estimator_reset, index == 95);
        let replayed = replay.step(&grounded).unwrap();
        assert_eq!(replayed.estimate, grounded.estimate);
        assert_eq!(replayed.control, grounded.control);
    }
    assert_eq!(
        runtime.status(),
        FlightStatus::Off {
            launch_epoch: 1,
            ready: true
        }
    );
    let relaunch = request(5, Command::Launch { launch_epoch: 1 });
    assert_eq!(
        link.receive(&mut runtime, relaunch).unwrap().status,
        ReceiptStatus::Pending
    );
    let mut frame = stationary_frame(1_450_000);
    frame.gps_position_m = Some(Vec3::new(300., 12., 0.));
    let tick = link.step(&mut runtime, &mut frame, true).unwrap();
    assert_eq!(
        tick.receipts[0].status,
        ReceiptStatus::Finished(CommandOutcome::Applied)
    );
    assert_eq!(runtime.status(), FlightStatus::Flying);
    assert_eq!(runtime.touchdown_us(), None);
    assert!(frame.landing_reason.is_none());
    assert_eq!(frame.setpoint.unwrap().position_m, Vec3::new(300., 12., 5.));
    assert!(!tick.flight.motors_inhibited);
}

#[test]
fn launch_is_cancelled_if_ground_contact_disappears_before_activation() {
    let mut runtime = MissionRuntime::new(&mission_header()).unwrap();
    let mut link = FlightLink::new(SESSION);
    for index in 0..50 {
        link.step(&mut runtime, &mut stationary_frame(index * 10_000), true)
            .unwrap();
    }
    let launch = request(0, Command::Launch { launch_epoch: 0 });
    assert_eq!(
        link.receive(&mut runtime, launch).unwrap().status,
        ReceiptStatus::Pending
    );
    let mut frame = stationary_frame(500_000);
    let tick = link.step(&mut runtime, &mut frame, false).unwrap();
    assert!(tick.flight.motors_inhibited);
    assert_eq!(frame.control.unwrap().rotor_thrust_fraction, [0.; 4]);
    assert_eq!(
        tick.receipts[0].status,
        ReceiptStatus::Finished(CommandOutcome::Rejected(Rejection::LaunchNotReady))
    );
    assert_eq!(
        runtime.status(),
        FlightStatus::Off {
            launch_epoch: 1,
            ready: false
        }
    );
    assert_eq!(
        link.receive(&mut runtime, launch).unwrap(),
        tick.receipts[0]
    );
}

#[test]
fn land_command_revokes_a_pending_launch() {
    let mut runtime = MissionRuntime::new(&mission_header()).unwrap();
    let mut link = FlightLink::new(SESSION);
    for index in 0..50 {
        link.step(&mut runtime, &mut stationary_frame(index * 10_000), true)
            .unwrap();
    }
    let launch = request(0, Command::Launch { launch_epoch: 0 });
    assert_eq!(
        link.receive(&mut runtime, launch).unwrap().status,
        ReceiptStatus::Pending
    );
    assert_eq!(
        link.receive(&mut runtime, request(1, Command::LandNow))
            .unwrap()
            .status,
        ReceiptStatus::Finished(CommandOutcome::Applied)
    );

    let mut frame = stationary_frame(500_000);
    let tick = link.step(&mut runtime, &mut frame, true).unwrap();
    assert!(tick.flight.motors_inhibited);
    assert_eq!(frame.control.unwrap().rotor_thrust_fraction, [0.; 4]);
    assert_eq!(
        tick.receipts,
        [CommandReceipt {
            id: launch.id,
            status: ReceiptStatus::Finished(CommandOutcome::Rejected(Rejection::LaunchCancelled)),
        }]
    );
    assert!(matches!(
        runtime.status(),
        FlightStatus::Off {
            launch_epoch: 1,
            ..
        }
    ));
}

#[test]
fn off_status_is_republished_if_the_previous_packet_was_lost() {
    let mut runtime = MissionRuntime::new(&mission_header()).unwrap();
    let mut link = FlightLink::new(SESSION);
    let mut status_times = Vec::new();
    for t_us in [0, 500_000, 1_000_000] {
        let mut frame = Frame {
            t_us,
            ..Frame::default()
        };
        for message in link.step(&mut runtime, &mut frame, true).unwrap().telemetry {
            if let TelemetryPayload::Status(status) = message.payload {
                assert_eq!(
                    status,
                    FlightStatus::Off {
                        launch_epoch: 0,
                        ready: false
                    }
                );
                status_times.push(message.t_us);
            }
        }
    }
    assert_eq!(status_times, [0, 1_000_000]);
}

fn stationary_frame(t_us: u64) -> Frame {
    Frame {
        t_us,
        imu: Some(Imu {
            magnetometer_ut: None,
            gyro_rad_s: Vec3::zeros(),
            accel_m_s2: Vec3::z() * GRAVITY,
        }),
        gps_position_m: Some(Vec3::zeros()),
        pressure_pa: Some(101_325.),
        ..Frame::default()
    }
}

#[test]
fn gps_fusion_commands_leave_raw_safety_and_telemetry_intact() {
    let header = mission_header();
    let mut runtime = MissionRuntime::new(&header).unwrap();
    let mut link = FlightLink::new(SESSION);
    let apply = |runtime: &mut MissionRuntime, link: &mut FlightLink, sequence, command| {
        link.receive(runtime, request(sequence, command))
            .unwrap()
            .status
    };

    assert_eq!(
        apply(
            &mut runtime,
            &mut link,
            1,
            Command::SetGpsFusion { enabled: false }
        ),
        ReceiptStatus::Finished(CommandOutcome::Rejected(Rejection::EstimatorNotReady))
    );
    let mut replay = Pipeline::new(&header, true).unwrap();
    for i in 0..50 {
        let mut frame = stationary_frame(i * 10_000);
        link.step(&mut runtime, &mut frame, true).unwrap();
        replay.step(&frame).unwrap();
    }
    assert_eq!(
        apply(
            &mut runtime,
            &mut link,
            2,
            Command::Launch { launch_epoch: 0 }
        ),
        ReceiptStatus::Pending
    );
    let mut launch_frame = stationary_frame(500_000);
    let launch_tick = link.step(&mut runtime, &mut launch_frame, true).unwrap();
    assert_eq!(
        launch_tick.receipts[0].status,
        ReceiptStatus::Finished(CommandOutcome::Applied)
    );
    replay.step(&launch_frame).unwrap();
    assert_eq!(
        apply(
            &mut runtime,
            &mut link,
            4,
            Command::SetGpsFusion { enabled: false }
        ),
        ReceiptStatus::Finished(CommandOutcome::Applied)
    );
    assert_eq!(
        apply(
            &mut runtime,
            &mut link,
            3,
            Command::SetGpsFusion { enabled: true }
        ),
        ReceiptStatus::Finished(CommandOutcome::Rejected(Rejection::Superseded))
    );

    let mut frame = stationary_frame(510_000);
    frame.gps_position_m = Some(Vec3::new(300., 0., 0.));
    let tick = link.step(&mut runtime, &mut frame, false).unwrap();
    let recomputed = replay.step(&frame).unwrap();
    assert_eq!(tick.flight.estimate, recomputed.estimate);
    assert_eq!(tick.flight.control, recomputed.control);
    assert!(frame.gps_fusion_disabled);
    assert_eq!(frame.estimate.unwrap().health, Health::Inertial);
    assert_eq!(frame.landing_reason, Some(LandingReason::GeofenceBreach));
    assert!(tick.telemetry.iter().any(|message|
        matches!(message.payload, TelemetryPayload::Sensors { gps_position_m: Some(position), .. } if position.x == 300.)));
    assert!(tick.telemetry.iter().any(|message| message.payload
        == TelemetryPayload::Event(FlightEvent::GpsFusionChanged { enabled: false })));
    for message in tick.telemetry {
        let bytes = rmp_serde::to_vec_named(&message).unwrap();
        assert_eq!(rmp_serde::from_slice::<Telemetry>(&bytes).unwrap(), message);

        // serde_json::Value writes floats as f64, reproducing the prior wire width.
        let wide = rmp_serde::to_vec_named(&serde_json::to_value(message).unwrap()).unwrap();
        let float_count = match message.payload {
            TelemetryPayload::Sensors { .. } => 10,
            TelemetryPayload::Estimate(_) => 29,
            TelemetryPayload::MagnetometerCalibration(
                quadcopter::magnetometer::CalibrationStatus::Calibrated(calibration),
            ) => 6 + 3 * usize::from(calibration.cross_axis != Vec3::zeros()),
            TelemetryPayload::Event(_)
            | TelemetryPayload::Status(_)
            | TelemetryPayload::MagnetometerCalibration(_) => 0,
        };
        assert_eq!(wide.len() - bytes.len(), 4 * float_count);
        assert_eq!(rmp_serde::from_slice::<Telemetry>(&wide).unwrap(), message);
    }
}

#[test]
fn bad_sensor_data_on_touchdown_cannot_leave_motors_armed() {
    let mut runtime = MissionRuntime::new(&mission_header()).unwrap();
    for index in 0..50 {
        runtime
            .step(&mut stationary_frame(index * 10_000), true)
            .unwrap();
    }
    runtime.request_launch(0).unwrap();
    runtime.step(&mut stationary_frame(500_000), true).unwrap();
    assert!(matches!(runtime.status(), FlightStatus::Flying));
    runtime.request_landing();
    runtime.step(&mut stationary_frame(510_000), false).unwrap();

    let mut touchdown = stationary_frame(520_000);
    touchdown.pressure_pa = Some(f32::NAN);
    assert!(runtime.step(&mut touchdown, true).is_err());
    assert!(touchdown.motors_inhibited);
    assert_eq!(runtime.touchdown_us(), Some(520_000));
    assert!(matches!(
        runtime.status(),
        FlightStatus::Off {
            launch_epoch: 1,
            ..
        }
    ));

    let output = runtime.step(&mut stationary_frame(530_000), false).unwrap();
    assert!(output.motors_inhibited);
    assert_eq!(output.control.unwrap().rotor_thrust_fraction, [0.; 4]);
}

#[test]
fn calibration_reports_to_all_clients_and_retries_receipts_for_the_issuer() {
    use quadcopter::magnetometer::{CalibrationStatus, MagneticField};

    let header = mission_header();
    let mut runtime = MissionRuntime::new(&header).unwrap();
    let mut replay = Pipeline::new(&header, true).unwrap();
    let mut link = FlightLink::new(SESSION);
    assert!(link.register_session(SESSION + 1));
    assert!(!link.register_session(SESSION + 1));
    let mut ground = CommandClient::new(SESSION, RetryPolicy::default()).unwrap();
    let mut onboard = CommandClient::new(SESSION + 1, RetryPolicy::default()).unwrap();
    let calibration_id = ground.submit(Command::CalibrateMagnetometer, 0).unwrap();
    let request = next_request(&mut ground, 0);
    let pending = link.receive(&mut runtime, request).unwrap();
    assert_eq!(pending.status, ReceiptStatus::Pending);
    assert!(ground.receive(pending).is_none());

    let launch_id = onboard
        .submit(Command::Launch { launch_epoch: 0 }, 0)
        .unwrap();
    assert_eq!(launch_id.sequence, calibration_id.sequence);
    let launch = next_request(&mut onboard, 0);
    let receipt = link.receive(&mut runtime, launch).unwrap();
    assert!(ground.receive(receipt).is_none());
    assert_eq!(
        onboard.receive(receipt).unwrap().result,
        CommandResult::Confirmed(CommandOutcome::Rejected(Rejection::CalibrationInProgress))
    );

    let offset = Vec3::new(8., -15., 10.);
    let gain = quadcopter::Matrix3::new(1.2, 0.18, 0.05, 0.18, 0.8, -0.09, 0.05, -0.09, 1.1);
    let expected_correction = gain.try_inverse().unwrap();
    let strength = MagneticField::default().strength_ut;
    let mut terminal = None;
    for i in 0..80 {
        let mut frame = stationary_frame(12_000_000 + i * 40_000);
        let direction = match i % 14 {
            index @ 0..=5 => Vec3::ith(index as usize / 2, if index % 2 == 0 { 1. } else { -1. }),
            index => Vec3::from_fn(|axis, _| {
                if ((index - 6) >> axis) & 1 == 0 {
                    1.
                } else {
                    -1.
                }
            })
            .normalize(),
        };
        frame.imu.as_mut().unwrap().magnetometer_ut = Some(gain * (strength * direction) + offset);
        let tick = link.step(&mut runtime, &mut frame, true).unwrap();
        assert!(tick.flight.motors_inhibited);
        assert_eq!(replay.step(&frame).unwrap().estimate, frame.estimate);
        if i == 0 {
            assert!(tick.telemetry.iter().any(|message| matches!(
                message.payload,
                TelemetryPayload::MagnetometerCalibration(CalibrationStatus::Collecting { instruction, .. })
                    if instruction.text().contains("upside down")
            )));
        }
        if let Some(calibration) = frame.magnetic_calibration {
            assert!((calibration.offset_ut - offset).norm() < 0.001);
            assert!((calibration.correction_matrix() - expected_correction).norm() < 0.001);
            assert!(frame.estimator_reset);
            assert!(tick.telemetry.iter().any(|message| message.payload
                == TelemetryPayload::MagnetometerCalibration(CalibrationStatus::Calibrated(
                    calibration
                ))));
            terminal = Some(tick.receipts[0]);
            break;
        }
    }
    // Ignore the completion message and recover its receipt on the next retry.
    let retry = next_request(&mut ground, 16_000_000);
    let receipt = link.receive(&mut runtime, retry).unwrap();
    assert_eq!(Some(receipt), terminal);
    assert_eq!(receipt.id, calibration_id);
    assert_eq!(
        ground.receive(receipt).unwrap().result,
        CommandResult::Confirmed(CommandOutcome::Applied)
    );

    for i in 0..50 {
        let mut frame = stationary_frame(16_000_000 + i * 10_000);
        frame.imu.as_mut().unwrap().magnetometer_ut =
            Some(gain * MagneticField::default().enu_ut() + offset);
        link.step(&mut runtime, &mut frame, true).unwrap();
        assert_eq!(replay.step(&frame).unwrap().estimate, frame.estimate);
        if let Some(estimate) = frame.estimate {
            assert!(estimate.magnetic_heading_aiding);
        }
    }
    assert!(matches!(
        runtime.status(),
        FlightStatus::Off { ready: true, .. }
    ));
}

#[test]
fn calibration_failure_reports_a_timeout_to_the_issuer() {
    use quadcopter::magnetometer::CalibrationStatus;

    let mut runtime = MissionRuntime::new(&mission_header()).unwrap();
    let mut link = FlightLink::new(SESSION);
    let request = request(0, Command::CalibrateMagnetometer);
    assert_eq!(
        link.receive(&mut runtime, request).unwrap().status,
        ReceiptStatus::Pending
    );
    link.step(&mut runtime, &mut stationary_frame(0), true)
        .unwrap();
    let mut end = stationary_frame(60_000_000);
    let tick = link.step(&mut runtime, &mut end, true).unwrap();
    assert!(end.magnetic_calibration.is_none());
    assert!(tick.flight.motors_inhibited);
    assert!(tick.telemetry.iter().any(|message| message.payload
        == TelemetryPayload::MagnetometerCalibration(CalibrationStatus::TimedOut)));
    assert_eq!(
        tick.receipts[0].status,
        ReceiptStatus::Finished(CommandOutcome::Rejected(Rejection::CalibrationTimedOut))
    );
}

#[test]
fn first_geographic_fix_records_wmm_for_replay() {
    let header = mission_header();
    let mut runtime = MissionRuntime::new(&header).unwrap();
    runtime.set_boot_date(quadcopter::wmm::Date::from_ordinal_date(2026, 1).unwrap());
    let mut first = stationary_frame(0);
    first.gps_geographic = Some(quadcopter::geodesy::GeographicOrigin {
        latitude_deg: -77.102876,
        longitude_deg: 39.01,
        altitude_m: 0.,
    });
    runtime.step(&mut first, true).unwrap();
    let sample = first.wmm_sample.unwrap();
    assert_eq!(Some(sample.location), first.gps_geographic);
    let mut later = stationary_frame(10_000);
    later.gps_geographic = first.gps_geographic;
    runtime.step(&mut later, true).unwrap();
    assert!(later.wmm_sample.is_none());

    let mut bytes = Vec::new();
    let mut writer = quadcopter::recording::Writer::new(&mut bytes, &header).unwrap();
    writer.write_frame(&first).unwrap();
    writer.finish().unwrap();
    let mut reader = quadcopter::recording::Reader::new(bytes.as_slice()).unwrap();
    assert_eq!(
        reader.next_frame().unwrap().unwrap().wmm_sample,
        Some(sample)
    );
}
