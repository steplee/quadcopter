use super::{
    Arrival, Command, CommandId, CommandInbox, CommandOutcome, CommandReceipt, CommandRequest,
    ReceiptStatus, Rejection,
};
use crate::{
    Result, Vec3,
    mission::LandingReason,
    pipeline::Output,
    recording::Frame,
    runtime::{LaunchRejection, MissionRuntime},
    telemetry::{Estimate, FlightStatus, Imu},
};
use serde::{Deserialize, Serialize};

const STATUS_INTERVAL_US: u64 = 1_000_000;

/// Best-effort telemetry has a data timestamp and no delivery sequence.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Telemetry {
    pub t_us: u64,
    pub payload: TelemetryPayload,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TelemetryPayload {
    Sensors {
        imu: Option<Imu>,
        gps_position_m: Option<Vec3>,
        pressure_pa: Option<f32>,
    },
    Estimate(Estimate),
    Status(FlightStatus),
    Event(FlightEvent),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FlightEvent {
    Launched,
    LaunchCancelled,
    LandingStarted(LandingReason),
    Touchdown,
    GpsFusionChanged { enabled: bool },
}

pub struct LinkTick {
    pub flight: Output,
    pub telemetry: Vec<Telemetry>,
    pub receipts: Vec<CommandReceipt>,
}

/// Adapter for the built-in mission runtime. The caller moves messages over
/// its link and decides which best-effort telemetry to send.
pub struct FlightLink {
    inbox: CommandInbox,
    newest_gps_sequence: Option<u64>,
    landing_reason: Option<LandingReason>,
    gps_fusion_disabled: bool,
    last_touchdown_us: Option<u64>,
    pending_launch: Option<CommandId>,
    last_status: Option<(u64, FlightStatus)>,
}

impl FlightLink {
    pub fn new(session: u64) -> Self {
        Self {
            inbox: CommandInbox::new(session),
            newest_gps_sequence: None,
            landing_reason: None,
            gps_fusion_disabled: false,
            last_touchdown_us: None,
            pending_launch: None,
            last_status: None,
        }
    }

    pub fn receive(
        &mut self,
        runtime: &mut MissionRuntime,
        request: CommandRequest,
    ) -> Option<CommandReceipt> {
        match self.inbox.receive(request)? {
            Arrival::Reply(receipt) => Some(receipt),
            Arrival::Execute(request) => {
                let outcome = match request.command {
                    Command::Launch { launch_epoch } => {
                        match runtime.request_launch(launch_epoch) {
                            Ok(()) => {
                                self.pending_launch = Some(request.id);
                                return Some(CommandReceipt {
                                    id: request.id,
                                    status: ReceiptStatus::Pending,
                                });
                            }
                            Err(reason) => launch_outcome(Err(reason)),
                        }
                    }
                    Command::LandNow => {
                        runtime.request_landing();
                        CommandOutcome::Applied
                    }
                    Command::SetGpsFusion { enabled } => {
                        let sequence = request.id.sequence;
                        if self.newest_gps_sequence.is_some_and(|last| sequence < last) {
                            CommandOutcome::Rejected(Rejection::Superseded)
                        } else {
                            self.newest_gps_sequence = Some(sequence);
                            if runtime.set_gps_fusion(enabled) {
                                CommandOutcome::Applied
                            } else {
                                CommandOutcome::Rejected(Rejection::EstimatorNotReady)
                            }
                        }
                    }
                    Command::CalibrateMagnetometer => {
                        CommandOutcome::Rejected(Rejection::Unsupported)
                    }
                };
                self.inbox.finish(request.id, outcome)
            }
        }
    }

    pub fn step(
        &mut self,
        runtime: &mut MissionRuntime,
        frame: &mut Frame,
        ground_contact: bool,
    ) -> Result<LinkTick> {
        let flight = runtime.step(frame, ground_contact)?;
        let mut receipts = Vec::new();
        let mut messages = Vec::new();
        let mut push = |payload| {
            messages.push(Telemetry {
                t_us: frame.t_us,
                payload,
            })
        };
        if frame.imu.is_some() || frame.gps_position_m.is_some() || frame.pressure_pa.is_some() {
            push(TelemetryPayload::Sensors {
                imu: frame.imu,
                gps_position_m: frame.gps_position_m,
                pressure_pa: frame.pressure_pa,
            });
        }
        let status = runtime.status();
        if self.last_status.is_none_or(|(time, previous)| {
            status != previous || frame.t_us.saturating_sub(time) >= STATUS_INTERVAL_US
        }) {
            push(TelemetryPayload::Status(status));
            self.last_status = Some((frame.t_us, status));
        }
        if let Some(result) = runtime.take_launch_result() {
            if let Some(id) = self.pending_launch.take()
                && let Some(receipt) = self.inbox.finish(id, launch_outcome(result))
            {
                receipts.push(receipt);
            }
            let event = if result.is_ok() {
                FlightEvent::Launched
            } else {
                FlightEvent::LaunchCancelled
            };
            push(TelemetryPayload::Event(event));
        }
        if let Some(estimate) = frame.estimate {
            push(TelemetryPayload::Estimate(estimate));
        }
        if let Some(reason) = frame.landing_reason
            && self.landing_reason != Some(reason)
        {
            push(TelemetryPayload::Event(FlightEvent::LandingStarted(reason)));
        }
        self.landing_reason = frame.landing_reason;
        if self.gps_fusion_disabled != frame.gps_fusion_disabled {
            self.gps_fusion_disabled = frame.gps_fusion_disabled;
            push(TelemetryPayload::Event(FlightEvent::GpsFusionChanged {
                enabled: !self.gps_fusion_disabled,
            }));
        }
        let touchdown = runtime.touchdown_us();
        if touchdown.is_some() && touchdown != self.last_touchdown_us {
            push(TelemetryPayload::Event(FlightEvent::Touchdown));
        }
        self.last_touchdown_us = touchdown;
        Ok(LinkTick {
            flight,
            telemetry: messages,
            receipts,
        })
    }
}

fn launch_outcome(result: std::result::Result<(), LaunchRejection>) -> CommandOutcome {
    match result {
        Ok(()) => CommandOutcome::Applied,
        Err(reason) => CommandOutcome::Rejected(match reason {
            LaunchRejection::AlreadyActive => Rejection::AlreadyActive,
            LaunchRejection::StaleEpoch => Rejection::StaleLaunchEpoch,
            LaunchRejection::NotReady => Rejection::LaunchNotReady,
            LaunchRejection::OutsideGeofence => Rejection::LaunchOutsideGeofence,
            LaunchRejection::Cancelled => Rejection::LaunchCancelled,
        }),
    }
}
