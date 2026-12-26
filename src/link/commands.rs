use crate::{Result, magnetometer::CALIBRATION_TIMEOUT_US};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

const MAX_PENDING: usize = 32;
const RECEIPT_WINDOW: u64 = 256;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct CommandId {
    pub session: u64,
    pub sequence: u64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Command {
    Launch { launch_epoch: u64 },
    LandNow,
    SetGpsFusion { enabled: bool },
    CalibrateMagnetometer,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct CommandRequest {
    pub id: CommandId,
    pub command: Command,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Rejection {
    Unsupported,
    EstimatorNotReady,
    Busy,
    Superseded,
    AlreadyActive,
    StaleLaunchEpoch,
    LaunchNotReady,
    LaunchOutsideGeofence,
    LaunchCancelled,
    CalibrationRequiresMotorsOff,
    CalibrationInProgress,
    CalibrationTimedOut,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CommandOutcome {
    Applied,
    Rejected(Rejection),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ReceiptStatus {
    Pending,
    Finished(CommandOutcome),
    OutcomeUnavailable,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct CommandReceipt {
    pub id: CommandId,
    pub status: ReceiptStatus,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CommandResult {
    Confirmed(CommandOutcome),
    TimedOut,
    OutcomeUnavailable,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CommandReport {
    pub request: CommandRequest,
    pub result: CommandResult,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ClientEvent {
    Send(CommandRequest),
    Report(CommandReport),
}

#[derive(Clone, Copy, Debug)]
pub struct RetryPolicy {
    pub interval_us: u64,
    pub timeout_us: u64,
}

impl Default for RetryPolicy {
    fn default() -> Self {
        Self {
            interval_us: 250_000,
            timeout_us: 10_000_000,
        }
    }
}

struct Pending {
    request: CommandRequest,
    next_send_us: u64,
    deadline_us: u64,
}

/// Issuer side. Timestamps come from the caller's monotonic clock.
pub struct CommandClient {
    session: u64,
    next_sequence: u64,
    policy: RetryPolicy,
    pending: BTreeMap<u64, Pending>,
}

impl CommandClient {
    pub fn new(session: u64, policy: RetryPolicy) -> Result<Self> {
        if policy.interval_us == 0 || policy.timeout_us <= policy.interval_us {
            return Err(
                "command retry interval must be positive and shorter than the timeout".into(),
            );
        }
        Ok(Self {
            session,
            next_sequence: 0,
            policy,
            pending: BTreeMap::new(),
        })
    }

    /// Queue for transmission on the next poll. Keep the same session for retries.
    pub fn submit(&mut self, command: Command, now_us: u64) -> Result<CommandId> {
        let limit = MAX_PENDING - usize::from(command != Command::LandNow);
        if self.pending.len() >= limit {
            return Err("too many commands awaiting confirmation".into());
        }
        let id = CommandId {
            session: self.session,
            sequence: self.next_sequence,
        };
        let operation_us = match command {
            Command::CalibrateMagnetometer => CALIBRATION_TIMEOUT_US,
            _ => 0,
        };
        let deadline_us = now_us
            .checked_add(self.policy.timeout_us)
            .and_then(|deadline| deadline.checked_add(operation_us))
            .ok_or("command deadline overflow")?;
        self.next_sequence = self
            .next_sequence
            .checked_add(1)
            .ok_or("command sequence exhausted")?;
        self.pending.insert(
            id.sequence,
            Pending {
                request: CommandRequest { id, command },
                next_send_us: now_us,
                deadline_us,
            },
        );
        Ok(id)
    }

    /// Emit due requests and terminal reports. A timeout does not prove non-execution.
    pub fn poll(&mut self, now_us: u64) -> Vec<ClientEvent> {
        let mut events = Vec::new();
        self.pending.retain(|_, pending| {
            if now_us >= pending.deadline_us {
                events.push(ClientEvent::Report(CommandReport {
                    request: pending.request,
                    result: CommandResult::TimedOut,
                }));
                return false;
            }
            if now_us >= pending.next_send_us {
                events.push(ClientEvent::Send(pending.request));
                pending.next_send_us = now_us.saturating_add(self.policy.interval_us);
            }
            true
        });
        events
    }

    pub fn receive(&mut self, receipt: CommandReceipt) -> Option<CommandReport> {
        if receipt.id.session != self.session {
            return None;
        }
        let result = match receipt.status {
            ReceiptStatus::Pending => return None,
            ReceiptStatus::Finished(outcome) => CommandResult::Confirmed(outcome),
            ReceiptStatus::OutcomeUnavailable => CommandResult::OutcomeUnavailable,
        };
        self.pending
            .remove(&receipt.id.sequence)
            .map(|pending| CommandReport {
                request: pending.request,
                result,
            })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Arrival {
    Execute(CommandRequest),
    Reply(CommandReceipt),
}

/// Receiver side. Commands may arrive in any order within the receipt window.
/// Older commands are never executed again, even after their outcomes age out.
pub struct CommandInbox {
    session: u64,
    high_sequence: Option<u64>,
    commands: BTreeMap<u64, (Command, ReceiptStatus)>,
    active: usize,
}

impl CommandInbox {
    pub fn new(session: u64) -> Self {
        Self {
            session,
            high_sequence: None,
            commands: BTreeMap::new(),
            active: 0,
        }
    }

    fn first_retained(&self) -> u64 {
        self.high_sequence
            .unwrap_or(0)
            .saturating_sub(RECEIPT_WINDOW - 1)
    }

    pub fn receive(&mut self, request: CommandRequest) -> Option<Arrival> {
        let id = request.id;
        if id.session != self.session {
            return None;
        }
        if let Some(&(command, status)) = self.commands.get(&id.sequence) {
            return (command == request.command)
                .then_some(Arrival::Reply(CommandReceipt { id, status }));
        }
        if id.sequence < self.first_retained() {
            return Some(Arrival::Reply(CommandReceipt {
                id,
                status: ReceiptStatus::OutcomeUnavailable,
            }));
        }
        if self.high_sequence.is_none_or(|high| id.sequence > high) {
            self.high_sequence = Some(id.sequence);
            let first = self.first_retained();
            self.commands.retain(|&sequence, (_, status)| {
                sequence >= first || *status == ReceiptStatus::Pending
            });
        }
        let limit = MAX_PENDING - usize::from(request.command != Command::LandNow);
        if self.active >= limit {
            let status = ReceiptStatus::Finished(CommandOutcome::Rejected(Rejection::Busy));
            self.commands.insert(id.sequence, (request.command, status));
            return Some(Arrival::Reply(CommandReceipt { id, status }));
        }
        self.commands
            .insert(id.sequence, (request.command, ReceiptStatus::Pending));
        self.active += 1;
        Some(Arrival::Execute(request))
    }

    /// Finish a previously dispatched command, from this tick or a later one.
    pub fn finish(&mut self, id: CommandId, outcome: CommandOutcome) -> Option<CommandReceipt> {
        if id.session != self.session {
            return None;
        }
        let first = self.first_retained();
        let (_, status) = self.commands.get_mut(&id.sequence)?;
        if *status != ReceiptStatus::Pending {
            return None;
        }
        *status = ReceiptStatus::Finished(outcome);
        self.active -= 1;
        if id.sequence < first {
            self.commands.remove(&id.sequence);
        }
        Some(CommandReceipt {
            id,
            status: ReceiptStatus::Finished(outcome),
        })
    }
}
