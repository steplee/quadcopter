//! Optional actuator-boundary mapping for a PWM-capable ESC.

use crate::{Result, telemetry::Control};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PwmSettings {
    pub minimum_us: u16,
    pub maximum_us: u16,
    pub disarmed_us: u16,
}

pub struct Pwm {
    settings: PwmSettings,
}

impl Pwm {
    pub fn new(settings: PwmSettings) -> Result<Self> {
        if settings.disarmed_us == 0
            || settings.disarmed_us > settings.minimum_us
            || settings.minimum_us >= settings.maximum_us
        {
            return Err("PWM requires 0 < disarmed ≤ minimum < maximum".into());
        }
        Ok(Self { settings })
    }

    /// Return pulse widths in motor order. The runtime owns arming and timing.
    /// Uses a linear mapping to the configured endpoints.
    pub fn pulse_widths_us(&self, command: Option<Control>, armed: bool) -> Result<[u16; 4]> {
        let Some(command) = command.filter(|_| armed) else {
            return Ok([self.settings.disarmed_us; 4]);
        };
        if !command
            .rotor_thrust_fraction
            .iter()
            .all(|r| (0. ..=1.).contains(r))
        {
            return Err("invalid normalized rotor command".into());
        }
        let span = f32::from(self.settings.maximum_us - self.settings.minimum_us);
        Ok(command
            .rotor_thrust_fraction
            .map(|fraction| self.settings.minimum_us + (fraction * span).round() as u16))
    }
}
