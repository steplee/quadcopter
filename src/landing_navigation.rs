//! Direct navigation feedback for a safety landing, independent of EKF position.

use crate::{
    Vec3,
    telemetry::{Estimate, Observation, Setpoint},
};

const GPS_FEEDBACK_MAX_AGE_US: u64 = 1_000_000;
const BARO_MAX_AGE_US: u64 = 500_000;

#[derive(Clone, Copy, Debug)]
pub struct GpsFix {
    pub t_us: u64,
    pub position_m: Vec3,
}

#[derive(Clone, Copy)]
struct Altitude {
    t_us: u64,
    position_m: f32,
    rate_m_s: f32,
}

#[derive(Default)]
pub struct LandingNavigation {
    gps: Option<GpsFix>,
    gps_velocity_m_s: Vec3,
    baro: Option<Altitude>,
}

impl LandingNavigation {
    pub fn observe(&mut self, observation: &Observation) {
        let t_us = observation.t_us;
        if let Some(position_m) = observation.gps_position_m {
            self.gps_velocity_m_s = self
                .gps
                .filter(|last| {
                    (1..=GPS_FEEDBACK_MAX_AGE_US).contains(&t_us.saturating_sub(last.t_us))
                })
                .map_or_else(Vec3::zeros, |last| {
                    let dt = (t_us - last.t_us) as f32 * 1e-6;
                    let velocity = (position_m - last.position_m) / dt;
                    self.gps_velocity_m_s
                        .lerp(&velocity, 1. - (-dt / 0.6).exp())
                });
            self.gps = Some(GpsFix { t_us, position_m });
        }
        if let Some(measurement) = observation.baro_altitude_m {
            self.baro = Some(
                self.baro
                    .filter(|last| (1..=BARO_MAX_AGE_US).contains(&t_us.saturating_sub(last.t_us)))
                    .map_or(
                        Altitude {
                            t_us,
                            position_m: measurement,
                            rate_m_s: 0.,
                        },
                        |last| {
                            let dt = (t_us - last.t_us) as f32 * 1e-6;
                            let predicted = last.position_m + last.rate_m_s * dt;
                            let residual = measurement - predicted;
                            // A lightly damped altitude/rate tracker rejects pressure sample jitter.
                            let alpha = 1. - (-dt / 0.18).exp();
                            Altitude {
                                t_us,
                                position_m: predicted + alpha * residual,
                                rate_m_s: last.rate_m_s + alpha * alpha * 0.45 / dt * residual,
                            }
                        },
                    ),
            );
        }
    }

    pub fn latest_gps(&self) -> Option<GpsFix> {
        self.gps
    }

    fn fresh_gps(&self, t_us: u64) -> Option<GpsFix> {
        self.gps
            .filter(|fix| t_us.saturating_sub(fix.t_us) <= GPS_FEEDBACK_MAX_AGE_US)
    }

    fn fresh_baro(&self, t_us: u64) -> Option<Altitude> {
        self.baro
            .filter(|altitude| t_us.saturating_sub(altitude.t_us) <= BARO_MAX_AGE_US)
    }

    pub fn landing_position(&self, t_us: u64, fallback: Vec3) -> Vec3 {
        let mut position = self.gps.map_or(fallback, |fix| fix.position_m);
        position.z = self.fresh_baro(t_us).map_or_else(
            || {
                self.fresh_gps(t_us)
                    .map_or(fallback.z, |fix| fix.position_m.z)
            },
            |altitude| altitude.position_m,
        );
        position
    }

    /// Keep the attitude solution and replace the position feedback used for
    /// descent. With stale GPS there is no horizontal position correction.
    pub fn feedback(
        &self,
        t_us: u64,
        mut estimate: Estimate,
        target: Setpoint,
        hold_position: bool,
    ) -> Estimate {
        let state = &mut estimate.state;
        let fix = self.fresh_gps(t_us);
        let horizontal = fix
            .filter(|_| hold_position)
            .map_or(target.position_m, |fix| fix.position_m);
        let horizontal_velocity = fix.map_or(Vec3::zeros(), |_| self.gps_velocity_m_s);
        state.position_m.x = horizontal.x;
        state.position_m.y = horizontal.y;
        state.velocity_m_s.x = horizontal_velocity.x;
        state.velocity_m_s.y = horizontal_velocity.y;
        if let Some(altitude) = self.fresh_baro(t_us) {
            state.position_m.z = altitude.position_m;
            state.velocity_m_s.z = altitude.rate_m_s;
        } else if let Some(fix) = fix {
            state.position_m.z = fix.position_m.z;
            state.velocity_m_s.z = self.gps_velocity_m_s.z;
        }
        estimate
    }
}
