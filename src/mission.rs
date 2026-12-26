use crate::{
    Result, Vec3, finite,
    geodesy::{GeographicOrigin, GeographicPoint, LocalFrame},
    geofence::Geofence,
    landing_navigation::{GpsFix, LandingNavigation},
    telemetry::{Estimate, Health, Setpoint},
};
use serde::{Deserialize, Serialize};

pub const DEFAULT_ORIGIN: GeographicOrigin = GeographicOrigin {
    latitude_deg: -77.102876,
    longitude_deg: 39.01,
    altitude_m: 0.,
};
pub const DEFAULT_FENCE_RADIUS_M: f32 = 250.;
pub const DEFAULT_GPS_TIMEOUT_S: f64 = 10.;

fn default_fence_radius() -> Option<f32> {
    Some(DEFAULT_FENCE_RADIUS_M)
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RelativePlan {
    /// Takeoff E/N offset from the local map origin.
    #[serde(default)]
    pub takeoff_en_m: [f32; 2],
    /// E/N/Up displacements from takeoff or the previous waypoint.
    pub legs_m: Vec<Vec3>,
    #[serde(default = "default_fence_radius")]
    pub geofence_radius_m: Option<f32>,
    /// Optional map reference only. Relative planning does not use it.
    pub reference_origin: Option<GeographicOrigin>,
}

impl Default for RelativePlan {
    fn default() -> Self {
        Self {
            takeoff_en_m: [0.; 2],
            legs_m: [
                [0., 0., 5.],
                [20., 0., 0.],
                [0., 10., 0.],
                [-20., 0., 0.],
                [0., -8., 0.],
            ]
            .map(Vec3::from)
            .to_vec(),
            geofence_radius_m: default_fence_radius(),
            reference_origin: None,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct AbsolutePlan {
    pub takeoff: GeographicOrigin,
    pub waypoints: Vec<GeographicOrigin>,
    /// Ordered boundary vertices, without a repeated closing vertex.
    pub geofence: Option<Vec<GeographicPoint>>,
}

impl Default for AbsolutePlan {
    fn default() -> Self {
        let takeoff = DEFAULT_ORIGIN;
        Self {
            takeoff,
            waypoints: [
                [0., 0.],
                [0., 0.0008],
                [0.00009, 0.0008],
                [0.00009, 0.],
                [0.000018, 0.],
            ]
            .map(|[lat, lon]| GeographicOrigin {
                latitude_deg: takeoff.latitude_deg + lat,
                longitude_deg: takeoff.longitude_deg + lon,
                altitude_m: takeoff.altitude_m + 5.,
            })
            .to_vec(),
            geofence: Some(default_polygon(takeoff.point())),
        }
    }
}

/// Nearby sample vertices for the editor. Runtime resolves vertices into ENU.
pub fn default_polygon(center: GeographicPoint) -> Vec<GeographicPoint> {
    let lat = center.latitude_deg.clamp(-89.999, 89.999);
    let lon = center.longitude_deg;
    [
        [-0.0005, -0.002],
        [-0.0005, 0.002],
        [0.0005, 0.002],
        [0.0005, -0.002],
    ]
    .map(|[y, x]| GeographicPoint {
        latitude_deg: lat + y,
        longitude_deg: (lon + x + 180.).rem_euclid(360.) - 180.,
    })
    .to_vec()
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "mode", rename_all = "snake_case")]
pub enum FlightPlan {
    Relative(RelativePlan),
    Absolute(AbsolutePlan),
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(from = "MissionSettingsWire")]
pub struct MissionSettings {
    pub plan: FlightPlan,
    pub initial_yaw_deg: f32,
    pub yaw_deg: f32,
    pub descent_m_s: f32,
    pub gps_timeout_s: f64,
}

impl Default for MissionSettings {
    fn default() -> Self {
        Self {
            plan: FlightPlan::Relative(RelativePlan {
                reference_origin: Some(DEFAULT_ORIGIN),
                ..RelativePlan::default()
            }),
            initial_yaw_deg: 0.,
            yaw_deg: 0.,
            descent_m_s: 0.6,
            gps_timeout_s: DEFAULT_GPS_TIMEOUT_S,
        }
    }
}

// Read v1 recordings that stored cumulative local waypoints directly in mission.
#[derive(Deserialize)]
struct MissionSettingsWire {
    plan: Option<FlightPlan>,
    origin: Option<GeographicOrigin>,
    waypoints: Option<Vec<Vec3>>,
    initial_yaw_deg: Option<f32>,
    yaw_deg: Option<f32>,
    descent_m_s: Option<f32>,
    gps_timeout_s: Option<f64>,
}

impl From<MissionSettingsWire> for MissionSettings {
    fn from(wire: MissionSettingsWire) -> Self {
        let defaults = Self::default();
        let plan = wire.plan.unwrap_or_else(|| {
            if let Some(waypoints) = wire.waypoints {
                let mut previous = Vec3::zeros();
                FlightPlan::Relative(RelativePlan {
                    legs_m: waypoints
                        .into_iter()
                        .map(|point| point - std::mem::replace(&mut previous, point))
                        .collect(),
                    reference_origin: wire.origin,
                    geofence_radius_m: None,
                    ..RelativePlan::default()
                })
            } else {
                defaults.plan
            }
        });
        Self {
            plan,
            initial_yaw_deg: wire.initial_yaw_deg.unwrap_or(defaults.initial_yaw_deg),
            yaw_deg: wire.yaw_deg.unwrap_or(defaults.yaw_deg),
            descent_m_s: wire.descent_m_s.unwrap_or(defaults.descent_m_s),
            gps_timeout_s: wire.gps_timeout_s.unwrap_or(defaults.gps_timeout_s),
        }
    }
}

impl MissionSettings {
    pub fn validate(&self) -> Result<()> {
        self.resolve().map(|_| ())
    }

    fn resolve(&self) -> Result<ResolvedPlan> {
        if !self.initial_yaw_deg.is_finite()
            || !self.yaw_deg.is_finite()
            || !self.descent_m_s.is_finite()
            || self.descent_m_s <= 0.
        {
            return Err("mission heading must be finite and descent speed must be positive".into());
        }
        if !self.gps_timeout_s.is_finite()
            || self.gps_timeout_s <= 0.
            || self.gps_timeout_s >= u64::MAX as f64 / 1e6
        {
            return Err(
                "GPS loss timeout must be positive and representable in microseconds".into(),
            );
        }
        let plan = match &self.plan {
            FlightPlan::Relative(plan) => {
                let [east, north] = plan.takeoff_en_m;
                let takeoff = Vec3::new(east, north, 0.);
                if !finite(&takeoff) {
                    return Err("relative takeoff offsets must be finite".into());
                }
                if let Some(origin) = plan.reference_origin {
                    origin.validate()?;
                }
                let mut position = takeoff;
                let waypoints = plan
                    .legs_m
                    .iter()
                    .map(|leg| {
                        position += leg;
                        position
                    })
                    .collect();
                let fence = plan
                    .geofence_radius_m
                    .map(|radius| Geofence::radius(takeoff.xy(), radius))
                    .transpose()?;
                ResolvedPlan {
                    relative: true,
                    takeoff,
                    waypoints,
                    fence,
                    origin: plan.reference_origin,
                }
            }
            FlightPlan::Absolute(plan) => {
                let local = LocalFrame::new(plan.takeoff)?;
                let waypoints = plan
                    .waypoints
                    .iter()
                    .map(|&point| local.position(point))
                    .collect::<Result<_>>()?;
                let fence = plan
                    .geofence
                    .as_ref()
                    .map(|vertices| {
                        let vertices = vertices
                            .iter()
                            .map(|&point| local.horizontal(point))
                            .collect::<Result<_>>()?;
                        Geofence::polygon(vertices)
                    })
                    .transpose()?;
                ResolvedPlan {
                    relative: false,
                    takeoff: Vec3::zeros(),
                    waypoints,
                    fence,
                    origin: Some(plan.takeoff),
                }
            }
        };
        if plan.waypoints.is_empty() || plan.waypoints.iter().any(|p| !finite(p) || p.z < 0.) {
            return Err("supply at least one finite waypoint at or above takeoff altitude".into());
        }
        Ok(plan)
    }
}

struct ResolvedPlan {
    relative: bool,
    takeoff: Vec3,
    waypoints: Vec<Vec3>,
    fence: Option<Geofence>,
    origin: Option<GeographicOrigin>,
}

const ARRIVAL_RADIUS_M: f32 = 0.4;
const ARRIVAL_SPEED_M_S: f32 = 0.35;
const DWELL_US: u64 = 500_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LandingReason {
    GeofenceBreach,
    GpsTimeout,
    RemoteCommand,
}

impl LandingReason {
    pub fn label(self) -> &'static str {
        match self {
            Self::GeofenceBreach => "Geofence breach",
            Self::GpsTimeout => "GPS timeout",
            Self::RemoteCommand => "Remote land command",
        }
    }
}

struct Descent {
    position: Vec3,
    yaw_rad: f32,
    started_us: u64,
    reason: Option<LandingReason>,
}

/// Plans local setpoints from an estimated state and caller-supplied timestamps.
pub struct Mission {
    plan: ResolvedPlan,
    yaw_rad: f32,
    descent_m_s: f32,
    gps_timeout_us: u64,
    started_us: Option<u64>,
    waypoint: usize,
    settled_since_us: Option<u64>,
    descent: Option<Descent>,
}

impl Mission {
    pub fn new(settings: &MissionSettings) -> Result<Self> {
        Ok(Self {
            plan: settings.resolve()?,
            yaw_rad: settings.yaw_deg.to_radians(),
            descent_m_s: settings.descent_m_s,
            gps_timeout_us: (settings.gps_timeout_s * 1e6).ceil() as u64,
            started_us: None,
            waypoint: 0,
            settled_since_us: None,
            descent: None,
        })
    }

    pub fn takeoff_position(&self) -> Vec3 {
        self.plan.takeoff
    }

    pub fn geographic_origin(&self) -> Option<GeographicOrigin> {
        self.plan.origin
    }

    pub(crate) fn can_launch_at(&self, gps: GpsFix, relaunch: bool) -> bool {
        (relaunch && self.plan.relative) || self.inside_fence(gps)
    }

    pub(crate) fn restart(&mut self, t_us: u64, new_takeoff: Option<Vec3>) {
        if self.plan.relative
            && let Some(fix) = new_takeoff
        {
            let takeoff = Vec3::new(fix.x, fix.y, self.plan.takeoff.z);
            let offset = takeoff - self.plan.takeoff;
            self.plan.takeoff = takeoff;
            for point in &mut self.plan.waypoints {
                *point += offset;
            }
            if let Some(Geofence::Radius { center, .. }) = &mut self.plan.fence {
                *center = takeoff.xy();
            }
        }
        self.started_us = Some(t_us);
        self.waypoint = 0;
        self.settled_since_us = None;
        self.descent = None;
    }

    pub fn setpoint(&self, t_us: u64) -> Setpoint {
        if let Some(descent) = &self.descent {
            let elapsed = t_us.saturating_sub(descent.started_us) as f32 * 1e-6;
            let mut position_m = descent.position;
            position_m.z = (position_m.z - elapsed * self.descent_m_s).max(0.);
            Setpoint {
                position_m,
                yaw_rad: descent.yaw_rad,
            }
        } else {
            Setpoint {
                position_m: self.plan.waypoints[self.waypoint],
                yaw_rad: self.yaw_rad,
            }
        }
    }

    /// Safety uses the latest raw GPS fix, including fixes the EKF rejected.
    /// A landing reason stays latched even if GPS recovers or re-enters the fence.
    pub fn check_safety(
        &mut self,
        t_us: u64,
        navigation: &LandingNavigation,
        estimate: Option<Estimate>,
    ) {
        let started = *self.started_us.get_or_insert(t_us);
        if self.landing_reason().is_some() {
            return;
        }
        let gps = navigation.latest_gps();
        let outside = gps.is_some_and(|fix| !self.inside_fence(fix));
        let last_fix_us = gps.map_or(started, |fix| fix.t_us);
        let reason = if outside {
            LandingReason::GeofenceBreach
        } else if t_us.saturating_sub(last_fix_us) >= self.gps_timeout_us {
            LandingReason::GpsTimeout
        } else {
            return;
        };
        self.start_landing(t_us, navigation, estimate, reason);
    }

    pub fn request_landing(
        &mut self,
        t_us: u64,
        navigation: &LandingNavigation,
        estimate: Option<Estimate>,
    ) {
        if !self.descending() {
            self.start_landing(t_us, navigation, estimate, LandingReason::RemoteCommand);
        }
    }

    fn start_landing(
        &mut self,
        t_us: u64,
        navigation: &LandingNavigation,
        estimate: Option<Estimate>,
        reason: LandingReason,
    ) {
        let fallback = estimate.map_or(self.plan.takeoff, |estimate| estimate.state.position_m);
        let position = navigation.landing_position(t_us, fallback);
        let yaw_rad = estimate.map_or(self.yaw_rad, |estimate| {
            estimate.state.attitude.euler_angles().2
        });
        self.descent = Some(Descent {
            position,
            yaw_rad,
            started_us: t_us,
            reason: Some(reason),
        });
    }

    fn inside_fence(&self, fix: GpsFix) -> bool {
        self.plan
            .fence
            .as_ref()
            .is_none_or(|fence| fence.contains(fix.position_m))
    }

    pub fn observe(&mut self, t_us: u64, estimate: Option<Estimate>) {
        if self.descending() {
            return;
        }
        let point = self.plan.waypoints[self.waypoint];
        let settled = estimate.is_some_and(|estimate| {
            estimate.health == Health::Tracking
                && (estimate.state.position_m - point).norm() < ARRIVAL_RADIUS_M
                && estimate.state.velocity_m_s.norm() < ARRIVAL_SPEED_M_S
        });
        if !settled {
            self.settled_since_us = None;
        } else if t_us.saturating_sub(*self.settled_since_us.get_or_insert(t_us)) >= DWELL_US {
            self.waypoint += 1;
            self.settled_since_us = None;
            if self.waypoint == self.plan.waypoints.len() {
                self.descent = Some(Descent {
                    position: point,
                    yaw_rad: self.yaw_rad,
                    started_us: t_us,
                    reason: None,
                });
            }
        }
    }

    pub fn descending(&self) -> bool {
        self.descent.is_some()
    }

    pub fn landing_reason(&self) -> Option<LandingReason> {
        self.descent.as_ref().and_then(|descent| descent.reason)
    }
}
