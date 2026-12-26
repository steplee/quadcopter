use crate::{Result, Vec3, finite};
use nalgebra::{Vector2, Vector3};
use serde::{Deserialize, Serialize};

/// Geographic reference for the origin of recorded local ENU positions.
#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq)]
pub struct GeographicOrigin {
    pub latitude_deg: f64,
    pub longitude_deg: f64,
    pub altitude_m: f32,
}

impl GeographicOrigin {
    pub fn validate(self) -> Result<()> {
        if !(-90. ..=90.).contains(&self.latitude_deg)
            || !(-180. ..=180.).contains(&self.longitude_deg)
            || !self.altitude_m.is_finite()
        {
            return Err("invalid geographic origin".into());
        }
        Ok(())
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq)]
pub struct GeographicPoint {
    pub latitude_deg: f64,
    pub longitude_deg: f64,
}

impl GeographicOrigin {
    pub fn point(self) -> GeographicPoint {
        GeographicPoint {
            latitude_deg: self.latitude_deg,
            longitude_deg: self.longitude_deg,
        }
    }
}

/// Convert geographic positions to the planner and simulator's flat ENU frame. Vertical
/// distance is ellipsoid height above takeoff, independent of Earth curvature.
pub struct LocalFrame {
    origin: GeographicOrigin,
    north: Vector3<f64>,
    east: Vector3<f64>,
    up: Vector3<f64>,
    ecef: Vector3<f64>,
}

impl LocalFrame {
    pub fn new(origin: GeographicOrigin) -> Result<Self> {
        origin.validate()?;
        let (sin_lat, cos_lat) = origin.latitude_deg.to_radians().sin_cos();
        let (sin_lon, cos_lon) = origin.longitude_deg.to_radians().sin_cos();
        Ok(Self {
            origin,
            north: Vector3::new(-sin_lat * cos_lon, -sin_lat * sin_lon, cos_lat),
            east: Vector3::new(-sin_lon, cos_lon, 0.),
            up: Vector3::new(cos_lat * cos_lon, cos_lat * sin_lon, sin_lat),
            ecef: ecef(origin),
        })
    }

    pub fn horizontal(&self, point: GeographicPoint) -> Result<Vector2<f64>> {
        let point = GeographicOrigin {
            latitude_deg: point.latitude_deg,
            longitude_deg: point.longitude_deg,
            altitude_m: self.origin.altitude_m,
        };
        point.validate()?;
        let position = ecef(point);
        if position.dot(&self.up) <= 0. {
            return Err(
                "geographic point is outside the takeoff tangent frame's hemisphere".into(),
            );
        }
        let delta = position - self.ecef;
        let horizontal = Vector2::new(self.east.dot(&delta), self.north.dot(&delta));
        if !horizontal.iter().all(|coordinate| coordinate.is_finite()) {
            return Err("geographic point is outside the local frame's numeric range".into());
        }
        Ok(horizontal)
    }

    pub fn position(&self, point: GeographicOrigin) -> Result<Vec3> {
        let horizontal = self.horizontal(point.point())?;
        let position = horizontal
            .cast::<f32>()
            .push(point.altitude_m - self.origin.altitude_m);
        if !finite(&position) {
            return Err("geographic position is outside the local frame's numeric range".into());
        }
        Ok(position)
    }
}

fn ecef(point: GeographicOrigin) -> Vector3<f64> {
    const SEMI_MAJOR_M: f64 = 6_378_137.;
    const FLATTENING: f64 = 1. / 298.257_223_563;
    const ECCENTRICITY_SQ: f64 = FLATTENING * (2. - FLATTENING);
    let (sin_lat, cos_lat) = point.latitude_deg.to_radians().sin_cos();
    let (sin_lon, cos_lon) = point.longitude_deg.to_radians().sin_cos();
    let radius = SEMI_MAJOR_M / (1. - ECCENTRICITY_SQ * sin_lat * sin_lat).sqrt();
    let horizontal = (radius + f64::from(point.altitude_m)) * cos_lat;
    Vector3::new(
        horizontal * cos_lon,
        horizontal * sin_lon,
        (radius * (1. - ECCENTRICITY_SQ) + f64::from(point.altitude_m)) * sin_lat,
    )
}
