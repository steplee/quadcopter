//! Body-frame magnetic observations, calibration, and the local field reference.

use crate::{Attitude, Matrix3, Vec3, finite};
use nalgebra::{SMatrix, SVector};
use serde::{Deserialize, Serialize};

pub(crate) const CALIBRATION_TIMEOUT_US: u64 = 60_000_000;

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct MagneticField {
    pub strength_ut: f32,
    /// Degrees east of true north.
    pub declination_deg: f32,
    /// Degrees down from horizontal.
    pub inclination_deg: f32,
}

impl Default for MagneticField {
    fn default() -> Self {
        Self {
            strength_ut: 48.,
            declination_deg: 0.,
            inclination_deg: 55.,
        }
    }
}

impl MagneticField {
    pub(crate) fn valid(self) -> bool {
        self.strength_ut.is_finite()
            && self.strength_ut > 0.
            && self.declination_deg.abs() <= 180.
            && self.inclination_deg.abs() < 90.
    }

    pub fn enu_ut(self) -> Vec3 {
        let (east, north) = self.declination_deg.to_radians().sin_cos();
        let (down, horizontal) = self.inclination_deg.to_radians().sin_cos();
        self.strength_ut * Vec3::new(east * horizontal, north * horizontal, -down)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct MagneticCalibration {
    pub offset_ut: Vec3,
    pub scale: Vec3,
    /// Symmetric correction terms XY, XZ, YZ.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub cross_axis: Vec3,
}

fn is_zero(value: &Vec3) -> bool {
    *value == Vec3::zeros()
}

impl Default for MagneticCalibration {
    fn default() -> Self {
        Self {
            offset_ut: Vec3::zeros(),
            scale: Vec3::repeat(1.),
            cross_axis: Vec3::zeros(),
        }
    }
}

impl MagneticCalibration {
    pub(crate) fn valid(self) -> bool {
        finite(&self.offset_ut)
            && finite(&self.scale)
            && finite(&self.cross_axis)
            && self.correction_matrix().cholesky().is_some()
    }

    pub fn correction_matrix(self) -> Matrix3<f32> {
        let xy = self.cross_axis.x;
        let xz = self.cross_axis.y;
        let yz = self.cross_axis.z;
        Matrix3::new(
            self.scale.x,
            xy,
            xz,
            xy,
            self.scale.y,
            yz,
            xz,
            yz,
            self.scale.z,
        )
    }

    pub fn correct(self, reading_ut: Vec3) -> Vec3 {
        self.correction_matrix() * (reading_ut - self.offset_ut)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct CompassSettings {
    pub enabled: bool,
    pub field: MagneticField,
    pub heading_std_deg: f32,
    pub calibration: Option<MagneticCalibration>,
}

impl Default for CompassSettings {
    fn default() -> Self {
        Self {
            enabled: true,
            field: MagneticField::default(),
            heading_std_deg: 5.,
            calibration: None,
        }
    }
}

impl CompassSettings {
    pub(crate) fn valid(self) -> bool {
        self.field.valid()
            && self.heading_std_deg.is_finite()
            && self.heading_std_deg > 0.
            && self.calibration.is_none_or(MagneticCalibration::valid)
    }

    pub(crate) fn corrected(self, raw: Vec3) -> Option<Vec3> {
        let corrected = self.calibration?.correct(raw);
        let ratio = corrected.norm() / self.field.strength_ut;
        (self.enabled && (0.65..=1.35).contains(&ratio)).then_some(corrected)
    }

    pub(crate) fn heading_error(self, attitude: Attitude, corrected: Vec3) -> Option<f32> {
        let world = attitude * corrected;
        let reference = self.field.enu_ut();
        if world.xy().norm() < (0.35 * reference.xy().norm()).max(0.5) {
            return None;
        }
        use std::f32::consts::{PI, TAU};
        let error = reference.y.atan2(reference.x) - world.y.atan2(world.x);
        Some((error + PI).rem_euclid(TAU) - PI)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CalibrationInstruction {
    RotateAllAxes,
}

impl CalibrationInstruction {
    pub fn text(self) -> &'static str {
        match self {
            Self::RotateAllAxes => {
                "With the motors off, turn the quadcopter through a full rotation. Then turn it onto its sides and upside down, rotating through each orientation."
            }
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CalibrationStatus {
    Collecting {
        instruction: CalibrationInstruction,
        samples: u16,
        directions: u8,
    },
    Calibrated(MagneticCalibration),
    TimedOut,
}

pub(crate) struct Calibrator {
    started_us: Option<u64>,
    last_sample_us: Option<u64>,
    points: Vec<Vec3>,
    directions: u8,
    field_strength_ut: f32,
}

impl Calibrator {
    pub fn new(started_us: Option<u64>, field_strength_ut: f32) -> Self {
        Self {
            started_us,
            last_sample_us: None,
            points: Vec::new(),
            directions: 0,
            field_strength_ut,
        }
    }

    pub fn set_field_strength(&mut self, strength_ut: f32) {
        self.field_strength_ut = strength_ut;
    }

    pub fn progress(&self) -> CalibrationStatus {
        CalibrationStatus::Collecting {
            instruction: CalibrationInstruction::RotateAllAxes,
            samples: self.points.len() as u16,
            directions: self.directions,
        }
    }

    pub fn observe(&mut self, t_us: u64, raw: Option<Vec3>) -> CalibrationStatus {
        let start = *self.started_us.get_or_insert(t_us);
        if t_us.saturating_sub(start) >= CALIBRATION_TIMEOUT_US {
            return CalibrationStatus::TimedOut;
        }
        if let Some(raw) = raw
            && self
                .last_sample_us
                .is_none_or(|last| t_us.saturating_sub(last) >= 30_000)
        {
            self.last_sample_us = Some(t_us);
            self.points.push(raw);
            if self.points.len().is_multiple_of(8)
                && let Some(calibration) = self.fit()
            {
                return CalibrationStatus::Calibrated(calibration);
            }
        }
        self.progress()
    }

    fn fit(&mut self) -> Option<MagneticCalibration> {
        self.directions = 0;
        let mut min = self.points[0];
        let mut max = min;
        for point in &self.points {
            min = min.inf(point);
            max = max.sup(point);
        }
        let half_span = (max - min) * 0.5;
        if half_span.min() < 0.25 * self.field_strength_ut {
            return None;
        }
        let midpoint = min + half_span;
        let calibration = self.fit_ellipsoid(midpoint, half_span)?;
        let mut faces = 0_u8;
        let mut on_shell = 0;
        let mut octants = 0_u8;
        for point in &self.points {
            let normalized = calibration.correct(*point) / self.field_strength_ut;
            let magnitude = normalized.norm();
            if !(0.8..=1.2).contains(&magnitude) {
                continue;
            }
            on_shell += 1;
            let direction = normalized / magnitude;
            for (axis, &component) in direction.iter().enumerate() {
                if component.abs() >= 0.85 {
                    faces |= 1 << (2 * axis + usize::from(component < 0.));
                }
            }
            if direction.iter().all(|x| x.abs() >= 0.22) {
                let octant = usize::from(direction.x < 0.)
                    | usize::from(direction.y < 0.) << 1
                    | usize::from(direction.z < 0.) << 2;
                octants |= 1 << octant;
            }
        }
        self.directions = faces.count_ones() as u8;
        (self.points.len() >= 64
            && faces == 0b11_1111
            && octants == u8::MAX
            && on_shell * 10 >= self.points.len() * 9)
            .then_some(calibration)
    }

    fn fit_ellipsoid(&self, midpoint: Vec3, half_span: Vec3) -> Option<MagneticCalibration> {
        let mut normal = SMatrix::<f32, 9, 9>::zeros();
        let mut rhs = SVector::<f32, 9>::zeros();
        for point in &self.points {
            // Fit uᵀQ u + 2bᵀu = 1 in rescaled coordinates.
            let u = (point - midpoint).component_div(&half_span);
            let row = SVector::<f32, 9>::from_row_slice(&[
                u.x * u.x,
                u.y * u.y,
                u.z * u.z,
                2. * u.x * u.y,
                2. * u.x * u.z,
                2. * u.y * u.z,
                2. * u.x,
                2. * u.y,
                2. * u.z,
            ]);
            normal += row * row.transpose();
            rhs += row;
        }
        let p = normal.cholesky()?.solve(&rhs);
        let q = Matrix3::new(p[0], p[3], p[4], p[3], p[1], p[5], p[4], p[5], p[2]);
        let center = q.cholesky()?.solve(&-Vec3::new(p[6], p[7], p[8]));
        let radius_sq = 1. + center.dot(&(q * center));
        let rescale = Matrix3::from_diagonal(&half_span.map(f32::recip));
        let shape = rescale * q * rescale / radius_sq;
        if !shape.iter().all(|value| value.is_finite()) {
            return None;
        }
        let decomposition = shape.symmetric_eigen();
        if decomposition.eigenvalues.min() <= 0. {
            return None;
        }
        let roots = decomposition
            .eigenvalues
            .map(|value| value.sqrt() * self.field_strength_ut);
        let matrix = decomposition.eigenvectors
            * Matrix3::from_diagonal(&roots)
            * decomposition.eigenvectors.transpose();
        let calibration = MagneticCalibration {
            offset_ut: midpoint + center.component_mul(&half_span),
            scale: matrix.diagonal(),
            cross_axis: Vec3::new(matrix[(0, 1)], matrix[(0, 2)], matrix[(1, 2)]),
        };
        calibration.valid().then_some(calibration)
    }
}
