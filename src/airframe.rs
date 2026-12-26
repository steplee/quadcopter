use crate::{Matrix3, Result, Vec3, finite};
use serde::{Deserialize, Serialize};
use std::{
    fs::File,
    io::{BufReader, BufWriter, Write},
    path::Path,
};

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Component {
    pub name: String,
    pub mass_kg: f32,
    pub center_m: Vec3,
    pub dimensions_m: Vec3,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct Motor {
    pub center_m: Vec3,
    /// Sign of the reaction torque on the body, looking along positive body Z.
    pub yaw_reaction_sign: i8,
    pub max_thrust_n: f32,
    pub reaction_torque_per_thrust_m: f32,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Model {
    pub path: String,
    pub offset_m: Vec3,
    pub rotation_deg: Vec3,
    pub scale: f32,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Project {
    pub version: u32,
    pub frame_dimensions_m: Vec3,
    pub components: Vec<Component>,
    pub motors: [Motor; 4],
    pub model: Option<Model>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Airframe {
    pub mass_kg: f32,
    pub center_of_mass_m: Vec3,
    pub inertia_kg_m2: Matrix3<f32>,
    pub motors: [Motor; 4],
}

impl Default for Project {
    fn default() -> Self {
        let frame_dimensions_m = Vec3::new(0.16, 0.12, 0.05);
        let mut components = vec![Component {
            name: "Frame and electronics".into(),
            mass_kg: 0.68,
            center_m: Vec3::zeros(),
            dimensions_m: frame_dimensions_m,
        }];
        let motors = [(1., 1.), (-1., 1.), (-1., -1.), (1., -1.)].map(|(x, y)| {
            let center_m = Vec3::new(x * 0.1273, y * 0.1273, 0.);
            components.push(Component {
                name: format!("Motor {}", components.len()),
                mass_kg: 0.08,
                center_m,
                dimensions_m: Vec3::new(0.035, 0.035, 0.025),
            });
            Motor {
                center_m,
                yaw_reaction_sign: if x * y > 0. { 1 } else { -1 },
                max_thrust_n: 5.,
                reaction_torque_per_thrust_m: 0.016,
            }
        });
        Self {
            version: 1,
            frame_dimensions_m,
            components,
            motors,
            model: None,
        }
    }
}

impl Project {
    pub fn load(path: impl AsRef<Path>) -> Result<Self> {
        let project: Self = serde_json::from_reader(BufReader::new(File::open(path)?))?;
        project.airframe()?;
        Ok(project)
    }

    pub fn save(&self, path: impl AsRef<Path>) -> Result<()> {
        self.airframe()?;
        let mut writer = BufWriter::new(File::create(path)?);
        serde_json::to_writer_pretty(&mut writer, self)?;
        writer.flush()?;
        Ok(())
    }

    pub fn airframe(&self) -> Result<Airframe> {
        let positive = |v: &Vec3| finite(v) && v.iter().all(|&value| value > 0.);
        if self.version != 1 {
            return Err("unsupported airframe project version".into());
        }
        if !positive(&self.frame_dimensions_m) || self.components.is_empty() {
            return Err(
                "frame dimensions must be positive and at least one mass is required".into(),
            );
        }
        if let Some(model) = &self.model
            && (!finite(&model.offset_m)
                || !finite(&model.rotation_deg)
                || !model.scale.is_finite()
                || model.scale <= 0.)
        {
            return Err("invalid visual model transform".into());
        }
        let mut mass = 0.;
        let mut moment = Vec3::zeros();
        for part in &self.components {
            if !part.mass_kg.is_finite()
                || part.mass_kg <= 0.
                || !positive(&part.dimensions_m)
                || !finite(&part.center_m)
            {
                return Err(
                    format!("invalid mass, dimensions, or position for {}", part.name).into(),
                );
            }
            mass += part.mass_kg;
            moment += part.mass_kg * part.center_m;
        }
        let center = moment / mass;
        let mut inertia = Matrix3::zeros();
        for part in &self.components {
            let d = part.center_m - center;
            let size2 = part.dimensions_m.component_mul(&part.dimensions_m);
            let box_tensor = Matrix3::from_diagonal(&(Vec3::repeat(size2.sum()) - size2)) / 12.;
            inertia += part.mass_kg
                * (box_tensor + d.norm_squared() * Matrix3::identity() - d * d.transpose());
        }
        let airframe = Airframe {
            mass_kg: mass,
            center_of_mass_m: center,
            inertia_kg_m2: inertia,
            motors: self.motors,
        };
        airframe.validate()?;
        Ok(airframe)
    }
}

impl Airframe {
    pub fn validate(&self) -> Result<()> {
        if !self.mass_kg.is_finite()
            || self.mass_kg <= 0.
            || !finite(&self.center_of_mass_m)
            || !self.inertia_kg_m2.iter().all(|x| x.is_finite())
            || (self.inertia_kg_m2 - self.inertia_kg_m2.transpose()).amax()
                > 4. * f32::EPSILON * self.inertia_kg_m2.amax()
            || self.inertia_kg_m2.cholesky().is_none()
        {
            return Err("invalid mass properties".into());
        }
        for motor in self.motors {
            if !finite(&motor.center_m)
                || !motor.max_thrust_n.is_finite()
                || motor.max_thrust_n <= 0.
                || !matches!(motor.yaw_reaction_sign, -1 | 1)
                || !motor.reaction_torque_per_thrust_m.is_finite()
                || motor.reaction_torque_per_thrust_m <= 0.
            {
                return Err("invalid motor geometry or thrust parameters".into());
            }
        }
        Ok(())
    }

    pub fn torque_per_newton(&self, index: usize) -> Vec3 {
        let motor = self.motors[index];
        let arm = motor.center_m - self.center_of_mass_m;
        Vec3::new(
            arm.y,
            -arm.x,
            f32::from(motor.yaw_reaction_sign) * motor.reaction_torque_per_thrust_m,
        )
    }
}
