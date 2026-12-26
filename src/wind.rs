use crate::{Result, Vec3, finite};
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct WindSettings {
    pub mean_m_s: Vec3,
    pub gust_strength_m_s: f32,
    pub gust_time_s: f32,
    pub gust_scale_m: f32,
    /// Air density times drag area divided by two.
    pub drag_coefficient_kg_m: f32,
}

impl Default for WindSettings {
    fn default() -> Self {
        Self {
            mean_m_s: Vec3::zeros(),
            gust_strength_m_s: 0.,
            gust_time_s: 3.,
            gust_scale_m: 12.,
            drag_coefficient_kg_m: 0.055,
        }
    }
}

impl WindSettings {
    pub fn validate(&self) -> Result<()> {
        if !finite(&self.mean_m_s)
            || !nonnegative(self.gust_strength_m_s)
            || !self.gust_time_s.is_finite()
            || self.gust_time_s <= 0.
            || !self.gust_scale_m.is_finite()
            || self.gust_scale_m <= 0.
            || !nonnegative(self.drag_coefficient_kg_m)
        {
            return Err(
                "invalid wind settings; gust time and spatial scale must be positive".into(),
            );
        }
        Ok(())
    }

    pub fn enabled(&self) -> bool {
        self.gust_strength_m_s > 0. || self.mean_m_s != Vec3::zeros()
    }

    pub fn velocity_at(&self, seed: u64, time_s: f64, position_m: Vec3) -> Vec3 {
        if self.gust_strength_m_s == 0. {
            return self.mean_m_s;
        }
        let p = position_m.cast::<f64>() / f64::from(self.gust_scale_m);
        let mut coordinates = [p.x, p.y, p.z, time_s / f64::from(self.gust_time_s)];
        let mut amplitude = 1.;
        let mut gust = Vec3::zeros();
        // Four octaves of coherent 4-D noise. Shared gusts vary smoothly over space and time.
        for octave in 0..4 {
            gust += amplitude * value_noise(seed.wrapping_add(octave), coordinates);
            coordinates = coordinates.map(|x| x * 2.);
            amplitude *= 0.5;
        }
        self.mean_m_s
            + gust.component_mul(&Vec3::new(1., 1., 0.4)) * (self.gust_strength_m_s / 1.875)
    }
}

fn nonnegative(value: f32) -> bool {
    value.is_finite() && value >= 0.
}

fn mix(mut n: u64) -> u64 {
    n = (n ^ (n >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    n = (n ^ (n >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    n ^ (n >> 31)
}

fn value_noise(seed: u64, coordinates: [f64; 4]) -> Vec3 {
    let cell = coordinates.map(f64::floor);
    let weight: [f32; 4] = std::array::from_fn(|axis| {
        let x = (coordinates[axis] - cell[axis]) as f32;
        x * x * x * (10. + x * (-15. + 6. * x))
    });
    let mut sum = Vec3::zeros();
    for corner in 0..16 {
        let mut hash = seed;
        let mut coefficient = 1.;
        for axis in 0..4 {
            let high = ((corner >> axis) & 1) != 0;
            let coordinate = (cell[axis] as i64).wrapping_add(i64::from(high));
            hash = mix(hash
                .wrapping_add(coordinate as u64)
                .wrapping_add(0x9e37_79b9_7f4a_7c15));
            coefficient *= if high {
                weight[axis]
            } else {
                1. - weight[axis]
            };
        }
        let corner_velocity = Vec3::from_fn(|axis, _| {
            let bits = mix(hash.wrapping_add(axis as u64)) >> 40;
            bits as f32 * (2. / (1_u32 << 24) as f32) - 1.
        });
        sum += coefficient * corner_velocity;
    }
    sum
}
