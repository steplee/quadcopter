use crate::{Result, Vec3};
use nalgebra::Vector2;

#[derive(Clone, Debug)]
pub(crate) enum Geofence {
    Radius { center: Vector2<f32>, metres: f32 },
    Polygon(Vec<Vector2<f64>>),
}

impl Geofence {
    pub fn radius(center: Vector2<f32>, metres: f32) -> Result<Self> {
        if !metres.is_finite() || metres <= 0. {
            return Err("geofence radius must be positive and finite".into());
        }
        Ok(Self::Radius { center, metres })
    }

    pub fn polygon(mut vertices: Vec<Vector2<f64>>) -> Result<Self> {
        if vertices.len() > 1 && vertices.first() == vertices.last() {
            vertices.pop();
        }
        let count = vertices.len();
        if count < 3 || vertices.iter().any(|v| !v.iter().all(|x| x.is_finite())) {
            return Err("a geofence polygon needs at least three finite vertices".into());
        }
        for i in 0..count {
            let a = vertices[i];
            let b = vertices[(i + 1) % count];
            if (a - b).norm() <= 1e-6 {
                return Err("geofence polygon has repeated adjacent vertices".into());
            }
            for j in (i + 2)..count {
                if i == 0 && j + 1 == count {
                    continue;
                }
                if intersects(a, b, vertices[j], vertices[(j + 1) % count]) {
                    return Err("geofence polygon edges must not intersect".into());
                }
            }
        }
        let origin = vertices[0];
        let area_twice: f64 = vertices
            .windows(2)
            .map(|points| cross(points[0] - origin, points[1] - origin))
            .sum();
        if area_twice.abs() <= 1e-6 {
            return Err("geofence polygon must enclose an area".into());
        }
        Ok(Self::Polygon(vertices))
    }

    pub fn contains(&self, position: Vec3) -> bool {
        let point = position.xy();
        match self {
            Self::Radius { center, metres } => (point - center).norm() <= *metres,
            Self::Polygon(vertices) => {
                let point = point.cast::<f64>();
                let mut inside = false;
                for (&a, &b) in vertices.iter().zip(vertices.iter().cycle().skip(1)) {
                    if on_segment(a, b, point) {
                        return true;
                    }
                    if (a.y > point.y) != (b.y > point.y)
                        && point.x < a.x + (point.y - a.y) * (b.x - a.x) / (b.y - a.y)
                    {
                        inside = !inside;
                    }
                }
                inside
            }
        }
    }
}

fn cross(a: Vector2<f64>, b: Vector2<f64>) -> f64 {
    a.x * b.y - a.y * b.x
}

fn on_segment(a: Vector2<f64>, b: Vector2<f64>, point: Vector2<f64>) -> bool {
    let edge = b - a;
    let length = edge.norm();
    let along = (point - a).dot(&edge) / length;
    cross(edge, point - a).abs() <= length * 1e-6 && (-1e-6..=length + 1e-6).contains(&along)
}

fn intersects(a: Vector2<f64>, b: Vector2<f64>, c: Vector2<f64>, d: Vector2<f64>) -> bool {
    let ab_c = cross(b - a, c - a);
    let ab_d = cross(b - a, d - a);
    let cd_a = cross(d - c, a - c);
    let cd_b = cross(d - c, b - c);
    (ab_c * ab_d < 0. && cd_a * cd_b < 0.)
        || on_segment(a, b, c)
        || on_segment(a, b, d)
        || on_segment(c, d, a)
        || on_segment(c, d, b)
}
