//! Boot-time sampling of the bundled NOAA World Magnetic Model.

use crate::{Result, Vec3, finite, geodesy::GeographicOrigin, magnetometer::MagneticField};
use serde::{Deserialize, Serialize};
pub use time::Date;
use world_magnetic_model::{
    GeomagneticField,
    uom::si::{
        angle::degree,
        f32::{Angle, Length},
        length::meter,
        magnetic_flux_density::nanotesla,
    },
};

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct WmmSample {
    pub location: GeographicOrigin,
    /// UTC date as the number of days since 1970-01-01.
    pub utc_days: i32,
    pub enu_ut: Vec3,
}

impl WmmSample {
    pub fn sample(location: GeographicOrigin, date: Date) -> Result<Self> {
        location.validate()?;
        let field = GeomagneticField::new(
            Length::new::<meter>(location.altitude_m),
            Angle::new::<degree>(location.latitude_deg as f32),
            Angle::new::<degree>(location.longitude_deg as f32),
            date,
        )?;
        Ok(Self {
            location,
            utc_days: date.to_julian_day() - 2_440_588,
            enu_ut: Vec3::new(
                field.y().get::<nanotesla>(),
                field.x().get::<nanotesla>(),
                -field.z().get::<nanotesla>(),
            ) * 0.001,
        })
    }

    pub(crate) fn valid(self) -> bool {
        self.location.validate().is_ok() && finite(&self.enu_ut) && self.field().valid()
    }

    pub fn field(self) -> MagneticField {
        MagneticField {
            strength_ut: self.enu_ut.norm(),
            declination_deg: self.enu_ut.x.atan2(self.enu_ut.y).to_degrees(),
            inclination_deg: (-self.enu_ut.z).atan2(self.enu_ut.xy().norm()).to_degrees(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn published_example_declination_matches_enu() {
        let location = GeographicOrigin {
            latitude_deg: 37.03,
            longitude_deg: -7.91,
            altitude_m: 100.,
        };
        let sample =
            WmmSample::sample(location, Date::from_ordinal_date(2029, 15).unwrap()).unwrap();
        assert!((sample.field().declination_deg + 0.17).abs() < 0.01);
        assert!(sample.enu_ut.y > 0. && sample.enu_ut.z < 0.);
        assert!((sample.field().enu_ut() - sample.enu_ut).norm() < 0.001);
    }
}
