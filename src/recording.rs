use crate::{
    Result, Vec3,
    airframe::{Airframe, Project},
    controller::ControllerSettings,
    estimator::FilterSettings,
    finite,
    magnetometer::MagneticCalibration,
    mission::{LandingReason, MissionSettings},
    sim::SimConfig,
};
use serde::de::DeserializeOwned;
use serde::{Deserialize, Serialize};
use std::io::{Cursor, ErrorKind, Read, Write};

pub use crate::geodesy::GeographicOrigin;
use crate::telemetry::valid_imu;
pub use crate::telemetry::{
    Control, Estimate, FlightStatus, Health, Imu, Setpoint, State, valid_state,
};

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq)]
pub struct Truth {
    pub state: State,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wind_velocity_m_s: Option<Vec3>,
    pub imu: Imu,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub ground_contact: bool,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
pub struct Frame {
    pub t_us: u64,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub motors_inhibited: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub flight_status: Option<FlightStatus>,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub gps_fusion_disabled: bool,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub estimator_reset: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub magnetic_calibration: Option<MagneticCalibration>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gps_geographic: Option<GeographicOrigin>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wmm_sample: Option<crate::wmm::WmmSample>,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub geofence_landing: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub landing_reason: Option<LandingReason>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub imu: Option<Imu>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gps_position_m: Option<Vec3>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pressure_pa: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub truth: Option<Truth>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub setpoint: Option<Setpoint>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub estimate: Option<Estimate>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub control: Option<Control>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub replay_estimate: Option<Estimate>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub replay_control: Option<Control>,
}

pub const REFERENCE_PRESSURE_PA: f32 = 101_325.;
pub const PRESSURE_SCALE_HEIGHT_M: f32 = 8_434.5;

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct ReplaySettings {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub initial_yaw_rad: Option<f32>,
    pub enable_control: bool,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Header {
    pub version: u32,
    pub units: String,
    pub world_frame: String,
    pub body_frame: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub geographic_origin: Option<GeographicOrigin>,
    pub airframe: Airframe,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub project: Option<Project>,
    pub reference_pressure_pa: f32,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub initial_yaw_rad: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub simulation: Option<SimConfig>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub scenario: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub replay: Option<ReplaySettings>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub controller: Option<ControllerSettings>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub filter: Option<FilterSettings>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wmm_sample: Option<crate::wmm::WmmSample>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mission: Option<MissionSettings>,
}

impl Header {
    pub fn new(airframe: Airframe) -> Self {
        Self {
            version: 1,
            units: "SI".into(),
            world_frame: "ENU".into(),
            body_frame: "FLU".into(),
            geographic_origin: None,
            airframe,
            project: None,
            reference_pressure_pa: REFERENCE_PRESSURE_PA,
            initial_yaw_rad: None,
            simulation: None,
            scenario: None,
            replay: None,
            controller: None,
            filter: None,
            wmm_sample: None,
            mission: None,
        }
    }
    pub fn validate(&self) -> Result<()> {
        if self.version != 1
            || self.units != "SI"
            || self.world_frame != "ENU"
            || self.body_frame != "FLU"
        {
            return Err("unsupported recording version, units, or frames".into());
        }
        if !self.reference_pressure_pa.is_finite()
            || self.reference_pressure_pa <= 0.
            || self.initial_yaw_rad.is_some_and(|yaw| !yaw.is_finite())
            || self
                .replay
                .and_then(|settings| settings.initial_yaw_rad)
                .is_some_and(|yaw| !yaw.is_finite())
        {
            return Err("invalid reference pressure or heading".into());
        }
        if self.wmm_sample.is_some_and(|sample| !sample.valid()) {
            return Err("invalid WMM header sample".into());
        }
        if let Some(origin) = self.geographic_origin {
            origin.validate()?;
        }
        if let Some(config) = &self.simulation {
            config.validate()?;
        }
        if let Some(settings) = &self.controller {
            settings.validate()?;
        }
        if let Some(settings) = self.filter {
            settings.validate()?;
        }
        if let Some(settings) = &self.mission {
            settings.validate()?;
        }
        if let Some(project) = &self.project {
            project.airframe()?;
        }
        self.airframe.validate()
    }
}

impl Frame {
    pub fn validate(&self, previous: Option<u64>) -> Result<()> {
        let valid_estimate = |e: Estimate| {
            let valid_std = |v: Vec3| finite(&v) && v.iter().all(|&s| s >= 0.);
            valid_state(e.state)
                && valid_std(e.position_std_m)
                && valid_std(e.velocity_std_m_s)
                && valid_std(e.attitude_error_std_rad)
                && e.yaw_std_rad.is_finite()
                && e.yaw_std_rad >= 0.
                && finite(&e.gyro_bias_rad_s)
                && finite(&e.accel_bias_m_s2)
        };
        let valid_control = |c: Control| {
            c.rotor_thrust_fraction
                .iter()
                .all(|r| (0. ..=1.).contains(r))
        };
        if previous.is_some_and(|t| self.t_us <= t) {
            return Err(format!("frame {} is out of order", self.t_us).into());
        }
        if self.imu.is_some_and(|v| !valid_imu(v))
            || self
                .gps_geographic
                .is_some_and(|fix| fix.validate().is_err())
            || self.wmm_sample.is_some_and(|sample| !sample.valid())
            || self
                .magnetic_calibration
                .is_some_and(|calibration| !calibration.valid())
            || self.gps_position_m.is_some_and(|v| !finite(&v))
            || self.pressure_pa.is_some_and(|v| !v.is_finite() || v <= 0.)
            || self.truth.is_some_and(|v| {
                !valid_state(v.state)
                    || !valid_imu(v.imu)
                    || v.wind_velocity_m_s.is_some_and(|wind| !finite(&wind))
            })
            || self
                .setpoint
                .is_some_and(|v| !finite(&v.position_m) || !v.yaw_rad.is_finite())
            || [self.estimate, self.replay_estimate]
                .into_iter()
                .flatten()
                .any(|v| !valid_estimate(v))
            || [self.control, self.replay_control]
                .into_iter()
                .flatten()
                .any(|v| !valid_control(v))
        {
            return Err(format!("invalid value in frame {}", self.t_us).into());
        }
        Ok(())
    }
}

/// Container signature followed by the binary format version.
pub const LOG_MAGIC: &[u8; 8] = b"QUADLOG\x01";
const MAX_RECORD_BYTES: usize = 16 * 1024 * 1024;

fn read_record<T: DeserializeOwned>(
    input: &mut impl Read,
    buffer: &mut Vec<u8>,
) -> Result<Option<T>> {
    let mut length = [0; 4];
    if let Err(error) = input.read_exact(&mut length[..1]) {
        return if error.kind() == ErrorKind::UnexpectedEof {
            Ok(None)
        } else {
            Err(error.into())
        };
    }
    input
        .read_exact(&mut length[1..])
        .map_err(|error| format!("invalid recording length prefix: {error}"))?;
    let length = u32::from_le_bytes(length) as usize;
    if !(1..=MAX_RECORD_BYTES).contains(&length) {
        return Err(format!("invalid recording record size: {length} bytes").into());
    }
    buffer.resize(length, 0);
    input
        .read_exact(buffer)
        .map_err(|error| format!("incomplete recording record: {error}"))?;
    let mut cursor = Cursor::new(buffer.as_slice());
    let value = rmp_serde::from_read(&mut cursor)?;
    if cursor.position() != length as u64 {
        return Err("unexpected bytes after MessagePack record".into());
    }
    Ok(Some(value))
}

fn write_record(
    output: &mut impl Write,
    buffer: &mut Vec<u8>,
    value: &impl Serialize,
) -> Result<()> {
    buffer.clear();
    value.serialize(&mut rmp_serde::Serializer::new(&mut *buffer).with_struct_map())?;
    if buffer.len() > MAX_RECORD_BYTES {
        return Err("recording record exceeds 16 MiB".into());
    }
    output.write_all(&(buffer.len() as u32).to_le_bytes())?;
    output.write_all(buffer)?;
    Ok(())
}

pub struct Reader<R> {
    pub header: Header,
    input: R,
    previous: Option<u64>,
    buffer: Vec<u8>,
}

impl<R: Read> Reader<R> {
    pub fn new(mut input: R) -> Result<Self> {
        let mut signature = [0; LOG_MAGIC.len()];
        input
            .read_exact(&mut signature)
            .map_err(|error| format!("incomplete .qlog signature: {error}"))?;
        if &signature != LOG_MAGIC {
            return Err("unsupported .qlog signature or container version".into());
        }
        let mut buffer = Vec::new();
        let header: Header =
            read_record(&mut input, &mut buffer)?.ok_or("recording header is missing")?;
        header.validate()?;
        Ok(Self {
            header,
            input,
            previous: None,
            buffer,
        })
    }

    pub fn next_frame(&mut self) -> Result<Option<Frame>> {
        let Some(frame): Option<Frame> = read_record(&mut self.input, &mut self.buffer)? else {
            return Ok(None);
        };
        frame.validate(self.previous)?;
        self.previous = Some(frame.t_us);
        Ok(Some(frame))
    }
}

pub struct Writer<W> {
    output: W,
    previous: Option<u64>,
    buffer: Vec<u8>,
}

impl<W: Write> Writer<W> {
    pub fn new(mut output: W, header: &Header) -> Result<Self> {
        header.validate()?;
        output.write_all(LOG_MAGIC)?;
        let mut buffer = Vec::new();
        write_record(&mut output, &mut buffer, header)?;
        Ok(Self {
            output,
            previous: None,
            buffer,
        })
    }

    pub fn write_frame(&mut self, frame: &Frame) -> Result<()> {
        frame.validate(self.previous)?;
        write_record(&mut self.output, &mut self.buffer, frame)?;
        self.previous = Some(frame.t_us);
        Ok(())
    }

    pub fn finish(mut self) -> Result<()> {
        self.output.flush()?;
        Ok(())
    }
}
