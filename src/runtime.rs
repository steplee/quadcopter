//! Mission execution boundary. The caller supplies sensors, time, and touchdown.

use crate::{
    GRAVITY, Result,
    landing_navigation::GpsFix,
    magnetometer::{CalibrationStatus, Calibrator},
    mission::{LandingReason, Mission},
    pipeline::{Output, Pipeline},
    recording::{Frame, Header},
    telemetry::{Estimate, FlightStatus, Health, valid_state},
};

const LAUNCH_WINDOW_US: u64 = 250_000;
const MAX_IMU_AGE_US: u64 = 50_000;
const MAX_GPS_AGE_US: u64 = 1_000_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LaunchRejection {
    AlreadyActive,
    StaleEpoch,
    NotReady,
    OutsideGeofence,
    Cancelled,
    CalibrationInProgress,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CalibrationRejection {
    MotorsNotOff,
    InProgress,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Power {
    Off,
    LaunchPending { accepted_after_us: u64 },
    Active,
}

pub struct MissionRuntime {
    mission: Mission,
    pipeline: Pipeline,
    power: Power,
    launch_epoch: u64,
    launch_readiness: std::result::Result<(), LaunchRejection>,
    launch_result: Option<std::result::Result<(), LaunchRejection>>,
    has_launched: bool,
    last_frame_us: Option<u64>,
    stationary_imu_us: Option<u64>,
    reacquire_ground: bool,
    touchdown_us: Option<u64>,
    remote_land_requested: bool,
    gps_fusion_enabled: bool,
    calibration: Option<Calibrator>,
    calibration_status: Option<CalibrationStatus>,
    magnetic_field_strength_ut: f32,
    boot_wmm_sampled: bool,
    boot_date: time::Date,
}

impl MissionRuntime {
    pub fn new(header: &Header) -> Result<Self> {
        let settings = header
            .mission
            .as_ref()
            .ok_or("mission settings are required")?;
        Self::with_mission(header, Mission::new(settings)?)
    }

    pub(crate) fn with_mission(header: &Header, mission: Mission) -> Result<Self> {
        Ok(Self {
            mission,
            pipeline: Pipeline::new(header, true)?,
            power: Power::Off,
            launch_epoch: 0,
            launch_readiness: Err(LaunchRejection::NotReady),
            launch_result: None,
            has_launched: false,
            last_frame_us: None,
            stationary_imu_us: None,
            reacquire_ground: false,
            touchdown_us: None,
            remote_land_requested: false,
            gps_fusion_enabled: true,
            calibration: None,
            calibration_status: None,
            magnetic_field_strength_ut: header.wmm_sample.map_or_else(
                || header.filter.unwrap_or_default().compass.field.strength_ut,
                |sample| sample.field().strength_ut,
            ),
            boot_wmm_sampled: header.wmm_sample.is_some(),
            boot_date: time::OffsetDateTime::now_utc().date(),
        })
    }

    /// Supply a trusted UTC date before the first GPS fix, for example from GNSS.
    pub fn set_boot_date(&mut self, date: time::Date) {
        self.boot_date = date;
    }

    pub fn status(&self) -> FlightStatus {
        match self.power {
            Power::Off => FlightStatus::Off {
                launch_epoch: self.launch_epoch,
                ready: self.launch_readiness.is_ok()
                    && self.launch_epoch < u64::MAX
                    && self.calibration.is_none(),
            },
            Power::LaunchPending { .. } => FlightStatus::LaunchPending,
            Power::Active if self.mission.descending() || self.remote_land_requested => {
                FlightStatus::Landing
            }
            Power::Active => FlightStatus::Flying,
        }
    }

    /// Queue an explicit launch for validation against the next observation.
    pub fn request_launch(
        &mut self,
        launch_epoch: u64,
    ) -> std::result::Result<(), LaunchRejection> {
        if self.power != Power::Off {
            return Err(LaunchRejection::AlreadyActive);
        }
        if launch_epoch != self.launch_epoch || launch_epoch == u64::MAX {
            return Err(LaunchRejection::StaleEpoch);
        }
        if self.calibration.is_some() {
            return Err(LaunchRejection::CalibrationInProgress);
        }
        self.launch_readiness?;
        self.launch_result = None;
        self.power = Power::LaunchPending {
            accepted_after_us: self.last_frame_us.ok_or(LaunchRejection::NotReady)?,
        };
        Ok(())
    }

    pub fn take_launch_result(&mut self) -> Option<std::result::Result<(), LaunchRejection>> {
        self.launch_result.take()
    }

    /// Latch landing in flight, or invalidate launch authorization while off.
    pub fn request_landing(&mut self) {
        match self.power {
            Power::Active => self.remote_land_requested = true,
            Power::LaunchPending { .. } => {
                self.launch_result = Some(Err(LaunchRejection::Cancelled));
                self.enter_off();
            }
            Power::Off => self.enter_off(),
        }
    }

    /// Disabling fusion never suppresses the raw GPS used by flight safety.
    pub fn set_gps_fusion(&mut self, enabled: bool) -> bool {
        if !enabled && !self.pipeline.estimator_ready() {
            return false;
        }
        self.gps_fusion_enabled = enabled;
        true
    }

    pub fn start_magnetometer_calibration(
        &mut self,
    ) -> std::result::Result<(), CalibrationRejection> {
        if self.power != Power::Off {
            return Err(CalibrationRejection::MotorsNotOff);
        }
        if self.calibration.is_some() {
            return Err(CalibrationRejection::InProgress);
        }
        let calibration = Calibrator::new(self.last_frame_us, self.magnetic_field_strength_ut);
        self.calibration_status = Some(calibration.progress());
        self.calibration = Some(calibration);
        Ok(())
    }

    pub fn calibration_status(&self) -> Option<CalibrationStatus> {
        self.calibration_status
    }

    fn calibrate(&mut self, frame: &mut Frame) {
        let Some(calibration) = &mut self.calibration else {
            return;
        };
        let status = calibration.observe(frame.t_us, frame.imu.and_then(|imu| imu.magnetometer_ut));
        self.calibration_status = Some(status);
        match status {
            CalibrationStatus::Collecting { .. } => {}
            CalibrationStatus::Calibrated(parameters) => {
                frame.magnetic_calibration = Some(parameters);
                frame.estimator_reset = true;
                self.calibration = None;
            }
            CalibrationStatus::TimedOut => self.calibration = None,
        }
    }

    pub fn landing_reason(&self) -> Option<LandingReason> {
        self.mission.landing_reason()
    }

    pub fn touchdown_us(&self) -> Option<u64> {
        self.touchdown_us
    }

    fn enter_off(&mut self) {
        self.power = Power::Off;
        self.launch_epoch = self.launch_epoch.saturating_add(1);
        self.launch_readiness = Err(LaunchRejection::NotReady);
        self.stationary_imu_us = None;
        self.reacquire_ground = true;
        self.remote_land_requested = false;
    }

    fn launch_fix(
        &mut self,
        frame: &Frame,
        ground_contact: bool,
        estimate: Option<Estimate>,
    ) -> std::result::Result<GpsFix, LaunchRejection> {
        if let Some(imu) = frame.imu {
            let stationary = imu.gyro_rad_s.norm() < 0.15
                && (imu.accel_m_s2.norm() - GRAVITY).abs() < 0.6
                && imu.accel_m_s2.z > GRAVITY * 0.9;
            self.stationary_imu_us = stationary.then_some(frame.t_us);
        }
        if !ground_contact {
            self.stationary_imu_us = None;
        }
        if frame.motors_inhibited
            || !ground_contact
            || self
                .stationary_imu_us
                .is_none_or(|t| frame.t_us - t > MAX_IMU_AGE_US)
            || estimate.is_none_or(|estimate| {
                !valid_state(estimate.state)
                    || !matches!(estimate.health, Health::Tracking | Health::Inertial)
            })
        {
            return Err(LaunchRejection::NotReady);
        }
        let fix = self
            .pipeline
            .landing_navigation()
            .latest_gps()
            .filter(|fix| frame.t_us - fix.t_us <= MAX_GPS_AGE_US)
            .ok_or(LaunchRejection::NotReady)?;
        if !self.mission.can_launch_at(fix, self.has_launched) {
            return Err(LaunchRejection::OutsideGeofence);
        }
        Ok(fix)
    }

    fn latch_touchdown(&mut self, frame: &mut Frame) {
        self.touchdown_us = Some(frame.t_us);
        self.enter_off();
        frame.motors_inhibited = true;
        frame.flight_status = Some(self.status());
    }

    /// Process one observation. The host provides ground contact detection.
    /// Output control stays in normalized motor order.
    pub fn step(&mut self, frame: &mut Frame, ground_contact: bool) -> Result<Output> {
        // Ground contact must latch the cutoff even if the same sensor frame
        // cannot be processed by the estimator.
        if self.power == Power::Active
            && ground_contact
            && self.last_frame_us.is_none_or(|last| frame.t_us > last)
        {
            if self.remote_land_requested {
                self.mission
                    .request_landing(frame.t_us, self.pipeline.landing_navigation(), None);
            }
            if self.mission.descending() {
                self.latch_touchdown(frame);
            }
        }
        if self.calibration.is_some() {
            frame.validate(self.last_frame_us)?;
        }
        frame.gps_fusion_disabled = !self.gps_fusion_enabled;
        if self.power != Power::Active {
            frame.estimator_reset = ground_contact && self.reacquire_ground;
            // Reinitialize from the new stationary location after being carried.
            self.reacquire_ground = !ground_contact;
        }
        if self.power == Power::Off
            && !self.boot_wmm_sampled
            && let Some(location) = frame.gps_geographic
            && let Ok(sample) = crate::wmm::WmmSample::sample(location, self.boot_date)
            && sample.valid()
        {
            frame.wmm_sample = Some(sample);
        }
        if let Some(sample) = frame.wmm_sample {
            frame.validate(self.last_frame_us)?;
            frame.estimator_reset |= !self.boot_wmm_sampled && self.pipeline.estimator_ready();
            self.boot_wmm_sampled = true;
            self.magnetic_field_strength_ut = sample.field().strength_ut;
            if let Some(calibration) = &mut self.calibration {
                calibration.set_field_strength(self.magnetic_field_strength_ut);
            }
        }
        self.calibrate(frame);
        let estimate = self.pipeline.estimate(frame)?;
        self.last_frame_us = Some(frame.t_us);
        if self.power != Power::Active {
            let fix = self.launch_fix(frame, ground_contact, estimate);
            self.launch_readiness = fix.map(|_| ());
            if let Power::LaunchPending { accepted_after_us } = self.power {
                let launch = if frame.t_us - accepted_after_us <= LAUNCH_WINDOW_US {
                    fix
                } else {
                    Err(LaunchRejection::NotReady)
                };
                match launch {
                    Ok(fix) => {
                        self.mission
                            .restart(frame.t_us, self.has_launched.then_some(fix.position_m));
                        self.has_launched = true;
                        self.power = Power::Active;
                        self.touchdown_us = None;
                        self.launch_result = Some(Ok(()));
                    }
                    Err(reason) => {
                        self.enter_off();
                        self.launch_result = Some(Err(reason));
                    }
                }
            }
        }
        if self.power == Power::Active {
            let navigation = self.pipeline.landing_navigation();
            self.mission.check_safety(frame.t_us, navigation, estimate);
            if std::mem::take(&mut self.remote_land_requested) {
                self.mission
                    .request_landing(frame.t_us, navigation, estimate);
            }
            if ground_contact && self.mission.descending() {
                self.latch_touchdown(frame);
            }
        }

        frame.flight_status = Some(self.status());
        frame.landing_reason = self.mission.landing_reason();
        frame.geofence_landing = frame.landing_reason == Some(LandingReason::GeofenceBreach);
        let mut setpoint = self.mission.setpoint(frame.t_us);
        frame.motors_inhibited |= self.power != Power::Active;
        if self.touchdown_us.is_some() {
            setpoint.position_m.z = 0.;
        }
        frame.setpoint = Some(setpoint);
        let output = self.pipeline.control(frame, estimate)?;
        frame.estimate = output.estimate;
        frame.control = output.control;
        if self.power == Power::Active {
            self.mission.observe(frame.t_us, output.estimate);
        }
        Ok(output)
    }
}
