use crate::{
    path_from_project,
    scene::{self, Camera, Mesh, View},
};
use eframe::egui::{self, Color32};
use egui_plot::{Legend, Line, LineStyle, Plot, PlotPoint, PlotPoints, Points, VLine};
use nalgebra::{Matrix2, Vector2};
use quadcopter::{
    Result, Vec3,
    magnetometer::MagneticCalibration,
    recording::{Frame, Header, Reader, State, Writer},
};
use std::{
    fs::File,
    io::{BufReader, BufWriter},
    sync::mpsc::{self, Receiver},
    time::Instant,
};

type Load = Result<Recording>;
const GPS_DOT: Color32 = Color32::from_rgb(255, 146, 194);

pub(crate) struct Recording {
    header: Header,
    frames: Vec<Frame>,
    mesh: Mesh,
    warning: Option<String>,
    tracks: [Track; 4],
    gps_fixes: Vec<(u64, Vec3)>,
    overview: View,
    compass: CompassPlot,
}

impl Recording {
    fn open(path: &str) -> Load {
        let mut reader = Reader::new(BufReader::new(File::open(path)?))?;
        let (imported, warning) = if let Some(model) = reader
            .header
            .project
            .as_mut()
            .and_then(|p| p.model.as_mut())
        {
            let model_path = std::path::absolute(path_from_project(path, &model.path))?;
            model.path = model_path.to_string_lossy().into_owned();
            match scene::load_glb(&model_path) {
                Ok(mesh) => (Some(mesh), None),
                Err(error) => (
                    None,
                    Some(format!(
                        "Model unavailable ({error}). Showing the parametric airframe."
                    )),
                ),
            }
        } else {
            (None, None)
        };
        let mut frames = Vec::new();
        while let Some(frame) = reader.next_frame()? {
            frames.push(frame);
        }
        Self::from_frames(reader.header, frames, imported.as_ref(), warning)
    }

    pub(crate) fn from_frames(
        header: Header,
        frames: Vec<Frame>,
        imported: Option<&Mesh>,
        warning: Option<String>,
    ) -> Load {
        if frames.is_empty() {
            return Err("recording has no frames".into());
        }
        let fallback;
        let project = if let Some(project) = &header.project {
            project
        } else {
            fallback = quadcopter::airframe::Project {
                motors: header.airframe.motors,
                ..Default::default()
            };
            &fallback
        };
        let mesh = Mesh::airframe(project, imported, false);
        let tracks = [
            Track::new(
                &frames,
                |f| f.truth.map(|t| t.state.position_m),
                [0.53, 0.91, 0.54],
                2.8,
            ),
            Track::new(
                &frames,
                |f| f.estimate.map(|e| e.state.position_m),
                [0.19, 0.75, 0.87],
                1.5,
            ),
            Track::new(
                &frames,
                |f| f.replay_estimate.map(|e| e.state.position_m),
                [0.66, 0.43, 0.95],
                1.5,
            ),
            Track::new(&frames, |f| f.gps_position_m, [0.35, 0.80, 0.85], 1.8),
        ];
        let positions = if tracks[..3].iter().any(|track| !track.points.is_empty()) {
            &tracks[..3]
        } else {
            &tracks[3..]
        };
        let mut low = Vec3::repeat(f32::INFINITY);
        let mut high = Vec3::repeat(f32::NEG_INFINITY);
        for point in positions
            .iter()
            .flat_map(|track| track.points.iter().map(|sample| sample.position))
            .chain(
                frames
                    .iter()
                    .filter_map(|frame| frame.setpoint.map(|s| s.position_m)),
            )
        {
            low = low.inf(&point);
            high = high.sup(&point);
        }
        let overview = if low.x.is_finite() {
            low.z = low.z.min(0.);
            high.z = high.z.max(0.);
            View {
                focus: (low + high) * 0.5,
                radius: ((high - low).norm() * 0.62).max(0.75),
                ground_height: Some(0.),
                orbit_target: None,
            }
        } else {
            View {
                focus: Vec3::zeros(),
                radius: 0.75,
                ground_height: Some(0.),
                orbit_target: None,
            }
        };
        let gps_fixes = frames
            .iter()
            .filter_map(|frame| frame.gps_position_m.map(|position| (frame.t_us, position)))
            .collect();
        let compass = CompassPlot::new(&header, &frames);
        Ok(Self {
            header,
            frames,
            mesh,
            warning,
            tracks,
            gps_fixes,
            overview,
            compass,
        })
    }

    fn gps_at(&self, t_us: u64) -> Option<(u64, Vec3)> {
        let end = self.gps_fixes.partition_point(|&(time, _)| time <= t_us);
        self.gps_fixes[..end].last().copied()
    }

    fn save(&self, path: &str) -> Result<()> {
        let mut writer = Writer::new(BufWriter::new(File::create_new(path)?), &self.header)?;
        for frame in &self.frames {
            writer.write_frame(frame)?;
        }
        writer.finish()
    }
}

struct CompassPlot {
    strength_ut: f32,
    calibrated_ellipse: Option<(Vector2<f64>, Matrix2<f64>)>,
    samples: Vec<PlotPoint>,
    sample_count: usize,
}

impl CompassPlot {
    fn new(header: &Header, frames: &[Frame]) -> Self {
        let compass = header.filter.unwrap_or_default().compass;
        let strength_ut = frames
            .iter()
            .rev()
            .find_map(|frame| frame.wmm_sample)
            .or(header.wmm_sample)
            .map_or(compass.field.strength_ut, |sample| sample.enu_ut.norm());
        let calibration = frames
            .iter()
            .rev()
            .find_map(|frame| frame.magnetic_calibration)
            .or(compass.calibration);
        let magnetic_samples = || frames.iter().filter_map(|frame| frame.imu?.magnetometer_ut);
        let sample_count = magnetic_samples().count();
        let samples = magnetic_samples()
            .step_by(sample_count.div_ceil(5000).max(1))
            .map(|sample| {
                PlotPoint::new(
                    f64::from(sample.x / strength_ut),
                    f64::from(sample.y / strength_ut),
                )
            })
            .collect();
        Self {
            strength_ut,
            calibrated_ellipse: calibration
                .and_then(|calibration| Self::project_ellipse(calibration, strength_ut)),
            samples,
            sample_count,
        }
    }

    fn project_ellipse(
        calibration: MagneticCalibration,
        strength_ut: f32,
    ) -> Option<(Vector2<f64>, Matrix2<f64>)> {
        // The XY projection of a transformed unit sphere has shape XY * XYᵀ.
        let inverse = calibration
            .correction_matrix()
            .cast::<f64>()
            .cholesky()?
            .inverse();
        let xy = inverse.fixed_rows::<2>(0);
        let factor = (xy * xy.transpose()).cholesky()?.l();
        let center = calibration.offset_ut.xy().cast::<f64>() / f64::from(strength_ut);
        Some((center, factor))
    }

    fn ellipse(center: Vector2<f64>, factor: Matrix2<f64>) -> PlotPoints<'static> {
        PlotPoints::from_iter((0..=128).map(|index| {
            let (sin, cos) = (f64::from(index) * std::f64::consts::TAU / 128.).sin_cos();
            let point = center + factor * Vector2::new(cos, sin);
            [point.x, point.y]
        }))
    }

    fn show(&self, ui: &mut egui::Ui) {
        ui.label(format!(
            "Body X forward · Body Y left · 1 unit = {:.1} µT",
            self.strength_ut
        ));
        if self.samples.is_empty() {
            ui.label("This recording has no magnetometer samples.");
        } else if self.samples.len() < self.sample_count {
            ui.label(format!(
                "Showing {} of {} raw samples",
                self.samples.len(),
                self.sample_count
            ));
        }
        Plot::new("magnetic-calibration")
            .legend(Legend::default())
            .data_aspect(1.)
            .width(ui.available_width())
            .height(370.)
            .include_x(-1.15)
            .include_x(1.15)
            .include_y(-1.15)
            .include_y(1.15)
            .show(ui, |plot| {
                plot.line(
                    Line::new(
                        "Default calibration",
                        Self::ellipse(Vector2::zeros(), Matrix2::identity()),
                    )
                    .color(Color32::GRAY)
                    .width(1.5),
                );
                if let Some((center, factor)) = self.calibrated_ellipse {
                    plot.line(
                        Line::new("Recorded calibration", Self::ellipse(center, factor))
                            .color(Color32::LIGHT_GREEN)
                            .style(LineStyle::dashed_dense())
                            .width(2.),
                    );
                }
                if !self.samples.is_empty() {
                    plot.points(
                        Points::new("Raw magnetometer", PlotPoints::Borrowed(&self.samples))
                            .color(GPS_DOT)
                            .radius(2.),
                    );
                }
            });
    }
}

#[derive(Clone, Copy)]
struct TrackPoint {
    t_us: u64,
    position: Vec3,
    connected: bool,
}

struct Track {
    points: Vec<TrackPoint>,
    color: [f32; 3],
    width_px: f32,
}

const TRAIL_GAP_US: u64 = 600_000;

impl Track {
    fn new(
        frames: &[Frame],
        position: impl Fn(&Frame) -> Option<Vec3>,
        color: [f32; 3],
        width_px: f32,
    ) -> Self {
        let interval = ((frames.last().unwrap().t_us - frames[0].t_us) / 6000).max(50_000);
        let mut points: Vec<TrackPoint> = Vec::new();
        let mut previous: Option<TrackPoint> = None;
        for frame in frames {
            if let Some(position) = position(frame) {
                let sample = TrackPoint {
                    t_us: frame.t_us,
                    position,
                    connected: previous
                        .is_some_and(|sample| frame.t_us - sample.t_us <= TRAIL_GAP_US),
                };
                if !sample.connected
                    && let Some(last) = previous
                    && points.last().is_none_or(|point| point.t_us != last.t_us)
                {
                    points.push(last);
                }
                if !sample.connected
                    || points
                        .last()
                        .is_none_or(|last| frame.t_us - last.t_us >= interval)
                {
                    points.push(sample);
                }
                previous = Some(sample);
            }
        }
        if let Some(last) = previous
            && points.last().is_none_or(|point| point.t_us != last.t_us)
        {
            points.push(last);
        }
        Self {
            points,
            color,
            width_px,
        }
    }

    fn draw(&self, mesh: &mut Mesh, through_us: u64, current: Option<(u64, Vec3)>) {
        let end = self.points.partition_point(|p| p.t_us <= through_us);
        let points = &self.points[..end];
        for pair in points.windows(2) {
            if pair[1].connected {
                mesh.line(
                    pair[0].position,
                    pair[1].position,
                    self.color,
                    self.width_px,
                );
            }
        }
        if let (Some(last), Some((time, position))) = (points.last(), current)
            && time > last.t_us
            && time - last.t_us <= TRAIL_GAP_US
        {
            mesh.line(last.position, position, self.color, self.width_px);
        }
    }
}

#[derive(PartialEq, Eq, Clone, Copy, Default, Debug)]
enum Series {
    #[default]
    Position,
    Velocity,
    Attitude,
    Gyro,
    Acceleration,
    Magnetometer,
    Gps,
    Pressure,
    Rotors,
    Wind,
    Error,
}

impl Series {
    fn label(self) -> &'static str {
        match self {
            Self::Position => "Position (m)",
            Self::Velocity => "Velocity (m/s)",
            Self::Attitude => "Attitude (deg)",
            Self::Gyro => "IMU gyro (rad/s)",
            Self::Acceleration => "IMU acceleration (m/s²)",
            Self::Gps => "GPS position (m)",
            Self::Magnetometer => "IMU magnetometer (µT)",
            Self::Pressure => "Barometer (Pa)",
            Self::Rotors => "Rotor thrust fraction",
            Self::Wind => "Wind velocity (m/s)",
            Self::Error => "Estimate error (m)",
        }
    }

    fn values(self, frame: &Frame, track: usize) -> Option<[f32; 4]> {
        let vector = |v: Vec3| [v.x, v.y, v.z, 0.];
        let estimate = [frame.estimate, frame.replay_estimate];
        let state: State = match track {
            0 => frame.truth.map(|truth| truth.state),
            1 | 2 => estimate[track - 1].map(|e| e.state),
            _ => None,
        }
        .unwrap_or_default();
        let has_state = match track {
            0 => frame.truth.is_some(),
            1 | 2 => estimate[track - 1].is_some(),
            _ => false,
        };
        match self {
            Self::Position if track == 3 => frame.setpoint.map(|s| vector(s.position_m)),
            Self::Position if has_state => Some(vector(state.position_m)),
            Self::Velocity if has_state => Some(vector(state.velocity_m_s)),
            Self::Attitude if has_state => {
                let (x, y, z) = state.attitude.euler_angles();
                Some(vector(Vec3::new(x, y, z).map(f32::to_degrees)))
            }
            Self::Gyro if track == 0 => frame.truth.map(|v| vector(v.imu.gyro_rad_s)),
            Self::Gyro if track == 1 => frame.imu.map(|v| vector(v.gyro_rad_s)),
            Self::Acceleration if track == 0 => frame.truth.map(|v| vector(v.imu.accel_m_s2)),
            Self::Acceleration if track == 1 => frame.imu.map(|v| vector(v.accel_m_s2)),
            Self::Magnetometer if track == 0 => frame.truth?.imu.magnetometer_ut.map(vector),
            Self::Magnetometer if track == 1 => frame.imu?.magnetometer_ut.map(vector),
            Self::Gps if track == 1 => frame.gps_position_m.map(vector),
            Self::Wind if track == 0 => frame.truth?.wind_velocity_m_s.map(vector),
            Self::Pressure if track == 1 => frame.pressure_pa.map(|p| [p, 0., 0., 0.]),
            Self::Rotors if track == 0 => frame.control.map(|c| c.rotor_thrust_fraction),
            Self::Rotors if track == 2 => frame.replay_control.map(|c| c.rotor_thrust_fraction),
            Self::Error if track == 1 || track == 2 => Some(vector(
                estimate[track - 1]?.state.position_m - frame.truth?.state.position_m,
            )),
            _ => None,
        }
    }

    fn curves(self, recording: &Recording) -> Vec<Curve> {
        let length = recording.frames.len();
        let traces = match self {
            Self::Pressure => 1,
            Self::Rotors => 4,
            _ => 3,
        };
        let colors = [
            Color32::LIGHT_RED,
            Color32::LIGHT_GREEN,
            Color32::LIGHT_BLUE,
            Color32::GOLD,
        ];
        let mut curves = Vec::new();
        for track in 0..4 {
            let label = match (self, track) {
                (Self::Gyro | Self::Acceleration | Self::Magnetometer, 1)
                | (Self::Gps | Self::Pressure, _) => "Measured",
                (Self::Rotors, 0) => "Recorded",
                (_, 0) => "True",
                (_, 1) => "Estimate",
                (_, 2) => "Reprocessed",
                (_, _) => "Target",
            };
            let stride = length.div_ceil(1800).max(1);
            let mut samples = Vec::new();
            // Decimate time buckets and retain gaps for channels with independent sample rates.
            let mut last_bucket = None;
            let mut first_in_segment = true;
            for (index, frame) in recording.frames.iter().enumerate() {
                if let Some(values) = self.values(frame, track) {
                    let bucket = index / stride;
                    if last_bucket != Some(bucket) || first_in_segment {
                        samples.push(Some((frame.t_us as f64 * 1e-6, values)));
                        last_bucket = Some(bucket);
                    }
                    first_in_segment = false;
                } else if !matches!(self, Self::Gps | Self::Pressure | Self::Magnetometer)
                    && !first_in_segment
                {
                    samples.push(None);
                    first_in_segment = true;
                }
            }
            for axis in 0..traces {
                let component = match self {
                    Self::Pressure => "pressure",
                    Self::Rotors => ["1", "2", "3", "4"][axis],
                    Self::Attitude => ["roll", "pitch", "yaw"][axis],
                    _ => ["X", "Y", "Z"][axis],
                };
                let name = format!("{label} {component}");
                let color = colors[axis].gamma_multiply([0.86, 1.0, 0.65, 0.55][track]);
                for segment in samples.split(Option::is_none) {
                    if !segment.is_empty() {
                        let points = segment
                            .iter()
                            .flatten()
                            .map(|(t, values)| PlotPoint::new(*t, f64::from(values[axis])))
                            .collect();
                        curves.push(Curve {
                            name: name.clone(),
                            color,
                            points,
                            width: if track == 0 { 2. } else { 1. },
                        });
                    }
                }
            }
        }
        curves
    }

    fn plot(self, ui: &mut egui::Ui, curves: &[Curve], time_us: u64) {
        Plot::new(self.label())
            .legend(Legend::default())
            .height(ui.available_height().max(160.))
            .show(ui, |plot| {
                for curve in curves {
                    let points = PlotPoints::Borrowed(&curve.points);
                    if matches!(self, Self::Gps | Self::Pressure | Self::Magnetometer)
                        || curve.points.len() == 1
                    {
                        plot.points(
                            Points::new(&curve.name, points)
                                .color(curve.color)
                                .radius(2.),
                        );
                    } else {
                        plot.line(
                            Line::new(&curve.name, points)
                                .color(curve.color)
                                .width(curve.width),
                        );
                    }
                }
                plot.vline(VLine::new("Playhead", time_us as f64 * 1e-6).color(Color32::WHITE));
            });
    }
}

struct Curve {
    name: String,
    color: Color32,
    points: Vec<PlotPoint>,
    width: f32,
}

#[derive(Default)]
pub struct Replay {
    path: String,
    input: Option<Receiver<Load>>,
    recording: Option<Recording>,
    error: Option<String>,
    status: Option<String>,
    time_us: u64,
    camera: Camera,
    playing: bool,
    last_update: Option<Instant>,
    speed: Option<f64>,
    series: Series,
    curves: Option<(Series, Vec<Curve>)>,
    show_compass_plot: bool,
}

impl Replay {
    pub fn open(&mut self, path: String, context: egui::Context) {
        self.path = path.clone();
        self.error = None;
        self.status = None;
        self.playing = false;
        let (send, receive) = mpsc::channel();
        self.input = Some(receive);
        std::thread::spawn(move || {
            let _ = send.send(Recording::open(&path));
            context.request_repaint();
        });
    }

    pub(crate) fn show_run(&mut self, recording: Recording, status: String) {
        self.input = None;
        self.error = None;
        self.status = Some(status);
        self.path = "mission.qlog".into();
        self.set_recording(recording);
    }

    fn set_recording(&mut self, recording: Recording) {
        self.time_us = recording.frames[0].t_us;
        self.series = if recording
            .frames
            .iter()
            .any(|f| f.truth.is_some() || f.estimate.is_some() || f.replay_estimate.is_some())
        {
            Series::Position
        } else if recording.frames.iter().any(|f| f.gps_position_m.is_some()) {
            Series::Gps
        } else {
            Series::Acceleration
        };
        self.curves = None;
        self.camera = Camera::default();
        self.playing = false;
        self.last_update = None;
        self.recording = Some(recording);
    }

    pub fn show(&mut self, ui: &mut egui::Ui, format: wgpu::TextureFormat) {
        ui.horizontal(|ui| {
            ui.label("Recording path");
            let path = ui.text_edit_singleline(&mut self.path);
            if ui.button("Open").clicked()
                || (path.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter)))
            {
                self.open(self.path.clone(), ui.ctx().clone());
            }
            if let Some(recording) = &self.recording
                && ui
                    .button("Save copy")
                    .on_hover_text("Write the displayed recording to the path above")
                    .clicked()
            {
                match recording.save(&self.path) {
                    Ok(()) => {
                        self.error = None;
                        self.status = Some(format!("Saved {}", self.path));
                    }
                    Err(error) => {
                        self.error = Some(format!("Could not save {}: {error}", self.path))
                    }
                }
            }
            if self.recording.is_some() && ui.button("Mag calibration").clicked() {
                self.show_compass_plot = true;
            }
        });
        if let Some(status) = &self.status {
            ui.label(status);
        }
        if let Some(input) = &self.input {
            match input.try_recv() {
                Ok(Ok(recording)) => {
                    self.set_recording(recording);
                    self.input = None;
                }
                Ok(Err(error)) => {
                    self.error = Some(error.to_string());
                    self.input = None;
                }
                Err(mpsc::TryRecvError::Empty) => {
                    ui.spinner();
                }
                Err(mpsc::TryRecvError::Disconnected) => {
                    self.error = Some("Recording load stopped unexpectedly".into());
                    self.input = None;
                }
            }
        }
        if let Some(error) = &self.error {
            ui.colored_label(Color32::LIGHT_RED, error);
        }
        let Some(recording) = self.recording.as_ref() else {
            return;
        };
        egui::Window::new("Magnetometer calibration")
            .open(&mut self.show_compass_plot)
            .default_width(520.)
            .show(ui.ctx(), |ui| recording.compass.show(ui));
        if let Some(warning) = &recording.warning {
            ui.label(warning);
        }
        if let Some(origin) = recording.header.geographic_origin {
            ui.label(format!(
                "Origin  {:.6}° lat, {:.6}° lng, {:.1} m",
                origin.latitude_deg, origin.longitude_deg, origin.altitude_m
            ));
        }
        let first = recording.frames[0].t_us;
        let last = recording.frames.last().unwrap().t_us;
        let index_at = |t: u64| {
            recording
                .frames
                .partition_point(|f| f.t_us <= t)
                .saturating_sub(1)
        };
        let now = Instant::now();
        let elapsed = self
            .last_update
            .replace(now)
            .map_or(0., |t| (now - t).as_secs_f64());
        let speed = self.speed.get_or_insert(1.);
        if self.playing {
            self.time_us = self
                .time_us
                .saturating_add((elapsed * *speed * 1e6) as u64)
                .min(last);
            self.playing = self.time_us < last;
            ui.ctx().request_repaint();
        }
        ui.horizontal(|ui| {
            if ui
                .button(if self.playing { "Pause" } else { "Play" })
                .clicked()
            {
                if self.time_us == last {
                    self.time_us = first;
                }
                self.playing = !self.playing && first != last;
                self.last_update = Some(Instant::now());
                ui.ctx().request_repaint();
            }
            for (text, next) in [("Previous frame", false), ("Next frame", true)] {
                if ui.button(text).clicked() {
                    self.playing = false;
                    let index = index_at(self.time_us);
                    let index = if next {
                        (index + 1).min(recording.frames.len() - 1)
                    } else if self.time_us > recording.frames[index].t_us {
                        index
                    } else {
                        index.saturating_sub(1)
                    };
                    self.time_us = recording.frames[index].t_us;
                }
            }
            egui::ComboBox::from_id_salt("speed")
                .selected_text(format!("{}×", speed))
                .show_ui(ui, |ui| {
                    for value in [0.25, 0.5, 1., 2., 5., 10.] {
                        ui.selectable_value(speed, value, format!("{value}×"));
                    }
                });
            ui.label(format!(
                "{:.3} / {:.3} s",
                self.time_us as f64 * 1e-6,
                last as f64 * 1e-6
            ));
        });
        ui.scope(|ui| {
            ui.spacing_mut().slider_width = ui.available_width();
            ui.add(egui::Slider::new(&mut self.time_us, first..=last).show_value(false));
        });
        let index = index_at(self.time_us);
        let frame = &recording.frames[index];
        let setpoint = recording.frames[..=index]
            .iter()
            .rev()
            .find_map(|f| f.setpoint);
        let truth = frame.truth.map(|t| t.state);
        let estimate = frame.estimate.map(|e| e.state);
        let reprocessed = frame.replay_estimate.map(|e| e.state);
        let state = truth.or(reprocessed).or(estimate);
        let gps = recording.gps_at(self.time_us);
        let position = state
            .map(|state| state.position_m)
            .or_else(|| gps.map(|(_, p)| p));
        let mut world = Mesh::default();
        if let Some((_, position)) = gps {
            world.dot(position, GPS_DOT);
        }
        for (track, sample) in recording.tracks[..3]
            .iter()
            .zip([truth, estimate, reprocessed])
        {
            track.draw(
                &mut world,
                frame.t_us,
                sample.map(|state| (frame.t_us, state.position_m)),
            );
        }
        if state.is_none() {
            recording.tracks[3].draw(&mut world, frame.t_us, gps);
        }
        for (state, tint) in [
            (truth, None),
            (estimate, Some([0.19, 0.75, 0.87])),
            (reprocessed, Some([0.59, 0.35, 0.88])),
        ] {
            if let Some(state) = state {
                let origin =
                    state.position_m - state.attitude * recording.header.airframe.center_of_mass_m;
                world.append(&recording.mesh, origin, state.attitude, 1., tint);
            }
        }
        let width = ui.available_width();
        let minimum = width.min(640.) * 0.27;
        egui::SidePanel::left("replay-viewport")
            .resizable(true)
            .default_width(width * 0.5)
            .width_range(minimum..=(width - minimum))
            .frame(egui::Frame::NONE.inner_margin(egui::Margin {
                right: 7,
                ..Default::default()
            }))
            .show_inside(ui, |ui| {
                ui.horizontal_wrapped(|ui| {
                    if ui
                        .selectable_label(self.camera.is_overview(), "Overview")
                        .clicked()
                    {
                        self.camera = Camera::default();
                    }
                    if ui
                        .add_enabled(
                            position.is_some(),
                            egui::Button::selectable(self.camera.is_orbiting(), "Orbit"),
                        )
                        .clicked()
                        && let Some(target) = position
                    {
                        self.camera.orbit(target);
                    }
                    if self.camera.is_free() {
                        ui.strong("Free camera");
                    }
                    let hint = if self.camera.is_free() {
                        "WASD to move · Shift to boost · F to orbit"
                    } else {
                        "Click view · F toggles orbit"
                    };
                    ui.small(hint);
                });
                ui.horizontal_wrapped(|ui| {
                    for (track, name) in
                        recording
                            .tracks
                            .iter()
                            .zip(["True trail", "Estimate", "Reprocessed"])
                    {
                        if !track.points.is_empty() {
                            ui.colored_label(
                                Color32::from_rgb(
                                    (track.color[0] * 255.) as u8,
                                    (track.color[1] * 255.) as u8,
                                    (track.color[2] * 255.) as u8,
                                ),
                                name,
                            );
                        }
                    }
                    if let Some((t, _)) = gps {
                        ui.colored_label(GPS_DOT, format!("GPS fix · {:.3} s", t as f64 * 1e-6));
                    }
                    if setpoint.is_some() {
                        ui.colored_label(Color32::GOLD, "Target");
                    }
                });
                if let Some(estimate) = frame.replay_estimate.or(frame.estimate) {
                    ui.label(format!(
                        "{:?}  ·  Yaw σ {:.1}°",
                        estimate.health,
                        estimate.yaw_std_rad.to_degrees()
                    ));
                }
                match frame.flight_status {
                    Some(quadcopter::telemetry::FlightStatus::Off { ready, .. }) => {
                        ui.label(if ready {
                            "Motors off · Ready to launch"
                        } else {
                            "Motors off"
                        });
                    }
                    Some(quadcopter::telemetry::FlightStatus::LaunchPending) => {
                        ui.label("Launch pending · Motors off");
                    }
                    _ => {}
                }
                if let Some(reason) = frame.landing_reason.or_else(|| {
                    frame
                        .geofence_landing
                        .then_some(quadcopter::mission::LandingReason::GeofenceBreach)
                }) {
                    let phase = if frame.motors_inhibited {
                        "Motors stopped"
                    } else {
                        "Landing"
                    };
                    ui.colored_label(Color32::GOLD, format!("{} · {phase}", reason.label()));
                }
                if frame
                    .replay_control
                    .or(frame.control)
                    .is_some_and(|control| control.saturated)
                {
                    ui.colored_label(Color32::GOLD, "Rotor allocation saturated");
                }
                let overview = &recording.overview;
                let aspect =
                    (ui.available_width() / ui.available_height().max(180.)).clamp(0.25, 1.);
                let radius = overview.radius / aspect;
                if let Some(setpoint) = setpoint {
                    world.marker(
                        setpoint.position_m,
                        if self.camera.is_overview() {
                            (radius * 0.016).max(0.038)
                        } else {
                            0.038
                        },
                        [1., 0.66, 0.22],
                    );
                }
                if let Some(state) = state
                    && self.camera.is_overview()
                    && radius > 4.
                {
                    world.marker(state.position_m, radius * 0.013, [0.82, 0.94, 0.98]);
                }
                self.camera.show(
                    ui,
                    world,
                    View {
                        focus: overview.focus,
                        radius,
                        ground_height: Some(0.),
                        orbit_target: position,
                    },
                    ui.available_height().max(180.) - 4.,
                    format,
                );
            });
        egui::CentralPanel::default()
            .frame(egui::Frame::NONE.inner_margin(egui::Margin {
                left: 7,
                ..Default::default()
            }))
            .show_inside(ui, |ui| {
                egui::ComboBox::from_id_salt("series")
                    .selected_text(self.series.label())
                    .show_ui(ui, |ui| {
                        for series in [
                            Series::Position,
                            Series::Velocity,
                            Series::Attitude,
                            Series::Gyro,
                            Series::Acceleration,
                            Series::Magnetometer,
                            Series::Gps,
                            Series::Pressure,
                            Series::Rotors,
                            Series::Wind,
                            Series::Error,
                        ] {
                            ui.selectable_value(&mut self.series, series, series.label());
                        }
                    });
                if self
                    .curves
                    .as_ref()
                    .is_none_or(|(series, _)| *series != self.series)
                {
                    self.curves = Some((self.series, self.series.curves(recording)));
                }
                if let Some((_, curves)) = &self.curves {
                    self.series.plot(ui, curves, self.time_us);
                }
            });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use quadcopter::{airframe::Project, recording::Truth};

    #[test]
    fn gps_dot_uses_latest_fix_even_when_truth_exists() {
        let project = Project::default();
        let header = Header::new(project.airframe().unwrap());
        let truth = Truth {
            state: State::default(),
            imu: quadcopter::recording::Imu {
                magnetometer_ut: None,
                gyro_rad_s: Vec3::zeros(),
                accel_m_s2: Vec3::zeros(),
            },
            ground_contact: false,
            wind_velocity_m_s: None,
        };
        let frames = [
            (0, None),
            (200_000, Some(Vec3::x())),
            (210_000, None),
            (400_000, Some(Vec3::y())),
        ]
        .map(|(t_us, gps_position_m)| Frame {
            t_us,
            gps_position_m,
            truth: Some(truth),
            ..Frame::default()
        })
        .to_vec();
        let recording = Recording::from_frames(header, frames, None, None).unwrap();

        assert!(recording.gps_at(199_999).is_none());
        assert_eq!(recording.gps_at(200_000), Some((200_000, Vec3::x())));
        assert_eq!(recording.gps_at(399_999), Some((200_000, Vec3::x())));
        assert_eq!(recording.gps_at(400_000), Some((400_000, Vec3::y())));
        assert_eq!(recording.gps_at(210_000), Some((200_000, Vec3::x())));
    }
}
