use crate::{Editor, path_from_project, replay::Recording, vector};
use eframe::egui::{self, Color32, DragValue};
use quadcopter::{
    Result, Vec3,
    controller::ControllerSettings,
    flight::{Flight, FlightSettings, FlightSummary, Scenario},
    geodesy::{GeographicOrigin, GeographicPoint},
    mission::{AbsolutePlan, DEFAULT_FENCE_RADIUS_M, FlightPlan, RelativePlan, default_polygon},
    mission_file,
    sim::ImuErrors,
};
use std::sync::mpsc::{self, Receiver, TryRecvError};

type RunResult = Result<(Recording, FlightSummary)>;

#[derive(Default)]
pub struct Simulation {
    settings: FlightSettings,
    result: Option<Receiver<RunResult>>,
    error: Option<String>,
    alternate_plan: Option<FlightPlan>,
    inactive_radius: Option<f32>,
    inactive_polygon: Option<Vec<GeographicPoint>>,
    plan_path: Option<String>,
    plan_status: Option<String>,
}

impl Simulation {
    pub fn poll(&mut self) -> Option<(Recording, String)> {
        match self.result.as_ref()?.try_recv() {
            Ok(Ok((recording, summary))) => {
                self.result = None;
                let status = if let Some(reason) = summary.landing_reason {
                    if summary.completed {
                        format!(
                            "{} landing completed in {:.2} s",
                            reason.label(),
                            summary.elapsed_s
                        )
                    } else {
                        format!(
                            "Time limit reached at {:.2} s during {} landing.",
                            summary.elapsed_s,
                            reason.label()
                        )
                    }
                } else if summary.completed {
                    format!("Mission completed in {:.2} s", summary.elapsed_s)
                } else {
                    format!(
                        "Time limit reached at {:.2} s. Showing the partial flight.",
                        summary.elapsed_s
                    )
                };
                Some((recording, status))
            }
            result => {
                self.error = match result {
                    Err(TryRecvError::Empty) => return None,
                    Err(TryRecvError::Disconnected) => {
                        Some("Simulation worker stopped unexpectedly".into())
                    }
                    Ok(Err(error)) => Some(error.to_string()),
                    Ok(Ok(_)) => unreachable!(),
                };
                self.result = None;
                None
            }
        }
    }

    fn start(&mut self, editor: &Editor, context: egui::Context) {
        let mut project = editor.project.clone();
        if let Some(model) = project.model.as_mut() {
            let relative = path_from_project(&editor.project_path, &model.path);
            match std::path::absolute(relative) {
                Ok(path) => model.path = path.to_string_lossy().into_owned(),
                Err(error) => {
                    self.error = Some(error.to_string());
                    return;
                }
            }
        }
        let imported = editor.model.clone();
        let settings = self.settings.clone();
        let (send, receive) = mpsc::channel();
        self.error = None;
        self.result = Some(receive);
        std::thread::spawn(move || {
            let result = (|| {
                let flight = Flight::new(Scenario::Mission, project, settings)?;
                let header = flight.header().clone();
                let mut frames = Vec::new();
                let summary = flight.run(|frame| {
                    frames.push(frame);
                    Ok(())
                })?;
                let recording = Recording::from_frames(header, frames, imported.as_ref(), None)?;
                Ok((recording, summary))
            })();
            let _ = send.send(result);
            context.request_repaint();
        });
    }

    pub fn show(&mut self, ui: &mut egui::Ui, editor: &Editor) {
        ui.horizontal(|ui| {
            ui.heading("Simulation");
            if ui
                .add_enabled(self.result.is_none(), egui::Button::new("Run mission"))
                .clicked()
            {
                self.start(editor, ui.ctx().clone());
            }
            if self.result.is_some() {
                ui.spinner();
                ui.label("Simulating");
            }
        });
        if let Some(error) = &self.error {
            ui.colored_label(Color32::LIGHT_RED, error);
        }
        ui.separator();
        ui.columns(2, |panels| {
            egui::ScrollArea::vertical()
                .id_salt("mission-settings")
                .show(&mut panels[0], |ui| {
                    settings_section(ui, |ui| self.mission(ui));
                    ui.add_space(10.);
                    settings_section(ui, |ui| self.sensors(ui));
                });
            egui::ScrollArea::vertical()
                .id_salt("flight-settings")
                .show(&mut panels[1], |ui| {
                    settings_section(ui, |ui| self.wind(ui));
                    ui.add_space(10.);
                    settings_section(ui, |ui| self.controller(ui));
                });
        });
    }

    fn mission(&mut self, ui: &mut egui::Ui) {
        ui.heading("Mission");
        number(
            ui,
            "Time limit (s)",
            &mut self.settings.seconds,
            1.,
            0.1..=86_400.,
        );
        number(
            ui,
            "Target yaw (°)",
            &mut self.settings.mission.yaw_deg,
            1.,
            -360. ..=360.,
        );
        number(
            ui,
            "Descent speed (m/s)",
            &mut self.settings.mission.descent_m_s,
            0.025,
            0.025..=3.,
        );
        number(
            ui,
            "Initial yaw (°)",
            &mut self.settings.mission.initial_yaw_deg,
            1.,
            -360. ..=360.,
        );
        number(
            ui,
            "GPS loss timeout (s)",
            &mut self.settings.mission.gps_timeout_s,
            0.25,
            0.1..=600.,
        );
        ui.horizontal(|ui| {
            let mut absolute = matches!(self.settings.mission.plan, FlightPlan::Absolute(_));
            let previous = absolute;
            ui.selectable_value(&mut absolute, false, "Relative");
            ui.selectable_value(&mut absolute, true, "Absolute");
            if absolute != previous {
                let next = self.alternate_plan.take().unwrap_or_else(|| {
                    if absolute {
                        FlightPlan::Absolute(AbsolutePlan::default())
                    } else {
                        FlightPlan::Relative(RelativePlan::default())
                    }
                });
                self.alternate_plan =
                    Some(std::mem::replace(&mut self.settings.mission.plan, next));
            }
        });
        match &mut self.settings.mission.plan {
            FlightPlan::Relative(plan) => relative_plan(ui, plan, &mut self.inactive_radius),
            FlightPlan::Absolute(plan) => absolute_plan(ui, plan, &mut self.inactive_polygon),
        }
        ui.separator();
        ui.horizontal_wrapped(|ui| {
            let path = self.plan_path.get_or_insert_with(|| "mission.json".into());
            ui.label("Plan file");
            ui.add(
                egui::TextEdit::singleline(path)
                    .hint_text("mission.json")
                    .desired_width(165.),
            );
            if ui.button("Open plan").clicked() {
                match mission_file::load(&*path) {
                    Ok(plan) => {
                        self.settings.mission = plan;
                        self.alternate_plan = None;
                        self.inactive_radius = None;
                        self.inactive_polygon = None;
                        self.plan_status = Some("Plan opened".into());
                        self.error = None;
                    }
                    Err(error) => self.error = Some(error.to_string()),
                }
            }
            if ui.button("Save plan").clicked() {
                match mission_file::save(&*path, &self.settings.mission) {
                    Ok(()) => {
                        self.plan_status = Some("Plan saved".into());
                        self.error = None;
                    }
                    Err(error) => self.error = Some(error.to_string()),
                }
            }
        });
        if let Some(status) = &self.plan_status {
            ui.small(status);
        }
    }

    fn sensors(&mut self, ui: &mut egui::Ui) {
        ui.heading("Sensors");
        let settings = &mut self.settings.simulation;
        ui.horizontal(|ui| {
            ui.label("Random seed");
            ui.add(DragValue::new(&mut settings.seed).speed(1.));
        });
        vector(ui, "GPS Gaussian σ (m)", &mut settings.gps_std_m, 0.01);
        vector(
            ui,
            "GPS uniform ± (m)",
            &mut settings.gps_uniform_half_width_m,
            0.01,
        );
        number(
            ui,
            "Pressure σ (Pa)",
            &mut settings.pressure_std_pa,
            0.1,
            0. ..=1_000.,
        );
        number(
            ui,
            "Reference pressure (Pa)",
            &mut settings.reference_pressure_pa,
            10.,
            1_000. ..=150_000.,
        );
        ui.collapsing("Gyroscope (rad/s)", |ui| {
            imu_settings(ui, &mut settings.gyro)
        });
        ui.collapsing("Accelerometer (m/s²)", |ui| {
            imu_settings(ui, &mut settings.accelerometer)
        });
    }

    fn wind(&mut self, ui: &mut egui::Ui) {
        ui.heading("Wind");
        let wind = &mut self.settings.simulation.wind;
        number(
            ui,
            "Gust strength (m/s)",
            &mut wind.gust_strength_m_s,
            0.1,
            0. ..=50.,
        );
        vector(ui, "Mean ENU (m/s)", &mut wind.mean_m_s, 0.1);
        number(
            ui,
            "Gust time scale (s)",
            &mut wind.gust_time_s,
            0.1,
            0.1..=120.,
        );
        number(
            ui,
            "Gust spatial scale (m)",
            &mut wind.gust_scale_m,
            0.5,
            0.1..=1_000.,
        );
        number(
            ui,
            "Drag coefficient (kg/m)",
            &mut wind.drag_coefficient_kg_m,
            0.005,
            0. ..=2.,
        );
    }

    fn controller(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.heading("Controller");
            if ui.button("Reset gains and limits").clicked() {
                self.settings.controller = ControllerSettings::default();
            }
        });
        let settings = &mut self.settings.controller;
        number(
            ui,
            "Tilt limit (°)",
            &mut settings.max_tilt_deg,
            0.25,
            0. ..=80.,
        );
        number(
            ui,
            "Body-rate limit (rad/s)",
            &mut settings.max_rate_rad_s,
            0.1,
            0.1..=20.,
        );
        number(
            ui,
            "Acceleration smoothing (s)",
            &mut settings.acceleration_time_constant_s,
            0.01,
            0. ..=2.,
        );
        vector(ui, "Position P", &mut settings.position_p, 0.01);
        vector(ui, "Velocity D", &mut settings.velocity_d, 0.01);
        vector(ui, "Position I", &mut settings.position_i, 0.005);
        vector(ui, "Attitude P", &mut settings.attitude_p, 0.05);
        vector(ui, "Body-rate P", &mut settings.body_rate_p, 0.05);
    }
}

fn toggle_fence<T>(
    ui: &mut egui::Ui,
    label: &str,
    fence: &mut Option<T>,
    inactive: &mut Option<T>,
    defaults: impl FnOnce() -> T,
) {
    let mut enabled = fence.is_some();
    if ui.checkbox(&mut enabled, label).changed() {
        if enabled {
            *fence = Some(inactive.take().unwrap_or_else(defaults));
        } else {
            *inactive = fence.take();
        }
    }
}

fn relative_plan(ui: &mut egui::Ui, plan: &mut RelativePlan, inactive_radius: &mut Option<f32>) {
    number(
        ui,
        "Takeoff east (m)",
        &mut plan.takeoff_en_m[0],
        0.5,
        f32::NEG_INFINITY..=f32::INFINITY,
    );
    number(
        ui,
        "Takeoff north (m)",
        &mut plan.takeoff_en_m[1],
        0.5,
        f32::NEG_INFINITY..=f32::INFINITY,
    );
    ui.small("Each leg is an offset from takeoff or the previous waypoint.");
    edit_rows(
        ui,
        "relative-legs",
        &mut plan.legs_m,
        &["Δ East (m)", "Δ North (m)", "Δ Up (m)"],
        1,
        |ui, leg| {
            for value in leg.iter_mut() {
                ui.add(DragValue::new(value).speed(0.1));
            }
        },
    );
    if ui.button("Add leg").clicked() {
        plan.legs_m.push(Vec3::zeros());
    }
    toggle_fence(
        ui,
        "Limit distance from takeoff",
        &mut plan.geofence_radius_m,
        inactive_radius,
        || DEFAULT_FENCE_RADIUS_M,
    );
    if let Some(radius) = &mut plan.geofence_radius_m {
        number(ui, "Horizontal radius (m)", radius, 1., 0.1..=f32::INFINITY);
    }
}

fn absolute_plan(
    ui: &mut egui::Ui,
    plan: &mut AbsolutePlan,
    inactive_polygon: &mut Option<Vec<GeographicPoint>>,
) {
    ui.label("WGS84 takeoff");
    ui.horizontal(|ui| {
        ui.label("Latitude / longitude (°)");
        geographic_row(
            ui,
            &mut plan.takeoff.latitude_deg,
            &mut plan.takeoff.longitude_deg,
        );
    });
    number(
        ui,
        "Altitude (m)",
        &mut plan.takeoff.altitude_m,
        0.1,
        -1_000. ..=10_000.,
    );
    edit_rows(
        ui,
        "absolute-waypoints",
        &mut plan.waypoints,
        &["Latitude", "Longitude", "Alt (m)"],
        1,
        |ui, point: &mut GeographicOrigin| {
            geographic_row(ui, &mut point.latitude_deg, &mut point.longitude_deg);
            ui.add(DragValue::new(&mut point.altitude_m).speed(0.1));
        },
    );
    if ui.button("Add waypoint").clicked() {
        plan.waypoints.push(GeographicOrigin {
            altitude_m: plan.takeoff.altitude_m + 5.,
            ..plan.takeoff
        });
    }
    let center = plan.takeoff.point();
    toggle_fence(
        ui,
        "Use a geofence polygon",
        &mut plan.geofence,
        inactive_polygon,
        || default_polygon(center),
    );
    if let Some(polygon) = &mut plan.geofence {
        ui.small("Enter the boundary vertices in order.");
        edit_rows(
            ui,
            "absolute-fence",
            polygon,
            &["Latitude", "Longitude"],
            3,
            |ui, point| {
                geographic_row(ui, &mut point.latitude_deg, &mut point.longitude_deg);
            },
        );
        if ui.button("Add boundary vertex").clicked() {
            polygon.push(center);
        }
        if ui.button("Set polygon around takeoff").clicked() {
            *polygon = default_polygon(center);
        }
    }
}

fn geographic_row(ui: &mut egui::Ui, latitude: &mut f64, longitude: &mut f64) {
    ui.add(
        DragValue::new(latitude)
            .speed(0.00001)
            .fixed_decimals(7)
            .range(-90. ..=90.),
    );
    ui.add(
        DragValue::new(longitude)
            .speed(0.00001)
            .fixed_decimals(7)
            .range(-180. ..=180.),
    );
}

fn edit_rows<T>(
    ui: &mut egui::Ui,
    id: &str,
    rows: &mut Vec<T>,
    columns: &[&str],
    minimum: usize,
    mut fields: impl FnMut(&mut egui::Ui, &mut T),
) {
    let mut swap = None;
    let mut remove = None;
    let count = rows.len();
    egui::Grid::new(id).striped(true).show(ui, |ui| {
        ui.label("#");
        for &label in columns {
            ui.label(label);
        }
        ui.end_row();
        for (index, row) in rows.iter_mut().enumerate() {
            ui.label((index + 1).to_string());
            fields(ui, row);
            if ui.add_enabled(index > 0, egui::Button::new("Up")).clicked() {
                swap = Some((index, index - 1));
            }
            if ui
                .add_enabled(index + 1 < count, egui::Button::new("Down"))
                .clicked()
            {
                swap = Some((index, index + 1));
            }
            if ui
                .add_enabled(count > minimum, egui::Button::new("Remove"))
                .clicked()
            {
                remove = Some(index);
            }
            ui.end_row();
        }
    });
    if let Some((a, b)) = swap {
        rows.swap(a, b);
    }
    if let Some(index) = remove {
        rows.remove(index);
    }
}

fn settings_section(ui: &mut egui::Ui, contents: impl FnOnce(&mut egui::Ui)) {
    egui::Frame::group(ui.style())
        .inner_margin(14)
        .outer_margin(egui::Margin::symmetric(3, 0))
        .corner_radius(6)
        .fill(ui.visuals().faint_bg_color)
        .show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            contents(ui);
        });
}

fn number<T: egui::emath::Numeric>(
    ui: &mut egui::Ui,
    label: &str,
    value: &mut T,
    speed: f64,
    range: std::ops::RangeInclusive<T>,
) {
    ui.horizontal(|ui| {
        ui.label(label);
        ui.add(
            DragValue::new(value)
                .speed(speed)
                .range(range)
                .max_decimals(5),
        );
    });
}

fn imu_settings(ui: &mut egui::Ui, errors: &mut ImuErrors) {
    vector(ui, "Bias", &mut errors.bias, 0.001);
    number(ui, "Noise σ", &mut errors.noise_std, 0.001, 0. ..=100.);
    number(ui, "Resolution", &mut errors.resolution, 0.0001, 0. ..=100.);
    number(ui, "Range", &mut errors.limit, 0.1, 0.001..=100_000.);
}
