mod replay;
mod scene;
mod simulation;

use eframe::egui::{self, Color32, DragValue};
use quadcopter::{
    Result, Vec3,
    airframe::{Component, Model, Project},
};
use replay::Replay;
use scene::{Camera, Mesh, View};
use simulation::Simulation;
use std::path::{Path, PathBuf};

struct App {
    editor: Editor,
    replay: Replay,
    simulation: Simulation,
    tab: Tab,
    system_section: SystemSection,
    format: wgpu::TextureFormat,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Tab {
    System,
    Simulation,
    Replay,
}

#[derive(Clone, Copy, Default, PartialEq, Eq)]
enum SystemSection {
    #[default]
    Airframe,
    Sensors,
    Filter,
    Controller,
}

struct Editor {
    project: Project,
    project_path: String,
    model_path: String,
    model: Option<Mesh>,
    camera: Camera,
    message: String,
}

impl Default for Editor {
    fn default() -> Self {
        Self {
            project: Project::default(),
            project_path: "airframe.json".into(),
            model_path: String::new(),
            model: None,
            camera: Camera::default(),
            message: String::new(),
        }
    }
}

fn path_from_project(project_path: &str, path: &str) -> PathBuf {
    Path::new(project_path)
        .parent()
        .unwrap_or(Path::new(""))
        .join(path)
}

fn vector(ui: &mut egui::Ui, label: &str, vector: &mut Vec3, speed: f64) {
    ui.horizontal(|ui| {
        ui.label(label);
        for (axis, value) in ["X ", "Y ", "Z "].into_iter().zip(vector.iter_mut()) {
            ui.add(
                DragValue::new(value)
                    .speed(speed)
                    .max_decimals(5)
                    .prefix(axis),
            );
        }
    });
}

impl Editor {
    fn open(&mut self) -> Result<()> {
        let project = Project::load(&self.project_path)?;
        let mesh = project
            .model
            .as_ref()
            .map(|m| scene::load_glb(&path_from_project(&self.project_path, &m.path)))
            .transpose();
        self.model_path = project
            .model
            .as_ref()
            .map_or_else(String::new, |m| m.path.clone());
        self.project = project;
        self.model = None;
        self.model = mesh?;
        Ok(())
    }

    fn import(&mut self) -> Result<()> {
        let mesh = scene::load_glb(&path_from_project(&self.project_path, &self.model_path))?;
        self.project.model = Some(Model {
            path: self.model_path.clone(),
            offset_m: Vec3::zeros(),
            rotation_deg: Vec3::zeros(),
            scale: 1.,
        });
        self.model = Some(mesh);
        Ok(())
    }

    fn show(&mut self, ui: &mut egui::Ui, format: wgpu::TextureFormat) {
        ui.horizontal(|ui| {
            ui.label("Project path");
            ui.text_edit_singleline(&mut self.project_path);
            if ui.button("Open").clicked() {
                self.message = self
                    .open()
                    .map_or_else(|e| e.to_string(), |_| "Project opened".into());
            }
            if ui.button("Save").clicked() {
                self.message = self
                    .project
                    .save(&self.project_path)
                    .map_or_else(|e| e.to_string(), |_| "Project saved".into());
            }
        });
        ui.horizontal(|ui| {
            ui.label("GLB path");
            ui.text_edit_singleline(&mut self.model_path);
            if ui.button("Load model").clicked() {
                self.message = self
                    .import()
                    .map_or_else(|e| e.to_string(), |_| "Model loaded".into());
            }
            if self.project.model.is_some() && ui.button("Remove model").clicked() {
                self.project.model = None;
                self.model = None;
                self.message.clear();
            }
        });
        if !self.message.is_empty() {
            ui.label(&self.message);
        }
        ui.columns(2, |panels| {
            egui::ScrollArea::vertical().show(&mut panels[0], |ui| self.properties(ui));
            let ui = &mut panels[1];
            let mesh = Mesh::airframe(&self.project, self.model.as_ref(), true);
            let radius = self
                .project
                .motors
                .iter()
                .map(|m| m.center_m.norm())
                .fold(0.25, f32::max)
                * 1.35;
            self.camera.show(
                ui,
                mesh,
                View {
                    focus: Vec3::zeros(),
                    radius,
                    ground_height: None,
                    orbit_target: None,
                },
                ui.available_height().max(200.) - 24.,
                format,
            );
            ui.label("Drag to orbit · Scroll to zoom · Amber marks the center of mass");
        });
    }

    fn properties(&mut self, ui: &mut egui::Ui) {
        match self.project.airframe() {
            Ok(airframe) => {
                ui.heading(format!("{:.3} kg", airframe.mass_kg));
                let p = airframe.center_of_mass_m;
                ui.label(format!(
                    "Center of mass (m)    {:+.3} X    {:+.3} Y    {:+.3} Z",
                    p.x, p.y, p.z
                ));
                ui.label("Inertia about the center of mass (kg·m²)");
                ui.monospace(format!("{:+.5}", airframe.inertia_kg_m2));
            }
            Err(error) => {
                ui.colored_label(Color32::LIGHT_RED, error.to_string());
            }
        }
        ui.separator();
        vector(
            ui,
            "Frame size (m)",
            &mut self.project.frame_dimensions_m,
            0.001,
        );
        if let Some(model) = self.project.model.as_mut() {
            ui.collapsing("Model alignment", |ui| {
                vector(ui, "Offset (m)", &mut model.offset_m, 0.001);
                vector(ui, "Rotation (°)", &mut model.rotation_deg, 0.25);
                ui.add(
                    DragValue::new(&mut model.scale)
                        .speed(0.01)
                        .range(0.00001..=10_000.)
                        .prefix("Scale "),
                );
            });
        }
        ui.heading("Motors");
        for (index, motor) in self.project.motors.iter_mut().enumerate() {
            ui.push_id(("motor", index), |ui| {
                ui.collapsing(format!("Motor {}", index + 1), |ui| {
                    vector(ui, "Position (m)", &mut motor.center_m, 0.001);
                    ui.horizontal(|ui| {
                        ui.label("Rotor spin viewed from above");
                        ui.selectable_value(&mut motor.yaw_reaction_sign, 1, "CW");
                        ui.selectable_value(&mut motor.yaw_reaction_sign, -1, "CCW");
                    });
                    ui.add(
                        DragValue::new(&mut motor.max_thrust_n)
                            .speed(0.02)
                            .prefix("Max thrust (N) "),
                    );
                    ui.add(
                        DragValue::new(&mut motor.reaction_torque_per_thrust_m)
                            .speed(0.001)
                            .prefix("Yaw torque / thrust (m) "),
                    );
                });
            });
        }
        ui.heading("Mass components");
        let mut remove = None;
        for (index, part) in self.project.components.iter_mut().enumerate() {
            ui.push_id(("component", index), |ui| {
                ui.collapsing(part.name.clone(), |ui| {
                    ui.text_edit_singleline(&mut part.name);
                    ui.add(
                        DragValue::new(&mut part.mass_kg)
                            .speed(0.001)
                            .prefix("Mass (kg) "),
                    );
                    vector(ui, "Position (m)", &mut part.center_m, 0.001);
                    vector(ui, "Box size (m)", &mut part.dimensions_m, 0.001);
                    if ui.button("Remove").clicked() {
                        remove = Some(index);
                    }
                });
            });
        }
        if let Some(index) = remove {
            self.project.components.remove(index);
        }
        if ui.button("Add component").clicked() {
            self.project.components.push(Component {
                name: "New component".into(),
                mass_kg: 0.01,
                center_m: Vec3::zeros(),
                dimensions_m: Vec3::repeat(0.025),
            });
        }
    }
}

impl eframe::App for App {
    fn update(&mut self, context: &egui::Context, _: &mut eframe::Frame) {
        if let Some((recording, status)) = self.simulation.poll() {
            self.replay.show_run(recording, status);
            self.tab = Tab::Replay;
        }
        egui::TopBottomPanel::top("tabs").show(context, |ui| {
            ui.horizontal(|ui| {
                ui.selectable_value(&mut self.tab, Tab::System, "System");
                ui.selectable_value(&mut self.tab, Tab::Simulation, "Simulation");
                ui.selectable_value(&mut self.tab, Tab::Replay, "Replay");
            });
        });
        egui::CentralPanel::default().show(context, |ui| match self.tab {
            Tab::System => {
                ui.horizontal(|ui| {
                    for (section, label) in [
                        (SystemSection::Airframe, "Airframe"),
                        (SystemSection::Sensors, "Sensors"),
                        (SystemSection::Filter, "Filter"),
                        (SystemSection::Controller, "Controller"),
                    ] {
                        ui.selectable_value(&mut self.system_section, section, label);
                    }
                });
                ui.separator();
                match self.system_section {
                    SystemSection::Airframe => self.editor.show(ui, self.format),
                    section => {
                        egui::ScrollArea::vertical()
                            .show(ui, |ui| match section {
                                SystemSection::Sensors => self.simulation.sensors(ui),
                                SystemSection::Filter => self.simulation.filter(ui),
                                SystemSection::Controller => self.simulation.controller(ui),
                                SystemSection::Airframe => unreachable!(),
                            })
                            .inner
                    }
                }
            }
            Tab::Simulation => self.simulation.show(ui, &self.editor),
            Tab::Replay => self.replay.show(ui, self.format),
        });
    }
}

fn main() -> eframe::Result {
    let recording = std::env::args().nth(1);
    let options = eframe::NativeOptions {
        renderer: eframe::Renderer::Wgpu,
        depth_buffer: 24,
        viewport: egui::ViewportBuilder::default().with_inner_size([1200., 800.]),
        ..Default::default()
    };
    eframe::run_native(
        "Quadcopter",
        options,
        Box::new(|context| {
            let format = context
                .wgpu_render_state
                .as_ref()
                .ok_or("wgpu renderer unavailable")?
                .target_format;
            let mut replay = Replay::default();
            let tab = if recording.is_some() {
                Tab::Replay
            } else {
                Tab::Simulation
            };
            if let Some(path) = recording {
                replay.open(path, context.egui_ctx.clone());
            }
            Ok(Box::new(App {
                editor: Editor::default(),
                replay,
                simulation: Simulation::default(),
                tab,
                system_section: SystemSection::default(),
                format,
            }))
        }),
    )
}
