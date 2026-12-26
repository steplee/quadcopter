use bytemuck::{Pod, Zeroable};
use eframe::{egui, egui_wgpu};
use nalgebra::{Matrix4, Point3, Rotation3, Vector3, Vector4};
use quadcopter::{Attitude, Result, Vec3, airframe::Project};
use std::path::Path;
use wgpu::util::DeviceExt;

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct Vertex {
    position: [f32; 4],
    color: [f32; 3],
    grid_xy: [f32; 2],
    ground: f32,
}

impl Vertex {
    fn solid(position: [f32; 4], color: [f32; 3]) -> Self {
        Self {
            position,
            color,
            grid_xy: [0.; 2],
            ground: 0.,
        }
    }

    fn world_position(&self) -> Vec3 {
        let [x, y, z, _] = self.position;
        Vec3::new(x, y, z)
    }
}

#[derive(Clone)]
struct Segment {
    start: Vec3,
    end: Vec3,
    color: [f32; 3],
    width_px: f32,
}

#[derive(Clone, Default)]
pub struct Mesh {
    vertices: Vec<Vertex>,
    lines: Vec<Segment>,
    dots: Vec<(Vec3, egui::Color32)>,
}

impl Mesh {
    fn triangle(&mut self, points: [Vec3; 3], color: [f32; 3]) {
        let normal = (points[1] - points[0]).cross(&(points[2] - points[0]));
        let light = Vec3::new(0.3, -0.4, 0.85).normalize();
        let shade = normal
            .try_normalize(1e-12)
            .map_or(0.7, |n| 0.62 + 0.38 * n.dot(&light).abs());
        self.vertices
            .extend(points.map(|p| Vertex::solid(p.push(1.).into(), color.map(|c| c * shade))));
    }

    fn cuboid(&mut self, center: Vec3, dimensions: Vec3, angle: f32, color: [f32; 3]) {
        let rotation = Rotation3::from_axis_angle(&Vec3::z_axis(), angle);
        let p: [Vec3; 8] = std::array::from_fn(|i| {
            let direction = Vec3::new(
                if i & 1 == 0 { -1. } else { 1. },
                if i & 2 == 0 { -1. } else { 1. },
                if i & 4 == 0 { -1. } else { 1. },
            );
            center + rotation * (direction.component_mul(&dimensions) * 0.5)
        });
        for [a, b, c, d] in [
            [0, 1, 3, 2],
            [4, 5, 7, 6],
            [0, 1, 5, 4],
            [1, 3, 7, 5],
            [2, 3, 7, 6],
            [0, 2, 6, 4],
        ] {
            self.triangle([p[a], p[b], p[c]], color);
            self.triangle([p[a], p[c], p[d]], color);
        }
    }

    pub fn airframe(project: &Project, imported: Option<&Mesh>, show_components: bool) -> Self {
        let mut mesh = Self::default();
        if let (Some(imported), Some(model)) = (imported, &project.model) {
            let rotation = model.rotation_deg.map(f32::to_radians);
            mesh.append(
                imported,
                model.offset_m,
                Attitude::from_euler_angles(rotation.x, rotation.y, rotation.z),
                model.scale,
                None,
            );
        } else {
            mesh.cuboid(
                Vec3::zeros(),
                project.frame_dimensions_m,
                0.,
                [0.17, 0.32, 0.46],
            );
            for motor in &project.motors {
                let p = motor.center_m;
                mesh.cuboid(
                    p * 0.5,
                    Vec3::new(p.xy().norm(), 0.019, 0.017),
                    p.y.atan2(p.x),
                    [0.30, 0.40, 0.49],
                );
            }
        }
        for motor in &project.motors {
            let color = if motor.yaw_reaction_sign > 0 {
                [0.21, 0.77, 0.65]
            } else {
                [0.36, 0.58, 0.91]
            };
            mesh.cuboid(
                motor.center_m + Vec3::z() * 0.02,
                Vec3::new(0.09, 0.012, 0.009),
                0.,
                color,
            );
            mesh.cuboid(motor.center_m, Vec3::new(0.032, 0.032, 0.023), 0., color);
        }
        if show_components {
            for part in &project.components {
                mesh.cuboid(
                    part.center_m,
                    part.dimensions_m * 0.97,
                    0.,
                    [0.51, 0.48, 0.62],
                );
            }
            if let Ok(airframe) = project.airframe() {
                let center = airframe.center_of_mass_m;
                for axis in 0..3 {
                    let mut sizes = Vec3::repeat(0.006);
                    sizes[axis] = 0.12;
                    mesh.cuboid(center, sizes, 0., [1., 0.66, 0.22]);
                }
            }
        }
        mesh
    }

    pub fn marker(&mut self, position: Vec3, size: f32, color: [f32; 3]) {
        self.cuboid(position, Vec3::repeat(size), 0., color);
    }

    pub fn dot(&mut self, position: Vec3, color: egui::Color32) {
        self.dots.push((position, color));
    }

    pub fn line(&mut self, start: Vec3, end: Vec3, color: [f32; 3], width_px: f32) {
        self.lines.push(Segment {
            start,
            end,
            color,
            width_px,
        });
    }

    pub fn append(
        &mut self,
        mesh: &Self,
        position: Vec3,
        attitude: Attitude,
        scale: f32,
        tint: Option<[f32; 3]>,
    ) {
        self.vertices.extend(mesh.vertices.iter().map(|vertex| {
            let p = position + attitude * (vertex.world_position() * scale);
            Vertex::solid(p.push(1.).into(), tint.unwrap_or(vertex.color))
        }));
    }
}

pub fn load_glb(path: &Path) -> Result<Mesh> {
    if !path
        .extension()
        .is_some_and(|ext| ext.eq_ignore_ascii_case("glb"))
    {
        return Err("select a GLB file".into());
    }
    let asset = gltf::Gltf::open(path)?;
    let data = asset
        .blob
        .as_deref()
        .ok_or("GLB has no embedded geometry")?;
    let scene = asset
        .default_scene()
        .or_else(|| asset.scenes().next())
        .ok_or("GLB has no scene")?;
    let mut mesh = Mesh::default();
    for node in scene.nodes() {
        append_node(node, Matrix4::identity(), data, &mut mesh)?;
    }
    if mesh.vertices.is_empty() {
        return Err("GLB contains no supported triangle geometry".into());
    }
    Ok(mesh)
}

fn append_node(
    node: gltf::Node<'_>,
    parent: Matrix4<f32>,
    data: &[u8],
    mesh: &mut Mesh,
) -> Result<()> {
    let matrix = parent * Matrix4::from(node.transform().matrix());
    if let Some(source) = node.mesh() {
        for primitive in source.primitives() {
            if primitive.mode() != gltf::mesh::Mode::Triangles {
                continue;
            }
            let reader = primitive.reader(|buffer| match buffer.source() {
                gltf::buffer::Source::Bin => Some(data),
                gltf::buffer::Source::Uri(_) => None,
            });
            let vertices: Vec<_> = reader
                .read_positions()
                .ok_or("GLB primitive lacks embedded positions")?
                .map(|[x, y, z]| {
                    let p = matrix * Vector4::new(x, y, z, 1.);
                    // glTF is Y-up. Rotate to the editor's Z-up frame.
                    Vec3::new(p.x, -p.z, p.y)
                })
                .collect();
            let indices: Vec<_> = match reader.read_indices() {
                Some(indices) => indices.into_u32().collect(),
                None => (0..vertices.len() as u32).collect(),
            };
            let [r, g, b, _] = primitive
                .material()
                .pbr_metallic_roughness()
                .base_color_factor();
            for triangle in indices.chunks_exact(3) {
                let point = |index: usize| {
                    vertices
                        .get(triangle[index] as usize)
                        .copied()
                        .ok_or("invalid GLB vertex index")
                };
                mesh.triangle([point(0)?, point(1)?, point(2)?], [r, g, b]);
            }
        }
    }
    for child in node.children() {
        append_node(child, matrix, data, mesh)?;
    }
    Ok(())
}

pub struct View {
    pub focus: Vec3,
    pub radius: f32,
    pub ground_height: Option<f32>,
    pub orbit_target: Option<Vec3>,
}

const ORBIT_DISTANCE_M: f32 = 2.5;
const BASE_FLY_SPEED_M_S: f32 = 4.;
const FLY_SPEED_PER_M_ALTITUDE: f32 = 0.5;
const BOOST_MULTIPLIER: f32 = 3.;
const NEAR_M: f32 = 0.025;
type ClipPoint = [f32; 4];

struct Projection {
    view: Matrix4<f32>,
    half_width: f32,
    half_height: f32,
    perspective: bool,
    depth: f32,
    eye_distance: f32,
}

impl Projection {
    fn project(&self, world: Vec3) -> ClipPoint {
        let p = self.view * world.push(1.);
        let x = p.x / self.half_width;
        let y = p.y / self.half_height;
        if self.perspective {
            let w = -p.z;
            let near = NEAR_M;
            let z = (w - near) * self.depth / (self.depth - near);
            [x, y, z, w]
        } else {
            let z = 0.5 + (-p.z - self.eye_distance) / (2. * self.depth);
            [x, y, z, 1.]
        }
    }

    fn viewport_point(&self, world: Vec3, rect: egui::Rect) -> Option<egui::Pos2> {
        let [x, y, z, w] = self.project(world);
        (w > 0. && (0. ..=w).contains(&z) && x.abs() <= w && y.abs() <= w)
            .then(|| rect.center() + egui::vec2(x / w * rect.width(), -y / w * rect.height()) * 0.5)
    }
}

fn clip_line_near(mut start: ClipPoint, mut end: ClipPoint) -> Option<(ClipPoint, ClipPoint)> {
    let start_behind = start[3] < NEAR_M;
    let end_behind = end[3] < NEAR_M;
    if start_behind && end_behind {
        return None;
    }
    let intersect = |outside: ClipPoint, inside: ClipPoint| {
        let t = (NEAR_M - outside[3]) / (inside[3] - outside[3]);
        let mut point = std::array::from_fn(|i| outside[i] + (inside[i] - outside[i]) * t);
        point[3] = NEAR_M;
        point
    };
    if start_behind {
        start = intersect(start, end);
    } else if end_behind {
        end = intersect(end, start);
    }
    Some((start, end))
}

fn push_line(
    vertices: &mut Vec<Vertex>,
    segment: Segment,
    viewport_px: egui::Vec2,
    project: &Projection,
) {
    let Some((start, end)) =
        clip_line_near(project.project(segment.start), project.project(segment.end))
    else {
        return;
    };
    let [sx, sy, sz, sw] = start;
    let [ex, ey, ez, ew] = end;
    let direction = egui::vec2(
        (ex / ew - sx / sw) * viewport_px.x,
        (ey / ew - sy / sw) * viewport_px.y,
    );
    if direction.length_sq() < 0.01 {
        return;
    }
    let normal = direction.rot90().normalized() * segment.width_px;
    let dx = normal.x / viewport_px.x;
    let dy = normal.y / viewport_px.y;
    let corners = [
        [sx + dx * sw, sy + dy * sw, sz, sw],
        [sx - dx * sw, sy - dy * sw, sz, sw],
        [ex + dx * ew, ey + dy * ew, ez, ew],
        [ex - dx * ew, ey - dy * ew, ez, ew],
    ];
    vertices.extend([0, 1, 2, 2, 1, 3].map(|index| Vertex::solid(corners[index], segment.color)));
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum CameraMode {
    Overview,
    Orbit { pivot: Vec3, distance: f32 },
    Free { eye: Vec3 },
}

pub struct Camera {
    yaw: f32,
    pitch: f32,
    zoom: f32,
    mode: CameraMode,
}

impl Default for Camera {
    fn default() -> Self {
        Self {
            yaw: -0.8,
            pitch: 0.55,
            zoom: 1.,
            mode: CameraMode::Overview,
        }
    }
}

impl Camera {
    pub fn is_overview(&self) -> bool {
        matches!(self.mode, CameraMode::Overview)
    }
    pub fn is_orbiting(&self) -> bool {
        matches!(self.mode, CameraMode::Orbit { .. })
    }
    pub fn is_free(&self) -> bool {
        matches!(self.mode, CameraMode::Free { .. })
    }

    pub fn orbit(&mut self, target: Vec3) {
        self.mode = CameraMode::Orbit {
            pivot: target,
            distance: ORBIT_DISTANCE_M,
        };
    }

    fn outward(&self) -> Vec3 {
        Vec3::new(
            self.pitch.cos() * self.yaw.cos(),
            self.pitch.cos() * self.yaw.sin(),
            self.pitch.sin(),
        )
    }

    fn toggle_target(&mut self, target: Option<Vec3>) {
        match self.mode {
            CameraMode::Orbit { pivot, distance } => {
                self.mode = CameraMode::Free {
                    eye: pivot + self.outward() * distance,
                };
            }
            _ => {
                if let Some(target) = target {
                    self.orbit(target);
                }
            }
        }
    }

    fn translate(
        &mut self,
        forward_axis: f32,
        right_axis: f32,
        dt: f32,
        ground_height: f32,
        boosted: bool,
    ) {
        let forward = -self.outward();
        let right = forward.cross(&Vec3::z()).normalize();
        if let CameraMode::Free { eye } = &mut self.mode {
            let motion = forward * forward_axis + right * right_axis;
            let altitude = (eye.z - ground_height).max(0.);
            let speed = BASE_FLY_SPEED_M_S + altitude * FLY_SPEED_PER_M_ALTITUDE;
            let multiplier = if boosted { BOOST_MULTIPLIER } else { 1. };
            *eye += motion / motion.norm().max(1.) * speed * multiplier * dt;
        }
    }

    fn process_input(&mut self, ui: &egui::Ui, response: &egui::Response, view: &View) {
        if response.clicked_by(egui::PointerButton::Primary)
            || response.drag_started_by(egui::PointerButton::Primary)
        {
            response.request_focus();
        } else if response.clicked_elsewhere() {
            response.surrender_focus();
        }
        if let CameraMode::Orbit { pivot, .. } = &mut self.mode
            && let Some(target) = view.orbit_target
        {
            *pivot = target;
        }
        if response.has_focus() {
            let toggle = ui.input(|i| {
                i.events.iter().any(|event| {
                    matches!(event,
                egui::Event::Key { key: egui::Key::F, pressed: true, repeat: false, modifiers, .. }
                    if modifiers.is_none())
                })
            });
            if toggle {
                self.toggle_target(view.orbit_target);
                ui.ctx().request_repaint();
            }

            let (forward, right, dt, boosted) = ui.input(|i| {
                let down = |key| f32::from(i.key_down(key));
                (
                    down(egui::Key::W) - down(egui::Key::S),
                    down(egui::Key::D) - down(egui::Key::A),
                    i.stable_dt.min(0.05),
                    i.modifiers.shift,
                )
            });
            if self.is_free() && (forward != 0. || right != 0.) {
                self.translate(
                    forward,
                    right,
                    dt,
                    view.ground_height.unwrap_or(0.),
                    boosted,
                );
                ui.ctx().request_repaint();
            }
        }

        if response.dragged_by(egui::PointerButton::Primary) {
            let delta = ui.input(|i| i.pointer.delta());
            self.yaw = (self.yaw - delta.x * 0.009).rem_euclid(std::f32::consts::TAU);
            let minimum = if self.is_overview() && view.ground_height.is_some() {
                0.12
            } else {
                -1.53
            };
            self.pitch = (self.pitch + delta.y * 0.009).clamp(minimum, 1.53);
        }

        if response.hovered() {
            let zoom =
                ui.input(|i| i.zoom_delta().max(0.1) * (i.smooth_scroll_delta.y * 0.003).exp());
            match &mut self.mode {
                CameraMode::Overview => self.zoom = (self.zoom * zoom).clamp(0.15, 12.),
                CameraMode::Orbit { distance, .. } => {
                    *distance = (*distance / zoom).clamp(0.15, 250.)
                }
                CameraMode::Free { .. } => {}
            }
        }
    }

    pub fn show(
        &mut self,
        ui: &mut egui::Ui,
        mesh: Mesh,
        view: View,
        height: f32,
        format: wgpu::TextureFormat,
    ) {
        let (rect, _) = ui.allocate_exact_size(
            egui::vec2(ui.available_width(), height),
            egui::Sense::hover(),
        );
        let response = ui.interact(
            rect,
            ui.id().with("camera-viewport"),
            egui::Sense::click_and_drag(),
        );
        self.process_input(ui, &response, &view);

        let direction = self.outward();
        let radius = view.radius.max(0.05) / self.zoom;
        let aspect = (rect.width() / rect.height()).max(0.25);
        let (eye, eye_distance) = match self.mode {
            CameraMode::Overview => (view.focus + direction * radius * 30., radius * 30.),
            CameraMode::Orbit { pivot, distance } => (pivot + direction * distance, distance),
            CameraMode::Free { eye } => (eye, 0.),
        };
        let camera_view = Matrix4::look_at_rh(
            &Point3::from(eye),
            &Point3::from(eye - direction),
            &Vector3::z(),
        );
        let perspective = !self.is_overview();
        let depth = if perspective {
            (view.radius * 12.).max(2_000.)
        } else {
            radius * 50. + view.focus.z.abs() * 20.
        };
        let half_height = if perspective {
            (25_f32.to_radians()).tan()
        } else {
            radius
        };
        let projection = Projection {
            view: camera_view,
            half_width: half_height * aspect,
            half_height,
            perspective,
            depth,
            eye_distance,
        };

        let mut vertices = Vec::with_capacity(mesh.vertices.len() + mesh.lines.len() * 6 + 6);
        if let Some(z) = view.ground_height {
            let (center, half_extent) = if perspective {
                (eye, depth * 1.5)
            } else {
                let pitch_z = direction.z.max(0.12);
                (
                    view.focus - direction * ((view.focus.z - z) / pitch_z),
                    (projection.half_width + radius / pitch_z) * 1.05,
                )
            };
            let corners = [(-1., -1.), (1., -1.), (1., 1.), (-1., 1.)].map(|(x, y)| {
                let p = Vec3::new(center.x + x * half_extent, center.y + y * half_extent, z);
                Vertex {
                    position: projection.project(p),
                    color: [0.; 3],
                    grid_xy: [p.x, p.y],
                    ground: 1.,
                }
            });
            vertices.extend([0, 1, 2, 0, 2, 3].map(|index| corners[index]));
        }
        let viewport_px = rect.size() * ui.ctx().pixels_per_point();
        for line in mesh.lines {
            push_line(&mut vertices, line, viewport_px, &projection);
        }
        vertices.extend(mesh.vertices.into_iter().map(|mut vertex| {
            vertex.position = projection.project(vertex.world_position());
            vertex
        }));
        ui.painter()
            .rect_filled(rect, 0., egui::Color32::from_rgb(12, 17, 25));
        ui.painter().add(egui_wgpu::Callback::new_paint_callback(
            rect,
            DrawScene { vertices, format },
        ));
        // Screen-sized markers remain legible over the vehicle and ground grid.
        let overlay = ui.painter().with_clip_rect(rect);
        for (position, color) in mesh.dots {
            if let Some(point) = projection.viewport_point(position, rect) {
                overlay.circle(
                    point,
                    4.5,
                    color,
                    egui::Stroke::new(1.2, egui::Color32::from_gray(26)),
                );
            }
        }
        if response.has_focus() {
            ui.painter().rect_stroke(
                rect,
                0.,
                ui.visuals().selection.stroke,
                egui::StrokeKind::Inside,
            );
        }
    }
}

struct DrawScene {
    vertices: Vec<Vertex>,
    format: wgpu::TextureFormat,
}
struct GpuScene {
    pipeline: wgpu::RenderPipeline,
    vertices: wgpu::Buffer,
    count: u32,
}

impl egui_wgpu::CallbackTrait for DrawScene {
    fn prepare(
        &self,
        device: &wgpu::Device,
        _: &wgpu::Queue,
        _: &egui_wgpu::ScreenDescriptor,
        _: &mut wgpu::CommandEncoder,
        resources: &mut egui_wgpu::CallbackResources,
    ) -> Vec<wgpu::CommandBuffer> {
        let vertices = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("scene geometry"),
            contents: bytemuck::cast_slice(&self.vertices),
            usage: wgpu::BufferUsages::VERTEX,
        });
        if let Some(scene) = resources.get_mut::<GpuScene>() {
            scene.vertices = vertices;
            scene.count = self.vertices.len() as u32;
            return Vec::new();
        }
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("scene shaders"),
            source: wgpu::ShaderSource::Wgsl(include_str!("scene.wgsl").into()),
        });
        let attributes =
            wgpu::vertex_attr_array![0 => Float32x4, 1 => Float32x3, 2 => Float32x2, 3 => Float32];
        let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("scene pipeline"),
            layout: None,
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vertex"),
                compilation_options: Default::default(),
                buffers: &[wgpu::VertexBufferLayout {
                    array_stride: size_of::<Vertex>() as u64,
                    step_mode: wgpu::VertexStepMode::Vertex,
                    attributes: &attributes,
                }],
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fragment"),
                compilation_options: Default::default(),
                targets: &[Some(self.format.into())],
            }),
            primitive: Default::default(),
            depth_stencil: Some(wgpu::DepthStencilState {
                format: wgpu::TextureFormat::Depth24Plus,
                depth_write_enabled: true,
                depth_compare: wgpu::CompareFunction::LessEqual,
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: Default::default(),
            multiview: None,
            cache: None,
        });
        resources.insert(GpuScene {
            pipeline,
            vertices,
            count: self.vertices.len() as u32,
        });
        Vec::new()
    }

    fn paint(
        &self,
        _: egui::PaintCallbackInfo,
        pass: &mut wgpu::RenderPass<'static>,
        resources: &egui_wgpu::CallbackResources,
    ) {
        if let Some(scene) = resources.get::<GpuScene>() {
            pass.set_pipeline(&scene.pipeline);
            pass.set_vertex_buffer(0, scene.vertices.slice(..));
            pass.draw(0..scene.count, 0..1);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn detaching_preserves_eye_and_orientation() {
        let pivot = Vec3::new(12., 8., 5.);
        let mut camera = Camera::default();
        camera.toggle_target(Some(pivot));
        let direction = camera.outward();
        let eye = pivot + direction * ORBIT_DISTANCE_M;
        camera.toggle_target(Some(pivot));
        assert_eq!(camera.mode, CameraMode::Free { eye });
        assert_eq!(camera.outward(), direction);
        camera.yaw -= 0.2;
        assert_eq!(camera.mode, CameraMode::Free { eye });
        assert_ne!(camera.outward(), direction);
        camera.toggle_target(Some(pivot + Vec3::x()));
        assert_eq!(
            camera.mode,
            CameraMode::Orbit {
                pivot: pivot + Vec3::x(),
                distance: ORBIT_DISTANCE_M
            }
        );
    }

    #[test]
    fn free_motion_uses_camera_axes_including_pitch() {
        let mut camera = Camera {
            mode: CameraMode::Free { eye: Vec3::zeros() },
            yaw: 0.,
            pitch: 0.5,
            ..Camera::default()
        };
        camera.translate(1., 0., 0.25, 0., false);
        assert_eq!(
            camera.mode,
            CameraMode::Free {
                eye: -camera.outward()
            }
        );
        camera.translate(0., 1., 0.25, 0., false);
        let CameraMode::Free { eye } = camera.mode else {
            unreachable!()
        };
        assert!((eye + camera.outward() - Vec3::y()).norm() < 1e-6);
    }

    #[test]
    fn free_motion_speeds_up_with_altitude_and_shift() {
        let travel = |height, boosted| {
            let mut camera = Camera {
                mode: CameraMode::Free {
                    eye: Vec3::new(0., 0., height),
                },
                yaw: 0.,
                pitch: 0.,
                ..Camera::default()
            };
            camera.translate(1., 0., 1., 10., boosted);
            let CameraMode::Free { eye } = camera.mode else {
                unreachable!()
            };
            -eye.x
        };
        assert_eq!(travel(9., false), 4.);
        assert_eq!(travel(10., true), 12.);
        assert_eq!(travel(30., false), 14.);
        assert_eq!(travel(30., true), 42.);
    }

    #[test]
    fn trail_segment_crossing_near_plane_is_clipped_before_dividing() {
        let start = [1., 0., -1., -1.];
        let end = [2., 0., 1., 1.];
        let (clipped, unchanged) = clip_line_near(start, end).unwrap();
        assert_eq!(clipped[3], NEAR_M);
        assert_eq!(unchanged, end);
        assert!(clipped[0] > start[0] && clipped[0] < end[0]);
        assert!(clip_line_near(start, start).is_none());
    }

    #[test]
    fn ground_and_model_shader_validates() {
        let module = naga::front::wgsl::parse_str(include_str!("scene.wgsl")).unwrap();
        naga::valid::Validator::new(
            naga::valid::ValidationFlags::all(),
            naga::valid::Capabilities::default(),
        )
        .validate(&module)
        .unwrap();
    }
}
