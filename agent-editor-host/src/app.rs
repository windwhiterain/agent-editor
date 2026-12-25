//! Reference ISO transform-tree downstream application.

use std::collections::BTreeMap;

use agent_editor::{
    Color, Controller, DataEnum, Editor, Frame, InputEvent, Isometry, Key, OrbitCamera, Point,
    PointId, R3, SO3, SO3Context, Schema, SchemaId, View,
};
use agent_renderer::{
    ColorAttachment, Graph, LoadOp, Pass, RenderError, Resources, Target, WgpuRenderer,
};
use agent_renderer_viewport::ViewportApp;
use glam::{Mat3, Quat, Vec3};
use winit::event::WindowEvent;

use crate::mount::LayerMount;
use crate::winit_input::input_from_window_event;

const SCHEMA_ID: SchemaId = SchemaId::new(1);

/// Downstream host owning the camera, window integration, and renderer resources.
pub struct IsoTreeApp {
    editor: Editor,
    bones: Vec<Bone>,
    camera: OrbitCamera,
    mount: LayerMount,
    resources: Resources,
    graph: Graph,
    width: u32,
    height: u32,
    current_pick: Option<agent_editor::PickQuery>,
    last_cursor: Option<(f32, f32)>,
    exit_requested: bool,
    smoke: bool,
    smoke_checked: bool,
    trace: bool,
}

impl IsoTreeApp {
    pub fn new(smoke: bool, trace: bool) -> Self {
        let schemas = BTreeMap::from([(SCHEMA_ID, Schema::new([Color::ORANGE, Color::PURPLE]))]);
        let bones = sample_bones();
        let mut editor = Editor::new(schemas).with_namespace(1);
        editor.set_root(editor_tree(&bones));
        sync_editor(editor.root_mut(), &bones);
        let mount = LayerMount::new(editor.program());
        Self {
            editor,
            bones,
            camera: OrbitCamera::default(),
            mount,
            resources: Resources::default(),
            graph: Graph::default(),
            width: 960,
            height: 720,
            current_pick: None,
            last_cursor: None,
            exit_requested: false,
            smoke,
            smoke_checked: false,
            trace,
        }
    }

    pub fn set_trace(&mut self, trace: bool) {
        self.trace = trace;
    }

    pub fn editor(&self) -> &Editor {
        &self.editor
    }

    pub fn editor_mut(&mut self) -> &mut Editor {
        &mut self.editor
    }

    pub fn graph(&self) -> &Graph {
        &self.graph
    }

    pub fn resources(&self) -> &Resources {
        &self.resources
    }

    pub fn on_resize(&mut self, width: u32, height: u32) -> Result<(), RenderError> {
        self.width = width;
        self.height = height;
        Ok(())
    }

    pub fn view(&self) -> View {
        View {
            width: self.width,
            height: self.height,
            view_projection: self
                .camera
                .view_projection(self.width, self.height)
                .to_cols_array(),
        }
    }

    /// Applies downstream transform policy and produces a merged render frame.
    pub fn prepare_frame(&mut self) -> agent_editor::LayerFrame {
        self.sync_skeleton();
        if self.smoke && !self.smoke_checked && self.current_pick.is_none() {
            self.request_smoke_pick();
        }
        let view = self.view();
        let frame = self.editor.layer_frame(view);
        self.mount.apply(&frame, &mut self.resources);

        let mut passes = vec![Pass::Clear {
            color_targets: vec![ColorAttachment {
                target: Target::Surface,
                load: LoadOp::Clear,
                clear_value: [0.035, 0.045, 0.065, 1.0],
            }],
            depth: None,
        }];
        passes.extend(frame.color_passes.iter().cloned());
        if frame.pick.is_some() {
            passes.extend(frame.id_passes.iter().cloned());
        }
        self.graph = Graph { passes };
        self.current_pick = frame.pick;
        frame
    }

    /// Resolves the most recently rendered pick in a direct host.
    pub fn resolve_current_pick(&mut self, renderer: &WgpuRenderer) -> Result<(), RenderError> {
        let Some(query) = self.current_pick.take() else {
            return Ok(());
        };
        let region = self.mount.read_pick(renderer, &query)?;
        self.resolve_pick_region(&region);
        Ok(())
    }

    /// Resolves a pick returned by either a direct renderer or IPC daemon.
    pub fn resolve_pick_region(&mut self, region: &agent_editor::PickRegion) {
        self.editor.resolve_pick(region);
        if self.trace {
            eprintln!("pick {region:?} -> {:?}", self.editor.interaction().snapped);
        }
        if self.smoke && !self.smoke_checked {
            let expected = self
                .editor
                .root()
                .map(|root| agent_editor::Hit::Point(root.id));
            if self.editor.interaction().snapped != expected {
                panic!(
                    "smoke ID pick returned {:?}, expected {expected:?}",
                    self.editor.interaction().snapped
                );
            }
            self.smoke_checked = true;
            println!(
                "smoke: ID texture picked point {}",
                expected.unwrap().point().0
            );
        }
    }

    /// The editor's single input policy, plus downstream camera controls.
    pub fn on_input(&mut self, input: InputEvent) {
        if let InputEvent::CursorMoved { x, y } = input {
            if self.editor.interaction().orbiting
                && let Some((previous_x, previous_y)) = self.last_cursor
            {
                self.camera.yaw -= (x - previous_x) * 0.008;
                self.camera.pitch =
                    (self.camera.pitch + (y - previous_y) * 0.008).clamp(-1.45, 1.45);
            }
            self.last_cursor = Some((x, y));
        }
        if let InputEvent::Wheel { lines } = input {
            self.camera.distance = (self.camera.distance * (1.0 - lines * 0.08)).clamp(1.5, 30.0);
        }
        if matches!(
            input,
            InputEvent::Key {
                key: Key::Escape,
                pressed: true
            }
        ) {
            self.exit_requested = true;
        }
        if matches!(input, InputEvent::FocusLost) {
            self.last_cursor = None;
        }
        let view = self.view();
        self.editor.on_input(input, view);
        self.sync_skeleton();
    }

    fn sync_skeleton(&mut self) {
        apply_bones_from_editor(&mut self.bones, self.editor.root());
        sync_editor(self.editor.root_mut(), &self.bones);
    }

    pub fn should_exit(&self) -> bool {
        self.exit_requested
    }

    fn request_smoke_pick(&mut self) {
        let Some(root) = self.editor.root() else {
            return;
        };
        let view = self.view();
        let clip = glam::Mat4::from_cols_array(&view.view_projection)
            * root.position.translation.extend(1.0);
        if clip.w <= 0.0 {
            return;
        }
        let x = ((clip.x / clip.w * 0.5 + 0.5) * self.width as f32).round() as u32;
        let y = ((0.5 - clip.y / clip.w * 0.5) * self.height as f32).round() as u32;
        let radius = (self.editor.style().pick_radius * self.height as f32
            / self.editor.style().reference_height)
            .round()
            .max(1.0) as u32;
        self.editor.interaction_mut().request_pick(
            x.min(self.width.saturating_sub(1)),
            y.min(self.height.saturating_sub(1)),
            radius,
            self.width,
            self.height,
        );
    }
}

impl ViewportApp for IsoTreeApp {
    fn graph(&self) -> &Graph {
        &self.graph
    }

    fn resources(&self) -> &Resources {
        &self.resources
    }

    fn ready(&self) -> bool {
        !self.graph.passes.is_empty()
    }

    fn on_resize(&mut self, width: u32, height: u32) -> Result<(), RenderError> {
        IsoTreeApp::on_resize(self, width, height)
    }

    fn on_event(&mut self, event: &WindowEvent) {
        if let Some(input) = input_from_window_event(event) {
            self.on_input(input);
        }
    }

    fn before_render(
        &mut self,
        _renderer: &mut WgpuRenderer,
        width: u32,
        height: u32,
    ) -> Result<(), RenderError> {
        self.on_resize(width, height)?;
        self.prepare_frame();
        Ok(())
    }

    fn after_render(
        &mut self,
        renderer: &mut WgpuRenderer,
        _width: u32,
        _height: u32,
    ) -> Result<(), RenderError> {
        self.resolve_current_pick(renderer)
    }

    fn should_exit(&self) -> bool {
        self.exit_requested
    }
}

/// The downstream skeleton owns rest/current isometries. The editor only
/// receives world positions and per-controller contexts derived from them.
#[derive(Clone, Debug)]
struct Bone {
    id: PointId,
    parent: Option<usize>,
    rest: Isometry,
    current: Isometry,
}

fn sample_bones() -> Vec<Bone> {
    let root_rest = Isometry::from_rotation(Quat::from_axis_angle(Vec3::X, 0.2));
    let child_rest = Isometry {
        translation: Vec3::new(1.2, 0.0, 0.0),
        rotation: Quat::from_axis_angle(Vec3::Y, -0.25),
    };
    vec![
        Bone {
            id: PointId::new(1),
            parent: None,
            rest: root_rest,
            current: root_rest,
        },
        Bone {
            id: PointId::new(2),
            parent: Some(0),
            rest: child_rest,
            current: child_rest.then(Isometry::from_rotation(Quat::from_axis_angle(Vec3::Z, 0.6))),
        },
    ]
}

fn editor_tree(bones: &[Bone]) -> Point {
    fn build(bones: &[Bone], index: usize, parent: Isometry, parent_rest: Isometry) -> Point {
        let bone = &bones[index];
        let current = parent.then(bone.current);
        let rest = parent_rest.then(bone.rest);
        let mut point = Point::new(
            bone.id,
            SCHEMA_ID,
            R3::new(current.translation),
            vec![
                Controller::r3(
                    Frame::from_isometry(parent),
                    R3::new(bone.current.translation),
                ),
                Controller::so3(
                    SO3Context::new(Mat3::from_quat(rest.rotation), Vec3::Z, Mat3::IDENTITY),
                    SO3::new(rest.rotation.conjugate() * current.rotation),
                ),
            ],
        );
        point.current_controller = agent_editor::Index::new(1);
        for (child_index, child) in bones.iter().enumerate() {
            if child.parent == Some(index) {
                point = point.with_child(build(bones, child_index, current, rest));
            }
        }
        point
    }
    build(bones, 0, Isometry::identity(), Isometry::identity())
}

fn apply_bones_from_editor(bones: &mut [Bone], root: Option<&Point>) {
    fn apply(bones: &mut [Bone], point: &Point, parent: Isometry) {
        if let Some(bone) = bones.iter_mut().find(|bone| bone.id == point.id) {
            for controller in &point.controllers {
                match controller.data {
                    DataEnum::R3 { data, .. } => bone.current.translation = data.translation,
                    // SO3 edited data is the joint's own rotation relative to
                    // its rest; the bone stores a parent-frame local rotation.
                    DataEnum::SO3 { data, .. } => {
                        bone.current.rotation = (bone.rest.rotation * data.rotation).normalize()
                    }
                    // A number is not a transform: nothing here to write.
                    DataEnum::R1 { .. } => {}
                }
            }
            let current = parent.then(bone.current);
            for child in &point.children {
                apply(bones, child, current);
            }
        }
    }
    if let Some(root) = root {
        apply(bones, root, Isometry::identity());
    }
}

fn sync_editor(root: Option<&mut Point>, bones: &[Bone]) {
    fn sync(point: &mut Point, bones: &[Bone], parent: Isometry, parent_rest: Isometry) {
        let Some(bone) = bones.iter().find(|bone| bone.id == point.id) else {
            return;
        };
        let current = parent.then(bone.current);
        let rest = parent_rest.then(bone.rest);
        point.position = R3::new(current.translation);
        for controller in &mut point.controllers {
            match &mut controller.data {
                DataEnum::R3 { context, data } => {
                    *context = Frame::from_isometry(parent);
                    *data = R3::new(bone.current.translation);
                }
                DataEnum::SO3 { context, data } => {
                    *context =
                        SO3Context::new(Mat3::from_quat(rest.rotation), Vec3::Z, Mat3::IDENTITY);
                    *data = SO3::new(rest.rotation.conjugate() * current.rotation);
                }
                // A number is not a transform: nothing here to write.
                DataEnum::R1 { .. } => {}
            }
        }
        for child in &mut point.children {
            sync(child, bones, current, rest);
        }
    }
    if let Some(root) = root {
        sync(root, bones, Isometry::identity(), Isometry::identity());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn edited_world_rotation_round_trips_without_accumulating_parent_rotation() {
        let mut bones = sample_bones();
        let rests = bones.iter().map(|bone| bone.rest).collect::<Vec<_>>();
        let mut editor = Editor::new(BTreeMap::from([(
            SCHEMA_ID,
            Schema::new([Color::ORANGE, Color::PURPLE]),
        )]));
        editor.set_root(editor_tree(&bones));
        let parent_rotation = bones[0].current.rotation;
        let child_local = Quat::from_axis_angle(Vec3::X, 0.7);
        let root = editor.root_mut().unwrap();
        let child = &mut root.children[0];
        child.controllers[0].data =
            DataEnum::r3(Frame::identity(), R3::new(Vec3::new(0.5, 0.25, -1.0)));
        // The data is the joint's own rotation relative to its rest.
        let child_rest = rests[1].rotation;
        child.controllers[1].data = DataEnum::so3(
            SO3Context::new(
                Mat3::from_quat(parent_rotation * child_rest),
                Vec3::Z,
                Mat3::IDENTITY,
            ),
            SO3::new(child_rest.conjugate() * child_local),
        );
        apply_bones_from_editor(&mut bones, editor.root());
        assert!((bones[1].current.rotation - child_local).length() < 1.0e-5);
        for (bone, rest) in bones.iter().zip(rests) {
            assert_eq!(bone.rest, rest);
        }
        sync_editor(editor.root_mut(), &bones);
        let child = &editor.root().unwrap().children[0];
        let expected_position = parent_rotation * Vec3::new(0.5, 0.25, -1.0);
        assert!((child.position.translation - expected_position).length() < 1.0e-5);
        assert!(matches!(
            child.controllers[1].data,
            DataEnum::SO3 { data, .. }
                if (data.rotation - child_rest.conjugate() * child_local).length() < 1.0e-5
        )); // A second synchronization must be stable.
        apply_bones_from_editor(&mut bones, editor.root());
        assert!((bones[1].current.rotation - child_local).length() < 1.0e-5);
    }

    #[test]
    fn downstream_keeps_rest_and_derives_independent_controller_contexts() {
        let bones = sample_bones();
        let mut editor = Editor::new(BTreeMap::from([(
            SCHEMA_ID,
            Schema::new([Color::ORANGE, Color::PURPLE]),
        )]));
        editor.set_root(editor_tree(&bones));
        let root = editor.root().unwrap();
        let child = &root.children[0];
        assert_eq!(root.position.translation, Vec3::ZERO);
        // A frame asked for its rotation costs a couple of ULPs, so compare the
        // quaternion's vector part rather than the bits.
        let DataEnum::R3 { context, .. } = child.controllers[0].data else {
            panic!("the first controller is R3");
        };
        let round = context.rotation().conjugate() * bones[0].current.rotation;
        assert!(round.xyz().length() < 1.0e-6, "{round:?}");
        assert!(matches!(
            child.controllers[1].data,
            DataEnum::SO3 { context, data }
                if (Quat::from_mat3(&context.linear)
                    .conjugate()
                    * (bones[0].rest.rotation * bones[1].rest.rotation))
                    .xyz()
                    .length()
                    < 1.0e-6
                    && (data
                        .rotation
                        .conjugate()
                        * ((bones[0].rest.rotation * bones[1].rest.rotation).conjugate()
                            * (bones[0].current.rotation * bones[1].current.rotation)))
                        .xyz()
                        .length()
                        < 1.0e-6
        ));
    }
}
