//! GPU-free editor state machine and layer-frame production.

use std::collections::BTreeMap;

use crate::camera::ViewCamera;
use crate::controller::{DataEnum, Group, GroupId, GroupSchema, SchemaId};
use crate::gizmo::{self, GizmoStyle};
use crate::input::{
    InputEvent, Interaction, Key, PointerButton, ScreenDelta, apply_group_drag,
    screen_delta_to_frame_at,
};
use crate::layer;
use crate::protocol::{BufferUpdate, LayerFrame, LayerProgram, PickRegion, TextureUpdate, View};

/// Owns controller trees, schemas, interaction state, and layer production.
///
/// The downstream application still owns the camera and decides how controller
/// data is written into transforms. It calls [`Editor::set_root`] or mutates
/// [`Editor::root_mut`], applies its policy, then asks for a new layer frame.
pub struct Editor {
    root: Option<Group>,
    schemas: BTreeMap<SchemaId, GroupSchema>,
    interaction: Interaction,
    style: GizmoStyle,
    namespace: u32,
    key_q: bool,
    key_w: bool,
    key_e: bool,
    frame: u64,
    geometry: Option<crate::geometry::Geometry>,
    geometry_revision: u64,
    camera_revision: u64,
    texture_revision: u64,
    last_view: Option<View>,
    last_size: Option<(u32, u32)>,
    last_pick: Option<crate::protocol::PickQuery>,
}

impl Editor {
    pub fn new(schemas: BTreeMap<SchemaId, GroupSchema>) -> Self {
        Self {
            root: None,
            schemas,
            interaction: Interaction::default(),
            style: GizmoStyle::default(),
            namespace: 0,
            key_q: false,
            key_w: false,
            key_e: false,
            frame: 0,
            geometry: None,
            geometry_revision: 0,
            camera_revision: 0,
            texture_revision: 0,
            last_view: None,
            last_size: None,
            last_pick: None,
        }
    }

    pub fn with_namespace(mut self, namespace: u32) -> Self {
        self.namespace = namespace & 0xffff;
        self
    }

    pub fn with_style(mut self, style: GizmoStyle) -> Self {
        self.style = style;
        self
    }

    pub fn set_root(&mut self, root: Group) {
        self.root = Some(root);
    }

    pub fn root(&self) -> Option<&Group> {
        self.root.as_ref()
    }

    pub fn root_mut(&mut self) -> Option<&mut Group> {
        self.root.as_mut()
    }

    pub fn schemas(&self) -> &BTreeMap<SchemaId, GroupSchema> {
        &self.schemas
    }

    pub fn interaction(&self) -> &Interaction {
        &self.interaction
    }

    pub fn interaction_mut(&mut self) -> &mut Interaction {
        &mut self.interaction
    }

    pub fn style(&self) -> GizmoStyle {
        self.style
    }

    pub fn set_style(&mut self, style: GizmoStyle) {
        self.style = style;
    }

    pub fn namespace(&self) -> u32 {
        self.namespace
    }

    /// Static resources and pipelines for this editor layer.
    pub fn program(&self) -> LayerProgram {
        layer::program(self.namespace)
    }

    /// Produces the next self-describing frame.
    ///
    /// Buffer and texture updates are emitted only when their revision changes.
    /// The small pass lists are emitted every frame.
    pub fn layer_frame(&mut self, view: View) -> LayerFrame {
        let geometry = gizmo::build_geometry(
            self.root.as_ref(),
            &self.schemas,
            self.interaction.snapped,
            self.interaction.dragging.is_some(),
            self.interaction.axes,
            view.height,
            self.style,
        );
        let geometry_changed = self.geometry.as_ref() != Some(&geometry);
        let view_changed = self.last_view != Some(view);
        let size = (view.width, view.height);
        let size_changed = self.last_size != Some(size);
        let pick_changed = self.last_pick != self.interaction.pending_pick;
        if geometry_changed || view_changed || size_changed || pick_changed {
            self.frame = self.frame.saturating_add(1);
        }

        let mut buffers = Vec::new();
        if geometry_changed {
            self.geometry_revision = self.geometry_revision.saturating_add(1);
            buffers.push(BufferUpdate {
                buffer: layer::shape_buffer(self.namespace),
                revision: self.geometry_revision,
                bytes: geometry.vertices.clone(),
            });
            self.geometry = Some(geometry);
        }
        if view_changed {
            self.camera_revision = self.camera_revision.saturating_add(1);
            buffers.push(BufferUpdate {
                buffer: layer::camera_buffer(self.namespace),
                revision: self.camera_revision,
                bytes: layer::camera_uniform(view).to_vec(),
            });
        }

        let mut textures = Vec::new();
        if size_changed {
            self.texture_revision = self.texture_revision.saturating_add(1);
            for texture in [
                layer::depth_texture(self.namespace),
                layer::id_texture(self.namespace),
            ] {
                textures.push(TextureUpdate {
                    texture,
                    revision: self.texture_revision,
                    width: view.width,
                    height: view.height,
                });
            }
        }

        let vertex_count = self
            .geometry
            .as_ref()
            .map_or(0, crate::geometry::Geometry::vertex_count);
        let frame = LayerFrame {
            frame: self.frame,
            view,
            buffers,
            textures,
            color_passes: layer::build_passes(self.namespace, vertex_count, false),
            id_passes: layer::build_passes(self.namespace, vertex_count, true),
            pick: self.interaction.pending_pick,
        };
        self.last_view = Some(view);
        self.last_size = Some(size);
        self.last_pick = self.interaction.pending_pick;
        frame
    }

    /// Applies window-independent editor input policy.
    ///
    /// Wheel and secondary-button camera orbiting are intentionally left to the
    /// downstream host; the editor only tracks that orbiting is active so it
    /// does not issue picks or drags at the same time.
    pub fn on_input(&mut self, event: InputEvent, view: View) {
        match event {
            InputEvent::Key { key, pressed } => match key {
                Key::Tab => {
                    if pressed {
                        self.cycle_snapped_controller();
                    }
                }
                Key::Escape => {}
                Key::Q => {
                    self.key_q = pressed;
                    self.update_axes();
                }
                Key::W => {
                    self.key_w = pressed;
                    self.update_axes();
                }
                Key::E => {
                    self.key_e = pressed;
                    self.update_axes();
                }
            },
            InputEvent::PointerButton { button, pressed } => match button {
                PointerButton::Primary => {
                    if pressed {
                        self.interaction.pending_pick = None;
                        self.interaction.begin_drag();
                    } else {
                        self.interaction.end_drag();
                    }
                }
                PointerButton::Secondary => self.interaction.orbiting = pressed,
                PointerButton::Middle => {}
            },
            InputEvent::CursorMoved { x, y } => {
                let delta = self.interaction.cursor_moved(x, y);
                if self.interaction.orbiting {
                    return;
                }
                if self.interaction.dragging.is_some() {
                    if let Some(delta) = delta {
                        self.edit_drag(delta, view);
                    }
                    return;
                }
                if x >= 0.0 && y >= 0.0 && (x as u32) < view.width && (y as u32) < view.height {
                    let radius = (self.style.pick_radius * view.height.max(1) as f32
                        / self.style.reference_height.max(1.0))
                    .round()
                    .max(1.0) as u32;
                    self.interaction.request_pick(
                        x as u32,
                        y as u32,
                        radius,
                        view.width,
                        view.height,
                    );
                } else {
                    self.interaction.pending_pick = None;
                    self.interaction.set_snapped(None);
                }
            }
            InputEvent::Wheel { .. } => {}
            InputEvent::FocusLost => {
                self.key_q = false;
                self.key_w = false;
                self.key_e = false;
                self.update_axes();
                self.interaction.reset();
            }
        }
    }

    /// Resolves the outstanding pick from downstream ID-texture readback.
    pub fn resolve_pick(&mut self, region: &PickRegion) {
        self.interaction.resolve_pick(region);
    }

    fn cycle_snapped_controller(&mut self) {
        let Some(id) = self.interaction.snapped else {
            return;
        };
        if let Some(group) = self.root.as_mut().and_then(|root| root.find_mut(id)) {
            group.cycle_current_controller();
        }
    }

    fn update_axes(&mut self) {
        self.interaction
            .set_r3_axes(self.key_q, self.key_w, self.key_e);
    }

    fn edit_drag(&mut self, delta: ScreenDelta, view: View) {
        if delta.is_zero() {
            return;
        }
        let Some(id) = self.interaction.dragging else {
            return;
        };
        let Some(root) = self.root.as_ref() else {
            return;
        };
        let Some((position, controller)) = controller_context(root, id) else {
            return;
        };
        // Screen deltas are converted at the group's world position, then
        // expressed in this controller's own frame. Controllers on the same
        // group are therefore free to use unrelated frames — and a rig's
        // mirrored one maps the delta by its own linear map, not by a rotation.
        let linear = match &controller.data {
            DataEnum::R3 { context, .. } => context.linear,
            DataEnum::SO3 { context, .. } => context.linear,
        };
        let frame = screen_delta_to_frame_at(
            ViewCamera::from_view(view),
            position.translation,
            linear,
            delta,
            view.width,
            view.height,
        );
        let rotation_amount = 1.0 - (-delta.dx.hypot(delta.dy) * 0.018).exp();
        if let Some(group) = self.root.as_mut().and_then(|root| root.find_mut(id)) {
            apply_group_drag(group, frame, self.interaction.axes, rotation_amount);
        }
    }
}

fn controller_context(
    group: &Group,
    id: GroupId,
) -> Option<(crate::controller::R3, &crate::controller::Controller)> {
    if group.id == id {
        return group
            .current_controller()
            .map(|controller| (group.position, controller));
    }
    group
        .children
        .iter()
        .find_map(|child| controller_context(child, id))
}

#[cfg(test)]
mod tests {
    use crate::isometry::Frame;
    use glam::Mat3;

    use super::*;
    use crate::controller::{Color, Controller, GroupId, R3, SO3, SO3Context};
    use crate::picking::encode_id_bytes;
    use glam::{Quat, Vec3};

    fn view() -> View {
        let camera = crate::OrbitCamera::default();
        View {
            width: 960,
            height: 720,
            view_projection: camera.view_projection(960, 720).to_cols_array(),
        }
    }

    fn editor() -> Editor {
        let schemas = BTreeMap::from([(
            SchemaId::new(1),
            GroupSchema::new([Color::ORANGE, Color::PURPLE]),
        )]);
        let group = Group::new(
            GroupId::new(1),
            SchemaId::new(1),
            R3::new(Vec3::ZERO),
            vec![
                Controller::r3(Frame::identity(), R3::new(Vec3::ZERO)),
                Controller::so3(
                    SO3Context::new(Mat3::IDENTITY, Vec3::Z, Mat3::IDENTITY),
                    SO3::new(Quat::IDENTITY),
                ),
            ],
        );
        let mut editor = Editor::new(schemas);
        editor.set_root(group);
        editor
    }

    #[test]
    fn first_frame_uploads_every_resource_and_unchanged_frame_uploads_none() {
        let mut editor = editor();
        let first = editor.layer_frame(view());
        assert_eq!(first.frame, 1);
        assert_eq!(first.buffers.len(), 2);
        assert_eq!(first.textures.len(), 2);
        let second = editor.layer_frame(view());
        assert_eq!(second.frame, 1);
        assert!(second.buffers.is_empty());
        assert!(second.textures.is_empty());
    }

    #[test]
    fn cursor_requests_pick_and_readback_snaps_group() {
        let mut editor = editor();
        let view = view();
        editor.on_input(InputEvent::CursorMoved { x: 100.0, y: 120.0 }, view);
        let frame = editor.layer_frame(view);
        let query = frame.pick.unwrap();
        assert_eq!((query.x, query.y, query.radius), (100, 120, 4));
        let region = PickRegion {
            x: query.x,
            y: query.y,
            width: 1,
            height: 1,
            rgba8: encode_id_bytes(1).to_vec(),
        };
        editor.resolve_pick(&region);
        assert_eq!(editor.interaction().snapped, Some(GroupId::new(1)));
    }

    #[test]
    fn tab_cycles_the_snapped_controller() {
        let mut editor = editor();
        editor.interaction.set_snapped(Some(GroupId::new(1)));
        editor.on_input(
            InputEvent::Key {
                key: Key::Tab,
                pressed: true,
            },
            view(),
        );
        assert_eq!(editor.root().unwrap().current_controller.0, 1);
    }
}
