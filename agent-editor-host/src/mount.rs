//! Mounts an editor layer into a downstream `agent-renderer` resource set.

use std::collections::BTreeMap;

use agent_editor::protocol::{LayerFrame, LayerProgram, PickQuery, PickRegion};
use agent_renderer::{BufferId, RenderError, Resources, TextureId, WgpuRenderer};

/// Applies revisioned layer resources and performs ID-texture readback.
pub struct LayerMount {
    program: LayerProgram,
    buffers: BTreeMap<BufferId, u64>,
    textures: BTreeMap<TextureId, u64>,
    pipelines_applied: bool,
    view: Option<agent_editor::View>,
}

impl LayerMount {
    pub fn new(program: LayerProgram) -> Self {
        assert_eq!(program.protocol, agent_editor::LAYER_PROTOCOL);
        Self {
            program,
            buffers: BTreeMap::new(),
            textures: BTreeMap::new(),
            pipelines_applied: false,
            view: None,
        }
    }

    pub fn program(&self) -> &LayerProgram {
        &self.program
    }

    pub fn id_texture(&self) -> TextureId {
        self.program.id_texture
    }

    /// Merges this frame's changed resources into the host's resource set.
    pub fn apply(&mut self, frame: &LayerFrame, resources: &mut Resources) {
        if !self.pipelines_applied {
            for (id, pipeline) in &self.program.pipelines {
                resources.insert_pipeline(*id, pipeline.clone());
            }
            self.pipelines_applied = true;
        }
        for update in &frame.buffers {
            if self.buffers.get(&update.buffer) == Some(&update.revision) {
                continue;
            }
            let usage = self
                .program
                .buffers
                .iter()
                .find_map(|(id, usage)| (*id == update.buffer).then_some(*usage))
                .expect("frame references a buffer absent from its program");
            // A buffer that is already registered with the same usage and length is
            // the same GPU buffer: rewrite its contents instead of replacing its
            // identity, so the backend uploads bytes into the buffer it holds and
            // every bind group naming it stays valid. Only a first registration or a
            // structural change (usage or length) goes through `insert_buffer`.
            let rewritten = resources.buffer(update.buffer).is_ok_and(|existing| {
                existing.usage == usage && existing.bytes.len() == update.bytes.len()
            }) && resources.write_buffer(update.buffer, &update.bytes).is_ok();
            if !rewritten {
                resources.insert_buffer(update.buffer, update.bytes.clone(), usage);
            }
            self.buffers.insert(update.buffer, update.revision);
        }
        for update in &frame.textures {
            if self.textures.get(&update.texture) == Some(&update.revision) {
                continue;
            }
            let (format, usage) = self
                .program
                .textures
                .iter()
                .find_map(|(id, format, usage)| {
                    (*id == update.texture).then_some((*format, *usage))
                })
                .expect("frame references a texture absent from its program");
            resources.insert_texture(update.texture, update.width, update.height, format, usage);
            self.textures.insert(update.texture, update.revision);
        }
        self.view = Some(frame.view);
    }

    /// Reads and clips the ID-texture kernel requested by the editor.
    pub fn read_pick(
        &self,
        renderer: &WgpuRenderer,
        query: &PickQuery,
    ) -> Result<PickRegion, RenderError> {
        let view = self.view.ok_or_else(|| {
            RenderError::Backend("layer has no frame from which to read a pick".into())
        })?;
        let (x, y, width, height) = query.clipped_rect(view.width, view.height);
        if width == 0 || height == 0 {
            return Ok(PickRegion {
                x,
                y,
                width: 0,
                height: 0,
                rgba8: Vec::new(),
            });
        }
        let rgba8 = renderer.read_texture(self.program.id_texture, x, y, width, height)?;
        Ok(PickRegion {
            x,
            y,
            width,
            height,
            rgba8,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use agent_editor::{Editor, Group, GroupId, GroupSchema, R3, SchemaId, View};
    use std::collections::BTreeMap;

    #[test]
    fn mount_applies_only_changed_revisions() {
        let schemas = BTreeMap::from([(SchemaId::new(1), GroupSchema::new(Vec::new()))]);
        let mut editor = Editor::new(schemas);
        editor.set_root(Group::new(
            GroupId::new(1),
            SchemaId::new(1),
            R3::new(glam::Vec3::ZERO),
            Vec::new(),
        ));
        let mut mount = LayerMount::new(editor.program());
        let mut resources = Resources::default();
        let view = View {
            width: 32,
            height: 32,
            view_projection: [0.0; 16],
        };
        let first = editor.layer_frame(view);
        mount.apply(&first, &mut resources);
        let versions = resources
            .buffers()
            .map(|(id, item)| (id, item.version))
            .collect::<Vec<_>>();
        let second = editor.layer_frame(view);
        mount.apply(&second, &mut resources);
        assert_eq!(
            resources
                .buffers()
                .map(|(id, item)| (id, item.version))
                .collect::<Vec<_>>(),
            versions
        );
        assert_eq!(resources.buffers().count(), 2);
    }

    fn editor_with(root: Group) -> Editor {
        let schemas = BTreeMap::from([(SchemaId::new(1), GroupSchema::new(Vec::new()))]);
        let mut editor = Editor::new(schemas);
        editor.set_root(root);
        editor
    }

    fn group_at(x: f32) -> Group {
        Group::new(
            GroupId::new(1),
            SchemaId::new(1),
            R3::new(glam::Vec3::new(x, 0.0, 0.0)),
            Vec::new(),
        )
    }

    fn view() -> View {
        View {
            width: 32,
            height: 32,
            view_projection: [0.0; 16],
        }
    }

    #[test]
    fn a_redrawn_shape_buffer_keeps_its_version() {
        let mut editor = editor_with(group_at(0.0));
        let mut mount = LayerMount::new(editor.program());
        let mut resources = Resources::default();
        let shape = agent_editor::layer::shape_buffer(editor.namespace());

        let first = editor.layer_frame(view());
        mount.apply(&first, &mut resources);
        let registered = resources.buffer(shape).expect("shape buffer").clone();

        // The very same frame applied again is a no-op.
        mount.apply(&first, &mut resources);
        assert_eq!(resources.buffer(shape).unwrap().version, registered.version);
        assert_eq!(
            resources.buffer(shape).unwrap().revision,
            registered.revision
        );

        // A moved gizmo is the same amount of geometry with different bytes, which
        // is exactly the per-frame playback case: the identity must survive.
        editor.set_root(group_at(2.0));
        let moved = editor.layer_frame(view());
        let update = moved
            .buffers
            .iter()
            .find(|update| update.buffer == shape)
            .expect("the moved gizmo emits a shape update");
        assert_eq!(
            update.bytes.len(),
            registered.bytes.len(),
            "the fixture only makes sense when the length stays the same"
        );
        assert_ne!(update.bytes, registered.bytes);

        mount.apply(&moved, &mut resources);
        let rewritten = resources.buffer(shape).unwrap();
        assert_eq!(
            rewritten.version, registered.version,
            "a same-length rewrite must not register a new buffer"
        );
        assert!(
            rewritten.revision > registered.revision,
            "the rewrite still moves the content revision"
        );
        assert_eq!(rewritten.bytes, update.bytes, "the bytes are the new ones");
    }

    #[test]
    fn a_longer_shape_buffer_gets_a_new_version() {
        let mut editor = editor_with(group_at(0.0));
        let mut mount = LayerMount::new(editor.program());
        let mut resources = Resources::default();
        let shape = agent_editor::layer::shape_buffer(editor.namespace());

        let first = editor.layer_frame(view());
        mount.apply(&first, &mut resources);
        let registered = resources.buffer(shape).expect("shape buffer").clone();

        let child = Group::new(
            GroupId::new(2),
            SchemaId::new(1),
            R3::new(glam::Vec3::new(0.0, 1.0, 0.0)),
            Vec::new(),
        );
        editor.set_root(group_at(0.0).with_child(child));
        let grown = editor.layer_frame(view());
        let update = grown
            .buffers
            .iter()
            .find(|update| update.buffer == shape)
            .expect("the extra gizmo emits a shape update");
        assert_ne!(
            update.bytes.len(),
            registered.bytes.len(),
            "the fixture must change the buffer length"
        );

        mount.apply(&grown, &mut resources);
        let grown_buffer = resources.buffer(shape).unwrap();
        assert!(
            grown_buffer.version > registered.version,
            "a length change is a new buffer, so the backend may rebuild it"
        );
        assert_eq!(grown_buffer.bytes.len(), update.bytes.len());
    }
}
