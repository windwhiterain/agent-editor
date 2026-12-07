//! Wire protocol between the GPU-free editor and a downstream renderer host.

use agent_renderer_core::{
    BufferId, BufferUsage, Pass, PipelineId, PipelineSpec, TextureFormat, TextureId, TextureUsage,
};
use serde::{Deserialize, Serialize};

/// Version of the editor-layer protocol described in `DESIGN.md`.
pub const LAYER_PROTOCOL: u32 = 1;

/// The downstream application's view for one frame.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct View {
    pub width: u32,
    pub height: u32,
    /// Column-major view-projection matrix used by the downstream scene.
    pub view_projection: [f32; 16],
}

/// Static layer resources, normally sent once when the layer is mounted.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LayerProgram {
    pub protocol: u32,
    pub namespace: u32,
    pub pipelines: Vec<(PipelineId, PipelineSpec)>,
    pub buffers: Vec<(BufferId, BufferUsage)>,
    pub textures: Vec<(TextureId, TextureFormat, TextureUsage)>,
    pub id_texture: TextureId,
}

/// Self-describing per-frame layer state.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LayerFrame {
    pub frame: u64,
    pub view: View,
    pub buffers: Vec<BufferUpdate>,
    pub textures: Vec<TextureUpdate>,
    pub color_passes: Vec<Pass>,
    pub id_passes: Vec<Pass>,
    pub pick: Option<PickQuery>,
}

/// A revisioned buffer replacement.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct BufferUpdate {
    pub buffer: BufferId,
    pub revision: u64,
    pub bytes: Vec<u8>,
}

/// A revisioned texture extent replacement.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TextureUpdate {
    pub texture: TextureId,
    pub revision: u64,
    pub width: u32,
    pub height: u32,
}

/// A square pick kernel centred on `(x, y)`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct PickQuery {
    pub x: u32,
    pub y: u32,
    pub radius: u32,
}

impl PickQuery {
    /// Returns the kernel clipped to a texture extent.
    pub fn clipped_rect(self, texture_width: u32, texture_height: u32) -> (u32, u32, u32, u32) {
        if self.x >= texture_width || self.y >= texture_height {
            return (self.x, self.y, 0, 0);
        }
        let x0 = self.x.saturating_sub(self.radius);
        let y0 = self.y.saturating_sub(self.radius);
        let x1 = self
            .x
            .saturating_add(self.radius)
            .saturating_add(1)
            .min(texture_width);
        let y1 = self
            .y
            .saturating_add(self.radius)
            .saturating_add(1)
            .min(texture_height);
        (x0, y0, x1 - x0, y1 - y0)
    }
}

/// Raw RGBA8 pixels returned by the downstream renderer.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct PickRegion {
    pub x: u32,
    pub y: u32,
    pub width: u32,
    pub height: u32,
    /// Tightly packed, row-major RGBA8 with a top-left origin.
    pub rgba8: Vec<u8>,
}

impl PickRegion {
    pub fn is_empty(&self) -> bool {
        self.width == 0 || self.height == 0 || self.rgba8.is_empty()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pick_query_clips_to_texture_bounds() {
        let query = PickQuery {
            x: 1,
            y: 2,
            radius: 4,
        };
        assert_eq!(query.clipped_rect(10, 10), (0, 0, 6, 7));
        assert_eq!(query.clipped_rect(1, 2), (1, 2, 0, 0));
    }

    #[test]
    fn protocol_messages_round_trip_through_postcard() {
        let view = View {
            width: 64,
            height: 32,
            view_projection: [0.0; 16],
        };
        let bytes = postcard::to_allocvec(&view).unwrap();
        assert_eq!(postcard::from_bytes::<View>(&bytes).unwrap(), view);

        let region = PickRegion {
            x: 0,
            y: 0,
            width: 1,
            height: 1,
            rgba8: vec![1, 2, 3, 255],
        };
        let bytes = postcard::to_allocvec(&region).unwrap();
        assert_eq!(postcard::from_bytes::<PickRegion>(&bytes).unwrap(), region);
    }
}
