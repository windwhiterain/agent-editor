//! GPU-free controller-driven graphics editor.
//!
//! The editor owns controller data, rigid-transform math, input semantics,
//! gizmo geometry, and ID-texture picking logic. A downstream application owns
//! its camera, window, scene, frame loop, and renderer.
//!
//! Its tree is made of [`Point`]s. A point may carry a [`Group`]: related
//! points on a switch the editor draws beside it, shown when that switch is
//! clicked and hidden when it is clicked again.
pub mod camera;
pub mod controller;
pub mod editor;
pub mod geometry;
pub mod gizmo;
pub mod input;
pub mod isometry;
pub mod layer;
pub mod picking;
pub mod protocol;

pub use camera::{CameraMath, OrbitCamera, ViewCamera};
pub use controller::{
    AxisConstraint, Color, Controller, Cotroller, DataEnum, Group, Hit, Index, POINT_ID_MASK,
    Point, PointId, PointSet, R3, SO3, SO3Context, SWITCH_BASE, Schema, SchemaId, SwingTwist,
};
pub use editor::Editor;
pub use geometry::{Geometry, GeometryBuilder, VERTEX_STRIDE, VERTICES_PER_SHAPE};
pub use gizmo::GizmoStyle;
pub use input::{
    FrameDelta, InputEvent, Interaction, Key, PointerButton, ScreenDelta, apply_controller_drag,
    apply_point_drag, follow_cursor, screen_delta_to_frame, screen_delta_to_frame_at,
    screen_delta_to_local,
};
pub use isometry::{Frame, Isometry};
pub use picking::{decode_id, encode_id, encode_id_bytes, nearest_in_region};
pub use protocol::{
    BufferUpdate, LAYER_PROTOCOL, LayerFrame, LayerProgram, PickQuery, PickRegion, TextureUpdate,
    View,
};
