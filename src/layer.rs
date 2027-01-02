//! Pure construction of editor layer programs, resources, and render passes.

use agent_renderer_core::{
    BindGroupBinding, BindGroupLayoutEntry, BindGroupLayoutSpec, BlendMode, BufferBindingType,
    BufferId, BufferUsage, ColorAttachment, CompareFunction, DepthAttachment, DepthState, DrawPass,
    LoadOp, Pass, PipelineId, PipelineSpec, PrimitiveTopology, ShaderStages, Target, TextureFormat,
    TextureId, TextureUsage, UniformBinding, VertexAttribute, VertexBufferBinding,
    VertexBufferLayoutSpec, VertexFormat, VertexStepMode,
};

use crate::camera::{UNIFORM_SIZE, matrix_bytes};
use crate::geometry::VERTEX_STRIDE;
use crate::protocol::{LAYER_PROTOCOL, LayerProgram, View};

/// Local IDs inside a layer namespace.
pub const SHAPE_BUFFER: BufferId = BufferId::new(1);
pub const CAMERA_BUFFER: BufferId = BufferId::new(2);
pub const DEPTH_TEXTURE: TextureId = TextureId::new(1);
pub const ID_TEXTURE: TextureId = TextureId::new(2);
pub const COLOR_PIPELINE: PipelineId = PipelineId::new(1);
pub const ID_PIPELINE: PipelineId = PipelineId::new(2);

const POINT_DEPTH_BIAS: f32 = 0.015;
const EDGE: f32 = 1.0;

/// Combines a downstream namespace with a layer-local ID.
pub const fn resource_id(namespace: u32, local: u32) -> u32 {
    ((namespace & 0xffff) << 16) | (local & 0xffff)
}

pub const fn shape_buffer(namespace: u32) -> BufferId {
    BufferId::new(resource_id(namespace, SHAPE_BUFFER.0))
}

pub const fn camera_buffer(namespace: u32) -> BufferId {
    BufferId::new(resource_id(namespace, CAMERA_BUFFER.0))
}

pub const fn depth_texture(namespace: u32) -> TextureId {
    TextureId::new(resource_id(namespace, DEPTH_TEXTURE.0))
}

pub const fn id_texture(namespace: u32) -> TextureId {
    TextureId::new(resource_id(namespace, ID_TEXTURE.0))
}

pub const fn color_pipeline(namespace: u32) -> PipelineId {
    PipelineId::new(resource_id(namespace, COLOR_PIPELINE.0))
}

pub const fn id_pipeline(namespace: u32) -> PipelineId {
    PipelineId::new(resource_id(namespace, ID_PIPELINE.0))
}

/// Builds the static program mounted by a downstream host.
pub fn program(namespace: u32) -> LayerProgram {
    LayerProgram {
        protocol: LAYER_PROTOCOL,
        namespace: namespace & 0xffff,
        pipelines: vec![
            (
                color_pipeline(namespace),
                pipeline_spec(COLOR_FRAGMENT_SHADER, BlendMode::Alpha),
            ),
            (
                id_pipeline(namespace),
                pipeline_spec(ID_FRAGMENT_SHADER, BlendMode::Opaque),
            ),
        ],
        buffers: vec![
            (shape_buffer(namespace), BufferUsage::VERTEX),
            (camera_buffer(namespace), BufferUsage::UNIFORM),
        ],
        textures: vec![
            (
                depth_texture(namespace),
                TextureFormat::Depth32Float,
                TextureUsage::RENDER_ATTACHMENT,
            ),
            (
                id_texture(namespace),
                TextureFormat::Rgba8Unorm,
                TextureUsage {
                    render_attachment: true,
                    copy_src: true,
                },
            ),
        ],
        id_texture: id_texture(namespace),
    }
}

/// Packs the view-projection matrix and pixel viewport for the shape shader.
pub fn camera_uniform(view: View) -> [u8; UNIFORM_SIZE] {
    let mut bytes = [0; UNIFORM_SIZE];
    bytes[..64].copy_from_slice(&matrix_bytes(glam::Mat4::from_cols_array(
        &view.view_projection,
    )));
    bytes[64..68].copy_from_slice(&(view.width as f32).to_le_bytes());
    bytes[68..72].copy_from_slice(&(view.height as f32).to_le_bytes());
    bytes
}

/// Builds one colour or ID draw pass group.
///
/// Colour loads the downstream surface and clears only the layer depth. ID
/// clears its attachment to zero so empty space decodes as "no group".
pub fn build_passes(namespace: u32, vertex_count: u32, id_pass: bool) -> Vec<Pass> {
    let (pipeline, target, load, clear_value) = if id_pass {
        (
            id_pipeline(namespace),
            Target::Texture(id_texture(namespace)),
            LoadOp::Clear,
            [0.0, 0.0, 0.0, 0.0],
        )
    } else {
        (
            color_pipeline(namespace),
            Target::Surface,
            LoadOp::Load,
            [0.0; 4],
        )
    };
    vec![Pass::Draw(DrawPass {
        pipeline,
        vertex_buffers: vec![VertexBufferBinding {
            slot: 0,
            buffer: shape_buffer(namespace),
        }],
        index: None,
        bind_groups: vec![BindGroupBinding {
            entries: vec![UniformBinding {
                binding: 0,
                buffer: camera_buffer(namespace),
                offset: 0,
                size: Some(UNIFORM_SIZE as u64),
            }],
        }],
        color_targets: vec![ColorAttachment {
            target,
            load,
            clear_value,
        }],
        depth: Some(DepthAttachment {
            target: depth_texture(namespace),
            load: LoadOp::Clear,
            clear_value: 1.0,
        }),
        vertex_count,
        instance_count: 1,
    })]
}

const SHADER_TYPES: &str = r#"
struct Camera {
    view_projection: mat4x4<f32>,
    viewport: vec2<f32>,
    padding: vec2<f32>,
};

struct Shape {
    @location(0) position: vec3<f32>,
    @location(1) color: vec4<f32>,
    @location(2) pick_id: vec4<f32>,
    @location(3) other: vec3<f32>,
    @location(4) size: vec2<f32>,
    @location(5) corner: vec2<f32>,
    @location(6) kind: f32,
};

struct ShapeVertex {
    @builtin(position) position: vec4<f32>,
    @location(0) color: vec4<f32>,
    @location(1) pick_id: vec4<f32>,
    @location(2) local: vec2<f32>,
    @location(3) span: vec2<f32>,
    @location(4) size: vec2<f32>,
};

fn shape_distance(local: vec2<f32>, span: vec2<f32>) -> f32 {
    let along = clamp(dot(local, span) / max(dot(span, span), 1.0e-6), 0.0, 1.0);
    return length(local - span * along);
}
"#;

const VERTEX_SHADER: &str = r#"
@group(0) @binding(0) var<uniform> camera: Camera;

const NEAR: f32 = 1.0e-3;

@vertex
fn vertex_main(input: Shape) -> ShapeVertex {
    var output: ShapeVertex;
    output.color = input.color;
    output.pick_id = input.pick_id;
    output.size = input.size;
    output.local = vec2<f32>(0.0);
    output.span = vec2<f32>(0.0);

    let far_end = input.kind < 0.5 && input.corner.y > 0.5;
    let a_world = select(input.position, input.other, far_end);
    let b_world = select(input.other, input.position, far_end);
    var a = camera.view_projection * vec4<f32>(a_world, 1.0);
    var b = camera.view_projection * vec4<f32>(b_world, 1.0);
    if (a.w < NEAR && b.w < NEAR) {
        output.position = vec4<f32>(0.0, 0.0, -2.0, 1.0);
        return output;
    }
    if (a.w < NEAR) {
        a = mix(a, b, (NEAR - a.w) / (b.w - a.w));
    } else if (b.w < NEAR) {
        b = mix(b, a, (NEAR - b.w) / (a.w - b.w));
    }

    let a_px = vec2<f32>(a.x / a.w * 0.5 + 0.5, 0.5 - a.y / a.w * 0.5) * camera.viewport;
    let b_px = vec2<f32>(b.x / b.w * 0.5 + 0.5, 0.5 - b.y / b.w * 0.5) * camera.viewport;
    let span = b_px - a_px;
    let reach = input.size.x + EDGE_PX;
    var local = input.corner * reach;
    var depth = a.z / a.w;
    if (input.kind < 0.5) {
        let span_length = length(span);
        let direction = select(vec2<f32>(1.0, 0.0), span / span_length, span_length > 1.0e-4);
        let outward = select(-1.0, 1.0, far_end);
        local = vec2<f32>(-direction.y, direction.x) * (input.corner.x * reach) + direction * (outward * reach);
        depth = select(depth, b.z / b.w, far_end);
    } else {
        depth = depth - (1.0 - depth) * POINT_BIAS;
    }
    let end = select(a, b, far_end);
    let ndc = end.xy / end.w + vec2<f32>(local.x, -local.y) * 2.0 / camera.viewport;
    let w = min(a.w, b.w);
    output.position = vec4<f32>(ndc * w, depth * w, w);
    output.local = local + select(vec2<f32>(0.0), span, far_end);
    output.span = span;
    return output;
}
"#;

const COLOR_FRAGMENT_SHADER: &str = r#"
@fragment
fn fragment_main(input: ShapeVertex) -> @location(0) vec4<f32> {
    let distance = shape_distance(input.local, input.span);
    var coverage = 1.0 - smoothstep(input.size.x - 0.5, input.size.x + 0.5, distance);
    if (input.size.y > 0.0) {
        coverage = coverage * smoothstep(input.size.y - 0.5, input.size.y + 0.5, distance);
    }
    if (coverage <= 0.0) {
        discard;
    }
    return vec4<f32>(input.color.rgb, input.color.a * coverage);
}
"#;

const ID_FRAGMENT_SHADER: &str = r#"
@fragment
fn fragment_main(input: ShapeVertex) -> @location(0) vec4<f32> {
    let distance = shape_distance(input.local, input.span);
    if (distance > input.size.x || distance < input.size.y) {
        discard;
    }
    return input.pick_id;
}
"#;

fn shader(fragment: &str) -> String {
    let vertex = VERTEX_SHADER
        .replace("EDGE_PX", &EDGE.to_string())
        .replace("POINT_BIAS", &POINT_DEPTH_BIAS.to_string());
    format!("{SHADER_TYPES}{vertex}{fragment}")
}

fn pipeline_spec(fragment: &str, blend: BlendMode) -> PipelineSpec {
    PipelineSpec {
        vertex_shader: shader(""),
        fragment_shader: shader(fragment),
        vertex_entry_point: "vertex_main".to_owned(),
        fragment_entry_point: "fragment_main".to_owned(),
        vertex_buffer_layouts: vec![VertexBufferLayoutSpec {
            array_stride: VERTEX_STRIDE as u64,
            step_mode: VertexStepMode::Vertex,
            attributes: vec![
                VertexAttribute {
                    location: 0,
                    format: VertexFormat::Float32x3,
                    offset: 0,
                },
                VertexAttribute {
                    location: 1,
                    format: VertexFormat::Float32x4,
                    offset: 12,
                },
                VertexAttribute {
                    location: 2,
                    format: VertexFormat::Float32x4,
                    offset: 28,
                },
                VertexAttribute {
                    location: 3,
                    format: VertexFormat::Float32x3,
                    offset: 44,
                },
                VertexAttribute {
                    location: 4,
                    format: VertexFormat::Float32x2,
                    offset: 56,
                },
                VertexAttribute {
                    location: 5,
                    format: VertexFormat::Float32x2,
                    offset: 64,
                },
                VertexAttribute {
                    location: 6,
                    format: VertexFormat::Float32,
                    offset: 72,
                },
            ],
        }],
        bind_group_layouts: vec![BindGroupLayoutSpec {
            entries: vec![BindGroupLayoutEntry {
                binding: 0,
                visibility: ShaderStages::VERTEX,
                binding_type: BufferBindingType::Uniform,
                min_binding_size: Some(UNIFORM_SIZE as u64),
            }],
        }],
        topology: PrimitiveTopology::TriangleList,
        depth: Some(DepthState {
            write_enabled: true,
            compare: CompareFunction::LessEqual,
        }),
        color_target_blends: vec![blend],
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::controller::Color;
    use crate::geometry::GeometryBuilder;
    use agent_renderer_core::Graph;
    use glam::Vec3;

    fn resources(namespace: u32, vertex_bytes: Vec<u8>) -> agent_renderer_core::Resources {
        let program = program(namespace);
        let mut resources = agent_renderer_core::Resources::default();
        for (id, pipeline) in program.pipelines {
            resources.insert_pipeline(id, pipeline);
        }
        for (id, usage) in program.buffers {
            let bytes = if id == shape_buffer(namespace) {
                vertex_bytes.clone()
            } else {
                vec![0; UNIFORM_SIZE]
            };
            resources.insert_buffer(id, bytes, usage);
        }
        for (id, format, usage) in program.textures {
            resources.insert_texture(id, 64, 32, format, usage);
        }
        resources
    }

    #[test]
    fn layer_passes_validate_offline() {
        let mut builder = GeometryBuilder::default();
        builder.point(Vec3::ZERO, 5.0, Color::WHITE, 1);
        builder.segment(Vec3::ZERO, Vec3::X, Color::WHITE, 1, 2.0);
        let geometry = builder.finish();
        let vertex_count = geometry.vertex_count();
        let resources = resources(7, geometry.vertices);
        let color = Graph {
            passes: build_passes(7, vertex_count, false),
        };
        let id = Graph {
            passes: build_passes(7, vertex_count, true),
        };
        color.validate(&resources).unwrap();
        id.validate(&resources).unwrap();
    }

    #[test]
    fn id_pass_clears_to_no_group_and_colour_loads_surface() {
        let color = build_passes(0, 0, false);
        let id = build_passes(0, 0, true);
        let Pass::Draw(color) = &color[0] else {
            panic!("colour draw")
        };
        let Pass::Draw(id) = &id[0] else {
            panic!("id draw")
        };
        assert_eq!(color.color_targets[0].target, Target::Surface);
        assert_eq!(color.color_targets[0].load, LoadOp::Load);
        assert_eq!(id.color_targets[0].target, Target::Texture(id_texture(0)));
        assert_eq!(id.color_targets[0].load, LoadOp::Clear);
        assert_eq!(id.color_targets[0].clear_value, [0.0; 4]);
    }

    #[test]
    fn namespace_is_applied_to_every_resource_id() {
        let program = program(3);
        assert_eq!(program.id_texture, TextureId::new((3 << 16) | 2));
        assert!(program.pipelines.iter().all(|(id, _)| id.0 >> 16 == 3));
        assert!(program.buffers.iter().all(|(id, _)| id.0 >> 16 == 3));
        assert!(program.textures.iter().all(|(id, _, _)| id.0 >> 16 == 3));
    }
}
