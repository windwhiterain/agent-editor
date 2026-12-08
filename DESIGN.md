# agent-editor 渲染架构设计：editor 只表达，下游负责渲染

状态：已实现。`SPEC.md` 仍是唯一需求来源，本文件不修改它。

> 后续模型修正：`DataEnum` 的每个 variant 自带独立 context（R3 使用 `Isometry`，SO3 使用 `SO3`），point 只持有世界空间 position。Skeleton 的 rest/current isometry 已移到下游 host，editor 不再假设同一 point 的 controller 共享 orientation。下文关于旧 transform-tree 数据归属的描述属于初始迁移方案。

## 1. 目标

- agent-editor 不再 vendor renderer：crate 不依赖 `wgpu`、`winit`、`pollster` 和 agent-renderer 的后端 / viewport / ipc。
- 下游 app 负责渲染：窗口、相机、自己的场景、帧循环。
- agent-editor 仍然通过协议表达两件事：
  - controller 的渲染逻辑（SPEC 的 axis-point、R3 局部线段、SO3 箭头与扭角着色、描边、schema 颜色）；
  - 基于 ID 纹理的拾取逻辑（SPEC 的 O(1) 邻域搜索）。
- 下游不需要知道 editor 的渲染方式。
- 允许要求下游必须使用 agent-renderer。

## 2. 现状盘点

| 位置 | 现在持有的东西 | 为什么要动 |
|---|---|---|
| `Cargo.toml` | `wgpu`、`winit`、`pollster`、`agent-renderer`、`agent-renderer-viewport`、`agent-renderer-ipc` | 依赖闭包里带着整个渲染器 |
| `src/render.rs` | `ViewportRenderer` 保存 `Resources`、两张 graph、device / queue 克隆、`IdTarget`；`before_render` 用 `Target::Surface` 把 ID graph 渲到自己的 wgpu 纹理上 | editor 持有 GPU 对象；`Target::Surface` 是绕开 renderer 没有纹理回读路径的临时做法 |
| `src/picking.rs` | `IdTarget::pick`：wgpu `copy_texture_to_buffer` + `map_async` | 回读在 editor |
| `src/ipc.rs` | `DaemonLink` | 属于宿主侧 |
| `examples/ipc_iso_transform_tree.rs` | 为了拾取，进程里另建一个 `WgpuRenderer` | host 进程被迫持有 GPU |
| `examples/iso_transform_tree.rs` | `visit_point` / `render_r3` / `render_so3` / `twist_color` | 下游在实现 editor 的渲染逻辑 |

`src/controller.rs`、`src/isometry.rs`、`src/camera.rs`、`src/input.rs`、`src/geometry.rs` 已经是纯代码，保持不变或只做小改。

## 3. 决策

### 3.1 协议层级：图级

| 方案 | editor 发什么 | 评价 |
|---|---|---|
| 图级（推荐） | agent-renderer-core 的 `PipelineSpec` / `Pass` / 资源声明 + 一个 layer 信封 | 协议直接可执行；editor 保留对外观的全部控制；下游只看到"一个带 ID 附件的 layer" |
| 语义级 | 形状列表（点 / 线 / 环 + 像素尺寸 + 颜色 + id） | editor 与图 schema 解耦，但多一层间接：转图的适配器要么在 editor 侧（editor 仍要产图），要么在宿主侧（下游要依赖一��� editor 专属适配器） |
| 现状 | 自己渲 | 不符合目标 |

选图级的理由：

- 已经允许要求下游使用 agent-renderer，协议不需要再抽象一层。
- 改 shader、顶点格式、pass 结构都不需要下游配合。
- editor 可以用 core 的 `Graph::validate`（纯函数）离线自检它发出的 layer。

editor 内部仍保留语义形状 IR（点 / 线 / 环 / 弧），用来生成顶点流和做无 GPU 单测；它不是线上格式。

### 3.2 相机归下游

editor 不再拥有相机。每帧由下游给出 `View { width, height, view_projection }`，editor 用它做两件事：写自己的相机 uniform；把屏幕 delta 换算到 point 坐标系。

对标准 RH 透视投影（投影矩阵第 3 行为 `(0, 0, -1, 0)`），editor 从 `view_projection`（记作 `VP`，行用 glam 的 `Mat4::row(i)`）推出：

- `forward = normalize(row3.xyz)`，`right = normalize(row0.xyz)`，`up = normalize(row1.xyz)`
- `tan(fov_y / 2) = 1 / |row1.xyz|`
- 点 `p` 的深度 = `(VP · [p, 1]).w`
- 深度 `d` 处每像素世界单位 = `2d / (|row1.xyz| · height)`

现有的 `screen_delta_to_frame` / `follow_cursor` 逻辑不变，只是输入从 `OrbitCamera` 换成这个推导结果。v1 不支持正交相机。`OrbitCamera` 保留为给没有相机的下游用的纯数学工具。

### 3.3 gizmo 逻辑搬进 editor

`visit_point` / `render_r3` / `render_so3` / `twist_color` 从 example 搬进 `agent-editor::gizmo`，尺寸常量收进 `GizmoStyle`（默认值就是现在���常量）：

```rust
pub struct GizmoStyle {
    pub reference_height: f32, // 720：以下像素尺寸的基准视口高度
    pub point_radius: f32,     // 5
    pub outline_radius: f32,   // 11
    pub outline_width: f32,    // 2
    pub axis_width: f32,       // 2
    pub data_width: f32,       // 3.5
    pub guide_width: f32,      // 1.5
    pub axis_length: f32,      // 0.3
    pub rail_length: f32,      // 1.6
    pub arrow_length: f32,     // 0.7
    pub arrow_head: f32,       // 0.17
    pub dial_radius: f32,      // 0.34
    pub swing_arc_radius: f32, // 0.5
    pub pick_radius: f32,      // 4
}
```

下游可以覆盖 style，但不参与绘制。

### 3.4 拾取：editor 发查询，下游只回读

- **机制**（下游）：把 layer 的 ID pass 渲进 layer 的 ID 纹理；按请求回读一块矩形，返回原始 RGBA8 字节。
- **逻辑**（editor）：ID 编码（`u32` 小端字节 / 255，清零表示"这里什么也没有"）、核半径（`round(pick_radius · height / reference_height)`）、"核内最近非零"的搜索。

下游不知道什么是 point、什么是开关、什么是 ID。

## 4. 协议定义

### 4.1 消息

```rust
use agent_renderer_core::{
    BufferId, BufferUsage, Pass, PipelineId, PipelineSpec, TextureFormat, TextureId, TextureUsage,
};

pub const LAYER_PROTOCOL: u32 = 1;

/// 下游 → editor：这一帧怎么看。像素单位与渲染目标、输入事件一致。
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct View {
    pub width: u32,
    pub height: u32,
    /// 列主序；下游渲染自己场景用的同一个矩阵。
    pub view_projection: [f32; 16],
}

/// 静态部分：挂载时发一次。
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LayerProgram {
    pub protocol: u32,
    pub namespace: u32,
    pub pipelines: Vec<(PipelineId, PipelineSpec)>,
    pub buffers: Vec<(BufferId, BufferUsage)>,
    pub textures: Vec<(TextureId, TextureFormat, TextureUsage)>,
    pub id_texture: TextureId,
}

/// 每帧部分：自描述。带 revision，下游只上传变化的部分。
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

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct BufferUpdate {
    pub buffer: BufferId,
    pub revision: u64,
    pub bytes: Vec<u8>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TextureUpdate {
    pub texture: TextureId,
    pub revision: u64,
    pub width: u32,
    pub height: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct PickQuery {
    pub x: u32,
    pub y: u32,
    pub radius: u32,
}

/// 下游 → editor：ID 纹理里的一块原始字节。
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PickRegion {
    pub x: u32,
    pub y: u32,
    pub width: u32,
    pub height: u32,
    /// RGBA8，紧密排列，行优先，原点是渲染目标左上角。
    pub rgba8: Vec<u8>,
}
```

`PickQuery` 的核是以 `(x, y)` 为中心、半边长 `radius` 的方形邻域，与现在一致。`PickRegion` 是裁剪到纹理范围之后的实际矩形，editor 用绝对像素坐标算距离。

### 4.2 资源与命名空间

layer 内所有 id 为 `(namespace << 16) | local`，`namespace` 由下游分配，保证不与自己的资源冲突。

| 资源 | local id | 内容 |
|---|---|---|
| `SHAPE_BUFFER` | buffer 1 | `BufferUsage::VERTEX`；76 字节 / 顶点（19 个 `f32`），6 顶点 / 形状 |
| `CAMERA_BUFFER` | buffer 2 | `BufferUsage::UNIFORM`；80 字节：`view_projection` + viewport + padding |
| `DEPTH_TEXTURE` | texture 1 | `Depth32Float`，`render_attachment` |
| `ID_TEXTURE` | texture 2 | `Rgba8Unorm`，`render_attachment | copy_src` |
| `COLOR_PIPELINE` | pipeline 1 | alpha blend；depth `LessEqual` + write |
| `ID_PIPELINE` | pipeline 2 | opaque；depth `LessEqual` + write；硬边，输出编码后的 ID |

### 4.3 两个 pass 组

- `color_passes`：一个 `Pass::Draw`，`color_targets = [Target::Surface, LoadOp::Load]`，`depth = Some(DEPTH_TEXTURE, LoadOp::Clear, 1.0)`。**不清** surface，也不用下游的 depth，所以 gizmo 默认永远在最上层。
- `id_passes`：一个 `Pass::Draw`，`color_targets = [Target::Texture(ID_TEXTURE), LoadOp::Clear, [0, 0, 0, 0]]`，depth 同上（再清一次）。

两组各自清自己的 depth，因此可以放在同一张图里连续执行，也可以分开执行。pass 里的 `vertex_count` 随形状数量变化，所以每帧重发；pass 很小，代价可忽略。

### 4.4 版本与错误

- `LayerProgram.protocol` 与下游的 `LAYER_PROTOCOL` 不一致时下游拒绝挂载。
- `frame` 只在内容变化时递增，下游据此决定是否重发状态。
- 回读失败（纹理还没渲染、越界）时下游返回错误或裁剪后的矩形；editor 把它当作"没有 snap"。

## 5. 下游契约

下游的全部义务：

1. 给 layer 分配一个未使用的 `namespace`。
2. 把 layer 的 pipeline / buffer / texture 合并进**同一个** `Resources`。
3. 把 `color_passes` 排在自己的场景 pass 之后执行。
4. `LayerFrame.pick` 非空时执行 `id_passes`（每帧都执行也可以）。
5. 按 `PickQuery` 回读 `id_texture` 的矩形，返回 `PickRegion`。

为什么必须合并成一个 `Resources`：agent-renderer 的 `sync_buffers` / `sync_textures` 会 `retain` 掉不在本次 `Resources` 里的缓存对象。分两次 `render_surface`（一次宿主场景、一次 layer）会让 GPU 缓冲和纹理每帧重建。`Resources` 没有公开的合并接口，宿主用 `buffers()` / `textures()` / `pipelines()` 迭代后重新 `insert_*` 即可；只应用 revision 变了的条目，避免每帧 bump 版本。

参考宿主（放在新 crate `agent-editor-host`，可被任何下游替换）：

```rust
pub struct LayerMount { /* program、已应用的 revision */ }

impl LayerMount {
    pub fn new(program: LayerProgram) -> Self;
    pub fn apply(&mut self, frame: &LayerFrame, resources: &mut Resources);
    pub fn read_pick(
        &self,
        renderer: &mut WgpuRenderer,
        query: &PickQuery,
    ) -> Result<PickRegion, RenderError>;
}
```

editor 侧对外接口：

```rust
pub struct Editor { /* points、schemas、interaction、style、namespace、pending_pick、frame */ }

impl Editor {
    pub fn new(schemas: BTreeMap<SchemaId, Schema>) -> Self;
    pub fn with_namespace(self, namespace: u32) -> Self;
    pub fn program(&self) -> LayerProgram;
    pub fn layer_frame(&mut self, view: &View) -> LayerFrame;
    pub fn on_input(&mut self, event: InputEvent, view: &View);
    pub fn resolve_pick(&mut self, region: &PickRegion);
}
```

## 6. 帧流程

进程内：

```rust
let view = View { width, height, view_projection: camera.view_projection(width, height) };
let frame = editor.layer_frame(&view);
mount.apply(&frame, &mut resources);

let mut passes = scene_passes.clone();
passes.extend(frame.color_passes.iter().cloned());
if frame.pick.is_some() {
    passes.extend(frame.id_passes.iter().cloned());
}
renderer.render_surface(&Graph { passes }, &resources, &surface)?;

if let Some(query) = &frame.pick {
    editor.resolve_pick(&mount.read_pick(renderer, query)?);
}
```

走 daemon 时流程相同，只是宿主进程把合并后的图用 `SetState` 发给 daemon，再发 `ReadTexture`。宿主进程不再需要 `WgpuRenderer`，变成纯状态进程。

拾取延迟：进程内一帧（`resolve_pick` 在下一帧影响描边）；走 daemon 时取决于"最近一次渲染"是哪一帧，悬停 snapping 容忍这个延迟。拖动期间不��取。

## 7. agent-renderer 需要补的能力

1. **纹理区域回读**（唯一的硬缺口）：`WgpuRenderer::read_texture(id, x, y, width, height) -> Result<Vec<u8>, RenderError>`，要求 `TextureUsage.copy_src`。core 的 `TextureUsage` 和 wgpu cache 的 `texture_usages` 已经有这个标志，但没有任何读路径。返回紧密排列的行。
2. **IPC**：`Command::ReadTexture { texture, x, y, width, height }` 与 `Response::Texels { width, height, bytes }`，`PROTOCOL_VERSION` 3 → 4。语义定为"针对最近一次渲染"，daemon 在下一帧渲染之后应答。
3. 可选但值得顺手做：
   - core 提供 `Resources` 合并 / `Graph` 追加 helper，或正式的 layer 概念。
   - 顶点缓冲原地更新（现在每帧 `insert_buffer` 会重建 GPU 缓冲）。
   - server → client 消息加标签信封，消掉现在靠"两种解码都试"来区分 response 和 input event 的脆弱做法。

## 8. 代码落点

```
agent-editor/                 依赖：glam、serde、agent-renderer-core
  src/protocol.rs             View、LayerProgram、LayerFrame、PickQuery、PickRegion
  src/gizmo.rs                从 example 搬入的 gizmo 逻辑 + GizmoStyle
  src/layer.rs                形状 IR → 顶点字节 + program / frame（替换 render.rs 的 GPU 部分）
  src/picking.rs              encode_id、decode_id、nearest_in_region（删掉 IdTarget）
  src/controller.rs           不变
  src/isometry.rs             不变
  src/camera.rs               OrbitCamera 保留为纯数学工具；新增从 View 推导相机基
  src/input.rs                Interaction 的拾取改为"记录请求 → resolve_pick 落定"
  src/geometry.rs             不变

agent-editor-host/            参考宿主；依赖 agent-renderer、-viewport、-ipc、winit
  src/mount.rs                LayerMount
  src/winit_input.rs          winit 事件 → InputEvent
  src/ipc.rs                  DaemonLink（从 editor 搬入）
  src/bin/iso_transform_tree.rs
  src/bin/ipc_iso_transform_tree.rs
```

验收标准：`cargo tree -p agent-editor` 里没有 `wgpu`、`winit`、`pollster`、`agent-renderer-wgpu`。

## 9. 迁移步骤

1. agent-renderer：加 `read_texture` 和 IPC 的 `ReadTexture` / `Texels`（独立、小）。
2. agent-editor：
   - 新增 `protocol.rs`、`layer.rs`、`gizmo.rs`；
   - `picking.rs` 去掉 wgpu；
   - `render.rs` 的 GPU 部分删除；
   - `Cargo.toml` 去掉 `wgpu` / `winit` / `pollster` / `agent-renderer` / `-viewport` / `-ipc`，加上 `agent-renderer-core`。
3. 新建 `agent-editor-host`：`LayerMount`、输入适配、`DaemonLink`、两个示例改成二进���。
4. smoke 改成"渲染 → 回读 → `resolve_pick` 断言"。

## 10. 验证

- editor 侧全部是无 GPU 单测：协议 round-trip、gizmo 形状（SO3 箭头方向、扭角配色、R3 线段端点）、`nearest_in_region`。
- 用 core 的 `Graph::validate` 离线校验 editor 发出的 layer。
- host 侧保留 direct / IPC 两个 smoke。

## 11. 取舍与开放问题

需要决定：

1. **图级还是语义级**：本文件选图级。若希望 editor 连 `agent-renderer-core` 都不依赖，改成语义级形状列表，转换适配器放宿主侧。
2. **依赖 core 类型还是在 editor 里镜像一份**：推荐直接依赖 core，保持单一 schema 来源。
3. **gizmo 是否被下游场景遮挡**：v1 永远在最上层。以后可以让 layer 改用下游的 depth 纹理。
4. **SPEC 措辞**：Flow 里"render controller based on controller state"在执行者变成下游之后需要一句话说明（"editor 表达、下游执行"）。`SPEC.md` 由你修改。
5. `ReadTexture` 的延迟语义和第 7 节第 3 条的可选项是否一起做。

不在这次改动里：

- 状态归属不变：`Point` 树和"controller data 如何写入 transform"的策略仍由下游决定，editor 只输出变化后的 data；开关的 `open` 是 editor 自己的状态，下游从树上读。
- `InputEvent` 词汇不变。
- 不做 MRT（color 与 ID 合成一个 pass）。

## 12. Point 与 Group：group 是自己的节点

原来的 `Group` 改名为 `Point`（一个 world position、一串 controller、一个 `current_controller`、一棵 `children`、一个 `handle`），新的 `Group` 是完全独立的东西：

```rust
pub struct Group {
    pub id: PointId,
    pub schema: SchemaId,
    pub position: R3,
    pub open: bool,
    pub sets: Vec<PointSet>,   // 多组 points
    pub current: Index,
}
pub struct PointSet { pub points: Vec<Point> }
```

- 它不挂在任何 point 上：`Editor::set_groups` 收一串 group，和点树并列。一个 group 是“一个地方 + 一个 bool + 若干组 points”。
- `open` 是开关，也是它唯一的 bool：关着时当前那组 points 不画不拾取，打开才出现（`Group::visible()`）。
- `sets` 是多组 points，`current` 是当前那组；`Tab` 在开关上转下一组，开关的颜色取 `schema.color(current)` —— 换组就是换颜色。
- `Point.handle = false` 是“只给数据”的点：在树上、`find` 得到，但什么都不画、也没有拾取 ID（骨架的关节就是这样，它的编辑全在它上面的 group 里）。
- 一组 points 也可以先建空、之后再填（下游可能只知道“这个关节有关键点”，不知道它们在哪儿，直到有人要看）。空 group 照样画开关，所以能再关上。
- `find` / `find_mut` 穿过所有 group 的所有 set 找点，开着关着都找得到：已经开始的拖动不能因为开关被关掉就找不到目标。

### 开关画在哪儿、怎么点

- 开关画在 **group 自己的 `position`** 上（不偏一个像素）：关着是一个实心小圆点（`switch_radius`，4.5 px），打开是绕着那里的一圈环（`switch_ring` 9 px、宽 `switch_ring_width` 2 px），snap 到开关时再加一圈白描边。颜色是 `schema.color(current)`。环心留空是有意的：一个点正好站在 group 的位置上时（当前时刻的 key 点就是这样），它在环里看得见、也点得到（拾取核 4 px）。
- 两种形状都是已有的图元（`handle` 与 `ring`），以 group 的世界位置为锚点，所以开关永远在 group 说的那个地方，不随相机、缩放或角度偏移；shape buffer 也不会因为转视角重传。
- 拾取：开关的 ID 是 group 的，占拾取空间的最高位（`Hit::Switch`，`SWITCH_BASE = 0x8000_0000`），一个像素自己就能说明点中的是 point 还是某个 group 的开关。下游的 point id 必须低于 `SWITCH_BASE`。
- 交互：左键按在开关上只做一件事——`Group::open` 取反，不抓拖动；`Tab` 在开关上转下一组 points，在 point 上转 controller。

### 下游怎么跟上

开关是 editor 的状态，下游从树上读：`Editor::open_groups()` 列出开着的 group 的 id。`agent-animation` 就是这么做的——每个关节一个 group（id 就是该关节的 point id，位置也是），里面一组 points 放它在曲线上的 key 点；关节自己的 point 是 `handle = false` 的纯数据，所以屏幕上每个关节只有一个开关。`Character::refresh_editor` 读开关、把 `curve_joint` 指过去、再把点树和 group 一起重写。
