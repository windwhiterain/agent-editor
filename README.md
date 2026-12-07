# agent-editor

面向人机协同的数据驱动通用图形 editor 库：让 agent 生成的程序化内容带着可供人编辑的 controller，并让 controller 作为数据、随它控制的几何一起被 PCG 管线处理。

`SPEC.md` 是唯一需求来源，只由用户修改；本 README 是导览，不替代它。

## 愿景

在程序化三维内容生成（PCG）里，人和 agent 协同工作：agent 生成内容，内容上往往需要有对应的 controller 供人编辑。

这些 controller 不能停在生成的那一刻。它们要在 PCG 计算图里随着所编辑的几何一起被后续管线处理，才能贴合最终生成的几何。

一个典型的例子：多个高度场相加，每个高度场都有自己的 controller。如果 controller 过不了"相加"这个管线，最终渲染的高度场就和原来的 controller 脱节了——人拖的是已经不存在的几何。

所以 controller 必须数据化，像它控制的几何一样被后续管线抬高、修改。这个项目提供一个数据驱动的通用 editor 库，来解决下游 app 的 PCG controller 需求。

## 思路：controller 就是数据

SPEC 里 controller 的数据是 `DataEnum<C, E>`：一份 context `C`，一份 edited data `E`。

- `E` 是人的编辑量：静止时为零（R3）或单位（SO3）。
- `C` 是这份编辑量在当前世界里的解释：静止帧、轴、缩放。

把两者分开，是为了让管线只动 `C`、不动 `E`。管线把几何抬高、旋转、缩放，下游就把同一个变换作用到 `C` 上；`E` 原样保留，仍然表示同一个编辑意图，gizmo 也仍然画在最终的几何上。

以高度场相加为例：每个高度场带一个 R3 controller，`C.origin` 落在该高度场的曲面上。相加之后几何被抬高，controller 的 `C` 被同一个管线抬高同样的量，`E` 不变，于是 gizmo 仍然贴在最终的曲面上。如果 controller 只是一个指向几何的句柄，或者停在相加之前的位置，人拖动的就是已经不存在的位置。

### 库的边界

- 库拥有：controller 数据、编辑语义、gizmo 的几何表达、ID 纹理拾取、layer 协议。
- 下游 app 拥有：PCG 计算图、几何、窗口、相机、渲染器，以及"context 如何随管线更新、edited data 如何写回几何"的策略。
- 两边的约定：下游每帧把管线算出的 context 和 group position 写回 `Group`（`Editor::root_mut()`），再把 editor 改过的 `E` 读出来写回几何。参考宿主里的 `apply_bones_from_editor` / `sync_editor` 就是这个来回。

## 数据模型

### Group

- `schema: SchemaId`
- `position: R3`
- `controllers: Controller[]`
- `current_controller: Index`
- `children: Group[]`

`GroupSchema { colors: Color[] }` 按 controller 序号给颜色。

每个 group 在自己的位置画一个点。鼠标通过 ID 纹理搜索 snap 到最近的 group，复杂度不随 group 数量增长；snap 到的 group 的点加描边；`Tab` 切换它的 `current_controller`；当前 controller 用 schema 的颜色画。

### `DataEnum<C, E>`

snap 到的 group 的 `current_controller`：

- 按它的数据画在 group 的位置；
- 鼠标拖动修改它的 edited data。

| | `C` = `Frame { origin, linear }`，`E` = R3 | `C` = `{ linear, axis, scale }`，`E` = SO3 |
|---|---|---|
| 含义 | `linear` 把关节的父坐标系向量映到世界（带缩放、镜像、剪切），`origin` 是关节在世界里静止的位置；`E` 是局部平移减去静止平移 | `linear` 是不含自身缩放的静止基，`scale` 是那份缩放，`axis` 是关节自身空间里骨棒的方向；`E` 是相对静止的局部旋转。编辑夹在 `linear` 和 `scale` 之间：`linear · E · scale` |
| 画 | `C.origin` 到 `C.origin + C.linear · E` 的线段；按住 Q/W/E 显示沿 `C.linear` 的 x/y/z 像的轴轨 | 对 `E` 关于 `C.axis` 做 swing-twist 分解；箭头从 `C.linear · C.axis` 旋转出去；按 twist 角红（+）/ 白（0）/ 蓝（−）着色 |
| 改 | 屏幕拖动换算成 group 位置处的世界位移，`E += C.linear⁻¹ · delta`；Q/W/E 把 delta 约束到 `C` 的 x/y/z 轴，可组合 | delta 经 `(C.linear · E)⁻¹` 进关节自身空间；不按键把 swing 的单位端点移向 delta，Q 把 twist 移向 delta |

## Flow

1. 下游 app 的输入 → controller state。
2. 按 controller state 渲染 controller。实现上 editor 只把它表达成一个 layer，由下游的渲染器执行（见 `DESIGN.md`）。
3. 窗口事件或 agent IPC → 修改 edited data。
4. edited data 输出给下游 app。
5. 下游 app 按 state data 更新 controller state。

## 现状

愿景里"controller 随几何穿过 PCG 图"是远景；今天落地的是它的基础：

- 两个 controller variant：R3（`Frame` + 平移）和 SO3（`SO3Context { linear, axis, scale }` + 四元数）。
- `Group` / `GroupSchema`、ID 纹理拾取、gizmo 几何、图级 layer 协议、`Editor` 状态机。
- 库本身不依赖 `wgpu`、`winit`、`pollster` 或 renderer 后端；它用 `agent-renderer-core` 的图 schema 表达 layer，窗口、相机、场景、帧循环和 renderer 属于下游 `agent-editor-host`。
- `agent-editor-host` 是参考下游：一个 ISO 骨骼树，演示 context 派生和 edited data 回写。

还没有的：

- PCG 计算图不在库里。controller 在图里怎么传播由下游的管线决定，库只要求它以 `(C, E)` 的形式进出。
- 只有 R3 / SO3 两个 variant。
- 没有独立的 agent IPC 协议；agent 修改 edited data 就是直接写 `Group` 里的数据。

## 运行

直接宿主：

```powershell
cargo run -p agent-editor-host --bin iso_transform_tree
```

单帧 GPU smoke（渲染 → 回读 ID 纹理 → `resolve_pick` 断言）：

```powershell
cargo run -p agent-editor-host --bin iso_transform_tree -- --smoke
```

## 操作

- 鼠标悬停：通过 group ID 纹理拾取光标附近最近的 group。
- `Tab`：切换当前拾取 group 的 controller。
- 左键拖动：编辑当前 controller。
  - R3：group 的点跟随光标移动。
  - SO3：默认把箭头朝拖动方向摆动。
- `Q` / `W` / `E`：
  - R3：分别约束 context 的 X / Y / Z 轴，可组合；按住时会显示对应的轴轨。
  - SO3：不按键调整 swing，`Q` 调整 twist。
- 右键拖动 / 滚轮：旋转 / 缩放视角。
- `Esc`：退出。

## 结构

### `agent-editor`（无 GPU）

- `src/controller.rs`：带独立 context 的 `DataEnum`、`R3`、`SO3`、`SO3Context`、`GroupSchema`、`Group`、swing-twist 分解与控制器语义。
- `src/isometry.rs`：静止帧 `Frame`（可带缩放、镜像、剪切）、刚体 `Isometry` 和最短弧旋转。
- `src/camera.rs`：轨道相机，以及从下游 `View` 推导相机基和透视尺度。
- `src/input.rs`：与窗口无关的输入词汇、屏幕 delta 到 controller context 的转换、Q/W/E 轴约束、拖动与待解析拾取状态。
- `src/geometry.rs`：圆点、圆环、圆头线段的 CPU 几何生成。
- `src/gizmo.rs`：group point、R3 context 线段/轴轨、SO3 context 箭头/扭角配色/描边和 `GizmoStyle`。
- `src/picking.rs`：group ID 编码、原始 RGBA8 区域解析和最近非零 ID 搜索。
- `src/protocol.rs`：`View`、`LayerProgram`、`LayerFrame`、`PickQuery`、`PickRegion`。
- `src/layer.rs`：形状顶点字节、camera uniform、pipeline 声明与颜色/ID pass。
- `src/editor.rs`：`Editor` 状态机、输入策略、revision 化 layer frame 输出。

### `agent-editor-host`（参考下游）

- `src/mount.rs`：把 layer 的 revision 化 buffer/texture 合并进宿主 `Resources`，并回读 ID 纹理。
- `src/winit_input.rs`：winit 事件 → `InputEvent`。
- `src/ipc.rs`：renderer daemon 连接与命令/输入事件解复用。
- `src/app.rs`：下游 skeleton 的 rest/current isometry、controller context 派生、相机和直接渲染宿主。
- `src/bin/iso_transform_tree.rs`：直接 winit 宿主。
- `src/bin/ipc_iso_transform_tree.rs`：纯状态 IPC 宿主，不创建 `WgpuRenderer`。

## 渲染协议

editor 每帧输出图级 `LayerFrame`：

- 静态 `LayerProgram` 声明 namespace 内的 pipeline、buffer、texture 和 ID texture。
- `color_passes` 加载下游 surface，只清 layer 自己的 depth，因此 gizmo 默认位于最上层。
- `id_passes` 清 ID texture 为全零，并用硬边形状输出 group ID。
- 下游只负责合并资源、执行 pass，并按 `PickQuery` 回读矩形 RGBA8。
- editor 用绝对像素坐标在固定半径核内找最近非零 ID；查找复杂度不随 group 数量增长。

## 参考宿主：ISO transform 树

editor 不假设同一个 group 的 controller 共享 orientation，也不拥有 transform 层级。`Group` 只提供世界空间 `position`、controller 列表和子节点；每个 controller 自带 context。

下游 host 在 `Bone` 里持有 rest / current isometry，每次输入之后做两件事：

- `apply_bones_from_editor`：把 edited data 写回 `Bone.current`（R3 → 父坐标系下的平移；SO3 → `rest.rotation · data.rotation`），`Bone.rest` 始终不变。
- `sync_editor`：从骨骼派生 group position 和每个 controller 的 context，写回 editor。
  - R3：context 是父骨骼当前的 world frame，edited data 是骨骼在父坐标系下的平移。
  - SO3：context 的 `linear` 是骨骼的 rest world rotation，`axis = Z`，`scale = I`；edited data 是相对 rest 的 world 旋转 `rest⁻¹ · current`。

拖动时，editor 在 group 的世界位置把屏幕 delta 换算到世界，再变换到当前 controller 自己的 context。因此同一个 group 上的 R3 与 SO3 可以使用完全无关的 orientation。

## 用虚拟窗口事件检查

`agent-renderer` 的 `window-event` skill 通过 renderer daemon 注入鼠标、键盘事件并截取视口。先启动 daemon，再把 IPC host 接到它：

```powershell
C:/resource/agent-renderer/target/debug/agent-renderer-daemon.exe 127.0.0.1:0 .dev/agent-renderer-daemon.json
cargo run -p agent-editor-host --bin ipc_iso_transform_tree -- 127.0.0.1:<app-port> --trace
```

`<app-port>` 取自 `.dev/agent-renderer-daemon.json` 的 `app` 字段。`--trace` 会把收到的每个事件和拾取结果打印到 stderr。

一次性 IPC smoke：

```powershell
cargo run -p agent-editor-host --bin ipc_iso_transform_tree -- 127.0.0.1:<app-port> --smoke
```

IPC host 在 `Esc` 时只断开连接，daemon 继续运行；用 skill 的 `shutdown()` 关闭 daemon。

## 验证

```powershell
cargo fmt --all -- --check
cargo test --workspace
cargo tree -p agent-editor
cargo run -p agent-editor-host --bin iso_transform_tree -- --smoke
cargo run -p agent-editor-host --bin ipc_iso_transform_tree -- 127.0.0.1:<app-port> --smoke
```

`cargo tree -p agent-editor` 的运行依赖应只包含 `agent-renderer-core`、`glam`、`serde`，不包含 `wgpu`、`winit`、`pollster` 或 `agent-renderer-wgpu`；`postcard` 仅用于协议单元测试。
