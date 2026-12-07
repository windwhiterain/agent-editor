# SPEC

A general graphics editor for both agent and human.

## Flow
- down stream app input controller state.
- render controller based on controller state 
- mutate controller's edited data based on window events or agent IPC.
- output controller's edited data to down stream app. 
- down stream app update controller state according to state data.  

## Controller
- data: `DataEnum<C, E>`
  - context: `C`
  - edited: `E`

### Group
- schema: SchemaId
- position: R3
- cotrollers: Cotroller[]
- currernt_controller: Index

### GroupSchema
- colors: Color[]

### Flow
- render point at each group's position. 
- mouse snap to nearest groups via id texture search for O(1) complexity.
- outline the snaped group's point.
- Tab: switch snaped group's current_controller.
- render the group's point with schema color for current_controller. 

## `DataEnum{C: Type, E: Type}`

current_controller in snaped group will be:
- rendered according to its data at group's position.
- mouse drag will mutate its edited data.

### `C` = Frame, `E` = R3

`Frame { origin: R3, linear: Mat3 }` — a rest frame in the world. `linear` maps the joint's
parent-frame vectors to world (it carries scale, mirror and shear); `origin` is where the joint
rests in it.

`E` is the joint's local translation minus its rest translation: zero at rest.

data render:
- a segment from `C.origin` to `C.origin + C.linear · E` — how far the joint has moved from rest.
- key Q/W/E held: rails along the x/y/z images `C.linear`.

data control:
- transform mouse drag screen delta to world at group's position.
- `E += C.linear⁻¹ · delta`.
- key Q/W/E: constraint delta to only x/y/z axis in `C`, can combine multiple axis.

### `C` = `{ linear: Mat3, axis: R3, scale: Mat3 }`, `E` = SO3

`linear` is the joint's rest basis in the world without its own scale (`parent linear · rest
rotation`), `scale` is that scale, and `axis` is the stick's direction in the joint's own local
space. The edit is composed *between* `linear` and `scale` — `linear · E · scale` — because a
joint turns its own scale with it; folding the scale into `linear` only commutes when it is
uniform.

`E` is the joint's local rotation relative to rest: identity at rest. `C.linear · E` is the joint's
current world basis, and swing-twist is taken of `E` about `C.axis`. A joint whose scale is not
uniform needs that scale in the context as well; with a uniform one it is already inside `linear`.

data render:
- swing-twist decomposition of `E` about `C.axis`.
- a arraw rotated from `C.linear · C.axis` — the bone at rest.
- colored from red(+), white(0), blue(-) by twist.

data control:
- transform mouse drag screen delta to world at group's position, then into the joint's own space
  through `(C.linear · E)⁻¹`.
- no key: move the unit end point of swing towards delta.
- key Q: twist towards delta. 

