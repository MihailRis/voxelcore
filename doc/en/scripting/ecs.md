# Entities and components

## Entity

The entity object is available in components as a global variable **entity**.

```lua
-- Deletes an entity (the entity may continue to exist until the frame ends, but will not be displayed in that frame)
entity:despawn()

-- Returns entity definition index (integer ID)
entity:def_index() -> int

-- Returns entity definition name (string ID)
entity:def_name() -> str

-- Returns the name of the entity skeleton
entity:get_skeleton() -> str
-- Replaces the entity skeleton
entity:set_skeleton(name: str | nil)

-- Returns the unique entity identifier
entity:get_uid() -> int

-- Returns the component by name
entity:get_component(name: str) -> component or nil
-- Checks for the presence of a component by name
entity:has_component(name: str) -> bool
-- Retrieves a component by name. Throws an exception if it does not exist
entity:require_component(name: str) -> component

-- Enables/disables the component
entity:set_enabled(name: str, enable: bool)

-- Returns id of player the entity is bound to, otherwise -1 is returned.
-- At components initialization -1 is also returned,
-- since the binding occurs after initialization.
entity:get_player() -> int or nil

-- Checks the 'selectable' property of an entity (raycast opacity)
body:is_selectable() -> bool
-- Sets the value of the 'selectable' property of an entity
body:set_selectable(flag: bool)
```

The bound entity represents the player in the world. The player's position follows the entity. Components can pass the ID from `entity:get_player()` to the `player` library. For example, the built-in player component reads `player.is_flight(pid)` to set the entity's flight mode. Use `on_player_set(pid)` to initialize player-specific state as soon as the binding takes effect. If the entity no longer exists, `entity:get_player()` returns `nil`.

## Custom Components

A component is defined as a script in `{pack}/scripts/components/{name}.lua`.
The component will be available for use in the entity definition as `{pack}:{name}`.
Example: `core:scripts/components/pathfinding.lua` -> `core:pathfinding`.

For **each** entity containing a component, a **separate instance** is created with **its own namespace** within the pack namespace.
Global variables declared in it act as public fields of the component (same for global functions).

Entity components are specified via the ["components" list](../entity-properties.md#components)

## Built-in components

### Transform

The component is responsible for the position, scale and rotation of the entity.

```lua
-- Alias
local tsf = entity.transform

-- Returns the position of the entity
tsf:get_pos() -> vec3
-- Sets the entity position
tsf:set_pos(pos:vec3)

-- Returns the entity scale 
tsf:get_size() -> vec3
-- Sets the entity scale
tsf:set_size(size: vec3)

-- Returns the entity rotation
tsf:get_rot() -> mat4
-- Sets entity rotation
tsf:set_rot(rotation: mat4)
```

### Rigidbody

The component is responsible for the physical body of the entity.

```lua
-- Alias
local body = entity.rigidbody

-- Checks if body physics calculation is enabled
body:is_enabled() -> bool
-- Enables/disables body physics calculation
body:set_enabled(enabled: bool)

-- Returns linear velocity
body:get_vel() -> vec3
-- Sets linear velocity
body:set_vel(vel: vec3)

-- Returns the size of the hitbox
body:get_size() -> vec3
-- Sets the hitbox size 
body:set_size(size: vec3)

-- Returns the gravity multiplier
body:get_gravity_scale() -> number
-- Sets the gravity multiplier
body:set_gravity_scale(scale: number)

-- Returns the linear velocity attenuation multiplier (used to simulate air resistance and friction)
body:get_linear_damping() -> number
-- Sets the linear velocity attenuation multiplier
body:set_linear_damping(value: number)

-- Checks if vertical damping is enabled
body:is_vdamping() -> bool
-- Returns the vertical damping multiplier
body:get_vdamping() -> number
-- Enables/disables vertical damping / sets vertical damping multiplier
body:set_vdamping(enabled: bool | number)

-- Checks if the entity is on the ground
body:is_grounded() -> bool

-- Checks if the entity is in a "crouching" state (cannot fall from blocks)
body:is_crouching() -> bool
-- Enables/disables the "crouching" state
body:set_crouching(enabled: bool)

-- Returns the type of physical body (static/dynamic/kinematic)
body:get_body_type() -> str
-- Sets the physical body type
body:set_body_type(type: str)

-- Returns the body material (same as for blocks)
body:get_material() -> str
-- Sets the body material
body:set_material(material: str)

-- Returns the body's mass
body:get_mass() -> number
-- Sets the body's mass
body:set_mass(mass: number)

-- Returns the body's elasticity
body:get_elasticity() -> number
-- Sets the body's elasticity
body:set_elasticity(elasticity: number)

-- Returns the velocity of the surface the body is on, or {0,0,0}
body:get_ground_vel() -> vec3
```

#### Velocity damping

For a physics step of `dt` seconds, the engine uses `k = body:get_linear_damping()` in the air. While grounded, it uses `k = 10` and keeps the configured value for when the body leaves the ground.

- On each of the X and Z axes, `v = v + (u - v) * dt * k`, where `u` is the ground velocity on that axis. With `dt = 0.02` and `k = 1`, the velocity difference decreases by 2% per step. At `dt * k = 1` the velocities match in one step. Larger products reverse the sign of the difference.
- On the Y axis, a positive multiplier `m = body:get_vdamping()` gives `vy = vy / (1 + dt * k * m)`. Values of `m <= 0` disable vertical damping.

With `k = 0`, damping has no effect on any axis. Both parameters can exceed 1. Passing `false` to `body:set_vdamping` sets `m = 0`, while `true` sets `m = 1`. A multiplier of 1 uses the full coefficient `k` vertically, and 2 uses `2 * k`. The multiplier has no effect on horizontal motion.

### Skeleton

The component is responsible for the entity skeleton. See [rigging](../rigging.md).

```lua
-- Alias
local rig = entity.skeleton

-- Returns the model name assigned to the bone at the specified index
rig:get_model(index: int) -> str

-- Reassigns the bone model at the specified index
-- Resets to original if name is not specified
rig:set_model(index: int, name: str)

-- Returns the bone transformation matrix at the specified index
rig:get_matrix(index: int) -> mat4
-- Sets the bone transformation matrix at the specified index
rig:set_matrix(index: int, matrix: mat4)

-- Returns the bone offset relative to its parent (from the skeleton config)
rig:get_bone_offset(index: int) -> vec3

-- Returns the texture by key (dynamically assigned textures - '$name')
rig:get_texture(key: str) -> str

-- Assigns texture by key
rig:set_texture(key: str, value: str)

-- Returns the bone index by name or nil
rig:index(name: str) -> int

-- Checks the visibility status of a bone by index 
-- or the skeleton if no index is specified
rig:is_visible([optional] index: int) -> bool

-- Sets the visibility status of the skeleton
rig:set_visible(status: bool)

-- Sets the visibility status of a bone by index
rig:set_visible(index: int, status: bool)

-- Checks if the entity is out of the camera view in this frame
-- (updated before on_render)
rig:is_culled() -> bool

-- Returns the color of the entity
rig:get_color() -> vec4
-- Return the color of the bone by index
rig:get_color(index: int) -> vec4

-- Sets the color of the entity
rig:set_color(color: vec3 | vec4)
-- Sets the color of the bone by index
rig:set_color(color: vec3 | vec4, index: int)
```

> [!WARNING]
> When an entity moves outside the loaded area, it is removed, triggering the event.
> When it re-enters the loaded area, the entity is spawned again.

## Component events

```lua
function on_despawn()
```

Called when the entity is despawned.

```lua
function on_grounded(force: number)
```

Called on landing. The first argument is the impact force (Speed module).

```lua
function on_fall()
```

Called when the entity starts to fall.

```lua
function on_save()
```

Called before component data is saved. Here you can write the data you want to save into the *SAVED_DATA* table, which is available for the entire life of the component.

```lua
function on_update(tps: int)
```

Called every entity tick (currently 20 times per second).

```lua
function on_physics_update(delta: number)
```

Called after each physics step

```lua
function on_render(delta: number)
```

Called every frame before the entity is rendered.

```lua
function on_sensor_enter(index: int, entity: int)
```

Called when another entity hits the sensor with the index passed as the first argument. The UID of the entity that entered the sensor is passed as the second argument.

```lua
function on_sensor_exit(index: int, entity: int)
```

Called when another entity exits the sensor with the index passed as the first argument. The UID of the entity that left the sensor is passed as the second argument.

```lua
function on_aim_on(playerid: int)
```

Called when the player aims at the entity. The player ID is passed as an argument.

```lua
function on_aim_off(playerid: int)
```

Called when the player takes aim away from the entity. The player ID is passed as an argument.

```lua
function on_attacked(attackerid: int, playerid: int)
```

Called when an entity is attacked (LMB on the entity). The first argument is the UID of the attacking entity. The attacking player ID is passed as the second argument. If the entity was not attacked by a player, the value of the second argument will be -1.


```lua
function on_used(playerid: int)
```

Called when an entity is used (RMB on the entity). The player ID is passed as an argument.

```lua
function on_player_set(playerid: int)
```

Called when an entity is attached to a player.
