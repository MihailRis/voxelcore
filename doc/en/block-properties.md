# Block properties

## Inheritance

### *parent*

Specifies another block definition to inherit properties from. The value must be a full block id in `pack:block_name` format:

```json
{
    "parent": "base:abstract_stairs",
    "texture": "brick",
    "rotation": "stairs"
}
```

The parent must be loaded before the child. The engine copies the parent's properties, and properties explicitly specified by the child override them. Custom properties and tags follow the same inheritance rules: custom properties missing from the child are taken from the parent, while child values take precedence.

A block can have only one direct parent. Parent chains are allowed; a definition loads properties from its parent, which may itself have a parent.

## Visual & Audio

### *texture*

Block texture name (name of the file in `textures/blocks/` with no path and extension included, just name)

Texture file must be a **png** image

### *texture-faces*

> [!IMPORTANT]
> Can't be used if `texture` already specified

An array of 6 texture names for block sides.

Example:
```json
"texture-faces": [
    "grass_side",
    "grass_side",
    "dirt",
    "grass_top",
    "grass_side",
    "grass_side"
]
```

### *model*

Block model type from list:
- "block" - default block model
- "none" - invisible block (air)
- "X" - grass model (two crossed sprites)
- "aabb" - model based on block hitbox (complex hitbox will be combined into one). Examples: pipes, bulbs, panels.
- "custom" - used when specifying custom models via *model-name*

### *model-name*

In addition to built-in model types, you can use your own, loaded from file.

The property specifies the model name without `entry_point:models/` nor extension.

> [!WARNING]
> Textures (materials) used in the model must be in the `blocks` atlas and specified in the *atlas-texture* format:
> `blocks:texture_name`

### *draw-group*

Integer specifying number of block draw group (render order). Used for semi-transparent blocks.

### *translucent*

Enables translucency support in block textures (examples: water, ice).
Should only be used when needed, as it impacts performance.
Not required for full transparency (grass, flowers).

### *solid*

Explicitly specifies that the block is solid - completely overlapping the blocks behind it.
Used by blocks with the `custom` model type, which must support culling of invisible geometry, as with the `block` type. If `false` specified then ignored.

### *rotation*

Rotation profile (set of available block rotations and behaviour of placing block rotation) from list:

- "none" - no rotation available (default profile)
- "pipe" - wood logs, pipes, pillars
- "pane" - panels, doors, signs
- "stairs" - "pane" + flipped variants
- "ladder" - like a "pipe", but on horizontal surfaces it is installed like "pane"

### *uv-lock*

Keeps custom model textures aligned to world axes when the block is rotated,
so textures of rotated blocks join seamlessly with neighbours.
Applies to axis-aligned faces of `custom` models with named textures.
Leave it off for directional textures (doors, arrows, wood). `false` by default.

### *particles*

Particles are specified as a JSON object. Property names can be found [in the particles section](particles.md).

When camera is near to the block, the engine will create an emitter that will run
until the block is destroyed or the camera moves away a certain distance.

### Material - *material*

Defines the name of the block's material in the format `pack:material_name`, which affects the selection of block interaction sounds.
Material definitions are located in /block_materials.

## Variants

Some properties can vary dynamically, depending on the variant number stored in the user bits of the block.

Variability parameters are specified in the `state-based` block:

```json
{
    ...
    "state-based": {
        "offset": 0,
        "bits": 4,
        "variants": [
            {...},
            ...
        ]
    }
}
```

- `offset` specifies the bit offset from which the variant index starts. (Default is 0)
- `bits` specifies the number of bits encoding the variant index. (Default is 4).
Currently, the maximum number of variants is 16, so specifying more than 4 bits does not make practical sense.

Properties available for variance:
- model
- model-name
- texture
- texture-faces
- hitbox
- hitboxes
- model-primitives (deprecated)

Variants are managed via `block.set_variant(x, y, z, index)`.

### Custom model variants (geometry switching)

You can use different custom models for different variants. Provide a separate `model-name` for each variant that needs different geometry. The renderer caches geometry per (block id, variant).

The base model (specified in root) becomes variant 0. The variants array maps to indices 1+.

Example (default + two custom variants):
```json
{
    "model": "custom",
    "model-name": "stairs_middle",
    "state-based": {
        "bits": 4,
        "variants": [
            { "model": "custom", "model-name": "stairs_left" },
            { "model": "custom", "model-name": "stairs_right" }
        ]
    }
}
```

In this example:
- Variant 0 = `stairs_middle` (from root)
- Variant 1 = `stairs_left` (from variants[0])
- Variant 2 = `stairs_right` (from variants[1])

### Hitbox variants

A variant can override `hitbox` or `hitboxes`. Variants without them inherit the root hitboxes. Collisions, raycasts, block selection and `aabb` models use the hitboxes of the current variant.

```json
{
    "model": "aabb",
    "hitbox": [0.0, 0.0, 0.0, 1.0, 0.5, 1.0],
    "rotation": "pipe",
    "state-based": {
        "bits": 1,
        "variants": [
            { "hitbox": [0.0, 0.0, 0.0, 1.0, 1.0, 1.0] }
        ]
    }
}
```

For extended blocks the variant is taken from the origin segment.

## Lighting

### *emission*

An array of 3 integers - R, G, B of light in range \[0, 15\]

Examples:

- *\[15, 15, 15\]* - white with maximal intensity
- *\[7, 0, 0\]* - dim red light
- *\[0, 0, 0\]* - no emission (default value)

### *light-passing*

Light ignores block if **true**

### *sky-light-passing*

Vertical sky light ray ignores block if **true**. (used for water)

### *shadeless*

Turns off block model shading

### *ambient-occlusion* (Vertex-based Ambient-Occlusion)

Determines the presence of the vertex AO effect. Turned-on by default.

### *culling*

Face culling mode:
- **default** - normal face culling
- **optional** - face culling among blocks of the same rendering group can be disabled via the `graphics.dense-render` setting.
- **disabled** - face culling among blocks of the same rendering group disabled.

In `optional` mode, disabling `graphics.dense-render` will use the `*_opaque` texture variant (if available).

## Physics

### *obstacle*

Block is not a physical obstacle if **false**

### *hitbox*

An array of 6 numbers describing an offset and size of a block hitbox.

The numbers are specified in the range [0.0, 1.0] - i.e. within the block (in the case of an extended block, the hitbox can be larger than one, but must not go beyond the "size" property).

Array *\[0.25, 0.0, 0.5,  0.75, 0.4, 0.3\]* describes hitbox width:
- offset 0.25m west
- offset 0.0m up
- offset 0.5m south
- 0.75m width (from west to east)
- 0.4m height
- 0.3m length (from north to south)

For composite hitboxes, the *hitboxes* property is used - an array of hitboxes, for example:

```json
"hitboxes": [
  [0, 0, 0, 1, 0.625, 1],
  [0, 0.6875, 0, 1, 0.3125, 1]
]
```

### *grounded*

When true, the block requires solid support for placement and breaks when it loses support. The support direction rotates with the block. For example, a wall-mounted torch with the `pipe` profile relies on the wall.

### *ground-direction*

Selects the supporting face in local coordinates. Allowed values are `"-x"`, `"+x"`, `"-y"` (default), `"+y"`, `"-z"` and `"+z"`. For example, a panel can rely on a wall on its local negative Z side.

```json
{
    "grounded": true,
    "rotation": "pane",
    "ground-direction": "-z"
}
```

### *selectable*

Cursor ray will ignore block if **false**.

### *replaceable*

Is block replaceable. Examples: air, water, grass, flower.

### *breakable*

Is block breakable by mouse click.

## Inventory

### *hidden*

If **true** an item will not be generated for block. **picking-item** must be specified

### *picking-item*

Item will be chosen on MMB click on the block.

Example: block `door:door_open` is hidden, so you need to specify `picking-item: "door:door.item"` to bind it to not hidden `door:door` block item.

### *ui-layout*

Block UI XML layout name. Default: string block id.

Examples for block `containermod:container`:
- default: `containermod:container` (*containermod/layouts/container.xml*)
- if `containermod:randombox` specified: (*containermod/layouts/randombox.xml*)

### *inventory-size*

Number of block inventory slots. Default - 0 (no inventory).

## Extended blocks

### *size*

Array of three integers. Default value is `[1, 1, 1]`.

### *grounding-behaviour*

Defines the behavior of the extended grounded block. Available behavior options:

- "partial" - at least one segment must be grounded (default)
- "complete" - all segments must be grounded
- "origin" - the segment at the origin projected onto the support face must be supported


## Block fields

Block fields allow you to write more data unique to a specified voxel than the user bits allow.

Block fields are declared in the following format:

```json
"fields": {
    "name": {"type": "data_type"},
    "array_name": {"type": "data_type", "length": "array_length"}
}
```

In addition to `type` and `length`, the `convert-strategy` parameter determines the value conversion strategy when narrowing the data type.

The parameter takes one of two values:
- `reset` - a value that does not exist in the new range will be reset to 0
- `clamp` - the value will be reduced to the closest one in the new range

Example: the number 231 when changing the field type from int16 to int8:
- in `reset` mode will turn into 0
- in `clamp` mode will turn into 127

Available data types:

| Type    | Size      | Description            |
| ------- | --------- | ---------------------- |
| int8    | 1 byte    | signed integer 8 bits  |
| int16   | 2 bytes   | signed integer 16 bits |
| int32   | 4 bytes   | signed integer 32 bits |
| int64   | 8 bytes   | integer signed 64 bits |
| float32 | 4 bytes   | floating-point 32 bits |
| float64 | 8 bytes   | floating-point 64 bits |
| char    | 1 byte    | character              |

- Currently, the total sum of the field sizes cannot exceed 240 bytes.
- A field without an array length specification is equivalent to an array of 1 element.
- A character array can be used to store UTF-8 strings.

## User properties

User properties must be declared in `pack:config/user-props.toml` file:
```toml
"pack:property_name" = {}
```

Example: [user properties of pack **base**](../../res/content/base/config/user-props.toml).

## Properties introduced by the `base` pack

Access to custom properties is provided through the table `block.properties[id]["property"]` where id is the numeric id (index) of the block.

### *base:durability*

The time it takes to break a block without tools or effects, measured in seconds.

### Loot - *base:loot*

A list of tables with properties:

```json
{
    "item": "pack:item",
    "min": 1,
    "max": 3,
    "chance": 0.5
}
```

- `count` defaults to 1. It does not need to be specified if `min` and `max` are provided.
- `min`, `max` - the minimum and maximum quantity of the item.
- `chance` - the probability of the item dropping. Defaults to 1.0.

It should be noted that the `item` refers specifically to the item. That is, to specify the item of a block, you need to add `.item` after the block name. 
Example: `base:dirt.item`.

To generate loot, the function `block_loot(block_id: int)` in the `base:util` module should be used.

## Other properties

### *abstract*

An abstract block is used as a basis for defining blocks of the same type through inheritance (the `parent` property) (example: stairs). 
As in the case of `hidden=true`, the item for the block is not generated.
Unlike `hidden`, the property is not inherited.

### *script-name*

Used to specify block script name (to reuse one script to multiple blocks). Name must not contain `packid:scripts/` and extension. Just name.

### *tick-interval*

The interval in ticks (1/20th of a second). A value of 20 results in an on_block_tick call interval of one second.

## Methods

Methods are used to manage the overwriting of properties when extending a block with other packs.

### `property_name@append`

Adds elements to the end of the list instead of completely overwriting it.

## Tags

Tags allow you to designate general properties of blocks. Names should be formatted as `prefix:tag_name`.
The prefix is optional, but helps avoid unwanted logical collisions. Example:

```json
{
    "tags": [
        "core:ore",
        "base_survival:food",
    ]
}
```

Block tags can also be added from other packs using the `your_pack:tags.toml` file. Example:

```toml
"prefix:tag_name" = [
    "random_pack:some_block",
    "another_pack:item",
]
"other_prefix:other_tag_name" = [
    # ...
]
```
