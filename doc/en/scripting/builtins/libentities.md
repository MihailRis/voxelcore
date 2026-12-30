# Library *entities*

The library is designed to work with a registry of entities.

```lua
-- Returns an entity by unique identifier
-- The table returned is the same one available in the entity components.
entities.get(uid: int) -> table

-- Creates the specified entity.
-- args - table of component parameter tables (ARGS variable)
-- args is optional
-- args structure:
-- {prefix__name={...}, ...}
-- prefix - component pack id
-- name - component name
-- component prefix and name are separated with two underscores
-- Returns an entity object
entities.spawn(name: str, pos: vec3, [optional] args: table) -> table

-- Checks the existence of an entity by a unique identifier.
entities.exists(uid: int) -> bool

-- Returns entity definition index by UID
entities.get_def(uid: int) -> int

-- Returns entity 'hitbox' property value
entities.def_hitbox(id: int) -> vec3

-- Returns entity definition name by index (string ID).
entities.def_name(id: int) -> str

-- Returns true if the entity is a solid obstacle.
entities.def_solid(id: int) -> boolean

-- Returns entity definition index by name (integer ID).
entities.def_index(name: str) -> int

-- Returns number of available entity definitions
entities.defs_count() -> int

```

```lua
-- Table of custom entity properties (see ../../entity-properties.md)
entities.properties: table<int, table<string, object>>
```

> [!NOTE]
> The following functions for retrieving multiple entities return tables with integer keys (uid).
> For iteration, use `pairs`, and for calculating the table size, use `table.count_pairs`.
> Using `ipairs` will yield incorrect results, since the returned table is not an array.

```lua

-- Returns a table of all loaded entities
entities.get_all() -> table

-- Returns a table of loaded entities based on the passed list of UIDs
entities.get_all(uids: array<int>) -> table

-- Search the box from pos to pos + size
entities.get_all_in_box(pos: vec3, size: vec3, [optional] mode: str) -> array<int>

-- Search a sphere of the given center and radius
entities.get_all_in_radius(center: vec3, radius: number, [optional] mode: str) -> array<int>
```

Both functions return a list of entity UIDs. The optional `mode` selects which entities to include.

- `"position"` (default) checks the entity origin. A box includes its lower bounds and excludes its upper bounds. A sphere includes its surface.
- `"intersects"` includes a hitbox if any part overlaps the region. Touching the boundary counts.
- `"contained"` requires the entire hitbox to lie inside the region. It may touch the boundary from within.

Both hitbox modes account for entity scale.

```lua
local nearby = entities.get_all_in_radius({0, 100, 0}, 5, "intersects")
```

```lua
entities.raycast(start: vec3, dir: vec3, max_distance: number, ignore: int, [optional] destination: table,
    [optional] filter: table, [optional] include_non_selectable = false
) -> table or nil
```

The function is an extended version of [block.raycast](libblock.md#raycast). Returns a table with the results if the ray touches a block or entity.

Accordingly, this will affect the presence of the *entity* and *block* fields.

Use `world.raycast(...)` for more detailed configuration.
