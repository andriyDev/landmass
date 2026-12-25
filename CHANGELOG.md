# Change Log

## `landmass` [Unreleased] / `bevy_landmass` [Unreleased] - yyyy-mm-dd

### Features

### Fixes

- Fixed local avoidance giving slightly different results for the same input, by making the order of the nav mesh border obstacles consistent.

### Migration Guide

## `landmass` 0.9.4 - 2026-12-12

### Fixes

- Fixed a panic when an agent reaches an animation link whose start point lies on the edge of its node.
- Fixed an issue where node vertices right next to each other could cause a path to loop forever.

## `bevy_landmass` 0.13.0 / `landmass_rerecast` 0.4.0 - 2026-10-26

### Features

- Bumped to Bevy 0.20.

## `landmass` 0.9.3 - 2026-10-11

### Fixes

- Fixed stale animation links after regions are recomputed.
- Fixed `NoPath` being returned when the only path was through animation links connected through boundary links.
- Fixed new animation links that start unconnected (because the other side is not added yet) **remaining** unconnected after the other side is added.

## `landmass_rerecast` 0.3.0 - 2026-08-09

### Features

- Bumped to Bevy 0.19.

## `bevy_landmass` 0.12.1 - 2026-09-29

### Fixes

- Fixed an issue where some agent components would not be synced correctly if AgentTypeIndexCostOverrides was unchanged.

## `landmass` 0.9.2 - 2026-07-17

### Fixes

- Fixed a crash where bidirectional animation links would use the wrong node index.

## `bevy_landmass` 0.12.0 / `landmass_rerecast` 0.3.0 - 2026-06-19

### Features

- Updated to Bevy 0.19.

## `bevy_landmass` 0.11.1 - 2026-02-21

### Fixes

- `bevy_mesh_to_landmass_nav_mesh` now correctly orients faces.

## `bevy_landmass` 0.11.0 / `landmass_rerecast` 0.2.0 - 2026-01-29

### Migration Guide

- bevy_landmass and landmass_rerecast: Updated to Bevy 0.18!
- bevy_landmass: The default system schedule is now `FixedPreUpdate`. For most users, this is a more sensible default and will work just as well as before.
  If you need to continue running landmass in a variable timestep, you can restore the previous behavior by first setting the schedule to `RunFixedMainLoop`, e.g. for 3D:
  ```rust
  Landmass3dPlugin::default().in_schedule(RunFixedMainLoop)
  ```
  and then ordering the `LandmasSystems` in `RunFixedMainLoopSystems::BeforeFixedMainLoop`:
  ```rust
  app.configure_sets(RunFixedMainLoop, LandmasSystems::SyncExistence.in_set(RunFixedMainLoopSystems::BeforeFixedMainLoop))
  ```
- landmass_rerecast: The default system schedule is now `FixedPreUpdate`. See the migration guide for `bevy_landmass` for more information.
  If you want to continue running landmass_rerecast in a variable timestep, you need to follow the advice found in that section and additionally set the schedule of the `LandmassRerecastPlugin`:
  ```rust
  LandmassRerecastPlugin::default().in_schedule(RunFixedMainLoop)
  ```

## `landmass` 0.9.1 - 2025-10-20

### Fixes

- Changing an island will now correctly update bidirectional animation links where the end is a
  point.

## `landmass` 0.9.0 / `bevy_landmass` 0.10.0 - 2025-10-01

### Features

- Better paths!
  - Previously, the pathfinding algorithm would compute paths assuming that agents walk through the
    centers of polygons. However, after applying path simplification, agents would travel directly
    from edge to edge. This caused a stark difference between what the pathfinding did and what the
    agent actually does, resulting in **very** confusing paths in some cases.
  - Now, pathfinding assumes agents walk through the centers of edges! This is not strictly correct
    (for that we'd need to use something like [polyanya](https://github.com/vleue/polyanya)), but it
    is **much** closer.
- Support for "height meshes".
  - When constructing a navigation mesh, it is common to be very "coarse". For example, if there is
    a staircase, you probably don't need the agent to navigate up each step individually. So rather
    than making each step a polygon, we can just represent the entire staircase as one big polygon.
    This results in a problem though when the polygon no longer accurately represents the height of
    the stairs! The agent is likely to be walking along the actual geometry, so it is possible that
    their position is too far below or too high above the polygon, resulting in the agent
    erroneously being marked "off the nav mesh".
  - To handle this case, we now support height meshes. While pathfinding continues to occur on the
    regular navigation mesh, the height mesh is used for sampling positions. This means we keep the
    performance benefits of a coarse navigation mesh, but avoid unfortunate sampling situations
    where agents on the geometry won't pathfind.
- Automatic flipping for clockwise coordinate systems.
  - When implementing a coordinate system, it is possible to "flip" the axes. This means that
    counter-clockwise polygons will become clockwise polygons once converted to `landmass`
    coordinates (which is invalid according to `landmass`). This can be confusing to users (e.g.,
    when switching from `bevy_landmass::TwoD` to `bevy_landmass::ThreeD`), or at least to me!
  - `CoordinateSystem`s can now specify whether to flip polygons after converting to `landmass` or
    not. This allows you to define navigation meshes counter-clockwise in your coordinate system,
    and have that same navigation mesh properly converted to `landmass`.
  - Note: counter-clockwise is defined as having a cross-product that points "up" (we love the
    right-hand rule!). If converting to `landmass` coordinates would result in a cross product
    pointing towards negative Z, you should enable flipping!
- No more `type_index_to_node_type`!
  - In previous versions, nav meshes stored a type index, but this type index needed to be
    "translated" into an actual node type, which you could then assign a cost to. This was a lot of
    steps! The more pressing concern was that it was difficult to apply that "translation" to the
    node type when loading a nav mesh. Node types needed to be created on the archipelago itself,
    and then when loading up a nav mesh, you would need to set the node type mappings on it (which
    could be difficult from `bevy_landmass` for example).
  - Now, node types are gone, and you can just set the cost of a type index! Note this means that
    all your nav meshes must share the same meaning for each type index (e.g., 1 means road in every
    nav mesh).
- Paused agents.
  - Sometimes, agents still exist, but don't need to engage in pathfinding (e.g., they are busy
    performing an animation). One way to address this is to replace the agent with a character.
    Unfortunately, this means not only removing the agent (which results in losing all its
    settings), but also removes cached data like its current path.
  - Enter paused agents! Pausing an agent makes it completely ignored by other agents, but retains
    all its data (including the current path). When the agent is unpaused, it can resume its path
    (if it is still valid).
  - Pausing agents can also be combined with characters. For example, if your agent is playing an
    animation, you can pause the agent **and** create a character at the same place. This means the
    agent can be resumed without recreating it, but also other agents will go around the agent
    playing the animation.
- Animation links (aka off-mesh links).
  - Some situations don't make sense to model as regular navigation. For example, an agent may want
    to jump down a ledge. Including this in a navigation mesh doesn't really make sense. For one,
    the cost of performing such an action may be different than other nodes. In addition, the
    behaviour of the agent may be different (e.g., playing an animation).
  - Now, we have animation links! Other navigation systems may call these off-mesh links. When an
    agent paths along an animation link, it will report that to the user. The user may then start
    the animation link and perform whatever transition is needed to use that link. Now agents can
    jump, teleport, wall run. Whatever you can think of!
- `bevy_landmass`: More configurable debug rendering.
  - While the `bevy_landmass` API allows you to create your own `DebugDrawer`, the default one is
    good enough for a **lot** of cases. To further expand its usefulness, we have replaced
    `LandmassGizmoConfigGroup` with `LandmassGizmos`, which contains many more settings! This allows
    you to change the colors of the various features we render, as well as disabling them entirely!
    To change it, you can use `App::insert_gizmo_config`.

### Migration Guide

- `NavigationMesh` now has a `height_mesh` field. To maintain the existing behaviour, set it to
  `None`.

  ```rust
  NavigationMesh {
    polygons,
    vertices,
    polygon_type_indices,
    height_mesh: None, # NEW
  }
  ```

- `CoordinateSystem` now has a `const FLIP_POLYGONS: bool`. To maintain existing behaviour, set it
  to `false`.
- `NodeType` has been removed. Replace it with the corresponding type indices. This could require
  mutating any serialized nav meshes to ensure their type indices are "globally-unique" relative to
  other nav meshes.
- All node type functions (e.g., `add_node_type`, `get_node_type_cost`) have been replaced by
  versions directly relevant to type indices.
- `AgentState` now includes extra variants: `Paused`, `ReachedAnimationLink`, and
  `UsingAnimationLink`.
- `AgentOptions` has been renamed `ArchipelagoOptions`.
- `PointSampleDistance3d` now includes an `animation_link_max_vertical_distance` field.
- Debug rendering now includes several more lines to account for animation links.
- `bevy_landmass`: The `ThreeD` coordinate system is now flipped! In previous versions, navigation
  meshes in 3D were expected to have clockwise-oriented polygons. Now, they are expected to be
  counter-clockwise oriented. This puts it in sync with every other coordinate system in `landmass`/
  `bevy_landmass`. To maintain exsting behaviour, reverse the order of the vertex indices in your
  polygons.
- `bevy_landmass`: `LandmassGizmoConfigGroup` has been replaced by `LandmassGizmos`. If you were
  configuring the `LandmassGizmoConfigGroup`, replace it with `LandmassGizmos::default()` (since it
  is no longer a ZST).
- `bevy_landmass`: `NavMesh` no longer contains a `type_index_to_node_type` field. Just remove it!
- `bevy_landmass`: `LandmassSystemSet` is now renamed to `LandmassSystems` to match Bevy style.
