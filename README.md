# cs2-nav-mesh

Valve's navigation mesh generator, ported to TypeScript for **cs_script** in Counter-Strike 2 maps.
Generate a nav mesh at runtime from inside your map, path find across it with A*, draw it with the debug
overlay, and save / load it as JSON.

- **Valve's generator, line for line** - a port of `nav_generate.cpp` and friends from the public Source SDK 2013,
  with the Counter-Strike constants. Sampling, area building, merging, stairs, jump areas, fence tops, corner fixups
  and ladders all run the same code in the same order - quirks included.
- **A\* path finding** - Valve's `NavAreaBuildPath` with its `ShortestPathCost` (crouch and jump penalties),
  returning walkable waypoints.
- **Debug mode** - renders areas, connections and ladders with `Instance.DebugLine`.
- **JSON save / load** - generate once, ship or persist the result.
- **Tiny text encoding** - a mesh of 1000 areas fits in about 2 KB of text, to ship it inside your script.
- **Just a library** - no CLI, no dev server, no runtime dependencies. Works with
  [cs_script-extended](https://github.com/Peterclark1996/cs_script-extended) or any setup that bundles your scripts.

## Install

```sh
bun add cs2-nav-mesh
```

cs_script can only import `cs_script/point_script`, so your scripts must be bundled (rollup with
`cs_script/point_script` marked external - which is exactly what a cs_script-extended project already does).

## Quick start

```ts
import { Instance } from "cs_script/point_script"
import { generateNavMeshAsync, loadNavMesh, saveNavMesh } from "cs2-nav-mesh"

Instance.OnActivate(async () => {
    // sample the map starting from where the T spawn is (or pass { origin })
    const mesh = await generateNavMeshAsync({ log: true })

    // A* between any two positions
    const path = mesh.findPath({ x: -1200, y: 300, z: 0 }, { x: 800, y: -150, z: 64 })
    if (path) {
        Instance.Msg(`path: ${path.points.length} points, ${Math.round(path.length)} units`)
        mesh.drawPath(path)
    }

    // render the mesh around the players (dev environments only, like nav_edit)
    mesh.setDebug(true)

    // save it, and load it back later
    const json = saveNavMesh(mesh)
    const same = loadNavMesh(json)
})
```

## Generating

```ts
generateNavMesh(options?): NavMesh                    // blocks until done
generateNavMeshAsync(options?): Promise<NavMesh>      // spreads the work over server ticks
```

Generation traces the world a lot (dozens of traces per 25x25 unit sample), so on a real map the async version is
the one to use - it does `msPerTick` milliseconds of work per tick and keeps the server running.

| Option | Default | |
| --- | --- | --- |
| `origin` | T spawn | Position(s) to start sampling from, like Valve's `nav_mark_walkable`. Snapped to the 25 unit grid and dropped to the ground. Only walkable space connected to a seed gets areas. |
| `useSpawnPoint` | `true` without `origin` | Also seed from the first `info_player_terrorist` (then CT, then `info_player_start`), which is what `nav_generate` does. |
| `ladders` | `[]` | `{ mins, maxs, facing? }` world bounds of each ladder. cs_script can't read brush bounds, so take them from Hammer. `facing` is the `NavDirection` the climbable side faces (north is -Y, east is +X); by default it faces away from the nearest wall. |
| `settings` | Valve's | The generation convars: `slopeLimit` (`nav_slope_limit`, 0.7), `slopeTolerance`, `coplanarSlopeLimit`, `areaMaxSize` (`nav_area_max_size`, 50), `displacementTest`, `generateFencetops`, `fixupJumpAreas`, `generateJumpConnections`. |
| `ignoreEntities` | `[]` | Entities every trace ignores. Players are always ignored. |
| `walkableClassnames` | doors, breakables | Entities the generator walks through, like Valve's `CTraceFilterWalkableEntities`. |
| `log` | off | `true` to log each phase, and progress every second, to the console, or your own `(message) => void`. |
| `msPerTick` | `8` | (async) milliseconds of work per tick. |
| `onProgress` | | (async) called every tick with `{ phase, nodes, areas, elapsedMs }`. |
| `world` | cs_script traces | Generate against your own `NavWorld` (anything that can trace a box and a line). |

## The mesh

```ts
mesh.areas                                   // readonly NavArea[]
mesh.ladders                                 // readonly NavLadder[]
mesh.getArea(pos, beneathLimit = 120)        // the area directly below pos (Valve's GetNavArea)
mesh.getNearestArea(pos, { maxDistance, checkLOS, checkGround })   // GetNearestNavArea
mesh.getAreaById(id)
```

A `NavArea` has an `id`, `attributes` (see `NavAttribute`: `CROUCH`, `STAIRS`, `OBSTACLE_TOP`, ...), `center`,
`corners`, `sizeX` / `sizeY`, `getZ(x, y)`, `getClosestPointOnArea(pos)`, `contains(pos)` and
`getAdjacentAreas(dir?)`. Directions follow Valve: north is -Y, east is +X.

## Path finding

```ts
const path = mesh.findPath(from, to, {
    allowPartial: false,       // true: when the goal is unreachable, path to the closest reachable area instead
    maxPathLength: 0,          // stop searching past this length (0 = unlimited)
    stepCost: (area, fromArea, { distance, ladder }) => distance   // optional custom cost, < 0 blocks the area
})

path.points     // Vector[] - start, the crossing point of each area edge (plus drop / climb points), goal
path.segments   // { area, how, ladder }[] - how each area is entered (NavTraverse.NORTH ... LADDER_UP / LADDER_DOWN)
path.length     // total length of the points
path.complete   // false for a partial path

mesh.isReachable(from, to)
```

`from` and `to` are any world positions; off-mesh positions snap to the nearest area. Without a custom `stepCost`
the cost is Valve's: distance, plus a 20x penalty in crouch areas and 5x in jump areas.

## Debug mode

```ts
mesh.setDebug(true, {
    drawDistance: 1500,   // only areas within this distance of a player (0 = everything)
    maxAreas: 600,        // closest first
    interval: 1,          // seconds between redraws
    connections: true,
    ladders: true,
    colors: { area: { r: 255, g: 255, b: 255 } }
})
mesh.setDebug(false)

mesh.drawDebug({ duration: 30 })        // draw once
mesh.drawPath(path, { duration: 10 })
```

Areas are outlined (crouch areas crossed out) and colored by attribute: amber normal, blue crouch, green stairs,
magenta fence/obstacle tops. Cyan lines are two-way connections, orange lines one-way drops. Like all of cs_script's
debug overlays, this only shows in dev environments.

## Save / load

```ts
const json = saveNavMesh(mesh)        // string - or mesh.toJSON() / JSON.stringify(mesh) for the object
const mesh = loadNavMesh(json)        // string or object
```

The JSON holds what Valve's `.nav` file holds for each area (corners, attributes, connections, ladders), so a
loaded mesh behaves exactly like the generated one - same ids, same paths. Generating is the expensive part, so
generate once and keep the result, for example:

- save it with `Instance.SetSaveData(json)` and load it on the next map start with `Instance.GetSaveData()`, or
- ship it with the map, see below.

### Shipping a mesh in your script

```ts
const text = encodeNavMesh(mesh)      // the shortest text possible, about 2 characters per area
const mesh = decodeNavMesh(text)
```

Log `encodeNavMesh(mesh)` once, then paste it into your script as a string:

```ts
const mesh = decodeNavMesh("...")
```

The text is plain printable ASCII without quotes, backslashes, `$`, `%` or spaces, so it needs no escaping, and line
breaks in it are ignored. A checksum makes `decodeNavMesh` throw on damaged text instead of returning a broken mesh.

| Generated test map | Areas | JSON | JSON, brotli + base64 | `encodeNavMesh` |
| --- | --- | --- | --- | --- |
| Town (buildings, stairs, crates, rotated walls) | 962 | 144,398 | 25,395 | 2,077 |
| Rough terrain | 4035 | 779,738 | 211,422 | 5,989 |

To get that small it isn't exact, unlike the JSON: positions are rounded to 1 unit (`encodeNavMesh(mesh, { precision:
0.25 })` for finer), and areas and ladders get new ids. Attributes and connections are all kept. Encode again after
updating this package if `decodeNavMesh` says the text is from a different version.

## How close is it to Valve's generator?

The generator is a port of the Source SDK 2013 code (`nav_generate.cpp`, `nav_area.cpp`, `nav_mesh.cpp`,
`nav_node.cpp`, `nav_ladder.cpp`, `nav_pathfind.h`) using Counter-Strike's constants (`JumpCrouchHeight` 58,
`DeathDrop` 200, ...). Iteration order, area ids and Valve's own bugs are kept on purpose - for example
`CreateObstacleTopAreas` stopping at the first obstacle-top area, the `EAST` case falling through into `WEST` when
raising areas over obstacles, stair detection replacing all other attributes, `Disconnect` only removing the first
one-way link, and sampling stopping at the first seed that lands on ground that's already been sampled (so with several
`origin`s, put the ones in separate, unconnected spaces first). They're marked "Valve quirk" in the source. The only
deliberate deviations are guards where Valve's code would crash or loop forever.

Given the same trace results it builds the same mesh. What it can't control is the traces themselves:

- **cs_script traces aren't Source 1 traces.** They have no content masks and no surface flags, so the generator
  can't skip skybox surfaces or tell displacements apart, and what counts as solid (player clips, props) is up to
  CS2. Source traces stop 1/32 unit short of surfaces; the cs_script adapter reproduces that so node heights match.
- **CS2's own nav mesh is built by a newer version of this code** inside Hammer, which Valve hasn't published. This
  matches the CS:GO-era generator, not necessarily a `.nav` compiled by CS2's tools.
- **Only the mesh is generated** - not the analysis passes that follow it in Valve's tools (hiding / sniper spots,
  encounter spots, visibility, lighting). They don't change areas or connections.
- Ladders must be passed in (see `ladders`), and they face away from the nearest wall unless given a `facing` (Valve
  reads the climbable surface's normal, which cs_script can't see).
- The math runs in double precision rather than float, so values that land within a rounding error of a threshold
  can occasionally go the other way.

## Developing

```sh
bun install
bun test          # generation, path finding, save/load and debug tests against a Source-style brush world
bun run lint
bun run build
```

`tests/brush-world.ts` traces boxes through convex brushes the way the Source engine does, so generation can be
tested without the game.

## License

Most of this package is a port of Valve's Source SDK 2013 code, and is distributed under the
[Source 1 SDK License](LICENSE-SOURCE-SDK) (free distribution only, with the license included).
