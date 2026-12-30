# cs2-nav-mesh

Generate a nav mesh inside your Counter-Strike 2 map and find paths across it, from **cs_script**.
It's a TypeScript port of Valve's own nav mesh generator from the Source SDK 2013.

![A nav mesh generated in a small maze, drawn with the debug overlay](docs/navmesh.png)

## Install

```sh
bun add cs2-nav-mesh
```

You need a bundler setup to use this package in your scripts. If you don't have one, use either of these:

- [cs_script-extended](https://github.com/Peterclark1996/cs_script-extended#install)
- [create-cs-script](https://github.com/Source2ZE/cs_script/tree/HEAD/packages/create-cs-script) from S2ZE

## Usage

### 1. Generate a mesh

```ts
import { Instance } from "cs_script/point_script"
import { generateNavMeshAsync } from "cs2-nav-mesh"

Instance.OnActivate(async () => {
    const mesh = await generateNavMeshAsync({ log: true })
    mesh.setDebug(true) // draw it around the players (dev environments only)
})
```

This covers everywhere that can be reached from the T spawn by default. See [Options](#options) for everything you can pass.

### 2. Find a path

```ts
const path = mesh.findPath(from, to)
if (path) {
    mesh.drawPath(path)
    for (const point of path.points) {
        // move towards each point in turn
    }
}
```

### 3. Ship the mesh with your map

Generating is slow, so do it once and log the result as text:

```ts
import { encodeNavMesh } from "cs2-nav-mesh"

Instance.Msg(encodeNavMesh(mesh))
```

Then paste that text into your script and load it instead of generating:

```ts
import { decodeNavMesh } from "cs2-nav-mesh"

const mesh = decodeNavMesh("...")
```

Generate it again whenever the map's layout changes. The text rounds positions to 1 unit; for an exact copy, use
`saveNavMesh` and `loadNavMesh`, which use JSON.

## Options

All of these are optional, and are passed to `generateNavMeshAsync` or `generateNavMesh`:

```ts
generateNavMeshAsync({ origin: { x: 0, y: 0, z: 0 }, settings: { jumpHeight: 58 } })
```

| Option | Default | What it does |
| --- | --- | --- |
| `origin` | T spawn | Position, or list of positions, to start from. Only places that can be reached from there are covered. |
| `useSpawnPoint` | `true` without an `origin` | Also start from the spawn point. |
| `ladders` | `[]` | Ladders in the map, as `{ mins, maxs, facing? }` world bounds. They can't be detected, so copy them from Hammer. `facing` is the `NavDirection` the climbable side faces, by default away from the nearest wall. |
| `blockers` | `[]` | Places to keep the mesh out of. See [Blockers](#blockers). |
| `ignoreEntities` | `[]` | Entities to treat as if they aren't there. Players are always ignored. |
| `walkableClassnames` | doors and breakables | Classnames of entities that can be walked through. |
| `log` | `false` | `true` to log progress to the console, or a function to receive the messages. |
| `world` | the current map | A custom `NavWorld` to generate against. |
| `msPerTick` | `8` | Milliseconds of work per server tick. `generateNavMeshAsync` only. |
| `onProgress` | none | Function called every tick with the current progress. `generateNavMeshAsync` only. |
| `settings` | see below | Fine tuning for the generator. |

### Blockers

`blockers` is a list of boxes and triangular faces, in world positions, in any combination:

```ts
generateNavMeshAsync({
    blockers: [
        { mins: { x: 0, y: 0, z: 0 }, maxs: { x: 128, y: 64, z: 128 } }, // a box
        [{ x: 0, y: 0, z: 0 }, { x: 256, y: 0, z: 0 }, { x: 0, y: 256, z: 128 }] // the three corners of a face
    ]
})
```

There are no areas anywhere a player would touch a blocker, and no connections through one. A face blocks from both sides,
and can also be laid flat on the floor to block the ground it covers. Use two faces to make a rectangle.

Only places that can be reached are covered, so blocking the only way into a room leaves out the whole room.

### Settings

These go inside `settings`:

| Setting | Default | What it does |
| --- | --- | --- |
| `jumpHeight` | not set | The highest a jump can climb, in units (at least 18). Setting it also adds areas on surfaces too small for the 25 unit sampling grid, and connects them to everything within a jump. This makes generating slower. When not set, climbs are limited to 58 units and small surfaces are skipped. |
| `slopeLimit` | `0.7` | How flat the ground must be to walk on, from 0 (vertical) to 1 (flat). |
| `slopeTolerance` | `0.1` | How far the ground can differ from an area's slope before the area counts as too steep to walk on. Only affects areas close to `slopeLimit`. |
| `coplanarSlopeLimit` | `0.99` | How closely the slopes of two areas must match for them to be merged, up to 1 (identical). |
| `coplanarSlopeLimitDisplacement` | `0.7` | The same, for areas on displacements. Currently has no effect, as displacements can't be detected. |
| `areaMaxSize` | `50` | Largest size of an area, in steps of 25 units. |
| `displacementTest` | `10000` | How far up to check for a surface above each point, to skip points underneath displacements. `0` turns the check off. |
| `generateFencetops` | `true` | Add areas on top of thin obstacles that can be climbed over. |
| `fixupJumpAreas` | `true` | Remove areas that are too steep to walk on once the areas around them are connected. |
| `generateJumpConnections` | `true` | Connect areas across steep ground, and down drops. |

