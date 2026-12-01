import { type Entity, Instance, type TraceResult } from "cs_script/point_script"
import type { Vector } from "./math.js"
import type { NavTraceFilter, NavTraceResult, NavWorld } from "./world.js"

/** Classnames ignored by "walkable" traces - the doors and breakables `IsEntityWalkable` lets players through. */
export const DEFAULT_WALKABLE_CLASSNAMES: readonly string[] = ["func_door", "func_door_rotating", "prop_door_rotating", "func_breakable", "func_breakable_surf"]

/** Source's `DIST_EPSILON`: traces stop this far short of the surface they hit. */
const DIST_EPSILON = 0.03125

export interface Cs2WorldOptions {
    /** Entities every trace ignores (players are always ignored). */
    ignoreEntities?: Entity[]
    /**
     * Classnames of entities that "walkable" traces ignore, like Valve's `CTraceFilterWalkableEntities`.
     * Defaults to doors and breakables (`DEFAULT_WALKABLE_CLASSNAMES`).
     */
    walkableClassnames?: readonly string[]
    /**
     * How far a trace that hits something is pulled back from the surface, along the surface normal.
     * Source traces stop `DIST_EPSILON` (1/32 unit) short of what they hit, so Valve's sampled node heights sit
     * 1/32 above the floor; this reproduces that. Set to 0 to use cs_script's trace results untouched.
     */
    surfaceEpsilon?: number
}

/**
 * A `NavWorld` backed by cs_script's `Instance.TraceBox` / `Instance.TraceLine`.
 * The list of walk-through entities is collected on first use, so create a fresh world per generation.
 */
export const createCs2World = (options: Cs2WorldOptions = {}): NavWorld => {
    const epsilon = options.surfaceEpsilon ?? DIST_EPSILON
    const solidIgnore: Entity[] = [...(options.ignoreEntities ?? [])]
    let walkableIgnore: Entity[] | undefined

    const ignoreFor = (filter: NavTraceFilter): Entity[] => {
        if (filter === "solid") return solidIgnore
        if (!walkableIgnore) {
            walkableIgnore = [...solidIgnore]
            for (const classname of options.walkableClassnames ?? DEFAULT_WALKABLE_CLASSNAMES) {
                walkableIgnore.push(...Instance.FindEntitiesByClass(classname))
            }
        }
        return walkableIgnore
    }

    const nativeTrace = (start: Vector, end: Vector, mins: Vector | undefined, maxs: Vector | undefined, ignore: Entity[]): TraceResult => {
        const base = ignore.length > 0 ? { start, end, ignorePlayers: true, ignoreEntity: ignore } : { start, end, ignorePlayers: true }
        return mins && maxs ? Instance.TraceBox({ ...base, mins, maxs }) : Instance.TraceLine(base)
    }

    const trace = (start: Vector, end: Vector, mins: Vector | undefined, maxs: Vector | undefined, filter: NavTraceFilter): NavTraceResult => {
        const ignore = ignoreFor(filter)
        const s = { x: start.x, y: start.y, z: start.z }
        const e = { x: end.x, y: end.y, z: end.z }
        const result = nativeTrace(s, e, mins, maxs, ignore)

        const dx = e.x - s.x
        const dy = e.y - s.y
        const dz = e.z - s.z
        const length = Math.sqrt(dx * dx + dy * dy + dz * dz)

        if (result.startedInSolid) {
            // Source distinguishes "started in solid" from "never left solid"; cs_script only reports the former,
            // so check the end position too.
            const allSolid = length === 0 || nativeTrace(e, e, mins, maxs, ignore).startedInSolid
            return {
                fraction: allSolid ? 0 : Math.min(Math.max(result.fraction, 0), 1),
                endPos: allSolid ? s : { x: result.end.x, y: result.end.y, z: result.end.z },
                normal: { x: result.normal.x, y: result.normal.y, z: result.normal.z },
                startSolid: true,
                allSolid
            }
        }

        if (!result.didHit || result.fraction >= 1) {
            return { fraction: 1, endPos: e, normal: { x: 0, y: 0, z: 0 }, startSolid: false, allSolid: false }
        }

        const normal = { x: result.normal.x, y: result.normal.y, z: result.normal.z }
        let fraction = Math.max(result.fraction, 0)
        if (epsilon > 0 && length > 0) {
            // stop DIST_EPSILON short of the hit plane
            const approach = -(dx * normal.x + dy * normal.y + dz * normal.z) / length
            if (approach > 1e-6) {
                const pullBack = Math.min(epsilon / approach, fraction * length)
                fraction -= pullBack / length
            }
        }

        return {
            fraction,
            endPos: { x: s.x + dx * fraction, y: s.y + dy * fraction, z: s.z + dz * fraction },
            normal,
            startSolid: false,
            allSolid: false
        }
    }

    return {
        traceHull: (start, end, mins, maxs, filter) => trace(start, end, mins, maxs, filter),
        traceLine: (start, end, filter) => trace(start, end, undefined, undefined, filter)
    }
}
