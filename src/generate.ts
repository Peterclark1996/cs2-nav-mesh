import { type Entity, Instance } from "cs_script/point_script"
import type { NavDirType } from "./constants.js"
import { createCs2World } from "./cs2-world.js"
import type { NavBlocker } from "./generate/blockers.js"
import { type NavGenerationPhase, type NavGenerationSettings, NavMeshGenerator } from "./generate/generator.js"
import type { Vector } from "./math.js"
import { NavMesh } from "./mesh.js"
import { type NavMeshJSON, parseNavMeshJSON, populateNavMesh, serializeNavMesh } from "./serialize.js"
import type { NavWorld } from "./world.js"

/** World bounds of a ladder (the climbable brush). */
export interface NavLadderBounds {
    mins: Vector
    maxs: Vector
    /**
     * The direction the climbable side faces, away from the wall (`NavDirection`: north is -Y, east is +X).
     * Found by tracing for the wall by default; set it for freestanding ladders or ones with walls on both sides.
     */
    facing?: NavDirType
}

export interface GenerateNavMeshOptions {
    /**
     * Where to start sampling the map - one position or several (like Valve's `nav_mark_walkable`). Each is snapped to
     * the 25 unit sampling grid and dropped to the ground below it.
     * Defaults to the first `info_player_terrorist` (then `info_player_counterterrorist`, then `info_player_start`),
     * which is what Valve's `nav_generate` seeds from in Counter-Strike.
     */
    origin?: Vector | readonly Vector[]
    /**
     * Also seed from the spawn point after the given origins, as Valve's `nav_generate` does after `nav_mark_walkable`.
     * Defaults to true when no `origin` is given, false otherwise.
     */
    useSpawnPoint?: boolean
    /** Ladders in the map. cs_script can't read brush bounds, so pass them in (e.g. from Hammer). */
    ladders?: readonly NavLadderBounds[]
    /**
     * Boxes (`{ mins, maxs }`) and triangular faces (`[a, b, c]`) to keep the mesh out of, in any combination. No area
     * is made where a player would touch one, and no connection goes through one.
     */
    blockers?: readonly NavBlocker[]
    /** Generation console variables (`nav_slope_limit`, `nav_area_max_size`, ...). Valve's defaults otherwise. */
    settings?: Partial<NavGenerationSettings>
    /** Entities to ignore in every trace (players are always ignored). */
    ignoreEntities?: Entity[]
    /** Classnames that "walkable" traces pass through - doors and breakables by default. */
    walkableClassnames?: readonly string[]
    /** Log each phase, and progress every second, to the console (`true`) or to your own function. */
    log?: boolean | ((message: string) => void)
    /** Generate against a custom world instead of cs_script traces. */
    world?: NavWorld
}

export interface NavGenerationProgress {
    phase: NavGenerationPhase
    /** Sample nodes created so far. */
    nodes: number
    /** Areas created so far. */
    areas: number
    /** Milliseconds since generation started. */
    elapsedMs: number
}

export interface GenerateNavMeshAsyncOptions extends GenerateNavMeshOptions {
    /** Milliseconds of generation work per server tick. Default 8. */
    msPerTick?: number
    /** Called once per tick while generating. */
    onProgress?: (progress: NavGenerationProgress) => void
}

export interface LoadNavMeshOptions {
    /** World used by queries that trace. Defaults to cs_script traces. */
    world?: NavWorld
}

const SPAWN_CLASSNAMES = ["info_player_terrorist", "info_player_counterterrorist", "info_player_start"] as const

/** Milliseconds between progress messages while generating. */
const PROGRESS_LOG_INTERVAL = 1000

const isVector = (value: Vector | readonly Vector[]): value is Vector => !Array.isArray(value)

const resolveLog = (log: GenerateNavMeshOptions["log"]): ((message: string) => void) => {
    if (typeof log === "function") return log
    if (log) return message => Instance.Msg(`[cs2-nav-mesh] ${message}`)
    return () => {}
}

const findSpawnPoint = (): Vector | undefined => {
    for (const classname of SPAWN_CLASSNAMES) {
        const spawn = Instance.FindEntityByClass(classname)
        if (spawn?.IsValid()) return spawn.GetAbsOrigin()
    }
    return undefined
}

const createGenerator = (options: GenerateNavMeshOptions): { generator: NavMeshGenerator; world: NavWorld; log: (message: string) => void } => {
    const log = resolveLog(options.log)
    const world = options.world ?? createCs2World({ ignoreEntities: options.ignoreEntities, walkableClassnames: options.walkableClassnames })
    const generator = new NavMeshGenerator(new NavMesh({ world }), world, options.settings, log, options.blockers)

    const origins = options.origin === undefined ? [] : isVector(options.origin) ? [options.origin] : options.origin
    for (const origin of origins) {
        if (!generator.addWalkableSeed(origin)) log(`No walkable ground below origin (${origin.x}, ${origin.y}, ${origin.z}), ignoring it.`)
    }

    for (const ladder of options.ladders ?? []) generator.addLadder(ladder.mins, ladder.maxs, ladder.facing)

    if (options.useSpawnPoint ?? origins.length === 0) {
        const spawn = findSpawnPoint()
        if (spawn) generator.addWalkableSeed(spawn)
        else if (origins.length === 0) log("No origin given and no spawn point found.")
    }

    return { generator, world, log }
}

const getProgress = (generator: NavMeshGenerator, startedAt: number): NavGenerationProgress => ({
    phase: generator.phase,
    nodes: generator.nodeCount,
    areas: generator.mesh.areas.length,
    elapsedMs: Date.now() - startedAt
})

/** Run the generator, logging its progress every second. */
function* runWithProgressLog(generator: NavMeshGenerator, log: (message: string) => void, startedAt: number): Generator<void, void, void> {
    let nextLogAt = startedAt + PROGRESS_LOG_INTERVAL
    for (const _ of generator.run()) {
        const now = Date.now()
        if (now >= nextLogAt) {
            const { phase, nodes, areas, elapsedMs } = getProgress(generator, startedAt)
            log(`${Math.floor(elapsedMs / 1000)}s: ${phase} - ${nodes} nodes, ${areas} areas`)
            nextLogAt = now + PROGRESS_LOG_INTERVAL
        }
        yield
    }
}

/** The generated mesh as Valve would have it after saving and reloading the `.nav` file. */
const finish = (generator: NavMeshGenerator, world: NavWorld): NavMesh => {
    const mesh = new NavMesh({ world })
    populateNavMesh(mesh, serializeNavMesh(generator.mesh))
    return mesh
}

/**
 * Generate a navigation mesh in one go. This blocks the server until it is done, which can take a while on a big
 * map - use `generateNavMeshAsync` to spread the work over several ticks instead.
 */
export const generateNavMesh = (options: GenerateNavMeshOptions = {}): NavMesh => {
    const { generator, world, log } = createGenerator(options)
    const steps = runWithProgressLog(generator, log, Date.now())
    while (!steps.next().done) {
        // run to completion
    }
    return finish(generator, world)
}

/**
 * Generate a navigation mesh over several server ticks, doing `msPerTick` milliseconds of work each tick, so the
 * server keeps running while it generates.
 */
export const generateNavMeshAsync = async (options: GenerateNavMeshAsyncOptions = {}): Promise<NavMesh> => {
    const { generator, world, log } = createGenerator(options)
    const budget = Math.max(options.msPerTick ?? 8, 1)
    const startedAt = Date.now()
    const steps = runWithProgressLog(generator, log, startedAt)

    let deadline = Date.now() + budget
    while (!steps.next().done) {
        if (Date.now() < deadline) continue
        options.onProgress?.(getProgress(generator, startedAt))
        await Instance.Delay(1 / 64)
        deadline = Date.now() + budget
    }
    return finish(generator, world)
}

/** Load a mesh saved with `saveNavMesh` (or `mesh.toJSON()`). Accepts the JSON string or the parsed object. */
export const loadNavMesh = (json: string | NavMeshJSON, options: LoadNavMeshOptions = {}): NavMesh => {
    const mesh = new NavMesh({ world: options.world })
    populateNavMesh(mesh, parseNavMeshJSON(json))
    return mesh
}

/** Save a mesh as a JSON string. Load it again with `loadNavMesh`. */
export const saveNavMesh = (mesh: NavMesh): string => JSON.stringify(mesh.toJSON())
