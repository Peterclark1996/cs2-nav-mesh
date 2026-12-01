/** A minimal stand-in for cs_script's `Instance`, installed by tests/setup.ts. */
import type { Vector } from "../src/index.js"
import { type Brush, traceBrushes } from "./brush-world.js"

interface FakeTraceConfig {
    start: Vector
    end: Vector
    mins?: Vector
    maxs?: Vector
    ignoreEntity?: unknown
    ignorePlayers?: boolean
}

export const recorded = {
    lines: [] as { start: Vector; end: Vector; duration?: number }[],
    spheres: [] as { center: Vector; radius: number }[],
    messages: [] as string[],
    traces: [] as FakeTraceConfig[]
}

export const fakeWorld = {
    /** Brushes the fake TraceBox / TraceLine collide with, with exact-contact (cs_script-like) results. */
    brushes: [] as Brush[],
    spawn: undefined as Vector | undefined,
    players: [] as Vector[]
}

export const resetFake = (): void => {
    recorded.lines.length = 0
    recorded.spheres.length = 0
    recorded.messages.length = 0
    recorded.traces.length = 0
    fakeWorld.brushes = []
    fakeWorld.spawn = undefined
    fakeWorld.players = []
}

const zero = { x: 0, y: 0, z: 0 }

const trace = (config: FakeTraceConfig) => {
    recorded.traces.push(config)
    const result = traceBrushes(fakeWorld.brushes, config.start, config.end, config.mins ?? zero, config.maxs ?? zero, "solid", 0)
    return {
        fraction: result.fraction,
        end: result.endPos,
        didHit: result.fraction < 1 || result.startSolid,
        startedInSolid: result.startSolid,
        normal: result.normal
    }
}

const fakeEntity = (origin: Vector) => ({
    IsValid: () => true,
    GetAbsOrigin: () => ({ ...origin })
})

export const fakeInstance = {
    Msg: (text: unknown) => {
        recorded.messages.push(String(text))
    },
    DebugLine: (config: { start: Vector; end: Vector; duration?: number }) => {
        recorded.lines.push(config)
    },
    DebugSphere: (config: { center: Vector; radius: number }) => {
        recorded.spheres.push(config)
    },
    Delay: (_seconds: number) => new Promise<void>(resolve => setTimeout(resolve, 0)),
    FindEntityByClass: (classname: string) => (classname === "info_player_terrorist" && fakeWorld.spawn ? fakeEntity(fakeWorld.spawn) : undefined),
    FindEntitiesByClass: (_classname: string) => [],
    GetAllPlayerControllers: () => fakeWorld.players.map(position => ({ GetPlayerPawn: () => fakeEntity(position) })),
    TraceBox: trace,
    TraceLine: trace
}
