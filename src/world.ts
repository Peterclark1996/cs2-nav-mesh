import type { Vector } from "./math.js"

/**
 * Which entities a trace collides with, mirroring the trace filters Valve's generator uses.
 *
 * - `"walkable"`: `CTraceFilterWalkableEntities( WALK_THRU_EVERYTHING )` - ignores players and anything a
 *   player can walk through or open (doors, breakables).
 * - `"solid"`: a plain world trace that only ignores players.
 */
export type NavTraceFilter = "walkable" | "solid"

/** The result of a trace, with Source engine semantics. */
export interface NavTraceResult {
    /** 0..1 fraction of the way from start to end that the trace travelled. */
    fraction: number
    /** Where the trace stopped. Exactly `end` when `fraction` is 1. */
    endPos: Vector
    /** Normal of the surface that was hit (zero vector if nothing was hit). */
    normal: Vector
    /** The trace started inside something solid. */
    startSolid: boolean
    /** The trace never left solid. */
    allSolid: boolean
}

/**
 * The world queries the generator needs. The default implementation (`createCs2World`) uses cs_script's
 * `Instance.TraceBox` / `Instance.TraceLine`; pass your own to generate against something else (tests, a
 * different collision representation...).
 */
export interface NavWorld {
    /** Sweep the axis aligned box `mins..maxs` (relative to the swept origin) from `start` to `end`. */
    traceHull(start: Vector, end: Vector, mins: Vector, maxs: Vector, filter: NavTraceFilter): NavTraceResult
    /** Trace a single point from `start` to `end`. */
    traceLine(start: Vector, end: Vector, filter: NavTraceFilter): NavTraceResult
}
