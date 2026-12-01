/**
 * A tiny Source-style collision world for tests: convex brushes traced the way the Source engine's
 * CM_ClipBoxToBrush does, including stopping DIST_EPSILON short of surfaces.
 */
import type { NavTraceFilter, NavTraceResult, NavWorld, Vector } from "../src/index.js"

export const DIST_EPSILON = 0.03125

interface Plane {
    normal: Vector
    dist: number
}

export interface Brush {
    planes: Plane[]
    /** Doors/breakables: ignored by "walkable" traces. */
    walkThrough?: boolean
}

const dot = (a: Vector, b: Vector): number => a.x * b.x + a.y * b.y + a.z * b.z

const axialPlanes = (mins: Vector, maxs: Vector): Plane[] => [
    { normal: { x: 1, y: 0, z: 0 }, dist: maxs.x },
    { normal: { x: -1, y: 0, z: 0 }, dist: -mins.x },
    { normal: { x: 0, y: 1, z: 0 }, dist: maxs.y },
    { normal: { x: 0, y: -1, z: 0 }, dist: -mins.y },
    { normal: { x: 0, y: 0, z: 1 }, dist: maxs.z },
    { normal: { x: 0, y: 0, z: -1 }, dist: -mins.z }
]

/** An axis aligned solid box. */
export const box = (mins: Vector, maxs: Vector, options: { walkThrough?: boolean } = {}): Brush => ({
    planes: axialPlanes(mins, maxs),
    walkThrough: options.walkThrough
})

/** A wedge filling mins..maxs whose top surface rises from mins.z to maxs.z towards `up` (+x or +y). */
export const ramp = (mins: Vector, maxs: Vector, up: "+x" | "+y"): Brush => {
    const rise = maxs.z - mins.z
    const run = up === "+x" ? maxs.x - mins.x : maxs.y - mins.y
    const length = Math.sqrt(rise * rise + run * run)
    const normal = up === "+x" ? { x: -rise / length, y: 0, z: run / length } : { x: 0, y: -rise / length, z: run / length }
    const low = up === "+x" ? { x: mins.x, y: 0, z: mins.z } : { x: 0, y: mins.y, z: mins.z }
    // the axial planes act as bevels for box traces, like the BSP compiler adds
    return { planes: [...axialPlanes(mins, maxs), { normal, dist: dot(normal, low) }] }
}

/** Trace a box through brushes. `epsilon` 0 gives exact contact results (like cs_script traces). */
export const traceBrushes = (
    brushes: readonly Brush[],
    start: Vector,
    end: Vector,
    mins: Vector,
    maxs: Vector,
    filter: NavTraceFilter,
    epsilon: number
): NavTraceResult => {
    let fraction = 1
    let normal: Vector = { x: 0, y: 0, z: 0 }
    let startSolid = false
    let allSolid = false

    for (const brush of brushes) {
        if (filter === "walkable" && brush.walkThrough) continue

        let enterFrac = -1
        let leaveFrac = 1
        let clipPlane: Plane | undefined
        let getOut = false
        let startOut = false
        let missed = false

        for (const plane of brush.planes) {
            const n = plane.normal
            const ofs = { x: n.x < 0 ? maxs.x : mins.x, y: n.y < 0 ? maxs.y : mins.y, z: n.z < 0 ? maxs.z : mins.z }
            const dist = plane.dist - dot(ofs, n)
            const d1 = dot(start, n) - dist
            const d2 = dot(end, n) - dist

            if (d2 > 0) getOut = true
            if (d1 > 0) startOut = true

            // completely in front of this face - no intersection with the brush
            if (d1 > 0 && (d2 >= epsilon || d2 >= d1)) {
                missed = true
                break
            }

            // doesn't cross this plane
            if (d1 <= 0 && d2 <= 0) continue

            if (d1 > d2) {
                const f = Math.max(0, (d1 - epsilon) / (d1 - d2))
                if (f > enterFrac) {
                    enterFrac = f
                    clipPlane = plane
                }
            } else {
                const f = Math.min(1, (d1 + epsilon) / (d1 - d2))
                if (f < leaveFrac) leaveFrac = f
            }
        }

        if (missed) continue

        if (!startOut) {
            startSolid = true
            if (!getOut) {
                allSolid = true
                fraction = 0
            }
            continue
        }

        if (enterFrac < leaveFrac && enterFrac > -1 && enterFrac < fraction && clipPlane) {
            fraction = Math.max(enterFrac, 0)
            normal = { ...clipPlane.normal }
        }
    }

    const endPos =
        fraction === 1
            ? { ...end }
            : { x: start.x + (end.x - start.x) * fraction, y: start.y + (end.y - start.y) * fraction, z: start.z + (end.z - start.z) * fraction }
    return { fraction, endPos, normal, startSolid, allSolid }
}

const ZERO = { x: 0, y: 0, z: 0 }

/** A NavWorld with Source trace semantics. */
export class BrushWorld implements NavWorld {
    traceCount = 0
    readonly brushes: Brush[]

    constructor(brushes: Brush[]) {
        this.brushes = brushes
    }

    traceHull(start: Vector, end: Vector, mins: Vector, maxs: Vector, filter: NavTraceFilter): NavTraceResult {
        this.traceCount++
        return traceBrushes(this.brushes, start, end, mins, maxs, filter, DIST_EPSILON)
    }

    traceLine(start: Vector, end: Vector, filter: NavTraceFilter): NavTraceResult {
        return this.traceHull(start, end, ZERO, ZERO, filter)
    }
}

/** A flat square floor with its top at z = 0. */
export const floor = (halfSize: number, z = 0): Brush => box({ x: -halfSize, y: -halfSize, z: z - 64 }, { x: halfSize, y: halfSize, z })
