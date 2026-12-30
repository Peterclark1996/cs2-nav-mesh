/**
 * Nav blockers: volumes and faces the generated mesh has to stay out of. Not part of Valve's generator.
 *
 * They are solid to every trace the generator does, so nothing can move or jump through them, but unlike map geometry
 * nothing can stand on or step over them either: ground that touches a blocker is left out altogether.
 */
import { GenerationStepSize, NavTraceMaxs, NavTraceMins } from "../constants.js"
import { type Vector, vcross, vdot, vec, vsub } from "../math.js"
import type { NavTraceResult, NavWorld } from "../world.js"

/** An axis aligned box, in world space. */
export interface NavBlockerBox {
    mins: Vector
    maxs: Vector
}

/** A triangular face, as its three corners in world space. The order doesn't matter, it blocks from both sides. */
export type NavBlockerFace = readonly [Vector, Vector, Vector]

export type NavBlocker = NavBlockerBox | NavBlockerFace

/** How far below the ground to look for blockers, to catch ones lying flat on it even where it is slightly uneven. */
const GROUND_TOLERANCE = 4
/** Like Source's `DIST_EPSILON`: traces stop this far short of a blocker. */
const DIST_EPSILON = 0.03125

/** Size of the grid cells blockers are looked up in. */
const CELL_SIZE = 128
const MAX_CELLS_PER_SHAPE = 1024
/** Far more cells than a map is wide, so that every cell gets its own key. */
const CELL_KEY_STRIDE = 1 << 20

const MOVE_MINS = vec(NavTraceMins.x, NavTraceMins.y, NavTraceMins.z - GROUND_TOLERANCE)
const UNIT_AXES: readonly Vector[] = [vec(1, 0, 0), vec(0, 1, 0), vec(0, 0, 1)]
const ZERO = vec(0, 0, 0)

/** The range a shape covers along an axis. */
interface AxisRange {
    axis: Vector
    min: number
    max: number
}

/** A convex shape, with every axis that could separate it from an axis aligned box. */
interface Shape {
    points: readonly Vector[]
    edges: readonly Vector[]
    ranges: readonly AxisRange[]
}

const createShape = (points: readonly Vector[], edges: readonly Vector[]): Shape => {
    const faceNormals = edges.flatMap((edge, i) => edges.slice(i + 1).map(other => vcross(edge, other)))
    const edgeNormals = edges.flatMap(edge => UNIT_AXES.map(axis => vcross(axis, edge)))
    // anything with less than two components is either empty or the same as one of the unit axes
    const slanted = [...faceNormals, ...edgeNormals].filter(({ x, y, z }) => Number(x !== 0) + Number(y !== 0) + Number(z !== 0) > 1)
    const ranges = [...UNIT_AXES, ...slanted].map(axis => {
        const distances = points.map(point => vdot(point, axis))
        return { axis, min: Math.min(...distances), max: Math.max(...distances) }
    })
    return { points, edges, ranges }
}

const isFace = (blocker: NavBlocker): blocker is NavBlockerFace => Array.isArray(blocker)

const toShape = (blocker: NavBlocker): Shape => {
    if (isFace(blocker)) {
        const [a, b, c] = blocker
        return createShape([a, b, c], [vsub(b, a), vsub(c, b), vsub(a, c)])
    }
    const { mins, maxs } = blocker
    const points = [mins.x, maxs.x].flatMap(x => [mins.y, maxs.y].flatMap(y => [mins.z, maxs.z].map(z => vec(x, y, z))))
    return createShape(points, UNIT_AXES)
}

/**
 * Sweep a box along a line into a shape, with the separating axis test. Returns the fraction of the way along that it
 * hits, which is negative if it starts inside the shape, or undefined if it misses.
 */
const sweep = ({ ranges }: Shape, start: Vector, end: Vector, mins: Vector, maxs: Vector): number | undefined => {
    let enter = Number.NEGATIVE_INFINITY
    let exit = Number.POSITIVE_INFINITY
    for (const { axis, min, max } of ranges) {
        const from = vdot(start, axis)
        const move = vdot(end, axis) - from
        const boxMin =
            from + Math.min(mins.x * axis.x, maxs.x * axis.x) + Math.min(mins.y * axis.y, maxs.y * axis.y) + Math.min(mins.z * axis.z, maxs.z * axis.z)
        const boxMax =
            from + Math.max(mins.x * axis.x, maxs.x * axis.x) + Math.max(mins.y * axis.y, maxs.y * axis.y) + Math.max(mins.z * axis.z, maxs.z * axis.z)
        if (move === 0) {
            if (boxMax <= min || boxMin >= max) return undefined
            continue
        }
        const a = (min - boxMax) / move
        const b = (max - boxMin) / move
        enter = Math.max(enter, Math.min(a, b))
        exit = Math.min(exit, Math.max(a, b))
        if (enter > exit || enter >= 1 || exit <= 0) return undefined
    }
    return enter
}

/** Finds the shapes near a position, using a grid seen from above. */
class ShapeGrid {
    private readonly cells = new Map<number, Shape[]>()
    /** Shapes that cover too much of the grid to be worth adding to it. */
    private readonly large: Shape[] = []

    constructor(shapes: readonly Shape[]) {
        for (const shape of shapes) {
            const [x, y] = shape.ranges
            if (!x || !y) continue
            const cellCount = (toCell(x.max) - toCell(x.min) + 1) * (toCell(y.max) - toCell(y.min) + 1)
            if (cellCount > MAX_CELLS_PER_SHAPE) {
                this.large.push(shape)
                continue
            }
            forEachCell(x.min, x.max, y.min, y.max, key => {
                const cell = this.cells.get(key)
                if (cell) cell.push(shape)
                else this.cells.set(key, [shape])
            })
        }
    }

    /** Visit every shape that could overlap the given bounds. One that covers several cells can be visited more than once. */
    forEachNear(minX: number, maxX: number, minY: number, maxY: number, visit: (shape: Shape) => void): void {
        for (const shape of this.large) visit(shape)
        forEachCell(minX, maxX, minY, maxY, key => {
            const cell = this.cells.get(key)
            if (cell) for (const shape of cell) visit(shape)
        })
    }
}

const toCell = (position: number): number => Math.floor(position / CELL_SIZE)

const forEachCell = (minX: number, maxX: number, minY: number, maxY: number, visit: (key: number) => void): void => {
    const lastX = toCell(maxX)
    const lastY = toCell(maxY)
    for (let x = toCell(minX); x <= lastX; ++x) {
        for (let y = toCell(minY); y <= lastY; ++y) visit(x * CELL_KEY_STRIDE + y)
    }
}

export class NavBlockerSet {
    private readonly isEmpty: boolean
    private readonly grid: ShapeGrid

    constructor(blockers: readonly NavBlocker[]) {
        this.isEmpty = blockers.length === 0
        this.grid = new ShapeGrid(blockers.map(toShape))
    }

    /** Is there a blocker in the way of a player moving from one point on the ground to another? */
    isMoveBlocked(from: Vector, to: Vector): boolean {
        // follow the ground up slopes, but go straight up and down ledges and ladders
        if (Math.abs(to.z - from.z) <= GenerationStepSize) return this.isLineBlocked(from, to)
        const top = Math.max(from.z, to.z)
        const aboveFrom = vec(from.x, from.y, top)
        const aboveTo = vec(to.x, to.y, top)
        return this.isLineBlocked(from, aboveFrom) || this.isLineBlocked(aboveFrom, aboveTo) || this.isLineBlocked(aboveTo, to)
    }

    /** Would a player standing at this point on the ground touch a blocker? */
    isPositionBlocked(pos: Vector): boolean {
        return this.isLineBlocked(pos, pos)
    }

    /** Would a player touch a blocker anywhere on the ground between these corners of an axis aligned rectangle? */
    isGroundBlocked(nw: Vector, ne: Vector, se: Vector, sw: Vector): boolean {
        if (this.isEmpty) return false

        const center = vec((nw.x + se.x) / 2, (nw.y + se.y) / 2, (nw.z + ne.z + se.z + sw.z) / 4)
        const halfX = (se.x - nw.x) / 2
        const halfY = (se.y - nw.y) / 2
        const slopeX = (ne.z - nw.z + se.z - sw.z) / (4 * halfX)
        const slopeY = (sw.z - nw.z + se.z - ne.z) / (4 * halfY)
        /** how far the corners are from being on a plane */
        const twist = Math.abs(nw.z - ne.z + se.z - sw.z) / 4

        const mins = vec(MOVE_MINS.x - halfX, MOVE_MINS.y - halfY, MOVE_MINS.z - twist)
        const maxs = vec(NavTraceMaxs.x + halfX, NavTraceMaxs.y + halfY, NavTraceMaxs.z + twist)

        // skew everything so that the ground is level, which turns the space above it into a box
        const level = (v: Vector): Vector => vec(v.x, v.y, v.z - v.x * slopeX - v.y * slopeY)
        const levelCenter = level(center)

        const west = center.x + mins.x
        const east = center.x + maxs.x
        const north = center.y + mins.y
        const south = center.y + maxs.y
        let isBlocked = false
        this.grid.forEachNear(west, east, north, south, shape => {
            if (isBlocked) return
            const [x, y] = shape.ranges
            if (!x || x.max <= west || x.min >= east) return
            if (!y || y.max <= north || y.min >= south) return
            const levelShape = slopeX === 0 && slopeY === 0 ? shape : createShape(shape.points.map(level), shape.edges.map(level))
            isBlocked = sweep(levelShape, levelCenter, levelCenter, mins, maxs) !== undefined
        })
        return isBlocked
    }

    /** The given world with the blockers added to it, as something solid that is too steep to stand on. */
    addToWorld(world: NavWorld): NavWorld {
        if (this.isEmpty) return world

        const trace = (start: Vector, end: Vector, mins: Vector, maxs: Vector, traceWorld: () => NavTraceResult): NavTraceResult => {
            const hit = this.sweepNear(start, end, mins, maxs)
            if (hit !== undefined && hit < 0) return { fraction: 0, endPos: { ...start }, normal: { ...ZERO }, startSolid: true, allSolid: true }

            const result = traceWorld()
            if (hit === undefined || result.fraction <= hit) return result

            const move = vsub(end, start)
            const fraction = Math.max(hit - DIST_EPSILON / Math.sqrt(vdot(move, move)), 0)
            const endPos = vec(start.x + move.x * fraction, start.y + move.y * fraction, start.z + move.z * fraction)
            return { fraction, endPos, normal: { ...ZERO }, startSolid: result.startSolid, allSolid: false }
        }

        return {
            traceHull: (start, end, mins, maxs, filter) => trace(start, end, mins, maxs, () => world.traceHull(start, end, mins, maxs, filter)),
            traceLine: (start, end, filter) => trace(start, end, ZERO, ZERO, () => world.traceLine(start, end, filter))
        }
    }

    private isLineBlocked(from: Vector, to: Vector): boolean {
        return this.sweepNear(from, to, MOVE_MINS, NavTraceMaxs) !== undefined
    }

    /** Sweep a box into the blockers along its way, returning how far along it first hits one (see `sweep`). */
    private sweepNear(start: Vector, end: Vector, mins: Vector, maxs: Vector): number | undefined {
        if (this.isEmpty) return undefined

        let first: number | undefined
        this.grid.forEachNear(
            Math.min(start.x, end.x) + mins.x,
            Math.max(start.x, end.x) + maxs.x,
            Math.min(start.y, end.y) + mins.y,
            Math.max(start.y, end.y) + maxs.y,
            shape => {
                const hit = sweep(shape, start, end, mins, maxs)
                if (hit !== undefined && (first === undefined || hit < first)) first = hit
            }
        )
        return first
    }
}
