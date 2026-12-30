/**
 * Jump support beyond Valve's generator, only used when the `jumpHeight` setting is given.
 *
 * Valve's generator can only make an area where a whole 25x25 unit cell fits, so it never covers smaller surfaces, or
 * finds routes that need them. This looks for those small "perches" between the sample points, gives them areas, and
 * connects them to everything within a jump.
 */
import type { NavArea } from "../area.js"
import {
    DeathDrop,
    EAST,
    GenerationStepSize,
    HalfHumanWidth,
    HumanCrouchHeight,
    HumanHeight,
    NavAttribute,
    type NavDirType,
    NavTraceMaxs,
    NavTraceMins,
    NORTH,
    OppositeDirection,
    SnapToGrid,
    SOUTH,
    StepHeight,
    WEST
} from "../constants.js"
import { type Vector, vcopy, vec } from "../math.js"
import type { NavMesh } from "../mesh.js"
import type { NavWorld } from "../world.js"
import type { NavBlockerSet } from "./blockers.js"
import type { NavNode, NavNodeSet } from "./node.js"

/** Spacing of the points tested for perches. */
const PROBE_STEP = GenerationStepSize / 2
/** How far around a perch to look for somewhere else to jump to. */
const PROBE_RANGE = GenerationStepSize * 2
/** Furthest apart two areas can be to jump between them (the limit Valve uses to connect across jump areas). */
const MAX_JUMP_GAP = GenerationStepSize * 3
/** Resolution perches are measured at. */
const MEASURE_STEP = 4
/** How far the surface may stray from flat within a perch. */
const SURFACE_TOLERANCE = 4
const MIN_PERCH_SIZE = 8
const MAX_PERCH_HALF_SIZE = GenerationStepSize
/** Fractions of the jump height to try, to fit jumps under low ceilings. */
const JUMP_FRACTIONS = [1, 0.75, 0.5, 0.25] as const

const NEARBY_OFFSETS = [-1, 0, 1].flatMap(x => [-1, 0, 1].map(y => ({ x: x * PROBE_STEP, y: y * PROBE_STEP }))).filter(({ x, y }) => x !== 0 || y !== 0)
const PERCH_OFFSETS = [-4, -3, -2, -1, 0, 1, 2, 3, 4]
    .flatMap(x => [-4, -3, -2, -1, 0, 1, 2, 3, 4].map(y => ({ x: x * PROBE_STEP, y: y * PROBE_STEP })))
    .filter(({ x, y }) => (x !== 0 || y !== 0) && Math.max(Math.abs(x), Math.abs(y)) <= PROBE_RANGE)

interface Spot {
    pos: Vector
    normal: Vector
}

const isLevel = (a: Vector, b: Vector): boolean => Math.abs(a.z - b.z) <= StepHeight

export class JumpBuilder {
    private readonly mesh: NavMesh
    private readonly world: NavWorld
    private readonly blockers: NavBlockerSet
    private readonly nodes: NavNodeSet
    private readonly jumpHeight: number
    private readonly slopeLimit: number

    /** Places to stand that are not part of the ground the regular areas cover. */
    private readonly spots: Spot[] = []
    private readonly spotsAtXY = new Map<string, Spot[]>()
    private readonly probed = new Set<string>()
    /** Grid positions next to a spot that still have to be sampled from. */
    private readonly pendingSeeds: Spot[] = []
    private nodeCursor = 0
    private spotCursor = 0

    constructor(mesh: NavMesh, world: NavWorld, blockers: NavBlockerSet, nodes: NavNodeSet, jumpHeight: number, slopeLimit: number) {
        this.mesh = mesh
        this.world = world
        this.blockers = blockers
        this.nodes = nodes
        this.jumpHeight = jumpHeight
        this.slopeLimit = slopeLimit
    }

    // ------------------------------------------------------------------------------------------------
    // Sampling
    // ------------------------------------------------------------------------------------------------

    /**
     * Look for perches around the next node or perch. Returns a new node if sampling should continue from there, null if
     * there is nothing new, or "done" once everything has been searched.
     */
    searchStep(): NavNode | null | "done" {
        for (let seed = this.pendingSeeds.pop(); seed; seed = this.pendingSeeds.pop()) {
            if (this.nodes.getNode(seed.pos) === null) return this.nodes.create(seed.pos, seed.normal, null, false)
        }

        const node = this.nodes.all()[this.nodeCursor]
        if (node) {
            ++this.nodeCursor
            const levelCells = this.countLevelCells(node)
            if (levelCells === 4) return null // open ground
            if (levelCells > 0 || this.isOnSampledGround(node.pos)) this.probe(node.pos, NEARBY_OFFSETS, StepHeight)
            else this.addSpot({ pos: node.pos, normal: node.normal })
            return null
        }

        const spot = this.spots[this.spotCursor]
        if (spot) {
            ++this.spotCursor
            this.probe(spot.pos, PERCH_OFFSETS, -DeathDrop)
            return null
        }

        return "done"
    }

    /** Try to jump to each of the offsets, remembering any new perches. Ignores anything less than `minRise` above `from`. */
    private probe(from: Vector, offsets: readonly { x: number; y: number }[], minRise: number): void {
        for (const offset of offsets) {
            const x = from.x + offset.x
            const y = from.y + offset.y
            const key = `${x},${y},${Math.round(from.z / StepHeight)},${minRise}`
            if (this.probed.has(key)) continue

            const landing = this.jump(from, x, y, from.z + minRise)
            if (!landing) continue
            this.probed.add(key)

            if (this.isOnSampledGround(landing.pos) || !this.findRoom(landing.pos)) continue
            if (this.addSpot(landing)) this.addSeedsAround(landing)
        }
    }

    private addSpot(spot: Spot): boolean {
        const key = `${spot.pos.x},${spot.pos.y}`
        const others = this.spotsAtXY.get(key) ?? []
        if (others.some(other => isLevel(other.pos, spot.pos))) return false
        this.spotsAtXY.set(key, [...others, spot])
        this.spots.push({ pos: vcopy(spot.pos), normal: vcopy(spot.normal) })
        return true
    }

    /** The perch may be the edge of something bigger, so sample any grid positions that can be walked to from it. */
    private addSeedsAround({ pos }: Spot): void {
        const west = Math.floor(pos.x / GenerationStepSize) * GenerationStepSize
        const north = Math.floor(pos.y / GenerationStepSize) * GenerationStepSize
        for (const x of [west, west + GenerationStepSize]) {
            for (const y of [north, north + GenerationStepSize]) {
                const ground = this.walk(pos, x, y)
                if (ground && this.findRoom(ground.pos)) this.pendingSeeds.push(ground)
            }
        }
    }

    /** Is there ground the regular areas can cover here, or right next to here? */
    private isOnSampledGround(pos: Vector): boolean {
        const centerX = SnapToGrid(pos.x)
        const centerY = SnapToGrid(pos.y)
        for (let x = centerX - GenerationStepSize; x <= centerX + GenerationStepSize; x += GenerationStepSize) {
            for (let y = centerY - GenerationStepSize; y <= centerY + GenerationStepSize; y += GenerationStepSize) {
                if (Math.abs(x - pos.x) > GenerationStepSize || Math.abs(y - pos.y) > GenerationStepSize) continue
                const node = this.nodes.getNode(vec(x, y, pos.z))
                if (node && this.countLevelCells(node) > 0 && this.walk(pos, x, y)) return true
            }
        }
        return false
    }

    /** How many of the four cells around a node are flat enough to walk across. */
    private countLevelCells(node: NavNode): number {
        let count = 0
        for (const vertical of [NORTH, SOUTH] as const) {
            for (const horizontal of [EAST, WEST] as const) {
                const a = node.getConnectedNode(vertical)
                const b = node.getConnectedNode(horizontal)
                const corner = a?.getConnectedNode(horizontal)
                if (a && b && corner && isLevel(node.pos, a.pos) && isLevel(node.pos, b.pos) && isLevel(node.pos, corner.pos)) ++count
            }
        }
        return count
    }

    // ------------------------------------------------------------------------------------------------
    // Areas
    // ------------------------------------------------------------------------------------------------

    /** Create an area on every perch, then connect them to whatever can be jumped to or from. */
    *build(): Generator<void, void, void> {
        const perches: NavArea[] = []
        for (const spot of this.spots) {
            const perch = this.buildPerch(spot)
            if (perch) perches.push(perch)
            yield
        }
        for (const perch of perches) {
            this.connectPerch(perch)
            yield
        }
    }

    private buildPerch(spot: Spot): NavArea | null {
        if (this.isCovered(spot.pos)) return null

        // move to the middle of the surface, so the area can grow evenly
        let center = spot
        for (let i = 0; i < 2; ++i) {
            const x = center.pos.x + (this.measure(center, 1, 0) - this.measure(center, -1, 0)) / 2
            center = this.surfaceAt(center, x, center.pos.y) ?? center
            const y = center.pos.y + (this.measure(center, 0, 1) - this.measure(center, 0, -1)) / 2
            center = this.surfaceAt(center, center.pos.x, y) ?? center
        }
        if (this.isCovered(center.pos)) return null

        const room = this.findRoom(center.pos)
        if (!room) return null

        // grow each side in turn until it reaches an edge
        const size = { west: 0, east: 0, north: 0, south: 0 }
        const growing = new Set(["west", "east", "north", "south"] as const)
        while (growing.size > 0) {
            for (const side of [...growing]) {
                const grown = { ...size, [side]: size[side] + MEASURE_STEP }
                if (grown[side] <= MAX_PERCH_HALF_SIZE && this.isSideSupported(center, grown, side)) size[side] = grown[side]
                else growing.delete(side)
            }
        }
        if (size.west + size.east < MIN_PERCH_SIZE || size.north + size.south < MIN_PERCH_SIZE) return null

        const corner = (x: number, y: number): Vector => vec(center.pos.x + x, center.pos.y + y, planeZ(center, center.pos.x + x, center.pos.y + y))
        const nw = corner(-size.west, -size.north)
        const ne = corner(size.east, -size.north)
        const se = corner(size.east, size.south)
        const sw = corner(-size.west, size.south)
        if (this.blockers.isGroundBlocked(nw, ne, se, sw)) return null

        const area = this.mesh.createArea()
        area.build(nw, ne, se, sw)
        area.attributeFlags = NavAttribute.NO_MERGE | NavAttribute.OBSTACLE_TOP | (room === "crouch" ? NavAttribute.CROUCH : 0)
        this.mesh.areaList.push(area)
        this.mesh.addNavArea(area)
        return area
    }

    private isSideSupported(
        center: Spot,
        size: { west: number; east: number; north: number; south: number },
        side: "west" | "east" | "north" | "south"
    ): boolean {
        const isVertical = side === "west" || side === "east"
        const [from, to] = isVertical ? [-size.north, size.south] : [-size.west, size.east]
        const edge = side === "west" || side === "north" ? -size[side] : size[side]
        for (let along = from; along <= to; along += MEASURE_STEP) {
            const x = center.pos.x + (isVertical ? edge : along)
            const y = center.pos.y + (isVertical ? along : edge)
            const surface = this.surfaceAt(center, x, y)
            if (!surface || this.isCovered(surface.pos)) return false
        }
        return true
    }

    /** Distance from the spot to the edge of the surface it is on. */
    private measure(spot: Spot, directionX: number, directionY: number): number {
        let distance = 0
        while (distance < MAX_PERCH_HALF_SIZE) {
            const next = distance + MEASURE_STEP
            if (!this.surfaceAt(spot, spot.pos.x + directionX * next, spot.pos.y + directionY * next)) break
            distance = next
        }
        return distance
    }

    /** The surface at x,y if it is level with the plane of the given spot. */
    private surfaceAt(spot: Spot, x: number, y: number): Spot | null {
        const z = planeZ(spot, x, y)
        return this.drop(vec(x, y, z + SURFACE_TOLERANCE), z - SURFACE_TOLERANCE)
    }

    private isCovered(pos: Vector): boolean {
        return this.mesh.getArea(vec(pos.x, pos.y, pos.z + StepHeight), StepHeight * 2) !== undefined
    }

    // ------------------------------------------------------------------------------------------------
    // Connections
    // ------------------------------------------------------------------------------------------------

    private connectPerch(perch: NavArea): void {
        const { lo, hi } = perch.getExtent()
        const nearby: { area: NavArea; from: Vector; to: Vector; dir: NavDirType; gap: number }[] = []
        this.mesh.forAllAreasOverlappingExtent(
            {
                lo: vec(lo.x - MAX_JUMP_GAP, lo.y - MAX_JUMP_GAP, lo.z - DeathDrop),
                hi: vec(hi.x + MAX_JUMP_GAP, hi.y + MAX_JUMP_GAP, hi.z + this.jumpHeight)
            },
            area => {
                const crossing = area === perch ? null : findCrossing(perch, area)
                if (crossing && crossing.gap <= MAX_JUMP_GAP) nearby.push({ area, ...crossing })
                return true
            }
        )
        nearby.sort((a, b) => a.gap - b.gap)

        const connected: NavArea[] = []
        for (const { area, from, to, dir } of nearby) {
            // no need to jump over somewhere that already leads there
            if (connected.some(other => isCrossedBy(other, from, to))) continue

            const canLeave = this.canJumpBetween(from, to)
            const canEnter = this.canJumpBetween(to, from)
            if (canLeave) perch.connectTo(area, dir)
            if (canEnter) area.connectTo(perch, OppositeDirection(dir))
            if (canLeave || canEnter) connected.push(area)
        }
    }

    private canJumpBetween(from: Vector, to: Vector): boolean {
        const rise = to.z - from.z
        if (rise > this.jumpHeight || rise <= -DeathDrop) return false
        const landing = this.jump(from, to.x, to.y, to.z - StepHeight)
        return landing !== null && isLevel(landing.pos, to)
    }

    // ------------------------------------------------------------------------------------------------
    // Movement
    // ------------------------------------------------------------------------------------------------

    /** Jump up, across and down onto x,y. Returns where that lands, if it is above `minZ`. */
    private jump(from: Vector, x: number, y: number, minZ: number): Spot | null {
        const up = this.world.traceHull(from, vec(from.x, from.y, from.z + this.jumpHeight), NavTraceMins, NavTraceMaxs, "walkable")
        if (up.startSolid) return null

        const headroom = up.endPos.z - from.z
        for (const fraction of JUMP_FRACTIONS) {
            const start = vec(from.x, from.y, from.z + headroom * fraction)
            if (start.z <= minZ) return null
            const end = vec(x, y, start.z)
            const across = this.world.traceHull(start, end, NavTraceMins, NavTraceMaxs, "walkable")
            if (!across.startSolid && across.fraction === 1.0) return this.drop(end, minZ)
        }
        return null
    }

    /** Walk in a straight line to x,y without leaving the surface. */
    private walk(from: Vector, x: number, y: number): Spot | null {
        const steps = Math.max(Math.ceil(Math.hypot(x - from.x, y - from.y) / MEASURE_STEP), 1)
        let current: Spot | null = null
        let previous = from
        for (let i = 1; i <= steps; ++i) {
            const t = i / steps
            current = this.drop(vec(from.x + (x - from.x) * t, from.y + (y - from.y) * t, previous.z + MEASURE_STEP * 2), previous.z - MEASURE_STEP * 2)
            if (!current || this.blockers.isMoveBlocked(previous, current.pos)) return null
            previous = current.pos
        }
        return current
    }

    /** The walkable ground below a position, if there is any above `minZ`. */
    private drop(from: Vector, minZ: number): Spot | null {
        const result = this.world.traceHull(from, vec(from.x, from.y, minZ), NavTraceMins, NavTraceMaxs, "walkable")
        if (result.startSolid || result.fraction >= 1.0 || result.normal.z < this.slopeLimit) return null
        if (this.blockers.isPositionBlocked(result.endPos)) return null
        return { pos: vcopy(result.endPos), normal: vcopy(result.normal) }
    }

    /** Like Valve's crouch check, only one corner of a player has to fit, as they can hang over the edge. */
    private findRoom(pos: Vector): "stand" | "crouch" | null {
        const fits = (height: number): boolean =>
            [-HalfHumanWidth, 0].some(x =>
                [-HalfHumanWidth, 0].some(
                    y => !this.world.traceHull(pos, pos, vec(x, y, 0), vec(x + HalfHumanWidth, y + HalfHumanWidth, height), "walkable").startSolid
                )
            )
        if (fits(HumanHeight)) return "stand"
        return fits(HumanCrouchHeight) ? "crouch" : null
    }
}

/** Height of the plane a spot is on. */
const planeZ = ({ pos, normal }: Spot, x: number, y: number): number => pos.z - ((x - pos.x) * normal.x + (y - pos.y) * normal.y) / normal.z

/** The closest points between two areas, or null if one is above the other. */
const findCrossing = (area: NavArea, other: NavArea): { from: Vector; to: Vector; dir: NavDirType; gap: number } | null => {
    const a = area.getExtent()
    const b = other.getExtent()
    const x = closestOnAxis(a.lo.x, a.hi.x, b.lo.x, b.hi.x)
    const y = closestOnAxis(a.lo.y, a.hi.y, b.lo.y, b.hi.y)
    if (x.isOverlapping && y.isOverlapping) return null

    const dx = x.to - x.from
    const dy = y.to - y.from
    // connect along the axis they are apart on, preferring the bigger gap for areas that are diagonal to each other
    const isEastWest = !x.isOverlapping && (y.isOverlapping || Math.abs(dx) >= Math.abs(dy))
    const dir = isEastWest ? (b.lo.x >= a.hi.x ? EAST : WEST) : b.lo.y >= a.hi.y ? SOUTH : NORTH
    return {
        from: vec(x.from, y.from, area.getZ(x.from, y.from)),
        to: vec(x.to, y.to, other.getZ(x.to, y.to)),
        dir,
        gap: Math.hypot(dx, dy)
    }
}

const closestOnAxis = (aLo: number, aHi: number, bLo: number, bHi: number): { from: number; to: number; isOverlapping: boolean } => {
    if (bLo >= aHi) return { from: aHi, to: bLo, isOverlapping: false }
    if (bHi <= aLo) return { from: aLo, to: bHi, isOverlapping: false }
    const middle = (Math.max(aLo, bLo) + Math.min(aHi, bHi)) / 2
    return { from: middle, to: middle, isOverlapping: true }
}

/** Does the line between two points pass over an area that is level with the end of it? */
const isCrossedBy = (area: NavArea, from: Vector, to: Vector): boolean => {
    const steps = Math.ceil(Math.hypot(to.x - from.x, to.y - from.y) / MEASURE_STEP)
    for (let i = 1; i < steps; ++i) {
        const x = from.x + ((to.x - from.x) * i) / steps
        const y = from.y + ((to.y - from.y) * i) / steps
        if (area.isOverlapping(vec(x, y, 0)) && Math.abs(area.getZ(x, y) - to.z) <= StepHeight) return true
    }
    return false
}
