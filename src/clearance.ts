/**
 * Keeping positions and paths away from the edges of the mesh. Not in Valve's code, whose bots all have the same size
 * and steer around obstacles as they go.
 *
 * Everything here works on the mesh alone, without traces. An edge is any part of an area's side that can't be walked
 * across: walls, ledges, and drops or climbs of more than a step.
 */
import type { NavArea } from "./area.js"
import { DIRECTIONS, EAST, type NavDirType, NORTH, OppositeDirection, SOUTH, StepHeight, WEST } from "./constants.js"
import { type Vector, vec } from "./math.js"

/** A position on the mesh, and the area it is on. */
export interface NavPoint {
    position: Vector
    area: NavArea
}

/** Whether the mesh may be walked across from one area into the next. */
export type CanEnterArea = (area: NavArea, fromArea: NavArea) => boolean

/** Part of an area's side: a line at `at` on one axis, from `lo` to `hi` on the other. */
interface Side {
    dir: NavDirType
    at: number
    lo: number
    hi: number
}

interface Opening extends Side {
    area: NavArea
}

interface Outline {
    openings: Opening[]
    walls: Side[]
}

interface Contact {
    x: number
    y: number
    distance: number
    dir: NavDirType
}

interface Clearance {
    /** Distance to the nearest edge, up to the distance that was searched. */
    distance: number
    /** The points on the edges that are (about) that close, all in different places. */
    contacts: Contact[]
}

/** Areas this close together are touching (saved meshes round their corners). */
const TOUCHING_DISTANCE = 5
const ROUNDING = 1
const EPSILON = 0.01

/** Distance between the places a line's clearance is checked, where it is near an edge. */
const SAMPLE_DISTANCE = 8
/** How much further than the radius to look for edges, which lets open ground be checked in bigger steps. */
const EXTRA_SEARCH_DISTANCE = 64
/** How many times longer a walk may get to avoid touching an edge. */
const EDGE_PENALTY = 8

const MAX_CLEAR_STEPS = 32
const MAX_BENDS_PER_LINE = 5
const MIN_IMPROVEMENT = 1

const isNorthSouth = (dir: NavDirType): boolean => dir === NORTH || dir === SOUTH

const sideAt = (area: NavArea, dir: NavDirType): number => {
    switch (dir) {
        case NORTH:
            return area.nwCorner.y
        case SOUTH:
            return area.seCorner.y
        case WEST:
            return area.nwCorner.x
        case EAST:
            return area.seCorner.x
    }
}

const heightOnSide = (area: NavArea, dir: NavDirType, along: number): number => {
    const at = sideAt(area, dir)
    return isNorthSouth(dir) ? area.getZ(along, at) : area.getZ(at, along)
}

/** The part of `area`'s side that can be walked across into `to`. */
const findOpening = (area: NavArea, to: NavArea, dir: NavDirType): Opening | undefined => {
    const at = sideAt(area, dir)
    if (Math.abs(at - sideAt(to, OppositeDirection(dir))) > TOUCHING_DISTANCE) return undefined

    const axis = isNorthSouth(dir) ? "x" : "y"
    let lo = Math.max(area.nwCorner[axis], to.nwCorner[axis])
    let hi = Math.min(area.seCorner[axis], to.seCorner[axis])
    if (hi - lo < EPSILON) return undefined

    // both sides are straight, so the height difference changes evenly along them: keep the part within a step
    const heightAt = (along: number) => heightOnSide(to, OppositeDirection(dir), along) - heightOnSide(area, dir, along)
    const loHeight = heightAt(lo)
    const slope = (heightAt(hi) - loHeight) / (hi - lo)
    if (Math.abs(slope) < 1e-6) {
        if (Math.abs(loHeight) > StepHeight) return undefined
    } else {
        const a = lo + (-StepHeight - loHeight) / slope
        const b = lo + (StepHeight - loHeight) / slope
        lo = Math.max(lo, Math.min(a, b))
        hi = Math.min(hi, Math.max(a, b))
        if (hi - lo < EPSILON) return undefined
    }

    return { area: to, dir, at, lo, hi }
}

const closestOnSide = (side: Side, x: number, y: number): Contact => {
    const along = Math.min(Math.max(isNorthSouth(side.dir) ? x : y, side.lo), side.hi)
    const cx = isNorthSouth(side.dir) ? along : side.at
    const cy = isNorthSouth(side.dir) ? side.at : along
    return { x: cx, y: cy, distance: Math.hypot(x - cx, y - cy), dir: side.dir }
}

const distance2D = (a: Vector, b: Vector): number => Math.hypot(b.x - a.x, b.y - a.y)

const pointOn = (area: NavArea, x: number, y: number): NavPoint => ({ position: vec(x, y, area.getZ(x, y)), area })

/** Finds clear positions and paths for something with a certain radius. Make a new one for each search. */
export class ClearanceSolver {
    private readonly outlines = new Map<NavArea, Outline>()

    constructor(
        private readonly radius: number,
        private readonly canEnter: CanEnterArea
    ) {}

    /** Whether you can walk from `area` into `to` at `pos`, rather than having to jump, drop or climb. */
    canWalkAcross(area: NavArea, to: NavArea, dir: NavDirType, pos: Vector): boolean {
        const along = isNorthSouth(dir) ? pos.x : pos.y
        return this.getOutline(area).openings.some(o => o.area === to && o.dir === dir && along >= o.lo - ROUNDING && along <= o.hi + ROUNDING)
    }

    /** The nearest position with room for the radius or, where there isn't any, one with as much room as possible. */
    moveClear(start: NavPoint): NavPoint {
        let current = start
        let clearance = this.getClearance(current, this.radius)

        for (let i = 0; i < MAX_CLEAR_STEPS && clearance.distance < this.radius - 0.1; ++i) {
            // head away from every nearby edge at once. Between two opposite edges this cancels out
            let dx = 0
            let dy = 0
            for (const contact of clearance.contacts) {
                if (contact.distance > 0.5) {
                    dx += (current.position.x - contact.x) / contact.distance
                    dy += (current.position.y - contact.y) / contact.distance
                } else if (isNorthSouth(contact.dir)) {
                    dy += contact.dir === NORTH ? 1 : -1
                } else {
                    dx += contact.dir === WEST ? 1 : -1
                }
            }
            const length = Math.hypot(dx, dy)
            if (length < 0.1) break

            // there are no edges closer than the clearance, so a shorter step can't cross one
            let step = Math.min(this.radius - clearance.distance, Math.max(clearance.distance * 0.9, 1))
            let next: { point: NavPoint; clearance: Clearance } | undefined
            for (; step >= 0.25 && !next; step /= 2) {
                const point = this.walk(current, current.position.x + (dx / length) * step, current.position.y + (dy / length) * step)
                if (!point) continue
                const pointClearance = this.getClearance(point, this.radius)
                if (pointClearance.distance > clearance.distance + step * 0.05) next = { point, clearance: pointClearance }
            }
            if (!next) break
            current = next.point
            clearance = next.clearance
        }

        return current
    }

    /**
     * Move a walk away from the edges. `points` must be connected by straight lines over the mesh. The first point
     * stays where it is, and so does the last if `keepEnd` is set. In the result, the line to each point stays on the
     * area of that point.
     */
    clearWalk(points: readonly NavPoint[], keepEnd: boolean): NavPoint[] {
        const walk = [...points]
        const last = walk[walk.length - 1]
        if (!last || walk.length < 2) return walk

        if (!keepEnd) {
            const end = this.moveClear(last)
            const beforeEnd = walk[walk.length - 2]
            // going through the original end is always possible, and is straightened out below when it isn't needed
            if (beforeEnd && Number.isFinite(this.getCost(beforeEnd, end))) walk[walk.length - 1] = end
            else walk.push(end)
        }

        this.straighten(walk)
        for (let i = 1; i < walk.length - 1; ++i) this.moveCornerClear(walk, i)
        this.straighten(walk)
        const bent = walk.flatMap((point, i) => {
            const next = walk[i + 1]
            return next ? [point, ...this.bend(point, next, MAX_BENDS_PER_LINE)] : [point]
        })
        this.straighten(bent)

        return this.splitByArea(bent)
    }

    private getOutline(area: NavArea): Outline {
        const known = this.outlines.get(area)
        if (known) return known

        const outline: Outline = { openings: [], walls: [] }
        for (const dir of DIRECTIONS) {
            const openings: Opening[] = []
            for (const { area: to } of area.connect[dir]) {
                const opening = this.canEnter(to, area) ? findOpening(area, to, dir) : undefined
                if (opening) openings.push(opening)
            }
            outline.openings.push(...openings)

            // whatever is left between the openings can't be crossed
            const at = sideAt(area, dir)
            const axis = isNorthSouth(dir) ? "x" : "y"
            let lo = area.nwCorner[axis]
            for (const opening of [...openings].sort((a, b) => a.lo - b.lo)) {
                if (opening.lo - lo > ROUNDING) outline.walls.push({ dir, at, lo, hi: opening.lo })
                lo = Math.max(lo, opening.hi)
            }
            const hi = area.seCorner[axis]
            if (hi - lo > ROUNDING) outline.walls.push({ dir, at, lo, hi })
        }

        this.outlines.set(area, outline)
        return outline
    }

    /** Look for edges around a point, spreading out over the ground that can be walked on from there. */
    private getClearance({ position, area }: NavPoint, maxDistance: number): Clearance {
        const { x, y } = position
        const found: Contact[] = []
        let nearest = maxDistance

        const visited = new Set([area])
        for (const current of visited) {
            const { walls, openings } = this.getOutline(current)
            for (const wall of walls) {
                const contact = closestOnSide(wall, x, y)
                if (contact.distance >= maxDistance) continue
                found.push(contact)
                nearest = Math.min(nearest, contact.distance)
            }
            for (const opening of openings) {
                if (!visited.has(opening.area) && closestOnSide(opening, x, y).distance <= nearest + 1) visited.add(opening.area)
            }
        }

        const contacts: Contact[] = []
        for (const contact of found) {
            if (contact.distance > nearest + 1) continue
            // edges made of several areas touch at the same place. Keep both sides of a corner we're standing on, though
            const isKnown = contacts.some(c => Math.hypot(c.x - contact.x, c.y - contact.y) < 1 && (contact.distance > 0.5 || c.dir === contact.dir))
            if (!isKnown) contacts.push(contact)
        }
        return { distance: nearest, contacts }
    }

    /** Follow a straight line over the mesh. Returns the end, or undefined when an edge is in the way. */
    private walk(from: NavPoint, toX: number, toY: number, onStretch?: (stretch: { area: NavArea; from: number; to: number }) => void): NavPoint | undefined {
        const { x, y } = from.position
        const dx = toX - x
        const dy = toY - y
        // the fraction of the line at which it leaves an area
        const getExit = (area: NavArea): number =>
            Math.min(
                dx > 0 ? (area.seCorner.x - x) / dx : dx < 0 ? (area.nwCorner.x - x) / dx : Number.POSITIVE_INFINITY,
                dy > 0 ? (area.seCorner.y - y) / dy : dy < 0 ? (area.nwCorner.y - y) / dy : Number.POSITIVE_INFINITY
            )

        let area = from.area
        let fraction = 0
        const visited = new Set<NavArea>()

        for (;;) {
            visited.add(area)
            const exit = Math.max(getExit(area), fraction)
            onStretch?.({ area, from: fraction, to: Math.min(exit, 1) })
            if (exit >= 1 - 1e-9) return pointOn(area, toX, toY)

            // continue into the area that gets us furthest. At a corner that can be one that only touches diagonally
            const exitX = x + dx * exit
            const exitY = y + dy * exit
            // it should contain the line, or failing that be just across a small gap
            const pos = vec(exitX, exitY, 0)
            let next: NavArea | undefined
            let nextExit = exit
            let isNextExact = false
            const touching = new Set([area])
            for (const current of touching) {
                for (const opening of this.getOutline(current).openings) {
                    if (visited.has(opening.area) || touching.has(opening.area)) continue
                    // openings can have a small gap behind them, which is walked across
                    if (closestOnSide(opening, exitX, exitY).distance > (current === area ? ROUNDING : EPSILON)) continue
                    touching.add(opening.area)
                    const areaExit = getExit(opening.area)
                    if (areaExit <= exit + 1e-9 || !opening.area.isOverlapping(pos, TOUCHING_DISTANCE)) continue
                    const isExact = opening.area.isOverlapping(pos, 1e-6)
                    if (isExact === isNextExact ? areaExit > nextExit : isExact) {
                        next = opening.area
                        nextExit = areaExit
                        isNextExact = isExact
                    }
                }
            }
            if (!next) return undefined
            area = next
            fraction = exit
        }
    }

    /** The length of a line, with a penalty for the parts that are too close to an edge. Infinite if it can't be walked. */
    private getCost(from: NavPoint, to: NavPoint): number {
        const length = distance2D(from.position, to.position)
        const stretches: { area: NavArea; from: number; to: number }[] = []
        if (!this.walk(from, to.position.x, to.position.y, stretch => stretches.push(stretch))) return Number.POSITIVE_INFINITY

        let cost = length
        this.sample(from, to, length, stretches, (clearance, sampleLength) => {
            cost += (EDGE_PENALTY * sampleLength * Math.max(this.radius - clearance, 0)) / this.radius
        })
        return cost
    }

    private sample(
        from: NavPoint,
        to: NavPoint,
        length: number,
        stretches: readonly { area: NavArea; from: number; to: number }[],
        onSample: (clearance: number, sampleLength: number, point: NavPoint, distance: number) => void
    ): void {
        let index = 0
        for (let distance = 0; distance < length; ) {
            const fraction = distance / length
            while (index < stretches.length - 1 && fraction > (stretches[index]?.to ?? 1)) ++index
            const area = stretches[index]?.area ?? from.area
            const point = pointOn(
                area,
                from.position.x + (to.position.x - from.position.x) * fraction,
                from.position.y + (to.position.y - from.position.y) * fraction
            )
            const clearance = this.getClearance(point, this.radius + EXTRA_SEARCH_DISTANCE).distance
            const sampleLength = Math.min(Math.max(clearance - this.radius, SAMPLE_DISTANCE), length - distance)
            onSample(clearance, sampleLength, point, distance)
            distance += sampleLength
        }
    }

    /** Remove the points that aren't needed to stay clear. */
    private straighten(walk: NavPoint[]): void {
        const costs = walk.slice(1).map((to, i) => this.getCost(walk[i] as NavPoint, to))
        for (let i = 1; i < walk.length - 1; ) {
            const previous = walk[i - 1] as NavPoint
            const next = walk[i + 1] as NavPoint
            const straight = this.getCost(previous, next)
            if (Number.isFinite(straight) && straight <= (costs[i - 1] ?? 0) + (costs[i] ?? 0) + EPSILON) {
                walk.splice(i, 1)
                costs.splice(i - 1, 2, straight)
                // the point before may not be needed any more either
                i = Math.max(i - 1, 1)
            } else {
                ++i
            }
        }
    }

    private moveCornerClear(walk: NavPoint[], index: number): void {
        const previous = walk[index - 1]
        const corner = walk[index]
        const next = walk[index + 1]
        if (!previous || !corner || !next) return

        const moved = this.moveClear(corner)
        if (moved === corner) return
        if (this.getCost(previous, moved) + this.getCost(moved, next) < this.getCost(previous, corner) + this.getCost(corner, next)) walk[index] = moved
    }

    /** Points to add between two others to bend the line between them around edges it gets too close to. */
    private bend(from: NavPoint, to: NavPoint, bendsLeft: number): NavPoint[] {
        const length = distance2D(from.position, to.position)
        if (bendsLeft === 0 || length < SAMPLE_DISTANCE * 2) return []

        const stretches: { area: NavArea; from: number; to: number }[] = []
        if (!this.walk(from, to.position.x, to.position.y, stretch => stretches.push(stretch))) return []

        // find the tightest place, leaving enough room at the ends to get there without a sharp turn
        const margin = Math.min(this.radius, length / 3)
        let tightest: NavPoint | undefined
        let tightestClearance = this.radius - MIN_IMPROVEMENT
        this.sample(from, to, length, stretches, (clearance, _sampleLength, point, distance) => {
            if (distance < margin || distance > length - margin || clearance >= tightestClearance) return
            tightest = point
            tightestClearance = clearance
        })
        if (!tightest) return []

        const moved = this.moveSideways(tightest, (to.position.y - from.position.y) / length, -(to.position.x - from.position.x) / length)
        if (!moved) return []
        if (this.getCost(from, moved) + this.getCost(moved, to) >= this.getCost(from, to) - MIN_IMPROVEMENT) return []

        return [...this.bend(from, moved, bendsLeft - 1), moved, ...this.bend(moved, to, bendsLeft - 1)]
    }

    /** Move along a line in whichever direction gives the most room, stopping once there is enough. */
    private moveSideways(start: NavPoint, sideX: number, sideY: number): NavPoint | undefined {
        let best: NavPoint | undefined
        let bestClearance = this.getClearance(start, this.radius).distance + MIN_IMPROVEMENT
        const step = Math.min(SAMPLE_DISTANCE / 2, this.radius / 4)

        for (let distance = step; distance <= this.radius; distance += step) {
            for (const side of [1, -1]) {
                const point = this.walk(start, start.position.x + sideX * side * distance, start.position.y + sideY * side * distance)
                if (!point) continue
                const clearance = this.getClearance(point, this.radius).distance
                if (clearance <= bestClearance) continue
                best = point
                bestClearance = clearance
            }
            if (bestClearance >= this.radius) break
        }
        return best
    }

    /** Add a point wherever the walk enters another area. */
    private splitByArea(walk: readonly NavPoint[]): NavPoint[] {
        const first = walk[0]
        if (!first) return []

        const points = [first]
        let area = first.area
        for (let i = 1; i < walk.length; ++i) {
            const from = (walk[i - 1] as NavPoint).position
            const to = (walk[i] as NavPoint).position
            const stretches: { area: NavArea; from: number; to: number }[] = []
            const end = this.walk({ position: from, area }, to.x, to.y, stretch => stretches.push(stretch))
            if (!end) {
                points.push(walk[i] as NavPoint)
                area = (walk[i] as NavPoint).area
                continue
            }
            for (const stretch of stretches.slice(0, -1)) {
                if (stretch.to <= stretch.from) continue
                points.push(pointOn(stretch.area, from.x + (to.x - from.x) * stretch.to, from.y + (to.y - from.y) * stretch.to))
            }
            points.push(end)
            area = end.area
        }
        return points
    }
}
