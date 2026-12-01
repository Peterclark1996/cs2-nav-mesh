/**
 * A* path finding over the mesh - a port of Valve's `NavAreaBuildPath` and `ShortestPathCost`
 * (Source SDK 2013 `nav_pathfind.h`), including its sorted open list so ties resolve the same way.
 */
import type { NavArea } from "./area.js"
import {
    GO_LADDER_DOWN,
    GO_LADDER_UP,
    LADDER_DOWN,
    LADDER_UP,
    NavAttribute,
    type NavDirType,
    type NavTraverseType,
    NUM_DIRECTIONS,
    NUM_TRAVERSE_TYPES,
    StepHeight,
    WEST
} from "./constants.js"
import type { NavLadder } from "./ladder.js"
import { type Vector, vcopy, vdist, vec, vlength, vsub } from "./math.js"
import type { NavMesh } from "./mesh.js"

/** Information passed to a custom step cost function. */
export interface NavStepInfo {
    /** The ladder being climbed, if this step is a ladder. */
    ladder: NavLadder | null
    /** Distance travelled by this step. */
    distance: number
}

/**
 * Cost of moving from `fromArea` into `area`. Return a negative number to forbid the step (Valve's "dead end").
 * The default is Valve's `ShortestPathCost`: the distance, plus a 20x penalty for crouch areas and a 5x penalty for
 * jump areas.
 */
export type NavStepCost = (area: NavArea, fromArea: NavArea, info: NavStepInfo) => number

export interface FindPathOptions {
    /** Return a path to the reachable area closest to the goal when the goal can't be reached. Default false. */
    allowPartial?: boolean
    /** Stop searching paths longer than this (0 = no limit). */
    maxPathLength?: number
    /** Custom step cost (see `NavStepCost`). */
    stepCost?: NavStepCost
}

/** One step of a path: the area entered and how it was entered. */
export interface NavPathSegment {
    area: NavArea
    /** How this area is entered from the previous one (`NavTraverse`). The first segment has no traversal. */
    how: NavTraverseType | undefined
    /** The ladder used to enter this area, for ladder traversals. */
    ladder: NavLadder | undefined
}

export interface NavPath {
    /** World positions to move through, from the start position to the goal. */
    points: Vector[]
    /** The areas the path passes through, in order. */
    segments: NavPathSegment[]
    /** Total length of `points`. */
    length: number
    /** False when the goal could not be reached and this is a path to the closest reachable area instead. */
    complete: boolean
}

/** Valve's ShortestPathCost, as a step cost. */
export const defaultStepCost: NavStepCost = (area, _fromArea, { distance }) => {
    let cost = distance

    // if this is a "crouch" area, add penalty
    if (area.attributes & NavAttribute.CROUCH) {
        const crouchPenalty = 20.0
        cost += crouchPenalty * distance
    }

    // if this is a "jump" area, add penalty
    if (area.attributes & NavAttribute.JUMP) {
        const jumpPenalty = 5.0
        cost += jumpPenalty * distance
    }

    return cost
}

// ---------------------------------------------------------------------------------------------------------------
// Open list (CNavArea statics)
// ---------------------------------------------------------------------------------------------------------------

const isOpen = (mesh: NavMesh, area: NavArea): boolean => area.openMarker === mesh.masterMarker
const isMarked = (mesh: NavMesh, area: NavArea): boolean => area.marker === mesh.masterMarker
const isClosed = (mesh: NavMesh, area: NavArea): boolean => isMarked(mesh, area) && !isOpen(mesh, area)

const clearSearchLists = (mesh: NavMesh): void => {
    // effectively clears all open list pointers and closed flags
    mesh.masterMarker = (mesh.masterMarker + 1) % 0x100000000
    if (mesh.masterMarker === 0) mesh.masterMarker = 1
    mesh.openList = null
    mesh.openListTail = null
}

/** Add to open list in ascending cost order (ties go after existing entries). */
const addToOpenList = (mesh: NavMesh, self: NavArea): void => {
    if (isOpen(mesh, self)) return

    // mark as being on open list for quick check
    self.openMarker = mesh.masterMarker

    // if list is empty, add and return
    if (mesh.openList === null) {
        mesh.openList = self
        mesh.openListTail = self
        self.prevOpen = null
        self.nextOpen = null
        return
    }

    // insert self in ascending cost order
    let area: NavArea | null
    let last: NavArea | null = null
    for (area = mesh.openList; area; area = area.nextOpen) {
        if (self.totalCost < area.totalCost) break
        last = area
    }

    if (area) {
        // insert before this area
        self.prevOpen = area.prevOpen
        if (self.prevOpen) self.prevOpen.nextOpen = self
        else mesh.openList = self
        self.nextOpen = area
        area.prevOpen = self
    } else if (last) {
        // append to end of list
        last.nextOpen = self
        self.prevOpen = last
        self.nextOpen = null
        mesh.openListTail = self
    }
}

/** A smaller value has been found, update this area on the open list */
const updateOnOpenList = (mesh: NavMesh, self: NavArea): void => {
    // since value can only decrease, bubble this area up from current spot
    while (self.prevOpen && self.totalCost < self.prevOpen.totalCost) {
        // swap position with predecessor
        const other = self.prevOpen
        const before = other.prevOpen
        const after = self.nextOpen

        self.nextOpen = other
        self.prevOpen = before

        other.prevOpen = self
        other.nextOpen = after

        if (before) before.nextOpen = self
        else mesh.openList = self

        if (after) after.prevOpen = other
        else mesh.openListTail = self
    }
}

const removeFromOpenList = (mesh: NavMesh, self: NavArea): void => {
    if (self.openMarker === 0) return

    if (self.prevOpen) self.prevOpen.nextOpen = self.nextOpen
    else mesh.openList = self.nextOpen

    if (self.nextOpen) self.nextOpen.prevOpen = self.prevOpen
    else mesh.openListTail = self.prevOpen

    // zero is an invalid marker
    self.openMarker = 0
}

const popOpenList = (mesh: NavMesh): NavArea | null => {
    const area = mesh.openList
    if (!area) return null

    // disconnect from list
    removeFromOpenList(mesh, area)
    area.prevOpen = null
    area.nextOpen = null
    return area
}

// ---------------------------------------------------------------------------------------------------------------
// A*
// ---------------------------------------------------------------------------------------------------------------

type CostFunctor = (area: NavArea, fromArea: NavArea | null, ladder: NavLadder | null, length: number) => number

/** compute distance traveled by this step */
const stepDistance = (area: NavArea, fromArea: NavArea, ladder: NavLadder | null, length: number): number => {
    if (ladder) return ladder.length
    if (length > 0.0) return length
    return vlength(vsub(area.centerPos, fromArea.centerPos))
}

/** Valve's ShortestPathCost, summed in the same order so float rounding (and so tie-breaking) matches. */
const shortestPathCost: CostFunctor = (area, fromArea, ladder, length) => {
    // first area in path, no cost
    if (fromArea === null) return 0.0

    const dist = stepDistance(area, fromArea, ladder, length)
    let cost = dist + fromArea.costSoFar

    // if this is a "crouch" area, add penalty
    if (area.attributeFlags & NavAttribute.CROUCH) cost += 20.0 * dist

    // if this is a "jump" area, add penalty
    if (area.attributeFlags & NavAttribute.JUMP) cost += 5.0 * dist

    return cost
}

const makeCostFunctor = (stepCost: NavStepCost | undefined): CostFunctor => {
    if (!stepCost) return shortestPathCost
    return (area, fromArea, ladder, length) => {
        // first area in path, no cost
        if (fromArea === null) return 0.0

        const step = stepCost(area, fromArea, { ladder, distance: stepDistance(area, fromArea, ladder, length) })
        if (!(step >= 0)) return -1.0
        return fromArea.costSoFar + step
    }
}

/**
 * Find path from startArea to goalArea via an A* search. The path is defined by following parent pointers back from
 * the goal (or the closest area to it) to startArea. Returns true if a path exists.
 */
export const navAreaBuildPath = (
    mesh: NavMesh,
    startArea: NavArea,
    goalArea: NavArea | null,
    goalPos: Vector | null,
    costFunc: CostFunctor,
    maxPathLength = 0.0
): { found: boolean; closestArea: NavArea } => {
    let closestArea = startArea

    startArea.parent = null
    startArea.parentHow = NUM_TRAVERSE_TYPES
    startArea.parentLadder = null

    if (goalArea === null && goalPos === null) return { found: false, closestArea }

    // if we are already in the goal area, build trivial path
    if (startArea === goalArea) return { found: true, closestArea }

    // determine actual goal position
    const actualGoalPos = goalPos ?? goalArea?.centerPos ?? startArea.centerPos

    // start search
    clearSearchLists(mesh)

    // compute estimate of path length
    startArea.totalCost = vlength(vsub(startArea.centerPos, actualGoalPos))

    const initCost = costFunc(startArea, null, null, -1.0)
    if (initCost < 0.0) return { found: false, closestArea }
    startArea.costSoFar = initCost
    startArea.pathLengthSoFar = 0.0

    addToOpenList(mesh, startArea)

    // keep track of the area we visit that is closest to the goal
    let closestAreaDist = startArea.totalCost
    const bHaveMaxPathLength = maxPathLength > 0.0

    // do A* search
    for (;;) {
        // get next area to check
        const area = popOpenList(mesh)
        if (!area) break

        // check if we have found the goal area or position
        if (area === goalArea || (goalArea === null && goalPos && area.contains(goalPos))) {
            closestArea = area
            return { found: true, closestArea }
        }

        // search adjacent areas: floor connections in each direction, then ladders up, then ladders down
        const consider = (newArea: NavArea | null, how: number, ladder: NavLadder | null, length: number): void => {
            if (!newArea) return
            // don't backtrack
            if (newArea === area.parent) return
            if (newArea === area) return

            let newCostSoFar = costFunc(newArea, area, ladder, length)

            // NaNs really mess this function up causing tough to track down hangs.
            if (Number.isNaN(newCostSoFar)) newCostSoFar = 1e30

            // check if cost functor says this area is a dead-end
            if (newCostSoFar < 0.0) return

            // Make sure that any jump to a new area incurs some pathfinding cost
            const minNewCostSoFar = area.costSoFar * 1.00001 + 0.00001
            newCostSoFar = Math.max(newCostSoFar, minNewCostSoFar)

            // stop if path length limit reached
            if (bHaveMaxPathLength) {
                // keep track of path length so far
                const deltaLength = vlength(vsub(newArea.centerPos, area.centerPos))
                const newLengthSoFar = area.pathLengthSoFar + deltaLength
                if (newLengthSoFar > maxPathLength) return
                newArea.pathLengthSoFar = newLengthSoFar
            }

            if ((isOpen(mesh, newArea) || isClosed(mesh, newArea)) && newArea.costSoFar <= newCostSoFar) {
                // this is a worse path - skip it
                return
            }

            // compute estimate of distance left to go
            const newCostRemaining = vlength(vsub(newArea.centerPos, actualGoalPos))

            // track closest area to goal in case path fails
            if (newCostRemaining < closestAreaDist) {
                closestArea = newArea
                closestAreaDist = newCostRemaining
            }

            newArea.costSoFar = newCostSoFar
            newArea.totalCost = newCostSoFar + newCostRemaining

            if (isOpen(mesh, newArea)) {
                // area already on open list, update the list order to keep costs sorted
                updateOnOpenList(mesh, newArea)
            } else {
                addToOpenList(mesh, newArea)
            }

            newArea.parent = area
            newArea.parentHow = how
            newArea.parentLadder = ladder
        }

        for (let dir = 0; dir < NUM_DIRECTIONS; ++dir) {
            const floorList = area.connect[dir as NavDirType]
            for (let i = 0; i < floorList.length; ++i) {
                const connect = floorList[i]
                if (connect) consider(connect.area, dir, null, connect.length)
            }
        }

        // ladders up: ahead, left, right (the behind area is very hard to reach going up a ladder)
        for (const ladder of area.ladder[LADDER_UP]) {
            consider(ladder.topForwardArea, GO_LADDER_UP, ladder, -1.0)
            consider(ladder.topLeftArea, GO_LADDER_UP, ladder, -1.0)
            consider(ladder.topRightArea, GO_LADDER_UP, ladder, -1.0)
        }

        // ladders down
        for (const ladder of area.ladder[LADDER_DOWN]) consider(ladder.bottomArea, GO_LADDER_DOWN, ladder, -1.0)

        // we have searched this area
        area.marker = mesh.masterMarker
    }

    return { found: false, closestArea }
}

// ---------------------------------------------------------------------------------------------------------------
// Paths
// ---------------------------------------------------------------------------------------------------------------

/** Find a path between two world positions. */
export const buildNavPath = (mesh: NavMesh, from: Vector, to: Vector, options: FindPathOptions = {}): NavPath | undefined => {
    const startArea = mesh.getNearestArea(from, { checkGround: false })
    const goalArea = mesh.getNearestArea(to, { checkGround: false })
    if (!startArea || !goalArea) return undefined

    const costFunc = makeCostFunctor(options.stepCost)
    const { found, closestArea } = navAreaBuildPath(mesh, startArea, goalArea, to, costFunc, options.maxPathLength ?? 0)
    if (!found && !options.allowPartial) return undefined

    const endArea = found ? goalArea : closestArea

    // follow the parent pointers back to the start
    const segments: NavPathSegment[] = []
    for (let area: NavArea | null = endArea; area; area = area === startArea ? null : area.parent) {
        segments.push({
            area,
            how: area === startArea ? undefined : (area.parentHow as NavTraverseType),
            ladder: area === startArea ? undefined : (area.parentLadder ?? undefined)
        })
        if (segments.length > mesh.areaList.length + 1) return undefined // corrupt parent chain
    }
    segments.reverse()

    const points = computePathPoints(segments, from, found ? to : closestArea.centerPos)
    let length = 0
    for (let i = 1; i < points.length; ++i) {
        const a = points[i - 1]
        const b = points[i]
        if (a && b) length += vdist(a, b)
    }

    return { points, segments, length, complete: found }
}

/** Turn a list of areas into world positions: the start, the crossing point of each portal, and the goal. */
const computePathPoints = (segments: readonly NavPathSegment[], start: Vector, goal: Vector): Vector[] => {
    const first = segments[0]
    if (!first) return []

    const points: Vector[] = [vec(start.x, start.y, first.area.getZ(start.x, start.y))]
    let previous = points[0] ?? vcopy(start)

    for (let i = 1; i < segments.length; ++i) {
        const fromSegment = segments[i - 1]
        const toSegment = segments[i]
        if (!fromSegment || !toSegment) continue
        const fromArea = fromSegment.area
        const toArea = toSegment.area
        const how = toSegment.how ?? 0

        if (how <= WEST) {
            // walk to the closest point on the shared edge
            const crossing = fromArea.computeClosestPointInPortal(toArea, how as NavDirType, previous)
            points.push(crossing)

            // drop down / climb up to the next area's height if it is more than a step away
            const nextZ = toArea.getZ(crossing.x, crossing.y)
            if (Math.abs(nextZ - crossing.z) > StepHeight) points.push(vec(crossing.x, crossing.y, nextZ))
            previous = crossing
        } else if (toSegment.ladder) {
            const ladder = toSegment.ladder
            if (how === GO_LADDER_UP) {
                points.push(vcopy(ladder.bottom), vcopy(ladder.top))
            } else {
                points.push(vcopy(ladder.top), vcopy(ladder.bottom))
            }
            previous = points[points.length - 1] ?? previous
        }
    }

    const last = segments[segments.length - 1]
    if (last) points.push(vec(goal.x, goal.y, last.area.getZ(goal.x, goal.y)))
    return points
}
