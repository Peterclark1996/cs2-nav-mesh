/**
 * Port of Valve's `CNavArea` (Source SDK 2013 `nav_area.cpp`): an axis aligned, possibly sloped, rectangle of
 * walkable space plus its connections to neighbouring areas and ladders.
 */
import {
    asDir,
    DirectionLeft,
    DirectionRight,
    EAST,
    GenerationStepSize,
    LADDER_DOWN,
    LADDER_UP,
    NavAttribute,
    type NavCornerType,
    type NavDirType,
    NORTH,
    NORTH_EAST,
    NORTH_WEST,
    NUM_CORNERS,
    NUM_DIRECTIONS,
    OppositeDirection,
    SOUTH,
    SOUTH_EAST,
    SOUTH_WEST,
    StepHeight,
    WEST
} from "./constants.js"
import type { NavNode } from "./generate/node.js"
import type { NavLadder } from "./ladder.js"
import { fsel, type Vector, vcopy, vcross, vdot, vec, vlength, vlengthSqr, vnormalize, vsub } from "./math.js"
import type { NavMesh } from "./mesh.js"

/** A connection to an adjacent area. */
export interface NavConnect {
    area: NavArea
    /** distance between the two area centers */
    length: number
}

export interface Extent {
    lo: Vector
    hi: Vector
}

export const extentIsOverlapping = (a: Extent, b: Extent): boolean =>
    a.lo.x <= b.hi.x && a.hi.x >= b.lo.x && a.lo.y <= b.hi.y && a.hi.y >= b.lo.y && a.lo.z <= b.hi.z && a.hi.z >= b.lo.z

type PerDirection<T> = [T, T, T, T]

const findConnect = (list: NavConnect[], area: NavArea): number => {
    for (let i = 0; i < list.length; ++i) if (list[i]?.area === area) return i
    return -1
}

/** CUtlVector::FindAndRemove - removes the first match, preserving order. */
const removeConnect = (list: NavConnect[], area: NavArea): void => {
    const index = findConnect(list, area)
    if (index >= 0) list.splice(index, 1)
}

const removeLadder = (list: NavLadder[], ladder: NavLadder): void => {
    const index = list.indexOf(ladder)
    if (index >= 0) list.splice(index, 1)
}

export class NavArea {
    /** Unique id of this area within its mesh. */
    readonly id: number

    /** @internal */
    readonly mesh: NavMesh
    /** @internal */
    nwCorner: Vector = vec(0, 0, 0)
    /** @internal */
    seCorner: Vector = vec(0, 0, 0)
    /** @internal height of the implicit north-east corner */
    neZ = 0
    /** @internal height of the implicit south-west corner */
    swZ = 0
    /** @internal */
    centerPos: Vector = vec(0, 0, 0)
    /** @internal */
    invDxCorners = 0
    /** @internal */
    invDyCorners = 0
    /** @internal */
    attributeFlags = 0

    /** @internal outgoing connections per direction */
    readonly connect: PerDirection<NavConnect[]> = [[], [], [], []]
    /** @internal one-way connections INTO this area per direction (we have no connection back to them) */
    readonly incomingConnect: PerDirection<NavConnect[]> = [[], [], [], []]
    /** @internal ladders going up / down from this area */
    readonly ladder: [NavLadder[], NavLadder[]] = [[], []]
    /** @internal generation nodes at the corners (only while generating) */
    readonly node: PerDirection<NavNode | null> = [null, null, null, null]

    // --- path finding state (CNavArea's open/closed list members) ---
    /** @internal */
    parent: NavArea | null = null
    /** @internal */
    parentHow = 0
    /** @internal */
    parentLadder: NavLadder | null = null
    /** @internal */
    totalCost = 0
    /** @internal */
    costSoFar = 0
    /** @internal */
    pathLengthSoFar = 0
    /** @internal */
    marker = 0
    /** @internal */
    openMarker = 0
    /** @internal */
    nextOpen: NavArea | null = null
    /** @internal */
    prevOpen: NavArea | null = null
    /** @internal */
    nearNavSearchMarker = 0

    /** @internal Use the mesh to create areas. */
    constructor(mesh: NavMesh, id: number) {
        this.mesh = mesh
        this.id = id
    }

    // ------------------------------------------------------------------------------------------------
    // Public read API
    // ------------------------------------------------------------------------------------------------

    /** Center of the area. */
    get center(): Vector {
        return vcopy(this.centerPos)
    }

    /** Attribute bit flags (see `NavAttribute`). */
    get attributes(): number {
        return this.attributeFlags
    }

    hasAttributes(bits: number): boolean {
        return (this.attributeFlags & bits) !== 0
    }

    get sizeX(): number {
        return this.seCorner.x - this.nwCorner.x
    }

    get sizeY(): number {
        return this.seCorner.y - this.nwCorner.y
    }

    /** The corners in NW, NE, SE, SW order. */
    get corners(): [Vector, Vector, Vector, Vector] {
        return [this.getCorner(NORTH_WEST), this.getCorner(NORTH_EAST), this.getCorner(SOUTH_EAST), this.getCorner(SOUTH_WEST)]
    }

    getCorner(corner: NavCornerType): Vector {
        switch (corner) {
            case NORTH_WEST:
                return vcopy(this.nwCorner)
            case NORTH_EAST:
                return vec(this.seCorner.x, this.nwCorner.y, this.neZ)
            case SOUTH_WEST:
                return vec(this.nwCorner.x, this.seCorner.y, this.swZ)
            case SOUTH_EAST:
                return vcopy(this.seCorner)
        }
    }

    /** Areas this area connects to in the given direction (or every direction). */
    getAdjacentAreas(dir?: NavDirType): NavArea[] {
        if (dir !== undefined) return this.connect[dir].map(c => c.area)
        const result: NavArea[] = []
        for (const list of this.connect) for (const c of list) result.push(c.area)
        return result
    }

    /** Ladders reachable from this area going up (`LADDER_UP`, 0) or down (`LADDER_DOWN`, 1). */
    getLadders(dir: 0 | 1): readonly NavLadder[] {
        return this.ladder[dir]
    }

    getAdjacentCount(dir: NavDirType): number {
        return this.connect[dir].length
    }

    getAdjacentArea(dir: NavDirType, i: number): NavArea | null {
        return this.connect[dir][i]?.area ?? null
    }

    isDegenerate(): boolean {
        return this.nwCorner.x >= this.seCorner.x || this.nwCorner.y >= this.seCorner.y
    }

    /** Z of the area at (x, y), interpolated across the four corners and clamped to the area. */
    getZ(x: number, y: number): number {
        if (this.invDxCorners === 0 || this.invDyCorners === 0) return this.neZ

        let u = (x - this.nwCorner.x) * this.invDxCorners
        let v = (y - this.nwCorner.y) * this.invDyCorners

        // clamp Z values to (x,y) volume
        u = fsel(u, u, 0)
        u = fsel(u - 1.0, 1.0, u)
        v = fsel(v, v, 0)
        v = fsel(v - 1.0, 1.0, v)

        const northZ = this.nwCorner.z + u * (this.neZ - this.nwCorner.z)
        const southZ = this.swZ + u * (this.seCorner.z - this.swZ)
        return northZ + v * (southZ - northZ)
    }

    /** Z of the area under `pos` (pos.z is ignored). */
    getZAt(pos: Vector): number {
        return this.getZ(pos.x, pos.y)
    }

    /** Closest point on the area to `pos`. */
    getClosestPointOnArea(pos: Vector): Vector {
        let x = fsel(pos.x - this.nwCorner.x, pos.x, this.nwCorner.x)
        x = fsel(x - this.seCorner.x, this.seCorner.x, x)
        let y = fsel(pos.y - this.nwCorner.y, pos.y, this.nwCorner.y)
        y = fsel(y - this.seCorner.y, this.seCorner.y, y)
        return vec(x, y, this.getZ(x, y))
    }

    /** Shortest distance squared between point and this area. */
    getDistanceSquaredToPoint(pos: Vector): number {
        const nw = this.nwCorner
        const se = this.seCorner
        if (pos.x < nw.x) {
            if (pos.y < nw.y) return vlengthSqr(vsub(nw, pos))
            if (pos.y > se.y) return vlengthSqr(vec(nw.x - pos.x, se.y - pos.y, this.swZ - pos.z))
            const d = nw.x - pos.x
            return d * d
        }
        if (pos.x > se.x) {
            if (pos.y < nw.y) return vlengthSqr(vec(se.x - pos.x, nw.y - pos.y, this.neZ - pos.z))
            if (pos.y > se.y) return vlengthSqr(vsub(se, pos))
            const d = pos.x - se.x
            return d * d
        }
        if (pos.y < nw.y) {
            const d = nw.y - pos.y
            return d * d
        }
        if (pos.y > se.y) {
            const d = pos.y - se.y
            return d * d
        }
        const d = this.getZAt(pos) - pos.z
        return d * d
    }

    /** True if `pos` is within the 2D extents of the area (grown by `tolerance`). */
    isOverlapping(pos: Vector, tolerance = 0): boolean {
        return (
            pos.x + tolerance >= this.nwCorner.x &&
            pos.x - tolerance <= this.seCorner.x &&
            pos.y + tolerance >= this.nwCorner.y &&
            pos.y - tolerance <= this.seCorner.y
        )
    }

    /** True if the point is on or above this area, but no others (Valve's `CNavArea::Contains`). */
    contains(pos: Vector): boolean {
        if (!this.isOverlapping(pos)) return false

        // the point overlaps us, check that it is above us, but not above any areas that overlap us
        const myZ = this.getZAt(pos)

        // allow nav area to be as much as a step height above the given position
        if (myZ - StepHeight > pos.z) return false

        return this.mesh.forAllAreasOverlappingExtent(this.getExtent(), area => {
            if (area === this) return true
            if (!area.isOverlapping(pos)) return true
            const theirZ = area.getZAt(pos)
            if (theirZ > pos.z) return true // they are above the point
            if (theirZ > myZ) return false // we are below an area that is beneath the given position
            return true
        })
    }

    /** Return true if given area is connected in given direction (omit the direction to check them all, including ladders). */
    isConnected(area: NavArea, dir: number = NUM_DIRECTIONS): boolean {
        // we are connected to ourself
        if (area === this) return true

        if (dir === NUM_DIRECTIONS) {
            for (let d = 0; d < NUM_DIRECTIONS; ++d) {
                if (findConnect(this.connect[asDir(d)], area) >= 0) return true
            }
            for (const ladder of this.ladder[LADDER_UP]) {
                if (ladder.topBehindArea === area || ladder.topForwardArea === area || ladder.topLeftArea === area || ladder.topRightArea === area) {
                    return true
                }
            }
            for (const ladder of this.ladder[LADDER_DOWN]) {
                if (ladder.bottomArea === area) return true
            }
            return false
        }

        return findConnect(this.connect[asDir(dir)], area) >= 0
    }

    /** Surface normal from the NW corner (or the SE corner when `alternate`). */
    computeNormal(alternate = false): Vector {
        let u: Vector
        let v: Vector
        if (!alternate) {
            u = vec(this.seCorner.x - this.nwCorner.x, 0, this.neZ - this.nwCorner.z)
            v = vec(0, this.seCorner.y - this.nwCorner.y, this.swZ - this.nwCorner.z)
        } else {
            u = vec(this.nwCorner.x - this.seCorner.x, 0, this.swZ - this.seCorner.z)
            v = vec(0, this.nwCorner.y - this.seCorner.y, this.neZ - this.seCorner.z)
        }
        const normal = vcross(u, v)
        vnormalize(normal)
        return normal
    }

    /**
     * Compute the "portal" between this area and an adjacent one: the center of the shared edge opening and the
     * half-width of the opening.
     */
    computePortal(to: NavArea, dir: NavDirType): { center: Vector; halfWidth: number } {
        const center = vec(0, 0, 0)
        let halfWidth: number
        if (dir === NORTH || dir === SOUTH) {
            center.y = dir === NORTH ? this.nwCorner.y : this.seCorner.y

            let left = Math.max(this.nwCorner.x, to.nwCorner.x)
            let right = Math.min(this.seCorner.x, to.seCorner.x)

            // clamp to our extent in case areas are disjoint
            if (left < this.nwCorner.x) left = this.nwCorner.x
            else if (left > this.seCorner.x) left = this.seCorner.x
            if (right < this.nwCorner.x) right = this.nwCorner.x
            else if (right > this.seCorner.x) right = this.seCorner.x

            center.x = (left + right) / 2.0
            halfWidth = (right - left) / 2.0
        } else {
            center.x = dir === WEST ? this.nwCorner.x : this.seCorner.x

            let top = Math.max(this.nwCorner.y, to.nwCorner.y)
            let bottom = Math.min(this.seCorner.y, to.seCorner.y)

            if (top < this.nwCorner.y) top = this.nwCorner.y
            else if (top > this.seCorner.y) top = this.seCorner.y
            if (bottom < this.nwCorner.y) bottom = this.nwCorner.y
            else if (bottom > this.seCorner.y) bottom = this.seCorner.y

            center.y = (top + bottom) / 2.0
            halfWidth = (bottom - top) / 2.0
        }
        center.z = this.getZ(center.x, center.y)
        return { center, halfWidth }
    }

    /** Closest point to `fromPos` within the portal from this area to `to`. */
    computeClosestPointInPortal(to: NavArea, dir: NavDirType, fromPos: Vector): Vector {
        const margin = GenerationStepSize
        const closePos = vec(0, 0, 0)

        if (dir === NORTH || dir === SOUTH) {
            closePos.y = dir === NORTH ? this.nwCorner.y : this.seCorner.y

            const left = Math.max(this.nwCorner.x, to.nwCorner.x)
            const right = Math.min(this.seCorner.x, to.seCorner.x)

            // keep margin if against edge
            let leftMargin = to.isEdge(WEST) ? left + margin : left
            let rightMargin = to.isEdge(EAST) ? right - margin : right

            // if area is narrow, margins may have crossed
            if (leftMargin > rightMargin) {
                const mid = (left + right) / 2.0
                leftMargin = mid
                rightMargin = mid
            }

            if (fromPos.x < leftMargin) closePos.x = leftMargin
            else if (fromPos.x > rightMargin) closePos.x = rightMargin
            else closePos.x = fromPos.x

            // Not in Valve's code: stay on our edge if the areas are diagonal to each other (see computePortal)
            closePos.x = Math.min(Math.max(closePos.x, this.nwCorner.x), this.seCorner.x)
        } else {
            closePos.x = dir === WEST ? this.nwCorner.x : this.seCorner.x

            const top = Math.max(this.nwCorner.y, to.nwCorner.y)
            const bottom = Math.min(this.seCorner.y, to.seCorner.y)

            let topMargin = to.isEdge(NORTH) ? top + margin : top
            let bottomMargin = to.isEdge(SOUTH) ? bottom - margin : bottom

            if (topMargin > bottomMargin) {
                const mid = (top + bottom) / 2.0
                topMargin = mid
                bottomMargin = mid
            }

            if (fromPos.y < topMargin) closePos.y = topMargin
            else if (fromPos.y > bottomMargin) closePos.y = bottomMargin
            else closePos.y = fromPos.y

            closePos.y = Math.min(Math.max(closePos.y, this.nwCorner.y), this.seCorner.y)
        }

        closePos.z = this.getZ(closePos.x, closePos.y)
        return closePos
    }

    /** True if there are no bi-directional links on the given side. */
    isEdge(dir: NavDirType): boolean {
        for (const connect of this.connect[dir]) {
            if (connect.area.isConnected(this, OppositeDirection(dir))) return false
        }
        return true
    }

    // ------------------------------------------------------------------------------------------------
    // Internal (generation / editing)
    // ------------------------------------------------------------------------------------------------

    /** @internal */
    private computeInverseSize(): void {
        if (this.seCorner.x - this.nwCorner.x > 0.0 && this.seCorner.y - this.nwCorner.y > 0.0) {
            this.invDxCorners = 1.0 / (this.seCorner.x - this.nwCorner.x)
            this.invDyCorners = 1.0 / (this.seCorner.y - this.nwCorner.y)
        } else {
            this.invDxCorners = 0
            this.invDyCorners = 0
        }
    }

    /** @internal */
    private computeCenter(): void {
        this.centerPos = vec((this.nwCorner.x + this.seCorner.x) / 2.0, (this.nwCorner.y + this.seCorner.y) / 2.0, (this.nwCorner.z + this.seCorner.z) / 2.0)
    }

    /** Build a nav area given the positions of its four corners. @internal */
    build(nwCorner: Vector, neCorner: Vector, seCorner: Vector, swCorner: Vector): void {
        this.nwCorner = vcopy(nwCorner)
        this.seCorner = vcopy(seCorner)
        this.computeCenter()
        this.neZ = neCorner.z
        this.swZ = swCorner.z
        this.computeInverseSize()
    }

    /** Used during generation phase to build nav areas from sampled nodes. @internal */
    buildFromNodes(nwNode: NavNode, neNode: NavNode, seNode: NavNode, swNode: NavNode): void {
        this.nwCorner = vcopy(nwNode.pos)
        this.seCorner = vcopy(seNode.pos)
        this.computeCenter()
        this.neZ = neNode.pos.z
        this.swZ = swNode.pos.z

        this.node[NORTH_WEST] = nwNode
        this.node[NORTH_EAST] = neNode
        this.node[SOUTH_EAST] = seNode
        this.node[SOUTH_WEST] = swNode

        this.computeInverseSize()

        // mark internal nodes as part of this area
        this.assignNodes(this)
    }

    /** Extent of the area (XY from the corners, Z from all four corner heights). @internal */
    getExtent(): Extent {
        const lo = vcopy(this.nwCorner)
        const hi = vcopy(this.seCorner)
        lo.z = Math.min(lo.z, this.nwCorner.z, this.seCorner.z, this.neZ, this.swZ)
        hi.z = Math.max(hi.z, this.nwCorner.z, this.seCorner.z, this.neZ, this.swZ)
        return { lo, hi }
    }

    /** returns the closest node along the given edge to the given point @internal */
    findClosestNode(pos: Vector, dir: NavDirType): NavNode | null {
        if (!this.hasNodes()) return null

        let bestNode: NavNode | null = null
        let bestDistanceSq = Number.MAX_VALUE
        for (const node of this.getNodes(dir)) {
            const dx = pos.x - node.pos.x
            const dy = pos.y - node.pos.y
            const dz = pos.z - node.pos.z
            const distSq = dx * dx + dy * dy + dz * dz
            if (distSq < bestDistanceSq) {
                bestDistanceSq = distSq
                bestNode = node
            }
        }
        return bestNode
    }

    /** nodes along the given edge @internal */
    getNodes(dir: NavDirType): NavNode[] {
        let startCorner: NavCornerType
        let endCorner: NavCornerType
        let traversalDirection: NavDirType
        switch (dir) {
            case NORTH:
                startCorner = NORTH_WEST
                endCorner = NORTH_EAST
                traversalDirection = EAST
                break
            case SOUTH:
                startCorner = SOUTH_WEST
                endCorner = SOUTH_EAST
                traversalDirection = EAST
                break
            case EAST:
                startCorner = NORTH_EAST
                endCorner = SOUTH_EAST
                traversalDirection = SOUTH
                break
            case WEST:
                startCorner = NORTH_WEST
                endCorner = SOUTH_WEST
                traversalDirection = SOUTH
                break
        }

        const nodes: NavNode[] = []
        let node = this.node[startCorner]
        for (; node && node !== this.node[endCorner]; node = node.getConnectedNode(traversalDirection)) nodes.push(node)
        if (node && node === this.node[endCorner]) nodes.push(node)
        return nodes
    }

    /** @internal */
    resetNodes(): void {
        for (let i = 0; i < NUM_CORNERS; ++i) this.node[asDir(i)] = null
    }

    /** @internal */
    hasNodes(): boolean {
        return this.node[0] !== null || this.node[1] !== null || this.node[2] !== null || this.node[3] !== null
    }

    /** Invoked when an area is going away - remove any references we have to it. @internal */
    onDestroyNotify(dead: NavArea): void {
        for (let d = 0; d < NUM_DIRECTIONS; ++d) {
            removeConnect(this.connect[asDir(d)], dead)
            removeConnect(this.incomingConnect[asDir(d)], dead)
        }
    }

    /** @internal */
    onDestroyNotifyLadder(dead: NavLadder): void {
        this.disconnectLadder(dead)
    }

    /** Connect this area to given area in given direction. @internal */
    connectTo(area: NavArea, dir: NavDirType): void {
        // don't allow self-referential connections
        if (area === this) return

        // check if already connected
        if (findConnect(this.connect[dir], area) >= 0) return

        const length = vlength(vsub(area.centerPos, this.centerPos))
        this.connect[dir].push({ area, length })
        removeConnect(this.incomingConnect[dir], area)

        const dirOpposite = OppositeDirection(dir)
        if (findConnect(area.connect[dirOpposite], this) < 0) area.addIncomingConnection(this, dirOpposite)
    }

    /** Connect this area to given ladder. @internal */
    connectToLadder(ladder: NavLadder): void {
        const center = (ladder.top.z + ladder.bottom.z) * 0.5
        this.disconnectLadder(ladder) // just in case
        if (this.centerPos.z > center) this.addLadderDown(ladder)
        else this.addLadderUp(ladder)
    }

    /** Disconnect this area from given area. @internal */
    disconnect(area: NavArea): void {
        // Valve quirk: the C++ uses one NavConnect both as the search key and to remove the incoming entry, and
        // overwrites it with `this` in the one-way case. Every later direction then searches for `this` (never
        // present), so after a one-way removal any further links to `area` are left in place.
        let key: NavArea = area
        for (let i = 0; i < NUM_DIRECTIONS; i++) {
            const dir = asDir(i)
            const dirOpposite = OppositeDirection(dir)
            const index = findConnect(this.connect[dir], key)
            if (index >= 0) {
                this.connect[dir].splice(index, 1)
                if (area.isConnected(this, dirOpposite)) {
                    this.addIncomingConnection(area, dir)
                } else {
                    key = this
                    removeConnect(area.incomingConnect[dirOpposite], key)
                }
            }
        }
    }

    /** @internal */
    disconnectLadder(ladder: NavLadder): void {
        removeLadder(this.ladder[LADDER_UP], ladder)
        removeLadder(this.ladder[LADDER_DOWN], ladder)
    }

    /** @internal */
    addLadderUp(ladder: NavLadder): void {
        this.disconnectLadder(ladder)
        this.ladder[LADDER_UP].push(ladder)
    }

    /** @internal */
    addLadderDown(ladder: NavLadder): void {
        this.disconnectLadder(ladder)
        this.ladder[LADDER_DOWN].push(ladder)
    }

    /** The area 'source' is connected to us along our 'incomingEdgeDir' edge. @internal */
    addIncomingConnection(source: NavArea, incomingEdgeDir: NavDirType): void {
        if (findConnect(this.incomingConnect[incomingEdgeDir], source) < 0) {
            this.incomingConnect[incomingEdgeDir].push({ area: source, length: vlength(vsub(source.centerPos, this.centerPos)) })
        }
    }

    /** Recompute internal data once nodes have been adjusted during merge, then destroy adjArea. @internal */
    finishMerge(adjArea: NavArea): void {
        const nw = this.node[NORTH_WEST]
        const se = this.node[SOUTH_EAST]
        const ne = this.node[NORTH_EAST]
        const sw = this.node[SOUTH_WEST]
        if (!nw || !se || !ne || !sw) throw new Error("finishMerge: area is missing corner nodes")

        // update extent
        this.nwCorner = vcopy(nw.pos)
        this.seCorner = vcopy(se.pos)
        this.computeCenter()
        this.neZ = ne.pos.z
        this.swZ = sw.pos.z
        this.computeInverseSize()

        // reassign the adjacent area's internal nodes to the final area
        adjArea.assignNodes(this)

        // merge adjacency links - we gain all the connections that adjArea had
        this.mergeAdjacentConnections(adjArea)

        // remove subsumed adjacent area
        this.mesh.removeFromAreaList(adjArea)
        this.mesh.destroyArea(adjArea)
    }

    /** For merging with "adjArea" - pick up all of "adjArea"s connections. @internal */
    mergeAdjacentConnections(adjArea: NavArea): void {
        // merge adjacency links - we gain all the connections that adjArea had
        for (let dir = 0; dir < NUM_DIRECTIONS; dir++) {
            const list = adjArea.connect[asDir(dir)]
            for (let it = 0; it < list.length; ++it) {
                const connect = list[it]
                if (connect && connect.area !== adjArea && connect.area !== this) this.connectTo(connect.area, asDir(dir))
            }
        }

        // remove any references from this area to the adjacent area, since it is now part of us
        this.disconnect(adjArea)

        // Change other references to adjArea to refer instead to us.
        const areas = this.mesh.areaList
        for (let it = 0; it < areas.length; ++it) {
            const area = areas[it]
            if (!area || area === this || area === adjArea) continue

            for (let dir = 0; dir < NUM_DIRECTIONS; dir++) {
                // check if there are any references to adjArea in this direction
                if (findConnect(area.connect[asDir(dir)], adjArea) >= 0) {
                    area.disconnect(adjArea)
                    area.disconnect(this)
                    area.connectTo(this, asDir(dir))
                }
            }
        }

        // We gain all ladder connections adjArea had
        for (let dir = 0; dir < 2; ++dir) {
            const list = adjArea.ladder[dir as 0 | 1]
            for (let it = 0; it < list.length; ++it) {
                const ladder = list[it]
                if (ladder) this.connectToLadder(ladder)
            }
        }

        // All ladders that point to adjArea should point to us now
        for (const ladder of this.mesh.ladderList) {
            if (ladder.topForwardArea === adjArea) ladder.topForwardArea = this
            if (ladder.topRightArea === adjArea) ladder.topRightArea = this
            if (ladder.topLeftArea === adjArea) ladder.topLeftArea = this
            if (ladder.topBehindArea === adjArea) ladder.topBehindArea = this
            if (ladder.bottomArea === adjArea) ladder.bottomArea = this
        }
    }

    /** Assign internal nodes (not the east or south border nodes) to the given area. @internal */
    assignNodes(area: NavArea): void {
        let horizLast = this.node[NORTH_EAST]
        for (let vertNode = this.node[NORTH_WEST]; vertNode && vertNode !== this.node[SOUTH_WEST]; vertNode = vertNode.getConnectedNode(SOUTH)) {
            for (let horizNode: NavNode | null = vertNode; horizNode && horizNode !== horizLast; horizNode = horizNode.getConnectedNode(EAST)) {
                horizNode.area = area
            }
            horizLast = horizLast ? horizLast.getConnectedNode(SOUTH) : null
        }
    }

    /**
     * Split this area into two areas at the given edge, preserving all adjacency connections.
     * This area is destroyed. Returns the two new areas, or null if the split was not possible.
     * @internal
     */
    splitEdit(splitAlongX: boolean, splitEdge: number): { alpha: NavArea; beta: NavArea } | null {
        let alpha: NavArea
        let beta: NavArea

        if (splitAlongX) {
            // don't do split if at edge of area
            if (splitEdge <= this.nwCorner.y + 1.0) return null
            if (splitEdge >= this.seCorner.y - 1.0) return null

            alpha = this.mesh.createArea()
            alpha.nwCorner = vcopy(this.nwCorner)
            alpha.seCorner = vec(this.seCorner.x, splitEdge, 0)
            alpha.seCorner.z = this.getZAt(alpha.seCorner)

            beta = this.mesh.createArea()
            beta.nwCorner = vec(this.nwCorner.x, splitEdge, 0)
            beta.nwCorner.z = this.getZAt(beta.nwCorner)
            beta.seCorner = vcopy(this.seCorner)

            alpha.connectTo(beta, SOUTH)
            beta.connectTo(alpha, NORTH)

            this.finishSplitEdit(alpha, SOUTH)
            this.finishSplitEdit(beta, NORTH)
        } else {
            if (splitEdge <= this.nwCorner.x + 1.0) return null
            if (splitEdge >= this.seCorner.x - 1.0) return null

            alpha = this.mesh.createArea()
            alpha.nwCorner = vcopy(this.nwCorner)
            alpha.seCorner = vec(splitEdge, this.seCorner.y, 0)
            alpha.seCorner.z = this.getZAt(alpha.seCorner)

            beta = this.mesh.createArea()
            beta.nwCorner = vec(splitEdge, this.nwCorner.y, 0)
            beta.nwCorner.z = this.getZAt(beta.nwCorner)
            beta.seCorner = vcopy(this.seCorner)

            alpha.connectTo(beta, EAST)
            beta.connectTo(alpha, WEST)

            this.finishSplitEdit(alpha, EAST)
            this.finishSplitEdit(beta, WEST)
        }

        // For every ladder we pointed to, alpha or beta should point to it, based on their distance to the ladder
        for (let dir = 0; dir < 2; ++dir) {
            const list = this.ladder[dir as 0 | 1]
            for (let it = 0; it < list.length; ++it) {
                const ladder = list[it]
                if (!ladder) continue
                const alphaDistance = alpha.getDistanceSquaredToPoint(ladder.top)
                const betaDistance = beta.getDistanceSquaredToPoint(ladder.top)
                if (alphaDistance < betaDistance) alpha.connectToLadder(ladder)
                else beta.connectToLadder(ladder)
            }
        }

        // For every ladder that pointed to us, connect that ladder to the closer of alpha and beta
        for (const ladder of this.mesh.ladderList) ladder.onSplit(this, alpha, beta)

        // remove original area
        this.mesh.removeFromAreaList(this)
        this.mesh.destroyArea(this)

        return { alpha, beta }
    }

    /**
     * Given the portion of the original area, update its internal data.
     * The "ignoreEdge" direction defines the side of the original area that the new area does not include.
     * @internal
     */
    private finishSplitEdit(newArea: NavArea, ignoreEdge: NavDirType): void {
        newArea.inheritAttributes(this)

        newArea.computeCenter()

        newArea.neZ = this.getZ(newArea.seCorner.x, newArea.nwCorner.y)
        newArea.swZ = this.getZ(newArea.nwCorner.x, newArea.seCorner.y)

        // NOTE: Valve tests the original area's size here, not the new area's.
        if (this.seCorner.x - this.nwCorner.x > 0.0 && this.seCorner.y - this.nwCorner.y > 0.0) {
            newArea.invDxCorners = 1.0 / (newArea.seCorner.x - newArea.nwCorner.x)
            newArea.invDyCorners = 1.0 / (newArea.seCorner.y - newArea.nwCorner.y)
        } else {
            newArea.invDxCorners = 0
            newArea.invDyCorners = 0
        }

        // connect to adjacent areas
        for (let d = 0; d < NUM_DIRECTIONS; ++d) {
            if (d === ignoreEdge) continue
            const dir = asDir(d)

            const count = this.getAdjacentCount(dir)
            for (let a = 0; a < count; ++a) {
                const adj = this.getAdjacentArea(dir, a)
                if (!adj) continue

                if (dir === NORTH || dir === SOUTH) {
                    if (newArea.isOverlappingX(adj)) {
                        newArea.connectTo(adj, dir)
                        // add reciprocal connection if needed
                        if (adj.isConnected(this, OppositeDirection(dir))) adj.connectTo(newArea, OppositeDirection(dir))
                    }
                } else if (newArea.isOverlappingY(adj)) {
                    newArea.connectTo(adj, dir)
                    if (adj.isConnected(this, OppositeDirection(dir))) adj.connectTo(newArea, OppositeDirection(dir))
                }

                // NOTE: in Valve's code the incoming connection pass is nested inside this loop, so it only runs when
                // the direction has at least one outgoing connection.
                const incoming = this.incomingConnect[dir]
                for (let i = 0; i < incoming.length; i++) {
                    const incomingArea = incoming[i]?.area
                    if (!incomingArea) continue
                    if (dir === NORTH || dir === SOUTH) {
                        if (newArea.isOverlappingX(incomingArea)) incomingArea.connectTo(newArea, OppositeDirection(dir))
                    } else if (newArea.isOverlappingY(incomingArea)) {
                        incomingArea.connectTo(newArea, OppositeDirection(dir))
                    }
                }
            }
        }

        this.mesh.areaList.push(newArea)
        this.mesh.addNavArea(newArea)

        // Assign nodes
        if (this.hasNodes()) {
            // first give it all our nodes...
            newArea.node[NORTH_WEST] = this.node[NORTH_WEST]
            newArea.node[NORTH_EAST] = this.node[NORTH_EAST]
            newArea.node[SOUTH_EAST] = this.node[SOUTH_EAST]
            newArea.node[SOUTH_WEST] = this.node[SOUTH_WEST]

            // ... then pull in one edge...
            let dir: NavDirType = NORTH
            let corner: [NavCornerType, NavCornerType] = [NORTH_WEST, NORTH_WEST]
            switch (ignoreEdge) {
                case NORTH:
                    dir = SOUTH
                    corner = [NORTH_WEST, NORTH_EAST]
                    break
                case SOUTH:
                    dir = NORTH
                    corner = [SOUTH_WEST, SOUTH_EAST]
                    break
                case EAST:
                    dir = WEST
                    corner = [NORTH_EAST, SOUTH_EAST]
                    break
                case WEST:
                    dir = EAST
                    corner = [NORTH_WEST, SOUTH_WEST]
                    break
            }

            for (;;) {
                const first = newArea.node[corner[0]]
                if (!first || newArea.isOverlapping(first.pos, GenerationStepSize / 2)) break
                for (let i = 0; i < 2; ++i) {
                    const cornerType = corner[i as 0 | 1]
                    newArea.node[cornerType] = newArea.node[cornerType]?.getConnectedNode(dir) ?? null
                }
            }

            const nw = newArea.node[NORTH_WEST]
            const ne = newArea.node[NORTH_EAST]
            const sw = newArea.node[SOUTH_WEST]
            const se = newArea.node[SOUTH_EAST]
            if (nw && ne && sw && se) {
                // assign internal nodes...
                newArea.assignNodes(newArea)

                // ... and grab the node heights for our corner heights.
                newArea.neZ = ne.pos.z
                newArea.nwCorner.z = nw.pos.z
                newArea.swZ = sw.pos.z
                newArea.seCorner.z = se.pos.z
            } else {
                // Valve's code would dereference a null node here; treat the area as node-less instead.
                newArea.resetNodes()
            }
        }
    }

    /** @internal */
    inheritAttributes(first: NavArea): void {
        this.attributeFlags |= first.attributeFlags
    }

    /** Return true if area is more or less square (used to prevent long, thin, areas). @internal */
    isRoughlySquare(): boolean {
        const aspect = this.sizeX / this.sizeY
        const maxAspect = 3.01
        const minAspect = 1.0 / maxAspect
        return !(aspect < minAspect || aspect > maxAspect)
    }

    /** Return true if 'area' overlaps our 2D extents. @internal */
    isOverlappingArea(area: NavArea): boolean {
        return area.nwCorner.x < this.seCorner.x && area.seCorner.x > this.nwCorner.x && area.nwCorner.y < this.seCorner.y && area.seCorner.y > this.nwCorner.y
    }

    /** @internal */
    isOverlappingX(area: NavArea): boolean {
        return area.nwCorner.x < this.seCorner.x && area.seCorner.x > this.nwCorner.x
    }

    /** @internal */
    isOverlappingY(area: NavArea): boolean {
        return area.nwCorner.y < this.seCorner.y && area.seCorner.y > this.nwCorner.y
    }

    /** Returns true if area completely contains other area. @internal */
    containsArea(area: NavArea): boolean {
        return (
            this.nwCorner.x <= area.nwCorner.x &&
            this.seCorner.x >= area.seCorner.x &&
            this.nwCorner.y <= area.nwCorner.y &&
            this.seCorner.y >= area.seCorner.y &&
            this.nwCorner.z <= area.nwCorner.z &&
            this.seCorner.z >= area.seCorner.z
        )
    }

    /** Removes all connections in directions to left and right of specified direction. @internal */
    removeOrthogonalConnections(dir: NavDirType): void {
        for (const side of [DirectionLeft(dir), DirectionRight(dir)]) {
            while (this.getAdjacentCount(side) > 0) {
                const adj = this.getAdjacentArea(side, 0)
                if (!adj) break
                const before = this.getAdjacentCount(side)
                this.disconnect(adj)
                adj.disconnect(this)
                // Valve's loop never ends when disconnect() leaves the link in place (see the quirk in disconnect);
                // stop instead of hanging.
                if (this.getAdjacentCount(side) >= before) break
            }
        }
    }

    /** @internal */
    private isOnDisplacement(): boolean {
        return this.node.some(node => node?.isOnDisplacement === true)
    }

    /** Return true if the area is approximately flat, using normals computed from opposite corners. @internal */
    isFlat(coplanarSlopeLimit: number, coplanarSlopeLimitDisplacement: number): boolean {
        const normal = this.computeNormal()
        const otherNormal = this.computeNormal(true)
        const tolerance = this.isOnDisplacement() ? coplanarSlopeLimitDisplacement : coplanarSlopeLimit
        return vdot(normal, otherNormal) > tolerance
    }

    /** Return true if this area and given area are approximately co-planar. @internal */
    isCoplanar(area: NavArea, coplanarSlopeLimit: number, coplanarSlopeLimitDisplacement: number): boolean {
        const isOnDisplacement = this.isOnDisplacement()
        if (!isOnDisplacement && !this.isFlat(coplanarSlopeLimit, coplanarSlopeLimitDisplacement)) return false

        if (!area.isOnDisplacement() && !area.isFlat(coplanarSlopeLimit, coplanarSlopeLimitDisplacement)) return false

        // compute our unit surface normal
        const normal = this.computeNormal()
        const otherNormal = area.computeNormal()

        // can only merge areas that are nearly planar, to ensure areas do not differ from underlying geometry much
        const tolerance = isOnDisplacement ? coplanarSlopeLimitDisplacement : coplanarSlopeLimit
        return vdot(normal, otherNormal) > tolerance
    }

    /** @internal */
    isAbleToMergeWith(other: NavArea): boolean {
        if (!this.hasNodes() || (this.attributeFlags & NavAttribute.NO_MERGE) !== 0) return false
        if (!other.hasNodes() || (other.attributeFlags & NavAttribute.NO_MERGE) !== 0) return false
        return true
    }
}
