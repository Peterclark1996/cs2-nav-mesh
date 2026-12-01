/**
 * Port of Valve's `CNavNode` (Source SDK 2013 `nav_node.cpp`): the sample points the generator walks the map with.
 */
import type { NavArea } from "../area.js"
import {
    asCorner,
    CornerToVector2D,
    EAST,
    GenerationStepSize,
    HalfHumanWidth,
    HumanCrouchHeight,
    HumanHeight,
    JumpCrouchHeight,
    NavAttribute,
    type NavCornerType,
    type NavDirType,
    NavTraceMaxs,
    NavTraceMins,
    NUM_CORNERS,
    OppositeDirection,
    SOUTH
} from "../constants.js"
import { type Vector, vcopy, vec } from "../math.js"
import type { NavWorld } from "../world.js"

export class NavNode {
    readonly pos: Vector
    readonly normal: Vector
    readonly id: number

    /** links to north, east, south and west; null if no link */
    readonly to: [NavNode | null, NavNode | null, NavNode | null, NavNode | null] = [null, null, null, null]
    /** obstacle height (delta from node z) that must be climbed to reach the next node in this direction */
    readonly obstacleHeight: [number, number, number, number] = [0, 0, 0, 0]
    /** distance along this direction to reach the beginning of the obstacle */
    readonly obstacleStartDist: [number, number, number, number] = [0, 0, 0, 0]
    /** distance along this direction to reach the end of the obstacle */
    readonly obstacleEndDist: [number, number, number, number] = [0, 0, 0, 0]

    attributeFlags = 0
    /** bit per direction that has been searched */
    visited = 0
    /** the node prior to this in the search (a stack) */
    parent: NavNode | null
    isCovered = false
    area: NavArea | null = null

    readonly isBlocked: [boolean, boolean, boolean, boolean] = [false, false, false, false]
    readonly crouch: [boolean, boolean, boolean, boolean] = [false, false, false, false]
    readonly groundHeightAboveNode: [number, number, number, number] = [0, 0, 0, 0]
    readonly isOnDisplacement: boolean

    /** next node at the same x,y (hash chain) */
    nextAtXY: NavNode | null = null

    /**
     * Valve re-runs CheckCrouch every time a neighbour links to this node. It only depends on the node's position and
     * only ever sets flags, so running it again gives the same result - skip the repeats to save traces.
     */
    private crouchChecked = false

    constructor(pos: Vector, normal: Vector, parent: NavNode | null, isOnDisplacement: boolean, id: number) {
        this.pos = vcopy(pos)
        this.normal = vcopy(normal)
        this.parent = parent
        this.isOnDisplacement = isOnDisplacement
        this.id = id
    }

    getConnectedNode(dir: NavDirType): NavNode | null {
        return this.to[dir]
    }

    markAsVisited(dir: NavDirType): void {
        this.visited |= 1 << dir
    }

    hasVisited(dir: NavDirType): boolean {
        return (this.visited & (1 << dir)) !== 0
    }

    /** create a connection FROM this node TO the given node, in the given direction */
    connectTo(node: NavNode, dir: NavDirType, obstacleHeight: number, obstacleStartDist: number, obstacleEndDist: number): void {
        this.to[dir] = node
        this.obstacleHeight[dir] = obstacleHeight
        this.obstacleStartDist[dir] = obstacleStartDist
        this.obstacleEndDist[dir] = obstacleEndDist
    }

    /** node is bidirectionally linked to another node in the given direction */
    isBiLinked(dir: NavDirType): boolean {
        const other = this.to[dir]
        return other !== null && other.to[OppositeDirection(dir)] === this
    }

    /** node is the NW corner of a bi-linked quad of nodes */
    isClosedCell(): boolean {
        const east = this.to[EAST]
        const south = this.to[SOUTH]
        return (
            this.isBiLinked(SOUTH) &&
            this.isBiLinked(EAST) &&
            east !== null &&
            south !== null &&
            east.isBiLinked(SOUTH) &&
            south.isBiLinked(EAST) &&
            east.to[SOUTH] === south.to[EAST]
        )
    }

    cover(): void {
        this.isCovered = true
    }

    /** ground height above node in given corner direction (NUM_CORNERS for highest in any direction) */
    getGroundHeightAboveNode(cornerType: number): number {
        if (cornerType >= 0 && cornerType < NUM_CORNERS) return this.groundHeightAboveNode[asCorner(cornerType)]

        let blockedHeight = 0
        for (let i = 0; i < NUM_CORNERS; ++i) blockedHeight = Math.max(blockedHeight, this.groundHeightAboveNode[asCorner(i)])
        return blockedHeight
    }

    isBlockedInAnyDirection(): boolean {
        return this.isBlocked[0] || this.isBlocked[1] || this.isBlocked[2] || this.isBlocked[3]
    }

    /** Look up to JumpCrouchHeight in the air to see if we can fit a whole HumanHeight box */
    private testForCrouchArea(world: NavWorld, cornerNum: NavCornerType, mins: Vector, maxs: Vector): boolean {
        let start = vcopy(this.pos)
        const end = vcopy(start)
        end.z += JumpCrouchHeight
        let tr = world.traceHull(start, end, NavTraceMins, NavTraceMaxs, "walkable")

        const maxHeight = tr.endPos.z - start.z
        const realMaxs = vcopy(maxs)

        for (let height = 0; height <= maxHeight; height += 1.0) {
            start = vcopy(this.pos)
            start.z += height

            realMaxs.z = HumanCrouchHeight
            tr = world.traceHull(start, start, mins, realMaxs, "walkable")
            if (!tr.startSolid) {
                this.groundHeightAboveNode[cornerNum] = start.z - this.pos.z

                // We found a crouch-sized space.  See if we can stand up.
                realMaxs.z = HumanHeight
                tr = world.traceHull(start, start, mins, realMaxs, "walkable")
                return !tr.startSolid
            }
        }

        this.groundHeightAboveNode[cornerNum] = JumpCrouchHeight
        this.isBlocked[cornerNum] = true
        return false
    }

    checkCrouch(world: NavWorld): void {
        if (this.crouchChecked) return
        this.crouchChecked = true

        // For each direction, trace upwards from our best ground height to VEC_HULL_MAX.z to see if we have standing room.
        for (let i = 0; i < NUM_CORNERS; ++i) {
            const corner = asCorner(i)
            const cornerVec = CornerToVector2D(corner)

            // Build a mins/maxs pair for the HumanWidth x HalfHumanWidth box facing the appropriate direction
            const mins = vec(0, 0, 0)
            const maxs = vec(0, 0, 0)
            if (cornerVec.x < 0) mins.x = -HalfHumanWidth
            else if (cornerVec.x > 0) maxs.x = HalfHumanWidth
            if (cornerVec.y < 0) mins.y = -HalfHumanWidth
            else if (cornerVec.y > 0) maxs.y = HalfHumanWidth
            maxs.z = HumanHeight

            if (!this.testForCrouchArea(world, corner, mins, maxs)) {
                // NOTE: Valve replaces (rather than adds to) the attribute flags here.
                this.attributeFlags = NavAttribute.CROUCH
                this.crouch[corner] = true
            }
        }
    }
}

/**
 * The generation-time list of nodes plus the x,y hash Valve uses for `CNavNode::GetNode`.
 * Nodes are kept in creation order; Valve's list is newest-first, so callers iterate `all()` backwards.
 */
export class NavNodeSet {
    private readonly nodes: NavNode[] = []
    private readonly hash = new Map<string, NavNode>()
    private nextId = 1

    get count(): number {
        return this.nodes.length
    }

    create(pos: Vector, normal: Vector, parent: NavNode | null, isOnDisplacement: boolean): NavNode {
        const node = new NavNode(pos, normal, parent, isOnDisplacement, this.nextId++)
        this.nodes.push(node)

        const key = hashKey(node.pos)
        const existing = this.hash.get(key)
        node.nextAtXY = existing ?? null
        this.hash.set(key, node)
        return node
    }

    /** return navigation node at the position, or null if none exists */
    getNode(pos: Vector): NavNode | null {
        const tolerance = 0.45 * GenerationStepSize
        for (let node = this.hash.get(hashKey(pos)) ?? null; node; node = node.nextAtXY) {
            if (Math.abs(node.pos.z - pos.z) < tolerance) return node
        }
        return null
    }

    /** Every node in creation order. (Valve's list is newest first - iterate it backwards to match.) */
    all(): readonly NavNode[] {
        return this.nodes
    }
}

const hashKey = (pos: Vector): string => `${pos.x},${pos.y}`
