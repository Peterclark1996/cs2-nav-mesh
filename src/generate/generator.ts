/**
 * Port of Valve's navigation mesh generation (Source SDK 2013 `nav_generate.cpp`).
 *
 * The structure, iteration order and quirks of the original are kept on purpose - including its known bugs - so the
 * output matches what Valve's generator produces from the same trace results. Places where the original has a bug
 * that is preserved are marked "Valve quirk".
 *
 * Not ported: incremental / simplify generation, the analysis passes that run after the areas are built (hiding,
 * encounter and sniper spots, visibility, lighting - none of which affect the areas or their connections), and the
 * TERROR (Left 4 Dead) only code paths.
 */
import type { NavArea } from "../area.js"
import {
    AddDirectionVector,
    asCorner,
    asDir,
    ClimbUpHeight,
    DeathDrop,
    DirectionLeft,
    DirectionRight,
    DirectionToVector2D,
    DuckHullMaxZ,
    EAST,
    GenerationStepSize,
    GetCornerTypesInDirection,
    HalfHumanHeight,
    HalfHumanWidth,
    HumanCrouchHeight,
    HumanHeight,
    JumpCrouchHeight,
    MaxTraversableHeight,
    MinObstacleAreaWidth,
    NavAttribute,
    type NavCornerType,
    type NavDirType,
    NavTraceMaxs,
    NavTraceMins,
    NORTH,
    NORTH_EAST,
    NORTH_WEST,
    NUM_CORNERS,
    NUM_DIRECTIONS,
    OppositeDirection,
    RoundToUnits,
    SnapToGrid,
    SOUTH,
    SOUTH_EAST,
    SOUTH_WEST,
    StepHeight,
    WEST
} from "../constants.js"
import type { NavLadder } from "../ladder.js"
import { toInt, type Vector, vadd, vcopy, vdist2DSqr, vdot, vec, vequals, vlength, vlengthSqr, vnormalize, vscale, vsub } from "../math.js"
import type { NavMesh } from "../mesh.js"
import type { NavTraceResult, NavWorld } from "../world.js"
import { type NavBlocker, NavBlockerSet } from "./blockers.js"
import { JumpBuilder } from "./jumps.js"
import { type NavNode, NavNodeSet } from "./node.js"

/** The generation console variables, with Valve's defaults. */
export interface NavGenerationSettings {
    /** `nav_slope_limit`: the ground normal's Z must be greater than this for areas to be generated. */
    slopeLimit: number
    /** `nav_slope_tolerance`: the ground normal's Z must be this close to the area's normal Z. */
    slopeTolerance: number
    /** `nav_coplanar_slope_limit`: areas are only merged if their normals' dot product is above this. */
    coplanarSlopeLimit: number
    /** `nav_coplanar_slope_limit_displacement`: as above, for areas on displacements. */
    coplanarSlopeLimitDisplacement: number
    /** `nav_area_max_size`: max area size (in generation steps) created in nav generation. */
    areaMaxSize: number
    /** `nav_displacement_test`: checks for nodes embedded in displacements (0 disables). */
    displacementTest: number
    /** `nav_generate_fencetops`: autogenerate nav areas on fence and obstacle tops. */
    generateFencetops: boolean
    /** `nav_generate_fixup_jump_areas`: convert obsolete jump areas into 2-way connections. */
    fixupJumpAreas: boolean
    /** `nav_generate_jump_connections`: if disabled, don't generate jump connections from jump areas. */
    generateJumpConnections: boolean
    /**
     * Not in Valve's generator: how high a jump can climb, in units. When set, areas are also generated on surfaces
     * too small for Valve's 25 unit grid, connected to everything within a jump.
     * Leave it undefined for Valve's behaviour, which climbs up to `ClimbUpHeight` (58) but skips those.
     */
    jumpHeight?: number
}

export const DEFAULT_GENERATION_SETTINGS: Readonly<NavGenerationSettings> = {
    slopeLimit: 0.7,
    slopeTolerance: 0.1,
    coplanarSlopeLimit: 0.99,
    coplanarSlopeLimitDisplacement: 0.7,
    areaMaxSize: 50,
    displacementTest: 10000,
    generateFencetops: true,
    fixupJumpAreas: true,
    generateJumpConnections: true
}

export type NavGenerationPhase =
    | "idle"
    | "sampling"
    | "creating areas"
    | "connecting"
    | "merging"
    | "splitting"
    | "stairs"
    | "jump areas"
    | "obstacle tops"
    | "fixups"
    | "jumps"
    | "ladders"
    | "done"

interface WalkableSeedSpot {
    pos: Vector
    normal: Vector
}

interface TraceAttempt {
    ok: boolean
    trace: NavTraceResult
}

const FLT_MAX = 3.4028234663852886e38

const STAIRS_NO = 0
const STAIRS_YES = 1
const STAIRS_MAYBE = 2

/** Guard against unbounded recursion in JumpConnector, where Valve's code would overflow the stack. */
const MAX_JUMP_CONNECT_DEPTH = 64

export class NavMeshGenerator {
    readonly mesh: NavMesh
    /** The map with the nav blockers added to it. */
    private readonly world: NavWorld
    /** Just the map, for looking at its geometry rather than moving through it. */
    private readonly mapWorld: NavWorld
    private readonly blockers: NavBlockerSet
    private readonly settings: NavGenerationSettings
    private readonly log: (message: string) => void

    private readonly nodes = new NavNodeSet()
    private readonly seeds: WalkableSeedSpot[] = []
    private seedIdx = 0
    private currentNode: NavNode | null = null
    private generationDir: NavDirType = NORTH
    private phaseValue: NavGenerationPhase = "idle"
    private readonly rejectedPositions = new Map<string, boolean>()
    private readonly validCrouchAreas = new Map<NavNode, boolean>()
    private readonly closedCellRuns = new Map<NavNode, number>()
    private readonly climbHeight: number
    private readonly jumps: JumpBuilder | undefined
    private isSearchingJumps = false

    constructor(
        mesh: NavMesh,
        world: NavWorld,
        settings: Partial<NavGenerationSettings> = {},
        log: (message: string) => void = () => {},
        blockers: readonly NavBlocker[] = []
    ) {
        this.mesh = mesh
        this.mapWorld = world
        this.blockers = new NavBlockerSet(blockers)
        this.world = this.blockers.addToWorld(world)
        this.settings = { ...DEFAULT_GENERATION_SETTINGS, ...settings }
        this.log = log

        const { jumpHeight, slopeLimit } = this.settings
        if (jumpHeight !== undefined && !(jumpHeight >= StepHeight)) throw new Error(`jumpHeight must be at least ${StepHeight}, got ${jumpHeight}`)
        this.climbHeight = jumpHeight ?? ClimbUpHeight
        this.jumps = jumpHeight === undefined ? undefined : new JumpBuilder(mesh, this.world, this.blockers, this.nodes, jumpHeight, slopeLimit)
    }

    get phase(): NavGenerationPhase {
        return this.phaseValue
    }

    get nodeCount(): number {
        return this.nodes.count
    }

    get seedCount(): number {
        return this.seeds.length
    }

    // ------------------------------------------------------------------------------------------------
    // Setup
    // ------------------------------------------------------------------------------------------------

    /**
     * `nav_mark_walkable` / `AddWalkableSeeds`: snap to the sampling grid, find the ground and add a seed.
     * Returns false if no ground was found below the position, or a nav blocker covers it.
     */
    addWalkableSeed(position: Vector): boolean {
        const pos = vec(SnapToGrid(position.x), SnapToGrid(position.y), position.z)
        const ground = this.findGroundForNode(pos)
        if (!ground || this.blockers.isPositionBlocked(ground.pos)) return false

        this.seeds.push({
            pos: vec(RoundToUnits(ground.pos.x, GenerationStepSize), RoundToUnits(ground.pos.y, GenerationStepSize), ground.pos.z),
            normal: ground.normal
        })
        return true
    }

    /**
     * `CNavMesh::CreateLadder( absMin, absMax )`: add a ladder from its world bounds.
     * `facing` is the direction its climbable side faces, worked out from the surrounding walls if not given.
     * A ladder with a nav blocker in the way is left out of the mesh.
     */
    addLadder(absMin: Vector, absMax: Vector, facing?: NavDirType): NavLadder {
        // compute top & bottom of ladder
        const top = vec((absMin.x + absMax.x) / 2.0, (absMin.y + absMax.y) / 2.0, absMax.z)
        const bottom = vec(top.x, top.y, absMin.z)
        const ladder = this.mesh.createLadder(top, bottom)

        const xSize = absMax.x - absMin.x
        const ySize = absMax.y - absMin.y
        const dir = facing ?? this.findLadderFacing(ladder, xSize, ySize)
        ladder.setDir(dir)
        ladder.width = dir === NORTH || dir === SOUTH ? xSize : ySize

        // adjust top and bottom of ladder to make sure they are reachable
        const along = vsub(ladder.top, ladder.bottom)
        const length = vnormalize(along)
        const minLadderClearance = 32.0
        const inc = 10.0

        // adjust bottom to bypass blockages
        for (let t = 0.0; t <= length; t += inc) {
            const on = vadd(ladder.bottom, vscale(along, t))
            const out = vadd(on, vscale(ladder.normal, minLadderClearance))
            const result = this.mapWorld.traceLine(on, out, "solid")
            if (result.fraction === 1.0 && !result.startSolid) {
                ladder.bottom = on
                break
            }
        }

        // adjust top to bypass blockages
        for (let t = 0.0; t <= length; t += inc) {
            const on = vsub(ladder.top, vscale(along, t))
            const out = vadd(on, vscale(ladder.normal, minLadderClearance))
            const result = this.mapWorld.traceLine(on, out, "solid")
            if (result.fraction === 1.0 && !result.startSolid) {
                ladder.top = on
                break
            }
        }

        ladder.length = vlength(vsub(ladder.top, ladder.bottom))
        ladder.setDir(ladder.dir) // now that we've adjusted the top and bottom, re-check the normal

        const bottomPos = vcopy(ladder.bottom)
        const topPos = vcopy(ladder.top)
        AddDirectionVector(bottomPos, ladder.dir, HalfHumanWidth)
        AddDirectionVector(topPos, ladder.dir, HalfHumanWidth)
        if (this.blockers.isMoveBlocked(bottomPos, topPos)) {
            this.log(`Ladder at (${ladder.bottom.x}, ${ladder.bottom.y}, ${ladder.bottom.z}) is blocked, ignoring it.`)
            return ladder
        }

        // Valve calls ConnectGeneratedLadder here as well, but with no areas yet it finds nothing.
        this.mesh.ladderList.push(ladder)
        return ladder
    }

    /** Determine which way a ladder faces - assumes "normal" runged ladder, wider than it is deep. */
    private findLadderFacing(ladder: NavLadder, xSize: number, ySize: number): NavDirType {
        const facesNorthSouth = xSize > ySize
        const wallOnPositiveSide = facesNorthSouth ? NORTH : WEST
        const wallOnNegativeSide = facesNorthSouth ? SOUTH : EAST
        const sideways = (distance: number): Vector => (facesNorthSouth ? vec(0.0, distance, 0.0) : vec(distance, 0.0, 0.0))

        // Not in Valve's code, which corrects its guess below with the climbable surface's normal. cs_script can't see
        // that, so look for the wall the ladder is mounted on: the side with the nearest wall, over a few heights.
        const halfDepth = (facesNorthSouth ? ySize : xSize) / 2.0
        let positiveDistance = 0.0
        let negativeDistance = 0.0
        for (const t of [0.25, 0.5, 0.75]) {
            const on = vadd(ladder.bottom, vscale(vsub(ladder.top, ladder.bottom), t))
            positiveDistance += this.ladderWallDistance(on, sideways(1.0), halfDepth)
            negativeDistance += this.ladderWallDistance(on, sideways(-1.0), halfDepth)
        }
        if (Math.abs(positiveDistance - negativeDistance) > 1.0) {
            return positiveDistance < negativeDistance ? wallOnPositiveSide : wallOnNegativeSide
        }

        // Inconclusive (freestanding, or equally close walls on both sides), so do what Valve does.
        // "pull in" traceline from bottom and top in case ladder abuts floor and/or ceiling
        const from = vadd(vadd(ladder.bottom, sideways(GenerationStepSize)), vec(0.0, 0.0, GenerationStepSize / 2))
        const to = vadd(vadd(ladder.top, sideways(GenerationStepSize)), vec(0.0, 0.0, -GenerationStepSize / 2))
        const result = this.mapWorld.traceLine(from, to, "solid")
        return result.fraction !== 1.0 || result.startSolid ? wallOnPositiveSide : wallOnNegativeSide
    }

    /** Distance from the middle of a ladder to the wall in the given direction, capped just past the ladder's bounds. */
    private ladderWallDistance(on: Vector, direction: Vector, halfDepth: number): number {
        const reach = halfDepth + GenerationStepSize
        const end = vadd(on, vscale(direction, reach))
        const result = this.mapWorld.traceLine(on, end, "solid")
        if (!result.startSolid) return result.fraction * reach

        // the ladder itself is solid or sunk into the wall, so start from just outside its bounds instead
        const outside = halfDepth + 0.1
        const outsideResult = this.mapWorld.traceLine(vadd(on, vscale(direction, outside)), end, "solid")
        return outsideResult.startSolid ? outside : outside + outsideResult.fraction * (reach - outside)
    }

    // ------------------------------------------------------------------------------------------------
    // Driver
    // ------------------------------------------------------------------------------------------------

    /** Run the generation, yielding regularly so it can be spread across ticks. */
    *run(): Generator<void, void, void> {
        if (this.seeds.length === 0) {
            this.log("No valid walkable seed positions.  Cannot generate Navigation Mesh.")
            this.phaseValue = "done"
            return
        }

        this.log("Generating Navigation Mesh...")
        this.phaseValue = "sampling"
        this.log("Sampling walkable space...")
        while (this.sampleStep()) yield

        this.phaseValue = "creating areas"
        this.log("Creating navigation areas from sampled data...")
        yield* this.createNavAreasFromNodes()

        // Valve deletes the nodes once the mesh is saved
        for (const area of this.mesh.areaList) area.resetNodes()

        this.phaseValue = "done"
        this.log(`Generation complete! ${this.mesh.areaList.length} areas from ${this.nodes.count} nodes.`)
    }

    // ------------------------------------------------------------------------------------------------
    // Sampling
    // ------------------------------------------------------------------------------------------------

    /** Return the next walkable seed as a node */
    private getNextWalkableSeedNode(): NavNode | null {
        const spot = this.seeds[this.seedIdx]
        if (!spot) return null
        ++this.seedIdx

        // check if a node exists at this location
        // Valve quirk: returning null here is treated as "seeds exhausted" - the remaining seeds are only used if a
        // ladder end search finds somewhere new to sample from first.
        if (this.nodes.getNode(spot.pos)) return null

        return this.nodes.create(spot.pos, spot.normal, null, false)
    }

    /**
     * Search the world and build a map of possible movements, one step in a cardinal direction at a time.
     * Returns true if sampling needs to continue, or false if done.
     */
    private sampleStep(): boolean {
        // take a step
        for (;;) {
            if (this.currentNode === null && this.isSearchingJumps && this.jumps) {
                const found = this.jumps.searchStep()
                if (found === "done") return false
                this.currentNode = found
                return true
            }

            if (this.currentNode === null) {
                // sampling is complete from current seed, try next one
                this.currentNode = this.getNextWalkableSeedNode()

                if (this.currentNode === null) {
                    // search is exhausted - continue search from ends of ladders
                    for (const ladder of this.mesh.ladderList) {
                        // check ladder bottom
                        this.currentNode = this.ladderEndSearch(ladder.bottom, ladder.dir)
                        if (this.currentNode) break

                        // check ladder top
                        this.currentNode = this.ladderEndSearch(ladder.top, ladder.dir)
                        if (this.currentNode) break
                    }

                    // all seeds exhausted, sampling complete
                    if (this.currentNode === null) {
                        if (!this.jumps) return false
                        // everything that can be walked to is sampled, so look for what can only be jumped to
                        this.isSearchingJumps = true
                        return true
                    }
                }
            }

            const currentNode: NavNode = this.currentNode

            // Take a step from this node
            for (let d = NORTH; d < NUM_DIRECTIONS; d++) {
                const dir = asDir(d)
                if (currentNode.hasVisited(dir)) continue

                // have not searched in this direction yet

                // start at current node position
                const pos = vcopy(currentNode.pos)

                // snap to grid
                let cx = toInt(SnapToGrid(pos.x))
                let cy = toInt(SnapToGrid(pos.y))

                // attempt to move to adjacent node
                switch (dir) {
                    case NORTH:
                        cy -= GenerationStepSize
                        break
                    case SOUTH:
                        cy += GenerationStepSize
                        break
                    case EAST:
                        cx += GenerationStepSize
                        break
                    case WEST:
                        cx -= GenerationStepSize
                        break
                }

                pos.x = cx
                pos.y = cy

                this.generationDir = dir

                // mark direction as visited
                currentNode.markAsVisited(this.generationDir)

                // test if we can move to new position
                const from = vcopy(currentNode.pos)
                let to = vec(0, 0, 0)
                let toNormal = vec(0, 0, 0)
                let obstacleHeight = 0
                let obstacleStartDist = 0
                let obstacleEndDist = GenerationStepSize

                const adjacent = this.traceAdjacentNode(0, from, pos)
                if (adjacent.ok) {
                    to = vcopy(adjacent.trace.endPos)
                    toNormal = vcopy(adjacent.trace.normal)
                } else {
                    // test going up climbHeight
                    let success = false
                    for (let height = StepHeight; height <= this.climbHeight; height += 1.0) {
                        let start = vcopy(from)
                        let end = vcopy(pos)
                        start.z += height
                        end.z += height
                        let tr = this.world.traceHull(start, end, NavTraceMins, NavTraceMaxs, "walkable")
                        if (!tr.startSolid && tr.fraction === 1.0) {
                            const floor = this.stayOnFloor(tr)
                            tr = floor.trace
                            if (!floor.ok) break

                            to = vcopy(tr.endPos)
                            toNormal = vcopy(tr.normal)

                            start = vcopy(from)
                            end = vcopy(from)
                            end.z += height
                            tr = this.world.traceHull(start, end, NavTraceMins, NavTraceMaxs, "walkable")
                            if (tr.fraction < 1.0) break

                            // keep track of far up we had to go to find a path to the next node
                            obstacleHeight = height
                            success = true
                            break
                        }

                        // Could not trace from node to node at this height, something is in the way.
                        // Trace in the other direction to see if we hit something
                        const vecToObstacleStart = vsub(tr.endPos, start)
                        if (vlengthSqr(vecToObstacleStart) <= GenerationStepSize * GenerationStepSize) {
                            tr = this.world.traceHull(end, start, NavTraceMins, NavTraceMaxs, "walkable")
                            if (!tr.startSolid && tr.fraction < 1.0) {
                                // We hit something going the other direction.  There is some obstacle between the two nodes.
                                const vecToObstacleEnd = vsub(tr.endPos, start)
                                if (vlengthSqr(vecToObstacleEnd) <= GenerationStepSize * GenerationStepSize) {
                                    // Remember the distances to start and end of the obstacle (with respect to the "from" node).
                                    obstacleStartDist = vlength(vecToObstacleStart)
                                    obstacleEndDist = vlength(vecToObstacleEnd)
                                    if (obstacleEndDist === 0) obstacleEndDist = GenerationStepSize
                                }
                            }
                        }
                    }

                    if (!success) return true
                }

                // Valve also refuses to generate nodes on skybox surfaces here; cs_script can't see surface flags.

                // overlap and displacement tests
                if (this.isRejectedNodePosition(to)) return true

                if (this.blockers.isMoveBlocked(currentNode.pos, to)) return true

                // cs_script can't tell displacement surfaces apart
                const isOnDisplacement = false

                const deltaZ = to.z - currentNode.pos.z
                // If there's an obstacle in the way and it's traversable, or the obstacle is not higher than the destination
                // node itself minus a small epsilon, clear obstacle height and distances
                if (obstacleHeight < MaxTraversableHeight || deltaZ > obstacleHeight - 2.0) {
                    obstacleHeight = 0
                    obstacleStartDist = 0
                    obstacleEndDist = GenerationStepSize
                }

                // we can move here
                // create a new navigation node, and update current node pointer
                this.addNode(to, toNormal, this.generationDir, currentNode, isOnDisplacement, obstacleHeight, obstacleStartDist, obstacleEndDist)

                return true
            }

            // all directions have been searched from this node - pop back to its parent and continue
            this.currentNode = currentNode.parent
        }
    }

    /**
     * The tests SampleStep runs on every position it steps to: is the spot overlapped in all four diagonal directions,
     * or is it under a displacement / inside geometry? Both only depend on the position (there are no areas while
     * sampling), and the same position is reached from up to four neighbours, so the answer is cached - which saves a
     * lot of traces without changing the result.
     */
    private isRejectedNodePosition(to: Vector): boolean {
        const key = `${to.x},${to.y},${to.z}`
        const cached = this.rejectedPositions.get(key)
        if (cached !== undefined) return cached
        const rejected = this.computeIsRejectedNodePosition(to)
        this.rejectedPositions.set(key, rejected)
        return rejected
    }

    private computeIsRejectedNodePosition(to: Vector): boolean {
        // If we're incrementally generating, don't overlap existing nav areas.
        const testPos = vcopy(to)
        const overlapSE = this.isNodeOverlapped(testPos, vec(1, 1, HalfHumanHeight))
        const overlapSW = this.isNodeOverlapped(testPos, vec(-1, 1, HalfHumanHeight))
        const overlapNE = this.isNodeOverlapped(testPos, vec(1, -1, HalfHumanHeight))
        const overlapNW = this.isNodeOverlapped(testPos, vec(-1, -1, HalfHumanHeight))
        if (overlapSE && overlapSW && overlapNE && overlapNW) return true

        if (this.settings.displacementTest > 0) {
            // Test for nodes under displacement surfaces.
            // This happens during development, and is a pain because the space underneath a displacement is not 'solid'.
            let start = vcopy(to)
            let end = vadd(start, vec(0, 0, this.settings.displacementTest))
            let result = this.world.traceHull(start, end, NavTraceMins, NavTraceMaxs, "walkable")

            if (result.fraction > 0) {
                end = start
                start = vcopy(result.endPos)
                result = this.world.traceHull(start, end, NavTraceMins, NavTraceMaxs, "walkable")
                if (result.fraction < 1) {
                    // if we made it down to within StepHeight, maybe we're on a static prop
                    if (result.endPos.z > to.z + StepHeight) return true
                }
            }
        }

        return false
    }

    /** Add a nav node and connect it. Node Z positions are ground level. */
    private addNode(
        destPos: Vector,
        normal: Vector,
        dir: NavDirType,
        source: NavNode,
        isOnDisplacement: boolean,
        obstacleHeightIn: number,
        obstacleStartDist: number,
        obstacleEndDist: number
    ): NavNode {
        let obstacleHeight = obstacleHeightIn

        // check if a node exists at this location
        let node = this.nodes.getNode(destPos)

        // if no node exists, create one
        let useNew = false
        if (node === null) {
            node = this.nodes.create(destPos, normal, source, isOnDisplacement)
            useNew = true
        }

        // connect source node to new node
        source.connectTo(node, dir, obstacleHeight, obstacleStartDist, obstacleEndDist)

        // optimization: if deltaZ changes very little, assume connection is commutative
        // (unless it could be too high to climb back up, which only happens with a low jumpHeight)
        const zTolerance = Math.min(50.0, this.climbHeight)
        const deltaZ = source.pos.z - destPos.z
        if (Math.abs(deltaZ) < zTolerance) {
            if (obstacleHeight > 0) obstacleHeight = Math.max(obstacleHeight + deltaZ, 0)
            node.connectTo(source, OppositeDirection(dir), obstacleHeight, GenerationStepSize - obstacleEndDist, GenerationStepSize - obstacleStartDist)
            node.markAsVisited(OppositeDirection(dir))
        }

        // new node becomes current node
        if (useNew) this.currentNode = node

        node.checkCrouch(this.world)

        // Valve's CheckCliff() returns false unconditionally ("cliffs are half-baked"), so NAV_MESH_CLIFF is never set.

        return node
    }

    private ladderEndSearch(pos: Vector, mountDir: NavDirType): NavNode | null {
        const center = vcopy(pos)
        AddDirectionVector(center, mountDir, HalfHumanWidth)

        // Test the ladder dismount point first, then each cardinal direction one and two steps away
        for (let d = -1; d < 2 * NUM_DIRECTIONS; ++d) {
            const tryPos = vcopy(center)

            if (d >= NUM_DIRECTIONS) AddDirectionVector(tryPos, asDir(d - NUM_DIRECTIONS), 2.0 * GenerationStepSize)
            else if (d >= 0) AddDirectionVector(tryPos, asDir(d), GenerationStepSize)

            // step up a rung, to ensure adjacent floors are below us
            tryPos.z += GenerationStepSize

            tryPos.x = SnapToGrid(tryPos.x)
            tryPos.y = SnapToGrid(tryPos.y)

            // adjust height to account for sloping areas
            const ground = this.mesh.getGroundHeight(tryPos)
            if (!ground) continue
            tryPos.z = ground.height

            // make sure this point is not on the other side of a wall
            const fudge = 4.0
            const result = this.world.traceHull(vadd(center, vec(0, 0, fudge)), vadd(tryPos, vec(0, 0, fudge)), NavTraceMins, NavTraceMaxs, "solid")
            if (result.fraction !== 1.0 || result.startSolid || this.blockers.isPositionBlocked(tryPos)) continue

            // if no node exists here, create one and continue the search
            if (this.nodes.getNode(tryPos) === null) return this.nodes.create(tryPos, ground.normal, null, false)
        }

        return null
    }

    /** Find a ground Z for pos that is clear for NavTraceMins -> NavTraceMaxs */
    private findGroundForNode(pos: Vector): { pos: Vector; normal: Vector } | null {
        const start = vec(pos.x, pos.y, pos.z + DuckHullMaxZ - 0.1)
        const end = vec(pos.x, pos.y, pos.z - DeathDrop)
        const tr = this.mapWorld.traceHull(start, end, NavTraceMins, NavTraceMaxs, "walkable")
        // Valve accepts any trace that is not all-solid; a trace that found no ground at all would seed the
        // sampling in mid air, so that is rejected here too.
        if (tr.allSolid || tr.fraction >= 1.0) return null
        return { pos: vcopy(tr.endPos), normal: vcopy(tr.normal) }
    }

    private stayOnFloor(trace: NavTraceResult, zLimit = DeathDrop): TraceAttempt {
        const start = vcopy(trace.endPos)
        const end = vcopy(start)
        end.z -= zLimit

        const result = this.world.traceHull(start, end, NavTraceMins, NavTraceMaxs, "walkable")

        if (result.startSolid || result.fraction >= 1.0) return { ok: false, trace: result }
        if (result.normal.z < this.settings.slopeLimit) return { ok: false, trace: result }
        return { ok: true, trace: result }
    }

    private traceAdjacentNode(depth: number, start: Vector, end: Vector, zLimit = DeathDrop): TraceAttempt {
        const MinDistance = 1.0 // if we can't move at least this far, don't bother stepping up.

        let trace = this.world.traceHull(start, end, NavTraceMins, NavTraceMaxs, "walkable")

        // If we started in the ground for some reason, bail
        if (trace.startSolid) return { ok: false, trace }

        // If we made it, so try to find the floor
        if (end.x === trace.endPos.x && end.y === trace.endPos.y) return this.stayOnFloor(trace, zLimit)

        // If we didn't make enough progress, bail
        if (depth && vdist2DSqr(start, trace.endPos) < MinDistance * MinDistance) return { ok: false, trace }

        // We made it more than MinDistance.  If the slope is too steep, we can't go on.
        const floor = this.stayOnFloor(trace, zLimit)
        trace = floor.trace
        if (!floor.ok) return { ok: false, trace }

        // Try to go up as if we stepped up, forward, and down.
        const testStart = vcopy(trace.endPos)
        const testEnd = vcopy(testStart)
        testEnd.z += StepHeight
        trace = this.world.traceHull(testStart, testEnd, NavTraceMins, NavTraceMaxs, "walkable")

        const forwardTestStart = vcopy(trace.endPos)
        const forwardTestEnd = vcopy(end)
        forwardTestEnd.z = forwardTestStart.z
        // Valve quirk: the recursion does not pass zLimit on, so deeper steps use DeathDrop.
        return this.traceAdjacentNode(depth + 1, forwardTestStart, forwardTestEnd)
    }

    private isNodeOverlapped(pos: Vector, offset: Vector): boolean {
        const overlap = this.mesh.getArea(vadd(pos, offset), HumanHeight) !== undefined
        if (overlap) return true

        const mins = vec(-0.5, -0.5, -0.5)
        const maxs = vec(0.5, 0.5, 0.5)

        let start = vcopy(pos)
        start.z += HalfHumanHeight
        const end = vcopy(start)
        end.x += offset.x * GenerationStepSize
        end.y += offset.y * GenerationStepSize
        let trace = this.world.traceHull(start, end, mins, maxs, "walkable")
        if (trace.startSolid || trace.allSolid) return true
        if (trace.fraction < 0.1) return true

        start = vcopy(trace.endPos)
        end.z -= HalfHumanHeight * 2
        trace = this.world.traceHull(start, end, mins, maxs, "walkable")
        if (trace.startSolid || trace.allSolid) return true
        if (trace.fraction === 1.0) return true
        if (trace.normal.z < 0.7) return true

        return false
    }

    // ------------------------------------------------------------------------------------------------
    // Area creation
    // ------------------------------------------------------------------------------------------------

    /**
     * Use the sampled nodes to generate nav areas - a "greedy" algorithm that attempts to cover the walkable area
     * with the fewest, largest, rectangles - then connect and clean them up.
     */
    private *createNavAreasFromNodes(): Generator<void, void, void> {
        let tryWidth = toInt(this.settings.areaMaxSize)
        let tryHeight = tryWidth
        let uncoveredNodes = this.nodes.count
        const nodes = this.nodes.all()

        while (uncoveredNodes > 0) {
            // Valve's node list is newest first
            for (let i = nodes.length - 1; i >= 0; --i) {
                const node = nodes[i]
                if (!node || node.isCovered) continue

                if (this.testArea(node, tryWidth, tryHeight)) {
                    const covered = this.buildArea(node, tryWidth, tryHeight)
                    if (covered < 0) throw new Error("Generate: Error - Data corrupt.")
                    uncoveredNodes -= covered
                }
                if ((i & 127) === 0) yield
            }

            if (tryWidth >= tryHeight) --tryWidth
            else --tryHeight

            if (tryWidth <= 0 || tryHeight <= 0) break
        }

        const areas = this.mesh.areaList
        if (areas.length === 0) {
            this.mesh.allocateGrid(0, 0, 0, 0)
            return
        }

        // compute total extent and add the areas to the grid
        this.mesh.rebuildGrid()

        this.phaseValue = "connecting"
        this.log("Connecting navigation areas...")
        yield* this.connectGeneratedAreas()
        // MarkPlayerClipAreas only exists for Left 4 Dead
        yield* this.markJumpAreas() // mark jump areas before we merge generated areas, so we don't merge jump and non-jump areas

        this.phaseValue = "merging"
        this.log("Merging navigation areas...")
        yield* this.mergeGeneratedAreas()

        this.phaseValue = "splitting"
        yield* this.splitAreasUnderOverhangs()
        yield* this.squareUpAreas()

        this.phaseValue = "stairs"
        yield* this.markStairAreas()

        this.phaseValue = "jump areas"
        yield* this.stitchAndRemoveJumpAreas()

        this.phaseValue = "obstacle tops"
        yield* this.handleObstacleTopAreas()

        this.phaseValue = "fixups"
        yield* this.fixUpGeneratedAreas()

        if (this.jumps) {
            this.phaseValue = "jumps"
            this.log("Connecting jumps...")
            yield* this.jumps.build()
        }

        this.phaseValue = "ladders"
        for (const ladder of this.mesh.ladderList) {
            this.connectGeneratedLadder(ladder, 0.0)
            yield
        }
    }

    /**
     * Check if an rectangular area of the given size can be made starting from the given node as the NW corner.
     * Only consider fully connected nodes for this check. All of the nodes within the test area must have the same
     * attributes. All of the nodes must be approximately co-planar w.r.t the NW node's normal, with the exception of
     * 1x1 areas which can be any angle.
     */
    private testArea(node: NavNode, width: number, height: number): boolean {
        // Shortcut (not in Valve's code, same answer): every node of the rectangle has to be a closed cell, so each
        // row has to start a run of at least `width` closed cells. Checking that first turns most of the failing
        // tests - the rectangle running off the edge of the walkable space - from width*height work into height.
        let rowStart: NavNode | null = node
        for (let y = 0; y < height; ++y) {
            if (!rowStart || this.closedCellRunEast(rowStart) < width) return false
            rowStart = rowStart.getConnectedNode(SOUTH)
        }

        const normal = node.normal
        const d = -vdot(normal, node.pos)

        const nodeCrouch = node.crouch[SOUTH_EAST]

        // The area's interior will be the south-east side of this north-west node.
        // If that interior space is blocked, there's no space to build an area.
        if (node.isBlocked[SOUTH_EAST]) return false

        const nodeAttributes = node.attributeFlags & ~NavAttribute.CROUCH

        const offPlaneTolerance = 5.0

        let vertNode: NavNode | null = node
        let horizNode: NavNode | null = null
        let x = 0
        let y = 0
        for (y = 0; y < height; y++) {
            horizNode = vertNode

            for (x = 0; x < width; x++) {
                if (!horizNode) return false
                // Compute the crouch attributes for the test node, taking into account only the side(s) of the node
                // that are in the area.
                // NOTE: The nodes on the south and east borders of an area aren't contained in the area. This means that
                // crouch attributes and blocked state need to be checked to the south and east of the southEdge and eastEdge nodes.
                let horizNodeCrouch: boolean
                const westEdge = x === 0
                const eastEdge = x === width - 1
                const northEdge = y === 0
                const southEdge = y === height - 1

                // Check corners first
                if (northEdge && westEdge) {
                    horizNodeCrouch = horizNode.crouch[SOUTH_EAST]
                    if (horizNode.isBlocked[SOUTH_EAST]) return false
                } else if (northEdge && eastEdge) {
                    horizNodeCrouch = horizNode.crouch[SOUTH_EAST] || horizNode.crouch[SOUTH_WEST]
                    if (horizNode.isBlocked[SOUTH_EAST] || horizNode.isBlocked[SOUTH_WEST]) return false
                } else if (southEdge && westEdge) {
                    horizNodeCrouch = horizNode.crouch[SOUTH_EAST] || horizNode.crouch[NORTH_EAST]
                    if (horizNode.isBlocked[SOUTH_EAST] || horizNode.isBlocked[NORTH_EAST]) return false
                } else if (southEdge && eastEdge) {
                    horizNodeCrouch = (horizNode.attributeFlags & NavAttribute.CROUCH) !== 0
                    if (horizNode.isBlockedInAnyDirection()) return false
                }
                // check sides next
                else if (northEdge) {
                    horizNodeCrouch = horizNode.crouch[SOUTH_EAST] || horizNode.crouch[SOUTH_WEST]
                    if (horizNode.isBlocked[SOUTH_EAST] || horizNode.isBlocked[SOUTH_WEST]) return false
                } else if (southEdge) {
                    horizNodeCrouch = (horizNode.attributeFlags & NavAttribute.CROUCH) !== 0
                    if (horizNode.isBlockedInAnyDirection()) return false
                } else if (eastEdge) {
                    horizNodeCrouch = (horizNode.attributeFlags & NavAttribute.CROUCH) !== 0
                    if (horizNode.isBlockedInAnyDirection()) return false
                } else if (westEdge) {
                    horizNodeCrouch = horizNode.crouch[SOUTH_EAST] || horizNode.crouch[NORTH_EAST]
                    if (horizNode.isBlocked[SOUTH_EAST] || horizNode.isBlocked[NORTH_EAST]) return false
                }
                // finally, we have a center node
                else {
                    horizNodeCrouch = (horizNode.attributeFlags & NavAttribute.CROUCH) !== 0
                    if (horizNode.isBlockedInAnyDirection()) return false
                }

                // all nodes must be crouch/non-crouch
                if (nodeCrouch !== horizNodeCrouch) return false

                // all nodes must have the same non-crouch attributes
                const horizNodeAttributes = horizNode.attributeFlags & ~NavAttribute.CROUCH
                if (horizNodeAttributes !== nodeAttributes) return false

                if (horizNode.isCovered) return false

                if (!horizNode.isClosedCell()) return false

                if (!this.checkObstacles(horizNode, width, height, x, y)) return false

                horizNode = horizNode.getConnectedNode(EAST)
                if (horizNode === null) return false

                // nodes must lie on/near the plane
                if (width > 1 || height > 1) {
                    const dist = Math.abs(vdot(horizNode.pos, normal) + d)
                    if (dist > offPlaneTolerance) return false
                }
            }

            // Check the final (x=width) node, the above only checks thru x=width-1
            if (!horizNode || !this.checkObstacles(horizNode, width, height, x, y)) return false

            if (!vertNode) return false
            vertNode = vertNode.getConnectedNode(SOUTH)
            if (vertNode === null) return false

            // nodes must lie on/near the plane
            if (width > 1 || height > 1) {
                const dist = Math.abs(vdot(vertNode.pos, normal) + d)
                if (dist > offPlaneTolerance) return false
            }
        }

        // check planarity of southern edge
        if (width > 1 || height > 1) {
            horizNode = vertNode

            for (x = 0; x < width; x++) {
                if (!horizNode || !this.checkObstacles(horizNode, width, height, x, y)) return false

                horizNode = horizNode.getConnectedNode(EAST)
                if (horizNode === null) return false

                // nodes must lie on/near the plane
                const dist = Math.abs(vdot(horizNode.pos, normal) + d)
                if (dist > offPlaneTolerance) return false
            }

            // Check the final (x=width) node, the above only checks thru x=width-1
            if (!horizNode || !this.checkObstacles(horizNode, width, height, x, y)) return false
        }

        vertNode = node
        for (y = 0; y < height && vertNode; ++y) {
            horizNode = vertNode

            for (let x2 = 0; x2 < width && horizNode; ++x2) {
                // look for odd jump areas (3 points on the ground, 1 point floating much higher or lower)
                // (TestForValidJumpArea returns true unconditionally in Valve's code)

                // Now that we've done the quick checks, test for a valid crouch area.
                // This finds pillars etc in the middle of 4 nodes, that weren't found initially.
                if (nodeCrouch && !this.testForValidCrouchArea(horizNode)) return false

                horizNode = horizNode.getConnectedNode(EAST)
            }

            vertNode = vertNode.getConnectedNode(SOUTH)
        }

        return true
    }

    /** Number of consecutive closed cells without a nav blocker in them, starting at `node` and going east. Node links don't change once sampling is done. */
    private closedCellRunEast(node: NavNode): number {
        const cached = this.closedCellRuns.get(node)
        if (cached !== undefined) return cached

        // walk east to the end of the run (iteratively - runs can be long), then fill in the counts backwards
        const run: NavNode[] = []
        let tail = 0
        for (let current: NavNode | null = node; current; current = current.getConnectedNode(EAST)) {
            const known = this.closedCellRuns.get(current)
            if (known !== undefined) {
                tail = known
                break
            }
            if (!current.isClosedCell() || this.isCellBlocked(current)) {
                this.closedCellRuns.set(current, 0)
                break
            }
            run.push(current)
        }
        for (let i = run.length - 1; i >= 0; --i) {
            const current = run[i]
            if (current) this.closedCellRuns.set(current, ++tail)
        }
        return this.closedCellRuns.get(node) ?? 0
    }

    /** Is there a nav blocker in the closed cell with this node as its NW corner? */
    private isCellBlocked(node: NavNode): boolean {
        const east = node.getConnectedNode(EAST)
        const south = node.getConnectedNode(SOUTH)
        const southEast = east?.getConnectedNode(SOUTH)
        return !!east && !!south && !!southEast && this.blockers.isGroundBlocked(node.pos, east.pos, southEast.pos, south.pos)
    }

    /**
     * Checks if a node has an untraversable obstacle in any direction to a neighbor. width and height are size of
     * nav area this node would be a part of, x and y are node's position within that grid.
     */
    private checkObstacles(node: NavNode, width: number, height: number, x: number, y: number): boolean {
        // any area bigger than 1x1 can't have obstacles in any connection between nodes
        if (width > 1 || height > 1) {
            if (x > 0 && node.obstacleHeight[WEST] > MaxTraversableHeight) return false
            if (y > 0 && node.obstacleHeight[NORTH] > MaxTraversableHeight) return false
            if (x < width - 1 && node.obstacleHeight[EAST] > MaxTraversableHeight) return false
            if (y < height - 1 && node.obstacleHeight[SOUTH] > MaxTraversableHeight) return false
        }

        // 1x1 area can have obstacles, that area will get fixed up later
        return true
    }

    private testForValidCrouchArea(node: NavNode): boolean {
        // TestArea runs this for the same nodes at every candidate area size; it only depends on the node position
        const cached = this.validCrouchAreas.get(node)
        if (cached !== undefined) return cached

        // must make sure we don't have a bogus crouch area.  check up to JumpCrouchHeight above
        // the node for a HumanCrouchHeight space.
        const start = vcopy(node.pos)
        const end = vcopy(node.pos)
        end.z += JumpCrouchHeight

        const mins = vec(0, 0, 0)
        const maxs = vec(GenerationStepSize, GenerationStepSize, HumanCrouchHeight)

        const tr = this.world.traceHull(start, end, mins, maxs, "walkable")
        const valid = !tr.allSolid
        this.validCrouchAreas.set(node, valid)
        return valid
    }

    /**
     * Create a nav area, and mark all nodes it overlaps as "covered".
     * NOTE: Nodes on the east and south edges are not included.
     * Returns number of nodes covered by this area, or -1 for error.
     */
    private buildArea(node: NavNode, width: number, height: number): number {
        const nwNode = node
        let neNode: NavNode | null = null
        let vertNode: NavNode | null = node
        let horizNode: NavNode | null

        let coveredNodes = 0

        for (let y = 0; y < height && vertNode; y++) {
            horizNode = vertNode

            for (let x = 0; x < width && horizNode; x++) {
                horizNode.cover()
                ++coveredNodes
                horizNode = horizNode.getConnectedNode(EAST)
            }

            if (y === 0) neNode = horizNode

            vertNode = vertNode.getConnectedNode(SOUTH)
        }

        const swNode = vertNode

        horizNode = vertNode
        for (let x = 0; x < width && horizNode; x++) horizNode = horizNode.getConnectedNode(EAST)
        const seNode = horizNode

        if (!nwNode || !neNode || !seNode || !swNode) {
            this.log("BuildArea - NULL node.")
            return -1
        }

        const area = this.mesh.createArea()
        area.buildFromNodes(nwNode, neNode, seNode, swNode)
        this.mesh.areaList.push(area)

        // since all internal nodes have the same attributes, set this area's attributes
        area.attributeFlags = node.attributeFlags

        // If any of the corners have an obstacle in the direction of another corner, then there's an internal
        // obstruction of this nav node. Mark it as not mergable so it doesn't become a part of anything else and we will
        // fix it up later.
        if (
            nwNode.obstacleHeight[SOUTH] > MaxTraversableHeight ||
            nwNode.obstacleHeight[EAST] > MaxTraversableHeight ||
            neNode.obstacleHeight[WEST] > MaxTraversableHeight ||
            neNode.obstacleHeight[SOUTH] > MaxTraversableHeight ||
            seNode.obstacleHeight[NORTH] > MaxTraversableHeight ||
            seNode.obstacleHeight[WEST] > MaxTraversableHeight ||
            swNode.obstacleHeight[EAST] > MaxTraversableHeight ||
            swNode.obstacleHeight[NORTH] > MaxTraversableHeight
        ) {
            area.attributeFlags |= NavAttribute.NO_MERGE
        }

        // Check that the node was crouch in the right direction
        const nodeCrouch = node.crouch[SOUTH_EAST]
        if (area.attributeFlags & NavAttribute.CROUCH && !nodeCrouch) area.attributeFlags &= ~NavAttribute.CROUCH

        return coveredNodes
    }

    // ------------------------------------------------------------------------------------------------
    // Connections
    // ------------------------------------------------------------------------------------------------

    /** Start at given position and find first area in given direction */
    private findFirstAreaInDirection(start: Vector, dir: NavDirType, range: number, beneathLimit: number): { area: NavArea | null; closePos: Vector } {
        let area: NavArea | null = null
        const pos = vcopy(start)
        const closePos = vec(0, 0, 0)

        const end = toInt(range / GenerationStepSize + 0.5)

        for (let i = 1; i <= end; i++) {
            AddDirectionVector(pos, dir, GenerationStepSize)

            // make sure we dont look thru the wall
            const result = this.world.traceHull(start, pos, NavTraceMins, NavTraceMaxs, "solid")
            if (result.fraction < 1.0) break

            area = this.mesh.getArea(pos, beneathLimit) ?? null
            if (area) {
                closePos.x = pos.x
                closePos.y = pos.y
                closePos.z = area.getZ(pos.x, pos.y)
                break
            }
        }

        return { area, closePos }
    }

    /** Determine if we can "jump down" from given point */
    private testJumpDown(fromPos: Vector, toPos: Vector): boolean {
        const dz = fromPos.z - toPos.z

        // drop can't be too far, or too short (or nonexistant)
        if (dz <= this.climbHeight || dz >= DeathDrop) return false

        // Check LOS out and down
        let from = vec(0, 0, 0)
        let to = vec(0, 0, 0)
        let up: number
        let result: NavTraceResult

        // Try to go up and out, up to climbHeight, to get over obstacles
        for (up = 1.0; up <= this.climbHeight; up += 1.0) {
            from = vcopy(fromPos)
            to = vec(fromPos.x, fromPos.y, fromPos.z + up)

            result = this.world.traceHull(from, to, NavTraceMins, NavTraceMaxs, "solid")
            if (result.fraction <= 0.0 || result.startSolid) continue

            from = vec(fromPos.x, fromPos.y, result.endPos.z - 0.5)
            to = vec(toPos.x, toPos.y, from.z)

            result = this.world.traceHull(from, to, NavTraceMins, NavTraceMaxs, "solid")
            if (result.fraction !== 1.0 || result.startSolid) continue

            // Success!
            break
        }

        if (up > this.climbHeight) return false

        // We've made it up and out, so see if we can drop down
        from = to
        to = vec(from.x, from.y, toPos.z + 2.0)
        result = this.world.traceHull(from, to, NavTraceMins, NavTraceMaxs, "solid")
        if (result.fraction <= 0.0 || result.startSolid) return false

        // Allow a little fudge so we can drop down onto stairs
        if (result.endPos.z > to.z + StepHeight) return false

        return true
    }

    private findJumpDownArea(fromPos: Vector, dir: NavDirType): NavArea | null {
        if (!this.settings.generateJumpConnections) return null

        const start = vec(fromPos.x, fromPos.y, fromPos.z + HalfHumanHeight)
        AddDirectionVector(start, dir, GenerationStepSize / 2.0)

        const { area: downArea, closePos: toPos } = this.findFirstAreaInDirection(start, dir, 4.0 * GenerationStepSize, DeathDrop)

        if (downArea && this.testJumpDown(fromPos, toPos)) return downArea

        return null
    }

    /** Define connections between adjacent generated areas */
    private *connectGeneratedAreas(): Generator<void, void, void> {
        const areas = this.mesh.areaList
        for (let it = 0; it < areas.length; ++it) {
            const area = areas[it]
            if (!area) continue

            // scan along edge nodes, stepping one node over into the next area
            // for now, only use bi-directional connections

            // north edge
            for (let node = area.node[NORTH_WEST]; node && node !== area.node[NORTH_EAST]; node = node.getConnectedNode(EAST)) {
                const adj = node.getConnectedNode(NORTH)
                if (adj?.area && adj.getConnectedNode(SOUTH) === node) {
                    area.connectTo(adj.area, NORTH)
                } else {
                    const downArea = this.findJumpDownArea(node.pos, NORTH)
                    if (downArea && downArea !== area) area.connectTo(downArea, NORTH)
                }
            }

            // west edge
            for (let node = area.node[NORTH_WEST]; node && node !== area.node[SOUTH_WEST]; node = node.getConnectedNode(SOUTH)) {
                const adj = node.getConnectedNode(WEST)
                if (adj?.area && adj.getConnectedNode(EAST) === node) {
                    area.connectTo(adj.area, WEST)
                } else {
                    const downArea = this.findJumpDownArea(node.pos, WEST)
                    if (downArea && downArea !== area) area.connectTo(downArea, WEST)
                }
            }

            // south edge - this edge's nodes are actually part of adjacent areas
            // move one node north, and scan west to east
            let southStart = area.node[SOUTH_WEST]
            if (southStart) southStart = southStart.getConnectedNode(NORTH)
            if (southStart) {
                const end = area.node[SOUTH_EAST]?.getConnectedNode(NORTH) ?? null
                for (let node: NavNode | null = southStart; node && node !== end; node = node.getConnectedNode(EAST)) {
                    const adj = node.getConnectedNode(SOUTH)
                    if (adj?.area && adj.getConnectedNode(NORTH) === node) {
                        area.connectTo(adj.area, SOUTH)
                    } else {
                        const downArea = this.findJumpDownArea(node.pos, SOUTH)
                        if (downArea && downArea !== area) area.connectTo(downArea, SOUTH)
                    }
                }
            }

            // south edge part 2 - scan the actual south edge.  If the node is not part of an adjacent area, then it
            // really belongs to us.  This will happen if our area runs right up against a ledge.
            for (let node = area.node[SOUTH_WEST]; node && node !== area.node[SOUTH_EAST]; node = node.getConnectedNode(EAST)) {
                if (node.area) continue // some other area owns this node, pay no attention to it

                const adj = node.getConnectedNode(SOUTH)

                if (node.isBlockedInAnyDirection() || adj?.isBlockedInAnyDirection()) continue // The space around this node is blocked

                // Don't directly connect to adj's area, since it's already 1 cell removed from our area.
                // There was no area in between, presumably for good reason.  Only look for jump down links.
                if (!adj?.area) {
                    const downArea = this.findJumpDownArea(node.pos, SOUTH)
                    if (downArea && downArea !== area) area.connectTo(downArea, SOUTH)
                }
            }

            // east edge - this edge's nodes are actually part of adjacent areas
            let eastStart = area.node[NORTH_EAST]
            if (eastStart) eastStart = eastStart.getConnectedNode(WEST)
            if (eastStart) {
                const end = area.node[SOUTH_EAST]?.getConnectedNode(WEST) ?? null
                for (let node: NavNode | null = eastStart; node && node !== end; node = node.getConnectedNode(SOUTH)) {
                    const adj = node.getConnectedNode(EAST)
                    if (adj?.area && adj.getConnectedNode(WEST) === node) {
                        area.connectTo(adj.area, EAST)
                    } else {
                        const downArea = this.findJumpDownArea(node.pos, EAST)
                        if (downArea && downArea !== area) area.connectTo(downArea, EAST)
                    }
                }
            }

            // east edge part 2 - scan the actual east edge.  If the node is not part of an adjacent area, then it
            // really belongs to us.  This will happen if our area runs right up against a ledge.
            for (let node = area.node[NORTH_EAST]; node && node !== area.node[SOUTH_EAST]; node = node.getConnectedNode(SOUTH)) {
                if (node.area) continue

                const adj = node.getConnectedNode(EAST)

                if (node.isBlockedInAnyDirection() || adj?.isBlockedInAnyDirection()) continue

                if (!adj?.area) {
                    const downArea = this.findJumpDownArea(node.pos, EAST)
                    if (downArea && downArea !== area) area.connectTo(downArea, EAST)
                }
            }

            yield
        }

        // StitchGeneratedAreas only does work for incremental generation
    }

    /**
     * Mark all areas that require a jump to get through them.
     * This currently relies on jump areas having extreme slope.
     */
    private *markJumpAreas(): Generator<void, void, void> {
        const areas = this.mesh.areaList
        for (let it = 0; it < areas.length; ++it) {
            const area = areas[it]
            if (!area?.hasNodes()) continue

            const normal = area.computeNormal()
            const otherNormal = area.computeNormal(true)

            const lowestNormalZ = Math.min(normal.z, otherNormal.z)
            if (lowestNormalZ < this.settings.slopeLimit) {
                // The area is a jump area, and we don't merge jump areas together
                area.attributeFlags |= NavAttribute.JUMP | NavAttribute.NO_MERGE
            } else if (lowestNormalZ < this.settings.slopeLimit + this.settings.slopeTolerance) {
                const testPos = area.center
                testPos.z += HalfHumanHeight
                const ground = this.mesh.getSimpleGroundHeight(testPos)
                if (ground) {
                    // If the ground normal is divergent from the area's normal, mark it as a jump area - it's not
                    // really representative of the ground.
                    const deltaNormalZ = Math.abs(ground.normal.z - lowestNormalZ)
                    if (deltaNormalZ > this.settings.slopeTolerance) area.attributeFlags |= NavAttribute.JUMP | NavAttribute.NO_MERGE
                }
            }
            if ((it & 31) === 0) yield
        }
    }

    /**
     * Merge areas together to make larger ones (must remain rectangular - convex).
     * Areas can only be merged if their attributes match.
     */
    private *mergeGeneratedAreas(): Generator<void, void, void> {
        const maxSize = GenerationStepSize * toInt(this.settings.areaMaxSize)
        const coplanar = (a: NavArea, b: NavArea): boolean => a.isCoplanar(b, this.settings.coplanarSlopeLimit, this.settings.coplanarSlopeLimitDisplacement)

        let merged: boolean
        do {
            merged = false

            const areas = this.mesh.areaList
            for (let it = 0; it < areas.length; ++it) {
                const area = areas[it]
                if (!area || !area.hasNodes() || area.attributeFlags & NavAttribute.NO_MERGE) continue

                // north edge
                const north = area.connect[NORTH]
                for (let nit = 0; nit < north.length; ++nit) {
                    const adjArea = north[nit]?.area
                    if (!adjArea || !area.isAbleToMergeWith(adjArea)) continue
                    if (area.sizeY + adjArea.sizeY > maxSize) continue

                    if (
                        area.node[NORTH_WEST] === adjArea.node[SOUTH_WEST] &&
                        area.node[NORTH_EAST] === adjArea.node[SOUTH_EAST] &&
                        area.attributeFlags === adjArea.attributeFlags &&
                        coplanar(area, adjArea)
                    ) {
                        // merge vertical
                        area.node[NORTH_WEST] = adjArea.node[NORTH_WEST]
                        area.node[NORTH_EAST] = adjArea.node[NORTH_EAST]
                        merged = true
                        area.finishMerge(adjArea)
                        // restart scan - iterator is invalidated
                        break
                    }
                }
                if (merged) break

                // south edge
                const south = area.connect[SOUTH]
                for (let sit = 0; sit < south.length; ++sit) {
                    const adjArea = south[sit]?.area
                    if (!adjArea || !area.isAbleToMergeWith(adjArea)) continue
                    if (area.sizeY + adjArea.sizeY > maxSize) continue

                    if (
                        adjArea.node[NORTH_WEST] === area.node[SOUTH_WEST] &&
                        adjArea.node[NORTH_EAST] === area.node[SOUTH_EAST] &&
                        area.attributeFlags === adjArea.attributeFlags &&
                        coplanar(area, adjArea)
                    ) {
                        // merge vertical
                        area.node[SOUTH_WEST] = adjArea.node[SOUTH_WEST]
                        area.node[SOUTH_EAST] = adjArea.node[SOUTH_EAST]
                        merged = true
                        area.finishMerge(adjArea)
                        break
                    }
                }
                if (merged) break

                // west edge
                const west = area.connect[WEST]
                for (let wit = 0; wit < west.length; ++wit) {
                    const adjArea = west[wit]?.area
                    if (!adjArea || !area.isAbleToMergeWith(adjArea)) continue
                    if (area.sizeX + adjArea.sizeX > maxSize) continue

                    if (
                        area.node[NORTH_WEST] === adjArea.node[NORTH_EAST] &&
                        area.node[SOUTH_WEST] === adjArea.node[SOUTH_EAST] &&
                        area.attributeFlags === adjArea.attributeFlags &&
                        coplanar(area, adjArea)
                    ) {
                        // merge horizontal
                        area.node[NORTH_WEST] = adjArea.node[NORTH_WEST]
                        area.node[SOUTH_WEST] = adjArea.node[SOUTH_WEST]
                        merged = true
                        area.finishMerge(adjArea)
                        break
                    }
                }
                if (merged) break

                // east edge
                const east = area.connect[EAST]
                for (let eit = 0; eit < east.length; ++eit) {
                    const adjArea = east[eit]?.area
                    if (!adjArea || !area.isAbleToMergeWith(adjArea)) continue
                    if (area.sizeX + adjArea.sizeX > maxSize) continue

                    if (
                        adjArea.node[NORTH_WEST] === area.node[NORTH_EAST] &&
                        adjArea.node[SOUTH_WEST] === area.node[SOUTH_EAST] &&
                        area.attributeFlags === adjArea.attributeFlags &&
                        coplanar(area, adjArea)
                    ) {
                        // merge horizontal
                        area.node[NORTH_EAST] = adjArea.node[NORTH_EAST]
                        area.node[SOUTH_EAST] = adjArea.node[SOUTH_EAST]
                        merged = true
                        area.finishMerge(adjArea)
                        break
                    }
                }
                if (merged) break
            }

            yield
        } while (merged)
    }

    /**
     * Fix any areas where one nav area overhangs another and the two nav areas are connected. Subdivide the lower
     * nav area such that the upper nav area doesn't overhang any area it's connected to.
     */
    private *splitAreasUnderOverhangs(): Generator<void, void, void> {
        // restart the whole process whenever this gets set to true
        let bRestartProcessing: boolean

        do {
            bRestartProcessing = false

            const areas = this.mesh.areaList
            for (let it = 0; it < areas.length && !bRestartProcessing; it++) {
                const area = areas[it]
                if (!area) continue
                const areaExtent = area.getExtent()

                for (let d = NORTH; d < NUM_DIRECTIONS && !bRestartProcessing; d++) {
                    const dir = asDir(d)
                    const pConnections = area.connect[dir]
                    for (let iConnection = 0; iConnection < pConnections.length && !bRestartProcessing; iConnection++) {
                        const otherArea = pConnections[iConnection]?.area
                        if (!otherArea) continue
                        const otherAreaExtent = otherArea.getExtent()

                        // see if the area we are connected to overlaps our X/Y extents
                        if (!area.isOverlappingArea(otherArea)) continue

                        // if the upper area isn't at least crouch height above the lower area, this is some weird minor
                        // overlap, disregard it
                        const flMinSeparation = HumanCrouchHeight
                        if (!(areaExtent.lo.z > otherAreaExtent.hi.z + flMinSeparation) && !(otherAreaExtent.lo.z > areaExtent.hi.z + flMinSeparation)) {
                            continue
                        }

                        // figure out which area is above and which is below
                        let areaBelow = area
                        let areaAbove = otherArea
                        let dirFromAboveToBelow = OppositeDirection(dir)
                        if (otherAreaExtent.lo.z < areaExtent.lo.z) {
                            areaBelow = otherArea
                            areaAbove = area
                            dirFromAboveToBelow = OppositeDirection(dirFromAboveToBelow)
                        }
                        const dirFromBelowToAbove = OppositeDirection(dirFromAboveToBelow)

                        const extentBelow = areaBelow.getExtent()
                        const extentAbove = areaAbove.getExtent()

                        let splitCoord: number // absolute world coordinate along which we will split lower nav area
                        let splitLen: number // length of the segment of lower nav area that is in shadow of the upper nav area
                        let splitEdgeSize: number // current length of the edge of nav area that is getting split
                        let bSplitAlongX = false

                        // determine along what edge we are splitting and make some key measurements
                        if (dirFromAboveToBelow === EAST || dirFromAboveToBelow === WEST) {
                            splitEdgeSize = extentBelow.hi.x - extentBelow.lo.x
                            if (extentAbove.hi.x < extentBelow.hi.x) {
                                splitCoord = extentAbove.hi.x
                                splitLen = splitCoord - extentBelow.lo.x
                            } else {
                                splitCoord = extentAbove.lo.x
                                splitLen = extentBelow.hi.x - splitCoord
                            }
                        } else {
                            splitEdgeSize = extentBelow.hi.y - extentBelow.lo.y
                            bSplitAlongX = true
                            if (extentAbove.hi.y < extentBelow.hi.y) {
                                splitCoord = extentAbove.hi.y
                                splitLen = splitCoord - extentBelow.lo.y
                            } else {
                                splitCoord = extentAbove.lo.y
                                splitLen = extentBelow.hi.y - splitCoord
                            }
                        }

                        // if we split the lower nav area right where it's in shadow of the upper nav area, will it create a really tiny strip?
                        if (splitLen < GenerationStepSize) {
                            // if the "in shadow" part of the lower nav area is really small or the lower nav area is really small to begin with,
                            // don't split it, we're better off as is
                            if (splitLen < GenerationStepSize * 0.3 || splitEdgeSize <= GenerationStepSize * 2) continue

                            // Move our split point so we don't create a really tiny strip on the lower nav area.
                            const splitDelta = GenerationStepSize - splitLen
                            splitCoord += splitDelta * (dirFromAboveToBelow === NORTH || dirFromAboveToBelow === WEST ? -1 : 1)
                        }

                        // remove any connections between the two areas (so they don't get inherited by the new areas when we split the lower area),
                        // but remember what the connections were.
                        let bConnectionFromBelow = false
                        let bConnectionFromAbove = false
                        if (areaBelow.isConnected(areaAbove, dirFromBelowToAbove)) {
                            bConnectionFromBelow = true
                            areaBelow.disconnect(areaAbove)
                        }
                        if (areaAbove.isConnected(areaBelow, dirFromAboveToBelow)) {
                            bConnectionFromAbove = true
                            areaAbove.disconnect(areaBelow)
                        }

                        // split the lower nav area
                        const split = areaBelow.splitEdit(bSplitAlongX, splitCoord)
                        if (split) {
                            // determine which of the two new lower areas is the one *not* in shadow of the upper nav area.
                            const pNewNonoverlappedArea = dirFromAboveToBelow === NORTH || dirFromAboveToBelow === WEST ? split.alpha : split.beta

                            // restore the previous connections from the upper nav area to the new lower nav area that is not in shadow of the upper
                            if (bConnectionFromAbove) areaAbove.connectTo(pNewNonoverlappedArea, dirFromAboveToBelow)
                            // Valve quirk: areaBelow has just been destroyed by the split (a use-after-free in the C++). The link
                            // lands on the dead area, leaving only an incoming entry on the new area - emulated as such.
                            if (bConnectionFromBelow) areaBelow.connectTo(pNewNonoverlappedArea, OppositeDirection(dirFromAboveToBelow))

                            // Now we need to just start the whole process over.
                            bRestartProcessing = true
                        }
                    }
                }
            }

            yield
        } while (bRestartProcessing)
    }

    /** Recursively chop area in half along X until child areas are roughly square */
    private splitX(area: NavArea): void {
        if (area.isRoughlySquare()) return

        let split = area.sizeX
        split /= 2.0
        split += area.nwCorner.x

        split = SnapToGrid(split)

        const epsilon = 0.1
        if (Math.abs(split - area.nwCorner.x) < epsilon || Math.abs(split - area.seCorner.x) < epsilon) {
            // too small to subdivide
            return
        }

        const result = area.splitEdit(false, split)
        if (result) {
            // split each new area until square
            this.splitX(result.alpha)
            this.splitX(result.beta)
        }
    }

    /** Recursively chop area in half along Y until child areas are roughly square */
    private splitY(area: NavArea): void {
        if (area.isRoughlySquare()) return

        let split = area.sizeY
        split /= 2.0
        split += area.nwCorner.y

        split = SnapToGrid(split)

        const epsilon = 0.1
        if (Math.abs(split - area.nwCorner.y) < epsilon || Math.abs(split - area.seCorner.y) < epsilon) return

        const result = area.splitEdit(true, split)
        if (result) {
            this.splitY(result.alpha)
            this.splitY(result.beta)
        }
    }

    /** Split any long, thin, areas into roughly square chunks. */
    private *squareUpAreas(): Generator<void, void, void> {
        const areas = this.mesh.areaList
        let it = 0
        while (it < areas.length) {
            const area = areas[it]

            // move the iterator in case the current area is split and deleted
            // (Valve quirk: the split removes this area, so the area after it is skipped)
            ++it

            if (area?.hasNodes() && !area.isRoughlySquare()) {
                // chop this area into square pieces
                if (area.sizeX > area.sizeY) this.splitX(area)
                else this.splitY(area)
            }
            if ((it & 31) === 0) yield
        }
    }

    // ------------------------------------------------------------------------------------------------
    // Stairs
    // ------------------------------------------------------------------------------------------------

    /** Mark all areas that are on stairs. */
    private *markStairAreas(): Generator<void, void, void> {
        const areas = this.mesh.areaList
        for (let it = 0; it < areas.length; ++it) {
            const area = areas[it]
            if (area) this.testStairs(area)
            if ((it & 15) === 0) yield
        }
    }

    /** Test if a line across a nav area could be part of a stairway */
    private isStairs(start: Vector, end: Vector, retIn: number): number {
        let ret = retIn
        if (ret === STAIRS_NO) return ret

        const inc = 5.0

        // the minimum height change each step to be a step and not a slope
        const minStepZ = inc * Math.tan(Math.acos(this.settings.slopeLimit))
        const MinStairNormal = 0.97 // we don't care about ramps, just actual flat steps

        // walk the line, checking for step height discontinuities
        const length = Math.fround(Math.sqrt(vdist2DSqr(start, end)))

        const hullMins = vec(-inc / 2, -inc / 2, 0)
        const hullMaxs = vec(inc / 2, inc / 2, 0)
        hullMaxs.z = 1 // don't care about vertical clearance

        if (Math.abs(start.x - end.x) > Math.abs(start.y - end.y)) {
            hullMins.x = -8
            hullMaxs.x = 8
        } else {
            hullMins.y = -8
            hullMaxs.y = 8
        }

        const traceOffset = vec(0, 0, DuckHullMaxZ)

        // total height change must exceed a single step to be stairs
        if (Math.abs(start.z - end.z) > StepHeight) {
            // initialize the height delta
            let trace = this.mapWorld.traceHull(vadd(start, traceOffset), vsub(start, traceOffset), hullMins, hullMaxs, "solid")
            if (trace.startSolid) return STAIRS_NO
            let priorHeight = trace.endPos.z

            // Valve steps t in single precision; doing the same keeps the sample count (and the t == 1 test) identical
            const traceIncrement = Math.fround(inc / length)
            for (let t = 0.0; t <= 1.0; t = Math.fround(t + traceIncrement)) {
                const pos = vadd(start, vscale(vsub(end, start), t))

                trace = this.mapWorld.traceHull(vadd(pos, traceOffset), vsub(pos, traceOffset), hullMins, hullMaxs, "solid")
                if (trace.startSolid) return STAIRS_NO

                const height = trace.endPos.z
                const normal = trace.normal

                // Discontinuity at start
                if (t === 0.0 && Math.abs(height - start.z) > StepHeight) return STAIRS_NO

                // Discontinuity at end
                if (t === 1.0 && Math.abs(height - end.z) > StepHeight) return STAIRS_NO

                // too steep here
                if (normal.z < MinStairNormal) return STAIRS_NO

                const deltaZ = Math.abs(height - priorHeight)

                if (deltaZ >= minStepZ && deltaZ <= StepHeight) {
                    // found a step
                    ret = STAIRS_YES
                } else if (deltaZ > StepHeight) {
                    // too steep here
                    return STAIRS_NO
                }

                priorHeight = height
            }
        }

        return ret
    }

    /** Test an area for being on stairs */
    private testStairs(area: NavArea): boolean {
        // clear STAIRS attribute
        area.attributeFlags &= ~NavAttribute.STAIRS

        // Don't bother with stairs on small areas
        if (area.sizeX <= GenerationStepSize && area.sizeY <= GenerationStepSize) return false

        const MatchingNormalDot = 0.95
        const firstNormal = area.computeNormal()
        const secondNormal = area.computeNormal(true)
        // area corners aren't coplanar - no stairs
        if (vdot(firstNormal, secondNormal) < MatchingNormalDot) return false

        // test center and edges north-to-south, and east-to-west
        let ret = STAIRS_MAYBE
        const inset = 5.0 // inset to keep the tests completely inside the nav area
        const nw = area.getCorner(NORTH_WEST)
        const ne = area.getCorner(NORTH_EAST)
        const sw = area.getCorner(SOUTH_WEST)
        const se = area.getCorner(SOUTH_EAST)

        ret = this.isStairs(vadd(nw, vec(inset, inset, 0)), vadd(ne, vec(-inset, inset, 0)), ret)
        ret = this.isStairs(vadd(sw, vec(inset, -inset, 0)), vadd(se, vec(-inset, -inset, 0)), ret)
        ret = this.isStairs(vadd(nw, vec(inset, inset, 0)), vadd(sw, vec(inset, -inset, 0)), ret)
        ret = this.isStairs(vadd(ne, vec(-inset, inset, 0)), vadd(se, vec(-inset, -inset, 0)), ret)
        ret = this.isStairs(vadd(vscale(vadd(nw, ne), 0.5), vec(0, inset, 0)), vadd(vscale(vadd(sw, se), 0.5), vec(0, -inset, 0)), ret)
        ret = this.isStairs(vadd(vscale(vadd(ne, se), 0.5), vec(-inset, 0, 0)), vadd(vscale(vadd(nw, sw), 0.5), vec(inset, 0, 0)), ret)

        if (ret === STAIRS_YES) {
            // Valve quirk: SetAttributes replaces every other attribute
            area.attributeFlags = NavAttribute.STAIRS
            return true
        }

        return false
    }

    // ------------------------------------------------------------------------------------------------
    // Jump areas
    // ------------------------------------------------------------------------------------------------

    /** Remove all areas marked as jump areas and connect the areas connecting to them */
    private *stitchAndRemoveJumpAreas(): Generator<void, void, void> {
        // Now, go through and remove jump areas, connecting areas to make up for it
        const areas = this.mesh.areaList
        for (let it = 0; it < areas.length; ++it) {
            const area = areas[it]
            if (area) this.jumpConnect(area)
            if ((it & 31) === 0) yield
        }
        this.removeJumpAreas()
    }

    /** JumpConnector::operator() */
    private jumpConnect(jumpArea: NavArea): void {
        if (!this.settings.generateJumpConnections) return
        if (!(jumpArea.attributeFlags & NavAttribute.JUMP)) return

        for (let i = 0; i < NUM_DIRECTIONS; ++i) {
            const incomingDir = asDir(i)
            const outgoingDir = OppositeDirection(incomingDir)

            const incoming = jumpArea.incomingConnect[incomingDir]
            const from = jumpArea.connect[incomingDir]
            const dest = jumpArea.connect[outgoingDir]

            this.tryToConnectFromList(jumpArea, incoming, dest, outgoingDir, 0)
            this.tryToConnectFromList(jumpArea, from, dest, outgoingDir, 0)
        }
    }

    private tryToConnectFromList(
        jumpArea: NavArea,
        source: readonly { area: NavArea }[],
        dest: readonly { area: NavArea }[],
        outgoingDir: NavDirType,
        depth: number
    ): void {
        if (depth > MAX_JUMP_CONNECT_DEPTH) return

        for (let sourceIt = 0; sourceIt < source.length; ++sourceIt) {
            const sourceArea = source[sourceIt]?.area
            if (!sourceArea || !sourceArea.isConnected(jumpArea, outgoingDir)) continue

            if (sourceArea.hasAttributes(NavAttribute.JUMP)) {
                const incomingDir = OppositeDirection(outgoingDir)
                const in1 = sourceArea.incomingConnect[incomingDir]
                const in2 = sourceArea.connect[incomingDir]

                this.tryToConnectFromList(jumpArea, in1, dest, outgoingDir, depth + 1)
                this.tryToConnectFromList(jumpArea, in2, dest, outgoingDir, depth + 1)
                continue
            }

            this.tryToConnect(sourceArea, dest, outgoingDir)
        }
    }

    private tryToConnect(sourceArea: NavArea, dest: readonly { area: NavArea }[], outgoingDir: NavDirType): void {
        for (let destIt = 0; destIt < dest.length; ++destIt) {
            const destArea = dest[destIt]?.area
            if (!destArea) continue

            // Don't connect areas across 2 jump areas.  This means we'll have some missing links due to sampling errors.
            if (destArea.hasAttributes(NavAttribute.JUMP)) continue

            const { center, halfWidth } = sourceArea.computePortal(destArea, outgoingDir)

            // Don't create corner-to-corner connections
            if (halfWidth <= 0.0) continue

            const sourcePos = sourceArea.getClosestPointOnArea(center)
            const destPos = destArea.getClosestPointOnArea(center)

            // No jumping up from stairs.
            if (sourceArea.hasAttributes(NavAttribute.STAIRS) && sourcePos.z + StepHeight < destPos.z) continue

            const limit = GenerationStepSize * 3
            if (vdist2DSqr(sourcePos, destPos) < limit * limit) sourceArea.connectTo(destArea, outgoingDir)
        }
    }

    /** Jump areas aren't used by the NextBot.  Delete them, connecting adjacent areas. */
    private removeJumpAreas(): void {
        if (!this.settings.fixupJumpAreas) return

        const unusedAreas = this.mesh.areaList.filter(area => area.attributeFlags & NavAttribute.JUMP)
        for (const areaToDelete of unusedAreas) {
            this.mesh.removeFromAreaList(areaToDelete)
            this.mesh.destroyArea(areaToDelete)
        }
    }

    // ------------------------------------------------------------------------------------------------
    // Obstacle tops
    // ------------------------------------------------------------------------------------------------

    /** Makes sure tall, slim obstacles like fencetops, railings and narrow walls have nav areas placed on top of them */
    private *handleObstacleTopAreas(): Generator<void, void, void> {
        if (!this.settings.generateFencetops) return

        // For any 1x1 area that is internally blocked by an obstacle, raise it on top of the obstacle and size to fit.
        this.raiseAreasWithInternalObstacles()
        yield

        // Create new areas as required
        this.createObstacleTopAreas()
        yield

        // It's possible for obstacle top areas to wind up overlapping one another, fix any such cases
        this.removeOverlappingObstacleTopAreas()
        yield
    }

    /**
     * Adjusts obstacle start and end distances such that obstacle width (end-start) is not less than
     * MinObstacleAreaWidth, and end distance is not greater than maxAllowedDist
     */
    private adjustObstacleDistances(startDist: number, endDist: number, maxAllowedDist: number): [number, number] {
        let obstacleStartDist = startDist
        let obstacleEndDist = endDist
        const obstacleWidth = obstacleEndDist - obstacleStartDist
        // is the obstacle width too narrow?
        if (obstacleWidth < MinObstacleAreaWidth) {
            const halfDelta = (MinObstacleAreaWidth - obstacleWidth) / 2
            // move start so it's half of min width from center, but no less than zero
            obstacleStartDist = Math.max(obstacleStartDist - halfDelta, 0)
            // move end so it's min width from start
            obstacleEndDist = obstacleStartDist + MinObstacleAreaWidth

            // if this pushes the end past max allowed distance, pull start and end back so that end is within allowed distance
            if (obstacleEndDist > maxAllowedDist) {
                const delta = obstacleEndDist - maxAllowedDist
                obstacleStartDist -= delta
                obstacleEndDist -= delta
            }
        }
        return [obstacleStartDist, obstacleEndDist]
    }

    /**
     * For any nav area that has internal obstacles between its corners of greater than traversable height, raise
     * that nav area to sit at the top of the obstacle, and shrink it to fit the obstacle.
     */
    private raiseAreasWithInternalObstacles(): void {
        // obstacle areas next to stairs are bad - delete them
        const areasToDelete: NavArea[] = []

        const areas = this.mesh.areaList
        for (let it = 0; it < areas.length; ++it) {
            const area = areas[it]
            if (!area) continue

            // any nav area with internal obstacles will be 1x1 (width and height = GenerationStepSize)
            if (area.sizeX !== GenerationStepSize || area.sizeY !== GenerationStepSize) continue

            let obstacleZ: [number, number] = [-FLT_MAX, -FLT_MAX]
            let obstacleZMax = -FLT_MAX
            let obstacleDir: NavDirType = NORTH
            let obstacleStartDist = GenerationStepSize
            let obstacleEndDist = 0

            let isStairNeighbor = false

            // Look at all 4 directions and determine if there are obstacles in that direction.
            for (let i = 0; i < NUM_DIRECTIONS; i++) {
                const dir = asDir(i)

                // For this direction, look at the left and right edges of the nav area relative to this direction and
                // determine if they are both blocked by obstacles.
                const corner: [NavCornerType, NavCornerType] = [asCorner((i + 3) % NUM_CORNERS), asCorner((i + 2) % NUM_CORNERS)]
                let iEdgesBlocked = 0
                const obstacleZThisDir: [number, number] = [-FLT_MAX, -FLT_MAX]
                let obstacleStartDistThisDir = GenerationStepSize
                let obstacleEndDistThisDir = 0

                for (let iEdge = 0; iEdge < 2; iEdge++) {
                    const nodeFrom = area.node[corner[iEdge as 0 | 1]]
                    if (!nodeFrom) continue

                    // is there an obstacle going from corner to corner along this edge?
                    const obstacleHeight = nodeFrom.obstacleHeight[dir]
                    if (obstacleHeight > MaxTraversableHeight) {
                        // yes, this edge is blocked
                        iEdgesBlocked++
                        const z = nodeFrom.pos.z + obstacleHeight
                        if (z > obstacleZThisDir[iEdge as 0 | 1]) obstacleZThisDir[iEdge as 0 | 1] = z
                        obstacleStartDistThisDir = Math.min(nodeFrom.obstacleStartDist[dir], obstacleStartDistThisDir)
                        obstacleEndDistThisDir = Math.max(nodeFrom.obstacleEndDist[dir], obstacleEndDistThisDir)
                    }
                }

                let BlockedEdgeCutoff = 2
                for (const connection of area.connect[dir]) {
                    if (connection.area.hasAttributes(NavAttribute.STAIRS)) {
                        isStairNeighbor = true
                        BlockedEdgeCutoff = 1 // one blocked edge is already too much when we're next to a stair
                        break
                    }
                }

                // are both edged blocked in this direction, and is the obstacle height in this direction the tallest we've seen?
                if (iEdgesBlocked >= BlockedEdgeCutoff && Math.max(obstacleZThisDir[0], obstacleZThisDir[1]) > obstacleZMax) {
                    // this is the tallest obstacle we've encountered so far, remember its details
                    obstacleZ = [obstacleZThisDir[0], obstacleZThisDir[1]]
                    obstacleZMax = Math.max(obstacleZ[0], obstacleZ[1])
                    obstacleDir = dir
                    obstacleStartDist = obstacleStartDistThisDir
                    // Valve quirk: the end distance is set from the start distance
                    obstacleEndDist = obstacleStartDistThisDir
                    void obstacleEndDistThisDir
                }
            }

            if (isStairNeighbor && obstacleZMax > -FLT_MAX) {
                areasToDelete.push(area)
                continue
            }

            // if we found an obstacle, raise this nav areas and size it to fit
            if (obstacleZMax > -FLT_MAX) {
                // enforce minimum obstacle width so we don't shrink to become a teensy nav area
                ;[obstacleStartDist, obstacleEndDist] = this.adjustObstacleDistances(obstacleStartDist, obstacleEndDist, GenerationStepSize)

                // get current corner coords
                const corner = [area.getCorner(NORTH_WEST), area.getCorner(NORTH_EAST), area.getCorner(SOUTH_EAST), area.getCorner(SOUTH_WEST)] as const
                const [cNW, cNE, cSE, cSW] = corner

                // adjust our size to fit the obstacle
                switch (obstacleDir) {
                    case NORTH:
                        cNW.y = cSW.y - obstacleEndDist
                        cNE.y = cSE.y - obstacleEndDist
                        cSW.y -= obstacleStartDist
                        cSE.y -= obstacleStartDist
                        break
                    case SOUTH:
                        cSW.y = cNW.y + obstacleEndDist
                        cSE.y = cNE.y + obstacleEndDist
                        cNW.y += obstacleStartDist
                        cNE.y += obstacleStartDist
                        obstacleZ = [obstacleZ[1], obstacleZ[0]] // swap left and right Z heights for obstacle so we can run common code below
                        break
                    default:
                        // Valve quirk: the EAST case falls through into the WEST case
                        if (obstacleDir === EAST) {
                            cNE.x = cNW.x + obstacleEndDist
                            cSE.x = cSW.x + obstacleEndDist
                            cNW.x += obstacleStartDist
                            cSW.x += obstacleStartDist
                        }
                        cNW.x = cNE.x - obstacleEndDist
                        cSW.x = cSE.x - obstacleEndDist
                        cNE.x -= obstacleStartDist
                        cSE.x -= obstacleStartDist
                        obstacleZ = [obstacleZ[1], obstacleZ[0]]
                        break
                }

                // adjust Z positions to be z pos of obstacle top
                cNW.z = obstacleZ[0]
                cNE.z = obstacleZ[1]
                cSE.z = obstacleZ[1]
                cSW.z = obstacleZ[0]

                // move the area
                this.mesh.removeNavArea(area)
                area.build(cNW, cNE, cSE, cSW)
                this.mesh.addNavArea(area)

                // remove side-to-side connections if there are any so AI does try to do things like run along fencetops
                area.removeOrthogonalConnections(obstacleDir)
                area.attributeFlags |= NavAttribute.NO_MERGE | NavAttribute.OBSTACLE_TOP
                area.attributeFlags &= ~NavAttribute.JUMP
                // clear out the nodes associated with this area's corners -- corners don't match the node positions any more
                area.resetNodes()
            }
        }

        for (const area of areasToDelete) {
            this.mesh.removeFromAreaList(area)
            this.mesh.destroyArea(area)
        }
    }

    /**
     * For any two nav areas that have an obstacle between them such as a fence, railing or small wall, creates a new
     * nav area on top of the obstacle and connects it between the areas
     */
    private createObstacleTopAreas(): void {
        const areas = this.mesh.areaList
        for (let it = 0; it < areas.length; ++it) {
            const area = areas[it]
            if (!area) continue

            // if this is a jump node (which will ultimately get removed) or is an obstacle top, ignore it
            // Valve quirk: this returns rather than continuing, ending the whole pass at the first such area.
            if (area.attributeFlags & (NavAttribute.JUMP | NavAttribute.OBSTACLE_TOP)) return

            // Look in all directions
            for (let i = NORTH; i < NUM_DIRECTIONS; i++) {
                const dir = asDir(i)

                // Look at all adjacent areas in this direction
                const iConnections = area.getAdjacentCount(dir)
                for (let j = 0; j < iConnections; j++) {
                    const areaOther = area.getAdjacentArea(dir, j)
                    if (!areaOther) continue
                    // if this is a jump node (which will ultimately get removed) or is an obstacle top, ignore it
                    if (areaOther.attributeFlags & (NavAttribute.JUMP | NavAttribute.OBSTACLE_TOP)) continue

                    // create an obstacle top if there is a one-node separation between the areas and there is an intra-node obstacle within that separation
                    if (!this.createObstacleTopAreaIfNecessary(area, areaOther, dir, false)) {
                        // if not, create an obstacle top if there is a two-node separation between the areas and the intermediate node is significantly
                        // higher than the two areas, which means there's some geometry there that causes the middle node to be higher
                        this.createObstacleTopAreaIfNecessary(area, areaOther, dir, true)
                    }
                }
            }
        }
    }

    /**
     * Creates a new nav area if an obstacle exists between the two nav areas. If bMultiNode is false, this checks if
     * there's a one-node separation between the areas, and if so if there is an obstacle detected between the nodes.
     * If bMultiNode is true, checks if there is a two-node separation between the areas, and if so if the middle node
     * is higher than the two areas, suggesting an obstacle in the middle.
     */
    private createObstacleTopAreaIfNecessary(area: NavArea, areaOther: NavArea, dir: NavDirType, bMultiNode: boolean): boolean {
        let obstacleHeightMin = FLT_MAX
        let obstacleHeightMax = 0
        let obstacleHeightStart = 0
        let obstacleHeightEnd = 0
        let obstacleDistMin = GenerationStepSize
        let obstacleDistMax = 0

        const { center, halfWidth: halfPortalWidth } = area.computePortal(areaOther, dir)

        if (halfPortalWidth > 0) {
            // get the corners to left and right of direction toward other area
            const cornerStart = asCorner(dir)
            const cornerEnd = asCorner((dir + 1) % NUM_CORNERS)
            let node = area.node[cornerStart]
            const nodeEnd = area.node[cornerEnd]
            const dirEdge = asDir((dir + 1) % NUM_DIRECTIONS)
            obstacleHeightMin = FLT_MAX
            let zStart = 0
            let zEnd = 0
            // along the edge of this area that faces the other area, look at every node that's in the portal between the two
            while (node) {
                const dx = node.pos.x - center.x
                const dy = node.pos.y - center.y
                const limit = halfPortalWidth + 1.0
                if (dx * dx + dy * dy < limit * limit) {
                    // this node is in the portal
                    let obstacleHeight = 0
                    let obstacleDistStartCur = node.obstacleStartDist[dir]
                    let obstacleDistEndCur = node.obstacleEndDist[dir]

                    if (!bMultiNode) {
                        // use the inter-node obstacle height from this node toward the next area
                        obstacleHeight = node.obstacleHeight[dir]
                    } else if (!areaOther.contains(node.pos)) {
                        // step one node toward the other area
                        const nodeTowardOtherArea = node.getConnectedNode(dir)
                        if (nodeTowardOtherArea) {
                            // see if that step took us upward a significant amount
                            const deltaZ = nodeTowardOtherArea.pos.z - node.pos.z
                            if (deltaZ > MaxTraversableHeight) {
                                // see if we've arrived in the other area
                                let bInOtherArea = false
                                if (areaOther.contains(nodeTowardOtherArea.pos)) {
                                    const z = areaOther.getZ(nodeTowardOtherArea.pos.x, nodeTowardOtherArea.pos.y)
                                    if (Math.abs(nodeTowardOtherArea.pos.z - z) < 2.0) bInOtherArea = true
                                }

                                // if we have not arrived in the other area yet, take one more step in the same direction
                                if (!bInOtherArea) {
                                    const nodeTowardOtherArea2 = nodeTowardOtherArea.getConnectedNode(dir)
                                    if (nodeTowardOtherArea2 && areaOther.contains(nodeTowardOtherArea2.pos)) {
                                        const areaDeltaZ = node.pos.z - nodeTowardOtherArea2.pos.z
                                        if (Math.abs(areaDeltaZ) <= MaxTraversableHeight) {
                                            // if we arrived in the other area, the obstacle height to get here was the peak deltaZ of the node above to get here
                                            obstacleHeight = deltaZ
                                            // make a nav area MinObstacleAreaWidth wide centered on the peak node
                                            obstacleDistStartCur = GenerationStepSize - MinObstacleAreaWidth / 2
                                            obstacleDistEndCur = GenerationStepSize + MinObstacleAreaWidth / 2
                                        }
                                    }
                                }
                            }
                        }
                    }

                    obstacleHeightMin = Math.min(obstacleHeight, obstacleHeightMin)
                    obstacleHeightMax = Math.max(obstacleHeight, obstacleHeightMax)
                    obstacleDistMin = Math.min(obstacleDistStartCur, obstacleDistMin)
                    obstacleDistMax = Math.max(obstacleDistEndCur, obstacleDistMax)

                    if (obstacleHeightStart === 0) {
                        // keep track of the obstacle height and node z pos at the start of the edge
                        obstacleHeightStart = obstacleHeight
                        zStart = node.pos.z
                    }
                    // keep track of the obstacle height and node z pos at the end of the edge
                    obstacleHeightEnd = obstacleHeight
                    zEnd = node.pos.z
                }
                if (node === nodeEnd) break

                node = node.getConnectedNode(dirEdge)
            }

            // if we had some obstacle height from EVERY node along the portal, then getting from this area to the other
            // requires scaling an obstacle, need to generate a nav area on top of it
            if (obstacleHeightMax > MaxTraversableHeight && obstacleHeightMin > MaxTraversableHeight) {
                // If the maximum obstacle height was greater than both the height at start and end of the edge, then the
                // obstacle is highest somewhere in the middle.  Use that as the height of both ends.
                if (obstacleHeightMax > obstacleHeightStart && obstacleHeightMax > obstacleHeightEnd) {
                    obstacleHeightStart = obstacleHeightMax
                    obstacleHeightEnd = obstacleHeightMax
                }

                // for south and west, swap "start" and "end" values of edges so we can use common code below
                if (dir === SOUTH || dir === WEST) {
                    ;[obstacleHeightStart, obstacleHeightEnd] = [obstacleHeightEnd, obstacleHeightStart]
                    ;[zStart, zEnd] = [zEnd, zStart]
                }
                // Enforce min area width for new area
                ;[obstacleDistMin, obstacleDistMax] = this.adjustObstacleDistances(
                    obstacleDistMin,
                    obstacleDistMax,
                    bMultiNode ? GenerationStepSize * 2 : GenerationStepSize
                )
                const newAreaWidth = obstacleDistMax - obstacleDistMin

                // Calculate new area coordinates
                AddDirectionVector(center, dir, obstacleDistMin + newAreaWidth / 2)

                let cornerNW: Vector
                let cornerNE: Vector
                let cornerSE: Vector
                let cornerSW: Vector
                if (dir === NORTH || dir === SOUTH) {
                    cornerNW = vec(center.x - halfPortalWidth, center.y - newAreaWidth / 2, zStart + obstacleHeightStart)
                    cornerNE = vec(center.x + halfPortalWidth, center.y - newAreaWidth / 2, zEnd + obstacleHeightEnd)
                    cornerSE = vec(center.x + halfPortalWidth, center.y + newAreaWidth / 2, zEnd + obstacleHeightEnd)
                    cornerSW = vec(center.x - halfPortalWidth, center.y + newAreaWidth / 2, zStart + obstacleHeightStart)
                } else {
                    cornerNW = vec(center.x - newAreaWidth / 2, center.y - halfPortalWidth, zStart + obstacleHeightStart)
                    cornerNE = vec(center.x + newAreaWidth / 2, center.y - halfPortalWidth, zEnd + obstacleHeightEnd)
                    cornerSE = vec(center.x + newAreaWidth / 2, center.y + halfPortalWidth, zEnd + obstacleHeightEnd)
                    cornerSW = vec(center.x - newAreaWidth / 2, center.y + halfPortalWidth, zStart + obstacleHeightStart)
                }

                const areaNew = this.mesh.createArea()
                areaNew.build(cornerNW, cornerNE, cornerSE, cornerSW)

                // add it to the nav area list
                this.mesh.areaList.push(areaNew)
                this.mesh.addNavArea(areaNew)

                this.log(`Created new fencetop area ${areaNew.id} between ${area.id} and ${areaOther.id}`)

                areaNew.attributeFlags = area.attributeFlags | NavAttribute.NO_MERGE | NavAttribute.OBSTACLE_TOP

                area.disconnect(areaOther)
                area.connectTo(areaNew, dir)

                areaNew.connectTo(area, OppositeDirection(dir))
                areaNew.connectTo(areaOther, dir)
                if (areaOther.isConnected(area, OppositeDirection(dir))) {
                    areaOther.disconnect(area)
                    areaOther.connectTo(areaNew, OppositeDirection(dir))
                }
                return true
            }
        }

        return false
    }

    /** Remove any obstacle top areas which overlap. */
    private removeOverlappingObstacleTopAreas(): void {
        // make a list of just the obstacle top areas to reduce the N of the N squared operation we're about to do
        const vecObstacleTopAreas = this.mesh.areaList.filter(area => area.attributeFlags & NavAttribute.OBSTACLE_TOP)

        // look at every pair of obstacle top areas
        const vecAreasToRemove: NavArea[] = []
        for (let it = 0; it < vecObstacleTopAreas.length; ++it) {
            const area = vecObstacleTopAreas[it]
            if (!area) continue

            const normal = area.computeNormal()
            const otherNormal = area.computeNormal(true)

            // Remove any obstacle areas that are steep enough to be jump areas
            const lowestNormalZ = Math.min(normal.z, otherNormal.z)
            if (lowestNormalZ < this.settings.slopeLimit) vecAreasToRemove.push(area)

            const [nw, ne, se, sw] = area.corners
            if (this.blockers.isGroundBlocked(nw, ne, se, sw)) vecAreasToRemove.push(area)

            for (let it2 = it + 1; it2 < vecObstacleTopAreas.length; it2++) {
                const areaOther = vecObstacleTopAreas[it2]
                if (!areaOther || !area.isOverlappingArea(areaOther)) continue

                if (area.containsArea(areaOther)) {
                    // if one entirely contains the other, mark the other for removal
                    vecAreasToRemove.push(areaOther)
                } else if (areaOther.containsArea(area)) {
                    vecAreasToRemove.push(area)
                } else {
                    // if they overlap without one being a superset of the other, just remove the smaller area
                    vecAreasToRemove.push(area.sizeX * area.sizeY > areaOther.sizeX * areaOther.sizeY ? areaOther : area)
                }
            }
        }

        // now go delete all the areas we want to remove
        while (vecAreasToRemove.length > 0) {
            const areaToDelete = vecAreasToRemove[0]
            if (!areaToDelete) break
            this.mesh.removeFromAreaList(areaToDelete)
            this.mesh.destroyArea(areaToDelete)

            // remove duplicates so we don't double-delete
            for (let i = vecAreasToRemove.indexOf(areaToDelete); i >= 0; i = vecAreasToRemove.indexOf(areaToDelete)) vecAreasToRemove.splice(i, 1)
        }
    }

    // ------------------------------------------------------------------------------------------------
    // Fixups
    // ------------------------------------------------------------------------------------------------

    /** Perform miscellaneous fixups to generated mesh */
    private *fixUpGeneratedAreas(): Generator<void, void, void> {
        this.fixCornerOnCornerAreas()
        yield
        this.fixConnections()
        yield
    }

    private fixConnections(): void {
        const areas = this.mesh.areaList

        // Test the steep sides of stairs for any outgoing links that cross nodes that were partially obstructed.
        for (let it = 0; it < areas.length; ++it) {
            const area = areas[it]
            if (!area || !area.hasAttributes(NavAttribute.STAIRS) || !area.hasNodes()) continue

            for (let d = 0; d < NUM_DIRECTIONS; ++d) {
                const dir = asDir(d)
                const cornerType = GetCornerTypesInDirection(dir)

                // Flat edges of stairs need to connect.  It's the slopes we don't want to climb over things for.
                const cornerDeltaZ = Math.abs(area.getCorner(cornerType[0]).z - area.getCorner(cornerType[1]).z)
                if (cornerDeltaZ < StepHeight) continue

                const connectedAreas = area.connect[dir]
                const areasToDisconnect: NavArea[] = []
                for (let i = 0; i < connectedAreas.length; ++i) {
                    const adjArea = connectedAreas[i]?.area
                    if (!adjArea || !adjArea.hasNodes()) continue

                    const portal = area.computePortal(adjArea, dir)
                    const adjPos0 = adjArea.getClosestPointOnArea(portal.center)

                    const node = area.findClosestNode(portal.center, dir)
                    const adjNode = adjArea.findClosestNode(adjPos0, OppositeDirection(dir))
                    // (Valve dereferences these before checking them)
                    if (!node || !adjNode) continue
                    const pos = node.pos
                    const adjPos = adjNode.pos

                    const adjCornerType = GetCornerTypesInDirection(OppositeDirection(dir))

                    // From the stair's perspective, we can't go up more than step height to reach the adjacent area.
                    // Also, if the adjacent area has to jump up higher than StepHeight above the stair area to reach the stairs,
                    // there's an obstruction close to the adjacent area that could prevent walking from the stairs down.
                    if (node.getGroundHeightAboveNode(cornerType[0]) > StepHeight) areasToDisconnect.push(adjArea)
                    else if (node.getGroundHeightAboveNode(cornerType[1]) > StepHeight) areasToDisconnect.push(adjArea)
                    else if (adjPos.z + adjNode.getGroundHeightAboveNode(adjCornerType[0]) > pos.z + StepHeight) areasToDisconnect.push(adjArea)
                    else if (adjPos.z + adjNode.getGroundHeightAboveNode(adjCornerType[1]) > pos.z + StepHeight) areasToDisconnect.push(adjArea)
                }

                for (const adj of areasToDisconnect) area.disconnect(adj)
            }
        }

        // Test to prevent A->C if A->B->C.  This can happen in doorways and dropdowns from rooftops.
        for (let it = 0; it < areas.length; ++it) {
            const area = areas[it]
            if (!area) continue
            const areasToDisconnect: NavArea[] = []
            for (let d = 0; d < NUM_DIRECTIONS; ++d) {
                const dir = asDir(d)
                const connectedAreas = area.connect[dir]
                for (let i = 0; i < connectedAreas.length; ++i) {
                    const adjArea = connectedAreas[i]?.area
                    if (!adjArea) continue
                    const adjConnectedAreas = adjArea.connect[dir]
                    for (let j = 0; j < adjConnectedAreas.length; ++j) {
                        const farArea = adjConnectedAreas[j]?.area
                        if (farArea && area.isConnected(farArea, dir)) areasToDisconnect.push(farArea)
                    }
                }
            }

            for (const far of areasToDisconnect) area.disconnect(far)
        }
    }

    /** Fix any spots where we there are nav nodes touching only corner-on-corner but we intend bots to be able to traverse */
    private fixCornerOnCornerAreas(): void {
        const MaxDrop = StepHeight // don't make corner on corner areas that are too steep

        const areas = this.mesh.areaList
        for (let it = 0; it < areas.length; ++it) {
            const area = areas[it]
            if (!area) continue

            // determine if we have any corners where the only nav area we touch is diagonally corner-to-corner.
            // if there are, generate additional small (0.5 x 0.5 grid size) nav areas in the corners between them if
            // map geometry allows and make connections in cardinal compass directions to create a path between the two areas.
            for (let iCorner = NORTH_WEST; iCorner < NUM_CORNERS; iCorner++) {
                // get cardinal direction to right and left of this corner
                const dirToRight = asDir(iCorner)
                const dirToLeft = asDir((iCorner + 3) % NUM_DIRECTIONS)

                // if we have any connections on cardinal compass directions on edge on either side of corner we're OK, skip this nav area
                if (
                    area.getAdjacentCount(dirToLeft) > 0 ||
                    area.getAdjacentCount(dirToRight) > 0 ||
                    area.incomingConnect[dirToLeft].length > 0 ||
                    area.incomingConnect[dirToRight].length > 0
                ) {
                    continue
                }

                const cornerPos = area.getCorner(asCorner(iCorner))
                const dirToRightTwice = DirectionRight(dirToRight)
                const dirToLeftTwice = DirectionLeft(dirToLeft)
                const dirsAlongOtherEdge: [NavDirType, NavDirType] = [dirToLeft, dirToRight]
                const dirsAlongOurEdge: [NavDirType, NavDirType] = [dirToLeftTwice, dirToRightTwice]

                // consider 2 potential new nav areas, to left and right of the corner we're considering
                for (let iDir = 0; iDir < 2; iDir++) {
                    const dirAlongOtherEdge = dirsAlongOtherEdge[iDir as 0 | 1]
                    const dirAlongOurEdge = dirsAlongOurEdge[iDir as 0 | 1]

                    // look at the point 0.5 grid units along edge of other nav area
                    const otherDelta2D = DirectionToVector2D(dirAlongOtherEdge)
                    const vecDeltaOtherEdge = vec(otherDelta2D.x * GenerationStepSize * 0.5, otherDelta2D.y * GenerationStepSize * 0.5, 0)
                    const vecOtherEdgePos = vadd(cornerPos, vecDeltaOtherEdge)

                    // see if there is a nav area at that location
                    const areaOther = this.mesh.getArea(vecOtherEdgePos)
                    if (!areaOther) continue // no other area in that location, we're not touching on corner

                    // see if we can move from our corner in that direction
                    if (!this.traceAdjacentNode(0, cornerPos, vecOtherEdgePos, MaxDrop).ok) continue // something is blocking movement

                    // get the corner of the other nav area that might touch our corner
                    const iCornerOther = asCorner((iCorner + 2) % NUM_CORNERS)
                    const cornerPosOther = areaOther.getCorner(iCornerOther)

                    if (!vequals(cornerPos, cornerPosOther)) continue // that nav area does not touch us on corner

                    // we are touching corner-to-corner with the other nav area and don't have connections in cardinal directions around
                    // the corner that touches, this is a candidate to generate new small helper nav areas.

                    // calculate the corners of the 0.5 x 0.5 nav area we would consider building between us and the other nav area whose corner we touch
                    const ourDelta2D = DirectionToVector2D(dirAlongOurEdge)
                    const vecDeltaOurEdge = vec(ourDelta2D.x * GenerationStepSize * 0.5, ourDelta2D.y * GenerationStepSize * 0.5, 0)
                    const vecCorner: [Vector, Vector, Vector, Vector] = [
                        vadd(vadd(cornerPos, vecDeltaOtherEdge), vecDeltaOurEdge), // far corner of new nav area
                        vadd(cornerPos, vecDeltaOtherEdge), // intersection of far edge of new nav area with other nav area we touch
                        vcopy(cornerPos), // common corner of this nav area, nav area we touch, and new nav area
                        vadd(cornerPos, vecDeltaOurEdge) // intersection of far edge of new nav area with this nav area
                    ]

                    // can we move from edge of other area to far corner of new node
                    if (!this.traceAdjacentNode(0, vecCorner[1], vecCorner[0], MaxDrop).ok) continue
                    // can we move from edge of this area to far corner of new node
                    const result = this.traceAdjacentNode(0, vecCorner[3], vecCorner[0], MaxDrop)
                    if (!result.ok) continue // new node would not fit

                    // as sanity check, make sure there's not already a nav area there, shouldn't be
                    if (this.mesh.getArea(vecCorner[0])) continue

                    vecCorner[0] = vcopy(result.trace.endPos)

                    // arrange the corners of the new nav area by compass direction
                    const { nw, ne, se, sw } = classifyCorners(vecCorner)
                    if (this.blockers.isGroundBlocked(nw, ne, se, sw)) continue

                    // create a new nav area
                    const areaNew = this.mesh.createArea()
                    areaNew.build(nw, ne, se, sw)

                    // add it to the nav area list
                    this.mesh.areaList.push(areaNew)
                    this.mesh.addNavArea(areaNew)

                    areaNew.attributeFlags = area.attributeFlags

                    // reciprocally connect between this area and new area
                    area.connectTo(areaNew, dirAlongOtherEdge)
                    areaNew.connectTo(area, OppositeDirection(dirAlongOtherEdge))

                    // reciprocally connect between other area and new area
                    areaOther.connectTo(areaNew, dirAlongOurEdge)
                    areaNew.connectTo(areaOther, OppositeDirection(dirAlongOurEdge))
                }
            }
        }
    }

    // ------------------------------------------------------------------------------------------------
    // Ladders
    // ------------------------------------------------------------------------------------------------

    private connectGeneratedLadder(ladder: NavLadder, maxHeightAboveTopArea: number): void {
        const nearLadderRange = 75.0

        // Find naviagtion area at bottom of ladder

        // get approximate postion of player on ladder
        let center = vadd(ladder.bottom, vec(0, 0, GenerationStepSize))
        AddDirectionVector(center, ladder.dir, HalfHumanWidth)

        ladder.bottomArea = this.mesh.getNearestArea(center) ?? null
        if (ladder.bottomArea && this.blockers.isMoveBlocked(center, ladder.bottomArea.getClosestPointOnArea(center))) ladder.bottomArea = null
        if (!ladder.bottomArea) {
            this.log(`ERROR: Unconnected ladder bottom at ( ${ladder.bottom.x}, ${ladder.bottom.y}, ${ladder.bottom.z} )`)
        } else {
            // store reference to ladder in the area
            ladder.bottomArea.addLadderUp(ladder)
        }

        // Find adjacent navigation areas at the top of the ladder

        // get approximate postion of player on ladder
        center = vadd(ladder.top, vec(0, 0, GenerationStepSize))
        AddDirectionVector(center, ladder.dir, HalfHumanWidth)

        const beneathLimit = Math.min(120.0, ladder.top.z - ladder.bottom.z + HalfHumanWidth)

        const notBottom = (area: NavArea | null): NavArea | null => (area === ladder.bottomArea ? null : area)

        // find "ahead" area
        ladder.topForwardArea = notBottom(this.findFirstAreaInDirection(center, OppositeDirection(ladder.dir), nearLadderRange, beneathLimit).area)
        // find "left" area
        ladder.topLeftArea = notBottom(this.findFirstAreaInDirection(center, DirectionLeft(ladder.dir), nearLadderRange, beneathLimit).area)
        // find "right" area
        ladder.topRightArea = notBottom(this.findFirstAreaInDirection(center, DirectionRight(ladder.dir), nearLadderRange, beneathLimit).area)
        // find "behind" area - must look farther, since ladder is against the wall away from this area
        ladder.topBehindArea = notBottom(this.findFirstAreaInDirection(center, ladder.dir, 2.0 * nearLadderRange, beneathLimit).area)

        // can't include behind area, since it is not used when going up a ladder
        if (!ladder.topForwardArea && !ladder.topLeftArea && !ladder.topRightArea) {
            this.log(`ERROR: Unconnected ladder top at ( ${ladder.top.x}, ${ladder.top.y}, ${ladder.top.z} )`)
        }

        // store reference to ladder in the area(s)
        ladder.topForwardArea?.addLadderDown(ladder)
        ladder.topLeftArea?.addLadderDown(ladder)
        ladder.topRightArea?.addLadderDown(ladder)

        if (ladder.topBehindArea) {
            ladder.topBehindArea.addLadderDown(ladder)
            // Valve quirk: CNavLadder::Disconnect clears the first slot holding this area, so the ladder forgets it
            ladder.disconnect(ladder.topBehindArea)
        }

        // adjust top of ladder to highest connected area
        let topZ = ladder.bottom.z + 5.0
        let topAdjusted = false
        for (const topArea of [ladder.topForwardArea, ladder.topLeftArea, ladder.topRightArea, ladder.topBehindArea]) {
            if (!topArea) continue
            const close = topArea.getClosestPointOnArea(ladder.top)
            if (topZ < close.z) {
                topZ = close.z
                topAdjusted = true
            }
        }

        if (topAdjusted) {
            if (maxHeightAboveTopArea > 0.0) ladder.top.z = Math.min(topZ + maxHeightAboveTopArea, ladder.top.z)
            else ladder.top.z = topZ // not manually specifying a top, so snap exactly
        }

        // Determine whether this ladder is "dangling" or not
        // "Dangling" ladders are too high to go up
        if (ladder.bottomArea) {
            const bottomSpot = ladder.bottomArea.getClosestPointOnArea(ladder.bottom)
            if (ladder.bottom.z - bottomSpot.z > HumanHeight) ladder.bottomArea.disconnectLadder(ladder)
        }
    }
}

/**
 * Given arbitrary corners of a compass grid-aligned rectangle, classify them by compass direction.
 */
const classifyCorners = (vecs: readonly Vector[]): { nw: Vector; ne: Vector; se: Vector; sw: Vector } => {
    const first = vecs[0] ?? vec(0, 0, 0)
    let nw = first
    let ne = first
    let se = first
    let sw = first

    for (const v of vecs) {
        if (v.x <= nw.x && v.y <= nw.y) nw = v
        if (v.x >= ne.x && v.y <= ne.y) ne = v
        if (v.x >= se.x && v.y >= se.y) se = v
        if (v.x <= sw.x && v.y >= sw.y) sw = v
    }
    return { nw: vcopy(nw), ne: vcopy(ne), se: vcopy(se), sw: vcopy(sw) }
}
