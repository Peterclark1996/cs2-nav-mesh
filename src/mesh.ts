/**
 * The navigation mesh: its areas and ladders, the spatial grid Valve uses to look areas up (`CNavMesh`), and the
 * public query / path finding / debug / save API.
 */
import { type Extent, extentIsOverlapping, NavArea } from "./area.js"
import type { NavPoint } from "./clearance.js"
import { HalfHumanHeight, StepHeight } from "./constants.js"
import { createCs2World } from "./cs2-world.js"
import { NavDebugDrawer, type NavDebugOptions, type NavPathDrawOptions } from "./debug.js"
import { NavLadder } from "./ladder.js"
import { type Vector, vec, vlengthSqr, vsub } from "./math.js"
import { buildNavPath, type FindPathOptions, findClearPoint, type NavPath } from "./pathfind.js"
import { type NavMeshJSON, serializeNavMesh } from "./serialize.js"
import type { NavWorld } from "./world.js"

export interface NearestAreaOptions {
    /** Only consider areas within this distance. Default 10000. */
    maxDistance?: number
    /** Require line of sight from the position to the area. Default false. */
    checkLOS?: boolean
    /** Fail if there is no ground below the position. Default true (Valve's default). */
    checkGround?: boolean
}

export interface NavMeshOptions {
    /** World used by queries that trace (nearest area ground checks, line of sight). Defaults to cs_script traces. */
    world?: NavWorld
}

export class NavMesh {
    /** @internal TheNavAreas - every area, in Valve's order */
    readonly areaList: NavArea[] = []
    /** @internal */
    readonly ladderList: NavLadder[] = []

    private grid: NavArea[][] = []
    private minX = 0
    private minY = 0
    private gridSizeX = 0
    private gridSizeY = 0
    private readonly gridCellSize = 300.0

    private nextAreaId = 1
    private nextLadderId = 1
    private readonly areasById = new Map<number, NavArea>()
    private searchMarker = 0
    private worldValue: NavWorld | undefined

    // A* open list (CNavArea's statics)
    /** @internal */
    masterMarker = 1
    /** @internal */
    openList: NavArea | null = null
    /** @internal */
    openListTail: NavArea | null = null

    private readonly debugDrawer = new NavDebugDrawer(this)

    constructor(options: NavMeshOptions = {}) {
        this.worldValue = options.world
    }

    // ------------------------------------------------------------------------------------------------
    // Public API
    // ------------------------------------------------------------------------------------------------

    /** Every area in the mesh. */
    get areas(): readonly NavArea[] {
        return this.areaList
    }

    /** Every ladder in the mesh. */
    get ladders(): readonly NavLadder[] {
        return this.ladderList
    }

    /** The world used for traces. Defaults to cs_script traces. */
    get world(): NavWorld {
        if (!this.worldValue) this.worldValue = createCs2World()
        return this.worldValue
    }

    set world(world: NavWorld) {
        this.worldValue = world
    }

    getAreaById(id: number): NavArea | undefined {
        return this.areasById.get(id)
    }

    /**
     * The area directly beneath `pos` (Valve's `GetNavArea`): `pos` must be inside the area in 2D, and the area no
     * more than `beneathLimit` below it (or 5 units above it).
     */
    getArea(pos: Vector, beneathLimit = 120.0): NavArea | undefined {
        if (this.grid.length === 0) return undefined

        // get list in cell that contains position
        const x = this.worldToGridX(pos.x)
        const y = this.worldToGridY(pos.y)
        const areaVector = this.grid[x + y * this.gridSizeX] ?? []

        // search cell list to find correct area
        let use: NavArea | undefined
        let useZ = -99999999.9
        const testPos = vec(pos.x, pos.y, pos.z + 5)

        for (const area of areaVector) {
            // check if position is within 2D boundaries of this area
            if (!area.isOverlapping(testPos)) continue

            // project position onto area to get Z
            const z = area.getZAt(testPos)

            // if area is above us, skip it
            if (z > testPos.z) continue

            // if area is too far below us, skip it
            if (z < pos.z - beneathLimit) continue

            // if area is higher than the one we have, use this instead
            if (z > useZ) {
                use = area
                useZ = z
            }
        }

        return use
    }

    /**
     * The closest area to `pos` (Valve's `GetNearestNavArea`). Used to find a starting area when a position is
     * off the mesh.
     */
    getNearestArea(pos: Vector, options: NearestAreaOptions = {}): NavArea | undefined {
        const maxDist = options.maxDistance ?? 10000.0
        const checkLOS = options.checkLOS ?? false
        const checkGround = options.checkGround ?? true

        if (this.grid.length === 0) return undefined

        let close: NavArea | undefined
        let closeDistSq = maxDist * maxDist

        // quick check
        if (!checkLOS && !checkGround) {
            close = this.getArea(pos)
            if (close) return close
        }

        // ensure source position is well behaved
        const source = vec(pos.x, pos.y, pos.z)
        const ground = this.getGroundHeight(pos)
        if (ground) source.z = ground.height
        else if (checkGround) return undefined

        source.z += HalfHumanHeight

        const searchMarker = this.nextSearchMarker()

        const originX = this.worldToGridX(pos.x)
        const originY = this.worldToGridY(pos.y)
        let shiftLimit = Math.ceil(maxDist / this.gridCellSize)

        // Search in increasing rings out from origin, starting with the cell that contains the given position.
        for (let shift = 0; shift <= shiftLimit; ++shift) {
            for (let x = originX - shift; x <= originX + shift; ++x) {
                if (x < 0 || x >= this.gridSizeX) continue

                for (let y = originY - shift; y <= originY + shift; ++y) {
                    if (y < 0 || y >= this.gridSizeY) continue

                    // only check these areas if we're on the outer edge of our spiral
                    if (x > originX - shift && x < originX + shift && y > originY - shift && y < originY + shift) continue

                    for (const area of this.grid[x + y * this.gridSizeX] ?? []) {
                        // skip if we've already visited this area
                        if (area.nearNavSearchMarker === searchMarker) continue
                        area.nearNavSearchMarker = searchMarker

                        const areaPos = area.getClosestPointOnArea(source)
                        const distSq = vlengthSqr(vsub(areaPos, pos))

                        // keep the closest area
                        if (distSq >= closeDistSq) continue

                        if (checkLOS && !this.hasLineOfSightToArea(pos, areaPos)) continue

                        closeDistSq = distSq
                        close = area

                        // look one more step outwards
                        shiftLimit = shift + 1
                    }
                }
            }
        }

        return close
    }

    /**
     * Find a path from `from` to `to` with Valve's A* (`NavAreaBuildPath` + `ShortestPathCost`).
     * Returns undefined when either position is off the mesh or no path exists (unless `allowPartial` is set).
     */
    findPath(from: Vector, to: Vector, options: FindPathOptions = {}): NavPath | undefined {
        return buildNavPath(this, from, to, options)
    }

    /**
     * The closest place to `pos` that is at least `radius` away from walls and ledges, or as far as possible where there
     * isn't enough room. Off-mesh positions use the nearest area. Returns undefined when the mesh is empty.
     */
    getClearPoint(pos: Vector, radius: number): NavPoint | undefined {
        return findClearPoint(this, pos, radius)
    }

    /** True if there is a path between the two positions. */
    isReachable(from: Vector, to: Vector, options: Omit<FindPathOptions, "allowPartial" | "radius"> = {}): boolean {
        return this.findPath(from, to, { ...options, allowPartial: false }) !== undefined
    }

    /**
     * Turn debug drawing on or off. While on, the mesh is redrawn every `interval` seconds with
     * `Instance.DebugLine` (debug overlays only show in dev environments / with sv_cheats).
     */
    setDebug(enabled: boolean, options: NavDebugOptions = {}): void {
        this.debugDrawer.setEnabled(enabled, options)
    }

    get isDebugEnabled(): boolean {
        return this.debugDrawer.enabled
    }

    /** Draw the mesh once, for `duration` seconds. */
    drawDebug(options: NavDebugOptions & { duration?: number } = {}): void {
        this.debugDrawer.drawOnce(options)
    }

    /** Draw a path returned by `findPath`. */
    drawPath(path: NavPath, options: NavPathDrawOptions = {}): void {
        this.debugDrawer.drawPath(path, options)
    }

    /** A plain JSON representation of the mesh (`JSON.stringify(mesh)` works too). Load it with `loadNavMesh`. */
    toJSON(): NavMeshJSON {
        return serializeNavMesh(this)
    }

    // ------------------------------------------------------------------------------------------------
    // Internal: area lifecycle
    // ------------------------------------------------------------------------------------------------

    /** CNavMesh::CreateArea @internal */
    createArea(id?: number): NavArea {
        const areaId = id ?? this.nextAreaId
        this.nextAreaId = Math.max(this.nextAreaId, areaId + 1)
        const area = new NavArea(this, areaId)
        this.areasById.set(areaId, area)
        return area
    }

    /** CNavMesh::DestroyArea - runs the CNavArea destructor: notify everything, remove from the grid. @internal */
    destroyArea(dead: NavArea): void {
        for (const area of this.areaList) if (area !== dead) area.onDestroyNotify(dead)
        for (const ladder of this.ladderList) ladder.onDestroyNotify(dead)
        this.removeNavArea(dead)
        if (this.areasById.get(dead.id) === dead) this.areasById.delete(dead.id)

        // the destructor also frees the dead area's own lists (Valve's code occasionally keeps using a dead area)
        for (let d = 0; d < 4; ++d) {
            dead.connect[d as 0 | 1 | 2 | 3].length = 0
            dead.incomingConnect[d as 0 | 1 | 2 | 3].length = 0
        }
        dead.ladder[0].length = 0
        dead.ladder[1].length = 0
    }

    /** TheNavAreas.FindAndRemove @internal */
    removeFromAreaList(area: NavArea): void {
        const index = this.areaList.indexOf(area)
        if (index >= 0) this.areaList.splice(index, 1)
    }

    /** @internal */
    createLadder(top: Vector, bottom: Vector, id?: number): NavLadder {
        const ladderId = id ?? this.nextLadderId
        this.nextLadderId = Math.max(this.nextLadderId, ladderId + 1)
        return new NavLadder(ladderId, top, bottom)
    }

    // ------------------------------------------------------------------------------------------------
    // Internal: grid
    // ------------------------------------------------------------------------------------------------

    /** Allocate the grid and define its extents. @internal */
    allocateGrid(minX: number, maxX: number, minY: number, maxY: number): void {
        this.minX = minX
        this.minY = minY
        this.gridSizeX = Math.trunc((maxX - minX) / this.gridCellSize) + 1
        this.gridSizeY = Math.trunc((maxY - minY) / this.gridCellSize) + 1
        this.grid = Array.from({ length: this.gridSizeX * this.gridSizeY }, () => [])
    }

    /** True once the grid has been allocated. @internal */
    hasGrid(): boolean {
        return this.grid.length > 0
    }

    /** Allocate the grid around every area and add them all, as Valve does when loading a mesh. @internal */
    rebuildGrid(): void {
        if (this.areaList.length === 0) {
            this.allocateGrid(0, 0, 0, 0)
            return
        }
        let loX = 9999999999.9
        let loY = 9999999999.9
        let hiX = -9999999999.9
        let hiY = -9999999999.9
        for (const area of this.areaList) {
            const extent = area.getExtent()
            if (extent.lo.x < loX) loX = extent.lo.x
            if (extent.lo.y < loY) loY = extent.lo.y
            if (extent.hi.x > hiX) hiX = extent.hi.x
            if (extent.hi.y > hiY) hiY = extent.hi.y
        }
        this.allocateGrid(loX, hiX, loY, hiY)
        for (const area of this.areaList) this.addNavArea(area)
    }

    /** Add an area to the grid. @internal */
    addNavArea(area: NavArea): void {
        if (this.grid.length === 0) this.allocateGrid(0, 0, 0, 0)

        const loX = this.worldToGridX(area.nwCorner.x)
        const loY = this.worldToGridY(area.nwCorner.y)
        const hiX = this.worldToGridX(area.seCorner.x)
        const hiY = this.worldToGridY(area.seCorner.y)

        for (let y = loY; y <= hiY; ++y) {
            for (let x = loX; x <= hiX; ++x) this.grid[x + y * this.gridSizeX]?.push(area)
        }
        this.areasById.set(area.id, area)
    }

    /** Remove an area from the grid. @internal */
    removeNavArea(area: NavArea): void {
        if (this.grid.length === 0) return

        const loX = this.worldToGridX(area.nwCorner.x)
        const loY = this.worldToGridY(area.nwCorner.y)
        const hiX = this.worldToGridX(area.seCorner.x)
        const hiY = this.worldToGridY(area.seCorner.y)

        for (let y = loY; y <= hiY; ++y) {
            for (let x = loX; x <= hiX; ++x) {
                const cell = this.grid[x + y * this.gridSizeX]
                if (!cell) continue
                const index = cell.indexOf(area)
                if (index >= 0) cell.splice(index, 1)
            }
        }
    }

    private worldToGridX(wx: number): number {
        const x = Math.trunc((wx - this.minX) / this.gridCellSize)
        if (x < 0) return 0
        if (x >= this.gridSizeX) return this.gridSizeX - 1
        return x
    }

    private worldToGridY(wy: number): number {
        const y = Math.trunc((wy - this.minY) / this.gridCellSize)
        if (y < 0) return 0
        if (y >= this.gridSizeY) return this.gridSizeY - 1
        return y
    }

    private nextSearchMarker(): number {
        this.searchMarker = (this.searchMarker + 1) % 0x7fffffff
        if (this.searchMarker === 0) this.searchMarker = 1
        return this.searchMarker
    }

    /**
     * Apply the functor to all areas that overlap the given extent; stops (returning false) when it returns false.
     * @internal
     */
    forAllAreasOverlappingExtent(extent: Extent, func: (area: NavArea) => boolean): boolean {
        if (this.grid.length === 0) return true

        const searchMarker = this.nextSearchMarker()

        const startX = this.worldToGridX(extent.lo.x)
        const endX = this.worldToGridX(extent.hi.x)
        const startY = this.worldToGridY(extent.lo.y)
        const endY = this.worldToGridY(extent.hi.y)

        for (let x = startX; x <= endX; ++x) {
            for (let y = startY; y <= endY; ++y) {
                const cell = this.grid[x + y * this.gridSizeX]
                if (!cell) return true

                for (let i = 0; i < cell.length; ++i) {
                    const area = cell[i]
                    if (!area || area.nearNavSearchMarker === searchMarker) continue
                    area.nearNavSearchMarker = searchMarker
                    if (extentIsOverlapping(extent, area.getExtent()) && !func(area)) return false
                }
            }
        }
        return true
    }

    // ------------------------------------------------------------------------------------------------
    // Internal: ground queries
    // ------------------------------------------------------------------------------------------------

    /** CNavMesh::GetGroundHeight - the ground below `pos`, tolerating being slightly inside the floor. @internal */
    getGroundHeight(pos: Vector): { height: number; normal: Vector } | undefined {
        const flMaxOffset = 100.0
        const to = vec(pos.x, pos.y, pos.z - 10000.0)
        const from = vec(pos.x, pos.y, pos.z + HalfHumanHeight + 1e-3)
        while (to.z - pos.z < flMaxOffset) {
            const result = this.world.traceLine(from, to, "walkable")
            if (!result.startSolid && (result.fraction === 1.0 || from.z - result.endPos.z >= HalfHumanHeight)) {
                const n = result.normal
                return { height: result.endPos.z, normal: n.x === 0 && n.y === 0 && n.z === 0 ? vec(0, 0, 1) : vec(n.x, n.y, n.z) }
            }
            to.z = result.startSolid ? from.z : result.endPos.z
            from.z = to.z + HalfHumanHeight + 1e-3
        }
        return undefined
    }

    /** CNavMesh::GetSimpleGroundHeight @internal */
    getSimpleGroundHeight(pos: Vector): { height: number; normal: Vector } | undefined {
        const result = this.world.traceLine(pos, vec(pos.x, pos.y, pos.z - 9999.9), "solid")
        if (result.startSolid) return undefined
        return { height: result.endPos.z, normal: result.normal }
    }

    private hasLineOfSightToArea(pos: Vector, areaPos: Vector): boolean {
        // make sure 'pos' is not embedded in the world
        let result = this.world.traceLine(pos, vec(pos.x, pos.y, pos.z + StepHeight), "solid")
        const safePos = result.startSolid ? vec(result.endPos.x, result.endPos.y, result.endPos.z + 1.0) : pos

        // Don't bother tracing from the nav area up to safePos.z if it's within StepHeight of the area
        const heightDelta = Math.abs(areaPos.z - safePos.z)
        if (heightDelta > StepHeight) {
            // trace to the height of the original point
            result = this.world.traceLine(vec(areaPos.x, areaPos.y, areaPos.z + StepHeight), vec(areaPos.x, areaPos.y, safePos.z), "solid")
            if (result.fraction !== 1.0) return false
        }

        // trace to the original point's height above the area
        result = this.world.traceLine(safePos, vec(areaPos.x, areaPos.y, safePos.z + StepHeight), "solid")
        return result.fraction === 1.0
    }
}
