/**
 * JSON save / load. The format stores what Valve's `.nav` file stores for each area and ladder (corners, attributes,
 * connections, ladder links), so loading a saved mesh behaves exactly like loading a generated `.nav`.
 */
import type { NavArea } from "./area.js"
import { asDir, LADDER_DOWN, LADDER_UP, type NavDirType, NUM_DIRECTIONS, OppositeDirection } from "./constants.js"
import { type Vector, vec, vlength, vsub } from "./math.js"
import type { NavMesh } from "./mesh.js"

export const NAV_MESH_JSON_FORMAT = "cs2-nav-mesh"
export const NAV_MESH_JSON_VERSION = 1

type Vec3Tuple = [number, number, number]

export interface NavAreaJSON {
    id: number
    /** north-west corner */
    nw: Vec3Tuple
    /** south-east corner */
    se: Vec3Tuple
    /** height of the north-east corner */
    neZ: number
    /** height of the south-west corner */
    swZ: number
    attributes: number
    /** ids of connected areas, per direction: north, east, south, west */
    connections: [number[], number[], number[], number[]]
    /** ids of the ladders going up / down from this area (omitted when there are none) */
    ladders?: [number[], number[]]
}

export interface NavLadderJSON {
    id: number
    top: Vec3Tuple
    bottom: Vec3Tuple
    width: number
    length: number
    /** direction the climbable side faces */
    dir: NavDirType
    /** area ids (0 = none) */
    topForwardArea: number
    topLeftArea: number
    topRightArea: number
    topBehindArea: number
    bottomArea: number
}

export interface NavMeshJSON {
    format: typeof NAV_MESH_JSON_FORMAT
    version: number
    areas: NavAreaJSON[]
    ladders: NavLadderJSON[]
}

const tuple = (v: Vector): Vec3Tuple => [v.x, v.y, v.z]
const fromTuple = (t: readonly number[]): Vector => vec(t[0] ?? 0, t[1] ?? 0, t[2] ?? 0)

/** @internal */
export const serializeNavMesh = (mesh: NavMesh): NavMeshJSON => {
    // only reference areas that are part of the mesh
    const live = new Set(mesh.areaList)
    const ids = (list: readonly { area: NavArea }[]): number[] => list.filter(c => live.has(c.area)).map(c => c.area.id)
    const areaId = (area: NavArea | null): number => (area && live.has(area) ? area.id : 0)

    return {
        format: NAV_MESH_JSON_FORMAT,
        version: NAV_MESH_JSON_VERSION,
        areas: mesh.areaList.map(area => ({
            id: area.id,
            nw: tuple(area.nwCorner),
            se: tuple(area.seCorner),
            neZ: area.neZ,
            swZ: area.swZ,
            attributes: area.attributeFlags,
            connections: [ids(area.connect[0]), ids(area.connect[1]), ids(area.connect[2]), ids(area.connect[3])],
            ...(area.ladder[LADDER_UP].length > 0 || area.ladder[LADDER_DOWN].length > 0
                ? { ladders: [area.ladder[LADDER_UP].map(l => l.id), area.ladder[LADDER_DOWN].map(l => l.id)] as [number[], number[]] }
                : {})
        })),
        ladders: mesh.ladderList.map(ladder => ({
            id: ladder.id,
            top: tuple(ladder.top),
            bottom: tuple(ladder.bottom),
            width: ladder.width,
            length: ladder.length,
            dir: ladder.dir,
            topForwardArea: areaId(ladder.topForwardArea),
            topLeftArea: areaId(ladder.topLeftArea),
            topRightArea: areaId(ladder.topRightArea),
            topBehindArea: areaId(ladder.topBehindArea),
            bottomArea: areaId(ladder.bottomArea)
        }))
    }
}

/** Parse and validate saved mesh data. @internal */
export const parseNavMeshJSON = (input: string | NavMeshJSON): NavMeshJSON => {
    const data: unknown = typeof input === "string" ? JSON.parse(input) : input
    if (!data || typeof data !== "object") throw new Error("Invalid nav mesh JSON: expected an object")
    const record = data as Partial<NavMeshJSON>
    if (record.format !== NAV_MESH_JSON_FORMAT) throw new Error(`Invalid nav mesh JSON: format is not "${NAV_MESH_JSON_FORMAT}"`)
    if (record.version !== NAV_MESH_JSON_VERSION) throw new Error(`Unsupported nav mesh JSON version ${String(record.version)}`)
    if (!Array.isArray(record.areas)) throw new Error("Invalid nav mesh JSON: missing areas")
    return { format: NAV_MESH_JSON_FORMAT, version: NAV_MESH_JSON_VERSION, areas: record.areas, ladders: record.ladders ?? [] }
}

/**
 * Fill an empty mesh from saved data, the way Valve's `CNavMesh::Load` + `PostLoad` do: create the areas in file
 * order, build the grid around them, then resolve connection ids and recompute connection lengths.
 * @internal
 */
export const populateNavMesh = (mesh: NavMesh, data: NavMeshJSON): void => {
    const byId = new Map<number, NavArea>()
    for (const saved of data.areas) {
        if (byId.has(saved.id)) throw new Error(`Invalid nav mesh JSON: duplicate area id ${saved.id}`)
        const area = mesh.createArea(saved.id)
        const nw = fromTuple(saved.nw)
        const se = fromTuple(saved.se)
        area.build(nw, vec(se.x, nw.y, saved.neZ), se, vec(nw.x, se.y, saved.swZ))
        area.attributeFlags = saved.attributes
        mesh.areaList.push(area)
        byId.set(saved.id, area)
    }

    mesh.rebuildGrid()

    const resolve = (id: number): NavArea => {
        const area = byId.get(id)
        if (!area) throw new Error(`Invalid nav mesh JSON: connection to unknown area ${id}`)
        return area
    }

    for (const saved of data.areas) {
        const area = resolve(saved.id)
        for (let d = 0; d < NUM_DIRECTIONS; ++d) {
            for (const id of saved.connections[d] ?? []) {
                const other = resolve(id)
                area.connect[asDir(d)].push({ area: other, length: vlength(vsub(other.centerPos, area.centerPos)) })
            }
        }
    }

    // rebuild the one-way "incoming" lists
    for (const area of mesh.areaList) {
        for (let d = 0; d < NUM_DIRECTIONS; ++d) {
            const dir = asDir(d)
            for (const { area: other } of area.connect[dir]) {
                if (!other.isConnected(area, OppositeDirection(dir))) other.addIncomingConnection(area, OppositeDirection(dir))
            }
        }
    }

    for (const saved of data.ladders) {
        const ladder = mesh.createLadder(fromTuple(saved.top), fromTuple(saved.bottom), saved.id)
        ladder.width = saved.width
        ladder.length = saved.length
        ladder.setDir(asDir(saved.dir))
        const optional = (id: number): NavArea | null => (id ? resolve(id) : null)
        ladder.topForwardArea = optional(saved.topForwardArea)
        ladder.topLeftArea = optional(saved.topLeftArea)
        ladder.topRightArea = optional(saved.topRightArea)
        ladder.topBehindArea = optional(saved.topBehindArea)
        ladder.bottomArea = optional(saved.bottomArea)
        mesh.ladderList.push(ladder)
    }

    // the areas' own ladder lists
    const laddersById = new Map(mesh.ladderList.map(ladder => [ladder.id, ladder]))
    for (const saved of data.areas) {
        if (!saved.ladders) continue
        const area = resolve(saved.id)
        const lists = [
            [LADDER_UP, saved.ladders[0]],
            [LADDER_DOWN, saved.ladders[1]]
        ] as const
        for (const [dir, ids] of lists) {
            for (const id of ids) {
                const ladder = laddersById.get(id)
                if (!ladder) throw new Error(`Invalid nav mesh JSON: area ${saved.id} references unknown ladder ${id}`)
                area.ladder[dir].push(ladder)
            }
        }
    }
}
