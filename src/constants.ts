/**
 * Constants of Valve's navigation mesh system (Source SDK 2013 `nav.h`), using the
 * Counter-Strike (`CSTRIKE_DLL`) values where the SDK has game specific ones.
 */
import { type Vector, vec } from "./math.js"

/** Size of one sampling step, and so the smallest nav area. */
export const GenerationStepSize = 25.0
/** If delta Z is less than this, we can jump up on it. */
export const JumpHeight = 41.8
/** If delta Z is less than or equal to this, we can jump-crouch up on it (Counter-Strike value). */
export const JumpCrouchHeight = 58.0
/** If delta Z is greater than this, we have to jump to get up. */
export const StepHeight = 18.0
/** Distance at which we will die if we fall (Counter-Strike value). */
export const DeathDrop = 200.0
/** CS bots assume all jump up links are reachable. */
export const ClimbUpHeight = JumpCrouchHeight
/** Height which we consider a significant cliff which we would not want to fall off of. */
export const CliffHeight = 300.0

export const HalfHumanWidth = 16
export const HalfHumanHeight = 35.5
export const HumanHeight = 71
export const HumanEyeHeight = 62
export const HumanCrouchHeight = 55
export const HumanCrouchEyeHeight = 37

/** `VEC_DUCK_HULL_MAX.z` for Counter-Strike. */
export const DuckHullMaxZ = 54

/** Max internal obstacle height that can occur between nav nodes and safely disregarded. */
export const MaxTraversableHeight = StepHeight
/** Min width of a nav area we will generate on top of an obstacle. */
export const MinObstacleAreaWidth = 10.0

/** Common bounding box for generation traces. */
export const NavTraceMins: Vector = vec(-0.45, -0.45, 0)
export const NavTraceMaxs: Vector = vec(0.45, 0.45, HumanCrouchHeight)

/** Area attribute flags (`NavAttributeType`). */
export const NavAttribute = {
    /** Must crouch to use this area. */
    CROUCH: 0x00000001,
    /** Must jump to traverse this area (only used during generation). */
    JUMP: 0x00000002,
    PRECISE: 0x00000004,
    NO_JUMP: 0x00000008,
    STOP: 0x00000010,
    RUN: 0x00000020,
    WALK: 0x00000040,
    AVOID: 0x00000080,
    TRANSIENT: 0x00000100,
    DONT_HIDE: 0x00000200,
    STAND: 0x00000400,
    NO_HOSTAGES: 0x00000800,
    /** This area represents stairs. */
    STAIRS: 0x00001000,
    /** Don't merge this area with adjacent areas. */
    NO_MERGE: 0x00002000,
    /** This area is the climb point on the tip of an obstacle (fence top, railing...). */
    OBSTACLE_TOP: 0x00004000,
    /** This area is adjacent to a drop of at least CliffHeight. */
    CLIFF: 0x00008000
} as const

/** Compass directions. North is -Y, east is +X, exactly as in Valve's nav mesh. */
export const NavDirection = {
    NORTH: 0,
    EAST: 1,
    SOUTH: 2,
    WEST: 3
} as const
export type NavDirType = 0 | 1 | 2 | 3

export const NORTH = 0
export const EAST = 1
export const SOUTH = 2
export const WEST = 3
export const NUM_DIRECTIONS = 4

/** Area corners. */
export const NavCorner = {
    NORTH_WEST: 0,
    NORTH_EAST: 1,
    SOUTH_EAST: 2,
    SOUTH_WEST: 3
} as const
export type NavCornerType = 0 | 1 | 2 | 3

export const NORTH_WEST = 0
export const NORTH_EAST = 1
export const SOUTH_EAST = 2
export const SOUTH_WEST = 3
export const NUM_CORNERS = 4

/** How a path moves from one area to the next (`NavTraverseType`). The first four match the directions. */
export const NavTraverse = {
    NORTH: 0,
    EAST: 1,
    SOUTH: 2,
    WEST: 3,
    LADDER_UP: 4,
    LADDER_DOWN: 5,
    JUMP: 6,
    ELEVATOR_UP: 7,
    ELEVATOR_DOWN: 8
} as const
export type NavTraverseType = (typeof NavTraverse)[keyof typeof NavTraverse]

export const GO_LADDER_UP = 4
export const GO_LADDER_DOWN = 5
export const NUM_TRAVERSE_TYPES = 9

export const LADDER_UP = 0
export const LADDER_DOWN = 1

export const DIRECTIONS: readonly NavDirType[] = [NORTH, EAST, SOUTH, WEST]
export const CORNERS: readonly NavCornerType[] = [NORTH_WEST, NORTH_EAST, SOUTH_EAST, SOUTH_WEST]

const opposite: readonly NavDirType[] = [SOUTH, WEST, NORTH, EAST]
const left: readonly NavDirType[] = [WEST, NORTH, EAST, SOUTH]
const right: readonly NavDirType[] = [EAST, SOUTH, WEST, NORTH]

export const OppositeDirection = (dir: NavDirType): NavDirType => opposite[dir] as NavDirType
export const DirectionLeft = (dir: NavDirType): NavDirType => left[dir] as NavDirType
export const DirectionRight = (dir: NavDirType): NavDirType => right[dir] as NavDirType

/** Narrow a computed integer back to a direction. */
export const asDir = (n: number): NavDirType => (n & 3) as NavDirType
export const asCorner = (n: number): NavCornerType => (n & 3) as NavCornerType

export const AddDirectionVector = (v: Vector, dir: NavDirType, amount: number): void => {
    switch (dir) {
        case NORTH:
            v.y -= amount
            return
        case SOUTH:
            v.y += amount
            return
        case EAST:
            v.x += amount
            return
        case WEST:
            v.x -= amount
            return
    }
}

export const DirectionToVector2D = (dir: NavDirType): { x: number; y: number } => {
    switch (dir) {
        case NORTH:
            return { x: 0, y: -1 }
        case SOUTH:
            return { x: 0, y: 1 }
        case EAST:
            return { x: 1, y: 0 }
        case WEST:
            return { x: -1, y: 0 }
    }
}

const SQRT_HALF = Math.SQRT1_2

export const CornerToVector2D = (corner: NavCornerType): { x: number; y: number } => {
    switch (corner) {
        case NORTH_WEST:
            return { x: -SQRT_HALF, y: -SQRT_HALF }
        case NORTH_EAST:
            return { x: SQRT_HALF, y: -SQRT_HALF }
        case SOUTH_EAST:
            return { x: SQRT_HALF, y: SQRT_HALF }
        case SOUTH_WEST:
            return { x: -SQRT_HALF, y: SQRT_HALF }
    }
}

/** The corners that surround the given direction. */
export const GetCornerTypesInDirection = (dir: NavDirType): [NavCornerType, NavCornerType] => {
    switch (dir) {
        case NORTH:
            return [NORTH_WEST, NORTH_EAST]
        case SOUTH:
            return [SOUTH_WEST, SOUTH_EAST]
        case EAST:
            return [NORTH_EAST, SOUTH_EAST]
        case WEST:
            return [NORTH_WEST, SOUTH_WEST]
    }
}

/**
 * Source's `RoundToUnits`. The offset is applied in single precision (as the engine does) so values that
 * land exactly on a half unit round the same way.
 */
export const RoundToUnits = (val: number, unit: number): number => {
    const shifted = Math.fround(val + (val < 0 ? -unit * 0.5 : unit * 0.5))
    return unit * Math.trunc(Math.trunc(shifted) / Math.trunc(unit))
}

/** Snap a coordinate to the generation grid (`CNavMesh::SnapToGrid` while generating). */
export const SnapToGrid = (x: number): number => RoundToUnits(x, GenerationStepSize)
