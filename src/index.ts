/// <reference path="../types/point_script.d.ts" />

export type { Extent, NavConnect } from "./area.js"
export { NavArea } from "./area.js"
export type { NavPoint } from "./clearance.js"
export { decodeNavMesh, type EncodeNavMeshOptions, encodeNavMesh } from "./compact.js"
export {
    ClimbUpHeight,
    DeathDrop,
    GenerationStepSize,
    HalfHumanHeight,
    HalfHumanWidth,
    HumanCrouchHeight,
    HumanHeight,
    JumpCrouchHeight,
    NavAttribute,
    NavCorner,
    type NavCornerType,
    NavDirection,
    type NavDirType,
    NavTraverse,
    type NavTraverseType,
    StepHeight
} from "./constants.js"
export { type Cs2WorldOptions, createCs2World, DEFAULT_WALKABLE_CLASSNAMES } from "./cs2-world.js"
export { DEFAULT_DEBUG_PALETTE, type NavDebugOptions, type NavDebugPalette, type NavPathDrawOptions } from "./debug.js"
export type { NavBlocker, NavBlockerBox, NavBlockerFace } from "./generate/blockers.js"
export {
    DEFAULT_GENERATION_SETTINGS,
    type NavGenerationPhase,
    type NavGenerationSettings,
    NavMeshGenerator
} from "./generate/generator.js"
export {
    type GenerateNavMeshAsyncOptions,
    type GenerateNavMeshOptions,
    generateNavMesh,
    generateNavMeshAsync,
    type LoadNavMeshOptions,
    loadNavMesh,
    type NavGenerationProgress,
    type NavLadderBounds,
    saveNavMesh
} from "./generate.js"
export { NavLadder } from "./ladder.js"
export type { Vector } from "./math.js"
export { NavMesh, type NavMeshOptions, type NearestAreaOptions } from "./mesh.js"
export {
    defaultStepCost,
    type FindPathOptions,
    type NavPath,
    type NavPathSegment,
    type NavStepCost,
    type NavStepInfo,
    type NavWaypoint
} from "./pathfind.js"
export { NAV_MESH_JSON_FORMAT, NAV_MESH_JSON_VERSION, type NavAreaJSON, type NavLadderJSON, type NavMeshJSON } from "./serialize.js"
export type { NavTraceFilter, NavTraceResult, NavWorld } from "./world.js"
