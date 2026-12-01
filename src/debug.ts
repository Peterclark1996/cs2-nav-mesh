/**
 * Debug rendering of the mesh with cs_script's debug overlay (`Instance.DebugLine` / `Instance.DebugSphere`).
 * Debug overlays only show up in dev environments (tools mode / sv_cheats), as with Valve's own `nav_edit`.
 */
import { type ColorArg, Instance } from "cs_script/point_script"
import type { NavArea } from "./area.js"
import { asDir, LADDER_DOWN, NavAttribute, NUM_DIRECTIONS, OppositeDirection } from "./constants.js"
import { type Vector, vdistSqr, vec } from "./math.js"
import type { NavMesh } from "./mesh.js"
import type { NavPath } from "./pathfind.js"

export interface NavDebugPalette {
    area: ColorArg
    crouch: ColorArg
    stairs: ColorArg
    jump: ColorArg
    obstacleTop: ColorArg
    connection: ColorArg
    oneWayConnection: ColorArg
    ladder: ColorArg
    path: ColorArg
}

export const DEFAULT_DEBUG_PALETTE: Readonly<NavDebugPalette> = {
    area: { r: 255, g: 170, b: 0 },
    crouch: { r: 70, g: 130, b: 255 },
    stairs: { r: 0, g: 255, b: 110 },
    jump: { r: 255, g: 50, b: 50 },
    obstacleTop: { r: 255, g: 0, b: 255 },
    connection: { r: 0, g: 220, b: 255 },
    oneWayConnection: { r: 255, g: 90, b: 0 },
    ladder: { r: 170, g: 90, b: 255 },
    path: { r: 255, g: 255, b: 0 }
}

export interface NavDebugOptions {
    /** Seconds between redraws while debug mode is on. Default 1. */
    interval?: number
    /** Only draw areas within this distance of a player (or of `center`). 0 draws every area. Default 1500. */
    drawDistance?: number
    /** Draw around this position instead of around the players. */
    center?: Vector
    /** Draw the connections between areas. Default true. */
    connections?: boolean
    /** Draw ladders. Default true. */
    ladders?: boolean
    /** Maximum areas drawn per redraw, closest first. Default 600. */
    maxAreas?: number
    /** How far above the area to draw, so lines don't sink into the floor. Default 2. */
    heightOffset?: number
    /** Override any of the colors. */
    colors?: Partial<NavDebugPalette>
}

export interface NavPathDrawOptions {
    /** Seconds the path stays visible. Default 10. */
    duration?: number
    color?: ColorArg
    /** How far above the ground to draw. Default 8. */
    heightOffset?: number
}

/** @internal */
export class NavDebugDrawer {
    private enabledValue = false
    private loopToken = 0
    private readonly mesh: NavMesh

    constructor(mesh: NavMesh) {
        this.mesh = mesh
    }

    get enabled(): boolean {
        return this.enabledValue
    }

    setEnabled(enabled: boolean, options: NavDebugOptions): void {
        this.enabledValue = enabled
        const token = ++this.loopToken
        if (!enabled) return

        const interval = Math.max(options.interval ?? 1, 0.1)
        const loop = async (): Promise<void> => {
            while (this.enabledValue && this.loopToken === token) {
                // slightly longer than the interval so there is no flicker between redraws
                this.draw(options, interval + 0.1)
                await Instance.Delay(interval)
            }
        }
        loop().catch(error => Instance.Msg(`[cs2-nav-mesh] debug draw stopped: ${String(error)}`))
    }

    drawOnce(options: NavDebugOptions & { duration?: number }): void {
        this.draw(options, options.duration ?? 10)
    }

    drawPath(path: NavPath, options: NavPathDrawOptions): void {
        const duration = options.duration ?? 10
        const color = options.color ?? DEFAULT_DEBUG_PALETTE.path
        const lift = options.heightOffset ?? 8
        const raised = path.points.map(p => vec(p.x, p.y, p.z + lift))
        for (let i = 1; i < raised.length; ++i) {
            const start = raised[i - 1]
            const end = raised[i]
            if (start && end) Instance.DebugLine({ start, end, duration, color })
        }
        for (const point of raised) Instance.DebugSphere({ center: point, radius: 3, duration, color })
    }

    private draw(options: NavDebugOptions, duration: number): void {
        const palette = { ...DEFAULT_DEBUG_PALETTE, ...options.colors }
        const lift = options.heightOffset ?? 2
        const areas = this.selectAreas(options)
        const drawn = new Set(areas)

        for (const area of areas) this.drawArea(area, palette, duration, lift)

        if (options.connections ?? true) {
            for (const area of areas) this.drawConnections(area, palette, duration, lift)
        }

        if (options.ladders ?? true) {
            for (const ladder of this.mesh.ladders) {
                const near = ladder.connectedAreas.some(area => drawn.has(area))
                if (!near && drawn.size < this.mesh.areas.length) continue
                Instance.DebugLine({ start: ladder.bottom, end: ladder.top, duration, color: palette.ladder })
                for (const area of ladder.connectedAreas) {
                    const end = ladder.isConnected(area, LADDER_DOWN) ? ladder.bottom : ladder.top
                    const center = area.center
                    Instance.DebugLine({ start: end, end: vec(center.x, center.y, center.z + lift), duration, color: palette.ladder })
                }
            }
        }
    }

    private selectAreas(options: NavDebugOptions): NavArea[] {
        const all = this.mesh.areas
        const maxAreas = options.maxAreas ?? 600
        const drawDistance = options.drawDistance ?? 1500
        const centers = options.center ? [options.center] : drawDistance > 0 ? playerPositions() : []

        if (drawDistance <= 0 || centers.length === 0) return all.slice(0, maxAreas)

        const maxDistSq = drawDistance * drawDistance
        const scored: { area: NavArea; distSq: number }[] = []
        for (const area of all) {
            let best = Number.POSITIVE_INFINITY
            for (const center of centers) best = Math.min(best, vdistSqr(area.getClosestPointOnArea(center), center))
            if (best <= maxDistSq) scored.push({ area, distSq: best })
        }
        scored.sort((a, b) => a.distSq - b.distSq)
        return scored.slice(0, maxAreas).map(entry => entry.area)
    }

    private drawArea(area: NavArea, palette: NavDebugPalette, duration: number, lift: number): void {
        const color = areaColor(area, palette)
        const corners = area.corners.map(c => vec(c.x, c.y, c.z + lift))
        for (let i = 0; i < 4; ++i) {
            const start = corners[i]
            const end = corners[(i + 1) % 4]
            if (start && end) Instance.DebugLine({ start, end, duration, color })
        }

        // cross out crouch areas, like nav_edit does
        if (area.hasAttributes(NavAttribute.CROUCH)) {
            const [nw, ne, se, sw] = corners
            if (nw && se) Instance.DebugLine({ start: nw, end: se, duration, color })
            if (ne && sw) Instance.DebugLine({ start: ne, end: sw, duration, color })
        }
    }

    private drawConnections(area: NavArea, palette: NavDebugPalette, duration: number, lift: number): void {
        const center = area.center
        const from = vec(center.x, center.y, center.z + lift)
        for (let d = 0; d < NUM_DIRECTIONS; ++d) {
            const dir = asDir(d)
            for (const other of area.getAdjacentAreas(dir)) {
                const portal = area.computePortal(other, dir).center
                const edge = vec(portal.x, portal.y, portal.z + lift)
                if (other.isConnected(area, OppositeDirection(dir))) {
                    Instance.DebugLine({ start: from, end: edge, duration, color: palette.connection })
                } else {
                    const otherCenter = other.center
                    const to = vec(otherCenter.x, otherCenter.y, otherCenter.z + lift)
                    Instance.DebugLine({ start: from, end: edge, duration, color: palette.oneWayConnection })
                    Instance.DebugLine({ start: edge, end: to, duration, color: palette.oneWayConnection })
                }
            }
        }
    }
}

const areaColor = (area: NavArea, palette: NavDebugPalette): ColorArg => {
    if (area.hasAttributes(NavAttribute.OBSTACLE_TOP)) return palette.obstacleTop
    if (area.hasAttributes(NavAttribute.JUMP)) return palette.jump
    if (area.hasAttributes(NavAttribute.STAIRS)) return palette.stairs
    if (area.hasAttributes(NavAttribute.CROUCH)) return palette.crouch
    return palette.area
}

const playerPositions = (): Vector[] => {
    const positions: Vector[] = []
    for (const controller of Instance.GetAllPlayerControllers()) {
        const pawn = controller.GetPlayerPawn()
        if (pawn?.IsValid()) positions.push(pawn.GetAbsOrigin())
    }
    return positions
}
