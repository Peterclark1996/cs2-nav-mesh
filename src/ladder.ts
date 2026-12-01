/**
 * Port of Valve's `CNavLadder` (Source SDK 2013 `nav_ladder.cpp`).
 */
import type { NavArea } from "./area.js"
import {
    AddDirectionVector,
    DirectionLeft,
    EAST,
    LADDER_DOWN,
    LADDER_UP,
    NavDirection,
    type NavDirType,
    NORTH,
    OppositeDirection,
    SOUTH,
    WEST
} from "./constants.js"
import { type Vector, vcopy, vec } from "./math.js"

export class NavLadder {
    readonly id: number
    /** world coords of the top of the ladder */
    top: Vector
    /** world coords of the bottom of the ladder */
    bottom: Vector
    /** the length of the ladder */
    length = 0
    width = 0

    topForwardArea: NavArea | null = null
    topLeftArea: NavArea | null = null
    topRightArea: NavArea | null = null
    /** area at top of ladder "behind" it - only useful for descending */
    topBehindArea: NavArea | null = null
    bottomArea: NavArea | null = null

    /** which way the ladder faces (ie: surface normal of climbable side) */
    private dirValue: NavDirType = NavDirection.NORTH
    private normalValue: Vector = vec(0, -1, 0)

    /** @internal */
    constructor(id: number, top: Vector, bottom: Vector) {
        this.id = id
        this.top = vcopy(top)
        this.bottom = vcopy(bottom)
    }

    get dir(): NavDirType {
        return this.dirValue
    }

    /** Surface normal of the climbable side. */
    get normal(): Vector {
        return vcopy(this.normalValue)
    }

    /**
     * Set the facing direction. Valve also traces the ladder surface to pick up its exact normal when the surface is
     * marked climbable; cs_script can't see surface properties, so the normal is always the direction vector.
     * @internal
     */
    setDir(dir: NavDirType): void {
        this.dirValue = dir
        const normal = vec(0, 0, 0)
        AddDirectionVector(normal, dir, 1.0)
        this.normalValue = normal
    }

    /** @internal */
    setNormal(normal: Vector): void {
        this.normalValue = vcopy(normal)
    }

    /** returns true if given area is connected in given direction (LADDER_UP / LADDER_DOWN, anything else = either) */
    isConnected(area: NavArea, dir: number): boolean {
        if (dir === LADDER_DOWN) return area === this.bottomArea
        if (dir === LADDER_UP) {
            return area === this.topForwardArea || area === this.topLeftArea || area === this.topRightArea || area === this.topBehindArea
        }
        return (
            area === this.bottomArea || area === this.topForwardArea || area === this.topLeftArea || area === this.topRightArea || area === this.topBehindArea
        )
    }

    /** connect this ladder to given area @internal */
    connectTo(area: NavArea): void {
        const center = (this.top.z + this.bottom.z) * 0.5

        if (area.center.z > center) {
            // connect to top
            let dir: NavDirType
            const dx = area.center.x - this.top.x
            const dy = area.center.y - this.top.y
            if (Math.abs(dx) > Math.abs(dy)) dir = dx > 0 ? EAST : WEST
            else dir = dy > 0 ? SOUTH : NORTH

            if (this.dirValue === dir) this.topBehindArea = area
            else if (OppositeDirection(this.dirValue) === dir) this.topForwardArea = area
            else if (DirectionLeft(this.dirValue) === dir) this.topLeftArea = area
            else this.topRightArea = area
        } else {
            // connect to bottom
            this.bottomArea = area
        }
    }

    /** disconnect this ladder from given area @internal */
    disconnect(area: NavArea): void {
        if (this.topForwardArea === area) this.topForwardArea = null
        else if (this.topLeftArea === area) this.topLeftArea = null
        else if (this.topRightArea === area) this.topRightArea = null
        else if (this.topBehindArea === area) this.topBehindArea = null
        else if (this.bottomArea === area) this.bottomArea = null
    }

    /** invoked when given area is going away @internal */
    onDestroyNotify(dead: NavArea): void {
        this.disconnect(dead)
    }

    /** when original is split into alpha and beta, update our connections @internal */
    onSplit(original: NavArea, alpha: NavArea, beta: NavArea): void {
        const pick = (): NavArea => (alpha.getDistanceSquaredToPoint(this.top) < beta.getDistanceSquaredToPoint(this.top) ? alpha : beta)
        if (this.topForwardArea === original) this.topForwardArea = pick()
        if (this.topLeftArea === original) this.topLeftArea = pick()
        if (this.topRightArea === original) this.topRightArea = pick()
        if (this.topBehindArea === original) this.topBehindArea = pick()
        if (this.bottomArea === original) this.bottomArea = pick()
    }

    /** All areas this ladder connects to. */
    get connectedAreas(): NavArea[] {
        const areas: NavArea[] = []
        for (const area of [this.topForwardArea, this.topLeftArea, this.topRightArea, this.topBehindArea, this.bottomArea]) {
            if (area && !areas.includes(area)) areas.push(area)
        }
        return areas
    }
}
