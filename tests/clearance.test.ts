import { beforeEach, describe, expect, test } from "bun:test"
import { GenerationStepSize, generateNavMesh, NavAttribute, type NavMesh, type NavPath, NavTraverse, type Vector } from "../src/index.js"
import { arena } from "./arena.js"
import { BrushWorld, box, floor } from "./brush-world.js"
import { resetFake } from "./fake-instance.js"

beforeEach(resetFake)

const at = (x: number, y: number, z = 0): Vector => ({ x, y, z })

/** Distance from a position to a box, seen from above. */
const distanceToBox = (pos: Vector, mins: Vector, maxs: Vector) =>
    Math.hypot(Math.max(mins.x - pos.x, 0, pos.x - maxs.x), Math.max(mins.y - pos.y, 0, pos.y - maxs.y))

/** Positions every few units along the walking parts of a path. */
const alongPath = (path: NavPath, spacing = 4): Vector[] =>
    path.waypoints.flatMap((to, i) => {
        const from = path.waypoints[i - 1]
        if (!from || to.how !== undefined) return [to.position]
        const steps = Math.max(Math.ceil(Math.hypot(to.position.x - from.position.x, to.position.y - from.position.y) / spacing), 1)
        return Array.from({ length: steps }, (_, step) => {
            const t = (step + 1) / steps
            const x = from.position.x + (to.position.x - from.position.x) * t
            const y = from.position.y + (to.position.y - from.position.y) * t
            return { x, y, z: to.area.getZ(x, y) }
        })
    })

const mustFindPath = (mesh: NavMesh, from: Vector, to: Vector, radius?: number) => {
    const path = mesh.findPath(from, to, { radius })
    if (!path) throw new Error("expected a path")
    return path
}

const expectWalksToStayOnTheirArea = (path: NavPath) => {
    path.waypoints.forEach((to, i) => {
        const from = path.waypoints[i - 1]
        if (!from || i === 1 || from.how !== undefined || to.how !== undefined) return
        // Valve connects some areas across a gap of one sampling step
        expect(to.area.isOverlapping(from.position, GenerationStepSize)).toBe(true)
        expect(to.area.isOverlapping(to.position, 0.01)).toBe(true)
    })
}

describe("a path around a wall", () => {
    const wall = { mins: at(-8, -600), maxs: at(8, 300, 128) }
    const mesh = generateNavMesh({ world: new BrushWorld([floor(600), box(wall.mins, wall.maxs)]), origin: at(-300, 0, 32) })
    const from = at(-300, -500)
    const to = at(300, -500)

    test("cuts the corner without a radius", () => {
        const path = mustFindPath(mesh, from, to)
        expect(Math.min(...alongPath(path).map(p => distanceToBox(p, wall.mins, wall.maxs)))).toBeLessThan(40)
        expect(path.points).toEqual(path.waypoints.map(w => w.position))
        expect(mesh.findPath(from, to, { radius: 0 })?.points).toEqual(path.points)
    })

    for (const radius of [24, 32, 48, 80]) {
        test(`stays ${radius} away from the wall`, () => {
            const path = mustFindPath(mesh, from, to, radius)
            expect(path.complete).toBe(true)
            expect(path.points[0]).toMatchObject({ x: from.x, y: from.y })
            expect(path.points[path.points.length - 1]).toMatchObject({ x: to.x, y: to.y })
            expect(Math.min(...alongPath(path).map(p => distanceToBox(p, wall.mins, wall.maxs)))).toBeGreaterThan(radius - 3)
            // without wandering off
            expect(path.length).toBeLessThan(mustFindPath(mesh, from, to).length + radius * 5)
            expectWalksToStayOnTheirArea(path)
        })
    }

    test("moves away from a wall it starts against", () => {
        const path = mustFindPath(mesh, at(-26, -500), at(-26, 100), 48)
        const distances = alongPath(path).map(p => ({ y: p.y, distance: distanceToBox(p, wall.mins, wall.maxs) }))
        for (const { y, distance } of distances) if (y > -420) expect(distance).toBeGreaterThan(45)
    })

    test("moves the goal away from the wall", () => {
        const end = mustFindPath(mesh, from, at(-20, 0), 48).points.at(-1)
        expect(end?.x).toBeLessThan(-54)
        expect(end?.x).toBeGreaterThan(-85)
        expect(end?.y).toBeCloseTo(0, 0)
    })
})

describe("getClearPoint", () => {
    const mesh = generateNavMesh({ world: new BrushWorld([floor(300)]), origin: at(0, 0, 32) })
    const edge = Math.max(...mesh.areas.map(area => area.corners[2].x))

    test("leaves a clear position alone", () => {
        expect(mesh.getClearPoint(at(10, 20), 48)?.position).toMatchObject({ x: 10, y: 20 })
    })

    test("moves straight away from an edge", () => {
        const position = mesh.getClearPoint(at(edge - 5, 20), 48)?.position
        expect(position?.x).toBeCloseTo(edge - 48, 0)
        expect(position?.y).toBeCloseTo(20, 0)
    })

    test("moves out of a corner, from inside, on or outside the mesh", () => {
        for (const offset of [-10, 0, 10]) {
            const position = mesh.getClearPoint(at(edge + offset, edge + offset), 48)?.position
            expect(position?.x).toBeCloseTo(edge - 48, 0)
            expect(position?.y).toBeCloseTo(edge - 48, 0)
        }
    })
})

describe("places that are too narrow", () => {
    // two rooms joined by a corridor 100 units wide
    const walls = [
        { mins: at(-200, -600), maxs: at(200, -50, 128) },
        { mins: at(-200, 50), maxs: at(200, 600, 128) }
    ]
    const mesh = generateNavMesh({
        world: new BrushWorld([floor(600), ...walls.map(({ mins, maxs }) => box(mins, maxs))]),
        origin: at(-400, 0, 32)
    })

    test("a corridor is walked through the middle", () => {
        const path = mustFindPath(mesh, at(-500, 400), at(500, -400), 80)
        expect(path.complete).toBe(true)
        const inside = alongPath(path).filter(p => Math.abs(p.x) < 150)
        const corridor = mesh.areas.filter(area => area.corners[0].x <= 0 && area.corners[2].x >= 0)
        const middle = (Math.min(...corridor.map(a => a.corners[0].y)) + Math.max(...corridor.map(a => a.corners[2].y))) / 2
        expect(inside.length).toBeGreaterThan(0)
        for (const { y } of inside) expect(Math.abs(y - middle)).toBeLessThan(5)
        expectWalksToStayOnTheirArea(path)
    })
})

describe("drops, climbs and ladders", () => {
    test("keep their places", () => {
        const platform = box(at(-100, -100, -64), at(100, 100, 200))
        const mesh = generateNavMesh({
            world: new BrushWorld([floor(400), platform]),
            origin: at(-200, 0, 32),
            ladders: [{ mins: at(-104, -16), maxs: at(-100, 16, 200) }]
        })
        const path = mustFindPath(mesh, at(300, 0), at(0, 0, 200), 32)
        const index = path.waypoints.findIndex(w => w.how === NavTraverse.LADDER_UP)
        const ladder = path.waypoints[index]?.ladder
        expect(ladder).toBe(mesh.ladders[0])
        expect(path.waypoints[index]?.position).toEqual(ladder?.top as Vector)
        // the walk before it leads up to the bottom of the ladder
        const bottom = path.waypoints[index - 1]
        expect(bottom?.how).toBeUndefined()
        expect(Math.hypot((bottom?.position.x ?? 0) - (ladder?.bottom.x ?? 0), (bottom?.position.y ?? 0) - (ladder?.bottom.y ?? 0))).toBeLessThan(30)
    })

    test("a jump is still a jump", () => {
        const mesh = generateNavMesh({
            world: new BrushWorld([floor(400), box(at(0, -400, -64), at(400, 400, 40))]),
            origin: at(-200, 0, 32)
        })
        const raw = mustFindPath(mesh, at(-300, 0), at(300, 0, 40))
        const path = mustFindPath(mesh, at(-300, 0), at(300, 0, 40), 48)
        const jumps = (p: NavPath) => p.waypoints.filter(w => w.how !== undefined)
        expect(jumps(raw)).toHaveLength(1)
        expect(jumps(path)).toEqual(jumps(raw))
    })
})

describe("in the arena", () => {
    const mesh = generateNavMesh({ world: new BrushWorld(arena()), origin: at(0, 0, 32) })
    const spots = mesh.areas.filter(area => !area.hasAttributes(NavAttribute.CROUCH)).map(area => area.center)
    const pairs = spots.flatMap((from, i) => spots.filter((_, j) => (i * 7 + j) % 11 === 0).map(to => ({ from, to })))

    test("every path is walkable, and takes the same jumps as without a radius", () => {
        expect(pairs.length).toBeGreaterThan(100)
        for (const { from, to } of pairs) {
            const raw = mesh.findPath(from, to)
            const path = mesh.findPath(from, to, { radius: 48 })
            expect(path?.complete).toBe(raw?.complete)
            if (!raw || !path) continue
            expect(path.waypoints.filter(w => w.how !== undefined)).toEqual(raw.waypoints.filter(w => w.how !== undefined))
            for (const { x, y, z } of path.points) expect(Number.isFinite(x + y + z)).toBe(true)
            expectWalksToStayOnTheirArea(path)
        }
    })

    test("doesn't stray into crouch areas", () => {
        for (const { from, to } of pairs) {
            const path = mesh.findPath(from, to, { radius: 48 })
            const routeAreas = new Set(path?.segments.map(s => s.area))
            for (const { area } of path?.waypoints ?? []) {
                if (area.hasAttributes(NavAttribute.CROUCH)) expect(routeAreas.has(area)).toBe(true)
            }
        }
    })

    test("is quick enough to use while playing", () => {
        const start = performance.now()
        for (const { from, to } of pairs) mesh.findPath(from, to, { radius: 48 })
        const average = (performance.now() - start) / pairs.length
        console.log(`clear path: ${average.toFixed(2)}ms on average`)
        expect(average).toBeLessThan(10)
    })
})
