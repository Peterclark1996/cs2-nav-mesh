import { beforeEach, describe, expect, test } from "bun:test"
import { generateNavMesh, NavAttribute, NavDirection, type NavLadderBounds, NavTraverse } from "../src/index.js"
import { type Brush, BrushWorld, box, floor } from "./brush-world.js"
import { resetFake } from "./fake-instance.js"

beforeEach(resetFake)

describe("findPath", () => {
    const wall = box({ x: -8, y: -600, z: 0 }, { x: 8, y: 300, z: 128 })
    const world = new BrushWorld([floor(600), wall])
    const mesh = generateNavMesh({ world, origin: { x: -300, y: 0, z: 32 } })

    test("a path inside one area is just start and goal", () => {
        const path = mesh.findPath({ x: -500, y: -500, z: 0 }, { x: -450, y: -450, z: 0 })
        expect(path?.segments).toHaveLength(1)
        expect(path?.points).toHaveLength(2)
        expect(path?.length).toBeCloseTo(Math.hypot(50, 50), 5)
    })

    test("points start at the start, end at the goal and are connected through shared edges", () => {
        const from = { x: -300, y: -500, z: 0 }
        const to = { x: 300, y: -500, z: 0 }
        const path = mesh.findPath(from, to)
        if (!path) throw new Error("expected a path")

        expect(path.points[0]).toMatchObject({ x: from.x, y: from.y })
        expect(path.points[path.points.length - 1]).toMatchObject({ x: to.x, y: to.y })
        for (let i = 1; i < path.segments.length; ++i) {
            const previous = path.segments[i - 1]?.area
            const current = path.segments[i]
            if (!previous || !current) continue
            expect(current.how).toBeDefined()
            expect(previous.isConnected(current.area, current.how)).toBe(true)
        }
        // every waypoint is on the mesh
        for (const point of path.points) expect(mesh.getArea(point)).toBeDefined()
    })

    test("forward and backward paths have the same length on a symmetric layout", () => {
        const a = { x: -300, y: -500, z: 0 }
        const b = { x: 300, y: -500, z: 0 }
        const there = mesh.findPath(a, b)
        const back = mesh.findPath(b, a)
        expect(there?.length).toBeCloseTo(back?.length ?? 0, 0)
    })

    test("maxPathLength limits the search", () => {
        expect(mesh.findPath({ x: -300, y: -500, z: 0 }, { x: 300, y: -500, z: 0 }, { maxPathLength: 200 })).toBeUndefined()
    })

    test("a step cost below zero blocks areas", () => {
        // block every area touching x = 0, i.e. the gap past the end of the wall
        const touchesGap = (x0: number, x1: number) => x0 <= 0 && x1 >= 0
        const path = mesh.findPath(
            { x: -300, y: -500, z: 0 },
            { x: 300, y: -500, z: 0 },
            { stepCost: (area, _from, { distance }) => (touchesGap(area.corners[0].x, area.corners[2].x) ? -1 : distance) }
        )
        expect(path).toBeUndefined()
    })

    test("off-mesh positions snap to the nearest area", () => {
        const path = mesh.findPath({ x: -300, y: -500, z: 40 }, { x: -200, y: -500, z: 0 })
        expect(path?.complete).toBe(true)
        // past the edge of the map
        expect(mesh.getNearestArea({ x: 700, y: 0, z: 10 })).toBeDefined()
        // inside the wall there's no ground to stand on (Valve's checkGround)
        expect(mesh.getNearestArea({ x: 0, y: -100, z: 10 })).toBeUndefined()
    })

    test("isReachable", () => {
        expect(mesh.isReachable({ x: -300, y: -500, z: 0 }, { x: 300, y: -500, z: 0 })).toBe(true)
    })
})

describe("ladders", () => {
    test("a ladder connects the floor to a platform that can't be climbed otherwise", () => {
        const platform = box({ x: -100, y: -100, z: -64 }, { x: 100, y: 100, z: 200 })
        const world = new BrushWorld([floor(300), platform])
        const ladderBounds = { mins: { x: -104, y: -16, z: 0 }, maxs: { x: -100, y: 16, z: 200 } }

        const without = generateNavMesh({ world, origin: { x: -200, y: 0, z: 32 } })
        expect(without.getArea({ x: 0, y: 0, z: 200 })).toBeUndefined()

        const mesh = generateNavMesh({ world, origin: { x: -200, y: 0, z: 32 }, ladders: [ladderBounds] })
        expect(mesh.ladders).toHaveLength(1)
        const ladder = mesh.ladders[0]
        expect(ladder?.bottomArea).not.toBeNull()
        expect(ladder?.topForwardArea).not.toBeNull()

        const up = mesh.findPath({ x: -200, y: 0, z: 0 }, { x: 0, y: 0, z: 200 })
        expect(up?.complete).toBe(true)
        expect(up?.segments.some(s => s.how === NavTraverse.LADDER_UP && s.ladder === ladder)).toBe(true)

        const down = mesh.findPath({ x: 0, y: 0, z: 200 }, { x: -200, y: 0, z: 0 })
        expect(down?.complete).toBe(true)
    })

    describe("facing", () => {
        const facingOf = (brushes: Brush[], ladder: NavLadderBounds) =>
            generateNavMesh({ world: new BrushWorld([floor(200), ...brushes]), origin: { x: -150, y: -150, z: 32 }, ladders: [ladder] }).ladders[0]?.dir
        const alongX: NavLadderBounds = { mins: { x: -16, y: -4, z: 0 }, maxs: { x: 16, y: 4, z: 200 } }
        const alongY: NavLadderBounds = { mins: { x: -4, y: -16, z: 0 }, maxs: { x: 4, y: 16, z: 200 } }

        // thin enough that a vertical trace 25 units from the ladder passes behind them
        const walls = {
            north: box({ x: -100, y: -8, z: 0 }, { x: 100, y: -4, z: 200 }),
            east: box({ x: 4, y: -100, z: 0 }, { x: 8, y: 100, z: 200 }),
            south: box({ x: -100, y: 4, z: 0 }, { x: 100, y: 8, z: 200 }),
            west: box({ x: -8, y: -100, z: 0 }, { x: -4, y: 100, z: 200 })
        }

        test("faces away from a thin wall on any side", () => {
            expect(facingOf([walls.south], alongX)).toBe(NavDirection.NORTH)
            expect(facingOf([walls.west], alongY)).toBe(NavDirection.EAST)
            expect(facingOf([walls.north], alongX)).toBe(NavDirection.SOUTH)
            expect(facingOf([walls.east], alongY)).toBe(NavDirection.WEST)
        })

        test("faces away from the wall when the ladder itself is solid", () => {
            const solidLadder = box(alongX.mins, alongX.maxs)
            expect(facingOf([walls.south, solidLadder], alongX)).toBe(NavDirection.NORTH)
            expect(facingOf([walls.north, solidLadder], alongX)).toBe(NavDirection.SOUTH)
        })

        test("faces away from the nearer of two walls", () => {
            const farther = box({ x: -100, y: 20, z: 0 }, { x: 100, y: 60, z: 200 })
            expect(facingOf([walls.north, farther], alongX)).toBe(NavDirection.SOUTH)
        })

        test("an explicit facing wins", () => {
            expect(facingOf([walls.south], { ...alongX, facing: NavDirection.SOUTH })).toBe(NavDirection.SOUTH)
            expect(facingOf([], { ...alongX, facing: NavDirection.NORTH })).toBe(NavDirection.NORTH)
        })
    })
})

describe("obstacles", () => {
    test("a fence too high to step over gets a nav area on top of it", () => {
        // between two sampling grid lines (x = 0 and x = 25), so the step between them has to climb it
        const fence = box({ x: 10, y: -300, z: 0 }, { x: 14, y: 300, z: 30 })
        const mesh = generateNavMesh({ world: new BrushWorld([floor(300), fence]), origin: { x: -150, y: 0, z: 32 } })

        const tops = mesh.areas.filter(area => area.hasAttributes(NavAttribute.OBSTACLE_TOP))
        expect(tops.length).toBeGreaterThan(0)
        for (const top of tops) expect(top.center.z).toBeGreaterThan(25)

        const path = mesh.findPath({ x: -150, y: 0, z: 0 }, { x: 150, y: 0, z: 0 })
        expect(path?.complete).toBe(true)
        expect(path?.segments.some(s => s.area.hasAttributes(NavAttribute.OBSTACLE_TOP))).toBe(true)
    })
})
