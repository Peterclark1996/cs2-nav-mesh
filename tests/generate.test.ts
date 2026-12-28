import { beforeEach, describe, expect, spyOn, test } from "bun:test"
import { generateNavMesh, generateNavMeshAsync, NavAttribute, type NavMesh, saveNavMesh } from "../src/index.js"
import { BrushWorld, box, floor, ramp } from "./brush-world.js"
import { fakeWorld, recorded, resetFake } from "./fake-instance.js"

beforeEach(resetFake)

const totalArea = (mesh: NavMesh): number => mesh.areas.reduce((sum, area) => sum + area.sizeX * area.sizeY, 0)

/** Every connection should point at an area of the mesh, and never at the area itself. */
const expectConsistent = (mesh: NavMesh): void => {
    const areas = new Set(mesh.areas)
    for (const area of mesh.areas) {
        expect(area.isDegenerate()).toBe(false)
        for (const other of area.getAdjacentAreas()) {
            expect(areas.has(other)).toBe(true)
            expect(other).not.toBe(area)
        }
    }
}

describe("generateNavMesh", () => {
    test("a flat floor becomes one area at floor height + DIST_EPSILON, like Valve's generator", () => {
        const mesh = generateNavMesh({ world: new BrushWorld([floor(500)]), origin: { x: 0, y: 0, z: 32 } })

        expect(mesh.areas).toHaveLength(1)
        const [area] = mesh.areas
        expect(area?.corners).toEqual([
            { x: -500, y: -500, z: 0.03125 },
            { x: 500, y: -500, z: 0.03125 },
            { x: 500, y: 500, z: 0.03125 },
            { x: -500, y: 500, z: 0.03125 }
        ])
        expect(area?.attributes).toBe(0)
    })

    test("areas are capped at nav_area_max_size and split roughly square", () => {
        // 1600 units is 64 steps, more than nav_area_max_size (50)
        const mesh = generateNavMesh({ world: new BrushWorld([floor(800)]), origin: { x: 0, y: 0, z: 32 } })

        expect(mesh.areas.length).toBeGreaterThan(1)
        expect(totalArea(mesh)).toBe(1600 * 1600)
        for (const area of mesh.areas) {
            expect(area.sizeX).toBeLessThanOrEqual(50 * 25)
            expect(area.sizeY).toBeLessThanOrEqual(50 * 25)
            const aspect = area.sizeX / area.sizeY
            expect(aspect).toBeGreaterThanOrEqual(1 / 3.01)
            expect(aspect).toBeLessThanOrEqual(3.01)
        }
        expectConsistent(mesh)
    })

    test("a wall splits the floor and the path goes around it", () => {
        const wall = box({ x: -8, y: -400, z: 0 }, { x: 8, y: 150, z: 128 })
        const mesh = generateNavMesh({ world: new BrushWorld([floor(400), wall]), origin: { x: -200, y: -200, z: 32 } })
        expectConsistent(mesh)

        // no area overlaps the wall
        for (const area of mesh.areas) {
            const overlapsWall = area.corners[0].x < 8 && area.corners[2].x > -8 && area.corners[0].y < 150
            expect(overlapsWall).toBe(false)
        }

        const path = mesh.findPath({ x: -200, y: -300, z: 0 }, { x: 200, y: -300, z: 0 })
        expect(path).toBeDefined()
        expect(path?.complete).toBe(true)
        // must detour through the gap north of y = 150
        expect(Math.max(...(path?.points.map(p => p.y) ?? []))).toBeGreaterThan(150)
        // straight across would be 400 units
        expect(path?.length).toBeGreaterThan(950)
    })

    test("a ramp is walkable and connects the floor to a platform", () => {
        const platform = box({ x: 100, y: -100, z: -64 }, { x: 300, y: 100, z: 96 })
        const slope = ramp({ x: -92, y: -100, z: -64 }, { x: 100, y: 100, z: 96 }, "+x")
        const mesh = generateNavMesh({ world: new BrushWorld([floor(400), platform, slope]), origin: { x: -300, y: 0, z: 32 } })
        expectConsistent(mesh)

        const top = mesh.getArea({ x: 200, y: 0, z: 96 })
        expect(top).toBeDefined()
        expect(top?.getZ(200, 0)).toBeCloseTo(96.03125, 3)

        const up = mesh.findPath({ x: -300, y: 0, z: 0 }, { x: 200, y: 0, z: 96 })
        expect(up?.complete).toBe(true)
        const down = mesh.findPath({ x: 200, y: 0, z: 96 }, { x: -300, y: 0, z: 0 })
        expect(down?.complete).toBe(true)
    })

    test("a ledge too high to climb gives a one-way drop down", () => {
        const platform = box({ x: -100, y: -100, z: -64 }, { x: 100, y: 100, z: 100 })
        const mesh = generateNavMesh({ world: new BrushWorld([floor(300), platform]), origin: { x: 0, y: 0, z: 132 } })
        expectConsistent(mesh)

        const top = mesh.getArea({ x: 0, y: 0, z: 100 })
        const bottom = mesh.getArea({ x: 250, y: 0, z: 0 })
        expect(top).toBeDefined()
        expect(bottom).toBeDefined()

        expect(mesh.findPath({ x: 0, y: 0, z: 100 }, { x: 250, y: 0, z: 0 })?.complete).toBe(true)
        expect(mesh.findPath({ x: 250, y: 0, z: 0 }, { x: 0, y: 0, z: 100 })).toBeUndefined()

        const partial = mesh.findPath({ x: 250, y: 0, z: 0 }, { x: 0, y: 0, z: 100 }, { allowPartial: true })
        expect(partial?.complete).toBe(false)
    })

    test("a low ceiling produces crouch areas", () => {
        const ceiling = box({ x: -100, y: -100, z: 60 }, { x: 100, y: 100, z: 90 })
        const mesh = generateNavMesh({ world: new BrushWorld([floor(300), ceiling]), origin: { x: 200, y: 200, z: 32 } })
        expectConsistent(mesh)

        expect(mesh.getArea({ x: 0, y: 0, z: 0 })?.hasAttributes(NavAttribute.CROUCH)).toBe(true)
        expect(mesh.getArea({ x: 250, y: 250, z: 0 })?.hasAttributes(NavAttribute.CROUCH)).toBe(false)

        // Valve's cost function makes crouch areas 21x as expensive, so paths go around them when they can
        const path = mesh.findPath({ x: -250, y: 0, z: 0 }, { x: 250, y: 0, z: 0 })
        expect(path?.complete).toBe(true)
        expect(path?.segments.some(s => s.area.hasAttributes(NavAttribute.CROUCH))).toBe(false)
    })

    test("doors are walked through, solid walls are not", () => {
        // a wall with an 80 unit doorway, closed by a door
        const wallNorth = box({ x: -8, y: -300, z: 0 }, { x: 8, y: -40, z: 128 })
        const wallSouth = box({ x: -8, y: 40, z: 0 }, { x: 8, y: 300, z: 128 })
        const generate = (walkThrough: boolean) => {
            const door = box({ x: -4, y: -40, z: 0 }, { x: 4, y: 40, z: 112 }, { walkThrough })
            return generateNavMesh({ world: new BrushWorld([floor(300), wallNorth, wallSouth, door]), origin: { x: -150, y: 0, z: 32 } })
        }

        expect(generate(true).findPath({ x: -150, y: 0, z: 0 }, { x: 150, y: 0, z: 0 })?.complete).toBe(true)
        // a solid door seals the room: the other side isn't even sampled
        const sealed = generate(false)
        expect(sealed.getArea({ x: 150, y: 0, z: 0 })).toBeUndefined()
    })

    test("generation is deterministic", () => {
        const world = () => new BrushWorld([floor(400), box({ x: -50, y: -50, z: 0 }, { x: 50, y: 50, z: 40 })])
        const a = saveNavMesh(generateNavMesh({ world: world(), origin: { x: -300, y: -300, z: 32 } }))
        const b = saveNavMesh(generateNavMesh({ world: world(), origin: { x: -300, y: -300, z: 32 } }))
        expect(a).toBe(b)
    })

    test("seeds from the terrorist spawn when no origin is given", () => {
        fakeWorld.spawn = { x: 10, y: 10, z: 16 }
        const mesh = generateNavMesh({ world: new BrushWorld([floor(200)]) })
        expect(mesh.areas).toHaveLength(1)
    })

    test("no seed means an empty mesh", () => {
        const messages: string[] = []
        const mesh = generateNavMesh({ world: new BrushWorld([floor(200)]), log: m => messages.push(m) })
        expect(mesh.areas).toHaveLength(0)
        expect(messages.some(m => m.includes("No valid walkable seed"))).toBe(true)
    })

    test("async generation produces the same mesh as sync generation", async () => {
        const world = () => new BrushWorld([floor(400), box({ x: 0, y: -400, z: 0 }, { x: 16, y: 200, z: 100 })])
        const progress: string[] = []
        const asyncMesh = await generateNavMeshAsync({
            world: world(),
            origin: { x: -200, y: 0, z: 32 },
            msPerTick: 1,
            onProgress: p => progress.push(p.phase)
        })
        const syncMesh = generateNavMesh({ world: world(), origin: { x: -200, y: 0, z: 32 } })
        expect(saveNavMesh(asyncMesh)).toBe(saveNavMesh(syncMesh))
        expect(progress.length).toBeGreaterThan(1)
    })

    test("logs progress to the console every second", async () => {
        // a clock that moves 100ms every time it is read
        let now = 0
        const clock = spyOn(Date, "now").mockImplementation(() => {
            now += 100
            return now
        })
        try {
            for (const generate of [generateNavMesh, generateNavMeshAsync]) {
                recorded.messages.length = 0
                await generate({ world: new BrushWorld([floor(200)]), origin: { x: 0, y: 0, z: 32 }, log: true })
                const seconds = recorded.messages.flatMap(m => m.match(/^\[cs2-nav-mesh\] (\d+)s: [a-z ]+ - \d+ nodes, \d+ areas$/)?.[1] ?? []).map(Number)
                expect(seconds.length).toBeGreaterThan(3)
                seconds.forEach((second, i) => {
                    if (i > 0) expect(second - (seconds[i - 1] ?? 0)).toBeWithin(1, 3)
                })
            }
        } finally {
            clock.mockRestore()
        }
    })

    test("the cs_script world adapter reproduces Source trace results", () => {
        const brushes = [floor(400), box({ x: -50, y: -50, z: 0 }, { x: 50, y: 50, z: 40 }), box({ x: 100, y: 100, z: 70 }, { x: 200, y: 200, z: 90 })]
        const source = generateNavMesh({ world: new BrushWorld(brushes), origin: { x: -300, y: -300, z: 32 } })

        // the default world traces through Instance.TraceBox, whose fake returns exact-contact results
        fakeWorld.brushes = brushes
        const viaInstance = generateNavMesh({ origin: { x: -300, y: -300, z: 32 } })

        expect(viaInstance.areas.length).toBe(source.areas.length)
        source.areas.forEach((area, i) => {
            const other = viaInstance.areas[i]
            expect(other?.id).toBe(area.id)
            expect(other?.attributes).toBe(area.attributes)
            area.corners.forEach((corner, c) => {
                const otherCorner = other?.corners[c]
                expect(otherCorner?.x).toBeCloseTo(corner.x, 4)
                expect(otherCorner?.y).toBeCloseTo(corner.y, 4)
                expect(otherCorner?.z).toBeCloseTo(corner.z, 4)
            })
        })
    })
})
