import { beforeEach, describe, expect, test } from "bun:test"
import { generateNavMesh, loadNavMesh, NavAttribute, saveNavMesh } from "../src/index.js"
import { type Brush, BrushWorld, box, floor, ramp } from "./brush-world.js"
import { resetFake } from "./fake-instance.js"

beforeEach(resetFake)

/** A small multi-level arena: stairs up to a balcony over the floor, a ramp, crates, a fence and a ladder. */
const arena = (): Brush[] => {
    const brushes: Brush[] = [
        floor(800),
        // outer walls
        box({ x: -800, y: -800, z: 0 }, { x: -780, y: 800, z: 300 }),
        box({ x: 780, y: -800, z: 0 }, { x: 800, y: 800, z: 300 }),
        box({ x: -800, y: -800, z: 0 }, { x: 800, y: -780, z: 300 }),
        box({ x: -800, y: 780, z: 0 }, { x: 800, y: 800, z: 300 }),
        // balcony slab at z = 128 along the north wall, hanging over the floor
        box({ x: -500, y: -780, z: 112 }, { x: 500, y: -500, z: 128 }),
        // ramp on the east side up to a platform
        ramp({ x: 300, y: 200, z: -64 }, { x: 500, y: 400, z: 80 }, "+x"),
        box({ x: 500, y: 200, z: -64 }, { x: 780, y: 400, z: 80 }),
        // crates
        box({ x: -300, y: 100, z: 0 }, { x: -236, y: 164, z: 64 }),
        box({ x: -236, y: 100, z: 0 }, { x: -172, y: 164, z: 32 }),
        // a low fence
        box({ x: -110, y: 300, z: 0 }, { x: -106, y: 600, z: 28 }),
        // a low ceiling to crouch under
        box({ x: 100, y: -200, z: 60 }, { x: 300, y: 0, z: 100 })
    ]
    // stairs from the floor up to the balcony: 16 steps, 8 high, 16 deep, climbing north along x = 520..600
    for (let i = 0; i < 16; ++i) {
        const top = (i + 1) * 8
        const south = -216 - i * 16
        brushes.push(box({ x: 520, y: south - 16, z: 0 }, { x: 600, y: south, z: top }))
    }
    // landing joining the stairs to the balcony
    brushes.push(box({ x: 500, y: -780, z: 0 }, { x: 600, y: -472, z: 128 }))
    return brushes
}

describe("a multi-level map", () => {
    const world = new BrushWorld(arena())
    const ladder = { mins: { x: 776, y: 284, z: 80 }, maxs: { x: 780, y: 316, z: 280 } }
    const started = Date.now()
    const mesh = generateNavMesh({ world, origin: { x: 0, y: 300, z: 32 }, ladders: [ladder] })
    const elapsed = Date.now() - started

    test("generates a consistent mesh", () => {
        expect(mesh.areas.length).toBeGreaterThan(20)
        const areas = new Set(mesh.areas)
        const ids = new Set<number>()
        for (const area of mesh.areas) {
            expect(area.isDegenerate()).toBe(false)
            expect(ids.has(area.id)).toBe(false)
            ids.add(area.id)
            for (const other of area.getAdjacentAreas()) expect(areas.has(other)).toBe(true)
        }
        console.log(`arena: ${mesh.areas.length} areas, ${world.traceCount} traces, ${elapsed}ms`)
    })

    test("every level is reachable from the floor and back", () => {
        const floorPos = { x: 0, y: 300, z: 0 }
        const balcony = { x: 0, y: -650, z: 128 }
        const platform = { x: 650, y: 300, z: 80 }
        const crateTop = { x: -268, y: 132, z: 64 }

        expect(mesh.getArea(balcony)).toBeDefined()
        expect(mesh.getArea(platform)).toBeDefined()
        expect(mesh.getArea(crateTop)).toBeDefined()

        for (const target of [balcony, platform]) {
            expect(mesh.findPath(floorPos, target)?.complete).toBe(true)
            expect(mesh.findPath(target, floorPos)?.complete).toBe(true)
        }
        // the crate can be reached by stepping up the smaller crate, and dropped down from
        expect(mesh.findPath(floorPos, crateTop)?.complete).toBe(true)
        expect(mesh.findPath(crateTop, floorPos)?.complete).toBe(true)
    })

    test("areas under the balcony don't overhang areas they connect to", () => {
        // SplitAreasUnderOverhangs: a connected area pair can't overlap in 2D with one far above the other
        for (const area of mesh.areas) {
            for (const other of area.getAdjacentAreas()) {
                const [a0, , a2] = area.corners
                const [b0, , b2] = other.corners
                const overlapX = a0.x < b2.x && a2.x > b0.x
                const overlapY = a0.y < b2.y && a2.y > b0.y
                if (!overlapX || !overlapY) continue
                expect(Math.abs(area.center.z - other.center.z)).toBeLessThan(55 + 60)
            }
        }
    })

    test("attributes from the special geometry show up", () => {
        const has = (bits: number) => mesh.areas.some(area => area.hasAttributes(bits))
        expect(has(NavAttribute.CROUCH)).toBe(true)
        console.log(`arena attributes: stairs=${has(NavAttribute.STAIRS)} obstacleTop=${has(NavAttribute.OBSTACLE_TOP)} crouch=${has(NavAttribute.CROUCH)}`)
    })

    test("round trips through JSON", () => {
        const json = saveNavMesh(mesh)
        expect(saveNavMesh(loadNavMesh(json, { world }))).toBe(json)
    })
})
