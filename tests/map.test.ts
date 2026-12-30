import { beforeEach, describe, expect, test } from "bun:test"
import { generateNavMesh, loadNavMesh, NavAttribute, saveNavMesh } from "../src/index.js"
import { arena } from "./arena.js"
import { BrushWorld } from "./brush-world.js"
import { resetFake } from "./fake-instance.js"

beforeEach(resetFake)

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
        const blockTop = { x: -268, y: 132, z: 64 }

        expect(mesh.getArea(balcony)).toBeDefined()
        expect(mesh.getArea(platform)).toBeDefined()
        expect(mesh.getArea(blockTop)).toBeDefined()

        for (const target of [balcony, platform]) {
            expect(mesh.findPath(floorPos, target)?.complete).toBe(true)
            expect(mesh.findPath(target, floorPos)?.complete).toBe(true)
        }
        // the block can be reached by stepping up the smaller block, and dropped down from
        expect(mesh.findPath(floorPos, blockTop)?.complete).toBe(true)
        expect(mesh.findPath(blockTop, floorPos)?.complete).toBe(true)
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
