import { beforeEach, describe, expect, test } from "bun:test"
import { generateNavMesh, loadNavMesh, saveNavMesh } from "../src/index.js"
import { BrushWorld, box, floor } from "./brush-world.js"
import { resetFake } from "./fake-instance.js"

beforeEach(resetFake)

describe("save / load", () => {
    const world = new BrushWorld([
        floor(500),
        box({ x: -8, y: -500, z: 0 }, { x: 8, y: 250, z: 128 }),
        box({ x: 200, y: 200, z: -64 }, { x: 400, y: 400, z: 100 }),
        box({ x: -300, y: -300, z: 60 }, { x: -150, y: -150, z: 90 })
    ])
    const ladder = { mins: { x: 196, y: 284, z: 0 }, maxs: { x: 200, y: 316, z: 100 } }
    const mesh = generateNavMesh({ world, origin: { x: -400, y: 0, z: 32 }, ladders: [ladder] })

    test("a saved mesh loads back identically", () => {
        const json = saveNavMesh(mesh)
        const loaded = loadNavMesh(json, { world })
        expect(saveNavMesh(loaded)).toBe(json)
        expect(loaded.areas.map(a => a.id)).toEqual(mesh.areas.map(a => a.id))
        expect(loaded.ladders).toHaveLength(1)
    })

    test("JSON.stringify and the parsed object form work too", () => {
        const viaStringify = JSON.parse(JSON.stringify(mesh))
        expect(saveNavMesh(loadNavMesh(viaStringify, { world }))).toBe(saveNavMesh(mesh))
    })

    test("loaded meshes find the same paths", () => {
        const loaded = loadNavMesh(saveNavMesh(mesh), { world })
        const queries = [
            [
                { x: -400, y: -400, z: 0 },
                { x: 400, y: -400, z: 0 }
            ],
            [
                { x: -400, y: 400, z: 0 },
                { x: 300, y: 300, z: 100 }
            ],
            [
                { x: 300, y: 300, z: 100 },
                { x: -400, y: -400, z: 0 }
            ]
        ] as const
        for (const [from, to] of queries) {
            const original = mesh.findPath(from, to)
            const reloaded = loaded.findPath(from, to)
            expect(reloaded?.segments.map(s => s.area.id)).toEqual(original?.segments.map(s => s.area.id))
            expect(reloaded?.points).toEqual(original?.points)
        }
    })

    test("rejects data that isn't a saved mesh", () => {
        expect(() => loadNavMesh("{}")).toThrow()
        expect(() => loadNavMesh(JSON.stringify({ format: "cs2-nav-mesh", version: 99, areas: [] }))).toThrow()
        const broken = JSON.parse(saveNavMesh(mesh))
        broken.areas[0].connections[0].push(123456)
        expect(() => loadNavMesh(broken)).toThrow()
    })
})
