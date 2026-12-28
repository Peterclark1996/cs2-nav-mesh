import { beforeEach, describe, expect, test } from "bun:test"
import { decodeNavMesh, encodeNavMesh, generateNavMesh, loadNavMesh, type NavAreaJSON, type NavMesh, type NavMeshJSON, saveNavMesh } from "../src/index.js"
import { BrushWorld, box, floor, ramp } from "./brush-world.js"
import { resetFake } from "./fake-instance.js"

beforeEach(resetFake)

const world = new BrushWorld([
    floor(500),
    box({ x: -8, y: -500, z: 0 }, { x: 8, y: 250, z: 128 }),
    box({ x: 200, y: 200, z: -64 }, { x: 400, y: 400, z: 100 }),
    box({ x: -300, y: -300, z: 60 }, { x: -150, y: -150, z: 90 }),
    box({ x: 100, y: -300, z: 0 }, { x: 160, y: -240, z: 30 }),
    ramp({ x: -400, y: 300, z: -16 }, { x: -200, y: 400, z: 70 }, "+x")
])
const ladder = { mins: { x: 196, y: 284, z: 0 }, maxs: { x: 200, y: 316, z: 100 } }
const mesh = generateNavMesh({ world, origin: { x: -400, y: 0, z: 32 }, ladders: [ladder] })

/** Small deterministic random numbers. */
const random = (seed: number) => (limit: number) => {
    seed = (seed * 48271) % 2147483647
    return seed % limit
}

/** A mesh no generator would make: overlapping, off the grid, connected at random. */
const randomMesh = (seed: number, count: number): NavMesh => {
    const next = random(seed)
    const id = () => next(count) * 3 + 5
    const some = (limit: number) => [...new Set(Array.from({ length: next(limit) }, id))]
    const point = (): [number, number, number] => [next(4000) / 4 - 700, next(4000) / 4 - 300, next(4000) / 4 - 500]
    const ladderIds = [4, 9]
    const json: NavMeshJSON = {
        format: "cs2-nav-mesh",
        version: 1,
        areas: Array.from({ length: count }, (_, i) => {
            const nw = point()
            return {
                id: i * 3 + 5,
                nw,
                se: [nw[0] + next(900) / 4 + 0.25, nw[1] + next(900) / 4 + 0.25, next(900)],
                neZ: next(900) - 400,
                swZ: next(900) - 400,
                attributes: next(3) ? 0 : next(65536) * 65536 + next(65536),
                connections: [some(4), some(4), some(4), some(4)],
                ladders: [ladderIds.filter(() => next(9) === 0), ladderIds.filter(() => next(9) === 0)]
            }
        }),
        ladders: ladderIds.map(ladderId => ({
            id: ladderId,
            top: point(),
            bottom: point(),
            width: next(100) / 4,
            length: next(1000) / 4,
            dir: next(4) as 0 | 1 | 2 | 3,
            topForwardArea: next(2) && id(),
            topLeftArea: next(2) && id(),
            topRightArea: next(2) && id(),
            topBehindArea: next(2) && id(),
            bottomArea: next(2) && id()
        }))
    }
    return loadNavMesh(json, { world })
}

/** Everything about a mesh but its ids and order, with areas described by their (rounded) position. */
const describeMesh = (source: NavMesh, precision: number) => {
    const round = (value: number) => Math.round(value / precision) * precision + 0
    const json = source.toJSON()
    const names = new Map(json.areas.map(a => [a.id, [...a.nw, ...a.se, a.neZ, a.swZ].map(round).join(" ")]))
    const name = (id: number) => names.get(id) ?? "none"
    const ladderName = (id: number) => json.ladders.findIndex(l => l.id === id)
    return {
        areas: json.areas
            .map(a =>
                JSON.stringify([
                    name(a.id),
                    a.attributes >>> 0,
                    a.connections.map(ids => ids.map(name).sort()),
                    (a.ladders ?? [[], []]).map(ids => ids.map(ladderName).sort())
                ])
            )
            .sort(),
        ladders: json.ladders.map(l => [
            ...[...l.top, ...l.bottom, l.width, l.length].map(round),
            l.dir,
            ...[l.topForwardArea, l.topLeftArea, l.topRightArea, l.topBehindArea, l.bottomArea].map(name)
        ])
    }
}

describe("encodeNavMesh / decodeNavMesh", () => {
    for (const precision of [1, 0.25, 1 / 32]) {
        test(`keeps every area, connection and ladder at precision ${precision}`, () => {
            const text = encodeNavMesh(mesh, { precision })
            const decoded = decodeNavMesh(text, { world })
            expect(decoded.areas.length).toBeGreaterThan(20)
            expect(decoded.ladders).toHaveLength(1)
            expect(describeMesh(decoded, precision)).toEqual(describeMesh(mesh, precision))
            expect(encodeNavMesh(decoded, { precision })).toBe(text)
        })
    }

    test("keeps meshes that defy every prediction", () => {
        for (let seed = 1; seed <= 25; ++seed) {
            const odd = randomMesh(seed, seed * 3)
            expect(describeMesh(decodeNavMesh(encodeNavMesh(odd, { precision: 0.25 }), { world }), 0.25)).toEqual(describeMesh(odd, 0.25))
        }
    })

    test("an empty mesh", () => {
        const empty = loadNavMesh({ format: "cs2-nav-mesh", version: 1, areas: [], ladders: [] })
        expect(decodeNavMesh(encodeNavMesh(empty)).areas).toHaveLength(0)
    })

    test("areas smaller than the precision don't disappear", () => {
        const area: NavAreaJSON = { id: 1, nw: [0.1, 0.1, 0], se: [0.2, 0.2, 0], neZ: 0, swZ: 0, attributes: 0, connections: [[], [], [], []] }
        const tiny = loadNavMesh({ format: "cs2-nav-mesh", version: 1, areas: [area], ladders: [] })
        expect(decodeNavMesh(encodeNavMesh(tiny)).areas[0]?.isDegenerate()).toBe(false)
    })

    test("is a tiny fraction of the JSON and needs no escaping", () => {
        const text = encodeNavMesh(mesh)
        expect(text.length).toBeLessThan(saveNavMesh(mesh).length / 30)
        expect(text).toMatch(/^[!-~]+$/)
        expect(text).not.toMatch(/["'`\\$%]/)
    })

    test("the encoding doesn't change by accident", () => {
        // text in shipped scripts has to keep decoding: if this fails, bump COMPACT_VERSION and update it
        expect(encodeNavMesh(randomMesh(1, 3))).toMatchInlineSnapshot(
            `"b8SivsToDHDPij+Wp2iEON9S<^HDg5)CyE5vT&9CkH*sX-+y=t8c#u;B3B:sbcc!zfet8nQo@g?[XA(?6JC+Wp7dxCX/+5pdFA(NO>[ev&KoKVHhgL3eXyK8|N"`
        )
    })

    test("decoded meshes find the same paths", () => {
        const decoded = decodeNavMesh(encodeNavMesh(mesh), { world })
        const spots = [
            { x: -400, y: -400, z: 0 },
            { x: 400, y: -400, z: 0 },
            { x: 300, y: 300, z: 100 },
            { x: -400, y: 450, z: 0 }
        ]
        for (const from of spots) {
            for (const to of spots) {
                const original = mesh.findPath(from, to)
                const path = decoded.findPath(from, to)
                expect(path?.complete).toBe(original?.complete)
                expect(Math.abs((path?.length ?? 0) - (original?.length ?? 0))).toBeLessThan(5)
            }
        }
    })

    test("ignores line breaks, and rejects damaged text", () => {
        const text = encodeNavMesh(mesh)
        expect(saveNavMesh(decodeNavMesh(`\n${text.slice(0, 50)}\r\n  ${text.slice(50)}\n`))).toBe(saveNavMesh(decodeNavMesh(text)))
        expect(() => decodeNavMesh("")).toThrow("Invalid nav mesh text")
        expect(() => decodeNavMesh(text.slice(0, -1))).toThrow("Invalid nav mesh text")
        expect(() => decodeNavMesh(`${text.slice(0, 20)}${text[20] === "a" ? "b" : "a"}${text.slice(21)}`)).toThrow("Invalid nav mesh text")
        expect(() => decodeNavMesh(`${text}"`)).toThrow("Invalid nav mesh text")
    })

    test("rejects a precision it can't store", () => {
        for (const precision of [0, -1, 2, 0.3, Number.NaN]) expect(() => encodeNavMesh(mesh, { precision })).toThrow("precision")
    })
})
