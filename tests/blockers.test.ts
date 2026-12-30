import { beforeEach, describe, expect, test } from "bun:test"
import { generateNavMesh, type NavBlocker, type NavBlockerFace, type NavGenerationSettings, type NavMesh, type Vector } from "../src/index.js"
import { arena } from "./arena.js"
import { type Brush, BrushWorld, box, floor, ramp } from "./brush-world.js"
import { resetFake } from "./fake-instance.js"

beforeEach(resetFake)

const at = (x: number, y: number, z = 0): Vector => ({ x, y, z })

const generate = (blockers: NavBlocker[], brushes: Brush[] = [floor(300)], settings?: Partial<NavGenerationSettings>): NavMesh =>
    generateNavMesh({ world: new BrushWorld(brushes), origin: at(-200, -200, 32), blockers, settings })

/** Two faces that make a vertical rectangle. */
const wall = (from: Vector, to: Vector, top: number): NavBlockerFace[] => [
    [from, to, { ...to, z: top }],
    [from, { ...to, z: top }, { ...from, z: top }]
]

const random = (seed: number): ((min: number, max: number) => number) => {
    let state = seed
    return (min, max) => {
        state = (state * 48271) % 2147483647
        return min + (state / 2147483647) * (max - min)
    }
}

/** Points spread all over a blocker. */
const samplePoints = (blocker: NavBlocker): Vector[] => {
    const steps = Array.from({ length: 25 }, (_, i) => i / 24)
    if ("mins" in blocker) {
        const { mins, maxs } = blocker
        const mix = (axis: "x" | "y" | "z", t: number): number => mins[axis] + (maxs[axis] - mins[axis]) * t
        return steps.flatMap(x => steps.flatMap(y => steps.map(z => at(mix("x", x), mix("y", y), mix("z", z)))))
    }
    const [a, b, c] = blocker
    const mix = (axis: "x" | "y" | "z", u: number, v: number): number => a[axis] + (b[axis] - a[axis]) * u + (c[axis] - a[axis]) * v
    return steps.flatMap(u => steps.filter(v => u + v <= 1).map(v => at(mix("x", u, v), mix("y", u, v), mix("z", u, v))))
}

/** No part of a blocker may be in the space a player takes up on any area. */
const expectClear = (mesh: NavMesh, blockers: readonly NavBlocker[]): void => {
    for (const points of blockers.map(samplePoints)) {
        const xs = points.map(point => point.x)
        const ys = points.map(point => point.y)
        const [west, east, north, south] = [Math.min(...xs), Math.max(...xs), Math.min(...ys), Math.max(...ys)]
        const nearby = mesh.areas.filter(({ corners: [nw, , se] }) => nw.x <= east && se.x >= west && nw.y <= south && se.y >= north)
        const touching = points.filter(point =>
            nearby.some(area => {
                if (!area.isOverlapping(point)) return false
                // an area can be a few units off the real ground
                const height = point.z - area.getZ(point.x, point.y)
                return height > 6 && height < 50
            })
        )
        expect(touching).toEqual([])
    }
}

describe("blockers", () => {
    test("no blockers changes nothing", () => {
        expect(generate([], arena()).toJSON()).toEqual(generateNavMesh({ world: new BrushWorld(arena()), origin: at(-200, -200, 32) }).toJSON())
    })

    test("a box leaves a hole, without an area on top of it", () => {
        for (const height of [2, 10, 40, 128]) {
            const blocker = { mins: at(-60, -60), maxs: at(60, 60, height) }
            const mesh = generate([blocker])
            expect(mesh.areas.some(area => area.corners[0].x < 60 && area.corners[2].x > -60 && area.corners[0].y < 60 && area.corners[2].y > -60)).toBe(false)
            expect(mesh.areas.every(area => area.center.z < 1)).toBe(true)

            const path = mesh.findPath(at(-200, 0), at(200, 0))
            expect(path?.complete).toBe(true)
            expect(path?.length).toBeGreaterThan(405)
        }
    })

    test("a box smaller than the sampling grid still blocks", () => {
        const mesh = generate([{ mins: at(10, 10), maxs: at(14, 14, 20) }])
        expect(mesh.getArea(at(12, 12))).toBeUndefined()
        expect(mesh.getArea(at(40, 12))).toBeDefined()
    })

    test("a face standing up is a wall from both sides", () => {
        for (const x of [100, 110]) {
            for (const height of [10, 128]) {
                const blockers = wall(at(x, -300), at(x, 300), height)
                expect(generate(blockers).getArea(at(200, 0))).toBeUndefined()

                const both = generateNavMesh({ world: new BrushWorld([floor(300)]), origin: [at(-200, 0, 32), at(200, 0, 32)], blockers })
                expect(both.getArea(at(-200, 0))).toBeDefined()
                expect(both.findPath(at(-200, 0), at(200, 0))?.complete).not.toBe(true)
            }
        }
    })

    test("a face lying on the floor blocks what it covers", () => {
        const mesh = generate([[at(0, 0), at(200, 0), at(0, 200)]])
        expect(mesh.getArea(at(50, 50))).toBeUndefined()
        expect(mesh.getArea(at(180, 180))).toBeDefined()
        expect(mesh.getArea(at(-50, 50))).toBeDefined()
    })

    test("boxes and faces can be combined, and corners can be in any order", () => {
        const mesh = generate([{ mins: at(-100, -100, 64), maxs: at(-50, -50, 0) }, [at(0, 200), at(0, 0), at(200, 0)]])
        expect(mesh.getArea(at(-75, -75))).toBeUndefined()
        expect(mesh.getArea(at(50, 50))).toBeUndefined()
        expect(mesh.getArea(at(-75, 75))).toBeDefined()
    })

    test("blockers above head height or below the floor do nothing", () => {
        const clear = generate([]).toJSON()
        expect(generate([{ mins: at(-100, -100, 80), maxs: at(100, 100, 200) }]).toJSON()).toEqual(clear)
        expect(generate([{ mins: at(-100, -100, -60), maxs: at(100, 100, -10) }]).toJSON()).toEqual(clear)
    })

    test("a blocker far bigger than the map still blocks", () => {
        const mesh = generate([{ mins: at(0, -1e6), maxs: at(1e6, 1e6, 100) }])
        expect(mesh.getArea(at(-100, 0))).toBeDefined()
        expect(mesh.getArea(at(100, 0))).toBeUndefined()
    })

    test("a blocker on a ramp only blocks the ramp where it is", () => {
        const brushes = [floor(300), ramp({ x: -100, y: -100, z: -64 }, { x: 200, y: 100, z: 136 }, "+x")]
        // the ramp goes through z = 0 at x = -4, and z = 70 at x = 101
        const onRamp = (blockers: NavBlocker[]) => generate(blockers, brushes).getArea(at(101, 0, 70), 30)
        expect(onRamp([])).toBeDefined()
        expect(onRamp([{ mins: at(95, -20, 72), maxs: at(105, 20, 90) }])).toBeUndefined()
        expect(onRamp([{ mins: at(95, -20, 0), maxs: at(105, 20, 50) }])).toBeDefined()
    })

    test("a seed inside a blocker is ignored", () => {
        const messages: string[] = []
        const mesh = generateNavMesh({
            world: new BrushWorld([floor(300)]),
            origin: at(0, 0, 32),
            blockers: [{ mins: at(-50, -50), maxs: at(50, 50, 20) }],
            log: message => messages.push(message)
        })
        expect(mesh.areas).toHaveLength(0)
        expect(messages.some(message => message.includes("No walkable ground below origin"))).toBe(true)
    })

    test("a blocked ladder is left out", () => {
        const platform = box(at(-100, -100), at(100, 100, 200))
        const ladder = { mins: at(-104, -16), maxs: at(-100, 16, 200) }
        const climb = (blockers: NavBlocker[]) =>
            generateNavMesh({ world: new BrushWorld([floor(400), platform]), origin: at(-300, 0, 32), ladders: [ladder], blockers })

        expect(climb([]).findPath(at(-300, 0), at(0, 0, 200))?.complete).toBe(true)
        const blocked = climb([{ mins: at(-140, -30, 80), maxs: at(-100, 30, 120) }])
        expect(blocked.ladders).toHaveLength(0)
        expect(blocked.getArea(at(0, 0, 200), 10)).toBeUndefined()
    })

    /** Four thin boxes around a square, tall enough that nothing gets over them. */
    const surround = (size: number): NavBlocker[] => [
        { mins: at(size, -size - 5), maxs: at(size + 5, size + 5, 300) },
        { mins: at(-size - 5, -size - 5), maxs: at(-size, size + 5, 300) },
        { mins: at(-size - 5, size), maxs: at(size + 5, size + 5, 300) },
        { mins: at(-size - 5, -size - 5), maxs: at(size + 5, -size, 300) }
    ]

    test("a ledge isn't dropped down from through a blocker", () => {
        const drop = (blockers: NavBlocker[]) =>
            generateNavMesh({ world: new BrushWorld([floor(400), box(at(-100, -100), at(100, 100, 100))]), origin: [at(0, 0, 132), at(300, 0, 32)], blockers })
        const canDrop = (mesh: NavMesh) => mesh.findPath(at(0, 0, 100), at(300, 0))?.complete === true

        expect(canDrop(drop([]))).toBe(true)
        const blocked = drop(surround(110))
        expect(blocked.getArea(at(0, 0, 100), 10)).toBeDefined()
        expect(blocked.getArea(at(300, 0))).toBeDefined()
        expect(canDrop(blocked)).toBe(false)
    })

    test("a small surface isn't jumped to through a blocker, or used if a blocker is on it", () => {
        const perch = (blockers: NavBlocker[]) =>
            generate(blockers, [floor(300), box(at(-17, -17), at(17, 17, 48))], { jumpHeight: 58 }).getArea(at(0, 0, 48), 10)
        expect(perch([])).toBeDefined()
        expect(perch(surround(20))).toBeUndefined()
        expect(perch([{ mins: at(-17, -17, 48), maxs: at(17, 17, 60) }])).toBeUndefined()
    })

    test("a surface that is jumped to isn't sampled past a face standing on it", () => {
        // steps up to a platform, with a face between two of its grid lines
        const brushes = [floor(300), box(at(-17, -17), at(17, 17, 50)), box(at(-12, -12), at(12, 12, 95)), box(at(45, -150, 125), at(245, 150, 140))]
        const platform = (blockers: NavBlocker[]) => generate(blockers, brushes, { jumpHeight: 58 }).getArea(at(145, 0, 140), 10)
        expect(platform([])).toBeDefined()
        expect(platform(wall(at(60, -150, 130), at(60, 150, 130), 300))).toBeUndefined()
    })

    for (const jumpHeight of [undefined, 58]) {
        test(`random blockers are kept clear of on a whole map, with a jump height of ${jumpHeight}`, () => {
            const next = random(7)
            const point = (): Vector => at(next(-750, 750), next(-750, 750), next(0, 150))
            for (let i = 0; i < 4; ++i) {
                const blockers = Array.from({ length: 12 }, (_, j): NavBlocker => {
                    const a = point()
                    const near = (size: number): Vector => at(a.x + next(-size, size), a.y + next(-size, size), a.z + next(-size, size))
                    if (j % 2 === 0) return [a, near(150), near(150)]
                    return { mins: a, maxs: at(a.x + next(1, 120), a.y + next(1, 120), a.z + next(1, 80)) }
                })
                const mesh = generate(blockers, arena(), { jumpHeight })
                expect(mesh.areas.length).toBeGreaterThan(20)
                expectClear(mesh, blockers)
            }
        }, 30000)

        test(`nothing connects across a wall at any angle, with a jump height of ${jumpHeight}`, () => {
            const next = random(3)
            for (let i = 0; i < 5; ++i) {
                const angle = next(0, Math.PI)
                const offset = next(-200, 200)
                const normal = { x: Math.cos(angle), y: Math.sin(angle) }
                const end = (along: number): Vector => at(normal.x * offset - normal.y * along, normal.y * offset + normal.x * along, -100)
                const distance = ({ x, y }: Vector): number => x * normal.x + y * normal.y - offset
                // somewhere open to start from on each side
                const starts = [at(-600, 700, 32), at(700, 0, 32), at(-600, -300, 32), at(300, 700, 32), at(0, 300, 32)]
                const origin = [1, -1].flatMap(sign => starts.filter(start => distance(start) * sign > 50).slice(0, 1))
                expect(origin).toHaveLength(2)
                const mesh = generateNavMesh({
                    world: new BrushWorld(arena()),
                    origin,
                    blockers: wall(end(-2000), end(2000), 500),
                    settings: { jumpHeight }
                })
                const side = ({ center }: { center: Vector }): boolean => distance(center) > 0
                expect(new Set(mesh.areas.map(side)).size).toBe(2)
                for (const area of mesh.areas) {
                    for (const other of area.getAdjacentAreas()) expect(side(other)).toBe(side(area))
                }
            }
        }, 30000)
    }
})
