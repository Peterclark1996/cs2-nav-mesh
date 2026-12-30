import { describe, expect, test } from "bun:test"
import { generateNavMesh, JumpCrouchHeight, type NavGenerationSettings, type NavMesh, type Vector } from "../src/index.js"
import { type Brush, BrushWorld, box, floor } from "./brush-world.js"

/** An upright cylinder, as a 16 sided prism with the axial bevels box traces need. */
const cylinder = (x: number, y: number, z: number, radius = 17, height = 48): Brush => ({
    planes: [
        ...box({ x: x - radius, y: y - radius, z }, { x: x + radius, y: y + radius, z: z + height }).planes,
        ...Array.from({ length: 16 }, (_, i) => {
            const normal = { x: Math.cos((i * Math.PI) / 8), y: Math.sin((i * Math.PI) / 8), z: 0 }
            return { normal, dist: normal.x * x + normal.y * y + radius }
        })
    ]
})

const generate = (brushes: Brush[], settings?: Partial<NavGenerationSettings>): NavMesh =>
    generateNavMesh({ world: new BrushWorld([floor(400), ...brushes]), origin: { x: -300, y: -300, z: 32 }, settings })

const ground = { x: -300, y: -300, z: 0 }
/** findPath snaps to the nearest area, so make sure there is one at the goal itself. */
const isComplete = (mesh: NavMesh, from: Vector, to: Vector): boolean => mesh.getArea(to, 10) !== undefined && mesh.findPath(from, to)?.complete === true

/** Three cylinders with a fourth on top, next to a platform too high to reach from the ground. */
const cylinderStack = (x: number, y: number): Brush[] => [
    cylinder(x - 7, y - 11, 0),
    cylinder(x + 16, y + 18, 0),
    cylinder(x - 16, y + 22, 0),
    cylinder(x, y, 47),
    box({ x: x + 45, y: y - 150, z: 125 }, { x: x + 245, y: y + 150, z: 140 })
]

describe("jumpHeight", () => {
    test("a stack of small surfaces leads up to a platform, wherever it is on the sampling grid", () => {
        for (const [dx, dy] of [
            [0, 0],
            [6, 3],
            [12, 12],
            [19, 8],
            [3, 21]
        ] as const) {
            const brushes = cylinderStack(dx, dy)
            const platform = { x: dx + 145, y: dy, z: 140 }

            const mesh = generate(brushes, { jumpHeight: JumpCrouchHeight })
            expect(mesh.getArea(platform, 10)).toBeDefined()
            expect(mesh.getArea({ x: dx, y: dy, z: 95 }, 10)).toBeDefined()
            expect(isComplete(mesh, ground, platform)).toBe(true)
            expect(isComplete(mesh, platform, ground)).toBe(true)

            // the platform isn't even found without it
            expect(generate(brushes).getArea(platform, 10)).toBeUndefined()
        }
    })

    test("every connection is within jump height", () => {
        const mesh = generate(cylinderStack(5, 5), { jumpHeight: 58 })
        for (const area of mesh.areas) {
            for (const other of area.getAdjacentAreas()) expect(other.center.z - area.center.z).toBeLessThanOrEqual(58)
        }
    })

    test("a small surface higher than the jump height is not climbed", () => {
        expect(isComplete(generate([cylinder(0, 0, 0)], { jumpHeight: 40 }), ground, { x: 0, y: 0, z: 48 })).toBe(false)
        const mesh = generate([cylinder(0, 0, 0)], { jumpHeight: 50 })
        expect(mesh.getArea({ x: 0, y: 0, z: 48 }, 10)).toBeDefined()
        expect(isComplete(mesh, ground, { x: 0, y: 0, z: 48 })).toBe(true)
    })

    test("limits regular ledges too, in both directions", () => {
        const reaches = (height: number, jumpHeight?: number): boolean => {
            const top = box({ x: 0, y: -100, z: 0 }, { x: 200, y: 100, z: height })
            const mesh = generateNavMesh({
                world: new BrushWorld([floor(400), top]),
                origin: [ground, { x: 100, y: 0, z: height + 32 }],
                settings: { jumpHeight }
            })
            const path = mesh.findPath(ground, { x: 100, y: 0, z: height })
            return path?.complete === true && (path.points.at(-1)?.z ?? 0) > height - 5
        }
        expect(reaches(64)).toBe(false)
        expect(reaches(64, 70)).toBe(true)
        expect(reaches(45)).toBe(true)
        expect(reaches(45, 40)).toBe(false)
    })

    test("jumps are not made through walls or across big gaps", () => {
        const wall = box({ x: 30, y: -400, z: 0 }, { x: 34, y: 400, z: 300 })
        expect(isComplete(generate([...cylinderStack(0, 0), wall], { jumpHeight: 58 }), ground, { x: 145, y: 0, z: 140 })).toBe(false)

        const farPlatform = box({ x: 150, y: -100, z: 125 }, { x: 300, y: 100, z: 140 })
        const mesh = generate([...cylinderStack(0, 0).slice(0, 4), farPlatform], { jumpHeight: 58 })
        expect(mesh.getArea({ x: 220, y: 0, z: 140 }, 10)).toBeUndefined()
    })

    test("open ground and walls don't get extra areas", () => {
        const wall = box({ x: -8, y: -400, z: 0 }, { x: 8, y: 150, z: 128 })
        expect(generate([wall], { jumpHeight: 58 }).toJSON()).toEqual(generate([wall]).toJSON())
    })

    test("rejects a jump height below a step", () => {
        expect(() => generate([], { jumpHeight: 5 })).toThrow("jumpHeight")
    })
})
