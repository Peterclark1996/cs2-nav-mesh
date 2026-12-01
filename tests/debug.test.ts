import { beforeEach, describe, expect, test } from "bun:test"
import { generateNavMesh } from "../src/index.js"
import { BrushWorld, box, floor } from "./brush-world.js"
import { fakeWorld, recorded, resetFake } from "./fake-instance.js"

beforeEach(resetFake)

const wait = (ms: number) => new Promise(resolve => setTimeout(resolve, ms))

describe("debug drawing", () => {
    const world = new BrushWorld([floor(400), box({ x: -8, y: -400, z: 0 }, { x: 8, y: 200, z: 128 })])
    const mesh = generateNavMesh({ world, origin: { x: -200, y: 0, z: 32 } })

    test("drawDebug draws every area outline and the connections", () => {
        mesh.drawDebug({ drawDistance: 0, duration: 5 })
        const outlines = mesh.areas.length * 4
        expect(recorded.lines.length).toBeGreaterThan(outlines)
        expect(recorded.lines.every(line => line.duration === 5)).toBe(true)
    })

    test("drawDistance limits drawing to areas near the players", () => {
        fakeWorld.players = [{ x: -350, y: -350, z: 0 }]
        mesh.drawDebug({ drawDistance: 100, connections: false })
        const near = recorded.lines.length
        expect(near).toBeGreaterThan(0)
        expect(near).toBeLessThan(mesh.areas.length * 4)
    })

    test("setDebug redraws until it is turned off", async () => {
        mesh.setDebug(true, { drawDistance: 0, interval: 0.1 })
        expect(mesh.isDebugEnabled).toBe(true)
        await wait(20)
        const afterFirstFrames = recorded.lines.length
        expect(afterFirstFrames).toBeGreaterThan(0)

        mesh.setDebug(false)
        await wait(20)
        const stopped = recorded.lines.length
        await wait(20)
        expect(recorded.lines.length).toBe(stopped)
    })

    test("drawPath draws the path", () => {
        const path = mesh.findPath({ x: -200, y: -300, z: 0 }, { x: 200, y: -300, z: 0 })
        if (!path) throw new Error("expected a path")
        mesh.drawPath(path, { duration: 3 })
        expect(recorded.lines).toHaveLength(path.points.length - 1)
        expect(recorded.spheres).toHaveLength(path.points.length)
    })
})
