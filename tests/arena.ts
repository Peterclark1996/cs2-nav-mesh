import { type Brush, box, floor, ramp } from "./brush-world.js"

/** A small multi-level arena: stairs up to a balcony over the floor, a ramp, blocks, a fence and a ladder. */
export const arena = (): Brush[] => {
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
        // blocks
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
