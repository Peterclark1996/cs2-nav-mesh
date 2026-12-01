/** A plain world-space vector. Anything with numeric `x`, `y` and `z` is accepted (cs_script `Vector`, `@s2ze/math` `Vec3`, ...). */
export interface Vector {
    x: number
    y: number
    z: number
}

export const vec = (x: number, y: number, z: number): Vector => ({ x, y, z })

export const vcopy = (v: Vector): Vector => ({ x: v.x, y: v.y, z: v.z })

export const vadd = (a: Vector, b: Vector): Vector => ({ x: a.x + b.x, y: a.y + b.y, z: a.z + b.z })

export const vsub = (a: Vector, b: Vector): Vector => ({ x: a.x - b.x, y: a.y - b.y, z: a.z - b.z })

export const vscale = (a: Vector, s: number): Vector => ({ x: a.x * s, y: a.y * s, z: a.z * s })

export const vdot = (a: Vector, b: Vector): number => a.x * b.x + a.y * b.y + a.z * b.z

export const vcross = (a: Vector, b: Vector): Vector => ({
    x: a.y * b.z - a.z * b.y,
    y: a.z * b.x - a.x * b.z,
    z: a.x * b.y - a.y * b.x
})

export const vlengthSqr = (a: Vector): number => a.x * a.x + a.y * a.y + a.z * a.z

export const vlength = (a: Vector): number => Math.sqrt(vlengthSqr(a))

export const vdist = (a: Vector, b: Vector): number => Math.sqrt(vdistSqr(a, b))

export const vdistSqr = (a: Vector, b: Vector): number => {
    const dx = a.x - b.x
    const dy = a.y - b.y
    const dz = a.z - b.z
    return dx * dx + dy * dy + dz * dz
}

export const vdist2DSqr = (a: Vector, b: Vector): number => {
    const dx = a.x - b.x
    const dy = a.y - b.y
    return dx * dx + dy * dy
}

export const vequals = (a: Vector, b: Vector): boolean => a.x === b.x && a.y === b.y && a.z === b.z

/** Normalize in place (Source `Vector::NormalizeInPlace`), returning the original length. */
export const vnormalize = (v: Vector): number => {
    const length = vlength(v)
    if (length > 0) {
        v.x /= length
        v.y /= length
        v.z /= length
    }
    return length
}

/** Source's `fsel( a, b, c )`: `a >= 0 ? b : c`. */
export const fsel = (a: number, b: number, c: number): number => (a >= 0 ? b : c)

/** Truncate toward zero, like a C `(int)` cast. */
export const toInt = (x: number): number => Math.trunc(x)
