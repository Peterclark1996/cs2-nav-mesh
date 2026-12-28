/**
 * The smallest text form of a nav mesh, for shipping one inside a script.
 *
 * Everything is predicted from what has already been decoded, and only the surprises cost anything:
 * - areas are found by scanning the 25 unit generation grid, knowing which cells are already covered
 * - corner heights are predicted from the neighbours sharing the corner
 * - connections are a yes / no per pair of neighbouring areas, predicted from the height difference between them
 *
 * Each yes / no is predicted by mixing several adaptive models (like the PAQ compressors do) and arithmetic coded
 * straight into printable characters. Encoder and decoder run the same `transcode`, so they can't disagree.
 *
 * The predictions must come out bit for bit the same in every JS engine, so nothing that affects them may use
 * `Math.exp`, `Math.log`, `Math.pow`... (engines round those differently) - only + - * / and `Math.sqrt`.
 */
import { GenerationStepSize, StepHeight } from "./constants.js"
import { NavMesh, type NavMeshOptions } from "./mesh.js"
import { NAV_MESH_JSON_FORMAT, NAV_MESH_JSON_VERSION, type NavAreaJSON, type NavLadderJSON, type NavMeshJSON, populateNavMesh } from "./serialize.js"

export interface EncodeNavMeshOptions {
    /**
     * Positions are rounded to this many units (default 1). Must be 1 / a whole number: 1, 0.5, 0.25...
     * Smaller is more exact but takes more text.
     */
    precision?: number
}

/** Change this whenever the encoding changes: it seeds the checksum, so text from another version is rejected. */
const COMPACT_VERSION = 1

// ----------------------------------------------------------------------------------------------------
// Text
// ----------------------------------------------------------------------------------------------------

/** Printable ASCII, without what needs escaping in any kind of JS string (" ' ` \ $), space, or % (printf). */
const ALPHABET = Array.from({ length: 94 }, (_, i) => String.fromCharCode(33 + i))
    .filter(c => !"\"'`\\$%".includes(c))
    .join("")
const RADIX = ALPHABET.length
const CHECKSUM_LENGTH = 2

const checksum = (digits: readonly number[]): number[] => {
    let sum = COMPACT_VERSION
    for (const digit of digits) sum = (sum * 131 + digit + 1) % 1000003
    return [sum % RADIX, Math.floor(sum / RADIX) % RADIX]
}

// ----------------------------------------------------------------------------------------------------
// Coder
// ----------------------------------------------------------------------------------------------------

/** The coder's interval is kept between RADIX^7 and RADIX^8, so sums of two still fit a double exactly. */
const LOW_DIGIT = RADIX * RADIX * RADIX * RADIX * RADIX * RADIX * RADIX
const TOP = LOW_DIGIT * RADIX

/** ln(p / (1 - p)), as the limit of n * (x^(1/n) - 1) with n = 1024. */
const stretch = (p: number): number => {
    let x = p / (1 - p)
    for (let i = 0; i < 10; ++i) x = Math.sqrt(x)
    return (x - 1) * 1024
}

/** 1 / (1 + e^-x), the inverse of `stretch`. */
const squash = (x: number): number => {
    let e = 1 + Math.max(-12, Math.min(12, x)) / 1024
    for (let i = 0; i < 10; ++i) e *= e
    return e / (1 + e)
}

const getOrCreate = <K, V>(map: Map<K, V>, key: K, create: () => V): V => {
    let value = map.get(key)
    if (value === undefined) {
        value = create()
        map.set(key, value)
    }
    return value
}

/** An adaptive estimate of how likely a bit is to be set. */
interface Estimate {
    p: number
    /** times seen, up to a limit */
    n: number
}
type Context = Map<number, Estimate>

/** Tuned on generated meshes. Changing any of these changes the format. */
const COUNT_LIMIT = 120
const LEARNING_RATE = 0.015
const INITIAL_WEIGHT = 0.35

/** Encodes when created without digits, otherwise decodes them. */
class Coder {
    readonly digits: number[]
    private readonly decoding: boolean
    private position = 0
    /** encoding: start of the interval, decoding: offset of the text within the interval */
    private low = 0
    private range = TOP
    private readonly contexts = new Map<string, Context>()
    /** how much to trust each context of a field, by how often it has seen the bit before */
    private readonly weights = new Map<string, number[]>()

    constructor(digits?: number[]) {
        this.decoding = digits !== undefined
        this.digits = digits ?? []
        if (digits) for (let i = 0; i < 8; ++i) this.low = this.low * RADIX + this.next()
    }

    private next(): number {
        return this.digits[this.position++] ?? 0
    }

    private carry(): void {
        if (this.low < TOP) return
        this.low -= TOP
        let i = this.digits.length - 1
        while (this.digits[i] === RADIX - 1) this.digits[i--] = 0
        this.digits[i]++
    }

    /** Code one bit that is set with probability `p`. */
    private code(p: number, bit: number): number {
        const split = Math.floor(this.range * p)
        if (this.decoding) bit = this.low < split ? 1 : 0
        if (bit) this.range = split
        else {
            this.low += this.decoding ? -split : split
            this.range -= split
        }
        if (!this.decoding) this.carry()
        while (this.range < LOW_DIGIT) {
            if (this.decoding) this.low = this.low * RADIX + this.next()
            else {
                this.digits.push(Math.floor(this.low / LOW_DIGIT))
                this.low = (this.low % LOW_DIGIT) * RADIX
            }
            this.range *= RADIX
        }
        return bit
    }

    private lookup(field: string, values: readonly (number | string)[]): Context[] {
        return values.map((value, i) => getOrCreate(this.contexts, `${field} ${i} ${value}`, () => new Map()))
    }

    /** Code the bit at `node` (which bit of the value it is), mixing what each context predicts for it. */
    private mix(field: string, contexts: readonly Context[], node: number, bit: number): number {
        let sum = 0
        const inputs = contexts.map((context, i) => {
            const estimate = getOrCreate(context, node, () => ({ p: 0.5, n: 0 }))
            const weights = getOrCreate(this.weights, `${field} ${i}`, () => new Array(COUNT_LIMIT + 1).fill(INITIAL_WEIGHT))
            const input = stretch(estimate.p)
            sum += input * weights[estimate.n]
            return { estimate, weights, input }
        })
        const p = squash(sum)
        bit = this.code(p, bit)
        const error = (bit - p) * LEARNING_RATE
        for (const { estimate, weights, input } of inputs) {
            weights[estimate.n] += error * input
            estimate.p += (bit - estimate.p) / (estimate.n + 1.6)
            if (estimate.n < COUNT_LIMIT) estimate.n++
        }
        return bit
    }

    /** Code a yes / no. The `values` are what it probably depends on. */
    flag(field: string, values: readonly (number | string)[], value = false): boolean {
        return this.mix(field, this.lookup(field, values), 0, value ? 1 : 0) === 1
    }

    /** Code a whole number >= 0: its number of bits, then the bits (Elias gamma, but every bit is predicted). */
    count(field: string, values: readonly (number | string)[], value = 0): number {
        const contexts = this.lookup(field, ["", ...values])
        let size = 0
        while (size < 50 && this.mix(field, contexts, size, value + 1 >= 2 ** (size + 1) ? 1 : 0)) size++
        let result = 1
        for (let i = size - 1; i >= 0; --i) {
            const bit = Math.floor((value + 1) / 2 ** i) % 2
            result = result * 2 + this.mix(field, contexts, size + result * 64, bit)
        }
        return result - 1
    }

    /** Code any whole number. */
    int(field: string, values: readonly (number | string)[], value = 0): number {
        const folded = this.count(field, values, value > 0 ? value * 2 - 1 : value * -2)
        return folded % 2 ? (folded + 1) / 2 : 0 - folded / 2
    }

    /** The encoded digits, ending with the shortest number inside the final interval. */
    finish(): number[] {
        for (let unit = TOP; ; unit /= RADIX) {
            const value = Math.ceil(this.low / unit) * unit
            if (value >= this.low + this.range) continue
            this.low = value
            break
        }
        this.carry()
        for (let i = 0; i < 8; ++i) {
            this.digits.push(Math.floor(this.low / LOW_DIGIT))
            this.low = (this.low % LOW_DIGIT) * RADIX
        }
        while (this.digits[this.digits.length - 1] === 0) this.digits.pop()
        return this.digits
    }
}

// ----------------------------------------------------------------------------------------------------
// Mesh
// ----------------------------------------------------------------------------------------------------

/** An area in whole steps of the precision. */
interface Area {
    x0: number
    y0: number
    x1: number
    y1: number
    /** corner heights: north-west, north-east, south-east, south-west */
    z: number[]
    attributes: number
    /** indices of the connected areas, per direction */
    connections: Set<number>[]
}

interface Ladder {
    /** bottom x, y, z then top x, y, z */
    ends: number[]
    width: number
    length: number
    dir: number
    /** index of the bottom, forward, left, right and behind area, -1 for none */
    areas: number[]
    /** indices of the areas listing this ladder as a way up, and as a way down */
    from: [number[], number[]]
}

interface Mesh {
    /** precision steps per unit */
    steps: number
    areas: Area[]
    ladders: Ladder[]
}

const heightAt = (area: Area, x: number, y: number): number => {
    const u = area.x1 > area.x0 ? Math.max(0, Math.min(1, (x - area.x0) / (area.x1 - area.x0))) : 0
    const v = area.y1 > area.y0 ? Math.max(0, Math.min(1, (y - area.y0) / (area.y1 - area.y0))) : 0
    const north = area.z[0] + u * (area.z[1] - area.z[0])
    const south = area.z[3] + u * (area.z[2] - area.z[3])
    return north + v * (south - north)
}

/** Roughly logarithmic, keeping the sign. */
const bucket = (value: number): number => {
    let size = 0
    for (let rest = Math.abs(value); rest >= 1; rest /= 1.6) size++
    return value < 0 ? -size : size
}

const codeAreas = (coder: Coder, steps: number, input?: readonly Area[]): Area[] => {
    const grid = GenerationStepSize * steps
    const cell = (value: number): number => Math.floor(value / grid)

    const height = coder.count("size", [], input?.length && Math.max(...input.map(a => cell(a.y1))) - Math.min(...input.map(a => cell(a.y0))) + 1)
    if (height === 0) return []
    const left = coder.int("size", [], input && Math.min(...input.map(a => cell(a.x0))))
    const top = coder.int("size", [], input && Math.min(...input.map(a => cell(a.y0))))
    const width = coder.count("size", [], input && Math.max(...input.map(a => cell(a.x1))) - left + 1)

    const areas: Area[] = []
    // the last area covering each cell, with a border so neighbours can be looked up freely
    const stride = width + 2
    const owners: (Area | undefined)[] = []
    const ownerAt = (x: number, y: number): Area | undefined => owners[(y + 1) * stride + x + 1]
    /** how a boundary between two neighbouring cells looks: both empty, one covered, the same area, two areas */
    const boundary = (a: Area | undefined, b: Area | undefined): number => (a === b ? (a ? 1 : 0) : a ? (b ? 2 : 3) : 4)

    const offset = (field: string, value?: number): number => coder.count("offset", [field], value === undefined ? undefined : value - cell(value) * grid)

    /** the number of cells from here on with nothing in or around them */
    const emptyRun = (x: number, y: number): number => {
        if (ownerAt(x - 1, y) || ownerAt(x - 1, y - 1) || ownerAt(x, y - 1)) return 0
        let run = 0
        while (x + run < width && !ownerAt(x + run, y) && !ownerAt(x + run + 1, y - 1)) run++
        return run
    }

    for (let y = 0; y < height; ++y) {
        let runEnd = 0
        for (let x = 0; x < width; ++x) {
            // skip over empty space in one go, or decoding a sparse map takes seconds
            const run = x >= runEnd ? emptyRun(x, y) : 0
            if (run > 0) {
                runEnd = x + run
                const next = input?.[areas.length]
                if (coder.flag("empty", [bucket(run), run === width ? 1 : 0], input && !(next && cell(next.y0) - top === y && cell(next.x0) - left < runEnd))) {
                    x = runEnd - 1
                    continue
                }
            }
            for (let started = 0; ; ++started) {
                const next = input?.[areas.length]
                const self = ownerAt(x, y)
                const north = ownerAt(x, y - 1)
                const west = ownerAt(x - 1, y)
                const shape = `${boundary(north, self)}${boundary(west, self)}${boundary(ownerAt(x - 1, y - 1), north)}${started}`
                const starts = coder.flag(
                    "start",
                    [
                        shape,
                        `${shape}${boundary(north, ownerAt(x + 1, y - 1))}${boundary(self, ownerAt(x + 1, y))}`,
                        `${shape}${boundary(ownerAt(x - 1, y - 1), west)}${boundary(ownerAt(x, y - 2), north)}`
                    ],
                    next && cell(next.x0) - left === x && cell(next.y0) - top === y
                )
                if (!starts) break

                // grow the area cell by cell, east then south
                let w = 0
                const endX = next && cell(next.x1) - left
                for (; x + w < width; ++w) {
                    const above = boundary(ownerAt(x + w - 1, y - 1), ownerAt(x + w, y - 1))
                    const ahead = boundary(ownerAt(x + w - 1, y), ownerAt(x + w, y))
                    if (
                        !coder.flag(
                            "width",
                            [`${above}${ahead}${Math.min(w, 3)}`, w, `${above}${ahead}${w}`, `${above}${ahead}${shape}${Math.min(w, 2)}`],
                            endX !== undefined && x + w < endX
                        )
                    )
                        break
                }
                let h = 0
                const endY = next && cell(next.y1) - top
                for (; ; ++h) {
                    const beside = boundary(ownerAt(x - 1, y + h - 1), ownerAt(x - 1, y + h))
                    const ahead = boundary(ownerAt(x, y + h - 1), ownerAt(x, y + h))
                    const right = boundary(ownerAt(x + w, y + h - 1), ownerAt(x + w, y + h))
                    if (
                        !coder.flag(
                            "height",
                            [`${beside}${ahead}${right}${Math.min(h, 3)}`, `${h} ${w}`, `${beside}${right}${h}`, `${beside}${ahead}${right}${bucket(h - w)}`],
                            endY !== undefined && y + h < endY
                        )
                    )
                        break
                }

                const area: Area = {
                    x0: (left + x) * grid + offset("x0", next?.x0),
                    y0: (top + y) * grid + offset("y0", next?.y0),
                    x1: (left + x + w) * grid + offset("x1", next?.x1),
                    y1: (top + y + h) * grid + offset("y1", next?.y1),
                    z: [],
                    attributes: 0,
                    connections: [new Set(), new Set(), new Set(), new Set()]
                }

                // the neighbours decoded so far
                const touching: (Area | undefined)[] = []
                for (let i = 0; i <= w; ++i) touching.push(ownerAt(x + i, y - 1))
                for (let i = -1; i <= h; ++i) touching.push(ownerAt(x - 1, y + i), ownerAt(x + w, y + i))
                touching.push(self)
                const around = new Set(touching.filter(a => a !== undefined))
                const previous = areas[areas.length - 1]
                codeHeights(coder, area, around, previous, next)

                const level = [...around].find(a => Math.abs(heightAt(a, area.x0, area.y0) - area.z[0]) < StepHeight * steps)?.attributes
                area.attributes = coder.count(
                    "attributes",
                    [`${level}`, `${level} ${previous?.attributes}`, `${level} ${Math.min(w, 3)} ${Math.min(h, 3)}`],
                    next?.attributes
                )

                areas.push(area)
                for (let i = 0; i < Math.max(h, 1); ++i) for (let j = 0; j < Math.max(w, 1); ++j) owners[(y + i + 1) * stride + x + j + 1] = area
            }
        }
    }
    return areas
}

const codeHeights = (coder: Coder, area: Area, around: ReadonlySet<Area>, previous: Area | undefined, input?: Area): void => {
    const corners = [
        [area.x0, area.y0],
        [area.x1, area.y0],
        [area.x1, area.y1],
        [area.x0, area.y1]
    ]
    let flat = 0
    let last = 0
    // north-west, north-east, south-west, south-east: the last one follows from the others when the area is planar
    for (const corner of [0, 1, 3, 2]) {
        const [x, y] = corners[corner]
        const [nw, ne, , sw] = area.z
        const planar = corner === 0 ? (previous?.z[1] ?? 0) : corner === 2 ? ne + sw - nw : nw

        // the closest height among the neighbours touching this corner, preferring ones with a corner here
        let guess = planar
        let source = 0
        let best = Infinity
        for (const other of around) {
            if (x < other.x0 || x > other.x1 || y < other.y0 || y > other.y1) continue
            const z = Math.round(heightAt(other, x, y))
            const shared = (x === other.x0 || x === other.x1) && (y === other.y0 || y === other.y1)
            const distance = Math.abs(z - planar) + (shared ? 0 : 8)
            if (distance >= best) continue
            best = distance
            guess = z
            source = shared ? 1 : 2
        }
        const off = bucket(guess - planar)
        const delta = coder.int(`z${corner}`, [`${source}${flat}`, `${source} ${off}`, `${flat} ${off} ${last}`], input && input.z[corner] - guess)
        area.z[corner] = guess + delta
        last = bucket(delta)
        if (corner && area.z[corner] !== area.z[0]) flat = 1
    }
}

/** How many cells away a neighbour can be: drops and jumps often skip a cell or two. */
const REACH = 3

const codeConnections = (coder: Coder, steps: number, areas: readonly Area[], input?: readonly Area[]): void => {
    const grid = GenerationStepSize * steps

    // per direction: the areas whose edge facing back towards us is in each row / column of cells
    const facing = (area: Area, dir: number): number => [area.y1, area.x0, area.y0, area.x1][dir]
    const lines = [0, 1, 2, 3].map(dir => {
        const byCell = new Map<number, number[]>()
        areas.forEach((area, index) => {
            const key = Math.floor(facing(area, dir) / grid)
            getOrCreate(byCell, key, () => []).push(index)
        })
        return byCell
    })

    areas.forEach((area, index) => {
        for (let dir = 0; dir < 4; ++dir) {
            const back = (dir + 2) % 4
            const vertical = dir % 2 === 0
            const forward = dir === 1 || dir === 2 ? 1 : -1
            const edge = facing(area, back)
            const wanted = input?.[index].connections[dir]
            let found = 0
            for (let line = 0; line <= REACH; ++line) {
                for (const otherIndex of lines[dir].get(Math.floor(edge / grid) + line * forward) ?? []) {
                    const other = areas[otherIndex]
                    const otherEdge = facing(other, dir)
                    const gap = (otherEdge - edge) * forward
                    const from = vertical ? Math.max(area.x0, other.x0) : Math.max(area.y0, other.y0)
                    const to = vertical ? Math.min(area.x1, other.x1) : Math.min(area.y1, other.y1)
                    if (other === area || gap < 0 || from >= to) continue

                    // height difference halfway along the edge they share
                    const middle = (from + to) / 2
                    const here = vertical ? heightAt(area, middle, edge) : heightAt(area, edge, middle)
                    const there = vertical ? heightAt(other, middle, otherEdge) : heightAt(other, otherEdge, middle)
                    const rise = bucket((there - here) / steps)
                    const returned = otherIndex < index ? (other.connections[back].has(index) ? 1 : 2) : 0
                    const known = `${Math.ceil(gap / grid)} ${returned}`
                    const connected = coder.flag(
                        gap ? "gap" : "touch",
                        [
                            `${known} ${rise}`,
                            `${known} ${rise} ${Math.min(found, 2)}`,
                            `${known} ${bucket((to - from) / grid)} ${Math.abs(rise) > 6}`,
                            `${known} ${rise} ${area.attributes} ${other.attributes}`
                        ],
                        wanted?.has(otherIndex)
                    )
                    if (!connected) continue
                    found++
                    area.connections[dir].add(otherIndex)
                }
            }
            // anything else, by index
            const rest = wanted && [...wanted].filter(i => !area.connections[dir].has(i))
            const count = coder.count("rest", [], rest?.length)
            for (let i = 0; i < count; ++i) area.connections[dir].add(index + coder.int("restIndex", [], rest && rest[i] - index))
        }
    })
}

const codeLadders = (coder: Coder, areas: readonly Area[], input?: readonly Ladder[]): Ladder[] => {
    const count = coder.count("ladders", [], input?.length)
    const ladders: Ladder[] = []
    for (let i = 0; i < count; ++i) {
        const saved = input?.[i]
        const ends: number[] = []
        for (let axis = 0; axis < 6; ++axis) {
            const guess = axis < 3 ? (ladders[i - 1]?.ends[axis] ?? 0) : ends[axis - 3]
            ends.push(guess + coder.int("ladder", [axis], saved && saved.ends[axis] - guess))
        }
        const width = coder.count("ladder", ["width"], saved?.width)
        const length = ends[5] - ends[2] + coder.int("ladder", ["length"], saved && saved.length - ends[5] + ends[2])
        const dir = coder.count("ladder", ["dir"], saved?.dir)

        // areas are stored as their rank by distance to the end of the ladder they are at
        const [atBottom, atTop] = [ends.slice(0, 3), ends.slice(3)].map(([x, y, z]) => {
            const distances = areas.map(area => {
                const dx = Math.max(area.x0 - x, 0, x - area.x1)
                const dy = Math.max(area.y0 - y, 0, y - area.y1)
                const dz = heightAt(area, x, y) - z
                return dx * dx + dy * dy + dz * dz
            })
            return areas.map((_, index) => index).sort((a, b) => distances[a] - distances[b] || a - b)
        })
        const ref = (field: string, ranking: readonly number[], index?: number): number =>
            ranking[coder.count("ladder", [field], index === undefined ? undefined : ranking.indexOf(index) + 1) - 1] ?? -1
        const linked = [0, 1, 2, 3, 4].map(slot => ref(`area${slot}`, slot ? atTop : atBottom, saved?.areas[slot]))
        const from = [atBottom, atTop].map((ranking, way) => {
            const list = saved?.from[way]
            return Array.from({ length: coder.count("ladder", [`from${way}`, `from${way} ${linked[way] < 0}`], list?.length) }, (_, j) =>
                ref(`from${way}`, ranking, list?.[j])
            )
        })
        ladders.push({ ends, width, length, dir, areas: linked, from: from as [number[], number[]] })
    }
    return ladders
}

/** Encode `input`, or decode a mesh when there is none. */
const transcode = (coder: Coder, input?: Mesh): Mesh => {
    const steps = coder.count("steps", [], input && input.steps - 1) + 1
    const areas = codeAreas(coder, steps, input?.areas)
    codeConnections(coder, steps, areas, input?.areas)
    return { steps, areas, ladders: codeLadders(coder, areas, input?.ladders) }
}

const fromJSON = (json: NavMeshJSON, steps: number): Mesh => {
    const round = (value: number): number => {
        if (!Number.isFinite(value)) throw new Error("Can't encode a nav mesh with positions that aren't finite")
        return Math.round(value * steps)
    }
    const cell = (value: number): number => Math.floor(value / (GenerationStepSize * steps))

    const sorted = json.areas
        .map(saved => {
            const [x0, y0] = saved.nw.map(round)
            const area: Area = {
                x0,
                y0,
                // never round an area away
                x1: Math.max(round(saved.se[0]), x0 + 1),
                y1: Math.max(round(saved.se[1]), y0 + 1),
                z: [saved.nw[2], saved.neZ, saved.se[2], saved.swZ].map(round),
                attributes: saved.attributes >>> 0,
                connections: []
            }
            return { saved, area }
        })
        .sort(({ area: a }, { area: b }) => cell(a.y0) - cell(b.y0) || cell(a.x0) - cell(b.x0) || a.z[0] - b.z[0])

    const indices = new Map(sorted.map(({ saved }, index) => [saved.id, index]))
    const indexOf = (id: number): number => indices.get(id) ?? -1
    for (const { saved, area } of sorted) area.connections = saved.connections.map(ids => new Set(ids.map(indexOf)))

    const ladders = json.ladders.map(ladder => ({
        ends: [...ladder.bottom, ...ladder.top].map(round),
        width: round(ladder.width),
        length: round(ladder.length),
        dir: ladder.dir,
        areas: [ladder.bottomArea, ladder.topForwardArea, ladder.topLeftArea, ladder.topRightArea, ladder.topBehindArea].map(indexOf),
        from: [0, 1].map(way => sorted.flatMap(({ saved }, index) => (saved.ladders?.[way].includes(ladder.id) ? [index] : []))) as [number[], number[]]
    }))
    return { steps, areas: sorted.map(({ area }) => area), ladders }
}

const toJSON = ({ steps, areas, ladders }: Mesh): NavMeshJSON => {
    const unit = (value: number): number => value / steps
    return {
        format: NAV_MESH_JSON_FORMAT,
        version: NAV_MESH_JSON_VERSION,
        areas: areas.map((area, index): NavAreaJSON => {
            const listed = [0, 1].map(way => ladders.flatMap((ladder, i) => (ladder.from[way].includes(index) ? [i + 1] : []))) as [number[], number[]]
            return {
                id: index + 1,
                nw: [unit(area.x0), unit(area.y0), unit(area.z[0])],
                se: [unit(area.x1), unit(area.y1), unit(area.z[2])],
                neZ: unit(area.z[1]),
                swZ: unit(area.z[3]),
                attributes: area.attributes,
                connections: area.connections.map(list => [...list].map(i => i + 1)) as NavAreaJSON["connections"],
                ...(listed[0].length || listed[1].length ? { ladders: listed } : {})
            }
        }),
        ladders: ladders.map(({ ends, width, length, dir, areas: [bottom, forward, left, right, behind] }, index): NavLadderJSON => {
            const [bx, by, bz, tx, ty, tz] = ends.map(unit)
            return {
                id: index + 1,
                top: [tx, ty, tz],
                bottom: [bx, by, bz],
                width: unit(width),
                length: unit(length),
                dir: dir as NavLadderJSON["dir"],
                topForwardArea: forward + 1,
                topLeftArea: left + 1,
                topRightArea: right + 1,
                topBehindArea: behind + 1,
                bottomArea: bottom + 1
            }
        })
    }
}

/**
 * Encode a mesh as the shortest text possible, to ship it inside a script. Decode it with `decodeNavMesh`.
 *
 * Unlike `saveNavMesh` this isn't exact: positions are rounded to `precision`, and areas, their connections and
 * ladders are reordered and get new ids. The text needs no escaping in any kind of JS string.
 */
export const encodeNavMesh = (mesh: NavMesh, options: EncodeNavMeshOptions = {}): string => {
    const steps = 1 / (options.precision ?? 1)
    if (!(steps >= 1) || !Number.isInteger(steps)) throw new Error("precision must be 1 divided by a whole number (1, 0.5, 0.25...)")
    const coder = new Coder()
    transcode(coder, fromJSON(mesh.toJSON(), steps))
    const digits = coder.finish()
    return [...checksum(digits), ...digits].map(digit => ALPHABET[digit]).join("")
}

/** Decode text made by `encodeNavMesh`. Whitespace is ignored, so the text may be split over several lines. */
export const decodeNavMesh = (text: string, options: NavMeshOptions = {}): NavMesh => {
    const digits = Array.from(text.replace(/\s+/g, ""), char => ALPHABET.indexOf(char))
    const sum = digits.splice(0, CHECKSUM_LENGTH)
    if (digits.includes(-1) || checksum(digits).some((digit, i) => digit !== sum[i])) {
        throw new Error("Invalid nav mesh text: it is damaged, or was encoded by a different version of cs2-nav-mesh")
    }
    const mesh = new NavMesh(options)
    populateNavMesh(mesh, toJSON(transcode(new Coder(digits))))
    return mesh
}
