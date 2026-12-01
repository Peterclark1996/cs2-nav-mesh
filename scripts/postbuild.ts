/** Post-build sanity checks for the published package layout. */
import * as fs from "node:fs"
import * as path from "node:path"
import { fileURLToPath } from "node:url"

const here = path.dirname(fileURLToPath(import.meta.url))
const root = path.join(here, "..")
const dist = path.join(root, "dist")

const fail = (message: string): never => {
    console.error(`postbuild: ${message}`)
    process.exit(1)
}

if (!fs.existsSync(path.join(root, "types", "point_script.d.ts"))) fail("types/point_script.d.ts is missing")

// tsc drops triple-slash references when emitting declarations, so re-inject the point_script.d.ts reference that
// makes the ambient "cs_script/point_script" module visible to consumers of this package.
const indexDtsPath = path.join(dist, "index.d.ts")
const reference = '/// <reference path="../types/point_script.d.ts" />'
const indexDts = fs.readFileSync(indexDtsPath, "utf8")
if (!indexDts.includes(reference)) fs.writeFileSync(indexDtsPath, `${reference}\n${indexDts}`, "utf8")

// cs_script can only import "cs_script/point_script" - anything else would have to be bundled by the consumer
for (const file of fs.readdirSync(dist, { recursive: true })) {
    const name = String(file)
    if (!name.endsWith(".js")) continue
    const source = fs.readFileSync(path.join(dist, name), "utf8")
    for (const match of source.matchAll(/(?:^|\n)\s*(?:import|export)\s[^;]*?from\s*"([^"]+)"/g)) {
        const specifier = match[1] ?? ""
        if (specifier !== "cs_script/point_script" && !specifier.startsWith(".")) fail(`${name} imports "${specifier}"`)
    }
}

console.log("postbuild: ok")
