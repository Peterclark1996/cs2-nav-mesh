import { mock } from "bun:test"
import { fakeInstance } from "./fake-instance.js"

// The only runtime value the package imports from cs_script is `Instance`.
mock.module("cs_script/point_script", () => ({ Instance: fakeInstance }))
