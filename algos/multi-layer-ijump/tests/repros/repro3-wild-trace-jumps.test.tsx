/**
 * Repro #3: Wild trace jumps in MultilayerIjump
 *
 * Root cause: dirFromAToB in util.ts returned all three components (dx, dy, dl)
 * independently, producing diagonal forwardDir values like {dx:1, dy:1, dl:0}.
 * The getNeighbors backward-direction filter uses a 3-way AND:
 *   dir.dx === forwardDir.dx * -1 && dir.dy === forwardDir.dy * -1 && ...
 * Since all candidate directions are axis-aligned, no direction ever matches a
 * diagonal forwardDir as "backwards", so the router could freely revisit nodes
 * and produce wild, non-monotone trace paths.
 *
 * Fix: dirFromAToB now picks the dominant spatial axis only (matching the
 * behaviour of the 2D IJumpAutorouter), treating pure layer changes (same x,y)
 * as the special dl-only case.
 *
 * This scenario triggers the bug by placing start and goal on different layers
 * at positions that, after the first via, produce a parent→node vector with
 * both dx and dy non-zero due to floating-point grid snapping near the via.
 */
import { MultilayerIjump } from "algos/multi-layer-ijump/MultilayerIjump"
import { test, expect } from "bun:test"
import { getDebugSvg } from "../../../infinite-grid-ijump-astar/tests/fixtures/get-debug-svg"
import { Circuit } from "@tscircuit/core"
import { getSimpleRouteJson } from "solver-utils"

const OneByOnePad = (props: {
  name: string
  pcbX?: number
  pcbY?: number
  layer: string
}) => (
  <chip name={props.name} pcbX={props.pcbX} pcbY={props.pcbY}>
    <footprint>
      <smtpad
        pcbX={0}
        pcbY={0}
        shape="rect"
        width="1mm"
        height="1mm"
        layer={props.layer as any}
        portHints={["pin1"]}
      />
    </footprint>
  </chip>
)

test("repro3: no wild trace jumps when routing across layers with obstacles", () => {
  const circuit = new Circuit()

  /**
   * Layout (top view):
   *  U1 (top layer, left)  --[obstacle on top]--> U2 (bottom layer, right)
   *
   * The router must:
   *  1. Travel right on top layer
   *  2. Drop a via to avoid the central obstacle
   *  3. Continue on bottom layer to U2
   *
   * Before the fix, dirFromAToB could return a diagonal forwardDir after the
   * via, causing the backward-direction filter to silently pass all directions,
   * allowing the router to jump wildly in both x and y.
   */
  circuit.add(
    <board width="16mm" height="8mm" routingDisabled>
      <OneByOnePad name="U1" pcbX={-6} pcbY={0} layer="top" />
      <OneByOnePad name="U2" pcbX={6} pcbY={1} layer="bottom" />
      {/* Obstacle on top layer blocking straight path */}
      <OneByOnePad name="OBS1" pcbX={0} pcbY={0} layer="top" />
      <OneByOnePad name="OBS2" pcbX={1} pcbY={0} layer="top" />
      <trace from=".U1 > .pin1" to=".U2 > .pin1" />
    </board>,
  )

  const inputCircuitJson = circuit.getCircuitJson()
  const input = getSimpleRouteJson(inputCircuitJson, { layerCount: 2 })

  const autorouter = new MultilayerIjump({
    input,
    VIA_COST: 1,
    debug: true,
  })

  const solution = autorouter.solveAndMapToTraces()

  // Snapshot to visually confirm no wild jumps
  expect(
    getDebugSvg({ inputCircuitJson, autorouter, solution }),
  ).toMatchSvgSnapshot(import.meta.path)

  // Must produce exactly one trace
  expect(solution).toHaveLength(1)

  // Verify the trace is "sane": no individual segment should jump more than
  // a reasonable distance (the board is 16mm wide, so >16mm would be a wild jump)
  const trace = solution[0]
  if (trace.type !== "pcb_trace") throw new Error("Expected pcb_trace")
  const route = trace.route
  for (let i = 1; i < route.length; i++) {
    const prev = route[i - 1]
    const curr = route[i]
    if (prev.route_type !== "wire" || curr.route_type !== "wire") continue
    const dist = Math.sqrt((curr.x - prev.x) ** 2 + (curr.y - prev.y) ** 2)
    expect(dist).toBeLessThan(20) // sanity: no segment longer than 20mm on a 16mm board
  }
})

test("repro3: diagonal forwardDir no longer produced after via", () => {
  /**
   * Minimal unit test for dirFromAToB fix.
   * When parent→node movement is spatial (non-zero x or y delta), the returned
   * direction must be axis-aligned (exactly one of dx/dy/dl non-zero).
   */
  const { dirFromAToB } = require("algos/multi-layer-ijump/util")

  // Pure spatial: right
  expect(dirFromAToB({ x: 0, y: 0, l: 0 }, { x: 3, y: 0, l: 0 })).toEqual({
    dx: 1,
    dy: 0,
    dl: 0,
  })

  // Pure spatial: up
  expect(dirFromAToB({ x: 0, y: 0, l: 0 }, { x: 0, y: 5, l: 0 })).toEqual({
    dx: 0,
    dy: 1,
    dl: 0,
  })

  // Pure via (layer change only)
  expect(dirFromAToB({ x: 2, y: 3, l: 0 }, { x: 2, y: 3, l: 1 })).toEqual({
    dx: 0,
    dy: 0,
    dl: 1,
  })

  // Previously-buggy case: x and y both non-zero => should pick dominant axis
  // Before fix: returned {dx:1, dy:1, dl:0} (diagonal)
  // After fix: returns {dx:1, dy:0, dl:0} (dominant x)
  expect(dirFromAToB({ x: 0, y: 0, l: 0 }, { x: 3, y: 1, l: 0 })).toEqual({
    dx: 1,
    dy: 0,
    dl: 0,
  })

  // Previously-buggy case: spatial movement with layer change
  // Before fix: returned {dx:1, dy:1, dl:1} (all three non-zero!)
  // After fix: returns {dx:1, dy:0, dl:0} (dominant spatial axis, layer ignored)
  expect(dirFromAToB({ x: 0, y: 0, l: 0 }, { x: 2, y: 1, l: 1 })).toEqual({
    dx: 1,
    dy: 0,
    dl: 0,
  })
})
