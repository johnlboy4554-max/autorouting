import type { Point3d, Direction3d } from "./types"

/**
 * Returns the dominant single-axis direction from nodeA to nodeB.
 *
 * The multilayer IJump algorithm requires axis-aligned directions. If this
 * function returns a diagonal direction (dx and dy both non-zero), the
 * backward-direction filter in getNeighbors fails silently because none of the
 * candidate axis-aligned travel directions match the diagonal, allowing the
 * router to revisit nodes and produce wild trace jumps.
 *
 * Priority:
 *  1. If movement is purely a layer change (same x, y), return the layer
 *     direction only.
 *  2. Otherwise pick the dominant spatial axis (x or y by absolute distance)
 *     and return only that component. Layer changes along a spatial move are
 *     ignored here because spatial neighbors are added as axis-aligned steps
 *     and layer changes are added separately as via neighbors.
 */
export function dirFromAToB(nodeA: Point3d, nodeB: Point3d): Direction3d {
  const dx_dist = Math.abs(nodeB.x - nodeA.x)
  const dy_dist = Math.abs(nodeB.y - nodeA.y)

  // Pure layer change (via): no spatial movement
  if (dx_dist === 0 && dy_dist === 0) {
    const dl = nodeB.l > nodeA.l ? 1 : nodeB.l < nodeA.l ? -1 : 0
    return { dx: 0, dy: 0, dl }
  }

  // Dominant spatial axis — ignore layer component so forwardDir stays
  // axis-aligned and backward-direction filtering works correctly.
  if (dx_dist >= dy_dist) {
    return { dx: nodeB.x > nodeA.x ? 1 : -1, dy: 0, dl: 0 }
  } else {
    return { dx: 0, dy: nodeB.y > nodeA.y ? 1 : -1, dl: 0 }
  }
}

export function manDist(a: Point3d, b: Point3d): number {
  return Math.abs(a.x - b.x) + Math.abs(a.y - b.y) + Math.abs(a.l - b.l)
}

export const LAYER_COUNT_INDEX_MAP: Record<number, string[]> = {
  1: ["top"],
  2: ["top", "bottom"],
  4: ["top", "inner1", "inner2", "bottom"],
}

export const getLayerNamesForLayerCount = (layerCount: number): string[] => {
  return LAYER_COUNT_INDEX_MAP[layerCount]
}

export function getLayerIndex(layerCount: number, layer: string): number {
  const layerArray = LAYER_COUNT_INDEX_MAP[layerCount]
  const index = layerArray.indexOf(layer)
  if (index === -1) {
    throw new Error(
      `Invalid layer for getLayerIndex (for layerCount === ${layerCount}): "${layer}"`,
    )
  }
  return index
}

export function indexToLayer(layerCount: number, index: number): string {
  const layerArray = LAYER_COUNT_INDEX_MAP[layerCount]
  const layer = layerArray[index]
  if (!layer) {
    throw new Error(
      `Invalid index for indexToLayer (for layerCount === ${layerCount}): "${index}"`,
    )
  }
  return layer
}
