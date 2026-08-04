export interface RouteLocation {
  alongM: number;
  totalM: number;
  progress: number;
}

export function locateAlongRoute(
  route: [number, number][],
  point: [number, number],
): RouteLocation | null {
  if (route.length < 2) return null;

  let totalM = 0;
  let bestDistanceSquared = Number.POSITIVE_INFINITY;
  let bestAlongM = 0;

  for (let index = 1; index < route.length; index += 1) {
    const start = route[index - 1];
    const end = route[index];
    const dx = end[0] - start[0];
    const dy = end[1] - start[1];
    const lengthSquared = dx * dx + dy * dy;
    const length = Math.sqrt(lengthSquared);
    if (length <= Number.EPSILON) continue;

    const rawProjection = (
      (point[0] - start[0]) * dx
      + (point[1] - start[1]) * dy
    ) / lengthSquared;
    const projection = Math.max(0, Math.min(1, rawProjection));
    const projectedX = start[0] + projection * dx;
    const projectedY = start[1] + projection * dy;
    const distanceSquared = (
      (point[0] - projectedX) ** 2
      + (point[1] - projectedY) ** 2
    );
    if (distanceSquared < bestDistanceSquared) {
      bestDistanceSquared = distanceSquared;
      bestAlongM = totalM + projection * length;
    }
    totalM += length;
  }

  if (totalM <= Number.EPSILON) return null;
  return {
    alongM: bestAlongM,
    totalM,
    progress: Math.max(0, Math.min(1, bestAlongM / totalM)),
  };
}
