import type { ReviewTask } from "./types";

export type RoutePoint = [number, number];

export interface RouteConflictSegment {
  segmentIndex: number;
  path: [RoutePoint, RoutePoint];
  taskIds: string[];
}

export function forbiddenTaskPolygon(task: ReviewTask): RoutePoint[] {
  const fallback: RoutePoint[] = [
    [task.bounds.min[0], task.bounds.min[1]],
    [task.bounds.max[0], task.bounds.min[1]],
    [task.bounds.max[0], task.bounds.max[1]],
    [task.bounds.min[0], task.bounds.max[1]],
  ];
  const value = task.evidence.boundaryPolygon;
  if (!Array.isArray(value) || value.length < 3) return fallback;
  const parsed: RoutePoint[] = [];
  for (const position of value) {
    if (
      !Array.isArray(position)
      || position.length < 2
      || !Number.isFinite(position[0])
      || !Number.isFinite(position[1])
    ) return fallback;
    parsed.push([Number(position[0]), Number(position[1])]);
  }
  return parsed;
}

function cross(first: RoutePoint, second: RoutePoint, third: RoutePoint): number {
  return (
    (second[0] - first[0]) * (third[1] - first[1])
    - (second[1] - first[1]) * (third[0] - first[0])
  );
}

function pointOnSegment(point: RoutePoint, start: RoutePoint, end: RoutePoint): boolean {
  if (Math.abs(cross(start, end, point)) > 1e-9) return false;
  return (
    point[0] >= Math.min(start[0], end[0]) - 1e-9
    && point[0] <= Math.max(start[0], end[0]) + 1e-9
    && point[1] >= Math.min(start[1], end[1]) - 1e-9
    && point[1] <= Math.max(start[1], end[1]) + 1e-9
  );
}

function segmentsIntersect(
  firstStart: RoutePoint,
  firstEnd: RoutePoint,
  secondStart: RoutePoint,
  secondEnd: RoutePoint,
): boolean {
  const firstSide = cross(firstStart, firstEnd, secondStart);
  const secondSide = cross(firstStart, firstEnd, secondEnd);
  const thirdSide = cross(secondStart, secondEnd, firstStart);
  const fourthSide = cross(secondStart, secondEnd, firstEnd);
  if (
    ((firstSide > 0 && secondSide < 0) || (firstSide < 0 && secondSide > 0))
    && ((thirdSide > 0 && fourthSide < 0) || (thirdSide < 0 && fourthSide > 0))
  ) return true;
  return (
    (Math.abs(firstSide) <= 1e-9 && pointOnSegment(secondStart, firstStart, firstEnd))
    || (Math.abs(secondSide) <= 1e-9 && pointOnSegment(secondEnd, firstStart, firstEnd))
    || (Math.abs(thirdSide) <= 1e-9 && pointOnSegment(firstStart, secondStart, secondEnd))
    || (Math.abs(fourthSide) <= 1e-9 && pointOnSegment(firstEnd, secondStart, secondEnd))
  );
}

function pointInPolygon(point: RoutePoint, polygon: RoutePoint[]): boolean {
  let inside = false;
  let previous = polygon[polygon.length - 1];
  for (const current of polygon) {
    if (pointOnSegment(point, previous, current)) return true;
    const crosses = (current[1] > point[1]) !== (previous[1] > point[1]);
    if (crosses) {
      const intersectionX = (
        (previous[0] - current[0]) * (point[1] - current[1])
        / (previous[1] - current[1])
        + current[0]
      );
      if (point[0] < intersectionX) inside = !inside;
    }
    previous = current;
  }
  return inside;
}

function pointSegmentDistance(point: RoutePoint, start: RoutePoint, end: RoutePoint): number {
  const dx = end[0] - start[0];
  const dy = end[1] - start[1];
  const squared = dx * dx + dy * dy;
  if (squared <= 1e-18) return Math.hypot(point[0] - start[0], point[1] - start[1]);
  const ratio = Math.max(0, Math.min(1, (
    (point[0] - start[0]) * dx + (point[1] - start[1]) * dy
  ) / squared));
  return Math.hypot(
    point[0] - (start[0] + ratio * dx),
    point[1] - (start[1] + ratio * dy),
  );
}

function segmentDistance(
  firstStart: RoutePoint,
  firstEnd: RoutePoint,
  secondStart: RoutePoint,
  secondEnd: RoutePoint,
): number {
  if (segmentsIntersect(firstStart, firstEnd, secondStart, secondEnd)) return 0;
  return Math.min(
    pointSegmentDistance(firstStart, secondStart, secondEnd),
    pointSegmentDistance(firstEnd, secondStart, secondEnd),
    pointSegmentDistance(secondStart, firstStart, firstEnd),
    pointSegmentDistance(secondEnd, firstStart, firstEnd),
  );
}

function segmentConflicts(
  start: RoutePoint,
  end: RoutePoint,
  polygon: RoutePoint[],
  clearanceM: number,
): boolean {
  if (pointInPolygon(start, polygon) || pointInPolygon(end, polygon)) return true;
  let previous = polygon[polygon.length - 1];
  for (const current of polygon) {
    if (segmentDistance(start, end, previous, current) <= clearanceM + 1e-9) return true;
    previous = current;
  }
  return false;
}

export function routeForbiddenConflicts(
  points: RoutePoint[],
  forbiddenTasks: ReviewTask[],
  clearanceM = 0.45,
): RouteConflictSegment[] {
  const conflicts = new Map<number, RouteConflictSegment>();
  if (!Number.isFinite(clearanceM) || clearanceM < 0) return [];
  for (let index = 1; index < points.length; index += 1) {
    const start = points[index - 1];
    const end = points[index];
    for (const task of forbiddenTasks) {
      if (!segmentConflicts(start, end, forbiddenTaskPolygon(task), clearanceM)) continue;
      const existing = conflicts.get(index - 1);
      if (existing) existing.taskIds.push(task.taskId);
      else conflicts.set(index - 1, {
        segmentIndex: index - 1,
        path: [start, end],
        taskIds: [task.taskId],
      });
    }
  }
  return [...conflicts.values()];
}
