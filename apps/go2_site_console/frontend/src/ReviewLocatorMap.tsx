import { COORDINATE_SYSTEM, OrthographicView } from "@deck.gl/core";
import { BitmapLayer, PathLayer, PolygonLayer, ScatterplotLayer } from "@deck.gl/layers";
import DeckGL from "@deck.gl/react";
import { useEffect, useMemo } from "react";

import type { ReviewTask } from "./types";
import { useSiteOverview } from "./useSiteOverview";

interface ReviewLocatorMapProps {
  route: [number, number][];
  task: ReviewTask;
  reviewVersionId: string | null;
  demo: boolean;
  onReadyChange: (ready: boolean) => void;
}

interface AreaPolygon {
  polygon: [number, number][];
}

function taskPolygon(task: ReviewTask): [number, number][] {
  const value = task.evidence.boundaryPolygon;
  if (Array.isArray(value) && value.length >= 3) {
    const parsed: [number, number][] = [];
    for (const position of value) {
      if (
        !Array.isArray(position)
        || position.length < 2
        || !Number.isFinite(position[0])
        || !Number.isFinite(position[1])
      ) break;
      parsed.push([Number(position[0]), Number(position[1])]);
    }
    if (parsed.length === value.length) return parsed;
  }
  return [
    [task.bounds.min[0], task.bounds.min[1]],
    [task.bounds.max[0], task.bounds.min[1]],
    [task.bounds.max[0], task.bounds.max[1]],
    [task.bounds.min[0], task.bounds.max[1]],
  ];
}

export function ReviewLocatorMap({
  route,
  task,
  reviewVersionId,
  demo,
  onReadyChange,
}: ReviewLocatorMapProps) {
  const overviewState = useSiteOverview(reviewVersionId, !demo);
  useEffect(() => {
    onReadyChange(demo || overviewState.state === "ready");
  }, [demo, onReadyChange, overviewState.state]);
  const taskCenter: [number, number] = [task.mapCenter[0], task.mapCenter[1]];
  const box: AreaPolygon = {
    polygon: taskPolygon(task),
  };
  const view = useMemo(() => {
    const points = route.length ? route : box.polygon;
    const xs = points.map((point) => point[0]).concat(taskCenter[0]);
    const ys = points.map((point) => point[1]).concat(taskCenter[1]);
    const center: [number, number] = [
      (Math.min(...xs) + Math.max(...xs)) / 2,
      (Math.min(...ys) + Math.max(...ys)) / 2,
    ];
    const span = Math.max(Math.max(...xs) - Math.min(...xs), Math.max(...ys) - Math.min(...ys), 4);
    return { center, zoom: Math.max(0.4, Math.min(5.2, Math.log2(180 / span))) };
  }, [route, task.taskId]);

  const layers = [
    ...(overviewState.overview ? [new BitmapLayer({
      id: `review-overview-${task.taskId}`,
      image: overviewState.overview.imageUrl,
      bounds: overviewState.overview.bounds,
      coordinateSystem: COORDINATE_SYSTEM.CARTESIAN,
      opacity: 0.74,
      desaturate: 1,
    })] : []),
    new PathLayer<{ path: [number, number][] }>({
      id: `review-route-${task.taskId}`,
      data: route.length > 1 ? [{ path: route }] : [],
      coordinateSystem: COORDINATE_SYSTEM.CARTESIAN,
      getPath: (item) => item.path,
      getColor: [126, 153, 143, 165],
      getWidth: 0.8,
      widthUnits: "meters",
      jointRounded: true,
      capRounded: true,
    }),
    new PolygonLayer<AreaPolygon>({
      id: `review-area-${task.taskId}`,
      data: [box],
      coordinateSystem: COORDINATE_SYSTEM.CARTESIAN,
      getPolygon: (item) => item.polygon,
      getFillColor: [198, 167, 255, 75],
      getLineColor: [198, 167, 255, 255],
      getLineWidth: 2,
      lineWidthUnits: "pixels",
      filled: true,
      stroked: true,
    }),
    new ScatterplotLayer<{ position: [number, number] }>({
      id: `review-center-halo-${task.taskId}`,
      data: [{ position: taskCenter }],
      coordinateSystem: COORDINATE_SYSTEM.CARTESIAN,
      getPosition: (item) => item.position,
      getRadius: 1.15,
      radiusUnits: "meters",
      getFillColor: [198, 167, 255, 55],
      getLineColor: [255, 255, 255, 255],
      getLineWidth: 2,
      lineWidthUnits: "pixels",
      stroked: true,
    }),
    new ScatterplotLayer<{ position: [number, number] }>({
      id: `review-center-${task.taskId}`,
      data: [{ position: taskCenter }],
      coordinateSystem: COORDINATE_SYSTEM.CARTESIAN,
      getPosition: (item) => item.position,
      getRadius: 0.48,
      radiusUnits: "meters",
      getFillColor: [198, 167, 255, 255],
      getLineColor: [255, 255, 255, 255],
      getLineWidth: 2,
      lineWidthUnits: "pixels",
      stroked: true,
    }),
  ];

  return (
    <aside className="review-locator-map" aria-label="本条任务在全局路线中的位置">
      <div className="review-locator-title"><strong>现场位置</strong><span>紫色是本条任务</span></div>
      <DeckGL
        key={task.taskId}
        views={new OrthographicView({ id: "review-location", controller: false })}
        initialViewState={{ target: [view.center[0], view.center[1], 0], zoom: view.zoom }}
        controller={false}
        layers={layers}
      />
      {!demo && overviewState.state !== "ready" && (
        <div className={`review-locator-state ${overviewState.state === "error" ? "error" : ""}`}>
          <strong>{overviewState.state === "error" ? "场地位置图加载失败" : "正在加载真实场地位置图…"}</strong>
        </div>
      )}
    </aside>
  );
}
