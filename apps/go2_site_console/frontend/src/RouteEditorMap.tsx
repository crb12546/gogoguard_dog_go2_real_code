import {
  DrawLineStringMode,
  EditableGeoJsonLayer,
  ModifyMode,
  ViewMode,
  type EditAction,
  type FeatureCollection,
} from "@deck.gl-community/editable-layers";
import { COORDINATE_SYSTEM, OrthographicView } from "@deck.gl/core";
import { BitmapLayer, PathLayer, PolygonLayer, ScatterplotLayer } from "@deck.gl/layers";
import DeckGL from "@deck.gl/react";
import { useEffect, useMemo } from "react";

import type { ReviewTask } from "./types";
import { useSiteOverview } from "./useSiteOverview";
import {
  forbiddenTaskPolygon,
  type RouteConflictSegment,
} from "./routeSafety";

export type RouteEditMode = "view" | "modify" | "draw";

interface RouteEditorMapProps {
  data: FeatureCollection;
  mode: RouteEditMode;
  referenceRoute: [number, number][];
  forbiddenTasks: ReviewTask[];
  conflictSegments: RouteConflictSegment[];
  reviewVersionId: string | null;
  demo: boolean;
  onOverviewReadyChange: (ready: boolean) => void;
  onEdit: (data: FeatureCollection, editType: string) => void;
}

interface Region {
  polygon: [number, number][];
  center: [number, number];
}

function allPoints(
  data: FeatureCollection,
  referenceRoute: [number, number][],
  regions: Region[],
): [number, number][] {
  const result = [...referenceRoute];
  for (const feature of data.features) {
    if (feature.geometry.type !== "LineString") continue;
    for (const position of feature.geometry.coordinates) {
      if (Number.isFinite(position[0]) && Number.isFinite(position[1])) {
        result.push([position[0], position[1]]);
      }
    }
  }
  for (const region of regions) result.push(...region.polygon);
  return result.length ? result : [[0, 0]];
}

export function RouteEditorMap({
  data,
  mode,
  referenceRoute,
  forbiddenTasks,
  conflictSegments,
  reviewVersionId,
  demo,
  onOverviewReadyChange,
  onEdit,
}: RouteEditorMapProps) {
  const overviewState = useSiteOverview(reviewVersionId, !demo);
  useEffect(() => {
    onOverviewReadyChange(demo || overviewState.state === "ready");
  }, [demo, onOverviewReadyChange, overviewState.state]);
  const regions = useMemo<Region[]>(() => forbiddenTasks.map((task) => ({
    polygon: forbiddenTaskPolygon(task),
    center: [task.mapCenter[0], task.mapCenter[1]],
  })), [forbiddenTasks]);

  const forbiddenCrosses = useMemo(() => regions.filter((region) => region.polygon.length === 4).flatMap((region, index) => {
    const [minimum, , maximum, upperLeft] = region.polygon;
    return [
      { id: `${index}-a`, path: [minimum, maximum] as [number, number][] },
      { id: `${index}-b`, path: [upperLeft, region.polygon[1]] as [number, number][] },
    ];
  }), [regions]);

  const view = useMemo(() => {
    const points = allPoints(data, referenceRoute, regions);
    const xs = points.map((point) => point[0]);
    const ys = points.map((point) => point[1]);
    const center: [number, number] = [
      (Math.min(...xs) + Math.max(...xs)) / 2,
      (Math.min(...ys) + Math.max(...ys)) / 2,
    ];
    const span = Math.max(Math.max(...xs) - Math.min(...xs), Math.max(...ys) - Math.min(...ys), 4);
    return { center, zoom: Math.max(0.5, Math.min(5.4, Math.log2(230 / span))) };
  }, [data, referenceRoute, regions]);

  const routeCoordinates = data.features[0]?.geometry.type === "LineString"
    ? data.features[0].geometry.coordinates
      .filter((position) => Number.isFinite(position[0]) && Number.isFinite(position[1]))
      .map((position) => [position[0], position[1]] as [number, number])
    : [];
  const endpoints = routeCoordinates.length > 1 ? [
    { position: routeCoordinates[0], kind: "start" as const },
    { position: routeCoordinates[routeCoordinates.length - 1], kind: "end" as const },
  ] : [];
  const modeClass = mode === "modify" ? ModifyMode : mode === "draw" ? DrawLineStringMode : ViewMode;

  const layers = [
    ...(overviewState.overview ? [new BitmapLayer({
      id: `route-site-overview-${reviewVersionId ?? "demo"}`,
      image: overviewState.overview.imageUrl,
      bounds: overviewState.overview.bounds,
      coordinateSystem: COORDINATE_SYSTEM.CARTESIAN,
      opacity: 0.62,
      desaturate: 1,
    })] : []),
    new PathLayer<{ path: [number, number][] }>({
      id: "capture-reference-route",
      data: referenceRoute.length > 1 ? [{ path: referenceRoute }] : [],
      coordinateSystem: COORDINATE_SYSTEM.CARTESIAN,
      getPath: (item) => item.path,
      getColor: [123, 145, 137, 125],
      getWidth: 0.5,
      widthUnits: "meters",
      jointRounded: true,
      capRounded: true,
    }),
    new PolygonLayer<Region>({
      id: "forbidden-review-regions",
      data: regions,
      coordinateSystem: COORDINATE_SYSTEM.CARTESIAN,
      getPolygon: (item) => item.polygon,
      getFillColor: [198, 167, 255, 66],
      getLineColor: [198, 167, 255, 235],
      getLineWidth: 2,
      lineWidthUnits: "pixels",
      filled: true,
      stroked: true,
    }),
    new PathLayer<{ id: string; path: [number, number][] }>({
      id: "forbidden-review-crosses",
      data: forbiddenCrosses,
      coordinateSystem: COORDINATE_SYSTEM.CARTESIAN,
      getPath: (item) => item.path,
      getColor: [198, 167, 255, 220],
      getWidth: 2,
      widthUnits: "pixels",
    }),
    new EditableGeoJsonLayer({
      id: "editable-patrol-route",
      data,
      mode: modeClass,
      selectedFeatureIndexes: data.features.length ? [0] : [],
      coordinateSystem: COORDINATE_SYSTEM.CARTESIAN,
      lineWidthUnits: "meters",
      getLineWidth: 0.72,
      getLineColor: [88, 225, 170, 255],
      getTentativeLineColor: [255, 159, 67, 255],
      getTentativeLineWidth: 0.72,
      getEditHandlePointColor: [255, 255, 255, 255],
      getEditHandlePointOutlineColor: [7, 20, 18, 255],
      editHandlePointRadiusMinPixels: 6,
      editHandlePointRadiusMaxPixels: 9,
      pickingRadius: 12,
      onEdit: (action: EditAction<FeatureCollection>) => onEdit(action.updatedData, action.editType),
    }),
    new PathLayer<RouteConflictSegment>({
      id: "forbidden-route-conflicts",
      data: conflictSegments,
      coordinateSystem: COORDINATE_SYSTEM.CARTESIAN,
      getPath: (item) => item.path,
      getColor: [255, 103, 92, 255],
      getWidth: 1.05,
      widthUnits: "meters",
      jointRounded: true,
      capRounded: true,
    }),
    new ScatterplotLayer<{ position: [number, number]; kind: "start" | "end" }>({
      id: "route-endpoints",
      data: endpoints,
      coordinateSystem: COORDINATE_SYSTEM.CARTESIAN,
      getPosition: (item) => item.position,
      getRadius: 0.72,
      radiusUnits: "meters",
      getFillColor: (item) => item.kind === "start" ? [7, 20, 18, 255] : [255, 255, 255, 255],
      getLineColor: [255, 255, 255, 255],
      getLineWidth: 3,
      lineWidthUnits: "pixels",
      stroked: true,
    }),
  ];

  return (
    <div className="route-map-stage">
      <DeckGL
        key={`${view.center.join(":")}:${view.zoom.toFixed(2)}`}
        views={new OrthographicView({ id: "route-map", controller: true })}
        initialViewState={{ target: [view.center[0], view.center[1], 0], zoom: view.zoom }}
        controller={{ doubleClickZoom: false, dragRotate: false }}
        layers={layers}
      />
      <div className="route-map-legend">
        <span><i className="legend-route" />巡检路线</span>
        <span><i className="legend-reference" />采集参考线</span>
        <span><i className="legend-forbidden" />现场确认的禁入区</span>
        {conflictSegments.length > 0 && <span><i className="legend-conflict" />路线冲突，必须调整</span>}
      </div>
      <div className="map-tools-hint">拖动地图 · 滚轮缩放</div>
      {!demo && overviewState.state !== "ready" && (
        <div className={`route-overview-state ${overviewState.state === "error" ? "error" : ""}`}>
          <strong>{overviewState.state === "error" ? "现场总览加载失败，路线编辑已锁定" : "正在加载带坐标现场总览…"}</strong>
          {overviewState.error && <span>{overviewState.error}</span>}
        </div>
      )}
      {mode === "modify" && <div className="route-map-instruction">拖动白色节点调整 · 点线路可增加节点</div>}
      {mode === "draw" && <div className="route-map-instruction active">沿巡检方向逐点点击 · 双击或按 Enter 完成</div>}
      {conflictSegments.length > 0 && mode === "view" && (
        <div className="route-map-instruction conflict">红色路段进入禁入区，请点“调整节点”移开</div>
      )}
    </div>
  );
}
