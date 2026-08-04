import { COORDINATE_SYSTEM, OrthographicView } from "@deck.gl/core";
import { BitmapLayer, PathLayer, PolygonLayer, ScatterplotLayer } from "@deck.gl/layers";
import DeckGL from "@deck.gl/react";
import { MapPinned, ShieldAlert } from "lucide-react";
import { useEffect, useMemo } from "react";

import type { ReviewTask } from "./types";
import { useSiteOverview } from "./useSiteOverview";

interface SiteRuleReviewViewerProps {
  route: [number, number][];
  task: ReviewTask;
  reviewVersionId: string | null;
  demo: boolean;
  onReadyChange: (ready: boolean) => void;
}

interface Region {
  polygon: [number, number][];
}

function evidencePolygon(task: ReviewTask): [number, number][] | null {
  const value = task.evidence.boundaryPolygon;
  if (!Array.isArray(value) || value.length < 3) return null;
  const points: [number, number][] = [];
  for (const position of value) {
    if (
      !Array.isArray(position)
      || position.length < 2
      || !Number.isFinite(position[0])
      || !Number.isFinite(position[1])
    ) return null;
    points.push([Number(position[0]), Number(position[1])]);
  }
  return points;
}

export function SiteRuleReviewViewer({
  route,
  task,
  reviewVersionId,
  demo,
  onReadyChange,
}: SiteRuleReviewViewerProps) {
  const overviewState = useSiteOverview(reviewVersionId, !demo);
  useEffect(() => {
    onReadyChange(demo || overviewState.state === "ready");
  }, [demo, onReadyChange, overviewState.state]);
  const polygon = useMemo<[number, number][]>(() => evidencePolygon(task) ?? [
    [task.bounds.min[0], task.bounds.min[1]],
    [task.bounds.max[0], task.bounds.min[1]],
    [task.bounds.max[0], task.bounds.max[1]],
    [task.bounds.min[0], task.bounds.max[1]],
  ], [task]);
  const region = useMemo<Region>(() => ({ polygon }), [polygon]);
  const view = useMemo(() => {
    // The main view answers "what is this region?".  The separate locator
    // inset answers "where is it in the whole site?".  Fitting the full route
    // here would make a small keepout unreadable on long patrol corridors.
    const xs = polygon.map((point) => point[0]);
    const ys = polygon.map((point) => point[1]);
    const center: [number, number] = [
      (Math.min(...xs) + Math.max(...xs)) / 2,
      (Math.min(...ys) + Math.max(...ys)) / 2,
    ];
    const span = Math.max(Math.max(...xs) - Math.min(...xs), Math.max(...ys) - Math.min(...ys), 4);
    return { center, zoom: Math.max(0.4, Math.min(5.2, Math.log2(170 / span))) };
  }, [polygon]);

  const diagonals = polygon.length === 4 ? [
    { path: [polygon[0], polygon[2]] },
    { path: [polygon[1], polygon[3]] },
  ] : [];
  const sourceLabel = typeof task.evidence.sourceLabel === "string"
    ? task.evidence.sourceLabel
    : "物业规则或现场人员圈选";

  const layers = [
    ...(overviewState.overview ? [new BitmapLayer({
      id: `site-overview-${task.taskId}`,
      image: overviewState.overview.imageUrl,
      bounds: overviewState.overview.bounds,
      coordinateSystem: COORDINATE_SYSTEM.CARTESIAN,
      opacity: 0.72,
      desaturate: 1,
    })] : []),
    new PathLayer<{ path: [number, number][] }>({
      id: `site-rule-route-${task.taskId}`,
      data: route.length > 1 ? [{ path: route }] : [],
      coordinateSystem: COORDINATE_SYSTEM.CARTESIAN,
      getPath: (item) => item.path,
      getColor: [126, 153, 143, 190],
      getWidth: 0.7,
      widthUnits: "meters",
      jointRounded: true,
      capRounded: true,
    }),
    new PolygonLayer<Region>({
      id: `site-rule-area-${task.taskId}`,
      data: [region],
      coordinateSystem: COORDINATE_SYSTEM.CARTESIAN,
      getPolygon: (item) => item.polygon,
      getFillColor: [198, 167, 255, 72],
      getLineColor: [198, 167, 255, 255],
      getLineWidth: 3,
      lineWidthUnits: "pixels",
      filled: true,
      stroked: true,
    }),
    new PathLayer<{ path: [number, number][] }>({
      id: `site-rule-cross-${task.taskId}`,
      data: diagonals,
      coordinateSystem: COORDINATE_SYSTEM.CARTESIAN,
      getPath: (item) => item.path,
      getColor: [198, 167, 255, 210],
      getWidth: 2,
      widthUnits: "pixels",
    }),
    new ScatterplotLayer<{ position: [number, number] }>({
      id: `site-rule-center-${task.taskId}`,
      data: [{ position: [task.mapCenter[0], task.mapCenter[1]] }],
      coordinateSystem: COORDINATE_SYSTEM.CARTESIAN,
      getPosition: (item) => item.position,
      getRadius: 0.55,
      radiusUnits: "meters",
      getFillColor: [255, 255, 255, 255],
      getLineColor: [198, 167, 255, 255],
      getLineWidth: 3,
      lineWidthUnits: "pixels",
      stroked: true,
    }),
  ];

  return (
    <div className="site-rule-review-viewer" aria-label="现场通行规则位置">
      <DeckGL
        key={task.taskId}
        views={new OrthographicView({ id: "site-rule-map", controller: true })}
        initialViewState={{ target: [view.center[0], view.center[1], 0], zoom: view.zoom }}
        controller={{ doubleClickZoom: false, dragRotate: false }}
        layers={layers}
      />
      <div className="site-rule-source"><MapPinned /><span>区域来源</span><strong>{sourceLabel}</strong></div>
      <div className="site-rule-map-badge"><ShieldAlert />紫色区域是待确认的现场规则</div>
      {!demo && overviewState.state !== "ready" && (
        <div className={`site-rule-overview-state ${overviewState.state === "error" ? "error" : ""}`}>
          <strong>{overviewState.state === "error" ? "带坐标现场总览加载失败" : "正在加载带坐标现场总览…"}</strong>
          {overviewState.error && <span>{overviewState.error}</span>}
        </div>
      )}
      {demo && <div className="site-rule-demo-note">演示总览 · 正式审阅必须加载版本化地图底图</div>}
      <div className="map-tools-hint">拖动地图 · 滚轮缩放</div>
    </div>
  );
}
