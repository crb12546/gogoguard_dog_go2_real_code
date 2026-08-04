import { COORDINATE_SYSTEM, OrthographicView } from "@deck.gl/core";
import { GridCellLayer, PathLayer, PolygonLayer, ScatterplotLayer } from "@deck.gl/layers";
import DeckGL from "@deck.gl/react";
import { useMemo, useState } from "react";

import type { CoverageCell, SiteSnapshot } from "./types";

interface CaptureMapProps {
  snapshot: SiteSnapshot;
}

const GOOD: [number, number, number, number] = [66, 214, 151, 138];
const INCOMPLETE: [number, number, number, number] = [78, 96, 91, 85];

interface DirectionMarker {
  polygon: [number, number][];
}

function arrowData(path: [number, number][], intervalM = 5.5): DirectionMarker[] {
  const arrows: DirectionMarker[] = [];
  let distanceToNext = Math.min(2.7, intervalM / 2);

  for (let index = 0; index + 1 < path.length; index += 1) {
    const start = path[index];
    const end = path[index + 1];
    const dx = end[0] - start[0];
    const dy = end[1] - start[1];
    const length = Math.hypot(dx, dy);
    if (length < 0.01) continue;
    const forward: [number, number] = [dx / length, dy / length];
    const side: [number, number] = [-forward[1], forward[0]];

    while (distanceToNext <= length) {
      const center: [number, number] = [
        start[0] + forward[0] * distanceToNext,
        start[1] + forward[1] * distanceToNext,
      ];
      const tip: [number, number] = [center[0] + forward[0] * 0.85, center[1] + forward[1] * 0.85];
      const base: [number, number] = [center[0] - forward[0] * 0.6, center[1] - forward[1] * 0.6];
      arrows.push({
        polygon: [
          [base[0] + side[0] * 0.62, base[1] + side[1] * 0.62],
          tip,
          [base[0] - side[0] * 0.62, base[1] - side[1] * 0.62],
        ],
      });
      distanceToNext += intervalM;
    }
    distanceToNext -= length;
  }
  return arrows;
}

function robotArrow(pose: [number, number, number] | null): DirectionMarker[] {
  if (!pose) return [];
  const [x, y, yaw] = pose;
  const forward: [number, number] = [Math.cos(yaw), Math.sin(yaw)];
  const side: [number, number] = [-forward[1], forward[0]];
  return [{
    polygon: [
      [x + forward[0] * 1.05, y + forward[1] * 1.05],
      [x - forward[0] * 0.52 + side[0] * 0.48, y - forward[1] * 0.52 + side[1] * 0.48],
      [x - forward[0] * 0.52 - side[0] * 0.48, y - forward[1] * 0.52 - side[1] * 0.48],
    ],
  }];
}

export function CaptureMap({ snapshot }: CaptureMapProps) {
  const [hovered, setHovered] = useState<CoverageCell | null>(null);
  const route = snapshot.coverage.target.route;
  const discoveringRoute = snapshot.coverage.target.type === "route_discovery";
  const guidancePath = snapshot.coverage.guidance.highlightPath ?? [];
  const view = useMemo<{ center: [number, number]; zoom: number }>(() => {
    if (!route.length) return { center: [0, 0], zoom: 3.2 };
    const xs = route.map((point) => point[0]);
    const ys = route.map((point) => point[1]);
    const center: [number, number] = [
      (Math.min(...xs) + Math.max(...xs)) / 2,
      (Math.min(...ys) + Math.max(...ys)) / 2,
    ];
    const span = Math.max(
      Math.max(...xs) - Math.min(...xs),
      Math.max(...ys) - Math.min(...ys),
      5,
    );
    return {
      center,
      // Orthographic zoom may legitimately be negative for a 600m delivery
      // route. Keeping a positive floor would crop long north/south sites.
      zoom: Math.max(-4, Math.min(5.5, Math.log2(245 / span))),
    };
  }, [route]);
  const arrows = useMemo(() => arrowData(guidancePath), [guidancePath]);
  const robotDirection = useMemo(
    () => robotArrow(snapshot.coverage.summary.robotPose),
    [snapshot.coverage.summary.robotPose],
  );
  const resolution = snapshot.coverage.policy.resolutionM;
  const entryPoint = snapshot.coverage.guidance.entryPoint;
  const exitPoint = snapshot.coverage.guidance.exitPoint;
  const layers = [
    new GridCellLayer<CoverageCell>({
      id: "coverage-grid",
      data: discoveringRoute ? [] : snapshot.coverage.cells,
      coordinateSystem: COORDINATE_SYSTEM.CARTESIAN,
      cellSize: resolution,
      coverage: 0.91,
      extruded: false,
      pickable: true,
      autoHighlight: true,
      highlightColor: [255, 255, 255, 95],
      getPosition: (cell) => [cell.center[0] - resolution / 2, cell.center[1] - resolution / 2],
      getFillColor: (cell) => cell.grade === "good" ? GOOD : INCOMPLETE,
      onHover: ({ object }) => setHovered(object ?? null),
    }),
    new PathLayer<{ path: [number, number][] }>({
      id: "target-route",
      data: route.length ? [{ path: route }] : [],
      coordinateSystem: COORDINATE_SYSTEM.CARTESIAN,
      getPath: (item) => item.path,
      getColor: discoveringRoute ? [88, 225, 170, 235] : [205, 224, 217, 120],
      getWidth: discoveringRoute ? 0.95 : 0.55,
      widthUnits: "meters",
      jointRounded: true,
      capRounded: true,
    }),
    new PathLayer<{ path: [number, number][] }>({
      id: "action-highlight",
      data: guidancePath.length > 1 ? [{ path: guidancePath }] : [],
      coordinateSystem: COORDINATE_SYSTEM.CARTESIAN,
      getPath: (item) => item.path,
      getColor: [255, 159, 67, 255],
      getWidth: Math.max(2.5, resolution * 1.8),
      widthUnits: "meters",
      jointRounded: true,
      capRounded: true,
    }),
    new PolygonLayer<DirectionMarker>({
      id: "action-arrows",
      data: arrows,
      coordinateSystem: COORDINATE_SYSTEM.CARTESIAN,
      getPolygon: (item) => item.polygon,
      getFillColor: [255, 255, 255, 245],
      filled: true,
      stroked: false,
    }),
    new ScatterplotLayer<{ position: [number, number]; kind: "entry" | "exit" }>({
      id: "action-endpoints",
      data: entryPoint && exitPoint ? [
        { position: entryPoint, kind: "entry" as const },
        { position: exitPoint, kind: "exit" as const },
      ] : [],
      coordinateSystem: COORDINATE_SYSTEM.CARTESIAN,
      getPosition: (item) => item.position,
      getRadius: (item) => item.kind === "entry" ? 0.82 : 0.68,
      radiusUnits: "meters",
      getFillColor: (item) => item.kind === "entry" ? [7, 20, 18, 210] : [255, 255, 255, 255],
      getLineColor: [255, 255, 255, 255],
      getLineWidth: 3,
      lineWidthUnits: "pixels",
      stroked: true,
    }),
    new ScatterplotLayer<{ position: [number, number] }>({
      id: "robot-halo",
      data: snapshot.coverage.summary.robotPose
        ? [{ position: snapshot.coverage.summary.robotPose.slice(0, 2) as [number, number] }]
        : [],
      coordinateSystem: COORDINATE_SYSTEM.CARTESIAN,
      getPosition: (item) => item.position,
      getRadius: 1.15,
      radiusUnits: "meters",
      getFillColor: [255, 255, 255, 42],
      getLineColor: [255, 255, 255, 230],
      lineWidthUnits: "pixels",
      getLineWidth: 2,
      stroked: true,
    }),
    new PolygonLayer<DirectionMarker>({
      id: "robot-heading",
      data: robotDirection,
      coordinateSystem: COORDINATE_SYSTEM.CARTESIAN,
      getPolygon: (item) => item.polygon,
      getFillColor: [255, 255, 255, 255],
      filled: true,
      stroked: false,
    }),
  ];

  return (
    <div className="map-stage" data-testid="capture-map">
      <DeckGL
        key={discoveringRoute ? `route-discovery-${route.length}` : "coverage-map"}
        views={new OrthographicView({ id: "site-map", controller: true })}
        initialViewState={{ target: [view.center[0], view.center[1], 0], zoom: view.zoom }}
        controller={{ doubleClickZoom: false, dragRotate: false }}
        layers={layers}
      />
      <div className="map-legend" aria-label="地图图例">
        {discoveringRoute ? (
          <>
            <span><i className="legend-good" />已经走出的参考路线</span>
            <span><i className="legend-start" />白色箭头是机器狗和朝向</span>
            <span><i className="legend-pending" />第一遍不判断哪里采够</span>
          </>
        ) : (
          <>
            <span><i className="legend-good" />已完成</span>
            <span><i className="legend-action" />现在走这里</span>
            <span><i className="legend-start" />○ 起点 · ● 终点</span>
            <span><i className="legend-pending" />暂不处理</span>
          </>
        )}
      </div>
      <div className="map-tools-hint">拖动地图 · 滚轮缩放</div>
      {hovered && (
        <div className="map-tooltip">
          <strong>{hovered.grade === "good" ? "这里已经完成" : "这里尚未完成"}</strong>
          <span>{hovered.grade === "good" ? "不需要再走" : "系统会在合适时安排补采"}</span>
        </div>
      )}
    </div>
  );
}
