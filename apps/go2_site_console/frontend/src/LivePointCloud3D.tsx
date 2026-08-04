import { COORDINATE_SYSTEM, OrbitView } from "@deck.gl/core";
import { PathLayer, ScatterplotLayer } from "@deck.gl/layers";
import DeckGL from "@deck.gl/react";
import { AlertTriangle, Box, RotateCcw, ScanLine } from "lucide-react";
import { useMemo, useState } from "react";

import type { SiteSnapshot } from "./types";

interface LivePointCloud3DProps {
  snapshot: SiteSnapshot;
}

interface RenderPoint {
  position: [number, number, number];
  sourceZ: number;
}

function heightColor(z: number, minimum: number, maximum: number): [number, number, number, number] {
  const span = Math.max(0.2, maximum - minimum);
  const ratio = Math.max(0, Math.min(1, (z - minimum) / span));
  if (ratio < 0.12) return [82, 126, 113, 150];
  if (ratio < 0.42) return [78, 224, 170, 220];
  if (ratio < 0.72) return [87, 188, 230, 235];
  return [202, 167, 255, 245];
}

function ageLabel(capturedAt: number | null, state: SiteSnapshot["console"]["liveCloud"]["state"]): string {
  if (state === "demo") return "演示帧";
  if (capturedAt == null) return "等待首帧";
  const seconds = Math.max(0, Date.now() / 1000 - capturedAt);
  if (seconds < 1) return "刚刚刷新";
  if (seconds < 60) return `${Math.round(seconds)} 秒前`;
  return "已停止更新";
}

export function LivePointCloud3D({ snapshot }: LivePointCloud3DProps) {
  const [viewRevision, setViewRevision] = useState(0);
  const cloud = snapshot.console.liveCloud;
  const bounds = cloud.bounds;
  const scene = useMemo(() => {
    if (!bounds || cloud.points.length === 0) return null;
    const centerX = (bounds.min[0] + bounds.max[0]) / 2;
    const centerY = (bounds.min[1] + bounds.max[1]) / 2;
    const horizontalSpan = Math.max(
      bounds.max[0] - bounds.min[0],
      bounds.max[1] - bounds.min[1],
      8,
    );
    const scale = 2 / horizontalSpan;
    // Field operators need to be able to see curb/pole height on a long route.
    // Keep XY true and label the modest display-only height exaggeration.
    const heightExaggeration = Math.max(1, Math.min(2.5, horizontalSpan / 22));
    const normalize = (point: [number, number, number]): [number, number, number] => [
      (point[0] - centerX) * scale,
      (point[1] - centerY) * scale,
      (point[2] - bounds.min[2]) * scale * heightExaggeration,
    ];
    const points: RenderPoint[] = cloud.points.map((point) => ({
      position: normalize(point),
      sourceZ: point[2],
    }));
    const route = snapshot.coverage.target.route.map((point) => (
      normalize([point[0], point[1], bounds.min[2] + 0.025])
    ));
    const guidance = (snapshot.coverage.guidance.highlightPath ?? []).map((point) => (
      normalize([point[0], point[1], bounds.min[2] + 0.045])
    ));
    const pose = snapshot.coverage.summary.robotPose;
    const robot = pose
      ? normalize([pose[0], pose[1], bounds.min[2] + 0.12])
      : null;
    return { points, route, guidance, robot, heightExaggeration };
  }, [bounds, cloud.points, snapshot.coverage.guidance.highlightPath, snapshot.coverage.summary.robotPose, snapshot.coverage.target.route]);

  const hasCloud = scene != null;
  const isHealthy = cloud.state === "ready" || cloud.state === "demo";
  const layers = scene ? [
    new ScatterplotLayer<RenderPoint>({
      id: "live-cloud-points",
      data: scene.points,
      coordinateSystem: COORDINATE_SYSTEM.CARTESIAN,
      getPosition: (point) => point.position,
      getFillColor: (point) => heightColor(point.sourceZ, bounds!.min[2], bounds!.max[2]),
      getRadius: 2.4,
      radiusUnits: "pixels",
      radiusMinPixels: 2,
      stroked: false,
      pickable: false,
    }),
    new PathLayer<{ path: [number, number, number][] }>({
      id: "live-cloud-route",
      data: scene.route.length > 1 ? [{ path: scene.route }] : [],
      coordinateSystem: COORDINATE_SYSTEM.CARTESIAN,
      getPath: (item) => item.path,
      getColor: [193, 222, 211, 155],
      getWidth: 2,
      widthUnits: "pixels",
    }),
    new PathLayer<{ path: [number, number, number][] }>({
      id: "live-cloud-guidance",
      data: scene.guidance.length > 1 ? [{ path: scene.guidance }] : [],
      coordinateSystem: COORDINATE_SYSTEM.CARTESIAN,
      getPath: (item) => item.path,
      getColor: [255, 159, 67, 255],
      getWidth: 6,
      widthUnits: "pixels",
    }),
    new ScatterplotLayer<{ position: [number, number, number] }>({
      id: "live-cloud-robot",
      data: scene.robot ? [{ position: scene.robot }] : [],
      coordinateSystem: COORDINATE_SYSTEM.CARTESIAN,
      getPosition: (item) => item.position,
      getRadius: 7,
      radiusUnits: "pixels",
      getFillColor: [255, 255, 255, 255],
      getLineColor: [7, 20, 18, 255],
      getLineWidth: 2,
      lineWidthUnits: "pixels",
      stroked: true,
    }),
  ] : [];

  return (
    <div className={`live-cloud-stage ${isHealthy ? "healthy" : cloud.state}`} data-testid="live-point-cloud">
      {hasCloud ? (
        <DeckGL
          key={`live-cloud-${viewRevision}`}
          views={new OrbitView({ id: "live-cloud-orbit", orbitAxis: "Z", controller: true })}
          initialViewState={{ target: [0, 0, 0.04], rotationX: 58, rotationOrbit: -28, zoom: 7.2 }}
          controller={{ doubleClickZoom: false }}
          layers={layers}
        />
      ) : (
        <div className="live-cloud-empty">
          <ScanLine />
          <strong>等待三维点云</strong>
          <span>现场连接成功后，这里必须出现道路、路沿和周边物体的真实高度。</span>
        </div>
      )}

      <div className="live-cloud-status">
        <span className={`live-cloud-state ${cloud.state}`}><i />{cloud.message}</span>
        <strong>{ageLabel(cloud.capturedAt, cloud.state)}</strong>
      </div>
      {hasCloud && (
        <>
          <div className="live-cloud-legend" aria-label="三维点云高度图例">
            <span><i className="height-ground" />地面</span>
            <span><i className="height-low" />低矮物体</span>
            <span><i className="height-mid" />中部结构</span>
            <span><i className="height-high" />高处结构</span>
          </div>
          <button className="live-cloud-reset" onClick={() => setViewRevision((value) => value + 1)} title="恢复三维视角">
            <RotateCcw />恢复视角
          </button>
          <div className="live-cloud-metrics">
            <span><small>本帧显示</small><strong>{cloud.sampledPointCount.toLocaleString("zh-CN")} 点</strong></span>
            <span><small>原始点数</small><strong>{cloud.sourcePointCount.toLocaleString("zh-CN")}</strong></span>
            <span><small>真实高度</small><strong>{bounds!.min[2].toFixed(1)}～{bounds!.max[2].toFixed(1)} m</strong></span>
            <span><small>坐标系</small><strong>{cloud.frame}</strong></span>
          </div>
          <div className="live-cloud-hint"><Box />拖动旋转 · 滚轮缩放 · 高度显示 ×{scene.heightExaggeration.toFixed(1)}</div>
        </>
      )}
      {cloud.state === "stale" && (
        <div className="live-cloud-warning"><AlertTriangle />三维画面已经停止更新，先不要继续走；检查点云和网络恢复后再采集。</div>
      )}
    </div>
  );
}
