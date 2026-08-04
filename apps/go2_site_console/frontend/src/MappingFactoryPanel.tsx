import {
  AlertTriangle,
  CheckCircle2,
  Clock3,
  ExternalLink,
  FileSearch,
  Image as ImageIcon,
  LoaderCircle,
} from "lucide-react";
import { useEffect, useMemo, useState } from "react";

import type { SiteSnapshot } from "./types";

interface MappingFactoryPanelProps {
  snapshot: SiteSnapshot;
}

const stages = [
  { key: "sealed", label: "原始数据封存", states: ["sealed", "glim_prepared"] },
  { key: "glim", label: "GLIM 构图", states: ["glim_running", "glim_complete", "reference_route_ready", "review_build_ready"] },
  { key: "quality", label: "地图质量检查", states: ["building_review_artifacts"] },
  { key: "comparison", label: "去程 / 回程对照", states: ["review_artifacts_ready", "extracting_stability", "stability_observations_ready"] },
  { key: "review", label: "生成审阅任务", states: ["review_tasks_ready"] },
  { key: "published", label: "封存审阅版本", states: ["review_version_published"] },
];

const imageLabels: Record<string, string> = {
  trajectoryTop: "轨迹叠加",
  topHeight: "顶视高度",
  topDensity: "顶视密度",
  isometricDensity: "三维等距",
  frontDensity: "正视密度",
  sideDensity: "侧视密度",
};

const failureLabels: Record<string, string> = {
  MAP_VERTEX_COUNT_TOO_LOW: "有效地图点数不足",
  MAP_NONFINITE_FRACTION_TOO_HIGH: "点云中异常数值过多",
  MAP_HORIZONTAL_SPAN_TOO_SMALL: "地图覆盖范围过小",
  MAP_OCCUPIED_CELLS_TOO_FEW: "被有效观察的区域太少",
  MAP_MEDIAN_CELL_DENSITY_TOO_LOW: "地图整体过于稀疏",
  MAP_GROUND_TILT_TOO_HIGH: "估计地面倾斜异常",
};

const stageLabels: Record<string, string> = {
  map_build: "制图任务",
  review_export: "地图导出",
  glim_ply_export: "点云导出",
  map_geometry_quality: "几何质量检查",
  stability_observations: "跨遍对照",
  review_tasks: "审阅任务",
  review_version: "版本封存",
};

function formatNumber(value: number | null | undefined, digits = 0) {
  if (typeof value !== "number" || !Number.isFinite(value)) return "--";
  return value.toLocaleString("zh-CN", {
    minimumFractionDigits: digits,
    maximumFractionDigits: digits,
  });
}

function currentStageIndex(jobState: string | undefined) {
  const index = stages.findIndex((stage) => stage.states.includes(jobState ?? ""));
  return index < 0 ? 0 : index;
}

export function MappingFactoryPanel({ snapshot }: MappingFactoryPanelProps) {
  const mapping = snapshot.console.mapping;
  const quality = mapping.quality;
  const imageEntries = useMemo(
    () => Object.entries(quality?.images ?? {}).sort(([left], [right]) => {
      const order = Object.keys(imageLabels);
      return order.indexOf(left) - order.indexOf(right);
    }),
    [quality?.images],
  );
  const preferredImage = imageEntries.find(([name]) => name === "trajectoryTop")?.[0]
    ?? imageEntries.find(([name]) => name === "topHeight")?.[0]
    ?? imageEntries[0]?.[0]
    ?? null;
  const [activeImage, setActiveImage] = useState<string | null>(preferredImage);

  useEffect(() => {
    if (!activeImage || !quality?.images[activeImage]) setActiveImage(preferredImage);
  }, [activeImage, preferredImage, quality?.images]);

  const failed = quality?.state === "failed" || mapping.state.startsWith("mapping_failed");
  const passed = Boolean(quality?.geometryEligible);
  const stageIndex = failed && quality ? 2 : currentStageIndex(mapping.jobState);
  const allComplete = ["review_available", "review_ready"].includes(mapping.state);
  const activeImageUrl = activeImage ? quality?.images[activeImage] : null;
  const density = quality?.metrics.density;
  const ground = quality?.metrics.groundPlaneEstimate;
  const trajectory = quality?.metrics.trajectory;
  const recentEvents = (quality?.events ?? []).slice(-7).reverse();

  return (
    <article className={`mapping-factory-panel ${failed ? "failed" : passed ? "passed" : "running"}`}>
      <header className="factory-header">
        <div className="factory-title">
          <span className="factory-symbol">
            {failed ? <AlertTriangle /> : passed ? <CheckCircle2 /> : <LoaderCircle className="spinning" />}
          </span>
          <div>
            <span className="kicker">地图工厂 · 自动更新</span>
            <h2>{failed ? "这张地图没有通过质量检查" : passed ? "地图几何质量已通过" : "正在云端计算地图"}</h2>
            <p>{failed
              ? "系统已停止发布，但原始数据、报告和诊断图都已保留。"
              : mapping.message}</p>
          </div>
        </div>
        <div className={`factory-state ${failed ? "failed" : passed ? "passed" : "running"}`}>
          <i />{failed ? "已拦截" : passed ? "质量通过" : "计算中"}
        </div>
      </header>

      <ol className="factory-timeline" aria-label="地图生产进度">
        {stages.map((stage, index) => {
          const complete = allComplete || index < stageIndex;
          const active = !complete && index === stageIndex;
          return (
            <li key={stage.key} className={`${complete ? "complete" : ""} ${active ? "active" : ""} ${failed && active ? "failed" : ""}`}>
              <span>{complete ? <CheckCircle2 /> : active ? failed ? <AlertTriangle /> : <Clock3 /> : index + 1}</span>
              <strong>{stage.label}</strong>
            </li>
          );
        })}
      </ol>

      {!quality ? (
        <div className="factory-waiting">
          <LoaderCircle className="spinning" />
          <strong>{mapping.message}</strong>
          <span>页面会自动刷新；您不需要打开终端，也不需要手动导出图片。</span>
        </div>
      ) : (
        <>
          {quality.failureCodes.length > 0 && (
            <div className="factory-failures">
              <AlertTriangle />
              <div>
                <strong>没有发布的原因</strong>
                <span>{quality.failureCodes.map((code) => failureLabels[code] ?? code).join("；")}</span>
              </div>
            </div>
          )}

          <section className="factory-metrics" aria-label="地图质量指标">
            <div><span>地图点数</span><strong>{formatNumber(quality.metrics.declaredVertexCount)}</strong><small>有效结构规模</small></div>
            <div><span>有效覆盖格</span><strong>{formatNumber(density?.occupiedCellCount)}</strong><small>{formatNumber(density?.occupiedAreaM2, 1)} m²</small></div>
            <div><span>中位格密度</span><strong>{formatNumber(density?.pointsPerOccupiedCellP50, 1)}</strong><small>点 / 0.25 m 网格</small></div>
            <div><span>地面倾角</span><strong>{formatNumber(ground?.tiltDeg, 1)}°</strong><small>{ground ? "自动平面估计" : "当前不可观测"}</small></div>
            <div><span>行走轨迹</span><strong>{formatNumber(trajectory?.distanceM, 1)} m</strong><small>{formatNumber(trajectory?.poseCount)} 个位姿</small></div>
          </section>

          <section className="factory-visuals">
            <div className="factory-visual-main">
              {activeImageUrl ? (
                <img src={activeImageUrl} alt={activeImage ? imageLabels[activeImage] ?? "地图诊断图" : "地图诊断图"} />
              ) : (
                <div className="factory-image-empty"><ImageIcon /><span>诊断图片正在生成</span></div>
              )}
              {activeImage && <span>{imageLabels[activeImage] ?? activeImage}</span>}
            </div>
            <div className="factory-image-tabs" aria-label="切换地图诊断视角">
              {imageEntries.map(([name, url]) => (
                <button key={name} className={activeImage === name ? "active" : ""} onClick={() => setActiveImage(name)}>
                  <img src={url} alt="" />
                  <span>{imageLabels[name] ?? name}</span>
                </button>
              ))}
            </div>
          </section>

          <section className="factory-events">
            <header><FileSearch /><strong>最近生产记录</strong><span>只显示安全的阶段摘要</span></header>
            {recentEvents.length ? (
              <ul>{recentEvents.map((event, index) => (
                <li key={`${event.occurredAt ?? 0}-${event.stage}-${index}`}>
                  <i className={event.state} />
                  <span>{stageLabels[event.stage] ?? event.stage}</span>
                  <strong>{event.state === "complete" || event.state === "passed" ? "完成" : event.state === "failed" || event.state === "rejected" ? "未通过" : "处理中"}</strong>
                  <time>{typeof event.occurredAt === "number" ? new Date(event.occurredAt * 1000).toLocaleTimeString("zh-CN", { hour: "2-digit", minute: "2-digit", second: "2-digit" }) : "--"}</time>
                </li>
              ))}</ul>
            ) : <p>质量报告已生成，阶段记录正在同步。</p>}
            <a href={quality.reportUrl} target="_blank" rel="noreferrer"><ExternalLink />打开完整质量报告</a>
          </section>
        </>
      )}
    </article>
  );
}
