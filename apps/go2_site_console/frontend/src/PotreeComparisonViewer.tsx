import { AlertTriangle, Box, Eye, EyeOff, LoaderCircle } from "lucide-react";
import { useEffect, useMemo, useRef, useState } from "react";

import type { ReviewTask } from "./types";

type ComparisonSide = "present" | "clear";

interface ComparisonCloud {
  acquisitionId: string;
  artifact: "potree";
  metadataPath: string;
  metadataSha256: string;
  provenancePath: string;
  provenanceSha256: string;
  sourcePlySha256: string;
  pointCount: number;
}

interface VisualComparison {
  schema: "go2.review_visual_comparison.v1";
  frame: "map";
  cameraContract: "same_task_bounds_v1";
  present: ComparisonCloud;
  clear: ComparisonCloud;
}

interface PotreeComparisonViewerProps {
  task: ReviewTask;
  runtimeReady: boolean;
  reviewVersionId: string | null;
  onReadyChange: (ready: boolean) => void;
}

const SAFE_ID = /^[A-Za-z0-9][A-Za-z0-9._-]{0,127}$/;
const SHA256 = /^[0-9a-f]{64}$/;

function parseCloud(value: unknown, expectedState: ComparisonSide, task: ReviewTask): ComparisonCloud | null {
  if (!value || typeof value !== "object") return null;
  const source = value as Record<string, unknown>;
  const acquisitionId = String(source.acquisitionId ?? "");
  const expectedPath = `comparisons/${acquisitionId}/metadata.json`;
  const rows = Array.isArray(task.evidence.acquisitionComparison)
    ? task.evidence.acquisitionComparison
    : [];
  const matchingRow = rows.find((row) => (
    row
    && typeof row === "object"
    && String((row as Record<string, unknown>).acquisitionId ?? "") === acquisitionId
    && String((row as Record<string, unknown>).state ?? "") === expectedState
  ));
  if (
    !SAFE_ID.test(acquisitionId)
    || source.artifact !== "potree"
    || source.metadataPath !== expectedPath
    || !SHA256.test(String(source.metadataSha256 ?? ""))
    || source.provenancePath !== `comparisons/${acquisitionId}/provenance.json`
    || !SHA256.test(String(source.provenanceSha256 ?? ""))
    || !SHA256.test(String(source.sourcePlySha256 ?? ""))
    || !Number.isSafeInteger(source.pointCount)
    || Number(source.pointCount) < 1
    || !matchingRow
  ) return null;
  return source as unknown as ComparisonCloud;
}

function visualComparison(task: ReviewTask): VisualComparison | null {
  const candidate = task.evidence.visualComparison;
  if (!candidate || typeof candidate !== "object") return null;
  const value = candidate as Record<string, unknown>;
  if (
    value.schema !== "go2.review_visual_comparison.v1"
    || value.frame !== "map"
    || value.cameraContract !== "same_task_bounds_v1"
  ) return null;
  const present = parseCloud(value.present, "present", task);
  const clear = parseCloud(value.clear, "clear", task);
  if (!present || !clear || present.acquisitionId === clear.acquisitionId) return null;
  return { ...value, present, clear } as VisualComparison;
}

export function reviewTaskHasVisualComparison(task: ReviewTask, reviewVersionId: string | null): boolean {
  return Boolean(reviewVersionId && SAFE_ID.test(reviewVersionId) && visualComparison(task));
}

export function PotreeComparisonViewer({
  task,
  runtimeReady,
  reviewVersionId,
  onReadyChange,
}: PotreeComparisonViewerProps) {
  const frameRef = useRef<HTMLIFrameElement>(null);
  const comparison = useMemo(() => visualComparison(task), [task]);
  const [state, setState] = useState<"loading" | "ready" | "error">("loading");
  const [error, setError] = useState("");
  const [selected, setSelected] = useState<ComparisonSide>("present");
  const frameUrl = useMemo(() => {
    if (!comparison || !reviewVersionId || !SAFE_ID.test(reviewVersionId)) return "";
    const artifactRoot = `/api/v1/maps/${encodeURIComponent(reviewVersionId)}/artifacts/potree/`;
    const query = new URLSearchParams({
      presentMetadata: artifactRoot + comparison.present.metadataPath,
      clearMetadata: artifactRoot + comparison.clear.metadataPath,
      presentId: comparison.present.acquisitionId,
      clearId: comparison.clear.acquisitionId,
      taskId: task.taskId,
      min: task.bounds.min.join(","),
      max: task.bounds.max.join(","),
    });
    return `/potree-comparison.html?${query.toString()}`;
  }, [comparison, reviewVersionId, task.bounds.max, task.bounds.min, task.taskId]);

  useEffect(() => {
    setState("loading");
    setError("");
    setSelected("present");
    onReadyChange(false);
  }, [frameUrl, onReadyChange]);

  useEffect(() => {
    function receive(event: MessageEvent) {
      if (event.origin !== window.location.origin || event.source !== frameRef.current?.contentWindow) return;
      const message = event.data as { type?: string; taskId?: string; detail?: string; side?: ComparisonSide };
      if (message.taskId !== task.taskId) return;
      if (message.type === "go2-potree-comparison-ready") {
        setState("ready");
        onReadyChange(true);
      } else if (message.type === "go2-potree-comparison-error") {
        setState("error");
        setError(message.detail || "逐次点云对照加载失败");
        onReadyChange(false);
      } else if (message.type === "go2-potree-comparison-selected" && message.side) {
        setSelected(message.side);
      }
    }
    window.addEventListener("message", receive);
    return () => window.removeEventListener("message", receive);
  }, [onReadyChange, task.taskId]);

  function select(side: ComparisonSide) {
    if (state !== "ready") return;
    setSelected(side);
    frameRef.current?.contentWindow?.postMessage(
      { type: "go2-potree-comparison-select", taskId: task.taskId, side },
      window.location.origin,
    );
  }

  if (!comparison || !reviewVersionId || !SAFE_ID.test(reviewVersionId)) {
    return (
      <div className="review-asset-blocked" role="alert">
        <AlertTriangle />
        <strong>这条任务没有真实的逐次点云对照</strong>
        <span>系统已禁止提交判断；请让制图服务重新生成“有几何占用”和“可见且为空”两份证据。</span>
      </div>
    );
  }

  if (!runtimeReady) {
    return (
      <div className="review-asset-blocked" role="alert">
        <AlertTriangle />
        <strong>三维点云组件尚未安装</strong>
        <span>系统不会用示意图代替逐次真实证据，也不会允许在看不到对照时修改候选地图。</span>
      </div>
    );
  }

  return (
    <div className="potree-review-shell potree-comparison-shell" aria-label="同一视角逐次点云对照">
      <iframe
        ref={frameRef}
        src={frameUrl}
        title={`逐次点云对照 ${task.taskId}`}
        sandbox="allow-scripts allow-same-origin"
      />
      {state === "loading" && (
        <div className="potree-state-overlay"><LoaderCircle className="spinning" /><span>正在加载两次真实采集并对齐视角…</span></div>
      )}
      {state === "error" && (
        <div className="potree-state-overlay error"><AlertTriangle /><strong>逐次点云对照加载失败</strong><span>{error}</span></div>
      )}
      {state === "ready" && (
        <>
          <div className="preview-badge"><Box />紫色框和相机角度在两次采集中完全相同</div>
          <div className="comparison-switch" role="group" aria-label="切换采集证据">
            <button className={selected === "present" ? "active present" : ""} onClick={() => select("present")}>
              <Eye /><span><small>一次采集</small><strong>框内有几何占用</strong></span>
            </button>
            <button className={selected === "clear" ? "active clear" : ""} onClick={() => select("clear")}>
              <EyeOff /><span><small>另一次采集</small><strong>框内可见且为空</strong></span>
            </button>
          </div>
          <div className="potree-controls-hint">可旋转检查 · 切换后保持相同相机</div>
        </>
      )}
    </div>
  );
}
