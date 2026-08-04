import { CheckCircle2, CircleDashed, Eye, EyeOff } from "lucide-react";

import type { ReviewTask } from "./types";

interface ComparisonRow {
  acquisitionId: string;
  state: "present" | "clear" | "partial";
  observableVoxelCount: number;
  hitVoxelCount: number;
  componentVoxelCount: number;
}

interface AlgorithmContract {
  schema: "go2.dynamic_map_engine_contract.v1";
  id: "dufomap";
  name: "DUFOMap";
  version: "1.1.1";
  sourceUrl: string;
  registrationProvider: "GLIM";
  parameters: {
    mapResolutionM?: number;
    inflateHitsDistanceM?: number;
    inflateUnknownDepth?: number;
  };
}

interface AlgorithmArtifacts {
  cleanMap: { pointCount: number; sha256: string };
  dynamicMap: { pointCount: number; sha256: string };
}

function algorithmContract(task: ReviewTask): AlgorithmContract | null {
  const value = task.evidence.algorithmContract;
  if (!value || typeof value !== "object") return null;
  const contract = value as Record<string, unknown>;
  if (
    contract.schema !== "go2.dynamic_map_engine_contract.v1"
    || contract.id !== "dufomap"
    || contract.name !== "DUFOMap"
    || contract.version !== "1.1.1"
    || contract.registrationProvider !== "GLIM"
    || typeof contract.sourceUrl !== "string"
    || !contract.parameters
    || typeof contract.parameters !== "object"
  ) return null;
  return value as AlgorithmContract;
}

function algorithmArtifacts(task: ReviewTask): AlgorithmArtifacts | null {
  const value = task.evidence.algorithmArtifacts;
  if (!value || typeof value !== "object") return null;
  const records = value as Record<string, unknown>;
  for (const name of ["cleanMap", "dynamicMap"]) {
    const record = records[name];
    if (!record || typeof record !== "object") return null;
    const artifact = record as Record<string, unknown>;
    if (!Number.isSafeInteger(artifact.pointCount) || !/^[0-9a-f]{64}$/.test(String(artifact.sha256 ?? ""))) return null;
  }
  return value as AlgorithmArtifacts;
}

function comparisonRows(task: ReviewTask): ComparisonRow[] {
  const value = task.evidence.acquisitionComparison;
  if (!Array.isArray(value)) return [];
  return value.filter((item): item is ComparisonRow => {
    if (!item || typeof item !== "object") return false;
    const row = item as Record<string, unknown>;
    return (
      typeof row.acquisitionId === "string"
      && ["present", "clear", "partial"].includes(String(row.state))
      && Number.isFinite(row.observableVoxelCount)
      && Number.isFinite(row.hitVoxelCount)
      && Number.isFinite(row.componentVoxelCount)
    );
  });
}

export function hasDecisionEvidence(task: ReviewTask): boolean {
  if (task.kind !== "object_persistence") return true;
  const rows = comparisonRows(task);
  return (
    algorithmContract(task) !== null
    && algorithmArtifacts(task) !== null
    && task.evidence.decisionBasis === "dufomap_static_dynamic_plus_observable_absence"
    && rows.some((row) => row.state === "present")
    && rows.some((row) => row.state === "clear")
  );
}

export function EvidenceComparison({ task }: { task: ReviewTask }) {
  if (task.kind !== "object_persistence") return null;
  const rows = comparisonRows(task);
  const algorithm = algorithmContract(task);
  const artifacts = algorithmArtifacts(task);
  const usable = rows.filter((row) => row.state !== "partial");
  const partialCount = rows.length - usable.length;

  if (!hasDecisionEvidence(task)) {
    return (
      <section className="evidence-comparison blocked" role="alert">
        <CircleDashed />
        <div>
          <strong>多次采集对照还不完整</strong>
          <span>系统不能证明其他采集真的看清了这里。本条不要求您猜，应该先补录。</span>
        </div>
      </section>
    );
  }

  return (
    <>
      <section className="algorithm-contract" aria-label="动态地图算法合同">
        <header><CheckCircle2 /><strong>{algorithm!.name} {algorithm!.version}</strong></header>
        <div className="algorithm-flow">
          <span>GLIM 配准</span><i />
          <span>DUFOMap 区分动静几何</span><i />
          <span>多次采集确认可见空间</span>
        </div>
        <p>
          体素 {String(algorithm!.parameters.mapResolutionM ?? "—")} m ·
          定位误差补偿 {String(algorithm!.parameters.inflateHitsDistanceM ?? "—")} m ·
          未观测扩张 {String(algorithm!.parameters.inflateUnknownDepth ?? "—")} 层
          　<a href={algorithm!.sourceUrl} target="_blank" rel="noreferrer">查看公开算法</a>
        </p>
        {artifacts && (
          <p>本版封存：静态点 {artifacts.cleanMap.pointCount.toLocaleString()} · 动态候选点 {artifacts.dynamicMap.pointCount.toLocaleString()}</p>
        )}
      </section>
      <section className="evidence-comparison" aria-label="多次采集对照证据">
        <header>
          <div><CheckCircle2 /><strong>系统已完成多次采集对照</strong></div>
          <span>这里只说明雷达是否看见，不替您猜测物体类别</span>
        </header>
        <div className="evidence-observations">
          {usable.map((row, index) => (
            <div className={`evidence-observation ${row.state}`} key={row.acquisitionId} title={row.acquisitionId}>
              {row.state === "present" ? <Eye /> : <EyeOff />}
              <span>第 {index + 1} 次</span>
              <strong>{row.state === "present" ? "框内有几何占用" : "这里看清了，且没有占用"}</strong>
            </div>
          ))}
        </div>
        {partialCount > 0 && <p>另有 {partialCount} 次被遮挡或只看见局部，系统没有把它们算作“这里为空”。</p>}
      </section>
    </>
  );
}
