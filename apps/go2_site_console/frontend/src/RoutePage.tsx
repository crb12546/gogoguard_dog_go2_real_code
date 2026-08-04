import {
  AlertTriangle,
  CheckCircle2,
  CircleDashed,
  CornerDownLeft,
  LockKeyhole,
  MousePointer2,
  PenLine,
  RotateCcw,
  Save,
  ShieldCheck,
  UploadCloud,
  X,
} from "lucide-react";
import { useEffect, useMemo, useState } from "react";
import type { FeatureCollection } from "@deck.gl-community/editable-layers";

import { RouteEditorMap, type RouteEditMode } from "./RouteEditorMap";
import { routeForbiddenConflicts } from "./routeSafety";
import type { SiteSnapshot } from "./types";

interface RoutePageProps {
  snapshot: SiteSnapshot;
  busy: boolean;
  onReturnToReview: () => void;
  onSave: (points: [number, number][]) => Promise<boolean>;
  onRequestValidation: () => Promise<boolean>;
  onActivate: (versionId: string) => Promise<boolean>;
}

function featureCollection(points: [number, number][]): FeatureCollection {
  return {
    type: "FeatureCollection",
    features: points.length > 1 ? [{
      type: "Feature",
      properties: { role: "patrol-route" },
      geometry: { type: "LineString", coordinates: points },
    }] : [],
  };
}

function routePoints(data: FeatureCollection): [number, number][] {
  const feature = data.features[0];
  if (!feature || feature.geometry.type !== "LineString") return [];
  return feature.geometry.coordinates
    .filter((position) => Number.isFinite(position[0]) && Number.isFinite(position[1]))
    .map((position) => [position[0], position[1]]);
}

function routeLength(points: [number, number][]): number {
  let result = 0;
  for (let index = 1; index < points.length; index += 1) {
    result += Math.hypot(points[index][0] - points[index - 1][0], points[index][1] - points[index - 1][1]);
  }
  return result;
}

export function RoutePage({ snapshot, busy, onReturnToReview, onSave, onRequestValidation, onActivate }: RoutePageProps) {
  const savedPoints = useMemo<[number, number][]>(() => (
    snapshot.console.routeDraft.route?.waypoints.map((point) => [point.x, point.y])
    ?? snapshot.coverage.target.route
  ), [snapshot.console.routeDraft.route, snapshot.coverage.target.route]);
  const sourceKey = `${snapshot.console.reviewVersionId ?? "none"}:${JSON.stringify(savedPoints)}`;
  const [loadedKey, setLoadedKey] = useState(sourceKey);
  const [data, setData] = useState<FeatureCollection>(() => featureCollection(savedPoints));
  const [mode, setMode] = useState<RouteEditMode>("view");
  const [dirty, setDirty] = useState(false);
  const [message, setMessage] = useState<string | null>(null);
  const [overviewReady, setOverviewReady] = useState(snapshot.console.demo);
  const [activationOpen, setActivationOpen] = useState(false);
  const [stationaryConfirmed, setStationaryConfirmed] = useState(false);

  useEffect(() => {
    if (sourceKey === loadedKey || dirty) return;
    setData(featureCollection(savedPoints));
    setLoadedKey(sourceKey);
  }, [dirty, loadedKey, savedPoints, sourceKey]);

  const reviewComplete = snapshot.review.summary.pending === 0 && Boolean(snapshot.console.reviewVersionId);
  const hasDeferredFacts = snapshot.review.summary.deferred > 0;
  const calibrationReady = snapshot.console.releaseCalibration.state === "validated";
  const points = routePoints(data);
  const lengthM = routeLength(points);
  const forbiddenTasks = snapshot.review.tasks.filter(
    (task) => task.kind === "traversability" && task.decision === "forbid",
  );
  const routeConflicts = useMemo(
    () => routeForbiddenConflicts(points, forbiddenTasks),
    [points, forbiddenTasks],
  );
  const canSave = reviewComplete && overviewReady && points.length > 1 && lengthM >= 1 && routeConflicts.length === 0 && !busy;
  const saveNeeded = dirty || !snapshot.console.routeDraft.ready;
  const canRequestValidation = (
    snapshot.console.release.state === "ready_for_validation"
    && snapshot.console.routeDraft.ready
    && !dirty
    && !busy
  );
  const validationPassed = ["validated", "published", "active"].includes(snapshot.console.release.jobState ?? "");
  const validationFailed = snapshot.console.release.lastValidation?.passed === false;
  const validationRunning = !validationFailed && ["prepared", "localization_map_ready"].includes(snapshot.console.release.jobState ?? "");
  const deployment = snapshot.console.release.deployment;
  const deploymentState = deployment?.state ?? "not_requested";
  const activationPending = ["queued", "running"].includes(deploymentState);
  const releaseVersionId = snapshot.console.release.releaseVersionId ?? "";
  const canActivate = (
    snapshot.console.release.jobState === "published"
    && !activationPending
    && deploymentState !== "completed"
    && Boolean(releaseVersionId)
    && !busy
  );
  function replaceWithReference() {
    setData(featureCollection(snapshot.coverage.target.route));
    setMode("modify");
    setDirty(true);
    setMessage("已恢复为采集参考线；您仍可拖动节点调整。 ");
  }

  function resetSaved() {
    setData(featureCollection(savedPoints));
    setMode("view");
    setDirty(false);
    setMessage("已撤销本页尚未保存的修改。 ");
  }

  function startDrawing() {
    setData(featureCollection([]));
    setMode("draw");
    setDirty(true);
    setMessage("从巡检起点开始逐点点击，双击或按 Enter 完成。 ");
  }

  async function save() {
    if (!canSave) return;
    setMessage(null);
    try {
      const saved = await onSave(points);
      if (!saved) return;
      setMode("view");
      setDirty(false);
      setMessage("路线已保存，并已通过禁入区几何检查。 ");
    } catch {
      // The app-level error toast contains the authoritative backend reason.
    }
  }

  async function activateRelease() {
    if (!stationaryConfirmed || !canActivate || !releaseVersionId) return;
    const accepted = await onActivate(releaseVersionId);
    if (accepted) {
      setActivationOpen(false);
      setStationaryConfirmed(false);
    }
  }

  if (!reviewComplete) {
    return (
      <main className="route-locked-page">
        <LockKeyhole />
        <span className="kicker">为了防止把未确认的现场信息带进路线</span>
        <h1>先完成地图审阅，路线才会解锁</h1>
        <p>还剩 {snapshot.review.summary.pending} 条现场事实需要确认。算法问题不会出现在这里。</p>
        <button className="primary-action" onClick={onReturnToReview}>返回地图审阅</button>
      </main>
    );
  }

  return (
    <main className="route-layout">
      <section className="route-map-card">
        <div className="route-toolbar">
          <div>
            <span className="kicker">固定在当前地图版本中的路线</span>
            <h1>确认机器狗应该沿哪里巡检</h1>
          </div>
          <div className="route-tool-actions" role="toolbar" aria-label="路线编辑工具">
            <button className={mode === "view" ? "active" : ""} onClick={() => setMode("view")}>
              <MousePointer2 />查看
            </button>
            <button className={mode === "modify" ? "active" : ""} disabled={!points.length || !overviewReady} onClick={() => setMode("modify")}>
              <PenLine />调整节点
            </button>
            <button className={mode === "draw" ? "active" : ""} disabled={!overviewReady} onClick={startDrawing}>
              <CircleDashed />重新绘制
            </button>
            <button disabled={!overviewReady} onClick={replaceWithReference}><CornerDownLeft />使用采集路线</button>
            <button disabled={!dirty} onClick={resetSaved}><RotateCcw />撤销未保存修改</button>
          </div>
        </div>
        <RouteEditorMap
          data={data}
          mode={mode}
          referenceRoute={snapshot.coverage.target.route}
          forbiddenTasks={forbiddenTasks}
          conflictSegments={routeConflicts}
          reviewVersionId={snapshot.console.reviewVersionId}
          demo={snapshot.console.demo}
          onOverviewReadyChange={setOverviewReady}
          onEdit={(next, editType) => {
            const nextFeatures = editType === "addFeature" && next.features.length > 1
              ? { ...next, features: [next.features[next.features.length - 1]] }
              : next;
            setData(nextFeatures);
            setDirty(true);
            if (editType === "addFeature") {
              setMode("modify");
              setMessage("路线已画完；请检查起点、终点和禁入区。 ");
            }
          }}
        />
        <div className="route-map-footer">
          <div><span>路线长度</span><strong>{lengthM.toFixed(1)} 米</strong></div>
          <div><span>路线节点</span><strong>{points.length} 个</strong></div>
          <div><span>禁入区域</span><strong>{forbiddenTasks.length} 处</strong></div>
          <p className={routeConflicts.length ? "route-conflict-summary" : ""}>{routeConflicts.length
            ? `${routeConflicts.length} 段路线进入禁入区，红色路段必须先调整。`
            : "绕开临时障碍由机器狗巡检时自动完成，不需要在这里预画绕行线。"}</p>
        </div>
      </section>

      <aside className="route-release-panel">
        <span className="kicker">发布前安全闭环</span>
        <h2>保存路线不等于立即启用</h2>
        <p className="release-intro">系统会把路线、现场审阅记录和当前地图锁成同一版本，再进行自动验证。</p>

        <ol className="release-gates">
          <li className={calibrationReady ? "passed" : "current"}>
            {calibrationReady ? <CheckCircle2 /> : <AlertTriangle />}
            <div>
              <strong>{calibrationReady ? "当前机器狗与雷达已核对" : "等待安装标定"}</strong>
              <span>{calibrationReady
                ? `${snapshot.console.releaseCalibration.robotId} / ${snapshot.console.releaseCalibration.sensorId}，地图只会发布给这套硬件`
                : "仍可审阅地图和保存路线；工程人员验证雷达安装角度前，系统不会下发到真机"}</span>
            </div>
          </li>
          <li className={hasDeferredFacts ? "current" : "passed"}>
            {hasDeferredFacts ? <AlertTriangle /> : <CheckCircle2 />}
            <div>
              <strong>{hasDeferredFacts ? "现场事实需要补充证据" : "现场事实已审完"}</strong>
              <span>{hasDeferredFacts
                ? `${snapshot.review.summary.deferred} 处选择了无法确认；可以先画路线，但不能发布地图`
                : `${snapshot.review.summary.total} 条决定均可追溯和撤回`}</span>
            </div>
          </li>
          <li className={snapshot.console.routeDraft.ready && !dirty ? "passed" : "current"}>
            {snapshot.console.routeDraft.ready && !dirty ? <CheckCircle2 /> : <PenLine />}
            <div><strong>路线确认</strong><span>{dirty ? "有尚未保存的修改" : snapshot.console.routeDraft.reason}</span></div>
          </li>
          <li className={validationPassed ? "passed" : validationRunning || validationFailed ? "current" : "waiting"}>
            {validationPassed ? <CheckCircle2 /> : validationFailed ? <AlertTriangle /> : <CircleDashed />}
            <div>
              <strong>定位回放</strong>
              <span>{validationPassed
                ? "不同起点、朝向和持续定位证据已通过"
                : validationFailed
                  ? "本次没有通过；系统会说明需要补采还是工程检查"
                  : "验证不同起点、朝向和长距离持续定位"}</span>
            </div>
          </li>
          <li className={validationPassed ? "passed" : validationRunning || validationFailed ? "current" : "waiting"}>
            {validationPassed ? <CheckCircle2 /> : validationFailed ? <AlertTriangle /> : <ShieldCheck />}
            <div>
              <strong>路线与安全验证</strong>
              <span>{validationPassed ? "路线精度、左右绕障、失效停车和算力预算已通过" : "检查禁入区、可通行余量、绕障与停车门禁"}</span>
            </div>
          </li>
          <li className={snapshot.console.release.jobState === "active" ? "passed" : snapshot.console.release.jobState === "published" ? "current" : "locked"}>
            {snapshot.console.release.jobState === "active" ? <CheckCircle2 /> : <LockKeyhole />}
            <div>
              <strong>激活新地图</strong>
              <span>{snapshot.console.release.jobState === "active"
                ? `已激活版本 ${snapshot.console.release.releaseVersionId ?? ""}，静态零运动检查已通过`
                : deploymentState === "queued" || deploymentState === "running"
                  ? deployment?.message
                  : deploymentState === "failed"
                    ? "本次没有完成；排除问题后需要重新人工确认"
                : snapshot.console.release.jobState === "published"
                  ? "不可变版本已封存，等待受控激活"
                  : "以上全部通过后才允许替换真机版本"}</span>
            </div>
          </li>
        </ol>

        {message && <div className="route-message"><CheckCircle2 />{message}</div>}
        {!snapshot.console.release.ready && snapshot.console.release.state === "needs_more_evidence" && (
          <div className="route-warning"><AlertTriangle />{snapshot.console.release.reason}</div>
        )}
        {snapshot.console.release.state === "calibration_not_ready" && (
          <div className="route-warning"><AlertTriangle />{snapshot.console.release.reason}</div>
        )}
        {validationFailed && (
          <div className="route-warning"><AlertTriangle />{snapshot.console.release.reason}</div>
        )}
        {lengthM > 0 && lengthM < 1 && (
          <div className="route-warning"><AlertTriangle />路线至少需要 1 米。</div>
        )}
        {routeConflicts.length > 0 && (
          <div className="route-warning"><AlertTriangle />路线有 {routeConflicts.length} 段进入现场确认的禁入区。请点“调整节点”，把红色路段移到紫色区域外再保存。</div>
        )}
        {!overviewReady && (
          <div className="route-warning"><AlertTriangle />带坐标现场总览尚未加载完成，路线保存保持锁定。</div>
        )}
        <button className="route-save-action" disabled={!canSave || !saveNeeded} onClick={save}>
          <Save />{busy ? "正在保存…" : routeConflicts.length ? "先调整红色冲突路段" : saveNeeded ? "保存并检查路线" : "路线已保存"}
        </button>
        <button className="route-validation-action" disabled={!canRequestValidation} onClick={() => onRequestValidation()}>
          <ShieldCheck />
          {validationRunning
            ? "系统正在进行工程验证"
            : validationFailed
              ? "工程验证未通过"
            : snapshot.console.release.jobState === "active"
              ? "新地图已经激活"
              : snapshot.console.release.jobState === "published"
                ? "候选版本已封存"
                : validationPassed
                  ? "工程验证已通过"
                  : "提交工程验证"}
        </button>
        <button
          className="route-activation-action"
          disabled={!canActivate}
          onClick={() => {
            setStationaryConfirmed(false);
            setActivationOpen(true);
          }}
        >
          <UploadCloud />
          {snapshot.console.release.jobState === "active"
            ? "当前版本已在真机激活"
            : deploymentState === "queued"
              ? "等待下发到机器狗"
              : deploymentState === "running"
                ? "正在下发并核对"
                : deploymentState === "failed"
                  ? "重新确认下发"
                  : "下发到当前机器狗"}
        </button>
        {deployment && deploymentState !== "not_requested" && (
          <div className={`deployment-state ${deploymentState}`}>
            {deploymentState === "failed" ? <AlertTriangle /> : <CircleDashed />}
            <span>{deployment.message}</span>
          </div>
        )}
        <p className="route-save-note">{snapshot.console.release.reason}。不会要求现场人员判断配准分数或算法参数。</p>
      </aside>

      {activationOpen && (
        <div className="activation-dialog-backdrop" role="presentation">
          <section className="activation-dialog" role="dialog" aria-modal="true" aria-labelledby="activation-title">
            <button className="activation-dialog-close" aria-label="关闭" onClick={() => setActivationOpen(false)}><X /></button>
            <span className="kicker">最后一步 · 现场安全确认</span>
            <h3 id="activation-title">先确认机器狗现在不会移动</h3>
            <p>下发后，定位、路线、避障和安全门会作为同一组重新启动。完成重新定位前，机器狗不会获得运动权限。</p>
            <ul>
              <li>机器狗已停在平坦、安全的区域，周围 1 米内没有人员或易碰物。</li>
              <li>页面显示“狗端已收到并激活”前，不搬动机器狗，也不从 SaaS 开始巡检。</li>
              <li>如果网络中断，系统不会自行反复下发，处理后需要再次确认。</li>
            </ul>
            <div className="activation-binding">
              <span>目标硬件</span>
              <strong>{snapshot.console.releaseCalibration.robotId} / {snapshot.console.releaseCalibration.sensorId}</strong>
              <small>版本 {releaseVersionId.slice(-16)}</small>
            </div>
            <label className="activation-confirm-check">
              <input
                type="checkbox"
                checked={stationaryConfirmed}
                onChange={(event) => setStationaryConfirmed(event.target.checked)}
              />
              <span>我已确认机器狗停在上述安全状态</span>
            </label>
            <div className="activation-dialog-actions">
              <button className="secondary-action" onClick={() => setActivationOpen(false)}>先不下发</button>
              <button className="primary-action" disabled={!stationaryConfirmed || busy} onClick={activateRelease}>
                <UploadCloud />{busy ? "正在提交…" : "确认下发"}
              </button>
            </div>
          </section>
        </div>
      )}
    </main>
  );
}
