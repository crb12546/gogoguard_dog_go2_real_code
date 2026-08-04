import {
  AlertTriangle,
  ArrowLeft,
  Box,
  Check,
  CheckCircle2,
  ChevronDown,
  Clock3,
  Footprints,
  LoaderCircle,
  MapPinned,
  Pause,
  Play,
  RotateCcw,
  Route,
  ScanLine,
  Square,
} from "lucide-react";
import { useEffect, useState } from "react";

import { CaptureMap } from "./CaptureMap";
import { LivePointCloud3D } from "./LivePointCloud3D";
import { MappingFactoryPanel } from "./MappingFactoryPanel";
import type { SiteSnapshot } from "./types";

interface CapturePageProps {
  snapshot: SiteSnapshot;
  busy: boolean;
  onAction: (path: string, payload?: Record<string, unknown>) => Promise<boolean>;
  onOpenReview: (versionId: string, operator: string) => Promise<void>;
}

const healthLabels: Record<string, string> = {
  lidar: "雷达",
  imu: "惯导",
  timeSync: "时间",
  storage: "存储",
  network: "连接",
};

const healthStateLabels: Record<string, string> = {
  ready: "正常",
  warning: "注意",
  fault: "异常",
  unknown: "等待",
};

export function CapturePage({ snapshot, busy, onAction, onOpenReview }: CapturePageProps) {
  const savedDraft = snapshot.context.captureDraft as Record<string, unknown> | undefined;
  const [showWhy, setShowWhy] = useState(false);
  const [siteId, setSiteId] = useState(
    typeof savedDraft?.siteId === "string" ? savedDraft.siteId : "",
  );
  const [operator, setOperator] = useState(
    typeof savedDraft?.operator === "string" ? savedDraft.operator : "",
  );
  const [targetMode, setTargetMode] = useState<"prepared_route" | "discover_route" | null>(
    snapshot.console.captureSetup.targetMode
      ?? (snapshot.console.captureSetup.preparedRouteReady ? "prepared_route" : null),
  );
  const guidance = snapshot.coverage.guidance;
  const summary = snapshot.coverage.summary;
  const completed = Math.round(summary.completion * 100);
  const isPaused = snapshot.state === "paused";
  const captureBackendFault = snapshot.console.mapping.state.startsWith("mapping_failed");
  const hasFault = captureBackendFault
    || Object.values(snapshot.health).some((value) => value === "fault");
  const lastScanAt = snapshot.coverage.summary.lastScanAt;
  const scanIsFresh = lastScanAt != null && Date.now() / 1000 - lastScanAt <= 3;

  useEffect(() => {
    if (snapshot.state !== "new") return;
    const draft = snapshot.context.captureDraft as Record<string, unknown> | undefined;
    if (typeof draft?.siteId === "string") setSiteId(draft.siteId);
    if (typeof draft?.operator === "string") setOperator(draft.operator);
    setTargetMode(
      snapshot.console.captureSetup.targetMode
        ?? (snapshot.console.captureSetup.preparedRouteReady ? "prepared_route" : null),
    );
  }, [snapshot.sessionId, snapshot.console.captureSetup.preparedRouteReady, snapshot.console.captureSetup.targetMode, snapshot.state]);

  if (snapshot.state === "new") {
    const setup = snapshot.console.captureSetup;
    const formReady = Boolean(targetMode && siteId.trim() && operator.trim());
    const preparationCanBeRequested = ["not_requested", "failed", "expired"].includes(
      setup.preparation.state,
    ) && Boolean(targetMode === "discover_route" || setup.preparedRouteReady);
    const canSubmit = setup.canStart || setup.canPrepare || preparationCanBeRequested;
    const submitLabel = setup.canStart
      ? "开始采集"
      : setup.preparing
        ? "正在连接并检查…"
        : setup.preparation.state === "failed" || setup.preparation.state === "expired"
          ? "重新准备设备"
          : setup.preparationReady
            ? "正在完成自动检查…"
            : "连接机器狗并检查";
    const submit = () => setup.canStart
      ? onAction("/api/v1/session/start", {
          siteId: siteId.trim(),
          operator: operator.trim(),
          targetMode,
        })
      : onAction("/api/v1/session/prepare", {
          siteId: siteId.trim(),
          operator: operator.trim(),
          targetMode,
        });
    const blockedReason = !targetMode
      ? "请选择使用已有路线，或先走出一条新路线"
      : setup.preparation.state === "not_requested"
        ? "连接后系统会逐项确认雷达、惯导、时间、存储和网络"
        : setup.reason;
    return (
      <main className="capture-setup-layout">
        <section className="capture-setup-card">
          <span className="kicker">新建现场采集</span>
          <h1>先确认设备和本次范围</h1>
          <p>系统会自动检查雷达、惯导和存储；您只需要确认现场名称和操作人。</p>
          <div className="setup-checks">
            <div className={setup.deviceReady && setup.preparationReady ? "ready" : setup.preparation.state === "failed" ? "fault" : "waiting"}>
              {setup.deviceReady && setup.preparationReady
                ? <CheckCircle2 />
                : setup.preparation.state === "failed"
                  ? <AlertTriangle />
                  : <LoaderCircle className={setup.preparing || setup.preparationReady ? "spinning" : ""} />}
              <span><strong>机器狗与建图电脑</strong><small>{setup.preparationReady ? snapshot.console.device.message : setup.preparation.message}</small></span>
            </div>
            {setup.preparation.state !== "not_requested" && (
              <div className="setup-health-grid">
                {Object.entries(snapshot.health).map(([key, value]) => (
                  <span key={key} className={value}>
                    <i />{healthLabels[key] ?? key} · {healthStateLabels[value] ?? value}
                  </span>
                ))}
              </div>
            )}
          </div>
          <fieldset className="capture-target-choice">
            <legend>这次从哪里开始</legend>
            <button
              type="button"
              className={targetMode === "prepared_route" ? "selected" : ""}
              disabled={!setup.preparedRouteReady}
              onClick={() => setTargetMode("prepared_route")}
            >
              <Route />
              <span><strong>使用已有巡检路线</strong><small>{setup.preparedRouteReady
                ? `已同步 ${snapshot.coverage.target.route.length} 个路线节点`
                : "当前项目还没有可用路线"}</small></span>
            </button>
            <button
              type="button"
              className={targetMode === "discover_route" ? "selected" : ""}
              onClick={() => setTargetMode("discover_route")}
            >
              <Footprints />
              <span><strong>这是全新场地</strong><small>先完整走一遍未来巡检路线，再按地图补采</small></span>
            </button>
          </fieldset>
          <label>
            现场名称
            <input value={siteId} onChange={(event) => setSiteId(event.target.value)} placeholder="例如：A 园区东侧巡检路线" />
          </label>
          <label>
            操作人
            <input value={operator} onChange={(event) => setOperator(event.target.value)} placeholder="填写您的姓名" />
          </label>
          <button
            className="primary-action setup-start-action"
            disabled={busy || !formReady || !canSubmit || setup.preparing}
            onClick={submit}
          >
            {setup.canStart ? <Play /> : setup.preparing ? <LoaderCircle className="spinning" /> : <ScanLine />}
            {busy ? "正在提交…" : submitLabel}
          </button>
          {!setup.canStart && <div className="setup-blocked-reason"><AlertTriangle />{blockedReason}</div>}
          {setup.canStart && !targetMode && <div className="setup-blocked-reason"><AlertTriangle />请选择使用已有路线，或先走出一条新路线</div>}
          <p className="setup-safety-note">准备设备会安全停止日常巡检，但不会让机器狗行走。15 分钟内未开始，系统会自动恢复。</p>
        </section>
        <section className="capture-setup-map">
          {setup.preparedRouteReady ? <CaptureMap snapshot={snapshot} /> : (
            <div className="setup-map-empty"><MapPinned /><strong>{targetMode === "discover_route" ? "开始后地图会跟着您展开" : "还没有参考路线"}</strong><span>{targetMode === "discover_route" ? "第一遍只记录未来巡检路线，不会提前显示虚假的完成热力图。" : "选择“这是全新场地”，可以直接从现场走出路线。"}</span></div>
          )}
        </section>
      </main>
    );
  }

  if (snapshot.state === "capture_review" || snapshot.state === "ready_to_build") {
    const remaining = summary.missingCells + summary.weakCells + summary.reviewCells;
    const ready = remaining === 0;
    const sealed = snapshot.state === "ready_to_build";
    const reviewReady = snapshot.console.mapping.state === "review_ready";
    const reviewAvailable = snapshot.console.mapping.state === "review_available"
      && typeof snapshot.console.mapping.reviewVersionId === "string";
    const reviewMapExists = reviewReady || reviewAvailable;
    return (
      <main className="capture-review-layout">
        <section className="capture-review-summary">
          <div className={`capture-review-icon ${sealed || ready ? "ready" : "attention"}`}>
            {sealed && reviewMapExists ? <CheckCircle2 /> : sealed ? <Clock3 /> : ready ? <CheckCircle2 /> : <MapPinned />}
          </div>
          <span className="kicker">采集收尾</span>
          <h1>{sealed && reviewMapExists ? "审阅地图已生成" : sealed ? "这批采集已经封存" : ready ? "目标区域已经采够" : "还有区域需要补录"}</h1>
          <p>{sealed
            ? snapshot.console.mapping.message
            : ready
              ? "覆盖、观察方向和固定环境证据均已达到制图要求。确认后本批原始数据不再修改。"
              : `还有 ${remaining} 个小区域没有达到制图要求。系统会继续一次只高亮一段，不需要您自己找。`}</p>
          <div className="capture-review-metrics">
            <div><span>整体完成</span><strong>{completed}%</strong></div>
            <div><span>已经采够</span><strong>{summary.goodCells} 处</strong></div>
            <div><span>需要补录</span><strong>{summary.missingCells + summary.weakCells} 处</strong></div>
            <div><span>等待稳定环境</span><strong>{summary.reviewCells} 处</strong></div>
          </div>
          {!sealed && (
            <div className="capture-review-actions">
              <button className="secondary-action" disabled={busy} onClick={() => onAction("/api/v1/session/resume")}>
                <ArrowLeft />{ready ? "返回再看一遍" : "继续按高亮补录"}
              </button>
              {snapshot.console.demo && !ready && (
                <button className="secondary-action" disabled={busy} onClick={() => onAction("/api/v1/demo/complete-capture")}>
                  <Check />演示：模拟完成剩余补采
                </button>
              )}
              {ready && (
                <button className="primary-action" disabled={busy} onClick={() => onAction("/api/v1/session/ready-to-build")}>
                  <Check />确认完成，开始制图
                </button>
              )}
            </div>
          )}
          {reviewAvailable && (
            <button
              className="primary-action"
              disabled={busy}
              onClick={() => onOpenReview(
                snapshot.console.mapping.reviewVersionId!,
                snapshot.operator,
              )}
            >
              <CheckCircle2 />开始审阅地图
            </button>
          )}
          {sealed && <div className="capture-sealed-note"><CheckCircle2 />原始采集已经只读封存；制图失败也不会丢失这批数据。</div>}
        </section>
        <section className={sealed ? "capture-review-factory" : "capture-review-map"}>
          {sealed ? <MappingFactoryPanel snapshot={snapshot} /> : <CaptureMap snapshot={snapshot} />}
        </section>
      </main>
    );
  }

  return (
    <main className="capture-layout">
      <section className={`action-banner ${hasFault ? "fault" : guidance.level}`}>
        <div className="action-icon">
          {hasFault ? <AlertTriangle /> : isPaused ? <Pause /> : guidance.level === "success" ? <Check /> : <MapPinned />}
        </div>
        <div className="action-copy">
          <span className="kicker">
            {isPaused ? "采集已暂停" : guidance.stage === "trace" ? "第一遍 · 走出参考路线" : guidance.stage === "approach" ? "第一步 · 先到起点" : guidance.stage === "traverse" ? "第二步 · 完成这一段" : "现在做什么"}
          </span>
          <h1>{captureBackendFault
            ? snapshot.console.mapping.message
            : hasFault
              ? "设备异常，请停在原地"
              : isPaused
                ? "采集已暂停，请停在原地"
              : guidance.message}</h1>
          {isPaused && !hasFault && (
            <p className="distance-hint">确认现场可以继续后，点“继续采集”；暂停期间不会把您走过的位置计入本次采集。</p>
          )}
          {!hasFault && !isPaused && guidance.stage === "approach" && guidance.entryDistanceM != null && (
            <p className="distance-hint">距起点约 {guidance.entryDistanceM.toFixed(1)} 米；到达后界面会自动切换为行走指引。</p>
          )}
          {!hasFault && !isPaused && guidance.stage === "trace" && (
            <p className="distance-hint">已经走出约 {(guidance.tracedLengthM ?? 0).toFixed(1)} 米；走完整条未来巡检路线后，点“第一遍走完”。</p>
          )}
          {!isPaused && guidance.reason && (
            <button className="why-button" onClick={() => setShowWhy((value) => !value)}>
              为什么要这样走 <ChevronDown className={showWhy ? "rotated" : ""} />
            </button>
          )}
          {!isPaused && showWhy && <p className="why-detail">{guidance.reason}</p>}
        </div>
        <div className="capture-actions">
          <button
            className="secondary-action"
            disabled={busy || hasFault || !["capturing", "paused"].includes(snapshot.state)}
            onClick={() => onAction(isPaused ? "/api/v1/session/resume" : "/api/v1/session/pause")}
          >
            {isPaused ? <Play /> : <Pause />}{isPaused ? "继续采集" : "暂停采集"}
          </button>
          {guidance.stage === "trace" ? (
            <button
              className="primary-action"
              disabled={busy || hasFault || !guidance.canFinish || !["capturing", "paused"].includes(snapshot.state)}
              onClick={() => onAction("/api/v1/target/discovery/finish")}
            >
              <Check />第一遍走完
            </button>
          ) : (
            <button
              className="primary-action"
              disabled={busy || hasFault || !["capturing", "paused"].includes(snapshot.state)}
              onClick={() => onAction("/api/v1/session/capture-review")}
            >
              <Square />结束并检查
            </button>
          )}
          {snapshot.console.demo && (
            <button className="icon-button" title="重置演示" onClick={() => onAction("/api/v1/demo/reset")}>
              <RotateCcw />
            </button>
          )}
        </div>
      </section>

      <section className="capture-map-card">
        <div className="capture-live-workspace">
          <article className="capture-live-panel capture-plan-panel">
            <header>
              <span><MapPinned /></span>
              <div><strong>二维行走指引</strong><small>只回答：现在应该往哪里走</small></div>
              <i>现场操作</i>
            </header>
            <div className="capture-live-panel-body"><CaptureMap snapshot={snapshot} /></div>
          </article>
          <article className="capture-live-panel capture-cloud-panel">
            <header>
              <span><Box /></span>
              <div><strong>三维实时点云</strong><small>确认雷达确实看到了地面、路沿和周边物体</small></div>
              <i className={snapshot.console.liveCloud.state}>最近一帧</i>
            </header>
            <div className="capture-live-panel-body"><LivePointCloud3D snapshot={snapshot} /></div>
          </article>
        </div>
        <div className="map-status-strip">
          <div className="completion-block">
            <span>{guidance.stage === "trace" ? "参考路线已走出" : "目标区域完成"}</span>
            <strong>{guidance.stage === "trace" ? `${(guidance.tracedLengthM ?? 0).toFixed(1)} 米` : `${completed}%`}</strong>
            <div className="progress-track"><i style={{ width: guidance.stage === "trace" ? "100%" : `${completed}%` }} /></div>
          </div>
          <div className="health-row">
            {Object.entries(snapshot.health).map(([key, value]) => (
              <span key={key} className={`health-pill ${value}`}>
                <i />{healthLabels[key] ?? key} · {healthStateLabels[value] ?? value}
              </span>
            ))}
          </div>
          <div className="speed-block">
            <span>当前速度</span>
            <strong>{scanIsFresh ? summary.lastSpeedMps.toFixed(2) : "--"} <small>m/s</small></strong>
          </div>
        </div>
      </section>
    </main>
  );
}
