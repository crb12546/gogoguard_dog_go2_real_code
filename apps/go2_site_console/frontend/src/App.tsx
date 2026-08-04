import { Activity, Check, Map, Radar, Route, ShieldCheck } from "lucide-react";
import { lazy, Suspense, useCallback, useEffect, useState } from "react";

import { loadStatus, postAction } from "./api";
import { CapturePage } from "./CapturePage";
import { CalibrationPage } from "./CalibrationPage";
import { ReviewPage } from "./ReviewPage";
import type { SiteSnapshot } from "./types";
import "./styles.css";

const RoutePage = lazy(async () => {
  const module = await import("./RoutePage");
  return { default: module.RoutePage };
});

type Page = "calibration" | "capture" | "review" | "route";

export default function App() {
  const [snapshot, setSnapshot] = useState<SiteSnapshot | null>(null);
  const [page, setPage] = useState<Page>("calibration");
  const [connected, setConnected] = useState(false);
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState<string | null>(null);

  useEffect(() => {
    let alive = true;
    const poll = async () => {
      try {
        const next = await loadStatus();
        if (!alive) return;
        setSnapshot(next);
        setConnected(true);
        setError(null);
      } catch (reason) {
        if (!alive) return;
        setConnected(false);
        setError(reason instanceof Error ? reason.message : "无法连接交付服务");
      }
    };
    void poll();
    const timer = window.setInterval(poll, 1000);
    return () => { alive = false; window.clearInterval(timer); };
  }, []);

  const runAction = useCallback(async (path: string, payload: Record<string, unknown> = {}) => {
    setBusy(true);
    try {
      setSnapshot(await postAction(path, payload));
      setError(null);
      return true;
    } catch (reason) {
      setError(reason instanceof Error ? reason.message : "操作失败");
      return false;
    } finally {
      setBusy(false);
    }
  }, []);

  if (!snapshot) {
    return (
      <div className="loading-screen">
        <Activity />
        <h1>正在连接交付服务</h1>
        <p>{error ?? "正在打开本次交付任务…"}</p>
      </div>
    );
  }

  const reviewUnlocked = Boolean(snapshot.console.reviewVersionId)
    && snapshot.state === "ready_to_build";
  const calibrationComplete = snapshot.console.mountCalibration.state === "validated";
  const reviewAnswered = snapshot.review.summary.pending === 0;
  const reviewComplete = reviewUnlocked && reviewAnswered && snapshot.review.summary.deferred === 0;
  const routeUnlocked = reviewUnlocked && reviewAnswered;
  const reviewAttentionCount = snapshot.review.summary.pending + snapshot.review.summary.deferred;
  const workflowSteps: Array<{
    page: Page;
    label: string;
    unlocked: boolean;
    complete: boolean;
    icon: typeof Map;
    blockedReason: string;
  }> = [
    {
      page: "calibration",
      label: "设备标定",
      unlocked: true,
      complete: calibrationComplete,
      icon: Radar,
      blockedReason: "",
    },
    {
      page: "capture",
      label: "采集与制图",
      unlocked: calibrationComplete,
      complete: reviewUnlocked,
      icon: Map,
      blockedReason: "雷达安装标定通过后自动解锁",
    },
    {
      page: "review",
      label: "核对现场事实",
      unlocked: reviewUnlocked,
      complete: reviewComplete,
      icon: ShieldCheck,
      blockedReason: "采集封存并生成审阅地图后自动解锁",
    },
    {
      page: "route",
      label: "路线与发布",
      unlocked: routeUnlocked,
      complete: snapshot.console.release.state === "job_active",
      icon: Route,
      blockedReason: reviewUnlocked ? "现场事实全部核对后自动解锁" : "请先完成采集、制图和现场事实核对",
    },
  ];

  return (
    <div className="app-shell">
      <header className="app-header">
        <div className="brand">
          <div className="brand-mark"><ShieldCheck /></div>
          <div><span>GOGOGUARD</span><strong>Go2 建图交付台</strong></div>
        </div>
        <nav className="workflow-nav" aria-label="本次交付进度">
          {workflowSteps.map((step, index) => {
            const StepIcon = step.icon;
            return (
              <button
                key={step.page}
                className={`${page === step.page ? "active" : ""} ${step.complete ? "complete" : ""}`}
                disabled={!step.unlocked}
                title={step.unlocked ? step.label : step.blockedReason}
                aria-current={page === step.page ? "step" : undefined}
                onClick={() => setPage(step.page)}
              >
                <span className="workflow-step-number">{step.complete ? <Check /> : index + 1}</span>
                <StepIcon />
                <span className="workflow-step-copy">
                  <small>第 {index + 1} 步</small>
                  <strong>{step.label}</strong>
                </span>
                {step.page === "review" && reviewAttentionCount > 0 && step.unlocked && (
                  <i>{reviewAttentionCount}</i>
                )}
              </button>
            );
          })}
        </nav>
        <div className="header-status">
          {snapshot.console.demo && <span className="demo-chip">演示数据</span>}
          <div className={`connection-state ${connected && (["ready", "demo"].includes(snapshot.console.device.state) || snapshot.console.mountCalibration.state !== "unavailable") ? "connected" : "disconnected"}`}>
            <i />{!connected
              ? "交付服务中断"
              : snapshot.console.demo
                ? "演示数据（未连真机）"
                : page === "calibration"
                  ? snapshot.console.mountCalibration.state === "unavailable"
                    ? "标定后台未连接"
                    : "标定后台已连接"
                  : snapshot.console.device.message}
          </div>
          <div className="site-label"><span>当前场地</span><strong>{snapshot.siteId || "尚未选择"}</strong></div>
        </div>
      </header>

      {error && <div className="error-toast"><Activity />{error}</div>}
      {page === "calibration" ? (
        <CalibrationPage
          snapshot={snapshot}
          busy={busy}
          onAction={runAction}
          onContinue={() => setPage("capture")}
        />
      ) : page === "capture" ? (
        <CapturePage
          snapshot={snapshot}
          busy={busy}
          onAction={runAction}
          onOpenReview={async (versionId, operator) => {
            const opened = await runAction("/api/v1/review/open-map", { versionId, operator });
            if (opened) setPage("review");
          }}
        />
      ) : page === "review" ? (
        <ReviewPage
          snapshot={snapshot}
          busy={busy}
          onDecision={async (taskId, decision, note) => {
            await runAction("/api/v1/review/decision", { taskId, decision, note });
          }}
          onReopen={async (taskId) => {
            await runAction("/api/v1/review/reopen", { taskId });
          }}
          onContinue={() => setPage("route")}
        />
      ) : (
        <Suspense fallback={<main className="page-loading"><Activity /><span>正在打开路线地图…</span></main>}>
          <RoutePage
            snapshot={snapshot}
            busy={busy}
            onReturnToReview={() => setPage("review")}
            onSave={(points) => (
              runAction("/api/v1/route/draft", {
                reviewVersionId: snapshot.console.reviewVersionId,
                routeId: "main-route",
                points,
              })
            )}
            onRequestValidation={() => runAction("/api/v1/release/request")}
            onActivate={(versionId) => runAction("/api/v1/release/activate", {
              versionId,
              stationaryConfirmed: true,
            })}
          />
        </Suspense>
      )}
    </div>
  );
}
