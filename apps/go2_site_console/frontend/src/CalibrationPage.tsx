import {
  AlertTriangle,
  Check,
  CheckCircle2,
  Circle,
  Footprints,
  Gauge,
  LoaderCircle,
  MoveRight,
  Radar,
  RotateCcw,
  ShieldCheck,
  Square,
} from "lucide-react";
import { useMemo, useState } from "react";

import type { SiteSnapshot } from "./types";

interface CalibrationPageProps {
  snapshot: SiteSnapshot;
  busy: boolean;
  onAction: (path: string, payload?: Record<string, unknown>) => Promise<boolean>;
  onContinue: () => void;
}

const activeStates = new Set([
  "preflight_requested",
  "preflight_running",
  "arm_requested",
  "countdown",
  "recording",
  "settling",
  "analyzing",
  "cancel_requested",
]);

export function CalibrationPage({ snapshot, busy, onAction, onContinue }: CalibrationPageProps) {
  const calibration = snapshot.console.mountCalibration;
  const [operator, setOperator] = useState(snapshot.operator || "");
  const [standingConfirmed, setStandingConfirmed] = useState(false);
  const [safeConfirmed, setSafeConfirmed] = useState(false);
  const accepted = calibration.acceptedCaptureCount;
  const required = calibration.requiredAcceptedCaptureCount;
  const currentGroup = Math.min(required, accepted + 1);
  const lastRun = calibration.runs.at(-1);
  const lastFailure = lastRun?.assessment?.state === "needs_recapture"
    ? lastRun.assessment.failure?.message
    : undefined;
  const isActive = activeStates.has(calibration.state);
  const countdown = calibration.activeRun?.progress?.countdownRemainingS;
  const elapsed = calibration.activeRun?.progress?.elapsedS ?? calibration.elapsedS ?? 0;
  const nominal = calibration.activeRun?.progress?.nominalDurationS
    ?? calibration.activeRun?.nominalDurationS
    ?? 45;
  const progress = Math.max(0, Math.min(100, (elapsed / nominal) * 100));
  const runSlots = useMemo(() => Array.from({ length: required }, (_, index) => {
    const acceptedRun = calibration.runs.filter(
      (run) => run.assessment?.state === "accepted",
    )[index];
    if (acceptedRun) return { state: "accepted", run: acceptedRun };
    if (index === accepted && isActive) return { state: "active", run: null };
    return { state: "pending", run: null };
  }), [accepted, calibration.runs, isActive, required]);

  if (!calibration.available) {
    return (
      <main className="calibration-layout single">
        <section className="calibration-hero fault">
          <AlertTriangle />
          <span className="kicker">设备标定</span>
          <h1>安装标定后台还没有配置</h1>
          <p>机器狗不会被操作，已有建图和巡检系统保持原状。请由工程人员完成后台部署后再开始。</p>
        </section>
      </main>
    );
  }

  const armReady = calibration.canArm && standingConfirmed && safeConfirmed && operator.trim();
  const startReady = calibration.canStart && Boolean(operator.trim());
  const validated = calibration.state === "validated";
  const awaitingSurvey = calibration.state === "awaiting_translation_survey";
  const preflightPassed = calibration.state === "awaiting_safety_confirmation";
  const recording = calibration.state === "recording";
  const settling = calibration.state === "settling";
  const processing = ["preflight_requested", "preflight_running", "arm_requested", "analyzing", "cancel_requested"].includes(calibration.state);

  return (
    <main className="calibration-layout">
      <section className="calibration-main">
        <header className={`calibration-hero ${validated ? "success" : lastFailure ? "attention" : ""}`}>
          <div className="calibration-hero-icon">{validated ? <CheckCircle2 /> : <Radar />}</div>
          <div>
            <span className="kicker">雷达安装标定</span>
            <h1>{validated ? "这条机器狗的雷达安装关系已经确认" : calibration.message}</h1>
            <p>{validated
              ? "角度、安装位置和独立点云证据已经绑定到这条机器狗和这台雷达。"
              : "运动采集只负责确认雷达朝向；安装高度和前后左右位置会在三组通过后单独重复测量。"}</p>
          </div>
          <div className="calibration-count"><strong>{accepted}</strong><span>/ {required} 组角度通过</span></div>
        </header>

        <div className="calibration-run-strip">
          {runSlots.map((slot, index) => (
            <div key={index} className={`calibration-run ${slot.state}`}>
              <span>{slot.state === "accepted" ? <Check /> : slot.state === "active" ? <LoaderCircle className="spinning" /> : <Circle />}</span>
              <div><small>第 {index + 1} 组</small><strong>{slot.state === "accepted" ? "数据合格" : slot.state === "active" ? "正在进行" : "等待采集"}</strong></div>
              {slot.run?.assessment?.holdout?.rotationP95Deg != null && (
                <i>角度误差 {slot.run.assessment.holdout.rotationP95Deg.toFixed(2)}°</i>
              )}
            </div>
          ))}
        </div>

        {(recording || settling || calibration.state === "countdown") ? (
          <section className={`calibration-motion ${settling ? "settling" : ""}`}>
            {typeof countdown === "number" && calibration.state === "countdown" ? (
              <div className="calibration-countdown"><span>请保持站稳</span><strong>{Math.max(0, Math.ceil(countdown))}</strong><small>倒计时结束后再开始遥控</small></div>
            ) : (
              <>
                <div className="calibration-motion-title">
                  {settling ? <Square /> : <Footprints />}
                  <div><span className="kicker">{settling ? "自动收尾" : `第 ${currentGroup} 组正在录制`}</span><h2>{settling ? "停在原地，保持站稳" : "低速走 2～4 米，途中做左转和右转"}</h2></div>
                </div>
                <div className="motion-path" aria-label="标定动作提示">
                  <span className="dog-start"><Radar /></span>
                  <i className="path-line" />
                  <span className="turn left">左</span>
                  <i className="path-line bend" />
                  <span className="turn right">右</span>
                  <i className="path-line" />
                  <span className="dog-stop"><Square /></span>
                </div>
                <div className="motion-facts">
                  <span><Gauge /><strong>低速平稳</strong><small>不跑、不急转</small></span>
                  <span><MoveRight /><strong>总共 2～4 米</strong><small>不需要原路返回</small></span>
                  <span><RotateCcw /><strong>左右都转</strong><small>幅度不要完全一样</small></span>
                  <span><Square /><strong>走完停住</strong><small>无需点击结束</small></span>
                </div>
                <div className="calibration-progress"><i style={{ width: `${settling ? 100 : progress}%` }} /></div>
              </>
            )}
          </section>
        ) : (
          <section className="calibration-action-card">
            {validated ? (
              <div className="calibration-complete"><ShieldCheck /><h2>可以进入采集与制图</h2><p>系统会在每次建图和巡检前核对机器狗、雷达与标定版本是否一致。</p><button className="primary-action" onClick={onContinue}>继续采集与制图</button></div>
            ) : awaitingSurvey ? (
              <div className="calibration-survey-wait"><CheckCircle2 /><h2>三组角度已经一致</h2><p>接下来页面会引导您从机身髋关节轴中心，重复测量雷达点云原点的前后、左右和高度。不能用走路轨迹猜安装高度。</p><div className="survey-progress"><span>角度采集</span><strong>已完成</strong><span>位置测量</span><strong>{calibration.translationSurvey.observationCount} / {calibration.translationSurvey.requiredObservationCount}</strong></div></div>
            ) : preflightPassed ? (
              <div className="calibration-safety-confirm">
                <ShieldCheck />
                <div><span className="kicker">自动检查已通过</span><h2>确认两件现场事实后开始</h2><p>按钮只会开启被动录制和倒计时，不会让机器狗自行移动。移动仍由您使用遥控器完成。</p></div>
                <label><input type="checkbox" checked={standingConfirmed} onChange={(event) => setStandingConfirmed(event.target.checked)} /><span><strong>机器狗已经站稳</strong><small>四脚着地，未处于趴卧或起身过程</small></span></label>
                <label><input type="checkbox" checked={safeConfirmed} onChange={(event) => setSafeConfirmed(event.target.checked)} /><span><strong>现场安全</strong><small>周围无人、无车辆、无台阶和跌落风险</small></span></label>
                <button className="primary-action" disabled={busy || !armReady} onClick={() => onAction("/api/v1/calibration/arm", { operator: operator.trim(), dogStandingConfirmed: true, siteSafeConfirmed: true })}>{busy ? <LoaderCircle className="spinning" /> : <ShieldCheck />}确认安全，开始倒计时</button>
              </div>
            ) : processing ? (
              <div className="calibration-processing"><LoaderCircle className="spinning" /><h2>{calibration.message}</h2><p>页面会自动更新。不要拔网线，也不需要在对话里报告进度。</p></div>
            ) : (
              <div className="calibration-start">
                {lastFailure && <div className="calibration-recapture"><AlertTriangle /><span><strong>上一组需要重录</strong><small>{lastFailure}</small></span></div>}
                <span className="kicker">准备第 {currentGroup} 组</span>
                <h2>先让机器狗站起来并保持不动</h2>
                <p>点击后系统只检查站立状态、雷达、机身状态和时间同步。检查通过后，页面还会再让您确认一次现场安全。</p>
                <label>操作人<input value={operator} onChange={(event) => setOperator(event.target.value)} placeholder="填写您的姓名" /></label>
                <button className="primary-action" disabled={busy || !startReady} onClick={() => onAction("/api/v1/calibration/start", { operator: operator.trim() })}>{busy ? <LoaderCircle className="spinning" /> : <Radar />}检查并准备第 {currentGroup} 组</button>
              </div>
            )}
          </section>
        )}
      </section>

      <aside className="calibration-side">
        <section><span className="kicker">这次到底在测什么</span><h3>把“斜装角度”变成可验证参数</h3><p>雷达扫描的世界与机身前方相差约 32°。三次不同动作的结果必须互相一致，之后所有点云先统一变换到机身坐标，再建图、定位和避障。</p></section>
        <section className="calibration-boundary"><ShieldCheck /><div><strong>系统不会控制机器狗运动</strong><p>开始、倒计时和自动结束都只管理传感器录制；走、转和停全部由现场人员用遥控器完成。</p></div></section>
        <section className="calibration-log-summary"><span className="kicker">自动保存</span><ul><li>站立和安全检查回执</li><li>机身与雷达的原始轨迹</li><li>每种解算方法的差异</li><li>通过或重录的明确原因</li></ul></section>
        {calibration.canCancel && (
          <button className="calibration-cancel" disabled={busy} onClick={() => onAction("/api/v1/calibration/cancel", { operator: operator.trim() || "现场操作员" })}><Square />取消本组并保持已有数据</button>
        )}
      </aside>
    </main>
  );
}
