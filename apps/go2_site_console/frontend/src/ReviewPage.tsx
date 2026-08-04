import {
  ArrowRight,
  Ban,
  Building2,
  CheckCircle2,
  ChevronDown,
  CircleHelp,
  Clock3,
  MapPin,
  PackageOpen,
  ScanLine,
  ShieldCheck,
  Undo2,
} from "lucide-react";
import { useEffect, useMemo, useRef, useState } from "react";

import { PotreeComparisonViewer, reviewTaskHasVisualComparison } from "./PotreeComparisonViewer";
import { ReviewLocatorMap } from "./ReviewLocatorMap";
import { SiteRuleReviewViewer } from "./SiteRuleReviewViewer";
import { EvidenceComparison, hasDecisionEvidence } from "./EvidenceComparison";
import { locateAlongRoute } from "./reviewLocation";
import type { ReviewTask, SiteSnapshot } from "./types";

interface ReviewPageProps {
  snapshot: SiteSnapshot;
  busy: boolean;
  onDecision: (taskId: string, decision: string, note: string) => Promise<void>;
  onReopen: (taskId: string) => Promise<void>;
  onContinue: () => void;
}

function DemoPointPreview({ task }: { task: ReviewTask }) {
  const dots = useMemo(() => Array.from({ length: 150 }, (_, index) => {
    const angle = index * 2.399963;
    const radius = 18 + (index % 17) * 2.2;
    return {
      x: 50 + Math.cos(angle) * radius + ((index * 7) % 9),
      y: 52 + Math.sin(angle) * radius * 0.55,
      marked: index % 5 === 0 || index % 11 === 0,
    };
  }), [task.taskId]);
  return (
    <div className="demo-point-preview" aria-label="候选区域点云预览">
      <div className="preview-grid" />
      <svg viewBox="0 0 100 100" role="img">
        {dots.map((dot, index) => (
          <circle
            key={index}
            cx={dot.x}
            cy={dot.y}
            r={dot.marked ? 0.8 : 0.48}
            fill={dot.marked ? "#b995ff" : "#829991"}
            opacity={dot.marked ? 0.95 : 0.62}
          />
        ))}
        <rect x="29" y="32" width="43" height="39" rx="2" fill="none" stroke="#c6a7ff" strokeWidth="0.8" strokeDasharray="2 2" />
      </svg>
      <div className="preview-badge"><ScanLine />系统圈出的区域</div>
      <p>演示预览 · 正式地图加载 Potree 分块点云</p>
    </div>
  );
}

export function ReviewPage({ snapshot, busy, onDecision, onReopen, onContinue }: ReviewPageProps) {
  const [note, setNote] = useState("");
  const [pointCloudReady, setPointCloudReady] = useState(false);
  const [siteRuleMapReady, setSiteRuleMapReady] = useState(false);
  const [locationMapReady, setLocationMapReady] = useState(false);
  const decisionPanelRef = useRef<HTMLElement | null>(null);
  const task = snapshot.review.current;
  const summary = snapshot.review.summary;
  const confirmed = summary.decided;

  useEffect(() => {
    setNote("");
    setPointCloudReady(false);
    setSiteRuleMapReady(false);
    setLocationMapReady(snapshot.console.demo);
    // Each task is a new field decision, not a continuation of the previous
    // card.  Keeping the old scroll position can hide the new title/question
    // and makes the operator act without knowing what changed.
    if (decisionPanelRef.current) decisionPanelRef.current.scrollTop = 0;
  }, [snapshot.console.demo, task?.taskId]);

  if (!task) {
    const firstDeferred = snapshot.review.tasks.find((item) => item.state === "deferred");
    if (firstDeferred) {
      return (
        <main className="empty-review unresolved-review">
          <CircleHelp />
          <h1>还有 {summary.deferred} 处需要现场确认</h1>
          <p>系统不会把“看不出来”当成已经完成，也不会要求您猜；到现场或问清物业后再继续。</p>
          <button
            className="primary-action review-next-action"
            disabled={busy}
            onClick={() => onReopen(firstDeferred.taskId)}
          >
            继续确认第一处 <ArrowRight />
          </button>
        </main>
      );
    }
    return (
      <main className="empty-review">
        <CheckCircle2 />
        <h1>{summary.total ? "现场事实已经全部确认" : "当前没有需要您判断的区域"}</h1>
        <p>算法问题会自动处理或进入工程验证，不会转成现场人员的选择题。</p>
        <div className="review-complete-actions">
          {summary.lastDecidedTaskId && (
            <button
              className="secondary-action review-next-action"
              disabled={busy}
              onClick={() => onReopen(summary.lastDecidedTaskId!)}
            >
              <Undo2 />修改最后一条判断
            </button>
          )}
          {snapshot.console.reviewVersionId && (
            <button className="primary-action review-next-action" onClick={onContinue}>
              下一步：确认巡检路线 <ArrowRight />
            </button>
          )}
        </div>
      </main>
    );
  }

  const hasVisualComparison = reviewTaskHasVisualComparison(task, snapshot.console.reviewVersionId);
  const isObjectReview = task.kind === "object_persistence";
  const contractReady = task.decisionReadiness.ready;
  const evidenceReady = isObjectReview
    ? contractReady && (snapshot.console.demo || (
      hasVisualComparison
      && snapshot.console.potreeRuntimeReady
      && pointCloudReady
      && hasDecisionEvidence(task)
    )) && locationMapReady
    : contractReady && (snapshot.console.demo || siteRuleMapReady) && locationMapReady;
  const blockedReason = !locationMapReady
    ? "与当前地图版本绑定的真实场地位置图尚未完整加载"
    : !contractReady
    ? task.decisionReadiness.reason
    : isObjectReview
      ? "真实点云或多次采集对照尚未完整加载"
      : "与当前地图版本绑定的二维现场总览尚未完整加载";
  const operatorGuide = isObjectReview
    ? "不要根据外形猜是什么。只核对紫色框的位置：复查后确认应进入长期定位地图，就选“场地长期结构”；不应进入就选“本次采集才出现”。无法复查就选“我无法确认”。"
    : "这里只确认物业或现场规则，不判断雷达看起来能不能走。绿化带、台阶、危险边缘和物业明确限制的区域选“禁止进入”；普通临时障碍不在这里标，巡检时会自动绕开。";
  const sourceLabel = typeof task.evidence.sourceLabel === "string"
    ? task.evidence.sourceLabel
    : "物业规则或现场人员圈选";
  const routeLocation = locateAlongRoute(
    snapshot.coverage.target.route,
    [task.mapCenter[0], task.mapCenter[1]],
  );
  const phaseNumber = isObjectReview ? 1 : 2;
  const phaseTitle = isObjectReview ? "核对动静几何" : "确认禁入范围";
  const phaseRemaining = summary.pendingByKind[task.kind];

  return (
    <main className="review-layout">
      <section className="review-context">
        <div className="review-progress">
          <span>第 {phaseNumber} 组 · {phaseTitle}</span>
          <div className="review-progress-actions">
            {summary.lastDecidedTaskId && (
              <button disabled={busy} onClick={() => onReopen(summary.lastDecidedTaskId!)}>
                <Undo2 />撤回上一条
              </button>
            )}
            <strong>本组还剩 {phaseRemaining} 处</strong>
          </div>
          <div className="review-progress-track"><i style={{ width: `${summary.total ? confirmed / summary.total * 100 : 0}%` }} /></div>
        </div>
        <div className="review-visual-stack">
          {isObjectReview && snapshot.console.demo ? (
            <DemoPointPreview task={task} />
          ) : isObjectReview ? (
            <PotreeComparisonViewer
              task={task}
              runtimeReady={snapshot.console.potreeRuntimeReady}
              reviewVersionId={snapshot.console.reviewVersionId}
              onReadyChange={setPointCloudReady}
            />
          ) : (
            <SiteRuleReviewViewer
              route={snapshot.coverage.target.route}
              task={task}
              reviewVersionId={snapshot.console.reviewVersionId}
              demo={snapshot.console.demo}
              onReadyChange={setSiteRuleMapReady}
            />
          )}
          <ReviewLocatorMap
            route={snapshot.coverage.target.route}
            task={task}
            reviewVersionId={snapshot.console.reviewVersionId}
            demo={snapshot.console.demo}
            onReadyChange={setLocationMapReady}
          />
        </div>
        <div className="location-card">
          <MapPin />
          <div>
            <span>在现场哪里</span>
            <strong>{routeLocation
              ? `从路线起点往前约 ${Math.round(routeLocation.alongM)} 米处`
              : "请看右上角紫色标记"}</strong>
            <small>{routeLocation
              ? `约在全程 ${Math.round(routeLocation.progress * 100)}% · 紫色框就是本条问题`
              : "紫色框就是本条问题"}</small>
          </div>
        </div>
      </section>

      <section className="review-decision" ref={decisionPanelRef}>
        <span className="kicker">第 {phaseNumber} 组 · {phaseTitle}</span>
        <div className="review-action-cue"><MapPin />先看现场位置图中的紫色高亮，再看证据；看不准就不要猜。</div>
        <h1>{task.question}</h1>
        <p className="review-task-title">系统圈出：{task.title}</p>
        <div className="decision-buttons">
          {task.options.map((option, index) => (
            <button
              key={option.value}
              disabled={busy || !evidenceReady}
              className={option.value === "defer" ? "defer-decision" : ["remove_temporary", "forbid"].includes(option.value) || index === 1 ? "remove-decision" : "keep-decision"}
              onClick={() => onDecision(task.taskId, option.value, note)}
            >
              {option.value === "keep_fixed" ? <Building2 />
                : option.value === "remove_temporary" ? <PackageOpen />
                  : option.value === "allow" ? <ShieldCheck />
                    : option.value === "forbid" ? <Ban />
                      : <Clock3 />}
              <span><strong>{option.label}</strong><small>{option.description}</small></span>
            </button>
          ))}
        </div>
        <div className="fact-mode-banner"><CheckCircle2 />{isObjectReview ? "只记录现场事实" : "只记录现场通行规则"} · 不会立即改地图 · 可撤回</div>
        <details className="review-details">
          <summary>为什么系统会问这一条？<ChevronDown /></summary>
          <div className="evidence-sentence">
            {isObjectReview
              ? `这个位置在 ${String(task.evidence.observableSessionCount ?? task.evidence.totalSessions ?? "多次")} 次采集中确实可见，但只在 ${String(task.evidence.hitSessionCount ?? task.evidence.seenSessions ?? 1)} 次看到该物体。`
              : `这块区域来自“${sourceLabel}”，不是算法根据地形自行猜出的禁入区。`}
          </div>
          <EvidenceComparison task={task} />
        </details>
        <details className="review-details">
          <summary>我应该怎么判断？<ChevronDown /></summary>
          <div className="operator-guide"><span>{operatorGuide}</span></div>
        </details>
        <details className="review-details">
          <summary>添加现场备注（可不填）<ChevronDown /></summary>
          <label className="review-note">
            现场备注（可不填）
            <textarea
              value={note}
              onChange={(event) => setNote(event.target.value)}
              placeholder={isObjectReview ? "例如：复查现场后，该位置已恢复为空" : "例如：物业规定草坪和水池边缘禁止进入"}
            />
          </label>
        </details>
        <p className="decision-safety">
          {evidenceReady
            ? "这里只记录您确认的现场事实，不会立即删除或改动正在使用的地图；选错可以撤回。"
            : `${blockedReason}。所有判断按钮保持锁定。`}
        </p>
      </section>
    </main>
  );
}
