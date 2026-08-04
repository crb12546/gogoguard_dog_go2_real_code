export type HealthState = "unknown" | "ready" | "warning" | "fault";
export type SessionState = "new" | "capturing" | "paused" | "capture_review" | "ready_to_build";
export type CoverageGrade = "missing" | "weak" | "good" | "review";

export interface CoverageCell {
  key: [number, number];
  center: [number, number];
  grade: CoverageGrade;
  reason: string;
  observationFrames: number;
  pointCount: number;
  rayCount: number;
  passCount: number;
  directionCount: number;
  averageOverlap: number;
  averageInformation: number;
  averageDynamicFraction: number | null;
  reviewLabel: string | null;
  reviewNote: string;
}

export interface CoverageGuidance {
  level: "blocked" | "warning" | "success" | "action";
  stage: "blocked" | "slow" | "complete" | "approach" | "traverse" | "trace";
  code: string;
  message: string;
  reason?: string;
  targetCell?: [number, number];
  targetCenter?: [number, number];
  highlightPath?: [number, number][];
  entryPoint?: [number, number];
  exitPoint?: [number, number];
  recommendedHeadingRad?: number;
  entryDistanceM?: number | null;
  tracedLengthM?: number;
  canFinish?: boolean;
}

export interface ReviewOption {
  value: string;
  label: string;
  description: string;
}

export interface ReviewTask {
  taskId: string;
  kind: "object_persistence" | "traversability";
  title: string;
  question: string;
  mapCenter: [number, number, number];
  bounds: { min: [number, number, number]; max: [number, number, number] };
  evidence: Record<string, unknown>;
  priority: number;
  state: "pending" | "decided" | "deferred";
  options: ReviewOption[];
  decisionReadiness: {
    ready: boolean;
    reason: string;
  };
  decision: string | null;
  note: string;
  decisionHistory: Array<Record<string, unknown>>;
}

export interface MappingQualityDashboard {
  state: "passed" | "warning" | "failed" | string;
  geometryEligible: boolean;
  failureCodes: string[];
  warningCodes: string[];
  policy: Record<string, number>;
  metrics: {
    declaredVertexCount?: number | null;
    finiteFraction?: number | null;
    spanM?: [number, number, number] | number[] | null;
    horizontalSpanM?: number | null;
    density?: {
      gridResolutionM?: number;
      occupiedCellCount?: number;
      occupiedAreaM2?: number;
      pointsPerOccupiedCellP50?: number;
      pointsPerOccupiedCellP95?: number;
    } | null;
    groundPlaneEstimate?: {
      sampleCount?: number;
      tiltDeg?: number;
      residualP95M?: number;
    } | null;
    trajectory?: {
      poseCount?: number;
      durationS?: number;
      distanceM?: number;
    } | null;
  };
  images: Record<string, string>;
  events: Array<{
    occurredAt: number | null;
    stage: string;
    state: string;
    details: Record<string, unknown>;
  }>;
  reportUrl: string;
}

export interface SiteSnapshot {
  schema: string;
  sessionId: string;
  siteId: string;
  operator: string;
  state: SessionState;
  startedAt: number | null;
  updatedAt: number;
  healthUpdatedAt: number | null;
  context: Record<string, unknown>;
  health: Record<string, HealthState>;
  healthReady: boolean;
  console: {
    apiVersion: string;
    demo: boolean;
    product: string;
    mapStoreConfigured: boolean;
    potreeRuntimeReady: boolean;
    reviewVersionId: string | null;
    reviewManifestHash: string | null;
    device: {
      state: "waiting" | "checking" | "ready" | "fault" | "disconnected" | "demo";
      message: string;
      lastHeartbeatAt: number | null;
      lastScanAt: number | null;
    };
    liveCloud: {
      state: "unavailable" | "ready" | "stale" | "demo";
      message: string;
      frame: string | null;
      capturedAt: number | null;
      sourcePointCount: number;
      sampledPointCount: number;
      bounds: {
        min: [number, number, number];
        max: [number, number, number];
      } | null;
      points: [number, number, number][];
    };
    captureSetup: {
      canStart: boolean;
      targetReady: boolean;
      preparedRouteReady: boolean;
      targetMode: "prepared_route" | "discover_route" | null;
      canStartDiscovery: boolean;
      deviceReady: boolean;
      preparationReady: boolean;
      preparing: boolean;
      canPrepare: boolean;
      preparation: {
        state: "not_requested" | "requested" | "entering" | "ready" | "failed" | "expired" | "unavailable";
        message: string;
        requestId: string | null;
        updatedAt?: number;
        supportStage?: string;
      };
      reason: string;
    };
    mapping: {
      state: "not_started" | "awaiting_service" | "review_ready" | string;
      message: string;
      jobState?: string;
      reviewVersionId?: string | null;
      supportId?: string;
      failureStage?: string;
      quality?: MappingQualityDashboard;
    };
    routeDraft: {
      state: "not_created" | "needs_attention" | "ready_for_validation";
      ready: boolean;
      reason: string;
      route: {
        schema: "go2.route.v1";
        routeId: string;
        frame: "map";
        waypoints: Array<{ x: number; y: number; yaw: number }>;
      } | null;
      routeLengthM?: number;
      updatedAt?: number;
      updatedBy?: string;
    };
    releaseCalibration: {
      state: "validated" | "not_configured" | string;
      message?: string;
      robotId?: string;
      sensorId?: string;
      mountCalibrationId?: string;
      sensorInternalCalibrationId?: string;
      coordinateContractId?: string;
      bundleSha256?: string;
    };
    mountCalibration: {
      schema: "go2.mount_calibration_campaign.v1";
      available: boolean;
      state: string;
      message: string;
      campaignId?: string;
      robotId?: string;
      sensorId?: string;
      acceptedCaptureCount: number;
      requiredAcceptedCaptureCount: number;
      canStart: boolean;
      canArm: boolean;
      canCancel: boolean;
      requiresOperatorMotion: boolean;
      safetyStatement?: string;
      elapsedS?: number;
      activeRun: {
        runId: string;
        state: string;
        startedAt?: number;
        nominalDurationS?: number;
        message?: string;
        preflight?: Record<string, unknown>;
        progress?: {
          countdownRemainingS?: number;
          elapsedS?: number;
          nominalDurationS?: number;
        };
      } | null;
      runs: Array<{
        runId: string;
        completedAt?: number;
        assessment?: {
          state: "accepted" | "needs_recapture" | string;
          failure?: { code?: string; message?: string; detail?: string };
          solver?: { methodRotationSpreadDeg?: number };
          holdout?: { rotationP95Deg?: number };
          motion?: { totalTranslationM?: number; totalRotationDeg?: number };
        };
      }>;
      translationSurvey: {
        state: string;
        observationCount: number;
        requiredObservationCount: number;
      };
    };
    release: {
      state:
        | "needs_review_map"
        | "needs_field_review"
        | "needs_more_evidence"
        | "needs_route"
        | "validation_service_unavailable"
        | "calibration_not_ready"
        | "ready_for_validation"
        | "job_prepared"
        | "job_localization_map_ready"
        | "job_validated"
        | "job_published"
        | "job_active"
        | "job_localization_map_failed"
        | "job_validation_failed"
        | string;
      ready: boolean;
      reason: string;
      jobId?: string;
      jobState?: string;
      releaseVersionId?: string | null;
      deployment?: {
        state: "not_requested" | "queued" | "running" | "completed" | "failed" | string;
        message: string;
        requestId?: string;
        requestedAt?: number;
        requestedBy?: string;
        staticCommissioningReceiptHash?: string | null;
      };
      lastValidation?: {
        runId: string;
        completedAt: number;
        passed: boolean;
        datasetHash: string | null;
        failures: Record<string, string[]>;
      } | null;
    };
  };
  coverage: {
    policy: {
      resolutionM: number;
      minimumPasses: number;
      directionBinCount: number;
      minimumOverlap: number;
      minimumInformation: number;
      maximumDynamicFraction: number;
    };
    summary: {
      totalCells: number;
      missingCells: number;
      weakCells: number;
      goodCells: number;
      reviewCells: number;
      completion: number;
      robotPose: [number, number, number] | null;
      lastSpeedMps: number;
      lastScanAt: number | null;
    };
    guidance: CoverageGuidance;
    target: {
      type: "route_corridor" | "route_discovery" | null;
      route: [number, number][];
      marginM: number;
    };
    cells: CoverageCell[];
  };
  review: {
    summary: {
      total: number;
      pending: number;
      decided: number;
      deferred: number;
      pendingByKind: {
        object_persistence: number;
        traversability: number;
      };
      deferredByKind: {
        object_persistence: number;
        traversability: number;
      };
      currentKind: "object_persistence" | "traversability" | null;
      currentTaskId: string | null;
      lastDecidedTaskId: string | null;
    };
    current: ReviewTask | null;
    tasks: ReviewTask[];
  };
}
