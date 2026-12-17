import type {
  ActionDeleteResponse,
  ActionListResponse,
  ActionSaveRequest,
  ActionSaveResponse,
  DiagnosticsSnapshot,
  LeaseAcquireResponse,
  LeaseHeartbeatResponse,
  LeaseState,
  ModelsResponse,
  ModelTransmissionsResponse,
  MotionBvhUploadRequest,
  MotionBvhUploadResponse,
  MotionJobConvertRequest,
  MotionJobCreateRequest,
  MotionJobResponse,
  MotionLibraryResponse,
  MotionLibraryRetryRequest,
  MotionSourcesResponse,
  MotionSourcesStatusRequest,
  MotionSourcesStatusResponse,
  MotionTrajectoryResponse,
  MotorSpecsResponse,
  NeckConfigResponse,
  NeckJointTargetRequest,
  NeckPublishResponse,
  NeckServiceRequest,
  NeckStateResponse,
  NeckStatusResponse,
  PlaybackActionsResponse,
  PlaybackCancelResponse,
  PlaybackReturnToZeroRequest,
  PlaybackStartRequest,
  PlaybackStartResponse,
  PlaybackStatusResponse,
  PublishAck,
  RuntimeConfig,
  ServiceCallResponse,
  StopResponse,
  VdmocapImportRequest,
  VdmocapImportResponse,
  VdmocapLiveRequest,
} from "./bff";

function resolveClientId(): string {
  // 每次页面加载生成独立标识，避免浏览器「复制标签页」克隆 sessionStorage 导致多标签 client_id 碰撞。
  const rnd = typeof globalThis.crypto?.randomUUID === "function"
    ? globalThis.crypto.randomUUID().replace(/-/g, "").slice(0, 12)
    : `${Math.random().toString(16).slice(2, 10)}${Date.now().toString(16).slice(-4)}`;
  return `web-${rnd}`;
}

export interface BffSocketCallbacks {
  onConnect?: (hello: { client_id: string; lease: LeaseState }) => void;
  onDisconnect?: (reason: string) => void;
  onLease?: (lease: LeaseState) => void;
  onLeaseLost?: () => void;
  onRtt?: (rttMs: number) => void;
  onTelemetry?: (channel: string, data: unknown, meta: Record<string, unknown>) => void;
  onError?: (detail: { code?: string; message: string }) => void;
}

export class BffHttpError extends Error {
  readonly status: number;
  readonly payload: any;

  constructor(message: string, status: number, payload: any) {
    super(message);
    this.name = "BffHttpError";
    this.status = status;
    this.payload = payload;
  }
}

function extractErrorMessage(payload: any, status: number): string {
  const detail = payload?.detail;
  if (typeof detail === "string" && detail) return detail;
  if (detail && typeof detail === "object") {
    if (typeof detail.error === "string" && detail.error) return detail.error;
    if (typeof detail.message === "string" && detail.message) return detail.message;
  }
  if (typeof payload?.error === "string" && payload.error) return payload.error;
  return `HTTP ${status}`;
}

function resolveStampNs(payload: {
  stamp_ns?: number | null;
  header?: { stamp?: { sec?: number; nanosec?: number } };
}): number | null {
  if (typeof payload.stamp_ns === "number" && Number.isFinite(payload.stamp_ns) && payload.stamp_ns > 0) {
    return Math.round(payload.stamp_ns);
  }
  const stamp = payload.header?.stamp;
  if (!stamp) return null;
  const ns = Math.round(Number(stamp.sec || 0) * 1_000_000_000 + Number(stamp.nanosec || 0));
  return Number.isFinite(ns) && ns > 0 ? ns : null;
}

function resolveFrameId(payload: {
  frame_id?: string;
  header?: { frame_id?: string };
}): string {
  return String(payload.frame_id ?? payload.header?.frame_id ?? "");
}

export class BffClient {
  clientId: string;
  private token: string | null = null;
  private neckStopEpoch = 0;
  private neckBootId = "";
  private ws: WebSocket | null = null;
  private manualClose = false;
  private backoffMs = 1000;
  private reconnectTimer: ReturnType<typeof setTimeout> | null = null;
  private heartbeatTimer: ReturnType<typeof setInterval> | null = null;
  private heartbeatWorker: Worker | null = null;
  private heartbeatWorkerUrl: string | null = null;
  private tokenGeneration = 0;
  private hbSeq = 0;
  private pendingHb = new Map<number, { gen: number; hadToken: boolean }>();
  private desiredChannels = new Set<string>(["lease:state"]);
  private activeChannels = new Set<string>();
  private callbacks: BffSocketCallbacks = {};

  constructor(clientId?: string) {
    this.clientId = clientId || resolveClientId();
  }

  getToken(): string | null {
    return this.token;
  }

  setToken(token: string | null): void {
    if (this.token !== token) {
      this.tokenGeneration += 1;
    }
    this.token = token;
  }

  isConnected(): boolean {
    return this.ws !== null && this.ws.readyState === WebSocket.OPEN;
  }

  private headers(includeJson = true): Record<string, string> {
    const out: Record<string, string> = { "X-Client-Id": this.clientId };
    if (includeJson) out["Content-Type"] = "application/json";
    if (this.token) out["X-Lease-Token"] = this.token;
    return out;
  }

  private async requestRaw(
    url: string,
    init: RequestInit = {},
    timeoutMs = 10000,
  ): Promise<{ response: Response; text: string }> {
    const controller = new AbortController();
    const outerSignal = init.signal;
    const onOuterAbort = () => controller.abort();
    if (outerSignal) {
      if (outerSignal.aborted) controller.abort();
      else outerSignal.addEventListener("abort", onOuterAbort, { once: true });
    }
    const timer = setTimeout(() => controller.abort(), timeoutMs);
    try {
      const hasBody = init.body !== undefined;
      const response = await fetch(url, {
        ...init,
        signal: controller.signal,
        headers: {
          ...this.headers(hasBody),
          ...(init.headers as Record<string, string> | undefined),
        },
      });
      const text = typeof response.text === "function"
        ? await response.text()
        : typeof response.json === "function"
          ? JSON.stringify(await response.json())
          : "";
      return { response, text };
    } finally {
      clearTimeout(timer);
      outerSignal?.removeEventListener("abort", onOuterAbort);
    }
  }

  private async requestJson<T>(
    url: string,
    init: RequestInit = {},
    timeoutMs = 10000,
  ): Promise<T> {
    const { response, text } = await this.requestRaw(url, init, timeoutMs);
    let payload: any = null;
    if (text) {
      try {
        payload = JSON.parse(text);
      } catch {
        payload = { error: text };
      }
    }
    if (!response.ok) {
      throw new BffHttpError(
        extractErrorMessage(payload, response.status),
        response.status,
        payload,
      );
    }
    return payload as T;
  }

  getRuntime(signal?: AbortSignal): Promise<RuntimeConfig> {
    return this.requestJson<RuntimeConfig>("/api/runtime", { cache: "no-store", signal });
  }

  getModels(signal?: AbortSignal): Promise<ModelsResponse> {
    return this.requestJson<ModelsResponse>("/api/models", { cache: "no-store", signal });
  }

  getMotorSpecs(signal?: AbortSignal): Promise<MotorSpecsResponse> {
    return this.requestJson<MotorSpecsResponse>("/api/motor-specs", { signal });
  }

  getModelTransmissions(model: string, signal?: AbortSignal): Promise<ModelTransmissionsResponse> {
    return this.requestJson<ModelTransmissionsResponse>(
      `/api/model-transmissions?model=${encodeURIComponent(model)}`,
      { cache: "no-store", signal },
    );
  }

  getNeckConfig(model: string, signal?: AbortSignal): Promise<NeckConfigResponse> {
    return this.requestJson<NeckConfigResponse>(
      `/api/neck/config?model=${encodeURIComponent(model)}`,
      { cache: "no-store", signal },
    );
  }

  getNeckState(signal?: AbortSignal): Promise<NeckStateResponse> {
    return this.requestJson<NeckStateResponse>("/api/neck/state", { cache: "no-store", signal });
  }

  getNeckStatus(signal?: AbortSignal): Promise<NeckStatusResponse> {
    return this.requestJson<NeckStatusResponse>("/api/neck/status", { cache: "no-store", signal });
  }

  publishNeckJointTarget(
    body: NeckJointTargetRequest,
    signal?: AbortSignal,
  ): Promise<NeckPublishResponse> {
    return this.requestJson<NeckPublishResponse>("/api/neck/joint-target", {
      method: "POST",
      cache: "no-store",
      body: JSON.stringify({
        names: body.names,
        positions: body.positions,
        frame_id: body.frame_id || "",
      }),
      signal,
    });
  }

  publishNeckStop(signal?: AbortSignal): Promise<NeckPublishResponse> {
    return this.requestJson<NeckPublishResponse>("/api/neck/stop", {
      method: "POST",
      cache: "no-store",
      body: JSON.stringify({}),
      signal,
    });
  }

  centerNeckRaw(signal?: AbortSignal): Promise<NeckPublishResponse> {
    return this.requestJson<NeckPublishResponse>("/api/neck/center-raw", {
      method: "POST",
      cache: "no-store",
      body: JSON.stringify({}),
      signal,
    });
  }

  callNeckService(body: NeckServiceRequest, signal?: AbortSignal): Promise<ServiceCallResponse> {
    const timeoutMs = Math.max(8000, Math.round(((body.timeout_s ?? 8) + 2) * 1000));
    return this.requestJson<ServiceCallResponse>(
      "/api/neck/service",
      {
        method: "POST",
        cache: "no-store",
        body: JSON.stringify(body),
        signal,
      },
      timeoutMs,
    );
  }

  listActions(signal?: AbortSignal): Promise<ActionListResponse> {
    return this.requestJson<ActionListResponse>("/api/actions", { cache: "no-store", signal });
  }

  readAction(name: string, signal?: AbortSignal): Promise<any> {
    return this.requestJson<any>(
      `/api/actions/${encodeURIComponent(name)}`,
      { cache: "no-store", signal },
    );
  }

  async readActionText(name: string, signal?: AbortSignal): Promise<string> {
    const { response, text } = await this.requestRaw(
      `/api/actions/${encodeURIComponent(name)}`,
      { cache: "no-store", signal },
    );
    if (!response.ok) {
      let payload: any = null;
      try {
        payload = text ? JSON.parse(text) : null;
      } catch {
        payload = { error: text };
      }
      throw new BffHttpError(
        extractErrorMessage(payload, response.status),
        response.status,
        payload,
      );
    }
    return text;
  }

  saveAction(payload: ActionSaveRequest, signal?: AbortSignal): Promise<ActionSaveResponse> {
    return this.requestJson<ActionSaveResponse>("/api/actions", {
      method: "POST",
      body: JSON.stringify(payload),
      signal,
    });
  }

  deleteAction(name: string, signal?: AbortSignal): Promise<ActionDeleteResponse> {
    return this.requestJson<ActionDeleteResponse>(
      `/api/actions/${encodeURIComponent(name)}`,
      { method: "DELETE", cache: "no-store", signal },
    );
  }

  getMotionSources(signal?: AbortSignal): Promise<MotionSourcesResponse> {
    return this.requestJson<MotionSourcesResponse>("/api/motion/sources", { cache: "no-store", signal });
  }

  getMotionLibrary(model = "", signal?: AbortSignal, timeoutMs = 15000): Promise<MotionLibraryResponse> {
    const query = model ? `?model=${encodeURIComponent(model)}` : "";
    return this.requestJson<MotionLibraryResponse>(
      `/api/motion/library${query}`,
      { cache: "no-store", signal },
      timeoutMs,
    );
  }

  uploadBvhAction(
    payload: MotionBvhUploadRequest,
    signal?: AbortSignal,
    timeoutMs = 30000,
  ): Promise<MotionBvhUploadResponse> {
    return this.requestJson<MotionBvhUploadResponse>(
      "/api/motion/library/upload",
      {
        method: "POST",
        cache: "no-store",
        body: JSON.stringify(payload),
        signal,
      },
      timeoutMs,
    );
  }

  retryMotionLibrary(
    payload: MotionLibraryRetryRequest = {},
    signal?: AbortSignal,
    timeoutMs = 15000,
  ): Promise<MotionLibraryResponse> {
    return this.requestJson<MotionLibraryResponse>(
      "/api/motion/library/retry",
      {
        method: "POST",
        cache: "no-store",
        body: JSON.stringify(payload),
        signal,
      },
      timeoutMs,
    );
  }

  getMotionSourcesStatus(
    payload: MotionSourcesStatusRequest,
    signal?: AbortSignal,
    timeoutMs = 15000,
  ): Promise<MotionSourcesStatusResponse> {
    return this.requestJson<MotionSourcesStatusResponse>(
      "/api/motion/sources/status",
      {
        method: "POST",
        cache: "no-store",
        body: JSON.stringify(payload),
        signal,
      },
      timeoutMs,
    );
  }

  createMotionJob(
    payload: MotionJobCreateRequest,
    signal?: AbortSignal,
    timeoutMs = 30000,
  ): Promise<MotionJobResponse> {
    return this.requestJson<MotionJobResponse>(
      "/api/motion/jobs",
      {
        method: "POST",
        cache: "no-store",
        body: JSON.stringify(payload),
        signal,
      },
      timeoutMs,
    );
  }

  convertMotionJob(
    jobId: string,
    payload: MotionJobConvertRequest,
    signal?: AbortSignal,
    timeoutMs = 15000,
  ): Promise<MotionJobResponse> {
    return this.requestJson<MotionJobResponse>(
      `/api/motion/jobs/${encodeURIComponent(jobId)}/convert`,
      {
        method: "POST",
        cache: "no-store",
        body: JSON.stringify(payload),
        signal,
      },
      timeoutMs,
    );
  }

  getMotionJob(
    jobId: string,
    signal?: AbortSignal,
    timeoutMs = 15000,
  ): Promise<MotionJobResponse> {
    return this.requestJson<MotionJobResponse>(
      `/api/motion/jobs/${encodeURIComponent(jobId)}`,
      { cache: "no-store", signal },
      timeoutMs,
    );
  }

  getMotionTrajectory(
    jobId: string,
    signal?: AbortSignal,
    timeoutMs = 15000,
  ): Promise<MotionTrajectoryResponse> {
    return this.requestJson<MotionTrajectoryResponse>(
      `/api/motion/jobs/${encodeURIComponent(jobId)}/trajectory`,
      { cache: "no-store", signal },
      timeoutMs,
    );
  }

  getMotionArtifact(
    jobId: string,
    artifact: string,
    signal?: AbortSignal,
    timeoutMs = 15000,
  ): Promise<any> {
    return this.requestJson<any>(
      `/api/motion/jobs/${encodeURIComponent(jobId)}/${encodeURIComponent(artifact)}`,
      { cache: "no-store", signal },
      timeoutMs,
    );
  }

  importVdmocap(
    payload: VdmocapImportRequest,
    signal?: AbortSignal,
    timeoutMs = 30000,
  ): Promise<VdmocapImportResponse> {
    return this.requestJson<VdmocapImportResponse>(
      "/api/motion/imports/vdmocap",
      {
        method: "POST",
        cache: "no-store",
        body: JSON.stringify(payload),
        signal,
      },
      timeoutMs,
    );
  }

  openLiveVdmocapStream(
    payload: VdmocapLiveRequest,
    signal?: AbortSignal,
  ): Promise<Response> {
    return fetch("/api/motion/live/vdmocap", {
      method: "POST",
      signal,
      headers: this.headers(true),
      body: JSON.stringify(payload),
    });
  }

  requestApi<T = any>(
    path: string,
    body?: unknown,
    options: { signal?: AbortSignal; timeoutMs?: number } = {},
  ): Promise<T> {
    return this.requestJson<T>(
      path,
      {
        signal: options.signal,
        ...(body === undefined
          ? {}
          : { method: "POST", body: JSON.stringify(body) }),
      },
      options.timeoutMs ?? 15000,
    );
  }

  getLease(): Promise<LeaseState> {
    return this.requestJson<LeaseState>("/api/control/lease");
  }

  async acquireLease(opts: { force?: boolean; pin?: string | null; label?: string } = {}): Promise<LeaseAcquireResponse> {
    const res = await this.requestJson<LeaseAcquireResponse>("/api/control/lease/acquire", {
      method: "POST",
      body: JSON.stringify({
        client_id: this.clientId,
        label: opts.label || this.clientId,
        force: Boolean(opts.force),
        pin: opts.pin ?? null,
      }),
    });
    this.setToken(res.token);
    return res;
  }

  async releaseLease(): Promise<LeaseState> {
    if (!this.token) {
      return this.getLease();
    }
    const res = await this.requestJson<LeaseState>("/api/control/lease/release", {
      method: "POST",
      body: JSON.stringify({
        client_id: this.clientId,
        token: this.token,
      }),
    });
    this.setToken(null);
    return res;
  }

  heartbeatLease(): Promise<LeaseHeartbeatResponse> {
    if (!this.token) {
      return Promise.reject(new Error("未持有控制权，无法续约"));
    }
    return this.requestJson<LeaseHeartbeatResponse>("/api/control/lease/heartbeat", {
      method: "POST",
      body: JSON.stringify({
        client_id: this.clientId,
        token: this.token,
      }),
    });
  }

  startPlayback(
    body: PlaybackStartRequest,
    signal?: AbortSignal,
  ): Promise<PlaybackStartResponse> {
    return this.requestJson<PlaybackStartResponse>(
      "/api/playback/start",
      { method: "POST", body: JSON.stringify(body), signal },
      12000,
    );
  }

  returnToZeroPlayback(
    body: PlaybackReturnToZeroRequest,
    signal?: AbortSignal,
  ): Promise<PlaybackStartResponse> {
    return this.requestJson<PlaybackStartResponse>(
      "/api/playback/return-to-zero",
      { method: "POST", body: JSON.stringify(body), signal },
      12000,
    );
  }

  returnToStandardPlayback(
    body: PlaybackReturnToZeroRequest,
    signal?: AbortSignal,
  ): Promise<PlaybackStartResponse> {
    return this.requestJson<PlaybackStartResponse>(
      "/api/playback/return-to-standard",
      { method: "POST", body: JSON.stringify(body), signal },
      12000,
    );
  }

  cancelPlayback(
    body: { run_id?: string; reason?: string } = {},
  ): Promise<PlaybackCancelResponse> {
    return this.requestJson<PlaybackCancelResponse>(
      "/api/playback/cancel",
      {
        method: "POST",
        body: JSON.stringify({
          run_id: body.run_id ?? "",
          reason: body.reason ?? "operator_cancel",
        }),
      },
      5000,
    );
  }

  getPlaybackStatus(signal?: AbortSignal): Promise<PlaybackStatusResponse> {
    return this.requestJson<PlaybackStatusResponse>("/api/playback/status", {
      cache: "no-store",
      signal,
    });
  }

  listPlaybackActions(model = "", signal?: AbortSignal): Promise<PlaybackActionsResponse> {
    const query = model ? `?model=${encodeURIComponent(model)}` : "";
    return this.requestJson<PlaybackActionsResponse>(`/api/playback/actions${query}`, {
      cache: "no-store",
      signal,
    });
  }

  triggerStop(reason = "operator_stop"): Promise<StopResponse> {
    return this.requestJson<StopResponse>("/api/control/stop", {
      method: "POST",
      body: JSON.stringify({
        client_id: this.clientId,
        reason,
      }),
    });
  }

  publishJointTarget(
    topic: "/control/joint_target" | "/robot_sim/joint_position_target",
    payload: {
      names: string[];
      positions: number[];
      velocities?: number[];
      efforts?: number[];
      stamp_ns?: number | null;
      frame_id?: string;
    },
  ): Promise<PublishAck> {
    const path = topic === "/robot_sim/joint_position_target"
      ? "/api/sim/joint-target"
      : "/api/control/joint-target";
    return this.requestJson<PublishAck>(path, {
      method: "POST",
      body: JSON.stringify({
        ...payload,
        frame_id: payload.frame_id || "",
      }),
    });
  }

  publishTrajectory(payload: {
    joint_names: string[];
    points: {
      positions: number[];
      velocities?: number[];
      accelerations?: number[];
      effort?: number[];
      time_from_start?: { sec?: number; nanosec?: number };
      time_from_start_ms?: number;
      time_from_start_ns?: number;
    }[];
    stamp_ns?: number | null;
    frame_id?: string;
    header?: {
      stamp?: { sec?: number; nanosec?: number };
      frame_id?: string;
    };
  }): Promise<PublishAck> {
    const points = (payload.points || []).map((pt) => {
      const ns = typeof pt.time_from_start_ns === "number"
        ? Math.max(0, Math.round(pt.time_from_start_ns))
        : typeof pt.time_from_start_ms === "number"
          ? Math.max(0, Math.round(pt.time_from_start_ms) * 1_000_000)
          : Math.max(0, Math.round(
            (Number(pt.time_from_start?.sec || 0) * 1_000_000_000)
            + Number(pt.time_from_start?.nanosec || 0),
          ));
      const ms = Math.round(ns / 1e6);
      return {
        positions: pt.positions || [],
        velocities: pt.velocities || [],
        accelerations: pt.accelerations || [],
        effort: pt.effort || [],
        time_from_start_ms: ms,
        time_from_start_ns: ns,
      };
    });
    return this.requestJson<PublishAck>("/api/control/trajectory", {
      method: "POST",
      body: JSON.stringify({
        joint_names: payload.joint_names || [],
        points,
        stamp_ns: resolveStampNs(payload),
        frame_id: resolveFrameId(payload),
      }),
    });
  }

  async callDomainService(
    serviceName: string,
    request: Record<string, any>,
    timeoutMs = 8000,
  ): Promise<Record<string, any>> {
    const post = (url: string, body: unknown) =>
      this.requestJson<ServiceCallResponse>(
        url,
        { method: "POST", body: JSON.stringify(body) },
        timeoutMs,
      ).then((r) => r.result);

    switch (serviceName) {
      case "/motor/get_device_info": {
        const motorId = Number(request?.motor_id ?? 0);
        const res = await this.requestJson<ServiceCallResponse>(
          `/api/motor/device-info?motor_id=${encodeURIComponent(String(motorId))}`,
          {},
          timeoutMs,
        );
        return res.result;
      }
      case "/motor/submit_policy": {
        const sec = Number(request?.header?.stamp?.sec || 0);
        const nsec = Number(request?.header?.stamp?.nanosec || 0);
        const sourceTimeNs = (sec * 1_000_000_000) + nsec;
        const body: Record<string, any> = {
          session_id: Number(request?.session_id || 0),
          source_time_ns: sourceTimeNs,
          targets: request?.targets || [],
        };
        if (request?.update_only === true) {
          body.update_only = true;
          if (Number.isInteger(request?.expected_stop_generation)) {
            body.expected_stop_generation = request.expected_stop_generation;
          }
          if (Number.isInteger(request?.expected_stop_policy_id)) {
            body.expected_stop_policy_id = request.expected_stop_policy_id;
          }
        }
        return post("/api/motor/policy", body);
      }
      case "/motor/execute_config":
        return post("/api/motor/config", {
          request: request?.request || {},
          timeout_ms: Number(request?.timeout_ms ?? timeoutMs),
          model: typeof request?.model === "string" ? request.model : "",
        });
      case "/bench/options":
        return (await this.requestJson<ServiceCallResponse>("/api/bench/options", {}, timeoutMs)).result;
      case "/bench/agent_status":
        return (await this.requestJson<ServiceCallResponse>("/api/bench/agent-status", {}, timeoutMs)).result;
      case "/bench/get_unit_log":
        return post("/api/bench/unit-log", {
          unit: String(request?.unit_name ?? request?.unit ?? ""),
          lines: Number(request?.lines ?? 80),
        });
      case "/bench/start_simulation":
        return post("/api/bench/simulation/start", { payload: request || {} });
      case "/bench/stop_simulation":
        return post("/api/bench/simulation/stop", {});
      case "/bench/start_agent":
        return post("/api/bench/agent/start", { payload: request || {} });
      case "/bench/stop_agent":
        return post("/api/bench/agent/stop", {});
      case "/bench/start_motor_backend":
        return post("/api/bench/motor-backend/start", { payload: request || {} });
      case "/bench/stop_motor_backend":
        return post("/api/bench/motor-backend/stop", {});
      case "/bench/motor_backend_command":
        return post("/api/bench/motor-backend/command", { payload: request || {} });
      case "/bench/start_gravity_feedforward":
        return post("/api/bench/gravity/start", { payload: request || {} });
      case "/bench/stop_gravity_feedforward":
        return post("/api/bench/gravity/stop", {});
      case "/bench/set_gravity_feedforward_gain":
        return post("/api/bench/gravity/gain", { gain: Number(request?.effort_gain ?? request?.gain ?? 1) });
      case "/bench_manager/set_parameters_atomically":
      case "/workbench_control/set_parameters_atomically":
      case "/firmware_topic_bridge/set_parameters_atomically":
      case "/host_control/gravity_controller/set_parameters_atomically": {
        const node = serviceName.replace(/\/set_parameters_atomically$/, "") as
          | "/bench_manager"
          | "/workbench_control"
          | "/firmware_topic_bridge"
          | "/host_control/gravity_controller";
        return post("/api/control/parameters", {
          node,
          parameters: request?.parameters || [],
        });
      }
      case "/neck/service":
        return post("/api/neck/service", request || {});
      default:
        throw new Error(`未知领域服务：${serviceName}`);
    }
  }

  getDiagnostics(): Promise<DiagnosticsSnapshot> {
    return this.requestJson<DiagnosticsSnapshot>("/api/diagnostics");
  }

  connect(callbacks: BffSocketCallbacks): void {
    this.callbacks = callbacks;
    this.manualClose = false;
    this.backoffMs = 1000;
    this.openSocket();
  }

  disconnect(): void {
    this.manualClose = true;
    if (this.reconnectTimer) {
      clearTimeout(this.reconnectTimer);
      this.reconnectTimer = null;
    }
    this.stopHeartbeat();
    this.activeChannels.clear();
    if (this.ws) {
      const sock = this.ws;
      this.ws = null;
      try {
        sock.close();
      } catch {
        /* ignore */
      }
    }
  }

  setChannels(channels: string[]): void {
    const next = new Set<string>(["lease:state", ...channels.filter(Boolean)]);
    const toAdd = [...next].filter((c) => !this.desiredChannels.has(c));
    const toRemove = [...this.desiredChannels].filter((c) => !next.has(c));
    this.desiredChannels = next;
    if (!this.isConnected()) return;
    if (toAdd.length) this.sendRaw({ op: "subscribe", channels: toAdd });
    if (toRemove.length) this.sendRaw({ op: "unsubscribe", channels: toRemove });
  }

  sendNeckStop(): boolean {
    if (this.isConnected()) {
      this.sendRaw({
        op: "neck:stop",
        token: this.token,
      });
      return true;
    }
    void this.publishNeckStop().catch(() => {});
    return true;
  }

  sendJointTarget(
    op: "control:joint_target" | "sim:joint_target" | "neck:joint_target",
    payload: {
      names: string[];
      positions: number[];
      velocities?: number[];
      efforts?: number[];
      stamp_ns?: number | null;
      frame_id?: string;
    },
  ): boolean {
    if (this.isConnected()) {
      const msg: Record<string, unknown> = {
        op,
        token: this.token,
        names: payload.names,
        positions: payload.positions,
        velocities: payload.velocities || [],
        efforts: payload.efforts || [],
        stamp_ns: op === "neck:joint_target" ? null : (payload.stamp_ns ?? null),
        frame_id: payload.frame_id || "",
      };
      if (op === "neck:joint_target") {
        msg.neck_epoch = this.neckStopEpoch;
        if (this.neckBootId) msg.neck_boot_id = this.neckBootId;
      }
      this.sendRaw(msg);
      return true;
    }
    if (op === "neck:joint_target") {
      // Never fall back to unstamped out-of-order HTTP POST for neck targets when WS is disconnected.
      return false;
    }
    const topic = op === "sim:joint_target"
      ? "/robot_sim/joint_position_target"
      : "/control/joint_target";
    void this.publishJointTarget(topic, payload).catch(() => {});
    return true;
  }

  private sendRaw(data: unknown): void {
    if (this.ws && this.ws.readyState === WebSocket.OPEN) {
      this.ws.send(JSON.stringify(data));
    }
  }

  private openSocket(): void {
    if (this.reconnectTimer) {
      clearTimeout(this.reconnectTimer);
      this.reconnectTimer = null;
    }
    this.stopHeartbeat();
    const proto = location.protocol === "https:" ? "wss:" : "ws:";
    const url = `${proto}//${location.host}/ws?client_id=${encodeURIComponent(this.clientId)}`;
    const sock = new WebSocket(url);
    this.ws = sock;

    sock.addEventListener("open", () => {
      if (this.ws !== sock) return;
      this.backoffMs = 1000;
      this.startHeartbeat();
      this.sendRaw({ op: "subscribe", channels: [...this.desiredChannels] });
    });

    sock.addEventListener("message", (event) => {
      if (this.ws !== sock) return;
      let msg: any;
      try {
        msg = JSON.parse(String(event.data));
      } catch {
        return;
      }
      if (msg.op === "hello") {
        if (typeof msg.client_id === "string" && msg.client_id) {
          this.clientId = msg.client_id;
        }
        const helloBoot = typeof msg.neck_boot_id === "string" ? msg.neck_boot_id : "";
        if (helloBoot) this.neckBootId = helloBoot;
        if (typeof msg.neck_stop_epoch === "number" && Number.isInteger(msg.neck_stop_epoch) && msg.neck_stop_epoch >= 0) {
          this.neckStopEpoch = msg.neck_stop_epoch;
        }
        if (msg.lease) this.callbacks.onLease?.(msg.lease as LeaseState);
        this.callbacks.onConnect?.(msg);
      } else if (msg.op === "neck:stop_epoch") {
        const nextBoot = typeof msg.neck_boot_id === "string" ? msg.neck_boot_id : "";
        const nextEp = (typeof msg.neck_stop_epoch === "number" && Number.isInteger(msg.neck_stop_epoch) && msg.neck_stop_epoch >= 0)
          ? msg.neck_stop_epoch
          : null;
        if (nextBoot && nextBoot !== this.neckBootId) {
          this.neckBootId = nextBoot;
          if (nextEp !== null) this.neckStopEpoch = nextEp;
        } else if (nextEp !== null) {
          this.neckStopEpoch = Math.max(this.neckStopEpoch, nextEp);
        }
      } else if (msg.op === "lease:state" && msg.lease) {
        this.callbacks.onLease?.(msg.lease as LeaseState);
      } else if (msg.op === "subscribed" && Array.isArray(msg.channels)) {
        this.activeChannels = new Set(msg.channels);
      } else if (msg.op === "pong") {
        if (typeof msg.client_ts_ms === "number") {
          this.callbacks.onRtt?.(Math.max(0, Date.now() - msg.client_ts_ms));
        }
        const hbSeq = typeof msg.hb_seq === "number" ? msg.hb_seq : null;
        const meta = hbSeq !== null ? this.pendingHb.get(hbSeq) : undefined;
        if (hbSeq !== null) {
          this.pendingHb.delete(hbSeq);
        }
        const leaseStatus = typeof msg.lease_status === "string" ? msg.lease_status : null;
        const isTransientOrNoToken = leaseStatus === "transient_error" || leaseStatus === "no_token";
        const isStaleBeat = Boolean(meta && (!meta.hadToken || meta.gen !== this.tokenGeneration));
        if (msg.lease_ok === false && this.token && !isTransientOrNoToken && !isStaleBeat) {
          this.setToken(null);
          this.callbacks.onLeaseLost?.();
        }
      } else if (msg.op === "error") {
        this.callbacks.onError?.({
          code: msg.code,
          message: String(msg.detail || msg.error || "WebSocket 错误"),
        });
      } else if (typeof msg.channel === "string") {
        if (msg.channel === "telemetry:neck_status" && msg.data) {
          const nextBoot = typeof msg.data.boot_id === "string" ? msg.data.boot_id : "";
          const nextEp = (typeof msg.data.stop_epoch === "number" && Number.isInteger(msg.data.stop_epoch) && msg.data.stop_epoch >= 0)
            ? msg.data.stop_epoch
            : null;
          if (nextBoot && nextBoot !== this.neckBootId) {
            this.neckBootId = nextBoot;
            if (nextEp !== null) this.neckStopEpoch = nextEp;
          } else if (nextEp !== null) {
            this.neckStopEpoch = Math.max(this.neckStopEpoch, nextEp);
          }
        }
        this.callbacks.onTelemetry?.(msg.channel, msg.data, msg);
      }
    });

    sock.addEventListener("close", () => {
      if (this.ws !== sock) return;
      this.ws = null;
      this.stopHeartbeat();
      this.activeChannels.clear();
      if (this.token) {
        this.setToken(null);
        this.callbacks.onLeaseLost?.();
      }
      if (this.manualClose) return;
      const delay = this.backoffMs;
      this.backoffMs = Math.min(8000, this.backoffMs * 2);
      this.callbacks.onDisconnect?.(`已断开，${Math.round(delay / 1000)}s 后重连…`);
      this.reconnectTimer = setTimeout(() => {
        this.reconnectTimer = null;
        if (!this.manualClose) this.openSocket();
      }, delay);
    });
  }

  private startHeartbeat(): void {
    this.stopHeartbeat();
    const sendBeat = () => {
      const seq = ++this.hbSeq;
      this.pendingHb.set(seq, {
        gen: this.tokenGeneration,
        hadToken: Boolean(this.token),
      });
      if (this.pendingHb.size > 16) {
        const oldest = this.pendingHb.keys().next().value;
        if (typeof oldest === "number") {
          this.pendingHb.delete(oldest);
        }
      }
      this.sendRaw({
        op: "heartbeat",
        client_ts_ms: Date.now(),
        token: this.token,
        hb_seq: seq,
      });
    };
    if (
      typeof Worker !== "undefined"
      && typeof Blob !== "undefined"
      && typeof URL !== "undefined"
      && typeof URL.createObjectURL === "function"
    ) {
      try {
        const blob = new Blob(["setInterval(() => postMessage(0), 1000);"], {
          type: "application/javascript",
        });
        this.heartbeatWorkerUrl = URL.createObjectURL(blob);
        this.heartbeatWorker = new Worker(this.heartbeatWorkerUrl);
        this.heartbeatWorker.onmessage = sendBeat;
        return;
      } catch {
        this.stopHeartbeat();
      }
    }
    this.heartbeatTimer = setInterval(sendBeat, 1000);
  }

  private stopHeartbeat(): void {
    this.pendingHb.clear();
    if (this.heartbeatWorker) {
      this.heartbeatWorker.terminate();
      this.heartbeatWorker = null;
    }
    if (this.heartbeatWorkerUrl) {
      URL.revokeObjectURL(this.heartbeatWorkerUrl);
      this.heartbeatWorkerUrl = null;
    }
    if (this.heartbeatTimer) {
      clearInterval(this.heartbeatTimer);
      this.heartbeatTimer = null;
    }
  }
}

export const bffClient = new BffClient();
