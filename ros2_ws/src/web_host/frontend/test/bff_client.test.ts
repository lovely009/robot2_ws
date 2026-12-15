import { beforeEach, describe, expect, it, vi } from "vitest";
vi.hoisted(() => {
  (globalThis as any).location ??= { search: "", protocol: "http:", host: "localhost:8080" };
});
import { setActivePinia } from "pinia";
import { BffClient, BffHttpError, bffClient } from "../src/api/bff_client";
import { pinia } from "../src/stores";
import { useLeaseStore } from "../src/stores/lease";
import { useDiagnosticsStore } from "../src/stores/diagnostics";
import * as ros from "../src/core/ros";

describe("BffClient and Pinia stores", () => {
  beforeEach(() => {
    setActivePinia(pinia);
    vi.restoreAllMocks();
  });

  it("sends X-Client-Id and X-Lease-Token headers after acquiring lease", async () => {
    const calls: { url: string; headers: Record<string, string>; body?: string }[] = [];
    vi.stubGlobal("fetch", vi.fn(async (url: string, init: RequestInit = {}) => {
      calls.push({
        url: String(url),
        headers: (init.headers || {}) as Record<string, string>,
        body: init.body ? String(init.body) : undefined,
      });
      if (String(url) === "/api/control/lease/acquire") {
        return new Response(JSON.stringify({
          lease: {
            owner_id: "c-test",
            owner_label: "c-test",
            active_controllers: 1,
            connected_clients: 1,
            pin_required: false,
            epoch: 1,
          },
          token: "tok-123",
          preempted_previous: false,
        }), { status: 200 });
      }
      return new Response(JSON.stringify({ ok: true, service: "/bench/stop_simulation", result: { stopped: true } }), { status: 200 });
    }));

    const client = new BffClient("c-test");
    const acq = await client.acquireLease({ label: "Tablet" });
    expect(acq.token).toBe("tok-123");

    const res = await client.callDomainService("/bench/stop_simulation", {});
    expect(res).toEqual({ stopped: true });
    expect(calls[1]!.url).toBe("/api/bench/simulation/stop");
    expect(calls[1]!.headers["X-Client-Id"]).toBe("c-test");
    expect(calls[1]!.headers["X-Lease-Token"]).toBe("tok-123");
  });

  it("configures BFF transport on useLeaseStore and routes stop in readonly mode", async () => {
    const fetchMock = vi.fn(async () => new Response(JSON.stringify({
      accepted: true, published: true, reason: "operator_stop", timestamp_ms: 1,
    }), { status: 200 }));
    vi.stubGlobal("fetch", fetchMock);

    const leaseStore = useLeaseStore(pinia);
    ros.setBffObserver({
      onConfigure: (cfg) => leaseStore.configureTransport(cfg),
    });
    ros.configureControl({ control_mode: "readonly", pin_required: true });
    expect(leaseStore.pinRequired).toBe(true);

    ros.setConn(true, "已连接 (BFF)");
    expect(ros.pub("stop", {})).toBe(true);
    expect(ros.pub("jointTarget", { name: ["j1"], position: [0.1] })).toBe(false);
    expect(fetchMock).toHaveBeenCalledWith("/api/control/stop", expect.anything());
  });

  it("refreshes diagnostics through useDiagnosticsStore", async () => {
    vi.stubGlobal("fetch", vi.fn(async (url: string) => {
      if (String(url) === "/api/diagnostics") {
        return new Response(JSON.stringify({
          uptime_s: 12.3,
          ros_connected: true,
          event_loop_lag_ms: 0.4,
          ws_clients: 2,
          active_controllers: 1,
          ws_broadcast_hz: 30,
          topics: {},
        }), { status: 200 });
      }
      throw new Error(`unexpected fetch ${url}`);
    }));

    const diag = useDiagnosticsStore(pinia);
    await diag.refreshDiagnostics();
    expect(diag.snapshot?.ros_connected).toBe(true);
    expect(diag.error).toBe("");
  });

  it("maps /bench/get_unit_log unit_name field to /api/bench/unit-log", async () => {
    const fetchMock = vi.fn().mockResolvedValue({
      ok: true,
      text: async () => JSON.stringify({
        ok: true,
        service: "/bench/get_unit_log",
        result: { ok: true, error: "", text: "hello" },
      }),
    });
    vi.stubGlobal("fetch", fetchMock);
    const client = new BffClient("client-log");
    const res = await client.callDomainService("/bench/get_unit_log", {
      unit_name: "bench-simulation.service",
      lines: 20,
    });
    expect(res.text).toBe("hello");
    const [url, init] = fetchMock.mock.calls[0]!;
    expect(url).toBe("/api/bench/unit-log");
    expect(JSON.parse(String((init as RequestInit).body))).toEqual({
      unit: "bench-simulation.service",
      lines: 20,
    });
  });

  it("forwards header.frame_id and header.stamp on publishTrajectory", async () => {
    const fetchMock = vi.fn().mockResolvedValue({
      ok: true,
      text: async () => JSON.stringify({ accepted: true, published: true, topic: "/control/trajectory", timestamp_ms: 1 }),
    });
    vi.stubGlobal("fetch", fetchMock);
    const client = new BffClient("client-traj");
    await client.publishTrajectory({
      header: { stamp: { sec: 12, nanosec: 345 }, frame_id: "workbench-trajectory/99" },
      joint_names: ["j1"],
      points: [{ positions: [0.1], time_from_start: { sec: 2, nanosec: 500_000_000 } }],
    });
    expect(fetchMock).toHaveBeenCalledTimes(1);
    const body = JSON.parse(String((fetchMock.mock.calls[0]![1] as RequestInit).body));
    expect(body).toEqual({
      joint_names: ["j1"],
      points: [{
        positions: [0.1],
        velocities: [],
        accelerations: [],
        effort: [],
        time_from_start_ms: 2500,
        time_from_start_ns: 2_500_000_000,
      }],
      stamp_ns: 12_000_000_345,
      frame_id: "workbench-trajectory/99",
    });
  });

  it("preserves sub-millisecond time_from_start_ns on publishTrajectory", async () => {
    const fetchMock = vi.fn().mockResolvedValue({
      ok: true,
      text: async () => JSON.stringify({ accepted: true, published: true, topic: "/control/trajectory", timestamp_ms: 1 }),
    });
    vi.stubGlobal("fetch", fetchMock);
    const client = new BffClient("client-traj-ns");
    await client.publishTrajectory({
      joint_names: ["j1"],
      points: [{ positions: [0.2], time_from_start: { sec: 2, nanosec: 518_160_000 } }],
    });
    expect(fetchMock).toHaveBeenCalledTimes(1);
    const body = JSON.parse(String((fetchMock.mock.calls[0]![1] as RequestInit).body));
    expect(body.points).toEqual([{
      positions: [0.2],
      velocities: [],
      accelerations: [],
      effort: [],
      time_from_start_ms: 2518,
      time_from_start_ns: 2_518_160_000,
    }]);
  });

  it("clears token and invokes onLeaseLost when pong reports lease_ok=false", () => {
    const sockets: FakeSocket[] = [];
    class FakeSocket {
      static OPEN = 1;
      readyState = 1;
      private listeners = new Map<string, ((event: any) => void)[]>();
      send = vi.fn();
      close = vi.fn();
      constructor(_url: string) {
        sockets.push(this);
      }
      addEventListener(type: string, cb: (event: any) => void) {
        const list = this.listeners.get(type) ?? [];
        list.push(cb);
        this.listeners.set(type, list);
      }
      emitMessage(payload: unknown) {
        for (const cb of this.listeners.get("message") ?? []) {
          cb({ data: JSON.stringify(payload) });
        }
      }
    }
    vi.stubGlobal("WebSocket", FakeSocket);

    const onLeaseLost = vi.fn();
    const client = new BffClient("c-pong");
    client.setToken("tok-live");
    client.connect({ onLeaseLost });

    const sock = sockets[0]!;
    sock.emitMessage({ op: "pong", client_ts_ms: Date.now(), lease_ok: true });
    expect(client.getToken()).toBe("tok-live");
    expect(onLeaseLost).not.toHaveBeenCalled();

    sock.emitMessage({ op: "pong", client_ts_ms: Date.now(), lease_ok: false });
    expect(client.getToken()).toBeNull();
    expect(onLeaseLost).toHaveBeenCalledTimes(1);

    sock.emitMessage({ op: "pong", client_ts_ms: Date.now(), lease_ok: false });
    expect(onLeaseLost).toHaveBeenCalledTimes(1);

    client.disconnect();
  });

  it("clears useLeaseStore ownership and allows tryAutoAcquire recovery on pong lease_ok=false", async () => {
    const sockets: FakeSocket[] = [];
    class FakeSocket {
      static OPEN = 1;
      readyState = 1;
      private listeners = new Map<string, ((event: any) => void)[]>();
      send = vi.fn();
      close = vi.fn();
      constructor(_url: string) {
        sockets.push(this);
      }
      addEventListener(type: string, cb: (event: any) => void) {
        const list = this.listeners.get(type) ?? [];
        list.push(cb);
        this.listeners.set(type, list);
      }
      emitMessage(payload: unknown) {
        for (const cb of this.listeners.get("message") ?? []) {
          cb({ data: JSON.stringify(payload) });
        }
      }
    }
    vi.stubGlobal("WebSocket", FakeSocket);

    let acquireCount = 0;
    vi.stubGlobal("fetch", vi.fn(async (url: string) => {
      if (String(url) === "/api/control/lease/acquire") {
        acquireCount += 1;
        return new Response(JSON.stringify({
          lease: {
            owner_id: bffClient.clientId,
            owner_label: bffClient.clientId,
            active_controllers: 1,
            connected_clients: 1,
            pin_required: false,
            epoch: acquireCount,
          },
          token: `tok-${acquireCount}`,
          preempted_previous: false,
        }), { status: 200 });
      }
      return new Response(JSON.stringify({}), { status: 200 });
    }));

    const leaseStore = useLeaseStore(pinia);
    ros.setBffObserver({
      onLease: (leaseState) => leaseStore.applyLeaseState(leaseState),
      onLeaseLost: () => leaseStore.handleLeaseLost(),
    });
    ros.connect();

    await leaseStore.acquire();
    expect(leaseStore.isOwner).toBe(true);
    expect(leaseStore.token).toBe("tok-1");
    expect(bffClient.getToken()).toBe("tok-1");

    const sock = sockets[0]!;
    sock.emitMessage({ op: "pong", client_ts_ms: Date.now(), lease_ok: false });

    expect(bffClient.getToken()).toBeNull();
    expect(leaseStore.token).toBeNull();
    expect(leaseStore.lease?.owner_id).toBeNull();
    expect(leaseStore.isOwner).toBe(false);

    // Simulate active_controllers returning to 0 so tryAutoAcquire can recover
    leaseStore.applyLeaseState({
      owner_id: null,
      owner_label: null,
      active_controllers: 0,
      connected_clients: 1,
      pin_required: false,
      epoch: 1,
    });
    await leaseStore.tryAutoAcquire("bench");
    expect(leaseStore.isOwner).toBe(true);
    expect(leaseStore.token).toBe("tok-2");
    expect(bffClient.getToken()).toBe("tok-2");

    ros.disconnect();
    ros.setBffObserver(null);
  });

  it("exposes typed catalog, motion, and action helpers with X-Client-Id and 409 payload", async () => {
    const calls: { url: string; headers: Record<string, string>; body?: string }[] = [];
    vi.stubGlobal("fetch", vi.fn(async (url: string, init: RequestInit = {}) => {
      calls.push({
        url: String(url),
        headers: (init.headers || {}) as Record<string, string>,
        body: init.body ? String(init.body) : undefined,
      });
      if (String(url) === "/api/runtime") {
        return new Response(JSON.stringify({ control_mode: "bench", robot_model: "arm", transport: "bff", pin_required: false }), { status: 200 });
      }
      if (String(url) === "/api/models") {
        return new Response(JSON.stringify({ models: ["arm", "full_body_robot"] }), { status: 200 });
      }
      if (String(url) === "/api/motor-specs") {
        return new Response(JSON.stringify({ motor_types: { r58: { kt: 1.0 } } }), { status: 200 });
      }
      if (String(url) === "/api/actions") {
        return new Response(JSON.stringify({ detail: { error: "同名动作已存在", exists: true } }), { status: 409 });
      }
      if (String(url) === "/api/motion/jobs") {
        return new Response(JSON.stringify({ id: "job-1", state: "running", progress: 10 }), { status: 202 });
      }
      if (String(url) === "/api/motion/live/vdmocap") {
        return new Response("", { status: 200 });
      }
      return new Response("{}", { status: 200 });
    }));

    const client = new BffClient("c-api");
    expect((await client.getRuntime()).robot_model).toBe("arm");
    expect((await client.getModels()).models).toEqual(["arm", "full_body_robot"]);
    expect((await client.getMotorSpecs()).motor_types).toEqual({ r58: { kt: 1.0 } });

    await expect(client.saveAction({ name: "a.json", text: "{}", overwrite: false }))
      .rejects.toMatchObject({
        name: "BffHttpError",
        status: 409,
        payload: { detail: { error: "同名动作已存在", exists: true } },
      });

    const job = await client.createMotionJob({ model: "arm", bvh_source: "clip.bvh" });
    expect(job.id).toBe("job-1");
    expect(calls[4]!.headers["X-Client-Id"]).toBe("c-api");

    const streamResp = await client.openLiveVdmocapStream({ model: "arm" });
    expect(streamResp.ok).toBe(true);
    expect(calls[5]!.headers["X-Client-Id"]).toBe("c-api");
    expect(calls[5]!.headers["Content-Type"]).toBe("application/json");
  });

  it("ignores transient_error, no_token, and stale pre-acquire pong without clearing live token", () => {
    vi.useFakeTimers();
    const sockets: FakeSocket[] = [];
    class FakeSocket {
      static OPEN = 1;
      readyState = 1;
      private listeners = new Map<string, ((event: any) => void)[]>();
      send = vi.fn();
      close = vi.fn();
      constructor(_url: string) {
        sockets.push(this);
      }
      addEventListener(type: string, cb: (event: any) => void) {
        const list = this.listeners.get(type) ?? [];
        list.push(cb);
        this.listeners.set(type, list);
      }
      emit(type: string, payload?: unknown) {
        for (const cb of this.listeners.get(type) ?? []) {
          cb(type === "message" ? { data: JSON.stringify(payload) } : {});
        }
      }
    }
    vi.stubGlobal("WebSocket", FakeSocket);
    vi.stubGlobal("Worker", undefined);

    const onLeaseLost = vi.fn();
    const client = new BffClient("c-race");
    client.connect({ onLeaseLost });
    const sock = sockets[0]!;
    sock.emit("open");

    // 1) Heartbeat #1 fires while token is null
    vi.advanceTimersByTime(1000);
    const hbCall1 = sock.send.mock.calls.find((c) => JSON.parse(c[0]).op === "heartbeat");
    expect(hbCall1).toBeTruthy();
    const hb1 = JSON.parse(hbCall1![0]);
    expect(hb1.token).toBeNull();
    expect(typeof hb1.hb_seq).toBe("number");

    // 2) Client acquires token BEFORE hb1's pong arrives
    client.setToken("tok-fresh");

    // 3) Stale pong for hb1 arrives with lease_ok=false -> MUST NOT wipe tok-fresh
    sock.emit("message", {
      op: "pong",
      client_ts_ms: Date.now(),
      lease_ok: false,
      lease_status: "no_token",
      hb_seq: hb1.hb_seq,
    });
    expect(client.getToken()).toBe("tok-fresh");
    expect(onLeaseLost).not.toHaveBeenCalled();

    // 4) Even if an older server omits lease_status, hb_seq from an older tokenGeneration protects tok-fresh-2
    vi.advanceTimersByTime(1000);
    const hbPreCalls = sock.send.mock.calls.filter((c) => JSON.parse(c[0]).op === "heartbeat");
    const hbPrevGen = JSON.parse(hbPreCalls[hbPreCalls.length - 1]![0]);
    client.setToken("tok-fresh-2");
    sock.emit("message", {
      op: "pong",
      client_ts_ms: Date.now(),
      lease_ok: false,
      hb_seq: hbPrevGen.hb_seq,
    });
    expect(client.getToken()).toBe("tok-fresh-2");
    expect(onLeaseLost).not.toHaveBeenCalled();

    // 5) Heartbeat #2 fires with tok-fresh-2, suffers transient_error -> MUST NOT wipe token
    vi.advanceTimersByTime(1000);
    const hbCalls = sock.send.mock.calls.filter((c) => JSON.parse(c[0]).op === "heartbeat");
    const hb2 = JSON.parse(hbCalls[hbCalls.length - 1]![0]);
    expect(hb2.token).toBe("tok-fresh-2");
    sock.emit("message", {
      op: "pong",
      client_ts_ms: Date.now(),
      lease_ok: false,
      lease_status: "transient_error",
      hb_seq: hb2.hb_seq,
    });
    expect(client.getToken()).toBe("tok-fresh-2");
    expect(onLeaseLost).not.toHaveBeenCalled();

    // 6) Explicit revoked for current token hb_seq -> clears token and invokes onLeaseLost
    vi.advanceTimersByTime(1000);
    const hbCalls3 = sock.send.mock.calls.filter((c) => JSON.parse(c[0]).op === "heartbeat");
    const hb3 = JSON.parse(hbCalls3[hbCalls3.length - 1]![0]);
    sock.emit("message", {
      op: "pong",
      client_ts_ms: Date.now(),
      lease_ok: false,
      lease_status: "revoked",
      hb_seq: hb3.hb_seq,
    });
    expect(client.getToken()).toBeNull();
    expect(onLeaseLost).toHaveBeenCalledTimes(1);

    client.disconnect();
    vi.useRealTimers();
  });
});
