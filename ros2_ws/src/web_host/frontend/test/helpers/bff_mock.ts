import { vi } from "vitest";

export interface ServiceCallRecord {
  name: string;
  request: Record<string, any>;
  timeoutMs: number;
  complete: (response: any) => void;
  fail: (error: any) => void;
}

export interface PublishedRecord {
  topic: string;
  message: any;
}

export class MockBffSocket {
  static readonly CONNECTING = 0;
  static readonly OPEN = 1;
  static readonly CLOSING = 2;
  static readonly CLOSED = 3;
  static instances: MockBffSocket[] = [];
  static onPublish?: (msg: any) => void;

  readonly url: string;
  readyState = MockBffSocket.OPEN;
  sent: any[] = [];
  private listeners = new Map<string, ((event?: any) => void)[]>();

  constructor(url: string) {
    this.url = url;
    MockBffSocket.instances.push(this);
  }

  addEventListener(type: string, cb: (event?: any) => void) {
    this.listeners.set(type, [...(this.listeners.get(type) || []), cb]);
  }

  send(raw: string) {
    const parsed = JSON.parse(raw);
    this.sent.push(parsed);
    if (parsed.op === "control:joint_target" || parsed.op === "sim:joint_target") {
      MockBffSocket.onPublish?.(parsed);
    }
  }

  close() {
    this.readyState = MockBffSocket.CLOSED;
  }

  emit(type: string, event?: any) {
    for (const cb of this.listeners.get(type) || []) {
      cb(event);
    }
  }

  emitHello(controlMode: "bench" | "readonly" = "bench", lease?: Record<string, any>) {
    this.readyState = MockBffSocket.OPEN;
    this.emit("open");
    this.emit("message", {
      data: JSON.stringify({
        op: "hello",
        client_id: "test-client",
        control_mode: controlMode,
        lease: lease ?? {
          owner_id: "test-client",
          owner_label: "test-client",
          active_controllers: 1,
          connected_clients: 1,
          pin_required: false,
          epoch: 1,
        },
      }),
    });
  }

  emitTelemetry(channel: string, data: unknown, meta: Record<string, unknown> = {}) {
    this.emit("message", {
      data: JSON.stringify({ channel, data, ...meta }),
    });
  }

  emitClose() {
    this.readyState = MockBffSocket.CLOSED;
    this.emit("close");
  }
}

export function installBffTestHarness() {
  MockBffSocket.instances = [];
  const published: PublishedRecord[] = [];
  const serviceCalls: ServiceCallRecord[] = [];
  let lastComplete: (response: any) => void = () => {};
  let lastFail: (error: any) => void = () => {};

  MockBffSocket.onPublish = (msg) => {
    published.push({
      topic: msg.op === "sim:joint_target"
        ? "/robot_sim/joint_position_target"
        : "/control/joint_target",
      message: {
        header: { frame_id: msg.frame_id || "" },
        name: msg.names,
        position: msg.positions,
        velocity: msg.velocities,
        effort: msg.efforts,
      },
    });
  };

  vi.stubGlobal("location", { search: "", protocol: "http:", host: "127.0.0.1:8080" });
  vi.stubGlobal("localStorage", { getItem: () => null, setItem() {} });
  vi.stubGlobal("sessionStorage", { getItem: () => null, setItem() {} });
  vi.stubGlobal("document", {
    getElementById: () => null,
    body: { classList: { toggle() {} } },
  });
  vi.stubGlobal("WebSocket", MockBffSocket);

  function attach(bffClient: {
    callDomainService: (...args: any[]) => Promise<any>;
    publishTrajectory: (...args: any[]) => Promise<any>;
    triggerStop: (...args: any[]) => Promise<any>;
    publishJointTarget: (...args: any[]) => Promise<any>;
  }) {
    vi.spyOn(bffClient, "callDomainService").mockImplementation(
      (name: string, request: Record<string, any>, timeoutMs = 8000) =>
        new Promise((resolve, reject) => {
          lastComplete = resolve;
          lastFail = reject;
          serviceCalls.push({
            name,
            request,
            timeoutMs,
            complete: resolve,
            fail: reject,
          });
        }),
    );
    vi.spyOn(bffClient, "publishTrajectory").mockImplementation(async (payload: any) => {
      published.push({ topic: "/control/trajectory", message: payload });
      return { accepted: true, published: true, topic: "/control/trajectory", timestamp_ms: Date.now() };
    });
    vi.spyOn(bffClient, "triggerStop").mockImplementation(async (reason = "operator_stop") => {
      published.push({ topic: "/control/stop", message: { reason } });
      return { accepted: true, published: true, reason, timestamp_ms: Date.now() };
    });
    vi.spyOn(bffClient, "publishJointTarget").mockImplementation(async (topic: string, payload: any) => {
      published.push({ topic, message: payload });
      return { accepted: true, published: true, topic, timestamp_ms: Date.now() };
    });
  }

  return {
    Socket: MockBffSocket,
    published,
    serviceCalls,
    completeLast: (response: any) => lastComplete(response),
    failLast: (error: any) => lastFail(error),
    attach,
  };
}
