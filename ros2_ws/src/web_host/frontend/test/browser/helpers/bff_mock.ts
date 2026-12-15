import type { Page, Route, WebSocketRoute } from "@playwright/test";

export const TOPIC_TO_CHANNEL: Record<string, string> = {
  "/control/status": "telemetry:control",
  "/robot_transmission/status": "telemetry:transmission",
  "/bench/status": "telemetry:bench",
  "/robot_sim/position_status": "telemetry:sim_position",
  "/joint_states": "telemetry:joints",
  "/imu/data": "telemetry:imu",
  "/imu/temp_raw": "telemetry:imu_temp",
  "/motor/motion": "telemetry:motor_motion",
  "/motor/motion_states": "telemetry:motor_motion",
  "/motor/state": "telemetry:motor_state",
  "/motor/status_array": "telemetry:motor_state",
  "/motor/control_states": "telemetry:motor_state",
  "/motor/events": "telemetry:events",
  "/motor/config_result": "telemetry:events",
};

export interface BffRouteMockOptions {
  controlMode?: "bench" | "readonly";
  robotModel?: string;
  pinRequired?: boolean;
  models?: string[];
  transmissions?: Record<string, any> | ((model: string | null) => { status?: number; json: any });
  motorSpecs?: Record<string, any>;
  actions?: any[];
  fixtures?: Record<string, any>;
  onService?: (service: string, args: Record<string, any>) => any;
  onApiRoute?: (route: Route, url: URL) => Promise<boolean> | boolean;
  onWsConnect?: (ws: WebSocketRoute) => boolean | void;
}

export async function installBffRouteMock(page: Page, opts: BffRouteMockOptions = {}) {
  const controlMode = opts.controlMode ?? "bench";
  const publishes: { topic: string; msg: Record<string, any> }[] = [];
  const services: { service: string; args: Record<string, any> }[] = [];
  const sockets: WebSocketRoute[] = [];
  let leaseState = {
    owner_id: null as string | null,
    owner_label: null as string | null,
    acquired_at_ms: null as number | null,
    expires_at_ms: null as number | null,
    active_controllers: 0,
    connected_clients: 1,
    pin_required: Boolean(opts.pinRequired),
    epoch: 1,
  };
  let seq = 0;

  const normalizePayload = (topicOrChannel: string, raw: any) => {
    if (
      raw && typeof raw === "object" && typeof raw.data === "string"
      && [
        "/control/status", "/robot_transmission/status", "/bench/status", "/robot_sim/position_status",
        "telemetry:control", "telemetry:transmission", "telemetry:bench", "telemetry:sim_position",
      ].includes(topicOrChannel)
    ) {
      try {
        return JSON.parse(raw.data);
      } catch {
        return raw.data;
      }
    }
    return raw;
  };

  const sendTelemetry = (topicOrChannel: string, raw: any) => {
    const channel = TOPIC_TO_CHANNEL[topicOrChannel] ?? topicOrChannel;
    const data = normalizePayload(topicOrChannel, raw);
    const frame = JSON.stringify({
      channel,
      seq: ++seq,
      server_ts_ms: Date.now(),
      ros_stamp_ns: Date.now() * 1e6,
      source_hz: 20,
      age_ms: 2,
      data,
    });
    for (const ws of sockets) {
      try {
        ws.send(frame);
      } catch {
        /* closed */
      }
    }
  };

  await page.routeWebSocket("**/ws**", (ws) => {
    if (opts.onWsConnect?.(ws) === false) {
      ws.close();
      return;
    }
    sockets.push(ws);
    ws.send(JSON.stringify({
      op: "hello",
      client_id: "pw-client",
      control_mode: controlMode,
      lease: leaseState,
    }));
    ws.onMessage((raw) => {
      const msg = JSON.parse(String(raw));
      if (msg.op === "subscribe") {
        const channels = Array.isArray(msg.channels) ? msg.channels : [];
        ws.send(JSON.stringify({ op: "subscribed", channels }));
        if (opts.fixtures) {
          for (const [topic, payload] of Object.entries(opts.fixtures)) {
            const ch = TOPIC_TO_CHANNEL[topic] ?? topic;
            if (channels.includes(ch)) {
              ws.send(JSON.stringify({
                channel: ch,
                seq: ++seq,
                server_ts_ms: Date.now(),
                ros_stamp_ns: Date.now() * 1e6,
                source_hz: 20,
                age_ms: 2,
                data: normalizePayload(topic, payload),
              }));
            }
          }
        }
      } else if (msg.op === "heartbeat") {
        ws.send(JSON.stringify({
          op: "pong",
          client_ts_ms: msg.client_ts_ms,
          server_ts_ms: Date.now(),
          lease_ok: true,
        }));
      } else if (msg.op === "control:joint_target" || msg.op === "sim:joint_target") {
        const topic = msg.op === "sim:joint_target"
          ? "/robot_sim/joint_position_target"
          : "/control/joint_target";
        publishes.push({
          topic,
          msg: {
            ...(msg.frame_id ? { header: { frame_id: msg.frame_id } } : {}),
            name: msg.names || [],
            position: msg.positions || [],
            ...(Array.isArray(msg.velocities) && msg.velocities.length ? { velocity: msg.velocities } : {}),
            ...(Array.isArray(msg.efforts) && msg.efforts.length ? { effort: msg.efforts } : {}),
          },
        });
      }
    });
  });

  const dispatchService = (service: string, args: Record<string, any>) => {
    services.push({ service, args });
    if (opts.onService) {
      const result = opts.onService(service, args);
      if (result !== undefined) return result;
    }
    if (service === "/bench/options") {
      return {
        can_interfaces_json: "[]",
        serial_ports_json: "[]",
        simulation_models: opts.models ?? ["full_body_robot"],
        mujoco_models: opts.models ?? ["full_body_robot"],
        usbcanfd_devices_json: "[]",
      };
    }
    if (service === "/bench/agent_status") {
      return { ok: true, status_json: '{"state":"stopped"}' };
    }
    if (service.endsWith("/set_parameters_atomically")) {
      return { result: { successful: true, reason: "" } };
    }
    return { ok: true, status_json: "{}", response_json: '{"ok":true,"motors":[]}' };
  };

  await page.route("**/api/**", async (route) => {
    const url = new URL(route.request().url());
    const path = url.pathname;
    const method = route.request().method();

    if (opts.onApiRoute && await opts.onApiRoute(route, url)) {
      return;
    }

    if (path === "/api/runtime") {
      return route.fulfill({
        json: {
          control_mode: controlMode,
          robot_model: opts.robotModel ?? "",
          pin_required: Boolean(opts.pinRequired),
        },
      });
    }
    if (path === "/api/models") {
      return route.fulfill({ json: { models: opts.models ?? ["full_body_robot"] } });
    }
    if (path === "/api/model-transmissions") {
      if (typeof opts.transmissions === "function") {
        const res = opts.transmissions(url.searchParams.get("model"));
        return route.fulfill({ status: res.status ?? 200, json: res.json });
      }
      return route.fulfill({ json: opts.transmissions ?? { groups: [], direct_joints: {} } });
    }
    if (path === "/api/motor-specs") {
      return route.fulfill({ json: { motor_types: opts.motorSpecs ?? {} } });
    }
    if (path === "/api/actions") {
      return route.fulfill({ json: { actions: opts.actions ?? [] } });
    }
    if (path === "/api/motion/sources") {
      return route.fulfill({ json: { sources: [] } });
    }
    if (path === "/api/motion/sources/status") {
      return route.fulfill({ json: { sources: [] } });
    }
    if (path === "/api/motion/library") {
      return route.fulfill({
        json: { model: opts.robotModel ?? "", enabled: true, paused_reason: "", json_version: 0, items: [] },
      });
    }
    if (path === "/api/motion/library/upload" && method === "POST") {
      const body = route.request().postDataJSON() || {};
      return route.fulfill({ json: { ok: true, action: { name: body.name || "uploaded.bvh" } } });
    }
    if (path === "/api/motion/library/retry" && method === "POST") {
      return route.fulfill({
        json: { model: opts.robotModel ?? "", enabled: true, paused_reason: "", json_version: 0, items: [] },
      });
    }
    if (path.startsWith("/api/actions/") && method === "DELETE") {
      const name = decodeURIComponent(path.slice("/api/actions/".length));
      return route.fulfill({
        json: { ok: true, name, kind: name.toLowerCase().endsWith(".json") ? "json" : "bvh" },
      });
    }

    if (path === "/api/control/lease") {
      return route.fulfill({ json: leaseState });
    }
    if (path === "/api/control/lease/acquire" && method === "POST") {
      const body = route.request().postDataJSON() || {};
      leaseState = {
        ...leaseState,
        owner_id: body.client_id || "pw-client",
        owner_label: body.label || body.client_id || "pw-client",
        active_controllers: 1,
        epoch: leaseState.epoch + 1,
      };
      return route.fulfill({ json: { lease: leaseState, token: "tok-pw", preempted_previous: false } });
    }
    if (path === "/api/control/lease/release" && method === "POST") {
      leaseState = {
        ...leaseState,
        owner_id: null,
        owner_label: null,
        active_controllers: 0,
        epoch: leaseState.epoch + 1,
      };
      return route.fulfill({ json: leaseState });
    }
    if (path === "/api/control/stop" && method === "POST") {
      publishes.push({ topic: "/control/stop", msg: {} });
      return route.fulfill({
        json: { accepted: true, published: true, reason: "operator_stop", timestamp_ms: Date.now() },
      });
    }
    if (path === "/api/control/trajectory" && method === "POST") {
      const body = route.request().postDataJSON() || {};
      publishes.push({ topic: "/control/trajectory", msg: body });
      return route.fulfill({
        json: { accepted: true, published: true, topic: "/control/trajectory", timestamp_ms: Date.now() },
      });
    }

    let serviceName = "";
    let args: Record<string, any> = {};
    const body = method === "POST" ? (route.request().postDataJSON() || {}) : {};
    if (path === "/api/motor/device-info") {
      serviceName = "/motor/get_device_info";
      args = { motor_id: Number(url.searchParams.get("motor_id") || 0) };
    } else if (path === "/api/motor/policy") {
      serviceName = "/motor/submit_policy";
      args = {
        session_id: body.session_id,
        source_time_ns: body.source_time_ns,
        targets: body.targets || [],
      };
    } else if (path === "/api/motor/config") {
      serviceName = "/motor/execute_config";
      args = body;
    } else if (path === "/api/bench/options") {
      serviceName = "/bench/options";
    } else if (path === "/api/bench/agent-status") {
      serviceName = "/bench/agent_status";
    } else if (path === "/api/bench/unit-log") {
      serviceName = "/bench/get_unit_log";
      args = body;
    } else if (path === "/api/bench/simulation/start") {
      serviceName = "/bench/start_simulation";
      args = body.payload || {};
    } else if (path === "/api/bench/simulation/stop") {
      serviceName = "/bench/stop_simulation";
    } else if (path === "/api/bench/agent/start") {
      serviceName = "/bench/start_agent";
      args = body.payload || {};
    } else if (path === "/api/bench/agent/stop") {
      serviceName = "/bench/stop_agent";
    } else if (path === "/api/bench/motor-backend/start") {
      serviceName = "/bench/start_motor_backend";
      args = body.payload || {};
    } else if (path === "/api/bench/motor-backend/stop") {
      serviceName = "/bench/stop_motor_backend";
    } else if (path === "/api/bench/motor-backend/command") {
      serviceName = "/bench/motor_backend_command";
      args = body.payload || {};
    } else if (path === "/api/bench/gravity/start") {
      serviceName = "/bench/start_gravity_feedforward";
      args = body.payload || {};
    } else if (path === "/api/bench/gravity/stop") {
      serviceName = "/bench/stop_gravity_feedforward";
    } else if (path === "/api/bench/gravity/gain") {
      serviceName = "/bench/set_gravity_feedforward_gain";
      args = { effort_gain: body.gain };
    } else if (path === "/api/control/parameters") {
      serviceName = `${body.node}/set_parameters_atomically`;
      args = { parameters: body.parameters || [] };
    }

    if (serviceName) {
      const result = dispatchService(serviceName, args);
      return route.fulfill({ json: { ok: true, service: serviceName, result } });
    }

    return route.fulfill({ json: {} });
  });

  return {
    publishes,
    services,
    sendTelemetry,
    closeAllSockets: () => {
      for (const ws of sockets) {
        try {
          ws.close();
        } catch {
          /* ignore */
        }
      }
    },
  };
}
