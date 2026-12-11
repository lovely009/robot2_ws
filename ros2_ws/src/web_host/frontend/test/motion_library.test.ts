import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { BffClient } from "../src/api/bff_client";
import { pinia } from "../src/stores";
import { useWorkbenchStore } from "../src/stores/workbench";

describe("motion library client & store", () => {
  const originalFetch = globalThis.fetch;

  beforeEach(() => {
    vi.restoreAllMocks();
  });

  afterEach(() => {
    globalThis.fetch = originalFetch;
  });

  it("getMotionLibrary / uploadBvhAction / retryMotionLibrary / deleteAction send expected requests", async () => {
    const calls: { url: string; method: string; body?: string; headers: Record<string, string> }[] = [];
    globalThis.fetch = vi.fn(async (input: RequestInfo | URL, init?: RequestInit) => {
      const url = String(input);
      const method = init?.method || "GET";
      calls.push({
        url,
        method,
        body: typeof init?.body === "string" ? init.body : undefined,
        headers: (init?.headers as Record<string, string>) || {},
      });
      if (url.startsWith("/api/motion/library/upload")) {
        return new Response(JSON.stringify({ ok: true, action: { name: "招手.bvh" } }), { status: 200 });
      }
      if (url.startsWith("/api/motion/library/retry")) {
        return new Response(JSON.stringify({ model: "robot2", enabled: true, paused_reason: "", json_version: 0, items: [] }), { status: 200 });
      }
      if (url.startsWith("/api/motion/library")) {
        return new Response(JSON.stringify({
          model: "robot2",
          enabled: true,
          paused_reason: "",
          json_version: 2,
          items: [{ name: "招手.bvh", state: "ready", progress: 100, warnings: [] }],
        }), { status: 200 });
      }
      if (url.startsWith("/api/actions/")) {
        return new Response(JSON.stringify({ ok: true, name: "招手.bvh", kind: "bvh" }), { status: 200 });
      }
      return new Response("{}", { status: 200 });
    }) as any;

    const client = new BffClient("web-test-lib");
    client.setToken("tok-123");

    const lib = await client.getMotionLibrary("robot2");
    expect(lib.model).toBe("robot2");
    expect(lib.items?.[0]?.state).toBe("ready");

    const up = await client.uploadBvhAction({ name: "招手.bvh", text: "HIERARCHY\nMOTION\n", overwrite: false });
    expect(up.ok).toBe(true);

    const retried = await client.retryMotionLibrary({ name: "招手.bvh" });
    expect(retried.enabled).toBe(true);

    const del = await client.deleteAction("招手.bvh");
    expect(del.kind).toBe("bvh");

    expect(calls[0]).toMatchObject({ url: "/api/motion/library?model=robot2", method: "GET" });
    expect(calls[1]).toMatchObject({ url: "/api/motion/library/upload", method: "POST" });
    expect(calls[1]?.headers["X-Lease-Token"]).toBe("tok-123");
    expect(calls[2]).toMatchObject({ url: "/api/motion/library/retry", method: "POST" });
    expect(calls[3]).toMatchObject({ url: `/api/actions/${encodeURIComponent("招手.bvh")}`, method: "DELETE" });
    expect(calls[3]?.headers["X-Lease-Token"]).toBe("tok-123");
  });

  it("workbench store tracks motionLibrary snapshots and revision", () => {
    const wb = useWorkbenchStore(pinia);
    const before = wb.motionLibraryRevision;
    wb.setMotionLibrary({
      model: "robot2",
      enabled: true,
      paused_reason: "playback_active",
      json_version: 1,
      items: [{ name: "demo.bvh", state: "parsing", progress: 45, warnings: [] }],
    });
    expect(wb.motionLibraryRevision).toBe(before + 1);
    expect(wb.motionLibrary?.paused_reason).toBe("playback_active");
    expect(wb.motionLibrary?.items?.[0]?.progress).toBe(45);
  });
});
