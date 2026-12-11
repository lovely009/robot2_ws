import { defineStore } from "pinia";
import { ref } from "vue";
import type { DiagnosticsSnapshot } from "../api/bff";
import { bffClient } from "../api/bff_client";

export const useDiagnosticsStore = defineStore("diagnostics", () => {
  const snapshot = ref<DiagnosticsSnapshot | null>(null);
  const error = ref("");

  async function refreshDiagnostics() {
    try {
      snapshot.value = await bffClient.getDiagnostics();
      error.value = "";
    } catch (err) {
      error.value = err instanceof Error ? err.message : String(err);
    }
  }

  return {
    snapshot,
    error,
    refreshDiagnostics,
  };
});
