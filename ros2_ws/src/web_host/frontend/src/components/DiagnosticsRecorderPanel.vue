<script setup lang="ts">
import { computed, onBeforeUnmount, ref, watch } from "vue";
import { Activity } from "@lucide/vue";
import { useDiagnosticsStore } from "../stores/diagnostics";
import { useLeaseStore } from "../stores/lease";

const props = defineProps<{ active: boolean }>();
const diagStore = useDiagnosticsStore();
const leaseStore = useLeaseStore();
let pollTimer: ReturnType<typeof setInterval> | null = null;

const topicRows = computed(() =>
  Object.values(diagStore.snapshot?.topics || {}).sort((a, b) => a.topic.localeCompare(b.topic)),
);

function stopPolling() {
  if (pollTimer) {
    clearInterval(pollTimer);
    pollTimer = null;
  }
}

function startPolling() {
  stopPolling();
  if (!props.active) return;
  void diagStore.refreshDiagnostics();
  pollTimer = setInterval(() => {
    void diagStore.refreshDiagnostics();
  }, 1500);
}

watch(
  () => props.active,
  (isActive) => {
    if (isActive) startPolling();
    else stopPolling();
  },
  { immediate: true },
);

onBeforeUnmount(stopPolling);
</script>

<template>
  <section v-show="active" class="diag-recorder" aria-label="链路诊断">
      <div class="diag-summary">
        <span class="diag-stat"><Activity :size="14" />ROS：<b>{{ diagStore.snapshot?.ros_connected ? '就绪' : '未就绪' }}</b></span>
        <span class="diag-stat">事件循环抖动：<b>{{ diagStore.snapshot?.event_loop_lag_ms ?? '--' }} ms</b></span>
        <span class="diag-stat">WS 在线：<b>{{ diagStore.snapshot?.ws_clients ?? 0 }}</b></span>
        <span class="diag-stat">扇出频率：<b>{{ diagStore.snapshot?.ws_broadcast_hz ?? 0 }} Hz</b></span>
        <span class="diag-stat">WS RTT：<b>{{ leaseStore.wsRttMs !== null ? `${leaseStore.wsRttMs} ms` : '--' }}</b></span>
      </div>
      <p v-if="diagStore.error" class="lease-err tiny" role="alert">{{ diagStore.error }}</p>

      <div class="diag-grid">
        <div class="diag-card">
          <h4>话题新鲜度</h4>
          <div class="table-wrap">
            <table class="topic-health-table">
              <thead>
                <tr><th>话题</th><th class="num">频率</th><th class="num">年龄</th><th class="num">累计</th></tr>
              </thead>
              <tbody>
                <tr v-for="row in topicRows" :key="row.topic">
                  <td><code>{{ row.topic }}</code></td>
                  <td class="num">{{ row.rx_hz.toFixed(1) }} Hz</td>
                  <td class="num">{{ row.age_ms !== null && row.age_ms !== undefined ? `${row.age_ms.toFixed(0)} ms` : '--' }}</td>
                  <td class="num">{{ row.rx_count }}</td>
                </tr>
              </tbody>
            </table>
          </div>
        </div>
      </div>
  </section>
</template>
