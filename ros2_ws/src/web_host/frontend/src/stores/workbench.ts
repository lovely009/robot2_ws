import { defineStore } from "pinia";
import { computed, ref } from "vue";
import type { MotionLibraryResponse } from "../api/bff";
import { CONTROLLER_PORT_STORAGE_KEY } from "../core/format";

export interface SerialPortOption {
  path: string;
  label: string;
  accessible?: boolean;
  disabled?: boolean;
}

export const useWorkbenchStore = defineStore("workbench", () => {
  const serialPorts = ref<SerialPortOption[]>([]);
  const selectedSerialPort = ref("");
  const serialPortPlaceholder = ref("等待串口枚举");
  const serialPortLoading = ref(false);
  const serialPortsSignature = ref("");

  const imuRevision = ref(0);
  const trajRevision = ref(0);
  const modelRevision = ref(0);
  const statusRevision = ref(0);
  const motionRevision = ref(0);
  const fastMotionRevision = ref(0);
  const paramRevision = ref(0);
  const benchRevision = ref(0);
  const neckRevision = ref(0);
  const motionLibrary = ref<MotionLibraryResponse | null>(null);
  const motionLibraryRevision = ref(0);

  const serialPortTitle = computed(() => {
    const match = serialPorts.value.find((port) => port.path === selectedSerialPort.value);
    return match ? match.label : selectedSerialPort.value ? selectedSerialPort.value : serialPortPlaceholder.value;
  });

  function setSelectedSerialPort(path: string, persist = true) {
    selectedSerialPort.value = path;
    if (persist && path) {
      try {
        globalThis.localStorage?.setItem(CONTROLLER_PORT_STORAGE_KEY, path);
      } catch {
        /* ignore */
      }
    }
  }

  function setSerialPortState(state: {
    ports: SerialPortOption[];
    selected: string;
    placeholder: string;
    signature: string;
  }) {
    serialPorts.value = state.ports;
    selectedSerialPort.value = state.selected;
    serialPortPlaceholder.value = state.placeholder;
    serialPortsSignature.value = state.signature;
  }

  function setMotionLibrary(snapshot: MotionLibraryResponse | null) {
    motionLibrary.value = snapshot;
    motionLibraryRevision.value++;
  }

  return {
    serialPorts,
    selectedSerialPort,
    serialPortPlaceholder,
    serialPortLoading,
    serialPortsSignature,
    serialPortTitle,
    imuRevision,
    trajRevision,
    modelRevision,
    statusRevision,
    motionRevision,
    fastMotionRevision,
    paramRevision,
    benchRevision,
    neckRevision,
    motionLibrary,
    motionLibraryRevision,
    setSelectedSerialPort,
    setSerialPortState,
    setMotionLibrary,
  };
});
