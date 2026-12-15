export type Screen = "run" | "teach" | "sim" | "motion";
export interface EventLogEntry {
  t: number;
  name: string;
  id: number;
  reason?: number;
  request_id?: number;
}
export interface ReturnModeSnapshot {
  enabled: boolean;
  max_error_deg: number;
  max_return_torque_nm: number;
  kd_scale: number;
  locked_groups: string[];
}
export interface WorkbenchSnapshot {
  firmwareConnectionKey: string;
  connected: boolean;
  connectionText: string;
  agent: string;
  agentDevice: string;
  agentError: string;
  canStopAgent: boolean;
  model: string;
  selectedId: number;
  motors: { id: number; model: string }[];
  total: number;
  online: number;
  active: number;
  fault: number;
  motionAt: number | null;
  communication: {link: string; clock: string; authority: string; detail: string};
  gravity: {
    enabled: boolean | null;
    active: boolean;
    mode: 'off' | 'zero_gravity' | 'feedforward' | 'return' | 'waiting';
    blocked: string;
    pending: boolean;
    canReleaseHold: boolean;
    partial: boolean;
    controlledCount: number;
    totalCount: number;
    skippedJoints: string[];
    effortGain: number | null;
    jointEffortGains: Record<string, number>;
    lockedJoints: string[];
    returnMode: ReturnModeSnapshot | null;
  };
  collision: {
    enabled: boolean | null;
    active: boolean;
    available: boolean;
    mode: 'off' | 'active' | 'armed';
    blocked: string;
    canDisable: boolean;
  };
  motorEnable: {
    hidden: boolean;
    label: string;
    checked: boolean;
    indeterminate: boolean;
    disabled: boolean;
    showDisableButton: boolean;
    disableDisabled: boolean;
    title: string;
    statusText: string;
    warn: boolean;
    anyEnabled: boolean;
  };
  neckSummary: {
    available: boolean;
    fresh: boolean;
    onlineCount: number;
    enabledCount: number;
    total: number;
    faultLatched: boolean;
    ready: boolean;
    text: string;
    cls: 'ok' | 'warn' | 'err' | 'dim';
  };
  session: string;
  mappingError: string;
}
