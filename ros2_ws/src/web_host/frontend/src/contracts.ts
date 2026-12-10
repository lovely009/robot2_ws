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
  motorEnable: {
    hidden: boolean;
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
  session: string;
  mappingError: string;
}
