import {expect,it} from 'vitest';
const api = await import(/* @vite-ignore */ new URL('../src/core/motor_state.ts', import.meta.url).href);
const motor = (changes = {}) => ({motor_id:1,online:true,control_lifecycle:3,execution_state:1,
  policy_enabled:true,motion_enabled:false,state_age_ms:10,unified_fault_code:0,
  vendor_fault_code:0,last_failure_reason:0,policy_generation:1,...changes});
const message = (changes = {}) => ({schema_version:8,session_id:100,sequence:1,motors:[motor()],...changes});
function state() {return {conn:{connected:true},motors:new Map([[1,{status:{online:true,lifecycle:3},statusAt:1000}]]),
  policy:new Map([[1,{enabled:true}]]),controlStates:api.createControlStateCache()};}
it('多电机共享人工意图，停止后迟到票据不能恢复意图', () => {
  const s=state();
  const targets=[1,2].map(motor_id=>({motor_id,enabled:true}));
  const intent=api.beginPolicyIntent(s,targets);
  expect(s.policy.get(1).intent).toBe(s.policy.get(2).intent);
  api.stopPolicyIntents(s);
  expect(()=>api.acceptPolicyTicket(s,intent,{request_id:1})).toThrow(/已停止/);
  expect(()=>api.applyPolicySubmission(s,targets,{request_id:1})).toThrow(/已停止/);
  expect(intent.ticket).toBeNull();
  const next=api.beginPolicyIntent(s,targets);
  api.acceptPolicyTicket(s,next,{request_id:2});
  expect(next.ticket.request_id).toBe(2);
});
it('一组策略先整体校验，不部分覆盖草稿或接受旧票据', () => {
  const s=state(), targets=[1,2].map(motor_id=>({motor_id,enabled:true}));
  const first=api.beginPolicyIntent(s,targets), ticket={request_id:1};
  api.acceptPolicyTicket(s,first,ticket);
  const second=api.beginPolicyIntent(s,[targets[1]]);
  api.failPolicyIntent(s,second,'已停止');
  expect(()=>api.applyPolicySubmission(s,targets,ticket)).toThrow(/已停止/);
  expect(s.policy.get(1).requestId).toBeUndefined();
  expect(()=>api.applyPolicySubmission(s,[targets[0]],{request_id:2})).toThrow(/替换/);
});
it('MCU activation without a target is active and idle, not moving', () => {
  const s=state();api.applyControlState(s.controlStates,message(),1000);
  const view=api.describeMotorState(s,1,1100);
  expect(view.lifecycle).toContain('已使能');expect(view.execution).toBe('空闲');
  expect(view.active).toBe(true);expect(view.canCommand).toBe(true);
});
it('local policy edits cannot activate authoritative inactive or stale states', () => {
  const s=state();api.applyControlState(s.controlStates,message({motors:[motor({control_lifecycle:2,policy_enabled:false})]}),1000);
  expect(api.describeMotorState(s,1,1100).canCommand).toBe(false);
  expect(api.describeMotorState(s,1,4000).lifecycle).not.toContain('已使能');
  expect(api.describeMotorState(s,1,4000).canCommand).toBe(false);
});
it('offline is separate from finalized and old firmware is explicitly marked', () => {
  const s=state();expect(api.describeMotorState(s,1,1100).protocol).toBe('旧版状态');
  api.applyControlState(s.controlStates,message({motors:[motor({online:false,control_lifecycle:2})]}),1000);
  const view=api.describeMotorState(s,1,1100);
  expect(view.connection).toBe('离线');expect(view.lifecycle).not.toBe('已终止');expect(view.canCommand).toBe(false);
});
it('a complete snapshot drops missing members and old sessions cannot revive', () => {
  const c=api.createControlStateCache();expect(api.applyControlState(c,message(),1000)).toBe(true);
  expect(api.applyControlState(c,message({sequence:0}),1100)).toBe(false);expect(c.at).toBe(1000);
  expect(api.applyControlState(c,message({session_id:101,motors:[]}),1200)).toBe(true);
  expect(c.byId.size).toBe(0);
  expect(api.applyControlState(c,message({sequence:9}),1300)).toBe(false);
});
it('invalid snapshots fail closed and do not restore legacy control', () => {
  const s=state();api.applyControlState(s.controlStates,message(),1000);
  expect(api.applyControlState(s.controlStates,message({sequence:2,motors:[motor(),motor()]}),1100)).toBe(false);
  expect(s.controlStates.seen).toBe(true);expect(api.describeMotorState(s,1,1100).canCommand).toBe(false);
  expect(api.applyControlState(s.controlStates,message({schema_version:1}),1200)).toBe(false);
});
it('snapshot capacity does not restrict the configured uint16 motor identities', () => {
  const s=state();s.motors.set(120,{status:{online:true,lifecycle:3},statusAt:1000});
  expect(api.applyControlState(s.controlStates,message({motors:[motor({motor_id:120})]}),1000)).toBe(true);
  expect(api.describeMotorState(s,120,1100).canCommand).toBe(true);
});
it('online faulted motor shows 故障 and hex vendor_fault_code without 反馈超时', () => {
  const s=state();
  api.applyControlState(s.controlStates,message({motors:[motor({
    control_lifecycle:2,policy_enabled:false,state_age_ms:200000,unified_fault_code:2,vendor_fault_code:0x0303,
  })]}),1000);
  const view=api.describeMotorState(s,1,1100);
  expect(view.lifecycle).toBe('故障');
  expect(view.connection).toBe('在线');
  expect(view.health).toBe('故障：厂家 (0x0303)');
  expect(view.vendorFaultCode).toBe(0x0303);
  expect(view.active).toBe(false);
  expect(view.canCommand).toBe(false);
});
it('healthy motor with stale feedback still reports 反馈超时', () => {
  const s=state();
  api.applyControlState(s.controlStates,message({motors:[motor({
    state_age_ms:2000,unified_fault_code:0,vendor_fault_code:0,
  })]}),1000);
  expect(api.describeMotorState(s,1,1100).connection).toBe('反馈超时');
});
it('offline faulted motor still reports 离线', () => {
  const s=state();
  api.applyControlState(s.controlStates,message({motors:[motor({
    online:false,unified_fault_code:2,vendor_fault_code:0x0303,
  })]}),1000);
  expect(api.describeMotorState(s,1,1100).connection).toBe('离线');
});
it('non-vendor fault omits hex code when vendor_fault_code is 0', () => {
  const s=state();
  api.applyControlState(s.controlStates,message({motors:[motor({
    unified_fault_code:1,vendor_fault_code:0,
  })]}),1000);
  expect(api.describeMotorState(s,1,1100).health).toBe('故障：协议');
});
it('per-motor confirmation and rejection do not block healthy sibling motors in the same batch', () => {
  const s: any = {
    conn: { connected: true },
    motors: new Map([[31, {}], [35, {}]]),
    policy: new Map(),
    configResults: new Map(),
    controlStates: api.createControlStateCache(),
  };
  api.applyControlState(s.controlStates, message({
    session_id: 100, sequence: 1,
    motors: [
      motor({ motor_id: 31, control_lifecycle: 3, policy_enabled: true, policy_generation: 2 }),
      motor({ motor_id: 35, control_lifecycle: 10, policy_enabled: false, policy_generation: 0 }),
    ],
  }), 1000);
  const targets = [{ motor_id: 31, enabled: true }, { motor_id: 35, enabled: true }];
  const ticket = { session_id: 100, intent_id: 'i1', request_id: 7, policy_generation: 2 };
  const intent = api.beginPolicyIntent(s, targets);
  api.acceptPolicyTicket(s, intent, ticket);
  api.applyPolicySubmission(s, targets, ticket);

  // Healthy motor 31 is confirmed even though sibling motor 35 is still unconfirmed.
  expect(api.policyControlError(s, [31], 1100)).toBe('');
  expect(api.policyControlError(s, [35], 1100)).toContain('尚未确认');

  // Once MCU emits CONFIG_RESULT rejection for m35, m35 reports explicit rejection without poisoning m31.
  expect(api.applyPolicyReceipt(s, { motor_id: 35, request_id: 7, reason: 2 })).toBe(true);
  expect(api.policyControlError(s, [35], 1100)).toContain('m35(reason=2)');
  expect(api.policyControlError(s, [31], 1100)).toBe('');
  expect(api.policyRequestState(s, ticket, [31, 35], true, 1100).error).toContain('m35(reason=2)');

  // A subsequent intent resets per-motor confirmation until the new generation arrives.
  const nextIntent = api.beginPolicyIntent(s, [{ motor_id: 31, enabled: true }]);
  api.acceptPolicyTicket(s, nextIntent, { ...ticket, request_id: 8, policy_generation: 3 });
  expect(api.policyControlError(s, [31], 1100)).toContain('尚未确认');
});
