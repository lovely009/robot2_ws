import {expect,it,vi} from 'vitest';
vi.stubGlobal('location',{search:''});
vi.stubGlobal('localStorage',{getItem:()=>null});
const api=await import('../src/core/control_policy.ts');
const motor=await import('../src/core/motor_state.ts');
function state(){
  const cache=motor.createControlStateCache();
  motor.applyControlState(cache,{schema_version:8,session_id:100,sequence:1,motors:[{
    motor_id:2,online:true,control_lifecycle:2,execution_state:1,policy_enabled:false,
    motion_enabled:false,state_age_ms:5,unified_fault_code:0,vendor_fault_code:0,last_failure_reason:0,policy_generation:1}]},1000);
  return {conn:{connected:true},policy:new Map(),motors:new Map([[2,{}]]),controlStates:cache,
    modelTransmissions:{model:'arm',policy_defaults:{2:{kp:30,kd:1}},groups:[
      {name:'direct',joints:['elbow'],motors:[{id:2}]},
      {name:'wrist',joints:['yaw','pitch'],motors:[{id:8},{id:9}]}]},
    transmissionStatus:{last:1000,data:{model:'arm',trajectory_enabled:true,joint_names:['elbow']}},
    commandStatus:{last:1000,data:{model:'arm',joint_names:['elbow'],output_topic:'/motor/command',
      feedback_fresh:true,controllers_ready:true,active_controllers:[],trajectory_output_topic:'/host_control/trajectory_controller/follow_joint_trajectory'}}};
}
it('enables the online model motors using model gains',()=>{
  expect(api.jointPolicyTargets(state(),'arm',true,1100)).toEqual([
    {motor_id:2,enabled:true,kp:30,kd:1,confirm_unprotected:false,max_spring_torque_nm:0}]);
});
it('enables individual motors without calibrated joint transmissions',()=>{
  const s=state();
  Object.assign(s.modelTransmissions,{hardware_ready:false,hardware_block_reason:'传动参数待标定'});
  expect(api.jointPolicyTargets(s,'arm',true,1100)[0].enabled).toBe(true);
  expect(api.jointPolicyTargets(s,'arm',false,1100)[0].enabled).toBe(false);
});
it('rejects disconnected, stale MCU and faulted motors',()=>{
  const s=state();s.conn.connected=false;expect(()=>api.jointPolicyTargets(s,'arm',true,1100)).toThrow();
  s.conn.connected=true;expect(()=>api.jointPolicyTargets(s,'arm',true,4000)).toThrow();
  s.controlStates.byId.get(2).unified_fault_code=2;expect(()=>api.jointPolicyTargets(s,'arm',true,1100)).toThrow();
});
it('enables a single online member of a differential group without a joint session',()=>{
  const s=state();
  s.controlStates.byId.clear();
  s.controlStates.byId.set(8,{motor_id:8,online:true,policy_enabled:false,unified_fault_code:0});
  s.motors=new Map([[8,{}],[9,{}],[60,{}]]);
  s.modelTransmissions.policy_defaults={8:{kp:12,kd:.5},9:{kp:12,kd:.5}};
  s.transmissionStatus={last:0,data:null};
  s.commandStatus={last:0,data:null};
  expect(api.jointPolicyTargets(s,'arm',true,1100)).toEqual([
    {motor_id:8,enabled:true,kp:12,kd:.5,confirm_unprotected:false,max_spring_torque_nm:0}]);
  expect(api.jointPolicyTargets(s,'arm',false,4000).map(t=>t.motor_id)).toEqual([8,9]);
});

it('ignores joint-session completeness and includes online motors outside that session',()=>{
  const s=state();
  s.controlStates.byId.set(8,{motor_id:8,online:true,policy_enabled:false,unified_fault_code:0});
  s.motors.set(8,{});
  s.modelTransmissions.policy_defaults[8]={kp:12,kd:.5};
  s.transmissionStatus.data.joint_names=['yaw'];
  s.commandStatus.data.joint_names=['yaw'];
  expect(api.jointPolicyTargets(s,'arm',true,1100).map(t=>t.motor_id)).toEqual([2,8]);
});
it('allows disable with stale readiness and does not require gains',()=>{
  const s=state();s.policy.set(2,{kp:999,kd:99});
  expect(api.jointPolicyTargets(s,'arm',true,1100)[0].kp).toBe(30);
  delete s.modelTransmissions.policy_defaults[2];
  expect(api.jointPolicyTargets(s,'arm',false,4000)).toEqual([
    {motor_id:2,enabled:false,kp:0,kd:0,confirm_unprotected:false,max_spring_torque_nm:0}]);
  expect(()=>api.jointPolicyTargets(s,'arm',true,1100)).toThrow(/增益/);
});

it('uses runtime driver gains when the offline model has none',()=>{
  const s=state();s.modelTransmissions.policy_defaults={};
  Object.assign(s.transmissionStatus.data,{policy_defaults:{2:{kp:12,kd:.5}}});
  expect(api.jointPolicyTargets(s,'arm',true,1100)[0]).toMatchObject({kp:12,kd:.5});
});
it('rejects missing or invalid runtime gains rather than falling back',()=>{
  const s=state();
  for (const policy_defaults of [{},{2:{kp:NaN,kd:1}},{2:{kp:30,kd:-1}}]) {
    Object.assign(s.transmissionStatus.data,{policy_defaults});
    expect(()=>api.jointPolicyTargets(s,'arm',true,1100)).toThrow(/增益/);
  }
});

it('rejects stale runtime gains and mismatched host model identities',()=>{
  const s=state();
  Object.assign(s.transmissionStatus.data,{policy_defaults:{2:{kp:12,kd:.5}}});
  s.transmissionStatus.last=1;
  expect(()=>api.jointPolicyTargets(s,'arm',true,2600)).toThrow();
  s.transmissionStatus.data.model='other';
  expect(()=>api.jointPolicyTargets(s,'arm',true,1100)).toThrow(/模型/);
  s.transmissionStatus.data.model='arm';
  s.commandStatus.data.model='other';
  expect(()=>api.jointPolicyTargets(s,'arm',true,1100)).toThrow(/模型/);
  expect(api.jointPolicyTargets(s,'arm',false,1100)[0].enabled).toBe(false);
});

it('gates spring torque limits on gravity compensation and preserves gravity mode on live updates',()=>{
  const s:any = state();
  s.springTorqueLimits = new Map([[2, 4.5]]);
  // Gravity OFF: never sends spring torque cap even if custom limit or model default is set.
  expect(api.jointPolicyTargets(s,'arm',true,1100)[0].max_spring_torque_nm).toBe(0);
  expect(api.springLimitPolicyTargets(s,'arm',[2],1100)).toEqual([]);
  s.controlStates.byId.get(2).policy_enabled = true;
  expect(api.springLimitPolicyTargets(s,'arm',[2],1100)).toEqual([
    {motor_id:2,enabled:true,kp:30,kd:1,confirm_unprotected:false,max_spring_torque_nm:0},
  ]);
  // Gravity ON (feedforward or zero-gravity): applies spring torque cap.
  s.commandStatus.data.gravity_enabled = true;
  expect(api.jointPolicyTargets(s,'arm',true,1100)[0].max_spring_torque_nm).toBe(4.5);
  expect(api.springLimitPolicyTargets(s,'arm',[2],1100)).toEqual([
    {motor_id:2,enabled:true,kp:30,kd:1,confirm_unprotected:false,max_spring_torque_nm:4.5},
  ]);
  s.commandStatus.data.mode = 'gravity';
  expect(api.springLimitPolicyTargets(s,'arm',[2],1100)).toEqual([
    {motor_id:2,enabled:true,kp:0,kd:0.3,confirm_unprotected:false,max_spring_torque_nm:4.5},
  ]);
});

it('uses model default max_spring_torque_nm only when gravity is enabled and allows explicit 0 or positive overrides',()=>{
  const s:any = state();
  s.modelTransmissions.policy_defaults = {2:{kp:30,kd:1,max_spring_torque_nm:4.0}};
  s.controlStates.byId.get(2).policy_enabled = true;
  // Gravity OFF -> UNLIMITED (0)
  expect(api.jointPolicyTargets(s,'arm',true,1100)[0].max_spring_torque_nm).toBe(0);
  expect(api.springLimitPolicyTargets(s,'arm',[2],1100)[0].max_spring_torque_nm).toBe(0);

  // Gravity ON -> model default (4.0), explicit 0 override, positive override
  s.commandStatus.data.gravity_enabled = true;
  expect(api.jointPolicyTargets(s,'arm',true,1100)[0].max_spring_torque_nm).toBe(4.0);
  expect(api.springLimitPolicyTargets(s,'arm',[2],1100)[0].max_spring_torque_nm).toBe(4.0);

  s.springTorqueLimits = new Map([[2, 0]]);
  expect(api.jointPolicyTargets(s,'arm',true,1100)[0].max_spring_torque_nm).toBe(0);
  expect(api.springLimitPolicyTargets(s,'arm',[2],1100)[0].max_spring_torque_nm).toBe(0);

  s.springTorqueLimits = new Map([[2, 6.5]]);
  expect(api.jointPolicyTargets(s,'arm',true,1100)[0].max_spring_torque_nm).toBe(6.5);
  expect(api.springLimitPolicyTargets(s,'arm',[2],1100)[0].max_spring_torque_nm).toBe(6.5);

  // Gravity-excluded motors MUST remain UNLIMITED (0) even with explicit springTorqueLimits override.
  s.modelTransmissions.gravity_excluded_motor_ids = [2];
  expect(api.jointPolicyTargets(s,'arm',true,1100)[0].max_spring_torque_nm).toBe(0);
  expect(api.springLimitPolicyTargets(s,'arm',[2],1100)[0].max_spring_torque_nm).toBe(0);
});

it('applies policyGainOverrides while preserving gravity mode kp=0 on eligible motors',()=>{
  const s:any = state();
  s.controlStates.byId.set(1,{motor_id:1,online:true,policy_enabled:true,unified_fault_code:0});
  s.controlStates.byId.get(2).policy_enabled = true;
  s.modelTransmissions.gravity_excluded_motor_ids = [1];
  s.modelTransmissions.groups = [
    {name:'direct_1',joints:['waist_yaw'],motors:[{id:1}],gravity_excluded:true},
    {name:'direct_2',joints:['elbow'],motors:[{id:2}]},
  ];
  s.modelTransmissions.policy_defaults = {1:{kp:60,kd:2},2:{kp:30,kd:1}};
  s.policyGainOverrides = new Map([[1,{kp:45,kd:1.5}],[2,{kp:20,kd:2.0}]]);

  expect(api.jointPolicyTargets(s,'arm',true,1100).map(t=>({id:t.motor_id,kp:t.kp,kd:t.kd}))).toEqual([
    {id:1,kp:45,kd:1.5},
    {id:2,kp:20,kd:2.0},
  ]);
  expect(api.springLimitPolicyTargets(s,'arm',[1,2],1100).map(t=>({id:t.motor_id,kp:t.kp,kd:t.kd}))).toEqual([
    {id:1,kp:45,kd:1.5},
    {id:2,kp:20,kd:2.0},
  ]);

  s.commandStatus.data.mode = 'gravity';
  expect(api.springLimitPolicyTargets(s,'arm',[1,2],1100).map(t=>({id:t.motor_id,kp:t.kp,kd:t.kd}))).toEqual([
    {id:1,kp:45,kd:1.5},
    {id:2,kp:0,kd:0.6},
  ]);
});

it('rejects wrong model metadata and invalid motor IDs before constructing policy targets',()=>{
  const s=state();
  expect(()=>api.jointPolicyTargets(s,'other',true,1100)).toThrow();
  for (const id of [0,65,2.5]) {
    s.modelTransmissions.groups[0].motors[0].id=id;
    expect(()=>api.jointPolicyTargets(s,'arm',true,1100)).toThrow(/ID/);
  }
});

it('falls back to model policy_defaults for online motors outside active control_groups',()=>{
  const s=state();
  s.controlStates.byId.set(8,{motor_id:8,online:true,policy_enabled:false,unified_fault_code:0});
  s.motors.set(8,{});
  s.modelTransmissions.policy_defaults={2:{kp:30,kd:1},8:{kp:0.008,kd:1}};
  Object.assign(s.transmissionStatus.data,{
    control_groups:[{name:'direct',joints:['elbow'],motors:[{id:2}]}],
    policy_defaults:{2:{kp:40,kd:1.5}},
  });
  expect(api.jointPolicyTargets(s,'arm',true,1100)).toEqual([
    {motor_id:2,enabled:true,kp:40,kd:1.5,confirm_unprotected:false,max_spring_torque_nm:0},
    {motor_id:8,enabled:true,kp:0.008,kd:1,confirm_unprotected:false,max_spring_torque_nm:0},
  ]);
  // Motor inside control_groups with missing runtime gain still rejects rather than falling back.
  s.transmissionStatus.data.policy_defaults={};
  expect(()=>api.jointPolicyTargets(s,'arm',true,1100)).toThrow(/m2.*增益/);
});

it('excludes disabled_groups / disabled_motor_ids from enable and idle disable targets',()=>{
  const s=state();
  s.controlStates.byId.set(8,{motor_id:8,online:true,policy_enabled:false,unified_fault_code:0});
  s.controlStates.byId.set(9,{motor_id:9,online:true,policy_enabled:false,unified_fault_code:0});
  s.motors.set(8,{});
  s.motors.set(9,{});
  s.modelTransmissions.disabled_motor_ids=[8];
  s.modelTransmissions.groups[1].disabled=true;
  s.transmissionStatus.data.disabled_motor_ids=[9];
  // Enable only targets m2, skipping disabled m8 and m9 even though m8/m9 have no gains.
  expect(api.jointPolicyTargets(s,'arm',true,1100).map(t=>t.motor_id)).toEqual([2]);
  // Disable skips disabled motors that are already off so allEnabled isn't poisoned.
  expect(api.jointPolicyTargets(s,'arm',false,1100).map(t=>t.motor_id)).toEqual([2]);
  // If a disabled motor happens to be enabled, disable still disarms it.
  s.controlStates.byId.get(8).policy_enabled=true;
  expect(api.jointPolicyTargets(s,'arm',false,1100).map(t=>t.motor_id)).toEqual([2,8]);
});

it('keeps default high stiffness for gravity_excluded_motor_ids and coupled groups in springLimitPolicyTargets during gravity mode',()=>{
  const s=state();
  s.commandStatus={data:{model:'arm',mode:'gravity'}};
  s.controlStates.byId.set(1,{motor_id:1,online:true,policy_enabled:true,unified_fault_code:0});
  s.controlStates.byId.set(2,{motor_id:2,online:true,policy_enabled:true,unified_fault_code:0});
  s.controlStates.byId.set(8,{motor_id:8,online:true,policy_enabled:true,unified_fault_code:0});
  s.controlStates.byId.set(9,{motor_id:9,online:true,policy_enabled:true,unified_fault_code:0});
  s.modelTransmissions.gravity_excluded_motor_ids=[1];
  s.modelTransmissions.groups=[
    {name:'direct_1',joints:['waist_yaw'],motors:[{id:1}],gravity_excluded:true},
    {name:'direct_2',joints:['elbow'],motors:[{id:2}]},
    {name:'wrist',joints:['pitch','roll'],motors:[{id:8},{id:9}]},
  ];
  s.modelTransmissions.policy_defaults={
    1:{kp:60,kd:2},
    2:{kp:30,kd:1},
    8:{kp:40,kd:1.5},
    9:{kp:40,kd:1.5},
  };
  s.transmissionStatus={data:{model:'arm',policy_defaults:s.modelTransmissions.policy_defaults},last:1000};
  const targets=api.springLimitPolicyTargets(s,'arm',[1,2,8,9],1100);
  expect(targets.map(t=>({id:t.motor_id,kp:t.kp,kd:t.kd}))).toEqual([
    {id:1,kp:60,kd:2},
    {id:2,kp:0,kd:0.3},
    {id:8,kp:40,kd:1.5},
    {id:9,kp:40,kd:1.5},
  ]);
});

it('tracks independent neck enabled state from neckConfig and /neck/state without CAN motor IDs',()=>{
  const s:any = state();
  s.neckConfig = {
    model:'arm',
    available:true,
    joints:['neck_yaw','neck_pitch','neck_roll'],
    servos:[],
    servo_ids:[1,2,3,4,5,6,7,8],
    joint_limits:{neck_yaw:[-0.5,0.5], neck_pitch:[-0.5,0.5], neck_roll:[-0.4,0.4]},
    coupled_limits:{},
    bus:{},
    motion_limits:{},
  };
  expect(api.jointPolicyTargets(s,'arm',true,1100).map(t=>t.motor_id)).toEqual([2]);
  expect(api.springLimitPolicyTargets(s,'arm',[2],1100)).toEqual([]);

  expect(api.isNeckAnyEnabled(s,'arm',1100)).toBe(false);
  s.neckState = {at:1000, data:{startup_state:1, fault_latched:false, enabled_mask:0x01}};
  expect(api.isNeckAnyEnabled(s,'arm',1100)).toBe(true);
  s.neckState.data.fault_latched = true;
  expect(api.isNeckAnyEnabled(s,'arm',1100)).toBe(false);
  s.neckState.data = {startup_state:0, fault_latched:false, enabled_mask:0xff};
  expect(api.isNeckAnyEnabled(s,'arm',1100)).toBe(false);
  s.neckState.data = {startup_state:1, fault_latched:false, enabled_mask:0xff};
  expect(api.isNeckAnyEnabled(s,'arm',3000)).toBe(false);
});

it('skips online motors stuck in configuring/unconfigured lifecycle when enabling, while still allowing disable',()=>{
  const s=state();
  s.controlStates.byId.set(8,{
    motor_id:8,online:true,control_lifecycle:10,execution_state:1,
    policy_enabled:false,motion_enabled:false,state_age_ms:5,
    unified_fault_code:0,vendor_fault_code:0,last_failure_reason:3,policy_generation:0,
  });
  s.motors.set(8,{});
  s.modelTransmissions.policy_defaults[8]={kp:12,kd:.5};
  // Ready m2 is targeted, configuring m8 is skipped.
  expect(api.jointPolicyTargets(s,'arm',true,1100).map(t=>t.motor_id)).toEqual([2]);
  // Disable still covers all discovered motors.
  expect(api.jointPolicyTargets(s,'arm',false,1100).map(t=>t.motor_id)).toEqual([2,8]);
  // When only configuring/unconfigured motors are online, enable explains why none can be armed.
  s.controlStates.byId.get(2).control_lifecycle=1;
  expect(()=>api.jointPolicyTargets(s,'arm',true,1100)).toThrow(/型号识别\/配置/);
});
