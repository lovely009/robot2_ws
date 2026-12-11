"""生成控制子集；HIL 缺组员时保留已注册输入轴，不伪造输出自由度。"""
import math
from pathlib import Path
import yaml
from robot_transmission import Model


def materialize_control_subset(config_file, motor_ids, directory):
    source = Path(config_file).resolve(strict=True)
    try:
        ids = [int(value) for value in motor_ids.split(',')]
    except ValueError as error:
        raise ValueError('motor_ids 必须是逗号分隔的电机 ID') from error
    if not ids or len(set(ids)) != len(ids) or any(not 1 <= value <= 64 for value in ids):
        raise ValueError('motor_ids 必须唯一且在 1..64 内')
    model = Model.load(str(source))
    configured = list(model.actuator_ids.values())
    if (not 0 < len(configured) <= 48 or len(set(configured)) != len(configured)
            or any(not 1 <= value <= 64 for value in configured)):
        raise ValueError('模型 motor_id 必须唯一、在 1..64 内且最多 48 台')
    wanted = set(ids)
    if not wanted <= set(model.actuator_ids.values()):
        raise ValueError('motor_ids 包含模型以外的电机')
    document = yaml.safe_load(source.read_text())
    hardware = document['motor_hardware']
    can_motor_count = sum(
        1 for spec in (hardware.get('motors') or {}).values()
        if isinstance(spec, dict) and spec.get('neck_servo_id') in (None, '')
    )
    if can_motor_count > 37:
        raise ValueError('CAN 电机总数不得超过 Schema 8 上限 37 台')
    disabled_groups = {
        str(g) for g in (hardware.get('disabled_groups') or [])
        if isinstance(g, str) and g
    }
    disabled_joints = sorted({
        str(j)
        for group in model.groups
        if group.name in disabled_groups
        for j in group.joints
    })
    disabled_motor_ids = sorted({
        int(model.actuator_ids[name])
        for group in model.groups
        if group.name in disabled_groups
        for name in group.actuators
    })
    input_fallback = hardware.get('hil_input_fallback') is True
    groups, partial, partial_reduction = [], [], {}
    for group in model.groups:
        members = {model.actuator_ids[name] for name in group.actuators}
        if members & wanted:
            if group.name in disabled_groups:
                raise ValueError(f'传动组 {group.name} 已在配置中关闭')
            if not members <= wanted:
                if not input_fallback:
                    raise ValueError(f'传动组 {group.name} 必须完整接入')
                for name, red in zip(group.actuators, group.actuator_reduction):
                    if model.actuator_ids[name] in wanted:
                        partial.append(name)
                        partial_reduction[name] = float(red)
                continue
            groups.append(group)
    if disabled_groups:
        hardware['disabled_groups'] = sorted(disabled_groups)
        hardware['disabled_joints'] = disabled_joints
        hardware['disabled_motor_ids'] = disabled_motor_ids
    raw_gravity_gains = hardware.get('gravity_joint_effort_gains')
    if raw_gravity_gains is not None:
        if not isinstance(raw_gravity_gains, dict):
            raise ValueError('gravity_joint_effort_gains 必须是关节名到 [0,2] 增益的映射')
        known_joints = set(model.joint_names)
        subset_joints = {
            str(j) for group in groups for j in group.joints
        } | {
            str(hardware['motors'][name].get('joint'))
            for name in partial
            if hardware['motors'][name].get('joint')
        }
        filtered_gains = {}
        for jname, val in raw_gravity_gains.items():
            if not isinstance(jname, str) or jname not in known_joints:
                raise ValueError(f'gravity_joint_effort_gains 包含未知关节: {jname}')
            if isinstance(val, bool) or not isinstance(val, (int, float)):
                raise ValueError(f'gravity_joint_effort_gains.{jname} 必须是 [0,2] 内的有限数值')
            gain = float(val)
            if not math.isfinite(gain) or not 0.0 <= gain <= 2.0:
                raise ValueError(f'gravity_joint_effort_gains.{jname} 必须是 [0,2] 内的有限数值')
            if jname in subset_joints:
                filtered_gains[jname] = gain
        if filtered_gains:
            hardware['gravity_joint_effort_gains'] = filtered_gains
        else:
            hardware.pop('gravity_joint_effort_gains', None)
    hardware['motors'] = {name: value for name, value in hardware['motors'].items()
                          if model.actuator_ids[name] in wanted}
    if hardware.get('motor_specs_file'):
        hardware['motor_specs_file'] = str((source.parent / hardware['motor_specs_file']).resolve())
    if hardware.get('coupled_limits_file'):
        hardware['coupled_limits_file'] = str((source.parent / hardware['coupled_limits_file']).resolve())
    target = Path(directory)
    hardware['transmissions_file'] = str(target / 'transmissions.yaml')
    transmissions = {group.name: {
        'plugin': group.plugin, 'actuators': list(group.actuators), 'joints': list(group.joints),
        'actuator_reduction': list(group.actuator_reduction),
        'joint_reduction': list(group.joint_reduction), 'joint_offset': list(group.joint_offset),
        'parameters': dict(group.parameters),
    } for group in groups}
    for name in partial:
        joint = hardware['motors'][name].get('joint')
        if not isinstance(joint, str) or not joint:
            raise ValueError(f'HIL 部分传动组缺少 {name} 的输入轴映射')
        transmissions[f'hil_input_{name}'] = {
            'plugin': 'transmission_interface/SimpleTransmission',
            'actuators': [name], 'joints': [joint],
            'actuator_reduction': [partial_reduction[name]],
        }
    (target / 'transmissions.yaml').write_text(yaml.safe_dump({'transmissions': transmissions}))
    result = target / 'motor_driver.yaml'
    result.write_text(yaml.safe_dump(document))
    Model.load(str(result))
    return str(result)
