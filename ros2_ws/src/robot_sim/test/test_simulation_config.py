"""静态检查 simulation.launch.py 生成的运行期配置，不启动任何进程。

只覆盖「值接错了也看不出来」的那类字段：它们在默认工况下要么恒为某个值
（τ_ff 平时恒为 0），要么被下游默默用错，构建、启动与既有测试都不会报错。
"""

import importlib.util
from pathlib import Path

import pytest
import yaml

HERE = Path(__file__).parent
LAUNCH_FILE = HERE.parent / "launch" / "simulation.launch.py"
MODEL_DIR = HERE.parent.parent / "robot_description" / "models" / "full_body_robot"


def _launch_module():
    spec = importlib.util.spec_from_file_location(LAUNCH_FILE.stem, LAUNCH_FILE)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _bound_simulation(module):
    motor_driver = MODEL_DIR / "config" / "motor_driver.simulation.yaml"
    specs = module._resolve_motor_specs_path(motor_driver)
    simulation = module._load_simulation(
        MODEL_DIR / "config" / "simulation_topology.yaml")
    return module._bind_motor_topology(simulation, motor_driver, specs), specs


def test_runtime_driver_config_makes_transmission_path_absolute(
    tmp_path, monkeypatch
):
    """生成到临时目录后 transmissions_file 必须仍指向源模型文件。

    launch 会把 driver 写到随机运行目录；原配置里的 sibling 相对路径一旦原样复制，
    C++ 模拟器与 HIL 都会在临时目录查找失败。这里同时切到无关 cwd，防止测试只靠
    当前目录偶然命中。
    """
    module = _launch_module()
    source_dir = tmp_path / "source"
    source_dir.mkdir()
    source_driver = source_dir / "motor_driver.simulation.yaml"
    source_transmissions = source_dir / "transmissions.yaml"
    source_transmissions.write_text("transmissions: {}\n", encoding="utf-8")
    source_document = yaml.safe_load(
        (MODEL_DIR / "config" / "motor_driver.simulation.yaml").read_text(encoding="utf-8")
    )
    source_document["motor_hardware"]["motor_specs_file"] = str(
        module._resolve_motor_specs_path(MODEL_DIR / "config" / "motor_driver.simulation.yaml")
    )
    source_document["motor_hardware"]["transmissions_file"] = "transmissions.yaml"
    source_driver.write_text(
        yaml.safe_dump(source_document, sort_keys=False), encoding="utf-8"
    )
    specs = module._resolve_motor_specs_path(source_driver)
    simulation = module._load_simulation(
        MODEL_DIR / "config" / "simulation_topology.yaml"
    )
    simulation = module._bind_motor_topology(simulation, source_driver, specs)
    runtime_dir = tmp_path / "runtime"
    runtime_dir.mkdir()

    _, generated_driver = module._write_runtime_configs(
        simulation,
        runtime_dir,
        "vcan",
        "driver_iface",
        "sim_iface",
        specs,
        motor_driver_path=source_driver,
    )

    generated = yaml.safe_load(generated_driver.read_text(encoding="utf-8"))
    transmissions_path = Path(
        generated["motor_hardware"]["transmissions_file"]
    )
    assert transmissions_path == source_transmissions.resolve()
    monkeypatch.chdir(tmp_path)
    assert transmissions_path.is_file()


@pytest.mark.parametrize("field,expected", [
    ("mit_kp_limit", 2500.0), ("mit_kd_limit", 500.0),
])
def test_missing_gain_mapping_uses_manufacturer_confirmed_defaults(tmp_path: Path, field: str, expected: float) -> None:
    module = _launch_module()
    motor_driver = MODEL_DIR / "config" / "motor_driver.simulation.yaml"
    specs = yaml.safe_load(module._resolve_motor_specs_path(motor_driver).read_text())
    for motor_type in specs["motor_types"].values():
        motor_type.get("parameters", {}).pop(field, None)
    missing = tmp_path / "motor.yaml"
    missing.write_text(yaml.safe_dump(specs))
    simulation = module._load_simulation(MODEL_DIR / "config" / "simulation_topology.yaml")
    bound = module._bind_motor_topology(simulation, motor_driver, missing)
    cerb = [motor for motor in bound["motors"] if motor["protocol"] == "cerb"]
    assert cerb and all(motor[field] == expected for motor in cerb)


def test_motor_sim_config_carries_bus_transport_and_endpoint(tmp_path):
    """buses[] 必须带上传输类型与端点——节点已不再收任何总线类参数。

    这是配置单源的落点：写成旧形状（只有总线名）会让节点拿不到端点，
    而节拍与 SDO 初值另有专门的用例（见本文件后两条）。
    """
    module = _launch_module()
    simulation, specs = _bound_simulation(module)
    module._write_runtime_configs(
        simulation, tmp_path, "vcan", "robot_vcan0", "robot_vcan0", specs, MODEL_DIR / "config" / "motor_driver.simulation.yaml"
    )
    document = yaml.safe_load(
        (tmp_path / "motor_sim.yaml").read_text(encoding="utf-8")
    )["motor_simulation"]

    buses = document["buses"]
    assert len(buses) == 1
    assert buses[0]["name"] == "arm"
    assert buses[0]["transport"] == "socket_can"
    assert buses[0]["endpoint"] == "robot_vcan0"
    assert buses[0]["baud_rate"] == 3000000
    assert buses[0]["allow_external_canfd"] is False


def test_motor_sim_config_endpoint_is_the_simulator_side_not_the_driver_side(tmp_path):
    """模拟器侧的端点必须取 sim_endpoint，不能串成 driver_endpoint。

    slcan/socketcan + controller_mode:=host 时两侧是两个不同设备，两个端点都存在
    且都是 tty ⇒ 所有校验都会通过。传反了不会有任何报错，只会让模拟器开驱动器那
    只口、驱动器开模拟器那只口。
    """
    module = _launch_module()
    simulation, specs = _bound_simulation(module)
    sim_path, driver_path = module._write_runtime_configs(
        simulation, tmp_path, "vcan", "driver_iface", "sim_iface", specs, MODEL_DIR / "config" / "motor_driver.simulation.yaml"
    )
    sim = yaml.safe_load(
        sim_path.read_text(encoding="utf-8")
    )["motor_simulation"]
    driver = yaml.safe_load(
        driver_path.read_text(encoding="utf-8")
    )["motor_hardware"]

    assert sim["buses"][0]["endpoint"] == "sim_iface"
    assert driver["buses"]["arm"]["interface"] == "driver_iface"


def test_motor_sim_config_timing_defaults_stay_on_legacy_cadence(tmp_path):
    """缺省调度字段须为 0：跟随 control_hz 或不启用错峰，不得隐式切换为 HIL 节拍。"""
    module = _launch_module()
    simulation, specs = _bound_simulation(module)
    module._write_runtime_configs(
        simulation, tmp_path, "vcan", "driver_iface", "sim_iface", specs, MODEL_DIR / "config" / "motor_driver.simulation.yaml"
    )
    timing = yaml.safe_load(
        (tmp_path / "motor_sim.yaml").read_text(encoding="utf-8")
    )["motor_simulation"]["timing"]

    assert timing["can_period_ms"] == 0
    assert timing["feedback_period_ms"] == 0
    assert timing["stagger_ms"] == 0
    assert timing["effort_rate_hz"] == 0


def test_motor_sim_config_sdo_overrides_are_real_hardware_power_on_values(tmp_path):
    """sdo_overrides 本增量没有输入通路，写出的必须是真机初值本身。

    它不能被写成"从拓扑取"的样子：拓扑、motor_driver.simulation.yaml 与 launch 参数都不声明
    这两个键，`motor.get(...)` 恒等缺省值，却让生成的 YAML 看起来像有权威来源。
    通路随 SDO 从站增量一起接（ADR §6 的「保护被关掉」场景）。
    """
    module = _launch_module()
    simulation, specs = _bound_simulation(module)
    module._write_runtime_configs(
        simulation, tmp_path, "vcan", "driver_iface", "sim_iface", specs, MODEL_DIR / "config" / "motor_driver.simulation.yaml"
    )
    document = yaml.safe_load(
        (tmp_path / "motor_sim.yaml").read_text(encoding="utf-8")
    )["motor_simulation"]

    assert document["motors"]
    for motor in document["motors"]:
        assert motor["sdo_overrides"] == {"protection_enabled": 1, "direction": 0}


def test_multichannel_backend_launch_passes_routes_without_plant_dependency(tmp_path, monkeypatch):
    import json
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, ExecuteProcess
    from launch.utilities import perform_substitutions
    module = _launch_module()
    real_share = module.get_package_share_directory
    monkeypatch.setattr(module, 'get_package_share_directory', lambda name:
        str(MODEL_DIR.parents[1]) if name == 'robot_description' else real_share(name))
    runtime = tmp_path / 'runtime'; runtime.mkdir()
    monkeypatch.setattr(module.tempfile, 'mkdtemp', lambda **kwargs: str(runtime))
    rows = [{'bus': 0, 'transport': 'usbcanfd', 'device': 0, 'channel': 0, 'ids': '*'}]
    context = LaunchContext()
    context.launch_configurations.update(dict(model='full_body_robot', backend='gazebo',
        controller_mode='firmware', simulator_only='true', transport='multi',
        sim_channels_json=json.dumps(rows), start_web_host='false',
        start_micro_ros_agent='false', start_host_control='false'))
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument): action.execute(context)
    actions = module.launch_simulation(context)
    commands = [[perform_substitutions(context, part) for part in a.cmd]
                for a in actions if isinstance(a, ExecuteProcess)]
    command = next(c for c in commands if any('fdcan_motor_sim.py' in part for part in c))
    assert json.loads(command[command.index('--channels') + 1]) == rows
    assert '--gazebo' not in command
    assert '--interface' not in command and '--tty' not in command


@pytest.mark.parametrize('bridge_plant', [False, True])
def test_motor_backend_can_attach_to_a_separate_plant(tmp_path, monkeypatch, bridge_plant):
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, ExecuteProcess
    from launch.utilities import perform_substitutions
    module = _launch_module()
    real_share = module.get_package_share_directory
    monkeypatch.setattr(module, 'get_package_share_directory', lambda name:
        str(MODEL_DIR.parents[1]) if name == 'robot_description' else real_share(name))
    runtime = tmp_path / 'runtime'; runtime.mkdir()
    monkeypatch.setattr(module.tempfile, 'mkdtemp', lambda **kwargs: str(runtime))
    context = LaunchContext()
    context.launch_configurations.update(dict(model='full_body_robot', backend='gazebo',
        controller_mode='firmware', simulator_only='true', transport='multi',
        bridge_plant=str(bridge_plant).lower(),
        sim_channels_json='[{"bus":0,"transport":"usbcanfd","device":0,"channel":0,"ids":"*"}]',
        start_web_host='false', start_micro_ros_agent='false', start_host_control='false'))
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument): action.execute(context)
    actions = module.launch_simulation(context)
    commands = [[perform_substitutions(context, part) for part in a.cmd]
                for a in actions if isinstance(a, ExecuteProcess)]
    command = next(c for c in commands if any('fdcan_motor_sim.py' in part for part in c))
    assert ('--gazebo' in command) == bridge_plant


def test_full_body_hil_launch_uses_position_inputs_and_cad_types(tmp_path, monkeypatch):
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
    from launch.utilities import perform_substitutions
    module = _launch_module()
    real_share = module.get_package_share_directory
    description = MODEL_DIR.parents[1]
    monkeypatch.setattr(module, 'get_package_share_directory', lambda name:
        str(description) if name == 'robot_description' else real_share(name))
    runtime = tmp_path / 'runtime'; runtime.mkdir()
    monkeypatch.setattr(module.tempfile, 'mkdtemp', lambda **kwargs: str(runtime))
    context = LaunchContext()
    context.launch_configurations.update(dict(model='full_body_robot', backend='mujoco',
        controller_mode='firmware', transport='multi',
        sim_channels_json='[{"bus":0,"transport":"usbcanfd","device":0,"channel":0,"ids":"*"}]',
        start_web_host='false', start_micro_ros_agent='false', start_host_control='false'))
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument): action.execute(context)
    actions = module.launch_simulation(context)
    plant = next(a for a in actions if isinstance(a, IncludeLaunchDescription))
    arguments = dict(plant.launch_arguments)
    assert arguments['mujoco_model'] == str(description / 'models/full_body_robot/mujoco/full_body_robot.torque.xml')
    assert arguments['position_input'] == 'false'
    assert len(arguments['joint_names'].split(',')) == 37
    commands = [[perform_substitutions(context, part) for part in a.cmd]
                for a in actions if isinstance(a, ExecuteProcess)]
    command = next(c for c in commands if any('fdcan_motor_sim.py' in part for part in c))
    assert command[command.index('--vaxor') + 1] == '13,14,22,23,30,37'
    assert command[command.index('--cerb-r58') + 1] == '1,2,3,4,5,8,9,17,18,24,25,26,31,32,33'
    joint_map = command[command.index('--joint-map') + 1]
    assert '2:waist_flange_plus_x' in joint_map and '13:left_wrist_flange_proximal' in joint_map
    assert '--gazebo' in command
    assert command[command.index('--gazebo-control-mode') + 1] == 'effort'
    assert command[command.index('--fb-period-ms') + 1] == '40'
    driver = yaml.safe_load(Path(command[command.index('--driver-file') + 1]).read_text())['motor_hardware']
    assert len(driver['motors']) == 37
    assert driver['motors']['motor_13']['type'] == 'vaxor_2550'


def test_multibus_firmware_keeps_all_logical_buses_for_transmission(tmp_path):
    module = _launch_module()
    original = MODEL_DIR / 'config/motor_driver.simulation.yaml'
    simulation, specs = _bound_simulation(module)
    source = yaml.safe_load(original.read_text())
    hardware = source['motor_hardware']
    hardware['motor_specs_file'] = str(specs)
    transmissions = module._absolute_transmissions_file(original)
    if transmissions is not None:hardware['transmissions_file'] = str(transmissions)
    hardware['buses']['second'] = dict(hardware['buses']['arm'])
    last_name = simulation['motors'][-1]['name']
    hardware['motors'][last_name]['bus'] = 'second'
    config = tmp_path/'source.yaml';config.write_text(yaml.safe_dump(source))
    raw = module._load_simulation(MODEL_DIR/'config/simulation_topology.yaml')
    bound = module._bind_motor_topology(raw, config, specs)
    assert bound['buses'] == ['arm','second']
    _, driver = module._write_runtime_configs(bound,tmp_path,'multi','mcu','mcu',specs,config)
    output = yaml.safe_load(driver.read_text())['motor_hardware']
    assert set(output['buses']) == {'arm','second'}
    assert output['motors'][last_name]['bus'] == 'second'


def test_load_motor_param_mit_overrides_applies_templates_and_all_five_scales():
    module = _launch_module()
    overrides = module._load_motor_param_mit_overrides(MODEL_DIR)
    assert overrides[1] == {
        'mit_position_limit_rad': 3.14,
        'mit_velocity_limit_rad_s': 3.14,
        'mit_kp_limit': 100.0,
        'mit_kd_limit': 20.0,
        'mit_torque_limit_nm': 45.0,
    }
    assert overrides[6] == {
        'mit_position_limit_rad': 3.14,
        'mit_velocity_limit_rad_s': 3.14,
        'mit_kp_limit': 50.0,
        'mit_kd_limit': 10.0,
        'mit_torque_limit_nm': 12.0,
    }
    for vaxor_id in (13, 14, 22, 23, 30, 37):
        assert vaxor_id not in overrides

    simulation = module._load_simulation(MODEL_DIR / 'config/simulation_topology.yaml')
    driver = MODEL_DIR / 'config/motor_driver.simulation.yaml'
    specs = module._resolve_motor_specs_path(driver)
    bound = module._bind_motor_topology(simulation, driver, specs, overrides)
    by_id = {m['id']: m for m in bound['motors']}
    assert by_id[1]['mit_torque_limit_nm'] == pytest.approx(45.0)
    assert by_id[1]['mit_kp_limit'] == pytest.approx(100.0)
    assert by_id[1]['mit_kd_limit'] == pytest.approx(20.0)
    assert by_id[1]['mit_position_limit_rad'] == pytest.approx(3.14)
    assert by_id[1]['mit_velocity_limit_rad_s'] == pytest.approx(3.14)
    assert by_id[6]['mit_torque_limit_nm'] == pytest.approx(12.0)
    assert by_id[6]['mit_kp_limit'] == pytest.approx(50.0)
    assert by_id[6]['mit_kd_limit'] == pytest.approx(10.0)
