"""模型枚举、映射优先级、传动元数据与非法配置的只读回归测试。"""

from __future__ import annotations

from pathlib import Path

import pytest

from web_host.models import (
    enumerate_arm_models,
    has_joint_mapping_source,
    model_motor_params,
    motor_library,
    model_transmissions,
    simulation_model_joints,
    sync_motor_params_yaml,
)

PKG = Path(__file__).resolve().parent.parent


def test_full_body_topology_covers_all_confirmed_ids_without_enabling_hardware(tmp_path):
    import shutil
    import xml.etree.ElementTree as ET
    root = PKG.parent / 'robot_description/models'
    source = root / 'full_body_robot'
    directory = tmp_path / 'full_body_robot'
    (directory / 'config').mkdir(parents=True)
    (directory / 'urdf').mkdir()
    shutil.copy(source / 'urdf/full_body_robot.urdf', directory / 'urdf')
    shutil.copy(source / 'config/motor_topology.yaml', directory / 'config')
    metadata = model_transmissions('full_body_robot', tmp_path)
    groups = metadata['groups']
    assert metadata['mapping_kind'] == 'topology'
    assert metadata['hardware_ready'] is False
    assert metadata['driver_file'] == '' and metadata['policy_defaults'] == {}
    assert metadata['direct_joints'] == {}
    ids = [m['id'] for g in groups for m in g['motors']]
    assert len(ids) == 37 and set(ids) == set(range(1, 38))
    joints = [j for g in groups for j in g['joints']]
    urdf = ET.parse(root / 'full_body_robot/urdf/full_body_robot.urdf').getroot()
    assert len(joints) == len(set(joints)) == 37
    assert set(joints) == {j.get('name') for j in urdf.findall('joint') if j.get('type') != 'fixed'}
    coupled = [g for g in groups if len(g['motors']) == 2]
    assert len(coupled) == 6 and len(groups) == 31
    waist = next(g for g in coupled if g['name'] == 'waist')
    assert [m['id'] for m in waist['motors']] == [2, 3]
    assert waist['joints'] == ['waist_pitch', 'waist_roll']
    assert all(not g['direct_mapping'] for g in groups)

    calibrated = model_transmissions('full_body_robot', root)
    assert calibrated['driver_file'].endswith('motor_driver.yaml')
    assert calibrated['policy_defaults']
    assert len(calibrated['groups']) == 31
    assert len([g for g in calibrated['groups'] if len(g['motors']) == 2]) == 6


def test_model_motor_params_returns_37_excel_motors():
    from collections import Counter
    root = PKG.parent / 'robot_description/models'
    payload = model_motor_params('full_body_robot', root)
    assert payload['model'] == 'full_body_robot'
    assert len(payload['motors']) == 37
    assert Counter(m['template'] for m in payload['motors']) == {
        'vaxor_2550': 6, 'cerb_r58_101': 15, 'cerb_r48_101': 16,
    }
    by_id = {m['id']: m['joint'] for m in payload['motors']}
    assert by_id[1] == 'waist_yaw'
    assert by_id[2] == 'waist_pitch'
    assert by_id[3] == 'waist_roll'
    assert by_id[37] == 'right_ankle_roll'


@pytest.mark.parametrize('fault', ['unconfirmed_id', 'duplicate_id', 'boolean_id',
                                  'missing_motor', 'duplicate_joint', 'unknown_joint',
                                  'overlapping_group', 'missing_group'])
def test_topology_rejects_invalid_ids_and_incomplete_or_ambiguous_groups(tmp_path, fault):
    import shutil
    import yaml
    source = PKG.parent / 'robot_description/models/full_body_robot'
    directory = tmp_path / 'full_body_robot'
    (directory / 'config').mkdir(parents=True)
    (directory / 'urdf').mkdir()
    shutil.copy(source / 'urdf/full_body_robot.urdf', directory / 'urdf')
    document = yaml.safe_load((source / 'config/motor_topology.yaml').read_text())
    motors, groups = document['motors'], document['differential_groups']
    if fault == 'unconfirmed_id': motors[1]['can_node_id'] = None
    elif fault == 'duplicate_id': motors[2]['can_node_id'] = 1
    elif fault == 'boolean_id': motors[1]['can_node_id'] = True
    elif fault == 'missing_motor': del motors[37]
    elif fault == 'duplicate_joint': motors[8]['joint'] = motors[1]['joint']
    elif fault == 'unknown_joint': motors[8]['joint'] = 'missing_joint'
    elif fault == 'overlapping_group': groups['waist']['motor_numbers'] = [1, 3]
    elif fault == 'missing_group': del groups['waist']
    (directory / 'config/motor_topology.yaml').write_text(yaml.safe_dump(document))
    with pytest.raises(ValueError):
        model_transmissions('full_body_robot', tmp_path)


def test_invalid_driver_does_not_fall_back_to_topology(tmp_path, monkeypatch):
    import robot_transmission
    config = tmp_path / 'robot/config'
    config.mkdir(parents=True)
    (config / 'motor_driver.yaml').write_text('invalid driver')
    (config / 'motor_topology.yaml').write_text('motors: {}')
    class BadModel:
        @staticmethod
        def load(path):
            raise ValueError('bad driver')
    monkeypatch.setattr(robot_transmission, 'Model', BadModel)
    with pytest.raises(ValueError, match='bad driver'):
        model_transmissions('robot', tmp_path)


# --- 枚举：臂视图候选 --------------------------------------------------------

def test_enumerate_arm_models_uses_root(tmp_path: Path) -> None:
    renderable = tmp_path / 'demo'
    (renderable / 'urdf').mkdir(parents=True)
    (renderable / 'urdf' / 'demo.urdf').write_text('<robot/>', encoding='utf-8')
    (tmp_path / 'no_urdf').mkdir()
    assert enumerate_arm_models(tmp_path) == ['demo']


# --- 映射：解析顺序 ① 模型自带驱动配置 ---------------------------------------

@pytest.mark.parametrize('bad', ['', '..', '../etc', 'a/b', 'nope_does_not_exist'])
def test_model_joints_rejects_bad_model_names(bad: str) -> None:
    """非法模型名必须显式报错，不能悄悄返回空表或读到目录外。"""
    with pytest.raises(ValueError):
        simulation_model_joints(bad)


def test_model_driver_yaml_wins_over_topology(tmp_path: Path,
                                              monkeypatch: pytest.MonkeyPatch) -> None:
    """① 存在时不回查权威配置（id 与 joint 同在一处，一步到位）。"""
    model = tmp_path / 'models' / 'demo'
    (model / 'config').mkdir(parents=True)
    (model / 'config' / 'motor_driver.yaml').write_text(
        'motor_hardware:\n  motors:\n    a: {id: 5, joint: j5}\n',
        encoding='utf-8')
    (model / 'config' / 'simulation_topology.yaml').write_text(
        'simulation:\n  motors:\n    - motor: a\n      joint: other\n',
        encoding='utf-8')

    def failing_share(name):
        raise AssertionError('driver yaml 存在时不该回查 %s' % name)

    monkeypatch.setattr(
        'web_host.models.get_package_share_directory', failing_share)

    assert simulation_model_joints('demo', root=tmp_path / 'models') == {
        5: 'j5'}


# --- 映射：解析顺序 ② 拓扑 × 权威驱动配置 ------------------------------------

def _fake_mhi_share(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    mhi = tmp_path / 'mhi' / 'config'
    mhi.mkdir(parents=True, exist_ok=True)
    (mhi / 'motor_driver.yaml').write_text(
        'motor_hardware:\n'
        '  motors:\n'
        '    right_shoulder_yaw: {id: 1}\n'
        '    right_wrist_pitch: {id: 8}\n',
        encoding='utf-8')

    def fake_share(name):
        assert name == 'motor_hardware_interface'
        return str(tmp_path / 'mhi')

    monkeypatch.setattr('web_host.models.get_package_share_directory', fake_share)


def test_model_joints_falls_back_to_topology_plus_authoritative_driver(
        tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """仅拓扑的模型（无 motor_driver.yaml）：joint 来自拓扑，id 回查权威配置。"""
    model = tmp_path / 'models' / 'demo_arm'
    (model / 'config').mkdir(parents=True)
    (model / 'config' / 'simulation_topology.yaml').write_text(
        'simulation:\n'
        '  motors:\n'
        '    - motor: right_shoulder_yaw\n      joint: joint_link1\n'
        '    - motor: right_wrist_pitch\n      joint: joint_link6\n',
        encoding='utf-8')
    _fake_mhi_share(tmp_path, monkeypatch)

    assert simulation_model_joints('demo_arm', root=tmp_path / 'models') == {
        1: 'joint_link1', 8: 'joint_link6'}


def test_model_joints_rejects_topology_motor_missing_from_driver(
        tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    model = tmp_path / 'models' / 'demo_arm'
    (model / 'config').mkdir(parents=True)
    (model / 'config' / 'simulation_topology.yaml').write_text(
        'simulation:\n'
        '  motors:\n'
        '    - motor: unknown_motor\n      joint: joint_link1\n',
        encoding='utf-8')
    _fake_mhi_share(tmp_path, monkeypatch)

    with pytest.raises(ValueError, match='unknown_motor'):
        simulation_model_joints('demo_arm', root=tmp_path / 'models')


def test_model_joints_rejects_model_without_any_config(tmp_path: Path) -> None:
    (tmp_path / 'models' / 'empty_model').mkdir(parents=True)
    with pytest.raises(ValueError, match='motor_driver.yaml'):
        simulation_model_joints('empty_model', root=tmp_path / 'models')


# --- 映射来源判据：区分「没配」与「配错了」----------------------------------

def test_has_joint_mapping_source_needs_config_not_just_urdf(tmp_path: Path) -> None:
    """只有主 URDF 的模型（预览件）算「没配」，不算契约缺项。

    臂视图候选的判据只有主 URDF，映射另要 config 里的文件——两者本就不一致，
    页面选到这类模型时退回内置兜底表。集成测试靠本判据跳过它们。
    """
    models_root = tmp_path / 'models'
    (models_root / 'preview' / 'urdf').mkdir(parents=True)
    (models_root / 'preview' / 'urdf' / 'preview.urdf').write_text(
        '<robot/>', encoding='utf-8')
    assert enumerate_arm_models(models_root) == ['preview'], '前提：它确实可枚举'
    assert not has_joint_mapping_source('preview', root=models_root)

    (models_root / 'preview' / 'config').mkdir()
    (models_root / 'preview' / 'config' / 'simulation_topology.yaml').write_text(
        'simulation:\n  motors: []\n', encoding='utf-8')
    assert has_joint_mapping_source('preview', root=models_root), '有拓扑就算配了'


@pytest.mark.parametrize('bad', ['', '..', '../etc', 'a/b', 'nope_does_not_exist'])
def test_has_joint_mapping_source_rejects_bad_names(bad: str) -> None:
    """非法/不存在的模型名一律 False——不能借它读到目录外。"""
    assert not has_joint_mapping_source(bad)


# --- 与真实源码树的集成（臂视图 model_dir 可指源码目录）----------------------

def test_model_joints_cover_source_tree_arm_models() -> None:
    """源码树里每个**配了映射**的可渲染模型都必须取得到映射。

    臂视图的模型候选由 model_dir 指向的目录枚举（可指源码树，改模型不必重构建）；
    新模型常常先有拓扑、后补 motor_driver.yaml——解析顺序的②就是为它们准备的。

    只跳过 `has_joint_mapping_source` 为假的模型（预览件：只有 URDF，页面上本来
    就退回内置兜底表）。配了文件却解析不出来的仍报红——那是契约缺项，不是预览。
    """
    from ament_index_python.packages import get_package_share_directory
    try:
        get_package_share_directory('motor_hardware_interface')
    except Exception:
        pytest.skip('motor_hardware_interface 未安装：② 回退路径的前提不成立')

    models_root = PKG.parent / 'robot_description' / 'models'
    if not models_root.is_dir():
        pytest.skip('源码树没有 robot_description/models')
    models = enumerate_arm_models(models_root)
    if not models:
        pytest.skip('源码树没有可渲染模型')
    checked = 0
    for model in models:
        if not has_joint_mapping_source(model, root=models_root):
            continue
        joints = simulation_model_joints(model, root=models_root)
        assert joints, f'{model} 取不出 id→关节映射'
        for motor_id, joint in joints.items():
            assert isinstance(motor_id, int) and motor_id > 0
            assert isinstance(joint, str) and joint, f'{model} 的 id {motor_id} 关节名为空'
        checked += 1
    assert checked, '一个配了映射的模型都没查到：本用例已空转，检查枚举判据'


def test_model_joints_covers_installed_arm_models() -> None:
    """安装树（默认 root）里每个配了映射的可渲染模型也必须能取到映射。"""
    models = enumerate_arm_models()
    if not models:
        pytest.skip('安装树里没有可渲染模型，测试前提不成立')
    checked = 0
    for model in models:
        if not has_joint_mapping_source(model):
            continue
        joints = simulation_model_joints(model)
        assert joints, f'{model} 取不出 id→关节映射'
        checked += 1
    assert checked, '一个配了映射的模型都没查到：本用例已空转，检查枚举判据'


# --- 型号库：设备页折算设备端原值 ---------------------------------------------

def test_motor_library_exposes_gear_ratio_keyed_by_topology_model() -> None:
    """设备页用减速比把关节侧 rad/s 折成**电机端 RPM**（设备对象 0x6080 存电机端量）。

    键必须与固件 Profile 的 .model_name / 拓扑的 model_name 同源——对不上就静默
    不显示设备端值，看起来像"页面没做"。
    """
    lib = motor_library()
    for name in ('cerb_r48_101', 'cerb_r58_101', 'vaxor_2550'):
        assert name in lib, f'型号库缺 {name}：设备页的设备端 RPM 折算会静默失效'
    assert lib['cerb_r48_101']['gear_ratio'] == 101
    assert lib['cerb_r58_101']['gear_ratio'] == 101
    assert lib['vaxor_2550']['gear_ratio'] == 50
    assert lib['cerb_r58_101']['protocol'] == 'cerb'


@pytest.mark.parametrize('hardware_installed', [False, True],
                         ids=['without-hardware', 'stale-hardware-copy'])
def test_motor_library_reads_robot_description(
        tmp_path: Path, monkeypatch: pytest.MonkeyPatch, hardware_installed: bool) -> None:
    # 隔离 ament 索引，避免已有安装树或硬件包的旧副本掩盖型号库归属错误。
    prefix = tmp_path / 'install'
    index = prefix / 'share/ament_index/resource_index/packages'
    index.mkdir(parents=True)
    (index / 'robot_description').touch()
    config = prefix / 'share/robot_description/config'
    config.mkdir(parents=True)
    (config / 'motor.yaml').write_text(
        'motor_types:\n  demo:\n    protocol: cerb\n'
        '    parameters: {gear_ratio: 101, rated_torque_nm: 20.0}\n', encoding='utf-8')
    if hardware_installed:
        (index / 'motor_hardware_interface').touch()
        old_config = prefix / 'share/motor_hardware_interface/config'
        old_config.mkdir(parents=True)
        (old_config / 'motor.yaml').write_text(
            'motor_types:\n  demo:\n    protocol: legacy\n'
            '    parameters: {gear_ratio: 1}\n', encoding='utf-8')
    monkeypatch.setenv('AMENT_PREFIX_PATH', str(prefix))

    assert motor_library() == {
        'demo': {'protocol': 'cerb', 'gear_ratio': 101, 'rated_torque_nm': 20.0}}


@pytest.mark.parametrize('default_installed', [False, True],
                         ids=['without-default', 'with-default'])
def test_motor_library_explicit_root_wins(
        tmp_path: Path, monkeypatch: pytest.MonkeyPatch, default_installed: bool) -> None:
    if default_installed:
        index = tmp_path / 'share/ament_index/resource_index/packages'
        index.mkdir(parents=True)
        (index / 'robot_description').touch()
        config = tmp_path / 'share/robot_description/config'
        config.mkdir(parents=True)
        (config / 'motor.yaml').write_text(
            'motor_types:\n  default:\n    parameters: {gear_ratio: 101}\n', encoding='utf-8')
    monkeypatch.setenv('AMENT_PREFIX_PATH', str(tmp_path))
    (tmp_path / 'motor.yaml').write_text(
        'motor_types:\n  custom:\n    parameters: {gear_ratio: 30}\n', encoding='utf-8')

    assert motor_library(tmp_path) == {'custom': {'protocol': 'custom', 'gear_ratio': 30}}


@pytest.mark.parametrize('hardware_installed', [False, True],
                         ids=['no-packages', 'hardware-only'])
def test_motor_library_missing_package_is_empty(
        tmp_path: Path, monkeypatch: pytest.MonkeyPatch, hardware_installed: bool) -> None:
    if hardware_installed:
        index = tmp_path / 'share/ament_index/resource_index/packages'
        index.mkdir(parents=True)
        (index / 'motor_hardware_interface').touch()
        config = tmp_path / 'share/motor_hardware_interface/config'
        config.mkdir(parents=True)
        (config / 'motor.yaml').write_text(
            'motor_types:\n  legacy:\n    parameters: {gear_ratio: 1}\n', encoding='utf-8')
    monkeypatch.setenv('AMENT_PREFIX_PATH', str(tmp_path))
    assert motor_library() == {}


def test_motor_library_missing_root_is_empty(tmp_path: Path) -> None:
    """取不到型号库要退化成空表（页面不显示该列），不能抛。"""
    assert motor_library(tmp_path) == {}


def test_declared_invalid_transmission_metadata_cannot_use_legacy_alias(tmp_path: Path) -> None:
    config = tmp_path / "demo" / "config"
    config.mkdir(parents=True)
    (config / "motor_driver.yaml").write_text(
        "motor_hardware:\n  transmissions_file: missing.yaml\n  motors:\n    a: {id: 1, joint: yaw}\n")
    with pytest.raises(ValueError, match="传动组"):
        model_transmissions("demo", tmp_path)


def test_sync_motor_params_yaml_updates_overrides_cleans_defaults_and_mirrors(tmp_path: Path) -> None:
    import shutil
    import yaml

    src_yaml = PKG.parent / "robot_description/models/full_body_robot/config/motor_params.yaml"
    ws = tmp_path / "ws"
    install_cfg = ws / "install/robot_description/share/robot_description/models/full_body_robot/config"
    src_cfg = ws / "src/robot_description/models/full_body_robot/config"
    install_cfg.mkdir(parents=True)
    src_cfg.mkdir(parents=True)
    shutil.copy(src_yaml, install_cfg / "motor_params.yaml")
    shutil.copy(src_yaml, src_cfg / "motor_params.yaml")
    init_doc = yaml.safe_load(src_yaml.read_text(encoding="utf-8"))
    next(m for m in init_doc["motors"] if m["id"] == 1)["overrides"] = {}
    tpl = init_doc["templates"]["cerb_r58_101"]
    clean_text = yaml.safe_dump(init_doc, sort_keys=False, allow_unicode=True)
    (install_cfg / "motor_params.yaml").write_text(clean_text, encoding="utf-8")
    (src_cfg / "motor_params.yaml").write_text(clean_text, encoding="utf-8")

    models_root = ws / "install/robot_description/share/robot_description/models"
    res = sync_motor_params_yaml(
        "full_body_robot",
        [
            {"motor_id": 1, "field": 8, "value": 1200.0},
            {"motor_id": 1, "field": 9, "value": 250.0},
            {"motor_id": 1, "field": 6, "value": 150.0},
            {"motor_id": 1, "field": 5, "value": 1.0},
            {"motor_id": 1, "field": 4, "value": 0.0},
            {"motor_id": 1, "field": 0, "value": -1.5},
        ],
        root=models_root,
    )
    assert res["synced"] is True
    assert res["updated"] == 6
    assert len(res["paths"]) == 2

    for cfg in (install_cfg / "motor_params.yaml", src_cfg / "motor_params.yaml"):
        doc = yaml.safe_load(cfg.read_text(encoding="utf-8"))
        m1 = next(m for m in doc["motors"] if m["id"] == 1)
        assert m1["overrides"] == {
            "kp_max": 1200.0,
            "kd_max": 250.0,
            "t_max": 150.0,
            "direction": 1,
            "limit_protect": False,
            "pos_min": -1.5,
        }

    # 恢复 kp_max/kd_max 到模板默认值后，overrides 中对应键应被清理。
    res2 = sync_motor_params_yaml(
        "full_body_robot",
        [
            {"motor_id": 1, "field": 8, "value": float(tpl["kp_max"])},
            {"motor_id": 1, "field": 9, "value": float(tpl["kd_max"])},
        ],
        root=models_root,
    )
    assert res2["synced"] is True
    doc2 = yaml.safe_load((src_cfg / "motor_params.yaml").read_text(encoding="utf-8"))
    m1_after = next(m for m in doc2["motors"] if m["id"] == 1)
    assert "kp_max" not in m1_after["overrides"]
    assert "kd_max" not in m1_after["overrides"]
    assert m1_after["overrides"]["t_max"] == 150.0


def test_bff_execute_config_syncs_motor_params_yaml_only_on_param_set_success(tmp_path: Path) -> None:
    import shutil
    import yaml
    from fastapi.testclient import TestClient
    from web_host.bff.app import create_app
    from web_host.bff.ros_gateway import MockRosGateway

    src_yaml = PKG.parent / "robot_description/models/full_body_robot/config/motor_params.yaml"
    model_dir = tmp_path / "desc"
    cfg_dir = model_dir / "models/full_body_robot/config"
    cfg_dir.mkdir(parents=True)
    shutil.copy(src_yaml, cfg_dir / "motor_params.yaml")
    initial_overrides = dict(
        next(m for m in yaml.safe_load((cfg_dir / "motor_params.yaml").read_text(encoding="utf-8"))["motors"] if m["id"] == 1)["overrides"]
    )

    gw = MockRosGateway()
    next_result = {"result": {"status": 1, "failed_targets": 0}}
    gw.register_service_handler("/motor/execute_config", lambda _req: next_result)
    app = create_app(
        ros_gateway=gw,
        web_root=tmp_path / "web",
        model_dir=str(model_dir),
        motion_data_dir=tmp_path / "data",
        control_mode="bench",
        robot_model="full_body_robot",
    )
    with TestClient(app) as client:
        lease = client.post("/api/control/lease/acquire", json={"client_id": "c1"}).json()
        headers = {"X-Client-Id": "c1", "X-Lease-Token": lease["token"]}

        # 失败的 PARAM_SET 不应改写 YAML。
        next_result["result"] = {"status": 2, "failed_targets": 1}
        r_fail = client.post(
            "/api/motor/config",
            headers=headers,
            json={
                "model": "full_body_robot",
                "request": {
                    "kind": 0,
                    "param_targets": [{"motor_id": 1, "field": 8, "value": 999.0}],
                },
            },
        )
        assert r_fail.status_code == 200
        doc = yaml.safe_load((cfg_dir / "motor_params.yaml").read_text(encoding="utf-8"))
        assert next(m for m in doc["motors"] if m["id"] == 1)["overrides"] == initial_overrides

        # 非 PARAM_SET（kind != 0）不应改写 YAML。
        next_result["result"] = {"status": 1, "failed_targets": 0}
        client.post(
            "/api/motor/config",
            headers=headers,
            json={
                "model": "full_body_robot",
                "request": {
                    "kind": 5,
                    "param_targets": [{"motor_id": 1, "field": 8, "value": 999.0}],
                },
            },
        )
        doc = yaml.safe_load((cfg_dir / "motor_params.yaml").read_text(encoding="utf-8"))
        assert next(m for m in doc["motors"] if m["id"] == 1)["overrides"] == initial_overrides

        # 成功的 PARAM_SET 同步写回 overrides。
        r_ok = client.post(
            "/api/motor/config",
            headers=headers,
            json={
                "model": "full_body_robot",
                "request": {
                    "kind": 0,
                    "param_targets": [{"motor_id": 1, "field": 8, "value": 999.0}],
                },
            },
        )
        assert r_ok.status_code == 200
        doc = yaml.safe_load((cfg_dir / "motor_params.yaml").read_text(encoding="utf-8"))
        assert next(m for m in doc["motors"] if m["id"] == 1)["overrides"] == {**initial_overrides, "kp_max": 999.0}


def test_bff_execute_config_syncs_targets_with_t_kp_kd_max(tmp_path: Path) -> None:
    import yaml
    from fastapi.testclient import TestClient
    from web_host.bff.app import create_app
    from web_host.bff.ros_gateway import MockRosGateway

    model_dir = tmp_path / "desc"
    cfg_dir = model_dir / "models/demo_robot/config"
    cfg_dir.mkdir(parents=True)
    (cfg_dir / "motor_params.yaml").write_text(
        yaml.safe_dump({
            "schema_version": 1,
            "templates": {
                "cerb_r48_101": {
                    "pos_min": -3.14, "pos_max": 3.14, "vel_limit": 10.0,
                    "torque_limit": 10.0, "limit_protect": True, "direction": 0,
                    "t_max": 100.0, "kp_max": 500.0, "kd_max": 50.0,
                },
            },
            "motors": [
                {"id": 1, "joint": "j1", "template": "cerb_r48_101", "overrides": {}},
            ],
        }, sort_keys=False),
        encoding="utf-8",
    )

    gw = MockRosGateway()
    gw.register_service_handler("/motor/execute_config", lambda _req: {"result": {"status": 1, "failed_targets": 0}})
    app = create_app(
        ros_gateway=gw,
        web_root=tmp_path / "web",
        model_dir=str(model_dir),
        motion_data_dir=tmp_path / "data",
        control_mode="bench",
        robot_model="demo_robot",
    )
    with TestClient(app) as client:
        lease = client.post("/api/control/lease/acquire", json={"client_id": "c1"}).json()
        headers = {"X-Client-Id": "c1", "X-Lease-Token": lease["token"]}
        r = client.post(
            "/api/motor/config",
            headers=headers,
            json={
                "model": "demo_robot",
                "request": {
                    "kind": 0,
                    "count": 3,
                    "targets": [
                        {"motor_id": 1, "field": 6, "value": 300.0},
                        {"motor_id": 1, "field": 8, "value": 2500.0},
                        {"motor_id": 1, "field": 9, "value": 500.0},
                    ],
                },
            },
        )
        assert r.status_code == 200
        doc = yaml.safe_load((cfg_dir / "motor_params.yaml").read_text(encoding="utf-8"))
        assert next(m for m in doc["motors"] if m["id"] == 1)["overrides"] == {
            "t_max": 300.0,
            "kp_max": 2500.0,
            "kd_max": 500.0,
        }


def test_model_transmissions_marks_gravity_excluded_groups_and_ids(tmp_path):
    cfg = tmp_path / "demo_robot/config"
    cfg.mkdir(parents=True)
    (cfg / "motor_driver.yaml").write_text(
        "motor_hardware:\n"
        "  gravity_excluded_motor_ids: [1]\n"
        "  transmissions_file: transmissions.yaml\n"
        "  motors:\n"
        "    m1: {id: 1, joint: waist_yaw}\n"
        "    m2: {id: 2}\n"
        "    m3: {id: 3}\n"
        "    m4: {id: 4, joint: shoulder}\n",
        encoding="utf-8",
    )
    (cfg / "transmissions.yaml").write_text(
        "transmissions:\n"
        "  waist:\n"
        "    plugin: transmission_interface/DifferentialTransmission\n"
        "    actuators: [m2, m3]\n"
        "    joints: [waist_pitch, waist_roll]\n"
        "    actuator_reduction: [1, 1]\n"
        "    joint_reduction: [1, 1]\n",
        encoding="utf-8",
    )
    metadata = model_transmissions("demo_robot", tmp_path)
    by_name = {g["name"]: g for g in metadata["groups"]}
    assert by_name["direct_m1"].get("gravity_excluded") is True
    assert by_name["waist"].get("gravity_excluded") is True
    assert "gravity_excluded" not in by_name["direct_m4"]
    assert metadata["gravity_excluded_groups"] == ["waist", "direct_m1"]
    assert metadata["gravity_excluded_motor_ids"] == [1, 2, 3]
