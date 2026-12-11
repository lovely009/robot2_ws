"""管理选定模型的 ros2_control/TF 会话；启动不使能电机、不恢复旧目标。"""
import hashlib
from pathlib import Path
import re
import time
import xml.etree.ElementTree as ET

from firmware_msgs.msg import MotorSystemState
from robot_transmission import Model
import yaml

from .systemd_units import STATE_NAMES, UNIT_FEEDBACK, SystemdUnits, UnitState

MODEL_ENV = 'BENCH_FEEDBACK_MODEL'
CONTROL_ENV = 'BENCH_CONTROL_EXECUTION'
MOTORS_ENV = 'BENCH_CONTROL_MOTORS'
SESSION_ENV = 'BENCH_MCU_SESSION'
PUBLISH_ENV = 'BENCH_FEEDBACK_PUBLISH'
INVENTORY_SETTLE_S = 1.5
RUNNING_JITTER_GRACE_S = 0.5
BACKOFF_RETRY_S = 30.0
_MODEL = re.compile(r'[A-Za-z0-9][A-Za-z0-9_.-]*\Z')
_YAML_LOADER = getattr(yaml, 'CSafeLoader', yaml.SafeLoader)


def _header_stamp_ns(message):
    stamp = message.header.stamp
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


class FeedbackInventory:
    """只按连接和测量新鲜度选设备，使能或故障变化不改变会话集合。"""
    def __init__(self):
        self.message = None
        self.received = 0.
        self._neck_message = None
        self._neck_received = 0.
        self.last_reject_reason = ''
        self.last_reject_skew_ms = 0.0

    def observe(self, message, now_ns=None, now=None):
        now_ns = time.time_ns() if now_ns is None else now_ns
        now = time.monotonic() if now is None else now
        previous = self.message
        stamp_ns = _header_stamp_ns(message)
        skew_ns = now_ns - stamp_ns
        if message.schema_version != MotorSystemState.SCHEMA_VERSION or not message.session_id or not message.sequence or len(message.motors) > 37:
            self.last_reject_reason = 'schema'
            self.last_reject_skew_ms = skew_ns / 1_000_000.0
            return False
        if skew_ns < -20_000_000:
            self.last_reject_reason = 'clock_future'
            self.last_reject_skew_ms = skew_ns / 1_000_000.0
            return False
        if skew_ns > 300_000_000:
            self.last_reject_reason = 'source_stale'
            self.last_reject_skew_ms = skew_ns / 1_000_000.0
            return False
        if previous and (message.session_id < previous.session_id or
                (message.session_id == previous.session_id and
                 not 0 < (message.sequence - previous.sequence) % 2**32 < 2**31)):
            self.last_reject_reason = 'session_or_seq'
            self.last_reject_skew_ms = skew_ns / 1_000_000.0
            return False
        ids = [state.motor_id for state in message.motors]
        if len(set(ids)) != len(ids) or any(not 1 <= mid <= 64 for mid in ids):
            self.last_reject_reason = 'motor_id'
            self.last_reject_skew_ms = skew_ns / 1_000_000.0
            return False
        self.last_reject_reason = ''
        self.last_reject_skew_ms = 0.0
        self.message, self.received = message, now
        return True

    def observe_neck(self, message, now_ns=None, now=None):
        now_ns = time.time_ns() if now_ns is None else now_ns
        now = time.monotonic() if now is None else now
        if not message or not message.sequence:
            return False
        previous = self._neck_message
        stamp_ns = _header_stamp_ns(message)
        skew_ns = now_ns - stamp_ns
        if skew_ns < -20_000_000 or skew_ns > 300_000_000:
            return False
        if previous and (
            (message.session_id and previous.session_id and message.session_id < previous.session_id)
            or (message.session_id == previous.session_id
                and not 0 < (message.sequence - previous.sequence) % 2**32 < 2**31)
        ):
            return False
        self._neck_message, self._neck_received = message, now
        return True

    def current(self, now_ns=None, now=None):
        now_ns = time.time_ns() if now_ns is None else now_ns
        now = time.monotonic() if now is None else now
        ids = set()
        session_id = 0
        message = self.message
        if message:
            session_id = message.session_id
            age = now_ns - _header_stamp_ns(message)
            if 0 <= now - self.received <= .3 and -20_000_000 <= age <= 300_000_000:
                ids.update(
                    state.motor_id for state in message.motors
                    if state.online
                    and state.control_lifecycle not in (1, 10)
                    and state.state_age_ms + max(0, age) / 1_000_000 < 300
                )
        neck = self._neck_message
        if neck:
            neck_age = now_ns - _header_stamp_ns(neck)
            if (0 <= now - self._neck_received <= .3 and -20_000_000 <= neck_age <= 300_000_000
                    and (session_id == 0 or not neck.session_id or neck.session_id == session_id)):
                if session_id == 0 and neck.session_id:
                    session_id = neck.session_id
                for bit in range(8):
                    if (int(neck.online_mask) >> bit) & 1:
                        ids.add(38 + bit)
        return sorted(ids), session_id

    def faulted(self, now_ns=None, now=None):
        now_ns = time.time_ns() if now_ns is None else now_ns
        now = time.monotonic() if now is None else now
        message = self.message
        if not message:
            return []
        age = now_ns - _header_stamp_ns(message)
        if not 0 <= now-self.received <= .3 or not -20_000_000 <= age <= 300_000_000:
            return []
        return sorted(state.motor_id for state in message.motors
                      if state.online and (state.unified_fault_code != 0
                                           or state.vendor_fault_code != 0
                                           or state.control_lifecycle == 15))


class FirmwareFeedbackManager:
    def __init__(self, models_root: Path | None = None,
                 systemd: SystemdUnits | None = None, stop_control=lambda: None):
        if models_root is None:
            from .model_catalog import default_models_root
            models_root = default_models_root()
        self.models_root = Path(models_root) if models_root else None
        self._systemd = systemd or SystemdUnits()
        self._stop_control = stop_control
        self._desired = ''
        self._source = 'waiting'
        self._reason = '等待选择模型'
        self._error = ''
        self._attempt = None
        self._attempt_count = 0
        self._attempt_at = 0.
        self._healthy_since = None
        self._unhealthy_since = None
        self._health_at = 0.
        self._pending_inventory = None
        self._inventory_since = 0.
        self._validated_cache = None

    @staticmethod
    def validate_name(model: str) -> None:
        if not isinstance(model, str) or (model and not _MODEL.fullmatch(model)):
            raise ValueError('模型必须是单层目录名')

    def _model_files(self, model: str, simulation: bool = False):
        self.validate_name(model)
        if not self.models_root:
            raise ValueError('找不到模型根目录')
        base = self.models_root / model
        driver = base / 'config' / 'motor_driver.yaml'
        urdf = base / 'urdf' / f'{model}.urdf'
        simulation_driver = base / 'config' / 'motor_driver.simulation.yaml'
        host_hil_driver = base / 'config' / 'motor_driver.hil.yaml'
        if host_hil_driver.is_file():
            simulation_driver = host_hil_driver
        if simulation and simulation_driver.is_file():
            driver = simulation_driver
            control_urdf = base / 'urdf' / f'{model}.hil.urdf'
            urdf = control_urdf if control_urdf.is_file() else base / 'urdf' / f'{model}.standalone.urdf'
            if not urdf.is_file():
                raise ValueError(f'模型 {model} 的仿真 mapping 缺少 standalone URDF：{urdf}')
        return driver, urdf

    def _validate(self, model: str) -> None:
        driver, urdf = self._model_files(model)
        return self._validate_files(model, driver, urdf)

    def _validate_files(self, model: str, driver: Path, urdf: Path) -> None:
        if not driver.is_file() or not urdf.is_file():
            raise ValueError(f'模型 {model} 缺少电机配置或 URDF')
        transmission = Model.load(str(driver))
        ids = list(transmission.actuator_ids.values())
        if (not 0 < len(ids) <= 48 or len(set(ids)) != len(ids)
                or any(not 1 <= mid <= 64 for mid in ids)):
            raise ValueError('固件映射 motor_id 必须唯一、在 1..64 内且最多 48 台')
        joints = {j.get('name'): j for j in ET.parse(urdf).getroot().findall('joint')}
        for name in transmission.joint_names:
            joint = joints.get(name)
            if joint is None or joint.get('type') == 'fixed' or joint.find('mimic') is not None:
                raise ValueError(f'传动输出 {name} 必须是 URDF 独立活动关节')
        return transmission

    def _load_model_spec(self, model: str, driver: Path, urdf: Path):
        if type(self)._validate is not FirmwareFeedbackManager._validate or '_validate' in self.__dict__:
            # 保留既有 _validate(model) 扩展点；仅实际仿真 mapping 需要新路径。
            transmission = (self._validate_files(model, driver, urdf)
                            if driver.name in ('motor_driver.simulation.yaml', 'motor_driver.hil.yaml')
                            else self._validate(model))
            driver_doc = (
                yaml.load(driver.read_text(encoding='utf-8'), Loader=_YAML_LOADER) or {}
                if driver.is_file() else {}
            )
            disabled_groups = {
                str(g) for g in ((driver_doc.get('motor_hardware') or {}).get('disabled_groups') or [])
                if isinstance(g, str) and g
            }
            return transmission, disabled_groups
        if not driver.is_file() or not urdf.is_file():
            raise ValueError(f'模型 {model} 缺少电机配置或 URDF')
        driver_bytes = driver.read_bytes()
        urdf_bytes = urdf.read_bytes()
        cache_key = (
            model,
            str(driver),
            hashlib.sha256(driver_bytes).digest(),
            str(urdf),
            hashlib.sha256(urdf_bytes).digest(),
        )
        if self._validated_cache is not None and self._validated_cache[0] == cache_key:
            return self._validated_cache[1], self._validated_cache[2]
        transmission = self._validate_files(model, driver, urdf)
        driver_doc = yaml.load(driver_bytes.decode('utf-8'), Loader=_YAML_LOADER) or {}
        disabled_groups = {
            str(g) for g in ((driver_doc.get('motor_hardware') or {}).get('disabled_groups') or [])
            if isinstance(g, str) and g
        }
        self._validated_cache = (cache_key, transmission, disabled_groups)
        return transmission, disabled_groups

    def status(self) -> dict:
        unit = self._systemd.probe(UNIT_FEEDBACK)
        env = (self._systemd.environment(UNIT_FEEDBACK)
               if unit.state is not UnitState.ABSENT else {})
        return {'state': 'failed' if self._error else STATE_NAMES[unit.state],
                'model': env.get(MODEL_ENV, '') if unit.state is UnitState.RUNNING else '',
                'desired_model': self._desired, 'source': self._source,
                'execution': env.get(CONTROL_ENV, ''),
                'motor_ids': env.get(MOTORS_ENV, ''),
                'session_id': env.get(SESSION_ENV, '0'),
                'publishes_joint_states': env.get(PUBLISH_ENV, 'true') == 'true',
                'dds_profile': env.get('FASTRTPS_DEFAULT_PROFILES_FILE', ''),
                'reason': self._reason, 'error': self._error,
                'returncode': unit.returncode}

    def stop(self, *, reset_retry=True) -> None:
        self._stop_control()
        self._systemd.stop(UNIT_FEEDBACK)
        self._healthy_since = None
        self._unhealthy_since = None
        if reset_retry:
            self._attempt = None
            self._attempt_count = 0
            self._pending_inventory = None

    def observe_control_status(self, status):
        now = time.monotonic()
        if not 0 <= now-self._health_at < 2.5:
            self._healthy_since = self._unhealthy_since = None
        self._health_at = now
        ready = (isinstance(status, dict) and status.get('model') == self._desired
                 and status.get('feedback_fresh') is True
                 and status.get('controllers_ready') is True)
        if not ready:
            self._healthy_since = None
            if self._unhealthy_since is None:
                self._unhealthy_since = now
        elif self._healthy_since is None:
            self._healthy_since = now
        if ready:
            self._unhealthy_since = None

    def reconcile(self, model: str, agent_running: bool = False,
                  simulation_running: bool = False,
                  firmware_simulation: bool = False,
                  external_publishers: list[str] | None = None,
                  motor_ids: list[int] | None = None, session_id: int = 0,
                  faulted_motor_ids: list[int] | None = None) -> None:
        self._desired = model
        self._error = ''
        hil = simulation_running and firmware_simulation
        publish_states = not hil
        source, reason = 'firmware', 'MCU 反馈与 ros2_control 控制会话'
        if simulation_running and not hil:
            source, reason = 'simulation', '由仿真会话提供关节反馈'
        elif external_publishers:
            source, reason = 'external', '由外部关节源提供反馈'
        elif not model:
            source, reason = 'waiting', '等待选择模型'
        elif not agent_running:
            source, reason = 'waiting', '等待 Agent'
        self._source = 'simulation' if hil else source
        self._reason = f'仿真关节反馈；{reason}' if hil else reason
        if source != 'firmware':
            if self.status()['state'] != 'stopped':
                self.stop()
            self._attempt = None
            self._attempt_count = 0
            self._pending_inventory = None
            return
        status = self.status()
        try:
            driver, urdf = self._model_files(model, simulation=hil)
            transmission, disabled_groups = self._load_model_spec(model, driver, urdf)
            available = set(transmission.actuator_ids.values() if motor_ids is None else motor_ids)
            selected = sorted({transmission.actuator_ids[name]
                for group in transmission.groups
                if group.name not in disabled_groups
                and (driver.name == 'motor_driver.hil.yaml' or all(
                    transmission.actuator_ids[name] in available for name in group.actuators))
                for name in group.actuators if transmission.actuator_ids[name] in available})
            ids = ','.join(map(str, selected)) if (motor_ids is not None or disabled_groups) else ''
            session = str(session_id)
            profile = self.models_root / model / 'config' / 'fastdds_udp.xml'
            override_dds_profile = str(profile) if hil and profile.is_file() else ''
            inherited_dds_profile = getattr(self._systemd, '_environ', {}).get(
                'FASTRTPS_DEFAULT_PROFILES_FILE', '')
            dds_profile = override_dds_profile or inherited_dds_profile
            key = (model, ids, session, publish_states, dds_profile)
            now = time.monotonic()
            same_context = (
                status['model'] == model and status['execution'] == 'ros2_control'
                and (status['session_id'] == session or (session_id == 0 and motor_ids == []))
                and status['publishes_joint_states'] == publish_states
                and status['dds_profile'] == dds_profile)
            matching = (status['state'] == 'running' and same_context
                        and status['motor_ids'] == ids and bool(selected))
            # MCU 重启或控制来源切换立即释放旧控制权；在线集合抖动只延迟重建。
            if status['state'] == 'running' and not same_context:
                self.stop(reset_retry=False)
                status = self.status()
            # 管理器刚重启时 session=0 表示尚未收到首帧，不能据此撤销已运行的会话。
            if status['state'] == 'running' and session_id == 0 and motor_ids == []:
                self._pending_inventory = None
                self._reason = '等待首次电机反馈以确认现有会话'
                return
            if matching or motor_ids is None:
                self._pending_inventory = None
            else:
                if self._pending_inventory != key:
                    self._pending_inventory = key
                    self._inventory_since = now
                if now - self._inventory_since < INVENTORY_SETTLE_S:
                    if status['state'] != 'running':
                        self._source = 'simulation' if hil else 'waiting'
                    if status['state'] == 'running' and now - self._inventory_since < RUNNING_JITTER_GRACE_S:
                        return
                    detail = ''
                    if status['state'] == 'running' and status['motor_ids']:
                        running_ids = {int(x) for x in status['motor_ids'].split(',') if x}
                        selected_set = set(selected)
                        if not selected_set:
                            detail = '（反馈短暂超时）'
                        else:
                            diff = sorted(running_ids ^ selected_set)
                            if 0 < len(diff) <= 4:
                                detail = f'（波动：{"/".join(f"m{m}" for m in diff)}）'
                    self._reason = f'等待电机在线列表稳定{detail}'
                    return
            if not selected:
                if status['state'] != 'stopped':
                    self.stop(reset_retry=False)
                elif self._attempt is not None:
                    self._stop_control()
                self._attempt = None
                self._attempt_count = 0
                self._source = 'simulation' if hil else 'waiting'
                self._reason = ('等待新鲜电机反馈' if not motor_ids
                                else '等待完整传动组的电机反馈')
                return
            if self._attempt != key:
                self._attempt_count = 0
            if matching:
                if self._attempt != key:
                    self._attempt, self._attempt_at = key, now
                    return
                health_fresh = 0 <= now-self._health_at < 2.5
                if self._healthy_since is not None and health_fresh:
                    if now-self._healthy_since >= 5.:
                        self._attempt_count = 0
                    return
                # 进程存活不代表接口正常；给发现/控制器加载留时间，再重建失效会话。
                if now-self._attempt_at < 8. or (health_fresh and
                        (self._unhealthy_since is None or now-self._unhealthy_since < 3.)):
                    return
            if status['state'] != 'running' and faulted_motor_ids and any(
                    mid in faulted_motor_ids for mid in selected):
                self._source = 'simulation' if hil else 'waiting'
                self._reason = '等待电机故障清除'
                return
            if self._attempt == key:
                if self._attempt_count >= 3:
                    if now - self._attempt_at < BACKOFF_RETRY_S:
                        self._error = (
                            f'模型 {model} 的关节反馈连续启动失败，将在 '
                            f'{int(BACKOFF_RETRY_S)} 秒后自动重试；请检查反馈日志'
                        )
                        return
                elif now - self._attempt_at < 3.:
                    self._error = f'模型 {model} 的关节反馈中断，正在等待重试'
                    return
            if status['state'] != 'stopped':
                self.stop(reset_retry=False)
            else:
                self._stop_control()
            self._attempt = key
            self._attempt_count += 1
            self._attempt_at = now
            self._healthy_since = None
            self._unhealthy_since = None
            col_enabled_arg = 'false'
            if hil:
                from motor_hardware_interface.self_collision_pusher import resolve_collision_assets
                col_u, _ = resolve_collision_assets(urdf)
                if col_u:
                    col_enabled_arg = 'true'
            self._systemd.start(UNIT_FEEDBACK, [
                'ros2', 'launch', 'motor_hardware_interface', 'host_trajectory.launch.py',
                f'model:={model}', f'motor_ids:={ids}',
                f'motor_config_file:={driver}', f'urdf_file:={urdf}',
                'start_controllers:=false',
                f'collision_enabled:={col_enabled_arg}',
                f'publish_joint_states:={str(publish_states).lower()}',
                f'publish_robot_state:={str(publish_states).lower()}',
            ], auto=True, session_env={MODEL_ENV: model, CONTROL_ENV: 'ros2_control',
                                      MOTORS_ENV: ids, SESSION_ENV: session,
                                      PUBLISH_ENV: str(publish_states).lower(),
                                      **({'FASTRTPS_DEFAULT_PROFILES_FILE': override_dds_profile}
                                         if override_dds_profile else {})})
        except (ValueError, OSError, RuntimeError, ET.ParseError) as exc:
            self.stop(reset_retry=False)
            self._error = str(exc)
