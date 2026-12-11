"""Schema 8 原生线契约：真实类型生成、37 轴边界和单帧/可靠 CDR 预算。"""
import unittest

import firmware_msgs.msg as messages
import firmware_msgs.srv as services
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import Imu, Temperature


class AgentWireContractTest(unittest.TestCase):
    def require_msg(self, name):
        self.assertTrue(hasattr(messages, name), f"缺少 Schema 8 消息类型 {name}")
        return getattr(messages, name)

    def require_srv(self, name):
        self.assertTrue(hasattr(services, name), f"缺少 Schema 8 服务类型 {name}")
        return getattr(services, name)

    def test_schema_and_native_services_exist(self):
        state_cls = self.require_msg('MotorSystemState')
        self.assertEqual(state_cls.SCHEMA_VERSION, 8)
        self.assertTrue(hasattr(state_cls, 'imu_ready'))
        self.assertTrue(hasattr(state_cls, 'imu_gyro_calibrated'))
        self.assertTrue(hasattr(state_cls, 'imu_gyro_bias'))
        diag_cls = self.require_msg('MotorDiagnostics')
        for field in (
            'imu_publish_fail',
            'motor_rt_overrun_count',
            'bus_off_count',
            'p0_rearm',
            'can4_stage',
            'can4_trec',
            'can4_spi_errors',
            'can4_crc_errors',
            'can4_reinit_attempts',
            'can4_power_cycles',
            'can4_tx_stalls',
            'can4_tx_flushes',
        ):
            self.assertTrue(hasattr(diag_cls, field), f"MotorDiagnostics 缺少字段 {field}")
        self.assertEqual(self.require_msg('MotorDeviceInfo').SCHEMA_VERSION, 8)
        self.assertEqual(self.require_msg('ConfigRequest').COMMAND_SYNC_W25, 6)
        for removed in ('SystemCommand', 'SystemStatus', 'MotorControlState', 'MotorStatusTarget'):
            self.assertFalse(hasattr(messages, removed), f"不应保留已清理类型 {removed}")
        for srv_name in ('SubmitPolicy', 'ExecuteConfig', 'GetDeviceInfo'):
            self.require_srv(srv_name)

    def test_bounds(self):
        cmd_cls = self.require_msg('MotorCommandArray')
        cmd_target = self.require_msg('MotorCommandTarget')
        cmd = cmd_cls()
        cmd.targets = [cmd_target() for _ in range(37)]
        recovered = deserialize_message(serialize_message(cmd), cmd_cls)
        self.assertEqual(len(recovered.targets), 37)
        with self.assertRaises(AssertionError):
            cmd.targets = [cmd_target() for _ in range(38)]

        motion_cls = self.require_msg('MotorMotionStateArray')
        motion_target = self.require_msg('MotorMotionStateTarget')
        motion = motion_cls()
        motion.states = [motion_target() for _ in range(37)]
        with self.assertRaises(AssertionError):
            motion.states = [motion_target() for _ in range(38)]

        state_cls = self.require_msg('MotorSystemState')
        motor_state = self.require_msg('MotorState')
        state = state_cls()
        state.motors = [motor_state() for _ in range(37)]
        with self.assertRaises(AssertionError):
            state.motors = [motor_state() for _ in range(38)]

        cfg_cls = self.require_msg('ConfigRequest')
        param_target = self.require_msg('ParamSetTarget')
        cfg = cfg_cls()
        cfg.targets = [param_target() for _ in range(16)]
        with self.assertRaises(AssertionError):
            cfg.targets = [param_target() for _ in range(17)]

    def test_diagnostics_cover_four_buses(self):
        diag_cls = self.require_msg('MotorDiagnostics')
        fields = list(diag_cls.get_fields_and_field_types().keys())
        for name in ('ring_drop', 'rx_hw_lost', 'tx_frame_count', 'bus_off_count'):
            slot = diag_cls.SLOT_TYPES[fields.index(name)]
            self.assertEqual(slot.maximum_size, 4, f"{name} 应覆盖 CAN1..4")
            diag = diag_cls()
            setattr(diag, name, [1, 2, 3, 4])
            recovered = deserialize_message(serialize_message(diag), diag_cls)
            self.assertEqual(list(getattr(recovered, name)), [1, 2, 3, 4])
            with self.assertRaises(AssertionError):
                setattr(diag, name, [1, 2, 3, 4, 5])

    def test_max_cdr(self):
        from measure_agent_wire import maximum_message, wire_budget
        best_effort, reliable = wire_budget()
        for name in ('MotorCommandArray', 'MotorMotionStateArray',
                     'MotorSystemState', 'MotorDeviceInfo', 'MotorEvent', 'ConfigRequest'):
            cls = self.require_msg(name)
            value = maximum_message(cls)
            data = serialize_message(value)
            limit = best_effort if name in ('MotorCommandArray', 'MotorMotionStateArray', 'MotorSystemState') else reliable
            with self.subTest(message=name, size=len(data), limit=limit):
                self.assertLessEqual(len(data), limit)
                if name == 'MotorSystemState':
                    self.assertLessEqual(len(data), 3200)
                recovered = deserialize_message(data, cls)
                self.assertEqual(recovered, value)
                self.assertEqual(len(serialize_message(recovered)), len(data))
        for cls in (Imu, Temperature):
            self.assertLessEqual(len(serialize_message(maximum_message(cls))), best_effort)


if __name__ == '__main__':
    unittest.main()
