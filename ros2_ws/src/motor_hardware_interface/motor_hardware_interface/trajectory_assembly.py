"""分片轨迹装配与运行状态快照。"""
from dataclasses import dataclass
import math

from .trajectory_planner import ASSEMBLY_TIMEOUT, TRAJECTORY_MAX_POINTS, MotorPlan, fresh


class TrajectoryAssembly:
    def __init__(self):
        self.pending = None
        self.closed = set()

    def abort(self):
        if self.pending:
            self.closed.add(self.key)
        self.pending = None

    def add(self, message, now_ns, now, *, linear=False):
        key = (message.session_id, message.trajectory_id)
        try:
            fresh(message.sync_time_ns, now_ns)
            if message.segment_count > TRAJECTORY_MAX_POINTS:
                raise ValueError(f'轨迹分段数超过 {TRAJECTORY_MAX_POINTS}')
            if (not 0 < message.count == len(message.points) <= 256
                    or not 0 < message.target_count == len(message.target_ids) <= 64
                    or len(set(message.target_ids)) != message.target_count
                    or not 0 <= message.segment_index < message.segment_count
                    or key in self.closed):
                raise ValueError('轨迹分段数量、ID 或序号无效/重复')
            signature = (key, message.sequence, message.segment_count,
                         tuple(message.target_ids), message.sync_time_ns, linear)
            if self.pending is None:
                if message.segment_index != 0:
                    raise ValueError('必须从第 0 段开始')
                self.key, self.signature, self.started = key, signature, now
                self.next_index, self.last_time, self.frame_ids = 0, -1, set()
                self.pending = MotorPlan(message.trajectory_id, list(message.target_ids),
                                         message.sync_time_ns)
            if (signature != self.signature or message.segment_index != self.next_index
                    or now - self.started > ASSEMBLY_TIMEOUT):
                raise ValueError('轨迹分段乱序、重复、不一致或收集超时')
            if len(self.pending.points) + len(message.points) > TRAJECTORY_MAX_POINTS:
                raise ValueError(f'轨迹总路点数超过 {TRAJECTORY_MAX_POINTS}')
            ids = set(message.target_ids)
            for point in message.points:
                t = point.time_from_start_ms
                if (t < self.last_time or point.motor_id not in ids
                        or not all(math.isfinite(v) for v in
                                   (point.position, point.velocity, point.effort))):
                    raise ValueError('轨迹路点乱序、ID 无效或包含非有限值')
                if t != self.last_time:
                    if self.last_time >= 0 and self.frame_ids != ids:
                        raise ValueError('每个时间点必须覆盖全部轨迹电机')
                    self.frame_ids = set()
                    self.last_time = t
                if point.motor_id in self.frame_ids:
                    raise ValueError('同一电机时间戳重复')
                self.frame_ids.add(point.motor_id)
            self.pending.points.extend(message.points)
            self.next_index += 1
            if self.next_index != message.segment_count:
                return None
            if self.frame_ids != ids:
                raise ValueError('末时间点缺少轨迹电机')
            result = self.pending
            self.abort()
            return result
        except ValueError:
            self.abort()
            self.closed.add(key)
            raise


@dataclass
class TrajectoryStateSnapshot:
    trajectory_id: int = 0
    active: bool = False
    completed: bool = False
    elapsed_ms: int = 0
    total_ms: int = 0
    first_point_ms: int = 0


@dataclass
class Run:
    state: TrajectoryStateSnapshot
    epoch: int
    handle: object = None
    submitted: bool = False
    result_future: object = None
    raw_linear: bool = False
