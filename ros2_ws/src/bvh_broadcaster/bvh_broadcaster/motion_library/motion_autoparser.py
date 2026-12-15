"""Background BVH action library auto-parser with debounce, template reuse, and RT isolation."""
from __future__ import annotations

import copy
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time
from typing import Any, Callable

from .models import enumerate_arm_models
from .motion import MotionJobs
from .motion_cache import (
    ResultCache,
    resolve_model_collision_assets,
    result_key,
    snapshot_collision_assets,
)

_DIR_MEAN_WARN_DEG = 15.0
_ORI_MEAN_WARN_DEG = 20.0
_DIR_MAX_WARN_DEG = 90.0
_ORI_MAX_WARN_DEG = 110.0
_PROGRESS_BROADCAST_STEP = 5


def _now_ms() -> int:
    return int(time.time() * 1000)


def _preset_targets_ok(mapping: dict[str, Any] | None) -> bool:
    if not isinstance(mapping, dict):
        return False
    targets = [t for t in (mapping.get('targets') or []) if isinstance(t, dict) and t.get('source')]
    if not targets:
        return False
    return all(t.get('confidence') == 'preset' for t in targets)


def _finite_float_or_none(value: Any) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    val = float(value)
    return round(val, 2) if math.isfinite(val) else None


def _mean_finite_float_or_none(value: Any) -> float | None:
    nums: list[float] = []

    def _collect(item: Any) -> None:
        if isinstance(item, bool):
            return
        if isinstance(item, (int, float)):
            val = float(item)
            if math.isfinite(val):
                nums.append(val)
        elif isinstance(item, (list, tuple)):
            for sub in item:
                _collect(sub)

    _collect(value)
    if not nums:
        return None
    return round(sum(nums) / len(nums), 2)


def extract_report_metrics(report: dict[str, Any] | None) -> dict[str, Any]:
    """Extract concise quality warnings and summary metrics from report.json."""
    if not isinstance(report, dict):
        return {
            'warnings': [],
            'nonconverged_solves': 0,
            'direction_mean_deg': None,
            'orientation_mean_deg': None,
            'direction_max_deg': None,
            'orientation_max_deg': None,
            'collision_checked': False,
            'collision_ok': None,
            'collision_min_clearance_mm': None,
        }
    warnings: list[str] = []
    nonconverged = int(report.get('nonconverged_solves') or 0)
    if nonconverged > 0:
        warnings.append(f'{nonconverged} 帧逆解未完全收敛')
    dir_mean = _mean_finite_float_or_none(report.get('direction_mean_deg'))
    dir_max = _finite_float_or_none(report.get('direction_max_deg'))
    if (
        (dir_mean is not None and dir_mean > _DIR_MEAN_WARN_DEG)
        or (dir_max is not None and dir_max > _DIR_MAX_WARN_DEG)
    ):
        if dir_mean is not None and dir_max is not None:
            warnings.append(f'骨段方向偏差较大（均值 {dir_mean:.1f}° / 峰值 {dir_max:.1f}°）')
        elif dir_mean is not None:
            warnings.append(f'骨段方向平均偏差较大（{dir_mean:.1f}°）')
        else:
            warnings.append(f'骨段方向峰值偏差较大（{dir_max:.1f}°）')
    ori_mean = _mean_finite_float_or_none(report.get('orientation_mean_deg'))
    ori_max = _finite_float_or_none(report.get('orientation_max_deg'))
    if (
        (ori_mean is not None and ori_mean > _ORI_MEAN_WARN_DEG)
        or (ori_max is not None and ori_max > _ORI_MAX_WARN_DEG)
    ):
        if ori_mean is not None and ori_max is not None:
            warnings.append(f'末端朝向偏差较大（均值 {ori_mean:.1f}° / 峰值 {ori_max:.1f}°）')
        elif ori_mean is not None:
            warnings.append(f'末端朝向平均偏差较大（{ori_mean:.1f}°）')
        else:
            warnings.append(f'末端朝向峰值偏差较大（{ori_max:.1f}°）')
    if (
        report.get('mechanical_limits_enforced') is False
        and not report.get('simulation_limits_enforced')
    ):
        warnings.append('部分机械限位缺失（仅几何预览约束）')
    collision_checked = bool(report.get('collision_checked', False))
    raw_col_ok = report.get('collision_ok')
    collision_ok = bool(raw_col_ok) if isinstance(raw_col_ok, bool) else None
    collision_min_mm = _finite_float_or_none(report.get('collision_min_clearance_mm'))
    if collision_checked:
        if collision_ok is False:
            col_err = str(report.get('collision_error') or '').strip()
            if collision_min_mm is not None:
                from motor_hardware_interface.self_collision_pusher import DEFAULT_L1_MARGIN_M
                warnings.append(
                    f'自碰撞预检未通过（标准站姿参考最小间隙 {collision_min_mm:.1f} mm < '
                    f'{DEFAULT_L1_MARGIN_M * 1000.0:.0f} mm，真机播放可能被拦截）'
                )
            elif col_err:
                warnings.append(f'自碰撞预检未通过（标准站姿参考）：{col_err}')
            else:
                warnings.append('自碰撞预检未通过（基于标准站姿参考，真机播放可能被拦截）')
    return {
        'warnings': warnings,
        'nonconverged_solves': nonconverged,
        'direction_mean_deg': dir_mean,
        'orientation_mean_deg': ori_mean,
        'direction_max_deg': dir_max,
        'orientation_max_deg': ori_max,
        'collision_checked': collision_checked,
        'collision_ok': collision_ok,
        'collision_min_clearance_mm': collision_min_mm,
    }


def _read_cached_report(cache: ResultCache | None, cache_key: str) -> dict[str, Any] | None:
    if cache is None:
        return None
    report_path = cache.directory / cache_key / 'report.json'
    try:
        data = json.loads(report_path.read_text(encoding='utf-8'))
        return data if isinstance(data, dict) else None
    except (OSError, ValueError, TypeError):
        return None


class _InspectJobs(MotionJobs):
    """Read-only inspector that prepares mappings without scheduling conversion."""

    def start(self, key, mapping, remember=False):
        return self.status(key)


class MotionAutoParser:
    """Watches action_library/ and runs low-priority serial BVH retargeting in the background."""

    def __init__(
        self,
        *,
        actions_dir: Path | str | None,
        profiles_dir: Path | str | None,
        templates_dir: Path | str | None,
        models_root: str | None,
        cache_dir: Path | str | None,
        enabled: bool = True,
        get_target_model: Callable[[], str] | None = None,
        is_busy: Callable[[], str] | None = None,
        on_change: Callable[[dict[str, Any]], None] | None = None,
        poll_interval_s: float = 1.5,
        settle_scans: int = 2,
        nice_increment: int = 10,
        popen_factory: Callable[..., Any] = subprocess.Popen,
    ) -> None:
        self.actions_dir = Path(actions_dir) if actions_dir is not None else None
        self.profiles_dir = Path(profiles_dir) if profiles_dir is not None else None
        self.templates_dir = Path(templates_dir) if templates_dir is not None else None
        self.models_root = models_root
        self.cache = ResultCache(cache_dir) if cache_dir is not None else None
        self.enabled = bool(enabled)
        self._get_target_model = get_target_model
        self._is_busy = is_busy
        self._on_change = on_change
        self.poll_interval_s = max(0.05, float(poll_interval_s))
        self.settle_scans = max(1, int(settle_scans))
        self.nice_increment = int(nice_increment)
        self.popen_factory = popen_factory

        self._lock = threading.RLock()
        self._stop_event = threading.Event()
        self._wake_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._proc: Any = None
        self._parsing_name: str | None = None

        self._active_model: str = ''
        self._paused_reason: str = ''
        self._json_signature: tuple[tuple[str, int, int], ...] = ()
        self._json_version: int = 0

        # Tracked disk fingerprints and settle counts: name -> (size, mtime_ns)
        self._seen_files: dict[str, tuple[int, int]] = {}
        self._settle_counts: dict[str, int] = {}
        self._immediate_names: set[str] = set()
        # Evaluated entries keyed by filename
        self._entries: dict[str, dict[str, Any]] = {}
        # Fingerprints of files already evaluated for current (model, urdf_sha256, template_epoch)
        self._evaluated_key: dict[str, tuple[Any, ...]] = {}
        # Pending work items ready to convert: name -> task dict
        self._pending_tasks: dict[str, dict[str, Any]] = {}
        # Retry/template invalidation epochs
        self._template_epoch: int = 0
        self._retry_epochs: dict[str, int] = {}
        # Cached parsed _Robot instances by URDF sha256 digest
        self._robot_cache: dict[bytes, Any] = {}
        # Track last emitted snapshot signature to avoid noisy duplicate broadcasts
        self._last_broadcast_sig: str = ''

    def start(self) -> None:
        if not self.enabled:
            return
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return
            self._stop_event.clear()
            self._thread = threading.Thread(
                target=self._run_loop,
                name='motion-autoparser',
                daemon=True,
            )
            self._thread.start()

    def close(self) -> None:
        self._stop_event.set()
        self._wake_event.set()
        with self._lock:
            proc = self._proc
            thread = self._thread
        if proc is not None and proc.poll() is None:
            try:
                proc.terminate()
            except OSError:
                pass
        if thread is not None and thread.is_alive():
            thread.join(timeout=5.0)
        with self._lock:
            self._thread = None

    def resolve_model(self, requested: str | None = None) -> str:
        available = enumerate_arm_models(self.models_root) if self.models_root else []
        candidates: list[str] = []
        if isinstance(requested, str) and requested.strip():
            candidates.append(requested.strip())
        if self._get_target_model is not None:
            try:
                configured = (self._get_target_model() or '').strip()
                if configured:
                    candidates.append(configured)
            except Exception:
                pass
        candidates.append('robot2')
        for cand in candidates:
            if cand in available:
                return cand
        return available[0] if available else (candidates[0] if candidates else '')

    def _urdf_for_model(self, model: str) -> tuple[str, str] | None:
        if not model or not self.models_root:
            return None
        path = Path(self.models_root) / model / 'urdf' / f'{model}.urdf'
        if not path.is_file():
            return None
        try:
            text = path.read_text(encoding='utf-8')
        except OSError:
            return None
        digest = hashlib.sha256(text.encode('utf-8')).hexdigest()
        return text, digest

    def _scan_bvh_files(self) -> dict[str, tuple[int, int]]:
        if self.actions_dir is None or not self.actions_dir.is_dir():
            return {}
        found: dict[str, tuple[int, int]] = {}
        try:
            with os.scandir(self.actions_dir) as it:
                for entry in it:
                    name = entry.name
                    if name.startswith('.') or '\\' in name:
                        continue
                    if Path(name).suffix.lower() not in ('.bvh', '.bhv'):
                        continue
                    try:
                        if not entry.is_file():
                            continue
                        st = entry.stat()
                    except OSError:
                        continue
                    found[name] = (int(st.st_size), int(st.st_mtime_ns))
        except OSError:
            return {}
        return dict(sorted(found.items()))

    def _scan_json_signature(self) -> tuple[tuple[str, int, int], ...]:
        if self.actions_dir is None or not self.actions_dir.is_dir():
            return ()
        items: list[tuple[str, int, int]] = []
        try:
            with os.scandir(self.actions_dir) as it:
                for entry in it:
                    name = entry.name
                    if name.startswith('.') or not name.lower().endswith('.json'):
                        continue
                    try:
                        if not entry.is_file():
                            continue
                        st = entry.stat()
                    except OSError:
                        continue
                    items.append((name, int(st.st_size), int(st.st_mtime_ns)))
        except OSError:
            return ()
        items.sort()
        return tuple(items)

    def enqueue_now(self, name: str) -> None:
        """Mark a newly uploaded file settled immediately and wake the worker."""
        with self._lock:
            self._immediate_names.add(name)
            self._evaluated_key.pop(name, None)
            self._pending_tasks.pop(name, None)
            self._retry_epochs[name] = self._retry_epochs.get(name, 0) + 1
            if name not in self._entries:
                self._entries[name] = self._make_entry(name, state='queued')
            else:
                self._entries[name].update(state='queued', progress=0, error='', updated_at_ms=_now_ms())
        self._emit_change()
        self._wake_event.set()

    def retry(self, name: str | None = None) -> None:
        """Clear failure state for one or all failed entries and re-queue them."""
        changed = False
        with self._lock:
            targets = [name] if name else [
                k for k, v in self._entries.items() if v.get('state') in ('failed', 'needs_mapping')
            ]
            for target in targets:
                if not target:
                    continue
                self._immediate_names.add(target)
                self._evaluated_key.pop(target, None)
                self._pending_tasks.pop(target, None)
                self._retry_epochs[target] = self._retry_epochs.get(target, 0) + 1
                if target in self._entries:
                    self._entries[target].update(
                        state='queued', progress=0, error='', updated_at_ms=_now_ms(),
                    )
                    changed = True
        if changed:
            self._emit_change()
        self._wake_event.set()

    def notify_template_saved(self) -> None:
        """Re-evaluate needs_mapping / non-ready items after a new skeleton template is saved."""
        with self._lock:
            self._template_epoch += 1
            for name, entry in self._entries.items():
                if entry.get('state') in ('needs_mapping', 'failed'):
                    self._evaluated_key.pop(name, None)
                    self._immediate_names.add(name)
        self._wake_event.set()

    def cancel_if_parsing(self, name: str) -> bool:
        """Terminate active background conversion if it is currently processing name."""
        proc = None
        with self._lock:
            self._pending_tasks.pop(name, None)
            if self._parsing_name == name:
                proc = self._proc
        if proc is not None and proc.poll() is None:
            try:
                proc.terminate()
            except OSError:
                pass
            return True
        return False

    def notify_library_changed(self) -> None:
        """Wake scanner immediately after upload/delete/manual conversion."""
        with self._lock:
            # Re-check non-ready entries against cache (e.g., manual conversion just finished)
            for name, entry in self._entries.items():
                if entry.get('state') != 'parsing':
                    self._evaluated_key.pop(name, None)
                    self._immediate_names.add(name)
        self._wake_event.set()

    @staticmethod
    def _make_entry(
        name: str,
        *,
        state: str = 'queued',
        progress: int = 0,
        mapping_origin: str = '',
        warnings: list[str] | None = None,
        error: str = '',
        frames: int = 0,
        duration_s: float = 0.0,
        nonconverged_solves: int = 0,
        direction_mean_deg: float | None = None,
        orientation_mean_deg: float | None = None,
        direction_max_deg: float | None = None,
        orientation_max_deg: float | None = None,
        collision_checked: bool = False,
        collision_ok: bool | None = None,
        collision_min_clearance_mm: float | None = None,
    ) -> dict[str, Any]:
        return {
            'name': name,
            'state': state,
            'progress': int(progress),
            'mapping_origin': mapping_origin,
            'warnings': list(warnings or []),
            'error': error,
            'frames': int(frames),
            'duration_s': float(duration_s),
            'nonconverged_solves': int(nonconverged_solves),
            'direction_mean_deg': direction_mean_deg,
            'orientation_mean_deg': orientation_mean_deg,
            'direction_max_deg': direction_max_deg,
            'orientation_max_deg': orientation_max_deg,
            'collision_checked': bool(collision_checked),
            'collision_ok': collision_ok,
            'collision_min_clearance_mm': collision_min_clearance_mm,
            'updated_at_ms': _now_ms(),
        }

    def snapshot(self, model: str | None = None) -> dict[str, Any]:
        """Return current motion library status snapshot for HTTP and WS consumers."""
        target_model = self.resolve_model(model)
        if not self.enabled:
            return self._readonly_snapshot(target_model)
        with self._lock:
            if not self._entries and self.actions_dir is not None and self.actions_dir.is_dir():
                # Populate initial scan synchronously if called before first worker tick
                files = self._scan_bvh_files()
                for fname in files:
                    self._entries.setdefault(fname, self._make_entry(fname, state='queued'))
            resolved_model = target_model or self._active_model
            items = [copy.deepcopy(self._entries[k]) for k in sorted(self._entries)]
            return {
                'model': resolved_model,
                'enabled': True,
                'paused_reason': self._paused_reason,
                'json_version': self._json_version,
                'items': items,
            }

    def _readonly_snapshot(self, model: str) -> dict[str, Any]:
        """Inspect action_library/ read-only without writing mappings or running conversions."""
        files = self._scan_bvh_files()
        urdf_info = self._urdf_for_model(model)
        items: list[dict[str, Any]] = []
        if not files:
            return {
                'model': model,
                'enabled': False,
                'paused_reason': '',
                'json_version': self._json_version,
                'items': items,
            }
        if urdf_info is None:
            for name in files:
                items.append(self._make_entry(name, state='failed', error='未找到目标模型 URDF'))
            return {
                'model': model,
                'enabled': False,
                'paused_reason': '',
                'json_version': self._json_version,
                'items': items,
            }
        urdf_text, _ = urdf_info
        for name in files:
            entry, _task = self._inspect_one(name, model, urdf_text, allow_publish_profile=False)
            items.append(entry)
        return {
            'model': model,
            'enabled': False,
            'paused_reason': '',
            'json_version': self._json_version,
            'items': items,
        }

    def _emit_change(self, *, force: bool = False) -> None:
        if self._on_change is None:
            return
        snap = self.snapshot()
        sig_payload = {
            'model': snap['model'],
            'paused_reason': snap['paused_reason'],
            'json_version': snap['json_version'],
            'items': [
                (
                    i['name'], i['state'], i['progress'], i['mapping_origin'],
                    tuple(i['warnings']), i['error'], i['frames'],
                )
                for i in snap['items']
            ],
        }
        sig = json.dumps(sig_payload, ensure_ascii=False, sort_keys=True)
        with self._lock:
            if not force and sig == self._last_broadcast_sig:
                return
            self._last_broadcast_sig = sig
        try:
            self._on_change(snap)
        except Exception:
            pass

    def _busy_reason(self) -> str:
        if self._is_busy is None:
            return ''
        try:
            return str(self._is_busy() or '')
        except Exception:
            return ''

    def _inspect_one(
        self,
        name: str,
        model: str,
        urdf_text: str,
        *,
        allow_publish_profile: bool,
    ) -> tuple[dict[str, Any], dict[str, Any] | None]:
        """Inspect a single BVH file: check saved profile, template, preset, and cache."""
        inspector = _InspectJobs(
            actions_dir=self.actions_dir,
            profiles_dir=self.profiles_dir,
            templates_dir=self.templates_dir,
            models_root=self.models_root,
            cache_dir=self.cache.directory if self.cache is not None else None,
        )
        inspector._robot_cache = self._robot_cache
        try:
            status = inspector.create({
                'model': model,
                'retargeting': 'generic',
                'up_axis': 'auto',
                'scale': 0.01,
                'bvh_source': name,
                'urdf_text': urdf_text,
                'urdf_name': f'{model}.urdf',
                'review_mapping': True,
            })
            job = inspector.jobs[status['id']]
            frames = int(status.get('frames') or 0)
            frame_time = float(status.get('frame_time') or 0.0)
            duration_s = round(max(0, frames - 1) * frame_time, 3) if frames > 0 and frame_time > 0 else 0.0
            mapping_origin = str(status.get('mapping_origin') or '')

            mapping = None
            resolved_origin = ''
            if mapping_origin == 'saved':
                mapping = copy.deepcopy(status.get('mapping'))
                resolved_origin = 'saved'
            elif mapping_origin != 'invalid':
                tpl = inspector.load_template_mapping(job)
                if tpl is not None:
                    mapping = tpl
                    resolved_origin = 'template'
                elif job.get('matched_preset') is not None and _preset_targets_ok(status.get('mapping')):
                    mapping = copy.deepcopy(status.get('mapping'))
                    resolved_origin = 'preset'

            if mapping is None:
                err_msg = (
                    '已保存映射已失效，请在动作工作台重新确认'
                    if mapping_origin == 'invalid'
                    else '未命中模型预设或已确认骨架模板，请在动作工作台确认映射'
                )
                return (
                    self._make_entry(
                        name,
                        state='needs_mapping',
                        progress=0,
                        mapping_origin=mapping_origin or 'suggested',
                        error=err_msg,
                        frames=frames,
                        duration_s=duration_s,
                    ),
                    None,
                )

            ckey = result_key(job, mapping)
            if self.cache is not None and self.cache.has(ckey):
                if allow_publish_profile and resolved_origin in ('template', 'preset'):
                    inspector.publish_profile_mapping(job, mapping)
                metrics = extract_report_metrics(_read_cached_report(self.cache, ckey))
                return (
                    self._make_entry(
                        name,
                        state='ready',
                        progress=100,
                        mapping_origin=resolved_origin,
                        frames=frames,
                        duration_s=duration_s,
                        **metrics,
                    ),
                    None,
                )

            simulation = job.get('simulation')
            worker_simulation = (
                {**simulation, 'directory': str(simulation['directory'])}
                if simulation else None
            )
            task = {
                'name': name,
                'model': model,
                'cache_key': ckey,
                'mapping': mapping,
                'mapping_origin': resolved_origin,
                'profile_key': job['profile_key'],
                'reference': job['clip'].frames[mapping.get('reference_frame', 0)].tolist(),
                'up_axis': job['up_axis'],
                'scale': job['scale'],
                'robot_links': list(status['robot_links']),
                'simulation': worker_simulation,
                'collision_assets': job.get('collision_assets'),
                'urdf_text': (job['directory'] / 'robot.urdf').read_text(encoding='utf-8'),
                'bvh_text': (job['directory'] / 'source.bvh').read_text(encoding='utf-8'),
                'frames': frames,
                'duration_s': duration_s,
            }
            return (
                self._make_entry(
                    name,
                    state='queued',
                    progress=0,
                    mapping_origin=resolved_origin,
                    frames=frames,
                    duration_s=duration_s,
                ),
                task,
            )
        except ImportError as exc:
            return (
                self._make_entry(
                    name,
                    state='failed',
                    error=f'解算组件未就绪：{exc}',
                ),
                None,
            )
        except Exception as exc:
            return (
                self._make_entry(
                    name,
                    state='failed',
                    error=str(exc) or 'BVH 解析失败',
                ),
                None,
            )
        finally:
            inspector.close()

    def _scan_once(self) -> bool:
        """Scan action_library/ for additions/changes/deletions and evaluate settled files."""
        changed = False
        model = self.resolve_model()
        urdf_info = self._urdf_for_model(model)
        urdf_text, urdf_sha = urdf_info if urdf_info is not None else ('', '')
        col_assets_scan = resolve_model_collision_assets(self.models_root, model)
        col_sig = (
            tuple(sorted((k, v) for k, v in col_assets_scan.items() if k.endswith('_sha256')))
            if isinstance(col_assets_scan, dict)
            else ()
        )

        files = self._scan_bvh_files()
        json_sig = self._scan_json_signature()

        with self._lock:
            if model != self._active_model:
                self._active_model = model
                self._evaluated_key.clear()
                self._pending_tasks.clear()
                changed = True

            if json_sig != self._json_signature:
                self._json_signature = json_sig
                self._json_version += 1
                changed = True

            # Remove deleted BVH files
            removed = [name for name in list(self._entries) if name not in files]
            for name in removed:
                self._entries.pop(name, None)
                self._seen_files.pop(name, None)
                self._settle_counts.pop(name, None)
                self._evaluated_key.pop(name, None)
                self._pending_tasks.pop(name, None)
                self._immediate_names.discard(name)
                changed = True

            # Track new/changed files and debounce write settle
            settled_to_eval: list[tuple[str, tuple[int, int], tuple[Any, ...]]] = []
            for name, fp in files.items():
                prev_fp = self._seen_files.get(name)
                if prev_fp != fp:
                    self._seen_files[name] = fp
                    if name in self._immediate_names:
                        self._settle_counts[name] = self.settle_scans
                    else:
                        self._settle_counts[name] = 1
                    self._evaluated_key.pop(name, None)
                    self._pending_tasks.pop(name, None)
                    if name not in self._entries:
                        self._entries[name] = self._make_entry(name, state='queued')
                        changed = True
                else:
                    if self._settle_counts.get(name, 0) < self.settle_scans:
                        self._settle_counts[name] = self._settle_counts.get(name, 0) + 1

                if name in self._immediate_names:
                    self._settle_counts[name] = self.settle_scans

                is_settled = self._settle_counts.get(name, 0) >= self.settle_scans
                if not is_settled:
                    continue

                eval_key = (
                    model,
                    urdf_sha,
                    col_sig,
                    fp,
                    self._template_epoch,
                    self._retry_epochs.get(name, 0),
                )
                if self._evaluated_key.get(name) != eval_key:
                    settled_to_eval.append((name, fp, eval_key))

        # Evaluate settled files outside the main lock
        for name, fp, eval_key in settled_to_eval:
            if self._stop_event.is_set():
                break
            if not urdf_text:
                entry = self._make_entry(name, state='failed', error='未找到目标模型 URDF')
                task = None
            else:
                entry, task = self._inspect_one(
                    name, model, urdf_text, allow_publish_profile=True,
                )
            with self._lock:
                # Discard if file changed or was deleted while inspecting
                if self._seen_files.get(name) != fp:
                    continue
                self._immediate_names.discard(name)
                self._entries[name] = entry
                self._evaluated_key[name] = eval_key
                if task is not None:
                    task['fingerprint'] = fp
                    self._pending_tasks[name] = task
                else:
                    self._pending_tasks.pop(name, None)
                changed = True

        return changed

    def _publish_profile_record(self, profile_key: str, mapping: dict[str, Any], reference: list[Any]) -> None:
        if self.profiles_dir is None:
            return
        self.profiles_dir.mkdir(parents=True, exist_ok=True)
        path = self.profiles_dir / (profile_key + '.json')
        record = {'version': 1, 'mapping': mapping, 'reference': reference}
        if not path.exists():
            from .actions import write_action_text
            try:
                write_action_text(path, json.dumps(record, allow_nan=False))
                return
            except FileExistsError:
                return

    def _run_conversion(self, task: dict[str, Any]) -> None:
        name = task['name']
        with self._lock:
            entry = self._entries.get(name)
            if entry is None:
                return
            entry.update(state='parsing', progress=0, error='', updated_at_ms=_now_ms())
        self._emit_change()

        def _preexec() -> None:
            if self.nice_increment > 0 and hasattr(os, 'nice'):
                try:
                    os.nice(self.nice_increment)
                except OSError:
                    pass

        popen_kwargs: dict[str, Any] = {
            'stdout': subprocess.PIPE,
            'stderr': subprocess.PIPE,
            'text': True,
        }
        if os.name == 'posix' and self.nice_increment > 0:
            popen_kwargs['preexec_fn'] = _preexec

        with tempfile.TemporaryDirectory(prefix='workbench-autoparse-') as tmp_root:
            directory = Path(tmp_root)
            (directory / 'source.bvh').write_text(task['bvh_text'], encoding='utf-8')
            (directory / 'robot.urdf').write_text(task['urdf_text'], encoding='utf-8')
            raw_col_assets = task.get('collision_assets')
            snap_col_assets = (
                snapshot_collision_assets(raw_col_assets, directory)
                if raw_col_assets is not None else None
            )
            col_snapshot_stale = raw_col_assets is not None and snap_col_assets is None
            worker_input = {
                'generic': True,
                'mapping': task['mapping'],
                'up_axis': task['up_axis'],
                'scale': task['scale'],
                'robot_links': task['robot_links'],
                'simulation': task['simulation'],
                'collision_assets': snap_col_assets,
            }
            (directory / 'worker_input.json').write_text(
                json.dumps(worker_input), encoding='utf-8',
            )

            proc = self.popen_factory(
                [sys.executable, '-u', '-m', 'bvh_broadcaster.motion_library.motion_worker', str(directory)],
                **popen_kwargs,
            )
            with self._lock:
                self._proc = proc
                self._parsing_name = name

            stderr_chunks: list[str] = []
            stderr_total = 0
            stderr_limit = 64 * 1024

            def _drain_stderr() -> None:
                nonlocal stderr_total
                if proc.stderr is None:
                    return
                try:
                    while True:
                        chunk = proc.stderr.read(4096)
                        if not chunk:
                            break
                        if stderr_total < stderr_limit:
                            keep = chunk[:stderr_limit - stderr_total]
                            stderr_chunks.append(keep)
                            stderr_total += len(keep)
                except Exception:
                    pass

            stderr_thread = threading.Thread(
                target=_drain_stderr, name='autoparse-stderr-drain', daemon=True,
            )
            stderr_thread.start()

            last_broadcast_pct = -1
            last_broadcast_mono = time.monotonic()
            rc = None
            try:
                assert proc.stdout is not None
                for raw_line in proc.stdout:
                    if self._stop_event.is_set():
                        break
                    line = raw_line.strip()
                    if line.startswith('PROGRESS '):
                        try:
                            pct = max(0, min(99, int(line.split(' ', 1)[1])))
                        except ValueError:
                            continue
                        with self._lock:
                            cur = self._entries.get(name)
                            if cur is not None:
                                cur['progress'] = pct
                                cur['updated_at_ms'] = _now_ms()
                        now_mono = time.monotonic()
                        if (
                            pct - last_broadcast_pct >= _PROGRESS_BROADCAST_STEP
                            or now_mono - last_broadcast_mono >= 0.6
                        ):
                            last_broadcast_pct = pct
                            last_broadcast_mono = now_mono
                            self._emit_change()
                if self._stop_event.is_set() and proc.poll() is None:
                    proc.terminate()
                rc = proc.wait()
            finally:
                if proc.poll() is None:
                    try:
                        proc.terminate()
                        proc.wait(timeout=2.0)
                    except subprocess.TimeoutExpired:
                        try:
                            proc.kill()
                        except OSError:
                            pass
                        try:
                            proc.wait(timeout=2.0)
                        except Exception:
                            pass
                    except OSError:
                        pass
                stderr_thread.join(timeout=2.0)
                with self._lock:
                    if self._proc is proc:
                        self._proc = None
                    if self._parsing_name == name:
                        self._parsing_name = None

            if self._stop_event.is_set():
                return
            if self.actions_dir is not None and not (self.actions_dir / name).is_file():
                return

            if rc != 0:
                err_file = directory / 'worker_error.txt'
                err = err_file.read_text(encoding='utf-8').strip() if err_file.is_file() else ''
                if not err:
                    err = ''.join(stderr_chunks).strip()
                err = err or '后台动作解算子进程失败'
                with self._lock:
                    if name in self._entries and self._seen_files.get(name) == task.get('fingerprint'):
                        self._entries[name].update(
                            state='failed',
                            progress=0,
                            error=err,
                            updated_at_ms=_now_ms(),
                        )
                self._emit_change()
                return

            try:
                report = json.loads((directory / 'report.json').read_text(encoding='utf-8'))
                if col_snapshot_stale:
                    report['collision_transient_error'] = True
                if self.cache is not None and not report.get('collision_transient_error'):
                    self.cache.save(task['cache_key'], directory)
                self._publish_profile_record(task['profile_key'], task['mapping'], task['reference'])
                metrics = extract_report_metrics(report)
            except Exception as exc:
                with self._lock:
                    if name in self._entries and self._seen_files.get(name) == task.get('fingerprint'):
                        self._entries[name].update(
                            state='failed',
                            progress=0,
                            error=f'保存解算结果失败：{exc}',
                            updated_at_ms=_now_ms(),
                        )
                self._emit_change()
                return

            with self._lock:
                if name in self._entries and self._seen_files.get(name) == task.get('fingerprint'):
                    self._entries[name].update(
                        state='ready',
                        progress=100,
                        error='',
                        updated_at_ms=_now_ms(),
                        **metrics,
                    )
            self._emit_change()

    def _run_loop(self) -> None:
        while not self._stop_event.is_set():
            try:
                changed = self._scan_once()
                if changed:
                    self._emit_change()

                with self._lock:
                    next_name = next(iter(sorted(self._pending_tasks)), None)

                if next_name is not None:
                    reason = self._busy_reason()
                    if reason:
                        with self._lock:
                            reason_changed = self._paused_reason != reason
                            self._paused_reason = reason
                        if reason_changed:
                            self._emit_change()
                        self._wake_event.wait(timeout=min(1.0, self.poll_interval_s))
                        self._wake_event.clear()
                        continue

                    with self._lock:
                        reason_changed = bool(self._paused_reason)
                        self._paused_reason = ''
                        task = self._pending_tasks.pop(next_name, None)
                    if reason_changed:
                        self._emit_change()
                    if task is not None:
                        self._run_conversion(task)
                        # Immediately check if more pending tasks exist
                        continue
                else:
                    with self._lock:
                        if self._paused_reason:
                            self._paused_reason = ''
                            self._emit_change()
            except Exception:
                # Never kill the background watcher thread on unexpected transient I/O errors.
                pass

            self._wake_event.wait(timeout=self.poll_interval_s)
            self._wake_event.clear()
