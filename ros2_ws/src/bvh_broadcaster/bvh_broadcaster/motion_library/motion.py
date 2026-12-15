"""Temporary BVH/URDF conversion jobs; browser preview only, no ROS publishers."""

import copy
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import uuid
import xml.etree.ElementTree as ET


_GENERIC_PROFILES_CACHE: dict = {}
_GENERIC_PROFILES_CACHE_LIMIT = 4


def _load_generic_profiles(presets_path: Path):
    import yaml
    raw_bytes = presets_path.read_bytes()
    key = (str(presets_path), hashlib.sha256(raw_bytes).digest())
    cached = _GENERIC_PROFILES_CACHE.get(key)
    if cached is not None:
        return cached
    loader = getattr(yaml, 'CSafeLoader', yaml.SafeLoader)
    profiles = (yaml.load(raw_bytes, Loader=loader) or {}).get('profiles', [])
    _GENERIC_PROFILES_CACHE[key] = profiles
    while len(_GENERIC_PROFILES_CACHE) > _GENERIC_PROFILES_CACHE_LIMIT:
        _GENERIC_PROFILES_CACHE.pop(next(iter(_GENERIC_PROFILES_CACHE)))
    return profiles


class MotionJobs:
    def __init__(self, actions_dir=None, profiles_dir=None, models_root=None, cache_dir=None,
                 popen_factory=subprocess.Popen, templates_dir=None, on_job_done=None):
        self.actions_dir = Path(actions_dir) if actions_dir is not None else None
        self.profiles_dir = Path(profiles_dir) if profiles_dir is not None else None
        self.templates_dir = Path(templates_dir) if templates_dir is not None else None
        self.models_root = models_root
        from .motion_cache import ResultCache
        self.cache = ResultCache(cache_dir) if cache_dir is not None else None
        self.popen_factory = popen_factory
        self.on_job_done = on_job_done
        self.directory = tempfile.TemporaryDirectory(prefix='workbench-motion-')
        self.jobs = {}
        self.lock = threading.RLock()
        self.stopping = threading.Event()
        self.thread = None
        self._proc = None
        self._active_key = None
        self._robot_cache = None

    def has_running_job(self) -> bool:
        with self.lock:
            return any(j['status'].get('state') == 'running' for j in self.jobs.values())

    @staticmethod
    def _source_name(name):
        if (not isinstance(name, str) or not name or name != Path(name).name
                or '\\' in name or '\0' in name or Path(name).suffix.lower() not in ('.bvh', '.bhv')):
            raise ValueError('请选择动作库内的单个 BVH 文件')
        return name

    def sources(self):
        if self.actions_dir is None or not self.actions_dir.is_dir():
            return []
        return sorted(p.name for p in self.actions_dir.iterdir()
                      if p.is_file() and p.suffix.lower() in ('.bvh', '.bhv')
                      and '\\' not in p.name)

    def _source_text(self, name):
        name = self._source_name(name)
        if self.actions_dir is None:
            raise FileNotFoundError('动作库不存在')
        path = self.actions_dir / name
        if not path.is_file():
            raise FileNotFoundError('动作库 BVH 不存在')
        with path.open('rb') as handle:
            content = handle.read(20 * 1024 * 1024 + 1)
        if len(content) > 20 * 1024 * 1024:
            raise ValueError('BVH 文件不能超过 20 MB')
        return content.decode('utf-8')

    def _job(self, key):
        if key not in self.jobs:
            raise FileNotFoundError('动作任务已过期，请重新导入')
        return self.jobs[key]

    def status(self, key):
        with self.lock:
            return copy.deepcopy(self._job(key)['status'])

    def _generic_mapping(self, job, request, known=None):
        from bvh_broadcaster.generic_retarget import GenericRetargeter, analyze
        clip, directory = job['clip'], job['directory']
        analysis = analyze(directory / 'robot.urdf', clip, up_axis=job['up_axis'], scale=job['scale'],
                           robot=job.get('_parsed_robot'))
        matched_preset = None
        if known and 'arms' in known:
            pairs = {r: s for arm in known['arms'].values() for r, s in zip(arm['robot'], arm['source'])}
            analysis['mapping'].update(source_root=known['torso'], source_to_robot=known['source_to_robot'])
            for target in analysis['mapping']['targets']:
                target.update(source=pairs.get(target['target'], ''), reason='已有双臂部位对应，请核对')
        else:
            from ament_index_python.packages import get_package_share_directory
            presets = Path(get_package_share_directory('bvh_broadcaster')) / 'config/generic_profiles.yaml'
            if presets.is_file():
                digest = hashlib.sha256(request['urdf_text'].replace('\r\n', '\n').encode()).hexdigest()
                for preset in _load_generic_profiles(presets):
                    if preset['urdf_sha256'] != digest:
                        continue
                    source_names = {j.name for j in clip.joints}
                    if preset['source_root'] not in source_names:
                        break
                    matched_preset = preset
                    import numpy as np
                    basis = np.asarray(preset['source_to_robot']) @ job['source_basis']
                    analysis['mapping'].update(source_root=preset['source_root'], source_to_robot=basis.tolist())
                    pairs = preset['targets']
                    for target in analysis['mapping']['targets']:
                        source = pairs.get(target['target'], '')
                        target.update(source=source if source in source_names else '', confidence='preset',
                                      reason='已知模型部位候选，请核对动作骨架')
                    break
        identity = {'version': 1, 'source_basis_version': 1, 'urdf': request['urdf_text'], 'up_axis': job['up_axis'],
                    'scale': job['scale'], 'reference': clip.frames[0].tolist(),
                    'skeleton': [(j.name, j.parent, j.offset.tolist(), j.channels) for j in clip.joints]}
        template_identity = {
            'version': 1,
            'source_basis_version': 1,
            'urdf': request['urdf_text'],
            'up_axis': job['up_axis'],
            'scale': job['scale'],
            'topology': [(j.name, j.parent) for j in clip.joints if not j.is_end],
        }
        if matched_preset is not None:
            # A restored/updated preset must supersede saved fallback mappings.
            identity['preset'] = matched_preset
            template_identity['preset'] = matched_preset
        if job.get('simulation'):
            sim_urdf = (directory / 'robot.urdf').read_text()
            identity['urdf'] = sim_urdf
            identity['simulation_limits'] = job['simulation']['limits']
            identity['pose_fit_version'] = 3
            template_identity['urdf'] = sim_urdf
            template_identity['simulation_limits'] = job['simulation']['limits']
            template_identity['pose_fit_version'] = 3
        job['profile_key'] = hashlib.sha256(json.dumps(identity, sort_keys=True).encode()).hexdigest()
        job['template_key'] = hashlib.sha256(json.dumps(template_identity, sort_keys=True).encode()).hexdigest()
        job['matched_preset'] = matched_preset
        job['generic'] = True
        job['status'].update(analysis, mapping_origin='suggested')
        if self.profiles_dir is None:
            return False
        path = self.profiles_dir / (job['profile_key'] + '.json')
        if not path.is_file():
            return False
        try:
            if path.stat().st_size > 1024 * 1024:
                raise ValueError('映射记录过大')
            saved = json.loads(path.read_text())
            if not isinstance(saved, dict) or saved.get('version') != 1:
                raise ValueError('映射版本不兼容')
            mapping = saved['mapping']
            reference = mapping.get('reference_frame', 0)
            if (type(reference) is not int or not 0 <= reference < len(clip.frames)
                    or saved.get('reference') != clip.frames[reference].tolist()):
                raise ValueError('参考姿势已改变')
            GenericRetargeter(directory / 'robot.urdf', mapping, clip,
                              up_axis=job['up_axis'], scale=job['scale'])
            job['status'].update(mapping=mapping, mapping_origin='saved')
            return not request.get('review_mapping', False)
        except (OSError, ValueError, TypeError, KeyError, AttributeError) as exc:
            job['status']['mapping_origin'] = 'invalid'
            job['status']['warnings'].append(f'已保存映射需重新确认：{exc}')
            return False

    def load_template_mapping(self, job):
        """Load a previously confirmed skeleton-topology template for auto-parsing."""
        if self.templates_dir is None or 'template_key' not in job:
            return None
        path = self.templates_dir / (job['template_key'] + '.json')
        if not path.is_file():
            return None
        try:
            from bvh_broadcaster.generic_retarget import GenericRetargeter
            if path.stat().st_size > 1024 * 1024:
                return None
            saved = json.loads(path.read_text(encoding='utf-8'))
            if not isinstance(saved, dict) or saved.get('version') != 1:
                return None
            mapping = copy.deepcopy(saved.get('mapping'))
            if not isinstance(mapping, dict):
                return None
            clip = job['clip']
            ref = mapping.get('reference_frame', 0)
            if type(ref) is not int or not 0 <= ref < len(clip.frames):
                mapping['reference_frame'] = 0
            GenericRetargeter(
                job['directory'] / 'robot.urdf',
                mapping,
                clip,
                up_axis=job['up_axis'],
                scale=job['scale'],
            )
            return mapping
        except (OSError, ValueError, TypeError, KeyError, AttributeError):
            return None

    def _remember_template(self, job, mapping):
        if self.templates_dir is None or 'template_key' not in job:
            return False
        self.templates_dir.mkdir(parents=True, exist_ok=True)
        normalized = copy.deepcopy(mapping)
        normalized['reference_frame'] = 0
        record = {'version': 1, 'mapping': normalized}
        path = self.templates_dir / (job['template_key'] + '.json')
        temporary = None
        try:
            with tempfile.NamedTemporaryFile(mode='w', dir=self.templates_dir, delete=False) as handle:
                temporary = Path(handle.name)
                json.dump(record, handle, allow_nan=False)
            os.replace(temporary, path)
        finally:
            if temporary is not None:
                temporary.unlink(missing_ok=True)
        return True

    def publish_profile_mapping(self, job, mapping):
        """Publish per-file mapping without overwriting a differing operator record."""
        if self.profiles_dir is None or 'profile_key' not in job:
            return False
        self.profiles_dir.mkdir(parents=True, exist_ok=True)
        path = self.profiles_dir / (job['profile_key'] + '.json')
        record = {
            'version': 1,
            'mapping': mapping,
            'reference': job['clip'].frames[mapping.get('reference_frame', 0)].tolist(),
        }
        if not path.exists():
            from .actions import write_action_text
            try:
                write_action_text(path, json.dumps(record, allow_nan=False))
                return True
            except FileExistsError:
                pass
        try:
            if path.stat().st_size <= 1024 * 1024:
                current = json.loads(path.read_text(encoding='utf-8'))
                if isinstance(current, dict) and all(current.get(k) == v for k, v in record.items()):
                    return True
        except (FileNotFoundError, ValueError, OSError):
            pass
        return False

    def _remember_mapping(self, job, mapping):
        if self.profiles_dir is None:
            return False
        self.profiles_dir.mkdir(parents=True, exist_ok=True)
        record = {'version': 1, 'mapping': mapping,
                  'reference': job['clip'].frames[mapping.get('reference_frame', 0)].tolist()}
        path = self.profiles_dir / (job['profile_key'] + '.json')
        temporary = None
        try:
            with tempfile.NamedTemporaryFile(mode='w', dir=self.profiles_dir, delete=False) as handle:
                temporary = Path(handle.name)
                json.dump(record, handle, allow_nan=False)
            os.replace(temporary, path)
        finally:
            if temporary is not None:
                temporary.unlink(missing_ok=True)
        self._remember_template(job, mapping)
        return True

    def create(self, request):
        from bvh_broadcaster.bvh import BvhClip
        import numpy as np
        import pinocchio as pin
        if not isinstance(request, dict):
            raise ValueError('请提交 BVH 和 URDF 文件')
        if type(request.get('review_mapping', False)) is not bool:
            raise ValueError('重新确认映射选项必须为布尔值')
        if 'bvh_text' not in request and 'bvh_source' in request:
            request = {**request, 'bvh_text': self._source_text(request['bvh_source']),
                       'bvh_name': request['bvh_source']}
        for field in ('bvh_text', 'urdf_text'):
            if not isinstance(request.get(field), str) or not request[field].strip():
                raise ValueError('BVH 和 URDF 均不能为空')
        if sum(len(request[field].encode('utf-8')) for field in ('bvh_text', 'urdf_text')) > 20 * 1024 * 1024:
            raise ValueError('BVH 和 URDF 合计不能超过 20 MB')
        up_axis = request.get('up_axis', 'y_up')
        scale = request.get('scale', .01)
        if up_axis not in ('auto', 'y_up', 'z_up') or scale not in (.001, .01, 1.):
            raise ValueError('不支持的 BVH 坐标或单位')
        if '<!DOCTYPE' in request['urdf_text'].upper() or '<!ENTITY' in request['urdf_text'].upper():
            raise ValueError('URDF 不支持 DTD 或实体声明')
        from .motion_simulation import registered_simulation
        simulation = registered_simulation(request, self.models_root)
        urdf_text = simulation['urdf_text'] if simulation else request['urdf_text']
        robot = ET.fromstring(urdf_text)
        if robot.tag != 'robot':
            raise ValueError('请选择有效的 URDF robot 文件')
        links = [link.attrib['name'] for link in robot.findall('link')]
        edges = [(j.find('parent').attrib['link'], j.find('child').attrib['link'])
                 for j in robot.findall('joint')]
        children = [c for _, c in edges]
        roots = set(links) - set(children)
        if (len(set(links)) != len(links) or len(roots) != 1 or len(set(children)) != len(children)
                or any(p not in links or c not in links for p, c in edges)):
            raise ValueError('URDF 必须是连杆名称唯一、单根的完整关节树')
        seen, pending = set(), list(roots)
        while pending:
            parent = pending.pop()
            if parent in seen:
                raise ValueError('URDF 存在循环关节')
            seen.add(parent)
            pending.extend(c for p, c in edges if p == parent)
        if seen != set(links):
            raise ValueError('URDF 包含断开的连杆或循环关节')
        with self.lock:
            if any(j['status']['state'] == 'running' for j in self.jobs.values()):
                raise ValueError('已有转换正在进行，请等待完成')
            while len(self.jobs) >= 3:
                old = next(iter(self.jobs))
                import shutil
                shutil.rmtree(self.jobs.pop(old)['directory'])
            key = uuid.uuid4().hex
            directory = Path(self.directory.name) / key
            directory.mkdir()
            try:
                (directory / 'source.bvh').write_text(request['bvh_text'], encoding='utf-8')
                (directory / 'robot.urdf').write_text(urdf_text, encoding='utf-8')
                generic = request.get('retargeting') == 'generic'
                clip = BvhClip.load(directory / 'source.bvh', preserve_names=generic)
                from .motion_source import prepare_source
                up_axis, position_mode, source_basis = prepare_source(clip, up_axis)
                if generic:
                    from bvh_broadcaster.generic_retarget import _Robot
                    if self._robot_cache is not None:
                        urdf_digest = hashlib.sha256(urdf_text.encode('utf-8')).digest()
                        parsed_robot = self._robot_cache.get(urdf_digest)
                        if parsed_robot is None:
                            parsed_robot = _Robot(directory / 'robot.urdf')
                            self._robot_cache[urdf_digest] = parsed_robot
                    else:
                        parsed_robot = _Robot(directory / 'robot.urdf')
                    model = parsed_robot.model
                else:
                    parsed_robot = None
                    model = pin.buildModelFromUrdf(str(directory / 'robot.urdf'))
                if not generic and (model.nq < 1 or any(j.nq != 1 or j.nv != 1 for j in list(model.joints)[1:])
                        or not np.isfinite([model.lowerPositionLimit, model.upperPositionLimit,
                                           model.velocityLimit]).all()
                        or np.any(model.lowerPositionLimit >= model.upperPositionLimit)
                        or np.any(model.velocityLimit <= 0)):
                    raise ValueError('当前流程支持有位置、速度限位的独立双臂单自由度关节')
                sources = [j.name for j in clip.joints if not j.is_end]
                automatic = False
                template = None
                status = {'id': key, 'state': 'mapping', 'progress': 0,
                          'bvh_name': str(request.get('bvh_name', 'source.bvh'))[:160],
                          'urdf_name': str(request.get('urdf_name', 'robot.urdf'))[:160],
                          'robot_name': robot.attrib.get('name', 'robot'),
                          'frames': len(clip.frames), 'frame_time': clip.frame_time,
                          'joint_count': model.nq, 'source_joints': sources, 'robot_links': links,
                          'automatic_mapping': automatic, 'mapping': template if automatic else None}
                status.update(up_axis=up_axis, position_mode=position_mode)
                if simulation:
                    status.update(constraint_source='simulation',
                                  velocity_limit_rad_s=simulation['velocity_limit_rad_s'])
                from .motion_cache import resolve_model_collision_assets
                collision_assets = resolve_model_collision_assets(
                    self.models_root, request.get('model'),
                )
                self.jobs[key] = {'directory': directory, 'clip': clip, 'scale': scale,
                                  'up_axis': up_axis, 'source_basis': source_basis,
                                  'status': status, 'simulation': simulation,
                                  'collision_assets': collision_assets}
                if parsed_robot is not None:
                    self.jobs[key]['_parsed_robot'] = parsed_robot
                if generic:
                    builtin = (automatic and not simulation and not any(parsed_robot.missing)
                               and all(j.get('type') == 'revolute' and j.find('mimic') is None
                                       for j in parsed_robot.spec.values()))
                    automatic = self._generic_mapping(self.jobs[key], request, template if automatic else None)
                    status['joint_count'] = len(status['robot_joints'])
                    if (not automatic and builtin and status['mapping_origin'] == 'suggested'
                            and not request.get('review_mapping', False)):
                        self.jobs[key]['generic'] = False
                        automatic = True
                        status.update(mapping_origin='builtin', mapping=template, confirmation_required=False)
                    status['automatic_mapping'] = automatic
                    template = status['mapping']
            except Exception:
                import shutil
                self.jobs.pop(key, None)
                shutil.rmtree(directory)
                raise
        if automatic:
            return self.start(key, template)
        return self.status(key)

    def start(self, key, mapping, remember=False):
        from bvh_broadcaster.retarget import ArmRetargeter
        with self.lock:
            job = self._job(key)
            if job['status']['state'] not in ('mapping', 'failed'):
                raise ValueError('该任务已开始，请勿重复提交')
            if any(j['status']['state'] == 'running' for j in self.jobs.values()):
                raise ValueError('已有转换正在进行，请等待完成')
            if not isinstance(mapping, dict):
                raise ValueError('请先选择人体与机器人关节对应关系')
            if job.get('generic'):
                from bvh_broadcaster.generic_retarget import GenericRetargeter
                solver = GenericRetargeter(
                    job['directory'] / 'robot.urdf',
                    mapping,
                    job['clip'],
                    up_axis=job['up_axis'],
                    scale=job['scale'],
                    match_directions=bool(job.get('simulation')),
                    reference_pose=(job.get('simulation') or {}).get('reference_pose'),
                )
                if job.get('simulation'):
                    from .motion_simulation import position_filter
                    solver.position_filter = position_filter(job['simulation'], solver.robot.independent)
                    solver.mechanical_limits_enforced = False
                    solver.report.update(mechanical_limits_enforced=False, simulation_limits_enforced=True,
                                         velocity_limit_rad_s=job['simulation']['velocity_limit_rad_s'])
                job['status']['confirmation_required'] = False
                job['status']['mapping_saved'] = self._remember_mapping(job, mapping) if remember else False
            else:
                solver = ArmRetargeter(job['directory'] / 'robot.urdf', mapping, job['clip'],
                                       up_axis=job['up_axis'])
            if self.cache is not None:
                from .motion_cache import result_key
                job['cache_key'] = result_key(job, mapping)
                if self.cache.load(job['cache_key'], job['directory']):
                    try:
                        import numpy as np
                        from bvh_broadcaster.retarget import load_motion
                        with np.load(job['directory'] / 'motion.npz', allow_pickle=False) as motion:
                            if job.get('generic'):
                                solver.validate_result(motion['positions'])
                            else:
                                load_motion(job['directory'] / 'motion.npz', job['directory'] / 'robot.urdf')
                            if job.get('simulation'):
                                from .motion_simulation import validate_positions
                                validate_positions(job['simulation'], solver.names, motion['positions'])
                        summary = json.loads((job['directory'] / 'report.json').read_text())
                        json.loads((job['directory'] / 'preview.json').read_text())
                        job['status'].update(state='done', progress=100, error='', mapping=copy.deepcopy(mapping),
                                             summary=summary, result_cached=True, result_saved=True)
                        done_copy = copy.deepcopy(job['status'])
                        if callable(self.on_job_done):
                            try:
                                self.on_job_done(done_copy)
                            except Exception:
                                pass
                        return done_copy
                    except (OSError, ValueError, KeyError, TypeError):
                        pass
            job['status'].update(state='running', progress=0, error='', mapping=copy.deepcopy(mapping))
            self.thread = threading.Thread(target=self._convert, args=(key, solver), daemon=True)
            self.thread.start()
            return copy.deepcopy(job['status'])

    def _convert(self, key, solver):
        job = self.jobs[key]
        directory = job['directory']
        proc = None
        try:
            with self.lock:
                if self.stopping.is_set() or job.get('canceled'):
                    raise RuntimeError('转换已取消' if job.get('canceled') else '服务已停止，请重新导入')
            simulation = job.get('simulation')
            worker_simulation = (
                {**simulation, 'directory': str(simulation['directory'])}
                if simulation else None
            )
            from .motion_cache import snapshot_collision_assets
            raw_col_assets = job.get('collision_assets')
            snap_col_assets = (
                snapshot_collision_assets(raw_col_assets, directory)
                if raw_col_assets is not None else None
            )
            col_snapshot_stale = raw_col_assets is not None and snap_col_assets is None
            worker_input = {
                'generic': bool(job.get('generic')),
                'mapping': job['status']['mapping'],
                'up_axis': job['up_axis'],
                'scale': job['scale'],
                'robot_links': job['status']['robot_links'],
                'simulation': worker_simulation,
                'collision_assets': snap_col_assets,
            }
            (directory / 'worker_input.json').write_text(
                json.dumps(worker_input), encoding='utf-8'
            )
            with self.lock:
                if self.stopping.is_set() or job.get('canceled'):
                    raise RuntimeError('转换已取消' if job.get('canceled') else '服务已停止，请重新导入')
                proc = self.popen_factory(
                    [sys.executable, '-u', '-m', 'bvh_broadcaster.motion_library.motion_worker', str(directory)],
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    text=True,
                )
                self._active_key = key
                self._proc = proc
                job['proc'] = proc
            stderr_chunks = []
            stderr_total = 0
            stderr_limit = 256 * 1024

            def _drain_stderr():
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
                target=_drain_stderr, name='motion-stderr-drain', daemon=True,
            )
            stderr_thread.start()
            rc = None
            try:
                assert proc.stdout is not None
                for raw_line in proc.stdout:
                    with self.lock:
                        canceled = bool(job.get('canceled'))
                    if self.stopping.is_set() or canceled:
                        raise RuntimeError('转换已取消' if canceled else '服务已停止，请重新导入')
                    line = raw_line.strip()
                    if line.startswith('PROGRESS '):
                        try:
                            pct = int(line.split(' ', 1)[1])
                        except ValueError:
                            continue
                        with self.lock:
                            job['status']['progress'] = pct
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
                with self.lock:
                    if self._proc is proc:
                        self._proc = None
                    if self._active_key == key:
                        self._active_key = None
                    if job.get('proc') is proc:
                        job['proc'] = None
            if rc != 0:
                err_file = directory / 'worker_error.txt'
                err = err_file.read_text(encoding='utf-8').strip() if err_file.is_file() else ''
                if not err:
                    err = ''.join(stderr_chunks).strip()
                raise RuntimeError(err or '动作转换子进程失败')
            summary = json.loads((directory / 'report.json').read_text(encoding='utf-8'))
            if col_snapshot_stale:
                summary['collision_transient_error'] = True
            if self.cache is not None and not summary.get('collision_transient_error'):
                try:
                    self.cache.save(job['cache_key'], directory)
                    job['status']['result_saved'] = True
                except OSError as exc:
                    job['status']['cache_warning'] = f'结果未能保存，下次将重新转换：{exc}'
            with self.lock:
                job['status'].update(state='done', progress=100, summary=summary)
                done_copy = copy.deepcopy(job['status'])
            if callable(self.on_job_done):
                try:
                    self.on_job_done(done_copy)
                except Exception:
                    pass
        except Exception as exc:
            with self.lock:
                job['status'].update(state='failed', error=str(exc))

    def result(self, key, name):
        if name not in ('preview.json', 'motion.npz', 'report.json', 'robot.urdf'):
            raise FileNotFoundError('结果不存在')
        with self.lock:
            job = self._job(key)
            if job['status']['state'] != 'done':
                raise ValueError('转换尚未完成')
            return (job['directory'] / name).read_bytes()

    def cancel(self, key=None):
        """Atomically mark the target (or active) job canceled and terminate its subprocess."""
        proc = None
        marked = False
        with self.lock:
            target_key = key if key is not None else self._active_key
            if target_key is not None and target_key in self.jobs:
                job = self.jobs[target_key]
                job['canceled'] = True
                proc = job.get('proc')
                marked = True
            elif key is None:
                for job in self.jobs.values():
                    if job['status'].get('state') == 'running':
                        job['canceled'] = True
                        if proc is None:
                            proc = job.get('proc')
                        marked = True
                if proc is None:
                    proc = self._proc
        if proc is not None and proc.poll() is None:
            try:
                proc.terminate()
            except OSError:
                pass
            return True
        return marked

    def close(self):
        self.stopping.set()
        if self._proc is not None and self._proc.poll() is None:
            self._proc.terminate()
        if self.thread:
            self.thread.join(timeout=10)
        if not self.thread or not self.thread.is_alive():
            self.directory.cleanup()
