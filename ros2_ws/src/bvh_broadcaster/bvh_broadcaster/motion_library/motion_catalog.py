"""Read-only BVH saved-state inspection using the normal conversion identities."""

import copy
import hashlib
import json
import os
from pathlib import Path
import tempfile

from .motion import MotionJobs
from .motion_cache import (
    CACHE_SCHEMA_VERSION,
    FILES,
    digest,
    resolve_model_collision_assets,
    result_key,
)

_CATALOG_CACHE_LIMIT = 8
_CATALOG_CACHE_FILE = 'catalog_cache.json'


def _read_disk_catalog_cache(cache_dir: Path) -> dict:
    path = cache_dir / _CATALOG_CACHE_FILE
    try:
        data = json.loads(path.read_text(encoding='utf-8'))
    except (OSError, ValueError, TypeError):
        return {}
    if not isinstance(data, dict) or data.get('version') != 1:
        return {}
    entries = data.get('entries')
    if not isinstance(entries, dict):
        return {}
    return {
        fp: sources
        for fp, sources in entries.items()
        if isinstance(fp, str) and isinstance(sources, list)
    }


def _write_disk_catalog_cache(cache_dir: Path, entries: dict) -> None:
    try:
        cache_dir.mkdir(parents=True, exist_ok=True)
        trimmed = dict(list(entries.items())[-_CATALOG_CACHE_LIMIT:])
        payload = json.dumps({'version': 1, 'entries': trimmed}, ensure_ascii=False)
        temporary = None
        try:
            with tempfile.NamedTemporaryFile(
                mode='w', encoding='utf-8', dir=cache_dir, delete=False
            ) as handle:
                temporary = Path(handle.name)
                handle.write(payload)
            os.replace(temporary, cache_dir / _CATALOG_CACHE_FILE)
        finally:
            if temporary is not None:
                temporary.unlink(missing_ok=True)
    except OSError:
        pass


class _CatalogJobs(MotionJobs):
    def start(self, key, mapping, remember=False):
        # Catalog discovery prepares mappings but never schedules conversion.
        return self.status(key)


def _catalog_fingerprint(jobs, request, names):
    hasher = hashlib.sha256()
    urdf_text = request.get('urdf_text')
    urdf_hash = hashlib.sha256(urdf_text.encode('utf-8')).hexdigest() if isinstance(urdf_text, str) else ''
    req_summary = {
        'model': request.get('model'),
        'retargeting': request.get('retargeting'),
        'up_axis': request.get('up_axis'),
        'scale': request.get('scale'),
        'urdf_sha256': urdf_hash,
        'cache_schema': CACHE_SCHEMA_VERSION,
    }
    col_assets = resolve_model_collision_assets(jobs.models_root, request.get('model'))
    if col_assets:
        req_summary['collision_assets'] = {
            k: v for k, v in col_assets.items() if k.endswith('_sha256')
        }
    hasher.update(json.dumps(req_summary, sort_keys=True).encode('utf-8'))

    if jobs.actions_dir is not None:
        for name in names:
            hasher.update(b'\0bvh\0' + name.encode('utf-8'))
            try:
                hasher.update(digest(jobs.actions_dir / name).encode('ascii'))
            except OSError:
                hasher.update(b'missing')

    if jobs.profiles_dir is not None and jobs.profiles_dir.is_dir():
        for path in sorted(jobs.profiles_dir.glob('*.json')):
            hasher.update(b'\0prof\0' + path.name.encode('utf-8'))
            try:
                hasher.update(digest(path).encode('ascii'))
            except OSError:
                hasher.update(b'missing')

    if jobs.cache is not None and jobs.cache.directory.is_dir():
        for entry in sorted(jobs.cache.directory.iterdir()):
            if not entry.is_dir():
                continue
            hasher.update(b'\0cache\0' + entry.name.encode('utf-8'))
            manifest = entry / 'manifest.json'
            try:
                hasher.update(manifest.read_bytes())
            except OSError:
                hasher.update(b'no-manifest')
            for fname in FILES:
                f = entry / fname
                try:
                    st = f.stat()
                    hasher.update(f'{fname}:{st.st_size}:{st.st_mtime_ns}'.encode('utf-8'))
                except OSError:
                    hasher.update(f'{fname}:missing'.encode('utf-8'))

    model_name = request.get('model')
    if isinstance(model_name, str) and model_name and jobs.models_root is not None:
        model_dir = Path(jobs.models_root) / model_name
        if model_dir.is_dir():
            for cfg_name in ('simulation_limits.yaml', 'motion_preview_limits.yaml'):
                sim_cfg = model_dir / 'config' / cfg_name
                if sim_cfg.is_file():
                    try:
                        hasher.update(b'\0simcfg\0' + sim_cfg.read_bytes())
                    except OSError:
                        pass
                    break
            mujoco_dir = model_dir / 'mujoco'
            if mujoco_dir.is_dir():
                for xml in sorted(mujoco_dir.glob('*.xml')):
                    try:
                        hasher.update(b'\0xml\0' + xml.name.encode('utf-8') + xml.read_bytes())
                    except OSError:
                        pass

    return hasher.hexdigest()


def source_statuses(jobs, request):
    request = {key: value for key, value in request.items() if key != 'bvh_text'}
    names = jobs.sources()
    if jobs.cache is None:
        return [{'name': name, 'saved': False} for name in names]

    fingerprint = _catalog_fingerprint(jobs, request, names)
    with jobs.lock:
        cache = getattr(jobs, '_catalog_cache', None)
        if cache is None:
            cache = {}
            jobs._catalog_cache = cache
        cached = cache.get(fingerprint)
        if cached is not None:
            return copy.deepcopy(cached)

    disk_entries = _read_disk_catalog_cache(jobs.cache.directory)
    disk_cached = disk_entries.get(fingerprint)
    if disk_cached is not None:
        with jobs.lock:
            cache = getattr(jobs, '_catalog_cache', None)
            if cache is None:
                cache = {}
                jobs._catalog_cache = cache
            cache.pop(fingerprint, None)
            cache[fingerprint] = copy.deepcopy(disk_cached)
            while len(cache) > _CATALOG_CACHE_LIMIT:
                cache.pop(next(iter(cache)))
        return copy.deepcopy(disk_cached)

    inspector = _CatalogJobs(jobs.actions_dir, jobs.profiles_dir, jobs.models_root,
                             jobs.cache.directory)
    inspector._robot_cache = {}
    digest_cache = {}
    try:
        sources = []
        for name in names:
            try:
                status = inspector.create({**request, 'bvh_source': name,
                                           'review_mapping': False})
                job = inspector.jobs[status['id']]
                mapping = status['mapping']
                saved = bool(status['automatic_mapping'] and mapping
                             and inspector.cache.has(result_key(job, mapping, digest_cache=digest_cache)))
                sources.append({'name': name, 'saved': saved})
            except ImportError:
                raise
            except Exception as exc:
                sources.append({'name': name, 'saved': False, 'error': str(exc)})
    finally:
        inspector.close()

    with jobs.lock:
        cache = getattr(jobs, '_catalog_cache', None)
        if cache is None:
            cache = {}
            jobs._catalog_cache = cache
        cache.pop(fingerprint, None)
        cache[fingerprint] = copy.deepcopy(sources)
        while len(cache) > _CATALOG_CACHE_LIMIT:
            cache.pop(next(iter(cache)))
        disk_entries.pop(fingerprint, None)
        disk_entries[fingerprint] = copy.deepcopy(sources)
    _write_disk_catalog_cache(jobs.cache.directory, disk_entries)
    return sources
