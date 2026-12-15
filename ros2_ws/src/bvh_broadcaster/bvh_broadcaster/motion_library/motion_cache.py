"""Content-addressed offline conversion results; partial/corrupt entries are misses."""

from contextlib import contextmanager
import fcntl
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import shutil
import tempfile


FILES = ('motion.npz', 'preview.json', 'report.json', 'robot.urdf')
CACHE_SCHEMA_VERSION = 4


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def resolve_model_collision_assets(models_root, model_name):
    """Resolve optional sibling collision URDF/SRDF, coupled_limits, and standing.json with digests."""
    if not models_root or not isinstance(model_name, str) or not model_name:
        return None
    if model_name != Path(model_name).name or model_name in ('.', '..'):
        return None
    try:
        model_dir = Path(models_root) / model_name
        col_urdf = model_dir / 'urdf' / f'{model_name}.rl.urdf'
        srdf = model_dir / 'urdf' / f'{model_name}.srdf'
        if not (col_urdf.is_file() and srdf.is_file()):
            return None
        coupled = model_dir / 'config' / 'coupled_limits.yaml'
        standing = model_dir / 'config' / 'standing.json'
        has_coupled = coupled.is_file()
        has_standing = standing.is_file()
        return {
            'collision_urdf': str(col_urdf),
            'collision_urdf_sha256': digest(col_urdf),
            'srdf': str(srdf),
            'srdf_sha256': digest(srdf),
            'coupled_limits': str(coupled) if has_coupled else '',
            'coupled_limits_sha256': digest(coupled) if has_coupled else '',
            'standing': str(standing) if has_standing else '',
            'standing_sha256': digest(standing) if has_standing else '',
        }
    except OSError:
        return None


def snapshot_collision_assets(collision_assets, target_dir):
    """Copy collision assets into `target_dir` and verify digests to prevent TOCTOU drift."""
    if not isinstance(collision_assets, dict):
        return None
    dst_dir = Path(target_dir)
    out = dict(collision_assets)
    mappings = (
        ('collision_urdf', 'collision_urdf_sha256', 'collision_snapshot.rl.urdf', True),
        ('srdf', 'srdf_sha256', 'collision_snapshot.srdf', True),
        ('coupled_limits', 'coupled_limits_sha256', 'collision_coupled_limits.yaml', False),
        ('standing', 'standing_sha256', 'collision_standing.json', False),
    )
    try:
        for path_key, sha_key, snap_name, required in mappings:
            src_raw = str(collision_assets.get(path_key) or '')
            expected_sha = str(collision_assets.get(sha_key) or '')
            if not src_raw:
                if required:
                    return None
                out[path_key] = ''
                continue
            data = Path(src_raw).read_bytes()
            actual_sha = hashlib.sha256(data).hexdigest()
            if expected_sha and actual_sha != expected_sha:
                return None
            snap_path = dst_dir / snap_name
            snap_path.write_bytes(data)
            out[path_key] = str(snap_path)
            out[sha_key] = actual_sha
        return out
    except OSError:
        return None


def result_key(job, mapping, digest_cache=None):
    del digest_cache  # kept for call-site compatibility
    directory = job['directory']
    inputs = {name: digest(directory / name) for name in ('source.bvh', 'robot.urdf')}
    inputs['cache_schema'] = CACHE_SCHEMA_VERSION
    simulation = job.get('simulation')
    if simulation:
        inputs['constraints'] = simulation['config_sha256']
    collision_assets = job.get('collision_assets')
    if isinstance(collision_assets, dict):
        col_digests = {
            k: v for k, v in collision_assets.items()
            if k.endswith('_sha256') and isinstance(v, str)
        }
        if col_digests:
            inputs['collision_assets'] = col_digests
    selected = {key: value for key, value in mapping.items() if key != 'targets'}
    if 'targets' in mapping:
        selected['targets'] = sorted(({'target': entry['target'], 'source': entry['source']}
                                     for entry in mapping['targets'] if entry.get('source')),
                                    key=lambda entry: entry['target'])
    identity = {'inputs': inputs, 'mapping': selected, 'generic': job.get('generic', False),
                'up_axis': job['up_axis'], 'scale': job['scale']}
    return hashlib.sha256(json.dumps(identity, sort_keys=True, allow_nan=False).encode()).hexdigest()


class ResultCache:
    def __init__(self, directory):
        self.directory = Path(directory)

    @contextmanager
    def _key_lock(self, key, *, exclusive: bool):
        if exclusive:
            self.directory.mkdir(parents=True, exist_ok=True)
        lock_path = self.directory / f'.{key}.lock'
        try:
            handle = lock_path.open('a+b')
        except OSError:
            if exclusive:
                raise
            # Support shared read-only cache directories gracefully on read paths.
            yield
            return
        with handle:
            fcntl.flock(handle.fileno(), fcntl.LOCK_EX if exclusive else fcntl.LOCK_SH)
            try:
                yield
            finally:
                fcntl.flock(handle.fileno(), fcntl.LOCK_UN)

    def _validate_entry(self, key):
        path = self.directory / key
        try:
            manifest_path = path / 'manifest.json'
            if manifest_path.stat().st_size > 16384:
                return None
            manifest = json.loads(manifest_path.read_text())
            if manifest['key'] != key or set(manifest['files']) != set(FILES):
                return None
            for name in FILES:
                file = path / name
                if file.stat().st_size > 128 * 1024 * 1024 or digest(file) != manifest['files'][name]:
                    return None
            return path
        except (OSError, ValueError, KeyError, TypeError):
            return None

    def has(self, key):
        if not self.directory.is_dir():
            return False
        with self._key_lock(key, exclusive=False):
            return self._validate_entry(key) is not None

    def load(self, key, destination):
        if not self.directory.is_dir():
            return False
        with self._key_lock(key, exclusive=False):
            path = self._validate_entry(key)
            if path is None:
                return False
            try:
                for name in FILES:
                    shutil.copyfile(path / name, destination / name)
                return True
            except OSError:
                return False

    def save(self, key, source):
        with self._key_lock(key, exclusive=True):
            with tempfile.TemporaryDirectory(prefix='.writing-', dir=self.directory) as temporary:
                pending = Path(temporary) / key
                pending.mkdir()
                hashes = {}
                for name in FILES:
                    shutil.copyfile(source / name, pending / name)
                    hashes[name] = digest(pending / name)
                (pending / 'manifest.json').write_text(json.dumps({'key': key, 'files': hashes}))
                destination = self.directory / key
                # Existing entries are disposable cache data, including a failed earlier write.
                if destination.exists():
                    shutil.rmtree(destination)
                os.replace(pending, destination)
