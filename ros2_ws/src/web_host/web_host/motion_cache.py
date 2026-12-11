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
CACHE_SCHEMA_VERSION = 2


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def result_key(job, mapping, digest_cache=None):
    del digest_cache  # kept for call-site compatibility
    directory = job['directory']
    inputs = {name: digest(directory / name) for name in ('source.bvh', 'robot.urdf')}
    inputs['cache_schema'] = CACHE_SCHEMA_VERSION
    simulation = job.get('simulation')
    if simulation:
        inputs['constraints'] = simulation['config_sha256']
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
