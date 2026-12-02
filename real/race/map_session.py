"""Bind real-car readiness to the latest successful mapping and path build."""
import hashlib
import json
import os
from pathlib import Path
import shutil
import tempfile
import time
import uuid

import numpy as np
import yaml

STATE_FILE = '.path_session.json'


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def read(directory):
    try:
        return json.loads((Path(directory) / STATE_FILE).read_text())
    except (OSError, ValueError):
        return {}


def write(directory, state):
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    state['updated_at'] = time.time()
    with tempfile.NamedTemporaryFile(mode='w', dir=directory, delete=False) as file:
        json.dump(state, file, indent=2)
        temporary = file.name
    os.replace(temporary, directory / STATE_FILE)
    return state


def request_mapping(directory):
    return write(directory, dict(generation=uuid.uuid4().hex,
                                 stage='mapping_requested', mapping_complete=False))


def begin_mapping(directory):
    """Invalidate first, then preserve previous artifacts outside the active paths."""
    directory = Path(directory)
    state = request_mapping(directory)
    names = ['map.yaml', 'map.pgm', 'map.pbstream', 'map_traj.npy',
             'map_traj_odom.npy', 'start_pose.yaml', 'global_path.npz']
    previous = directory / 'previous' / state['generation']
    for name in names:
        source = directory / name
        if source.exists():
            previous.mkdir(parents=True, exist_ok=True)
            shutil.move(str(source), str(previous / name))
    state['stage'] = 'mapping'
    return write(directory, state)


def input_hashes(directory):
    directory = Path(directory).resolve()
    metadata = yaml.safe_load((directory / 'map.yaml').read_text())
    image = (directory / metadata['image']).resolve()
    if image.parent != directory:
        raise RuntimeError('map image must be inside the current map directory')
    trajectory = np.load(directory / 'map_traj.npy', allow_pickle=False)
    if (trajectory.ndim != 2 or trajectory.shape[0] < 20
            or trajectory.shape[1] < 2 or not np.isfinite(trajectory).all()):
        raise RuntimeError('this mapping did not save a usable map_traj.npy')
    return {name: digest(directory / name)
            for name in ('map.yaml', image.name, 'map_traj.npy')}


def mapping_saved(directory, generation=None):
    state = read(directory)
    if generation is not None and state.get('generation') != generation:
        raise RuntimeError('a newer mapping session superseded this mapper')
    if state.get('stage') != 'mapping':
        raise RuntimeError('no current mapping session')
    state.update(stage='mapped', mapping_complete=True, inputs=input_hashes(directory))
    return write(directory, state)


def request_build(directory):
    state = read(directory)
    state.update(stage='building')
    return write(directory, state)


def begin_build(directory):
    state = request_build(directory)
    if not state.get('mapping_complete'):
        raise RuntimeError('the latest mapping has not saved its map and trajectory; map again')
    if input_hashes(directory) != state.get('inputs'):
        raise RuntimeError('map or trajectory changed after mapping; map again')
    return state['generation']


def finish_build(directory, generation, report):
    state = read(directory)
    if state.get('generation') != generation:
        raise RuntimeError('a newer mapping session superseded this path build')
    state.update(stage='failed', verdict=report['verdict'])
    write(directory, state)
    if report['verdict'] != 'PASS':
        return False
    if input_hashes(directory) != state.get('inputs'):
        raise RuntimeError('map or trajectory changed during path generation')
    output = Path(report['out']).resolve()
    if output != (Path(directory) / 'global_path.npz').resolve():
        raise RuntimeError('the current map needs its own global_path.npz')
    state.update(stage='ready', path_sha256=digest(output))
    write(directory, state)
    return True


def require_ready(directory):
    state = read(directory)
    if state.get('stage') != 'ready' or state.get('verdict') != 'PASS':
        raise RuntimeError('the latest mapping/path build is not PASS; run mapping.launch.py again')
    if input_hashes(directory) != state.get('inputs'):
        raise RuntimeError('map or trajectory changed after PASS; map again')
    if digest(Path(directory) / 'global_path.npz') != state.get('path_sha256'):
        raise RuntimeError('global_path.npz is not the latest PASS output; rebuild it')
    return state
