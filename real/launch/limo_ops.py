import os
import sys

MARKER = os.path.join('real', 'race', 'race_node_real.py')


def _walk_up(start):
    p = os.path.abspath(start)
    while True:
        if os.path.isfile(os.path.join(p, MARKER)):
            return p
        nxt = os.path.dirname(p)
        if nxt == p:
            return None
        p = nxt


def find_repo():
    for cand in (os.environ.get('LIMO_REPO'),
                 os.path.dirname(os.path.abspath(__file__)),
                 os.getcwd()):
        if not cand:
            continue
        found = _walk_up(cand)
        if found:
            return found
    raise RuntimeError(
        'cannot find the repository: no real/race/race_node_real.py above this launch file '
        'or above the current directory.\n'
        '  next step: cd into the clone (the directory that holds real/) and run the command '
        'again, or export LIMO_REPO=<clone directory>')


def config_path(repo):
    path = os.path.join(repo, 'real', 'config', 'robot.yaml')
    if not os.path.isfile(path):
        raise RuntimeError('missing %s\n  next step: re-clone the repository; this file is '
                           'the only configuration the launch files read' % path)
    return path


def script(repo, *parts):
    path = os.path.join(repo, *parts)
    if not os.path.isfile(path):
        raise RuntimeError('missing %s\n  next step: re-clone the repository' % path)
    return path


def map_dir(repo, map_name):
    return os.path.join(repo, 'real', 'race', 'maps', map_name)


def logdir(repo):
    import time
    env = os.environ.get('LIMO_LOGDIR')
    path = env or os.path.join(repo, 'logs', 'run_%s' % time.strftime('%Y%m%d_%H%M%S'))
    os.makedirs(path, exist_ok=True)
    return path


def truthy(value):
    return str(value).strip().lower() in ('1', 'true', 'yes', 'on')


def light_stage(cfg_path):
    import yaml
    with open(cfg_path) as fh:
        cfg = yaml.safe_load(fh) or {}
    try:
        return int(cfg.get('light_stage', 2))
    except (TypeError, ValueError):
        raise RuntimeError('light_stage in %s must be 1, 2 or 3' % cfg_path)


def staged_config(repo, cfg_path, stage):
    if stage <= 2:
        return cfg_path
    import subprocess
    out_dir = os.path.join(repo, 'logs', 'tmp')
    os.makedirs(out_dir, exist_ok=True)
    out = os.path.join(out_dir, 'robot_light%d.yaml' % stage)
    cmd = [sys.executable, script(repo, 'real', 'diag', 'make_light_config.py'),
           '--stage', str(stage), cfg_path, out]
    res = subprocess.run(cmd, capture_output=True, text=True, timeout=120)
    if res.returncode != 0 or not os.path.isfile(out):
        raise RuntimeError('light_stage %d copy failed: %s\n  next step: set light_stage back '
                           'to 2 in %s' % (stage, res.stderr.strip(), cfg_path))
    print('light_stage %d: driving on %s' % (stage, out))
    return out


def common_args(cfg_path, map_name, sim):
    args = ['--config', cfg_path, '--map-name', map_name]
    if sim:
        args += ['--sim']
    return args


def banner(lines):
    bar = '=' * 72
    out = [bar]
    out += ['  ' + line for line in lines]
    out += [bar]
    return '\n'.join(out)
