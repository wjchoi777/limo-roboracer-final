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


CONFIG_BY_MODEL = {'PRO': 'robot.yaml', 'LIMO1': 'default_LIMO1.yaml'}


def detect_model(repo=None):
    repo = repo or find_repo()
    diag = os.path.join(repo, 'real', 'diag')
    if diag not in sys.path:
        sys.path.insert(0, diag)
    import diaglib
    return diaglib.detect_model()


def config_path(repo, model=None):
    if model is None:
        model = detect_model(repo)[0]
    name = CONFIG_BY_MODEL.get(model, CONFIG_BY_MODEL['PRO'])
    path = os.path.join(repo, 'real', 'config', name)
    if not os.path.isfile(path):
        raise RuntimeError('missing %s\n  next step: re-clone the repository; this file is '
                           'the configuration the launch files read for %s' % (path, model))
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

def path_verdict(logdir):
    import json
    path = os.path.join(logdir, 'precompute_real.json')
    if not os.path.isfile(path):
        return 'MISSING', ['%s 가 없다 (경로 계산이 끝나지 않았다)' % path]
    try:
        with open(path) as fh:
            report = json.load(fh)
    except (OSError, ValueError) as exc:
        return 'MISSING', ['%s 를 읽을 수 없다: %s' % (path, exc)]
    verdict = str(report.get('verdict') or 'MISSING').upper()
    warnings = report.get('warnings') or []
    if isinstance(warnings, str):
        warnings = [w.strip() for w in warnings.split('|') if w.strip()]
    return verdict, [str(w) for w in warnings]


def sampler_cmd(repo, logdir, cfg_path, interval=5.0, race_csv='race_raw.csv'):
    import yaml
    topics = []
    try:
        with open(cfg_path) as fh:
            cfg = yaml.safe_load(fh) or {}
        t = cfg.get('topics') or {}
        topics = [t.get('scan', '/scan'), t.get('odom', '/odom'),
                  t.get('odom_filtered', '/odometry/filtered'),
                  t.get('cmd_vel', '/cmd_vel')]
    except (OSError, ValueError):
        topics = ['/scan', '/odom', '/odometry/filtered', '/cmd_vel']
    return [sys.executable, '-u', script(repo, 'real', 'diag', 'load_sampler.py'),
            '--logdir', logdir, '--interval', '%.1f' % interval,
            '--topics', ','.join(t for t in topics if t),
            '--race-csv', race_csv]


def verdict_lines(verdict, warnings, mdir, logdir):
    head = {'WARN': 'WARN — 맵은 저장됐지만 전역 경로가 한계를 못 맞췄다. 이대로 주행하지 않는다.',
            'FAIL': 'FAIL — 전역 경로가 한계를 못 맞췄다. 이대로 주행하지 않는다.',
            'MISSING': 'FAIL — 경로 판정을 읽을 수 없다. 이대로 주행하지 않는다.'}
    lines = ['!' * 68, head.get(verdict, 'FAIL — 경로 판정 %s' % verdict), '!' * 68]
    for w in warnings[:8]:
        lines.append('  - %s' % w)
    lines += ['맵: %s' % mdir,
              '보고서: %s/precompute_real.md, %s/mapping_real.md' % (logdir, logdir),
              '다음 행동: 매핑을 다시 한다 — 트랙 통로 가운데로 0.2~0.3 m/s 로 한 바퀴,',
              '          출발점에 정확히 멈추고(폐합 오차 0.3 m 이하) Ctrl+C 를 한 번만 누른다.',
              '          맵이 좋은데도 WARN 이면 경로만 다시 계산한다 —',
              '          ros2 launch real/launch/mapping.launch.py path_only:=true']
    return lines
