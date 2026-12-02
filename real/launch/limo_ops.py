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


def _diaglib(repo=None):
    diag = os.path.join(repo or find_repo(), 'real', 'diag')
    if diag not in sys.path:
        sys.path.insert(0, diag)
    import diaglib
    return diaglib


def detect_model(repo=None):
    return _diaglib(repo).detect_model()


def config_path(repo, model=None):
    dl = _diaglib(repo)
    if model is None:
        model = dl.detect_model()[0]
    path = os.path.join(repo, 'real', 'config',
                        dl.CONFIG_BY_MODEL.get(model, 'robot.yaml'))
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
    import tempfile
    env = os.environ.get('LIMO_LOGDIR')
    if env:
        os.makedirs(env, exist_ok=True)
        return env
    root = os.path.join(repo, 'logs')
    os.makedirs(root, exist_ok=True)
    path = tempfile.mkdtemp(prefix='run_%s_' % time.strftime('%Y%m%d_%H%M%S'), dir=root)
    # Docker runs as root; the robot's SSH account must be able to scp the logs.
    os.chmod(path, 0o755)
    return path


def map_session(repo):
    race = os.path.join(repo, 'real', 'race')
    if race not in sys.path:
        sys.path.insert(0, race)
    import map_session
    return map_session


def truthy(value):
    return str(value).strip().lower() in ('1', 'true', 'yes', 'on')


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
