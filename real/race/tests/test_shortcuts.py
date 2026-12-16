#!/usr/bin/env python3
"""The robot-screen shortcuts in sc.sh: names, what they run, and the day order."""
import os
import re
import shlex
import subprocess
import tempfile
from pathlib import Path
import unittest

REPO = Path(__file__).resolve().parents[3]
SC = REPO / 'sc.sh'
TEXT = SC.read_text()
RUNBOOK = (REPO / 'RUNBOOK.md').read_text()
SHORTCUTS = ('sp', 'rr', 'xm', 'xr', 'xp', 'bye', 'bu', 'ct', 'dc', 'mc', 'mp', 'pt', 'rc', 'ep',
             'er', 'rv', 'wf', 'wn', 'sc')
INSTALLER = REPO / 'i'
INSTALL_SH = INSTALLER.read_text()
HOST_SH = (REPO / 'real/race/tools/exam_host.sh').read_text()
DRIVE_SH = (REPO / 'real/race/tools/exam_drive.sh').read_text()
SHADOWED = ('dc', 'mc')


def bash(script):
    return subprocess.run(['bash', '-c', script], capture_output=True, text=True, timeout=60)


def body_of(name):
    match = re.search(r'^%s\(\) \{\n(.*?)^\}' % name, TEXT, re.S | re.M)
    assert match, 'no %s() in sc.sh' % name
    return match.group(1)


class SudoPrompt(unittest.TestCase):
    def test_setup_and_cleanup_ask_before_their_first_docker_call(self):
        for name in ('sp', 'bye'):
            self.assertIn('limo_sc_sudo_warmup || return 1', body_of(name),
                          '%s runs sudo inside timeout without a visible prompt' % name)
        self.assertLess(body_of('sp').index('limo_sc_sudo_warmup'),
                        body_of('sp').index('docker pull'))

    def test_the_drive_command_asks_inside_the_script_after_the_name_checks(self):
        host = HOST_SH
        self.assertIn('EXAM_STAGE=sudo\nsudo_warmup', host)
        self.assertLess(host.index('EXAM_STAGE=sudo'), host.index('EXAM_STAGE=정리'))
        for earlier in ('EXAM_STAGE=맵이름', 'EXAM_STAGE=전송'):
            self.assertLess(host.index(earlier), host.index('EXAM_STAGE=sudo'))
        self.assertIn('sudo -n true 2>/dev/null && return 0', host)
        self.assertIn("sudo -v || die", host)

    def test_root_and_containers_are_never_asked(self):
        body = body_of('limo_sc_sudo_warmup')
        self.assertIn('[ "$(id -u)" = "0" ] && return 0', body)
        self.assertIn('limo_sc_in_container && return 0', body)
        self.assertIn('sudo -n true', body)
        self.assertIn('sudo -v', body)

    def warmup(self, cached=True, accepted=True):
        stub = ('sudo() { if [ "$1" = "-n" ]; then return %d; fi; '
                'if [ "$1" = "-v" ]; then return %d; fi; return 1; }; '
                % (0 if cached else 1, 0 if accepted else 1))
        return bash('%s source %s && limo_sc_sudo_warmup && echo ok' % (stub, SC))

    def test_a_cached_timestamp_prints_nothing(self):
        res = self.warmup(cached=True)
        self.assertIn('ok', res.stdout)
        self.assertNotIn('비밀번호', res.stdout)

    def test_a_missing_timestamp_asks_once_before_any_docker_call(self):
        res = self.warmup(cached=False, accepted=True)
        self.assertIn('ok', res.stdout)
        self.assertIn('sudo 비밀번호', res.stdout)

    def test_a_refused_password_stops_with_one_line(self):
        res = self.warmup(cached=False, accepted=False)
        self.assertNotIn('ok', res.stdout)
        self.assertIn('실패: [sudo]', res.stderr)


class Names(unittest.TestCase):
    def test_sourcing_defines_every_shortcut(self):
        res = bash('source %s && for n in %s; do echo "$n=$(type -t $n)"; done'
                   % (SC, ' '.join(SHORTCUTS)))
        self.assertEqual(res.returncode, 0, res.stderr)
        for name in SHORTCUTS:
            self.assertIn('%s=function' % name, res.stdout)

    def test_no_shortcut_is_a_shell_builtin_or_keyword(self):
        res = bash('for n in %s; do t=$(type -t $n 2>/dev/null); '
                   'case "$t" in builtin|keyword) echo "$n=$t";; esac; done'
                   % ' '.join(SHORTCUTS))
        self.assertEqual(res.stdout.strip(), '', 'shortcut clashes with the shell: ' + res.stdout)

    def test_no_shortcut_shadows_a_command_we_need_on_the_robot(self):
        needed = ('ls', 'cd', 'rm', 'cp', 'mv', 'cat', 'ps', 'kill', 'df', 'du', 'dd', 'ln',
                  'ip', 'sh', 'bash', 'git', 'docker', 'python3', 'ros2', 'nmcli', 'scp',
                  'ssh', 'source', 'sudo', 'tail', 'less', 'nano', 'vi', 'rviz2', 'top',
                  'mkdir', 'echo', 'grep', 'find', 'tr', 'id', 'ssh-keygen', 'lsusb')
        self.assertEqual(set(SHORTCUTS) & set(needed), set())

    def test_the_only_path_command_a_shortcut_hides_is_the_documented_one(self):
        res = bash('for n in %s; do command -v $n >/dev/null 2>&1 && echo $n; done'
                   % ' '.join(SHORTCUTS))
        hidden = tuple(res.stdout.split())
        self.assertFalse(set(hidden) - set(SHADOWED), 'unexpected PATH collision: %r' % (hidden,))
        for name in SHADOWED:
            self.assertTrue('`%s` 를 가린다' % name in RUNBOOK,
                            'RUNBOOK does not say that %s is shadowed' % name)

    def test_the_file_is_sourced_not_executed_and_carries_no_comments(self):
        self.assertFalse(TEXT.startswith('#!'))
        for line in TEXT.splitlines():
            self.assertFalse(line.lstrip().startswith('#'), line)


class WhatTheyRun(unittest.TestCase):
    def test_bringup_sources_the_driver_workspace(self):
        self.assertIn('wego_ws', TEXT)
        self.assertIn('real/launch/bringup.launch.py', body_of('bu'))
        self.assertIn('LIMO1', body_of('bu'))

    def test_the_container_is_recreated_with_the_loopback_profiles(self):
        body = body_of('ct')
        self.assertIn('rm -f limo_race', body)
        self.assertIn('wj7777/limo_race:real-v3.6', TEXT)
        for needle in ('RMW_IMPLEMENTATION=rmw_cyclonedds_cpp', 'ROS_LOCALHOST_ONLY=0',
                       'CYCLONEDDS_URI=file://', 'FASTRTPS_DEFAULT_PROFILES_FILE=',
                       '--network host', '--privileged'):
            self.assertIn(needle, body, needle)
        self.assertNotIn('--ipc host', body)
        self.assertNotIn('ROS_LOCALHOST_ONLY=1', body)

    def test_the_container_shell_sources_itself(self):
        self.assertIn('bash --rcfile "$LIMO_SC_REPO/sc.sh" -i', body_of('ct'))
        self.assertIn('limo_sc_source_ros', TEXT[TEXT.index('if limo_sc_in_container; then'):])

    def test_the_launch_shortcuts_use_the_shipped_launch_files(self):
        self.assertIn('real/diag/dds_check.py --seconds', body_of('dc'))
        self.assertIn('--map-server', body_of('dc'))
        self.assertIn('real/launch/mapping.launch.py', body_of('mp'))
        self.assertIn('path_only:=true', body_of('pt'))
        self.assertIn('real/launch/race.launch.py', body_of('rc'))
        self.assertIn('--map-name exam --rviz-start', body_of('ep'))
        self.assertIn('map_name:=exam', body_of('er'))

    def test_rviz_runs_the_shipped_layout(self):
        body = body_of('rv')
        self.assertIn('real/launch/real.rviz', body)
        self.assertIn('limo_sc_source_ros', body)
        self.assertIn('command -v rviz2', body)

    def test_rv_finds_rviz_after_sourcing_ros(self):
        res = bash(f'''source {shlex.quote(str(SC))}
            PATH=/nonexistent
            limo_sc_source_ros() {{
              rviz2() {{ printf '%s\n' "$@"; }}
            }}
            rv''')
        self.assertEqual(res.returncode, 0, res.stderr)
        self.assertEqual(res.stdout.splitlines(), ['-d', str(REPO / 'real/launch/real.rviz')])

    def test_rv_talks_on_the_same_transport_as_rr(self):
        probe = 'rviz2() {{ echo "$RMW_IMPLEMENTATION $ROS_LOCALHOST_ONLY ${{CYCLONEDDS_URI:-none}}"; }}'
        for env, want in (('ROS_LOCALHOST_ONLY=0 CYCLONEDDS_URI=x', 'rmw_fastrtps_cpp 1 none'),
                          ('LIMO_RR_TRANSPORT=cyclone_lo', 'rmw_cyclonedds_cpp 0 file://')):
            res = bash(f'''source {shlex.quote(str(SC))}
                PATH=/nonexistent
                limo_sc_source_ros() {{ {probe.format()} }}
                export {env}
                rv''')
            self.assertEqual(res.returncode, 0, res.stderr)
            self.assertTrue(res.stdout.strip().startswith(want), res.stdout)
        self.assertIn('ROS_LOCALHOST_ONLY="$EXAM_LOCALHOST"', HOST_SH)
        self.assertIn('EXAM_RMW=rmw_fastrtps_cpp', HOST_SH)

    def test_the_map_copy_needs_a_source_and_calls_the_tool(self):
        body = body_of('mc')
        self.assertIn('real/race/tools/exam_map.py', body)
        self.assertIn('[ $# -lt 1 ]', body)
        res = bash('source %s && mc' % SC)
        self.assertEqual(res.returncode, 2)
        self.assertIn('쓰는 법', res.stderr)

    def test_the_wifi_shortcuts_are_host_only(self):
        self.assertIn("limo_sc_wifi off", body_of('wf'))
        self.assertIn("limo_sc_wifi on", body_of('wn'))
        wifi = body_of('limo_sc_wifi')
        self.assertIn('nmcli radio wifi', wifi)
        self.assertIn('limo_sc_in_container', wifi)

    def test_no_shortcut_changes_the_speed_or_the_gates(self):
        for name in ('rc', 'er'):
            body = body_of(name)
            for banned in ('speed', 'cov_xy_max', 'match_max', 'force', 'reverse'):
                self.assertNotIn(banned, body)


class ExamDay(unittest.TestCase):
    def test_the_map_install_stays_off_the_network(self):
        body = body_of('xm')
        self.assertIn('find_exam_map.py', body)
        self.assertIn('exam_map.py "$map"', body)
        for word in ('git ', 'pull', 'docker', 'build', 'nmcli'):
            self.assertNotIn(word, body)

    def test_the_exam_word_installs_the_map_then_drives_the_exam_map(self):
        lines = [l.strip() for l in body_of('xr').splitlines() if l.strip()]
        self.assertEqual(lines, ['xm "$@" || return 1', 'rr exam'])

    def test_a_failed_install_never_reaches_the_drive(self):
        with tempfile.TemporaryDirectory() as tmp:
            res = bash('source %s && rr() { echo DROVE; } && LIMO_SC_REPO=%s xr %s/none'
                       % (SC, REPO, tmp))
        self.assertNotIn('DROVE', res.stdout)
        self.assertNotEqual(res.returncode, 0)

    def test_the_path_word_asks_rr_for_the_path_alone(self):
        lines = [l.strip() for l in body_of('xp').splitlines() if l.strip()]
        self.assertEqual(lines, ['rr exam path'])
        self.assertIn('"${2:-}"', body_of('rr'))
        self.assertIn('[ "${2:-}" = path ] && EXAM_PATH_ONLY=1', HOST_SH)
        self.assertIn('[ "$EXAM_PATH_ONLY" = 1 ] && EXAM_ARGS+=(--path-only)', HOST_SH)

    def test_path_only_retires_the_old_path_computes_and_stops_before_driving(self):
        retire = DRIVE_SH.index('exam_map.retire_old_path')
        compute = DRIVE_SH.index('precompute_real.py --map-name exam --rviz-start')
        stop = DRIVE_SH.index("경로 저장 끝")
        drive = DRIVE_SH.index('ros2 launch real/launch/race.launch.py map_name')
        self.assertLess(retire, compute)
        self.assertLess(compute, stop)
        self.assertLess(stop, drive)
        self.assertIn('exit 0', DRIVE_SH[stop:drive])

    def test_setup_keeps_a_local_image_when_the_pull_fails_offline(self):
        body = body_of('sp')
        pull = body.index('pull "$image"')
        local = body.index('image inspect "$image"', pull)
        build = body.index('build -t "$image"', pull)
        self.assertLess(local, build)


class TwoCommands(unittest.TestCase):
    def test_setup_pulls_the_image_for_the_board_and_falls_back_to_a_build(self):
        body = body_of('sp')
        self.assertIn('git pull --ff-only', body)
        self.assertIn('pull "$image"', body)
        self.assertIn('build -t "$image"', body)
        self.assertIn('limo_sc_dockerfile', body)
        self.assertIn('mc "$map"', body)
        for line in body.splitlines():
            if line.strip().startswith(('echo', 'printf')):
                continue
            for cmd in ('git pull', 'limo_sc_docker pull', 'limo_sc_docker build'):
                if cmd in line:
                    self.assertIn('timeout ', line, line)
        for cmd in ('pull "$image"', 'build -t "$image"'):
            line = [l for l in body.splitlines() if cmd in l][0]
            self.assertIn('limo_sc_docker_t ', line)

    def test_each_model_has_its_own_image_and_dockerfile(self):
        res = bash('source %s && for m in PRO LIMO1; do '
                   'LIMO_MODEL=$m limo_sc_image; LIMO_MODEL=$m limo_sc_dockerfile; done' % SC)
        self.assertEqual(res.returncode, 0, res.stderr)
        out = res.stdout
        self.assertIn('wj7777/limo_race:pro-humble', out)
        self.assertIn('wj7777/limo_race:limo1-humble', out)
        self.assertIn('docker/Dockerfile.pro', out)
        self.assertIn('docker/Dockerfile.limo1', out)

    def test_the_drive_command_is_one_script_and_defaults_to_the_exam_map(self):
        body = body_of('rr')
        self.assertIn('real/race/tools/exam_host.sh', body)
        self.assertIn('"${1:-exam}"', body)
        res = bash('LIMO_MODEL= timeout 30 bash -c \'source "$1" && rr\' _ %s' % SC)
        self.assertEqual(res.returncode, 1)
        self.assertIn('rr 실패: [기종]', res.stderr)
        res = bash('LIMO_MODEL=PRO timeout 30 bash -c \'source "$1" && rr nope\' _ %s' % SC)
        self.assertEqual(res.returncode, 1)
        self.assertIn('rr 실패: [맵이름]', res.stderr)

    def test_the_installer_is_executable_and_adds_one_marked_line(self):
        self.assertTrue(os.access(str(INSTALLER), os.X_OK), 'i must be executable')
        self.assertIn('# limo-roboracer-final sc.sh', INSTALL_SH)
        self.assertIn('$HOME/.bashrc', INSTALL_SH)
        self.assertIn('grep -Fq', INSTALL_SH)
        self.assertIn('source ~', INSTALL_SH)
        self.assertIn('sp "$@"', INSTALL_SH)
        self.assertIn('source ~/.bashrc', INSTALL_SH)

    def test_the_cleanup_removes_the_container_the_line_and_the_clone_only(self):
        body = body_of('bye')
        self.assertIn('rm -f limo_race', body)
        self.assertIn('$LIMO_SC_MARK', body)
        self.assertIn('rm -rf "$LIMO_SC_REPO"', body)
        self.assertIn('race_node_real.py', body)
        self.assertNotIn('image rm', body)
        self.assertNotIn('rmi', body)
        self.assertIn('이미지는 그대로', body)

    def test_the_map_search_looks_at_the_usb_and_downloads_only(self):
        tool = (REPO / 'real/race/tools/find_exam_map.py').read_text()
        self.assertIn("'/media'", tool)
        self.assertIn("'Downloads'", tool)
        self.assertIn('find_exam_map.py', body_of('sp'))

    def test_the_host_script_never_looks_at_the_wifi(self):
        self.assertNotIn('nmcli', HOST_SH)
        self.assertNotIn('nmcli', DRIVE_SH)
        self.assertIn('와이파이 상태는 보지 않는다', HOST_SH)

    def test_the_host_script_clears_what_is_left(self):
        self.assertIn('rm -f "$EXAM_CONTAINER"', HOST_SH)
        self.assertIn('/dev/shm/fastrtps_*', HOST_SH)
        for pattern in ('real/launch/bringup.launch.py', 'race_node_real.py', 'limo_base',
                        'ydlidar_ros2_driver_node', 'ekf_node'):
            self.assertIn(pattern, HOST_SH)
        self.assertIn('kill -INT "$pid"', HOST_SH)
        self.assertIn('trap cleanup EXIT INT TERM', HOST_SH)

    def test_the_bringup_sits_where_each_model_needs_it(self):
        pro = HOST_SH[HOST_SH.index('if [ "$EXAM_MODEL" = PRO ]; then'):]
        self.assertIn('setsid env', pro)
        self.assertIn('real/launch/bringup.launch.py', pro)
        self.assertIn('ROS_LOCALHOST_ONLY="$EXAM_LOCALHOST"', pro)
        self.assertIn('RMW_IMPLEMENTATION="$EXAM_RMW"', pro)
        self.assertIn('--bringup', HOST_SH)
        self.assertIn('ros2 launch real/launch/bringup.launch.py', DRIVE_SH)
        self.assertIn('EXAM_RUN+=(--user', HOST_SH)

    def test_the_drive_script_waits_then_checks_both_the_topics_and_the_service(self):
        self.assertIn('dds_check.py --seconds 5', DRIVE_SH)
        self.assertIn('--map-server "$DRIVE_MAP_YAML"', DRIVE_SH)
        self.assertIn('map_server/get_state', DRIVE_SH)
        self.assertIn('precompute_real.py --map-name exam --rviz-start', DRIVE_SH)
        self.assertIn('race.launch.py map_name:="$DRIVE_MAP"', DRIVE_SH)
        self.assertIn('trap cleanup EXIT INT TERM', DRIVE_SH)

    def test_the_path_is_only_computed_when_the_exam_map_has_none(self):
        self.assertIn('[ "$DRIVE_MAP" = exam ] && [ ! -f '
                      '"$DRIVE_REPO/real/race/maps/exam/global_path.npz" ]', DRIVE_SH)

    def test_every_command_in_both_scripts_has_a_timeout(self):
        for name, text in (('exam_host.sh', HOST_SH), ('exam_drive.sh', DRIVE_SH)):
            for line in text.splitlines():
                for cmd in ('python3 real/', 'nmcli radio', 'docker '):
                    if cmd in line and 'timeout' not in line and 'EXAM_RUN' not in line \
                            and not line.strip().startswith(('#', 'printf', 'say', 'die')) \
                            and 'docker "${EXAM_RUN' not in line \
                            and 'sudo docker "${EXAM_RUN' not in line:
                        self.fail('%s: no timeout on %r' % (name, line.strip()))

    def test_a_failure_names_the_stage_in_one_line(self):
        for text in (HOST_SH, DRIVE_SH):
            self.assertIn("rr 실패: [%s] %s", text)
        res = bash('cd %s && LIMO_MODEL= timeout 30 bash real/race/tools/exam_host.sh exam'
                   % REPO)
        self.assertEqual(res.returncode, 1)
        self.assertIn('rr 실패: [기종]', res.stderr)
        res = bash('cd %s && LIMO_MODEL=PRO timeout 30 bash real/race/tools/exam_host.sh nope'
                   % REPO)
        self.assertIn('rr 실패: [맵이름]', res.stderr)
        res = bash('cd %s && timeout 30 bash real/race/tools/exam_drive.sh --bogus' % REPO)
        self.assertEqual(res.returncode, 1)
        self.assertIn('rr 실패: [init] 모르는 옵션', res.stderr)

    def test_the_transport_is_pinned_and_ignores_the_shell(self):
        self.assertNotIn('ROS_LOCALHOST_ONLY:-', HOST_SH)
        self.assertNotIn('RMW_IMPLEMENTATION:-', HOST_SH)
        self.assertIn('EXAM_RMW=rmw_fastrtps_cpp', HOST_SH)
        self.assertIn('EXAM_LOCALHOST=1', HOST_SH)
        for line in HOST_SH.splitlines():
            if 'ROS_LOCALHOST_ONLY' in line and 'EXAM_LOCALHOST=1' not in line:
                self.assertIn('$EXAM_LOCALHOST', line, line)
            if 'RMW_IMPLEMENTATION' in line and 'EXAM_RMW=' not in line:
                self.assertIn('$EXAM_RMW', line, line)

    def test_an_unused_dds_profile_file_is_not_passed_as_an_empty_value(self):
        self.assertNotIn('-e "CYCLONEDDS_URI=', HOST_SH)
        self.assertNotIn('-e "FASTRTPS_DEFAULT_PROFILES_FILE=', HOST_SH)
        self.assertIn('-u CYCLONEDDS_URI', HOST_SH)
        self.assertIn('-u FASTRTPS_DEFAULT_PROFILES_FILE', HOST_SH)
        self.assertIn('EXAM_DDS_ENV+=("CYCLONEDDS_URI=$EXAM_CYCLONE")', HOST_SH)

    def test_the_fallback_transport_is_one_named_value(self):
        self.assertIn('LIMO_RR_TRANSPORT', HOST_SH)
        self.assertIn('cyclone_lo', HOST_SH)
        self.assertIn('cyclonedds_lo.xml', HOST_SH)
        self.assertIn('fastdds_lo.xml', HOST_SH)
        block = RUNBOOK[RUNBOOK.index('### 3-A.'):RUNBOOK.index('## 4.')]
        self.assertIn('LIMO_RR_TRANSPORT=cyclone_lo', block)
        self.assertIn('rr exam', block)
        res = bash('cd %s && LIMO_MODEL=PRO LIMO_RR_TRANSPORT=bogus '
                   'timeout 30 bash real/race/tools/exam_host.sh exam' % REPO)
        self.assertEqual(res.returncode, 1)
        self.assertIn('rr 실패: [전송]', res.stderr)

    def test_neither_script_touches_the_speed_or_the_gates(self):
        for text in (HOST_SH, DRIVE_SH):
            for banned in ('speed_cap', 'cov_xy_max', 'match_max', 'reverse',
                           'manual-mode-confirmed', '--force'):
                self.assertNotIn(banned, text)


class HostScriptDryRun(unittest.TestCase):
    STUBS = {
        'docker': '#!/usr/bin/env bash\nprintf "%s\\n" "$@" >> "$CALLS/docker"\nexit 0\n',
        'sudo': '#!/usr/bin/env bash\ncase "$1" in -n|-v) exit 0;; esac\nexec "$@"\n',
        'pgrep': '#!/usr/bin/env bash\nexit 1\n',
        'ros2': ('#!/usr/bin/env bash\nprintf "%s\\n" "$@" >> "$CALLS/ros2"\n'
                 'printf "ROS_LOCALHOST_ONLY=%s RMW_IMPLEMENTATION=%s CYCLONEDDS_URI=%s\\n" '
                 '"$ROS_LOCALHOST_ONLY" "$RMW_IMPLEMENTATION" "$CYCLONEDDS_URI" '
                 '>> "$CALLS/ros2_env"\nexec sleep 30\n'),
        'rviz2': '#!/usr/bin/env bash\nprintf "%s\\n" "$@" >> "$CALLS/rviz2"\nexec sleep 30\n',
        'nmcli': ('#!/usr/bin/env bash\n'
                  'printf "%s\\n" "$*" >> "$CALLS/nmcli"\n'
                  'echo enabled\n'),
    }

    def run_host(self, model, map_name='exam'):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        stubs, calls, logs = root / 'bin', root / 'calls', root / 'logs'
        for d in (stubs, calls, logs):
            d.mkdir()
        for name, body in self.STUBS.items():
            (stubs / name).write_text(body)
            (stubs / name).chmod(0o755)
        ws = root / 'wego_ws' / 'install'
        ws.mkdir(parents=True)
        (ws / 'setup.bash').write_text('')
        env = dict(os.environ, HOME=str(root), PATH='%s:%s' % (stubs, os.environ['PATH']),
                   CALLS=str(calls), DISPLAY=':0', LIMO_MODEL=model,
                   LIMO_DRIVER_WS=str(root / 'wego_ws'), LIMO_EXAM_LOGS=str(logs / 'run'),
                   ROS_LOCALHOST_ONLY='0', RMW_IMPLEMENTATION='rmw_cyclonedds_cpp')
        env.pop('LIMO_RR_TRANSPORT', None)
        res = subprocess.run(['bash', str(REPO / 'real/race/tools/exam_host.sh'), map_name],
                             cwd=str(REPO), env=env, capture_output=True, text=True, timeout=120)
        docker = (calls / 'docker').read_text() if (calls / 'docker').exists() else ''
        return res, docker, calls

    def test_the_pro_run_keeps_the_bringup_on_the_host_and_the_drive_in_the_container(self):
        res, docker, calls = self.run_host('PRO')
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        self.assertFalse((calls / 'nmcli').exists(), 'rr must not touch the wifi')
        self.assertIn('bringup.launch.py', (calls / 'ros2').read_text())
        self.assertIn('real.rviz', (calls / 'rviz2').read_text())
        lines = docker.splitlines()
        self.assertIn('wj7777/limo_race:pro-humble', lines)
        for needle in ('--network', 'host', '--ipc', '--privileged', '--user',
                       '--model', 'PRO', '--map', 'exam'):
            self.assertIn(needle, lines, needle)
        self.assertNotIn('--bringup', lines)
        self.assertIn('rm', lines)
        self.assertIn('ROS_LOCALHOST_ONLY=1', lines)
        self.assertIn('RMW_IMPLEMENTATION=rmw_fastrtps_cpp', lines)
        self.assertEqual(
            (calls / 'ros2_env').read_text().strip().splitlines()[0],
            'ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp CYCLONEDDS_URI=')

    def test_no_empty_dds_profile_variable_reaches_the_container(self):
        res, docker, calls = self.run_host('PRO', 'track')
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        lines = docker.splitlines()
        self.assertFalse([l for l in lines if l.startswith('CYCLONEDDS_URI=')], lines)
        self.assertFalse([l for l in lines if l.startswith('FASTRTPS_DEFAULT_PROFILES_FILE=')],
                         lines)

    def test_a_stray_transport_in_the_shell_is_ignored(self):
        res, docker, calls = self.run_host('PRO', 'track')
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        lines = docker.splitlines()
        self.assertIn('ROS_LOCALHOST_ONLY=1', lines)
        self.assertIn('RMW_IMPLEMENTATION=rmw_fastrtps_cpp', lines)
        self.assertNotIn('ROS_LOCALHOST_ONLY=0', lines)
        self.assertNotIn('RMW_IMPLEMENTATION=rmw_cyclonedds_cpp', lines)
        self.assertEqual(
            (calls / 'ros2_env').read_text().strip().splitlines()[0],
            'ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp CYCLONEDDS_URI=')

    def test_the_wifi_being_on_does_not_stop_the_run(self):
        res, docker, calls = self.run_host('PRO', 'track')
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        self.assertFalse((calls / 'nmcli').exists())
        self.assertIn('wj7777/limo_race:pro-humble', docker.splitlines())
        self.assertNotIn('와이파이를 끄지 못했다', res.stderr)

    def test_the_limo1_run_puts_the_bringup_and_rviz_inside_the_same_container(self):
        res, docker, calls = self.run_host('LIMO1')
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        self.assertFalse((calls / 'ros2').exists(), 'LIMO1 must not launch bringup on the host')
        self.assertFalse((calls / 'rviz2').exists(), 'LIMO1 RViz belongs in the container')
        lines = docker.splitlines()
        self.assertIn('wj7777/limo_race:limo1-humble', lines)
        self.assertIn('ROS_LOCALHOST_ONLY=1', lines)
        self.assertIn('RMW_IMPLEMENTATION=rmw_fastrtps_cpp', lines)
        self.assertIn('--bringup', lines)
        self.assertIn('--rviz', lines)
        self.assertNotIn('--user', lines)
        drive = [l for l in lines if l.endswith('exam_drive.sh')]
        self.assertEqual(len(drive), 1, lines)

    def test_the_mapped_track_skips_the_exam_only_steps(self):
        res, docker, calls = self.run_host('PRO', 'track')
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        self.assertFalse((calls / 'rviz2').exists())
        self.assertIn('track', docker.splitlines())


class DriveScriptDryRun(unittest.TestCase):
    PY_STUB = ('#!/usr/bin/env bash\n'
               'printf "%s\\n" "$@" >> "$CALLS/python3"\n'
               'case "$*" in\n'
               '  *dds_check*) echo "PASS: /scan, /tf, /odometry/filtered";;\n'
               '  *precompute_real*) echo "  PASS  -  length 10.0 m";;\n'
               '  *) exec /usr/bin/python3 "$@";;\n'
               'esac\n')
    ROS_STUB = ('#!/usr/bin/env bash\n'
                'printf "%s\\n" "$@" >> "$CALLS/ros2"\n'
                'case "$*" in *race.launch.py*) exit 0;; esac\n'
                'exec sleep 30\n')

    def run_drive(self, args, py_stub=None):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        stubs, calls, logs = root / 'bin', root / 'calls', root / 'logs'
        for d in (stubs, calls, logs):
            d.mkdir()
        (stubs / 'python3').write_text(py_stub or self.PY_STUB)
        (stubs / 'ros2').write_text(self.ROS_STUB)
        for name in ('python3', 'ros2'):
            (stubs / name).chmod(0o755)
        ws = root / 'Documents' / 'limo_basic_ws' / 'install'
        ws.mkdir(parents=True)
        (ws / 'setup.bash').write_text('')
        env = dict(os.environ, HOME=str(root), PATH='%s:%s' % (stubs, os.environ['PATH']),
                   CALLS=str(calls), LIMO_MODEL='LIMO1',
                   LIMO_DRIVER_WS=str(root / 'Documents' / 'limo_basic_ws'))
        cmd = ['bash', str(REPO / 'real/race/tools/exam_drive.sh'),
               '--logs', str(logs / 'run'), '--wait', '20'] + args
        res = subprocess.run(cmd, cwd=str(REPO), env=env, capture_output=True, text=True,
                             timeout=180)
        return res, calls

    def test_the_order_is_bringup_then_topics_then_the_service_then_driving(self):
        res, calls = self.run_drive(['--map', 'sim_track', '--bringup'])
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        ros2 = (calls / 'ros2').read_text()
        self.assertLess(ros2.index('bringup.launch.py'), ros2.index('race.launch.py'))
        self.assertIn('map_name:=sim_track', ros2)
        python3 = (calls / 'python3').read_text()
        self.assertIn('--map-server', python3)
        self.assertLess(python3.index('--seconds'), python3.index('--map-server'))
        self.assertNotIn('precompute_real.py', python3)
        for stage in ('[bringup]', '[토픽대기]', '[통신점검]', '[주행]'):
            self.assertIn(stage, res.stdout, stage)

    def test_a_missing_exam_map_stops_before_driving_with_one_line(self):
        res, calls = self.run_drive(['--map', 'exam'])
        self.assertEqual(res.returncode, 1)
        self.assertIn('rr 실패: [통신점검]', res.stderr)
        self.assertIn('sp <받은맵폴더>', res.stderr)
        self.assertNotIn('race.launch.py', (calls / 'ros2').read_text()
                         if (calls / 'ros2').exists() else '')

    def test_a_warn_path_is_not_read_as_a_pass(self):
        stub = ('#!/usr/bin/env bash\n'
                'printf "%s\\n" "$@" >> "$CALLS/python3"\n'
                'case "$*" in\n'
                '  *dds_check*) echo "PASS: /scan, /tf, /odometry/filtered";;\n'
                '  *precompute_real*)\n'
                '    echo "  WARN  -  candidate saved for diagnostics. Driving requires PASS.";;\n'
                'esac\n')
        maps = REPO / 'real/race/maps/exam'
        if (maps / 'map.yaml').exists():
            self.skipTest('a real exam map is installed in this clone')
        maps.mkdir(parents=True, exist_ok=True)
        (maps / 'map.yaml').write_text('image: map.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n')
        self.addCleanup(lambda: ((maps / 'map.yaml').unlink(),
                                 maps.rmdir() if not any(maps.iterdir()) else None))
        res, calls = self.run_drive(['--map', 'exam'], py_stub=stub)
        self.assertEqual(res.returncode, 1)
        self.assertIn('rr 실패: [경로계산]', res.stderr)
        self.assertFalse((calls / 'ros2').exists(), 'the race launch must not start')

    def test_topics_that_never_arrive_stop_at_the_wait_stage(self):
        stub = ('#!/usr/bin/env bash\n'
                'printf "%s\\n" "$@" >> "$CALLS/python3"\n'
                'echo "/scan                MISSING  count=0"\n'
                'echo "FAIL: /scan"\n'
                'exit 1\n')
        res, _ = self.run_drive(['--map', 'sim_track', '--wait', '5'], py_stub=stub)
        self.assertEqual(res.returncode, 1)
        self.assertIn('rr 실패: [토픽대기]', res.stderr)


class SetupCommandRun(unittest.TestCase):
    def run_sp(self, pull_ok=True, local_image=False):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        stubs, calls = root / 'bin', root / 'calls'
        stubs.mkdir()
        calls.mkdir()
        (stubs / 'docker').write_text(
            '#!/usr/bin/env bash\nprintf "%%s\\n" "$*" >> "$CALLS/docker"\n'
            'case "$1" in pull) exit %d;; esac\n'
            'if [ "$1 $2" = "image inspect" ] && [ ! -f "$CALLS/built" ] && [ %d = 0 ]; then exit 1; fi\n'
            'if [ "$1" = build ]; then : > "$CALLS/built"; fi\n'
            'exit 0\n' % (0 if pull_ok else 1, 1 if local_image else 0))
        (stubs / 'git').write_text('#!/usr/bin/env bash\nprintf "%s\\n" "$*" >> "$CALLS/git"\n')
        (stubs / 'sudo').write_text('#!/usr/bin/env bash\ncase "$1" in -n|-v) exit 0;; esac\nexec "$@"\n')
        for name in ('docker', 'git', 'sudo'):
            (stubs / name).chmod(0o755)
        home = root / 'home'
        (home / 'Downloads').mkdir(parents=True)
        env = dict(os.environ, PATH='%s:%s' % (stubs, os.environ['PATH']),
                   CALLS=str(calls), LIMO_MODEL='LIMO1', HOME=str(home))
        res = subprocess.run(['bash', '-c', 'source "$1" && sp', '_', str(SC)],
                             env=env, capture_output=True, text=True, timeout=120)
        return res, (calls / 'docker').read_text(), (calls / 'git').read_text()

    def test_a_working_pull_needs_no_build(self):
        res, docker, git = self.run_sp()
        self.assertIn('pull --ff-only', git)
        self.assertIn('pull wj7777/limo_race:limo1-humble', docker)
        self.assertNotIn('limo_sc_docker', res.stderr)
        self.assertNotIn('build', docker)
        self.assertEqual(res.returncode, 1, 'no map in this sandbox, so sp stops at the map')
        self.assertIn('sp 실패: [맵]', res.stderr)
        self.assertFalse((REPO / 'real/race/maps/exam').exists(),
                         'a test must never install a map into the clone')

    def test_a_failed_pull_keeps_a_local_image_without_building(self):
        res, docker, _ = self.run_sp(pull_ok=False, local_image=True)
        self.assertNotIn('build', docker)
        self.assertIn('로컬에 있는 wj7777/limo_race:limo1-humble 를 그대로 쓴다', res.stdout)
        self.assertIn('sp 실패: [맵]', res.stderr)

    def test_a_failed_pull_builds_the_image_for_this_model(self):
        res, docker, _ = self.run_sp(pull_ok=False)
        self.assertIn('docker/Dockerfile.limo1', docker)
        self.assertIn('build -t wj7777/limo_race:limo1-humble', docker)
        self.assertEqual(res.returncode, 1)


class InstallAndCleanup(unittest.TestCase):
    def sandbox(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        stubs, calls = root / 'bin', root / 'calls'
        stubs.mkdir()
        calls.mkdir()
        (stubs / 'docker').write_text(
            '#!/usr/bin/env bash\nprintf "%s\\n" "$*" >> "$CALLS/docker"\nexit 0\n')
        (stubs / 'git').write_text('#!/usr/bin/env bash\nexit 0\n')
        (stubs / 'sudo').write_text('#!/usr/bin/env bash\ncase "$1" in -n|-v) exit 0;; esac\nexec "$@"\n')
        for name in ('docker', 'git', 'sudo'):
            (stubs / name).chmod(0o755)
        clone = root / 'Documents' / 'limo-roboracer-final'
        (clone / 'real' / 'race' / 'tools').mkdir(parents=True)
        for name in ('sc.sh',):
            (clone / name).write_text((REPO / name).read_text())
        (clone / 'i').write_text(INSTALL_SH)
        (clone / 'i').chmod(0o755)
        (clone / 'real' / 'race' / 'race_node_real.py').write_text('')
        for name in ('exam_map.py', 'find_exam_map.py'):
            (clone / 'real' / 'race' / 'tools' / name).write_text(
                (REPO / 'real' / 'race' / 'tools' / name).read_text())
        (root / '.bashrc').write_text('export SANDBOX=1\n')
        env = dict(os.environ, HOME=str(root), PATH='%s:%s' % (stubs, os.environ['PATH']),
                   CALLS=str(calls), LIMO_MODEL='LIMO1')
        for name in ('ROS_LOCALHOST_ONLY', 'RMW_IMPLEMENTATION'):
            env.pop(name, None)
        return root, clone, calls, env

    def run_in(self, env, script, timeout=120):
        return subprocess.run(['bash', '-c', script], env=env, capture_output=True,
                              text=True, timeout=timeout)

    def test_the_installer_adds_the_line_once_and_then_runs_setup(self):
        root, clone, calls, env = self.sandbox()
        first = self.run_in(env, '"%s/i"' % clone)
        self.assertEqual(first.returncode, 1, 'no map in this sandbox, so sp stops at the map')
        rc = (root / '.bashrc').read_text()
        self.assertIn('# limo-roboracer-final sc.sh', rc)
        self.assertIn('source ~/Documents/limo-roboracer-final/sc.sh', rc)
        self.assertNotIn(str(root), rc, 'the line must not hard-code the account path')
        self.assertIn('source ~/.bashrc', first.stdout)
        self.assertIn('== sp [기종] LIMO1', first.stdout)
        self.assertIn('pull wj7777/limo_race:limo1-humble', (calls / 'docker').read_text())
        second = self.run_in(env, '"%s/i"' % clone)
        self.assertEqual(second.returncode, 1)
        self.assertEqual((root / '.bashrc').read_text().count('sc.sh'), 2, rc)
        self.assertIn('이미 들어 있다', second.stdout)

    def test_a_new_terminal_has_the_commands_without_sourcing_anything(self):
        root, clone, calls, env = self.sandbox()
        self.run_in(env, '"%s/i"' % clone)
        res = self.run_in(env, 'bash -i -c \'for n in sp rr bye mc dc; do '
                               'echo "$n=$(type -t $n)"; done\' 2>/dev/null')
        for name in ('sp', 'rr', 'bye', 'mc', 'dc'):
            self.assertIn('%s=function' % name, res.stdout, res.stdout + res.stderr)

    def test_setup_installs_the_only_map_it_finds_on_the_usb(self):
        root, clone, calls, env = self.sandbox()
        usb = root / 'Downloads' / 'exam-map'
        usb.mkdir(parents=True)
        (usb / 'exam.yaml').write_text(
            'image: exam.pgm\nresolution: 0.05\norigin: [-1.0, -2.0, 0.0]\n')
        (usb / 'exam.pgm').write_bytes(b'P5\n4 4\n255\n' + b'\xff' * 16)
        res = self.run_in(env, '"%s/i"' % clone)
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        self.assertIn('찾았다: %s' % (usb / 'exam.yaml'), res.stdout)
        installed = clone / 'real' / 'race' / 'maps' / 'exam'
        self.assertTrue((installed / 'map.yaml').is_file(), res.stdout)
        self.assertTrue((installed / 'map.pgm').is_file())

    def test_two_maps_stop_with_the_candidates_listed(self):
        root, clone, calls, env = self.sandbox()
        for name in ('a', 'b'):
            d = root / 'Downloads' / name
            d.mkdir(parents=True)
            (d / 'm.yaml').write_text('image: m.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n')
            (d / 'm.pgm').write_bytes(b'P5\n4 4\n255\n' + b'\xff' * 16)
        res = self.run_in(env, 'source "%s/sc.sh" && sp' % clone)
        self.assertEqual(res.returncode, 1)
        self.assertIn('맵 후보가 2 개다', res.stderr)
        self.assertIn('sp 실패: [맵]', res.stderr)
        self.assertFalse((clone / 'real' / 'race' / 'maps' / 'exam').exists())

    def test_cleanup_removes_the_container_the_line_and_the_clone(self):
        root, clone, calls, env = self.sandbox()
        self.run_in(env, '"%s/i"' % clone)
        res = self.run_in(env, 'source "%s/sc.sh" && bye' % clone)
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        self.assertIn('rm -f limo_race', (calls / 'docker').read_text())
        rc = (root / '.bashrc').read_text()
        self.assertNotIn('sc.sh', rc)
        self.assertIn('export SANDBOX=1', rc)
        self.assertFalse(clone.exists(), 'the clone must be gone')
        self.assertFalse([l for l in (calls / 'docker').read_text().splitlines()
                          if 'rmi' in l or 'image rm' in l], 'bye must not delete images')
        self.assertIn('이미지는 그대로', res.stdout)

    def test_cleanup_refuses_a_folder_that_is_not_the_clone(self):
        root, clone, calls, env = self.sandbox()
        (clone / 'real' / 'race' / 'race_node_real.py').unlink()
        res = self.run_in(env, 'source "%s/sc.sh" && bye' % clone)
        self.assertEqual(res.returncode, 1)
        self.assertIn('bye 실패: [저장소]', res.stderr)
        self.assertTrue(clone.exists())


class DayOrder(unittest.TestCase):
    def section(self):
        return RUNBOOK[RUNBOOK.index('## 0. 시험 당일 순서'):RUNBOOK.index('## 1. ')]

    def steps(self):
        body = self.section()
        return body[body.index('### 0-1.'):]

    def at(self, needle, after=-1):
        found = re.search(r'(?<![\w-])%s(?![\w-])' % re.escape(needle),
                          self.steps()[after + 1:])
        self.assertTrue(found, 'the day order is missing %r' % needle)
        return after + 1 + found.start()

    def test_the_day_order_is_four_words(self):
        at = -1
        for needle in ('git clone', 'rr', 'go', 'bye'):
            nxt = self.at(needle, at)
            self.assertGreater(nxt, at, 'out of order: %r' % needle)
            at = nxt
        self.assertIn('/limo-roboracer-final/i', self.section())

    def test_the_drive_command_does_not_depend_on_the_wifi(self):
        self.assertIn('와이파이 켠 상태', self.steps()[:self.at('rr')])
        drive = self.steps()[self.at('rr'):]
        self.assertIn('ROS_LOCALHOST_ONLY=1', drive)
        self.assertIn('와이파이 상태를 보지 않는다', drive)

    def test_both_models_are_written_side_by_side(self):
        body = self.section()
        for needle in ('PRO', 'LIMO1', 'pro-humble', 'limo1-humble',
                       '호스트 백그라운드', '같은 컨테이너'):
            self.assertIn(needle, body)

    def test_the_fallback_transport_is_only_a_fallback(self):
        body = self.section()
        self.assertIn('3-A', body)
        self.assertIn('폴백', body)

    def test_the_rules_stay_in_the_section(self):
        body = self.section()
        for needle in ('go', '리모컨 비상정지', 'clear', '0.14 m'):
            self.assertTrue(needle in body, 'the day order is missing %r' % needle)

    def test_the_installer_is_what_makes_the_words_work(self):
        body = self.section()
        self.assertIn('~/.bashrc', body)
        self.assertIn('source ~/Documents/limo-roboracer-final/sc.sh', body)
        self.assertIn('source ~/.bashrc', body)
        install = body[body.index('### 0-1.'):body.index('### 0-2.')]
        self.assertIn('/i', install)
        self.assertIn('USB', install)
        self.assertIn('sp ~/Downloads', install)
        cleanup = body[body.index('### 0-4.'):body.index('### 0-5.')]
        self.assertIn('bye', cleanup)
        self.assertIn('이미지는 지우지 않는다', cleanup)

    def test_only_the_one_marked_line_touches_the_host_bashrc(self):
        self.assertTrue('>> ~/.bashrc' not in RUNBOOK)
        self.assertTrue('>> $HOME/.bashrc' not in RUNBOOK)
        for name in SHORTCUTS:
            if name in ('bye', 'sc'):
                continue
            self.assertNotIn('.bashrc', body_of(name), name)
        self.assertIn('$LIMO_SC_MARK', body_of('bye'))
        self.assertIn('I_MARK', INSTALL_SH)
        self.assertEqual(INSTALL_SH.count('>> "$I_RC"'), 1)


if __name__ == '__main__':
    unittest.main()
