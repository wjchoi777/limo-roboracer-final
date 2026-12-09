#!/usr/bin/env python3
"""The robot-screen shortcuts in sc.sh: names, what they run, and the day order."""
import re
import shlex
import subprocess
from pathlib import Path
import unittest

REPO = Path(__file__).resolve().parents[3]
SC = REPO / 'sc.sh'
TEXT = SC.read_text()
RUNBOOK = (REPO / 'RUNBOOK.md').read_text()
SHORTCUTS = ('bu', 'ct', 'dc', 'mc', 'mp', 'pt', 'rc', 'ep', 'er', 'rv', 'wf',
             'wn', 'sc')
SHADOWED = ('dc', 'mc')


def bash(script):
    return subprocess.run(['bash', '-c', script], capture_output=True, text=True, timeout=60)


def body_of(name):
    match = re.search(r'^%s\(\) \{\n(.*?)^\}' % name, TEXT, re.S | re.M)
    assert match, 'no %s() in sc.sh' % name
    return match.group(1)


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

    def test_the_day_order_is_written_with_the_shortcuts(self):
        self.assertIn('source ~/Documents/limo-roboracer-final/sc.sh', self.section())
        at = -1
        for needle in ('git clone', 'docker pull', 'map.yaml', 'wf', 'bu', 'ct', 'dc',
                       'ep', 'er'):
            nxt = self.at(needle, at)
            self.assertGreater(nxt, at, 'out of order: %r' % needle)
            at = nxt

    def test_the_wifi_goes_off_after_the_download_and_before_driving(self):
        self.assertLess(self.at('docker pull'), self.at('wf'))
        self.assertLess(self.at('wf'), self.at('dc'))
        self.assertLess(self.at('wf'), self.at('er'))

    def test_the_rules_stay_in_the_section(self):
        body = self.section()
        for needle in ('go', '리모컨 비상정지', 'clear', '0.14 m'):
            self.assertTrue(needle in body, 'the day order is missing %r' % needle)

    def test_every_terminal_sources_the_shortcuts(self):
        body = self.section()
        self.assertGreaterEqual(body.count('source ~/Documents/limo-roboracer-final/sc.sh'), 4)
        for step in ('### 0-2.', '### 0-3.', '### 0-4.'):
            part = body[body.index(step):]
            part = part[:part.index('###', 4)] if '###' in part[4:] else part
            self.assertIn('sc.sh', part, 'step %s does not source sc.sh' % step)

    def test_the_host_bashrc_is_not_touched(self):
        self.assertTrue('>> ~/.bashrc' not in RUNBOOK)
        self.assertTrue('>> $HOME/.bashrc' not in RUNBOOK)
        self.assertTrue('.bashrc' not in TEXT)


if __name__ == '__main__':
    unittest.main()
