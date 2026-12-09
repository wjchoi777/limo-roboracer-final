#!/usr/bin/env python3
"""Loopback-only DDS configuration: the robot keeps driving with the Wi-Fi unplugged."""
import re
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET

REPO = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(REPO / 'real/diag')]
import dds_check

DDS_DIR = REPO / 'real/config/dds'
CYCLONE = DDS_DIR / 'cyclonedds_lo.xml'
FASTDDS = DDS_DIR / 'fastdds_lo.xml'
RUN_ROBOT = (REPO / 'docker/run_robot.sh').read_text()
RUNBOOK = (REPO / 'RUNBOOK.md').read_text()
IP_RE = re.compile(r'\b\d{1,3}(?:\.\d{1,3}){3}\b')


def strip_ns(tree):
    for node in tree.iter():
        if isinstance(node.tag, str) and '}' in node.tag:
            node.tag = node.tag.split('}', 1)[1]
    return tree


def parse(path):
    return strip_ns(ET.fromstring(path.read_text()))


class CycloneProfile(unittest.TestCase):
    def setUp(self):
        self.root = parse(CYCLONE)

    def test_every_address_is_the_loopback(self):
        self.assertEqual(set(IP_RE.findall(CYCLONE.read_text())), {'127.0.0.1'})

    def test_one_interface_and_it_is_loopback_without_multicast(self):
        ifaces = self.root.findall('./Domain/General/Interfaces/NetworkInterface')
        self.assertEqual(len(ifaces), 1)
        self.assertEqual(ifaces[0].get('address'), '127.0.0.1')
        self.assertEqual(ifaces[0].get('multicast'), 'false')

    def test_multicast_is_off_because_lo_is_not_multicast_capable(self):
        general = self.root.find('./Domain/General')
        self.assertEqual(general.find('AllowMulticast').text, 'false')
        self.assertEqual(general.find('EnableMulticastLoopback').text, 'false')

    def test_discovery_is_unicast_to_the_loopback_with_an_auto_index(self):
        disc = self.root.find('./Domain/Discovery')
        self.assertEqual(disc.find('ParticipantIndex').text, 'auto')
        self.assertGreaterEqual(int(disc.find('MaxAutoParticipantIndex').text), 20)
        peers = disc.findall('./Peers/Peer')
        self.assertEqual([p.get('address') for p in peers], ['127.0.0.1'])

    def test_any_domain_so_the_class_domain_id_still_applies(self):
        self.assertEqual(self.root.find('./Domain').get('id'), 'any')


class FastddsProfile(unittest.TestCase):
    def setUp(self):
        self.root = parse(FASTDDS)

    def test_every_address_is_the_loopback(self):
        self.assertEqual(set(IP_RE.findall(FASTDDS.read_text())), {'127.0.0.1'})

    def test_shared_memory_is_off_and_only_a_loopback_udp_transport_is_used(self):
        rtps = self.root.find('./profiles/participant/rtps')
        self.assertEqual(rtps.find('useBuiltinTransports').text, 'false')
        used = [t.text for t in rtps.findall('./userTransports/transport_id')]
        self.assertEqual(used, ['lo_udp'])
        descriptors = self.root.findall('./profiles/transport_descriptors/transport_descriptor')
        self.assertEqual(len(descriptors), 1)
        self.assertEqual(descriptors[0].find('transport_id').text, 'lo_udp')
        self.assertEqual(descriptors[0].find('type').text, 'UDPv4')
        white = [a.text for a in descriptors[0].findall('./interfaceWhiteList/address')]
        self.assertEqual(white, ['127.0.0.1'])

    def test_the_profile_applies_without_naming_it_and_peers_the_loopback(self):
        participant = self.root.find('./profiles/participant')
        self.assertEqual(participant.get('is_default_profile'), 'true')
        peers = self.root.findall(
            './profiles/participant/rtps/builtin/initialPeersList/locator/udpv4/address')
        self.assertEqual([p.text for p in peers], ['127.0.0.1'])


class ContainerOptions(unittest.TestCase):
    def test_run_robot_passes_both_profiles_from_the_repo(self):
        for needle in ('real/config/dds', 'cyclonedds_lo.xml', 'fastdds_lo.xml',
                       '-e "CYCLONEDDS_URI=$WANT_CYCLONEDDS_URI"',
                       '-e "FASTRTPS_DEFAULT_PROFILES_FILE=$WANT_FASTDDS_PROFILES"'):
            self.assertTrue(needle in RUN_ROBOT, 'run_robot.sh is missing %r' % needle)

    def test_reused_container_is_rejected_when_a_profile_differs(self):
        keys = re.search(r'for KEY in ([^\n]*); do', RUN_ROBOT).group(1).split()
        self.assertIn('CYCLONEDDS_URI', keys)
        self.assertIn('FASTRTPS_DEFAULT_PROFILES_FILE', keys)

    def test_localhost_only_stays_off_in_the_container(self):
        self.assertTrue('WANT_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"' in RUN_ROBOT,
                        'the container must not set ROS_LOCALHOST_ONLY=1')


class RunbookProcedure(unittest.TestCase):
    def test_the_fallback_command_runs_the_image_the_robot_has(self):
        block = RUNBOOK[RUNBOOK.index('### 3-A.'):RUNBOOK.index('## 4.')]
        for needle in ('docker run', 'wj7777/limo_race:real-v3.6',
                       '-e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp',
                       '-e ROS_LOCALHOST_ONLY=0',
                       'CYCLONEDDS_URI=file://',
                       'FASTRTPS_DEFAULT_PROFILES_FILE=',
                       'real/config/dds/cyclonedds_lo.xml',
                       'real/config/dds/fastdds_lo.xml'):
            self.assertTrue(needle in block, 'the fallback command is missing %r' % needle)

    def test_the_fallback_does_not_reuse_what_broke_on_the_car(self):
        block = RUNBOOK[RUNBOOK.index('### 3-A.'):RUNBOOK.index('## 4.')]
        command = [line for line in block.splitlines() if 'docker run' in line][0]
        self.assertNotIn('--ipc host', command)
        self.assertNotIn('ROS_LOCALHOST_ONLY=1', command)

    def test_the_verified_12_08_command_is_still_the_default(self):
        section = RUNBOOK[RUNBOOK.index('## 3. '):RUNBOOK.index('### 3-A.')]
        for needle in ('--ipc host', 'ROS_LOCALHOST_ONLY=1', 'limo-race-pro:humble'):
            self.assertTrue(needle in section, 'section 3 lost %r' % needle)

    def test_the_fallback_names_the_check_and_the_ssh_recovery(self):
        block = RUNBOOK[RUNBOOK.index('### 3-A.'):RUNBOOK.index('## 4.')]
        for needle in ('dds_check.py', 'SSH가 끊겨도 주행이 유지되는 순서', '끊겼을 때 복구',
                       '로봇 화면'):
            self.assertTrue(needle in block, 'the fallback section is missing %r' % needle)


class CheckTool(unittest.TestCase):
    def test_the_three_topics_are_the_contract(self):
        self.assertEqual(dds_check.TOPICS, ('/scan', '/tf', '/odometry/filtered'))

    def test_a_silent_topic_fails_the_check(self):
        counts = {'/scan': 100, '/tf': 100, '/odometry/filtered': 100}
        self.assertEqual(dds_check.missing_topics(counts, 5), [])
        counts['/odometry/filtered'] = 0
        self.assertEqual(dds_check.missing_topics(counts, 5), ['/odometry/filtered'])
        self.assertEqual(dds_check.missing_topics({}, 1), list(dds_check.TOPICS))

    def test_the_report_names_the_transport_it_used(self):
        line = dds_check.transport_line({'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp',
                                         'CYCLONEDDS_URI': 'file:///x.xml'})
        self.assertIn('rmw_cyclonedds_cpp', line)
        self.assertIn('file:///x.xml', line)
        self.assertIn('ROS_LOCALHOST_ONLY=0', line)


class MapServerProbe(unittest.TestCase):
    def test_the_command_is_the_one_the_race_launch_uses(self):
        cmd = dds_check.map_server_cmd('/m/map.yaml')
        self.assertEqual(cmd[:4], ['ros2', 'run', 'nav2_map_server', 'map_server'])
        self.assertIn('__node:=map_server', cmd)
        self.assertIn('yaml_filename:=/m/map.yaml', cmd)
        self.assertIn('topic_name:=map', cmd)
        self.assertIn('frame_id:=map', cmd)
        self.assertNotIn('use_sim_time:=true', cmd)
        self.assertIn('use_sim_time:=true', dds_check.map_server_cmd('/m/map.yaml', sim=True))

    def test_the_exam_map_wins_over_the_mapped_one(self):
        both = {'/r/real/race/maps/exam/map.yaml', '/r/real/race/maps/track/map.yaml'}
        self.assertEqual(dds_check.resolve_map_yaml('/r', exists=both.__contains__),
                         '/r/real/race/maps/exam/map.yaml')
        only_track = {'/r/real/race/maps/track/map.yaml'}
        self.assertEqual(dds_check.resolve_map_yaml('/r', exists=only_track.__contains__),
                         '/r/real/race/maps/track/map.yaml')
        self.assertIsNone(dds_check.resolve_map_yaml('/r', exists=lambda p: False))

    def test_the_service_the_lifecycle_manager_waits_for_is_the_one_checked(self):
        self.assertEqual(dds_check.GET_STATE, '/map_server/get_state')
        launch = (REPO / 'real/race/localization/launch_amcl.py').read_text()
        self.assertIn("node_names:=['map_server','amcl']", launch)
        self.assertIn('OK', dds_check.service_line(True, 'state=unconfigured', 1.0))
        self.assertIn('MISSING', dds_check.service_line(False, 'the service never appeared', None))

    def test_no_map_is_reported_instead_of_starting_anything(self):
        ok, detail, took = dds_check.probe_map_server(None)
        self.assertFalse(ok)
        self.assertIn('no map.yaml', detail)
        self.assertIsNone(took)


if __name__ == '__main__':
    unittest.main()
