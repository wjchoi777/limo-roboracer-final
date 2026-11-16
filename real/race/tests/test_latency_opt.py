#!/usr/bin/env python3
import os
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
RACE = os.path.dirname(HERE)
REAL = os.path.dirname(RACE)
REPO = os.path.dirname(REAL)
sys.path.insert(0, RACE)
import race_node_real as rn

FAILS = []


def check(name, got, want):
    ok = got == want
    print('%-72s got %-22s want %-22s %s' % (name, got, want, 'ok' if ok else 'FAIL'))
    if not ok:
        FAILS.append(name)


def cfg():
    return yaml.safe_load(open(os.path.join(REAL, 'config', 'robot.yaml')))


def t_1_the_option_ships_off():
    c = cfg()
    ctl = c['race']['control']
    check('robot.yaml carries the switch', 'cmd_latency_s' in ctl, True)
    check('and it ships off', float(ctl['cmd_latency_s']), 0.0)
    check('the shipped lookahead gain is untouched', float(ctl['lookahead_gain']), 0.30)
    check('off means the control config is unchanged',
          rn.control_config(ctl, float(ctl['cmd_latency_s']))['lookahead_gain'], 0.30)


def t_2_the_gate_is_where_the_measurement_put_it():
    check('the gate is 0.15 s', rn.LATENCY_GATE_S, 0.15)
    check('120 ms measured harmless: off', rn.latency_lookahead_gain(0.30, 0.120), 0.30)
    check('at the gate itself: off', rn.latency_lookahead_gain(0.30, 0.150), 0.30)
    check('just past the gate: on', rn.latency_lookahead_gain(0.30, 0.151), 0.55)
    check('160 ms: on, the gate is the rule not the measurement',
          rn.latency_lookahead_gain(0.30, 0.160), 0.55)
    check('200 ms measured harmful: on', rn.latency_lookahead_gain(0.30, 0.200), 0.55)
    check('250 ms: on', rn.latency_lookahead_gain(0.30, 0.250), 0.55)
    check('400 ms: still the verified value, never more',
          rn.latency_lookahead_gain(0.30, 0.400), 0.55)


def t_3_the_value_is_the_one_verified_on_robust_v1():
    check('the raised gain is robust-v1 candidate value', rn.LATENCY_LOOKAHEAD_GAIN, 0.55)
    check('verified up to 250 ms', rn.LATENCY_VERIFIED_MAX_S, 0.25)
    c = cfg()
    c['race']['control']['cmd_latency_s'] = 0.25
    ctl = rn.control_config(c['race']['control'], 0.25)
    check('lookahead at 1 m/s becomes 0.75 m',
          round(float(ctl['lookahead_base']) + float(ctl['lookahead_gain']) * 1.0, 3), 0.75)
    check('v*tau / lookahead drops to a third',
          round(1.0 * 0.25 / 0.75, 3), 0.333)


def t_4_it_never_lowers_a_hand_set_gain():
    check('a larger configured gain survives', rn.latency_lookahead_gain(0.70, 0.250), 0.70)
    check('a negative latency is treated as off', rn.latency_lookahead_gain(0.30, -1.0), 0.30)


def t_5_every_consumer_sees_the_effective_value():
    ctl = {'lookahead_gain': 0.30, 'lookahead_base': 0.20, 'cmd_latency_s': 0.25}
    out = rn.control_config(ctl, 0.25)
    check('the caller dict is not mutated', ctl['lookahead_gain'], 0.30)
    check('the returned config carries the raised gain', out['lookahead_gain'], 0.55)
    check('the rest of the control config is copied through', out['lookahead_base'], 0.20)
    src = open(os.path.join(RACE, 'race_node_real.py')).read()
    head = src.split('self.checker = ob.TrajectoryChecker(')[0]
    check('the node resolves the gain before it builds the rollout checker',
          'ctl = control_config(ctl, self.cmd_latency_s)' in head, True)
    check('the run report records both values',
          "'cmd_latency_s': node.cmd_latency_s," in src and
          "'lookahead_gain_effective': node.ld_gain," in src, True)


def main():
    for fn in (t_1_the_option_ships_off,
               t_2_the_gate_is_where_the_measurement_put_it,
               t_3_the_value_is_the_one_verified_on_robust_v1,
               t_4_it_never_lowers_a_hand_set_gain,
               t_5_every_consumer_sees_the_effective_value):
        print('')
        print('== %s ==' % fn.__name__)
        fn()
    print('')
    if FAILS:
        print('%d FAILURES: %s' % (len(FAILS), ', '.join(FAILS)))
        return 1
    print('all checks passed')
    return 0


if __name__ == '__main__':
    sys.exit(main())
