#!/usr/bin/env python3
import argparse
import csv
import math
import os
import re
import signal
import statistics
import sys
import time

PATTERN = re.compile(r'race_node_real|mapping_real|precompute_real|amcl|map_server|'
                     r'cartographer|launch_amcl|launch_carto|limo|ydlidar|ekf_node|'
                     r'robot_state_publisher|twist_to_ack|ack_bridge|component_container|'
                     r'gzserver|gzclient')
RACE_COLS = ('plan_age', 'scan_ms', 'plan_ms', 'loop_dt')


def cpu_total():
    try:
        with open('/proc/stat') as fh:
            parts = fh.readline().split()[1:]
    except OSError:
        return None
    values = [float(v) for v in parts[:8]]
    idle = values[3] + values[4]
    return sum(values), idle


def proc_snapshot():
    out = {}
    hz = os.sysconf('SC_CLK_TCK')
    page = os.sysconf('SC_PAGE_SIZE')
    for pid in os.listdir('/proc'):
        if not pid.isdigit():
            continue
        try:
            with open('/proc/%s/cmdline' % pid, 'rb') as fh:
                cmd = fh.read().replace(b'\x00', b' ').decode('utf-8', 'replace').strip()
            if not cmd or not PATTERN.search(cmd):
                continue
            with open('/proc/%s/stat' % pid) as fh:
                fields = fh.read().rsplit(') ', 1)[1].split()
            jiffies = int(fields[11]) + int(fields[12])
            with open('/proc/%s/statm' % pid) as fh:
                rss = int(fh.read().split()[1]) * page / 1048576.0
            name = next((p.rsplit('/', 1)[-1] for p in cmd.split() if p.endswith('.py')), None)
            if name is None:
                name = cmd.split()[0].rsplit('/', 1)[-1]
            out[pid] = (name, jiffies / float(hz), rss)
        except (OSError, ValueError, IndexError):
            continue
    return out


def race_csv_tail(path, columns=RACE_COLS, rows=200):
    if not path or not os.path.isfile(path):
        return {}
    try:
        with open(path) as fh:
            lines = fh.readlines()
    except OSError:
        return {}
    if len(lines) < 2:
        return {}
    reader = csv.DictReader(lines[:1] + lines[-rows:])
    values = {c: [] for c in columns}
    for row in reader:
        for c in columns:
            try:
                v = float(row.get(c, ''))
            except (TypeError, ValueError):
                continue
            if math.isfinite(v):
                values[c].append(v)
    return {c: v for c, v in values.items() if v}


class TopicRates(object):
    def __init__(self, topics):
        self.counts = {t: 0 for t in topics}
        self.node = None
        self.why = None
        try:
            import rclpy
            from rclpy.node import Node
            from rclpy.qos import (QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy,
                                   QoSDurabilityPolicy)
            from rosidl_runtime_py.utilities import get_message
        except ImportError as exc:
            self.why = 'rclpy unavailable: %s' % exc
            return
        self._rclpy = rclpy
        qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                         durability=QoSDurabilityPolicy.VOLATILE,
                         history=QoSHistoryPolicy.KEEP_LAST, depth=5)
        try:
            rclpy.init()
            self.node = Node('limo_load_sampler')
            time.sleep(1.0)
            names = dict(self.node.get_topic_names_and_types())
            for topic in topics:
                if topic in names:
                    self.node.create_subscription(get_message(names[topic][0]), topic,
                                                  self._make(topic), qos)
            missing = [t for t in topics if t not in names]
            if missing:
                self.why = 'not advertised: %s' % ', '.join(missing)
        except Exception as exc:
            self.why = 'topic rates off: %s' % exc
            self.node = None

    def _make(self, topic):
        def cb(_msg):
            self.counts[topic] = self.counts.get(topic, 0) + 1
        return cb

    def poll(self, seconds):
        if self.node is None:
            time.sleep(seconds)
            return
        t_end = time.time() + seconds
        while time.time() < t_end:
            self._rclpy.spin_once(self.node, timeout_sec=0.05)

    def take(self, seconds):
        out = {}
        for topic, n in self.counts.items():
            out[topic] = n / seconds if seconds > 0 else 0.0
            self.counts[topic] = 0
        return out

    def close(self):
        if self.node is not None:
            try:
                self.node.destroy_node()
                if self._rclpy.ok():
                    self._rclpy.shutdown()
            except Exception:
                pass


def summarize(samples, topics, out_path=None):
    lines = ['부하 요약 (%d 표본)' % len(samples)]
    if not samples:
        lines.append('  표본이 없다')
    else:
        total = [s['cpu_pct'] for s in samples if s.get('cpu_pct') is not None]
        if total:
            lines.append('  전체 CPU: 평균 %.0f%%, p95 %.0f%%, 최대 %.0f%% (%d 코어)'
                         % (statistics.mean(total), pct(total, 0.95), max(total),
                            samples[0].get('cores') or 0))
        by_proc = {}
        for s in samples:
            for name, value in (s.get('procs') or {}).items():
                by_proc.setdefault(name, []).append(value)
        top = sorted(by_proc.items(), key=lambda kv: -statistics.mean(kv[1]))[:6]
        for name, values in top:
            lines.append('  %-24s 평균 %5.1f%%  p95 %5.1f%%  최대 %5.1f%%'
                         % (name, statistics.mean(values), pct(values, 0.95), max(values)))
        for topic in topics:
            values = [s['topics'].get(topic) for s in samples
                      if s.get('topics') and s['topics'].get(topic)]
            if values:
                lines.append('  %-24s 평균 %5.1f Hz  최저 %5.1f Hz'
                             % (topic, statistics.mean(values), min(values)))
        for col in RACE_COLS:
            values = [s['race'].get(col) for s in samples
                      if s.get('race') and s['race'].get(col) is not None]
            if values:
                lines.append('  %-24s 평균 %6.3f  최대 %6.3f'
                             % (col, statistics.mean(values), max(values)))
    text = '\n'.join(lines)
    if out_path:
        try:
            with open(out_path, 'w') as fh:
                fh.write(text + '\n')
        except OSError:
            pass
    return text


def pct(values, q):
    values = sorted(values)
    return values[max(0, int(math.ceil(q * len(values))) - 1)]


def main(argv=None):
    ap = argparse.ArgumentParser(
        description='record CPU load, topic rates and planner latency into the run log '
                    'directory, then print a summary')
    ap.add_argument('--logdir', required=True)
    ap.add_argument('--interval', type=float, default=5.0)
    ap.add_argument('--duration', type=float, default=0.0)
    ap.add_argument('--topics', default='')
    ap.add_argument('--race-csv', default='race_raw.csv')
    args = ap.parse_args(argv)

    topics = [t for t in args.topics.split(',') if t.strip()]
    os.makedirs(args.logdir, exist_ok=True)
    csv_path = os.path.join(args.logdir, 'load.csv')
    race_csv = os.path.join(args.logdir, args.race_csv) if args.race_csv else None
    cores = os.cpu_count() or 1
    rates = TopicRates(topics) if topics else None
    if rates is not None and rates.why:
        print('load_sampler: %s' % rates.why, flush=True)

    stop = {'now': False}

    def on_signal(_signum, _frame):
        stop['now'] = True
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    samples = []
    prev_total = cpu_total()
    prev_procs = proc_snapshot()
    t0 = time.time()
    fh = open(csv_path, 'w', newline='')
    writer = csv.writer(fh)
    writer.writerow(['t', 'cpu_pct', 'cores', 'name', 'proc_cpu_pct', 'rss_mb',
                     'topic', 'topic_hz'] + list(RACE_COLS))
    print('load_sampler: every %.0f s into %s' % (args.interval, csv_path), flush=True)
    try:
        while not stop['now']:
            if rates is not None:
                rates.poll(args.interval)
            else:
                slept = 0.0
                while slept < args.interval and not stop['now']:
                    time.sleep(min(0.2, args.interval - slept))
                    slept += 0.2
            now = time.time() - t0
            total = cpu_total()
            cpu_pct = None
            if total and prev_total:
                d_total = total[0] - prev_total[0]
                d_idle = total[1] - prev_total[1]
                if d_total > 0:
                    cpu_pct = 100.0 * (1.0 - d_idle / d_total)
            prev_total = total
            procs = proc_snapshot()
            per_proc = {}
            for pid, (name, cpu_s, rss) in procs.items():
                if pid in prev_procs:
                    delta = cpu_s - prev_procs[pid][1]
                    pct_cpu = 100.0 * delta / args.interval
                    if pct_cpu >= 0.5:
                        per_proc[name] = per_proc.get(name, 0.0) + pct_cpu
                        writer.writerow(['%.0f' % now, fmt(cpu_pct), cores, name,
                                         '%.1f' % pct_cpu, '%.0f' % rss, '', '',
                                         '', '', '', ''])
            prev_procs = procs
            topic_hz = rates.take(args.interval) if rates is not None else {}
            for topic, hz in topic_hz.items():
                writer.writerow(['%.0f' % now, fmt(cpu_pct), cores, '', '', '',
                                 topic, '%.1f' % hz, '', '', '', ''])
            race = {}
            tail = race_csv_tail(race_csv)
            if tail:
                race = {c: statistics.mean(v) for c, v in tail.items()}
                writer.writerow(['%.0f' % now, fmt(cpu_pct), cores, '', '', '', '', '']
                                + ['%.4f' % race.get(c, float('nan')) for c in RACE_COLS])
            fh.flush()
            samples.append({'t': now, 'cpu_pct': cpu_pct, 'cores': cores,
                            'procs': per_proc, 'topics': topic_hz, 'race': race})
            if args.duration and now >= args.duration:
                break
    finally:
        fh.close()
        if rates is not None:
            rates.close()
        text = summarize(samples, topics, os.path.join(args.logdir, 'load_summary.txt'))
        print('')
        print('=' * 72)
        for line in text.splitlines():
            print('  ' + line)
        print('  기록: %s' % csv_path)
        print('=' * 72, flush=True)
    return 0


def fmt(x):
    return '' if x is None else '%.1f' % x


if __name__ == '__main__':
    sys.exit(main())
