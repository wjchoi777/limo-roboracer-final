#!/usr/bin/env python3
"""Run many simulations at once, one per slot, inside the same container.

Screening tool. Every slot gets its own ROS_DOMAIN_ID, its own Gazebo master
port, its own process groups and its own log directory, but they share the 16
cores, so lap times and plan_age here are only indicative. Final verdicts and
timing numbers come from the serial harness (real/race/tools/run_sim.sh).

Job spec: JSON list of objects
  {"tag": "...", "world": "...", "fault": "...", "mover": "...",
   "mover_args": "...", "race_args": ["--mode", "unified", ...], "seed": 7}
"""
import argparse
import json
import os
import queue
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
RACE = os.path.dirname(HERE)
REPO = os.path.dirname(os.path.dirname(RACE))
CONTAINER = 'limo_gazebo_humble'
SLOT_SH = os.path.join(HERE, 'par_slot.sh')

PRINT_LOCK = threading.Lock()


def say(*parts):
    with PRINT_LOCK:
        print(*parts, flush=True)


def run_job(job, slot, timeout):
    tag = job['tag']
    env = ['-e', 'TAG=%s' % tag, '-e', 'SLOT=%d' % slot,
           '-e', 'HOST_UID=%d' % os.getuid(), '-e', 'HOST_GID=%d' % os.getgid()]
    for key, field in (('WORLD', 'world'), ('STRESS_CFG', 'fault'), ('MOVER', 'mover'),
                       ('MOVER_ARGS', 'mover_args'), ('MOVER_SCRIPT', 'mover_script'),
                       ('MOVER_DURATION', 'mover_duration'), ('RACE_TIMEOUT', 'race_timeout'),
                       ('STRESS_SEED', 'seed'), ('MAP_NAME', 'map_name'),
                       ('RACE_SCRIPT', 'race_script')):
        if job.get(field) not in (None, ''):
            env += ['-e', '%s=%s' % (key, job[field])]
    cmd = (['docker', 'exec'] + env + [CONTAINER, 'bash', SLOT_SH]
           + [str(a) for a in job.get('race_args', [])])
    t0 = time.time()
    try:
        out = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        text, rc = out.stdout + out.stderr, out.returncode
    except subprocess.TimeoutExpired as exc:
        text = (exc.stdout or '') + (exc.stderr or '') + '\nPAR TIMEOUT\n'
        rc = -1
        subprocess.run(['docker', 'exec', CONTAINER, 'bash', '-lc',
                        "ps -eo pid,args --no-headers | grep -F '/logs/tmp/%s' "
                        "| grep -v ' grep ' | awk '{print $1}' | xargs -r kill -KILL" % tag],
                       capture_output=True, text=True, timeout=120)
    d = os.path.join(REPO, 'logs', 'tmp', tag)
    path = os.path.join(d, 'harness.log') if os.access(d, os.W_OK) else d + '.harness.log'
    try:
        with open(path, 'w') as fh:
            fh.write(text)
    except OSError as exc:
        say('  [slot %d] harness log not written: %r' % (slot, exc))
    say('  [slot %d] %s rc=%d %.0f s' % (slot, tag, rc, time.time() - t0))
    return rc


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--jobs', required=True, help='job spec JSON')
    ap.add_argument('--slots', type=int, default=3)
    ap.add_argument('--per-run-timeout', type=float, default=1200.0)
    ap.add_argument('--csv', default='')
    args = ap.parse_args()
    with open(args.jobs) as fh:
        jobs = json.load(fh)
    pending = queue.Queue()
    for job in jobs:
        pending.put(job)
    say('%d jobs over %d slots' % (len(jobs), args.slots))

    def worker(slot):
        while True:
            try:
                job = pending.get_nowait()
            except queue.Empty:
                return
            say('  [slot %d] start %s' % (slot, job['tag']))
            try:
                run_job(job, slot, args.per_run_timeout)
            except Exception as exc:                      # keep the batch alive
                say('  [slot %d] %s raised %r' % (slot, job['tag'], exc))
            finally:
                pending.task_done()

    threads = [threading.Thread(target=worker, args=(s,), daemon=True)
               for s in range(args.slots)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    dirs = [os.path.join(REPO, 'logs', 'tmp', j['tag']) for j in jobs]
    cmd = [sys.executable, os.path.join(HERE, 'stress_report.py')] + dirs + ['--markdown']
    if args.csv:
        cmd += ['--csv', args.csv]
    subprocess.run(cmd, cwd=REPO)
    return 0


if __name__ == '__main__':
    sys.exit(main())
