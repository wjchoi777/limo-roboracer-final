#!/usr/bin/env bash
# Per-process CPU during a drive, from /proc deltas (not the ps lifetime average).
# usage: jetson_load.sh <out.csv> [seconds] [interval_s] [container]
# On the robot run it without a container argument, in a second shell, while racing.
set -uo pipefail
OUT="${1:-load.csv}"
SECS="${2:-120}"
IVAL="${3:-2}"
C="${4:-}"
SCRIPT='
import os, re, sys, time
pat = re.compile(r"race_node_real|amcl|map_server|gzserver|gzclient|robot_state|controller_manager|limo|sim_groundtruth|vehicle_obstacle|relocate_obstacles|ros2")
secs, ival = float(sys.argv[1]), float(sys.argv[2])
hz = os.sysconf("SC_CLK_TCK")
cores = os.cpu_count()
def snap():
    out = {}
    for pid in os.listdir("/proc"):
        if not pid.isdigit():
            continue
        try:
            with open("/proc/%s/cmdline" % pid, "rb") as fh:
                cmd = fh.read().replace(b"\x00", b" ").decode("utf-8", "replace").strip()
            if not cmd or not pat.search(cmd):
                continue
            with open("/proc/%s/stat" % pid) as fh:
                f = fh.read().rsplit(") ", 1)[1].split()
            jif = int(f[11]) + int(f[12])
            with open("/proc/%s/statm" % pid) as fh:
                rss = int(fh.read().split()[1]) * os.sysconf("SC_PAGE_SIZE") / 1048576.0
            name = next((p.rsplit("/", 1)[-1] for p in cmd.split() if p.endswith(".py")), None)
            if name is None:
                name = cmd.split()[0].rsplit("/", 1)[-1]
            out[pid] = (name, jif, rss)
        except (OSError, ValueError, IndexError):
            continue
    return out
print("# cores=%d interval=%.1f seconds=%.0f hz=%d" % (cores, ival, secs, hz))
print("t,name,pid,cpu_pct,rss_mb")
prev, t0 = snap(), time.time()
while time.time() - t0 < secs:
    time.sleep(ival)
    cur = snap()
    now = time.time() - t0
    for pid, (name, jif, rss) in cur.items():
        if pid in prev:
            d = (jif - prev[pid][1]) / hz / ival * 100.0
            if d >= 0.05:
                print("%.0f,%s,%s,%.1f,%.1f" % (now, name, pid, d, rss))
    sys.stdout.flush()
    prev = cur
'
if [ -n "$C" ]; then
  timeout $((SECS + 60)) docker exec "$C" python3 -c "$SCRIPT" "$SECS" "$IVAL" > "$OUT"
else
  timeout $((SECS + 60)) python3 -c "$SCRIPT" "$SECS" "$IVAL" > "$OUT"
fi
python3 - "$OUT" <<'PY'
import csv, sys, collections, statistics
lines = [l for l in open(sys.argv[1]) if not l.startswith('#')]
rows = list(csv.DictReader(lines))
if not rows:
    print('no samples'); raise SystemExit(0)
cores = 1
for l in open(sys.argv[1]):
    if l.startswith('# cores='):
        cores = int(l.split('=')[1].split()[0]); break
by = collections.defaultdict(list)
per_t = collections.defaultdict(float)
rss = collections.defaultdict(float)
for r in rows:
    by[r['name']].append(float(r['cpu_pct']))
    per_t[r['t']] += float(r['cpu_pct'])
    rss[r['name']] = max(rss[r['name']], float(r['rss_mb']))
print('cores %d, %d samples' % (cores, len(per_t)))
print('%-26s %7s %7s %7s %8s' % ('process', 'mean%', 'p95%', 'max%', 'rss_mb'))
for name, v in sorted(by.items(), key=lambda kv: -statistics.mean(kv[1])):
    v = sorted(v)
    print('%-26s %7.1f %7.1f %7.1f %8.0f'
          % (name, statistics.mean(v), v[int(.95 * (len(v) - 1))], v[-1], rss[name]))
tot = sorted(per_t.values())
m, p95, mx = statistics.mean(tot), tot[int(.95 * (len(tot) - 1))], tot[-1]
print('%-26s %7.1f %7.1f %7.1f   = %.2f / %.2f / %.2f cores'
      % ('TOTAL', m, p95, mx, m / 100, p95 / 100, mx / 100))
PY
