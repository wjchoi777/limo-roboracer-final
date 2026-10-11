import shutil
import sys
p = '/home/wj/LIMO_GAZEBO/ws_limo_humble/complete/race_node.py'
if len(sys.argv) > 1:
    p = sys.argv[1]
s = open(p).read()
reps = [
    ("import time\n", "import threading\nimport time\n"),
    ("        self.timer = self.create_timer(1.0 / control_rate, self.control_step)\n",
     "        self.timer = self.create_timer(1.0 / control_rate, self.control_step)\n"
     "        self.declare_parameter('wait_start', True)\n"
     "        self.started = not bool(self.get_parameter('wait_start').value)\n"
     "        if not self.started:\n"
     "            threading.Thread(target=self.wait_enter, daemon=True).start()\n"),
    ("    def publish_path(self):\n",
     "    def wait_enter(self):\n"
     "        self.get_logger().info('READY - press Enter to start')\n"
     "        try:\n"
     "            input()\n"
     "        except EOFError:\n"
     "            pass\n"
     "        self.started = True\n"
     "        self.get_logger().info('GO')\n"
     "\n"
     "    def publish_path(self):\n"),
    ("    def control_step(self):\n"
     "        if not self.have_odom:\n"
     "            return\n",
     "    def control_step(self):\n"
     "        if not self.have_odom:\n"
     "            return\n"
     "        if not self.started:\n"
     "            self.cmd_pub.publish(Twist())\n"
     "            return\n"),
    ("        if not self.initialized:\n"
     "            self.nearest_idx = self.find_nearest_global()\n"
     "            self.lap_start_time = time.time()\n"
     "            self.initialized = True\n"
     "        else:\n"
     "            idx = self.find_nearest()\n"
     "            if idx < self.nearest_idx - self.n_path // 2:\n"
     "                now = time.time()\n"
     "                self.lap_count += 1\n"
     "                self.get_logger().info(f'lap {self.lap_count} time: {now - self.lap_start_time:.2f} s')\n"
     "                self.lap_start_time = now\n"
     "            self.nearest_idx = idx\n",
     "        if not self.initialized:\n"
     "            self.nearest_idx = self.find_nearest_global()\n"
     "            self.lap_start_time = time.time()\n"
     "            self.progress = 0\n"
     "            self.initialized = True\n"
     "        else:\n"
     "            idx = self.find_nearest()\n"
     "            d = (idx - self.nearest_idx) % self.n_path\n"
     "            if d > self.n_path // 2:\n"
     "                d -= self.n_path\n"
     "            self.progress += d\n"
     "            if self.progress >= self.n_path:\n"
     "                now = time.time()\n"
     "                self.lap_count += 1\n"
     "                self.get_logger().info(f'lap {self.lap_count} time: {now - self.lap_start_time:.2f} s')\n"
     "                self.lap_start_time = now\n"
     "                self.progress -= self.n_path\n"
     "            self.nearest_idx = idx\n"),
]
for old, new in reps:
    n = s.count(old)
    assert n == 1, f'pattern count {n}: {old!r}'
    s = s.replace(old, new)
shutil.copy(p, p.replace('race_node.py', 'race_node_autostart.py'))
open(p, 'w').write(s)
print('ok', p)
