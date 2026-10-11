p = '/home/wj/LIMO_GAZEBO/ws_limo_humble/complete/race_node.py'
s = open(p).read()
reps = [
    ("        self.get_logger().info('READY - press Enter to start')\n"
     "        try:\n"
     "            input()\n"
     "        except EOFError:\n"
     "            pass\n",
     "        self.get_logger().info('READY - type go and press Enter')\n"
     "        while True:\n"
     "            try:\n"
     "                cmd = input().strip().lower()\n"
     "            except EOFError:\n"
     "                return\n"
     "            if cmd == 'go':\n"
     "                break\n"
     "            self.get_logger().info('type go to start')\n"),
]
for old, new in reps:
    n = s.count(old)
    assert n == 1, f'pattern count {n}: {old!r}'
    s = s.replace(old, new)
open(p, 'w').write(s)
print('ok', p)
