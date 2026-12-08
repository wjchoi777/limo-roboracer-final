import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile

import racelib as rl


def read_start(map_yaml, wait_s):
    free, occupied, resolution, origin, _ = rl.load_map(map_yaml)
    if not math.isfinite(resolution) or resolution <= 0 or not np.isfinite(origin).all():
        raise ValueError('map resolution and origin must be finite, with positive resolution')
    height, width = free.shape
    selected = None

    def select(msg):
        nonlocal selected
        pose = msg.pose.pose
        x, y = pose.position.x, pose.position.y
        q = pose.orientation
        if (msg.header.frame_id != 'map' or not math.isfinite(x) or not math.isfinite(y)
                or not math.isclose(math.hypot(q.x, q.y, q.z, q.w), 1., abs_tol=1e-3)):
            print('RViz 시작 자세를 다시 찍으세요. Fixed Frame은 map입니다.')
            return
        px, py = rl.world_to_pixel(x, y, height, resolution, origin)
        col, row = round(px), round(py)
        if not (0 <= col < width and 0 <= row < height and free[row, col]):
            print('RViz에서 표시된 주행 통로 안의 출발점을 찍으세요.')
            return
        selected = [x, y, rl.yaw_from_quat(q)]

    rclpy.init(args=[])
    node = None
    try:
        node = rclpy.create_node('official_map_start')
        deadline = time.monotonic() + wait_s
        discovery_end = min(deadline, time.monotonic() + 0.5)
        while time.monotonic() < discovery_end:
            rclpy.spin_once(node, timeout_sec=0.05)
        if node.count_publishers('/map'):
            raise RuntimeError('another /map publisher is running; stop the previous race or map server')
        node.create_subscription(PoseWithCovarianceStamped, '/initialpose', select, 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        pub = node.create_publisher(OccupancyGrid, '/map', qos)
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.header.stamp = node.get_clock().now().to_msg()
        grid.info.map_load_time = grid.header.stamp
        grid.info.width, grid.info.height, grid.info.resolution = width, height, resolution
        grid.info.origin.position.x, grid.info.origin.position.y = origin
        grid.info.origin.orientation.w = 1.0
        grid.data = np.where(free, 0, np.where(occupied, 100, -1))[::-1].ravel().tolist()
        pub.publish(grid)
        print('RViz에서 2D Pose Estimate로 출발점을 찍고 주행 방향으로 드래그하세요.')
        while selected is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if selected is None:
            raise RuntimeError('timed out waiting for RViz 2D Pose Estimate')
        print('RViz 시작 자세: %.3f, %.3f, %.3f rad' % tuple(selected))
        return selected
    except (ExternalShutdownException, KeyboardInterrupt) as exc:
        raise RuntimeError('RViz start selection interrupted') from exc
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
