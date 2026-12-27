import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Point, Twist
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray


class SafetyNode(Node):
    """Filters /cmd_vel_raw -> /cmd_vel and publishes /scan_safety + RViz safety rings."""

    def __init__(self):
        super().__init__('safety_node')

        # Bounding radius from lidar_link enclosing chassis + wheels
        self.robot_radius = 0.125

        # Chassis-edge clearance limits (hard rules: 0.10 m wall, 0.30 m foreign object)
        self.wall_stop_clear = 0.125
        self.wall_slow_clear = 0.280
        self.obj_stop_clear = 0.325
        self.obj_slow_clear = 0.480

        # LiDAR clustering & virtual inflation for Nav2 costmaps
        self.jump_dist = 0.12
        self.wall_min_chord = 0.40
        self.wall_min_points = 5
        self.small_obj_extra_radius = 0.20

        self.last_scan_time = None
        self.last_angles = None
        self.last_ranges = None
        self.last_is_small = None
        self.safety_state = 'CLEAR'

        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data
        )
        self.cmd_sub = self.create_subscription(
            Twist, '/cmd_vel_raw', self.cmd_callback, 10
        )

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.scan_safety_pub = self.create_publisher(LaserScan, '/scan_safety', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/safety_zone_marker', 10)

        self.create_timer(0.2, self.publish_safety_markers)
        self.get_logger().info('SafetyNode active: enforcing 30 cm object / 10 cm wall limits.')

    def scan_callback(self, msg: LaserScan):
        ranges = np.asarray(msg.ranges, dtype=np.float32)
        n = len(ranges)
        angles = msg.angle_min + np.arange(n, dtype=np.float32) * msg.angle_increment

        valid = np.isfinite(ranges) & (ranges >= msg.range_min) & (ranges <= msg.range_max)
        xs = np.where(valid, ranges * np.cos(angles), 0.0)
        ys = np.where(valid, ranges * np.sin(angles), 0.0)

        # 1. Group consecutive hits into clusters by jump distance
        clusters = []
        current = []
        for i in range(n):
            if not valid[i]:
                if current:
                    clusters.append(current)
                    current = []
                continue
            if not current:
                current.append(i)
            else:
                prev = current[-1]
                if math.hypot(xs[i] - xs[prev], ys[i] - ys[prev]) <= self.jump_dist:
                    current.append(i)
                else:
                    clusters.append(current)
                    current = [i]
        if current:
            clusters.append(current)

        # Merge wrap-around cluster across -pi / +pi seam
        if len(clusters) >= 2 and clusters[0][0] == 0 and clusters[-1][-1] == n - 1:
            if math.hypot(xs[0] - xs[n - 1], ys[0] - ys[n - 1]) <= self.jump_dist:
                clusters[0] = clusters[-1] + clusters[0]
                clusters.pop()

        # 2. Small isolated clusters -> treat conservatively as foreign objects (30 cm)
        is_small = np.zeros(n, dtype=bool)
        for cl in clusters:
            if len(cl) < self.wall_min_points:
                is_small[cl] = True
                continue
            p0, p1 = cl[0], cl[-1]
            if math.hypot(xs[p1] - xs[p0], ys[p1] - ys[p0]) < self.wall_min_chord:
                is_small[cl] = True

        self.last_scan_time = self.get_clock().now()
        self.last_angles = angles
        self.last_ranges = np.where(valid, ranges, np.inf)
        self.last_is_small = is_small

        # 3. Publish /scan_safety with 20 cm virtual inflation around small clusters
        inflated = np.where(valid, ranges, msg.range_max + 1.0).copy()
        r_ext = self.small_obj_extra_radius
        for idx in np.nonzero(is_small & valid)[0]:
            ri = float(ranges[idx])
            if ri <= r_ext + 0.02:
                half_bins = max(1, int(math.radians(45.0) / msg.angle_increment))
                for k in range(-half_bins, half_bins + 1):
                    j = (idx + k) % n
                    inflated[j] = min(inflated[j], msg.range_min + 0.01)
                continue

            d_theta = math.asin(min(1.0, r_ext / ri))
            half_bins = int(math.ceil(d_theta / msg.angle_increment))
            for k in range(-half_bins, half_bins + 1):
                j = (idx + k) % n
                da = k * msg.angle_increment
                sin_term = ri * math.sin(da)
                disc = r_ext * r_ext - sin_term * sin_term
                if disc < 0.0:
                    continue
                r_hit = max(msg.range_min + 0.01, ri * math.cos(da) - math.sqrt(disc))
                if r_hit < inflated[j]:
                    inflated[j] = r_hit

        out_scan = LaserScan()
        out_scan.header = msg.header
        out_scan.angle_min = msg.angle_min
        out_scan.angle_max = msg.angle_max
        out_scan.angle_increment = msg.angle_increment
        out_scan.time_increment = msg.time_increment
        out_scan.scan_time = msg.scan_time
        out_scan.range_min = msg.range_min
        out_scan.range_max = msg.range_max
        out_scan.ranges = [
            float(r) if r <= msg.range_max else float('inf') for r in inflated
        ]
        self.scan_safety_pub.publish(out_scan)

    def cmd_callback(self, msg: Twist):
        if self.last_scan_time is None:
            self.safety_state = 'STOP'
            self.cmd_pub.publish(Twist())
            return

        age_sec = (self.get_clock().now() - self.last_scan_time).nanoseconds * 1e-9
        if age_sec > 0.5:
            self.safety_state = 'STOP'
            self.cmd_pub.publish(Twist())
            return

        vx = msg.linear.x
        scale = 1.0
        if abs(vx) > 1e-4:
            cos_a = np.cos(self.last_angles)
            directional = (cos_a > 0.15) if vx > 0.0 else (cos_a < -0.15)
            if np.any(directional):
                clearances = self.last_ranges[directional] - self.robot_radius
                small_mask = self.last_is_small[directional]
                stop_lim = np.where(small_mask, self.obj_stop_clear, self.wall_stop_clear)
                slow_lim = np.where(small_mask, self.obj_slow_clear, self.wall_slow_clear)
                ray_scales = np.clip(
                    (clearances - stop_lim) / (slow_lim - stop_lim), 0.0, 1.0
                )
                scale = float(np.min(ray_scales))

        out = Twist()
        out.linear.x = vx * scale
        out.angular.z = msg.angular.z

        if scale <= 0.01 and abs(vx) > 1e-4:
            self.safety_state = 'STOP'
        elif scale < 0.99 and abs(vx) > 1e-4:
            self.safety_state = 'SLOW'
        else:
            self.safety_state = 'CLEAR'

        self.cmd_pub.publish(out)

    def _make_ring(self, marker_id: int, radius: float, rgb, width: float):
        m = Marker()
        m.header.frame_id = 'lidar_link'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'safety_zone'
        m.id = marker_id
        m.type = Marker.LINE_STRIP
        m.action = Marker.ADD
        m.scale.x = width
        m.color.r, m.color.g, m.color.b, m.color.a = rgb[0], rgb[1], rgb[2], 0.9

        steps = 48
        for i in range(steps + 1):
            theta = 2.0 * math.pi * i / steps
            p = Point()
            p.x = radius * math.cos(theta)
            p.y = radius * math.sin(theta)
            p.z = -0.16
            m.points.append(p)
        return m

    def publish_safety_markers(self):
        color_map = {
            'STOP': (1.0, 0.15, 0.15),
            'SLOW': (1.0, 0.75, 0.0),
            'CLEAR': (0.15, 0.9, 0.3),
        }
        arr = MarkerArray()
        arr.markers.append(
            self._make_ring(0, self.robot_radius + 0.30, color_map[self.safety_state], 0.025)
        )
        arr.markers.append(
            self._make_ring(1, self.robot_radius + 0.10, (0.2, 0.65, 1.0), 0.015)
        )
        self.marker_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = SafetyNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.cmd_pub.publish(Twist())  # omit this line in clearance_logger.py
            node.destroy_node()
        rclpy.try_shutdown()