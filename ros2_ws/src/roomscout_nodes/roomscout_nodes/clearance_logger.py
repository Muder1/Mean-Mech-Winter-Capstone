import csv
import json
import math
import os
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool


def _obb_corners(cx, cy, hx, hy, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    local = np.array([[-hx, -hy], [hx, -hy], [hx, hy], [-hx, hy]], dtype=np.float64)
    rot = np.array([[c, -s], [s, c]], dtype=np.float64)
    return local @ rot.T + np.array([cx, cy], dtype=np.float64)


def _point_to_segment_dist(p, a, b):
    ab = b - a
    denom = float(np.dot(ab, ab))
    if denom < 1e-12:
        return float(np.linalg.norm(p - a))
    t = max(0.0, min(1.0, float(np.dot(p - a, ab) / denom)))
    proj = a + t * ab
    return float(np.linalg.norm(p - proj))


def _obbs_overlap(corners_a, corners_b):
    for poly in (corners_a, corners_b):
        for i in range(4):
            edge = poly[(i + 1) % 4] - poly[i]
            axis = np.array([-edge[1], edge[0]], dtype=np.float64)
            norm = float(np.linalg.norm(axis))
            if norm < 1e-12:
                continue
            axis /= norm
            proj_a = corners_a @ axis
            proj_b = corners_b @ axis
            if proj_a.max() < proj_b.min() or proj_b.max() < proj_a.min():
                return False
    return True


def _obb_to_obb_dist(corners_a, corners_b):
    if _obbs_overlap(corners_a, corners_b):
        return 0.0
    best = float('inf')
    for p in corners_a:
        for i in range(4):
            d = _point_to_segment_dist(p, corners_b[i], corners_b[(i + 1) % 4])
            if d < best:
                best = d
    for p in corners_b:
        for i in range(4):
            d = _point_to_segment_dist(p, corners_a[i], corners_a[(i + 1) % 4])
            if d < best:
                best = d
    return best


def _obb_to_circle_dist(cx, cy, hx, hy, yaw, ox, oy, radius):
    dx, dy = ox - cx, oy - cy
    c, s = math.cos(-yaw), math.sin(-yaw)
    lx = c * dx - s * dy
    ly = s * dx + c * dy
    qx = max(-hx, min(hx, lx))
    qy = max(-hy, min(hy, ly))
    return max(0.0, math.hypot(lx - qx, ly - qy) - radius)


class ClearanceLogger(Node):
    """Isolated ground-truth clearance verifier (never feeds navigation/planning)."""

    def __init__(self):
        super().__init__('clearance_logger')
        self.declare_parameter('gt_manifest', '')
        self.declare_parameter('output_dir', '/ros2_ws/logs')

        manifest_path = self.get_parameter('gt_manifest').get_parameter_value().string_value
        self.output_dir = self.get_parameter('output_dir').get_parameter_value().string_value
        os.makedirs(self.output_dir, exist_ok=True)

        with open(manifest_path, 'r', encoding='utf-8') as f:
            self.manifest = json.load(f)

        self.world_name = self.manifest['world']
        self.seed = self.manifest['seed']
        self.obstacles = self.manifest['obstacles']

        # Precompute static OBB corners for box obstacles
        for obs in self.obstacles:
            if obs['shape'] == 'box':
                obs['corners'] = _obb_corners(
                    obs['x'], obs['y'], obs['sx'] / 2.0, obs['sy'] / 2.0, obs['yaw']
                )

        # TurtleBot3 Burger chassis outer box in base_link frame
        self.chassis_cx_offset = -0.032
        self.chassis_hx = 0.070   # 0.140 m total length
        self.chassis_hy = 0.089   # 0.178 m total width (including wheels)

        self.min_per_obs = {obs['name']: float('inf') for obs in self.obstacles}
        self.min_wall = float('inf')
        self.min_wall_name = ''
        self.min_obj = float('inf')
        self.min_obj_name = ''
        self.collision_detected = False
        self.collision_target = ''
        self.wall_violations = 0
        self.obj_violations = 0
        self.samples = 0

        self.gt_sub = self.create_subscription(
            Odometry, '/ground_truth/odom', self.odom_callback, 20
        )
        self.done_sub = self.create_subscription(
            Bool, '/exploration_done', self.done_callback, 10
        )
        self.create_timer(5.0, self.log_periodic)

        self.get_logger().info(
            f'ClearanceLogger ready for {self.world_name} (seed={self.seed}), '
            f'tracking {len(self.obstacles)} ground-truth obstacles.'
        )

    def odom_callback(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

        # World-frame center of robot chassis OBB
        rcx = p.x + self.chassis_cx_offset * math.cos(yaw)
        rcy = p.y + self.chassis_cx_offset * math.sin(yaw)
        robot_corners = _obb_corners(rcx, rcy, self.chassis_hx, self.chassis_hy, yaw)

        self.samples += 1
        frame_wall_min = float('inf')
        frame_obj_min = float('inf')

        for obs in self.obstacles:
            if obs['shape'] == 'cylinder':
                d = _obb_to_circle_dist(
                    rcx, rcy, self.chassis_hx, self.chassis_hy, yaw,
                    obs['x'], obs['y'], obs['radius'],
                )
            else:
                d = _obb_to_obb_dist(robot_corners, obs['corners'])

            name = obs['name']
            if d < self.min_per_obs[name]:
                self.min_per_obs[name] = d

            if d <= 0.005 and not self.collision_detected:
                self.collision_detected = True
                self.collision_target = name
                self.get_logger().error(f'COLLISION DETECTED with {name} (dist={d:.4f} m)!')

            if obs['category'] == 'foreign_object':
                if d < frame_obj_min:
                    frame_obj_min = d
                if d < self.min_obj:
                    self.min_obj = d
                    self.min_obj_name = name
            else:
                if d < frame_wall_min:
                    frame_wall_min = d
                if d < self.min_wall:
                    self.min_wall = d
                    self.min_wall_name = name

        if frame_wall_min < 0.10:
            self.wall_violations += 1
        if frame_obj_min < 0.30:
            self.obj_violations += 1

    def log_periodic(self):
        if self.samples == 0:
            return
        self.get_logger().info(
            f'[Clearance] min_wall={self.min_wall*100:.1f} cm ({self.min_wall_name}) | '
            f'min_object={self.min_obj*100:.1f} cm ({self.min_obj_name}) | '
            f'collision={self.collision_detected}'
        )
        self.write_report()

    def done_callback(self, msg: Bool):
        if msg.data:
            self.write_report()
            self.get_logger().info('Exploration done received — final clearance report written.')

    def write_report(self):
        if self.samples == 0:
            return
        passed = (
            (not self.collision_detected)
            and (self.min_wall >= 0.10)
            and (self.min_obj >= 0.30)
        )
        summary = {
            'world': self.world_name,
            'seed': self.seed,
            'samples': self.samples,
            'passed': passed,
            'collision_detected': self.collision_detected,
            'collision_target': self.collision_target,
            'min_wall_furniture_m': round(self.min_wall, 4),
            'closest_wall_furniture': self.min_wall_name,
            'min_foreign_object_m': round(self.min_obj, 4),
            'closest_foreign_object': self.min_obj_name,
            'wall_violation_frames': self.wall_violations,
            'object_violation_frames': self.obj_violations,
            'per_obstacle_min_m': {k: round(v, 4) for k, v in sorted(self.min_per_obs.items())},
        }
        base = os.path.join(self.output_dir, f'clearance_{self.world_name}_seed{self.seed}')
        with open(base + '.json', 'w', encoding='utf-8') as f:
            json.dump(summary, f, indent=2)
        with open(base + '.csv', 'w', newline='', encoding='utf-8') as f:
            w = csv.writer(f)
            w.writerow(['obstacle', 'category', 'min_clearance_m', 'limit_m', 'passed'])
            for obs in self.obstacles:
                name = obs['name']
                cat = obs['category']
                lim = 0.30 if cat == 'foreign_object' else 0.10
                val = self.min_per_obs[name]
                w.writerow([name, cat, f'{val:.4f}', f'{lim:.2f}', val >= lim])


def main(args=None):
    rclpy.init(args=args)
    node = ClearanceLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.write_report()
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()