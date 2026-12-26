import json
import math
import numpy as np
from scipy.ndimage import binary_dilation, label

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker
from tf2_ros import Buffer, TransformException, TransformListener


class ExplorerNode(Node):
    """Frontier-based autonomous explorer dispatching reachable, safe goals to Nav2."""

    def __init__(self):
        super().__init__('explorer_node')

        self.min_frontier_cells = 4
        self.blacklist_radius = 0.45
        self.goal_timeout_sec = 25.0
        # Nav2 OccupancyGrid scale: 0=free, 1..98=inflated, 99=inscribed, 100=lethal, -1=unknown
        self.max_cost_for_goal = 75
        self.traversable_limit = 99
        self.no_frontier_cycles_for_idle = 3

        self.map_msg = None
        self.costmap_msg = None
        self.exploration_done = False

        self.active_goal_handle = None
        self.active_goal_xy = None
        self.goal_sent_time = None
        self.goal_pending = False

        self.blacklist = []
        self.blacklist_cleared_once = False
        self.goals_completed = 0
        self.no_frontier_streak = 0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')

        self.create_subscription(OccupancyGrid, '/map', self._map_cb, 5)
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap', self._costmap_cb, 5)
        self.create_subscription(Bool, '/exploration_done', self._done_cb, 10)

        self.status_pub = self.create_publisher(String, '/explorer_status', 10)
        self.marker_pub = self.create_publisher(Marker, '/exploration_goal_marker', 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_raw', 10)

        self.create_timer(1.5, self._plan_loop)
        self.get_logger().info('ExplorerNode ready — waiting for /map, costmap, and Nav2.')

    def _map_cb(self, msg: OccupancyGrid):
        self.map_msg = msg

    def _costmap_cb(self, msg: OccupancyGrid):
        self.costmap_msg = msg

    def _done_cb(self, msg: Bool):
        if msg.data and not self.exploration_done:
            self.exploration_done = True
            self.get_logger().info('Exploration complete signal received — stopping ExplorerNode.')
            if self.active_goal_handle is not None:
                self.active_goal_handle.cancel_goal_async()
                self.active_goal_handle = None
            self.active_goal_xy = None
            self.cmd_pub.publish(Twist())
            self._clear_goal_marker()

    def _get_robot_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            return tf.transform.translation.x, tf.transform.translation.y
        except TransformException:
            return None

    def _is_blacklisted(self, x, y):
        return any(math.hypot(x - bx, y - by) < self.blacklist_radius for (bx, by) in self.blacklist)

    def _compute_reachable_mask(self, rx, ry):
        """Return (cm_grid, reachable_bool_mask, res, w, h, ox, oy) from /global_costmap/costmap."""
        cm = self.costmap_msg
        res = cm.info.resolution
        w, h = cm.info.width, cm.info.height
        ox, oy = cm.info.origin.position.x, cm.info.origin.position.y
        cm_grid = np.asarray(cm.data, dtype=np.int16).reshape((h, w))

        # Cells < 99 (free, inflated, or unknown=-1) are traversable by NavfnPlanner
        traversable = cm_grid < self.traversable_limit
        comp_labels, _ = label(traversable, structure=np.ones((3, 3), dtype=bool))

        rgx = int((rx - ox) / res)
        rgy = int((ry - oy) / res)
        if not (0 <= rgx < w and 0 <= rgy < h):
            return None

        robot_comp = int(comp_labels[rgy, rgx])
        if robot_comp == 0:
            # Robot sits right on an inflated edge; grab nearest traversable cell within 0.35 m
            best_d = float('inf')
            for dy in range(-7, 8):
                ny = rgy + dy
                if not (0 <= ny < h):
                    continue
                for dx in range(-7, 8):
                    nx = rgx + dx
                    if not (0 <= nx < w):
                        continue
                    c = int(comp_labels[ny, nx])
                    if c != 0:
                        d = dx * dx + dy * dy
                        if d < best_d:
                            best_d = d
                            robot_comp = c
        if robot_comp == 0:
            return None

        reachable = comp_labels == robot_comp
        return cm_grid, reachable, res, w, h, ox, oy

    def _snap_to_reachable_goal(self, wx, wy, cm_data):
        """Snap a frontier point to the nearest low-cost, reachable cell on global_costmap."""
        cm_grid, reachable, res, w, h, ox, oy = cm_data
        gx = int((wx - ox) / res)
        gy = int((wy - oy) / res)
        if not (0 <= gx < w and 0 <= gy < h):
            return None

        if reachable[gy, gx] and 0 <= cm_grid[gy, gx] <= self.max_cost_for_goal:
            return (wx, wy)

        best = None
        best_score = float('inf')
        search_r = 12  # Search up to 0.60 m inward for a safe vantage point
        for dy in range(-search_r, search_r + 1):
            ny = gy + dy
            if not (0 <= ny < h):
                continue
            for dx in range(-search_r, search_r + 1):
                nx = gx + dx
                if not (0 <= nx < w):
                    continue
                if not reachable[ny, nx]:
                    continue
                c = int(cm_grid[ny, nx])
                if 0 <= c <= self.max_cost_for_goal:
                    score = math.hypot(dx, dy) + 0.05 * c
                    if score < best_score:
                        best_score = score
                        best = (ox + (nx + 0.5) * res, oy + (ny + 0.5) * res)
        return best

    def _goal_still_has_unknown(self, gx_w, gy_w, radius_m=0.55):
        if self.map_msg is None:
            return True
        info = self.map_msg.info
        res = info.resolution
        w, h = info.width, info.height
        ox, oy = info.origin.position.x, info.origin.position.y
        grid = np.asarray(self.map_msg.data, dtype=np.int16).reshape((h, w))

        cx = int((gx_w - ox) / res)
        cy = int((gy_w - oy) / res)
        r = max(1, int(radius_m / res))
        x0, x1 = max(0, cx - r), min(w, cx + r + 1)
        y0, y1 = max(0, cy - r), min(h, cy + r + 1)
        if x0 >= x1 or y0 >= y1:
            return False
        return bool(np.any(grid[y0:y1, x0:x1] == -1))

    def _find_frontiers(self, rx, ry):
        cm_data = self._compute_reachable_mask(rx, ry)
        if cm_data is None:
            return []

        info = self.map_msg.info
        res = info.resolution
        w, h = info.width, info.height
        ox, oy = info.origin.position.x, info.origin.position.y
        grid = np.asarray(self.map_msg.data, dtype=np.int16).reshape((h, w))

        free = grid == 0
        unknown = grid == -1
        occ = grid >= 50

        unknown_adj = binary_dilation(unknown, structure=np.ones((3, 3), dtype=bool))
        occ_pad = binary_dilation(occ, iterations=2)
        frontier_mask = free & unknown_adj & (~occ_pad)

        labeled, num_clusters = label(frontier_mask, structure=np.ones((3, 3), dtype=bool))
        candidates = []

        for cid in range(1, num_clusters + 1):
            ys, xs = np.where(labeled == cid)
            size = len(xs)
            if size < self.min_frontier_cells:
                continue

            mx, my = float(np.mean(xs)), float(np.mean(ys))
            idx = int(np.argmin((xs - mx) ** 2 + (ys - my) ** 2))
            fx = ox + (float(xs[idx]) + 0.5) * res
            fy = oy + (float(ys[idx]) + 0.5) * res

            snapped = self._snap_to_reachable_goal(fx, fy, cm_data)
            if snapped is None:
                continue
            gx, gy = snapped

            if self._is_blacklisted(gx, gy):
                continue

            dist = math.hypot(gx - rx, gy - ry)
            if dist < 0.30:
                continue

            score = dist - 0.025 * min(size, 40)
            candidates.append((score, gx, gy, size))

        candidates.sort(key=lambda item: item[0])
        return candidates

    def _plan_loop(self):
        if self.exploration_done:
            return

        if self.map_msg is None or self.costmap_msg is None or not self.nav_client.server_is_ready():
            self._publish_status('WAITING', 0)
            return

        pose = self._get_robot_pose()
        if pose is None:
            return
        rx, ry = pose

        if self.active_goal_handle is not None and self.active_goal_xy is not None:
            elapsed = (self.get_clock().now() - self.goal_sent_time).nanoseconds * 1e-9
            dist_to_goal = math.hypot(self.active_goal_xy[0] - rx, self.active_goal_xy[1] - ry)

            if elapsed > self.goal_timeout_sec:
                self.get_logger().warn(f'Goal timed out after {elapsed:.1f}s — blacklisting and replanning.')
                self.blacklist.append(self.active_goal_xy)
                self.active_goal_handle.cancel_goal_async()
                self.active_goal_handle = None
                self.active_goal_xy = None
                self._clear_goal_marker()
            elif dist_to_goal < 0.45 and not self._goal_still_has_unknown(*self.active_goal_xy):
                self.get_logger().info('Active frontier already mapped — advancing to next frontier.')
                self.active_goal_handle.cancel_goal_async()
                self.active_goal_handle = None
                self.active_goal_xy = None
                self.goals_completed += 1
            else:
                self._publish_status('EXPLORING', -1)
                return

        if self.goal_pending:
            return

        candidates = self._find_frontiers(rx, ry)
        if not candidates and self.blacklist and not self.blacklist_cleared_once:
            self.blacklist_cleared_once = True
            self.blacklist.clear()
            candidates = self._find_frontiers(rx, ry)

        if not candidates:
            self.no_frontier_streak += 1
            state = (
                'NO_FRONTIERS'
                if self.no_frontier_streak >= self.no_frontier_cycles_for_idle
                else 'CHECKING'
            )
            self._publish_status(state, 0)
            self._clear_goal_marker()
            return

        self.no_frontier_streak = 0
        _, gx, gy, size = candidates[0]
        self._send_nav_goal(gx, gy, rx, ry, len(candidates), size)

    def _send_nav_goal(self, gx, gy, rx, ry, num_candidates, cluster_size):
        yaw = math.atan2(gy - ry, gx - rx)
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = PoseStamped()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = gx
        goal_msg.pose.pose.position.y = gy
        goal_msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal_msg.pose.pose.orientation.w = math.cos(yaw / 2.0)

        self.goal_pending = True
        self.active_goal_xy = (gx, gy)
        self.goal_sent_time = self.get_clock().now()
        self._publish_goal_marker(gx, gy)
        self._publish_status('EXPLORING', num_candidates)

        self.get_logger().info(
            f'Dispatching reachable frontier ({gx:.2f}, {gy:.2f}) | size={cluster_size} | candidates={num_candidates}'
        )
        future = self.nav_client.send_goal_async(goal_msg)
        future.add_done_callback(self._goal_response_cb)

    def _goal_response_cb(self, future):
        self.goal_pending = False
        handle = future.result()
        if not handle or not handle.accepted:
            self.get_logger().warn('Nav2 rejected goal — blacklisting.')
            if self.active_goal_xy is not None:
                self.blacklist.append(self.active_goal_xy)
            self.active_goal_xy = None
            return

        self.active_goal_handle = handle
        result_future = handle.get_result_async()
        result_future.add_done_callback(self._goal_result_cb)

    def _goal_result_cb(self, future):
        status = future.result().status
        goal_xy = self.active_goal_xy
        self.active_goal_handle = None
        self.active_goal_xy = None

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.goals_completed += 1
        elif status == GoalStatus.STATUS_ABORTED and goal_xy is not None:
            self.get_logger().warn(f'Goal {goal_xy} aborted by Nav2 — blacklisting.')
            self.blacklist.append(goal_xy)

    def _publish_status(self, state: str, frontier_count: int):
        msg = String()
        msg.data = json.dumps({
            'state': state,
            'frontier_count': frontier_count,
            'goals_completed': self.goals_completed,
        })
        self.status_pub.publish(msg)

    def _publish_goal_marker(self, gx, gy):
        m = Marker()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'exploration_goal'
        m.id = 0
        m.type = Marker.SPHERE
        m.action = Marker.ADD
        m.pose.position.x = gx
        m.pose.position.y = gy
        m.pose.position.z = 0.12
        m.scale.x = m.scale.y = m.scale.z = 0.18
        m.color.r = 1.0
        m.color.g = 0.55
        m.color.b = 0.0
        m.color.a = 0.95
        self.marker_pub.publish(m)

    def _clear_goal_marker(self):
        m = Marker()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'exploration_goal'
        m.id = 0
        m.action = Marker.DELETE
        self.marker_pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = ExplorerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.cmd_pub.publish(Twist())
            node.destroy_node()
            rclpy.shutdown()