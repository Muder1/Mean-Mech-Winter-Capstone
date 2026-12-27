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
from nav2_msgs.srv import ClearEntireCostmap
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker
from tf2_ros import Buffer, TransformException, TransformListener


class ExplorerNode(Node):
    """Frontier-based autonomous explorer dispatching reachable, safe goals to Nav2."""

    def __init__(self):
        super().__init__('explorer_node')

        self.min_frontier_cells = 4
        self.blacklist_radius = 0.40
        self.visited_radius = 0.35
        self.min_goal_dist = 0.32
        self.goal_timeout_sec = 25.0
        # Nav2 OccupancyGrid scale: 0=free, 1..98=inflated, 99=inscribed, 100=lethal, -1=unknown
        self.preferred_goal_cost = 75
        self.fallback_goal_cost = 94
        self.traversable_limit = 99
        self.no_frontier_cycles_for_idle = 4
        self.max_recovery_attempts = 2

        self.map_msg = None
        self.costmap_msg = None
        self.exploration_done = False

        self.goal_seq = 0
        self.active_goal_handle = None
        self.active_goal_xy = None
        self.goal_start_xy = None
        self.goal_sent_time = None
        self.goal_pending = False

        self.blacklist = []
        self.visited = []
        self.recovery_attempts = 0
        self.goals_completed = 0
        self.no_frontier_streak = 0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.clear_global_client = self.create_client(
            ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap'
        )
        self.clear_local_client = self.create_client(
            ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap'
        )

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
            self.goal_seq += 1
            self.get_logger().info('Exploration complete signal received — stopping ExplorerNode.')
            if self.active_goal_handle is not None:
                self.active_goal_handle.cancel_goal_async()
                self.active_goal_handle = None
            self.active_goal_xy = None
            self.goal_pending = False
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

    def _is_visited(self, x, y):
        return any(math.hypot(x - vx, y - vy) < self.visited_radius for (vx, vy) in self.visited)

    def _compute_reachable_mask(self, rx, ry):
        """Return (cm_grid, reachable_bool_mask, res, w, h, ox, oy) from /global_costmap/costmap."""
        cm = self.costmap_msg
        res = cm.info.resolution
        w, h = cm.info.width, cm.info.height
        ox, oy = cm.info.origin.position.x, cm.info.origin.position.y
        cm_grid = np.asarray(cm.data, dtype=np.int16).reshape((h, w))

        traversable = cm_grid < self.traversable_limit
        comp_labels, _ = label(traversable, structure=np.ones((3, 3), dtype=bool))

        rgx = int((rx - ox) / res)
        rgy = int((ry - oy) / res)
        if not (0 <= rgx < w and 0 <= rgy < h):
            return None

        robot_comp = int(comp_labels[rgy, rgx])
        if robot_comp == 0:
            best_d = float('inf')
            for dy in range(-9, 10):
                ny = rgy + dy
                if not (0 <= ny < h):
                    continue
                for dx in range(-9, 10):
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
        """Snap a frontier point to the nearest reachable cell, preferring <=75 cost with <=94 fallback."""
        cm_grid, reachable, res, w, h, ox, oy = cm_data
        gx = int((wx - ox) / res)
        gy = int((wy - oy) / res)
        if not (0 <= gx < w and 0 <= gy < h):
            return None

        if reachable[gy, gx] and 0 <= cm_grid[gy, gx] <= self.preferred_goal_cost:
            return (wx, wy, int(cm_grid[gy, gx]))

        best_pref = None
        best_pref_score = float('inf')
        best_fb = None
        best_fb_score = float('inf')
        search_r = 16  # Up to 0.80 m inward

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
                if c < 0 or c > self.fallback_goal_cost:
                    continue
                score = math.hypot(dx, dy) + 0.05 * c
                if c <= self.preferred_goal_cost:
                    if score < best_pref_score:
                        best_pref_score = score
                        best_pref = (ox + (nx + 0.5) * res, oy + (ny + 0.5) * res, c)
                else:
                    if score < best_fb_score:
                        best_fb_score = score
                        best_fb = (ox + (nx + 0.5) * res, oy + (ny + 0.5) * res, c)

        return best_pref if best_pref is not None else best_fb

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
            return [], {'raw_clusters': 0, 'reason': 'robot_isolated_in_costmap'}

        info = self.map_msg.info
        res = info.resolution
        w, h = info.width, info.height
        ox, oy = info.origin.position.x, info.origin.position.y
        grid = np.asarray(self.map_msg.data, dtype=np.int16).reshape((h, w))

        free = grid == 0
        unknown = grid == -1
        occ = grid >= 50

        unknown_adj = binary_dilation(unknown, structure=np.ones((3, 3), dtype=bool))
        occ_pad = binary_dilation(occ, iterations=1)
        frontier_mask = free & unknown_adj & (~occ_pad)

        labeled, num_clusters = label(frontier_mask, structure=np.ones((3, 3), dtype=bool))
        candidates = []
        stats = {'raw_clusters': 0, 'unreachable': 0, 'blacklisted': 0, 'visited': 0, 'too_close': 0}

        for cid in range(1, num_clusters + 1):
            ys, xs = np.where(labeled == cid)
            size = len(xs)
            if size < self.min_frontier_cells:
                continue
            stats['raw_clusters'] += 1

            mx, my = float(np.mean(xs)), float(np.mean(ys))
            sample_indices = list(dict.fromkeys([
                int(np.argmin((xs - mx) ** 2 + (ys - my) ** 2)),
                int(np.argmin(xs)),
                int(np.argmax(xs)),
                int(np.argmin(ys)),
                int(np.argmax(ys)),
            ]))

            best_for_cluster = None
            saw_blacklisted = False
            saw_visited = False
            saw_too_close = False

            for idx in sample_indices:
                fx = ox + (float(xs[idx]) + 0.5) * res
                fy = oy + (float(ys[idx]) + 0.5) * res

                snapped = self._snap_to_reachable_goal(fx, fy, cm_data)
                if snapped is None:
                    continue
                gx, gy, cost = snapped

                if self._is_visited(gx, gy):
                    saw_visited = True
                    continue
                if self._is_blacklisted(gx, gy):
                    saw_blacklisted = True
                    continue

                dist = math.hypot(gx - rx, gy - ry)
                if dist < self.min_goal_dist:
                    saw_too_close = True
                    continue

                cost_penalty = 0.015 * max(0, cost - self.preferred_goal_cost)
                score = dist + cost_penalty - 0.025 * min(size, 40)
                if best_for_cluster is None or score < best_for_cluster[0]:
                    best_for_cluster = (score, gx, gy, size)

            if best_for_cluster is not None:
                candidates.append(best_for_cluster)
            elif saw_visited:
                stats['visited'] += 1
            elif saw_blacklisted:
                stats['blacklisted'] += 1
            elif saw_too_close:
                stats['too_close'] += 1
            else:
                stats['unreachable'] += 1

        candidates.sort(key=lambda item: item[0])
        return candidates, stats

    def _trigger_costmap_recovery(self, stats):
        self.recovery_attempts += 1
        self.blacklist.clear()  # Retry aborted goals after clearing stale halos, keep visited
        self.get_logger().info(
            f'No reachable frontiers ({stats}) — clearing costmaps & blacklist '
            f'(recovery {self.recovery_attempts}/{self.max_recovery_attempts}).'
        )
        if self.clear_global_client.service_is_ready():
            self.clear_global_client.call_async(ClearEntireCostmap.Request())
        if self.clear_local_client.service_is_ready():
            self.clear_local_client.call_async(ClearEntireCostmap.Request())

    def _cancel_active_goal(self):
        self.goal_seq += 1
        if self.active_goal_handle is not None:
            self.active_goal_handle.cancel_goal_async()
        self.active_goal_handle = None
        self.active_goal_xy = None
        self.goal_start_xy = None
        self.goal_pending = False
        self._clear_goal_marker()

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
                self._cancel_active_goal()
                return  # Let Nav2 finish canceling before dispatching next goal
            elif dist_to_goal < 0.45 and not self._goal_still_has_unknown(*self.active_goal_xy):
                self.get_logger().info('Active frontier already mapped — advancing to next frontier.')
                self.visited.append(self.active_goal_xy)
                self.goals_completed += 1
                self._cancel_active_goal()
                return  # Wait one cycle so Nav2 cancels cleanly without preemption
            else:
                self._publish_status('EXPLORING', -1)
                return

        if self.goal_pending:
            return

        candidates, stats = self._find_frontiers(rx, ry)

        if not candidates:
            self.no_frontier_streak += 1
            if (
                self.no_frontier_streak == 2
                and self.recovery_attempts < self.max_recovery_attempts
                and (stats.get('unreachable', 0) > 0 or stats.get('blacklisted', 0) > 0)
            ):
                self._trigger_costmap_recovery(stats)
                self.no_frontier_streak = 0
                self._publish_status('CHECKING', 0)
                return

            state = (
                'NO_FRONTIERS'
                if self.no_frontier_streak >= self.no_frontier_cycles_for_idle
                else 'CHECKING'
            )
            if self.no_frontier_streak == self.no_frontier_cycles_for_idle:
                self.get_logger().info(f'Entering NO_FRONTIERS state (diagnostics: {stats}).')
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

        self.goal_seq += 1
        seq = self.goal_seq
        self.goal_pending = True
        self.active_goal_xy = (gx, gy)
        self.goal_start_xy = (rx, ry)
        self.goal_sent_time = self.get_clock().now()
        self._publish_goal_marker(gx, gy)
        self._publish_status('EXPLORING', num_candidates)

        self.get_logger().info(
            f'Dispatching reachable frontier ({gx:.2f}, {gy:.2f}) | size={cluster_size} | candidates={num_candidates}'
        )
        future = self.nav_client.send_goal_async(goal_msg)
        future.add_done_callback(lambda f, s=seq, xy=(gx, gy): self._goal_response_cb(f, s, xy))

    def _goal_response_cb(self, future, seq: int, goal_xy):
        handle = future.result()
        if seq != self.goal_seq:
            if handle and handle.accepted:
                handle.cancel_goal_async()
            return

        self.goal_pending = False
        if not handle or not handle.accepted:
            self.get_logger().warn('Nav2 rejected goal — blacklisting.')
            self.blacklist.append(goal_xy)
            self.active_goal_xy = None
            return

        self.active_goal_handle = handle
        result_future = handle.get_result_async()
        result_future.add_done_callback(lambda f, s=seq, xy=goal_xy: self._goal_result_cb(f, s, xy))

    def _goal_result_cb(self, future, seq: int, goal_xy):
        if seq != self.goal_seq:
            return

        status = future.result().status
        start_xy = self.goal_start_xy
        self.active_goal_handle = None
        self.active_goal_xy = None
        self.goal_start_xy = None

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.goals_completed += 1
            self.visited.append(goal_xy)
            pose = self._get_robot_pose()
            if pose is not None and start_xy is not None:
                if math.hypot(pose[0] - start_xy[0], pose[1] - start_xy[1]) > 0.30:
                    self.recovery_attempts = 0
        elif status == GoalStatus.STATUS_ABORTED:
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
        rclpy.try_shutdown()