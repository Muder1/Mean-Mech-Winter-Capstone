import json
import os
import time
import numpy as np
from scipy.ndimage import binary_propagation

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from slam_toolbox.srv import SaveMap
from std_msgs.msg import Bool, String


class MissionNode(Node):
    """Tracks SLAM coverage %, triggers /slam_toolbox/save_map, and publishes /exploration_done."""

    def __init__(self):
        super().__init__('mission_node')

        self.last_map_msg = None
        self.declare_parameter('world_name', 'room')
        self.declare_parameter('seed', 42)
        self.declare_parameter('map_output_dir', '/ros2_ws/maps')
        self.declare_parameter('max_sim_time_sec', 555.0)
        self.declare_parameter('auto_exit', True)
        self.declare_parameter('shutdown_delay_sec', 3.0)

        self.world_name = self.get_parameter('world_name').get_parameter_value().string_value
        self.seed = self.get_parameter('seed').get_parameter_value().integer_value
        self.map_dir = self.get_parameter('map_output_dir').get_parameter_value().string_value
        self.max_sim_time = self.get_parameter('max_sim_time_sec').get_parameter_value().double_value
        self.auto_exit = self.get_parameter('auto_exit').get_parameter_value().bool_value
        self.shutdown_delay_sec = self.get_parameter('shutdown_delay_sec').get_parameter_value().double_value
        os.makedirs(self.map_dir, exist_ok=True)

        self.start_sim_sec = None
        self.explored_area_m2 = 0.0
        self.coverage_pct = 0.0
        self.last_area_growth_sec = None
        self.peak_area_m2 = 0.0

        self.explorer_state = 'WAITING'
        self.no_frontier_since = None
        self.done = False
        self.map_saved = False
        self.exit_at = None

        self.create_subscription(OccupancyGrid, '/map', self._map_cb, 5)
        self.create_subscription(String, '/explorer_status', self._status_cb, 10)

        done_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.done_pub = self.create_publisher(Bool, '/exploration_done', done_qos)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_raw', 10)
        self.save_map_client = self.create_client(SaveMap, '/slam_toolbox/save_map')

        self.create_timer(2.0, self._check_mission)
        self.create_timer(5.0, self._log_progress)
        self.get_logger().info(
            f'MissionNode active for {self.world_name} (seed={self.seed}), '
            f'sim-time cap={self.max_sim_time:.0f}s.'
        )

    def _now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _map_cb(self, msg: OccupancyGrid):
        
        self.last_map_msg = msg

        w, h = msg.info.width, msg.info.height
        if w == 0 or h == 0:
            return
        res = msg.info.resolution
        grid = np.asarray(msg.data, dtype=np.int16).reshape((h, w))

        known = grid >= 0
        unknown = grid == -1

        border_seed = np.zeros_like(unknown, dtype=bool)
        border_seed[0, :] = unknown[0, :]
        border_seed[-1, :] = unknown[-1, :]
        border_seed[:, 0] = unknown[:, 0]
        border_seed[:, -1] = unknown[:, -1]

        exterior_unknown = binary_propagation(border_seed, mask=unknown)
        interior_unknown = unknown & (~exterior_unknown)

        known_cells = int(np.count_nonzero(known))
        interior_cells = int(np.count_nonzero(interior_unknown))

        self.explored_area_m2 = known_cells * (res * res)
        self.coverage_pct = 100.0 * known_cells / max(1, known_cells + interior_cells)

        now = self._now_sec()
        if now > 0.0:
            if self.explored_area_m2 > self.peak_area_m2 + 0.08:
                self.peak_area_m2 = self.explored_area_m2
                self.last_area_growth_sec = now

    def _status_cb(self, msg: String):
        try:
            payload = json.loads(msg.data)
            self.explorer_state = payload.get('state', 'UNKNOWN')
        except json.JSONDecodeError:
            return

        now = self._now_sec()
        if self.explorer_state == 'NO_FRONTIERS':
            if self.no_frontier_since is None and now > 0.0:
                self.no_frontier_since = now
        else:
            self.no_frontier_since = None

    def _check_mission(self):
        now = self._now_sec()
        if now <= 0.0:
            return
        if self.start_sim_sec is None:
            self.start_sim_sec = now
            self.last_area_growth_sec = now
            return

        if self.done:
            self.cmd_pub.publish(Twist())
            return

        elapsed = now - self.start_sim_sec
        stagnant_for = now - (self.last_area_growth_sec or now)

        finish_reason = None
        if elapsed >= self.max_sim_time:
            finish_reason = f'sim time limit ({elapsed:.1f}s)'
        elif elapsed >= 35.0 and self.no_frontier_since is not None and (now - self.no_frontier_since) >= 6.0:
            finish_reason = 'no reachable frontiers remaining'
        elif elapsed >= 45.0 and stagnant_for >= 45.0:
            finish_reason = f'explored area plateaued for {stagnant_for:.0f}s'

        if finish_reason is not None:
            self._finish_mission(finish_reason, elapsed)

    def _finish_mission(self, reason: str, elapsed: float):
        self.done = True
        self.cmd_pub.publish(Twist())
        self.get_logger().info(
            f'=== MISSION COMPLETE ({reason}) | sim_time={elapsed:.1f}s | '
            f'explored={self.explored_area_m2:.2f} m^2 | enclosed_coverage={self.coverage_pct:.1f}% ==='
        )

        map_prefix = os.path.join(self.map_dir, f'{self.world_name}_seed{self.seed}')
        if self.save_map_client.wait_for_service(timeout_sec=3.0):
            req = SaveMap.Request()
            req.name = String(data=map_prefix)
            future = self.save_map_client.call_async(req)
            future.add_done_callback(lambda f: self._on_map_saved(f, map_prefix))
            if self.auto_exit:
                self.exit_at = time.monotonic() + 15.0  # fallback if save_map stalls
        else:
            self.get_logger().error('/slam_toolbox/save_map service unavailable!')
            if self.auto_exit:
                self.exit_at = time.monotonic() + self.shutdown_delay_sec

        self.done_pub.publish(Bool(data=True))

    def _write_map_fallback(self, map_prefix: str) -> bool:
        if self.last_map_msg is None:
            return False
        msg = self.last_map_msg
        w, h = msg.info.width, msg.info.height
        res = msg.info.resolution
        ox = msg.info.origin.position.x
        oy = msg.info.origin.position.y

        grid = np.asarray(msg.data, dtype=np.int16).reshape((h, w))
        img = np.full((h, w), 205, dtype=np.uint8)
        img[(grid >= 0) & (grid <= 25)] = 254
        img[grid >= 65] = 0
        img = np.flipud(img)

        pgm_path = map_prefix + '.pgm'
        yaml_path = map_prefix + '.yaml'
        with open(pgm_path, 'wb') as f:
            f.write(f'P5\n{w} {h}\n255\n'.encode('ascii'))
            f.write(img.tobytes())

        with open(yaml_path, 'w', encoding='utf-8') as f:
            f.write(
                f'image: {os.path.basename(pgm_path)}\n'
                f'mode: trinary\n'
                f'resolution: {res:.6f}\n'
                f'origin: [{ox:.6f}, {oy:.6f}, 0]\n'
                f'negate: 0\n'
                f'occupied_thresh: 0.65\n'
                f'free_thresh: 0.25\n'
            )
        return True

    def _on_map_saved(self, future, map_prefix: str):
        try:
            res = future.result()
            if res.result == 0:
                self.map_saved = True
                self.get_logger().info(
                    f'Map saved successfully via slam_toolbox to {map_prefix}.pgm & .yaml.'
                )
            else:
                self.get_logger().warn(
                    f'/slam_toolbox/save_map returned result={res.result}; writing map from cached /map.'
                )
                if self._write_map_fallback(map_prefix):
                    self.map_saved = True
                    self.get_logger().info(
                        f'Fallback map written successfully to {map_prefix}.pgm & .yaml.'
                    )
        except Exception as exc:
            self.get_logger().error(f'save_map call failed ({exc}); writing fallback map.')
            self._write_map_fallback(map_prefix)
        finally:
            if self.auto_exit:
                self.get_logger().info(
                    f'Auto-shutting down launch in {self.shutdown_delay_sec:.1f}s...'
                )
                self.exit_at = time.monotonic() + self.shutdown_delay_sec

    def _log_progress(self):
        if self.start_sim_sec is None or self.done:
            return
        elapsed = self._now_sec() - self.start_sim_sec
        self.get_logger().info(
            f'[Mission] t={elapsed:.0f}s | state={self.explorer_state} | '
            f'explored={self.explored_area_m2:.2f} m^2 | coverage={self.coverage_pct:.1f}%'
        )


def main(args=None):
    rclpy.init(args=args)
    node = MissionNode()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
            if node.exit_at is not None and time.monotonic() >= node.exit_at:
                node.get_logger().info('MissionNode exiting cleanly.')
                break
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.cmd_pub.publish(Twist())
            node.destroy_node()
        rclpy.try_shutdown()