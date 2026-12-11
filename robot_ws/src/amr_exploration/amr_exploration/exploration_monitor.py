"""exploration_monitor: watches /map, decides when exploration is finished, stops
explore_lite and saves the map with slam_toolbox. No human input required.

Topics
  sub  /map                      nav_msgs/OccupancyGrid   (slam_toolbox, transient-local)
  pub  /explore/resume           std_msgs/Bool            (False -> explore_lite stops)
  pub  /exploration/status       std_msgs/String          (JSON, 1 per check period)
Services called
  /slam_toolbox/save_map         slam_toolbox/srv/SaveMap          -> .pgm + .yaml (Nav2 format)
  /slam_toolbox/serialize_map    slam_toolbox/srv/SerializePoseGraph -> .posegraph + .data
                                                                     (lets you resume / localize later)
"""
import json
import os
import time

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from slam_toolbox.srv import SaveMap, SerializePoseGraph
from std_msgs.msg import Bool, String

from amr_exploration.frontier_utils import CompletionTracker, analyze_map, grid_from_msg_data


class ExplorationMonitor(Node):

    def __init__(self):
        super().__init__('exploration_monitor')

        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('check_period_s', 2.0)
        self.declare_parameter('min_frontier_size_m', 0.5)
        self.declare_parameter('warmup_s', 30.0)
        self.declare_parameter('stall_timeout_s', 90.0)
        self.declare_parameter('min_area_gain_m2', 0.5)
        self.declare_parameter('output_dir', '~/maps')
        self.declare_parameter('map_name', 'warehouse')
        self.declare_parameter('shutdown_when_done', False)

        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.min_frontier_size_m = p('min_frontier_size_m')
        self.output_dir = os.path.expanduser(p('output_dir'))
        self.map_name = p('map_name')
        self.shutdown_when_done = p('shutdown_when_done')
        self.tracker = CompletionTracker(p('warmup_s'), p('stall_timeout_s'), p('min_area_gain_m2'))

        # slam_toolbox publishes /map as reliable + transient-local (latched). Match it or
        # we only get the map on the next update, not the current one.
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, p('map_topic'), self._on_map, map_qos)

        self.resume_pub = self.create_publisher(Bool, '/explore/resume', 10)
        self.status_pub = self.create_publisher(String, '/exploration/status', 10)

        self.save_cli = self.create_client(SaveMap, '/slam_toolbox/save_map')
        self.serialize_cli = self.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')

        self._latest_map = None
        self._finished = False
        self.exit_requested = False
        self._wall_t0 = time.monotonic()
        self.create_timer(p('check_period_s'), self._check)
        self.get_logger().info(f'Monitoring exploration; maps will be saved to {self.output_dir}')

    # Store only; heavy work happens on the timer so a fast /map rate cannot starve the executor.
    def _on_map(self, msg: OccupancyGrid):
        self._latest_map = msg

    def _check(self):
        if self._finished or self._latest_map is None:
            return
        m = self._latest_map
        grid = grid_from_msg_data(m.data, m.info.width, m.info.height)
        origin = (m.info.origin.position.x, m.info.origin.position.y)
        stats = analyze_map(grid, m.info.resolution, origin, self.min_frontier_size_m)

        now = self.get_clock().now().nanoseconds * 1e-9   # sim time when use_sim_time=true
        done = self.tracker.update(now, stats.known_area_m2, stats.n_clusters)

        status = {
            'known_area_m2': round(stats.known_area_m2, 2),
            'free_cells': stats.free_cells,
            'occupied_cells': stats.occupied_cells,
            'frontier_cells': stats.frontier_cells,
            'frontier_clusters': stats.n_clusters,
            'largest_frontier_m': round(stats.clusters[0].length_m(m.info.resolution), 2)
            if stats.clusters else 0.0,
            'done': done,
        }
        self.status_pub.publish(String(data=json.dumps(status)))

        if done:
            self._finish(stats)

    def _finish(self, stats):
        self._finished = True
        wall = time.monotonic() - self._wall_t0
        self.get_logger().info(
            f'Exploration complete: {self.tracker.reason}. Known area {stats.known_area_m2:.1f} m^2, '
            f'wall time {wall / 60:.1f} min. Stopping explore_lite and saving map.')

        self.resume_pub.publish(Bool(data=False))

        os.makedirs(self.output_dir, exist_ok=True)
        base = os.path.join(self.output_dir, self.map_name)

        if not self.save_cli.service_is_ready():
            self.get_logger().error('slam_toolbox save_map service not available; is slam_toolbox running?')
            return

        save_req = SaveMap.Request()
        save_req.name.data = base      # absolute path: slam_toolbox's CWD is not ours
        self.save_cli.call_async(save_req).add_done_callback(
            lambda f: self._log_result('save_map', f, f'{base}.pgm/.yaml'))

        if self.serialize_cli.service_is_ready():
            ser_req = SerializePoseGraph.Request()
            ser_req.filename = base
            self.serialize_cli.call_async(ser_req).add_done_callback(
                lambda f: self._log_result('serialize_map', f, f'{base}.posegraph/.data'))

    def _log_result(self, what, future, files):
        try:
            res = future.result()
            ok = getattr(res, 'result', 0) == 0
            (self.get_logger().info if ok else self.get_logger().error)(
                f'{what}: {"saved " + files if ok else "failed with code " + str(res.result)}')
        except Exception as exc:  # noqa: BLE001 - log any service failure
            self.get_logger().error(f'{what} call failed: {exc}')
        if self.shutdown_when_done and what == 'save_map':
            self.get_logger().info('shutdown_when_done=true, exiting.')
            self.exit_requested = True


def main(args=None):
    rclpy.init(args=args)
    node = ExplorationMonitor()
    try:
        # spin_once loop instead of spin() so a done-callback can end the node cleanly
        while rclpy.ok() and not node.exit_requested:
            rclpy.spin_once(node, timeout_sec=0.5)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
