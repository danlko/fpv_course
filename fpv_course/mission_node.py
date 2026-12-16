import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from .flight_test.flight_state import FlightState
from .flight_test.flight_test_node import FlightTestNode
from .flight_test.handlers import HANDLERS
from .grid_map import GridMap
from .mission_log import MissionLog
from .path_tools import count_moves, count_turns, path_length, smooth
from .planner import PLANNERS
from .route_handler import RouteHandler
from .safety import SafetyMonitor
from .waiting_for_data import WaitingForDataHandler

PARAMETERS = {
    "route": [0.0],
    "algorithm": "dijkstra",
    "safe_distance": 0.8,
    "max_speed": 0.5,
    "speed_gain": 1.0,
    "tolerance": 0.2,
    "smoothing": -1,
    "unknown_cost": 5.0,
    "stop_distance": 0.5,
    "critical_distance": 0.3,
    "startup_timeout": 120.0,
    "data_timeout": 2.0,
    "takeoff_timeout": 30.0,
    "path_timeout": 20.0,
    "segment_timeout": 240.0,
    "mission_timeout": 1200.0,
    "results_file": "results.csv",
}


class MissionNode(FlightTestNode):
    def __init__(self):
        super().__init__()

        for name, default in PARAMETERS.items():
            setattr(self, name, self.declare_parameter(name, default).value)

        self._handlers = {
            **HANDLERS,
            FlightState.WAITING_FOR_SYSTEM: WaitingForDataHandler(),
            FlightState.HOVERING: RouteHandler(),
        }
        self.safety = SafetyMonitor(self)
        self.log = MissionLog()
        self.map = None
        self.scan = None
        self.received_at = {}

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(OccupancyGrid, "/map", self.map_callback, 10)
        self.create_subscription(LaserScan, "/scan", self.scan_callback, 10)
        self.velocity_publisher = self.create_publisher(
            TwistStamped, "/ap/v1/cmd_vel", 10
        )
        self.path_publisher = self.create_publisher(Path, "/path", 10)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def status_callback(self, message):
        super().status_callback(message)
        self.received_at["status"] = self.now()

    def odometry_callback(self, message):
        super().odometry_callback(message)
        self.received_at["odometry"] = self.now()
        if self.in_flight():
            if self.safety.flight_started_at is not None:
                self.log.duration = self.now() - self.safety.flight_started_at
            position = message.pose.pose.position
            self.log.add_position((position.x, position.y))

    def map_callback(self, message):
        self.map = message

    def scan_callback(self, message):
        self.scan = message
        self.received_at["scan"] = self.now()
        if self.state == FlightState.HOVERING:
            self.log.add_scan_distance(self.nearest_obstacle())

    def pose(self, frame="base_link"):
        try:
            transform = self.tf_buffer.lookup_transform("map", frame, Time())
        except TransformException:
            return None
        age = self.now() - Time.from_msg(transform.header.stamp).nanoseconds / 1e9
        if age > self.data_timeout:
            return None
        position = transform.transform.translation
        q = transform.transform.rotation
        yaw = 2.0 * math.atan2(q.z, q.w)
        return position.x, position.y, yaw

    def speed(self):
        velocity = self.odometry.twist.twist.linear
        return math.hypot(velocity.x, velocity.y)

    def nearest_obstacle(self):
        ranges = np.array(self.scan.ranges)
        valid = ranges[np.isfinite(ranges) & (ranges > self.scan.range_min)]
        return float(valid.min()) if valid.size else math.inf

    def scan_points(self):
        pose = self.pose("base_scan")
        if pose is None:
            return np.empty((0, 2))
        x, y, yaw = pose
        ranges = np.array(self.scan.ranges)
        angles = yaw + self.scan.angle_min
        angles = angles + np.arange(ranges.size) * self.scan.angle_increment
        valid = np.isfinite(ranges) & (ranges > self.scan.range_min)
        return np.column_stack((
            x + ranges[valid] * np.cos(angles[valid]),
            y + ranges[valid] * np.sin(angles[valid]),
        ))

    def send_velocity(self, x, y):
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "map"
        message.twist.linear.x = float(x)
        message.twist.linear.y = float(y)
        self.velocity_publisher.publish(message)

    def stop(self):
        self.send_velocity(0.0, 0.0)

    def plan(self, goal):
        started_at = time.perf_counter()
        position = self.pose()[:2]

        grid = GridMap.from_message(self.map)
        grid.include(*goal)
        grid.add_obstacles(self.scan_points())
        cells, expanded = PLANNERS[self.algorithm](
            grid,
            grid.to_cell(*position),
            grid.to_cell(*goal),
            self.safe_distance,
            self.unknown_cost,
        )
        if not cells:
            return None

        path = [position] + [grid.to_world(*cell) for cell in cells[1:-1]] + [goal]
        path = smooth(
            path,
            lambda a, b: grid.segment_is_free(a, b, self.safe_distance),
            self.smoothing,
        )
        self.publish_path(path)

        planning_ms = (time.perf_counter() - started_at) * 1000
        straight, diagonal = count_moves(cells)
        self.log.add_plan(
            path_length(path), planning_ms, expanded,
            straight, diagonal, count_turns(path),
        )
        self.get_logger().info(
            f"Path: {path_length(path):.2f} m, {len(path)} points, "
            f"{expanded} cells expanded, {planning_ms:.0f} ms"
        )
        return path

    def publish_path(self, path):
        message = Path()
        message.header.frame_id = "map"
        message.header.stamp = self.get_clock().now().to_msg()
        for x, y in path:
            pose = PoseStamped()
            pose.header = message.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.orientation.w = 1.0
            message.poses.append(pose)
        self.path_publisher.publish(message)

    def in_flight(self):
        return self.state in (
            FlightState.HOVERING,
            FlightState.LANDING,
            FlightState.WAITING_FOR_LANDING,
        )

    def control_loop(self):
        error = self.safety.check()
        if error is not None:
            self.fail(error)
        super().control_loop()

    def fail(self, message):
        starting = self.state in (FlightState.PREARM_CHECK, FlightState.ARMING)
        if self.state == FlightState.LANDING or (
            starting and not self.safety.startup_expired()
        ):
            self.get_logger().warning(f"{message}. Retrying...")
            return

        self.log.errors.append(message)
        if self.state == FlightState.HOVERING:
            self.get_logger().error(f"{message}. Emergency landing")
            self.stop()
            self.state = FlightState.LANDING
        else:
            super().fail(message)


def main(args=None):
    rclpy.init(args=args)
    node = MissionNode()

    try:
        while rclpy.ok() and node.state not in (
            FlightState.FINISHED,
            FlightState.ERROR,
        ):
            rclpy.spin_once(node, timeout_sec=0.2)
        node.log.save(node.results_file, node.state == FlightState.FINISHED, {
            "smoothing": node.smoothing,
            "safe_distance": node.safe_distance,
            "max_speed": node.max_speed,
            "tolerance": node.tolerance,
        })
        node.get_logger().info(f"Results: {node.log.summary()}")
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
