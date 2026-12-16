import math

from .flight_test.flight_state import FlightState
from .flight_test.handlers.handler import FlightStateHandler
from .path_tools import is_blocked, velocity_to


class RouteHandler(FlightStateHandler):
    RETRY_PERIOD = 3.0

    def __init__(self):
        self.goals = None
        self.index = 0
        self.path = None
        self.replanning = False
        self.retry_at = 0.0

    def handle(self, node):
        if self.goals is None:
            self.start_route(node)
            return

        pose = node.pose()
        if pose is None:
            node.stop()
            return
        position = pose[:2]
        goal = self.goals[self.index]

        if math.dist(position, goal) <= node.tolerance:
            self.finish_point(node, position, goal)
        elif self.path is None:
            self.build_path(node, goal)
        elif is_blocked(
            [position] + self.path, node.scan_points(), node.stop_distance
        ):
            node.stop()
            node.get_logger().warning("Obstacle on the path, replanning")
            self.path = None
            self.replanning = True
        else:
            self.follow_path(node, position)

    def start_route(self, node):
        altitude = node.odometry.pose.pose.position.z
        pose = node.pose()
        if altitude < 0.9 * node.TAKEOFF_ALTITUDE or pose is None:
            return

        x0, y0, _ = pose
        self.goals = [
            (x0 - dx, y0 - dy)
            for dx, dy in zip(node.route[::2], node.route[1::2])
        ]
        node.safety.start_segment()
        node.get_logger().info(
            f"Takeoff completed at ({x0:.2f}, {y0:.2f}), "
            f"{len(self.goals)} route points"
        )

    def build_path(self, node, goal):
        node.stop()
        if node.speed() > 0.1 or node.now() < self.retry_at:
            return

        path = node.plan(goal)
        if path is None:
            node.safety.path_missing()
            self.retry_at = node.now() + self.RETRY_PERIOD
            return

        node.safety.path_found()
        self.path = path[1:]
        if self.replanning:
            node.log.replans += 1
            self.replanning = False

    def follow_path(self, node, position):
        while len(self.path) > 1 and (
            math.dist(position, self.path[0]) <= node.tolerance
        ):
            self.path.pop(0)
        node.send_velocity(
            *velocity_to(position, self.path[0], node.max_speed, node.speed_gain)
        )

    def finish_point(self, node, position, goal):
        node.stop()
        error = math.dist(position, goal)
        node.log.point_errors.append(error)
        self.index += 1
        self.path = None
        self.replanning = False
        node.get_logger().info(
            f"Point {self.index}/{len(self.goals)} reached: "
            f"target ({goal[0]:.2f}, {goal[1]:.2f}), "
            f"actual ({position[0]:.2f}, {position[1]:.2f}), error {error:.2f} m"
        )

        if self.index == len(self.goals):
            node.get_logger().info("Route completed, starting landing")
            node.state = FlightState.LANDING
        else:
            node.safety.start_segment()
