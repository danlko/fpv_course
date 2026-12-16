import csv
import math
from types import SimpleNamespace

import pytest

from fpv_course.flight_test.flight_state import FlightState
from fpv_course.mission_log import MissionLog
from fpv_course.route_handler import RouteHandler
from fpv_course.safety import SafetyMonitor


class FakeNode:
    TAKEOFF_ALTITUDE = 2.0
    startup_timeout = 10.0
    data_timeout = 2.0
    takeoff_timeout = 30.0
    path_timeout = 5.0
    segment_timeout = 60.0
    mission_timeout = 300.0
    critical_distance = 0.3
    stop_distance = 0.5
    tolerance = 0.2
    max_speed = 0.5
    speed_gain = 1.0
    route = [4.0, -1.0, 5.0, 0.0]

    def __init__(self):
        self.time = 1.0
        self.state = FlightState.HOVERING
        self.status = SimpleNamespace(armed=True)
        self.received_at = dict.fromkeys(("status", "odometry", "scan"), 1.0)
        self.position = (8.0, 2.0, 0.0)
        self.distance = 5.0
        self.obstacles = []
        self.path_exists = True
        self.horizontal_speed = 0.0
        self.velocity = None
        self.log = MissionLog()
        self.safety = SafetyMonitor(self)
        position = SimpleNamespace(z=2.0)
        self.odometry = SimpleNamespace(
            pose=SimpleNamespace(pose=SimpleNamespace(position=position))
        )

    def now(self):
        return self.time

    def in_flight(self):
        return self.state != FlightState.WAITING_FOR_SYSTEM

    def pose(self):
        return self.position

    def speed(self):
        return self.horizontal_speed

    def nearest_obstacle(self):
        return self.distance

    def scan_points(self):
        return self.obstacles

    def plan(self, goal):
        return [self.position[:2], goal] if self.path_exists else None

    def send_velocity(self, x, y):
        self.velocity = (x, y)

    def stop(self):
        self.send_velocity(0.0, 0.0)

    def get_logger(self):
        return SimpleNamespace(info=lambda text: None, warning=lambda text: None)


@pytest.fixture
def node():
    result = FakeNode()
    result.safety.check()
    result.safety.check()
    return result


def test_route_waits_for_takeoff(node):
    node.odometry.pose.pose.position.z = 1.0
    handler = RouteHandler()
    handler.handle(node)
    assert handler.goals is None


def test_targets_use_teacher_formula(node):
    handler = RouteHandler()
    handler.handle(node)
    assert handler.goals == [(4.0, 3.0), (3.0, 2.0)]


def test_whole_route_ends_with_landing(node):
    handler = RouteHandler()
    for _ in range(3):
        handler.handle(node)
    assert math.hypot(*node.velocity) == pytest.approx(0.5)

    node.position = (4.1, 3.0, 0.0)
    handler.handle(node)
    assert node.velocity == (0.0, 0.0)
    assert node.log.point_errors == [pytest.approx(0.1)]
    assert node.state == FlightState.HOVERING

    node.position = (3.0, 2.0, 0.0)
    handler.handle(node)
    assert node.state == FlightState.LANDING


def test_new_obstacle_stops_drone_and_rebuilds_path(node):
    handler = RouteHandler()
    for _ in range(3):
        handler.handle(node)

    node.obstacles = [(6.0, 2.5)]
    handler.handle(node)
    assert node.velocity == (0.0, 0.0)
    assert handler.path is None

    node.horizontal_speed = 0.4
    handler.handle(node)
    assert handler.path is None

    node.horizontal_speed = 0.0
    handler.handle(node)
    assert handler.path is not None
    assert node.log.replans == 1


def test_no_errors_in_normal_flight(node):
    node.safety.start_segment()
    assert node.safety.check() is None


@pytest.mark.parametrize("name", ["status", "odometry", "scan"])
def test_lost_data(node, name):
    node.time = 4.0
    node.received_at = dict.fromkeys(node.received_at, 4.0)
    node.received_at[name] = 1.0
    assert node.safety.check() == f"No {name} data"


def test_lost_transform(node):
    node.position = None
    assert "transform" in node.safety.check()


def test_unexpected_disarm(node):
    node.status.armed = False
    assert "disarmed" in node.safety.check()


def test_critical_distance(node):
    node.safety.start_segment()
    node.distance = 0.2
    assert "critical" in node.safety.check()


@pytest.mark.parametrize("delay, in_segment, text", [
    (31.0, False, "Takeoff timeout"),
    (61.0, True, "segment timeout"),
    (301.0, True, "Mission timeout"),
])
def test_timeouts(node, delay, in_segment, text):
    if in_segment:
        node.safety.start_segment()
    node.time += delay
    node.received_at = dict.fromkeys(node.received_at, node.time)
    assert text in node.safety.check()


def test_missing_path_timeout(node):
    handler = RouteHandler()
    node.path_exists = False
    handler.handle(node)
    handler.handle(node)
    assert node.safety.check() is None
    node.time += 6.0
    node.received_at = dict.fromkeys(node.received_at, node.time)
    assert "not found" in node.safety.check()


def test_startup_timeout():
    node = FakeNode()
    node.state = FlightState.WAITING_FOR_SYSTEM
    node.safety.check()
    assert node.safety.check() is None
    node.time += 11.0
    assert "not available" in node.safety.check()


def test_log_is_saved_to_csv(tmp_path):
    log = MissionLog()
    log.add_position((0.0, 0.0))
    log.add_position((3.0, 4.0))
    log.add_scan_distance(1.5)
    log.add_scan_distance(0.9)
    log.add_plan(6.0, 10.0, 100, 3, 2, 1)
    file_name = tmp_path / "results.csv"
    log.save(file_name, True, {"smoothing": 1})
    log.errors.append("Mission timeout")
    log.save(file_name, True, {"smoothing": 1})

    with open(file_name, encoding="utf-8") as file:
        rows = list(csv.DictReader(file))
    assert rows[0]["travelled_m"] == "5.0"
    assert rows[0]["min_distance_m"] == "0.9"
    assert rows[0]["success"] == "True"
    assert rows[1]["success"] == "False"


def test_planning_is_not_repeated_every_tick():
    node = FakeNode()
    node.path_exists = False
    attempts = []
    plan = node.plan
    node.plan = lambda goal: attempts.append(goal) or plan(goal)
    handler = RouteHandler()
    for _ in range(20):
        handler.handle(node)
        node.time += 0.2
    assert len(attempts) == 2
