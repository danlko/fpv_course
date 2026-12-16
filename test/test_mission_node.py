import pytest
import rclpy
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan

from fpv_course.flight_test.flight_state import FlightState
from fpv_course.mission_node import MissionNode


@pytest.fixture
def node():
    rclpy.init()
    node = MissionNode()
    node.pose = lambda frame="base_link": (1.0, 1.0, 0.0)
    node.scan = LaserScan(angle_increment=1.0, range_min=0.1, ranges=[1.5, float("inf")])
    yield node
    node.destroy_node()
    rclpy.shutdown()


def make_map(wall=False):
    message = OccupancyGrid()
    message.info.resolution = 0.1
    message.info.width = message.info.height = 50
    message.data = [100 if wall and i % 50 == 25 else 0 for i in range(2500)]
    return message


def test_scan_points_are_in_map_frame(node):
    assert node.scan_points().tolist() == [[2.5, 1.0]]


def test_nearest_obstacle_ignores_invalid_ranges(node):
    assert node.nearest_obstacle() == 1.5


def test_plan_starts_at_drone_and_ends_at_goal(node):
    node.map = make_map()
    path = node.plan((4.0, 4.0))
    assert path[0] == (1.0, 1.0)
    assert path[-1] == (4.0, 4.0)


def test_plan_returns_none_behind_wall(node):
    node.map = make_map(wall=True)
    assert node.plan((4.0, 4.0)) is None


def test_failure_in_flight_leads_to_landing(node):
    node.state = FlightState.HOVERING
    node.fail("No scan data")
    assert node.state == FlightState.LANDING
    assert node.log.errors == ["No scan data"]


def test_failure_on_ground_stops_mission(node):
    node.state = FlightState.TAKING_OFF
    node.fail("Takeoff rejected")
    assert node.state == FlightState.ERROR


def test_rejected_landing_is_retried(node):
    node.state = FlightState.LANDING
    node.fail("LAND mode rejected")
    assert node.state == FlightState.LANDING
