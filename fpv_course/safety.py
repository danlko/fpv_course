from .flight_test.flight_state import FlightState


class SafetyMonitor:
    def __init__(self, node):
        self.node = node
        self.created_at = None
        self.flight_started_at = None
        self.segment_started_at = None
        self.path_missing_since = None

    def start_segment(self):
        self.segment_started_at = self.node.now()
        self.path_missing_since = None

    def path_missing(self):
        if self.path_missing_since is None:
            self.path_missing_since = self.node.now()

    def path_found(self):
        self.path_missing_since = None

    def startup_expired(self):
        return self.node.now() - self.created_at > self.node.startup_timeout

    def check(self):
        node = self.node
        now = node.now()

        if self.created_at is None:
            if now > 0.0:
                self.created_at = now
            return None

        if node.state == FlightState.WAITING_FOR_SYSTEM:
            if self.startup_expired():
                return "Required topics, services or TF are not available"
            return None

        if not node.in_flight():
            return None

        if self.flight_started_at is None:
            self.flight_started_at = now
        if now - self.flight_started_at > node.mission_timeout:
            return "Mission timeout"

        if node.state != FlightState.HOVERING:
            return None
        return self.check_data(now) or self.check_flight(now)

    def check_data(self, now):
        for name in ("status", "odometry", "scan"):
            if now - self.node.received_at[name] > self.node.data_timeout:
                return f"No {name} data"
        if self.node.pose() is None:
            return "No transform from map to base_link"
        return None

    def check_flight(self, now):
        node = self.node
        if not node.status.armed:
            return "Drone disarmed unexpectedly during flight"

        if self.segment_started_at is None:
            if now - self.flight_started_at > node.takeoff_timeout:
                return "Takeoff timeout"
            return None

        if node.nearest_obstacle() < node.critical_distance:
            return "Obstacle is closer than the critical distance"
        if now - self.segment_started_at > node.segment_timeout:
            return "Route segment timeout"
        if (
            self.path_missing_since is not None
            and now - self.path_missing_since > node.path_timeout
        ):
            return "Path to the route point was not found"
        return None
