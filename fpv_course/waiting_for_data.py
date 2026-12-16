from .flight_test.handlers.waiting_for_system import WaitingForSystemHandler


class WaitingForDataHandler(WaitingForSystemHandler):
    def handle(self, node):
        if node.odometry is None or node.scan is None:
            return
        if node.map is None or node.pose() is None:
            return
        super().handle(node)
