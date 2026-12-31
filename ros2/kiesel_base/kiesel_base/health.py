# What works and what does not, on /diagnostics: the ROS standard for it. The ZED and Nav2 report there too, the web page shows the list, and
# Foxglove has a panel for it. Used by base_node and scan_node.
import time
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus

AGAIN = 1.0                                     # s, an unchanged state is repeated that often; silence means that the program is gone


class Health:
    def __init__(self, node):
        self.clock, self.told, self.at = node.get_clock(), None, 0.0
        self.pub = node.create_publisher(DiagnosticArray, "/diagnostics", 10)

    def tell(self, **parts):
        """part = what is wrong with it, "" = it works. Call it as often as you like: it sends every change at once, else once per second."""
        now = time.monotonic()
        if parts != self.told or now - self.at > AGAIN:
            self.told, self.at = parts, now
            msg = DiagnosticArray()
            msg.header.stamp = self.clock.now().to_msg()
            msg.status = [DiagnosticStatus(name="kiesel: " + part, hardware_id="kiesel", message=wrong or "OK",
                                           level=DiagnosticStatus.ERROR if wrong else DiagnosticStatus.OK) for part, wrong in parts.items()]
            self.pub.publish(msg)
