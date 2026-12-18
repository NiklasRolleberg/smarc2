"""Dissolved oxygen sensor, HARDWARE mode.

The sensor is on a serial port on lolo and is polled by its driver. We do
not emulate the port: each request on DO_RAW_REQUEST_TOPIC is answered with
the raw line as std_msgs/String on DO_RAW_TOPIC.

PLACEHOLDER: the raw line is not a real sensor sentence yet.
"""

from lolo_msgs.msg import Topics as LoloTopics
from std_msgs.msg import String

from fake_lolo.components.base import Component


class HardwareDo(Component):
    """Simulated dissolved oxygen sensor."""

    def __init__(self, node, sim):
        # Rate 0: no timer, it only answers requests.
        super().__init__(node, sim, 'do', rate=0.0)
        self.raw_pub = node.create_publisher(String, LoloTopics.DO_RAW_TOPIC, 10)
        node.create_subscription(String, LoloTopics.DO_RAW_REQUEST_TOPIC, self.on_request, 10)

    def format_raw(self) -> str:
        """Raw line the sensor writes to its serial port."""
        # TODO: real sentence format.
        return 'PLACEHOLDER do'

    def on_request(self, msg: String) -> None:
        self.raw_pub.publish(String(data=self.format_raw()))
