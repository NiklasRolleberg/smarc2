"""Fluorescence sensor, HARDWARE mode.

The sensor is on a serial port on lolo. We do not emulate the port: the raw
line it would write is published as std_msgs/String on FLUORESCENCE_RAW_TOPIC, and the
driver parses it from there.

PLACEHOLDER: the raw line is not a real sensor sentence yet.
"""

from lolo_msgs.msg import Topics as LoloTopics
from std_msgs.msg import String

from fake_lolo.components.base import Component


class HardwareFluorescence(Component):
    """Simulated Fluorescence sensor."""

    def __init__(self, node, sim):
        super().__init__(node, sim, 'fluorescence', rate=1.0)
        self.raw_pub = node.create_publisher(String, LoloTopics.FLUORESCENCE_RAW_TOPIC, 10)

    def format_raw(self) -> str:
        """Raw line the sensor writes to its serial port."""
        # TODO: real sentence format.
        return 'PLACEHOLDER fluorescence'

    def tick(self) -> None:
        self.raw_pub.publish(String(data=self.format_raw()))
