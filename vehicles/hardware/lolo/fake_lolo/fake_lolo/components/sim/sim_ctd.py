"""CTD, SIM mode: smarc_msgs/CTD, as the CTD driver publishes it."""

from lolo_msgs.msg import Topics as LoloTopics
from smarc_msgs.msg import CTD

from fake_lolo.components.base import Component


class SimCtd(Component):
    """Simulated CTD."""

    def __init__(self, node, sim):
        super().__init__(node, sim, 'ctd', rate=1.0)
        self.ctd_pub = node.create_publisher(CTD, LoloTopics.CTD_TOPIC, 10)

    def tick(self) -> None:
        msg = CTD()
        msg.header.stamp = self.now()
        msg.depth = self.sim.get_depth()
        self.ctd_pub.publish(msg)
