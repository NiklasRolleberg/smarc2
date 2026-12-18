"""GPS, SIM mode: sensor_msgs/NavSatFix, as the GPS driver publishes it.

The antenna only gets a fix at the surface. Deeper than gps.max_fix_depth
the message still goes out, but with STATUS_NO_FIX and NaN position, as the
NavSatFix definition asks for.
"""

import math

from lolo_msgs.msg import Topics as LoloTopics
from sensor_msgs.msg import NavSatFix, NavSatStatus

from fake_lolo.components.base import Component


class SimGps(Component):
    """Simulated GPS."""

    def __init__(self, node, sim):
        super().__init__(node, sim, 'gps', rate=1.0)
        self.frame_id = self.frame(self.declare('frame', 'gps_link'))
        # Deepest depth [m] at which the antenna is still out of the water.
        self.max_fix_depth = self.declare('max_fix_depth', 0.3)
        self.fix_pub = node.create_publisher(NavSatFix, LoloTopics.GPS_TOPIC, 10)

    def tick(self) -> None:
        msg = NavSatFix()
        msg.header.stamp = self.now()
        msg.header.frame_id = self.frame_id
        msg.status.service = NavSatStatus.SERVICE_GPS

        if self.sim.get_depth() > self.max_fix_depth:
            msg.status.status = NavSatStatus.STATUS_NO_FIX
            msg.latitude = msg.longitude = msg.altitude = math.nan
            msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
        else:
            msg.status.status = NavSatStatus.STATUS_FIX
            msg.latitude, msg.longitude = self.sim.get_lat_lon()
            msg.altitude = -self.sim.get_depth()
        self.fix_pub.publish(msg)
