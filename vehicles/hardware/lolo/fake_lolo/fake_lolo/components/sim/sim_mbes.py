"""MBES, SIM mode: sensor_msgs/PointCloud2 bathymetry.

Each ping is a straight line of points across track, at a distance equal to
the altitude straight below the sensor, i.e. a flat seafloor. Vehicle roll
and pitch are ignored.
"""

import math

from lolo_msgs.msg import Topics as LoloTopics
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header

from fake_lolo.components.base import Component


class SimMbes(Component):
    """Simulated MBES."""

    def __init__(self, node, sim):
        super().__init__(node, sim, 'mbes', rate=10.0)
        self.frame_id = self.frame(self.declare('frame', 'mbes_link'))
        self.num_beams = self.declare('num_beams', 64)
        # Full opening angle of the swath [deg].
        self.swath_angle = self.declare('swath_angle', 120.0)
        self.points_pub = node.create_publisher(
            PointCloud2, LoloTopics.MBES_BATHY_POINTCLOUD_TOPIC, 10)

    def tick(self) -> None:
        altitude = self.sim.get_altitude()
        half_width = altitude * math.tan(math.radians(self.swath_angle / 2.0))

        # Line across track (y, left positive) on the seafloor below (z = -altitude).
        n = max(self.num_beams, 2)
        points = [
            (0.0, half_width - 2.0 * half_width * i / (n - 1), -altitude)
            for i in range(n)
        ]

        header = Header(stamp=self.now(), frame_id=self.frame_id)
        self.points_pub.publish(point_cloud2.create_cloud_xyz32(header, points))
