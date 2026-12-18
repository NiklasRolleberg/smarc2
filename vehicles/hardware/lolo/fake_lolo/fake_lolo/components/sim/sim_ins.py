"""INS, SIM mode.

Publishes what the INS driver and lolo_dr's nodes publish on the real
vehicle, so nothing downstream can tell the difference:

  INS driver:              sensor_msgs/Imu on INS_IMU_TOPIC.
  ins_map_odom_initializer static TF utm_{zone}_{band} -> utm (identity) and
                           utm -> <robot>/odom, placed at the first INS fix.
  ins_2_odom_complete      nav_msgs/Odometry on smarc/odom (<robot>/odom ->
                           <robot>/base_link), the same TF, and lat/lon, depth,
                           heading, course and speed on the smarc/* topics.

As in lolo_dr, only odom and base_link get the robot name prefix; the utm
frames are shared by all robots. The UTM grid is taken as aligned with the
simulator's ENU axes (no meridian convergence).
"""

import math

from geographic_msgs.msg import GeoPoint
from geometry_msgs.msg import TransformStamped
from lolo_msgs.msg import Topics as LoloTopics
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from smarc_msgs.msg import Topics as SmarcTopics
from std_msgs.msg import Float32
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from tf2_ros.transform_broadcaster import TransformBroadcaster

from smarc_georef_cpp import GeorefUtils

from fake_lolo.components.base import Component


def yaw_to_heading(yaw: float) -> float:
    """ENU yaw [rad] to heading [deg], north = 0, east = 90 (as lolo_dr)."""
    return (90.0 - math.degrees(yaw)) % 360.0


class SimIns(Component):
    """Simulated INS, including lolo_dr's INS to odom conversion."""

    def __init__(self, node, sim):
        super().__init__(node, sim, 'ins', rate=10.0)
        self.odom_frame = self.frame('odom')
        self.base_frame = self.frame('base_link')

        self.imu_pub = node.create_publisher(Imu, LoloTopics.INS_IMU_TOPIC, 10)
        self.odom_pub = node.create_publisher(Odometry, SmarcTopics.ODOM_TOPIC, 10)
        self.lat_lon_pub = node.create_publisher(GeoPoint, SmarcTopics.POS_LATLON_TOPIC, 10)
        self.depth_pub = node.create_publisher(Float32, SmarcTopics.DEPTH_TOPIC, 10)
        self.heading_pub = node.create_publisher(Float32, SmarcTopics.HEADING_TOPIC, 10)
        self.course_pub = node.create_publisher(Float32, SmarcTopics.COURSE_TOPIC, 10)
        self.speed_pub = node.create_publisher(Float32, SmarcTopics.SPEED_TOPIC, 10)
        self.tf_broadcaster = TransformBroadcaster(node)

        # Like ins_map_odom_initializer: odom sits where the vehicle is at the first fix.
        start = sim.get_state()
        self.start = (start.x, start.y, start.z)
        self.static_broadcaster = StaticTransformBroadcaster(node)
        self.static_broadcaster.sendTransform(self.utm_transforms(start.z))

    def utm_transforms(self, start_z: float) -> list:
        """utm_{zone}_{band} -> utm and utm -> <robot>/odom."""
        lat, lon = self.sim.get_lat_lon()
        # With no target frame this gives the point in utm_{zone}_{band}, named after the
        # zone and band of the position (or of a utm frame already on tf).
        with GeorefUtils(node=self.node) as georef:
            utm_point = georef.geopoint_to_point_stamped(
                GeoPoint(latitude=lat, longitude=lon, altitude=start_z))
        easting, northing = utm_point.point.x, utm_point.point.y
        stamp = self.now()

        base = TransformStamped()
        base.header.stamp = stamp
        base.header.frame_id = utm_point.header.frame_id
        base.child_frame_id = 'utm'
        base.transform.rotation.w = 1.0

        odom = TransformStamped()
        odom.header.stamp = stamp
        odom.header.frame_id = 'utm'
        odom.child_frame_id = self.odom_frame
        odom.transform.translation.x = easting
        odom.transform.translation.y = northing
        odom.transform.translation.z = start_z
        odom.transform.rotation.w = 1.0

        self.logger.info(
            f'[ins] {base.header.frame_id} -> utm -> {self.odom_frame} '
            f'at UTM ({easting:.2f}, {northing:.2f})')
        return [base, odom]

    def tick(self) -> None:
        stamp = self.now()
        state = self.sim.get_state()
        qx, qy, qz, qw = self.sim.get_quaternion()
        vx_body, vy_body, vz_body = self.sim.get_body_velocity()

        # INS driver IMU output.
        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = self.base_frame
        imu.orientation.x, imu.orientation.y = qx, qy
        imu.orientation.z, imu.orientation.w = qz, qw
        imu.angular_velocity.x = state.wx
        imu.angular_velocity.y = state.wy
        imu.angular_velocity.z = state.wz
        self.imu_pub.publish(imu)

        # Odometry in <robot>/odom: pose relative to the start, twist in the body frame.
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        pose = odom.pose.pose
        pose.position.x = state.x - self.start[0]
        pose.position.y = state.y - self.start[1]
        pose.position.z = state.z - self.start[2]
        pose.orientation = imu.orientation
        odom.twist.twist.linear.x = vx_body
        odom.twist.twist.linear.y = vy_body
        odom.twist.twist.linear.z = vz_body
        odom.twist.twist.angular = imu.angular_velocity
        self.odom_pub.publish(odom)

        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = self.odom_frame
        tf.child_frame_id = self.base_frame
        tf.transform.translation.x = pose.position.x
        tf.transform.translation.y = pose.position.y
        tf.transform.translation.z = pose.position.z
        tf.transform.rotation = pose.orientation
        self.tf_broadcaster.sendTransform(tf)

        # smarc/* topics, computed the same way as ins_2_odom_complete.
        lat, lon = self.sim.get_lat_lon()
        self.lat_lon_pub.publish(GeoPoint(latitude=lat, longitude=lon, altitude=state.z))
        self.depth_pub.publish(Float32(data=-state.z))
        self.heading_pub.publish(Float32(data=yaw_to_heading(state.yaw)))
        course_yaw = state.yaw + math.atan2(vy_body, vx_body)
        self.course_pub.publish(Float32(data=yaw_to_heading(course_yaw)))
        self.speed_pub.publish(Float32(data=math.hypot(vx_body, vy_body)))
