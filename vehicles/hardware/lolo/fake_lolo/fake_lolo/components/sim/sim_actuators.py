"""Actuators, SIM mode.

Takes the setpoints the captain forwards on hardware/* and gives them to the
simulator, and publishes where each actuator is as std_msgs/Float32 on its
*_FB topic.
"""

from lolo_msgs.msg import Topics as LoloTopics
from std_msgs.msg import Float32

from fake_lolo.components.base import Component


class SimActuators(Component):
    """All control surfaces and thrusters."""

    def __init__(self, node, sim):
        super().__init__(node, sim, 'actuators', rate=10.0)

        # (setpoint topic, feedback topic, simulator setter, simulator getter)
        actuators = [
            (LoloTopics.HARDWARE_RUDDER_CMD, LoloTopics.RUDDER_FB,
             sim.set_rudder, sim.get_rudder),
            (LoloTopics.HARDWARE_ELEVATOR_CMD, LoloTopics.ELEVATOR_FB,
             sim.set_elevator, sim.get_elevator),
            (LoloTopics.HARDWARE_ELEVON_PORT_CMD, LoloTopics.ELEVON_PORT_FB,
             sim.set_elevon_port, sim.get_elevon_port),
            (LoloTopics.HARDWARE_ELEVON_STBD_CMD, LoloTopics.ELEVON_STBD_FB,
             sim.set_elevon_stbd, sim.get_elevon_stbd),
            (LoloTopics.HARDWARE_THRUSTER_PORT_CMD, LoloTopics.THRUSTER_PORT_FB,
             sim.set_thruster_port, sim.get_thruster_port),
            (LoloTopics.HARDWARE_THRUSTER_STBD_CMD, LoloTopics.THRUSTER_STBD_FB,
             sim.set_thruster_stbd, sim.get_thruster_stbd),
            (LoloTopics.HARDWARE_VERTICAL_THRUSTER_BACK_PORT_CMD,
             LoloTopics.VERTICAL_THRUSTER_BACK_PORT_FB,
             sim.set_vertical_thruster_back_port, sim.get_vertical_thruster_back_port),
            (LoloTopics.HARDWARE_VERTICAL_THRUSTER_BACK_STBD_CMD,
             LoloTopics.VERTICAL_THRUSTER_BACK_STBD_FB,
             sim.set_vertical_thruster_back_stbd, sim.get_vertical_thruster_back_stbd),
            (LoloTopics.HARDWARE_VERTICAL_THRUSTER_FRONT_PORT_CMD,
             LoloTopics.VERTICAL_THRUSTER_FRONT_PORT_FB,
             sim.set_vertical_thruster_front_port, sim.get_vertical_thruster_front_port),
            (LoloTopics.HARDWARE_VERTICAL_THRUSTER_FRONT_STBD_CMD,
             LoloTopics.VERTICAL_THRUSTER_FRONT_STBD_FB,
             sim.set_vertical_thruster_front_stbd, sim.get_vertical_thruster_front_stbd),
        ]

        self.feedback = []
        for cmd_topic, fb_topic, setter, getter in actuators:
            node.create_subscription(
                Float32, cmd_topic, lambda msg, set_=setter: set_(msg.data), 10)
            self.feedback.append((node.create_publisher(Float32, fb_topic, 10), getter))

    def tick(self) -> None:
        for pub, getter in self.feedback:
            pub.publish(Float32(data=float(getter())))
