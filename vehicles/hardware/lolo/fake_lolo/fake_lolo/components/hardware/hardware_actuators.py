"""Actuators, HARDWARE mode.

Talks only to the lolo_interface node, over UDP, the way the real actuator
hardware does: it receives the setpoints from lolo_interface and sends the
feedback back. lolo_interface does the ROS side (hardware/* in, *_FB out).

PLACEHOLDER: the lolo_interface protocol is not implemented. decode() finds
no setpoints and encode() sends nothing.
"""

from fake_lolo.components.base import Component
from fake_lolo.helpers.udp import UdpReceiver, UdpSender


class HardwareActuators(Component):
    """All control surfaces and thrusters."""

    def __init__(self, node, sim):
        super().__init__(node, sim, 'actuators', rate=10.0)
        listen_host = self.declare('listen_host', '0.0.0.0')
        listen_port = self.declare('listen_port', 8121)
        send_host = self.declare('udp_host', '127.0.0.1')
        send_port = self.declare('udp_port', 8120)

        # Simulator setter for each actuator name decode() may return.
        self.setters = {
            'rudder': sim.set_rudder,
            'elevator': sim.set_elevator,
            'elevon_port': sim.set_elevon_port,
            'elevon_stbd': sim.set_elevon_stbd,
            'thruster_port': sim.set_thruster_port,
            'thruster_stbd': sim.set_thruster_stbd,
            'vertical_thruster_back_port': sim.set_vertical_thruster_back_port,
            'vertical_thruster_back_stbd': sim.set_vertical_thruster_back_stbd,
            'vertical_thruster_front_port': sim.set_vertical_thruster_front_port,
            'vertical_thruster_front_stbd': sim.set_vertical_thruster_front_stbd,
        }

        self.receiver = UdpReceiver(listen_host, listen_port)
        self.sender = UdpSender(send_host, send_port)
        self.logger.info(
            f'[actuators] setpoints from lolo_interface on UDP {listen_host}:{listen_port}, '
            f'feedback to {send_host}:{send_port}')
        self.logger.warning('[actuators] lolo_interface protocol not implemented')

    def decode(self, payload: bytes) -> dict:
        """Setpoints in one datagram from lolo_interface, as {actuator name: value}."""
        # TODO: implement the lolo_interface setpoint protocol.
        return {}

    def encode(self) -> bytes:
        """One feedback datagram for lolo_interface."""
        # TODO: implement the lolo_interface feedback protocol.
        return b''

    def tick(self) -> None:
        for payload in self.receiver.receive():
            for name, value in self.decode(payload).items():
                self.setters[name](float(value))

        feedback = self.encode()
        if feedback:
            self.sender.send(feedback)

    def close(self) -> None:
        self.receiver.close()
        self.sender.close()
