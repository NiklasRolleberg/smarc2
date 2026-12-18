"""INS, HARDWARE mode: UDP datagrams to the INS driver.

PLACEHOLDER: the INS protocol is not implemented, nothing is sent.
"""

from fake_lolo.components.base import Component
from fake_lolo.helpers.udp import UdpSender


class HardwareIns(Component):
    """Simulated INS."""

    def __init__(self, node, sim):
        super().__init__(node, sim, 'ins', rate=50.0)
        host = self.declare('udp_host', '127.0.0.1')
        port = self.declare('udp_port', 8110)
        self.udp = UdpSender(host, port)
        self.logger.info(f'[ins] sending UDP to {host}:{port}')
        self.logger.warning('[ins] INS protocol not implemented, nothing is sent')

    def encode(self) -> bytes:
        """One INS output frame, as the INS driver parses it."""
        # TODO: implement the INS output protocol.
        return b''

    def tick(self) -> None:
        payload = self.encode()
        if payload:
            self.udp.send(payload)

    def close(self) -> None:
        self.udp.close()
