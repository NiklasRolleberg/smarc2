"""MBES, HARDWARE mode: TCP server the MBES driver connects to.

PLACEHOLDER: the MBES protocol is not implemented, nothing is sent.
"""

from fake_lolo.components.base import Component
from fake_lolo.helpers.tcp import TcpServer


class HardwareMbes(Component):
    """Simulated MBES."""

    def __init__(self, node, sim):
        super().__init__(node, sim, 'mbes', rate=10.0)
        host = self.declare('tcp_host', '0.0.0.0')
        port = self.declare('tcp_port', 2210)
        self.server = TcpServer(host, port, self.logger)
        self.logger.info(f'[mbes] waiting for the driver on TCP {host}:{port}')
        self.logger.warning('[mbes] MBES protocol not implemented, nothing is sent')

    def encode(self) -> bytes:
        """One MBES ping, as the MBES driver parses it."""
        # TODO: implement the MBES output protocol.
        return b''

    def tick(self) -> None:
        if not self.server.has_clients:
            return
        payload = self.encode()
        if payload:
            self.server.send(payload)

    def close(self) -> None:
        self.server.close()
