"""UDP sender and receiver, for devices that talk to their driver over UDP."""

import socket


class UdpSender:
    """Send datagrams to one fixed address."""

    def __init__(self, host: str, port: int):
        self.address = (host, port)
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def send(self, payload: bytes) -> None:
        self._sock.sendto(payload, self.address)

    def close(self) -> None:
        self._sock.close()


class UdpReceiver:
    """Listen on one address; receive() returns what arrived since the last call."""

    def __init__(self, host: str, port: int):
        self.address = (host, port)
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind(self.address)
        self._sock.setblocking(False)

    def receive(self) -> list:
        """All datagrams waiting, oldest first, without blocking."""
        payloads = []
        while True:
            try:
                payloads.append(self._sock.recv(65535))
            except BlockingIOError:
                return payloads

    def close(self) -> None:
        self._sock.close()
