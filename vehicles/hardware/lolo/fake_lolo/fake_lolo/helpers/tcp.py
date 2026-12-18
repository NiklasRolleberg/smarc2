"""TCP server, for devices whose driver connects to them as a client."""

import socket
import threading


class TcpServer:
    """Accept driver connections and send the same data to every client.

    For sensors whose driver connects to the sensor as a TCP client.
    """

    def __init__(self, host: str, port: int, logger=None):
        self.address = (host, port)
        self._logger = logger
        self._clients = []
        self._lock = threading.Lock()
        self._running = True

        self._sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind(self.address)
        self._sock.listen()
        self._sock.settimeout(0.5)

        self._thread = threading.Thread(target=self._accept_loop, daemon=True)
        self._thread.start()

    @property
    def has_clients(self) -> bool:
        with self._lock:
            return bool(self._clients)

    def _accept_loop(self) -> None:
        while self._running:
            try:
                conn, addr = self._sock.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            self._log(f'client connected from {addr[0]}:{addr[1]}')
            with self._lock:
                self._clients.append(conn)

    def send(self, payload: bytes) -> None:
        """Send to all connected clients and drop the ones that went away."""
        with self._lock:
            alive = []
            for conn in self._clients:
                try:
                    conn.sendall(payload)
                    alive.append(conn)
                except OSError:
                    self._log('client disconnected')
                    conn.close()
            self._clients = alive

    def close(self) -> None:
        self._running = False
        self._sock.close()
        self._thread.join(timeout=1.0)
        with self._lock:
            for conn in self._clients:
                conn.close()
            self._clients = []

    def _log(self, text: str) -> None:
        if self._logger is not None:
            self._logger.info(f'[tcp {self.address[0]}:{self.address[1]}] {text}')
