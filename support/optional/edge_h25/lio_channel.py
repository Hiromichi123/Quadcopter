"""Private latest-value Point-LIO transport for an isolated SITL pair.

Use a filesystem socket across the bind mount, without writing an inode for
every IMU propagation. A dropped packet does not block other lidar traffic.
The consumer must still check simulation age and correction age on every use.
"""

from collections import deque
import csv
import socket
import threading
import time


class Timeline:
    """Bounded, write-on-close timing trace. Host and container share a kernel clock."""

    def __init__(self, path):
        self.path = path
        self.samples = deque(maxlen=40000)

    def record(self, raw, stamp, result):
        if self.path is not None:
            fields = raw.split(None, 3)
            try:
                sample, correction = float(fields[1]), float(fields[2])
            except (IndexError, ValueError):
                sample = correction = None
            self.samples.append((stamp, sample, correction, result))

    def save(self):
        if self.path is not None:
            with self.path.open("w", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(["monotonic_ns", "sim_t", "correction_t", "status"])
                writer.writerows(self.samples)


class Publisher:
    def __init__(self, path, trace=None):
        self.path = str(path)
        self.trace = Timeline(trace)
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.dropped = self.sent = 0
        self.last = None
        self.longest = 0.0

    def send(self, payload):
        if not 0 < len(payload) <= 1024 or not payload.startswith(b"LIO "):
            raise ValueError("invalid Point-LIO packet")
        stamp = time.monotonic_ns()
        now = stamp * 1e-9
        if self.last is not None:
            self.longest = max(self.longest, now - self.last)
        self.last = now
        try:
            self.sock.sendto(payload, self.path)
        except (FileNotFoundError, ConnectionRefusedError, BlockingIOError):
            self.dropped += 1
            self.trace.record(payload, stamp, "dropped")
        else:
            self.sent += 1
            self.trace.record(payload, stamp, "sent")

    def close(self):
        self.sock.close()
        self.trace.save()


class Latest:
    def __init__(self, path, trace=None):
        self.path = path
        self.trace = Timeline(trace)
        self.stop = threading.Event()
        self.value = None
        self.received = 0
        self.hold_until_ns = 0
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        try:
            self.sock.bind(str(path))
        except Exception:
            self.sock.close()
            raise
        path.chmod(0o600)
        self.sock.settimeout(0.2)
        self.reader = threading.Thread(target=self._consume, daemon=True)
        self.reader.start()

    def _consume(self):
        while not self.stop.is_set():
            try:
                raw = self.sock.recv(1025)
            except socket.timeout:
                continue
            stamp = time.monotonic_ns()
            if stamp < self.hold_until_ns:
                self.trace.record(raw, stamp, "withheld")
                continue
            self.value = raw
            self.received += 1
            self.trace.record(raw, stamp, "received")

    def hold_once(self, kind):
        """Test only. Omit delivery, still recording every datagram that arrived."""
        duration_ms = {"short": 360, "long": 1500}.get(kind)
        if duration_ms is None or self.hold_until_ns or self.value is None:
            raise ValueError("invalid or repeated SITL navigation interruption")
        self.hold_until_ns = time.monotonic_ns() + duration_ms * 1_000_000
        return duration_ms

    def read_text(self):
        data = self.value
        if data is None:
            raise FileNotFoundError("no Point-LIO observations yet")
        if len(data) > 1024 or not data.startswith(b"LIO "):
            raise ValueError("malformed Point-LIO datagram")
        return data.decode("ascii")

    def close(self):
        self.stop.set()
        self.reader.join(1)
        self.sock.close()
        self.path.unlink(missing_ok=True)
        self.trace.save()
