"""Read the local Gazebo plugin's packets.hpp stream without enabling PX4 EV."""

import math
import socket
import struct
import threading
import time

HEADER = struct.Struct("<Q6fII")
POINTS = 20_000
SIGNATURE = 0x4D494434


class LocalStream:
    """One private Unix socket per world. Retain only the latest complete samples."""

    def __init__(self, directory):
        self.path = str(directory / "mid360.sock")
        self.imu = self.scan = self.connection = None
        self.error = ""
        self.closed = threading.Event()
        self.listener = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.listener.bind(self.path)
        self.listener.listen(1)
        self.listener.settimeout(.3)
        self.thread = threading.Thread(target=self.receive, daemon=True)
        self.thread.start()

    def close(self):
        self.closed.set()
        self.listener.close()
        if self.connection:
            try:
                self.connection.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
        self.thread.join(timeout=1)

    def receive(self):
        try:
            while not self.closed.is_set():
                try:
                    self.connection, _ = self.listener.accept()
                    break
                except socket.timeout:
                    continue
            else:
                return
            with self.connection, self.connection.makefile("rb") as source:
                while not self.closed.is_set():
                    header = source.read(HEADER.size)
                    if len(header) != HEADER.size:
                        raise ValueError("传感器连接已断开")
                    stamp, *sample, count, magic = HEADER.unpack(header)
                    if magic != SIGNATURE or count not in (0, POINTS) or not all(map(math.isfinite, sample)):
                        raise ValueError("传感器数据格式错误")
                    self.imu = (time.monotonic(), stamp, sample)
                    if count:
                        cloud = source.read(count * 12)
                        if len(cloud) != count * 12:
                            raise ValueError("点云传输中断")
                        self.scan = (time.monotonic(), stamp, cloud)
        except (OSError, ValueError) as error:
            if not self.closed.is_set():
                self.error = str(error)

    def status(self):
        imu, scan = self.imu, self.scan
        now = time.monotonic()
        state = dict(error=self.error, fresh=bool(not self.error and imu and scan
                                                 and now - min(imu[0], scan[0]) < 1.5))
        if imu:
            state.update(time_ns=imu[1], acc_g=imu[2][:3], gyro_rad_s=imu[2][3:])
        if scan:
            state.update(scan_ns=scan[1], points=POINTS)
        return state

    def pcd(self):
        scan = self.scan
        if not scan:
            raise ValueError("尚未收到完整点云")
        _, stamp, cloud = scan
        header = (f"# MID-360 sensor frame, scan end {stamp} ns, zero = no return\n"
                  "VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
                  f"WIDTH {POINTS}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
                  f"POINTS {POINTS}\nDATA binary\n")
        return header.encode("ascii") + cloud
