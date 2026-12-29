"""Private PX4 SITL Offboard endpoint. Gazebo provides read-only ground truth."""
import math
import os
from pathlib import Path
import socket
import threading
import time

import cv2
import px4_mavlink as mav


class StaleGazeboPose(RuntimeError):
    """A finite simulator pose has expired. Never command from this sample."""


class GazeboVehicle:
    def __init__(self, directory, *, start_xy=(4.5, .5)):
        self.directory = Path(directory)
        source = os.environ.get('QUAD_GAZEBO_CAMERA', 'native')
        self.camera_path = self.directory / {'native':'down.ppm', 'enhanced':'enhanced.ppm'}[source]
        instance = int(os.environ['QUAD_SITL_INSTANCE'])
        if instance not in range(2, 10) or not (self.directory/'px4-ready').is_file():
            raise RuntimeError('Expected a managed PX4 SITL instance')
        self.target = instance + 1
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('127.0.0.1', 19601+2*instance))
        self.sock.connect(('127.0.0.1', 19600+2*instance))
        self.sock.setblocking(False)
        self.link = mav.MAVLink(self, srcSystem=245, srcComponent=190)
        self.link.robust_parsing = True
        self.stop = threading.Event()
        self.command = None
        self.stream = False
        self.setpoint = (0, 0, 0, 0, 0)
        self.beat = self.extended = 0
        self.armed = self.on_ground = False
        self.mode = self.submode = 0
        self.error = ''
        self.ground = None
        self.thread = threading.Thread(target=self._pump, daemon=True)
        self.thread.start()
        try:
            self._wait(lambda: self.beat and self.extended, 5, 'PX4 telemetry')
            self.read()
            if start_xy!=(4.5,.5):
                self._wait(lambda: self._settled_at(start_xy),3,'ground contact')
            if not self.landed or math.dist(self.xyz[:2], start_xy) > .12:
                raise RuntimeError('Reset Gazebo to the selected field starting position')
        except BaseException:
            self.close()
            raise

    def _settled_at(self, start_xy):
        self.read()
        return self.landed and math.dist(self.xyz[:2], start_xy)<=.12

    def write(self, data):
        return self.sock.send(data)

    def _pump(self):
        # Only this thread owns the MAVLink encoder and its packet sequence.
        heartbeat = retry = 0
        last = None
        try:
            while not self.stop.is_set():
                now = time.monotonic()
                while True:
                    try:
                        packet = self.sock.recv(65535)
                    except BlockingIOError:
                        break
                    for msg in self.link.parse_buffer(packet) or ():
                        if msg.get_srcSystem() != self.target or msg.get_srcComponent() != 1:
                            continue
                        if msg.get_type() == 'HEARTBEAT' and msg.autopilot == mav.MAV_AUTOPILOT_PX4:
                            self.armed = bool(msg.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)
                            self.mode = (msg.custom_mode >> 16) & 255
                            self.submode = msg.custom_mode >> 24
                            self.beat = now
                        elif msg.get_type() == 'EXTENDED_SYS_STATE':
                            self.on_ground = msg.landed_state == mav.MAV_LANDED_STATE_ON_GROUND
                            self.extended = now
                        elif msg.get_type() == 'STATUSTEXT':
                            print('PX4:', msg.text, flush=True)
                if now >= heartbeat:
                    self.link.heartbeat_send(mav.MAV_TYPE_GCS,mav.MAV_AUTOPILOT_INVALID,0,0,mav.MAV_STATE_ACTIVE)
                    heartbeat = now+1
                if self.stream:
                    stamp,x,y,z,rate = self.setpoint
                    if now-stamp > .42:
                        x = y = z = rate = 0.
                    # ENU -> NED. Only velocity and yaw rate are controlled.
                    self.link.set_position_target_local_ned_send(int(now*1000)&0xffffffff,
                        self.target,1,mav.MAV_FRAME_LOCAL_NED,0x5c7,0,0,0,y,x,-z,0,0,0,0,-rate)
                request = self.command
                if request and (request != last or now >= retry):
                    cmd,a,b,c = request
                    self.link.command_long_send(self.target,1,cmd,0,a,b,c,0,0,0,0)
                    retry = now+.6
                last = request
                self.stop.wait(.04)
        except Exception as exc:
            self.error = str(exc) or type(exc).__name__

    def _wait(self, test, timeout, label, command=None):
        end = time.monotonic()+timeout
        self.command = command
        try:
            while not test():
                if self.error or time.monotonic() >= end:
                    raise RuntimeError(f'{label}: {self.error or "PX4 timeout"}')
                time.sleep(.04)
        finally:
            self.command = None

    def read(self):
        sample = (self.directory/'pose').read_text().split()
        stamp,sim,x,y,z,self.yaw,vx,vy,vz,self.roll,self.pitch = map(float,sample)
        now = time.monotonic()
        if not all(map(math.isfinite, map(float,sample))):
            raise RuntimeError('Invalid Gazebo pose')
        if abs(now-stamp) > .3:
            raise StaleGazeboPose(f'Gazebo pose age {now-stamp:.3f}s exceeds 0.3s')
        if self.error or now-self.beat > 3 or now-self.extended > 3:
            raise RuntimeError(self.error or 'PX4 telemetry lost')
        if self.ground is None:
            if not 0 <= z <= .13:
                raise RuntimeError('Iris is not at ground level')
            self.ground = z
        self.received_ns = int(stamp*1e9)
        self.timestamp = int(sim*1e9)
        self.xyz = (x,y,z-self.ground)
        self.vel = (vx,vy,vz)
        self.landed = self.on_ground and not self.armed and math.hypot(*self.vel)<.045

    def image(self):
        path = self.camera_path
        if not 0 <= time.time()-path.stat().st_mtime <= (.5 if path.name == 'enhanced.ppm' else 1):
            raise RuntimeError('Stale Gazebo camera')
        return cv2.rotate(cv2.imread(str(path)), cv2.ROTATE_180)

    def velocity(self, vx, vy, vz, rate):
        if not self.stream or not self.armed or self.mode != 6:
            raise RuntimeError('PX4 Offboard control lost')
        self.setpoint = (time.monotonic(),vx,vy,vz,rate)

    def takeoff(self):
        self.read()
        if not self.landed:
            raise RuntimeError('PX4 must be disarmed on the ground')
        if not self.stream:
            self.stream = True
            time.sleep(1.3)
        self._wait(lambda: self.mode == 6, 6, 'Offboard',
                   (mav.MAV_CMD_DO_SET_MODE,mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,6,0))
        self.read()
        self._wait(lambda: self.armed, 6, 'Arm SITL',
                   (mav.MAV_CMD_COMPONENT_ARM_DISARM,1,0,0))
        self.velocity(0,0,.38,0)

    def brake(self):
        self.setpoint = (0,0,0,0,0)

    def land(self, timeout):
        self.brake()
        try:
            self._wait(lambda: not self.armed or (self.mode,self.submode)==(4,6),
                       min(5,timeout), 'Auto Land',
                       (mav.MAV_CMD_DO_SET_MODE,mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,4,6))
        finally:
            self.stream = False

    def release(self):
        self.read()
        if not self.landed:
            raise RuntimeError('PX4 landing and automatic disarm not confirmed')

    def close(self):
        self.stop.set()
        self.thread.join(2)
        self.sock.close()
