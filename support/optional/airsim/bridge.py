"""ROS 2 Action adapter for the isolated NUEDC 2025 simulators."""
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

if not os.environ.get("QUAD_GAZEBO_DIR"):
    import cosysairsim as air
from quad_flight import FlightSystem
import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from messages.msg import MissionStatus
from messages.action import GoToTarget, HoldPosition, Land, Takeoff, TrackVelocity
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.task import Future
from sensor_msgs.msg import Image

ROOT = Path('/artifacts/flight')
VEHICLE = 'QuadTest'
ACTIONS = {Takeoff:'takeoff', GoToTarget:'go_to_target', TrackVelocity:'track_velocity',
           HoldPosition:'hold_position', Land:'land'}


def cell(x, y):
    if .25 <= x < 4.75 and .25 <= y < 3.75:
        return f'A{math.floor((x-.25)*2)+1}B{math.floor((y-.25)*2)+1}'
    return 'outside'


def allowed(x, y):
    return (.25 <= x <= 4.75 and .25 <= y <= 3.75 and
            not (1.25 <= x <= 2.75 and 1.25 <= y <= 1.75))


class Bridge(Node):
    def __init__(self, agent=False):
        super().__init__('simpleflight', namespace='/quad_sim')
        self.agent = agent
        self.system = FlightSystem(kp=.85, kd=.55, horizontal=.30, vertical=.38,
                                   yaw_gain=1.3, angular=.65)
        self.anchor = None
        directory = os.environ.get('QUAD_GAZEBO_DIR')
        if directory:
            from gazebo_vehicle import GazeboVehicle
            self.gazebo = GazeboVehicle(directory)
        else:
            self.gazebo = None
            self.connect_airsim()
        self.run_id = os.environ.get('QUAD_GAZEBO_RUN', str(time.time_ns()))
        if len(self.run_id) != 19 or not self.run_id.isdecimal():
            raise ValueError('Invalid run identifier')
        self.path = ROOT/self.run_id
        self.path.mkdir()
        if self.gazebo:
            (self.path/'meta.json').write_text(json.dumps({'source':'Gazebo · Agent' if agent else 'Gazebo · JSON'}))
        self.log = (self.path/'trace.jsonl').open('w', buffering=1)
        self.start = time.monotonic()
        self.count = 0
        self.control = self.busy = False
        self.phase = "ready"
        self.pending = None
        self.step = ''
        self.last_image = 0
        self.cv = CvBridge()
        self.images = self.create_publisher(Image,'down',2)
        self.poses = self.create_publisher(PoseStamped,'navigation_pose',5)
        self.status = ''
        self.create_subscription(MissionStatus,'mission_status',self.on_status,64)
        self.group = ReentrantCallbackGroup()
        self.actions = [ActionServer(self,t,name,self.execute,goal_callback=self.accept,
                                     cancel_callback=lambda _: CancelResponse.ACCEPT,
                                     callback_group=self.group) for t,name in ACTIONS.items()]

    def connect_airsim(self):
        c = self.c = air.MultirotorClient(ip='127.0.0.1', port=41452, timeout_value=4)
        settings = json.loads(c.getSettingsString())
        v = settings['Vehicles'][VEHICLE]
        if (settings['SimMode'] != 'Multirotor' or v['VehicleType'] != 'SimpleFlight'
                or (v['X'],v['Y']) != (4.5,-.5) or c.listVehicles() != [VEHICLE]
                or c.isApiControlEnabled(VEHICLE) or c.getMultirotorState(VEHICLE).landed_state != 0):
            raise RuntimeError('Expected an idle A9B1 QuadTest in the grid simulator')
        self.ground = c.simGetGroundTruthKinematics(VEHICLE).position.z_val
        self.contact = c.simGetCollisionInfo(VEHICLE)

    def on_status(self, event):
        self.status = event.code
        if event.code == 'STEP_STARTED':
            self.step = event.step_id
            self.phase = event.message

    def accept(self, goal):
        if self.busy or isinstance(goal, Takeoff.Goal) == self.control:
            return GoalResponse.REJECT
        self.busy = True
        return GoalResponse.ACCEPT

    def read_airsim(self):
        k = self.c.simGetGroundTruthKinematics(VEHICLE)
        self.received_ns = time.monotonic_ns()
        p, vel = k.position, k.linear_velocity
        self.xyz = (4.5+p.x_val, .5-p.y_val, self.ground-p.z_val)
        self.vel = (vel.x_val,-vel.y_val,-vel.z_val)
        self.roll, pitch, yaw = air.quaternion_to_euler_angles(k.orientation)
        self.pitch, self.yaw = -pitch, -yaw
        self.state = self.c.getMultirotorState(VEHICLE)
        self.hit = self.c.simGetCollisionInfo(VEHICLE)
        self.landed = self.state.landed_state == 0
        self.timestamp = self.state.timestamp

    def collision(self):
        return bool(not self.gazebo and self.hit.has_collided)

    def read(self):
        if self.gazebo:
            vehicle = self.gazebo
            vehicle.read()
            self.xyz, self.vel, self.yaw = vehicle.xyz, vehicle.vel, vehicle.yaw
            self.roll, self.pitch = vehicle.roll, vehicle.pitch
            self.received_ns = vehicle.received_ns
            self.landed, self.timestamp = vehicle.landed, vehicle.timestamp
        else:
            self.read_airsim()
        self.pose = msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'startup_navigation'
        msg.pose.position.x,msg.pose.position.y,msg.pose.position.z = self.xyz
        cr, sr = math.cos(self.roll/2), math.sin(self.roll/2)
        cp, sp = math.cos(self.pitch/2), math.sin(self.pitch/2)
        cy, sy = math.cos(self.yaw/2), math.sin(self.yaw/2)
        q = msg.pose.orientation
        q.x, q.y = sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy
        q.z, q.w = cr*cp*sy-sr*sp*cy, cr*cp*cy+sr*sp*sy
        self.poses.publish(msg)

    def record(self, phase, force=False):
        if not force and time.monotonic()-self.last_image < .22:
            return
        self.last_image = time.monotonic()
        if self.gazebo:
            img = self.gazebo.image()
        else:
            raw = self.c.simGetImage('down',air.ImageType.Scene,VEHICLE)
            img = cv2.imdecode(np.frombuffer(bytes(raw),np.uint8),cv2.IMREAD_COLOR)
        # Fixed survey camera is aligned with map +Y at zero yaw. Servo expects +X forward.
        msg = self.cv.cv2_to_imgmsg(cv2.rotate(img,cv2.ROTATE_90_COUNTERCLOCKWISE),'bgr8')
        msg.header.stamp = self.pose.header.stamp
        msg.header.frame_id = 'quad_down'
        stamp = str(msg.header.stamp.sec*10**9+msg.header.stamp.nanosec)
        if self.agent:
            if not cv2.imwrite(str(self.path/(stamp+'.png')),cv2.rotate(img,cv2.ROTATE_90_COUNTERCLOCKWISE)):
                raise RuntimeError('Cannot save inspection image')
        self.images.publish(msg)
        x,y,z = self.xyz
        item = dict(run=self.run_id,ros_stamp_ns=stamp, i=self.count, phase=phase, step=self.step,status=self.status,
                    t=round(time.monotonic()-self.start,3), stamp=str(self.timestamp),
                    x=x,y=y,h=z,cell=cell(x,y),yaw=self.yaw,roll=self.roll,pitch=self.pitch,vz=self.vel[2],
                    speed=math.hypot(*self.vel[:2]),
                    drift=math.hypot(x-4.5,y-.5),landed=self.landed,
                    collision=self.collision() and z>.15)
        if self.gazebo:
            item['ground_z'] = self.gazebo.ground
        if not cv2.imwrite(str(self.path/f'{self.count}.jpg'),img,[1,82]):
            raise RuntimeError('Could not save camera sample')
        line = json.dumps(item)
        self.log.write(line+'\n')
        (ROOT/'next').write_text(line)
        (ROOT/'next').replace(ROOT/'current.json')
        self.count += 1

    def hold_between_steps(self):
        if not (self.control and self.anchor and not self.busy):
            return
        x,y,z,yaw = self.anchor
        px,py,h = self.xyz
        if not allowed(px,py) or math.dist((x,y,z),self.xyz)>.35 or self.collision() and h>.16:
            raise RuntimeError("Position hold lost between decisions")
        self.control_tick()

    def control_tick(self):
        done, stable, command = self.system.tick((*self.xyz, self.yaw), self.vel,
                                                  self.received_ns, time.monotonic_ns())
        self.velocity(*command)
        return done, stable

    def velocity(self, vx, vy, vz, rate):
        if self.gazebo:
            return self.gazebo.velocity(vx, vy, vz, rate)
        self.c.moveByVelocityAsync(vx,-vy,-vz,.42,yaw_mode=air.YawMode(True,-math.degrees(rate)),
                                   vehicle_name=VEHICLE)

    async def execute(self, handle):
        g = handle.request
        kind = next(k for k in ACTIONS if isinstance(g,k.Goal))
        result = kind.Result()
        self.step = g.task_id
        start = time.monotonic()
        try:
            self.read()
            x,y,z = self.xyz
            yaw = self.yaw
            self.phase = ACTIONS[kind]
            self.anchor = None
            stable = 0.
            start_ns = time.monotonic_ns()
            if kind == Takeoff:
                if not .6 <= g.target_altitude <= 2.1:
                    raise ValueError('Altitude outside simulation envelope')
                z = g.target_altitude
                self.ground_since = None
                if self.gazebo:
                    self.control = True
                    self.gazebo.takeoff()
                    start = time.monotonic()
                    start_ns = time.monotonic_ns()
                else:
                    self.c.enableApiControl(True,VEHICLE)
                self.control = True
                self.system.takeoff((x,y,z,yaw), g.timeout_sec, start_ns)
                if not self.gazebo and not self.c.armDisarm(True,VEHICLE):
                    raise RuntimeError('SimpleFlight refused arm')
                if not self.gazebo:
                    self.c.takeoffAsync(12,VEHICLE)
            elif kind == GoToTarget:
                x,y,z,yaw = g.x,g.y,g.z,g.yaw
                if not allowed(x,y) or not .45 <= z <= 2.1:
                    raise ValueError('Waypoint outside simulated field or inside no-fly area')
                self.system.move((x,y,z,yaw), g.timeout_sec, g.stable_time_sec, start_ns)
            elif kind == Land:
                self.system.land()
                self.land(g.timeout_sec)
            elif kind == TrackVelocity:
                if math.hypot(g.vx,g.vy)>.8 or abs(g.vz)>.5 or abs(g.yaw_rate)>1.5:
                    raise ValueError('Simulation velocity limit')
                if not allowed(x,y) or z > 2.3 or self.collision() and z > .16:
                    raise RuntimeError('Invalid initial velocity state')
                self.system.track((g.vx,g.vy,g.vz,g.yaw_rate), g.duration_sec, start_ns)
                self.control_tick()  # Begin now, even for commands shorter than one update.
            elif kind == HoldPosition:
                self.system.hold((x,y,z,yaw), g.stable_time_sec, start_ns)
            timeout = getattr(g,'timeout_sec',getattr(g,'duration_sec',getattr(g,'stable_time_sec',0))+6)
            while True:
                self.pending = Future()
                await self.pending
                now = time.monotonic()
                elapsed = now-start
                if handle.is_cancel_requested or elapsed>timeout:
                    raise RuntimeError('Canceled or timed out')
                px,py,h = self.xyz
                dx,dy,dz = x-px,y-py,z-h
                error = math.hypot(dx,dy,dz)
                angle = math.remainder(yaw-self.yaw,2*math.pi)
                if kind == Land:
                    if self.grounded(now):
                        self.release()
                        break
                elif not allowed(px,py) or h>2.3 or (self.collision() and h>.16 and self.hit.time_stamp!=self.contact.time_stamp):
                    raise RuntimeError(f'Simulation limit at {self.xyz}')
                elif self.gazebo or kind != Takeoff or h > min(.5, z*.7):
                    done, stable = self.control_tick()
                    if done:
                        break
                feedback = kind.Feedback()
                if kind==HoldPosition:
                    feedback.stable_sec = float(stable)
                else:
                    feedback.task_id,feedback.priority = g.task_id,g.priority
                    feedback.stamp = self.pose.header.stamp
                    feedback.current_pose = self.pose.pose
                    feedback.distance_error = float(h if kind==Land else error)
                    feedback.yaw_error = angle
                    twist = feedback.current_twist.linear
                    twist.x,twist.y,twist.z = self.vel
                    feedback.message = cell(px,py)
                handle.publish_feedback(feedback)
            if kind == HoldPosition or (self.agent and kind not in (Land,TrackVelocity)):
                self.anchor = (x,y,z,yaw)
                self.system.maintain(self.anchor, 120., time.monotonic_ns())
            result.success = True
            result.message = f'{ACTIONS[kind]} complete at {cell(*self.xyz[:2])}'
            handle.succeed()
        except Exception as exc:
            self.system.abort()
            if self.control and kind != Land:
                if self.gazebo:
                    self.gazebo.brake()
                else:
                    self.velocity(0.,0.,0.,0.)
            result.message = str(exc)
            result.error_code = 1
            if handle.is_cancel_requested:
                handle.canceled()
            else:
                handle.abort()
        finally:
            self.pending = None
            self.busy = False
        if hasattr(result,'elapsed_sec'):
            result.elapsed_sec = time.monotonic()-start
        print(self.step,result.message,self.xyz,flush=True)
        return result

    ground_since = None

    def grounded(self, now):
        hit = None if self.gazebo else self.hit
        if (abs(self.xyz[2])<.045 and math.hypot(*self.vel)<.045 and
            (self.landed or
             (not self.gazebo and hit.time_stamp!=self.contact.time_stamp and hit.normal.z_val<-.95))):
            self.ground_since = self.ground_since or now
            return now-self.ground_since>1.
        self.ground_since = None
        return False

    def land(self, timeout):
        if self.gazebo:
            self.gazebo.land(timeout)
        else:
            self.c.landAsync(timeout,VEHICLE)

    def release(self):
        if self.gazebo:
            self.gazebo.release()
        else:
            self.c.armDisarm(False,VEHICLE)
        time.sleep(.35)
        self.read()
        if not self.landed:
            raise RuntimeError('Landing not confirmed')
        if not self.gazebo:
            self.c.enableApiControl(False,VEHICLE)
        self.control = False
        self.system.confirmed_landed()
        self.record('done',True)

    def recover(self):
        if self.control:
            self.system.abort()
            self.land(25)
            deadline = time.monotonic()+30
            while time.monotonic()<deadline:
                self.read()
                self.record("recovery")
                if self.grounded(time.monotonic()):
                    self.release()
                    return
                time.sleep(.1)
            raise RuntimeError('Simulator recovery failed, check QuadTest')

def main():
    mission = sys.argv[1]
    runner = ['ros2','run','mission_runner','mission_runner']
    agent = sys.argv[2:] == ['--agent']
    if not agent:
        subprocess.run(runner+['--validate',mission],check=True)
    lock = (ROOT/'lock').open('w')
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    from model_route import check_route, endpoint
    check_route(agent)
    rclpy.init(args=[])
    node = Bridge(agent)
    print('Flight trace:',node.path,flush=True)
    ns = ['--ros-args','-r','__ns:=/quad_sim']
    camera_qos = ['-p', 'reliable_image:=true'] if node.gazebo else []
    scene = subprocess.Popen(['ros2','run','yolip','scene_analyzer']+ns+camera_qos+[
        '-p','image_topic:=/quad_sim/down','-p','semantic_head:=qwen',
        '-p','vlm_url:='+endpoint(),'-p','vlm_model:=local'],
        start_new_session=True)
    proc = None
    try:
        node.read()
        node.record('ready',True)
        params = {'history_dir':node.path,'vision.frame':'quad_down','vision.width':480,
                  'vision.height':640,'vision.fx':320.0,'vision.fy':320.0,
                  'vision.cx':239.5,'vision.cy':319.5,'vision.ground_z':0.0}
        flags = [x for k,v in params.items() for x in ('-p',f'{k}:={v}')]
        cmd = ([sys.executable, str(Path(__file__).with_name('agent.py')), mission, str(node.path)]
               if agent else runner+['--report',str(node.path/'result.json'),mission]+ns+flags)
        proc = subprocess.Popen(cmd, start_new_session=True)
        tick = 0
        while proc.poll() is None:
            rclpy.spin_once(node,timeout_sec=.015)
            if time.monotonic()>=tick:
                tick = time.monotonic()+.07
                node.read()
                node.hold_between_steps()
                if node.control or node.phase=="inspect":
                    phase = 'decision' if agent and not node.busy and node.status=='MISSION_COMPLETED' else node.phase
                    node.record(phase)
                if node.pending is not None and not node.pending.done():
                    node.pending.set_result(None)
        if node.control:
            print("Mission ended airborne. Recovering with simulator landing.",flush=True)
            return 1
        return proc.returncode
    finally:
        for child in (scene,proc):
            if child and child.poll() is None:
                try:
                    os.killpg(child.pid,signal.SIGINT)
                except ProcessLookupError:
                    pass  # Child exited between poll and signal. Still recover the vehicle.
        try:
            node.recover()
        finally:
            if node.gazebo:
                node.gazebo.close()
            node.log.close()
            node.destroy_node()
            rclpy.try_shutdown()


if __name__=='__main__':
    sys.exit(main())
