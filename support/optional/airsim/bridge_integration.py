"""Run the installed C++ runner against the real ROS bridge and an in-memory RPC stub."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
from types import SimpleNamespace as NS
from uuid import uuid4

os.environ["ROS_LOCALHOST_ONLY"] = "0"
os.environ["ROS_DOMAIN_ID"] = "74"
os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(
    Path(__file__).resolve().parents[3] / "flight_system/test/localhost_dds.xml")
from ament_index_python.packages import get_package_prefix
import rclpy


class Client:
    def __init__(self, **kwargs):
        self.api = self.airborne = False
        self.x = self.y = self.z = 0.
        self.v = (0., 0., 0.)
        self.last = time.monotonic()

    def getSettingsString(self):
        return json.dumps(dict(SimMode="Multirotor", Vehicles=dict(
            QuadTest=dict(X=4.5, Y=-.5, VehicleType="SimpleFlight"))))

    def listVehicles(self):
        return ["QuadTest"]

    def simGetGroundTruthKinematics(self, vehicle):
        now = time.monotonic()
        dt = now - self.last
        self.last = now
        vx, vy, vz = self.v
        self.x += vx * dt
        self.y += vy * dt
        self.z += vz * dt
        return NS(position=NS(x_val=self.x, y_val=self.y, z_val=self.z),
                  linear_velocity=NS(x_val=vx, y_val=vy, z_val=vz), orientation=None)

    def getMultirotorState(self, vehicle):
        return NS(landed_state=int(self.airborne))

    def simGetCollisionInfo(self, vehicle):
        return NS(has_collided=False, time_stamp=0)

    def isApiControlEnabled(self, vehicle):
        return self.api

    def enableApiControl(self, enabled, vehicle):
        self.api = enabled

    def armDisarm(self, enabled, vehicle):
        return True

    def takeoffAsync(self, timeout, vehicle):
        self.airborne = True
        self.z = -1.5

    def landAsync(self, timeout, vehicle):
        self.airborne = False
        self.z = 0.
        self.v = (0., 0., 0.)

    def moveByVelocityAsync(self, x, y, z, duration, **kwargs):
        assert self.airborne and self.api
        self.v = x, y, z


def main():
    # Never import or connect to a real simulator. Use a private ROS namespace.
    sys.modules["cosysairsim"] = NS(MultirotorClient=Client, YawMode=lambda *args: None,
                                    quaternion_to_euler_angles=lambda q: (0., 0., 0.))
    import bridge
    namespace = "/test_" + uuid4().hex
    rclpy.init(args=["--ros-args", "-r", "__ns:=" + namespace])
    with tempfile.TemporaryDirectory() as folder:
        root = bridge.ROOT = Path(folder)
        node = bridge.Bridge(agent=True)
        print("test namespace", node.get_namespace(), namespace, flush=True)
        assert node.get_namespace() == namespace
        node.record = lambda *args: None
        runner = Path(get_package_prefix("mission_runner")) / "lib/mission_runner/mission_runner"
        task = root / "motion.json"
        plan = json.loads((Path(__file__).resolve().parents[3] / "tasks/airsim_2025.json").read_text())
        plan["steps"] = [plan["steps"][0], plan["steps"][1], plan["steps"][-1]]
        task.write_text(json.dumps(plan))
        proc = subprocess.Popen([runner, task, "--ros-args", "-r", "__ns:=" + namespace,
                                 "-p", f"history_dir:={root}"])
        try:
            deadline = time.monotonic() + 26
            while proc.poll() is None:
                if time.monotonic() > deadline:
                    raise TimeoutError("fixture mission timeout")
                rclpy.spin_once(node, timeout_sec=.02)
                node.read()
                node.hold_between_steps()
                if node.pending is not None and not node.pending.done():
                    node.pending.set_result(None)
            assert proc.returncode == 0 and not node.c.api and not node.c.airborne
            assert abs(node.xyz[0] - 4.) < .075
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.wait()
            node.log.close()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
