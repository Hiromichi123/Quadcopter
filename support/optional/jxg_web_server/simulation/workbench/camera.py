"""Read-only AirSim RPC camera relay. Runs in the sim container, independent of ROS missions."""
import json
import math
from pathlib import Path
import sys
import time

import cv2
import numpy as np
import cosysairsim as air


def capture(folder, flight):
    vehicle = 'QuadTest' if flight else 'Observer'
    client = (air.MultirotorClient if flight else air.ComputerVisionClient)(
        ip='127.0.0.1', port=41452 if flight else 41451, timeout_value=3)
    if vehicle not in client.listVehicles():
        raise RuntimeError('Unexpected AirSim vehicle')
    while (folder/'active').exists():
        start = time.monotonic()
        view = (folder/'camera').read_text().strip()
        camera = ('follow' if view == 'follow' else 'down') if flight else 'survey'
        raw = client.simGetImage(camera, air.ImageType.Scene, vehicle)
        frame = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            raise RuntimeError('Empty image')
        info = dict(time=time.time(), camera=camera, vehicle=vehicle)
        if flight:
            state = client.getMultirotorState(vehicle)
            k = state.kinematics_estimated
            roll, pitch, yaw = air.quaternion_to_euler_angles(k.orientation)
            info.update(roll=roll, pitch=-pitch, yaw=-yaw,
                        speed=math.hypot(k.linear_velocity.x_val,k.linear_velocity.y_val),
                        x=4.5+k.position.x_val, y=.5-k.position.y_val, z_ned=k.position.z_val,
                        vz=-k.linear_velocity.z_val, landed=state.landed_state == 0)
        if not cv2.imwrite(str(folder/'next.jpg'), frame, [cv2.IMWRITE_JPEG_QUALITY, 85]):
            raise RuntimeError('Cannot write camera frame')
        (folder/'next.jpg').replace(folder/'live.jpg')
        (folder/'next.json').write_text(json.dumps(info, allow_nan=False))
        (folder/'next.json').replace(folder/'live.json')
        time.sleep(max(.005, .125-(time.monotonic()-start)))


if __name__ == '__main__':
    root = Path(sys.argv[1])
    while (root/'active').exists():
        try:
            capture(root, sys.argv[2] == 'flight')
        except Exception as exc:
            print(str(exc)[:320], flush=True)
            time.sleep(2)
