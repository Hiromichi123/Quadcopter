"""Session-local, single-frame rendezvous for the optional WebGL Iris camera."""
from collections import deque
import json
import math
import os
import secrets
import threading
import time

WIDTH, HEIGHT = 640, 480
RGB_BYTES = WIDTH * HEIGHT * 3
HEADER = b'P6\n640 480\n255\n'
MAX_AGE = .5  # Also enforced by the 2024 shelf reader.
LIMITS = {
    'azimuth': (0, 360), 'elevation': (1, 89), 'temperature': (2000, 10000),
    'sun': (0, 15), 'sky': (0, 6), 'bounce': (0, 2), 'clouds': (0, 100),
    'haze': (0, 100), 'softness': (.5, 4), 'occlusion': (0, 1.5),
    'ev': (-5, 5), 'glare': (0, 1), 'vignette': (0, 1), 'lamp': (0, 500),
    'lampX': (-50, 50), 'lampY': (-50, 50), 'lampZ': (-50, 50),
    'pendants': (0, 200), 'reflections': (0, 2),
}


# Optional extensions keep old lighting profiles valid. A missing field
# is interpreted by the renderer using its responseDefaults.
RESPONSE_LIMITS = {
    'weather': (0, 100), 'period': (4, 180), 'seed': (1, 65535), 'ledTemp': (2500, 8500),
    'uneven': (0, 100), 'gloss': (0, 100), 'autoEV': (0, 4), 'shutterMs': (0, 40),
    'readoutMs': (0, 30), 'noise': (0, 100),
}


def exposure_sample(header, sim):
    if not header:
        return None
    if len(header) > 256:
        raise ValueError('曝光数据过长')
    values = json.loads(header)
    limits = {'sim': (sim, sim), 'autoEV': (-4, 4), 'shutterMs': (0, 40), 'cloudPct': (0, 100)}
    if not isinstance(values, dict) or values.keys() != limits.keys():
        raise ValueError('曝光记录格式错误')
    for key, (low, high) in limits.items():
        if type(values[key]) not in (int, float) or not low <= values[key] <= high:
            raise ValueError('曝光记录无效')
    return values


def validate(light):
    required = LIMITS.keys() | {'resolution'}
    if not isinstance(light, dict) or not required <= light.keys() <= required | RESPONSE_LIMITS.keys():
        raise ValueError('光照配置不完整')
    if 'seed' in light and type(light['seed']) is not int:
        raise ValueError('随机种子应为整数')
    ranges = LIMITS | RESPONSE_LIMITS
    for key in light.keys() - {'resolution'}:
        low, high = ranges[key]
        if type(light[key]) not in (int, float) or not low <= light[key] <= high:
            raise ValueError('光照参数越界 ' + key)
    if type(light['resolution']) is not int or light['resolution'] not in (0, 512, 1024, 2048, 4096):
        raise ValueError('阴影精度无效')
    return light.copy()


class OnboardCamera:
    def __init__(self, directory):
        self.path = directory / 'enhanced.ppm'
        self.lock = threading.Lock()
        self.version = 0
        self.token = ''
        self.light = None
        self.configure('native')

    def configure(self, source, light=None):
        if source not in ('enhanced', 'native'):
            raise ValueError('无效的机载图像源')
        config = validate(light) if source == 'enhanced' else None
        with self.lock:
            self.path.unlink(missing_ok=True)
            # Reapply an unchanged profile to recover a wedged browser.
            if not config:
                self.token = ''
            elif not self.token or self.light == config:
                self.token = secrets.token_hex(24)
            self.light = config
            self.seen = time.monotonic()
            self.version += 1
            self.pending = self.stamp = self.last_sim = self.delay = None
            self.exposure = None
            self.received = deque(maxlen=21)
            self.error = ''

    def ticket(self):
        with self.lock:
            return self.token

    def _authorize(self, token):
        if not self.token or not token.isascii() or not secrets.compare_digest(self.token, token):
            raise ValueError('无效的渲染会话')

    def request(self, token, revision, pose, poses):
        with self.lock:
            self._authorize(token)
            self.seen = time.monotonic()
            state = dict(light=self.light, version=self.version, revision=revision)
            if not pose or self.last_sim == pose['sim']:
                return state
            stamp = pose['stamp']
            if not math.isfinite(stamp) or not 0 <= time.monotonic() - stamp < MAX_AGE:
                return state
            frame = secrets.token_hex(12)
            self.pending = (frame, revision, stamp, pose['sim'])
            return dict(state, frame=frame, pose=pose, poses=poses)

    def submit(self, token, frame, revision, rgb, error='', exposure=''):
        with self.lock:
            self._authorize(token)
            if error:
                self.error = error[:120]
                return False
            if len(rgb) != RGB_BYTES:
                raise ValueError('相机帧大小错误')
            if not self.pending or self.pending[:2] != (frame, revision):
                return False
            _, _, stamp, sim = self.pending
            self.pending = None
            now = time.monotonic()
            age = now - stamp
            if not 0 <= age < MAX_AGE:
                self.error = '渲染延迟超过 500 ms，请降低阴影精度或切回原生相机'
                return False
            meter = exposure_sample(exposure, sim)
            # Keep the acquisition time, not the upload time, in the PPM mtime.
            tmp = self.path.with_suffix('.tmp')
            with tmp.open('wb') as stream:
                stream.write(HEADER)
                stream.write(rgb)
            os.utime(tmp, (time.time(), time.time() - age))
            tmp.replace(self.path)
            self.stamp, self.last_sim, self.delay = stamp, sim, round(age * 1000)
            self.exposure = meter
            self.received.append(now)
            self.error = ''
            return True

    def status(self):
        with self.lock:
            if not self.token:
                return dict(source='native', ready=True)
            age = None if self.stamp is None else time.monotonic() - self.stamp
            fresh = age is not None and 0 <= age < MAX_AGE
            times = self.received
            fps = (len(times)-1)/(times[-1]-times[0]) if fresh and len(times)>1 and times[-1]>times[0] else 0
            waiting = '等待本机工作台渲染相机' if age is None else '增强相机帧已过期'
            if time.monotonic() - self.seen > 12:
                waiting = '渲染服务未响应，请检查本机工作台和浏览器，再次应用光照'
            return dict(source='enhanced', ready=fresh, light=self.light, fps=round(fps, 1),
                        delay=self.delay, sim=self.last_sim, version=self.version, exposure=self.exposure,
                        reason='' if fresh else self.error or waiting)

    def preview(self):
        import cv2
        import numpy as np
        with self.lock:
            if not self.token or self.stamp is None or time.monotonic() - self.stamp >= MAX_AGE:
                return None
            data = self.path.read_bytes()
        rgb = np.frombuffer(data, np.uint8, offset=len(HEADER)).reshape(HEIGHT, WIDTH, 3)
        return cv2.imencode('.jpg', rgb[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 90])[1].tobytes()
