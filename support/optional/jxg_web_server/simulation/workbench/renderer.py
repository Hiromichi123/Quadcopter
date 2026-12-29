"""Keep one isolated local renderer alive while the simulator requests it."""
from http.client import HTTPConnection, HTTPException
import json
import os
import re
import shutil
import signal
import subprocess
import tempfile
import threading

HOST = '127.0.0.1:18771'


def requested():
    conn = HTTPConnection(HOST, timeout=1)
    try:
        conn.request('GET', '/api/gazebo/renderer', headers={'X-Quad-Host': '1'})
        response = conn.getresponse()
        if response.status == 200:
            message = json.loads(response.read(512))
            if isinstance(message, dict):
                route = f"{message.get('id')}/{message.get('token')}"
                if re.fullmatch(r'[0-9a-f]{16}/[0-9a-f]{48}', route):
                    return route
        return ''
    finally:
        conn.close()


def launch(route, profile):
    candidates = ('microsoft-edge', '/opt/microsoft/msedge/msedge', 'google-chrome',
                  'chromium', 'chromium-browser')
    exe = next((shutil.which(p) for p in candidates if shutil.which(p)), None)
    if not exe:
        raise FileNotFoundError('未安装 Edge、Chrome 或 Chromium')
    flags = ['--headless=new', '--no-first-run', '--no-default-browser-check',
             '--disable-background-networking', '--disable-extensions', '--disable-sync',
             '--disable-background-timer-throttling', '--disable-renderer-backgrounding',
             '--disable-backgrounding-occluded-windows', '--user-data-dir=' + profile]
    if os.environ.get('QUAD_OPTICS_SOFTWARE') == '1':
        flags += ['--disable-gpu', '--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader']
    else:
        flags += ['--enable-gpu', '--use-angle=gl']
    return subprocess.Popen([exe, *flags, f'http://{HOST}/optics.html#{route}'],
                            start_new_session=True, stdin=subprocess.DEVNULL,
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def close(proc):
    if proc.poll() is None:
        try:
            os.killpg(proc.pid, signal.SIGTERM)
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait()
        except ProcessLookupError:
            pass


def watch(done):
    while not done.wait(1):
        try:
            route = requested()
            if not route:
                continue
            with tempfile.TemporaryDirectory(prefix='quad-camera-') as profile:
                proc = launch(route, profile)
                try:
                    while not done.wait(1) and proc.poll() is None and requested() == route:
                        pass
                finally:
                    close(proc)
                if proc.returncode and not done.is_set():
                    done.wait(2)
        except (HTTPException, ConnectionError, TimeoutError, ValueError):
            continue
        except OSError as exc:
            print('机载渲染服务不可用', exc, flush=True)
            done.wait(5)


def serve(server):
    done = threading.Event()
    worker = threading.Thread(target=watch, args=(done,), name='iris-renderer', daemon=True)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    worker.start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        done.set()
        worker.join(timeout=6)
        server.server_close()
