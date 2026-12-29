"""Prepare only the bundled competition world for simulated ROS action execution."""
from pathlib import Path
from xml.etree import ElementTree as ET
from workbench.runtime import journal, read, model_api
from http.client import HTTPConnection, HTTPException
import mid360
from optics import OnboardCamera
from mid360_stream import LocalStream
import json
import math
import hashlib
import fcntl
import shutil
import signal
import os
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]


TASKS = REPO / 'tasks'
sys.path.append(str(HERE.parents[1]))
from fieldkit.policy import selected_tools


def map_entry(source):
    file = TASKS/'simulation/catalog.json'
    if not file.is_file():
        return None
    catalog = json.loads(file.read_text())
    for entry in catalog['maps']:
        if source == '0/' + entry['world']:
            return entry
    return None


def load_task(source, task_id):
    entry = map_entry(source)
    for item in entry['tasks'] if entry else []:
        if item['id'] != task_id:
            continue
        path = (TASKS/item['path']).resolve()
        if not path.is_relative_to(TASKS) or path.suffix != '.json':
            raise ValueError('无效任务路径')
        raw = path.read_bytes()
        spec = json.loads(raw)
        preview = []
        if item.get('compose'):
            expected={'warehouse':2024,'circuit':2026}.get(task_id)
            if (item['mode']!='field' or expected is None or spec.get('year')!=expected or
                path!=TASKS/'simulation'/(task_id+'.json') or entry['world']!=f'nuedc_{expected}.world'):
                raise ValueError('组合任务与地图不符')
            kit=REPO/'support/optional/fieldkit'
            raw+=(kit/'tools.json').read_bytes()+(kit/'compositions.json').read_bytes()
            for name in (('inventory','lookup') if expected==2024 else ('ride','delivery')):
                raw+=(TASKS/'simulation'/(name+'.json')).read_bytes()
            summary=('抽查指定货位、盘点或凭码复查，可在起点和终点悬停。'
                     if expected==2024 else '定时伴飞、落车搭乘或投递，可在起点和终点悬停。')
            preview=[]
            for case in json.loads((kit/'compositions.json').read_text())['cases']:
                shape=case['shape']
                if shape['field']==task_id:
                    name=' · '.join(x for x in ('起点悬停' if shape['start'] else '',shape['job'],'终点悬停' if shape['finish'] else '') if x)
                    preview.append(dict(action='compose',description=name))
        elif item['mode'] == 'field':
            expected = {'inventory':'warehouse','lookup':'warehouse','delivery':'circuit','ride':'circuit'}[task_id]
            if (spec.get('field')!=expected or path!=TASKS/'simulation'/(task_id+'.json')
                    or spec.get('goal')!=task_id):
                raise ValueError('任务与仿真场景不匹配')
            layout=TASKS/'simulation'/(expected+'.json')
            tools=REPO/'support/optional/fieldkit/tools.json'
            if entry['world']!=f"nuedc_{json.loads(layout.read_bytes())['year']}.world":
                raise ValueError('任务地图不匹配')
            memory=tools.with_name("experience.json")
            raw+=layout.read_bytes()+tools.read_bytes()+(memory.read_bytes() if memory.is_file() else b"")
            summary=spec['objective']
            preview=[dict(action=k,description=title)
                     for k,title in selected_tools(spec,json.loads(tools.read_bytes())).items()]
        elif item['mode'] == 'agent':
            if spec.get('version') != 2 or not spec.get('skills'):
                raise ValueError('无效的 Agent 任务')
            summary = spec['objective']
            preview = [dict(action=key, description=value.get('description', key))
                       for key,value in spec['skills'].items()]
        elif item['mode'] == 'static' and spec.get('platform') == 'aircraft' and spec.get('steps'):
            fields = ('action','x','y','z','target_altitude','operation','duration_sec')
            preview = [{key:step[key] for key in fields if key in step} for step in spec['steps']]
            summary = ' → '.join(step['action'] for step in spec['steps'])
        else:
            raise ValueError('无效的飞行任务')
        return dict(item, summary=summary, preview=preview, digest=hashlib.sha256(raw).hexdigest())
    raise ValueError('当前地图未配置此任务')


def task_previews():
    """Read only catalogued missions. A broken file must not hide the other maps."""
    file = TASKS/'simulation/catalog.json'
    if not file.is_file():
        return {}
    result = {}
    for entry in json.loads(file.read_text())['maps']:
        key = '0/' + entry['world']
        plans = []
        for item in entry['tasks']:
            try:
                plan = load_task(key, item['id'])
                json.dumps(plan, allow_nan=False)
            except (OSError, ValueError, TypeError, KeyError, AttributeError):
                plan = dict(item,error='任务文件无效，请检查 JSON 后刷新')
            plans.append(plan)
        result[key] = dict(name=entry['name'], tasks=plans)
    return result


def observe(directory, *, timed=False):
    # Model centre height is world Z. The mission bridge reports takeoff-relative h.
    try:
        values = list(map(float,(directory/'pose').read_text().split()))
        stamp,sim,x,y,z,yaw,vx,vy,vz,roll,pitch = values
        if abs(time.monotonic()-stamp) <= 1.5 and all(map(math.isfinite,values)):
            return dict(x=x,y=y,z=z,yaw=yaw,roll=roll,pitch=pitch,
                        vz=vz,speed=math.hypot(vx,vy),sim=sim, **({'stamp':stamp} if timed else {}))
    except (OSError, ValueError):
        pass
    return None


PX4 = Path(os.environ.get('QUAD_PX4_ROOT', '/artifacts/px4')).resolve()


def deck_diagnostics(world, profile):
    """Change only the disposable circuit's top surface in the pad comparison."""
    if profile not in ('stock', 'pad') or world.get('name') != 'nuedc_2026':
        raise ValueError('invalid deck experiment')
    cart = world.find("model[@name='cart_A']")
    drive = cart.find("plugin[@name='circuit']")
    ET.SubElement(drive, 'trace').text = 'true'
    if profile == 'stock':
        return
    decks = [c for c in cart.findall("link/collision")
             if tuple(map(float, c.findtext('geometry/box/size', '').split())) == (0.6, 0.6, 0.026)]
    if len(decks) != 1 or decks[0].find('surface') is not None:
        raise ValueError('unexpected deck collision geometry')
    # Kelvin-Voigt test fixture, unchanged collision shape and friction.
    decks[0].append(ET.fromstring(
        '<surface><contact><ode><kp>100000</kp><kd>400</kd></ode></contact></surface>'))


def deck_logging(etc):
    # The stock PX4 1.13.2 ULog samples sensor_accel at just 1 Hz. The
    # accelerometer preflight check uses individual samples, not sensor_combined.
    topics = etc / 'logging/logger_topics.txt'
    topics.parent.mkdir(exist_ok=True)
    names = ['sensor_combined', 'vehicle_acceleration', 'vehicle_angular_velocity',
             'actuator_armed', 'vehicle_status', 'vehicle_land_detected',
             'vehicle_command', 'vehicle_command_ack', 'vehicle_local_position',
             'vehicle_attitude', 'sensor_selection', 'estimator_status']
    topics.write_text(''.join(f'sensor_accel 0 {i}\n' for i in range(3)) +
                      ''.join(f'{name} 0 0\n' for name in names))


def prepare(world, directory, plugin, instance, config=mid360.DEFAULT, receiver=None):
    # Only this packaged Iris is trusted to supply executable Gazebo plugins.
    marker = world.find("model[@name='static_quadcopter']")
    x, y = marker.findtext('pose').split()[:2]
    world.remove(marker)
    aircraft = ET.parse(PX4/'models/iris/iris.sdf').getroot().find('model')
    ET.SubElement(aircraft, 'pose').text = f'{x} {y} 0.10 0 0 0'
    interface = aircraft.find("plugin[@name='mavlink_interface']")
    interface.find('mavlink_tcp_port').text = str(4560 + instance)
    link = aircraft.find("link[@name='base_link']")
    if receiver:
        mid360.mount(world, aircraft, link, receiver.path, config, plugin.with_name('mid360.so'))
    else:
        mid360.mount(world, aircraft, link, os.environ.get("QUAD_MID360_SOCKET"), config)
    link.append(ET.fromstring("""<visual name="pointer">
        <pose>0 0 -0.043 0 0 0</pose><cast_shadows>false</cast_shadows>
        <geometry><cylinder><radius>0.009</radius><length>0.024</length></cylinder></geometry>
        <material><ambient>1 0 0 1</ambient><diffuse>1 0 0 1</diffuse></material></visual>"""))
    link.append(ET.fromstring("""<sensor name="down" type="camera">
        <pose>0 0 -0.056 0 1.57079632679 -1.57079632679</pose>
        <always_on>true</always_on><update_rate>10</update_rate>
        <camera><horizontal_fov>1.57079632679</horizontal_fov>
        <image><width>640</width><height>480</height><format>R8G8B8</format></image>
        <clip><near>0.01</near><far>20</far></clip></camera></sensor>"""))
    if world.get("name") == "nuedc_2024":
        if os.environ.get('QUAD_TEST_DRAW')=='swap':
            for material in world.findall(".//visual/material/script/name"):
                if material.text and material.text.startswith('NUEDC/rack_'):
                    material.text=material.text[:-1]+material.text[-1].translate(str.maketrans("ABCD","CDAB"))
        # Reuse the image transport, pointing the camera and pointer forward.
        link.find("sensor[@name='down']/pose").text = ".11 0 0 0 0 0"
        link.find("sensor[@name='down']/camera/horizontal_fov").text = "1.25"
        link.find("visual[@name='pointer']/pose").text = ".085 0 0 0 1.57079633 0"
    if world.get("name") == "nuedc_2026":
        # Face north on H: the Iris front rotor disk otherwise overlaps the cart chassis.
        aircraft.find('pose').text=f'{x} {y} 0.10 0 0 1.57079632679'
        fixture = plugin.with_name("circuit.so")
        if not fixture.is_file():
            raise ValueError("请先编译 Gazebo 移动平台插件")
        cart = world.find("model[@name='cart_A']")
        cart.find("static").text = "false"
        ET.SubElement(cart.find("link"), "kinematic").text = "true"
        ET.SubElement(cart.find("link"), "gravity").text = "false"
        drive = ET.SubElement(cart, "plugin", name="circuit", filename=str(fixture))
        ET.SubElement(drive,"directory").text = str(directory)
        world.append(ET.fromstring("""<model name="soft_parcel"><pose>0 0 -2 0 0 0</pose>
          <link name="foam"><gravity>false</gravity><inertial><mass>0.025</mass><inertia>
          <ixx>0.000015</ixx><iyy>0.000015</iyy><izz>0.00002</izz></inertia></inertial>
          <collision name="cube"><geometry><box><size>.07 .07 .04</size></box></geometry>
          <surface><bounce><restitution_coefficient>0</restitution_coefficient></bounce></surface></collision>
          <visual name="parcel"><geometry><box><size>.07 .07 .04</size></box></geometry>
          <material><ambient>1 .25 .05 1</ambient><diffuse>1 .25 .05 1</diffuse></material></visual>
          </link></model>"""))
    observer = ET.SubElement(aircraft, 'plugin', name='quad_observer', filename=str(plugin))
    ET.SubElement(observer,'directory').text = str(directory)
    for physics in world.findall('physics'):
        world.remove(physics)
    world.append(ET.fromstring("""<physics name="default_physics" type="ode" default="1">
        <max_step_size>0.004</max_step_size><real_time_update_rate>250</real_time_update_rate>
        <real_time_factor>1</real_time_factor></physics>"""))
    world.append(aircraft)


class Flight:
    def __init__(self, directory):
        self.directory = directory
        self.optics = OnboardCamera(directory)
        self.proc = self.px4 = self.lock = None
        self.run = self.task = ''
        self.preview_key = None
        self.receiver = None
        self.payload = mid360.DEFAULT

    def configure(self, world, plugin, env, payload=None):
        if not (PX4/'bin/px4').is_file() or not plugin.is_file():
            raise ValueError('缺少 PX4 SITL 或 Gazebo 观测插件')
        # A replacement world may be starting while the old one is still visible.
        for instance in range(2, 10):
            lock = (PX4/f'instance-{instance}.lock').open('a')
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                lock.close()
                continue
            self.lock = lock
            self.instance = instance
            break
        else:
            raise ValueError('PX4 仿真实例已占满')
        # The standalone AGX bridge has a calibrated fixed lever arm. Never route
        # a Web preview into that socket or enable external vision for preview.
        if payload is not None:
            self.payload = mid360.validate(payload)
            if env.get('QUAD_MID360_SOCKET'):
                raise ValueError('AGX 联调通道已占用，请使用独立的 Web 仿真环境')
            if self.payload['enabled']:
                self.receiver = LocalStream(self.directory)
        prepare(world, self.directory, plugin, instance, self.payload, self.receiver)
        if "QUAD_SURVEY_RUN" in env:
            from survey_print import bind
            bind(world, self.directory, env.pop("QUAD_SURVEY_RUN"))
        trace_deck = env.pop('QUAD_DIAG_DECK', '')
        if trace_deck:
            deck_diagnostics(world, trace_deck)
        if "QUAD_RACK_SEED" in env:
            from rack_draw import build as build_rack_draw
            build_rack_draw(world, self.directory, int(env.pop("QUAD_RACK_SEED")))
        for key, subdir in [('GAZEBO_PLUGIN_PATH','lib'), ('LD_LIBRARY_PATH','lib'),
                            ('GAZEBO_MODEL_PATH','models')]:
            env[key] = os.pathsep.join(filter(None, [str(PX4/subdir), env.get(key)]))
        env.update(PX4_SIM_MODEL='iris', PX4_SIM_HOST_ADDR='127.0.0.1',
                   QUAD_SITL_INSTANCE=str(instance), QUAD_PX4_ROOT=str(PX4))
        etc = self.directory/'etc'
        shutil.copytree(PX4/'etc', etc)
        if env.get('QUAD_MID360_SOCKET') or world.get('name') in ('nuedc_2024','nuedc_2026'):
            mid360.external_vision(etc)
        if world.get('name') in ('nuedc_2024','nuedc_2026'):
            # Only in these disposable SITL worlds. Hover thrust reflects Iris + payload.
            with (etc/'init.d-posix/px4-rc.params').open('a') as params:
                hover = 0.76 if self.payload['enabled'] else 0.70
                params.write(f'\nparam set MPC_THR_HOVER {hover}\nparam set MPC_TKO_RAMP_T 0.8\n')
                if trace_deck:
                    # Continuous SITL logging also covers the disarmed ride and preflight.
                    params.write('param set SDLOG_MODE 2\n')
                    deck_logging(etc)
        # Private offboard endpoint, independent of GCS and device endpoints.
        local, peer = 19600+2*instance, 19601+2*instance
        (etc/'init.d-posix/px4-rc.mavlink').write_text(
            f'mavlink start -x -u {local} -o {peer} -t 127.0.0.1 -r 1000000 -m onboard\n'
            f'mavlink stream -u {local} -s EXTENDED_SYS_STATE -r 5\n')
        with (etc/'init.d-posix/rcS').open('a') as script:
            script.write('\ntouch px4-ready\n')

    def boot(self, env):
        with (self.directory/'px4.log').open('wb') as log:
            self.px4 = subprocess.Popen([str(PX4/'bin/px4'), '-i', str(self.instance),
                '-d', '-s', 'etc/init.d-posix/rcS'], cwd=self.directory, env=env,
                start_new_session=True, stdin=subprocess.DEVNULL, stdout=log, stderr=log)

    def close(self):
        if self.receiver:
            self.receiver.close()
        if self.px4 and self.px4.poll() is None:
            try:
                os.killpg(self.px4.pid, signal.SIGTERM)
                self.px4.wait(3)
            except subprocess.TimeoutExpired:
                os.killpg(self.px4.pid, signal.SIGKILL)
                self.px4.wait()
            except ProcessLookupError:
                pass
        if self.lock:
            self.lock.close()

    def running(self):
        return self.proc is not None and self.proc.poll() is None

    def can_retry(self):
        if not self.proc or self.running():return False
        folder=Path('/artifacts/flight')/self.run
        # Only a preview or preflight failure may reuse a world.
        result=read(folder/'result.json',{})
        return result.get('status')=='planned' or (result.get('status')=='failed' and not (folder/'plan.json').exists())

    def status(self):
        pose = observe(self.directory)
        camera = self.optics.status()
        if camera['source'] == 'native':
            path = self.directory/'down.ppm'
            camera['ready'] = path.is_file() and 0 <= time.time()-path.stat().st_mtime < 1.5
            camera['reason'] = '' if camera['ready'] else '等待 Iris 原生相机'
        booted = (self.directory/'px4-ready').is_file()
        reason = ''
        if not self.px4 or self.px4.poll() is not None:
            reason = 'PX4 已退出，重新加载世界。' + (self.directory/'px4.log').read_text(errors='replace')[-300:]
        elif not booted:
            reason = 'PX4 SITL 正在初始化'
        elif not pose:
            reason = '等待 Iris 定位'
        elif not camera['ready']:
            reason = camera['reason']
        state = dict(optics=camera, ready=not reason, reason=reason, pose=pose,
                     task=self.task, run=self.run, running=self.running())
        state['mid360'] = dict(config=self.payload, stream=self.receiver.status() if self.receiver else None)
        if self.proc:
            root = Path('/artifacts/flight')
            sample = read(root/'current.json', {})
            if sample.get('run') == self.run:
                state['sample'] = sample
            state.update(code=self.proc.poll(), events=journal(self.run),
                         result=read(root/self.run/'result.json'))
            state['retry']=self.can_retry()
            if self.task in ('warehouse','circuit'):
                state['derivation']=read(root/self.run/'derivation.json',{})
                state['intent']=read(root/self.run/'request.json',{}).get('objective','')
            if state['code']:
                state['error'] = (self.directory/'flight.log').read_text(errors='replace')[-500:]
        return state

    def start(self, item, env, target=None, intent='', reuse=False, preview=False):
        if self.running() or not self.status()['ready']:
            raise ValueError('等待 Gazebo 飞机和相机就绪')
        if type(reuse) is not bool or type(preview) is not bool or ((reuse or preview) and not item.get('compose')):
            raise ValueError('无效的组合模式')
        path = TASKS/item['path']
        task = item['mode']
        if target is not None:
            if target not in ('local','8b','30b','edge'):
                raise ValueError('未知推理目标')
            conn = HTTPConnection('127.0.0.1',18773,timeout=3)
            try:
                conn.request('GET','/routing')
                route = json.loads(conn.getresponse().read(8192))
                if route['profile']=='bench' or route['target']!=target:
                    raise ValueError('请先切换至匹配的仿真模式')
                if task in ('agent','field') and not route['online']:
                    raise ValueError('请先启动所选模型')
            finally:
                conn.close()
            env = dict(env, QUAD_SIM_MODEL=target)
        elif task in ('agent','field'):
            try:
                if model_api('/health').get('status') != 'ok':
                    raise ValueError('模型未就绪')
            except (OSError, HTTPException, ValueError) as exc:
                raise ValueError('请先启动本地模型并等待就绪') from exc
        run = str(time.time_ns())
        cmd = [sys.executable, 'support/optional/airsim/bridge.py', path]
        if task == 'field':
            if self.proc and not self.can_retry():
                raise ValueError('请重置世界，将飞机与小车放回各自的出发点')
            if not isinstance(intent,str) or len(intent)>240 or any(ord(c)<32 for c in intent):
                raise ValueError('场地任务描述应为 240 字内单行文本')
            cmd=[sys.executable,'-B','support/optional/fieldkit/run.py',item['id'],'--policy','named']
            if item.get('compose'):
                if not intent.strip():raise ValueError('请先输入完整任务要求')
                if reuse:cmd.append('--reuse')
                if preview:cmd.append('--preview')
            if intent.strip():
                cmd.append('--intent='+intent.strip())
        elif task == 'agent':
            cmd.append('--agent')
        overlay = dict(env, QUAD_GAZEBO_CAMERA=self.optics.status()['source'], QUAD_GAZEBO_DIR=str(self.directory), QUAD_GAZEBO_RUN=run,
                       PYTHONPATH=os.pathsep.join([str(PX4), str(REPO/'mission_planner'), str(REPO/'support/yolip'),
                                                  env.get('PYTHONPATH','')]))
        key=(item['digest'],target,intent.strip() if isinstance(intent,str) else '',reuse)
        if not preview and key==self.preview_key and self.task==item['id']:
            previous=read(Path('/artifacts/flight')/self.run/'result.json',{})
            if previous.get('status')=='planned':
                overlay['QUAD_GAZEBO_PREVIEW']=self.run
        with (self.directory/'flight.log').open('wb') as log:
            self.proc = subprocess.Popen(cmd,cwd=REPO,env=overlay,stdout=log,stderr=log)
        self.run, self.task = run, item['id']
        self.preview_key = key if preview else None
