"""Host-side workbench. Only known simulator processes and local model requests are allowed."""
import fcntl
from http.client import HTTPConnection, HTTPException
import json
import os
from pathlib import Path
import re
import shutil
import signal
import socket
import subprocess
import threading
import time

ROOT = Path.cwd()
ART = Path('/artifacts') if Path('/artifacts/flight').is_dir() else ROOT/'artifacts'
LOG = ROOT/'logs'
DOCKER = ['docker','compose','exec','-T','sim','/entry',
          'bash','-c','export PYTHONPATH="$PWD/mission_planner:/artifacts/airsim:$PYTHONPATH"; exec python3 -u "$@"','_']
SCENES = {'flight':'2025_Grid','2024':'2024','2025':'2025_Grid','2026':'2026'}
TASKS = {'static':['tasks/airsim_2025.json'], 'agent':['tasks/airsim_agent/mission.json','--agent']}


def read(path, default=None):
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return default


def journal(run, *, replay=False):
    if not re.fullmatch(r'[0-9]{19}', run):
        return []
    events = []
    path = ART/'agent'/('flight-'+run+'.jsonl')
    if path.is_file():
        with path.open() as f:
            for line in f:
                try:
                    entry = json.loads(line)
                    kind, data = entry['event'], entry['data']
                    if kind == 'request':
                        context = data.get('context') or {}
                        data = {'role':data['role']}
                        # Only the task objective belongs in the replay card, not the model payload.
                        if replay and isinstance(context, dict) and isinstance(context.get('mission'),str):
                            data['prompt'] = context['mission'][:1500]
                    elif kind == 'receipt':
                        data = data['result'].get('observation', data['result'])
                    elif kind == 'decision':
                        data = data['decision']
                    elif kind == 'finish':
                        data = {k:data.get(k) for k in ('status','code','results')}
                    else:
                        continue
                    events.append([entry['ms'], kind, data])
                except (ValueError, KeyError):
                    continue  # A writer may still be flushing the last line.
    return events


def model_api(path, body=None, timeout=.6):
    conn = HTTPConnection('127.0.0.1', 8080, timeout=timeout)
    try:
        conn.request('POST' if body else 'GET', path,
                     json.dumps(body).encode() if body else None, {'Content-Type':'application/json'})
        response = conn.getresponse()
        data = json.loads(response.read(2**20))
        if response.status != 200:
            raise ValueError(str(data.get('error', '模型未就绪'))[:300])
        return data
    finally:
        conn.close()


def listening(port):
    with socket.socket() as sock:
        sock.settimeout(.12)
        return sock.connect_ex(('127.0.0.1',port)) == 0


def tail(key):
    try:
        with (LOG/('web-'+key+'.log')).open('rb') as f:
            f.seek(max(0, os.fstat(f.fileno()).st_size-1800))
            return f.read().decode(errors='replace')[-900:]
    except OSError:
        return ''


class Runtime:
    def __init__(self):
        self.lock = threading.RLock()
        if __package__:
            from .agx import Jetson, rpc
        else:
            from agx import Jetson, rpc
        self.edge = Jetson(ART, LOG)
        self.rpc = rpc
        self.profile = 'local'
        self.jobs = {}
        self.scene = self.task = ''
        self.folder = None
        self.started = 0
        self.analysis = {}
        self.busy = False
        self.online = False
        self.slot = {}
        self.gpu = ''
        self.slots_at = 0
        self.guard = None
        threading.Thread(target=self.monitor, daemon=True).start()

    def running(self, key):
        return key in self.jobs and self.jobs[key].poll() is None

    def start(self, key, command):
        if self.running(key):
            raise ValueError('进程已在运行')
        with (LOG/('web-'+key+'.log')).open('wb') as log:
            self.jobs[key] = subprocess.Popen(command, stdin=subprocess.DEVNULL,
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

    def stop(self, key):
        if not self.running(key):
            return
        proc = self.jobs[key]
        os.killpg(proc.pid, signal.SIGTERM)
        try:
            proc.wait(6)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait(2)
        self.jobs.pop(key, None)

    def cleanup(self):
        if self.folder:
            (self.folder/'active').unlink(missing_ok=True)
            self.folder = None
        if self.guard:
            self.guard.close()
            self.guard = None

    def monitor(self):
        last = 0
        while True:
            try:
                with self.lock:
                    if self.folder and not self.running('ue'):
                        self.cleanup()
                    if self.folder and not self.running('camera') and time.time()-last > 3:
                        port = 41452 if self.scene == 'flight' else 41451
                        if listening(port):
                            last = time.time()
                            self.start('camera', DOCKER + [
                                'support/optional/jxg_web_server/simulation/workbench/camera.py',
                                '/artifacts/view/'+self.folder.name, self.scene])
                try:
                    self.online = self.running('model') and model_api('/health').get('status') == 'ok'
                except (HTTPException, OSError, ValueError, AttributeError):
                    self.online = False
                if self.online:
                    slots = model_api('/slots')
                    self.slot = {k:slots[0].get(k) for k in ('is_processing','n_ctx','n_prompt_tokens')}
                    self.slot['decoded'] = (slots[0].get('next_token') or [{}])[0].get('n_decoded')
                else:
                    self.slot = {}
            except (HTTPException, OSError, ValueError, IndexError, AttributeError, KeyError, TypeError):
                self.slot = {}
            if time.time()-self.slots_at > 5:
                self.slots_at = time.time()
                try:
                    self.gpu = subprocess.check_output(['nvidia-smi','--query-gpu=name,memory.used,memory.total,utilization.gpu',
                        '--format=csv,noheader'], text=True, timeout=2).replace('NVIDIA GeForce ', '').strip()
                except (OSError, subprocess.SubprocessError):
                    self.gpu = ''
            time.sleep(.7)

    def launch(self, scene):
        if scene not in SCENES or self.running('ue') or self.running('mission'):
            raise ValueError('请先关闭当前场景')
        if listening(41451) or listening(41452):
            raise ValueError('已有独立 AirSim 占用 RPC，先关闭该实例')
        self.cleanup()
        self.guard = (LOG/'desktop-flight.lock').open('a')
        try:
            fcntl.flock(self.guard, fcntl.LOCK_EX | fcntl.LOCK_NB)
            self.scene = scene
            self.started = 0
            self.jobs.pop('mission',None)
            self.task = ''
            self.folder = ART/'view'/str(time.time_ns())
            self.folder.mkdir()
            flight = scene == 'flight'
            config = 'flight.json' if flight else ('vision-2026.json' if scene == '2026' else 'vision.json')
            settings = json.loads((ROOT/'ue'/config).read_text())
            if flight:
                settings['Vehicles']['QuadTest']['Cameras']['follow'] = dict(
                    X=-1.8, Y=0, Z=-.9, Pitch=-25, Yaw=0, Roll=0,
                    CaptureSettings=[dict(ImageType=0,Width=960,Height=540,FOV_Degrees=90)])
            (self.folder/'settings.json').write_text(json.dumps(settings))
            (self.folder/'camera').write_text('follow' if flight else 'survey')
            (self.folder/'active').touch()
            self.start('ue', [str(ROOT/'ue/UE_5.6/Engine/Binaries/Linux/UnrealEditor'),
                str(ROOT/'workspace/QuadAir/QuadAir.uproject'), '/Game/NUEDC/Field_'+SCENES[scene],
                '-game','-settings='+str(self.folder/'settings.json'),'-ddc=NoZenLocalFallback',
                '-RenderOffscreen','-ResX=960','-ResY=540','-vulkan','-NoSound','-NoSplash',
                '-unattended','-stdout','-FullStdOutLogOutput','-ExecCmds=t.MaxFPS 40'])
        except Exception:
            self.cleanup()
            raise

    def camera(self):
        info = read(self.folder/'live.json', {}) if self.folder else {}
        return info if time.time()-info.get('time',0) < 3 and self.running('ue') else {}

    def current(self):
        item = read(ART/'flight/current.json', {})
        run = item.get('run', '')
        if self.started and re.fullmatch(r'[0-9]{19}', run) and int(run) >= self.started:
            return item
        return {}

    def route(self, edge=None):
        with self.lock:
            edge = self.edge.status() if edge is None else edge
            if self.profile == 'local':
                return dict(target='local', online=self.online and self.running('model'), slot=self.slot)
            return dict(target=edge.get('model') or 'edge',
                        online=bool(self.profile=='edge' and edge.get('ready') and not edge['job'].get('running')
                                    and not edge.get('processes') and not edge.get('conflict')),
                        slot=edge.get('slot', {}))

    def guard_idle(self):
        if self.busy or self.running('mission') or self.edge.job.get('running'):
            raise ValueError('任务、推理或设备操作正在执行')
        fd = (ART/'flight/lock').open('a')
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            fd.close()
            raise ValueError('仿真任务占用中') from None
        return fd

    def edge_control(self, body):
        with self.lock:
            action = body['action']
            edge = self.edge.status()
            if body.get('profile') != self.profile:
                raise ValueError('其他窗口已切换工作模式，请刷新')
            guard = self.guard_idle()
            try:
                if action == 'profile':
                    name = body['value']
                    if name not in ('local', 'edge', 'bench'):
                        raise ValueError('未知工作模式')
                    if name != 'local' and not edge['wanted']:
                        self.edge.connect(True)
                    self.profile = name
                    self.analysis = {}
                elif action in ('connect', 'disconnect'):
                    self.edge.connect(action=='connect')
                else:
                    if not edge['connected'] or self.profile=='local':
                        raise ValueError('请先连接并选择 AGX')
                    if self.profile=='bench' and action!='doctor':
                        raise ValueError('实机视图仅允许设备检查')
                    if action=='doctor' and self.profile!='bench':
                        raise ValueError('请先切换至实机监测')
                    if action not in ('model','static','doctor','sitl'):
                        raise ValueError('未知板端操作')
                    if edge.get('slot',{}).get('is_processing') or edge['processes']:
                        raise ValueError('AGX 正在推理或采集，稍后重试')
                    if body.get('target') != self.route(edge)['target']:
                        raise ValueError('模型状态已变化，请重新选择')
                    model = body.get('value') if action=='model' else edge['model']
                    policy = body.get('policy','agent')
                    if policy not in ('adaptive','agent'):
                        raise ValueError('未知调度策略')
                    if action=='model' and model=='auto':
                        choice = edge['recommendation']
                        if choice['reason']=='resident' and body.get('expected')==choice['model']:
                            return {'ok':True, 'reused':choice['model']}
                        if choice['reason']!='capacity' or body.get('expected')!=choice['model']:
                            raise ValueError('模型建议已变化，请重新查看可用内存')
                        model=choice['model']
                    if action=='model' and model!='stop' and edge.get('model') and not edge['ready']:
                        raise ValueError('当前模型正在加载，请先等待就绪或手动停止')
                    if action=='model' and model not in ('8b','30b','stop'):
                        raise ValueError('未知模型')
                    if action in ('static','sitl') and (not edge['ready'] or model not in ('8b','30b')):
                        raise ValueError('请先启动 AGX 模型')
                    self.edge.run(action,model,guard,policy)
                    guard = None
                return {'ok':True}
            finally:
                if guard:
                    guard.close()

    def agent_chat(self, target, body):
        # Only the simulator bridge holding /artifacts/flight/lock may relay calls.
        with self.lock:
            route = self.route()
            if self.profile!='edge' or self.busy or not route['online'] or target!=route['target']:
                raise ValueError('任务绑定的 AGX 模型已不可用')
            with (ART/'flight/lock').open('a') as fd:
                try:
                    fcntl.flock(fd, fcntl.LOCK_EX|fcntl.LOCK_NB)
                except BlockingIOError:
                    pass
                else:
                    raise ValueError('当前没有仿真任务')
            self.busy = True
        try:
            return self.rpc('chat '+target, 105, body)
        finally:
            self.busy = False

    def status(self):
        with self.lock:
            memory = {k:int(v.split()[0]) for k,v in (line.split(':') for line in
                      Path('/proc/meminfo').read_text().splitlines()) if k in ('MemTotal','MemAvailable')}
            sample = self.current()
            run = sample.get('run', '')
            jobs = {k:p.poll() for k,p in self.jobs.items()}
            edge = self.edge.status()
            return dict(scene=self.scene, camera=self.camera(), jobs=jobs,
                **self.route(edge), profile=self.profile, edge=edge, busy=self.busy,
                localOnline=self.online and self.running('model'),
                task=self.task, sample=sample, analysis=self.analysis, events=journal(run),
                result=read(ART/'flight'/run/'result.json') if run else None,
                gpu=self.gpu, cpu=os.getloadavg()[0], cores=os.cpu_count(),
                ram=round((memory['MemTotal']-memory['MemAvailable'])/1048576,1),
                total=round(memory['MemTotal']/1048576,1), disk=round(shutil.disk_usage(ROOT).free/2**30,1),
                logs={k:tail(k) for k in jobs})

    def control(self, body):
        with self.lock:
            action = body['action']
            if self.profile=='bench' or body.get('profile','local')!=self.profile:
                raise ValueError('工作模式已变化或处于实机监测')
            if self.edge.job.get('running'):
                raise ValueError('AGX 操作中')
            if action in ('model','stop-model') and self.profile!='local':
                raise ValueError('请切回本机管理本地模型')
            if action == 'launch':
                self.launch(body['scene'])
            elif action == 'view' and self.folder and body['view'] in ('down','follow'):
                (self.folder/'camera').write_text(body['view'])
            elif action == 'model':
                if listening(8080):
                    raise ValueError('8080 已被占用，请先关闭独立模型服务')
                self.online = False
                self.start('model', [str(ROOT/'inference/serve-local.sh')])
            elif action in ('stop-model','stop-ue'):
                if self.running('mission') or self.busy:
                    raise ValueError('任务或推理执行期间不能关闭服务')
                if action == 'stop-ue':
                    self.stop('ue')
                    self.cleanup()
                else:
                    with self.guard_idle():
                        self.stop('model')
                        self.online = False
            elif action == 'mission':
                task = body['task']
                if task not in TASKS or self.scene != 'flight' or not self.camera().get('landed'):
                    raise ValueError('需要 2025 动力学场景且飞机已落地')
                route = self.route()
                if body.get('target','local')!=route['target']:
                    raise ValueError('模型已变化')
                if self.busy or self.running('mission') or (task == 'agent' and not route['online']):
                    raise ValueError('请等待当前任务结束或模型就绪')
                self.started = time.time_ns()
                self.task = task
                cmd = DOCKER[:4]+['-e','QUAD_SIM_MODEL='+route['target']]+DOCKER[4:]
                self.start('mission', cmd+['support/optional/airsim/bridge.py']+TASKS[task])
            else:
                raise ValueError('不支持此操作')
            return {'ok':True}

    def infer(self, prompt, jpeg, source, target='local'):
        if not isinstance(prompt, str) or not 1 <= len(prompt.strip()) <= 1500:
            raise ValueError('请输入 1 至 1500 字的分析要求')
        with self.lock:
            route = self.route()
            if self.profile=='bench' or target!=route['target'] or not route['online'] or route['slot'].get('is_processing'):
                raise ValueError('所选模型已变化或未就绪')
            guard = self.guard_idle()
            self.busy = True
        try:
            start = time.monotonic()
            payload = {'model':'local','temperature':.1,'max_tokens':640,
                'messages':[{'role':'user','content':[{'type':'text','text':prompt},
                {'type':'image_url','image_url':{'url':'data:image/jpeg;base64,'+jpeg}}]}]}
            data = (model_api('/v1/chat/completions', payload, 75) if target=='local'
                    else self.rpc('chat '+target, 105, payload))
            self.analysis = dict(target=target, prompt=prompt, source=source, answer=data['choices'][0]['message']['content'],
                usage=data.get('usage'), seconds=round(time.monotonic()-start,2), at=time.time())
            return self.analysis
        finally:
            guard.close()
            self.busy = False
