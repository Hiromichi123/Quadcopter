"""Loopback companion for the Docker-hosted JXG UI. Run from the quad-sim deployment root."""
import base64
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from http.client import HTTPException
import json
import os
import re
import secrets
import shutil
import subprocess
import threading
import time

from runtime import Runtime, ART, LOG, journal, read

LIBRARY = ART/'recordings'
ORIGINS = {'http://127.0.0.1:18771','http://localhost:18771'}
MAX_BYTES = 2*1024*1024
record_lock = threading.Lock()
active = {}


def source_of(body):
    source = body['source']
    if source not in ('gazebo','airsim'):
        raise ValueError('未知画面来源')
    return source


def image_of(body):
    data = base64.b64decode(body['jpeg'], validate=True)
    if not data.startswith(b'\xff\xd8\xff') or not data.endswith(b'\xff\xd9'):
        raise ValueError('无效 JPEG')
    return data


def library():
    rows = []
    for root, kind in [(LIBRARY,'record'),(ART/'flight','flight')]:
        for folder in root.iterdir():
            if not re.fullmatch(r'\d{19}', folder.name) or folder.is_symlink():
                continue
            if not (folder/'trace.jsonl').is_file():
                continue
            name = read(folder/'meta.json', {}).get('source','AirSim · 任务')
            if kind=='flight' and name=='AirSim · 任务' and (ART/'agent'/('flight-'+folder.name+'.jsonl')).is_file():
                name = 'AirSim · Agent'
            name = {'gazebo':'Gazebo · 录制','airsim':'AirSim · 录制'}.get(name,name)
            result = read(folder/'result.json', {}) if kind=='flight' else {}
            outcome = (result.get('status') or result.get('phase')) if isinstance(result,dict) else None
            rows.append(dict(id=kind+'/'+folder.name, name=name, time=int(folder.name)//10**6,
                             outcome=outcome))
    return sorted(rows, key=lambda item:item['time'], reverse=True)


def replay(kind, run):
    path = (LIBRARY if kind=='record' else ART/'flight')/run
    if path.is_symlink():
        raise ValueError('无效录制目录')
    rows = []
    with (path/'trace.jsonl').open() as f:
        for line in f:
            if line.endswith('\n'):
                rows.append(json.loads(line))
    return dict(rows=rows, events=journal(run,replay=True) if kind=='flight' else [],
                result=read(path/'result.json'), meta=read(path/'meta.json', {}))


def record(body):
    with record_lock:
        now = time.monotonic()
        for token in list(active):
            if now-active[token]['last'] > 60:
                del active[token]
        if body['action'] == 'start':
            if runtime.profile=='bench':
                raise ValueError('实机监测不录制仿真画面')
            if active:
                raise ValueError('另一窗口正在录制')
            run, token = str(time.time_ns()), secrets.token_hex(16)
            folder = LIBRARY/run
            source = source_of(body)
            folder.mkdir()
            (folder/'meta.json').write_text(json.dumps(dict(source=source)))
            active[token] = dict(folder=folder, source=source, count=0, start=now, last=now,
                                 analysis=runtime.analysis.get('at'))
            return dict(token=token, id='record/'+run)
        key = body['token']
        if key not in active:
            raise ValueError('录制会话已结束')
        item = active[key]
        if body['action'] == 'stop':
            del active[key]
            return dict(count=item['count'])
        if body['action'] != 'frame' or source_of(body) != item['source']:
            raise ValueError('画面来源发生变化，请重新录制')
        i, folder = item['count'], item['folder']
        if i >= 7200 or shutil.disk_usage(folder).free < 4*2**30:
            del active[key]
            raise ValueError('已达到录制上限或磁盘剩余不足 4 GiB')
        jpeg = image_of(body)
        snap = body['telemetry']
        if len(json.dumps(snap)) > 65536:
            raise ValueError('遥测数据过大')
        row = dict(t=round(now-item['start'],3), i=i, telemetry=snap, target=runtime.route()['target'])
        if runtime.profile=='edge':
            edge=runtime.edge.status()
            row['agx']={k:edge.get(k) for k in ('connected','age','stats','model','slot')}
        if item['source'] == 'airsim':
            row.update(camera=runtime.camera(), sample=runtime.current() if runtime.running('mission') else {})
        if runtime.analysis and runtime.analysis['source'] == item['source'] and runtime.analysis['at'] != item.get('analysis'):
            row['analysis'] = runtime.analysis
            item['analysis'] = row['analysis']['at']
        (folder/f'{i}.jpg').write_bytes(jpeg)
        with (folder/'trace.jsonl').open('a') as f:
            f.write(json.dumps(row, ensure_ascii=False, allow_nan=False)+'\n')
        item.update(last=now, count=i+1)
        return dict(count=i+1, t=row['t'])


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def allowed(self, write=False):
        host = self.headers.get('Host')
        origin = self.headers.get('Origin')
        return (host in ('127.0.0.1:18773','localhost:18773') and
                (origin in ORIGINS or (not write and origin is None)))

    def send(self, obj, code=200):
        binary = isinstance(obj, bytes)
        data = obj if binary else json.dumps(obj, ensure_ascii=False, allow_nan=False).encode()
        self.send_response(code)
        if self.headers.get('Origin') in ORIGINS:
            self.send_header('Access-Control-Allow-Origin',self.headers['Origin'])
            self.send_header('Access-Control-Allow-Headers','Content-Type')
            self.send_header('Access-Control-Allow-Methods','GET, POST, OPTIONS')
        self.send_header('Cache-Control','no-store')
        self.send_header('X-Content-Type-Options','nosniff')
        self.send_header('Content-Type',('image/png' if data.startswith(b'\x89PNG') else 'image/jpeg') if binary else 'application/json; charset=utf-8')
        self.send_header('Content-Length',str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_OPTIONS(self):
        self.send({} if self.allowed(True) else {'error':'origin'}, 200 if self.allowed(True) else 403)

    def do_GET(self):
        if not self.allowed():
            return self.send_error(403)
        try:
            path = self.path.split('?')[0]
            if path == '/status':
                return self.send(runtime.status())
            if path == '/routing':
                return self.send(dict(profile=runtime.profile, **runtime.route()))
            if path == '/edge/grid.png':
                peer = runtime.edge.status()
                if runtime.profile=='edge' and peer.get('grid'):
                    return self.send((runtime.edge.folder/peer['gridRun']/'grid.png').read_bytes())
            if path == '/live.jpg':
                with runtime.lock:
                    if runtime.camera():
                        return self.send((runtime.folder/'live.jpg').read_bytes())
            if path == '/library':
                return self.send(library())
            match = re.fullmatch(r'/(flight|record)/([0-9]{19})(?:/([0-9]{1,6})\.jpg)?',path)
            if match:
                kind, run, index = match.groups()
                if index is None:
                    return self.send(replay(kind, run))
                folder = (LIBRARY if kind=='record' else ART/'flight')/run
                frame = folder/(index+'.jpg')
                if not frame.is_symlink() and not folder.is_symlink():
                    return self.send(frame.read_bytes())
            self.send({'error':'暂无画面'}, 404)
        except (BrokenPipeError, ConnectionResetError):
            pass
        except (OSError, ValueError, KeyError) as exc:
            self.send({'error':str(exc)},400)

    def do_POST(self):
        relay = re.fullmatch(r'/agent/(8b|30b)/v1/chat/completions', self.path)
        if (not self.allowed(not relay) or (relay and self.headers.get('Origin') is not None)
                or self.headers.get_content_type() != 'application/json'):
            return self.send_error(403)
        try:
            length = int(self.headers['Content-Length'])
            if not 0 < length <= (5*1024**2 if relay else MAX_BYTES):
                raise ValueError('请求过大')
            body = json.loads(self.rfile.read(length))
            if not isinstance(body,dict):
                raise ValueError('期待 JSON 对象')
            if relay:
                return self.send(runtime.agent_chat(relay[1],body))
            if self.path == '/edge':
                with record_lock:
                    if body.get('action')=='profile' and any(time.monotonic()-i['last']<=60 for i in active.values()):
                        raise ValueError('切换前请先停止录制')
                    return self.send(runtime.edge_control(body))
            if self.path == '/control':
                return self.send(runtime.control(body))
            if self.path == '/infer':
                image_of(body)
                return self.send(runtime.infer(body['prompt'],body['jpeg'],source_of(body),body.get('target','local')))
            if self.path == '/record':
                return self.send(record(body))
            self.send({'error':'未知接口'},404)
        except (OSError, ValueError, KeyError, IndexError, TypeError, HTTPException, subprocess.SubprocessError) as exc:
            self.send({'error':str(exc)},400)


if __name__ == '__main__':
    os.umask(0o077)
    (ART/'flight').mkdir(parents=True,exist_ok=True)
    LIBRARY.mkdir(exist_ok=True)
    LOG.mkdir(exist_ok=True)
    server = ThreadingHTTPServer(('127.0.0.1',18773), Handler)
    runtime = Runtime()
    from renderer import serve
    serve(server)
