"""Station-side append-only flight archives. Only the normalized input contract enters here."""
import base64
from collections import Counter
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import sqlite3
import threading
import time
import uuid
import zipfile

from demo import ROOT, TEXTURES, packets

FIELDS = json.loads((ROOT/'nuedc/fields.json').read_text())
MAX_LINE = 8*1024**2
MIN_FREE = 2*1024**3
TOPIC = re.compile(r'[a-zA-Z0-9_./-]{1,100}')
RUN = re.compile(r'[0-9]{19}')
EVENTS = {'event','log','agent','state','vision','fault','receipt'}


def encode(data):
    return json.dumps(data,allow_nan=False,ensure_ascii=False,separators=(',',':'))


def store(path, data):
    tmp=path.with_suffix('.tmp')
    tmp.write_text(encode(data))
    tmp.replace(path)


def number(x, limit=1e6):
    return type(x) in (float,int) and -limit<=x<=limit


def check(item):
    if not isinstance(item,dict) or not isinstance(item.get('data'),dict):
        raise ValueError('需要带 data 对象的消息')
    name=item.get('topic')
    if not isinstance(name,str) or not TOPIC.fullmatch(name):
        raise ValueError('无效通道')
    t=item.get('t')
    if not number(t,86400) or t<0:
        raise ValueError('t 应为 0 至 86400 秒内的单调接收时间')
    d=item['data']
    if name=='config':
        if (d.get('version')!=1 or str(d.get('field')) not in FIELDS or d.get('frame')!='ENU_FLU'
                or not number(d.get('heading',0)) or not isinstance(d.get('origin',[]),list)
                or len(d.get('origin',[0]*3))!=3 or not all(number(x) for x in d.get('origin',[]))):
            raise ValueError('需要 v1 配置、场地编号和 ENU_FLU 坐标')
    if name=='state' and type(d.get('armed')) is not bool:
        raise ValueError('state.armed 应为布尔值')
    keys={'pose':('x','y','z','roll','pitch','yaw'), 'platform':('x','y','yaw'),
          'setpoint':('x','y','z'), 'power':('voltage',)}.get(name,())
    if any(not number(d.get(k)) for k in keys):
        raise ValueError('无效数据 '+name)
    if name=='pose' and any(not number(d.get(k,0)) for k in ['vx','vy','vz']):
        raise ValueError('速度无效')
    if name=='camera':
        if not isinstance(d.get('jpeg'),str):
            raise ValueError('相机消息需要 jpeg')
        raw=base64.b64decode(d['jpeg'],validate=True)
        if not raw.startswith(b'\xff\xd8\xff') or not raw.endswith(b'\xff\xd9'):
            raise ValueError('无效 JPEG')
    line=encode(item)
    if len(line.encode())>MAX_LINE:
        raise ValueError('单条消息超过 8 MiB')
    return line


def frame(config, data):
    a=config.get('heading',0)
    ox,oy,oz=config.get('origin',[0,0,0])
    c,s=math.cos(a),math.sin(a)
    x,y=data['x'],data['y']
    return dict(x=ox+c*x-s*y,y=oy+s*x+c*y,z=oz+data.get('z',0),yaw=a+data.get('yaw',0))


def connect(path, write=False):
    uri=(path/'log.sqlite').as_uri()+'?mode='+('rwc' if write else 'ro')
    return sqlite3.connect(uri,uri=True,timeout=4,check_same_thread=False)


def snapshot(path, field):
    world=FIELDS[str(field)]
    store(path/'scene.json',world)
    files={p['image'] for m in world['models'] for p in m['parts'] if p['image']}
    shared=path.parent/'prints'
    shared.mkdir(exist_ok=True)
    out=path/'prints'
    out.mkdir()
    hashes={}
    for key in sorted(files):
        src=TEXTURES/(key+'.png')
        digest=hashlib.sha256(src.read_bytes()).hexdigest()
        cached=shared/digest
        if not cached.exists():
            tmp=shared/uuid.uuid4().hex
            shutil.copyfile(src,tmp)
            tmp.replace(cached)
        os.link(cached,out/src.name)
        hashes[key]=digest
    store(path/'textures.json',hashes)


class Flight:
    def __init__(self, root, source, header, hidden=False):
        if shutil.disk_usage(root).free < MIN_FREE:
            raise ValueError('剩余空间不足 2 GiB')
        self.id=str(time.time_ns())
        self.path=root/(('.import-' if hidden else '')+self.id)
        self.path.mkdir(mode=0o700)
        cfg=self.config=header['data']
        self.meta=dict(id=self.id,source=source,field=int(cfg['field']),created=int(self.id)//1000000,
                       status='recording',version=1,channels={},count=0,frames=0,duration=0,
                       simulated=source=='demo' or cfg.get('simulated') is True,
                       gaps=[],distance=0,peak=None,images=0,scenario=str(cfg.get('scenario',''))[:48])
        snapshot(self.path,self.meta['field'])
        store(self.path/'config.json',cfg)
        self.db=connect(self.path,True)
        self.db.executescript('''
        PRAGMA journal_mode=WAL;
        CREATE TABLE messages(id INTEGER PRIMARY KEY,t REAL,topic TEXT,raw TEXT);
        CREATE INDEX channel ON messages(topic,t);
        CREATE INDEX clock ON messages(t);
        CREATE TABLE poses(id INTEGER PRIMARY KEY,t REAL,sample TEXT);
        CREATE TABLE events(id INTEGER PRIMARY KEY,t REAL,event TEXT);''')
        self.last=None
        self.latest={}
        self.counts=Counter()
        self.first=None
        self.flush_at=0
        self.start=header['t']
        self.write(header,check(header))
        self.flush()

    def flush(self):
        self.db.commit()
        self.meta['channels']=dict(self.counts)
        store(self.path/'meta.json',self.meta)
        self.flush_at=time.monotonic()+.2

    def write(self,item,line):
        m=self.meta
        if time.monotonic()>=self.flush_at and shutil.disk_usage(self.path).free<MIN_FREE:
            raise ValueError('剩余空间不足 2 GiB，已中止本次录制')
        topic,d=item['topic'],item['data']
        t=round(item['t']-self.start,9)
        if t<m['duration']:
            raise ValueError('接收时间倒退，请保留传感器时间到 stamp_ns')
        i=self.db.execute('INSERT INTO messages(t,topic,raw) VALUES (?,?,?)',(t,topic,line)).lastrowid
        self.counts[topic]+=1
        m.update(count=i,duration=t)
        if topic in EVENTS:
            value=dict(t=t,id=i,topic=topic,text=str(d.get('text') or d.get('phase') or d.get('code') or
                (('已解锁' if d['armed'] else '已锁定') if topic=='state' else topic))[:240])
            self.db.execute('INSERT INTO events VALUES(?,?,?)',(i,t,encode(value)))
            if topic=='event' and 'phase' in d:
                self.latest['phase']=str(d['phase'])[:60]
        if topic=='camera':
            self.latest.update(camera=i,cameraTime=t)
            m['images']+=1
        if topic=='power':
            self.latest.update(voltage=d['voltage'],powerTime=t)
        if topic in ('platform','setpoint'):
            self.latest[topic]=dict(frame(self.config,d),t=t)
        if topic=='pose':
            p=dict(frame(self.config,d),roll=d['roll'],pitch=d['pitch'],t=t,id=i,**self.latest)
            if self.first is None:
                self.first=p['z']
            p['h']=p['z']-self.first
            p['speed']=math.hypot(d.get('vx',0),d.get('vy',0))
            p['vz']=d.get('vz',0)
            if self.last:
                if t-self.last['t']>.35:
                    m['gaps'].append([self.last['t'],t])
                    p['gap']=True
                else:
                    m['distance']+=math.dist([p[k] for k in 'xyz'],[self.last[k] for k in 'xyz'])
            m['frames']+=1
            m['peak']=max(m['peak'] or 0,p['h'])
            self.db.execute('INSERT INTO poses VALUES (?,?,?)',(i,t,encode(p)))
            self.last=p
        if time.monotonic()>=self.flush_at:
            self.flush()

    def finish(self,status):
        try:
            if status=='complete' and not self.last:
                status='no_pose'
            self.meta['status']=status
            self.meta['ended']=time.time_ns()//1000000
            self.flush()
        finally:
            self.db.close()
        return self.meta


class Recorder:
    def __init__(self,root):
        self.root=Path(root).resolve()
        self.root.mkdir(mode=0o700,parents=True,exist_ok=True)
        self.lock=threading.RLock()
        self.current=self.header=self.worker=None
        self.error=''
        self.stop=threading.Event()
        self.last_id=None
        self.source=None
        self.last_seen=0
        for folder in self.root.iterdir():
            if not RUN.fullmatch(folder.name) or folder.is_symlink():
                continue
            meta=folder/'meta.json'
            if not meta.exists():
                continue
            m=json.loads(meta.read_text())
            if m['status']=='recording':
                # WAL recovery preserves complete transactions from an interrupted stream.
                db=connect(folder,True)
                try:
                    m.update(status='interrupted',channels=dict(db.execute('select topic,count(*) from messages group by topic')),
                             frames=db.execute('select count(*) from poses').fetchone()[0])
                    m['count'],m['duration']=db.execute('select count(*),max(t) from messages').fetchone()
                    m['images']=m['channels'].get('camera',0)
                    m['distance'],m['peak'],m['gaps']=0,None,[]
                    prev=None
                    for raw, in db.execute('select sample from poses order by id'):
                        row=json.loads(raw)
                        if prev:
                            if row.get('gap'):
                                m['gaps'].append([prev['t'],row['t']])
                            else:
                                m['distance']+=math.dist([row[k] for k in 'xyz'],[prev[k] for k in 'xyz'])
                        m['peak']=max(m['peak'] or 0,row['h'])
                        prev=row
                    store(meta,m)
                finally:
                    db.close()

    def folder(self,run):
        p=self.root/run
        if not RUN.fullmatch(run) or p.is_symlink() or not (p/'meta.json').is_file():
            raise ValueError('架次不存在')
        return p

    def library(self):
        return [json.loads((p/'meta.json').read_text()) for p in sorted(self.root.iterdir(),reverse=True)
                if RUN.fullmatch(p.name) and not p.is_symlink() and (p/'meta.json').is_file()]

    def status(self):
        with self.lock:
            active=self.current
            return dict(source=self.source,run=active.id if active else None,last=self.last_id,error=self.error,
                        age=round(time.monotonic()-self.last_seen,2) if active else None,
                        latest=active.last if active else None,count=active.meta['count'] if active else 0)

    def close(self,status):
        with self.lock:
            item=self.current
            self.current=None
            if item:
                item.finish(status)
                self.last_id=item.id
            self.header=None

    def feed(self,items,source):
        with self.lock:
            if self.source and self.source!=source:
                raise ValueError('已有其他录制源')
            for item in items:
                line=check(item)
                topic=item['topic']
                if topic=='config':
                    if self.current:
                        raise ValueError('本架次尚未锁定')
                    self.header=item
                elif not self.header:
                    raise ValueError('缺少 config')
                elif not self.current:
                    if topic!='state' or not item['data']['armed']:
                        raise ValueError('每架次应由 armed=true 开始')
                    self.current=Flight(self.root,source,self.header)
                    self.current.start=item['t']
                    self.source=source
                if self.current:
                    self.current.write(item,line)
                    self.last_seen=time.monotonic()
                    if topic=='state' and not item['data']['armed']:
                        header=self.header
                        self.close('complete')
                        self.header=header

    def demo(self,year,gap,count):
        if str(year) not in FIELDS or type(gap) is not bool or type(count) is not int or count not in (1,2):
            raise ValueError('无效演示配置')
        with self.lock:
            if self.source:
                raise ValueError('请等待当前录制结束')
            self.stop.clear()
            self.source='demo'
            self.header=None
            self.error=''
            def run():
                try:
                    for _ in range(count):
                        start=None
                        for item in packets(int(year),gap):
                            if start is None:
                                start=time.monotonic()
                            if self.stop.wait(max(0,start+item['t']-time.monotonic())):
                                return
                            self.feed([item],'demo')
                        if self.stop.is_set():
                            break
                except Exception as exc:
                    self.error=str(exc)[:300]
                finally:
                    with self.lock:
                        try:
                            self.close('interrupted')
                        finally:
                            self.source=None
            self.worker=threading.Thread(target=run,daemon=True)
            self.worker.start()

    def ingest_file(self,lines):
        # Stage an import so malformed or incomplete uploads cannot pollute the library.
        with self.lock:
            if self.source:
                raise ValueError('正在录制，请稍后导入')
            self.source='import'
        item=None
        try:
            header=next(lines,None)
            check(header)
            if header['topic']!='config':
                raise ValueError('首行必须是 config')
            item=Flight(self.root,'import',header,True)
            ended=False
            for obj in lines:
                line=check(obj)
                if ended:
                    raise ValueError('单个文件只能导入一个架次')
                if item.meta['count']==1:
                    if obj['topic']!='state' or not obj['data']['armed']:
                        raise ValueError('缺少解锁记录')
                    item.start=obj['t']
                if obj['topic']=='config':
                    raise ValueError('架次内配置重复')
                item.write(obj,line)
                ended=obj['topic']=='state' and not obj['data']['armed']
            if item.meta['count']<2:
                raise ValueError('空架次')
            item.finish('complete' if ended else 'interrupted')
            item.path.rename(self.root/item.id)
            self.last_id=item.id
            return item.meta
        finally:
            if item:
                item.db.close()
                if item.path.exists():
                    shutil.rmtree(item.path)
            self.source=None


def export(path,stream,raw=False):
    db=connect(path)
    try:
        def write(f):
            for (line,) in db.execute('select raw from messages order by id'):
                f.write((line+'\n').encode())
        if raw:
            write(stream)
            return
        with zipfile.ZipFile(stream,'w',allowZip64=True) as z:
            for name in ('meta.json','config.json','scene.json','textures.json'):
                z.write(path/name,name)
            for file in sorted((path/'prints').glob('*.png')):
                z.write(file,'prints/'+file.name)
            for table,col,key in [('poses','sample','timeline'),('events','event','events')]:
                with z.open(key+'.jsonl','w',force_zip64=True) as out:
                    for (data,) in db.execute(f'select {col} from {table} order by id'):
                        out.write((data+'\n').encode())
            with z.open('messages.jsonl','w',force_zip64=True) as out:
                write(out)
            for i,line in db.execute("select id,raw from messages where topic='camera'"):
                z.writestr(f'camera/{i}.jpg',base64.b64decode(json.loads(line)['data']['jpeg']))
    finally:
        db.close()
