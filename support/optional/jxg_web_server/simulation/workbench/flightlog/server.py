"""Independent loopback flight journal. No simulator, vehicle or SSH command surface."""
from contextlib import closing
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit, parse_qs
import argparse
import base64
import fcntl
import json
import os
import re
import secrets
import signal
import sqlite3

from archive import Recorder, ROOT, connect, encode, export, MAX_LINE

WEB=ROOT.parent/'web'
STATIC={'index.html':'flight-log.html', 'flight-log.html':'flight-log.html',
        'js/replay-slice.js':'js/replay-slice.js',
        'js/flight-log.js':'js/flight-log.js', 'css/flight-ui.css':'css/flight-ui.css',
        'css/flight-log.css':'css/flight-log.css'}
for name in ['scene','lighting','hall','finishes','photometry','sensor']:
    asset='brain/js/gazebo-'+name+'.js'
    STATIC[asset]=asset
for name in ['three.module.js','three.core.js','addons/controls/OrbitControls.js']:
    STATIC['vendor/three/'+name]='vendor/three/'+name
MIMES={'.css':'text/css','.js':'text/javascript','.html':'text/html','.png':'image/png'}


INFERENCE_TOPICS=('agent','vision','llm','vlm','inference','analysis','request','decision','dispatch','resolved')


def inferences(db,after,end):
    # Read the original messages as legacy event summaries have no payload.
    marks=','.join('?' for _ in INFERENCE_TOPICS)
    rows=db.execute(f'select t,topic,raw from messages where id>? and id<=? and topic in ({marks}) order by id',
                    (after,end,*INFERENCE_TOPICS))
    for t,topic,raw in rows:
        data=json.loads(raw)['data']
        # Large image/tensor attachments belong in the raw message export.
        if len(raw)>8192:
            data={k:(v if len(encode(v))<=1536 else encode(v)[:1536]+'…')
                  for k,v in data.items() if k in ('status','code','event','request_id','model','text','prompt',
                    'answer','input','output','response','result','decision','candidates','selected','seconds')}
        yield dict(t=t,topic=topic,data=data)


def lines(stream,n):
    while n:
        line=stream.readline(min(n,MAX_LINE+2))
        if not line or len(line)>MAX_LINE+1:
            raise ValueError('数据不完整或消息超过 8 MiB')
        n-=len(line)
        if line.strip():
            yield json.loads(line)


class Handler(BaseHTTPRequestHandler):
    def log_message(self,*args):
        pass

    @property
    def recorder(self):
        return self.server.recorder

    def local(self):
        return self.headers.get('Host') in ('localhost:'+str(self.server.server_port),
                                             '127.0.0.1:'+str(self.server.server_port))

    def headers_for(self,mime,code=200,n=None,filename=None):
        self.send_response(code)
        self.send_header('Content-Type',mime)
        self.send_header('Cache-Control','no-store')
        self.send_header('X-Content-Type-Options','nosniff')
        self.send_header('Content-Security-Policy',"frame-ancestors 'self' http://127.0.0.1:18771 http://localhost:18771")
        if filename:
            self.send_header('Content-Disposition','attachment; filename="'+filename+'"')
        if n is not None:
            self.send_header('Content-Length',str(n))
        self.end_headers()

    def send(self,data,mime='application/json; charset=utf-8',code=200):
        raw=data if isinstance(data,bytes) else encode(data).encode()
        self.headers_for(mime,code,len(raw))
        self.wfile.write(raw)

    def file(self,p):
        if p.is_symlink() or not p.is_file():
            return self.send_error(404)
        self.send(p.read_bytes(),MIMES.get(p.suffix,'application/json'))

    def do_GET(self):
        if not self.local():
            return self.send_error(403)
        url=urlsplit(self.path)
        path=url.path
        args=parse_qs(url.query)
        rec=self.recorder
        try:
            if path=='/' or path[1:] in STATIC:
                return self.file(WEB/STATIC[path[1:] or 'index.html'])
            if path=='/api/status':
                return self.send(rec.status())
            if path=='/api/flights':
                return self.send(rec.library())
            match=re.fullmatch(r'/api/flights/([0-9]{19})/(.*)',path)
            if not match:
                return self.send_error(404)
            run,action=match.groups()
            folder=rec.folder(run)
            if action in ('scene.json','meta.json','config.json') or re.fullmatch(r'prints/[A-Za-z0-9_]+\.png',action):
                return self.file(folder/action)
            if action in ('archive.zip','messages.jsonl'):
                if json.loads((folder/'meta.json').read_text())['status']=='recording':
                    raise ValueError('归档完成后可导出')
                raw=action=='messages.jsonl'
                self.headers_for('application/x-ndjson' if raw else 'application/zip',
                                 filename='flight-'+run+('.jsonl' if raw else '.zip'))
                return export(folder,self.wfile,raw=raw)
            with closing(connect(folder)) as db:
                if action=='timeline':
                    after=max(0,int(args.get('after',['0'])[0]))
                    db.execute('BEGIN')
                    stop=db.execute('select coalesce(max(id),0) from messages').fetchone()[0]
                    end=min(stop,after+8192)
                    def select(table,col):
                        query=f'select {col} from {table} where id>? and id<=? order by id'
                        return [json.loads(row[0]) for row in db.execute(query,(after,end))]
                    images=[dict(id=i,t=t) for i,t in db.execute(
                        "select id,t from messages where topic='camera' and id>? and id<=? order by id",(after,end))]
                    return self.send(dict(poses=select('poses','sample'),events=select('events','event'),
                                          images=images,inferences=list(inferences(db,after,end)),more=end<stop,next=end,
                                          meta=json.loads((folder/'meta.json').read_text())))
                if action=='sample':
                    channel=args.get('topic',['pose'])[0]
                    t=float(args.get('t',['0'])[0])
                    row=db.execute('select id,raw from messages where topic=? and t<=? order by t desc,id desc limit 1',(channel,t)).fetchone()
                    if row and channel=='camera':
                        return self.send(dict(id=row[0],topic='camera',bytes=len(row[1])))
                    return self.send(dict(id=row[0],message=json.loads(row[1])) if row else {})
                if action.startswith('camera/'):
                    row=db.execute("select raw from messages where topic='camera' and id=?",(int(action[7:]),)).fetchone()
                    if row:
                        return self.send(base64.b64decode(json.loads(row[0])['data']['jpeg']),'image/jpeg')
            self.send_error(404)
        except (BrokenPipeError,ConnectionResetError):
            pass
        except (OSError,KeyError,ValueError,OverflowError,sqlite3.Error) as exc:
            self.send(dict(error=str(exc)),code=400)

    def do_POST(self):
        if not self.local():
            return self.send_error(403)
        rec=self.recorder
        push=self.path=='/api/packets'
        if push:
            if 'Origin' in self.headers or not secrets.compare_digest(self.headers.get('Authorization','').encode(),
                                                                      self.server.auth):
                return self.send_error(403)
        elif self.headers.get('Origin')!='http://'+self.headers['Host']:
            return self.send_error(403)
        try:
            self.connection.settimeout(20)
            n=int(self.headers.get('Content-Length','0'))
            if n<=0 or n>(512*1024**2 if self.path=='/api/import' else 16*1024**2 if push else 8192):
                raise ValueError('无效请求大小，单次导入上限 512 MiB')
            if self.path=='/api/import':
                return self.send(rec.ingest_file(lines(self.rfile,n)))
            if push:
                batch=list(lines(self.rfile,n))
                with rec.lock:
                    rec.feed(batch,'stream')
                    if not rec.current:
                        rec.source=None
                return self.send(rec.status())
            body=json.loads(self.rfile.read(n))
            if self.path=='/api/demo':
                rec.demo(body['field'],body.get('gap',False),body.get('count',1))
            elif self.path=='/api/stop':
                with rec.lock:
                    if rec.source=='demo':
                        rec.stop.set()
                    elif rec.source=='stream':
                        rec.close('interrupted')
                        rec.source=None
            else:
                return self.send_error(404)
            self.send(rec.status())
        except (OSError,KeyError,ValueError,TypeError,OverflowError,RecursionError,sqlite3.Error) as exc:
            self.send(dict(error=str(exc)),code=400)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--port',type=int,default=18774)
    parser.add_argument('--root',type=Path,default=Path.cwd()/'flight-logs')
    args=parser.parse_args()
    os.umask(0o077)
    args.root.mkdir(mode=0o700,parents=True,exist_ok=True)
    lock=(args.root/'.lock').open('a')
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    token=args.root/'.ingest-token'
    if not token.exists():
        token.write_text(secrets.token_hex(32))
    with ThreadingHTTPServer(('127.0.0.1',args.port),Handler) as server:
        server.auth=('Bearer '+token.read_text().strip()).encode()
        server.recorder=Recorder(args.root)
        signal.signal(signal.SIGTERM,signal.default_int_handler)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            server.recorder.stop.set()
            server.recorder.close('interrupted')


if __name__=='__main__':
    main()
