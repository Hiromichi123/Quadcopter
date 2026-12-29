from contextlib import closing
from io import BytesIO
from http.client import HTTPConnection
from http.server import ThreadingHTTPServer
from threading import Thread
from PIL import Image
import base64
import hashlib
import json
import math
import tempfile
import unittest
import zipfile
from pathlib import Path

from archive import Recorder, connect, export
from demo import packets
from server import Handler, inferences


def row(t,kind,**data):
    return dict(t=t,topic=kind,data=data)


def stream():
    return [row(9,'config',version=1,field=2024,frame='ENU_FLU',origin=[.5,0,.1],heading=math.pi/2),
            row(10,'state',armed=True),
            row(10,'pose',x=1,y=0,z=0,roll=.1,pitch=-.2,yaw=.3),
            row(10.01,'custom/sensor',value=[7,8]),
            row(10.1,'pose',x=1,y=0,z=.8,roll=.1,pitch=-.2,yaw=.5),
            row(10.9,'pose',x=2,y=0,z=.8,roll=0,pitch=0,yaw=.5),
            row(11,'state',armed=False)]


class TestArchive(unittest.TestCase):
    def setUp(self):
        folder=tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root=Path(folder.name)
        self.rec=Recorder(self.root)

    def test_segments_and_transforms(self):
        data=stream()
        self.rec.feed(data+data[1:],'stream')
        logs=self.rec.library()
        self.assertEqual(len(logs),2)
        self.assertNotEqual(logs[0]['id'],logs[1]['id'])
        for m in logs:
            self.assertEqual(m['status'],'complete')
            self.assertEqual(m['count'],7)
            self.assertEqual(m['gaps'],[[.1,.9]])
            self.assertAlmostEqual(m['distance'],.8)
            with closing(connect(self.rec.folder(m['id']))) as db:
                p=json.loads(db.execute('select sample from poses order by id limit 1').fetchone()[0])
            self.assertAlmostEqual(p['x'],.5)
            self.assertAlmostEqual(p['y'],1)
            self.assertAlmostEqual(p['yaw'],math.pi/2+.3)
            self.assertEqual(p['t'],0)

    def test_recovery(self):
        self.rec.feed(stream()[:-1],'stream')
        self.rec.current.flush()
        self.rec.current.db.close()
        restored=Recorder(self.root).library()[0]
        self.assertEqual(restored['status'],'interrupted')
        self.assertEqual(restored['frames'],3)
        self.assertEqual(restored['gaps'],[[.1,.9]])

    def test_invalid_import_never_published(self):
        for invalid in (row(11,'state',armed=0),row(9,'log'),row(12,'camera',jpeg='bad'),
                        row(11,'pose',x=float('inf')),row(10.95,'config',field=2000)):
            with self.assertRaises(ValueError):
                self.rec.ingest_file(iter(stream()[:-1]+[invalid]))
        self.assertFalse(self.rec.library())

    def test_import_export(self):
        m=self.rec.ingest_file(iter(stream()))
        out=BytesIO()
        export(self.rec.folder(m['id']),out,True)
        self.assertEqual([json.loads(d) for d in out.getvalue().splitlines()],stream())
        again=self.rec.ingest_file(map(json.loads,out.getvalue().splitlines()))
        self.assertEqual(m['channels'],again['channels'])
        self.assertEqual(again['duration'],1)

    def test_partial_and_missing_poses(self):
        self.assertEqual(self.rec.ingest_file(iter(stream()[:-1]))['status'],'interrupted')
        self.assertEqual(self.rec.ingest_file(iter([*stream()[:2],stream()[-1]]))['status'],'no_pose')
        for path in ['..','/tmp','123']:
            with self.assertRaises(ValueError):
                self.rec.folder(path)

    def test_inference_times_and_incremental_pages(self):
        rows=stream()
        rows[-1:-1]=[row(10.95,'agent',status='running',prompt='定位'),
                     row(10.96,'imu',accel=[1,2,3]),
                     row(10.98,'inference',answer='已定位',attachment='x'*9000)]
        item=self.rec.ingest_file(iter(rows))
        with closing(connect(self.rec.folder(item['id']))) as db:
            first=list(inferences(db,0,7))
            second=list(inferences(db,7,item['count']))
            self.assertEqual(first,[dict(t=.95,topic='agent',data=dict(status='running',prompt='定位'))])
            self.assertEqual(second,[dict(t=.98,topic='inference',data=dict(answer='已定位'))])
            self.assertEqual(first+second,list(inferences(db,0,item['count'])))

    def test_loopback_stream(self):
        with ThreadingHTTPServer(('127.0.0.1',0),Handler) as service:
            service.recorder=self.rec
            service.auth=b'Bearer test-only'
            worker=Thread(target=service.serve_forever,kwargs={'poll_interval':.03})
            worker.start()
            try:
                def request(path,rows=None,headers=None,expected=200):
                    with closing(HTTPConnection(*service.server_address,timeout=3)) as client:
                        data=b'\n'.join(json.dumps(r).encode() for r in rows) if rows else None
                        client.request('POST' if data else 'GET',path,data,headers or {})
                        res=client.getresponse()
                        self.assertEqual(res.status,expected)
                        return json.loads(res.read()) if expected==200 else None
                auth={'Authorization':'Bearer test-only'}
                request('/api/packets',stream(),expected=403)
                request('/api/packets',stream(),dict(auth,Origin='http://example.invalid'),403)
                self.assertEqual(request('/api/flights'),[])
                first=request('/api/packets',stream()[:3],auth)
                self.assertEqual(first['count'],3)
                base='/api/flights/'+first['run']+'/'
                request(base+'archive.zip',expected=400)
                request('/api/packets',stream()[3:],auth)
                timeline=request(base+'timeline?after=3')
                self.assertEqual([p['id'] for p in timeline['poses']],[5,6])
                self.assertEqual(timeline['meta']['status'],'complete')
                self.assertEqual(request(base+'sample?topic=custom%2Fsensor&t=1')['message'],stream()[3])
                self.assertEqual(request(base+'sample?topic=custom%2Fsensor&t=0'),{})
            finally:
                service.shutdown()
                worker.join()

    def verify_bundle(self,z,year,original):
        self.assertIsNone(z.testzip())
        m=json.loads(z.read('meta.json'))
        data=list(map(json.loads,z.read('messages.jsonl').splitlines()))
        self.assertEqual(len(data),m['count'])
        self.assertEqual(data,json.loads(json.dumps(original)))
        poses=list(map(json.loads,z.read('timeline.jsonl').splitlines()))
        self.assertEqual(len(poses),223)
        for p in poses:
            sample=data[p['id']-1]
            self.assertEqual(sample['t'],p['t'])
            for k in ('x','y','z','roll','pitch','yaw'):
                self.assertEqual(p[k],sample['data'][k])
        self.assertEqual(len([n for n in z.namelist() if n.endswith('.jpg')]),61)
        for i,d in enumerate(data,1):
            if d['topic']=='camera':
                img=z.read(f'camera/{i}.jpg')
                self.assertEqual(base64.b64decode(d['data']['jpeg']),img)
                with Image.open(BytesIO(img)) as frame:
                    frame.load()
                    self.assertEqual(frame.size,(320,240))
        self.assertEqual(json.loads(z.read('scene.json'))['year'],year)
        for name,digest in json.loads(z.read('textures.json')).items():
            self.assertEqual(hashlib.sha256(z.read('prints/'+name+'.png')).hexdigest(),digest)

    def test_full_bundle(self):
        for year in [2024,2025,2026]:
            original=list(packets(year,True))
            m=self.rec.ingest_file(iter(original))
            self.assertEqual(m['frames'],223)
            self.assertEqual(m['images'],61)
            self.assertEqual(m['channels']['imu'],1201)
            out=BytesIO()
            export(self.rec.folder(m['id']),out)
            with zipfile.ZipFile(out) as z:
                self.verify_bundle(z,year,original)

if __name__=='__main__':
    unittest.main()
