"""Serve a read-only Gazebo world map, synchronized camera images and poses."""
import argparse
import base64
import json
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from live_map import camera_sample, geometry

HERE=Path(__file__).resolve().parent


def telemetry(seed, root):
    state=dict(id=seed,frame=0,pose=None,ids='',t=None,path=[],status='준비 중',reason='')
    if not root.exists():
        return state
    sample=camera_sample(root)
    if sample:
        frame,rgb,pose=sample
        state.update(frame=frame,image=base64.b64encode(rgb).decode(),pose=pose,t=pose['t'],status='주행 중')
    events=root/'events.jsonl'
    if events.exists():
        for line in events.read_text().splitlines():
            try:
                event=json.loads(line)
            except ValueError:
                continue
            if 'ids' in event:
                state['ids']=' '.join(map(str,event['ids']))
    goals=root/'native/center_wall.jsonl'
    if goals.exists():
        for line in reversed(goals.read_bytes().splitlines()[-2:]):
            try:
                state['reason']=json.loads(line)['reason']
                break
            except (ValueError,KeyError):
                continue
    metrics=root/'metrics.json'
    if metrics.is_file():
        state['status']='주행 종료'
    elif (root/'failure.json').is_file():
        state['status']='실행 중단'
    return state


def serve(roots, worlds, remote, bind, port):
    html=(HERE/'live_map.html').read_text().replace('__WORLD_JSON__',json.dumps(worlds,separators=(',',':'))).encode()
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path=='/':
                data,kind=html,'text/html; charset=utf-8'
            elif self.path=='/state':
                rows={}
                if remote and remote.is_file():
                    payload=json.loads(remote.read_bytes())
                    for row in payload['rows']:
                        if row['id'] in worlds and row['id'] not in roots:
                            if time.time()-payload['stamp']>45 and row['status']=='주행 중':
                                row['status']='갱신 대기'
                            rows[row['id']]=row
                rows.update({seed:telemetry(seed,root) for seed,root in roots.items()})
                data,kind=json.dumps(list(rows.values())).encode(),'application/json'
            else:
                self.send_error(404)
                return
            self.send_response(200);self.send_header('Content-Type',kind)
            self.send_header('Cache-Control','no-store');self.send_header('Content-Length',str(len(data)))
            self.end_headers();self.wfile.write(data)
    ThreadingHTTPServer((bind,port),Handler).serve_forever()


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bind',default='127.0.0.1')
    parser.add_argument('--port',type=int,default=8794)
    parser.add_argument('--run',action='append',default=[],metavar='SEED=EPISODE')
    parser.add_argument('--geometry',type=Path,help='Additional remote fixture geometry')
    parser.add_argument('--remote',type=Path,help='Remote telemetry snapshot')
    parser.add_argument('--export',action='store_true',help='Write telemetry snapshot to stdout')
    args=parser.parse_args()
    roots={int(k):Path(v) for k,v in (arg.split('=',1) for arg in args.run)}
    if args.export:
        print(json.dumps(dict(stamp=time.time(),rows=[telemetry(s,p) for s,p in roots.items()])))
    else:
        worlds={int(k):v for k,v in json.loads(args.geometry.read_text()).items()} if args.geometry else {}
        for seed,root in roots.items():
            worlds[seed]=geometry(root/'world/osp_studio.sdf', root/'scene.json')
        serve(roots,worlds,args.remote,args.bind,args.port)
