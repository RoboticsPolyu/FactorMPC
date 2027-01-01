#!/usr/bin/env python3
"""Read-only live dashboard or self-contained, offline CSV replay (stdlib only)."""
import argparse
from reference_interval import reference_end
import csv
import json
import math
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path

TEMPLATE = Path(__file__).with_name("sitl_view.html").read_text(encoding="utf8")


def read_case(folder):
    file = folder / "csv_track.csv"
    flight = folder / "flight.log"
    text = flight.read_text(errors="replace") if flight.exists() else ""
    name = folder / "source.txt"
    title = name.read_text().strip().split(".csv")[0] if name.exists() else folder.name
    rows = []
    if file.exists():
        with file.open() as stream:
            for r in csv.DictReader(stream):
                try:
                    values = [float(r[k]) for k in "unix t_s rx ry rz x y z ground".split()]
                    if not all(map(math.isfinite,values)):
                        continue
                    stamp,t,rx,ry,rz,x,y,z,g = values
                    rows.append([round(stamp,5),r['phase'],round(t,5),
                                 *[round(v,5) for v in (rx,ry,rz-g,x,y,z-g)]])
                except (TypeError,ValueError,KeyError):
                    continue  # last line may still be in flight
    modes = [s.split()[2] for s in text.splitlines() if s.startswith('FCU ') and len(s.split())>=4]
    status = '中止' if 'Traceback' in text or 'STOP ' in text else (
        '已降落并解除武装' if 'landed and disarmed' in text else (modes[-1] if modes else '等待数据'))
    return dict(name=title,run=folder.name,status=status,rows=rows,end=reference_end(folder))


def page(cases):
    return TEMPLATE.replace('/*RUNS*/null',json.dumps(cases,ensure_ascii=False,separators=(',',':')).replace('<','\\u003c'))


def main():
    p=argparse.ArgumentParser()
    p.add_argument('paths',type=Path,nargs='+')
    p.add_argument('--export',type=Path,help='Save offline HTML instead of serving')
    p.add_argument('--port',type=int,default=8765)
    args=p.parse_args()
    if args.export:
        args.export.write_text(page([read_case(d) for d in args.paths]),encoding='utf8')
        return
    root=args.paths[0]
    def latest():
        if (root/'csv_track.csv').exists():
            return root
        files=[f for f in root.glob('sitl-*/flight.log') if (f.parent/'source.txt').exists()]
        return max(files,key=lambda f:f.stat().st_mtime).parent if files else root
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path=='/':
                data,kind=page(None),'text/html'
            elif self.path=='/data':
                data,kind=json.dumps(read_case(latest()),ensure_ascii=False),'application/json'
            else:
                self.send_error(404)
                return
            blob=data.encode()
            self.send_response(200)
            self.send_header('Content-Type',kind+'; charset=utf-8')
            self.send_header('Cache-Control','no-store')
            self.send_header('Content-Length',str(len(blob)))
            self.end_headers()
            self.wfile.write(blob)
        def log_message(self,*args):
            pass
    server=HTTPServer(('127.0.0.1',args.port),Handler)
    print(f'FactorMPC | http://127.0.0.1:{args.port} | {root}',flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()

if __name__=='__main__':
    main()
