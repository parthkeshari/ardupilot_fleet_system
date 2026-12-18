"""Tiny live viewer for the skysim backend (skysim itself has no window).

Serves one HTML page and proxies skysim's REST API so the browser avoids CORS.
Run on its own:  python -m ardupilot_fleet.viewer [--port 8700] [--skysim-port 8642]
"""

import argparse
import threading
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PAGE = r"""<!doctype html><meta charset=utf-8><title>Fleet viewer</title>
<style>
body{margin:0;font:13px system-ui,sans-serif;background:#10141a;color:#d8dee9;display:flex;height:100vh}
#map{flex:1;min-width:0;position:relative}canvas{position:absolute;inset:0;width:100%;height:100%;display:block}
#side{width:300px;padding:10px;overflow:auto;border-left:1px solid #2a3140}
.row{display:flex;align-items:center;gap:6px;margin:2px 0}.bar{height:8px;background:#4c9;border-radius:2px}
.bad{color:#f66}.dim{color:#7a8599}h3{margin:6px 0}
</style>
<div id=map><canvas id=c></canvas></div>
<div id=side><h3>skysim fleet</h3><div id=stats class=dim>connecting...</div><div id=list></div></div>
<script>
const c=document.getElementById('c'),g=c.getContext('2d');
let veh=[],met={},trails={};
function fit(){c.width=c.clientWidth*devicePixelRatio;c.height=c.clientHeight*devicePixelRatio}
addEventListener('resize',()=>{fit();draw()});fit();
async function poll(){
  try{
    veh=await (await fetch('/api/vehicles')).json();
    met=await (await fetch('/api/metrics')).json();
    for(const v of veh){const t=trails[v.id]=trails[v.id]||[];t.push([v.pos_ned[1],v.pos_ned[0]]);if(t.length>300)t.shift()}
  }catch(e){met={error:1}}
  draw();setTimeout(poll,200)
}
function draw(){
  if(c.width!==c.clientWidth*devicePixelRatio||c.height!==c.clientHeight*devicePixelRatio)fit();
  const W=c.width,H=c.height;g.clearRect(0,0,W,H);
  const st=document.getElementById('stats'),li=document.getElementById('list');
  if(met.error||!veh.length){st.textContent='no data from skysim';return}
  st.innerHTML=`sim ${met.sim_time_s}s | tick p99 ${met.tick_p99_us}us<br>${veh.length} vehicles, `+
    `${veh.filter(v=>v.connected).length} connected, ${veh.filter(v=>v.frozen).length} frozen`;
  let x0=1e9,x1=-1e9,y0=1e9,y1=-1e9;
  for(const v of veh){x0=Math.min(x0,v.pos_ned[1]);x1=Math.max(x1,v.pos_ned[1]);y0=Math.min(y0,v.pos_ned[0]);y1=Math.max(y1,v.pos_ned[0])}
  const pad=6,sx=(W*0.9)/Math.max(x1-x0+2*pad,10),sy=(H*0.9)/Math.max(y1-y0+2*pad,10),s=Math.min(sx,sy);
  const ox=W/2-s*(x0+x1)/2,oy=H/2+s*(y0+y1)/2;
  const X=e=>ox+s*e,Y=n=>oy-s*n;
  g.strokeStyle='#1d2531';g.lineWidth=1;
  const step=s*10>40?10:s*50>40?50:100;
  for(let e=Math.floor((x0-pad)/step)*step;e<x1+pad;e+=step){g.beginPath();g.moveTo(X(e),0);g.lineTo(X(e),H);g.stroke()}
  for(let n=Math.floor((y0-pad)/step)*step;n<y1+pad;n+=step){g.beginPath();g.moveTo(0,Y(n));g.lineTo(W,Y(n));g.stroke()}
  g.fillStyle='#3a4458';g.font=`${11*devicePixelRatio}px sans-serif`;g.fillText(`grid ${step} m   N up, E right`,10,H-10);
  const maxAlt=Math.max(5,...veh.map(v=>-v.pos_ned[2]));
  li.innerHTML='';
  for(const v of veh){
    const alt=-v.pos_ned[2],t=trails[v.id];
    g.strokeStyle='#3b5b7a';g.beginPath();t.forEach((p,i)=>i?g.lineTo(X(p[0]),Y(p[1])):g.moveTo(X(p[0]),Y(p[1])));g.stroke();
    const hue=200-Math.min(1,alt/maxAlt)*160;
    g.fillStyle=v.frozen?'#f66':`hsl(${hue},80%,60%)`;
    g.beginPath();g.arc(X(v.pos_ned[1]),Y(v.pos_ned[0]),(4+Math.min(alt,30)*0.2)*devicePixelRatio,0,7);g.fill();
    g.fillStyle='#d8dee9';g.fillText(v.id,X(v.pos_ned[1])+7*devicePixelRatio,Y(v.pos_ned[0])-5*devicePixelRatio);
    const bad=(v.midair_collisions||v.building_contacts)?' bad':'';
    li.innerHTML+=`<div class="row${bad}"><span style=width:22px>${v.id}</span>`+
      `<div class=bar style="width:${Math.max(2,alt/maxAlt*120)}px"></div><span>${alt.toFixed(1)} m</span>`+
      `<span class=dim>${v.connected?'':'offline '}${v.frozen?'FROZEN ':''}${v.midair_collisions?'hit '+v.midair_collisions:''}</span></div>`;
  }
}
poll();
</script>"""


def make_handler(skysim_port):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path in ('/', '/index.html'):
                self._send(200, PAGE.encode(), 'text/html; charset=utf-8')
            elif self.path in ('/api/vehicles', '/api/metrics'):
                target = self.path.replace('/api', '')
                try:
                    with urllib.request.urlopen(
                            f'http://127.0.0.1:{skysim_port}{target}', timeout=2) as r:
                        self._send(200, r.read(), 'application/json')
                except OSError:
                    self._send(502, b'{}', 'application/json')
            else:
                self._send(404, b'', 'text/plain')

        def _send(self, code, body, kind):
            self.send_response(code)
            self.send_header('Content-Type', kind)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *args):
            pass
    return Handler


def start_viewer(port=8700, skysim_port=8642):
    """Start the viewer on a daemon thread; return its URL."""
    server = ThreadingHTTPServer(('127.0.0.1', port), make_handler(skysim_port))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return f'http://127.0.0.1:{port}/'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=8700)
    parser.add_argument('--skysim-port', type=int, default=8642)
    args = parser.parse_args()
    print('Viewer at', start_viewer(args.port, args.skysim_port))
    threading.Event().wait()


if __name__ == '__main__':
    main()
