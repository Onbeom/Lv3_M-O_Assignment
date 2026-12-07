#!/usr/bin/env python3
"""Box + view-angle review tool for the real orbit index (user checks every frame; local only, stdlib server).

    python3 lessons/13-react/orbit_box_review.py [port=8765]   ->  http://127.0.0.1:8765

Reads (never writes): artifacts/orbit_real_v1 photos, artifacts/orbit_train_v1/index_v1b.jsonl, boxes_v2.jsonl.
Writes only artifacts/orbit_train_v1/review/: events.jsonl (append-only; last event per frame wins) and lap_ref.json.
Keys: Enter/Space = box OK -> next, drag = draw new box, X = object not usable (hidden/out of view),
O = toggle 'partly hidden', A = back to the auto box, F = this frame is the face-on reference of the lap,
<- / -> = move without saving, U = jump to next unreviewed.
"""
import json, os, sys, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

REPO = Path(__file__).resolve().parents[2]
SRC, D = REPO / 'artifacts/orbit_real_v1', REPO / 'artifacts/orbit_train_v1'
RV = Path(os.environ.get('ORBIT_REVIEW_DIR', D / 'review'))   # override only for tool tests
LOCK = threading.Lock()


def load():
    idx = [json.loads(x) for x in (D / 'index_v1b.jsonl').read_text().splitlines()]
    v2 = {(b['lap'], b['i']): b for b in map(json.loads, (D / 'boxes_v2.jsonl').read_text().splitlines())}
    rows = []
    for r in idx:
        if r['split'] == 'excluded':
            continue
        b = v2.get((r['lap'], r['i']), {})
        rows.append(dict(key=f"{r['lap']}/{r['i']}", lap=r['lap'], label=r['label'], item=r['item'],
                         orientation=r['orientation'], i=r['i'], rgb=r['rgb'], angle=r['angle_deg'], split=r['split'],
                         auto=b.get('box_v2'), auto_src=b.get('src')))
    return rows


ROWS = load()
ALLOWED = {r['rgb'] for r in ROWS}


def state():
    ev = {}
    p = RV / 'events.jsonl'
    if p.exists():
        for s in p.read_text().splitlines():
            e = json.loads(s)
            ev[e['key']] = e
    ref = json.loads((RV / 'lap_ref.json').read_text()) if (RV / 'lap_ref.json').exists() else {}
    return ev, ref


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype='application/json'):
        b = body if isinstance(body, bytes) else body.encode()
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(b)))
        self.send_header('Cache-Control', 'no-store' if ctype != 'image/png' else 'max-age=3600')
        self.end_headers()
        self.wfile.write(b)

    def do_GET(self):
        u = urlparse(self.path)
        if u.path == '/':
            return self._send(200, PAGE, 'text/html; charset=utf-8')
        if u.path == '/data':
            ev, ref = state()
            return self._send(200, json.dumps(dict(rows=ROWS, events=ev, ref=ref), ensure_ascii=False))
        if u.path == '/img':
            p = parse_qs(u.query).get('p', [''])[0]
            if p not in ALLOWED:
                return self._send(404, 'no')
            return self._send(200, (SRC / p).read_bytes(), 'image/png')
        self._send(404, 'no')

    def do_POST(self):
        n = int(self.headers.get('Content-Length', 0))
        e = json.loads(self.rfile.read(n))
        RV.mkdir(parents=True, exist_ok=True)
        with LOCK:
            if self.path == '/save':
                if e.get('key') not in {r['key'] for r in ROWS} or e.get('status') not in ('ok', 'unusable'):
                    return self._send(400, '{"error":"bad"}')
                e['t'] = time.strftime('%Y-%m-%d %H:%M:%S')
                with open(RV / 'events.jsonl', 'a') as f:
                    f.write(json.dumps(e, ensure_ascii=False) + '\n')
            elif self.path == '/ref':
                if e.get('lap') not in {r['lap'] for r in ROWS}:
                    return self._send(400, '{"error":"bad"}')
                p = RV / 'lap_ref.json'
                ref = json.loads(p.read_text()) if p.exists() else {}
                ref[e['lap']] = dict(i=e['i'], angle=e['angle'], t=time.strftime('%Y-%m-%d %H:%M:%S'))
                p.write_text(json.dumps(ref, indent=1, ensure_ascii=False))
            else:
                return self._send(404, 'no')
        self._send(200, '{"ok":true}')


PAGE = r"""<!doctype html><html lang="ko"><meta charset="utf-8"><title>원주 사진 상자 검토</title>
<style>
body{font-family:sans-serif;margin:0;display:flex;height:100vh;background:#1e1e1e;color:#ddd}
#side{width:300px;overflow:auto;padding:8px;border-right:1px solid #444;font-size:13px}
#side div.lap{padding:6px;cursor:pointer;border-radius:4px;margin-bottom:2px}#side div.lap.cur{background:#2d4f7c}
#main{flex:1;padding:10px;overflow:auto}canvas{border:1px solid #555;cursor:crosshair;max-width:100%;max-height:calc(100vh - 90px);object-fit:contain}
.k{display:inline-block;background:#333;border:1px solid #555;border-radius:3px;padding:0 5px;margin:0 2px}
#info{margin:6px 0;font-size:15px}#strip{display:flex;gap:2px;flex-wrap:wrap;margin-top:6px}
#strip span{width:7px;height:14px;display:inline-block;cursor:pointer}
.ok{background:#3c8d3c}.un{background:#555}.bad{background:#b33}.cur2{outline:2px solid #fff}
select,button{background:#333;color:#ddd;border:1px solid #666;padding:3px 8px}
</style>
<div id="side"><b>바퀴</b><div id="laps"></div><hr>
<div>보기: <select id="flt"><option value="all">전체</option><option value="un">미검토만</option></select></div><hr>
<div style="line-height:1.9">
<span class="k">Enter</span>/<span class="k">Space</span> 상자 맞음 → 다음<br>
마우스 끌기: 상자 새로 그리기(그린 뒤 Enter)<br>
<span class="k">X</span> 쓸 수 없음(물체 안 보임·대부분 가림)<br>
<span class="k">O</span> 일부 가림 표시 켜기/끄기<br>
<span class="k">Delete</span> 상자 지우기(지운 뒤 끌어서 새로 그리고 Enter)<br>
<span class="k">A</span> 자동 상자로 되돌림<br>
<span class="k">F</span> 이 장 = 이 바퀴의 <b>정면</b> 기준<br>
<span class="k">←</span><span class="k">→</span> 저장 없이 이동, <span class="k">U</span> 다음 미검토</div><hr>
<div style="font-size:12px;color:#aaa">초록 = 자동 상자, 노랑 = 검토한 상자.<br>정면 기준: 상자(초코·말차)는 넓은 면을 똑바로 본 장, 포켓볼 세움은 다섯 면 중 한 면을 똑바로 본 장, 눕힌 병·캔은 옆면(몸통 전체)을 똑바로 본 장. 콜라 세움은 원통이라 필요 없음.</div>
</div>
<div id="main"><div id="info"></div><canvas id="c" width="960" height="720"></canvas><div id="strip"></div></div>
<script>
const S=1.5;let R=[],EV={},REF={},laps=[],L=null,idx=0,draw=null,cur=null,occl=false,hideAuto=false;
const c=document.getElementById('c'),g=c.getContext('2d'),img=new Image();
const PER={'chocoemong190_choco':90,'chocoemong190_matcha':90,'pokeball_soda220_label':72,'pokeball_soda220_nolabel':72,'coke250':0};
function period(r){if(r.orientation.startsWith('lying'))return r.item.startsWith('chocoemong')?90:180;return PER[r.item]}
function view(r){const p=period(r),ref=REF[r.lap];if(!p)return '원통(정면 구분 없음)';if(!ref)return '정면 기준 없음(F로 지정)';
 let d=((r.angle-ref.angle)%p+p)%p;if(d>p/2)d-=p;const a=Math.abs(d);
 if(p==180){return a<=20?`옆면(${d.toFixed(0)}°)`:(a>=70?`끝면 쪽(${d.toFixed(0)}°)`:`비스듬(${d.toFixed(0)}°)`)}
 return a<=15?`정면(${d.toFixed(0)}°)`:(a>=p/2-15?`모서리(${d.toFixed(0)}°)`:`비스듬(${d.toFixed(0)}°)`)}
async function init(){const j=await (await fetch('/data')).json();R=j.rows;EV=j.events;REF=j.ref;
 laps=[...new Set(R.map(r=>r.lap))];L=laps[0];render_laps();go(0)}
function lr(){const f=document.getElementById('flt').value;return R.filter(r=>r.lap==L&&(f=='all'||!EV[r.key]))}
function render_laps(){document.getElementById('laps').innerHTML=laps.map(l=>{const rs=R.filter(r=>r.lap==l),n=rs.filter(r=>EV[r.key]).length;
 return `<div class="lap ${l==L?'cur':''}" onclick="L='${l}';render_laps();go(0)">${rs[0].label}<br><small>${l.slice(-15)} · ${n}/${rs.length}${REF[l]?' · 정면✓':''}</small></div>`}).join('')}
function go(k){const rs=lr();if(!rs.length){g.clearRect(0,0,c.width,c.height);document.getElementById('info').textContent='이 바퀴는 모두 검토함';strip();return}
 idx=Math.max(0,Math.min(rs.length-1,k));const r=rs[idx],e=EV[r.key];cur=e&&e.box!==undefined?e.box:r.auto;occl=!!(e&&e.occluded);hideAuto=false;
 img.onload=paint;img.src='/img?p='+encodeURIComponent(r.rgb);strip()}
function row(){return lr()[idx]}
function paint(){const r=row();if(!r)return;g.drawImage(img,0,0,640*S,480*S);
 if(r.auto&&!hideAuto){g.strokeStyle='#3f3';g.lineWidth=2;g.strokeRect(r.auto[0]*S,r.auto[1]*S,r.auto[2]*S,r.auto[3]*S)}
 const e=EV[r.key];if(cur&&(e||cur!==r.auto)){g.strokeStyle='#ff0';g.lineWidth=3;g.strokeRect(cur[0]*S,cur[1]*S,cur[2]*S,cur[3]*S)}
 if(draw&&draw.w){g.strokeStyle='#0ff';g.strokeRect(draw.x,draw.y,draw.w,draw.h)}
 const st=e?(e.status=='ok'?'검토함':'쓸 수 없음'):'미검토';
 document.getElementById('info').innerHTML=`<b>${r.label}</b> · 장 ${r.i} · 각도 ${r.angle.toFixed(1)}° · ${r.split} · <b>${view(r)}</b> · ${st}${occl?' · 일부 가림':''} · 자동=${r.auto_src}`}
function strip(){const rs=lr();document.getElementById('strip').innerHTML=rs.map((r,k)=>{const e=EV[r.key];
 return `<span title="${r.i}" class="${e?(e.status=='ok'?'ok':'bad'):'un'} ${k==idx?'cur2':''}" onclick="go(${k})"></span>`}).join('')}
async function save(status){const r=row();if(!r)return;const e={key:r.key,status,box:status=='ok'?cur:null,occluded:occl,auto:r.auto,edited:JSON.stringify(cur)!==JSON.stringify(r.auto)};
 await fetch('/save',{method:'POST',body:JSON.stringify(e)});EV[r.key]=e;render_laps();
 if(document.getElementById('flt').value=='un')go(idx);else go(idx+1)}
function pos(ev){const b=c.getBoundingClientRect();return [(ev.clientX-b.left)*c.width/b.width,(ev.clientY-b.top)*c.height/b.height]}
c.onmousedown=ev=>{const [x,y]=pos(ev);draw={x0:x,y0:y,x:0,y:0,w:0,h:0}};
c.onmousemove=ev=>{if(!draw)return;const [x,y]=pos(ev);
 draw.x=Math.min(x,draw.x0);draw.y=Math.min(y,draw.y0);draw.w=Math.abs(x-draw.x0);draw.h=Math.abs(y-draw.y0);paint()};
c.onmouseup=()=>{if(draw&&draw.w>4&&draw.h>4)cur=[Math.round(draw.x/S),Math.round(draw.y/S),Math.round(draw.w/S),Math.round(draw.h/S)];draw=null;paint()};
document.getElementById('flt').onchange=()=>go(0);
document.onkeydown=async ev=>{const r=row();if(ev.key=='Enter'||ev.key==' '){ev.preventDefault();if(cur)await save('ok')}
 else if(ev.key=='x'||ev.key=='X')await save('unusable');else if(ev.key=='o'||ev.key=='O'){occl=!occl;paint()}
 else if(ev.key=='a'||ev.key=='A'){cur=r.auto;hideAuto=false;paint()}
 else if(ev.key=='Delete'||ev.key=='Backspace'){ev.preventDefault();cur=null;hideAuto=true;paint()}else if(ev.key=='ArrowRight')go(idx+1);else if(ev.key=='ArrowLeft')go(idx-1);
 else if(ev.key=='u'||ev.key=='U'){const rs=lr();const k=rs.findIndex((q,k2)=>k2>idx&&!EV[q.key]);go(k<0?rs.findIndex(q=>!EV[q.key]):k)}
 else if((ev.key=='f'||ev.key=='F')&&r){await fetch('/ref',{method:'POST',body:JSON.stringify({lap:r.lap,i:r.i,angle:r.angle})});REF[r.lap]={i:r.i,angle:r.angle};render_laps();paint()}};
init();
</script></html>"""


if __name__ == '__main__':
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 8765
    print(f'http://127.0.0.1:{port}  rows {len(ROWS)}', flush=True)
    ThreadingHTTPServer(('127.0.0.1', port), H).serve_forever()
