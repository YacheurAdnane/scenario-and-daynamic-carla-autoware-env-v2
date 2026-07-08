"""
dashboard.py
============
Flask dashboard: a top-down, ego-centred map that draws the real lane lines
(solid edges, dashed dividers) under live ego + NPC markers, plus the controls
for the CUT and BLOCKAGE scenarios and ambient traffic.

Lane geometry is static, so it is fetched ONCE from /lanes (CARLA world coords)
and re-projected into the ego frame every frame in the browser -- the same
projection used for the cars, so lanes and cars always line up.
"""
import logging

from flask import Flask, jsonify, request, render_template_string

app = Flask(__name__)
manager_ref = None


@app.route('/')
def index():
    return render_template_string(INDEX_HTML)


@app.route('/state')
def state():
    return jsonify(manager_ref.snapshot() if manager_ref else {'ego': None, 'vehicles': []})


@app.route('/lanes')
def lanes():
    return jsonify({'lanes': manager_ref.lanes if manager_ref else []})


@app.route('/action', methods=['POST'])
def action():
    if manager_ref:
        manager_ref.event_queue.append(request.json or {})
    return jsonify({'ok': True})


def run(host, port):
    logging.getLogger('werkzeug').setLevel(logging.ERROR)
    app.run(host=host, port=port, use_reloader=False, threaded=True)


INDEX_HTML = r"""
<!DOCTYPE html>
<html><head><meta charset="utf-8"><title>Scenario v2 Control</title>
<style>
  :root{--bg:#0e1116;--panel:#161b22;--line:#2b3340;--txt:#c9d1d9;--accent:#58a6ff;--ok:#3fb950;--warn:#f0883e;--bad:#f85149;}
  *{box-sizing:border-box;font-family:Segoe UI,Roboto,sans-serif;}
  body{margin:0;background:var(--bg);color:var(--txt);display:flex;height:100vh;overflow:hidden;}
  #left{flex:0 0 360px;padding:14px;overflow-y:auto;border-right:1px solid var(--line);}
  #right{flex:1;display:flex;align-items:center;justify-content:center;position:relative;}
  h1{font-size:17px;margin:0 0 10px;color:#fff;}
  h2{font-size:13px;text-transform:uppercase;letter-spacing:.5px;color:var(--accent);margin:16px 0 8px;border-bottom:1px solid var(--line);padding-bottom:4px;}
  .card{background:var(--panel);border:1px solid var(--line);border-radius:8px;padding:10px;margin-bottom:10px;}
  label{display:block;font-size:11px;color:#8b949e;margin:6px 0 2px;}
  select,input{width:100%;background:#0d1117;border:1px solid var(--line);color:var(--txt);border-radius:6px;padding:6px;font-size:13px;}
  .row{display:flex;gap:8px;}.row>div{flex:1;}
  button{cursor:pointer;border:none;border-radius:6px;padding:8px 10px;font-size:13px;font-weight:600;color:#fff;width:100%;margin-top:8px;}
  .b-go{background:var(--accent);}.b-warn{background:var(--warn);}.b-bad{background:var(--bad);}.b-mut{background:#30363d;}
  button:hover{filter:brightness(1.12);}
  .tele{font-size:12px;line-height:1.7;}.tele b{color:#fff;font-variant-numeric:tabular-nums;}
  #status{font-size:12px;background:#0d1117;border:1px solid var(--line);border-radius:6px;padding:8px;min-height:34px;color:var(--ok);}
  canvas{background:#05070a;border:1px solid var(--line);border-radius:10px;}
  #legend{position:absolute;top:14px;left:14px;font-size:11px;background:rgba(13,17,23,.8);padding:8px 10px;border-radius:8px;border:1px solid var(--line);}
  .dot{display:inline-block;width:9px;height:9px;border-radius:50%;margin-right:5px;vertical-align:middle;}
  #vlist{max-height:150px;overflow-y:auto;font-size:11px;}
  .vrow{display:flex;justify-content:space-between;align-items:center;padding:3px 0;border-bottom:1px solid #1c2430;}
  .vrow button{width:auto;padding:2px 6px;margin:0 0 0 4px;font-size:10px;}
</style></head>
<body>
<div id="left">
  <h1>🚗 Scenario v2 Control</h1>
  <div id="status">Connecting…</div>

  <h2>Ego (Autoware)</h2>
  <div class="card tele" id="ego-tele">No ego detected.</div>

  <h2>Cut scenario</h2>
  <div class="card">
    <label>Sub-mode (actor comes from behind, overtakes, then…)</label>
    <select id="ci-sub">
      <option value="swerve">Cut in &amp; swerve back out (fishtail)</option>
      <option value="stop">Cut in then stop (brake-check)</option>
      <option value="slow">Cut in then reduce speed</option>
      <option value="continue">Cut in &amp; continue same speed</option>
    </select>
    <div class="row">
      <div><label>Overtake side</label>
        <select id="ci-side"><option value="auto">Auto</option><option value="left">Left</option><option value="right">Right</option></select>
      </div>
      <div><label>Number of cars</label><input id="ci-count" type="number" value="1" min="1" max="4"></div>
    </div>
    <div class="row">
      <div><label>Merge gap (m)</label><input id="ci-gap" type="number" value="7" min="2" max="30"></div>
      <div><label>Approach km/h (blank=ego+30)</label><input id="ci-boost" type="number" placeholder="auto" min="30" max="160"></div>
    </div>
    <button class="b-go" onclick="cut()">▶ Launch cut</button>
  </div>

  <h2>Weather</h2>
  <div class="card">
    <label>CARLA preset (fog / rain / night also degrade camera &amp; lidar — safely)</label>
    <select id="wx"></select>
    <button class="b-go" onclick="act({action:'weather',preset:v('wx')})">▶ Apply weather</button>
  </div>

  <h2>Highway blockage</h2>
  <div class="card">
    <div class="row">
      <div><label>Distance ahead (m)</label><input id="bl-dist" type="number" value="100" min="10" max="200"></div>
      <div><label>Stop time (s)</label><input id="bl-stop" type="number" value="15" min="0" max="120"></div>
    </div>
    <label>Resume speed (km/h)</label><input id="bl-resume" type="number" value="18" min="1" max="120">
    <button class="b-warn" onclick="blockage()">▶ Block every lane ahead</button>
    <button class="b-mut" onclick="act({action:'open_road'})">Open road</button>
  </div>

  <h2>Sensor fault injection</h2>
  <div class="card">
    <label>Occludes the ego sensor — sinks it into the chassis, aim unchanged, stream keeps flowing (no Autoware error). Degrade = partial, Blind = full, Restore = exact.</label>
    <div style="font-size:11px;margin-top:6px">Camera
      <button class="b-warn" style="width:auto;padding:3px 7px" onclick="sensor('camera','degrade')">degrade</button>
      <button class="b-bad" style="width:auto;padding:3px 7px" onclick="sensor('camera','blind')">blind</button>
      <button class="b-mut" style="width:auto;padding:3px 7px" onclick="sensor('camera','restore')">restore</button></div>
    <div style="font-size:11px;margin-top:6px">Lidar
      <button class="b-warn" style="width:auto;padding:3px 7px" onclick="sensor('lidar','degrade')">degrade</button>
      <button class="b-bad" style="width:auto;padding:3px 7px" onclick="sensor('lidar','blind')">blind</button>
      <button class="b-mut" style="width:auto;padding:3px 7px" onclick="sensor('lidar','restore')">restore</button></div>
    <div style="font-size:11px;margin-top:6px">Radar
      <button class="b-warn" style="width:auto;padding:3px 7px" onclick="sensor('radar','degrade')">degrade</button>
      <button class="b-bad" style="width:auto;padding:3px 7px" onclick="sensor('radar','blind')">blind</button>
      <button class="b-mut" style="width:auto;padding:3px 7px" onclick="sensor('radar','restore')">restore</button></div>
  </div>

  <h2>Ambient traffic (behind ego)</h2>
  <div class="card">
    <div class="row">
      <div><label>Cars / hour</label><input id="t-rate" type="number" value="600" min="0" max="5000" step="50" onchange="act({action:'set_rate',value:+this.value})"></div>
      <div><label>Avg speed km/h</label><input id="t-speed" type="number" value="80" min="5" max="130" onchange="act({action:'set_avg_speed',value:+this.value})"></div>
    </div>
    <label>Max cars on screen</label>
    <input id="t-max" type="number" value="30" min="0" max="200" onchange="act({action:'set_max',value:+this.value})">
    <button class="b-bad" onclick="act({action:'clear_traffic'})">Clear all NPCs</button>
  </div>

  <h2>NPCs (<span id="vcount">0</span>)</h2>
  <div class="card" id="vlist">—</div>
</div>

<div id="right">
  <div id="legend">
    <div><span class="dot" style="background:#3fb950"></span>Ego</div>
    <div><span class="dot" style="background:#58a6ff"></span>Ambient</div>
    <div><span class="dot" style="background:#f0883e"></span>Cut actor</div>
    <div><span class="dot" style="background:#f85149"></span>Blocker / braking</div>
    <div style="margin-top:4px;color:#8b949e">solid = lane edge · dashed = divider · up = ego heading</div>
  </div>
  <canvas id="map" width="760" height="760"></canvas>
</div>

<script>
const cv=document.getElementById('map'),ctx=cv.getContext('2d');
const W=cv.width,H=cv.height,CX=W/2,CY=H/2,VIEW_M=140,SCALE=W/(2*VIEW_M);
let LANES=[];
function setStatus(t){document.getElementById('status').textContent=t;}
function act(p){fetch('/action',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(p)});}
function cut(){act({action:'cut',sub:v('ci-sub'),side:v('ci-side'),count:+v('ci-count'),gap:+v('ci-gap'),boost:v('ci-boost')});}
function blockage(){act({action:'blockage',distance:+v('bl-dist'),stop_time:+v('bl-stop'),resume_speed:+v('bl-resume')});}
function sensor(kind,mode){act({action:'sensor',kind:kind,mode:mode});}
function v(id){return document.getElementById(id).value;}

// world (x,y) -> screen pixel, in the ego frame (ego centred, heading up)
function project(x,y,e){
  const dx=x-e.x,dy=y-e.y;
  const lon=dx*e.fx+dy*e.fy, lat=dx*e.rx+dy*e.ry;
  return [CX+lat*SCALE, CY-lon*SCALE];
}

function drawLanes(e){
  for(const ln of LANES){
    const p=ln.pts; if(p.length<2)continue;
    ctx.beginPath();
    let started=false;
    for(let i=0;i<p.length;i++){
      const [px,py]=project(p[i][0],p[i][1],e);
      if(px<-60||px>W+60||py<-60||py>H+60){started=false;continue;}
      if(!started){ctx.moveTo(px,py);started=true;}else{ctx.lineTo(px,py);}
    }
    if(ln.style==='dashed'){ctx.setLineDash([10,9]);ctx.strokeStyle='#3a4759';ctx.lineWidth=1.4;}
    else{ctx.setLineDash([]);ctx.strokeStyle='#5a6b80';ctx.lineWidth=2.0;}
    ctx.stroke();
  }
  ctx.setLineDash([]);
}

function draw(s){
  ctx.fillStyle='#05070a';ctx.fillRect(0,0,W,H);
  // range rings
  ctx.strokeStyle='#141b24';ctx.lineWidth=1;
  [50,100].forEach(r=>{ctx.beginPath();ctx.arc(CX,CY,r*SCALE,0,7);ctx.stroke();});
  if(!s.ego){ctx.fillStyle='#8b949e';ctx.font='14px sans-serif';ctx.fillText('Waiting for ego…',CX-50,CY);return;}
  const e=s.ego;
  drawLanes(e);
  s.vehicles.forEach(c=>{
    const [px,py]=project(c.x,c.y,e);
    if(px<-20||px>W+20||py<-20||py>H+20)return;
    let col=c.braking?'#f85149':(c.mode=='cutin'?'#f0883e':(c.mode=='block'?'#f85149':'#58a6ff'));
    ctx.fillStyle=col;ctx.beginPath();ctx.arc(px,py,5,0,7);ctx.fill();
    const rel=(c.yaw-e.yaw)*Math.PI/180;
    ctx.strokeStyle=col;ctx.beginPath();ctx.moveTo(px,py);ctx.lineTo(px+9*Math.sin(rel),py-9*Math.cos(rel));ctx.stroke();
  });
  // ego (always points up)
  ctx.fillStyle='#3fb950';ctx.beginPath();
  ctx.moveTo(CX,CY-12);ctx.lineTo(CX-8,CY+9);ctx.lineTo(CX+8,CY+9);ctx.closePath();ctx.fill();
}

function refresh(){
  fetch('/state').then(r=>r.json()).then(s=>{
    setStatus(s.status||'—');draw(s);
    const wx=document.getElementById('wx');
    if(wx && !wx.options.length && s.weather_presets){
      wx.innerHTML=s.weather_presets.map(n=>`<option value="${n}">${n}</option>`).join('');
      wx.value='ClearNoon';
    }
    const ae=document.activeElement.id;
    if(ae!=='t-rate'&&s.cars_per_hour!=null)document.getElementById('t-rate').value=Math.round(s.cars_per_hour);
    if(ae!=='t-speed'&&s.avg_speed!=null)document.getElementById('t-speed').value=Math.round(s.avg_speed);
    if(ae!=='t-max'&&s.max_vehicles!=null)document.getElementById('t-max').value=s.max_vehicles;
    document.getElementById('vcount').textContent=s.count||0;
    if(s.ego){const e=s.ego;
      document.getElementById('ego-tele').innerHTML=
        `Speed: <b>${e.speed}</b> km/h<br>X / Y: <b>${e.x}</b> / <b>${e.y}</b><br>Z: <b>${e.z}</b> · Yaw: <b>${e.yaw.toFixed(1)}°</b><br>GNSS: <b>${e.lat}</b>, <b>${e.lon}</b>`;
    }else{document.getElementById('ego-tele').textContent='No ego detected.';}
    const list=document.getElementById('vlist');
    if(!s.vehicles||!s.vehicles.length){list.textContent='—';}
    else{list.innerHTML=s.vehicles.sort((a,b)=>b.rel_lon-a.rel_lon).map(c=>{
      const pos=c.rel_lon>=0?`+${c.rel_lon}m`:`${c.rel_lon}m`;
      return `<div class="vrow"><span>#${c.id} · ${c.mode} · ${c.speed}km/h · ${pos}</span><span>
        <button class="b-mut" onclick="act({action:'target',id:${c.id},cmd:'stop'})">stop</button>
        <button class="b-mut" onclick="act({action:'target',id:${c.id},cmd:'resume'})">go</button>
        <button class="b-bad" onclick="act({action:'target',id:${c.id},cmd:'delete'})">x</button></span></div>`;
    }).join('');}
  }).catch(()=>setStatus('State fetch failed — is main.py running?'));
}
fetch('/lanes').then(r=>r.json()).then(d=>{LANES=d.lanes||[];});
setInterval(refresh,200);refresh();
</script>
</body></html>
"""
