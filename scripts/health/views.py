#!/usr/bin/env python3
"""Server-rendered HTML for the fixed health station (capture + history pages).

Kept as plain strings (mirroring chat_page.py / control_page.py) so the view can
be edited without touching capture, motion or persistence code. The pages are
the web-only UI; the former Tk desktop client was removed.
"""


HTML = r"""<!doctype html>
<html><head><meta charset="utf-8"><title>固定健康站</title>
<style>
body{background:#111;color:#eee;font-family:system-ui,sans-serif;margin:0;padding:18px}
h1{font-size:22px;margin:0 0 14px}
.grid{display:grid;grid-template-columns:1.05fr 1fr;gap:16px}
.card{background:#1d1d1f;border-radius:12px;padding:16px}
button{font-size:17px;padding:13px 18px;margin:5px;border:0;border-radius:10px;cursor:pointer}
.prep{background:#36c;color:#fff}.start{background:#2a8;color:#fff}.stop{background:#d33;color:#fff}
.aim{background:#963;color:#fff}.track{background:#3a7;color:#fff}
.track.on{background:#0a5}.follow{background:#357;color:#fff}
.follow.on{background:#08c}
.followrow{display:flex;align-items:center;gap:8px;flex-wrap:wrap;margin:4px 0}
.followrow label{font-size:13px;color:#ccc;display:flex;align-items:center;
  gap:4px;white-space:nowrap}
.followrow input{width:62px;background:#111;color:#eee;border:1px solid #444;
  border-radius:4px;padding:2px 4px}
button:disabled{opacity:.5;cursor:default}
img{width:100%;background:#000;border-radius:8px;margin-top:8px}
#bar{height:10px;background:#333;border-radius:5px;overflow:hidden;margin:10px 0}
#fill{height:100%;width:0;background:#2a8;transition:width .2s}
table{width:100%;border-collapse:collapse;font-size:14px}
td{padding:5px;border-bottom:1px solid #333}
td:first-child{color:#aaa;width:55%}
#msg{font-size:13px;color:#9c9}
small{color:#888}
h3{margin:14px 0 6px;font-size:15px;color:#ddd}
#risk{font-size:14px;margin-bottom:6px}
#report{font-size:13px;line-height:1.6;white-space:pre-wrap;color:#ddd;background:#151517;border-radius:8px;padding:10px}
#tips{margin:6px 0 0 18px;padding:0;font-size:13px;line-height:1.6;color:#ccc}
#tips li{margin:3px 0}
.hist td{font-size:12px}
.hist button{font-size:12px;padding:5px 8px;margin:0}
.qbadge{display:inline-block;padding:2px 9px;border-radius:999px;font-size:12px;
  font-weight:600;white-space:nowrap}
.qgood{background:#14402c;color:#6ed6a8;border:1px solid #1f6b48}
.qfair{background:#3d3110;color:#f2c069;border:1px solid #7a5e1c}
.qpoor{background:#42161a;color:#ff8b93;border:1px solid #7c2730}
.qreasons{font-size:12px;color:#aab;line-height:1.5;margin:6px 0 0}
.trendcard{margin-top:16px}
.trendhead{display:flex;align-items:center;gap:10px;flex-wrap:wrap}
.trendhead h3{margin:0}
.trendhead select{background:#111;color:#eee;border:1px solid #444;border-radius:6px;padding:4px 8px}
.exportbtn{background:#36c;color:#fff;font-size:13px;padding:8px 14px;margin:0}
canvas#trend{width:100%;height:260px;background:#141416;border-radius:8px;margin-top:10px}
.trendstats{display:flex;gap:18px;flex-wrap:wrap;font-size:13px;color:#bbb;margin-top:8px}
.trendstats b{color:#eee}
.frbox{background:#151517;border:1px solid #2a2d31;border-radius:8px;padding:10px;margin:8px 0;font-size:13px;line-height:1.6}
.frmeta{color:#bbb;font-size:12px;margin-top:4px}
.frnoclaim{color:#f2c069;font-size:12px;margin-top:4px}
.files a{color:#89c7b2}
.cloudhead{display:flex;align-items:center;gap:10px;flex-wrap:wrap}
.cloudhead h3{margin:0}
.cloudbtn{background:#357;color:#fff;font-size:13px;padding:8px 14px;margin:0}
.cloudbtn.on{background:#08c}
.cloudonce{background:#333;color:#ddd;font-size:13px;padding:8px 14px;margin:0}
.cloudstatus{font-size:12px;color:#9c9}
.cloudwrap{position:relative;margin-top:10px}
canvas#cloud{width:100%;height:380px;background:#0d0f11;border-radius:8px;display:block;
  cursor:grab;touch-action:none}
canvas#cloud:active{cursor:grabbing}
.cloudmsg{position:absolute;inset:0;display:flex;align-items:center;justify-content:center;
  color:#888;font-size:14px;pointer-events:none;text-align:center;padding:0 20px}
.cloudwarn{margin-top:8px;font-size:12px;color:#f2c069;background:#2a2410;
  border:1px solid #6b5318;border-radius:6px;padding:6px 9px}
.cloudfoot{font-size:12px;color:#888;margin-top:6px;line-height:1.5}
</style></head><body>
<h1>固定健康站 <small>· 机器人停稳 + D455 彩色/深度 + MediaPipe</small></h1>
<div class="grid">
  <div class="card">
    <button class="prep" onclick="prepare()">准备（停车）</button>
    <button class="start" onclick="startCapture()">开始采集 10 秒</button>
    <button class="stop" onclick="stopCapture()">停止</button>
    <button class="aim" onclick="aim()">自动取景（走到 2–3 米）</button>
    <button id="btn_track" class="track" onclick="toggleTrack()">头部跟随：关</button>
    <div class="followrow">
      <button id="btn_follow" class="follow" onclick="toggleFollow()">采集时跟随：关</button>
      <label>目标距离
        <input id="follow_dist" type="number" min="0.5" max="4" step="0.1" value="1.0">
        m
      </label>
    </div>
    <div id="track_msg" style="font-size:13px;color:#9cf;margin:6px 0">机器人未连接时仅能采集，不能自动取景。</div>
    <div id="follow_msg" style="font-size:13px;color:#9c9;margin:6px 0"></div>
    <div id="bar"><div id="fill"></div></div>
    <div id="msg">请让老人站在头部相机前，露出全身；距离 2–3 米。</div>
    <img id="live" src="">
    <small>实时头部相机 D455（彩色 + 对齐深度）</small>
    <table id="metrics">
      <tr><td>状态</td><td id="m_status">未开始</td></tr>
      <tr><td>当前距离（米）</td><td id="m_live_dist">-</td></tr>
      <tr><td>步数</td><td id="m_steps">-</td></tr>
      <tr><td>步频 (步/分)</td><td id="m_cadence">-</td></tr>
      <tr><td>左/右膝平均角</td><td id="m_knee">-</td></tr>
      <tr><td>左/右膝活动范围</td><td id="m_krange">-</td></tr>
      <tr><td>躯干平均/波动角</td><td id="m_trunk">-</td></tr>
      <tr><td>膝对称性</td><td id="m_sym">-</td></tr>
      <tr><td>站位距离（米，深度）</td><td id="m_dist">-</td></tr>
      <tr><td>步长（米，深度估算）</td><td id="m_step_m">-</td></tr>
      <tr><td>步长（归一化）</td><td id="m_step">-</td></tr>
      <tr><td>重心摆动（归一化）</td><td id="m_sway">-</td></tr>
      <tr><td colspan="2"><small>3D 点云步态（地面坐标系）</small></td></tr>
      <tr><td>3D 步速</td><td id="m_speed3d">-</td></tr>
      <tr><td>3D 步长 / 步幅</td><td id="m_step3d">-</td></tr>
      <tr><td>3D 支撑宽度</td><td id="m_width3d">-</td></tr>
      <tr><td>3D 抬脚高度</td><td id="m_clear3d">-</td></tr>
      <tr><td>3D 双支撑占比</td><td id="m_ds3d">-</td></tr>
      <tr><td>3D 左右重心摆动</td><td id="m_sway3d">-</td></tr>
      <tr><td>3D 躯干前倾</td><td id="m_lean3d">-</td></tr>
      <tr><td>3D 左右步长对称</td><td id="m_sym3d">-</td></tr>
      <tr><td>3D 点云覆盖</td><td id="m_cov3d">-</td></tr>
    </table>
    <h3>健康报告</h3>
    <div id="risk">风险等级：-</div>
    <div style="margin:6px 0"><span id="quality" class="qbadge" style="display:none"></span></div>
    <div id="quality_reasons" class="qreasons"></div>
    <div id="fallrisk" class="frbox" style="display:none">
      <div><b>跌倒风险筛查</b> <span id="fr_badge" class="qbadge" style="display:none"></span>
        <span id="fr_index" class="frmeta"></span></div>
      <div id="fr_reasons" class="frmeta"></div>
      <div id="fr_note" class="frmeta"></div>
      <div id="fr_disclaimer" class="frnoclaim">趋势参考，非医学诊断</div>
    </div>
    <div id="report">还没有报告。</div>
    <h3>健康建议</h3>
    <ul id="tips"><li>采集后自动生成。</li></ul>
  </div>
  <div class="card">
    <strong>采集结果</strong>
    <div id="results"><small>还没有结果</small></div>
    <img id="pose" style="display:none">
    <img id="gait" style="display:none">
  </div>
</div>
<div class="card" style="margin-top:16px">
  <div class="cloudhead">
    <h3>实时 3D 点云 <small>· 下采样预览，非诊断</small></h3>
    <button id="btn_cloud" class="cloudbtn" onclick="toggleCloud()">实时 3D：关</button>
    <button id="btn_cloud_once" class="cloudonce" onclick="refreshCloud()">刷新一帧</button>
    <span id="cloud_status" class="cloudstatus">未开启</span>
  </div>
  <div class="cloudwrap">
    <canvas id="cloud" width="900" height="380"></canvas>
    <div id="cloud_msg" class="cloudmsg">开启后显示当前帧的下采样点云（约 5 fps）。</div>
  </div>
  <div id="cloud_warn" class="cloudwarn" style="display:none"></div>
  <div class="cloudfoot">仅显示当前深度帧的人体点云；步态指标以采集结果为准。
    拖动旋转 · 滚轮缩放 · 双击复位。点云不会保存。</div>
</div>
<div class="card" style="margin-top:16px">
  <h3 style="margin-top:0">历史记录（已保存到 SQLite）</h3>
  <table class="hist"><thead><tr><td>时间</td><td>数据质量</td><td>风险</td><td>步数</td><td>步频</td><td>对称性</td><td>3D筛查</td><td></td></tr></thead><tbody id="history"></tbody></table>
</div>
<div class="card trendcard">
  <div class="trendhead">
    <h3 style="margin-top:0">趋势概览</h3>
    <label style="font-size:13px;color:#bbb">近
      <select id="trend_days">
        <option value="7">7</option>
        <option value="30" selected>30</option>
        <option value="90">90</option>
        <option value="365">365</option>
      </select> 天
    </label>
    <a href="/api/export.csv" download><button class="exportbtn" type="button">导出 CSV</button></a>
    <a href="/history" style="font-size:13px;color:#7ab">完整趋势页 →</a>
  </div>
  <canvas id="trend" width="900" height="260"></canvas>
  <div class="trendstats" id="trend_stats"><small>采集后这里显示步长 / 步频 / 对称性的变化。</small></div>
</div>
<script>
async function prepare(){
  await fetch('/api/prepare',{method:'POST'});
  document.getElementById('msg').textContent='机器人已停稳，请站到相机前。';
}
async function startCapture(){
  await fetch('/api/start',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({duration:10})});
  document.getElementById('msg').textContent='采集中，请自然走几步...';
  captureActive=true;
  poll();
}
async function stopCapture(){ await fetch('/api/stop',{method:'POST'}); captureActive=false; loadTrend(); }
async function aim(){
  const r=await fetch('/api/aim',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({target:2.6})});
  const j=await r.json();
  if(j.error) document.getElementById('track_msg').textContent=j.error;
  else poll();
}
let tracking=false;
async function toggleTrack(){
  tracking=!tracking;
  await fetch('/api/track',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({on:tracking})});
  const b=document.getElementById('btn_track');
  b.textContent='头部跟随：'+(tracking?'开':'关');
  b.classList.toggle('on',tracking);
}
let following=false;
async function toggleFollow(){
  following=!following;
  const d=parseFloat(document.getElementById('follow_dist').value)||1.0;
  await fetch('/api/follow',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({on:following,distance:d})});
  const b=document.getElementById('btn_follow');
  b.textContent='采集时跟随：'+(following?d.toFixed(1)+' m':'关');
  b.classList.toggle('on',following);
  poll();
}
function set(id,v){ document.getElementById(id).textContent=v; }
const QCLASS={good:'qgood',fair:'qfair',poor:'qpoor',insufficient:'qfair'};
function fmtNum(v, unit, digits){
  if(v===null || v===undefined || !isFinite(Number(v))) return '—';
  const n=Number(v);
  return (digits===undefined ? n : n.toFixed(digits))+(unit||'');
}
function renderFallRisk(fr){
  const box=document.getElementById('fallrisk');
  const badge=document.getElementById('fr_badge');
  if(!fr){ box.style.display='none'; return; }
  box.style.display='block';
  badge.style.display='inline-block';
  badge.className='qbadge '+(QCLASS[fr.level]||'qfair');
  const hasIndex=(fr.index!==null && fr.index!==undefined);
  badge.textContent='3D：'+(fr.label||'数据不足')+(hasIndex?(' '+fr.index+'/100'):'');
  document.getElementById('fr_index').textContent=hasIndex
    ? ('置信度 '+Math.round((Number(fr.confidence)||0)*100)+'%')
    : '本次以 2D 结果为准';
  document.getElementById('fr_reasons').textContent=(fr.reasons||[]).join('；');
  document.getElementById('fr_note').textContent=fr.note||'';
  document.getElementById('fr_disclaimer').textContent=
    fr.disclaimer||'跌倒风险筛查（趋势参考，非医学诊断）';
}
function renderQuality(q){
  const badge=document.getElementById('quality');
  const reasons=document.getElementById('quality_reasons');
  if(!q || !q.level){ badge.style.display='none'; reasons.textContent=''; return; }
  badge.style.display='inline-block';
  badge.className='qbadge '+(QCLASS[q.level]||'qfair');
  badge.textContent='数据质量：'+(q.label||q.level);
  badge.title=(q.reasons||[]).join('；');
  reasons.textContent=(q.reasons||[]).join('；');
}
let lastSession=null;
function renderLatest(l){
  if(!l || !l.metrics) return;
  const m=l.metrics, m3=m.metrics_3d||{};
  set('m_status','完成 '+l.ts);
  set('m_steps',m.step_count);
  set('m_cadence',m.cadence_spm);
  set('m_knee',fmtNum(m.knee_left_mean_deg,'',0)+' / '+fmtNum(m.knee_right_mean_deg,'',0)+' °');
  set('m_krange',fmtNum(m.knee_left_range_deg,'',0)+' / '+fmtNum(m.knee_right_range_deg,'',0)+' °');
  set('m_trunk',fmtNum(m.trunk_mean_deg,'',1)+' / '+fmtNum(m.trunk_std_deg,'',1)+' °');
  set('m_sym',fmtNum(m.knee_symmetry_pct,' %',1));
  set('m_dist', (m.distance_m!==null && m.distance_m!==undefined) ? m.distance_m+' m' : '无深度');
  set('m_step_m', (m.step_length_m!==null && m.step_length_m!==undefined) ? m.step_length_m+' m' : '无深度');
  set('m_step',fmtNum(m.step_length_norm));
  set('m_sway',fmtNum(m.sway_norm));
  set('m_speed3d',fmtNum(m3.gait_speed_mps,' m/s',2));
  set('m_step3d',fmtNum(m3.step_length_3d_m,' m',2)+' / '+fmtNum(m3.stride_length_3d_m,' m',2));
  set('m_width3d',fmtNum(m3.stride_width_m,' m',2));
  set('m_clear3d',fmtNum(m3.foot_clearance_max_m,' m',2));
  set('m_ds3d',fmtNum(m3.double_support_pct,' %',0));
  set('m_sway3d',fmtNum(m3.com_sway_ml_m,' m',3));
  set('m_lean3d',fmtNum(m3.trunk_lean_3d_deg,' °',0));
  set('m_sym3d',fmtNum(m3.step_symmetry_pct,' %',0));
  if(m3 && m3.cloud_coverage!==undefined){
    set('m_cov3d',Math.round(Number(m3.cloud_coverage||0)*100)+'%'
      +(m3.fallback_2d?'（2D 回退）':''));
  }else{ set('m_cov3d','—'); }
  if(l.risk) document.getElementById('risk').textContent='2D 风险等级：'+l.risk;
  renderQuality(l.quality);
  renderFallRisk(l.fall_risk||m.fall_risk);
  if(l.report) document.getElementById('report').textContent=l.report;
  if(l.tips){
    const ul=document.getElementById('tips'); ul.innerHTML='';
    for(const t of l.tips){ const li=document.createElement('li'); li.textContent=t; ul.appendChild(li); }
  }
  if(l.pose){ const p=document.getElementById('pose'); p.src='/files/'+l.pose+'?t='+Date.now(); p.style.display='block'; }
  if(l.gait){ const g=document.getElementById('gait'); g.src='/files/'+l.gait+'?t='+Date.now(); g.style.display='block'; }
  const links=[['2D 姿态',l.pose],['步态曲线',l.gait],['3D 参考点云',l.cloud],
               ['3D 骨架图',l.pose3d],['JSON',l.json]]
    .filter(x=>x[1])
    .map(x=>'<a href="/files/'+encodeURIComponent(x[1])+'" target="_blank">'+x[0]+'</a>')
    .join(' · ');
  document.getElementById('results').innerHTML='<small class="files">session: '+l.session_id+'<br>'+links+'</small>';
  if(l.session_id!==lastSession){ lastSession=l.session_id; loadHistory(); }
}
async function loadHistory(){
  try{
    const r=await fetch('/api/history'); const j=await r.json();
    const tb=document.getElementById('history'); tb.innerHTML='';
    for(const s of j.sessions){
      const tr=document.createElement('tr');
      const q=s.quality||{};
      const qcell=document.createElement('td');
      const pill=document.createElement('span');
      pill.className='qbadge '+(QCLASS[q.level]||'qfair');
      pill.textContent=q.label||'-';
      pill.title=(q.reasons||[]).join('；');
      qcell.appendChild(pill);
      const m=s.metrics||{};
      const fr=s.fall_risk||m.fall_risk||{};
      const frText=(fr.index!==null && fr.index!==undefined)
        ? (fr.index+'/100') : (fr.label||'—');
      tr.innerHTML='<td>'+s.ts+'</td><td></td><td>'+s.risk+'</td><td>'
        +fmtNum(m.step_count,'',0)+'</td><td>'+fmtNum(m.cadence_spm,'',0)
        +'</td><td>'+fmtNum(m.knee_symmetry_pct,'%',0)+'</td><td>'
        +frText+'</td>';
      tr.children[1].appendChild(pill);
      const view=document.createElement('td');
      const btn=document.createElement('button'); btn.textContent='查看';
      btn.onclick=()=>loadSession(s.session_id); view.appendChild(btn); tr.appendChild(view);
      tb.appendChild(tr);
    }
  }catch(e){}
}
async function loadSession(id){
  try{
    const r=await fetch('/api/session/'+id); const j=await r.json();
    if(j.latest) renderLatest(j.latest);
  }catch(e){}
}

// ---- live 3D point cloud (self-contained WebGL, no external library) ----
const POINT_VS=`
attribute vec3 aPos;
attribute float aH;
uniform mat4 uMVP;
uniform float uSize;
varying float vH;
void main(){
  gl_Position=uMVP*vec4(aPos,1.0);
  gl_PointSize=uSize;
  vH=aH;
}`;
const POINT_FS=`
precision mediump float;
varying float vH;
void main(){
  vec2 d=gl_PointCoord-vec2(0.5);
  if(dot(d,d)>0.25) discard;
  vec3 lo=vec3(0.16,0.42,0.72);
  vec3 mid=vec3(0.16,0.65,0.45);
  vec3 hi=vec3(0.95,0.75,0.35);
  vec3 c=vH<0.5?mix(lo,mid,vH*2.0):mix(mid,hi,(vH-0.5)*2.0);
  gl_FragColor=vec4(c,0.95);
}`;
const GRID_VS=`
attribute vec3 aPos;
uniform mat4 uMVP;
void main(){ gl_Position=uMVP*vec4(aPos,1.0); }`;
const GRID_FS=`
precision mediump float;
uniform vec4 uColor;
void main(){ gl_FragColor=uColor; }`;
const cloudState={gl:null,on:false,timer:null,count:0,hasFrame:false,
  gridVisible:false,yaw:0,pitch:0.18,dist:4.2,drag:null,fpsT:0,fpsN:0};
function mat4Mul(a,b){
  const o=new Float32Array(16);
  for(let c=0;c<4;c++)for(let r=0;r<4;r++){
    o[c*4+r]=a[r]*b[c*4]+a[4+r]*b[c*4+1]+a[8+r]*b[c*4+2]+a[12+r]*b[c*4+3];
  }
  return o;
}
function mat4Perspective(fovy,aspect,near,far){
  const f=1/Math.tan(fovy/2), nf=1/(near-far), o=new Float32Array(16);
  o[0]=f/aspect; o[5]=f; o[10]=(far+near)*nf; o[11]=-1; o[14]=2*far*near*nf;
  return o;
}
function mat4LookAt(eye,center,up){
  let zx=eye[0]-center[0], zy=eye[1]-center[1], zz=eye[2]-center[2];
  let zl=Math.hypot(zx,zy,zz)||1; zx/=zl; zy/=zl; zz/=zl;
  let xx=up[1]*zz-up[2]*zy, xy=up[2]*zx-up[0]*zz, xz=up[0]*zy-up[1]*zx;
  let xl=Math.hypot(xx,xy,xz)||1; xx/=xl; xy/=xl; xz/=xl;
  const yx=zy*xz-zz*xy, yy=zz*xx-zx*xz, yz=zx*xy-zy*xx;
  const o=new Float32Array(16);
  o[0]=xx; o[1]=yx; o[2]=zx;
  o[4]=xy; o[5]=yy; o[6]=zy;
  o[8]=xz; o[9]=yz; o[10]=zz;
  o[12]=-(xx*eye[0]+xy*eye[1]+xz*eye[2]);
  o[13]=-(yx*eye[0]+yy*eye[1]+yz*eye[2]);
  o[14]=-(zx*eye[0]+zy*eye[1]+zz*eye[2]);
  o[15]=1;
  return o;
}
function cloudShader(gl,vs,fs){
  const p=gl.createProgram();
  for(const pair of [[gl.VERTEX_SHADER,vs],[gl.FRAGMENT_SHADER,fs]]){
    const s=gl.createShader(pair[0]);
    gl.shaderSource(s,pair[1]); gl.compileShader(s);
    if(!gl.getShaderParameter(s,gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(s));
    gl.attachShader(p,s);
  }
  gl.linkProgram(p);
  if(!gl.getProgramParameter(p,gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(p));
  return p;
}
function buildGrid(gl){
  const g=[], a=[], half=3, step=0.5;
  for(let v=-half;v<=half+1e-6;v+=step){
    g.push(-half,0,v, half,0,v);
    g.push(v,0,-half, v,0,half);
  }
  a.push(0,0,-half, 0,0,half, -half,0,0, half,0,0);
  cloudState.gridCount=g.length/3; cloudState.axisCount=a.length/3;
  gl.bindBuffer(gl.ARRAY_BUFFER,cloudState.gridBuf);
  gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(g),gl.STATIC_DRAW);
  gl.bindBuffer(gl.ARRAY_BUFFER,cloudState.axisBuf);
  gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(a),gl.STATIC_DRAW);
}
function initCloudGL(){
  if(cloudState.gl) return true;
  const cv=document.getElementById('cloud');
  const gl=cv.getContext('webgl',{antialias:true,alpha:false});
  if(!gl){ cloudStatus('浏览器不支持 WebGL'); cloudMsg('浏览器不支持 WebGL，无法显示实时 3D。'); return false; }
  try{
    const pp=cloudShader(gl,POINT_VS,POINT_FS), gp=cloudShader(gl,GRID_VS,GRID_FS);
    cloudState.gl=gl; cloudState.pointProg=pp; cloudState.gridProg=gp;
    cloudState.pointLoc={pos:gl.getAttribLocation(pp,'aPos'),
      h:gl.getAttribLocation(pp,'aH'),
      mvp:gl.getUniformLocation(pp,'uMVP'),
      size:gl.getUniformLocation(pp,'uSize')};
    cloudState.gridLoc={pos:gl.getAttribLocation(gp,'aPos'),
      mvp:gl.getUniformLocation(gp,'uMVP'),
      color:gl.getUniformLocation(gp,'uColor')};
    cloudState.posBuf=gl.createBuffer(); cloudState.hBuf=gl.createBuffer();
    cloudState.gridBuf=gl.createBuffer(); cloudState.axisBuf=gl.createBuffer();
    buildGrid(gl);
    gl.clearColor(0.05,0.06,0.07,1);
    return true;
  }catch(e){
    cloudStatus('WebGL 初始化失败'); cloudMsg('WebGL 初始化失败：'+e.message);
    return false;
  }
}
function drawCloud(){
  const st=cloudState, gl=st.gl;
  if(!gl) return;
  const cv=document.getElementById('cloud');
  const dpr=Math.min(window.devicePixelRatio||1,2);
  const w=Math.max(1,Math.round(cv.clientWidth*dpr));
  const h=Math.max(1,Math.round(cv.clientHeight*dpr));
  if(cv.width!==w||cv.height!==h){ cv.width=w; cv.height=h; }
  gl.viewport(0,0,w,h);
  gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
  gl.enable(gl.DEPTH_TEST);
  const target=[0,0.9,0];
  const cp=Math.cos(st.pitch), sp=Math.sin(st.pitch);
  const eye=[target[0]+st.dist*cp*Math.sin(st.yaw),
             target[1]+st.dist*sp,
             target[2]+st.dist*cp*Math.cos(st.yaw)];
  const mvp=mat4Mul(mat4Perspective(Math.PI/4,w/h,0.05,40),
                    mat4LookAt(eye,target,[0,1,0]));
  if(st.gridVisible){
    gl.useProgram(st.gridProg);
    gl.uniformMatrix4fv(st.gridLoc.mvp,false,mvp);
    gl.bindBuffer(gl.ARRAY_BUFFER,st.gridBuf);
    gl.enableVertexAttribArray(st.gridLoc.pos);
    gl.vertexAttribPointer(st.gridLoc.pos,3,gl.FLOAT,false,0,0);
    gl.uniform4f(st.gridLoc.color,0.34,0.38,0.42,1.0);
    gl.drawArrays(gl.LINES,0,st.gridCount);
    gl.bindBuffer(gl.ARRAY_BUFFER,st.axisBuf);
    gl.vertexAttribPointer(st.gridLoc.pos,3,gl.FLOAT,false,0,0);
    gl.uniform4f(st.gridLoc.color,0.55,0.62,0.68,1.0);
    gl.drawArrays(gl.LINES,0,st.axisCount);
  }
  if(st.count){
    gl.useProgram(st.pointProg);
    gl.uniformMatrix4fv(st.pointLoc.mvp,false,mvp);
    gl.uniform1f(st.pointLoc.size,Math.max(2.0,2.2*dpr));
    gl.bindBuffer(gl.ARRAY_BUFFER,st.posBuf);
    gl.enableVertexAttribArray(st.pointLoc.pos);
    gl.vertexAttribPointer(st.pointLoc.pos,3,gl.FLOAT,false,0,0);
    gl.bindBuffer(gl.ARRAY_BUFFER,st.hBuf);
    gl.enableVertexAttribArray(st.pointLoc.h);
    gl.vertexAttribPointer(st.pointLoc.h,1,gl.FLOAT,false,0,0);
    gl.drawArrays(gl.POINTS,0,st.count);
  }
}
function uploadCloud(j){
  const bin=atob(j.points||'');
  const bytes=new Uint8Array(bin.length);
  for(let i=0;i<bin.length;i++) bytes[i]=bin.charCodeAt(i);
  if(bytes.byteLength<12) return false;
  const pos=new Float32Array(bytes.buffer,0,Math.floor(bytes.byteLength/4));
  const n=Math.floor(pos.length/3);
  if(!n) return false;
  const hs=new Float32Array(n);
  for(let i=0;i<n;i++) hs[i]=Math.min(1,Math.max(0,pos[i*3+1]/1.8));
  const gl=cloudState.gl;
  gl.bindBuffer(gl.ARRAY_BUFFER,cloudState.posBuf);
  gl.bufferData(gl.ARRAY_BUFFER,pos,gl.DYNAMIC_DRAW);
  gl.bindBuffer(gl.ARRAY_BUFFER,cloudState.hBuf);
  gl.bufferData(gl.ARRAY_BUFFER,hs,gl.DYNAMIC_DRAW);
  cloudState.count=n;
  cloudState.gridVisible=(j.frame==='ground');
  return true;
}
function cloudStatus(text){ document.getElementById('cloud_status').textContent=text; }
function cloudMsg(text){
  const el=document.getElementById('cloud_msg');
  if(text){ el.textContent=text; el.style.display='flex'; }
  else{ el.style.display='none'; }
}
async function fetchCloudOnce(){
  if(!initCloudGL()) return false;
  let j;
  try{
    const r=await fetch('/api/cloud/live?max=6000',{cache:'no-store'});
    j=await r.json();
  }catch(e){ cloudStatus('请求失败，请检查健康站服务'); return false; }
  if(!j.ok){ cloudStatus(j.error||'点云不可用'); cloudMsg(j.error||'点云不可用'); return false; }
  if(!uploadCloud(j)){ cloudStatus('当前帧没有点'); return false; }
  cloudMsg(null);
  const now=performance.now();
  if(!cloudState.fpsT){ cloudState.fpsT=now; cloudState.fpsN=0; }
  cloudState.fpsN++;
  let fps='';
  if(now-cloudState.fpsT>1000){
    fps=' · '+(cloudState.fpsN*1000/(now-cloudState.fpsT)).toFixed(1)+' fps';
    cloudState.fpsT=now; cloudState.fpsN=0;
  }
  cloudStatus('点云 '+j.count+' 点 · '+(j.frame==='ground'?'地面坐标系':'相机坐标系')+fps);
  const warn=document.getElementById('cloud_warn');
  if(j.moving){
    warn.style.display='block';
    warn.textContent='头部跟随或底盘跟随已开启：地面参考可能漂移，步态指标请以静止采集为准。';
  }else if(j.frame!=='ground'){
    warn.style.display='block';
    warn.textContent='本帧未拟合出地面，当前为相机坐标系预览；地面网格已隐藏。';
  }else{ warn.style.display='none'; warn.textContent=''; }
  cloudState.hasFrame=true;
  drawCloud();
  return true;
}
function cloudLoop(){
  if(!cloudState.on) return;
  if(!pageVisible){ cloudState.timer=setTimeout(cloudLoop,500); return; }
  fetchCloudOnce().finally(()=>{
    if(cloudState.on) cloudState.timer=setTimeout(cloudLoop,200);
  });
}
function toggleCloud(){
  const b=document.getElementById('btn_cloud');
  if(cloudState.on){
    cloudState.on=false;
    clearTimeout(cloudState.timer); cloudState.timer=null;
    b.textContent='实时 3D：关'; b.classList.remove('on');
    cloudStatus('已关闭');
    cloudState.count=0; cloudState.hasFrame=false; cloudState.gridVisible=false;
    if(cloudState.gl) drawCloud();
    cloudMsg('已关闭实时预览。点“实时 3D”重新开启。');
    return;
  }
  if(!initCloudGL()) return;
  cloudState.on=true;
  b.textContent='实时 3D：开'; b.classList.add('on');
  cloudStatus('连接中…'); cloudMsg('正在获取深度帧…');
  cloudLoop();
}
async function refreshCloud(){
  if(!initCloudGL()) return;
  cloudStatus('刷新中…');
  const ok=await fetchCloudOnce();
  if(!ok && !cloudState.hasFrame) cloudMsg('未取到点云。');
}
(function bindCloudControls(){
  const cv=document.getElementById('cloud');
  cv.addEventListener('pointerdown',e=>{
    cloudState.drag={x:e.clientX,y:e.clientY};
    try{ cv.setPointerCapture(e.pointerId); }catch(_){}
  });
  cv.addEventListener('pointermove',e=>{
    if(!cloudState.drag) return;
    const dx=e.clientX-cloudState.drag.x, dy=e.clientY-cloudState.drag.y;
    cloudState.drag={x:e.clientX,y:e.clientY};
    cloudState.yaw-=dx*0.008;
    cloudState.pitch=Math.max(-0.55,Math.min(1.2,cloudState.pitch+dy*0.006));
    drawCloud();
  });
  const endDrag=()=>{ cloudState.drag=null; };
  cv.addEventListener('pointerup',endDrag);
  cv.addEventListener('pointercancel',endDrag);
  cv.addEventListener('wheel',e=>{
    e.preventDefault();
    cloudState.dist=Math.max(1.5,Math.min(9,cloudState.dist*(1+Math.sign(e.deltaY)*0.08)));
    drawCloud();
  },{passive:false});
  cv.addEventListener('dblclick',()=>{
    cloudState.yaw=0; cloudState.pitch=0.18; cloudState.dist=4.2; drawCloud();
  });
})();

let pollTimer=null;
let captureActive=false;
let pageVisible=!document.hidden;
document.addEventListener('visibilitychange',()=>{
  pageVisible=!document.hidden;
  const live=document.getElementById('live');
  if(pageVisible){
    // Resume: restart the stream and an immediate poll instead of waiting.
    if(live.dataset.ready==='1'){ live.dataset.ready='0'; }
    schedulePoll(0);
  }else{
    // Hidden tab: stop the MJPEG stream (frees camera bandwidth) and halt polls.
    live.dataset.ready='0'; live.removeAttribute('src');
    clearTimeout(pollTimer);
    if(cloudState.on){ clearTimeout(cloudState.timer); cloudState.timer=null; }
  }
});
function schedulePoll(delay){
  clearTimeout(pollTimer);
  pollTimer=setTimeout(poll, delay);
}
async function poll(){
  if(!pageVisible){ schedulePoll(1200); return; }
  try{
    const r=await fetch('/api/status'); const j=await r.json();
    const live=document.getElementById('live');
    if(pageVisible && (!live.src || live.dataset.ready!=='1')){
      live.src=(j.source||'http://127.0.0.1:8080/stream/head').replace('/snapshot/head','/stream/head');
      live.dataset.ready='1';
    }
    document.getElementById('fill').style.width=Math.round((j.progress||0)*100)+'%';
    if(j.error) document.getElementById('msg').textContent=j.error;
    if(j.track_message) document.getElementById('track_msg').textContent=j.track_message;
    if(j.distance_m!==null && j.distance_m!==undefined)
      document.getElementById('m_live_dist').textContent=j.distance_m+' m';
    tracking=!!j.track;
    const b=document.getElementById('btn_track');
    b.textContent='头部跟随：'+(tracking?'开':'关');
    b.classList.toggle('on',tracking);
    following=!!j.follow;
    const bf=document.getElementById('btn_follow');
    const eff=Number(j.follow_target||j.follow_distance||1.0);
    bf.textContent='采集时跟随：'+(following?eff.toFixed(1)+' m':'关');
    bf.classList.toggle('on',following);
    if(j.follow_message) document.getElementById('follow_msg').textContent=j.follow_message;
    if(j.latest) renderLatest(j.latest);
    // A capture just finished when the server flips running back to false.
    if(captureActive && !j.running){ captureActive=false; loadTrend(); }
  }catch(e){}
  // Poll faster while a capture is actually running, slower when idle.
  schedulePoll(captureActive ? 800 : 1500);
}

async function loadTrend(){
  const days=document.getElementById('trend_days').value;
  let rows=[];
  try{ rows=(await (await fetch('/api/history/trend?days='+days)).json()).sessions||[]; }catch(e){ return; }
  const canvas=document.getElementById('trend'), ctx=canvas.getContext('2d');
  ctx.clearRect(0,0,canvas.width,canvas.height);
  const vals=rows.map(x=>Number(x.step_length_m)).filter(v=>isFinite(v));
  if(vals.length){
    const max=Math.max(0.2,...vals), min=Math.min(0,...vals);
    ctx.strokeStyle='#78c6a3'; ctx.lineWidth=3; ctx.beginPath();
    vals.forEach((v,i)=>{const x=30+i*(canvas.width-60)/Math.max(1,vals.length-1), y=canvas.height-30-(v-min)/(max-min||1)*(canvas.height-60); i?ctx.lineTo(x,y):ctx.moveTo(x,y);});
    ctx.stroke();
  }else{
    ctx.fillStyle='#777'; ctx.font='14px system-ui';
    ctx.fillText('所选区间内还没有带深度步长的采集。', 24, canvas.height/2);
  }
  const mean=a=>a.length? (a.reduce((s,v)=>s+Number(v||0),0)/a.length):null;
  const cad=rows.map(x=>x.cadence_spm).filter(v=>isFinite(v));
  const sym=rows.map(x=>x.symmetry_pct).filter(v=>isFinite(v));
  const spd=rows.map(x=>Number(x.gait_speed_mps)).filter(v=>isFinite(v));
  const fr=rows.map(x=>Number(x.fall_risk_index)).filter(v=>isFinite(v));
  const mc=mean(cad), ms=mean(sym), mv=mean(vals), mspd=mean(spd), mfr=mean(fr);
  document.getElementById('trend_stats').innerHTML =
    '<span>采集次数 <b>'+rows.length+'</b></span>'+
    '<span>平均步长 <b>'+(mv!=null?mv.toFixed(2)+' m':'—')+'</b></span>'+
    '<span>平均步频 <b>'+(mc!=null?mc.toFixed(0)+' 步/分':'—')+'</b></span>'+
    '<span>平均膝对称偏差 <b>'+(ms!=null?ms.toFixed(1)+' %':'—')+'</b></span>'+
    '<span>平均 3D 步速 <b>'+(mspd!=null?mspd.toFixed(2)+' m/s':'—')+'</b></span>'+
    '<span>平均 3D 筛查 <b>'+(mfr!=null?mfr.toFixed(0)+'/100':'—')+'</b></span>';
}
document.getElementById('trend_days').addEventListener('change',loadTrend);
poll(); loadHistory(); loadTrend();
</script></body></html>
"""



HISTORY_HTML = r"""<!doctype html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>步态历史</title><style>
body{font:15px system-ui;background:#151719;color:#edf0f1;margin:20px}
header{display:flex;justify-content:space-between;align-items:center;gap:12px}a{color:#89c7b2}
table{border-collapse:collapse;width:100%;margin-top:18px}td,th{text-align:left;border-bottom:1px solid #444;padding:9px}
canvas{width:min(100%,900px);height:320px;background:#202326;margin-top:16px}
.bar{display:flex;align-items:center;gap:14px;flex-wrap:wrap;margin-top:14px}
.bar select{background:#111;color:#eee;border:1px solid #444;border-radius:6px;padding:5px 9px}
.exportbtn{background:#36c;color:#fff;font-size:14px;padding:8px 16px;border:0;border-radius:8px;
  text-decoration:none;cursor:pointer}
.qbadge{display:inline-block;padding:2px 9px;border-radius:999px;font-size:12px;font-weight:600;white-space:nowrap}
.qgood{background:#14402c;color:#6ed6a8;border:1px solid #1f6b48}
.qfair{background:#3d3110;color:#f2c069;border:1px solid #7a5e1c}
.qpoor{background:#42161a;color:#ff8b93;border:1px solid #7c2730}
.stats{display:flex;gap:20px;flex-wrap:wrap;font-size:13px;color:#bbb;margin-top:10px}
.stats b{color:#eee}
.claim{font-size:12px;color:#f2c069;margin-top:8px}
</style></head><body><header><h1>步态记录</h1>
<a class="exportbtn" href="/api/export.csv" download>导出 CSV</a>
<a href="/">返回健康站</a></header>
<div class="bar"><label>显示天数
<select id="days"><option>7</option><option selected>30</option><option>90</option><option>365</option></select></label>
<span id="stats" class="stats"></span></div>
<div class="claim">跌倒风险筛查为内部基线趋势参考，不是医学诊断。</div>
<canvas id="trend" width="900" height="320"></canvas>
<table><thead><tr><th>时间</th><th>数据质量</th><th>步长</th><th>步频(步/分)</th><th>膝对称偏差(%)</th><th>风险</th><th>3D筛查</th></tr></thead><tbody id="rows"></tbody></table>
<script>
const QCLASS={good:'qgood',fair:'qfair',poor:'qpoor'};
const fmt=(v,unit)=>{const n=Number(v);return isFinite(n)?n+(unit||''):'—';};
async function load(){
 const data=await (await fetch('/api/history/trend?days='+document.getElementById('days').value)).json();
 const rows=data.sessions||[], canvas=document.getElementById('trend'), ctx=canvas.getContext('2d');
 ctx.clearRect(0,0,canvas.width,canvas.height);
 const vals=rows.map(x=>Number(x.step_length_m)).filter(v=>isFinite(v));
 ctx.strokeStyle='#78c6a3'; ctx.lineWidth=3;
 if(vals.length){
   const max=Math.max(0.2,...vals), min=Math.min(0,...vals);
   ctx.beginPath(); vals.forEach((v,i)=>{const x=30+i*(canvas.width-60)/Math.max(1,vals.length-1),
     y=canvas.height-30-(v-min)/(max-min||1)*(canvas.height-60); i?ctx.lineTo(x,y):ctx.moveTo(x,y)});ctx.stroke();
 }else{
   ctx.fillStyle='#888'; ctx.font='15px system-ui';
   ctx.fillText('所选区间内还没有带深度步长的采集。',24,canvas.height/2);
 }
 const mean=a=>a.length?(a.reduce((s,v)=>s+Number(v||0),0)/a.length):null;
 const cad=rows.map(x=>x.cadence_spm).filter(v=>isFinite(Number(v)));
 const mc=mean(cad), ms=mean(rows.map(x=>x.symmetry_pct).filter(v=>isFinite(Number(v))));
 const spd=rows.map(x=>Number(x.gait_speed_mps)).filter(v=>isFinite(v));
 const fr=rows.map(x=>Number(x.fall_risk_index)).filter(v=>isFinite(v));
 const mspd=mean(spd), mfr=mean(fr), mv=mean(vals);
 document.getElementById('stats').innerHTML =
   '<span>采集 <b>'+rows.length+'</b> 次</span>'+
   '<span>平均步长 <b>'+(mv!=null?mv.toFixed(2)+' m':'—')+'</b></span>'+
   '<span>平均步频 <b>'+(mc!=null?mc.toFixed(0):'—')+'</b></span>'+
   '<span>平均对称偏差 <b>'+(ms!=null?ms.toFixed(1)+' %':'—')+'</b></span>'+
   '<span>平均 3D 步速 <b>'+(mspd!=null?mspd.toFixed(2)+' m/s':'—')+'</b></span>'+
   '<span>平均 3D 筛查 <b>'+(mfr!=null?mfr.toFixed(0)+'/100':'—')+'</b></span>';
 const body=document.getElementById('rows'); body.replaceChildren();
 for(const item of rows.slice().reverse()){
   const tr=document.createElement('tr');
   const td=(txt)=>{const t=document.createElement('td');t.textContent=txt;tr.appendChild(t);return t;};
   td(item.ts);
   const q=item.quality||{}, qc=document.createElement('td'), pill=document.createElement('span');
   if(q.level){pill.className='qbadge '+(QCLASS[q.level]||'qfair');pill.textContent=q.label||q.level;
     pill.title=(q.reasons||[]).join('；');}
   else{pill.textContent='—';}
   qc.appendChild(pill); tr.appendChild(qc);
   td(fmt(item.step_length_m,' m'));
   td(fmt(item.cadence_spm));
   td(fmt(item.symmetry_pct));
   td(item.risk||'—');
   const frIndex=(item.fall_risk_index!==null && item.fall_risk_index!==undefined)
     ? item.fall_risk_index+'/100' : (item.fall_risk_level||'—');
   td(frIndex);
   body.appendChild(tr);
 }
}
document.getElementById('days').addEventListener('change',load);load();
</script></body></html>"""

