#!/usr/bin/env python3
"""The live companion/chat page served at / on port 8082.

Kept as a plain string (mirroring control_page.py) so the view can be edited
without touching the voice/ASR loop in voice_auto_web.py. This page is the
always-listening companion UI; the simpler push-to-talk page still lives in
voice_web.py and intentionally differs (browser mic recorder, no agent
settings), so the two are separate templates rather than one flag-heavy file.

Camera labels are substituted at render time from config.yaml via render().
"""

HTML = r"""
<html><head><meta charset="utf-8"><title>XLeRobot 养老陪伴</title>
<style>
body{background:#111;color:#eee;font-family:system-ui,sans-serif;margin:0;padding:18px}
h1{font-size:22px;margin:0 0 14px}
.grid{display:grid;grid-template-columns:1.05fr 1fr;gap:16px}
.card{background:#1d1d1f;border-radius:12px;padding:16px}
button{font-size:16px;padding:12px 16px;margin:4px;border:0;border-radius:10px;cursor:pointer}
.stop{background:#d33;color:#fff}.come{background:#2a8;color:#fff}.report{background:#36c;color:#fff}
.track{background:#5a4a8a;color:#fff}.track.on{background:#2a8;color:#04231a;font-weight:600}
.trackpanel{background:#141416;border:1px solid #2c2c30;border-radius:10px;padding:10px 12px;margin-top:8px;
  font-size:13px;display:none;grid-template-columns:1fr 1fr;gap:4px 14px}
.trackpanel.on{display:grid}
.trackpanel .k{color:#8a8a92}.trackpanel .v{color:#e6e6ea;font-variant-numeric:tabular-nums}
.trackpanel .badge{grid-column:1/-1;font-weight:600}
.trackpanel .badge.live{color:#6ed6a8}.trackpanel .badge.search{color:#f2c069}
button:disabled{opacity:.5;cursor:default}
#chat{height:390px;overflow-y:auto;display:flex;flex-direction:column;gap:8px;padding:4px}
.msg{max-width:85%;padding:9px 12px;border-radius:12px;line-height:1.45;white-space:pre-wrap}
.user{align-self:flex-end;background:#2b5f9e;color:#fff}
.bot{align-self:flex-start;background:#2a2a2e;color:#eee}
.sys{align-self:center;color:#888;font-size:12px}
.row{display:flex;gap:8px;margin-top:10px}
input{font-size:16px;padding:11px;border-radius:9px;border:0;flex:1;min-width:0}
#status{font-size:12px;color:#9c9;margin-top:8px;word-break:break-all}
#listenState{font-size:13px;color:#9c9;margin-left:6px}
img{width:100%;background:#000;border-radius:8px;margin-top:8px}
small{color:#888}
.camwrap{display:none}.camwrap.on{display:block}
.camsw{font-size:13px;padding:8px 11px;margin:2px}
.settings{margin-top:10px;padding-top:8px;border-top:1px solid #444}
textarea{width:100%;box-sizing:border-box;font-size:15px;line-height:1.5;padding:10px;border-radius:9px;border:0;color:#111;font-family:inherit;resize:vertical}
label{font-size:13px;color:#bbb;display:flex;flex-direction:column;gap:4px;flex:1;min-width:0}
label input{width:100%;box-sizing:border-box}
.rulebox{white-space:pre-wrap;font-size:12px;color:#9ab;background:#141416;padding:10px;border-radius:8px;margin:6px 0 0;max-height:180px;overflow:auto}
.hint{font-size:12px;color:#888;margin-top:6px}
</style></head><body>
<h1>XLeRobot 养老陪伴 <small>· 自动语音</small>
  <a href="/control" style="font-size:13px;font-weight:400;color:#7ab;margin-left:10px">控制台 →</a></h1>
<div class="grid">
  <div class="card">
    <button class="stop" onclick="send('stop')">停下</button>
    <button class="come" onclick="send('come')">过来</button>
    <button class="report" onclick="send('report')">报告</button>
    <button onclick="send('forward')">前进</button>
    <button onclick="send('backward')">后退</button>
    <button onclick="send('turn_left')">左转</button>
    <button onclick="send('turn_right')">右转</button>
    <button onclick="send('look')">看我</button>
    <div class="row" style="margin-top:8px;align-items:center">
      <button class="track" id="trackHeadBtn" onclick="setTrack('head')">头部跟随</button>
      <button class="track" id="trackFollowBtn" onclick="setTrack('follow')">头部+底盘</button>
      <button class="track" id="trackOffBtn" onclick="setTrack('off')">关闭跟随</button>
      <span id="trackState" style="font-size:13px;color:#9c9;margin-left:6px">跟随: 关</span>
    </div>
    <div id="trackPanel" class="trackpanel">
      <div class="badge" id="trackBadge">● 追踪中</div>
      <div><span class="k">模式</span> <span class="v" id="tpMode">—</span></div>
      <div><span class="k">进程</span> <span class="v" id="tpPid">—</span></div>
      <div><span class="k">人脸距离</span> <span class="v" id="tpDist">—</span></div>
      <div><span class="k">头部 pan/tilt</span> <span class="v" id="tpHead">—</span></div>
    </div>
    <div id="chat"></div>
    <div class="row">
      <input id="text" placeholder="也可以打字：停下 / 过来 / 报告 / 左转 / 看我" onkeydown="if(event.key==='Enter')sendChat()">
      <button onclick="sendChat()">发送</button>
    </div>
    <div class="row">
      <button id="listenBtn" onclick="toggleListen()">暂停监听</button>
      <span id="listenState">🎧 自动监听中，直接说话即可</span>
    </div>
    <div id="status">robot: ...</div>
    <div id="llmStatus">LLM: ...</div>
    <details class="settings"><summary>LLM 设置</summary>
      <div class="row"><input id="llmBase" placeholder="https://api.example.com/v1"><input id="llmModel" placeholder="模型名"></div>
      <div class="row"><input id="llmKey" type="password" placeholder="API key（留空保持不变）"><button onclick="saveLlm()">保存</button></div>
    </details>
    <details class="settings"><summary>智能体设置：提示词 / 温度 / 记忆</summary>
      <div class="row">
        <label>名字<input id="agentName" maxlength="24" placeholder="小乐"></label>
        <label>温度 0–1.5<input id="agentTemp" type="number" min="0" max="1.5" step="0.1"></label>
      </div>
      <div class="row">
        <label>回复上限 tokens<input id="agentTokens" type="number" min="50" max="1200" step="10"></label>
        <label>历史消息条数<input id="agentHist" type="number" min="0" max="20" step="1"></label>
        <label>超时 s<input id="agentTimeout" type="number" min="3" max="60" step="1"></label>
      </div>
      <label style="margin-top:10px">可编辑提示词（附加在固定规则之后）
        <textarea id="agentPrompt" rows="6" maxlength="4000"></textarea></label>
      <div class="row">
        <button onclick="saveAgent()">保存</button>
        <button onclick="resetAgent()">恢复默认</button>
        <span id="agentMsg" class="hint"></span>
      </div>
      <details><summary>固定规则（安全约束，不可修改）</summary><pre class="rulebox" id="lockedRules"></pre></details>
      <div class="hint">保存在 data/agent/settings.json，下一条对话生效，不需要重启。</div>
    </details>
  </div>
  <div class="card">
    <strong>实时相机</strong>
    <div>
      <button class="camsw" onclick="showCam('head')">头部</button>
      <button class="camsw" onclick="showCam('left')">左腕</button>
      <button class="camsw" onclick="showCam('right')">右腕</button>
      <button class="camsw" onclick="showCam('all')">三路</button>
    </div>
    <div id="wrap_head" class="camwrap"><img id="cam_head" src=""><small>head · __CAM_HEAD__</small></div>
    <div id="wrap_left" class="camwrap"><img id="cam_left" src=""><small>__CAM_LEFT__</small></div>
    <div id="wrap_right" class="camwrap"><img id="cam_right" src=""><small>__CAM_RIGHT__</small></div>
  </div>
</div>
<script>
const camBase = location.protocol + '//' + location.hostname + ':8080';
document.getElementById('cam_head').src = camBase + '/stream/head?ts=' + Date.now();
document.getElementById('cam_left').src = camBase + '/stream/left?ts=' + Date.now();
document.getElementById('cam_right').src = camBase + '/stream/right?ts=' + Date.now();
function showCam(name){
  for(const n of ['head','left','right']){
    document.getElementById('wrap_'+n).classList.toggle('on', name==='all' || name===n);
  }
}
showCam('all');
const chatEl=document.getElementById('chat');
function addMsg(role,text){
  const d=document.createElement('div');
  d.className='msg '+role; d.textContent=text; chatEl.appendChild(d);
  chatEl.scrollTop=chatEl.scrollHeight;
}
let lastId=0;
async function pollMsgs(){
  try{
    const r=await fetch('/api/messages?after='+lastId); const j=await r.json();
    for(const m of j.messages){ lastId=m.id; addMsg(m.role==='bot'?'bot':(m.role==='user'?'user':'sys'), m.text); }
    const st=document.getElementById('listenState');
    if(j.paused) st.textContent='🔊 正在说话...';
    else if(j.listening) st.textContent='🎧 自动监听中，直接说话即可';
    else st.textContent='⏸ 监听已暂停';
  }catch(e){}
}
async function send(intent){
  try{ await fetch('/api/command',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({intent})}); }
  catch(e){ addMsg('sys','错误: '+e); }
  pollMsgs();
}
async function sendChat(){
  const el=document.getElementById('text'); const t=el.value.trim(); if(!t) return;
  el.value='';
  try{ await fetch('/api/chat',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({text:t})}); }
  catch(e){ addMsg('sys','错误: '+e); }
  pollMsgs();
}
async function toggleListen(){
  const cur=document.getElementById('listenBtn').textContent.indexOf('暂停')>=0;
  await fetch('/api/listen',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({enabled:!cur})});
  document.getElementById('listenBtn').textContent = cur ? '继续监听' : '暂停监听';
  pollMsgs();
}
async function setTrack(mode){
  const body = mode === 'off' ? {on:false} : {on:true, mode};
  try{
    const r = await fetch('/api/track',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
    const j = await r.json();
    if(!r.ok || j.ok === false){ addMsg('sys','跟随错误: '+(j.error||('HTTP '+r.status))); }
  }catch(e){ addMsg('sys','跟随错误: '+e); }
  pollTrack();
}
async function pollTrack(){
  let j;
  try{ j = await (await fetch('/api/track')).json(); }catch(e){ return; }
  const running = !!j.running, mode = j.mode || null;
  document.getElementById('trackHeadBtn').classList.toggle('on', running && mode==='head');
  document.getElementById('trackFollowBtn').classList.toggle('on', running && mode==='follow');
  document.getElementById('trackOffBtn').classList.toggle('on', !running);
  document.getElementById('trackState').textContent =
    running ? ('跟随: ' + (mode==='follow' ? '头部+底盘' : '仅头部') + ' (pid ' + j.pid + ')')
            : '跟随: 关';
  const panel = document.getElementById('trackPanel');
  panel.classList.toggle('on', running);
  if(!running) return;
  const t = j.telemetry || {};
  document.getElementById('tpMode').textContent = mode==='follow' ? '头部+底盘' : '仅头部';
  document.getElementById('tpPid').textContent = j.pid;
  const face = !!t.face_present;
  const badge = document.getElementById('trackBadge');
  badge.textContent = face ? '● 已锁定人脸' : '○ 正在寻找…';
  badge.className = 'badge ' + (face ? 'live' : 'search');
  document.getElementById('tpDist').textContent =
    (t.distance_m === null || t.distance_m === undefined) ? '未测得' : (t.distance_m + ' m');
  document.getElementById('tpHead').textContent =
    (t.pan === undefined) ? '—' : (t.pan + ' / ' + t.tilt);
}
async function pollStatus(){
  try{
    const r=await fetch('/api/status'); const j=await r.json();
    document.getElementById('status').textContent='robot: '+JSON.stringify(j);
    const llm=j.llm||{};
    document.getElementById('llmStatus').textContent = !llm.configured ? 'LLM: 未配置' :
      llm.ok===true ? `LLM: ${llm.model} · ${llm.latency_ms} ms` :
      llm.ok===false ? `LLM: 离线 (${llm.error})` : `LLM: ${llm.model} · 尚未检测`;
    document.getElementById('llmBase').value ||= llm.base_url || '';
    document.getElementById('llmModel').value ||= llm.model || '';
  }catch(e){ document.getElementById('status').textContent='robot: offline'; }
}
async function saveLlm(){
  const body={base_url:document.getElementById('llmBase').value,model:document.getElementById('llmModel').value};
  const key=document.getElementById('llmKey').value;if(key) body.api_key=key;
  const r=await fetch('/api/llm/config',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
  const result=await r.json();
  document.getElementById('llmKey').value='';
  document.getElementById('llmStatus').textContent=result.ok?'LLM 配置已保存':'保存失败: '+(result.error||'未知错误');
  pollStatus();
}
async function loadAgent(){
  const r=await fetch('/api/agent/settings');
  if(!r.ok) throw new Error('无法加载设置');
  const j=await r.json(), v=j.values;
  for(const [id,key] of Object.entries({agentName:'name',agentTemp:'temperature',agentTokens:'max_tokens',agentHist:'history_turns',agentTimeout:'timeout_s',agentPrompt:'prompt'})){
    document.getElementById(id).value=v[key];
  }
  document.getElementById('lockedRules').textContent=j.locked_rules;
}
async function saveAgent(){
  const msg=document.getElementById('agentMsg');
  try{
    const body={name:document.getElementById('agentName').value,prompt:document.getElementById('agentPrompt').value};
    for(const [id,key] of Object.entries({agentTemp:'temperature',agentTokens:'max_tokens',agentHist:'history_turns',agentTimeout:'timeout_s'})){
      const raw=document.getElementById(id).value;
      if(!raw.trim()) throw new Error('请填写所有数字参数');
      body[key]=Number(raw);
    }
    const r=await fetch('/api/agent/settings',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
    const j=await r.json();
    if(!r.ok) throw new Error(j.error||'保存失败');
    await loadAgent(); msg.textContent='已保存，下一条对话生效';
  }catch(e){msg.textContent=e.message;}
}
async function resetAgent(){
  if(!confirm('恢复默认提示词和参数？')) return;
  const msg=document.getElementById('agentMsg');
  try{
    const r=await fetch('/api/agent/settings',{method:'DELETE'});
    if(!r.ok) throw new Error('恢复失败');
    await loadAgent(); msg.textContent='已恢复默认';
  }catch(e){msg.textContent=e.message;}
}
loadAgent().catch(e=>{document.getElementById('agentMsg').textContent=e.message;});
setInterval(pollMsgs,700);
setInterval(pollStatus,2000);
setInterval(pollTrack,2000);
pollMsgs(); pollStatus(); pollTrack();
</script></body></html>
"""


def render(cam_labels):
    """Substitute stable camera identities into the page template."""
    return (HTML
            .replace("__CAM_HEAD__", cam_labels["head"])
            .replace("__CAM_LEFT__", cam_labels["left"])
            .replace("__CAM_RIGHT__", cam_labels["right"]))
