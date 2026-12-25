"use strict";
const $ = id => document.getElementById(id);
let socket, authenticated = false, status, catalog, id = 0, lastStatusAt = 0;
const STATUS_PAUSE_MS = 1000, RECONNECT_AFTER_MS = 5000;
let connectionWanted = true, suspended = false, reconnectTimer = null, connectTimer = null;
let reconnectDelay = 500, statusStale = false;
let token = new URLSearchParams(location.hash.slice(1)).get("token") || "";
try {
  if (token) sessionStorage.setItem("operator.session", token);
  else token = sessionStorage.getItem("operator.session") || "";
} catch (_) { /* Browser privacy mode can disable tab storage. */ }
const pairedAlias = new URLSearchParams(location.hash.slice(1)).get("pair") || "";
async function exchangeAlias() {
  if (!pairedAlias || location.protocol !== "https:") return false;
  try {
    const r = await fetch("/voice/api/pair", {method:"POST", body:pairedAlias, cache:"no-store"});
    if (!r.ok) return false;
    const next = (await r.json()).public_token;
    if (typeof next !== "string" || !next) return false;
    token = next;
    try { sessionStorage.setItem("operator.session", token); } catch (_) {}
    return true;
  } catch (_) { return false; }
}
let lastActionCatalog = "", lastPolicyCatalog = "", lastPlannerCatalog = "";
let lastVelocityCatalog = "";
let requestedPreset = "";
let previewTicket = "";
const booth = window.OperatorBooth?.mount($, () => document.createElement("button"),
  step => request("interaction", {action:step.action, booth_step:step.id}), async ticket => {
    const response = await fetch("/voice/api/booth-narration?client=booth-web", {
      method:"POST", headers:{"X-Operator-Token":token}, body:ticket, cache:"no-store"
    });
    if (!response.ok) {
      const data = await response.json().catch(() => ({}));
      throw new Error(data.error || "语音服务不可用");
    }
  }, async sequence => (await call("booth_voice_ticket", {sequence})).data.ticket);
if (booth && window.OperatorBoothRecorder && window.isSecureContext && navigator.mediaDevices?.getUserMedia) {
  window.OperatorBoothRecorder($("booth-record"), $("booth-status"), booth, () => token);
}
const forum = window.OperatorForum?.mount($, async () => {
  const r = await fetch("/voice/api/forum", {headers:{"X-Operator-Token":token}, cache:"no-store"});
  if (!r.ok) throw new Error("节目服务未连接");
  return r.json();
}, action => request("interaction", {action}), () => request("cancel"));
const fullAudio = window.OperatorFullAudio?.mount($, async (kind, payload) => {
  const grant = await call("audio_ticket", {kind});
  const r = await fetch("/voice/api/full-audio?client=audio-web", {method:"POST", cache:"no-store",
    headers:{"X-Operator-Token":token,"Content-Type":"application/json"},
    body:JSON.stringify({ticket:grant.data.ticket, kind, payload})});
  const data = await r.json();
  if (!r.ok) throw new Error(data.error || "音频服务不可用");
  return data;
});
const motion = new window.OperatorTeleop.Motion();
const keys = new Set();
const pointers = new Map();
const stickPointers = new Map();
const stickValues = {move: {x:0,y:0}, turn: {x:0,y:0}};
let inputMode = 'buttons';
let velocityDirty = false, motionEpoch = 0;
let activeRequest = 0, adminLoginWaiting = false;
const pending = new Map();
let lastClientEvent = "", lastClientEventAt = -Infinity;
function clientEvent(event, detail = "") {
  if (!authenticated || !socket || socket.readyState !== WebSocket.OPEN) return;
  const signature = `${event}:${detail}`, now = performance.now();
  if (signature === lastClientEvent && now - lastClientEventAt < 1000) return;
  lastClientEvent = signature; lastClientEventAt = now;
  call('client_event', {event, detail:String(detail).slice(0, 256)}).catch(() => {});
}
const messages = {unavailable:"当前运行环境不可用",not_owner:"请先接管控制",busy:"其他客户端持有控制权，或请求正在处理",not_ready:"操作条件尚未满足",fault:"故障已锁存",unauthorized:"配对已失效，请重新扫描操作二维码",timeout:"确认超时，请检查当前状态",admin_required:"请先登录管理员",rate_limited:"尝试次数过多，请稍后再试"};
const operationNames = {state:"状态切换",policy:"策略切换",interaction:"开始动作",cancel:"取消动作",ack:"故障确认",reference_start:"开始参考动作",planner:"启动规划器",planner_stop:"停止规划器"};
const phaseNames = {accepted:"待确认",completed:"已确认",rejected:"已拒绝",expired:"确认超时",cancelled:"已撤销",sent:"已发送"};
const actionPhases = {IDLE:"就绪",BLEND_IN:"进入",PLAYING:"播放",HOLDING:"保持",BLEND_OUT:"收回",FINISHED:"完成",REJECTED:"拒绝"};
const plannerPhases = {IDLE:"未启动",LOADING:"加载中",WARMING:"预热中",READY:"已加载",GENERATING:"生成中",RUNNING:"运行中",STOPPING:"停止中",FAILED:"失败"};
const plannerHints = {LOADING:"正在加载规划器，机器人保持待命",WARMING:"正在预热规划器，机器人保持待命",GENERATING:"正在生成动作，机器人保持待命",STOPPING:"正在停止并回到待命"};
// 这些阶段里参考动作归规划器所有，或正在交给它、收回来
const plannerEngagedPhases = ['LOADING','WARMING','GENERATING','RUNNING','STOPPING'];
const plannerPreparingPhases = ['LOADING','WARMING','GENERATING'];
const descriptions = {"voice authorized":"已授权语音动作","navigation enabled":"已允许导航，等待新速度","control acquired":"已取得控制权","released":"控制权已释放","control renewed":"控制权已续期","velocity accepted":"速度请求已受理","control entered requested state":"机器人已切换状态","control selected requested policy":"机器人已采用所选策略","control handled action request":"机器人已处理动作请求","control handled planner request":"机器人已处理规划器请求","no motion planner is active":"当前没有运行中的规划器","control acknowledged fault":"故障已确认","already in requested state":"已经在请求状态"};
const inApp = navigator.userAgent.includes("SpaceMITOperatorApp");
history.replaceState(null, "", location.pathname);
window.addEventListener('hashchange', () => {
  const paired = new URLSearchParams(location.hash.slice(1)).get('token');
  if (!paired) return;
  token = paired;
  try { sessionStorage.setItem('operator.session', token); } catch (_) {}
  history.replaceState(null, '', location.pathname);
  closeConnection(); window.operatorReconnect();
});
function tell(text) { $("message").textContent = text; }
function closeConnection() {
  const previous = socket;
  previewTicket = "";
  socket = null;
  clearTimeout(connectTimer); connectTimer = null;
  authenticated = false; activeRequest = 0; requestedPreset = ''; endMotion(false);
  statusStale = false;
  if (status) { status.online = false; status.owns_control = false; status.owner = ""; }
  for (const p of pending.values()) { clearTimeout(p.timer); p.reject(new Error("连接已断开")); }
  pending.clear(); previous?.close(); render();
}
function scheduleReconnect() {
  if (!connectionWanted || !token || suspended || document.hidden || reconnectTimer !== null) return;
  reconnectTimer = setTimeout(() => { reconnectTimer = null; connect(); }, reconnectDelay);
  reconnectDelay = Math.min(reconnectDelay * 2, 5000);
  tell("连接暂不可用，正在自动重连，无需重新扫码"); render();
}
function call(op, args = {}, timeout = 2000) {
  return new Promise((resolve, reject) => {
    if (!socket || socket.readyState !== WebSocket.OPEN) { reject(new Error("连接已断开")); return; }
    const request = ++id;
    const timer = setTimeout(() => { pending.delete(request); reject(new Error(messages.timeout)); }, timeout);
    pending.set(request, {resolve, reject, timer});
    socket.send(JSON.stringify({v:1,id:request,op,args}));
  });
}
async function request(op, args = {}) {
  const current = socket;
  try {
    const r = await call(op, args);
    if (socket !== current) return null;
    if (r.data?.request?.phase === "accepted") activeRequest = r.data.request.sequence;
    if (op === "startup" && r.ok && status?.environment === "sim") {
      tell("正在重载仿真，重连后请重新接管");
      return r;
    }
    tell(r.code === "accepted" ? (r.data?.request.phase === 'sent' ? "请求已发送" : "请求已受理，等待机器人确认") : (descriptions[r.message] || r.message || "操作完成"));
    return r;
  }
  catch (e) { if (socket === current) tell(e.message); return null; }
}
function connect() {
  if (!token) { $("login").hidden = false; return; }
  if (!connectionWanted || suspended || document.hidden) return;
  if (socket && [WebSocket.CONNECTING, WebSocket.OPEN].includes(socket.readyState)) return;
  clearTimeout(reconnectTimer); reconnectTimer = null;
  closeConnection(); id = 0;
  socket = new WebSocket(`${location.protocol === "https:" ? "wss:" : "ws:"}//${location.host}/api/v1/ws`);
  const current = socket;
  $("connection").textContent = "连接中";
  connectTimer = setTimeout(() => {
    if (socket === current) { closeConnection(); scheduleReconnect(); }
  }, RECONNECT_AFTER_MS);
  socket.onopen = async () => {
    if (socket !== current) return;
    try {
      const r = await call("hello", {token, voice_monitor:true, name:navigator.userAgent.includes("SpaceMITOperatorApp") ? "android" : "web"});
      if (socket !== current) return;
      clearTimeout(connectTimer); connectTimer = null; reconnectDelay = 500;
      authenticated = true; catalog = r.data.catalog; status = r.data.status;
      previewTicket = r.data.preview_ticket || "";
      lastStatusAt = performance.now();
      $("robot").textContent = catalog.robot;
      if ($("voice-robot")) $("voice-robot").textContent = catalog.robot;
      voicePort = Number.isInteger(catalog.voice_chat_port) ? catalog.voice_chat_port : 0;
      showPublicPage();
      document.title = `${catalog.robot} · 操作台`;
      $("login").hidden = true;
      tell("已连接，尚未申请控制权"); render();
    } catch (e) {
      if (socket !== current) return;
      if (e.code === "unauthorized") {
        const previous = token;
        connectionWanted = !!pairedAlias && await exchangeAlias() && token !== previous;
      }
      closeConnection();
      if (connectionWanted) scheduleReconnect();
      else { tell(e.message); $("login").hidden = false; }
    }
  };
  socket.onmessage = event => {
    if (socket !== current) return;
    let r;
    try {
      r = JSON.parse(event.data);
      if (r.v !== 1) throw new Error("不支持的协议版本");
    } catch (e) {
      clientEvent('protocol_error', e.message);
      tell(e.message); closeConnection(); scheduleReconnect(); return;
    }
    try {
      if (r.event === "status") {
        status = r.data; lastStatusAt = performance.now();
        if (statusStale) { statusStale = false; tell("状态更新已恢复，旧遥控输入不会继续执行"); }
        if (!status.owns_control || status.automation?.returning || !status.online || status.state !== "RL" || status.fault?.latched) {
          endMotion(false);
        }
        render(); return;
      }
      // 驱动上报的运行环境变化后，服务端重发按环境过滤的目录
      if (r.event === "catalog") { catalog = r.data; render(); return; }
      const waiting = pending.get(r.id);
      if (!waiting) return;
      pending.delete(r.id); clearTimeout(waiting.timer);
      if (r.ok) waiting.resolve(r);
      else waiting.reject(Object.assign(new Error(`${messages[r.code] || r.code}: ${r.message}`), {code:r.code,remote:true}));
    } catch (e) {
      clientEvent('ui_error', e.message);
      endMotion(); tell(`界面更新异常：${e.message}；连接保留，请刷新页面`);
    }
  };
  socket.onclose = event => {
    if (socket !== current) return;
    adminLoginWaiting = false;
    $("admin-submit").disabled = false;
    if ($("admin-dialog").open) $("admin-message").textContent = "连接已断开，请重连后登录";
    console.warn('operator socket closed', event.code, event.reason);
    closeConnection(); scheduleReconnect();
  };
}
function activePolicy() { return catalog?.policies.find(p => p.name === status?.policy); }
function plannerEngaged() { return plannerEngagedPhases.includes(status?.planner?.phase); }
// 规划器运行时速度指令由它接收，限速和快慢档按它在目录里的登记；其余时候按当前策略
function commandProfile() {
  const policy = activePolicy();
  if (status?.planner?.phase !== 'RUNNING') return policy;
  return policy?.planners?.find(planner => planner.name === status.planner.name) || policy;
}
// Instruction mode keeps one planner session open between commands. Only exit
// releases the planner. Never infer execution from an HTTP/WebSocket acknowledgement.
let instructionSignature = "", resumeArgument = "";
const mic = $("instruction-mic"), transcript = $("instruction-transcript");
let recording = null;
function endRecording(note) {
  if (!recording) return;
  clearTimeout(recording.limit);
  recording = null;
  mic.dataset.recording = "false";
  mic.querySelector("span").textContent = "按住说话";
  transcript.textContent = note;
}
function cancelRecording(note = "录音已取消") {
  if (!recording) return;
  endRecording(note);
  if (authenticated) call("instruction_mic", {action:"cancel"}).catch(() => {});
}
function micAvailable() {
  return catalog?.instruction_asr && status?.environment === "sim" && status.online && status.owns_control &&
    status.state === "RL" && status.planner?.phase === "RUNNING" && status.planner.name === instructionPlanner()?.name &&
    status.request?.phase !== "accepted" && !status.fault?.active && !status.fault?.latched &&
    authenticated && !suspended && !document.hidden && document.body.dataset.mode === "control" &&
    performance.now() - lastStatusAt < STATUS_PAUSE_MS;
}
mic.oncontextmenu = e => e.preventDefault();
mic.onpointerdown = async e => {
  if (e.button !== 0 || !e.isPrimary || recording || mic.disabled || !micAvailable()) return;
  e.preventDefault();
  mic.setPointerCapture(e.pointerId);
  const run = recording = {pointer:e.pointerId, sequence:status.planner.sequence};
  transcript.textContent = "正在打开麦克风…";
  try {
    await call("instruction_mic", {action:"start"}, 2500);
    if (recording !== run) return;
    if (!micAvailable() || run.sequence !== status.planner.sequence) return cancelRecording();
    run.ready = true;
    run.limit = setTimeout(() => cancelRecording("录音超时，请重试"), 7500);
    mic.dataset.recording = "true";
    mic.querySelector("span").textContent = "松开发送";
    transcript.textContent = "正在录音，请说一条指令";
  } catch {
    if (recording === run) cancelRecording("无法录音，请检查控制板麦克风和语音服务");
  }
};
mic.onpointercancel = mic.onlostpointercapture = e => {
  if (recording?.pointer === e.pointerId) cancelRecording();
};
mic.onpointerup = async e => {
  const run = recording;
  if (!run || run.pointer !== e.pointerId) return;
  if (!run.ready) return cancelRecording("请等麦克风就绪再说话");
  run.pointer = null;
  clearTimeout(run.limit);
  mic.dataset.recording = "false";
  mic.querySelector("span").textContent = "识别中…";
  transcript.textContent = "正在识别";
  try {
    const {data} = await call("instruction_mic", {action:"finish"}, 8500);
    if (recording !== run) return;
    if (!micAvailable() || run.sequence !== status.planner.sequence) return endRecording("本次指令已失效");
    const choices = instructionPlanner().presets.map(p => ({
      key:p.key, label:p.display_name, aliases:[p.display_name, ...(p.aliases || [])]
    }));
    choices.push({key:"", label:"停止动作", aliases:["停", "停下", "停止", "停止动作", "停下来"]});
    choices.push({key:resumeArgument, label:"继续", resume:true, aliases:["继续", "继续执行"]});
    const match = window.OperatorBooth.matchStep(choices, data.text);
    if (!match) return endRecording(data.text ? "未匹配指令 · " + data.text : "未听清，请重试");
    if (match.resume && (!match.key || status.planner.preset_argument)) return endRecording("没有可继续的动作");
    endRecording(data.text + " → " + match.label);
    sendInstruction(match.key);
  } catch {
    if (recording === run) cancelRecording("识别失败，请重试");
  }
};
function instructionPlanner() {
  return activePolicy()?.planners?.find(p => p.instruction_mode);
}
function renderInstructions(planner, canControl, busy, actionBusy) {
  const current = status?.planner;
  const selected = planner && current?.name === planner.name;
  const engaged = selected && plannerEngaged();
  const running = engaged && current.phase === "RUNNING";
  const argument = running ? current.preset_argument || "" : "";
  const canSend = running && canControl && !busy;
  $("instruction-voice").hidden = !running || !catalog?.instruction_asr || status?.environment !== "sim";
  mic.disabled = !canSend || !micAvailable();
  if (recording && (mic.disabled || recording.sequence !== current?.sequence)) cancelRecording();
  if (!running || !canControl) transcript.textContent = "对着控制板麦克风说出下方指令";
  const signature = JSON.stringify([status?.policy, planner?.name, planner?.presets]);
  if (signature !== instructionSignature) {
    instructionSignature = signature;
    resumeArgument = "";
    const groups = new Map();
    for (const preset of planner?.presets || []) {
      const group = preset.group || "";
      if (!groups.has(group)) {
        const row = document.createElement("div");
        if (group) {
          const label = document.createElement("strong");
          label.textContent = group;
          row.append(label);
        }
        groups.set(group, row);
      }
      const button = document.createElement("button");
      button.type = "button";
      button.textContent = preset.display_name || preset.key;
      button.value = preset.key;
      button.onclick = () => sendInstruction(preset.key);
      groups.get(group).append(button);
    }
    $("instruction-presets").replaceChildren(...groups.values());
  }
  $("instruction-panel").hidden = !planner;
  if (!planner) return;
  if (!engaged || !status.owns_control || status.state !== "RL") resumeArgument = "";
  else if (argument) resumeArgument = argument;
  const preset = planner.presets?.find(p => p.key === argument);
  const phase = !selected ? "IDLE" : current.phase;
  $("instruction-state").textContent = running
    ? (!argument ? "等待指令" : current.plan_count ? "执行中" : "等待动作")
    : plannerPhases[phase] || phase;
  $("instruction-detail").textContent = running
    ? (argument ? plannerSummary(current, preset?.display_name || argument) : current.detail || "保持待命，点击预设开始动作")
    : selected && current.detail ? current.detail : plannerHints[phase] || "在当前仿真场景中操作";
  $("enter-instruction").hidden = !!engaged;
  $("enter-instruction").disabled = !canControl || busy || actionBusy || plannerEngaged();
  $("instruction-controls").hidden = !engaged;
  $("stop-instruction").disabled = !canSend || (!argument && !recording);
  $("resume-instruction").hidden = !resumeArgument || !!argument;
  $("resume-instruction").disabled = !canSend;
  $("exit-instruction").disabled = !canControl || busy || phase === "STOPPING";
  for (const button of $("instruction-presets").querySelectorAll("button")) {
    button.disabled = !canSend;
    button.setAttribute("aria-pressed", String(argument === button.value));
  }
}
function sendInstruction(argument) {
  cancelRecording();
  const planner = instructionPlanner();
  if (!planner || !status.owns_control || status.state !== "RL") return;
  endMotion();
  return request("planner", {name: planner.name, argument});
}
function plannerSummary(planner, name) {
  if (!planner) return '';
  const parts = [];
  if (plannerHints[planner.phase]) parts.push(plannerHints[planner.phase]);
  if (planner.phase === 'RUNNING') {
    if (name) parts.push(name);
    if (planner.plan_count > 0) parts.push(`已规划 ${planner.plan_count} 次`);
    if (planner.last_plan_ms > 0) parts.push(`单次 ${planner.last_plan_ms.toFixed(0)} ms`);
    if (planner.plan_rate_hz > 0) parts.push(`${planner.plan_rate_hz.toFixed(1)} 次/秒`);
    if (planner.reference_remaining_s > 0) parts.push(`参考余量 ${planner.reference_remaining_s.toFixed(2)} s`);
  }
  if (planner.detail) parts.push(planner.detail);
  return parts.join(' · ');
}
function controlOwnerLabel(owner, owns) {
  if (owns) return "本客户端已接管";
  if (!owner) return "无人持有";
  const names = {gamepad:"手柄",web:"其他网页",android:"手机 App",terminal:"终端",voice:"语音"};
  const client = owner.replace(/#\d+$/, "");
  return Object.prototype.hasOwnProperty.call(names, client) ? `${names[client]}已接管控制权` : owner;
}
// Only WebRTC negotiation goes through HTTP. The receive-only video track is independent of teleop.
let previewSession = null;
function updatePreview(active, firstPerson = false) {
  if ((previewSession?.source || false) === (active || false)) return;
  if (previewSession) {
    previewSession.replaced = !!active;
    previewSession.abort();
    previewSession = null;
  }
  const panel = $("camera-preview"), video = $("camera-frame"), note = $("camera-note");
  panel.hidden = !active;
  if (!active) {
    video.srcObject = null; video.hidden = true;
    return;
  }
  $("camera-title").textContent = firstPerson ? "移动操作 · 第一视角" : "相机预览";
  $("camera-legend").hidden = firstPerson;
  video.width = firstPerson ? 320 : 640;
  video.height = firstPerson ? 240 : 180;
  video.setAttribute("aria-label", firstPerson ? "移动操作相机画面" : "彩色画面与对齐深度");
  const session = new AbortController(), ticket = previewTicket;
  session.source = active;
  previewSession = session;
  const headers = {Authorization:'Bearer ' + ticket, 'Content-Type':'application/sdp'};
  session.signal.addEventListener('abort', () => {
    if (!session.replaced) fetch('/api/v1/camera', {method:'DELETE', headers, keepalive:true}).catch(() => {});
  }, {once:true});
  const connectVideo = async () => {
    if (session.signal.aborted) return;
    let pc, timer, done = false, watchdog, lastFrame = 0, lastCount = -1;
    const close = () => {
      if (done) return;
      done = true; clearTimeout(timer); clearInterval(watchdog);
      session.signal.removeEventListener('abort', close);
      pc?.close(); video.srcObject = null; video.hidden = true;
      if (!session.signal.aborted) {
        note.textContent = "相机画面暂不可用，正在重连"; setTimeout(connectVideo, 1200);
      }
    };
    session.signal.addEventListener('abort', close, {once:true});
    try {
      note.textContent = "正在连接相机";
      pc = new RTCPeerConnection({iceServers:[]});
      pc.addTransceiver('video', {direction:'recvonly'});
      pc.ontrack = e => { video.srcObject = new MediaStream([e.track]); video.play().catch(close); };
      pc.onconnectionstatechange = () => {
        if (['failed','disconnected'].includes(pc.connectionState)) close();
      };
      timer = setTimeout(close, 18000);
      await pc.setLocalDescription(await pc.createOffer());
      if (pc.iceGatheringState !== 'complete') await new Promise(resolve => {
        const wait = setTimeout(resolve, 2000);
        pc.onicegatheringstatechange = () => {
          if (pc.iceGatheringState === 'complete') { clearTimeout(wait); resolve(); }
        };
      });
      if (done) return;
      const answer = await fetch('/api/v1/camera', {method:'POST', headers, signal:session.signal,
        body:pc.localDescription.sdp});
      if (!answer.ok) throw new Error();
      await pc.setRemoteDescription({type:'answer', sdp:await answer.text()});
      if (done) return;
      clearTimeout(timer); lastFrame = performance.now();
      watchdog = setInterval(() => {
        const quality = video.getVideoPlaybackQuality();
        const count = quality.totalVideoFrames - quality.droppedVideoFrames;
        if (count > 0 && count !== lastCount) {
          lastFrame = performance.now(); lastCount = count; video.hidden = false; note.textContent = '';
        } else if (performance.now() - lastFrame > (lastCount < 0 ? 10000 : 2500)) close();
      }, 250);
    } catch (_) { close(); }
  };
  connectVideo();
}
const voiceLabels = {stage:"收音", raw:"原文", heard:"识别", intent:"意图", action:"动作", reply:"回复"};
let lastActivity;
function renderVoiceMonitor(events) {
  const panel = $("voice-monitor");
  const visible = Array.isArray(events);
  panel.hidden = !visible;
  if (!visible) panel.open = false;
  const key = visible ? JSON.stringify(events) : null;
  if (lastActivity === key) return;
  lastActivity = key;
  const recent = visible ? events.slice().reverse() : [];
  const latest = recent[0];
  const heard = recent.find(event => event.kind === "heard" || event.kind === "raw" || event.kind === "stage");
  const detail = latest && latest !== heard && heard?.kind === "heard" ? "「" + heard.text + "」 · " : "";
  $("voice-latest").textContent = latest ? detail + latest.text : visible ? "等待唤醒" : "";
  const rows = recent.map(event => {
    const row = document.createElement("li"), label = document.createElement("span");
    row.dataset.kind = event.kind;
    label.textContent = voiceLabels[event.kind];
    row.append(label, event.text);
    return row;
  });
  $("voice-history").replaceChildren(...rows);
}

function render() {
  const trajectory = status?.trajectory_enabled ?? catalog?.trajectory_enabled ?? false;
  document.body.dataset.trajectory = String(trajectory);
  $("inference-status").hidden = trajectory;
  document.querySelector('.policy-section').hidden = trajectory;
  document.querySelector('.motion').hidden = trajectory;
  document.querySelector('.mobile-views').hidden = trajectory;
  if (trajectory) document.body.dataset.view = 'control';
  const activeMode = $("active-mode");
  activeMode.dataset.state = trajectory ? 'TRAJECTORY' : 'RL';
  activeMode.querySelector('strong').textContent = trajectory ? '动作' : '策略控制';
  activeMode.querySelector('span').textContent = trajectory ? 'TRAJECTORY' : 'RL';
  const fresh = performance.now() - lastStatusAt < STATUS_PAUSE_MS;
  const online = authenticated && status?.online && fresh;
  const admin = authenticated && (status?.admin || !catalog?.admin_required);
  const managed = online && status.automation;
  const held = online && admin && status.owns_control;
  const owns = held && !managed?.returning;
  const interrupt = managed && (managed.source === 'navigation' || managed.source === 'voice' ||
    managed.voice === 'armed');
  const plannerView = status?.environment === 'sim' && status.planner?.phase === 'RUNNING' &&
    catalog?.preview_paths?.[status.policy + ':' + status.planner.name];
  updatePreview(online && admin && previewTicket && !suspended && !document.hidden &&
    document.body.dataset.mode === 'control' && ['real','sim'].includes(status.environment) && status.state === 'RL' &&
    !status.fault?.latched && (plannerView || catalog?.preview_paths?.[status.policy]), !!plannerView);
  const fault = status?.fault;
  const busy = status?.request.phase === "accepted";
  const environment = {sim:"仿真", real:"实机"}[status?.environment];
  $("connection").textContent = online ? `控制链路在线${environment ? ` · ${environment}` : ""}` : authenticated
    ? (fresh ? "等待控制程序" : "网络延迟，等待恢复")
    : connectionWanted && token ? "连接中 · 自动重试" : "未连接";
  $("connection").classList.toggle("online", !!online);
  const ownerLabel = !online ? "等待状态确认" : managed?.source === 'navigation' ? '导航速度桥' :
    managed?.source === 'voice' ? 'Robot Agent 执行动作' : controlOwnerLabel(status.owner, held);
  $("authority").dataset.managed = String(!!managed);
  const hint = [managed?.braking ? "正在减速，请等待" : managed?.returning ? "正在收稳，请等待" : "",
    managed?.voice === "armed" ? "语音动作已授权" : managed?.voice === "chat" ? "语音仅对话" : "语音离线",
    managed?.navigation_paused ? "导航速度已暂停，恢复前请取消旧目标" : ""];
  $("automation").hidden = !managed;
  $("automation").textContent = managed ? hint.filter(Boolean).join(" · ") : "";
  $("takeover").hidden = !interrupt;
  $("takeover").disabled = !admin || !interrupt;
  $("takeover").textContent = managed?.source === 'navigation' ? "暂停导航速度并接管" : "撤销语音并接管";
  $("grant-voice").hidden = !admin || managed?.voice !== 'chat' || !!status?.owner;
  $("grant-voice").disabled = !admin || !managed?.can_grant;
  $("grant-voice").title = managed?.can_grant ? "允许本机 Robot Agent 执行动作" : "请进入支持语音的策略并站稳";
  $("resume-navigation").hidden = !admin || !managed?.navigation_paused || !!status?.owner || !!interrupt;
  $("resume-navigation").disabled = !admin || !managed?.can_resume;
  $("resume-navigation").title = "先取消旧导航目标并停止速度发布，再允许新的导航输入";
  $("owner").textContent = ownerLabel;
  $("state").textContent = status?.state === 'TRAJECTORY' ? '动作' : status?.state || "—";
  const stateLabels = {POWER_OFF:'电机未上电',DAMP:'阻尼保护',HOME:'复位姿态',ZERO:'准备姿态',RL:'策略运行中',TRAJECTORY:'TRAJECTORY',SAFETY:'安全保护'};
  $("state-label").textContent = stateLabels[status?.state] || '等待状态';
  $("fsm-note").textContent = status?.state === 'ZERO' ? (status.zero_ready ? '准备就绪' : '姿态调整中') : '';
  $("ready").textContent = status?.state === "ZERO" ? (status.zero_ready ? "已到位" : "调整中") : "—";
  $("frequency").textContent = `${(status?.rl_hz || 0).toFixed(1)} Hz`;
  $("age").textContent = online ? `${status.age_ms.toFixed(0)} ms` : "—";
  $("active-policy").textContent = activePolicy()?.display_name || status?.policy || "—";
  $("acquire").hidden = !!interrupt;
  $("acquire").disabled = !online || !admin || !!status?.owner || !!interrupt;
  $("release").disabled = !held;
  const managing = document.body.dataset.mode === 'control';
  renderVoiceMonitor(admin && managing && fresh && !suspended && !document.hidden
    ? status?.automation?.voice_activity : undefined);
  const hasPublicPage = Boolean(catalog?.admin_required || voicePort > 0);
  $("admin-entry").hidden = managing || !hasPublicPage;
  $("admin-entry").disabled = !authenticated;
  $("admin-exit").hidden = !managing || !hasPublicPage;
  $("pair").disabled = !authenticated;
  $("pair").hidden = token === "hotspot";
  $("disconnect").disabled = !authenticated;
  $("disconnect").hidden = !authenticated;
  $("reconnect").hidden = authenticated || !token;
  $("input-warning").hidden = !online || !status?.waiting_for_input || !!fault?.latched;
  $("motion-rearm").hidden = !online || !status?.motion_rearm_required || !!fault?.latched;
  $("rearm-velocity").disabled = !motionAllowed(true);
  $("fault").hidden = !fault?.latched;
  $("fault-title").textContent = fault ? `${fault.source}/${fault.code}${fault.active ? " · 活动" : " · 锁存"}` : "";
  $("fault-detail").textContent = fault?.detail || "";
  $("ack").disabled = !owns || status?.state !== "POWER_OFF" || fault?.active;
  $("ack").hidden = !managing;
  const seat = status?.startup === "seated";
  const hasFault = !!(fault?.active || fault?.latched);
  const seatBlocked = seat && status.state === "POWER_OFF" && (!status.seat_ready || hasFault);
  const selectable = status?.startup_switchable && status.state === "POWER_OFF";
  $("startup-panel").hidden = !status?.startup || (!status.startup_switchable && !seat && !status.restarting);
  for (const mode of ["suspended", "seated"]) {
    const button = $("startup-" + mode);
    const active = status?.startup === mode;
    button.setAttribute("aria-pressed", String(active));
    button.disabled = active || !owns || !selectable || busy || !!fault?.latched || !!fault?.active;
  }
  $("startup-hint").textContent = status?.restarting ? "正在重载仿真，重连后请重新接管" :
    !selectable ? "掉电后可切换启动方式" :
    status.environment === "sim" ? "切换会重载仿真，重连后请重新接管" :
    seatBlocked ? (hasFault ? "请先处理故障" : "请扶正骨盆，阻尼按钮亮起后再点击") :
    seat ? "请扶稳上身，进入阻尼后可手动调整坐姿" : "请确认已悬挂后再进入阻尼";
  const returning = (seat && ["ZERO", "RL"].includes(status.state)) ||
    (status?.startup && status.environment === "real" && status.state === "RL");
  const seated = seat && status.state === "HOME";
  const stopped = returning && status.policy === "stand" && status.interaction.phase === "IDLE" &&
    status.seat_ready;
  const waitingForPosture = seat && status.state === "DAMP" && !status.seat_ready;
  const sittingReady = seated && status.interaction.progress >= 1;
  document.querySelector('[data-state="HOME"] strong').textContent =
    returning ? "坐回凳子" : seat ? "坐姿复位" : "复位";
  document.querySelector('[data-state="ZERO"] strong').textContent = seat ? "起身" : "准备";
  if (seat || returning) {
    const progress = Math.round(status.interaction.progress * 100);
    const detail = {
      POWER_OFF:seatBlocked ? (hasFault ? "已掉电 · 请先处理故障" :
        status.environment === "sim" ? "坐姿倾斜 · 请按 Backspace 重置场景" : "保持掉电 · 请扶正骨盆") :
        status.environment === "sim" ? "坐姿启动 · 等待阻尼（复位时自动松手）" : "已可进入阻尼 · 请扶稳上身",
      DAMP:busy && status.request.operation === "policy" ? "等待策略切换完成" :
        status.policy !== "stand" ? "请先选择常规运控（LocoMode）" :
        !waitingForPosture ? "下一步 · 坐姿复位" :
        status.environment === "sim" ? "等待常规运控就绪、双腿屈曲并停稳 · 已滑落请按 Backspace" :
        "阻尼中可手动调整 · 请扶正骨盆、双脚落地、屈膝停稳，等待常规运控就绪",
      HOME:!sittingReady ? "坐姿调整 " + progress + "%" :
        status.seat_ready ? "坐姿保持" : "坐姿保持 · 等待常规运控就绪",
      ZERO:status.zero_ready ? "站稳 · 坐下前请确认凳子位置" : "起身 " + progress + "%",
      RL:status.policy !== "stand" ? "回座前请切换常规运控（LocoMode）" :
        stopped ? "已停稳 · 坐下前请确认凳子位置" : "请松开摇杆，等待站稳"
    };
    const attitudeFault = status.environment === "sim" && fault?.latched && fault.source === "safety_monitor" &&
      fault.code === "limit_exceeded" && fault.detail?.includes("body attitude");
    $("fsm-note").textContent = attitudeFault ? "倾角超限 · 请重置场景" : detail[status.state] || "";
    if (attitudeFault) $("fault-detail").textContent += "。请在 MuJoCo 窗口按 Backspace 重置坐姿。确认故障不会复位姿态。";
    $("state-label").textContent = seated ? (sittingReady ? "坐姿保持" : "调整坐姿") :
      status.state === "ZERO" ? (status.zero_ready ? "站立保持" : "正在起身") : stateLabels[status.state];
    if (seated) $("ready").textContent = sittingReady ? "姿态稳定" : "调整中";
  }
  const before = {HOME:"DAMP",ZERO:"HOME",RL:"ZERO",TRAJECTORY:"ZERO"};
  document.querySelectorAll("[data-state]").forEach(b => {
    const target = b.dataset.state;
    b.classList.toggle("active", status?.state === target);
    if (target === "HOME") b.dataset.sitDown = returning ? "true" : "false";
    if (status?.restarting) b.disabled = true;
    else if (target === 'POWER_OFF') b.disabled = !held;
    else if (target === 'DAMP') b.disabled = !held || seatBlocked || status.state === 'DAMP' || status.state === 'SAFETY';
    else if (target === "HOME" && waitingForPosture) b.disabled = true;
    else if (target === "HOME" && returning)
      b.disabled = !owns || busy || fault?.latched || (status.state === "ZERO" ? !status.zero_ready || !status.seat_ready : !stopped);
    else if (target === "ZERO" && seated)
      b.disabled = !owns || busy || fault?.latched || !sittingReady || !status.seat_ready || status.policy !== "stand";
    else b.disabled = !owns || busy || fault?.latched || before[target] !== status.state ||
      (['RL','TRAJECTORY'].includes(target) && !status.zero_ready);
  });
  if (catalog) {
    const signature = JSON.stringify(catalog.policies.map(p => [p.name, p.display_name]));
    if (signature !== lastPolicyCatalog) {
      $("policy").replaceChildren(...catalog.policies.map(p => new Option(p.display_name || p.name, p.name)));
      $("policy").value = status.policy; lastPolicyCatalog = signature;
    }
  }
  const switchGroup = activePolicy()?.switch_group;
  const selectedPolicy = catalog?.policies.find(p => p.name === $("policy").value);
  const liveSwitch = status?.state === 'RL' && switchGroup && selectedPolicy?.switch_group === switchGroup;
  $("select-policy").disabled = trajectory || !owns || busy || fault?.latched ||
    (!['POWER_OFF','DAMP'].includes(status?.state) && !liveSwitch);
  const p = activePolicy();
  const actions = trajectory ? (catalog?.actions || []) : (p?.actions || []);
  const signature = JSON.stringify([trajectory, status?.policy || '', actions]);
  if (signature !== lastActionCatalog) {
    $("policy").value = status?.policy || '';
    $("action").replaceChildren(...actions.map(a => new Option(a.display_name, a.key)));
    lastActionCatalog = signature;
  }
  const profile = commandProfile();
  const velocityCatalog = JSON.stringify([p?.name, profile?.name, profile?.minimum, profile?.maximum,
    profile?.teleop, catalog?.teleop]);
  if (velocityCatalog !== lastVelocityCatalog) {
    lastVelocityCatalog = velocityCatalog;
    endMotion();
    motion.mode = 'slow';
    motion.configure(profile, catalog?.teleop);
    updateSpeedPresets(true);
  }
  const preset = status?.teleop_preset?.name || 'slow';
  if (motion.mode !== preset) {
    motion.mode = preset;
    updateSpeedPresets(true);
  }
  const rl = !trajectory && owns && status.state === 'RL' && !fault?.latched;
  const actionReady = owns && status.state === (trajectory ? 'TRAJECTORY' : 'RL') && !fault?.latched;
  const movable = profile && ['vx','vy','wz'].some(axis => profile.minimum[axis] < 0 || profile.maximum[axis] > 0);
  $("motion-state").textContent = managed?.returning ? "正在收稳" : rl ? (movable ? '可操作' : '定点站立') : owns ? '等待 RL'
    : online && status.owner ? ownerLabel : '等待接管';
  const actionBusy = ['BLEND_IN','PLAYING','HOLDING','BLEND_OUT'].includes(status?.interaction.phase);
  const instructions = trajectory ? null : instructionPlanner();
  renderInstructions(instructions, rl, busy, actionBusy);
  const planners = trajectory ? [] : (p?.planners || []).filter(planner => !planner.instruction_mode);
  const plannerSignature = JSON.stringify([status?.policy || '', p?.auto_planner || '',
    planners.map(planner => [planner.name, planner.display_name, planner.category])]);
  if (plannerSignature !== lastPlannerCatalog) {
    $("planner").replaceChildren(...planners.map(planner => new Option(planner.display_name || planner.name, planner.name)));
    $("planner").value = (planners.find(planner => planner.name === p?.auto_planner) || planners[0])?.name || '';
    lastPlannerCatalog = plannerSignature;
  }
  const inInstructions = !!instructions && instructions.name === status?.planner?.name;
  const plannerPhase = inInstructions ? 'IDLE' : status?.planner?.phase || 'IDLE';
  const engaged = plannerEngaged();
  const plannerShown = !inInstructions && (engaged || plannerPhase === 'FAILED');
  if (plannerShown && planners.some(planner => planner.name === status.planner.name)) $("planner").value = status.planner.name;
  const selectedPlanner = planners.find(planner => planner.name === $("planner").value);
  $("planner-panel").hidden = !planners.length;
  $("planner").disabled = engaged;
  $("planner-argument").hidden = selectedPlanner?.category !== 'offline';
  $("planner-argument").disabled = engaged;
  const presets = selectedPlanner?.presets || [];
  const livePresets = presets.length > 0 && plannerPhase === 'RUNNING';
  $("planner-controls").hidden = !livePresets;
  if (livePresets) {
    const [key, height] = (status.planner.preset_argument || presets[0].key).split(':');
    const selected = presets.find(item => item.key === key) || presets[0];
    const select = $("planner-preset"), heights = $("planner-height");
    const signature = JSON.stringify(presets);
    if (select.dataset.signature !== signature) {
      select.replaceChildren(...presets.map(item => new Option(item.display_name, item.key)));
      select.dataset.signature = signature;
    }
    select.value = selected.key;
    const levels = selected.heights_cm || [];
    $("planner-height-label").hidden = !levels.length;
    if (heights.dataset.levels !== levels.join(',')) {
      heights.replaceChildren(...[...levels].sort((a,b) => a-b).map(cm => new Option(cm + ' cm', String(cm))));
      heights.dataset.levels = levels.join(',');
    }
    heights.value = height || String(levels[0] || '');
    heights.disabled = select.disabled = !rl || busy;
  }
  $("planner-state").textContent = plannerPhases[plannerPhase] || plannerPhase;
  $("planner-state").dataset.phase = plannerPhase;
  // 加载、预热、生成阶段显示准备进度，没有估计值（0）时显示为进行中；有限长度的参考显示播放进度
  const plannerPreparing = plannerPreparingPhases.includes(plannerPhase);
  const plannerProgress = Math.min(1, Math.max(0, Number(status?.planner?.progress) || 0));
  $("planner-progress-row").hidden = !(plannerPreparing || (plannerPhase === 'RUNNING' && plannerProgress > 0));
  if (plannerPreparing && !plannerProgress) $("planner-progress").removeAttribute('value');
  else $("planner-progress").value = plannerProgress;
  $("planner-progress-label").textContent = plannerPreparing && !plannerProgress ? '' : `${Math.round(plannerProgress * 100)}%`;
  $("planner-detail").textContent = inInstructions ? "" :
    plannerSummary(status?.planner, selectedPlanner?.display_name || selectedPlanner?.name);
  // 规划器和交互动作共用同一条参考动作：一方占用时另一方不可启动
  $("start-planner").disabled = !rl || busy || engaged || actionBusy || !selectedPlanner;
  $("stop-planner").disabled = !rl || busy || !plannerShown;
  $("start-action").disabled = !actionReady || busy || actionBusy || engaged || !actions.length;
  const full = !!(online && owns && status.admin && !trajectory && !fault?.active && !fault?.latched && !document.hidden &&
    !suspended && document.body.dataset.mode === "control");
  forum?.(full && status.state === "RL" && !!catalog?.full_audio,
    {policy:status?.policy, request:status?.request, interaction:status?.interaction, actions:actions.map(a => a.key)},
    !!(busy || actionBusy || engaged));
  fullAudio?.(full && status.environment === "real" && !!catalog?.full_audio);
  booth?.update(catalog?.booth, !!(online && status?.admin && owns && trajectory &&
    document.body.dataset.mode === "control" && !document.hidden && !suspended && !fault?.active && !fault?.latched && status.state === "TRAJECTORY"),
    !$("start-action").disabled, status?.request);
  $("cancel-action").disabled = !actionReady || busy || !actionBusy;
  $("start-reference").hidden = trajectory || !p?.manual_reference;
  $("start-reference").disabled = !rl || busy;
  const actionPhase = status?.interaction.phase || "IDLE";
  $("action-state").textContent = actionPhases[actionPhase] || actionPhase;
  $("action-state").dataset.phase = actionPhase;
  $("progress").value = status?.interaction.progress || 0;
  $("progress-label").textContent = `${Math.round((status?.interaction.progress || 0) * 100)}%`;
  const r = status?.request;
  if (activeRequest && r?.sequence === activeRequest && r.phase !== "accepted") {
    tell(`${operationNames[r.operation] || r.operation} · ${phaseNames[r.phase] || r.phase} · ${descriptions[r.message] || r.message}`);
    activeRequest = 0;
  }
  $("request").textContent = r?.sequence ? `#${r.sequence} ${operationNames[r.operation] || r.operation} · ${phaseNames[r.phase] || r.phase} · ${descriptions[r.message] || r.message}` : "—";
  const v = status?.velocity;
  $("velocity").textContent = `${(v?.vx || 0).toFixed(2)} / ${(v?.vy || 0).toFixed(2)} / ${(v?.wz || 0).toFixed(2)}`;
  renderMotion();
  if (adminLoginWaiting && !status?.admin_login_pending) {
    adminLoginWaiting = false;
    $("admin-submit").disabled = false;
    if (status?.admin) {
      $("admin-dialog").close();
      setMode('control');
      tell('已进入管理员界面，操作前请接管控制');
    } else {
      $("admin-message").textContent = '密码不正确';
      $("admin-password").focus();
    }
  }
  // 语音面板据此显示现在能不能让机器人做动作（谁握着控制权、什么状态、在做什么动作）
  window.dispatchEvent(new CustomEvent("operator-status", {detail: {status, catalog, online: !!online, authenticated}}));
}
// 先把本地的持有标记清掉再发 release：否则服务端推来新状态前，每 300 ms 的续租可能紧跟着发出去，报「请先接管控制」
function releaseControl() {
  endMotion();
  if (status) status.owns_control = false;
  return request("release");
}
function motionAllowed(neutral = false) {
  return authenticated && status?.owns_control && !status.automation?.returning && status.online && status.state === 'RL' &&
    (neutral || !status.motion_rearm_required) && !status.fault?.active && !status.fault?.latched &&
    !suspended && !document.hidden &&
    performance.now() - lastStatusAt < STATUS_PAUSE_MS;
}
function hasMotionInput() {
  return motion.moving || velocityDirty || keys.size || pointers.size || stickPointers.size;
}
function motionInput() {
  if (inputMode === 'sticks') return {vx:-stickValues.move.y, vy:-stickValues.move.x, wz:-stickValues.turn.x};
  const held = new Set([...keys, ...[...pointers.values()].map(button => button.dataset.motion)]);
  const input = {vx: Number(held.has('w')) - Number(held.has('s')),
    vy: Number(held.has('a')) - Number(held.has('d')),
    wz: Number(held.has('j')) - Number(held.has('l'))};
  for (const axis of ['vx','vy','wz']) {
    const amount = Number($("speed-" + axis).value), limits = motion.limits(axis);
    const cap = input[axis] >= 0 ? limits.max : -limits.min;
    input[axis] *= cap > 0 && Number.isFinite(amount) ? Math.min(Math.max(0, amount), cap) / cap : 0;
  }
  return input;
}
function updateSpeedPresets(fill = false) {
  for (const axis of ['vx','vy','wz']) {
    const input = $("speed-" + axis), limits = motion.limits(axis);
    const cap = Math.max(-limits.min, limits.max);
    input.max = cap; input.step = catalog?.velocity_step?.[axis] || 0.1;
    input.disabled = !cap;
    // A stationary policy must not overwrite a nonzero movement preset.
    if (cap > 0) input.value = fill ? cap : Math.min(Math.max(0, Number(input.value) || 0), cap);
  }
}
function renderMotion() {
  const allowed = motionAllowed();
  const caps = ['vx','vy','wz'].map(axis => {
    const limits = motion.limits(axis);
    return Math.max(-limits.min, limits.max);
  });
  document.querySelectorAll('[data-motion]').forEach(button => {
    const key = button.dataset.motion;
    const axis = 'ws'.includes(key) ? 'vx' : 'ad'.includes(key) ? 'vy' : 'wz';
    const limits = motion.limits(axis), cap = 'waj'.includes(key) ? limits.max : -limits.min;
    button.disabled = !allowed || !cap;
    button.classList.toggle('active', keys.has(key) || [...pointers.values()].includes(button));
  });
  document.querySelectorAll('[data-stick]').forEach(stick => {
    const movable = stick.dataset.stick === 'move' ? caps[0] || caps[1] : caps[2];
    stick.setAttribute('aria-disabled', String(!allowed || !movable));
  });
  $('speed-modes').hidden = !motion.hasSpeedModes;
  document.querySelectorAll('[data-speed-mode]').forEach(button => {
    const active = button.dataset.speedMode === motion.mode;
    button.classList.toggle('active', active);
    button.setAttribute('aria-pressed', String(active));
    button.disabled = !activePolicy() || !status?.owns_control;
  });
  $('speed-limits').textContent = activePolicy()
    ? `上限 · 前后 ${caps[0].toFixed(2)} / 横移 ${caps[1].toFixed(2)} m/s · 转向 ${caps[2].toFixed(2)} rad/s`
    : '等待策略限速';
  const command = status?.command_velocity || status?.velocity;
  $('command-velocity').textContent = ['vx','vy','wz'].map(axis => (command?.[axis] || 0).toFixed(2)).join(' / ');
}
function endMotion(send = true) {
  const wasMoving = motion.moving || velocityDirty;
  velocityDirty = false; motionEpoch++;
  keys.clear();
  const held = [...pointers]; pointers.clear();
  for (const [pointer, button] of held) {
    button.classList.remove('active');
    if (button.hasPointerCapture(pointer)) button.releasePointerCapture(pointer);
  }
  const heldSticks = [...stickPointers]; stickPointers.clear();
  stickValues.move = {x:0,y:0}; stickValues.turn = {x:0,y:0};
  for (const [pointer, {element}] of heldSticks) {
    element.querySelector('.joystick-knob').style.transform = 'translate(-50%, -50%)';
    element.classList.remove('active');
    if (element.hasPointerCapture(pointer)) element.releasePointerCapture(pointer);
  }
  motion.reset();
  if (send && wasMoving && authenticated && status?.owns_control && !status.motion_rearm_required)
    call('teleop', {vx:0,vy:0,wz:0,valid_for_ms:300}).catch(() => {});
  renderMotion();
}
function neutralInput() {
  endMotion(false);
  if (!motionAllowed(true)) return;
  call('teleop', {vx:0,vy:0,wz:0,valid_for_ms:300}).catch(e => tell(e.message));
}
$("rearm-velocity").onclick = neutralInput;
document.querySelectorAll('[data-input-mode]').forEach(button => {
  if (button.tagName !== 'BUTTON') return;
  button.onclick = () => {
    if (inputMode === button.dataset.inputMode) return;
    endMotion(); inputMode = button.dataset.inputMode;
    document.body.dataset.inputMode = inputMode;
    document.querySelectorAll('.input-modes button').forEach(b => {
      b.classList.toggle('active', b === button);
      b.setAttribute('aria-pressed', String(b === button));
    });
    renderMotion();
  };
});
document.querySelectorAll('[data-stick]').forEach(element => {
  const update = e => {
    const held = stickPointers.get(e.pointerId);
    if (!held || held.element !== element) return;
    e.preventDefault();
    // Keep the gesture origin stable if mobile browser chrome resizes while held.
    const x = (e.clientX - held.x) / held.radius;
    const y = element.dataset.stick === 'turn' ? 0 : (e.clientY - held.y) / held.radius;
    stickValues[element.dataset.stick] = window.OperatorTeleop.stick(x, y, catalog?.teleop?.deadzone);
    const scale = Math.max(1, Math.hypot(x, y));
    element.querySelector('.joystick-knob').style.transform =
      `translate(calc(-50% + ${x / scale * held.radius}px), calc(-50% + ${y / scale * held.radius}px))`;
  };
  element.onpointerdown = e => {
    if (inputMode !== 'sticks' || e.button !== 0 || !motionAllowed() ||
        element.getAttribute('aria-disabled') === 'true' ||
        [...stickPointers.values()].some(p => p.element === element)) return;
    const rect = element.getBoundingClientRect();
    stickPointers.set(e.pointerId, {element, x:rect.left + rect.width / 2,
      y:rect.top + rect.height / 2, radius:Math.min(rect.width, rect.height) * 0.34});
    element.setPointerCapture(e.pointerId); element.classList.add('active'); update(e);
  };
  element.onpointermove = update;
  element.onpointerup = element.onpointercancel = element.onlostpointercapture = e => {
    if (stickPointers.get(e.pointerId)?.element !== element) return;
    stickPointers.delete(e.pointerId);
    stickValues[element.dataset.stick] = {x:0,y:0};
    element.querySelector('.joystick-knob').style.transform = 'translate(-50%, -50%)';
    element.classList.remove('active');
    if (element.hasPointerCapture(e.pointerId)) element.releasePointerCapture(e.pointerId);
  };
  element.oncontextmenu = e => e.preventDefault();
});
document.querySelectorAll('[data-state]').forEach(b => b.onclick = () => {
  endMotion();
  const args = {state:b.dataset.state};
  if (b.dataset.sitDown === "true") args.sit_down = true;
  request("state", args);
});
document.querySelectorAll('[data-motion]').forEach(button => {
  button.onpointerdown = e => {
    if (e.button !== 0 || button.disabled || !motionAllowed()) return;
    clientEvent('direction_down', button.dataset.motion);
    e.preventDefault(); button.focus({preventScroll:true});
    pointers.set(e.pointerId, button); button.setPointerCapture(e.pointerId);
    renderMotion();
  };
  button.onpointerup = e => {
    if (pointers.get(e.pointerId) !== button) return;
    e.preventDefault(); pointers.delete(e.pointerId);
    if (button.hasPointerCapture(e.pointerId)) button.releasePointerCapture(e.pointerId);
    renderMotion();
  };
  button.onpointercancel = button.onlostpointercapture = e => {
    if (pointers.get(e.pointerId) === button) endMotion();
  };
  button.oncontextmenu = e => e.preventDefault();
});
document.querySelectorAll('[data-speed-mode]').forEach(button => {
  button.onclick = () => {
    if (!motion.hasSpeedModes || !status?.owns_control) return;
    const preset = button.dataset.speedMode;
    if ((requestedPreset || motion.mode) === preset) return;
    requestedPreset = preset;
    call('preset', {name:preset}).catch(e => tell(e.message)).finally(() => {
      if (requestedPreset === preset) requestedPreset = '';
    });
  };
});
for (const mode of ["suspended", "seated"]) {
  $("startup-" + mode).onclick = () => request("startup", {mode});
}
for (const [id, op] of [["takeover", "takeover"], ["grant-voice", "voice_grant"],
                        ["resume-navigation", "navigation_resume"]]) {
  $(id).onclick = () => {
    if ($(id).disabled || $(id).hidden || !status?.automation || suspended || document.hidden ||
        performance.now() - lastStatusAt >= STATUS_PAUSE_MS) return;
    endMotion(false);
    return request(op, {revision:status.automation.revision});
  };
}
$("acquire").onclick = () => request('acquire');
$("release").onclick = () => releaseControl();
$("policy").onchange = () => render();
$("enter-instruction").onclick = () => sendInstruction("");
$("stop-instruction").onclick = () => sendInstruction("");
$("exit-instruction").onclick = () => { cancelRecording(); endMotion(); request("planner_stop"); };
$("resume-instruction").onclick = () => sendInstruction(resumeArgument);
$("planner").onchange = () => render();
function applyPlannerPreset(useDefaultHeight) {
  const name = status?.planner?.name;
  const planner = activePolicy()?.planners?.find(item => item.name === name);
  const preset = planner?.presets?.find(item => item.key === $("planner-preset").value);
  if (!preset || status.planner.phase !== 'RUNNING') return;
  const cm = useDefaultHeight ? preset.heights_cm[0] : $("planner-height").value;
  const argument = preset.heights_cm.length ? preset.key + ':' + cm : preset.key;
  request('planner', {name, argument});
}
$("planner-preset").onchange = () => applyPlannerPreset(true);
$("planner-height").onchange = () => applyPlannerPreset(false);
$("start-planner").onclick = () => {
  endMotion();
  const offline = activePolicy()?.planners?.find(planner => planner.name === $("planner").value)?.category === 'offline';
  request('planner', {name:$("planner").value, argument:offline ? $("planner-argument").value.trim() : ''});
};
$("stop-planner").onclick = () => { endMotion(); request('planner_stop'); };
$("select-policy").onclick = () => { endMotion(); request('policy', {policy:$("policy").value}); };
$("start-action").onclick = () => request('interaction', {action:$("action").value});
$("cancel-action").onclick = () => request('cancel');
$("start-reference").onclick = () => request('reference_start');
$("ack").onclick = () => request('ack');
$("login").onsubmit = e => {
  e.preventDefault();
  try {
    const target = new URL($("pairing-link").value);
    if (!['http:', 'https:'].includes(target.protocol) || target.username || target.password) throw new Error();
    const paired = new URLSearchParams(target.hash.slice(1)).get('token');
    if (!paired) throw new Error();
    if (target.origin !== location.origin) { location.assign(target.href); return; }
    token = paired; $("pairing-link").value = '';
    try { sessionStorage.setItem('operator.session', token); } catch (_) {}
    closeConnection(); window.operatorReconnect();
  } catch (_) { $("login-message").textContent = '链接不完整，请使用二维码中的连接链接'; }
};
$("disconnect").onclick = () => window.operatorDisconnect();
$("reconnect").onclick = () => window.operatorReconnect();
$("pair").onclick = async () => {
  const r = await request('pairing');
  if (r) {
    const image = 'data:image/svg+xml;charset=utf-8,' + encodeURIComponent(r.data.qr_svg);
    $("qr").src = image; $("download-qr").href = image;
    $("pair-address").textContent = new URL(r.data.url).origin;
    $("pair-dialog").showModal();
  }
};
$("close-pair").onclick = () => $("pair-dialog").close();
window.operatorDisconnect = () => {
  clientEvent('manual_disconnect');
  connectionWanted = false; clearTimeout(reconnectTimer); reconnectTimer = null;
  if (authenticated) call('release').catch(() => {});
  closeConnection();
};
window.operatorReconnect = () => {
  connectionWanted = true; suspended = false;
  if (token) connect();
};
function suspend(reason) {
  cancelRecording();
  updatePreview(false);
  clientEvent(reason);
  renderVoiceMonitor();
  suspended = true; clearTimeout(reconnectTimer); reconnectTimer = null;
  endMotion(false);
  // A pending acquire may have succeeded before its status update arrived.
  if (authenticated) call('release').catch(() => {});
}
function resume() { suspended = false; if (connectionWanted) connect(); }
document.addEventListener('visibilitychange', () => { if (document.hidden) suspend('page_hidden'); else resume(); });
window.addEventListener('pagehide', () => suspend('pagehide'));
window.addEventListener('pageshow', resume);
window.addEventListener('online', resume);
window.addEventListener('blur', () => { cancelRecording(); endMotion(); });
window.addEventListener('error', e => clientEvent('script_error', e.message));
window.addEventListener('unhandledrejection', e => clientEvent('promise_error', e.reason?.message || String(e.reason)));
window.addEventListener('keydown', e => {
  if ($("action-preview").open) return;
  if (['INPUT','SELECT','TEXTAREA'].includes(e.target.tagName) || e.repeat) return;
  if (document.body.dataset.mode !== 'control') return;
  if (e.code === 'Space') {
    e.preventDefault();
    cancelRecording();
    if (status?.planner?.name === instructionPlanner()?.name && !$("stop-instruction").disabled &&
        !$("instruction-panel").hidden) sendInstruction("");
    else neutralInput();
  }
  if (e.key.toLowerCase() === 'c' && !$("cancel-action").disabled) request('cancel');
  const key = e.key.toLowerCase();
  if ('wsadjl'.includes(key) && key.length === 1 && motionAllowed()) { e.preventDefault(); keys.add(key); }
});
window.addEventListener('keyup', e => keys.delete(e.key.toLowerCase()));
document.querySelectorAll('[data-view]').forEach(button => {
  if (button.tagName !== 'BUTTON') return;
  button.onclick = () => {
    endMotion(); document.body.dataset.view = button.dataset.view;
    document.querySelectorAll('.mobile-views button').forEach(b => b.classList.toggle('active', b === button));
  };
});
setInterval(() => {
  if (!authenticated || suspended || document.hidden) return;
  const age = performance.now() - lastStatusAt;
  if (age >= STATUS_PAUSE_MS) {
    endMotion();
    if (!statusStale) { statusStale = true; tell("状态更新延迟，遥控输入已暂停，等待自动恢复"); }
    render();
    if (age >= RECONNECT_AFTER_MS) { closeConnection(); scheduleReconnect(); }
    return;
  }
  const current = socket;
  if (status?.owns_control) call('renew').catch(e => {
    if (socket === current && e.remote) { endMotion(); tell(e.message); }
  });
}, 300);
setInterval(() => {
  if (!motionAllowed()) { endMotion(); return; }
  const wasMoving = motion.moving;
  const input = motionInput();
  motion.step(input);
  velocityDirty ||= wasMoving || motion.moving;
  renderMotion();
  // Input refresh never waits for velocity acknowledgement.
  // If transport is backed up, keep only the latest value, including final zero.
  if (!velocityDirty || socket?.bufferedAmount > 0) return;
  const current = socket, epoch = motionEpoch;
  velocityDirty = false;
  call('teleop', {...input,valid_for_ms:300}).catch(e => {
    if (socket === current && epoch === motionEpoch && e.remote) {
      clientEvent('velocity_rejected', e.message);
      endMotion(); tell(e.message);
    }
  });
}, 50);
if (window.lucide) lucide.createIcons();
// Voice runs through the existing HTTPS proxy. Control authorization is per WebSocket session.
let voicePort = 0;
function setMode(mode) {
  if (mode === 'control' && (!authenticated || (catalog?.admin_required && !status?.admin))) return;
  const voice = mode === "voice";
  document.body.dataset.mode = voice ? "voice" : "control";
  if (voice) { updatePreview(false); renderVoiceMonitor(); }
  const hasPublicPage = Boolean(catalog?.admin_required || voicePort > 0);
  $("admin-entry").hidden = !voice || !hasPublicPage;
  $("admin-exit").hidden = voice || !hasPublicPage;
  $("voice-panel").hidden = !voice;
  window.voicePanel?.setActive(voice);
}
function showPublicPage() {
  if (!catalog?.admin_required && !voicePort) { setMode('control'); return; }
  setMode('voice');
  if (!window.voicePanel && voicePort > 0 && token) {
    const url = `http://${location.hostname}:${voicePort}/#token=${encodeURIComponent(token)}`;
    if ($("open-voice")) { $("open-voice").href = url; $("open-voice").hidden = window.isSecureContext || inApp; }
  }
  if ($("voice-message")) $("voice-message").textContent = inApp ? '语音会话在手机浏览器中打开' :
    window.isSecureContext ? '语音服务连接中' : '语音交互';
}
$("admin-entry").onclick = () => {
  if (status?.admin || !catalog?.admin_required) { setMode('control'); render(); return; }
  if (!window.isSecureContext && voicePort > 0 && !inApp) {
    location.assign(`http://${location.hostname}:${voicePort}/#token=${encodeURIComponent(token)}`);
    return;
  }
  $("admin-password").value = '';
  $("admin-message").textContent = '';
  $("admin-dialog").showModal();
  $("admin-password").focus();
};
$("close-admin").onclick = () => $("admin-dialog").close();
$("admin-dialog").onclose = () => {
  $("admin-password").value = '';
  if (adminLoginWaiting) call('admin_logout').catch(() => {});
  adminLoginWaiting = false;
  $("admin-submit").disabled = false;
};
$("admin-login").onsubmit = async e => {
  e.preventDefault();
  $("admin-submit").disabled = true;
  $("admin-message").textContent = '正在验证';
  let password = $("admin-password").value;
  $("admin-password").value = '';
  try {
    await call('admin_login', {password});
    password = '';
    if (!$("admin-dialog").open) { await call('admin_logout'); return; }
    adminLoginWaiting = true;
    const result = await call('status');
    status = result.data.status;
    render();
  } catch (error) {
    password = '';
    adminLoginWaiting = false;
    $("admin-submit").disabled = false;
    $("admin-message").textContent = error.message;
  }
};
$("admin-exit").onclick = async () => {
  if (status?.owns_control && ['BLEND_IN','PLAYING','HOLDING','BLEND_OUT'].includes(status.interaction.phase)) {
    tell('动作执行中，请先取消并等待收回完成'); return;
  }
  if (!await request('admin_logout')) return;
  if (status) { status.admin = false; status.owns_control = false; }
  setMode('voice'); render();
};
if (window.isSecureContext && !inApp) {
  const script = document.createElement("script");
  script.src = "/voice/panel.js";
  script.onload = () => { if (document.body.dataset.mode === 'voice') window.voicePanel?.setActive(true); };
  script.onerror = () => { if ($("voice-message")) $("voice-message").textContent = '语音服务暂不可用'; };
  document.head.append(script);
}
async function initialize() {
  if (!navigator.userAgent.includes('SpaceMITOperatorApp')) {
    fetch('/downloads/SpacemiT-Operator.apk', {method:'HEAD', cache:'no-store'})
      .then(response => { $("download-app").hidden = !response.ok; })
      .catch(() => {});
  }
  if (pairedAlias && !(await exchangeAlias())) {
    $("login").hidden = false; tell("当前模式未就绪，请稍后重新扫码。"); return;
  }
  if (!token) {
    try {
      const response = await fetch('/api/v1/local-session', {cache:'no-store'});
      if (response.ok) {
        token = (await response.json()).token;
        try { sessionStorage.setItem('operator.session', token); } catch (_) {}
      }
    } catch (_) {}
  }
  if (!token) tell('等待设备配对');
  connect();
}
render(); initialize();
