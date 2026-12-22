#pragma once
// Pagina di controllo servita dall'ESP: un file solo, senza dipendenze obbligatorie.
// Three.js arriva da CDN dopo il resto: senza internet manca solo il gemello 3D.

constexpr char WEB_PAGE[] = R"rawliteral(<!DOCTYPE html>
<html lang="it">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Manipolatore 5-DOF</title>
<link rel="icon" href="data:,">
<style>
:root { --bg:#1a1a2e; --panel:#16213e; --dark:#0f1525; --accent:#4ECDC4; --text:#eee; --muted:#9aa3b8; --danger:#ff6b6b; }
* { box-sizing:border-box; }
body { margin:0; font-family:'Segoe UI',sans-serif; background:var(--bg); color:var(--text); height:100vh; display:flex; flex-direction:column; }
.bar { position:sticky; top:0; z-index:20; display:flex; flex-wrap:wrap; align-items:center; gap:10px; padding:10px; background:var(--panel); box-shadow:0 4px 6px rgba(0,0,0,.3); }
.badge { padding:6px 10px; border-radius:4px; font-size:.85rem; font-weight:bold; border:1px solid currentColor; white-space:nowrap; }
.ok { color:#2ecc71; } .bad { color:var(--danger); } .warn { color:#f5b041; } .idle { color:var(--muted); }
#fault { color:var(--danger); font-size:.9rem; flex:1 1 150px; }
.btn { border:0; padding:10px 14px; border-radius:4px; font-weight:bold; cursor:pointer; color:#fff; font-size:.95rem; }
.btn:hover:not(:disabled) { filter:brightness(1.15); }
.btn:focus-visible, input:focus-visible { outline:2px solid var(--accent); outline-offset:2px; }
.btn:disabled { opacity:.35; cursor:not-allowed; }
.wide { width:100%; margin-bottom:10px; }
.arm { background:#1e8449; } .blue { background:#2471a3; } .ghost { background:transparent; border:1px solid var(--danger); color:var(--danger); }
#hold { background:#d63031; font-size:1.15rem; padding:12px 28px; }
.container { flex:1; min-height:0; display:flex; padding:10px; gap:10px; }
.panel { background:var(--panel); border-radius:8px; padding:15px; box-shadow:0 4px 6px rgba(0,0,0,.3); overflow-y:auto; }
.left { width:300px; } .right { width:290px; display:flex; flex-direction:column; }
.center { flex:1; position:relative; padding:0; overflow:hidden; }
h2 { margin:0 0 12px; color:var(--accent); font-size:1.15rem; border-bottom:1px solid #333; padding-bottom:10px; }
.joint { margin-bottom:14px; }
.joint label { display:flex; justify-content:space-between; font-size:.9rem; margin-bottom:4px; color:var(--muted); }
.joint b { color:var(--accent); } .joint small { color:var(--muted); font-weight:normal; }
input[type=range] { width:100%; cursor:pointer; accent-color:var(--accent); }
input[type=range]:disabled { opacity:.4; cursor:not-allowed; }
#viewer { position:absolute; inset:0; }
#viewer-msg { position:absolute; inset:0; display:flex; align-items:center; justify-content:center; color:var(--muted); padding:20px; text-align:center; }
#pos { position:absolute; top:10px; left:10px; background:rgba(0,0,0,.7); padding:8px 10px; border-radius:4px; pointer-events:none; z-index:10; }
.xyz { display:flex; gap:8px; margin-bottom:10px; }
.xyz label { flex:1; min-width:0; font-size:.8rem; color:var(--muted); }
.xyz input { width:100%; padding:7px; background:var(--dark); border:1px solid #333; color:#fff; border-radius:4px; }
.picker { display:flex; gap:8px; margin:6px 0 12px; }
#xy { border:1px solid var(--accent); border-radius:4px; cursor:crosshair; background:#0a0e1a; touch-action:none; }
.zwrap { display:flex; flex-direction:column; align-items:center; width:40px; font-size:.75rem; color:var(--muted); }
.zwrap input { writing-mode:vertical-lr; direction:rtl; width:30px; height:180px; }
.zwrap b { color:var(--accent); }
#log { flex:1; min-height:140px; background:var(--dark); padding:6px; font:12px monospace; color:#7ee787; overflow-y:auto; border:1px solid #333; white-space:pre-wrap; overflow-wrap:anywhere; }
.hint { flex:1 1 100%; margin:0; font-size:.8rem; color:var(--muted); } .hint b { color:#f5b041; }
#warning { color:#f5b041; font-size:.9rem; }
#warning:not(:empty) { flex:1 1 150px; }
dialog { background:var(--panel); color:var(--text); border:1px solid var(--accent); border-radius:8px; max-width:440px; }
dialog::backdrop { background:rgba(0,0,0,.6); }
dialog table { width:100%; border-collapse:collapse; margin:12px 0; font-size:1.05rem; }
dialog td { padding:5px 8px; border-bottom:1px solid #333; } dialog td:last-child { text-align:right; color:var(--accent); font-weight:bold; }
dialog input { width:100%; padding:9px; margin:12px 0; background:var(--dark); border:1px solid #333; color:#fff; border-radius:4px; }
.row { display:flex; gap:10px; justify-content:flex-end; }
@media (max-width:900px) {
  body { height:auto; } .container { flex-direction:column; } .left,.right { width:100%; } .center { flex:none; height:320px; }
  #hold { flex:1 1 100%; order:-1; }
}
</style>
</head>
<body>
<div class="bar">
  <span id="conn" class="badge bad">Connessione...</span>
  <span id="state" class="badge idle">-</span>
  <span id="driver" class="badge idle">-</span>
  <span id="fault" role="alert"></span>
  <span id="warning" role="status"></span>
  <button id="arm" class="btn arm">Arma</button>
  <button id="release" class="btn ghost">Rilascia</button>
  <button id="hold" class="btn" title="Tasto Esc">FERMA</button>
  <p class="hint"><b>Ordine di accensione:</b> prima Rilascia, poi i 5 V dei servo, poi Arma. Dare i 5 V con il braccio
    già armato fa scattare tutti i servo insieme.</p>
</div>
<dialog id="pose-dialog">
  <h2>Dove sta il braccio?</h2>
  <p>I servo non dicono la loro posizione. Prima di armare metti il braccio <b>a mano</b> in questi angoli
    (la vista 3D mostra la posa): se è altrove, ogni giunto ci arriva di scatto.</p>
  <table id="pose-table"></table>
  <div class="row"><button id="pose-cancel" class="btn blue">Annulla</button><button id="pose-ok" class="btn arm">È in posa: arma</button></div>
</dialog>
<dialog id="token-dialog">
  <form method="dialog">
    <h2>Token richiesto</h2>
    <label>Token impostato nel firmware (resta salvato in questo browser)
      <input id="token" type="password" autocomplete="off" maxlength="64"></label>
    <div class="row"><button class="btn arm">Salva</button></div>
  </form>
</dialog>
<div class="container">
  <div class="panel left">
    <h2>Giunti</h2>
    <div id="sliders"></div>
    <div class="joint">
      <label for="speed">Velocità <b id="speed-val">50%</b></label>
      <input type="range" id="speed" min="5" max="100" step="5" value="50">
    </div>
    <button id="home" class="btn blue wide" data-move>Posa di riposo</button>
    <button id="diag" class="btn blue wide">Diagnostica</button>
  </div>
  <div class="panel center">
    <div id="viewer"></div>
    <div id="viewer-msg">Vista 3D in caricamento...</div>
    <div id="pos">X: - Y: - Z: -</div>
  </div>
  <div class="panel right">
    <h2>Punto nello spazio (mm)</h2>
    <div class="xyz">
      <label>X<input type="number" id="x" value="150"></label>
      <label>Y<input type="number" id="y" value="0"></label>
      <label>Z<input type="number" id="z" value="100"></label>
    </div>
    <div class="picker">
      <canvas id="xy" width="210" height="210"></canvas>
      <div class="zwrap"><b id="z-val">100</b><input type="range" id="z-slider" min="-100" max="300" value="100" aria-label="Z"><span>Z mm</span></div>
    </div>
    <button id="ik" class="btn arm wide" data-move>Vai al punto</button>
    <button id="lookat" class="btn blue wide" data-move>Guarda il punto</button>
    <div id="log"></div>
  </div>
</div>
<script>
"use strict";
const $ = id => document.getElementById(id);
const N = 5;
let config = null, ws = null, status = null, statusAt = 0, reqId = 0;
const waiting = new Map();                      // req -> comando inviato, per dare un nome agli errori

function log(text) {
  const line = document.createElement('div');
  line.textContent = `[${new Date().toLocaleTimeString()}] ${text}`;
  $('log').append(line);
  while ($('log').childElementCount > 200) $('log').firstChild.remove();
  $('log').scrollTop = $('log').scrollHeight;
}

// ---------- Connessione ----------
function connect() {
  ws = new WebSocket(`ws://${location.host}/ws`);
  ws.onopen = () => { waiting.clear(); badge('conn', 'Connesso', 'ok'); };
  ws.onclose = () => { dragging.fill(false); muted.fill(false); pending.fill(null); badge('conn', 'Disconnesso', 'bad'); status = null; render(); setTimeout(connect, 1500); };
  ws.onmessage = e => {
    let m;
    try { m = JSON.parse(e.data); } catch { return; }
    if (m.type === 'status') {
      if (m.state === 'holding' && status && status.state !== 'holding') muteDrags();  // Ferma premuto altrove
      status = m; statusAt = Date.now(); render();
    }
    else if (m.type === 'ack') onAck(m);
    else if (m.type === 'diag') showDiag(m);
  };
}

function send(cmd, fields = {}, quiet = false) {
  if (!ws || ws.readyState !== WebSocket.OPEN) { log('Non connesso: comando non inviato'); return false; }
  // Senza uno stato fresco non si sa cosa si sta comandando. FERMA e Rilascia passano comunque.
  if (cmd !== 'hold' && cmd !== 'release' && cmd !== 'diag') {
    if (!status || Date.now() - statusAt > 1000) { log(`${cmd}: non inviato, il braccio non dà notizie da più di 1 s`); return false; }
    fields = { ...fields, seen: status.uptime_ms };
  }
  if (token && cmd !== 'hold' && cmd !== 'diag') fields = { ...fields, token };
  const req = ++reqId;
  if (waiting.size > 200) waiting.clear();
  waiting.set(req, { cmd, quiet, id: fields.id });
  ws.send(JSON.stringify({ cmd, req, ...fields }));
  return true;
}

function onAck(m) {
  const w = waiting.get(m.req) || { cmd: '?' };
  waiting.delete(m.req);
  if (!m.ok) {
    log(`${w.cmd}: ${m.error}`);
    if (w.cmd === 'move') touched[w.id] = 0;    // rifiutato: lo slider torna al target vero
    if (m.confirm_required) askPose(m.angles);
    if (m.auth_required && !$('token-dialog').open) $('token-dialog').showModal();
  } else if (!w.quiet) {
    let extra = '';
    if (m.angles) extra = ' -> ' + m.angles.map(a => a.toFixed(0) + '°').join(' ');
    if (m.aim_err_deg !== undefined) extra += ` (errore ${m.aim_err_deg}°, orizzonte ${m.roll_err_deg}°)`;
    if (m.pending) extra = ` ma ${m.warning}`;
    if (m.sim) extra = ' in simulazione: PCA9685 assente';
    log(`${w.cmd}: ok${extra}`);
  }
}

function showDiag(d) {
  const lv = b => b ? 'alta' : 'bassa';
  const pull = t => t ? `SDA ${lv(t.sda)}, SCL ${lv(t.scl)}` : 'non eseguito';
  log('Diagnostica\n' + [
    `  ${d.diagnosis}`,
    `  a riposo: SDA ${lv(d.i2c.sda_high)}, SCL ${lv(d.i2c.scl_high)}`,
    `  con pull-down, ora: ${pull(d.i2c.pulldown_now)}`,
    `  con pull-down, all'avvio: ${pull(d.i2c.pulldown_boot)}`,
    `  indirizzi: ${d.i2c.scanned ? (d.i2c.found.join(' ') || 'nessuno') : 'scansione non eseguita'}`,
    `  MODE1 ${d.pca.mode1 ?? '-'}, PRESCALE ${d.pca.prescale ?? '-'} (atteso ${d.pca.prescale_expected})`,
    `  ciclo: jitter max ${d.control.jitter_max_us} us, durata max ${d.control.exec_max_us} us, ritardi ${d.control.late_cycles}`,
    `  ultimo riavvio: ${d.system.reset_reason}`,
  ].join('\n'));
}

// ---------- Stato ----------
const STATES = { disarmed: ['Disarmato', 'idle'], arming: ['Accensione...', 'warn'], ready: ['Pronto', 'ok'], holding: ['Fermo', 'warn'], fault: ['FAULT', 'bad'], bench: ['Prova al banco', 'warn'] };
function badge(id, text, cls) { $(id).textContent = text; $(id).className = 'badge ' + cls; }

function render() {
  const s = status;
  const canMove = !!s && s.powered === N && (s.driver || s.sim) && (s.state === 'ready' || s.state === 'holding');
  document.querySelectorAll('[data-move]').forEach(e => { e.disabled = !canMove; });
  $('arm').disabled = !s || s.state === 'arming' || s.state === 'bench' || canMove || (s.powered > 0 && !s.driver && !s.sim);
  $('release').disabled = !s;
  if (!s) { badge('state', '-', 'idle'); badge('driver', '-', 'idle'); $('fault').textContent = $('warning').textContent = ''; return; }
  const [label, cls] = STATES[s.state] || [s.state, 'warn'];
  badge('state', s.moving ? label + ', in moto' : label, cls);
  badge('driver', s.sim ? 'Simulazione' : s.driver ? 'PCA9685 ok' : 'PCA9685 assente', s.sim ? 'warn' : s.driver ? 'ok' : 'bad');
  $('fault').textContent = s.fault;
  $('warning').textContent = s.warning;
  $('pos').textContent = `X: ${s.pos.x.toFixed(1)}  Y: ${s.pos.y.toFixed(1)}  Z: ${s.pos.z.toFixed(1)}`;
  syncSliders();
  updateArm(s.angles);
}
setInterval(() => {
  if (status && Date.now() - statusAt > 2000) badge('conn', 'Nessun dato', 'warn');
  else if (status) badge('conn', 'Connesso', 'ok');
}, 500);

// ---------- Slider: mostrano il target, il valore piccolo e' l'angolo comandato adesso ----------
const touched = Array(N).fill(0), dragging = Array(N).fill(false), pending = Array(N).fill(null);
const muted = Array(N).fill(false);           // trascinamento interrotto da Ferma: non conta finche' non si lascia lo slider
function muteDrags() { for (let i = 0; i < N; i++) { muted[i] = dragging[i]; pending[i] = null; touched[i] = 0; } }
function buildSliders() {
  for (let i = 0; i < N; i++) {
    const j = config.joints[i], div = document.createElement('div');
    div.className = 'joint';
    div.innerHTML = `<label for="j${i}">J${i} <span><small id="now${i}"></small> <b id="val${i}"></b></span></label>
      <input type="range" id="j${i}" min="${j.min}" max="${j.max}" step="0.5" value="${j.rest}" data-move disabled>`;
    $('sliders').append(div);
    const el = $('j' + i);
    el.addEventListener('pointerdown', () => { dragging[i] = true; });
    // Su window: il rilascio puo' avvenire fuori dallo slider
    for (const ev of ['pointerup', 'pointercancel']) window.addEventListener(ev, () => { dragging[i] = muted[i] = false; });
    el.addEventListener('input', () => {
      if (muted[i]) { if (status) el.value = status.target[i]; return; }
      touched[i] = Date.now();
      pending[i] = +el.value;
      $('val' + i).textContent = (+el.value).toFixed(1) + '°';
    });
  }
}
// Durante il trascinamento al massimo 10 comandi al secondo, e sempre l'ultimo valore
setInterval(() => {
  for (let i = 0; i < N; i++) {
    if (pending[i] === null) continue;
    if (!send('move', { id: i, angle: pending[i], speed: speed() }, true)) touched[i] = 0;
    pending[i] = null;
  }
}, 100);
function syncSliders() {
  if (!config) return;
  for (let i = 0; i < N; i++) {
    $('now' + i).textContent = `ora ${status.angles[i].toFixed(1)}°`;
    if ((dragging[i] && !muted[i]) || Date.now() - touched[i] < 700) continue;
    $('j' + i).value = status.target[i];
    $('val' + i).textContent = status.target[i].toFixed(1) + '°';
  }
}

// ---------- Comandi ----------
const speed = () => +$('speed').value / 100;
$('speed').addEventListener('input', () => { $('speed-val').textContent = $('speed').value + '%'; });
function hold() { muteDrags(); send('hold'); }
$('hold').addEventListener('click', hold);
window.addEventListener('keydown', e => { if (e.key === 'Escape') hold(); });
let token = localStorage.getItem('token') || '';
$('token-dialog').addEventListener('close', () => {
  token = $('token').value; localStorage.setItem('token', token);
  log('Token salvato: ripeti il comando');
});
function askPose(angles) {
  $('pose-table').innerHTML = angles.map((a, i) => `<tr><td>Giunto J${i}</td><td>${Number(a).toFixed(0)}°</td></tr>`).join('');
  if (!$('pose-dialog').open) $('pose-dialog').showModal();
}
$('arm').addEventListener('click', () => {
  if (status && status.driver && !status.pose_known) askPose(status.angles);
  else send('arm');
});
$('pose-ok').addEventListener('click', () => { $('pose-dialog').close(); send('arm', { confirm: true }); });
$('pose-cancel').addEventListener('click', () => $('pose-dialog').close());
$('release').addEventListener('click', () => {
  if (confirm('I servo si spengono e il braccio CADE. Lo stai sostenendo?')) { pending.fill(null); send('release'); }
});
$('home').addEventListener('click', () => send('home', { speed: speed() }));
$('diag').addEventListener('click', () => send('diag'));
function sendPoint(cmd) {
  const p = { x: $('x').valueAsNumber, y: $('y').valueAsNumber, z: $('z').valueAsNumber };
  if (![p.x, p.y, p.z].every(Number.isFinite)) { log('Coordinate non valide'); return; }
  send(cmd, { ...p, speed: speed() });
}
$('ik').addEventListener('click', () => sendPoint('ik'));
$('lookat').addEventListener('click', () => sendPoint('lookat'));

// ---------- Selettore XY / Z ----------
const R = 300;                                  // mm mostrati per lato
function drawPicker() {
  const c = $('xy'), g = c.getContext('2d'), w = c.width, h = c.height;
  const px = x => (x + R) / (2 * R) * w, py = y => (R - y) / (2 * R) * h;
  const line = (x1, y1, x2, y2) => { g.beginPath(); g.moveTo(x1, y1); g.lineTo(x2, y2); g.stroke(); };
  g.clearRect(0, 0, w, h);
  g.lineWidth = 0.5; g.strokeStyle = '#1e2a45';
  for (let i = 0; i <= 6; i++) { line(i * w / 6, 0, i * w / 6, h); line(0, i * h / 6, w, i * h / 6); }
  g.lineWidth = 1; g.strokeStyle = '#446';
  line(px(0), 0, px(0), h); line(0, py(0), w, py(0));
  g.fillStyle = 'rgba(255,68,68,.15)'; g.strokeStyle = '#ff6666';
  for (const b of config ? config.boxes : []) {
    const r = [px(b.min[0]), py(b.max[1]), px(b.max[0]) - px(b.min[0]), py(b.min[1]) - py(b.max[1])];
    g.fillRect(...r); g.strokeRect(...r);
  }
  g.fillStyle = '#8a93a8'; g.font = '9px sans-serif';
  g.fillText('X', w - 10, py(0) - 4); g.fillText('Y', px(0) + 4, 10);
  g.fillText(-R, 2, py(0) - 4); g.fillText(R, px(0) + 14, 10);
  const x = +$('x').value || 0, y = +$('y').value || 0;
  g.strokeStyle = 'rgba(78,205,196,.5)'; g.setLineDash([4, 4]);
  line(px(x), 0, px(x), h); line(0, py(y), w, py(y));
  g.setLineDash([]);
  g.fillStyle = '#4ECDC4'; g.strokeStyle = '#fff';
  g.beginPath(); g.arc(px(x), py(y), 5, 0, 7); g.fill(); g.stroke();
}
function pick(e) {
  const r = $('xy').getBoundingClientRect(), clip = v => Math.max(-R, Math.min(R, Math.round(v)));
  $('x').value = clip((e.clientX - r.left) / r.width * 2 * R - R);
  $('y').value = clip(R - (e.clientY - r.top) / r.height * 2 * R);
  drawPicker();
}
$('xy').addEventListener('pointerdown', e => { $('xy').setPointerCapture(e.pointerId); pick(e); });
$('xy').addEventListener('pointermove', e => { if (e.buttons) pick(e); });
$('x').addEventListener('input', drawPicker);
$('y').addEventListener('input', drawPicker);
$('z-slider').addEventListener('input', () => { $('z').value = $('z-val').textContent = $('z-slider').value; });
$('z').addEventListener('input', () => { $('z-slider').value = $('z').value; $('z-val').textContent = $('z').value; });

// ---------- Gemello 3D (facoltativo) ----------
let view = null;
function loadScript(src, integrity) {      // hash dei file di three@0.128.0 su npm
  return new Promise((ok, no) => {
    const s = document.createElement('script');
    s.src = src; s.integrity = 'sha384-' + integrity; s.crossOrigin = 'anonymous'; s.onload = ok; s.onerror = () => no(new Error(src));
    document.head.append(s);
  });
}
async function start3D() {
  try {
    await loadScript('https://cdnjs.cloudflare.com/ajax/libs/three.js/r128/three.min.js',
      'CI3ELBVUz9XQO+97x6nwMDPosPR5XvsxW2ua7N1Xeygeh1IxtgqtCkGfQY9WWdHu');
    await loadScript('https://cdn.jsdelivr.net/npm/three@0.128.0/examples/js/controls/OrbitControls.js',
      'wagZhIFgY4hD+7awjQjR4e2E294y6J2HSnd8eTNc15ZubTeQeVRZwhQJ+W6hnBsf').catch(() => {});
    init3D();
    $('viewer-msg').remove();
    if (status) updateArm(status.angles);
  } catch (e) {
    view = null;
    $('viewer-msg').textContent = 'Vista 3D non disponibile (serve internet per Three.js). I comandi funzionano lo stesso.';
  }
}
function init3D() {
  const box = $('viewer'), scene = new THREE.Scene();
  scene.background = new THREE.Color(0x1a1a2e);
  const camera = new THREE.PerspectiveCamera(50, 1, 1, 3000);
  camera.up.set(0, 0, 1); camera.position.set(320, 320, 280); camera.lookAt(0, 0, 100);
  const renderer = new THREE.WebGLRenderer({ antialias: true });
  box.append(renderer.domElement);
  let controls = null;
  if (THREE.OrbitControls) {
    controls = new THREE.OrbitControls(camera, renderer.domElement);
    controls.target.set(0, 0, 100); controls.enableDamping = true;
  }
  const grid = new THREE.GridHelper(600, 24, 0x445577, 0x2a3350);
  grid.rotateX(Math.PI / 2); grid.position.z = config.floor;
  const sun = new THREE.DirectionalLight(0xffffff, 1);
  sun.position.set(100, 100, 200);
  scene.add(grid, new THREE.AxesHelper(100), new THREE.AmbientLight(0x707070), sun);
  for (const b of config.boxes) {
    const size = [0, 1, 2].map(k => b.max[k] - b.min[k]), mid = [0, 1, 2].map(k => (b.max[k] + b.min[k]) / 2);
    const geo = new THREE.BoxGeometry(...size);
    const solid = new THREE.Mesh(geo, new THREE.MeshPhongMaterial({ color: 0xff4444, transparent: true, opacity: 0.18, side: THREE.DoubleSide }));
    const edges = new THREE.LineSegments(new THREE.EdgesGeometry(geo), new THREE.LineBasicMaterial({ color: 0xff6666 }));
    solid.position.set(...mid); edges.position.set(...mid);
    scene.add(solid, edges);
  }
  const tube = new THREE.MeshPhongMaterial({ color: 0x4ECDC4 }), ball = new THREE.MeshPhongMaterial({ color: 0xff6b6b });
  const links = [], balls = [];
  for (let i = 0; i < N; i++) links.push(new THREE.Mesh(new THREE.CylinderGeometry(5, 5, 1, 16), tube));
  for (let i = 0; i <= N; i++) balls.push(new THREE.Mesh(new THREE.SphereGeometry(8, 20, 14), ball));
  scene.add(...links, ...balls);
  const fit = () => {
    const w = box.clientWidth, h = box.clientHeight;
    if (!w || !h) return;
    camera.aspect = w / h; camera.updateProjectionMatrix(); renderer.setSize(w, h);
  };
  new ResizeObserver(fit).observe(box);
  fit();
  view = { links, balls };
  updateArm(config.joints.map(j => j.rest));
  (function frame() { requestAnimationFrame(frame); if (controls) controls.update(); renderer.render(scene, camera); })();
}
function updateArm(angles) {
  if (!view) return;
  const T = new THREE.Matrix4(), up = new THREE.Vector3(0, 1, 0);
  let prev = new THREE.Vector3();
  view.balls[0].position.copy(prev);
  config.joints.forEach((p, i) => {
    const th = angles[i] * p.scale * Math.PI / 180 - p.theta0;
    const ct = Math.cos(th), st = Math.sin(th), ca = Math.cos(p.alpha), sa = Math.sin(p.alpha);
    T.multiply(new THREE.Matrix4().set(ct, -st * ca, st * sa, p.a * ct, st, ct * ca, -ct * sa, p.a * st, 0, sa, ca, p.d, 0, 0, 0, 1));
    const pos = new THREE.Vector3().setFromMatrixPosition(T), dir = new THREE.Vector3().subVectors(pos, prev), len = dir.length();
    view.balls[i + 1].position.copy(pos);
    const link = view.links[i];
    link.visible = len > 1;
    if (link.visible) {
      link.scale.set(1, len, 1);
      link.position.addVectors(prev, pos).multiplyScalar(0.5);
      link.quaternion.setFromUnitVectors(up, dir.normalize());
    }
    prev = pos;
  });
}

// ---------- Avvio ----------
async function start() {
  render(); drawPicker(); connect();            // FERMA deve funzionare anche se il resto non si carica
  while (!config) {
    try { config = await (await fetch('/config')).json(); }
    catch { await new Promise(r => setTimeout(r, 1500)); }
  }
  buildSliders(); drawPicker(); render(); start3D();
}
start();
</script>
</body>
</html>
)rawliteral";
