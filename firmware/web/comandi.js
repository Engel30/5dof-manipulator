"use strict";
// Connessione, stato e comandi. Sta dentro la pagina e non dipende dalla vista 3D (scena.js): se quella non si carica,
// Ferma e tutto il resto funzionano lo stesso. Protocollo: docs/protocol.md.
const $ = id => document.getElementById(id);
const N = 5, NOMI = ['base', 'spalla', 'gomito', 'avambraccio', 'polso'];
const num = (v, d = 1) => Number(v).toFixed(d).replace('.', ',').replace('-', '−');
const testo = (el, t) => { if (el.textContent !== t) el.textContent = t; };
const memoria = {                                // localStorage puo' mancare (navigazione privata)
  leggi(k) { try { return localStorage.getItem(k); } catch { return null; } },
  scrivi(k, v) { try { localStorage.setItem(k, v); } catch { /* resta solo in questa pagina */ } },
};
let config = null, ws = null, status = null, statusAt = 0, openedAt = 0, reqId = 0, scena = null;
let token = memoria.leggi('token') || '';
const waiting = new Map();                       // req -> comando inviato, per dare un nome agli errori

// ---------- Messaggi ----------
let sparisce = 0;
function log(text, tipo = '') {                  // tipo: '' | 'errore' | 'grave'
  const p = document.createElement('p'), t = document.createElement('time');
  t.textContent = new Date().toLocaleTimeString('it-IT');
  p.append(t, text);
  if (tipo) p.className = 'errore';
  $('log').append(p);
  while ($('log').childElementCount > 200) $('log').firstChild.remove();
  $('log').scrollTop = $('log').scrollHeight;
  $('messaggio').textContent = text;
  $('messaggio').className = 'vivo ' + tipo;
  clearTimeout(sparisce);
  sparisce = setTimeout(() => { $('messaggio').className = ''; }, tipo === 'grave' ? 20000 : tipo ? 7000 : 3500);
}

// ---------- Connessione ----------
function connect() {
  const mine = ws = new WebSocket(`ws://${location.host}/ws`);
  openedAt = Date.now();
  mine.onopen = () => { if (mine === ws) { openedAt = Date.now(); waiting.clear(); } };
  mine.onclose = () => { if (mine === ws) { lost(); setTimeout(() => { if (mine === ws) connect(); }, 1500); } };
  mine.onmessage = e => {
    if (mine !== ws) return;
    let m;
    try { m = JSON.parse(e.data); } catch { return; }
    if (m.type === 'status') {
      if (m.state === 'holding' && status && status.state !== 'holding') muteDrags();  // Ferma premuto altrove
      status = m; statusAt = Date.now(); render();
    } else if (m.type === 'ack') onAck(m);
    else if (m.type === 'diag') showDiag(m);
  };
}
function lost() {
  dragging.fill(false); muted.fill(false); pending.fill(null); touched.fill(0);
  waiting.clear();
  status = null;
  render();
}
const fresh = () => !!status && Date.now() - statusAt <= 1000;
setInterval(() => {
  // Rete caduta senza chiusura: il browser se ne accorgerebbe dopo minuti
  if (ws && ws.readyState === WebSocket.OPEN && Date.now() - Math.max(statusAt, openedAt) > 6000) {
    const old = ws;
    lost(); connect(); old.close();
  } else if (status && !fresh()) render();
}, 500);

function send(cmd, fields = {}, quiet = false) {
  if (!ws || ws.readyState !== WebSocket.OPEN) {
    if (cmd === 'hold') log('FERMA non inviato: non sono connesso. Sulla scheda c\'è il pulsante BOOT, che fa la stessa cosa.', 'grave');
    else log('Non connesso: comando non inviato', 'errore');
    return false;
  }
  // Senza uno stato fresco non si sa cosa si sta comandando. FERMA e Rilascia passano comunque.
  if (cmd !== 'hold' && cmd !== 'release' && cmd !== 'diag') {
    if (!fresh()) { log(`${cmd}: non inviato, il braccio non dà notizie da più di 1 s`, 'errore'); return false; }
    fields = { ...fields, seen: status.uptime_ms };
  }
  if (token && cmd !== 'hold' && cmd !== 'diag') fields = { ...fields, token };
  const req = ++reqId;
  if (waiting.size > 200) waiting.clear();
  waiting.set(req, { cmd, quiet, id: fields.id });
  ws.send(JSON.stringify({ cmd, req, ...fields }));
  return req;
}

const FATTO = { arm: 'Accensione avviata', release: 'Servo spenti', hold: 'Fermo in posizione', home: 'Vado in posa di riposo', move: 'Muovo il giunto', pose: 'Vado in posa', ik: 'Vado al punto', lookat: 'Guardo il punto' };
const TENTATO = { arm: 'Arma', release: 'Rilascia', hold: 'Ferma', home: 'Posa di riposo', move: 'Giunto', pose: 'Posa', ik: 'Vai qui', lookat: 'Guarda qui', diag: 'Diagnostica' };
function onAck(m) {
  const w = waiting.get(m.req) || { cmd: '?' };
  waiting.delete(m.req);
  if (!m.ok) {
    log(`${TENTATO[w.cmd] || 'Comando'}${w.id !== undefined ? ' J' + w.id : ''}: ${m.error}`, 'errore');
    if (w.cmd === 'move') touched[w.id] = 0;     // rifiutato: il quadrante torna al target vero
    if (m.confirm_required && m.angles) askPose(m.angles);
    if (m.auth_required) apri('d-token', 'token');
  } else if (m.pending) log(m.warning.charAt(0).toUpperCase() + m.warning.slice(1), 'grave');
  else if (!w.quiet && FATTO[w.cmd]) {
    let extra = '';
    if (m.angles) extra = ': ' + m.angles.map(a => num(a, 0) + '°').join('  ');
    if (m.pos_err_mm !== undefined) extra += `  (errore ${num(m.pos_err_mm)} mm)`;
    if (m.aim_err_deg !== undefined) extra += `  (mira ${num(m.aim_err_deg)}°, orizzonte ${num(m.roll_err_deg)}°)`;
    if (m.sim) extra = ' in simulazione: PCA9685 assente';
    log(w.cmd === 'hold' && status && !status.powered ? 'Ferma ricevuto: i servo sono già spenti' : FATTO[w.cmd] + extra);
  }
}

function showDiag(d) {
  const lv = b => b ? 'alta' : 'bassa';
  const pull = t => t ? `SDA ${lv(t.sda)}, SCL ${lv(t.scl)}` : 'non eseguito';
  const righe = [
    ['Linee a riposo', `SDA ${lv(d.i2c.sda_high)}, SCL ${lv(d.i2c.scl_high)}`],
    ['Con pull-down, ora', pull(d.i2c.pulldown_now)],
    ['Con pull-down, all\'avvio', pull(d.i2c.pulldown_boot)],
    ['Indirizzi I2C', d.i2c.scanned ? (d.i2c.found.join(' ') || 'nessuno') : 'scansione non eseguita'],
    ['MODE1', `${d.pca.mode1 ?? '-'}`],
    ['PRESCALE', `${d.pca.prescale ?? '-'} (atteso ${d.pca.prescale_expected})`],
    ['Ciclo di controllo', `jitter ${d.control.jitter_max_us} µs, durata ${d.control.exec_max_us} µs, ritardi ${d.control.late_cycles}`],
    ['Ultimo riavvio', d.system.reset_reason],
  ];
  $('diag-esito').textContent = d.diagnosis;
  tabella('tabella-diag', righe);
  log('Diagnostica: ' + d.diagnosis);
  apri('d-diag');
}
function tabella(id, righe) {
  $(id).replaceChildren(...righe.map(r => {
    const tr = document.createElement('tr');
    tr.append(...r.map(t => { const td = document.createElement('td'); td.textContent = t; return td; }));
    return tr;
  }));
}

// ---------- Stato ----------
function canMove() {
  const s = status;
  return fresh() && s.powered === N && (s.driver || s.sim) && (s.state === 'ready' || s.state === 'holding');
}
function describe(s) {
  if (!s) return ['offline', 'Non connesso', 'Cerco il braccio e riprovo da solo ogni secondo e mezzo.'];
  if (!fresh()) return ['muto', 'Nessun dato', 'Il braccio non dà notizie da più di un secondo: i comandi sono sospesi, Ferma no.'];
  switch (s.state) {
    case 'disarmed': return ['disarmed', 'Disarmato', s.driver
      ? 'Servo spenti: niente sostiene il braccio.' + (s.pose_known ? '' : ' Il modello mostra la posa in cui metterlo prima di armare.')
      : 'PCA9685 assente: Arma parte in simulazione e il braccio vero non si muove.'];
    case 'arming': return ['arming', 'Si accende', `Un giunto alla volta, dalla base al polso: ${s.powered} di ${N}.`];
    case 'ready': return ['ready', s.moving ? 'In moto' : 'Pronto', s.moving ? 'Va verso il target disegnato in blu.' : 'Servo accesi, il braccio tiene la posizione.'];
    case 'holding': return ['holding', 'Fermo', s.powered < N ? `Accensione sospesa a ${s.powered} giunti su ${N}: Arma riprende dal successivo.`
      : s.driver || s.sim ? 'Frenato e tenuto in posizione. Il prossimo comando lo rimette in moto.' : 'La posizione è tenuta, ma per ora non si può comandare.'];
    case 'fault': return ['fault', 'Fault', 'Gli impulsi sono spariti e niente sostiene il braccio. Rimettilo in posa, poi Arma.'];
    case 'bench': return ['bench', 'Prova al banco', s.bench ? `Solo J${s.bench.id} acceso, a ${s.bench.us} µs. Il modello non sa dov'è il braccio. Rilascia per uscire.` : 'Un servo solo acceso.'];
    default: return ['holding', s.state, ''];
  }
}

function render() {
  const s = status, ok = canMove(), [classe, nome, frase] = describe(s);
  if (!ok) muteDrags();
  document.body.dataset.stato = classe;
  testo($('stato-nome'), nome);
  testo($('stato-fatti'), !s ? '' : [s.sim ? 'Simulazione' : s.driver ? 'PCA9685 ok' : 'PCA9685 assente', `${s.powered}/${N} servo`,
    s.sim ? '' : s.pose_known ? 'posa nota' : 'posa non nota'].filter(Boolean).join(' · '));
  testo($('frase'), frase);
  const avviso = s ? [s.fault, s.warning].filter(Boolean).join('. ') : '';
  testo($('avviso'), avviso.charAt(0).toUpperCase() + avviso.slice(1));
  $('avviso').hidden = !avviso;
  $('avviso').className = s && s.fault ? 'grave' : '';
  document.querySelectorAll('[data-moto]').forEach(e => { if (e.disabled === ok) e.disabled = !ok; });
  $('arm').disabled = !fresh() || s.state === 'arming' || s.state === 'bench' || ok || (s.powered > 0 && !s.driver && !s.sim);
  $('release').disabled = !s;
  $('salva').disabled = !s;
  $('cambia-token').hidden = !(s && s.auth);
  // La posa da raggiungere vale finche' lo stato e' quello in cui e' stata mostrata
  if (!$('d-posa').hidden && (!fresh() || ok || s.state === 'arming' || s.state === 'bench' || s.angles.join() !== posaMostrata)) {
    chiudi('d-posa');
    if (fresh() && !ok && s.state !== 'arming') log('Lo stato è cambiato: premi di nuovo Arma', 'errore');
  }
  if (!$('d-rilascia').hidden && !s) chiudi('d-rilascia');
  $('giunti').classList.toggle('fermi', !ok);
  if (s) syncDials();
  updateScene();
}

// ---------- Giunti ----------
// Il quadrante e' un goniometro: ago pieno = angolo comandato adesso, cerchio = target. Si trascina il cerchio.
const touched = Array(N).fill(0), dragging = Array(N).fill(false), pending = Array(N).fill(null);
const wanted = Array(N).fill(0);                 // valore mostrato finche' il target di ritorno non raggiunge la mano
const muted = Array(N).fill(false);              // trascinamento interrotto da Ferma: non conta finche' non si lascia
const dials = [];
function muteDrags() { for (let i = 0; i < N; i++) { muted[i] = dragging[i]; pending[i] = null; touched[i] = 0; } }
const held = i => (dragging[i] && !muted[i]) || Date.now() - touched[i] < 700;
const target = i => held(i) ? wanted[i] : status.target[i];
const clampJ = (i, v) => Math.min(config.joints[i].max, Math.max(config.joints[i].min, v));

function startDrag(i) { dragging[i] = true; muted[i] = !canMove(); wanted[i] = status ? status.target[i] : 0; choose(i); }
function drag(i, deg) {
  if (!dragging[i] || muted[i] || !canMove()) return;
  touched[i] = Date.now();
  wanted[i] = pending[i] = Math.round(clampJ(i, deg) * 2) / 2;
  syncDials(); updateScene();
}
function endDrags() { dragging.fill(false); muted.fill(false); }
// Su window: il rilascio puo' avvenire ovunque
for (const ev of ['pointerup', 'pointercancel', 'blur']) window.addEventListener(ev, endDrags);

// Durante il trascinamento al massimo 10 comandi al secondo, e sempre l'ultimo valore
setInterval(() => {
  for (let i = 0; i < N; i++) {
    if (pending[i] === null) continue;
    if (!send('move', { id: i, angle: pending[i], speed: speed() }, true)) touched[i] = 0;
    pending[i] = null;
  }
}, 100);

const CX = 100, CY = 96, R = 78;
const polar = (deg, r) => [CX + r * Math.cos(deg * Math.PI / 180), CY - r * Math.sin(deg * Math.PI / 180)];
const arc = (a, b, r) => `M${polar(a, r)}A${r} ${r} 0 0 ${b > a ? 0 : 1} ${polar(b, r)}`;
function buildDials() {
  config.joints.forEach((j, i) => {
    let tacche = '', numeri = '';
    for (let a = 0; a <= 180; a += 5) {
      const lungo = a % 45 === 0 ? 13 : a % 15 === 0 ? 8 : 4.5;
      tacche += `<path class="${a < j.min || a > j.max ? 'fuori' : ''}" stroke-width="${a % 45 ? .8 : 1.6}" d="M${polar(a, R)}L${polar(a, R - lungo)}"/>`;
    }
    for (const a of [0, 45, 90, 135, 180]) { const [x, y] = polar(a, R - 25); numeri += `<text x="${x}" y="${y + 3 - (a % 180 ? 0 : 3)}">${a}</text>`; }
    const div = document.createElement('div');
    div.className = 'quadrante spento';
    div.innerHTML = `<div class="arco">
        <svg viewBox="0 0 200 112" aria-hidden="true"><g class="tacche"><path stroke-width="1.6" d="${arc(j.min, j.max, R)}"/>${tacche}</g>${numeri}
          <path class="riposo" d="M${polar(j.rest, R + 2)}l0 0"/><path class="corsa"/><path class="ago" d="M${CX + R - 1} ${CY}l-15 -4.5v9z"/></svg>
        <input type="range" id="j${i}" min="${j.min}" max="${j.max}" step="0.5" value="${j.rest}" data-moto disabled aria-label="J${i} ${NOMI[i]}, target in gradi">
        <button class="pomo" tabindex="-1" aria-hidden="true" title="Trascina per muovere J${i}"></button>
        <div class="gradi"><input type="text" inputmode="decimal" id="g${i}" data-moto disabled autocomplete="off" aria-label="J${i} ${NOMI[i]}: scrivi i gradi e premi Invio"></div>
      </div>
      <button class="didascalia" title="Evidenzia nella vista 3D"><b>J${i} ${NOMI[i]}</b><span>–</span></button>`;
    $('quadranti').append(div);
    const d = { div, ago: div.querySelector('.ago'), corsa: div.querySelector('.corsa'), pomo: div.querySelector('.pomo'), range: $('j' + i), gradi: $('g' + i), ora: div.querySelector('.didascalia span'), arco: div.querySelector('.arco') };
    dials.push(d);
    if (i > 2) div.classList.add('rosso');
    div.querySelector('.didascalia').addEventListener('click', () => choose(i, true));
    // Il cerchio si prende e si gira: conta lo spostamento, toccarlo e basta non muove niente
    let offset = 0, da = null;                   // da: finche' non ci si sposta di 3 px e' solo un tocco
    const angolo = e => {
      const r = d.arco.getBoundingClientRect(), k = r.width / 200;
      const a = Math.atan2(r.top + CY * k - e.clientY, e.clientX - r.left - CX * k) * 180 / Math.PI;
      return a < -90 ? a + 360 : a;              // sotto l'orizzonte si resta al fondo corsa piu' vicino
    };
    d.pomo.addEventListener('pointerdown', e => { if (e.button) return; e.preventDefault(); d.pomo.setPointerCapture(e.pointerId); startDrag(i); offset = wanted[i] - angolo(e); da = e; });
    d.pomo.addEventListener('pointermove', e => {
      if (da && Math.hypot(e.clientX - da.clientX, e.clientY - da.clientY) > 3) da = null;
      if (dragging[i] && !da) drag(i, angolo(e) + offset);
    });
    d.range.addEventListener('input', () => {    // frecce, Pag su/giu', lettori di schermo
      if (!canMove()) { syncDials(); return; }
      touched[i] = Date.now(); wanted[i] = pending[i] = +d.range.value; choose(i); syncDials(); updateScene();
    });
    d.gradi.addEventListener('focus', () => d.gradi.select());
    d.gradi.addEventListener('blur', () => { if (status) syncDials(); });
    d.gradi.addEventListener('keydown', e => {
      if (e.key !== 'Enter') return;
      const v = parseFloat(d.gradi.value.replace(',', '.').replace('−', '-'));
      if (!(v >= j.min && v <= j.max)) { log(`J${i}: serve un angolo fra ${j.min} e ${j.max} gradi`, 'errore'); return; }
      if (send('move', { id: i, angle: v, speed: speed() })) { touched[i] = Date.now(); wanted[i] = v; }
      d.gradi.blur();
    });
  });
}
function syncDials() {
  dials.forEach((d, i) => {
    const now = status.angles[i], t = target(i), [x, y] = polar(t, R);
    d.ago.setAttribute('transform', `rotate(${-now} ${CX} ${CY})`);
    d.corsa.setAttribute('d', Math.abs(t - now) > .3 ? arc(now, t, R + 4) : '');
    d.pomo.style.left = x / 2 + '%'; d.pomo.style.top = y / 1.12 + '%';
    d.div.classList.toggle('spento', !lit(i));
    if (+d.range.value !== t) d.range.value = t;
    if (document.activeElement !== d.gradi) d.gradi.value = num(t);
    testo(d.ora, `ora ${num(now)}°`);
  });
}
// Il firmware dice quanti giunti sono accesi, non quali: si accendono in ordine dalla base, tranne al banco
const lit = i => status.state === 'bench' ? !!status.bench && status.bench.id === i : status.powered > i;
let chosen = null;
function choose(i, toggle) {
  chosen = toggle && chosen === i ? null : i;
  dials.forEach((d, k) => d.div.classList.toggle('scelto', k === chosen));
  if (scena) scena.giunto(chosen);
}

// ---------- Comandi ----------
// Sotto meta' velocita' i passi del PCA9685 (0,44 gradi) si vedono e il moto va a scatti: il cursore parte da li'.
// 10% = 0,5 del protocollo, 100% = 1. Da braccio.py si puo' ancora andare piu' piano.
const speed = () => Math.round((.5 + (+$('speed').value - 10) / 180) * 1000) / 1000;
$('speed').addEventListener('input', () => { $('speed-val').textContent = $('speed').value + '%'; });
function hold() {
  muteDrags();
  $('hold').classList.add('premuto'); setTimeout(() => $('hold').classList.remove('premuto'), 180);
  const req = send('hold'), mine = ws;
  if (req) setTimeout(() => {
    if (mine === ws ? waiting.has(req) : true) log('FERMA senza risposta. Ripremi, o usa il pulsante BOOT sulla scheda.', 'grave');
  }, 900);
}
$('hold').addEventListener('click', hold);
window.addEventListener('keydown', e => {
  if (e.key !== 'Escape') return;
  hold(); chiudi();
  if (document.activeElement instanceof HTMLInputElement) document.activeElement.blur();
}, true);

let torna = null, posaMostrata = '';
function chiudi(id) {
  for (const r of document.querySelectorAll('.riquadro')) if ((!id || r.id === id) && !r.hidden) {
    r.hidden = true;
    if (r.contains(document.activeElement) || document.activeElement === document.body) (torna && !torna.disabled ? torna : $('hold')).focus({ preventScroll: true });
  }
  updateScene();
}
function apri(id, fuoco) {
  if (!$(id).hidden) return;
  torna = document.activeElement;
  for (const r of document.querySelectorAll('.riquadro')) r.hidden = r.id !== id;
  (fuoco ? $(fuoco) : $(id).querySelector('h2')).focus({ preventScroll: true });
  if (innerWidth <= 900) scrollTo({ top: scrollY + $('potenza').getBoundingClientRect().bottom - 72 });  // telefono: il modello in vista
  updateScene();
}
document.querySelectorAll('[data-chiudi]').forEach(b => b.addEventListener('click', () => chiudi(b.closest('.riquadro').id)));

function askPose(angles) {
  posaMostrata = status ? status.angles.join() : '';
  tabella('tabella-posa', angles.map((a, i) => [`J${i} ${NOMI[i]}`, num(a, 0) + '°']));
  apri('d-posa');
}
$('arm').addEventListener('click', () => {
  if (status && status.driver && !status.pose_known) askPose(status.angles);
  else send('arm');
});
$('posa-ok').addEventListener('click', () => { chiudi('d-posa'); send('arm', { confirm: true }); });
$('release').addEventListener('click', () => apri('d-rilascia'));
$('rilascia-ok').addEventListener('click', () => { chiudi('d-rilascia'); muteDrags(); send('release'); });
$('diag').addEventListener('click', () => send('diag'));
$('cambia-token').addEventListener('click', () => apri('d-token', 'token'));
$('d-token').addEventListener('submit', e => {
  e.preventDefault();
  token = $('token').value; $('token').value = '';
  memoria.scrivi('token', token);
  chiudi('d-token');
  log('Token salvato: ripeti il comando');
});

// ---------- Punto nello spazio ----------
const punto = { mostrato: false };
const leggiPunto = () => ['x', 'y', 'z'].map(k => $(k).valueAsNumber);
function sendPoint(cmd) {
  const [x, y, z] = leggiPunto();
  if (![x, y, z].every(Number.isFinite)) { log('Coordinate non valide', 'errore'); return; }
  mostraPunto(true);                             // chiude i tasti sulla scena: coprirebbero il moto
  send(cmd, { x, y, z, speed: speed() });
}
function mostraPunto(si, tasti = false) {
  punto.mostrato = si;
  const p = leggiPunto(), ok = p.every(Number.isFinite);
  if (ok && config) {
    // Solo un avviso: decide l'IK del firmware. La spalla sta all'origine del frame 1 e il resto della catena la segue.
    const J = config.joints, S = catena(J.map(j => j.rest))[1];
    const portata = J.slice(1).reduce((s, j) => s + Math.hypot(j.a, j.d), 0);
    const fuori = Math.hypot(Math.max(0, Math.hypot(p[0], p[1]) - Math.abs(J[0].a)), p[2] - S[2]) > portata;
    $('portata').className = fuori && si ? 'fuori' : '';
    testo($('portata'), !si ? 'Oppure toccalo nella scena: sceglierlo non muove niente.'
      : fuori ? `Troppo lontano per andarci (portata ${Math.round(portata)} mm dalla spalla), ma si può guardare.` : 'Entro la portata. Limiti e zone vietate li controlla il firmware.');
  }
  if (scena) scena.punto(si && ok ? p : null, tasti);
}
for (const k of ['x', 'y', 'z']) $(k).addEventListener('input', () => mostraPunto(true));
$('ik').addEventListener('click', () => sendPoint('ik'));
$('lookat').addEventListener('click', () => sendPoint('lookat'));

// ---------- Pose salvate (solo in questo browser) ----------
// Cinematica diretta come in lib/arm_core: origini dei frame DH, in mm
function catena(deg) {
  let x = [1, 0, 0], y = [0, 1, 0], z = [0, 0, 1], p = [0, 0, 0];
  const mix = (a, s, b, t) => a.map((v, k) => v * s + b[k] * t), out = [p];
  config.joints.forEach((j, i) => {
    const th = deg[i] * j.scale * Math.PI / 180 - j.theta0;
    const nx = mix(x, Math.cos(th), y, Math.sin(th)), side = mix(x, -Math.sin(th), y, Math.cos(th));
    p = p.map((v, k) => v + z[k] * j.d + nx[k] * j.a);
    [y, z] = [mix(side, Math.cos(j.alpha), z, Math.sin(j.alpha)), mix(side, -Math.sin(j.alpha), z, Math.cos(j.alpha))];
    x = nx;
    out.push(p);
  });
  return out;
}
let pose = [];
try {
  pose = (JSON.parse(memoria.leggi('pose')) || []).filter(p => p && typeof p.nome === 'string' && Array.isArray(p.angoli) && p.angoli.length === N && p.angoli.every(Number.isFinite));
} catch { /* dati rovinati: si riparte da una lista vuota */ }
const salvaPose = () => memoria.scrivi('pose', JSON.stringify(pose));

function figurina(deg) {                         // il braccio visto di tre quarti, come nella scena
  const q = catena(deg).map(([x, y, z]) => [22 + (x * .8 - y * .6) * .1, 30 - z * .1 + (x * .6 + y * .8) * .03]);
  const punti = a => a.map(p => p.map(v => v.toFixed(1)).join()).join(' ');
  return `<svg viewBox="0 0 44 44" aria-hidden="true" fill="none" stroke-linecap="round" stroke-linejoin="round"><path d="M10 40h24" stroke="#8c9396"/><path d="M16 39.5h12l-3-8h-6z" fill="#1c479b" stroke="#1c479b" stroke-width="1"/><polyline points="${punti(q.slice(0, 4))}" stroke="#1c479b" stroke-width="4"/><polyline points="${punti(q.slice(3))}" stroke="#c4261b" stroke-width="4"/></svg>`;
}
function rigaPosa(nome, angoli, vai, posa) {
  const li = document.createElement('li');
  li.innerHTML = figurina(angoli);
  if (posa) {
    const campo = document.createElement('input');
    campo.type = 'text'; campo.maxLength = 40; campo.value = nome; campo.className = 'nome'; campo.setAttribute('aria-label', 'Nome della posa');
    campo.addEventListener('change', () => { posa.nome = campo.value.trim() || nome; campo.value = posa.nome; salvaPose(); });
    campo.addEventListener('keydown', e => { if (e.key === 'Enter') campo.blur(); });
    li.append(campo);
  } else { const s = document.createElement('span'); s.className = 'nome'; s.textContent = nome; li.append(s); }
  const b = document.createElement('button');
  b.className = 'tasto'; b.textContent = 'Vai'; b.dataset.moto = ''; b.disabled = !canMove(); b.setAttribute('aria-label', `Vai in ${nome}`);
  b.addEventListener('click', vai);
  li.append(b);
  if (posa) {
    const x = document.createElement('button');
    x.className = 'via'; x.textContent = '✕'; x.setAttribute('aria-label', `Elimina ${nome}`);
    x.addEventListener('click', () => {
      if (!x.classList.contains('sicuro')) { x.classList.add('sicuro'); x.textContent = 'Elimina'; return; }
      pose = pose.filter(p => p !== posa); salvaPose(); listaPose(); anteprima = null; updateScene();
    });
    x.addEventListener('blur', () => { x.classList.remove('sicuro'); x.textContent = '✕'; });
    li.append(x);
  }
  // Passarci sopra la disegna soltanto: il braccio parte con Vai
  const mostra = () => { anteprima = angoli; updateScene(); }, togli = () => { if (anteprima === angoli) { anteprima = null; updateScene(); } };
  li.addEventListener('pointerenter', mostra); li.addEventListener('pointerleave', togli);
  li.addEventListener('focusin', mostra); li.addEventListener('focusout', togli);
  return li;
}
function listaPose() {
  const righe = [rigaPosa('Posa di riposo', config.joints.map(j => j.rest), () => send('home', { speed: speed() }))];
  righe[0].querySelector('button').id = 'home';
  for (const p of pose) righe.push(rigaPosa(p.nome, p.angoli, () => send('pose', { angles: p.angoli, speed: speed() }), p));
  if (!pose.length) { const li = document.createElement('li'); li.className = 'vuoto'; li.textContent = 'Le pose salvate restano in questo browser.'; righe.push(li); }
  $('lista-pose').replaceChildren(...righe);
}
$('salva').addEventListener('click', () => {
  if (!status || !config) return;
  let n = 1;
  while (pose.some(p => p.nome === 'Posa ' + n)) n++;
  pose.push({ nome: 'Posa ' + n, angoli: [...status.angles] });
  salvaPose(); listaPose();
  const campo = $('lista-pose').lastChild.querySelector('input');
  campo.focus(); campo.select();
});

// ---------- Gemello 3D ----------
let anteprima = null;
function updateScene() {
  if (!scena || !status) return;
  scena.stato({
    angoli: status.angles, target: anteprima || status.target.map((_, i) => target(i)), accesi: status.angles.map((_, i) => lit(i)),
    comanda: canMove(), quote: !$('d-posa').hidden, vecchio: !fresh(),
  });
}
async function start3D() {
  try {
    const { creaScena } = await import('/scena.js');
    scena = await creaScena({
      tela: $('tela'), sopra: $('sopra'), config, nomi: NOMI, avanza: t => { $('carico').textContent = t; },
      suPunto: p => { ['x', 'y', 'z'].forEach((k, i) => { $(k).value = Math.round(p[i]); }); mostraPunto(true, true); },
      toglie: () => mostraPunto(false), manda: sendPoint,
      suGiunto: i => choose(i, true), prende: startDrag, trascina: drag,
    });
    $('carico').hidden = true; $('viste').hidden = false;
    scena.giunto(chosen);
    updateScene(); mostraPunto(punto.mostrato); render();
  } catch (e) {
    scena = null;
    console.error(e);
    $('carico').hidden = false;
    $('carico').textContent = 'La vista 3D non si è caricata. I comandi funzionano lo stesso.';
  }
}
document.querySelectorAll('[data-vista]').forEach(b => b.addEventListener('click', () => scena && scena.vista(b.dataset.vista)));
$('asse').addEventListener('click', () => {
  const si = $('asse').getAttribute('aria-pressed') !== 'true';
  $('asse').setAttribute('aria-pressed', si);
  if (scena) scena.asse(si);
});

// ---------- Avvio ----------
(async function start() {
  render(); connect();                           // FERMA deve funzionare anche se il resto non si carica
  while (!config) {
    try { config = await (await fetch('/config')).json(); }
    catch { await new Promise(r => setTimeout(r, 1500)); }
  }
  buildDials(); listaPose(); render(); start3D();
})();
