// Il gemello 3D. Due linguaggi: il braccio pieno e' cio' che il firmware sta comandando, il disegno a linee blu e' cio'
// che si vuole (target, anteprime, punto scelto). Unita' mm, Z in alto, frame della base come nel firmware.
//
// Si disegna solo quando qualcosa cambia. A scena ferma si sommano alcune decine di fotogrammi con luci e pixel spostati
// di poco (ombre morbide, occlusione vera, bordi puliti) e poi ci si ferma: a riposo la GPU non lavora.
import * as T from '/three.js';

const BLU = 0x1c479b, INK = 0x14181d;
const PLA = [0x234f97, 0x234f97, 0x234f97, 0x234f97, 0xb82c1f, 0xb82c1f];  // colore di stampa di ogni link
const RIDOTTO = matchMedia('(prefers-reduced-motion: reduce)').matches;
const TOCCO = matchMedia('(pointer: coarse)').matches;
const CAMPIONI = TOCCO ? 28 : 72;
// Goniometri: quota lungo l'asse del giunto e raggio, scelti per stare appena fuori dai pezzi
const ANELLI = [{ z: null, r: 112 }, { z: 52, r: 66 }, { z: 50, r: 58 }, { z: 118, r: 56 }, { z: 36, r: 46 }];

// ---------- Modelli ----------
async function scarica(url, avanza) {
  const r = await fetch(url);
  if (!r.ok) throw new Error(`${url}: ${r.status}`);
  const reader = r.body.getReader(), pezzi = [];
  let n = 0;
  for (;;) {
    const { done, value } = await reader.read();
    if (done) break;
    pezzi.push(value); n += value.length;
    avanza(`Carico i modelli del braccio: ${Math.round(n / 1024)} KB`);
  }
  const tutto = new Uint8Array(n);
  n = 0;
  for (const p of pezzi) { tutto.set(p, n); n += p.length; }
  return tutto;
}
// Formato in tools/esporta_mesh.py
function leggiModelli(b) {
  const lung = new DataView(b.buffer).getUint32(0, true), testa = JSON.parse(new TextDecoder().decode(b.subarray(4, 4 + lung)));
  return testa.parts.map(p => {
    let at = 4 + lung + p.at;
    const pos = new Float32Array(p.nv * 3), nor = new Int8Array(p.nv * 4), idx = new Uint16Array(p.ni);
    for (let k = 0; k < 3; k++, at += 2 * p.nv) for (let i = 0, v = 0; i < p.nv; i++) {
      v = (v + (b[at + i] | b[at + p.nv + i] << 8)) << 16 >> 16;
      pos[3 * i + k] = v * testa.scale;
    }
    for (let k = 0; k < 3; k++, at += p.nv) for (let i = 0, v = 0; i < p.nv; i++) nor[4 * i + k] = v = (v + b[at + i]) << 24 >> 24;
    for (let i = 0, alto = 0; i < p.ni; i++) { const v = alto - (b[at + i] | b[at + p.ni + i] << 8); idx[i] = v; if (v === alto) alto++; }
    const geo = new T.BufferGeometry();
    geo.setAttribute('position', new T.BufferAttribute(pos, 3));
    geo.setAttribute('normal', new T.BufferAttribute(nor, 4, true));
    geo.setIndex(new T.BufferAttribute(idx, 1));
    return { ...p, geo };
  });
}
// Spigoli vivi, per il disegno a linee: lati fra due facce che formano piu' di ~32 gradi
function spigoli(geo) {
  const P = geo.attributes.position.array, I = geo.index.array, saldati = new Map(), id = new Uint32Array(P.length / 3);
  for (let i = 0; i < id.length; i++) {
    const k = ((Math.round(P[3 * i] * 100) + 32768) * 65536 + Math.round(P[3 * i + 1] * 100) + 32768) * 65536 + Math.round(P[3 * i + 2] * 100) + 32768;
    let v = saldati.get(k);
    if (v === undefined) saldati.set(k, v = i);
    id[i] = v;
  }
  const lati = new Map(), out = [], N = new Float32Array(I.length);
  for (let f = 0; f < I.length; f += 3) {
    const [a, b, c] = [3 * I[f], 3 * I[f + 1], 3 * I[f + 2]];
    const u = [0, 1, 2].map(k => P[b + k] - P[a + k]), w = [0, 1, 2].map(k => P[c + k] - P[a + k]);
    const n = [u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0]], m = Math.hypot(...n);
    if (m < 1e-6) continue;
    N.set(n.map(v => v / m), f);
    for (let e = 0; e < 3; e++) {
      const p = id[I[f + e]], q = id[I[f + (e + 1) % 3]];
      if (p === q) continue;
      const k = p < q ? p * 65536 + q : q * 65536 + p, g = lati.get(k);
      if (g === undefined) { lati.set(k, f); continue; }
      if (N[f] * N[g] + N[f + 1] * N[g + 1] + N[f + 2] * N[g + 2] < .85) out.push(P[3 * p], P[3 * p + 1], P[3 * p + 2], P[3 * q], P[3 * q + 1], P[3 * q + 2]);
      lati.delete(k);
    }
  }
  const g = new T.BufferGeometry();
  g.setAttribute('position', new T.Float32BufferAttribute(out, 3));
  return g;
}

// ---------- Materiali ----------
// PLA: strati di stampa da 0,28 mm lungo l'asse del pezzo, passate da 0,45 mm sulle facce piane. Quando gli strati sono piu'
// fini di un pixel resta solo una lieve variazione di tono, come dal vero.
function pla(colore, asse, spento) {
  const m = new T.MeshStandardMaterial({ color: colore, roughness: .5, side: T.DoubleSide });
  const a = new T.Vector3(...(asse || [0, 0, 1]));
  m.onBeforeCompile = s => {
    s.uniforms.uAsse = { value: a };
    s.uniforms.uSpento = spento;
    s.vertexShader = s.vertexShader.replace('#include <common>', '#include <common>\nvarying vec3 vLoc; varying vec3 vNLoc;')
      .replace('#include <begin_vertex>', '#include <begin_vertex>\nvLoc = position; vNLoc = normal;');
    s.fragmentShader = s.fragmentShader.replace('#include <common>', `#include <common>
        varying vec3 vLoc; varying vec3 vNLoc; uniform vec3 uAsse; uniform float uSpento;
        float caso(float n) { return fract(sin(n * 91.345) * 47453.5453); }`)
      .replace('#include <color_fragment>', `#include <color_fragment>
        float quota = dot(vLoc, uAsse), piatto = smoothstep(.9, .99, abs(dot(normalize(vNLoc), uAsse)));
        float fascia = quota / 1.4, tono = mix(caso(floor(fascia)), caso(floor(fascia) + 1.), smoothstep(.2, .8, fract(fascia)));
        diffuseColor.rgb *= 1. + (tono - .5) * .07 * (1. - piatto);
        diffuseColor.rgb = mix(diffuseColor.rgb, vec3(.62, .635, .64), uSpento * .7);`)
      .replace('#include <normal_fragment_maps>', `#include <normal_fragment_maps>
        {
          vec3 lato = abs(uAsse.z) > .5 ? vec3(.707, .707, 0.) : abs(uAsse.y) > .5 ? vec3(.707, 0., .707) : vec3(0., .707, .707);
          float fase = mix(quota / .28, dot(vLoc, lato) / .45, piatto);
          float visibile = 1. - smoothstep(.35, .9, fwidth(fase));
          vec3 verso = normalize((viewMatrix * vec4(mat3(uLink) * mix(uAsse, lato, piatto), 0.)).xyz);
          normal = normalize(normal + verso * sin(fase * 6.2832) * mix(.3, .12, piatto) * visibile);
        }`)
      .replace('uniform float uSpento;', 'uniform float uSpento; uniform mat4 uLink;');
    s.uniforms.uLink = m.userData.link;
  };
  return m;
}
// Piastra d'alluminio satinato da banco ottico: fori ogni 25 mm, quindi anche un righello
function piastra() {
  const m = new T.MeshStandardMaterial({ color: 0xd3d6d5, metalness: .25, roughness: .55 });
  m.onBeforeCompile = s => {
    s.vertexShader = s.vertexShader.replace('#include <common>', '#include <common>\nvarying vec3 vMondo;')
      .replace('#include <begin_vertex>', '#include <begin_vertex>\nvMondo = (modelMatrix * vec4(position, 1.)).xyz;');
    s.fragmentShader = s.fragmentShader.replace('#include <common>', '#include <common>\nvarying vec3 vMondo;')
      .replace('#include <color_fragment>', `#include <color_fragment>
        vec2 cella = abs(fract(vMondo.xy / 25.) - .5) * 25.;
        float r = length(cella), px = max(fwidth(vMondo.x), fwidth(vMondo.y)) * .9;
        float sopra = step(.9, normalize(vNormal * mat3(viewMatrix)).z) * step(max(abs(vMondo.x), abs(vMondo.y)), 338.);
        float foro = sopra * (1. - smoothstep(3. - px, 3. + px, r)), smusso = sopra * (1. - smoothstep(3.9 - px, 3.9 + px, r)) - foro;
        diffuseColor.rgb = mix(diffuseColor.rgb, vec3(.055), foro * .9);
        diffuseColor.rgb *= 1. + smusso * .22;`);
  };
  return m;
}
function tratteggio() {                         // zona vietata: campitura a 45 gradi, come nelle sezioni a disegno
  return new T.ShaderMaterial({
    transparent: true, depthWrite: false, side: T.DoubleSide, uniforms: { c: { value: new T.Color(INK) } },
    vertexShader: 'varying vec3 p; varying vec3 n; void main() { vec4 w = modelMatrix * vec4(position, 1.); p = w.xyz; n = abs(normal); gl_Position = projectionMatrix * viewMatrix * w; }',
    fragmentShader: `varying vec3 p; varying vec3 n; uniform vec3 c;
      void main() { float s = (n.z > .5 ? p.x + p.y : n.x > .5 ? p.y + p.z : p.x + p.z) / 12., w = fwidth(s);
        float l = 1. - smoothstep(.5 * w, 1.6 * w, abs(fract(s) - .5)); gl_FragColor = vec4(c, .045 + l * .3); }`,
  });
}

// ---------- Luci: uno studio con due pannelli, piu' un cielo che a scena ferma arriva da tutte le direzioni ----------
function studio(renderer) {
  const s = new T.Scene(), box = (c, i, p, d) => {
    const m = new T.Mesh(new T.BoxGeometry(...d), new T.MeshBasicMaterial({ color: new T.Color(c).multiplyScalar(i), side: T.DoubleSide }));
    m.position.set(...p); s.add(m);
  };
  box(0xe8ebec, .55, [0, 0, 0], [40, 40, 40]);
  box(0xffffff, 7, [-9, -7, 13], [9, 7, .2]);
  box(0xfff4e6, 5, [14, -4, 6], [.2, 7, 9]);
  box(0xe9f1ff, 3, [-14, 9, 4], [.2, 3, 12]);
  box(0x777777, .5, [0, 0, -12], [40, 40, .2]);
  const pm = new T.PMREMGenerator(renderer), t = pm.fromScene(s, .03).texture;
  pm.dispose();
  return t;
}
const halton = (i, b) => { let f = 1, r = 0; while (i > 0) { f /= b; r += f * (i % b); i = Math.floor(i / b); } return r; };

export async function creaScena(o) {
  const { tela, sopra, config } = o;
  const renderer = new T.WebGLRenderer({ canvas: tela, alpha: true, antialias: false, powerPreference: 'low-power' });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.setClearColor(0, 0);
  renderer.toneMapping = T.NoToneMapping;       // lo fa l'ultimo passaggio, dopo la somma
  renderer.outputColorSpace = T.LinearSRGBColorSpace;
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = T.PCFSoftShadowMap;
  renderer.autoClear = false;

  const scene = new T.Scene(), camera = new T.PerspectiveCamera(26, 1, 25, 6000);
  camera.up.set(0, 0, 1);
  scene.environment = studio(renderer);
  scene.environmentIntensity = .34;
  const chiave = new T.DirectionalLight(0xfff6ea, 3.1), cielo = new T.DirectionalLight(0xf0f5ff, 1.1);
  for (const [l, lato, mappa] of [[chiave, 430, 2048], [cielo, 430, 1024]]) {
    l.castShadow = true; l.shadow.mapSize.set(mappa, mappa);
    Object.assign(l.shadow.camera, { left: -lato, right: lato, top: lato, bottom: -lato, near: 100, far: 2400 });
    l.shadow.bias = -.0006; l.shadow.normalBias = 1.2; l.shadow.radius = 3;
    l.target.position.set(0, 0, 90);
    scene.add(l, l.target);
  }

  // ---------- Banco ----------
  const agganci = [], ancora = (e, dove, dx, dy, filo) => agganci.push({ e, dove, dx, dy, filo });  // scritte HTML su punti 3D
  const suolo = config.floor, forma = new T.Shape(), L = 350, R = 9;
  forma.moveTo(-L + R, -L).lineTo(L - R, -L).quadraticCurveTo(L, -L, L, -L + R).lineTo(L, L - R).quadraticCurveTo(L, L, L - R, L)
    .lineTo(-L + R, L).quadraticCurveTo(-L, L, -L, L - R).lineTo(-L, -L + R).quadraticCurveTo(-L, -L, -L + R, -L);
  const banco = new T.Mesh(new T.ExtrudeGeometry(forma, { depth: 10, bevelSize: 1, bevelThickness: 1, bevelSegments: 2 }), piastra());
  banco.position.z = suolo - 11; banco.receiveShadow = banco.castShadow = true;
  const terra = new T.Mesh(new T.PlaneGeometry(4000, 4000), new T.ShadowMaterial({ opacity: .34, color: 0x1a2028 }));
  terra.position.z = suolo - 12; terra.receiveShadow = true;
  scene.add(banco, terra);

  // Assi incisi, con le quote ogni 100 mm
  await Promise.all(['700 20px B612', '400 20px B612'].map(f => document.fonts.load(f).catch(() => 0)));
  const incisione = document.createElement('canvas'); incisione.width = incisione.height = TOCCO ? 1400 : 2100;
  {
    const g = incisione.getContext('2d'), k = incisione.width / 700;
    g.setTransform(k, 0, 0, -k, incisione.width / 2, incisione.width / 2);
    g.strokeStyle = g.fillStyle = '#14181d'; g.lineWidth = 1.1;
    const riga = (...p) => { g.beginPath(); g.moveTo(p[0], p[1]); g.lineTo(p[2], p[3]); g.stroke(); };
    const scritta = (t, x, y, f) => { g.save(); g.translate(x, y); g.scale(1, -1); g.font = f; g.textAlign = 'center'; g.textBaseline = 'middle'; g.fillText(t, 0, 0); g.restore(); };
    riga(-330, 0, 326, 0); riga(0, -330, 0, 326);
    for (const [x, y] of [[336, 0], [0, 336]]) { g.beginPath(); g.moveTo(x, y); g.lineTo(x ? 322 : -5, x ? 5 : 322); g.lineTo(x ? 322 : 5, x ? -5 : 322); g.fill(); }
    for (let v = -300; v <= 300; v += 100) if (v) {
      riga(v, -6, v, 6); riga(-6, v, 6, v);
      scritta(String(v).replace('-', '−'), v + 12.5, -12.5, '400 11px B612'); scritta(String(v).replace('-', '−'), 18, v + 12.5 * (v > 0 ? -1 : 1), '400 11px B612');
    }
    scritta('X', 325, 16, '700 17px B612'); scritta('Y', -16, 325, '700 17px B612');
  }
  const inciso = new T.CanvasTexture(incisione); inciso.colorSpace = T.SRGBColorSpace; inciso.anisotropy = 8;
  const assi = new T.Mesh(new T.PlaneGeometry(700, 700), new T.MeshStandardMaterial({ map: inciso, transparent: true, opacity: .8, roughness: .6, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2 }));
  assi.position.z = suolo + .15; assi.receiveShadow = true;
  scene.add(assi);

  const linea = (punti, mat) => new T.LineSegments(new T.BufferGeometry().setFromPoints(punti.map(p => p.isVector3 ? p : new T.Vector3(...p))), mat);
  const cassa = d => {                          // i 12 spigoli di un parallelepipedo
    const p = [], [a, b] = [d.min, d.max];
    for (let e = 0; e < 3; e++) for (let i = 0; i < 4; i++) { const q = [0, 0, 0]; q[(e + 1) % 3] = i & 1; q[(e + 2) % 3] = i >> 1; for (const t of [0, 1]) { q[e] = t; p.push(q.map((v, k) => v ? b[k] : a[k])); } }
    return p;
  };
  const zone = config.boxes.map(b => {
    const min = [b.min[0], b.min[1], Math.max(b.min[2], suolo + .3)], d = min.map((v, k) => b.max[k] - v), c = min.map((v, k) => v + d[k] / 2);
    const m = new T.Mesh(new T.BoxGeometry(...d), tratteggio()); m.position.set(...c);
    m.renderOrder = 2;
    scene.add(m, linea(cassa({ min, max: b.max }), new T.LineBasicMaterial({ color: INK, transparent: true, opacity: .75 })));
    const e = document.createElement('span'); e.className = 'quota zona'; e.textContent = 'zona vietata'; sopra.append(e);
    ancora(e, () => new T.Vector3(b.max[0], min[1], b.max[2]), 10, 4);
    return m;
  });

  // ---------- Braccio ----------
  const parti = leggiModelli(await scarica('/braccio.bin', o.avanza));
  o.avanza('Preparo la scena');
  const N = config.joints.length, link = [], fantasma = new T.Group(), linkF = [], spento = [];
  const nero = new T.MeshStandardMaterial({ color: 0x25282c, roughness: .45, side: T.DoubleSide }), acciaio = new T.MeshStandardMaterial({ color: 0x9a9da0, metalness: .9, roughness: .35, side: T.DoubleSide });
  const fondo = new T.MeshBasicMaterial({ color: BLU, transparent: true, opacity: .1, side: T.DoubleSide, polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 2 });
  const tratto = new T.LineBasicMaterial({ color: BLU, transparent: true, opacity: .95 });
  for (let k = 0; k <= N; k++) {
    for (const lista of [link, linkF]) { const g = new T.Group(); g.matrixAutoUpdate = false; lista.push(g); }
    spento.push({ value: k ? 1 : 0 });
    scene.add(link[k]); if (k) fantasma.add(linkF[k]);
  }
  for (const p of parti) {
    let m = p.mat === 'servo' ? nero : acciaio;
    if (p.mat === 'pla') { m = pla(PLA[p.link], p.axis, spento[p.link]); m.userData.link = { value: link[p.link].matrix }; }
    const pezzo = new T.Mesh(p.geo, m);
    pezzo.castShadow = pezzo.receiveShadow = true; pezzo.userData.link = p.link;
    link[p.link].add(pezzo);
    if (p.link && p.mat !== 'vite') {           // il fantasma scrive la profondita': restano solo le linee non nascoste
      const f = new T.Mesh(p.geo, fondo); f.renderOrder = 4; linkF[p.link].add(f);
    }
  }
  fantasma.visible = false;
  scene.add(fantasma);
  // Gli spigoli costano qualche decina di ms per pezzo: dopo il primo disegno, uno per volta
  const daFare = parti.filter(p => p.link && p.mat !== 'vite');
  function prossimo() {
    const p = daFare.shift();
    if (!p) return;
    const l = new T.LineSegments(spigoli(p.geo), tratto); l.renderOrder = 5; linkF[p.link].add(l);
    rifai();
    setTimeout(prossimo, 8);
  }

  // Stessa DH standard di lib/arm_core
  function catena(deg) {
    const M = new T.Matrix4(), out = [M.clone()];
    config.joints.forEach((p, i) => {
      const th = deg[i] * p.scale * Math.PI / 180 - p.theta0, ct = Math.cos(th), st = Math.sin(th), ca = Math.cos(p.alpha), sa = Math.sin(p.alpha);
      M.multiply(new T.Matrix4().set(ct, -st * ca, st * sa, p.a * ct, st, ct * ca, -ct * sa, p.a * st, 0, sa, ca, p.d, 0, 0, 0, 1));
      out.push(M.clone());
    });
    return out;
  }
  const origine = m => new T.Vector3().setFromMatrixPosition(m);
  let posa = config.joints.map(j => j.rest), arrivo = [...posa], stato = null, F = catena(posa), primo = true;
  function piega(gruppi, mm) { mm.forEach((m, k) => { gruppi[k].matrix.copy(m); gruppi[k].matrixWorldNeedsUpdate = true; }); }
  piega(link, F);

  // ---------- Asse ottico della camera: x dell'ultimo frame (ipotesi del firmware, finche' la camera non e' montata) ----------
  const raggio = new T.Line(new T.BufferGeometry(), new T.LineDashedMaterial({ color: 0xc4261b, dashSize: 9, gapSize: 6 }));
  raggio.renderOrder = 6; scene.add(raggio);
  const mira = linea([[-9, 0, 0], [9, 0, 0], [0, -9, 0], [0, 9, 0]], new T.LineBasicMaterial({ color: 0xc4261b })); mira.renderOrder = 6; scene.add(mira);
  const caster = new T.Raycaster();
  let conAsse = true;
  function aggiornaRaggio() {
    raggio.visible = conAsse; mira.visible = false;
    if (!conAsse) return;
    const da = origine(F[N]), dir = new T.Vector3().setFromMatrixColumn(F[N], 0);
    caster.set(da, dir); caster.far = 2000;
    const colpo = caster.intersectObjects([banco, ...zone], false)[0], fine = colpo ? colpo.point : da.clone().addScaledVector(dir, 420);
    raggio.geometry.setFromPoints([da, fine]); raggio.computeLineDistances();
    if (colpo) {
      mira.visible = true; mira.position.copy(colpo.point).addScaledVector(colpo.face.normal, .6);
      mira.quaternion.setFromUnitVectors(new T.Vector3(0, 0, 1), colpo.face.normal);
    }
  }

  // ---------- Goniometro del giunto scelto ----------
  const anello = new T.Group(); anello.matrixAutoUpdate = false; anello.visible = false; scene.add(anello);
  const davanti = new T.LineBasicMaterial({ color: BLU, transparent: true, opacity: .95 }), dietro = new T.LineBasicMaterial({ color: BLU, transparent: true, opacity: .28, depthTest: false });
  const maniglia = document.createElement('button'), quota = document.createElement('span');
  maniglia.className = 'maniglia'; maniglia.tabIndex = -1; maniglia.setAttribute('aria-hidden', 'true'); quota.className = 'quota blu';
  maniglia.hidden = quota.hidden = true; sopra.append(quota, maniglia);
  let scelto = null, ago = null, freccia = null;
  const theta = (i, deg) => deg * config.joints[i].scale * Math.PI / 180 - config.joints[i].theta0;
  const suAnello = (i, deg, r = ANELLI[i].r) => new T.Vector3(Math.cos(theta(i, deg)) * r, Math.sin(theta(i, deg)) * r, ANELLI[i].z ?? suolo + 1);
  function costruisciAnello() {
    for (const c of [...anello.children]) { c.geometry.dispose(); anello.remove(c); }
    anello.visible = scelto !== null;
    if (scelto === null) return;
    const i = scelto, j = config.joints[i], r = ANELLI[i].r, p = [];
    for (let a = j.min; a < j.max; a += 2) p.push(suAnello(i, a), suAnello(i, Math.min(a + 2, j.max)));
    for (let a = Math.ceil(j.min / 5) * 5; a <= j.max; a += 5) p.push(suAnello(i, a), suAnello(i, a, r - (a % 45 === 0 ? 12 : a % 15 === 0 ? 8 : 4)));
    for (const m of [dietro, davanti]) { const l = linea(p, m); l.renderOrder = 7; anello.add(l); }
    const pieno = (c, rr) => { const m = new T.Mesh(new T.BufferGeometry(), new T.MeshBasicMaterial({ color: c, side: T.DoubleSide, transparent: true, opacity: rr, depthTest: false })); m.renderOrder = 8; anello.add(m); return m; };
    freccia = pieno(BLU, .22); ago = pieno(i > 2 ? 0xc02a1c : BLU, 1);
  }
  function aggiornaAnello() {
    maniglia.hidden = quota.hidden = scelto === null || !stato;
    if (scelto === null) return;
    const i = scelto, r = ANELLI[i].r, a = posa[i], b = arrivo[i], q = [];
    anello.matrix.copy(F[i]); anello.matrixWorldNeedsUpdate = true;
    ago.geometry.setFromPoints([suAnello(i, a, r), suAnello(i, a - 4, r - 17), suAnello(i, a + 4, r - 17)]);
    const n = Math.ceil(Math.abs(b - a) / 3), c = new T.Vector3(0, 0, ANELLI[i].z ?? suolo + 1);
    for (let k = 0; k < n; k++) q.push(c, suAnello(i, a + (b - a) * k / n), suAnello(i, a + (b - a) * (k + 1) / n));
    freccia.geometry.dispose(); freccia.geometry = new T.BufferGeometry().setFromPoints(q); freccia.visible = q.length > 0;
    maniglia.hidden = !stato.comanda;
    quota.textContent = `J${i} ${o.nomi[i]}  ${arrivo[i].toFixed(1).replace('.', ',')}°`;
  }
  const mondoAnello = r => suAnello(scelto, arrivo[scelto], ANELLI[scelto].r + r).applyMatrix4(F[scelto]);

  // ---------- Punto scelto ----------
  const aste = new T.Group(), penna = new T.LineBasicMaterial({ color: BLU }); aste.visible = false; scene.add(aste);
  const manXY = document.createElement('button'), manZ = document.createElement('button'), scelta = document.createElement('div');
  manXY.className = 'maniglia'; manZ.className = 'maniglia su'; manXY.title = 'Trascina in piano'; manZ.title = 'Trascina in altezza';
  for (const m of [manXY, manZ]) { m.tabIndex = -1; m.setAttribute('aria-hidden', 'true'); }
  scelta.className = 'scelta';
  scelta.innerHTML = '<p><span></span><button aria-label="Togli il punto">Togli</button></p><div class="riga"><button class="tasto" data-moto disabled>Vai qui</button><button class="tasto" data-moto disabled>Guarda qui</button></div>';
  const [bTogli, bVai, bGuarda] = scelta.querySelectorAll('button');
  bTogli.onclick = () => o.toglie(); bVai.onclick = () => o.manda('ik'); bGuarda.onclick = () => o.manda('lookat');
  manXY.hidden = manZ.hidden = scelta.hidden = true; sopra.append(manXY, manZ, scelta);
  let punto = null, aperta = false;             // aperta: il riquadro con i due tasti, solo se il punto nasce qui
  function disegnaPunto() {
    for (const c of [...aste.children]) { c.geometry.dispose(); aste.remove(c); }
    aste.visible = !!punto; manXY.hidden = manZ.hidden = !punto; scelta.hidden = !punto || !aperta;
    if (!punto) return;
    const { x, y, z } = punto, s = suolo + .4, c = [];
    for (let k = 0; k < 40; k++) for (const h of [k, k + 1]) c.push([x + 14 * Math.cos(h * Math.PI / 20), y + 14 * Math.sin(h * Math.PI / 20), s]);
    const l = linea([[x, y, s], [x, y, z], [x, 0, s], [x, y, s], [0, y, s], [x, y, s], [x - 22, y, z], [x + 22, y, z], [x, y - 22, z], [x, y + 22, z], [x, y, z], [x, y, z + 40], ...c], penna);
    l.renderOrder = 6; aste.add(l);
    scelta.querySelector('span').textContent = [x, y, z].map(v => String(Math.round(v)).replace('-', '−')).join('  ') + ' mm';
  }

  // ---------- Scritte agganciate alla scena ----------
  const punta = document.createElement('span'); punta.className = 'quota'; sopra.append(punta);
  const quote = config.joints.map(() => { const e = document.createElement('span'); e.className = 'quota blu'; e.hidden = true; sopra.append(e); return e; });
  const svg = document.createElementNS('http://www.w3.org/2000/svg', 'svg'); sopra.prepend(svg);
  ancora(punta, () => origine(F[N]), 0, -70, INK);
  ancora(quota, () => mondoAnello(0), 26, -14);
  ancora(maniglia, () => mondoAnello(0), 0, 0);
  ancora(manXY, () => punto, 0, 0);
  ancora(manZ, () => punto && new T.Vector3(punto.x, punto.y, punto.z + 40), 0, 0);
  ancora(scelta, () => punto, 34, 26);
  quote.forEach((e, i) => ancora(e, () => origine(F[[0, 1, 2, 4, 5][i]]), [150, 170, 120, 60, -10][i], [30, 0, -40, -96, 70][i], BLU));
  function scrivi() {
    const w = tela.clientWidth, h = tela.clientHeight, fili = [], base = origine(F[1]).project(camera);
    base.x = (base.x + 1) / 2 * w;
    for (const { e, dove, dx, dy, filo } of agganci) {
      if (e.hidden) continue;
      const p = dove();
      if (!p) continue;
      const v = p.clone().project(camera), x = (v.x + 1) / 2 * w, y = (1 - v.y) / 2 * h;
      const fuori = x < 0 || x > w || y < 0 || y > h || v.z > 1;
      e.style.visibility = fuori ? 'hidden' : '';
      if (fuori) continue;
      let px = x + dx, py = y + dy;
      if (e === punta) px += x < base.x ? -e.offsetWidth - 34 : 34;  // dalla parte opposta al resto del braccio
      if (dx || dy) {                           // le scritte restano dentro il riquadro, le maniglie no
        const ew = e.offsetWidth, eh = e.offsetHeight;
        if (e === scelta && px + ew > w - 8) px = x - dx - ew;
        if (e === scelta && py + eh > h - 34) py = y - dy - eh;
        px = Math.max(8, Math.min(w - ew - 8, px)); py = Math.max(50, Math.min(h - eh - 8, py));
        if (filo) fili.push(`<path d="M${x} ${y}L${px < x ? px + ew : px} ${py + eh / 2}" stroke="#${filo.toString(16).padStart(6, '0')}" fill="none"/><circle cx="${x}" cy="${y}" r="2.5" fill="#${filo.toString(16).padStart(6, '0')}"/>`);
      }
      e.style.transform = `translate(${px.toFixed(1)}px,${py.toFixed(1)}px)`;
    }
    svg.innerHTML = fili.join('');
  }

  // ---------- Vista ----------
  const orbita = new T.OrbitControls(camera, tela);
  Object.assign(orbita, { enableDamping: !RIDOTTO, dampingFactor: .12, minDistance: 130, maxDistance: 2600, maxPolarAngle: Math.PI * .497, rotateSpeed: .7, zoomSpeed: .8 });
  const VISTE = { libera: [-.7, -1, .44], fronte: [0, -1, .06], lato: [-1, 0, .06], alto: [0, -.001, 1] };
  let volo = null, largo = 1;
  const lontano = () => 1040 * Math.max(1, .98 / camera.aspect);
  function vista(nome, subito) {
    const a = new T.Vector3(...VISTE[nome]).normalize().multiplyScalar(lontano()), c = new T.Vector3(0, 0, nome === 'alto' ? 0 : 92);
    if (subito || RIDOTTO) { volo = null; orbita.target.copy(c); camera.position.copy(a).add(c); orbita.update(); } else volo = { t: performance.now(), da: camera.position.clone().sub(orbita.target), a, c0: orbita.target.clone(), c };
    rifai();
  }

  // ---------- Disegno ----------
  let bersaglio, somma;
  const quad = new T.OrthographicCamera(-1, 1, 1, -1, 0, 1), passo = mat => { const s = new T.Scene(), m = new T.Mesh(new T.PlaneGeometry(2, 2), mat); m.frustumCulled = false; s.add(m); return s; };
  const vs = 'varying vec2 u; void main() { u = uv; gl_Position = vec4(position.xy, 0., 1.); }';
  const mSomma = new T.ShaderMaterial({ transparent: true, depthTest: false, depthWrite: false, uniforms: { t: { value: null } }, vertexShader: vs, blending: T.CustomBlending, blendSrc: T.ConstantAlphaFactor, blendDst: T.OneMinusConstantAlphaFactor,
    fragmentShader: 'varying vec2 u; uniform sampler2D t; void main() { gl_FragColor = min(texture2D(t, u), vec4(8.)); }' });
  const mFine = new T.ShaderMaterial({ depthTest: false, depthWrite: false, blending: T.NoBlending, uniforms: { t: { value: null } }, vertexShader: vs,
    // Curva "PBR Neutral" di Khronos: comprime solo le alte luci e non sposta le tinte. Alfa premoltiplicato.
    fragmentShader: `varying vec2 u; uniform sampler2D t;
      vec3 neutra(vec3 c) { float x = min(c.r, min(c.g, c.b)), o = x < .08 ? x - 6.25 * x * x : .04; c -= o; float p = max(c.r, max(c.g, c.b)); if (p < .76) return c;
        float d = .24, n = 1. - d * d / (p + d - .76); c *= n / p; float g = 1. - 1. / (.15 * (p - n) + 1.); return mix(c, vec3(n), g); }
      void main() { vec4 s = texture2D(t, u); float a = clamp(s.a, 0., 1.); vec3 c = neutra(max(s.rgb, 0.) / max(a, 1e-4));
        c = mix(c * 12.92, 1.055 * pow(max(c, 0.), vec3(1. / 2.4)) - .055, step(.0031308, c)); gl_FragColor = vec4(c * a, a); }` });
  const sSomma = passo(mSomma), sFine = passo(mFine);

  let n = 0, chiesto = false, prima = 0;
  const DIR = new T.Vector3(-520, -640, 900);   // luce principale: alta, da sinistra
  function luci(k) {
    const lato = new T.Vector3(DIR.y, -DIR.x, 0).normalize(), alto = new T.Vector3().crossVectors(DIR, lato).normalize();
    const r = k ? 190 * Math.sqrt(halton(k, 2)) : 0, a = 2 * Math.PI * halton(k, 3);
    chiave.position.copy(DIR).addScaledVector(lato, r * Math.cos(a)).addScaledVector(alto, r * Math.sin(a)).add(chiave.target.position);
    const s = k ? Math.sqrt(halton(k, 5) * .94) : .25, f = k ? 2 * Math.PI * halton(k, 7) : 2.2;
    cielo.position.set(s * Math.cos(f), s * Math.sin(f), Math.sqrt(1 - s * s)).multiplyScalar(1100).add(cielo.target.position);
  }
  function campione(k) {
    const w = bersaglio.width, h = bersaglio.height;
    luci(k);
    if (k) camera.setViewOffset(w, h, halton(k, 2) - .5, halton(k, 3) - .5, w, h); else camera.clearViewOffset();
    renderer.setRenderTarget(bersaglio); renderer.clear(); renderer.render(scene, camera);
    if (k) camera.clearViewOffset();
    mSomma.uniforms.t.value = bersaglio.texture; mSomma.blendAlpha = 1 / (k + 1);  // media corrente
    renderer.setRenderTarget(somma); renderer.render(sSomma, quad);
  }
  function rifai() { n = 0; if (!chiesto) { chiesto = true; requestAnimationFrame(giro); } }
  function giro(t) {
    chiesto = false;
    const dt = Math.min(.1, (t - prima) / 1000 || .016); prima = t;
    let vivo = false;
    if (volo) {
      const k = Math.min(1, (performance.now() - volo.t) / 480), e = 1 - (1 - k) ** 3, q = new T.Quaternion();
      const u = volo.da.clone().normalize(), v = volo.a.clone().normalize();
      q.setFromUnitVectors(u, v); q.slerp(new T.Quaternion(), 1 - e);
      camera.position.copy(u.applyQuaternion(q).multiplyScalar(volo.da.length() + (volo.a.length() - volo.da.length()) * e));
      orbita.target.lerpVectors(volo.c0, volo.c, e); camera.position.add(orbita.target);
      if (k === 1) volo = null;
      vivo = true;
    }
    if (orbita.update()) vivo = true;
    if (stato) {
      // Lo stato arriva a 10 Hz: si raggiunge l'ultimo valore ricevuto senza scatti, mai oltre
      const passoK = primo ? 1 : 1 - Math.exp(-dt / .07);
      let mossa = primo;
      primo = false;
      posa = posa.map((v, i) => { const d = stato.angoli[i] - v; if (d) mossa = true; return Math.abs(d) < .02 ? stato.angoli[i] : v + d * passoK; });
      if (mossa) vivo = true;
      for (let k = 1; k <= N; k++) {
        const a = stato.vecchio ? 1 : stato.accesi[k - 1] ? 0 : 1, d = a - spento[k].value;
        if (Math.abs(d) > .01) { spento[k].value += d * (RIDOTTO ? 1 : 1 - Math.exp(-dt / .12)); vivo = true; } else spento[k].value = a;
      }
    }
    if (vivo) n = 0;
    if (n === 0) {
      F = catena(posa); piega(link, F);
      const lontani = stato && arrivo.some((v, i) => Math.abs(v - posa[i]) > .4);
      fantasma.visible = !!lontani;
      if (lontani) piega(linkF, catena(arrivo));
      aggiornaRaggio(); aggiornaAnello();
      scene.updateMatrixWorld(); camera.updateMatrixWorld();
      scrivi();
    }
    // Il primo campione di una scena ferma ha le luci "medie"; dal secondo in poi si somma
    const giri = n === 0 ? 1 : 2;
    for (let i = 0; i < giri && n < CAMPIONI; i++) campione(n++);
    mFine.uniforms.t.value = somma.texture;
    renderer.setRenderTarget(null); renderer.clear(); renderer.render(sFine, quad);
    if (vivo || n < CAMPIONI) { chiesto = true; requestAnimationFrame(giro); }
  }
  function misura() {
    const w = tela.clientWidth, h = tela.clientHeight;
    if (!w || !h) return;
    renderer.setSize(w, h, false);
    const pw = tela.width, ph = tela.height;
    bersaglio?.dispose(); somma?.dispose();
    bersaglio = new T.WebGLRenderTarget(pw, ph, { type: T.HalfFloatType, samples: 4 });
    somma = new T.WebGLRenderTarget(pw, ph, { type: T.HalfFloatType, depthBuffer: false });
    const prima = lontano();
    camera.aspect = w / h; camera.updateProjectionMatrix();
    const k = lontano() / prima;                // schermo piu' stretto: ci si allontana, la vista scelta resta
    if (largo !== 1 || k !== 1) camera.position.sub(orbita.target).multiplyScalar(k).add(orbita.target);
    rifai();
  }

  // ---------- Mouse e dita ----------
  // Qui dentro niente muove il braccio, salvo trascinare la maniglia del goniometro e i due tasti del punto.
  const versoTela = e => { const r = tela.getBoundingClientRect(); caster.far = Infinity; caster.setFromCamera(new T.Vector2((e.clientX - r.left) / r.width * 2 - 1, 1 - (e.clientY - r.top) / r.height * 2), camera); return caster; };
  function sotto(e) {
    const c = versoTela(e), a = c.intersectObjects(link.slice(1), true)[0], b = c.intersectObjects([banco, ...zone], false)[0];
    return a && (!b || a.distance < b.distance) ? { giunto: a.object.userData.link - 1 } : b ? { punto: b.point } : {};
  }
  let giu = null, dita = 0;
  tela.addEventListener('pointerdown', e => { dita++; giu = dita === 1 && e.button === 0 ? { x: e.clientX, y: e.clientY, t: e.timeStamp } : null; volo = null; });
  for (const ev of ['pointerup', 'pointercancel']) window.addEventListener(ev, () => { dita = 0; });
  tela.addEventListener('pointerup', e => {
    if (!giu || Math.hypot(e.clientX - giu.x, e.clientY - giu.y) > 5 || e.timeStamp - giu.t > 500) return;
    const s = sotto(e);
    if (s.punto) o.suPunto(s.punto.toArray()); else if (s.giunto !== undefined) o.suGiunto(s.giunto);
  });
  let ultimo = 0;
  tela.addEventListener('pointermove', e => {
    if (e.buttons || e.pointerType === 'touch' || e.timeStamp - ultimo < 60) return;
    ultimo = e.timeStamp;
    const s = sotto(e);
    tela.classList.toggle('mira', !!s.punto); tela.classList.toggle('pezzo', s.giunto !== undefined);
  });
  orbita.addEventListener('change', () => { if (!chiesto) rifai(); else n = 0; });

  function presa(el, inizio, muovi) {
    let on = false, da = null;                  // da: finche' non ci si sposta di 3 px e' solo un tocco
    el.addEventListener('pointerdown', e => { if (e.button) return; e.preventDefault(); el.setPointerCapture(e.pointerId); on = inizio(e) !== false; da = e; });
    el.addEventListener('pointermove', e => { if (da && Math.hypot(e.clientX - da.clientX, e.clientY - da.clientY) > 3) da = null; if (on && !da) muovi(e); });
    for (const ev of ['pointerup', 'pointercancel', 'lostpointercapture']) el.addEventListener(ev, () => { on = false; });
  }
  // Angolo del puntatore sul piano del goniometro; null se il piano e' visto di taglio
  function angolo(e) {
    const c = versoTela(e), inv = F[scelto].clone().invert(), ray = c.ray.clone().applyMatrix4(inv), z = ANELLI[scelto].z ?? suolo + 1;
    if (Math.abs(ray.direction.z) < .12) return null;
    const k = (z - ray.origin.z) / ray.direction.z;
    return k > 0 ? Math.atan2(ray.origin.y + ray.direction.y * k, ray.origin.x + ray.direction.x * k) : null;
  }
  let scarto = 0, conta = 0, giuntoPreso = null;
  presa(maniglia, e => { const a = angolo(e); if (a === null) return false; giuntoPreso = scelto; scarto = a; conta = arrivo[scelto]; o.prende(scelto); }, e => {
    const a = scelto === giuntoPreso ? angolo(e) : null;
    if (a === null) return;
    let d = a - scarto; d = Math.atan2(Math.sin(d), Math.cos(d)); scarto = a;
    conta += d * 180 / Math.PI / config.joints[scelto].scale;
    o.trascina(scelto, conta);
  });
  const dentro = p => { const r = Math.hypot(p.x, p.y), m = 1500; if (r > m) { p.x *= m / r; p.y *= m / r; } p.z = Math.max(suolo, Math.min(1500, p.z)); return p.toArray(); };
  const inPiano = (e, z) => { const p = new T.Vector3(); return Math.abs(versoTela(e).ray.direction.z) > .03 && caster.ray.intersectPlane(new T.Plane(new T.Vector3(0, 0, 1), -z), p) ? p : null; };
  let presoIn = null;
  manXY.addEventListener('click', () => { if (punto) o.suPunto(punto.toArray()); });  // toccarlo riapre i tasti
  presa(manXY, e => { const p = inPiano(e, punto.z); if (!p) return false; presoIn = punto.clone().sub(p); }, e => { const p = inPiano(e, punto.z); if (p) o.suPunto(dentro(p.add(presoIn))); });
  const inAlto = e => {                         // punto della verticale piu' vicino al raggio del puntatore
    const { origin, direction } = versoTela(e).ray, u = new T.Vector3(0, 0, 1), w = punto.clone().sub(origin), b = direction.z, den = 1 - b * b;
    return den < .01 ? null : punto.z + (b * w.dot(direction) - w.dot(u)) / den;
  };
  presa(manZ, e => { const z = inAlto(e); if (z === null) return false; presoIn = punto.z - z; }, e => { const z = inAlto(e); if (z !== null) o.suPunto(dentro(new T.Vector3(punto.x, punto.y, z + presoIn))); });

  // ---------- Avvio ----------
  misura(); largo = 0; vista('libera', true);
  new ResizeObserver(misura).observe(tela);
  tela.addEventListener('webglcontextrestored', rifai);
  tela.classList.add('pronta');
  setTimeout(prossimo, 200);

  let firma = '';
  return {
    stato(s) {
      const nuova = JSON.stringify(s);
      if (nuova === firma) return;              // 10 stati al secondo, quasi sempre uguali: non si ridisegna
      firma = nuova;
      stato = s; arrivo = s.target;
      const P = origine(catena(s.angoli)[N]);
      punta.innerHTML = '<b></b><br>'; punta.firstChild.textContent = P.toArray().map(v => (Math.abs(v) < .05 ? 0 : v).toFixed(1).replace('.', ',').replace('-', '−')).join('  ');
      punta.append('punta, mm');
      quote.forEach((e, i) => { e.hidden = !s.quote; e.textContent = `J${i}  ${Math.round(s.angoli[i])}°`; });
      rifai();
    },
    punto(p, tasti) { punto = p && new T.Vector3(...p); aperta = !!tasti; disegnaPunto(); rifai(); },
    giunto(i) { scelto = i; costruisciAnello(); rifai(); },
    asse(si) { conAsse = si; rifai(); },
    vista,
    // Per le prove: dove sta davvero la punta del modello disegnato e quanti fotogrammi mancano
    misure: () => ({ punta: new T.Vector3().setFromMatrixPosition(link[N].matrixWorld).toArray(), fermo: !chiesto, chiamate: renderer.info.render.frame }),
  };
}
