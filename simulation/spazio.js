// Geometria dello spazio del braccio: usata da spazio.html e da prova.js (node).
// Assi (terna destrorsa, come three.js): X lungo la scrivania da sinistra, Y in alto dal piano, Z dal muro. Tutto in cm.
(function (root) {
  const R = Math.PI / 180;
  // DH del firmware (firmware/lib/arm_core/src/ArmConfig.h), da mm a cm
  const DH = [
    { a: -1.72, al: -90, d: 5.65, t0: 90, s: 1 }, { a: 12, al: 0, d: 0, t0: 207, s: 1.135 },
    { a: 4, al: 90, d: 0, t0: 90, s: 1 }, { a: 0, al: 90, d: 16.5, t0: 90, s: 1 }, { a: 3.8, al: 0, d: 0, t0: -7, s: 1 }];
  const REST = [90, 180, 10, 90, 90];

  // stima: true = letto dalle foto, da misurare. Gli altri sono misurati col metro
  const FISSI = [
    { n: "Monitor destro", x: [68, 123.9], y: [22.5, 52.5], z: [16, 21] },
    { n: "Light bar", x: [73, 119], y: [52.5, 56.5], z: [15, 26], stima: true },
    ...[0, 1, 2, 3].map(i => { // monitor sinistro ruotato di ~39 gradi: 4 fette allineate agli assi
      const L = 48.9, c = Math.cos(39 * R), s = Math.sin(39 * R), x1 = 64 - i * L / 4 * c, z0 = 21 + i * L / 4 * s;
      return { n: "Monitor sinistro", x: [x1 - L / 4 * c, x1], y: [22.5, 51.6], z: [z0 - 4, z0 + L / 4 * s] };
    }),
    { n: "Palo", x: [59.6, 63.6], y: [0, 55], z: [3.5, 7.5], stima: true },
    { n: "Mensola a muro bassa", x: [0, 99], y: [63, 68], z: [0, 26], stima: true },
    { n: "Mensola a muro alta", x: [64, 174], y: [98, 103], z: [0, 26], stima: true },
    { n: "Piano scrivania", x: [0, 151], y: [-3, 0], z: [0, 65] }];
  const BERSAGLI = [
    { n: "Viso, seduto dritto", p: [80, 50, 70] }, { n: "Viso, reclinato", p: [80, 38, 70] },
    { n: "Tastiera", p: [96, 4, 35] }, { n: "Scrivania a sinistra", p: [25, 0, 45] },
    { n: "Scrivania a destra", p: [135, 0, 40] }, { n: "Stanza, centro", p: [80, 20, 200] },
    { n: "Stanza, a sinistra", p: [-60, 20, 180] }, { n: "Stanza, a destra", p: [220, 20, 180] }];
  // Fissaggi a confronto, tutti con il volume sopra la mensola bassa vietato (DIVIETO). phi = verso della base; "appeso": asse in giu',
  // y = faccia inferiore della mensola alta. Pose da ricerca numerica con 2 cm di margine, una serie per verso della camera.
  // spento: dove il braccio pende senza corrente (minimo dell'energia, pesi stimati).
  const DIVIETO = { n: "Spazio vietato sopra la mensola", x: [0, 99], y: [68, 98], z: [0, 26] };
  const FISSAGGI = {
    destra: { nome: "Muro a destra (137 × 78)", m: { tipo: "parete", x: 137, y: 78, z: 0, phi: 0 }, scatola: { x: [143.5, 160.5], y: [71, 85], z: [0, 5] }, spento: [180, 24, 156, 86, 93], pose: {
        "4:3": { frontale: [109, 55, 149, 73, 33], lato: [21, 138, 152, 169, 148], scrivania: [70, 155, 179, 163, 180], insieme: [180, 180, 81, 45, 152] },
        "3:4": { frontale: [96, 58, 123, 65, 3], lato: [62, 166, 130, 129, 156], scrivania: [80, 153, 148, 155, 174], insieme: [135, 166, 42, 75, 85] } } },
    // y = faccia inferiore del rosone (33 mm sotto la mensola); "scatola" qui e' il rosone con l'elettronica
    appeso: { nome: "Appeso alla mensola alta (137)", m: { tipo: "appeso", x: 137, y: 94.7, z: 10, phi: 270 }, scatola: { x: [130.6, 143.4], y: [94.7, 98], z: [3.6, 16.4] }, spento: [74, 103, 156, 89, 91], pose: {
        "4:3": { frontale: [168, 68, 143, 168, 39], lato: [100, 96, 111, 4, 42], scrivania: [48, 51, 177, 56, 2], insieme: [76, 120, 75, 27, 9] },
        "3:4": { frontale: [170, 74, 135, 170, 34], lato: [61, 86, 116, 14, 0], scrivania: [72, 35, 177, 57, 0], insieme: [76, 124, 69, 34, 5] } } },
    prima: { nome: "Vicino alla mensola (108 × 76)", m: { tipo: "parete", x: 108, y: 76, z: 0, phi: 0 }, scatola: { x: [114.5, 131.5], y: [69, 83], z: [0, 5] }, spento: [23, 178, 98, 144, 175], pose: {
        "4:3": { frontale: [119, 180, 28, 62, 53], lato: [60, 174, 126, 130, 146], scrivania: [71, 149, 180, 163, 172], insieme: [103, 175, 131, 118, 178] },
        "3:4": { frontale: [62, 179, 122, 131, 149], lato: [88, 173, 149, 111, 176], scrivania: [98, 160, 147, 146, 179], insieme: [104, 169, 141, 124, 180] } } } };
  const SCELTO = FISSAGGI.appeso, MONTAGGIO = SCELTO.m, PARCHEGGIO = SCELTO.spento, VIDEO = SCELTO.pose["3:4"].frontale;
  const conScatola = f => [...FISSI, { n: "Scatola elettronica", ...f.scatola, stima: true }]; // 14 x 17
  const OSTACOLI = conScatola(SCELTO);
  const RAGGIO = 4.5; // ingombro attorno alla linea dei giunti: stima dagli STL (J3 e' 76 x 76 x 67 mm)
  const BASE_H = 5.35; // l'origine DH e' sull'albero del servo di base, 53,5 mm sopra la faccia d'appoggio (dallo STEP)
  const MESH = typeof module !== "undefined" ? require("./braccio-mesh.js") : root.BraccioMesh;

  const mul = (A, B) => A.map(r => [0, 1, 2, 3].map(j => r[0] * B[0][j] + r[1] * B[1][j] + r[2] * B[2][j] + r[3] * B[3][j]));
  function base(m, h = BASE_H) {
    const c = Math.cos(m.phi * R), s = Math.sin(m.phi * R);
    if (m.tipo === "appeso") return [[c, -s, 0, m.x], [0, 0, -1, m.y - h], [s, c, 0, m.z], [0, 0, 0, 1]]; // sotto una mensola, asse verso il basso
    return m.tipo === "parete"            // asse del primo giunto perpendicolare al muro
      ? [[c, -s, 0, m.x], [s, c, 0, m.y], [0, 0, 1, m.z + h], [0, 0, 0, 1]]
      : [[c, -s, 0, m.x], [0, 0, 1, m.y + h], [-s, -c, 0, m.z], [0, 0, 0, 1]]; // asse verticale, su una staffa
  }
  function fk(q, m, h) {
    let T = base(m, h); const F = [T], P = [[T[0][3], T[1][3], T[2][3]]];
    DH.forEach((j, i) => {
      const t = (q[i] * j.s - j.t0) * R, ct = Math.cos(t), st = Math.sin(t), ca = Math.cos(j.al * R), sa = Math.sin(j.al * R);
      T = mul(T, [[ct, -st * ca, st * sa, j.a * ct], [st, ct * ca, -ct * sa, j.a * st], [0, sa, ca, j.d], [0, 0, 0, 1]]);
      P.push([T[0][3], T[1][3], T[2][3]]); F.push(T);
    });
    return { P, F, dir: [T[0][0], T[1][0], T[2][0]] }; // dir: asse ottico ipotizzato (x dell'ultimo frame)
  }
  const dentro = (p, o, r) => p[0] > o.x[0] - r && p[0] < o.x[1] + r && p[1] > o.y[0] - r && p[1] < o.y[1] + r && p[2] > o.z[0] - r && p[2] < o.z[1] + r;
  const lungo = (a, b, passo, f) => { const n = Math.max(1, Math.ceil(Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]) / passo));
    for (let i = 0; i <= n; i++) { const r = f(a.map((v, k) => v + (b[k] - v) * i / n)); if (r) return r; } return null; };
  // Primo ostacolo toccato dai link mobili (null = libera). Il muro conta dal gomito in poi.
  function urto(P, ost, r = RAGGIO) {
    for (let k = 1; k < 5; k++) { const h = lungo(P[k], P[k + 1], 1.5, p => {
      if (k >= 2 && p[2] < r) return "Muro"; const o = ost.find(o => dentro(p, o, r)); return o && o.n; }); if (h) return h; }
    return null;
  }
  // Punti della superficie vera (dallo STEP) di un link, in coordinate della stanza
  function punti(f, k) { const T = f.F[k], a = MESH[k].p, o = [];
    for (let i = 0; i < a.length; i += 3) o.push([0, 1, 2].map(r => T[r][0] * a[i] + T[r][1] * a[i + 1] + T[r][2] * a[i + 2] + T[r][3])); return o; }
  // Urto con la forma vera: margine attorno a ogni punto. La base (link 0) e' fissa e non conta.
  function urtoVero(f, ost, r = 1) {
    for (let k = 5; k >= 1; k--) for (const p of punti(f, k)) { if (p[2] < r) return "Muro"; const o = ost.find(o => dentro(p, o, r)); if (o) return o.n; }
    return null; }
  function vede(f, t, ost, tolDeg = 8) {
    const c = f.P[5], v = t.map((x, i) => x - c[i]), n = Math.hypot(...v);
    if ((v[0] * f.dir[0] + v[1] * f.dir[1] + v[2] * f.dir[2]) / n < Math.cos(tolDeg * R)) return false;
    const fine = c.map((x, i) => x + v[i] * Math.max(0, 1 - 3 / n)); // si ferma 3 cm prima: il bersaglio sta sul piano
    return !lungo(c, fine, 1, p => ost.some(o => dentro(p, o, 0)));
  }
  function rng(s) { return () => { s |= 0; s = s + 0x6D2B79F5 | 0; let t = Math.imul(s ^ s >>> 15, 1 | s); t = t + Math.imul(t ^ t >>> 7, 61 | t) ^ t; return ((t ^ t >>> 14) >>> 0) / 4294967296; }; }
  function analizza(m, ost, n = 6000) {
    const r = rng(1), punti = [], urti = {}, visti = BERSAGLI.map(() => 0); let liberi = 0;
    for (let i = 0; i < n; i++) {
      const f = fk([0, 0, 0, 0, 0].map(() => r() * 180), m), h = urtoVero(f, ost);
      if (h) { urti[h] = (urti[h] || 0) + 1; continue; }
      liberi++; punti.push(f.P[5]); BERSAGLI.forEach((b, k) => { if (vede(f, b.p, ost)) visti[k]++; });
    }
    return { libero: liberi / n, urti, punti, visti: visti.map(v => v / Math.max(1, liberi)) };
  }
  const api = { DH, REST, PARCHEGGIO, VIDEO, OSTACOLI, BERSAGLI, MONTAGGIO, FISSAGGI, DIVIETO, conScatola, fk, urto, urtoVero, punti, vede, analizza };
  if (typeof module !== "undefined") module.exports = api; else root.Spazio = api;
})(typeof window !== "undefined" ? window : globalThis);
