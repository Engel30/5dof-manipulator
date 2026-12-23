// node prova.js — controlla la geometria e confronta i montaggi
const S = require("./spazio.js"), A = require("assert");
const zero = { tipo: "staffa", x: 0, y: 0, z: 0, phi: 0 };
// Frame base: x=X, y=-Z, z=Y. Posa di riposo del firmware: (-93.9, 0, 123.0) mm dall'origine DH, 53,5 mm sopra la base
const e = S.fk(S.REST, zero).P[5]; [-9.391, 17.649, 0].forEach((v, i) => A(Math.abs(e[i] - v) < 0.01, `FK ${e}`));
A.equal(S.urto(S.fk(S.REST, S.MONTAGGIO).P, [{ n: "tutto", x: [-999, 999], y: [-999, 999], z: [-999, 999] }]), "tutto");
const stampa = (t, m) => { const r = S.analizza(m, S.OSTACOLI, 4000);
  console.log(`${t.padEnd(26)} libero ${(r.libero * 100).toFixed(0)}%  riposo: ${S.urtoVero(S.fk(S.REST, m), S.OSTACOLI) || "libero"}  non visti: ${S.BERSAGLI.filter((_, i) => !r.visti[i]).map(b => b.n).join(", ") || "nessuno"}  urti: ${JSON.stringify(r.urti)}`); return r; };
for (const y of [76, 85, 95]) for (const phi of [0, 90, 180, 270]) stampa(`parete x100 y${y} phi${phi}`, { tipo: "parete", x: 100, y, z: 0, phi });
for (const y of [60, 66, 72, 80]) stampa(`staffa x100 y${y} z10 phi90`, { tipo: "staffa", x: 100, y, z: 10, phi: 90 });
console.log("geometria ok");
