// Disegna il braccio vero (braccio-mesh.js) in una scena three.js con assi X da sinistra, Y in alto, Z dal muro (cm).
// Usato da spazio.html e simulazione.html
window.Braccio3D = (function () {
  const dec = (b, T) => new T(Uint8Array.from(atob(b), c => c.charCodeAt(0)).buffer);
  const COLORI = [0x4f74b8, 0x4f74b8, 0x4f74b8, 0x4f74b8, 0xc2523f, 0xc2523f];
  let geo = null;
  function gruppo(q, m, urto) {
    if (!geo) geo = BraccioMesh.map(l => { const v = dec(l.v, Int16Array), f = dec(l.f, Uint16Array), g = new THREE.BufferGeometry();
      const p = new Float32Array(f.length * 3); f.forEach((i, k) => { for (let a = 0; a < 3; a++) p[3 * k + a] = v[3 * i + a] / 20; });
      g.setAttribute("position", new THREE.BufferAttribute(p, 3)); g.computeVertexNormals();
      g.addGroup(0, l.servo * 3, 0); g.addGroup(l.servo * 3, f.length - l.servo * 3, 1); return g; });
    const f = Spazio.fk(q, m), G = new THREE.Group();
    geo.forEach((g, k) => { const mat = c => new THREE.MeshStandardMaterial({ color: c, roughness: .7, side: THREE.DoubleSide });
      const o = new THREE.Mesh(g.clone(), [mat(urto && k ? 0xd0453a : COLORI[k]), mat(0x222226)]); // clone: chi ricostruisce la scena libera le geometrie
      o.matrixAutoUpdate = false; o.matrix.set(...f.F[k].flat()); G.add(o); });
    return G;
  }
  return { gruppo };
})();
