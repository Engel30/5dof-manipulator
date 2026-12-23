# Librerie di terzi

- `three.js`: three 0.180.0 (MIT, threejs.org), ridotta con esbuild alle parti elencate in `three-indice.js`. Si rigenera
  solo se `scena.js` ha bisogno di un'altra parte:

  ```bash
  npm install --prefix /tmp/three three@0.180.0 esbuild@0.25.0
  NODE_PATH=/tmp/three/node_modules /tmp/three/node_modules/.bin/esbuild web/vendor/three-indice.js \
    --bundle --minify --format=esm --legal-comments=inline --outfile=web/vendor/three.js
  ```

- `../b612-400.woff2`, `../b612-700.woff2`: B612 (SIL OFL 1.1, github.com/polarsys/b612), il carattere disegnato per i
  display di cabina Airbus. File "latin" di @fontsource/b612.
- `../braccio.bin`: modelli di DIY-Robotics (CC BY 4.0, thingiverse.com/thing:4365085), convertiti da
  `tools/esporta_mesh.py`.
