"""Da web/ a include/WebAssets.h: la pagina compressa, pronta da servire dalla flash.

Parte da sola a ogni `pio run` (extra_scripts in platformio.ini) e riscrive l'header solo se cambia qualcosa. A mano:

    python3 tools/genera_web.py        # genera e stampa le dimensioni

Solo libreria standard. L'header non e' in git: i sorgenti sono in web/.

- index.html contiene gia' stile.css e comandi.js: con la prima risposta arrivano Ferma e tutti i comandi, anche se il
  resto (vista 3D, modelli) non si carica.
- Gli altri file hanno nel nome l'hash del contenuto: il browser li tiene per sempre e li riscarica solo se cambiano.
"""
import gzip
import hashlib
from pathlib import Path

# (file, nome in rete, tipo). L'ordine conta: ognuno puo' citare i nomi di quelli prima, scritti come "/nome".
FILES = [
    ("b612-400.woff2", "b612-400.woff2", "font/woff2"),
    ("b612-700.woff2", "b612-700.woff2", "font/woff2"),
    ("vendor/three.js", "three.js", "text/javascript; charset=utf-8"),
    ("braccio.bin", "braccio.bin", "application/octet-stream"),
    ("scena.js", "scena.js", "text/javascript; charset=utf-8"),
]


def build(root):
    """Lista di dizionari: path, type, etag, immutable, data (gzip), size (originale)."""
    web, names, assets = Path(root) / "web", {}, []

    def text(name):
        out = (web / name).read_text(encoding="utf-8")
        for plain, hashed in names.items():
            out = out.replace(plain, hashed)
        return out

    def add(path, kind, raw, immutable):
        data = gzip.compress(raw, 9, mtime=0)
        assets.append(dict(path=path, type=kind, immutable=immutable, data=data, size=len(raw),
                           etag=hashlib.sha256(raw).hexdigest()[:16]))

    for source, name, kind in FILES:
        raw = text(source).encode() if source.endswith(".js") else (web / source).read_bytes()
        stem, ext = name.rsplit(".", 1)
        path = f"/{stem}.{hashlib.sha256(raw).hexdigest()[:10]}.{ext}"
        names["/" + name] = path
        add(path, kind, raw, True)
    page = text("index.html")
    for mark, name in (("/*STILE*/", "stile.css"), ("/*COMANDI*/", "comandi.js")):
        if mark not in page:
            raise SystemExit(f"index.html: manca {mark}")
        page = page.replace(mark, text(name))
    add("/", "text/html; charset=utf-8", page.encode(), False)
    return assets


def header(assets):
    out = ["#pragma once", "// Generato da tools/genera_web.py a partire da web/: non modificare a mano.",
           "#include <cstddef>", "#include <cstdint>", "",
           "struct WebAsset {", "    const char* path;", "    const char* type;",
           "    const char* etag;  // con le virgolette, come vuole HTTP",
           "    bool immutable;    // il nome contiene l'hash: non cambia mai", "    const uint8_t* data;  // gzip",
           "    size_t size;", "};", ""]
    for i, a in enumerate(assets):
        d = a["data"]
        out.append(f"constexpr uint8_t WEB_DATA_{i}[] = {{")
        out += [",".join(map(str, d[k:k + 40])) + "," for k in range(0, len(d), 40)]
        out.append("};")
    out.append("constexpr WebAsset WEB_ASSETS[] = {")
    for i, a in enumerate(assets):
        out.append(f'    {{"{a["path"]}", "{a["type"]}", "\\"{a["etag"]}\\"", {str(a["immutable"]).lower()}, '
                   f"WEB_DATA_{i}, sizeof(WEB_DATA_{i})}},")
    return "\n".join(out + ["};", ""])


def generate(root):
    assets = build(root)
    target, content = Path(root) / "include/WebAssets.h", header(assets)
    if not target.exists() or target.read_text() != content:  # riscriverlo uguale farebbe ricompilare per niente
        target.write_text(content)
    for a in assets:
        print(f"  {a['path']:28} {a['size'] / 1024:7.1f} KB -> {len(a['data']) / 1024:6.1f} KB")
    print(f"  pagina web in flash: {sum(len(a['data']) for a in assets) / 1024:.1f} KB")


if __name__ == "__main__":
    generate(Path(__file__).resolve().parent.parent)
else:
    try:
        Import("env")  # noqa: F821  (definito da PlatformIO)
    except NameError:
        pass           # importato da braccio_finto.py
    else:
        generate(env["PROJECT_DIR"])  # noqa: F821
