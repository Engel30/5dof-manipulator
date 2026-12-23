#!/usr/bin/env python3
"""Dallo STEP dell'assieme a web/braccio.bin: i modelli veri del braccio, gia' nel frame DH del proprio link.

Serve solo se cambia il CAD: il risultato e' in git. Richiede numpy e cadquery-ocp (pip install cadquery-ocp numpy).

    python3 tools/esporta_mesh.py [--tol 0.12] [--ang 0.3]

Formato (little endian): uint32 lunghezza dell'intestazione, intestazione JSON, dati. Le coordinate sono in centesimi di
mm. Per comprimere bene con gzip ogni colonna e' scritta a differenze e divisa in byte bassi e alti; gli indici sono
la distanza dal vertice piu' alto gia' usato (i vertici sono numerati nell'ordine in cui compaiono).
"""
import argparse
import itertools
import json
import struct
from pathlib import Path

import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepGProp import BRepGProp_Face
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.gp import gp_Pnt, gp_Vec
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_DocumentTool

try:
    from OCP.collections import Sequence_TDF_Label as Labels
except ImportError:
    from OCP.TDF import TDF_LabelSequence as Labels

ROOT = Path(__file__).resolve().parent.parent
STEP = ROOT.parent / "hardware/step/Robot - General Assembly (V1 - May 2020).stp"
OUT = ROOT / "web/braccio.bin"

# DH di lib/arm_core/src/ArmConfig.h (mm, gradi): a, alpha, d. I theta dell'assieme si cercano sotto.
DH = [(-17.2, -90, 56.5), (120, 0, 0), (40, 90, 0), (0, 90, 165), (38, 0, 0)]
BASE_H = 53.5  # origine DH sopra la faccia d'appoggio

# Pezzo del CAD -> link che lo porta. L'ordine conta: vince il primo nome trovato.
LINKS = [("Base (Ass", 0), ("J1 (Ass", 1), ("J2 (Bras", 2), ("J3 (Ass", 3), ("J4 & J5", 4), ("J6 (Ass", 5)]
# Asse di stampa nel CAD, per disegnare gli strati (ipotesi: la faccia piana piu' larga sul piatto)
PRINT_AXIS = {"Robot - Base": 1, "Robot - J1": 1, "Robot - J2 (Droite)": 0, "Robot - J2 (Gauche)": 0,
              "Robot - J3 (TOP)": 2, "Robot - J4 (Bras)": 2, "Robot - J4 (Fixation J6)": 0, "Robot - J6": 1}


def read_step(path):
    """Tutti i solidi dell'assieme con il percorso dei nomi, gia' al loro posto."""
    def name(label):
        n = TDataStd_Name()
        return n.Get().ToExtString() if label.FindAttribute(TDataStd_Name.GetID_s(), n) else "?"

    doc = TDocStd_Document(TCollection_ExtendedString("x"))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    reader.ReadFile(str(path))
    reader.Transfer(doc)
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    out = []

    def walk(label, loc, path):
        ref = TDF_Label()
        target = label
        if tool.IsReference_s(label):
            tool.GetReferredShape_s(label, ref)
            loc, target = loc * tool.GetLocation_s(label), ref
        parts = Labels()
        tool.GetComponents_s(target, parts)
        full = path + "/" + name(target)
        if parts.Length():
            for i in range(1, parts.Length() + 1):
                walk(parts.Value(i), loc, full)
        else:
            out.append((full, tool.GetShape_s(target).Moved(loc)))

    free = Labels()
    tool.GetFreeShapes(free)
    for i in range(1, free.Length() + 1):
        walk(free.Value(i), TopLoc_Location(), "")
    return out


def link_frames():
    """Frame DH dei link nella posa in cui e' disegnato l'assieme (CAD: Y in alto, mm)."""
    def step(a, alpha, d, t):
        c, s, ca, sa = np.cos(t), np.sin(t), np.cos(np.radians(alpha)), np.sin(np.radians(alpha))
        return np.array([[c, -s * ca, s * sa, a * c], [s, c * ca, -c * sa, a * s], [0, sa, ca, d], [0, 0, 0, 1]])

    def frames(theta):
        M = np.array([[1, 0, 0, 0], [0, 0, 1, BASE_H], [0, -1, 0, 0], [0, 0, 0, 1.0]])
        out = [M]
        for (a, al, d), t in zip(DH, theta):
            M = M @ step(a, al, d, t)
            out.append(M)
        return out

    # Punti degli assi letti dal CAD: i theta dell'assieme sono multipli di 90 gradi
    known = [(1, (0, 110, 17.4)), (2, (0, 230, 17.4)), (4, (0, 277.5, 186.5)), (5, (0, 278, 225))]
    def error(q):
        F = frames(np.array(q) * np.pi / 2)
        return sum(np.sum((F[i][:3, 3] - p) ** 2) for i, p in known), q[3]
    best = min(itertools.product(range(4), repeat=5), key=error)
    print(f"posa dell'assieme: theta/90 = {best}, scarto dal CAD {error(best)[0] ** 0.5:.1f} mm")
    return frames(np.array(best) * np.pi / 2)


def material(path):
    if " - SH " in path:
        return "vite"
    if "Servo" in path:
        return "servo"
    return "pla"


def tessellate(shape, tol, ang):
    """Vertici, normali vere delle superfici (non mediate sugli spigoli) e triangoli."""
    BRepMesh_IncrementalMesh(shape, tol, False, ang, True)
    V, N, F, base = [], [], [], 0
    e = TopExp_Explorer(shape, TopAbs_FACE)
    while e.More():
        face = TopoDS.Face(e.Current())
        loc = TopLoc_Location()
        t = BRep_Tool.Triangulation_s(face, loc)
        e.Next()
        if t is None:
            continue
        tr, surf = loc.Transformation(), BRepGProp_Face(face)  # comprende gia' l'orientamento della faccia
        tri = np.array([t.Triangle(i).Get() for i in range(1, t.NbTriangles() + 1)], int).reshape(-1, 3) - 1
        pts = np.array([(lambda p: (p.X(), p.Y(), p.Z()))(t.Node(i).Transformed(tr)) for i in range(1, t.NbNodes() + 1)])
        nor = np.zeros_like(pts)
        for i in range(t.NbNodes()):
            uv, p, n = t.UVNode(i + 1), gp_Pnt(), gp_Vec()
            surf.Normal(uv.X(), uv.Y(), p, n)
            nor[i] = n.X(), n.Y(), n.Z()
        # Il verso dei triangoli segue la normale; dove la superficie degenera (poli) si usa quella del triangolo
        flat = np.cross(pts[tri[:, 1]] - pts[tri[:, 0]], pts[tri[:, 2]] - pts[tri[:, 0]])
        flip = np.einsum("ij,ij->i", flat, nor[tri].sum(1)) < 0
        tri[flip] = tri[flip][:, [0, 2, 1]]
        flat[flip] *= -1
        size = np.linalg.norm(nor, axis=1)
        for i in np.where(size < 1e-9)[0]:
            nor[i] = flat[(tri == i).any(1)].sum(0)
        nor /= np.maximum(np.linalg.norm(nor, axis=1, keepdims=True), 1e-12)
        V.append(pts), N.append(nor), F.append(tri + base)
        base += len(pts)
    return np.concatenate(V), np.concatenate(N), np.concatenate(F)


def planes(column):
    """Differenze fra valori successivi, prima tutti i byte bassi e poi tutti gli alti."""
    delta = np.diff(column.astype(np.int64), prepend=0).astype(np.int16).view(np.uint16)
    return (delta & 255).astype(np.uint8).tobytes() + (delta >> 8).astype(np.uint8).tobytes()


def pack(v, n, f):
    q = np.concatenate([np.round(v * 100), np.round(n * 127)], axis=1).astype(int)
    assert abs(q[:, :3]).max() < 32768
    u, inverse = np.unique(q, axis=0, return_inverse=True)
    f = inverse.ravel()[f]
    f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])]
    # Numerati in ordine d'uso: gli indici diventano quasi tutti piccoli
    _, first = np.unique(f.ravel(), return_index=True)
    order = f.ravel()[np.sort(first)]
    rank = np.empty(len(u), int)
    rank[order] = np.arange(len(order))
    u, f = u[order], rank[f].ravel()
    assert len(u) < 65536
    top = np.maximum.accumulate(np.concatenate([[-1], f[:-1]]))
    code = (top + 1 - f).astype(np.uint16)
    data = b"".join(planes(u[:, k]) for k in range(3))
    data += b"".join(np.diff(u[:, k], prepend=0).astype(np.int8).tobytes() for k in range(3, 6))
    data += (code & 255).astype(np.uint8).tobytes() + (code >> 8).astype(np.uint8).tobytes()
    return data, len(u), len(f)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--tol", type=float, default=0.12, help="scostamento massimo dalla superficie, mm")
    ap.add_argument("--ang", type=float, default=0.3, help="angolo massimo fra due facce contigue, rad")
    args = ap.parse_args()
    F = link_frames()
    groups = {}
    for path, shape in read_step(STEP):
        link = next((k for key, k in LINKS if key in path), None)
        # "Body": sagoma semplificata dello stesso servo. Dadi e rondelle stanno dentro i pezzi, non si vedono.
        if link is None or path.endswith("Body") or "HEX - Nut" in path:
            continue
        leaf, mat = path.split("/")[-1], material(path)
        coarse = mat != "pla"
        v, n, f = tessellate(shape, args.tol * (2 if coarse else 1), args.ang * (2 if coarse else 1))
        inv = np.linalg.inv(F[link])
        v, n = v @ inv[:3, :3].T + inv[:3, 3], n @ inv[:3, :3].T
        axis = inv[:3, PRINT_AXIS.get(leaf, 1)].round().astype(int).tolist() if mat == "pla" else None
        key = (link, mat, leaf if mat == "pla" else "")
        g = groups.setdefault(key, dict(axis=axis, v=[], n=[], f=[], base=0))
        g["v"].append(v), g["n"].append(n), g["f"].append(f + g["base"])
        g["base"] += len(v)
    parts, blob = [], b""
    for (link, mat, leaf), g in sorted(groups.items()):
        data, nv, ni = pack(np.concatenate(g["v"]), np.concatenate(g["n"]), np.concatenate(g["f"]))
        part = dict(link=link, mat=mat, name=leaf, nv=nv, ni=ni, at=len(blob))
        if g["axis"]:
            part["axis"] = g["axis"]
        parts.append(part)
        blob += data
        print(f"  link {link}  {mat:6} {leaf:28} {nv:6} vertici {ni // 3:6} triangoli")
    head = json.dumps(dict(credit="Educative robotic cell, DIY-Robotics, CC BY 4.0, thingiverse.com/thing:4365085",
                           scale=0.01, parts=parts), separators=(",", ":")).encode()
    OUT.write_bytes(struct.pack("<I", len(head)) + head + blob)
    import gzip
    print(f"{OUT.name}: {OUT.stat().st_size / 1024:.0f} KB, gzip {len(gzip.compress(OUT.read_bytes(), 9)) / 1024:.0f} KB")


if __name__ == "__main__":
    main()
