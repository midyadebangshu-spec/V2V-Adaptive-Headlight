"""Software render of the V2V modules from the tessellated FreeCAD assembly (numpy + Pillow only).
Input: asm.json written by dump_assembly_mesh.py (run with FreeCAD)
Usage: python render_modules.py asm.json OUTDIR [all|hero|control|pod_front|pod_back] (a few minutes per image). Colours are illustrative."""
import json, sys, math
import numpy as np
from PIL import Image

ASM = json.load(open(sys.argv[1] if len(sys.argv) > 1 else "asm.json"))
OUTDIR = sys.argv[2] if len(sys.argv) > 2 else "."

def hexc(h): return np.array([int(h[i:i+2], 16) for i in (1, 3, 5)], float) / 255

COL = {"control_tray": "#6e7d93", "control_lid": "#b4c0d3", "pod_base": "#6e7d93", "pod_shell": "#c9d3e3",
       "pod_board": "#1f6b45", "control_board": "#1f6b45", "M2_5_screw_head": "#b9bdc6",
       "_5_9_GHz_patch": "#e59a3a", "GNSS_patch": "#dccf9d", "Light_sensor": "#2e62b8"}

def color_for(name, sol, rank):
    for k, v in COL.items():
        if name.startswith(k): 
            if name == "control_board" or name == "pod_board":
                bb = sol["bb"]; thin = (bb[5] - bb[2]) < 2.0 and (bb[3] - bb[0]) > 40
                if thin: return hexc("#1f6b45")
                return hexc("#2b2e35") if rank % 4 else hexc("#8f949e")
            return hexc(v)
    return hexc("#888888")

def mesh(name, shift=(0, 0, 0)):
    V, F, C = [], [], []; off = 0
    sols = ASM[name]
    vols = sorted([s["vol"] for s in sols], reverse=True)
    for i, s in enumerate(sols):
        v = np.array(s["v"], float) + np.array(shift); f = np.array(s["f"], int) + off
        V.append(v); F.append(f); off += len(v)
        c = color_for(name, s, vols.index(s["vol"]))
        C.append(np.tile(c, (len(f), 1)))
    return np.vstack(V), np.vstack(F), np.vstack(C)

def render(items, fname, W=1800, H=1000, az=-38, el=28, ss=2, persp=0.0006, title=None, note=None, fit=1.0):
    """items: list of (name, shift, alpha)"""
    parts = [(mesh(n, s), a) for n, s, a in items]
    allv = np.vstack([p[0][0] for p in parts]); ctr = (allv.min(0) + allv.max(0)) / 2
    a, e = math.radians(az), math.radians(el)
    # camera basis (z up)
    fwd = np.array([math.cos(e) * math.sin(a), math.cos(e) * math.cos(a), -math.sin(e)]) * -1   # looking from -y side
    fwd = np.array([-math.cos(e) * math.sin(a) * -1, math.cos(e) * math.cos(a), -math.sin(e)])
    fwd /= np.linalg.norm(fwd)
    right = np.cross(fwd, [0, 0, 1]); right /= np.linalg.norm(right)
    up = np.cross(right, fwd)
    w, h = W * ss, H * ss
    def proj(v):
        p = v - ctr; x = p @ right; y = p @ up; z = p @ fwd
        k = 1.0 / (1 + persp * z)
        return x * k, y * k, z
    xs, ys, zs = zip(*[proj(p[0][0]) for p in parts])
    allx = np.concatenate(xs); ally = np.concatenate(ys)
    scale = min(w * 0.90 / (allx.max() - allx.min()), h * 0.86 / (ally.max() - ally.min())) * fit
    cx, cy = (allx.max() + allx.min()) / 2, (ally.max() + ally.min()) / 2
    zbuf = np.full((h, w), 1e9); img = np.zeros((h, w, 3))
    # background gradient
    t = np.linspace(0, 1, h)[:, None, None]
    img[:] = (hexc("#f7f9fc") * (1 - t) + hexc("#dde4ee") * t)
    light1 = np.array([-0.5, -0.6, 0.65]); light1 /= np.linalg.norm(light1)
    light2 = np.array([0.7, 0.2, 0.35]); light2 /= np.linalg.norm(light2)
    def raster(V, F, C, alpha, blend_over=None):
        x, y, z = proj(V); sx = (x - cx) * scale + w / 2; sy = h / 2 - (y - cy) * scale
        P = V[F]; n = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0]); ln = np.linalg.norm(n, axis=1) + 1e-12; n = n / ln[:, None]
        facing = n @ fwd   # <0 means facing the camera
        shade = 0.38 + 0.50 * np.clip(n @ light1, 0, 1) + 0.18 * np.clip(n @ light2, 0, 1) + 0.12 * np.clip(-facing, 0, 1)
        shade = np.clip(shade, 0, 1.15)
        order = np.argsort(-z[F].mean(1))
        for i in order:
            if alpha < 1 and facing[i] > 0: continue
            if facing[i] > 0.0 and alpha >= 1: n_i = -n[i]; sh = shade[i] * 0.6   # back face seen through open solids
            else: sh = shade[i]
            ia, ib, ic = F[i]
            x0, y0, x1, y1, x2, y2 = sx[ia], sy[ia], sx[ib], sy[ib], sx[ic], sy[ic]
            minx = max(int(math.floor(min(x0, x1, x2))), 0); maxx = min(int(math.ceil(max(x0, x1, x2))), w - 1)
            miny = max(int(math.floor(min(y0, y1, y2))), 0); maxy = min(int(math.ceil(max(y0, y1, y2))), h - 1)
            if minx > maxx or miny > maxy: continue
            den = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2)
            if abs(den) < 1e-9: continue
            gx, gy = np.meshgrid(np.arange(minx, maxx + 1) + 0.5, np.arange(miny, maxy + 1) + 0.5)
            l0 = ((y1 - y2) * (gx - x2) + (x2 - x1) * (gy - y2)) / den
            l1 = ((y2 - y0) * (gx - x2) + (x0 - x2) * (gy - y2)) / den
            l2 = 1 - l0 - l1
            m = (l0 >= -1e-6) & (l1 >= -1e-6) & (l2 >= -1e-6)
            if not m.any(): continue
            zz = l0 * z[ia] + l1 * z[ib] + l2 * z[ic]
            zb = zbuf[miny:maxy + 1, minx:maxx + 1]
            col = C[i] * sh
            if alpha >= 1:
                ok = m & (zz < zb)
                zb[ok] = zz[ok]; img[miny:maxy + 1, minx:maxx + 1][ok] = col
            else:
                ok = m & (zz < zb - 1e-6)
                reg = img[miny:maxy + 1, minx:maxx + 1]
                reg[ok] = reg[ok] * (1 - alpha) + col * alpha
    for (V, F, C), a in sorted(parts, key=lambda p: p[1] < 1):
        if a >= 1: raster(V, F, C, 1.0)
    for (V, F, C), a in parts:
        if a < 1: raster(V, F, C, a)
    out = Image.fromarray((np.clip(img, 0, 1) * 255).astype(np.uint8)).resize((W, H), Image.LANCZOS)
    if title or note:
        from PIL import ImageDraw, ImageFont
        d = ImageDraw.Draw(out)
        try: f1 = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 34); f2 = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 22)
        except Exception: f1 = f2 = ImageFont.load_default()
        if title: d.text((48, 36), title, fill=(20, 28, 48), font=f1)
        if note: d.text((48, H - 52), note, fill=(85, 96, 122), font=f2)
    out.save(f"{OUTDIR}/{fname}", optimize=True); print("saved", fname)

if __name__ == "__main__":
    which = sys.argv[3] if len(sys.argv) > 3 else "all"
    NOTE = "Rendered from the FreeCAD assembly. A design, not built. Colours illustrative; AG15 radio not modelled."
    if which in ("all", "hero"):
        render([("control_tray", (0, 0, 0), 1), ("control_lid", (0, 0, 0), 1), ("control_board", (0, 0, 0), 1),
                ("pod_base", (0, 0, 0), 1), ("pod_shell", (0, 0, 0), 0.30), ("pod_board", (0, 0, 0), 1)] +
               [(n, (0, 0, 0), 1) for n in ASM if n.startswith(("M2_5", "_5_9", "GNSS", "Light"))],
               "modules_overview.png", title="V2V Adaptive Headlight System: the two modules", note=NOTE)
    if which in ("all", "control"):
        render([("control_tray", (0, 0, 0), 1), ("control_board", (0, 0, 0), 1), ("control_lid", (0, 0, 62), 1)],
               "control_unit_exploded.png", az=-35, el=30, title="Control unit: tray, board and lid", note=NOTE)
    if which in ("all", "pod", "pod_front", "pod_back"):
        parts = [("pod_base", (0, 0, 0), 1), ("pod_board", (0, 0, 0), 1), ("pod_shell", (0, 0, 0), 0.22)] + \
                [(n, (0, 0, 0), 1) for n in ASM if n.startswith(("M2_5", "_5_9", "GNSS", "Light"))]
        if which in ("all", "pod", "pod_front"):
            render(parts, "pod_front.png", az=-30, el=22, title="Roof pod (shell shown transparent): front", note=NOTE)
        if which in ("all", "pod", "pod_back"):
            render(parts, "pod_back.png", az=150, el=22, title="Roof pod (shell shown transparent): back", note=NOTE)
