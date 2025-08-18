#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import os, sys, csv, math
import numpy as np
import matplotlib.pyplot as plt

CURR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(CURR, ".."))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from python_motion_planning.curve_generation.bspline_curve import BSpline

# -------------------- CSV utils --------------------
def read_xy_csv(path):
    xs, ys = [], []
    with open(path, "r", newline="") as f:
        sample = f.read(2048); f.seek(0)
        try: dialect = csv.Sniffer().sniff(sample, delimiters=",; \t")
        except Exception: dialect = csv.excel
        reader = csv.reader(f, dialect)
        rows = list(reader)
        if not rows: raise ValueError("CSV vacío.")
        try: has_header = csv.Sniffer().has_header(sample)
        except Exception: has_header = False
        start = 1 if has_header else 0
        col_x = col_y = None
        if has_header:
            header = [c.strip().lower() for c in rows[0]]
            for i,n in enumerate(header):
                if n in ("x","x_m","px","pos_x"): col_x = i
                if n in ("y","y_m","py","pos_y"): col_y = i
        if col_x is None or col_y is None: col_x, col_y = 0, 1
        for r in rows[start:]:
            if len(r) <= max(col_x,col_y): continue
            try:
                x = float(str(r[col_x]).strip()); y = float(str(r[col_y]).strip())
                if np.isfinite(x) and np.isfinite(y): xs.append(x); ys.append(y)
            except Exception: continue
    if len(xs) < 2: raise ValueError("Se requieren ≥2 puntos.")
    return [(float(xi), float(yi)) for xi, yi in zip(xs, ys)]

def save_xy_csv(path, pts, include_header=True):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        if include_header: w.writerow(["x","y"])
        for x,y in pts: w.writerow([f"{x:.6f}", f"{y:.6f}"])

# -------------------- Simplificación (RDP + ángulo) --------------------
def _point_seg_dist(p, a, b):
    apx, apy = p[0]-a[0], p[1]-a[1]
    abx, aby = b[0]-a[0], b[1]-a[1]
    ab2 = abx*abx + aby*aby
    if ab2 == 0.0: return math.hypot(apx, apy)
    t = max(0.0, min(1.0, (apx*abx + apy*aby)/ab2))
    cx, cy = a[0]+t*abx, a[1]+t*aby
    return math.hypot(p[0]-cx, p[1]-cy)

def _rdp(points, eps):
    if len(points) <= 2: return points[:]
    a, b = points[0], points[-1]
    idx, dmax = 0, 0.0
    for i in range(1, len(points)-1):
        d = _point_seg_dist(points[i], a, b)
        if d > dmax: idx, dmax = i, d
    if dmax > eps:
        left  = _rdp(points[:idx+1], eps)
        right = _rdp(points[idx:], eps)
        return left[:-1] + right
    return [a, b]

def _angle_change(p_prev, p_curr, p_next, eps=1e-12):
    v1 = (p_prev[0]-p_curr[0], p_prev[1]-p_curr[1])
    v2 = (p_next[0]-p_curr[0], p_next[1]-p_curr[1])
    n1 = math.hypot(*v1); n2 = math.hypot(*v2)
    if n1 < eps or n2 < eps: return 0.0
    dot = v1[0]*v2[0] + v1[1]*v2[1]
    cosang = max(-1.0, min(1.0, dot/(n1*n2)))
    return math.acos(cosang)

def _dedup(points, min_dist):
    out = [points[0]]
    for p in points[1:]:
        if math.hypot(p[0]-out[-1][0], p[1]-out[-1][1]) >= min_dist:
            out.append(p)
    return out

def simplify_path(points, eps_rdp=0.08, angle_thresh_deg=6.0, min_keep_dist=0.05):
    """Menos agresivo para conservar curvas; siempre guarda extremos."""
    if len(points) <= 2: return points[:]
    p0 = _dedup(points, min_keep_dist)
    if len(p0) <= 2: return p0
    p1 = _rdp(p0, eps_rdp)
    if len(p1) <= 2: return p1
    ang_thr = math.radians(max(0.0, angle_thresh_deg))
    out = [p1[0]]
    for i in range(1, len(p1)-1):
        if _angle_change(p1[i-1], p1[i], p1[i+1]) >= ang_thr:
            out.append(p1[i])
    out.append(p1[-1])
    return out

# -------------------- Guardarraíl SUAVE --------------------
def _closest_on_segment(px, py, ax, ay, bx, by):
    abx, aby = bx-ax, by-ay
    apx, apy = px-ax, py-ay
    ab2 = abx*abx + aby*aby
    if ab2 == 0.0: return ax, ay
    t = (apx*abx + apy*aby) / ab2
    t = max(0.0, min(1.0, t))
    return ax + t*abx, ay + t*aby

def soften_band(xs, ys, poly_x, poly_y, max_dev):
    """
    En lugar de “recortar” de golpe al borde del tubo,
    mezcla suavemente: p' = c + alpha*(p - c),   alpha = min(1, max_dev/d).
    Esto evita pliegues y quiebres.
    """
    if max_dev is None or max_dev <= 0: return xs, ys
    for i in range(len(xs)):
        best_d2 = 1e30
        best_cx = best_cy = xs[i], ys[i]
        for j in range(len(poly_x)-1):
            cx, cy = _closest_on_segment(xs[i], ys[i], poly_x[j], poly_y[j], poly_x[j+1], poly_y[j+1])
            dx, dy = xs[i]-cx, ys[i]-cy
            d2 = dx*dx + dy*dy
            if d2 < best_d2:
                best_d2, best_cx, best_cy = d2, cx, cy
        d = math.sqrt(best_d2)
        if d > max_dev:
            alpha = max_dev / (d + 1e-12)
            xs[i] = best_cx + alpha * (xs[i] - best_cx)
            ys[i] = best_cy + alpha * (ys[i] - best_cy)
    return xs, ys

# --------------------------- MAIN ---------------------------
if __name__ == "__main__":
    # === Archivos ===
    INPUT_CSV  = os.path.join(CURR, "thetastar_resampled_0.50m.csv")
    OUTPUT_CSV = os.path.join(CURR, "thetastar_0.50m_bspline.csv")

    # === Simplificación (más conservadora) ===
    EPS_RDP          = 0.12   # (0.08–0.12)  menor => más fiel
    ANGLE_THRESH_DEG = 7.0    # (6–10)
    MIN_KEEP_DIST    = 0.05

    # === B-Spline (pegado) ===
    STEP        = 0.001
    DEGREE_K    = 2                 # k=2 se pega más que k=3
    PARAM_MODE  = "centripetal"
    SPLINE_MODE = "interpolation"   # prueba 'approximation' si quieres más suavidad

    # === Guardarraíl suave (opcional) ===
    MAX_DEV_M   = 0.50              # None para desactivarlo; 0.08–0.12 suelen ir bien

    # 1) Leer denso
    pts = read_xy_csv(INPUT_CSV)
    ox, oy = zip(*pts)

    # 2) Simplificar
    key = simplify_path(pts, eps_rdp=EPS_RDP,
                        angle_thresh_deg=ANGLE_THRESH_DEG,
                        min_keep_dist=MIN_KEEP_DIST)
    print(f"[INFO] Simplificados: {len(pts)} → {len(key)} puntos")

    # 3) Spline (sin markers internos)
    bs = BSpline(step=STEP, k=DEGREE_K, param_mode=PARAM_MODE, spline_mode=SPLINE_MODE)
    smooth = bs.run(key, display=False)
    sx, sy = map(np.array, zip(*smooth))

    # 4) Guardarraíl suave (si está activo)
    if MAX_DEV_M is not None:
        sx, sy = soften_band(sx, sy, np.array(ox), np.array(oy), MAX_DEV_M)

    # 5) Guardar
    save_xy_csv(OUTPUT_CSV, list(zip(sx, sy)))
    print(f"[OK] Ruta suavizada guardada en: {OUTPUT_CSV}")

    # 6) Plot limpio
    plt.figure(figsize=(12,7))
    plt.plot(ox, oy, '-', lw=1, color='#bbbbbb', label="Original (denso)")
    plt.plot(sx, sy, '-', lw=2, color='#1f77b4',
             label=f"Spline (k={DEGREE_K}, {SPLINE_MODE}" + (f", band≤{MAX_DEV_M} m" if MAX_DEV_M else "") + ")")
    # Para ver keypoints: descomenta
    # kx, ky = zip(*key); plt.plot(kx, ky, 'o', ms=3, color='#ff7f0e', label="Keypoints")
    plt.gca().set_aspect('equal', adjustable='box')
    plt.grid(True, ls='--', alpha=0.4)
    plt.xlabel("x [m]"); plt.ylabel("y [m]")
    plt.title("Suavizado con guardarraíl suave")
    plt.legend()
    plt.show()

