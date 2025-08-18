#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import os, sys, csv
import numpy as np
import matplotlib.pyplot as plt

# ================== CONFIG ==================
CSV_PATH      = None       # None -> usa 'thetastar_path_real.csv' o el primer .csv en esta carpeta
OUT_CSV       = "path_suave.csv"

# 1) Simplificación (Ramer–Douglas–Peucker)
TOL_SIMPLIFY  = 0.08       # [m] distancia máx. permitida a la polilínea original (0.05–0.15 típico)

# 2) Suavizado (Catmull–Rom centrípeta)
ALPHA         = 0.5        # 0.5 = centrípeta (suave y estable)
N_PER_SEG     = 18         # 12–22 típico

# 3) Guardarraíl opcional (límite duro a la polilínea original)
MAX_DEV_M     = 0.12       # p. ej. 0.10–0.20. Pon None para desactivar
# ============================================

def find_csv(script_dir):
    pref = os.path.join(script_dir, "thetastar_path_real.csv")
    if os.path.isfile(pref): return pref
    for n in sorted(os.listdir(script_dir)):
        if n.lower().endswith(".csv"):
            return os.path.join(script_dir, n)
    return None

def load_csv_xy(path):
    xs, ys = [], []
    with open(path, "r", newline="") as f:
        sample = f.read(2048); f.seek(0)
        try:
            dialect = csv.Sniffer().sniff(sample, delimiters=",; \t")
        except Exception:
            dialect = csv.excel
        reader = csv.reader(f, dialect)
        rows = list(reader)
        if not rows: raise ValueError("CSV vacío.")
        try:
            has_header = csv.Sniffer().has_header(sample)
        except Exception:
            has_header = False
        start = 1 if has_header else 0
        header = [c.strip().lower() for c in rows[0]] if has_header else []
        col_x = col_y = None
        if has_header:
            for i, name in enumerate(header):
                if name in ("x","x_m","px","pos_x"): col_x = i
                if name in ("y","y_m","py","pos_y"): col_y = i
        if col_x is None or col_y is None:
            col_x, col_y = 0, 1
        for r in rows[start:]:
            if len(r) <= max(col_x,col_y): continue
            try:
                x = float(str(r[col_x]).strip())
                y = float(str(r[col_y]).strip())
                xs.append(x); ys.append(y)
            except Exception:
                continue
    x = np.asarray(xs, dtype=float)
    y = np.asarray(ys, dtype=float)
    if x.size < 2: raise ValueError("CSV inválido: <2 puntos.")
    return x, y

# ---------- Ramer–Douglas–Peucker (RDP) ----------
def _point_line_distance(p, a, b):
    # distancia punto-segmento |AP x AB| / |AB|
    ap = p - a; ab = b - a
    ab2 = np.dot(ab, ab)
    if ab2 == 0.0: return np.linalg.norm(p - a)
    t = np.clip(np.dot(ap, ab) / ab2, 0.0, 1.0)
    proj = a + t * ab
    return np.linalg.norm(p - proj)

def rdp(points, eps):
    """Devuelve una polilínea simplificada a ≤ eps de la original."""
    if len(points) <= 2:
        return points.copy()
    # buscar punto más alejado del segmento extremo
    a, b = points[0], points[-1]
    dmax, idx = 0.0, 0
    for i in range(1, len(points)-1):
        d = _point_line_distance(points[i], a, b)
        if d > dmax:
            idx, dmax = i, d
    if dmax > eps:
        left  = rdp(points[:idx+1], eps)
        right = rdp(points[idx:], eps)
        return np.vstack([left[:-1], right])
    else:
        return np.vstack([a, b])
# --------------------------------------------------

# ------- Catmull–Rom robusta (α-centrípeta) -------
def chord_len(a, b, alpha):
    return (np.hypot(*(b - a)) ** alpha)

def safe_lerp(p, q, t, t0, t1, eps=1e-9):
    denom = (t1 - t0)
    if abs(denom) < eps:
        return q.copy()
    w0 = (t1 - t) / denom
    w1 = (t - t0) / denom
    return w0*p + w1*q

def catmull_rom(points, n_per_seg=15, alpha=0.5, eps=1e-9):
    P = np.asarray(points, dtype=float)
    n = len(P)
    if n < 2:
        return P[:,0], P[:,1]
    # Extensión en extremos
    P_ext = np.vstack([P[0], P, P[-1]])
    curve = []
    for i in range(0, n-1):
        p0, p1, p2, p3 = P_ext[i], P_ext[i+1], P_ext[i+2], P_ext[i+3]
        t0 = 0.0
        t1 = t0 + max(chord_len(p0, p1, alpha), eps)
        t2 = t1 + max(chord_len(p1, p2, alpha), eps)
        t3 = t2 + max(chord_len(p2, p3, alpha), eps)
        ts = np.linspace(t1, t2, n_per_seg, endpoint=(i == n-2))
        for t in ts:
            a1 = safe_lerp(p0, p1, t, t0, t1, eps)
            a2 = safe_lerp(p1, p2, t, t1, t2, eps)
            a3 = safe_lerp(p2, p3, t, t2, t3, eps)
            b1 = safe_lerp(a1, a2, t, t0, t2, eps)
            b2 = safe_lerp(a2, a3, t, t1, t3, eps)
            c  = safe_lerp(b1, b2, t, t1, t2, eps)
            curve.append(c)
    C = np.asarray(curve)
    return C[:,0], C[:,1]
# --------------------------------------------------

# --- Guardarraíl opcional (distancia máx. a polilínea) ---
def _closest_on_segment(px, py, ax, ay, bx, by):
    abx, aby = bx - ax, by - ay
    apx, apy = px - ax, py - ay
    ab2 = abx*abx + aby*aby
    if ab2 == 0.0:
        return ax, ay
    t = (apx*abx + apy*aby) / ab2
    t = max(0.0, min(1.0, t))
    return ax + t*abx, ay + t*aby

def clamp_to_polyline_band(xs, ys, Xo, Yo, max_dev):
    if max_dev is None: 
        return xs, ys
    for i in range(len(xs)):
        best_d2 = 1e30
        best_dx = best_dy = 0.0
        best_cx = best_cy = xs[i], ys[i]
        for j in range(len(Xo)-1):
            cx, cy = _closest_on_segment(xs[i], ys[i], Xo[j], Yo[j], Xo[j+1], Yo[j+1])
            dx, dy = xs[i]-cx, ys[i]-cy
            d2 = dx*dx + dy*dy
            if d2 < best_d2:
                best_d2, best_dx, best_dy = d2, dx, dy
                best_cx, best_cy = cx, cy
        d = np.sqrt(best_d2)
        if d > max_dev and d > 1e-12:
            xs[i] = best_cx + best_dx * (max_dev / d)
            ys[i] = best_cy + best_dy * (max_dev / d)
    return xs, ys
# --------------------------------------------------------

def save_csv(path, xs, ys):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["x","y"])
        for i in range(len(xs)):
            w.writerow([f"{xs[i]:.6f}", f"{ys[i]:.6f}"])

if __name__ == "__main__":
    script_dir = os.path.dirname(os.path.abspath(__file__))
    csv_path = CSV_PATH or find_csv(script_dir)
    if not csv_path or not os.path.isfile(csv_path):
        print("No encontré CSV. Coloca tu .csv junto a este script o edita CSV_PATH.")
        sys.exit(1)

    print(f"[INFO] Usando CSV: {csv_path}")
    x, y = load_csv_xy(csv_path)
    P = np.stack([x, y], axis=1)

    # 1) Simplificar con RDP (mantiene la trayectoria dentro de TOL_SIMPLIFY)
    P_simpl = rdp(P, TOL_SIMPLIFY)
    print(f"[INFO] RDP: {len(P)} → {len(P_simpl)} puntos (tol={TOL_SIMPLIFY} m)")

    # 2) Catmull–Rom sobre los puntos simplificados
    xs, ys = catmull_rom(P_simpl, n_per_seg=N_PER_SEG, alpha=ALPHA)

    # 3) Guardarraíl opcional
    xs, ys = clamp_to_polyline_band(xs, ys, x, y, MAX_DEV_M)

    # 4) Guardar y graficar
    out_csv = os.path.join(script_dir, OUT_CSV)
    save_csv(out_csv, xs, ys)
    print(f"[OK] Guardado suavizado → {out_csv} (N={len(xs)})")

    plt.figure(figsize=(13,6))
    plt.plot(x, y, 'o-', lw=1, ms=3, label="Original")
    plt.plot(xs, ys, '-', lw=2, label=f"RDP {TOL_SIMPLIFY} m + Catmull–Rom (α={ALPHA}, n/seg={N_PER_SEG})")
    if MAX_DEV_M is not None:
        plt.plot([], [], ' ', label=f"band ≤ {MAX_DEV_M} m")
    plt.gca().set_aspect('equal', adjustable='box')
    plt.grid(True, ls='--', alpha=0.4)
    plt.xlabel("x [m]"); plt.ylabel("y [m]")
    plt.title("Trayectoria: original vs. suavizada (RDP + Catmull–Rom)")
    plt.legend()
    plt.show()
