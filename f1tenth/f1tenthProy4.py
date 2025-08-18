#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import os, csv, math
import numpy as np
import matplotlib.pyplot as plt

HERE = os.path.dirname(__file__)
INPUT_CSV  = os.path.join(HERE, "rrt_path_world.csv")         # ← salida de tu RRT
TARGET_D   = 0.50                                             # distancia objetivo [m]
OUTPUT_CSV = os.path.join(HERE, f"rrt_resampled_{TARGET_D:.2f}m.csv")
OUTPUT_PNG = os.path.join(HERE, f"rrt_{TARGET_D:.2f}m.png")

def read_xy_csv(path):
    xs, ys = [], []
    with open(path, "r", newline="") as f:
        rows = list(csv.reader(f))
        if not rows: raise ValueError("CSV vacío.")
        # detectar encabezado simple
        has_header = False
        try:
            float(rows[0][0]); float(rows[0][1])
        except Exception:
            has_header = True
        start = 1 if has_header else 0
        for r in rows[start:]:
            if len(r) < 2: continue
            try:
                x = float(str(r[0]).strip())
                y = float(str(r[1]).strip())
                if np.isfinite(x) and np.isfinite(y):
                    xs.append(x); ys.append(y)
            except Exception:
                continue
    if len(xs) < 2: raise ValueError("Se requieren ≥2 puntos (x,y).")
    return [(x, y) for x, y in zip(xs, ys)]

def resample_by_segment(points_xy, target_d):
    if len(points_xy) < 2:
        return points_xy[:]
    out = [points_xy[0]]
    for i in range(1, len(points_xy)):
        x0, y0 = points_xy[i-1]
        x1, y1 = points_xy[i]
        dx, dy = x1 - x0, y1 - y0
        L = float(math.hypot(dx, dy))
        if target_d > 0 and L > target_d:
            n_insert = int(math.floor(L / target_d))
            for k in range(1, n_insert + 1):
                d = k * target_d
                if d < L:
                    t = d / L
                    out.append((x0 + t*dx, y0 + t*dy))
        out.append((x1, y1))
    return out

def save_xy_csv(path, pts):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["x","y"])
        for x, y in pts:
            w.writerow([f"{x:.6f}", f"{y:.6f}"])

def plot_paths(original_points, resampled_points, target_d, out_png):
    ox = [p[0] for p in original_points]
    oy = [p[1] for p in original_points]
    rx = [p[0] for p in resampled_points]
    ry = [p[1] for p in resampled_points]

    plt.figure(figsize=(10, 7))
    plt.plot(ox, oy, 'o-', lw=1, ms=3, label="Original", color='#1f77b4')
    plt.plot(rx, ry, linestyle='None', marker='x', markersize=5, markeredgewidth=1.5,
             color='red', label=f"Resampleado (d={target_d} m)")
    plt.gca().set_aspect('equal', adjustable='box')
    plt.grid(True, ls='--', alpha=0.4)
    plt.xlabel("x [m]"); plt.ylabel("y [m]")
    plt.title(f"Waypoints con {target_d:.2f} m de distancia")
    plt.legend()
    plt.tight_layout()
    plt.savefig(out_png, dpi=150)
    try: plt.show()
    except Exception: pass
    plt.close()

if __name__ == "__main__":
    pts = read_xy_csv(INPUT_CSV)
    res = resample_by_segment(pts, TARGET_D)
    save_xy_csv(OUTPUT_CSV, res)
    print(f"[OK] Guardado: {OUTPUT_CSV}  (N={len(res)})")
    plot_paths(pts, res, TARGET_D, OUTPUT_PNG)
    print(f"[OK] Figura:   {OUTPUT_PNG}")
