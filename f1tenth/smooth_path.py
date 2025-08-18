#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import os
import sys
import csv
import numpy as np
import matplotlib.pyplot as plt

# --- Rutas base ---
CURRENT_DIR = os.path.dirname(os.path.abspath(__file__))
# Agregamos el directorio raíz del proyecto al sys.path para importar como paquete
PROJECT_ROOT = os.path.abspath(os.path.join(CURRENT_DIR, ".."))  # .../Global_Planner
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

# IMPORTAR como paquete (esto hace que "from .curve import Curve" funcione dentro de bspline_curve.py)
from python_motion_planning.curve_generation.bspline_curve import BSpline

INPUT_CSV  = os.path.join(CURRENT_DIR, "thetastar_path_real.csv")
OUTPUT_CSV = os.path.join(CURRENT_DIR, "thetastar_path_bspline.csv")

# -------------------- utilidades CSV --------------------
def read_xy_csv(path):
    """
    Lee (x,y) de un CSV con o sin encabezado.
    Intenta detectar columnas 'x','y' por nombre; si no, usa las 2 primeras.
    """
    xs, ys = [], []
    with open(path, "r", newline="") as f:
        sample = f.read(2048); f.seek(0)
        try:
            dialect = csv.Sniffer().sniff(sample, delimiters=",; \t")
        except Exception:
            dialect = csv.excel
        reader = csv.reader(f, dialect)

        rows = list(reader)
        if not rows:
            raise ValueError("CSV vacío.")

        # ¿Tiene encabezado?
        try:
            has_header = csv.Sniffer().has_header(sample)
        except Exception:
            has_header = False

        start = 1 if has_header else 0
        col_x = col_y = None
        if has_header:
            header = [c.strip().lower() for c in rows[0]]
            for i, name in enumerate(header):
                if name in ("x", "x_m", "px", "pos_x"): col_x = i
                if name in ("y", "y_m", "py", "pos_y"): col_y = i
        if col_x is None or col_y is None:
            col_x, col_y = 0, 1  # fallback: primeras 2 columnas

        for r in rows[start:]:
            if len(r) <= max(col_x, col_y): continue
            try:
                x = float(str(r[col_x]).strip())
                y = float(str(r[col_y]).strip())
                if np.isfinite(x) and np.isfinite(y):
                    xs.append(x); ys.append(y)
            except Exception:
                # ignora filas no numéricas
                continue

    if len(xs) < 2:
        raise ValueError("Se requieren al menos 2 puntos (x,y) válidos en el CSV.")
    return np.asarray(xs), np.asarray(ys)

def save_xy_csv(path, xs, ys, include_header=True):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        if include_header:
            w.writerow(["x","y"])
        for x, y in zip(xs, ys):
            w.writerow([f"{x:.6f}", f"{y:.6f}"])

# ----------------------- main --------------------------
def main():
    # 1) Leer waypoints originales
    x, y = read_xy_csv(INPUT_CSV)
    points = [(float(xi), float(yi)) for xi, yi in zip(x, y)]
    print(f"[INFO] Leídos {len(points)} puntos de {INPUT_CSV}")

    # 2) Configurar y ejecutar B-Spline (usa tu implementación)
    # Ajusta estos parámetros a tu gusto:
    #  - step: resolución del muestreo (más pequeño = más puntos en la curva)
    #  - k: grado de la B-spline (2=cuadrática, 3=cúbica)
    #  - param_mode: 'centripetal' suele ser el más estable
    #  - spline_mode: 'interpolation' para pasar por todos los puntos; 'approximation' para suavizar más
    bs = BSpline(step=0.01, k=3, param_mode="centripetal", spline_mode="interpolation")

    # run() devuelve lista de (x,y) muestreados; display=False para que grafiquemos nosotros
    path_xy = bs.run(points, display=False)
    rx = np.array([p[0] for p in path_xy])
    ry = np.array([p[1] for p in path_xy])
    print(f"[INFO] Generados {len(rx)} puntos suavizados con B-Spline.")

    # 3) Graficar comparación
    plt.figure(figsize=(10,7))
    plt.plot(x,  y,  "o-", lw=1, ms=3, label="Original")
    plt.plot(rx, ry, "-",  lw=2,        label=f"B-Spline (k=3, {bs.param_mode}, {bs.spline_mode})")
    plt.gca().set_aspect("equal", adjustable="box")
    plt.grid(True, ls="--", alpha=0.4)
    plt.xlabel("x [m]"); plt.ylabel("y [m]")
    plt.title("Trayectoria: original vs. B-Spline")
    plt.legend()
    plt.show()

    # 4) Guardar CSV con nuevos puntos
    save_xy_csv(OUTPUT_CSV, rx, ry)
    print(f"[OK] Guardado suavizado → {OUTPUT_CSV}")

if __name__ == "__main__":
    main()
