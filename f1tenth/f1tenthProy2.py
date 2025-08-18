#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import os
import cv2
import csv
import yaml
import math
import numpy as np
import matplotlib.pyplot as plt
import sys
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from python_motion_planning.utils import Grid, SearchFactory

# ===================== utilidades existentes =====================
def load_map(yaml_path, downsample_factor=1):
    with open(yaml_path, 'r') as f:
        map_config = yaml.safe_load(f)

    img_path = map_config['image']
    map_img = cv2.imread(img_path, cv2.IMREAD_GRAYSCALE)
    resolution = map_config['resolution']
    origin = map_config['origin']

    # Binarizar: 1 = ocupado, 0 = libre
    map_bin = np.zeros_like(map_img, dtype=np.uint8)
    map_bin[map_img < int(0.45 * 255)] = 1

    # Engrosar obstáculos según el factor
    if downsample_factor > 12:
        map_bin = cv2.dilate(map_bin, np.ones((5, 5), np.uint8), iterations=2)
    elif downsample_factor >= 4:
        map_bin = cv2.dilate(map_bin, np.ones((3, 3), np.uint8), iterations=1)

    # Downsampling con interpolación adecuada
    map_bin = map_bin.astype(np.float32)
    h, w = map_bin.shape
    new_h, new_w = h // downsample_factor, w // downsample_factor
    map_bin = cv2.resize(map_bin, (new_w, new_h), interpolation=cv2.INTER_AREA)

    # Re-binarizar según nivel
    if downsample_factor > 12:
        map_bin = (map_bin > 0.10).astype(np.uint8)
    elif downsample_factor >= 4:
        map_bin = (map_bin > 0.25).astype(np.uint8)
    else:
        map_bin = (map_bin >= 0.5).astype(np.uint8)

    # Ajustar resolución
    resolution *= downsample_factor
    return map_bin, resolution, origin

def grid_from_map(map_bin):
    h, w = map_bin.shape
    env = Grid(w, h)
    obstacles = {(x, h - 1 - y) for y in range(h) for x in range(w) if map_bin[y, x] == 1}
    env.update(obstacles)
    return env

def world_to_map(x_world, y_world, resolution, origin):
    x_map = int((x_world - origin[0]) / resolution)
    y_map = int((y_world - origin[1]) / resolution)
    return (x_map, y_map)

def map_to_world(x_map, y_map, resolution, origin, image_height):
    x_world = x_map * resolution + origin[0]
    y_world = y_map * resolution + origin[1]
    return (x_world, y_world)

def save_path_as_csv(path, filename, resolution, origin, image_height):
    with open(filename, mode='w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(["x", "y"])
        for x_map, y_map in reversed(path):  # invertir para ir de start a goal
            x, y = map_to_world(x_map, y_map, resolution, origin, image_height)
            writer.writerow([x, y])

# ===================== NUEVO: resampleo + plot =====================
def resample_by_segment(points_xy, target_d):
    """
    Rellena cada segmento (Pi -> Pi+1) con puntos intermedios separados por target_d.
    - Si L <= target_d: NO inserta puntos, solo añade el extremo.
    - Si L >  target_d: inserta puntos a distancias {target_d, 2*target_d, ..., < L}.
    No propaga remanentes entre segmentos.
    """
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
                if d < L:  # estrictamente antes del final
                    t = d / L
                    out.append((x0 + t*dx, y0 + t*dy))

        out.append((x1, y1))
    return out

def save_xy_csv(filename, points_xy):
    with open(filename, mode='w', newline='') as f:
        w = csv.writer(f)
        w.writerow(["x", "y"])
        for x, y in points_xy:
            w.writerow([f"{x:.6f}", f"{y:.6f}"])

def plot_paths(original_points, resampled_points, target_d):
    """
    Grafica original vs resampleado con estilo claro:
    - Original: 'o-' azul
    - Resampleado: cruces rojas pequeñas (marcador 'x', sin línea)
    """
    ox = [p[0] for p in original_points]
    oy = [p[1] for p in original_points]
    rx = [p[0] for p in resampled_points]
    ry = [p[1] for p in resampled_points]

    plt.figure(figsize=(10, 7))
    plt.plot(ox, oy, 'o-', lw=1, ms=3, label="Original", color='#1f77b4')
    # Cruces rojas pequeñas, visibles
    plt.plot(rx, ry, linestyle='None', marker='x', markersize=5, markeredgewidth=1.5,
             color='red', label=f"Resampleado (d={target_d} m)")
    plt.gca().set_aspect('equal', adjustable='box')
    plt.grid(True, ls='--', alpha=0.4)
    plt.xlabel("x [m]"); plt.ylabel("y [m]")
    plt.title(f"Waypoints con {target_d} m de distancia (relleno por segmento)")
    plt.legend()
    plt.show()

# =============================== MAIN ===============================
if __name__ == "__main__":
    # --------- Parámetros (como en tu archivo original) -----------
    map_yaml_path    = "Oschersleben_mapa.yaml"
    downsample_factor= 5

    x_start, y_start = 0.0, 0.0
    x_goal,  y_goal  = -2.8, 0.5

    # >>> Aquí configuras la distancia objetivo y el nombre de salida <<<
    TARGET_D         = 1.0   # cambia a 1.0, 0.25, etc.
    RESAMPLED_CSV    = f"thetastar_resampled_{TARGET_D:.2f}m.csv"

    # ------------------ Planificación (igual que antes) ------------------
    map_bin, resolution, origin = load_map(map_yaml_path, downsample_factor)
    env = grid_from_map(map_bin)

    start = world_to_map(x_start, y_start, resolution, origin)
    goal  = world_to_map(x_goal,  y_goal,  resolution, origin)

    print(f"Start (map): {start}, Goal (map): {goal}")
    planner = SearchFactory()("theta_star", start=start, goal=goal, env=env)
    planner.run()
    cost, path, _ = planner.plan()

    # Guardar ruta original en mundo
    orig_csv = "thetastar_path_real.csv"
    save_path_as_csv(path, orig_csv, resolution, origin, map_bin.shape[0])
    print(f"[OK] Ruta original guardada como {orig_csv}")

    # Convertir path a coordenadas mundo (mismo orden start->goal)
    world_points = []
    for xm, ym in reversed(path):  # mismo orden que se guardó
        xw, yw = map_to_world(xm, ym, resolution, origin, map_bin.shape[0])
        world_points.append((xw, yw))

    # ------------------ Resampleo y guardado ------------------
    resampled_points = resample_by_segment(world_points, TARGET_D)
    save_xy_csv(RESAMPLED_CSV, resampled_points)
    print(f"[OK] Waypoints resampleados guardados en {RESAMPLED_CSV} (N={len(resampled_points)})")

    # ------------------ Gráfica limpia (función) ---------------
    plot_paths(world_points, resampled_points, TARGET_D)
