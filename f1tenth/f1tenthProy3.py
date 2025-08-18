#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import os, sys, csv, yaml, cv2, math, numpy as np
from collections import deque

# ====== CONFIG RÁPIDA ======
SHOW_PLOT = False   # True para ver ventana; False para sólo guardar PNG y salir
# ===========================

# Importar paquete del proyecto
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from python_motion_planning.utils import Map, SearchFactory

# ---------------- Utils ----------------
def maxpool_binary(mask, s: int) -> np.ndarray:
    if s <= 1: return mask.copy()
    h, w = mask.shape
    H, W = h - (h % s), w - (w % s)
    m = mask[:H, :W]
    m = m.reshape(H // s, s, W // s, s).max(axis=(1, 3))
    return m.astype(np.uint8)

def build_occ_from_yaml(yaml_path,
                        downsample_factor=4,
                        use_otsu=False,
                        occ_thresh_yaml=0.45,
                        close_k=5, close_it=2,
                        grow_outside_iter=0,
                        debug_img_path="debug_occupancy.png"):
    with open(yaml_path, 'r') as f:
        cfg = yaml.safe_load(f)

    img_rel = cfg['image']
    img_path = img_rel if os.path.isabs(img_rel) else os.path.join(os.path.dirname(yaml_path), img_rel)
    resolution = float(cfg['resolution'])
    origin     = cfg['origin']
    negate     = int(cfg.get('negate', 0))
    occ_th     = float(cfg.get('occupied_thresh', occ_thresh_yaml))

    img = cv2.imread(img_path, cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise FileNotFoundError(f"Imagen del mapa no encontrada: {img_path}")

    imgf = img.astype(np.float32) / 255.0
    if negate == 1:
        imgf = 1.0 - imgf

    if use_otsu:
        t, _ = cv2.threshold((imgf*255).astype(np.uint8), 0, 255,
                             cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        occ_th = min(max(float(t)/255.0, 0.30), 0.60)

    # 1=ocupado, 0=libre
    rails = (imgf < occ_th).astype(np.uint8)
    ker = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (close_k, close_k))
    rails = cv2.morphologyEx(rails, cv2.MORPH_CLOSE, ker, iterations=close_it)

    # “interior libre” (quita exterior)
    free = (1 - rails).astype(np.uint8)
    ff = (free * 255).astype(np.uint8)
    ff_pad = cv2.copyMakeBorder(ff, 1,1,1,1, cv2.BORDER_CONSTANT, value=0)
    mask = np.zeros((ff_pad.shape[0]+2, ff_pad.shape[1]+2), np.uint8)
    cv2.floodFill(ff_pad, mask, (0,0), 128)
    outside = (ff_pad == 128)[1:-1,1:-1].astype(np.uint8)
    inside  = free & (1 - outside)

    if grow_outside_iter > 0:
        outside_g = cv2.dilate(outside, np.ones((3,3), np.uint8), iterations=1)
        inside    = free & (1 - outside_g)

    occ_full = (1 - inside).astype(np.uint8)
    occ = maxpool_binary(occ_full, downsample_factor)
    if downsample_factor > 1:
        occ = cv2.morphologyEx(occ, cv2.MORPH_CLOSE, np.ones((3,3),np.uint8), iterations=1)

    resolution *= downsample_factor
    cv2.imwrite(debug_img_path, (255 - occ*255).astype(np.uint8))
    print(f"[DEBUG] grid: {occ.shape[1]}x{occ.shape[0]}  occ%={occ.mean()*100:.1f}  res={resolution:.4f}  thr={occ_th:.3f}")
    return occ, resolution, origin

def map_env_from_bin(occ, inflate_cells: int = 0):
    """Convierte occ (0/1) a Map con obs_rect=1x1; puede inflar (opcional)."""
    if inflate_cells > 0:
        occ = cv2.dilate(occ, np.ones((2*inflate_cells+1, 2*inflate_cells+1), np.uint8), iterations=1)

    h, w = occ.shape
    env = Map(w, h)
    obs_rect = []
    for row in range(h):
        for col in range(w):
            if occ[row, col] == 1:
                y_cart = h - 1 - row  # origen abajo-izq (sistema del repo)
                obs_rect.append([col, y_cart, 1, 1])
    env.update(obs_rect=obs_rect)
    return env

def world_to_map(x_world, y_world, resolution, origin):
    x_map = (x_world - origin[0]) / resolution
    y_map = (y_world - origin[1]) / resolution
    return int(x_map), int(y_map)

def map_to_world(x_map, y_map, resolution, origin):
    return (x_map * resolution + origin[0], y_map * resolution + origin[1])

def is_free(occ, x, y):
    h, w = occ.shape
    if not (0 <= x < w and 0 <= y < h): return False
    return occ[h - 1 - y, x] == 0

def nearest_free_cell(occ, x, y, max_radius=200):
    h, w = occ.shape
    q, seen = deque([(x, y)]), set()
    while q and len(seen) < (2*max_radius+1)**2:
        cx, cy = q.popleft()
        if (cx, cy) in seen: continue
        seen.add((cx, cy))
        if 0 <= cx < w and 0 <= cy < h and is_free(occ, cx, cy):
            return (cx, cy)
        q.extend(((cx+1,cy),(cx-1,cy),(cx,cy+1),(cx,cy-1)))
    return None

def normalize_path(points_like):
    """Convierte la ruta del planner a lista de (x_celda_cont, y_celda_cont)."""
    out = []
    for p in points_like or []:
        try:
            if isinstance(p, (list, tuple)) and len(p) >= 2:
                x, y = float(p[0]), float(p[1])
            elif hasattr(p, "x") and hasattr(p, "y"):
                x, y = float(p.x), float(p.y)
            elif hasattr(p, "pos"):
                x, y = float(p.pos[0]), float(p.pos[1])
            else:
                continue
            if np.isfinite(x) and np.isfinite(y):
                out.append((x, y))
        except Exception:
            continue
    return out

def save_path_as_csv(path_continuous, filename, resolution, origin):
    rows = 0
    with open(filename, mode='w', newline='') as f:
        wr = csv.writer(f)
        wr.writerow(["x","y"])
        for x_c, y_c in path_continuous:
            xw, yw = map_to_world(x_c, y_c, resolution, origin)
            wr.writerow([f"{xw:.6f}", f"{yw:.6f}"])
            rows += 1
    return rows

def plot_rrt_matplotlib(occ, path_cont, start_cont, goal_cont, out_png="rrt_plot.png", show=False):
    import matplotlib
    if not show:
        matplotlib.use("Agg")  # backend sin GUI
    import matplotlib.pyplot as plt

    H, W = occ.shape
    plt.figure(figsize=(8, 8))
    plt.imshow(1 - occ, cmap="gray", origin="lower",
               extent=[0, W, 0, H], interpolation="nearest")
    if path_cont:
        xs = [p[0] for p in path_cont]
        ys = [p[1] for p in path_cont]
        plt.plot(xs, ys, linewidth=2, color="cyan", label="Ruta RRT")
    plt.scatter([start_cont[0]], [start_cont[1]], c="lime", s=40, marker="o", label="Start")
    plt.scatter([goal_cont[0]],  [goal_cont[1]],  c="red",  s=40, marker="x", label="Goal")
    plt.xlim(0, W); plt.ylim(0, H); plt.gca().set_aspect("equal", "box")
    plt.legend(loc="upper right"); plt.tight_layout()
    plt.savefig(out_png, dpi=150)
    if show:
        plt.show()
    plt.close('all')

# =============================== MAIN ===============================
if __name__ == "__main__":
    here = os.path.dirname(__file__)

    # ========= TUS PARÁMETROS =========
    map_yaml_path     = os.path.join(here, "Oschersleben_mapa.yaml")
    downsample_factor = 9
    inflate_cells     = 0

    x_start, y_start  =  0.0,  0.0
    x_goal,  y_goal   = -2.8,  0.5

    # ---- RRT parámetros ----
    MAX_DIST       = 3.0
    SAMPLE_NUM     = 200000
    GOAL_BIAS      = 0.20
    DELTA_INTERNAL = 0.2
    # -------------------------

    # ===== Salidas (rutas ABSOLUTAS en la carpeta del script) =====
    OUT_DIR        = here
    os.makedirs(OUT_DIR, exist_ok=True)
    OUT_ROUTE_CSV  = os.path.join(OUT_DIR, "rrt_path_world.csv")
    OUT_PLOT_PNG   = os.path.join(OUT_DIR, "rrt_plot.png")
    DEBUG_OCC_PNG  = os.path.join(OUT_DIR, "debug_occupancy.png")
    # ===============================================================

    # --- 1) Construcción de ocupación y entorno ---
    if not os.path.isfile(map_yaml_path):
        raise FileNotFoundError(f"No encontré el YAML del mapa: {map_yaml_path}")

    occ, resolution, origin = build_occ_from_yaml(
        map_yaml_path,
        downsample_factor=downsample_factor,
        use_otsu=False,
        occ_thresh_yaml=0.45,
        close_k=5, close_it=2,
        grow_outside_iter=1,
        debug_img_path=DEBUG_OCC_PNG
    )
    env = map_env_from_bin(occ, inflate_cells=inflate_cells)

    # --- 2) Start/Goal a celdas y ajuste si caen en obstáculo ---
    sx_i, sy_i = world_to_map(x_start, y_start, resolution, origin)
    gx_i, gy_i = world_to_map(x_goal,  y_goal,  resolution, origin)

    if not is_free(occ, sx_i, sy_i):
        snap = nearest_free_cell(occ, sx_i, sy_i)
        if snap is None: sys.exit("[ERROR] START en obstáculo y no hay libre cercana.")
        print(f"[INFO] START ajustado a {snap}"); sx_i, sy_i = snap
    if not is_free(occ, gx_i, gy_i):
        snap = nearest_free_cell(occ, gx_i, gy_i)
        if snap is None: sys.exit("[ERROR] GOAL en obstáculo y no hay libre cercana.")
        print(f"[INFO] GOAL ajustado a {snap}"); gx_i, gy_i = snap

    # El RRT trabaja en coords continuas de celda
    start_cont = (sx_i + 0.5, sy_i + 0.5)
    goal_cont  = (gx_i + 0.5, gy_i + 0.5)
    print(f"Start (cont): {start_cont}, Goal (cont): {goal_cont}")

    # --- 3) Planner RRT (NO llamamos run() para evitar hilos/ventanas) ---
    planner = SearchFactory()(
        "rrt",
        start=start_cont,
        goal=goal_cont,
        env=env,
        max_dist=MAX_DIST,
        sample_num=SAMPLE_NUM,
        goal_sample_rate=GOAL_BIAS
    )
    if hasattr(planner, "delta"):     planner.delta = DELTA_INTERNAL
    if hasattr(planner.env, "delta"): planner.env.delta = DELTA_INTERNAL

    # --- 4) Planificar ---
    cost, path_raw, _ = planner.plan()
    if not path_raw:
        sys.exit("[ERROR] RRT no encontró ruta. Ajusta MAX_DIST/SAMPLE_NUM/GOAL_BIAS o la binarización.")

    # Normalizar ruta y validar
    path = normalize_path(path_raw)
    if len(path) == 0:
        sys.exit("[ERROR] Ruta devuelta por el planner no tiene puntos válidos (x,y).")

    # --- 5) Guardar CSV (antes de graficar) ---
    rows_written = save_path_as_csv(path, OUT_ROUTE_CSV, resolution, origin)
    if not os.path.isfile(OUT_ROUTE_CSV) or rows_written == 0:
        raise RuntimeError(f"No se pudo escribir el CSV en: {OUT_ROUTE_CSV}")
    print(f"✅ Ruta RRT guardada como {OUT_ROUTE_CSV} | filas: {rows_written} | coste(celdas): {cost:.3f}")

    # --- 6) Graficar (sin bloquear, a menos que SHOW_PLOT=True) ---
    plot_rrt_matplotlib(occ, path, start_cont, goal_cont, out_png=OUT_PLOT_PNG, show=SHOW_PLOT)
    print(f"Imagen guardada: {OUT_PLOT_PNG}  |  Debug: {DEBUG_OCC_PNG}")

    # Cierra cualquier ventana residual y termina
    try:
        cv2.destroyAllWindows()
    except Exception:
        pass
    sys.exit(0)
