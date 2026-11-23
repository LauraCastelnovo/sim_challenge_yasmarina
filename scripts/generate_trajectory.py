#!/usr/bin/env python3
import os
import numpy as np
from scipy.optimize import minimize
from scipy.signal import savgol_filter
from scipy.spatial import cKDTree
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection

# --- PARAMETRI FISICI E DI SICUREZZA ---
SAFE_MARGIN_M      = 2.2      # [m] Distanza minima garantita dai muri sul giro standard
FINAL_SEC_MARGIN_M = 3.4      # [m] Distanza minima garantita solo nel settore finale (Curva 19-20-21)
V_MAX              = 68.0     # [m/s] Velocità massima (~245 km/h)
V_MIN              = 14.0     # [m/s] Velocità minima nei tornanti (~50 km/h)
AY_MAX             = 13.0     # [m/s^2] Accelerazione laterale max (~1.32 g)
AX_BRAKE           = 14.0     # [m/s^2] Decelerazione max in frenata (~1.43 g)
AX_ACCEL           = 9.5      # [m/s^2] Accelerazione max in uscita di curva

CONTAINER_DIR = os.path.expanduser("~/sim_challenge/trajectory_db")
HOST_DIR      = os.path.expanduser("~/adehome/sim_challenge/trajectory_db")
BASE_DIR      = CONTAINER_DIR if os.path.exists(CONTAINER_DIR) else HOST_DIR

INNER_FILE = os.path.join(BASE_DIR, "track_lines", "inner_track_line.csv")
OUTER_FILE = os.path.join(BASE_DIR, "track_lines", "outer_track_line.csv")
REF_FILE   = os.path.join(BASE_DIR, "reference_line.csv")
OUT_FILE   = os.path.join(BASE_DIR, "reference_line_opt.csv")
PLOT_FILE  = os.path.join(BASE_DIR, "trajectory_check.png")


def load_xy(path, is_wall=False):
    data = np.loadtxt(path, delimiter=",")
    if data.ndim == 1:
        raise ValueError(f"Formato CSV non valido in {path}")
    n_rows, n_cols = data.shape
    if n_rows > n_cols:
        data = data.T
        n_rows, n_cols = data.shape

    # Se il file dei bordi ha 3 righe e la riga 0 è l'ascissa curvilinea s (da 0 a ~5300 m),
    # allora le coordinate X e Y sono nelle righe 1 e 2.
    if is_wall and n_rows >= 3:
        r0 = data[0]
        if np.all(np.diff(r0) >= -1e-3) and (r0[-1] - r0[0]) > 1000.0:
            print(f"  -> Rilevato formato [s, x, y] in {os.path.basename(path)} (lunghezza={r0[-1]:.1f} m)")
            return np.asarray(data[1], dtype=float), np.asarray(data[2], dtype=float)

    return np.asarray(data[0], dtype=float), np.asarray(data[1], dtype=float)


def compute_curvature(x, y):
    dx  = np.gradient(x)
    dy  = np.gradient(y)
    ddx = np.gradient(dx)
    ddy = np.gradient(dy)
    denom = np.power(dx**2 + dy**2, 1.5) + 1e-9
    return (dx * ddy - dy * ddx) / denom


def compute_track_corridor(x_ref, y_ref, wall_tree, wall_pts):
    n = len(x_ref)
    dx = np.gradient(x_ref)
    dy = np.gradient(y_ref)
    ds = np.hypot(dx, dy) + 1e-9

    tx, ty = dx / ds, dy / ds
    nx, ny = -ty, tx

    d_left = np.zeros(n)
    d_right = np.zeros(n)

    for i in range(n):
        p = np.array([x_ref[i], y_ref[i]])
        idxs = wall_tree.query_ball_point(p, r=35.0)
        if len(idxs) < 4:
            _, idxs = wall_tree.query(p, k=30)

        pts = wall_pts[idxs]
        rel = pts - p

        s_proj = rel[:, 0] * tx[i] + rel[:, 1] * ty[i]
        n_proj = rel[:, 0] * nx[i] + rel[:, 1] * ny[i]

        band = np.abs(s_proj) < 2.5
        if np.sum(band & (n_proj > 0)) == 0 or np.sum(band & (n_proj < 0)) == 0:
            band = np.abs(s_proj) < 5.0

        left_vals = n_proj[band & (n_proj > 0)]
        right_vals = -n_proj[band & (n_proj < 0)]

        d_left[i] = np.min(left_vals) if len(left_vals) > 0 else 4.0
        d_right[i] = np.min(right_vals) if len(right_vals) > 0 else 4.0

    return nx, ny, d_left, d_right


def enforce_wall_margin(x_ref, y_ref, nx, ny, offset, wall_tree, margin, pad_mode):
    off = offset.copy()
    for _ in range(15):
        rx = x_ref + off * nx
        ry = y_ref + off * ny
        dists, _ = wall_tree.query(np.column_stack((rx, ry)))
        viol = dists < margin
        if not np.any(viol):
            break
        scale = np.where(viol, np.clip((dists / margin) ** 2, 0.0, 0.92), 1.0)
        off *= scale
        off = savgol_filter(off, window_length=25, polyorder=2, mode=pad_mode)
    return off


def save_diagnostic_plot(x_ref, y_ref, xi_raw, yi_raw, xo_raw, yo_raw, rx, ry, vx, min_wall_dist):
    fig = plt.figure(figsize=(16, 10), dpi=150)
    gs = fig.add_gridspec(2, 2, height_ratios=[1.4, 1.0])

    # 1. Mappa completa
    ax_map = fig.add_subplot(gs[0, 0])
    ax_map.plot(xi_raw, yi_raw, color="black", linewidth=1.0, label="Bordi pista")
    ax_map.plot(xo_raw, yo_raw, color="black", linewidth=1.0)
    ax_map.plot(x_ref, y_ref, "--", color="gray", linewidth=0.8, alpha=0.7, label="Centerline")

    points = np.array([rx, ry]).T.reshape(-1, 1, 2)
    segments = np.concatenate([points[:-1], points[1:]], axis=1)
    lc = LineCollection(segments, cmap="turbo", norm=plt.Normalize(vx.min() * 3.6, vx.max() * 3.6))
    lc.set_array(vx[:-1] * 3.6)
    lc.set_linewidth(2.5)
    line = ax_map.add_collection(lc)
    cbar = fig.colorbar(line, ax=ax_map, pad=0.02)
    cbar.set_label("Velocità Target [km/h]")

    ax_map.scatter([rx[0]], [ry[0]], color="lime", edgecolor="black", s=60, zorder=5, label="Start (idx 0)")
    ax_map.set_aspect("equal", adjustable="datalim")
    ax_map.set_title(f"Mappa Racing Line (Dist. min dai muri: {min_wall_dist:.2f} m)")
    ax_map.set_xlabel("X [m]")
    ax_map.set_ylabel("Y [m]")
    ax_map.legend(loc="best", fontsize=8)
    ax_map.grid(True, alpha=0.3)

    # 2. Zoom curva più lenta
    ax_zoom = fig.add_subplot(gs[0, 1])
    idx_slow = int(np.argmin(vx))
    cx, cy = rx[idx_slow], ry[idx_slow]
    radius = 90.0

    ax_zoom.plot(xi_raw, yi_raw, color="black", linewidth=1.5, label="Inner / Outer")
    ax_zoom.plot(xo_raw, yo_raw, color="black", linewidth=1.5)
    ax_zoom.plot(x_ref, y_ref, "--", color="gray", linewidth=1.0, label="Centerline")
    ax_zoom.plot(rx, ry, color="red", linewidth=2.2, label="Racing Line Ottimizzata")
    ax_zoom.set_xlim(cx - radius, cx + radius)
    ax_zoom.set_ylim(cy - radius, cy + radius)
    ax_zoom.set_aspect("equal")
    ax_zoom.set_title(f"Zoom Curva più Lenta (idx={idx_slow}, v={vx[idx_slow]*3.6:.1f} km/h)")
    ax_zoom.set_xlabel("X [m]")
    ax_zoom.set_ylabel("Y [m]")
    ax_zoom.legend(loc="best", fontsize=8)
    ax_zoom.grid(True, alpha=0.3)

    # 3. Profilo di velocità
    ax_vel = fig.add_subplot(gs[1, :])
    ds = np.hypot(np.diff(rx, append=rx[0]), np.diff(ry, append=ry[0]))
    s_dist = np.cumsum(ds)
    ax_vel.plot(s_dist, vx * 3.6, color="royalblue", linewidth=1.8, label="Velocità Target [km/h]")
    ax_vel.axhline(16.7 * 3.6, color="gray", linestyle="--", linewidth=1.0, label="Baseline originale (60.1 km/h)")
    ax_vel.set_title("Profilo di Velocità Ottimizzato lungo il Giro")
    ax_vel.set_xlabel("Distanza percorsa [m]")
    ax_vel.set_ylabel("Velocità [km/h]")
    ax_vel.set_xlim(0, s_dist[-1])
    ax_vel.legend(loc="upper right")
    ax_vel.grid(True, alpha=0.3)

    plt.tight_layout()
    plt.savefig(PLOT_FILE)
    plt.close(fig)
    print(f"Immagine diagnostica salvata in: {PLOT_FILE}")


def main():
    print(f"Caricamento dati pista da: {BASE_DIR}")
    x_ref, y_ref   = load_xy(REF_FILE, is_wall=False)
    xi_raw, yi_raw = load_xy(INNER_FILE, is_wall=True)
    xo_raw, yo_raw = load_xy(OUTER_FILE, is_wall=True)

    n_target = len(x_ref)
    closed_dist = np.hypot(x_ref[-1] - x_ref[0], y_ref[-1] - y_ref[0])
    pad_mode = "wrap" if closed_dist < 5.0 else "interp"
    print(f"Punti reference line: {n_target} | Distanza chiusura giro: {closed_dist:.2f} m (mode={pad_mode})")

    # Margine standard 2.2 m su tutto il giro, aumentato a 3.4 m solo nel settore finale (Curva 19-20-21)
    margin_vec = np.full(n_target, SAFE_MARGIN_M)
    margin_vec[9400:] = FINAL_SEC_MARGIN_M

    wall_pts = np.vstack([
        np.column_stack((xi_raw, yi_raw)),
        np.column_stack((xo_raw, yo_raw))
    ])
    wall_tree = cKDTree(wall_pts)

    # 1. Calcolo corridoio reale
    nx, ny, d_left, d_right = compute_track_corridor(x_ref, y_ref, wall_tree, wall_pts)
    print(f"Larghezza pista rilevata -> media: {np.mean(d_left + d_right):.2f} m | min: {np.min(d_left + d_right):.2f} m")

    off_max = np.maximum(d_left - margin_vec, 0.0)
    off_min = -np.maximum(d_right - margin_vec, 0.0)

    # 2. Ottimizzazione a curvatura minima su 500 nodi
    n_opt = 500
    idx_opt = np.linspace(0, n_target - 1, n_opt, dtype=int)
    xr_o, yr_o = x_ref[idx_opt], y_ref[idx_opt]
    nx_o, ny_o = nx[idx_opt], ny[idx_opt]
    omin_o, omax_o = off_min[idx_opt], off_max[idx_opt]

    def objective(offset):
        x = xr_o + offset * nx_o
        y = yr_o + offset * ny_o
        if pad_mode == "wrap":
            dx2 = np.roll(x, -1) - 2.0 * x + np.roll(x, 1)
            dy2 = np.roll(y, -1) - 2.0 * y + np.roll(y, 1)
            do  = np.roll(offset, -1) - offset
        else:
            dx2 = x[2:] - 2.0 * x[1:-1] + x[:-2]
            dy2 = y[2:] - 2.0 * y[1:-1] + y[:-2]
            do  = offset[1:] - offset[:-1]
        return np.sum(dx2**2 + dy2**2) + 0.02 * np.sum(do**2)

    print("Ottimizzazione traiettoria a curvatura minima...")
    bounds = list(zip(omin_o, omax_o))
    offset0 = np.zeros(n_opt)
    res = minimize(objective, offset0, method="L-BFGS-B", bounds=bounds, options={"maxiter": 500})

    offset_full = np.interp(np.arange(n_target), idx_opt, res.x)
    offset_full = np.clip(offset_full, off_min, off_max)
    offset_smooth = savgol_filter(offset_full, window_length=51, polyorder=3, mode=pad_mode)
    offset_smooth = enforce_wall_margin(x_ref, y_ref, nx, ny, offset_smooth, wall_tree, margin_vec, pad_mode)

    rx = x_ref + offset_smooth * nx
    ry = y_ref + offset_smooth * ny

    # 3. Sanity check
    dists, _ = wall_tree.query(np.column_stack((rx, ry)))
    min_wall_dist = float(np.min(dists))
    print(f"Check sicurezza -> Distanza minima dai muri su tutto il giro: {min_wall_dist:.2f} m")

    # 4. Calcolo curvatura e profilo di velocità fisico
    kappa = np.abs(compute_curvature(rx, ry))
    kappa = np.maximum(savgol_filter(kappa, window_length=31, polyorder=3, mode=pad_mode), 0.0)

    v_lat = np.sqrt(AY_MAX / (kappa + 1e-6))
    vx = np.clip(v_lat, V_MIN, V_MAX)

    ds = np.hypot(np.diff(rx, append=rx[0]), np.diff(ry, append=ry[0]))

    for _ in range(3):
        for i in range(n_target - 1, -1, -1):
            i_next = (i + 1) % n_target
            v_allow = np.sqrt(vx[i_next]**2 + 2.0 * AX_BRAKE * ds[i])
            if vx[i] > v_allow:
                vx[i] = v_allow

        for i in range(n_target):
            i_next = (i + 1) % n_target
            v_allow = np.sqrt(vx[i]**2 + 2.0 * AX_ACCEL * ds[i])
            if vx[i_next] > v_allow:
                vx[i_next] = v_allow

    vx = savgol_filter(vx, window_length=21, polyorder=2, mode=pad_mode)
    vx = np.clip(vx, V_MIN, V_MAX)

    # 5. Salvataggio CSV e immagine diagnostica
    out_matrix = np.vstack([rx, ry, vx])
    np.savetxt(OUT_FILE, out_matrix, delimiter=",", fmt="%.6f")
    print(f"Fatto! Traiettoria salvata in: {OUT_FILE}")
    print(f"Velocità min: {vx.min()*3.6:.1f} km/h | Velocità max: {vx.max()*3.6:.1f} km/h | Media: {vx.mean()*3.6:.1f} km/h")

    save_diagnostic_plot(x_ref, y_ref, xi_raw, yi_raw, xo_raw, yo_raw, rx, ry, vx, min_wall_dist)


if __name__ == "__main__":
    main()