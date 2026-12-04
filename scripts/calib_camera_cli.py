#!/usr/bin/env python3
# Archivo: scripts/calib_camera_cli.py
# Ubicación: ~/sim_ws_qupa/Ks6_Real_Qupa/scripts/calib_camera_cli.py
# Descripción:
#   Herramienta interactiva de calibración polar 2D (360°) para la cámara omnidireccional de un Qupa físico.
#   Soporta dos modos:
#     - step (RECOMENDADO, por defecto): gira de `step_move_deg` en `step_move_deg` (ej. 20°) usando
#       velocidades en [speed_min_deg, speed_max_deg] (ej. 40..44 °/s), frena, espera `settle_s` a que
#       se asiente la vibración/latencia y captura `static_samples` frames completamente estático.
#     - continuous: gira N vueltas continuas (una velocidad por vuelta en [40..44 °/s]) grabando en vivo.
#
#   Uso rápido en el robot aprendiz (con hardware.launch.py y camera.launch.py activos):
#     python3 scripts/calib_camera_cli.py --id 48
#     python3 scripts/calib_camera_cli.py --id 48 --mode step --turns 2 --step_move_deg 20
#     python3 scripts/calib_camera_cli.py --id 48 --mode continuous --turns 3 --speed_min_deg 40 --speed_max_deg 44

import argparse
import csv
import math
import os
import signal
import sys
import threading
import time
from datetime import datetime

import numpy as np

# Configurar rutas del proyecto Ks6_Real_Qupa
_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
_PROJECT_ROOT = os.path.dirname(_THIS_DIR) if os.path.basename(_THIS_DIR) == "scripts" else _THIS_DIR
for _p in (_PROJECT_ROOT, os.path.join(_PROJECT_ROOT, "Controller"), os.path.join(_PROJECT_ROOT, "Functions")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

# ============================================================================
#                      VARIABLES CONFIGURABLES DE CALIBRACIÓN
# ============================================================================
DEFAULT_ROBOT_ID          = "qupa_48"
DEFAULT_MODE              = "step"     # "step" (estático por pasos, recomendado) o "continuous"
DEFAULT_DISTANCES_CM      = [10.0, 20.0, 30.0, 40.0, 50.0, 60.0]
DEFAULT_TURNS             = 3          # N vueltas por distancia (una velocidad por vuelta en [min, max])
DEFAULT_SPEED_MIN_DEG_S   = 40.0       # Rango angular mínimo (°/s) — evita zona muerta de motores
DEFAULT_SPEED_MAX_DEG_S   = 44.0       # Rango angular máximo (°/s)
DEFAULT_STEP_MOVE_DEG     = 20.0       # Salto angular entre paradas en modo "step" (18 paradas/vuelta)
DEFAULT_SETTLE_S          = 0.35       # Pausa tras frenar antes de capturar (elimina vibración y frames viejos)
DEFAULT_STATIC_SAMPLES    = 6          # Frames frescos capturados en reposo por cada parada
DEFAULT_STATIC_TIMEOUT_S  = 2.5        # Tiempo máximo esperando frames en una parada
DEFAULT_CMD_RATE_HZ       = 12.0       # Frecuencia de publicación /cmd_vel (>3.3 Hz watchdog)
DEFAULT_ANGLE_STEP_DEG    = 15         # Resolución angular de la tabla final (24 sectores: -180..165)
DEFAULT_HARMONIC_ORDER    = 2          # Orden de Fourier circular (2 captura excentricidad + elipticidad)
DEFAULT_ALLOWED_COLORS    = ("BLUE", "YELLOW", "RED")
MIN_SAMPLES_PER_DISTANCE  = 18
BRAKE_HOLD_S              = 0.25


def normalize_robot_id(raw_id: str) -> str:
    s = str(raw_id).strip().lstrip("/")
    if not s:
        return DEFAULT_ROBOT_ID
    if s.lower().startswith("qupa_"):
        return "qupa_" + s[5:]
    return f"qupa_{s}"


def normalize_deg_180(ang: float) -> float:
    return ((float(ang) + 180.0) % 360.0) - 180.0


def angular_diff_deg(a_new: float, a_old: float) -> float:
    return ((a_new - a_old + 180.0) % 360.0) - 180.0


def build_turn_speeds_deg_s(turns: int, v_min_deg: float, v_max_deg: float):
    """Genera N velocidades en [v_min_deg, v_max_deg] (una por vuelta)."""
    n = max(1, int(turns))
    lo = min(float(v_min_deg), float(v_max_deg))
    hi = max(float(v_min_deg), float(v_max_deg))
    if n == 1:
        return [round(0.5 * (lo + hi), 2)]
    return [round(float(v), 2) for v in np.linspace(lo, hi, n)]


def pava_non_decreasing(values):
    """Pool Adjacent Violators Algorithm (regresión isotónica no decreciente)."""
    blocks = []  # lista de [suma, conteo]
    for v in values:
        blocks.append([float(v), 1])
        while len(blocks) >= 2:
            avg_prev = blocks[-2][0] / blocks[-2][1]
            avg_curr = blocks[-1][0] / blocks[-1][1]
            if avg_prev > avg_curr:
                blocks[-2][0] += blocks[-1][0]
                blocks[-2][1] += blocks[-1][1]
                blocks.pop()
            else:
                break
    out = []
    for s, c in blocks:
        out.extend([s / c] * c)
    return out


def enforce_strictly_increasing(px_list, min_step: float = 0.05):
    """Aplica PAVA y asegura separación mínima estricta en píxeles para interpolación segura."""
    mono = pava_non_decreasing(px_list)
    for i in range(1, len(mono)):
        if mono[i] <= mono[i - 1] + min_step:
            mono[i] = mono[i - 1] + min_step
    return mono


def fit_circular_harmonic(angles_deg, px_values, order: int = 2):
    """
    Ajusta px(theta) = a0 + sum_{k=1..order} [a_k cos(k*theta) + b_k sin(k*theta)]
    usando mínimos cuadrados robustos (2 pasadas con rechazo de outliers tipo MAD).
    """
    th = np.deg2rad(np.asarray(angles_deg, dtype=float))
    y = np.asarray(px_values, dtype=float)

    def build_design(theta_rad):
        cols = [np.ones_like(theta_rad)]
        for k in range(1, order + 1):
            cols.append(np.cos(k * theta_rad))
            cols.append(np.sin(k * theta_rad))
        return np.column_stack(cols)

    A = build_design(th)
    coef, *_ = np.linalg.lstsq(A, y, rcond=None)

    pred = A @ coef
    resid = np.abs(y - pred)
    mad = float(np.median(resid))
    thresh = max(0.8, 2.5 * 1.4826 * mad)
    mask = resid <= thresh
    if int(np.sum(mask)) >= max(2 * order + 2, 10):
        coef, *_ = np.linalg.lstsq(A[mask], y[mask], rcond=None)

    def eval_fn(query_angles_deg):
        q_th = np.deg2rad(np.asarray(query_angles_deg, dtype=float))
        return build_design(q_th) @ coef

    return coef, eval_fn


def interp_1d_px_to_cm(px: float, points_px_cm) -> float:
    pts = sorted(points_px_cm, key=lambda item: item[0])
    if px <= pts[0][0]:
        p0, p1 = pts[0], pts[1]
    elif px >= pts[-1][0]:
        p0, p1 = pts[-2], pts[-1]
    else:
        p0, p1 = pts[0], pts[1]
        for i in range(len(pts) - 1):
            if pts[i][0] <= px <= pts[i + 1][0]:
                p0, p1 = pts[i], pts[i + 1]
                break
    denom = p1[0] - p0[0]
    t = ((px - p0[0]) / denom) if abs(denom) > 1e-6 else 0.0
    return p0[1] + t * (p1[1] - p0[1])


def eval_polar_table_cm(table_by_angle: dict, px: float, angle_deg: float) -> float:
    """Evalúa la tabla polar 2D exactamente igual que apprentice_entries.distance_px_to_cm."""
    angle_map = {float(k) % 360.0: v for k, v in table_by_angle.items()}
    sorted_angles = sorted(angle_map.keys())
    ang_360 = float(angle_deg) % 360.0

    a_lo = None
    a_hi = None
    for i in range(len(sorted_angles) - 1):
        if sorted_angles[i] <= ang_360 <= sorted_angles[i + 1]:
            a_lo = sorted_angles[i]
            a_hi = sorted_angles[i + 1]
            break
    if a_lo is None:
        a_lo = sorted_angles[-1]
        a_hi = sorted_angles[0] + 360.0
        ang_eval = ang_360 if ang_360 >= a_lo else (ang_360 + 360.0)
        pts_lo = angle_map[sorted_angles[-1]]
        pts_hi = angle_map[sorted_angles[0]]
    else:
        ang_eval = ang_360
        pts_lo = angle_map[a_lo]
        pts_hi = angle_map[a_hi]

    span = a_hi - a_lo
    w = ((ang_eval - a_lo) / span) if abs(span) > 1e-6 else 0.0
    d_lo = interp_1d_px_to_cm(px, pts_lo)
    d_hi = interp_1d_px_to_cm(px, pts_hi)
    return (1.0 - w) * d_lo + w * d_hi


def build_polar_table(samples_by_dist: dict, angle_step_deg: int = 15, harmonic_order: int = 2):
    """
    Construye ROBOT_CAM_CALIB_TABLES[robot_id] con claves en [-180, 180) paso `angle_step_deg`.
    Para cada distancia:
      1) Calcula mediana por sector angular (10°) para balancear el peso en los 360°.
      2) Ajusta armónicos circulares de orden `harmonic_order`.
    Para cada ángulo de la grilla:
      3) Aplica PAVA monótono creciente en px respecto a d_cm.
    """
    grid_angles = list(range(-180, 180, int(angle_step_deg)))
    sorted_dists = sorted(samples_by_dist.keys())
    if len(sorted_dists) < 2:
        raise ValueError("Se necesitan al menos 2 distancias calibradas para construir la tabla.")

    px_matrix = np.zeros((len(grid_angles), len(sorted_dists)), dtype=float)

    for j, d_cm in enumerate(sorted_dists):
        rows = samples_by_dist[d_cm]
        angs = np.array([r[0] for r in rows], dtype=float)
        pxs = np.array([r[1] for r in rows], dtype=float)

        bin_angs = []
        bin_pxs = []
        for b in range(-180, 180, 10):
            mask = (angs >= b) & (angs < b + 10)
            if np.any(mask):
                bin_angs.append(b + 5.0)
                bin_pxs.append(float(np.median(pxs[mask])))

        if len(bin_angs) >= max(2 * harmonic_order + 2, 8):
            _, eval_fn = fit_circular_harmonic(bin_angs, bin_pxs, order=harmonic_order)
        else:
            _, eval_fn = fit_circular_harmonic(angs, pxs, order=min(1, harmonic_order))

        px_matrix[:, j] = eval_fn(grid_angles)

    table = {}
    for i, ang in enumerate(grid_angles):
        px_mono = enforce_strictly_increasing(px_matrix[i, :].tolist(), min_step=0.05)
        table[int(ang)] = [(round(float(px), 2), float(d)) for px, d in zip(px_mono, sorted_dists)]

    return table


def evaluate_table(table: dict, samples_by_dist: dict):
    """Evalúa error radial y estabilidad 360° (qué tan quieto se ve el maestro fijo)."""
    per_dist_stats = []
    all_abs_err = []

    for d_cm in sorted(samples_by_dist.keys()):
        rows = samples_by_dist[d_cm]
        preds = np.array([eval_polar_table_cm(table, r[1], r[0]) for r in rows], dtype=float)
        errs = preds - d_cm
        abs_errs = np.abs(errs)
        all_abs_err.extend(abs_errs.tolist())

        per_dist_stats.append({
            "d_cm": d_cm,
            "n": len(rows),
            "mean_cm": float(np.mean(preds)),
            "std_cm": float(np.std(preds)),
            "mae_cm": float(np.mean(abs_errs)),
            "median_err_cm": float(np.median(abs_errs)),
            "p95_err_cm": float(np.percentile(abs_errs, 95)),
            "min_cm": float(np.min(preds)),
            "max_cm": float(np.max(preds)),
        })

    global_mae = float(np.mean(all_abs_err)) if all_abs_err else 0.0
    global_med = float(np.median(all_abs_err)) if all_abs_err else 0.0
    return per_dist_stats, global_mae, global_med


def format_table_python_snippet(robot_id: str, table: dict, global_med: float, global_mae: float, distances_cm, mode: str):
    lines = []
    d_min, d_max = min(distances_cm), max(distances_cm)
    lines.append(
        f"    # Mapa polar 2D calibrado para {robot_id} [modo={mode}] "
        f"({len(table)} ángulos, {d_min:.0f}..{d_max:.0f} cm) | "
        f"Error mediano = {global_med:.2f} cm | MAE = {global_mae:.2f} cm"
    )
    lines.append(f'    "{robot_id}": {{')
    for ang in sorted(table.keys()):
        pts_str = ", ".join(f"({px:.2f}, {d:.1f})" for px, d in table[ang])
        lines.append(f"        {ang:4d}: [{pts_str}],")
    lines.append("    },")
    return "\n".join(lines)


def run_calibration(args):
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Twist
    from qupa_msgs.msg import DetectionArray

    robot_id = normalize_robot_id(args.id)
    distances_cm = [float(x.strip()) for x in args.distances.split(",") if x.strip()]
    allowed_colors = {c.strip().upper() for c in args.colors.split(",") if c.strip()}
    turn_speeds_deg_s = build_turn_speeds_deg_s(args.turns, args.speed_min_deg, args.speed_max_deg)
    sign_dir = -1.0 if args.cw else 1.0
    mode = str(args.mode).strip().lower()

    rclpy.init()

    class CamCalibNode(Node):
        def __init__(self):
            super().__init__(f"calib_camera_{robot_id}")
            self.cmd_pub = self.create_publisher(Twist, f"/{robot_id}/cmd_vel", 10)
            self.det_sub = self.create_subscription(
                DetectionArray,
                f"/{robot_id}/camera/detections",
                self._det_cb,
                10,
            )
            self._lock = threading.Lock()
            self.latest_targets = []
            self.last_rx_t = 0.0
            self.rx_count = 0

            self.recording = False
            self.recorded = []  # (ang, px, area, color, t_wall, turn_idx, speed_deg_s, is_static)
            self._cur_turn_idx = 0
            self._cur_speed_deg_s = 0.0
            self._cur_is_static = 1

        def _det_cb(self, msg: DetectionArray):
            now = time.monotonic()
            targets = list(getattr(msg, "targets", []) or [])
            with self._lock:
                self.latest_targets = targets
                self.last_rx_t = now
                self.rx_count += 1
                if self.recording and targets:
                    best = self._pick_best_target(targets)
                    if best is not None:
                        ang = normalize_deg_180(float(best.angle_deg))
                        px = float(best.distance_px)
                        area = float(getattr(best, "area", 0.0))
                        color = str(getattr(best, "color", "")).strip().upper()
                        if px > 1.0:
                            self.recorded.append((
                                ang, px, area, color, now,
                                self._cur_turn_idx, self._cur_speed_deg_s, self._cur_is_static
                            ))

        def _pick_best_target(self, targets):
            candidates = []
            for t in targets:
                col = str(getattr(t, "color", "")).strip().upper()
                if "ALL" in allowed_colors or col in allowed_colors:
                    candidates.append(t)
            if not candidates:
                return None
            candidates.sort(key=lambda t: float(getattr(t, "area", 0.0)), reverse=True)
            return candidates[0]

        def get_latest_best(self):
            with self._lock:
                age = (time.monotonic() - self.last_rx_t) if self.last_rx_t > 0 else 999.0
                best = self._pick_best_target(self.latest_targets)
                return best, age, self.rx_count

        def start_recording(self, turn_idx: int, speed_deg_s: float, is_static: int):
            with self._lock:
                self._cur_turn_idx = int(turn_idx)
                self._cur_speed_deg_s = float(speed_deg_s)
                self._cur_is_static = int(is_static)
                self.recorded = []
                self.recording = True

        def stop_recording(self):
            with self._lock:
                self.recording = False
                return list(self.recorded)

        def get_recorded_snapshot(self):
            with self._lock:
                return list(self.recorded)

        def publish_spin(self, wz_rad_s: float):
            msg = Twist()
            msg.linear.x = 0.0
            msg.angular.z = float(wz_rad_s)
            self.cmd_pub.publish(msg)

        def stop_robot(self, hold_s: float = BRAKE_HOLD_S):
            t_end = time.monotonic() + hold_s
            while time.monotonic() < t_end:
                self.publish_spin(0.0)
                time.sleep(0.05)

    node = CamCalibNode()
    spin_stop = threading.Event()

    def _spin_thread():
        while not spin_stop.is_set() and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)

    th = threading.Thread(target=_spin_thread, daemon=True)
    th.start()

    def _handle_sigint(sig, frame):
        print("\n[!] Interrupción detectada: frenando robot...")
        try:
            node.stop_robot(0.3)
        except Exception:
            pass
        spin_stop.set()
        rclpy.shutdown()
        sys.exit(0)

    signal.signal(signal.SIGINT, _handle_sigint)

    def capture_static_burst(turn_idx: int, speed_deg_s: float, n_samples: int, timeout_s: float):
        """Espera a que el robot esté quieto y recolecta `n_samples` frames frescos."""
        node.stop_robot(BRAKE_HOLD_S)
        time.sleep(max(0.0, float(args.settle_s)))
        node.start_recording(turn_idx=turn_idx, speed_deg_s=speed_deg_s, is_static=1)
        t0 = time.monotonic()
        try:
            while time.monotonic() - t0 < timeout_s:
                if len(node.get_recorded_snapshot()) >= n_samples:
                    break
                time.sleep(0.03)
        finally:
            burst = node.stop_recording()
        return burst

    def rotate_by_delta_deg(delta_target_deg: float, speed_deg_s: float):
        """
        Gira aproximadamente `delta_target_deg` a `speed_deg_s`.
        Usa el cambio real de `det.angle_deg` cuando el objetivo es visible, y fallback por tiempo
        (con cota máxima de seguridad) si el objetivo se oculta momentáneamente en un ángulo muerto.
        """
        wz_rad = sign_dir * math.radians(abs(speed_deg_s))
        est_s = abs(delta_target_deg) / max(5.0, abs(speed_deg_s))
        max_s = max(est_s * 1.8, est_s + 0.6)
        dt = 1.0 / DEFAULT_CMD_RATE_HZ

        best0, age0, _ = node.get_latest_best()
        prev_ang = normalize_deg_180(float(best0.angle_deg)) if (best0 is not None and age0 < 0.8) else None
        moved_deg = 0.0
        saw_cam_motion = False

        t0 = time.monotonic()
        try:
            while True:
                elapsed = time.monotonic() - t0
                node.publish_spin(wz_rad)

                best, age, _ = node.get_latest_best()
                if best is not None and age < 0.4:
                    ang_now = normalize_deg_180(float(best.angle_deg))
                    if prev_ang is not None:
                        d_ang = angular_diff_deg(ang_now, prev_ang)
                        if 0.05 < abs(d_ang) < 60.0:
                            moved_deg += abs(d_ang)
                            saw_cam_motion = True
                    prev_ang = ang_now

                if saw_cam_motion and moved_deg >= delta_target_deg:
                    break
                if (not saw_cam_motion) and elapsed >= est_s:
                    break
                if elapsed >= max_s:
                    break

                time.sleep(dt)
        finally:
            node.stop_robot(BRAKE_HOLD_S)

    print("=" * 74)
    print(f" CALIBRACIÓN POLAR 2D DE CÁMARA — {robot_id} [MODO: {mode.upper()}]")
    print("=" * 74)
    print(f" Tópico cámara  : /{robot_id}/camera/detections")
    print(f" Tópico motores : /{robot_id}/cmd_vel")
    print(f" Distancias     : {distances_cm} cm")
    print(f" Vueltas/punto  : {len(turn_speeds_deg_s)} -> velocidades = {turn_speeds_deg_s} °/s")
    if mode == "step":
        stops_per_turn = max(1, int(round(360.0 / float(args.step_move_deg))))
        print(
            f" Paso estático  : cada {args.step_move_deg:.1f}° ({stops_per_turn} paradas/vuelta) | "
            f"settle={args.settle_s:.2f}s | {args.static_samples} frames/parada"
        )
    print(f" Colores filtro : {sorted(allowed_colors)}")
    print("-" * 74)

    print("[1/3] Esperando señal de cámara...")
    t0 = time.monotonic()
    while time.monotonic() - t0 < 8.0:
        best, age, rx = node.get_latest_best()
        if rx > 0 and age < 2.0:
            break
        time.sleep(0.1)

    best, age, rx = node.get_latest_best()
    if rx == 0:
        print(f"[ERROR] No llegaron mensajes en /{robot_id}/camera/detections.")
        print("        Verifica que camera.launch.py esté corriendo en el robot.")
        node.stop_robot(0.2)
        spin_stop.set()
        rclpy.shutdown()
        return 1

    if best is not None:
        print(
            f"[OK] Cámara activa ({rx} msgs). Objetivo visible: "
            f"color={best.color} | px={best.distance_px:.2f} | ang={best.angle_deg:.1f}°"
        )
    else:
        print(f"[OK] Cámara activa ({rx} msgs), pero ahora mismo no detecta ningún LED {sorted(allowed_colors)}.")
        print("     Asegúrate de tener los LEDs del maestro encendidos antes de iniciar cada captura.")

    print("\nConsejos:")
    print("  • Marca el centro exacto del aprendiz en la mesa para notar si deriva al girar.")
    print("  • Mide cada distancia centro-a-centro entre aprendiz y maestro.")
    print("  • Sin otros robots con LEDs encendidos dentro del campo de visión.\n")

    samples_by_dist = {}
    idx = 0
    while idx < len(distances_cm):
        d_cm = distances_cm[idx]
        print("-" * 74)
        print(f"Distancia [{idx + 1}/{len(distances_cm)}]: {d_cm:.1f} cm")

        best, age, _ = node.get_latest_best()
        if best is not None and age < 1.5:
            print(f"  Vista actual -> color={best.color} | px={best.distance_px:.2f} | ang={best.angle_deg:.1f}°")
        else:
            print("  Vista actual -> (sin detección todavía)")

        resp = input(
            f"Coloca el maestro a {d_cm:.1f} cm y presiona ENTER para iniciar "
            f"({len(turn_speeds_deg_s)} vuelta(s), modo={mode} | 's'=saltar, 'q'=terminar): "
        ).strip().lower()

        if resp == "q":
            break
        if resp == "s":
            idx += 1
            continue

        all_recorded = []

        if mode == "step":
            stops_per_turn = max(1, int(round(360.0 / float(args.step_move_deg))))
            step_deg = 360.0 / stops_per_turn
            for t_idx, spd_deg in enumerate(turn_speeds_deg_s, start=1):
                print(
                    f"  Vuelta {t_idx}/{len(turn_speeds_deg_s)} | vel={spd_deg:.1f} °/s | "
                    f"{stops_per_turn} paradas estáticas de {step_deg:.1f}°..."
                )
                for stop_i in range(stops_per_turn):
                    burst = capture_static_burst(
                        turn_idx=t_idx,
                        speed_deg_s=spd_deg,
                        n_samples=int(args.static_samples),
                        timeout_s=float(args.static_timeout_s),
                    )
                    all_recorded.extend(burst)
                    if burst:
                        med_ang = float(np.median([b[0] for b in burst]))
                        med_px = float(np.median([b[1] for b in burst]))
                        print(
                            f"    Parada {stop_i + 1:2d}/{stops_per_turn} | "
                            f"n={len(burst):2d} | ang={med_ang:+6.1f}° | px={med_px:6.2f}   ",
                            end="\r",
                            flush=True,
                        )
                    else:
                        print(
                            f"    Parada {stop_i + 1:2d}/{stops_per_turn} | sin detección (0 frames)           ",
                            end="\r",
                            flush=True,
                        )
                    # Girar al siguiente ángulo
                    rotate_by_delta_deg(step_deg, spd_deg)
                print()
        else:
            # Modo continuo: N vueltas consecutivas, una velocidad por vuelta en [min, max]
            dt = 1.0 / DEFAULT_CMD_RATE_HZ
            for t_idx, spd_deg in enumerate(turn_speeds_deg_s, start=1):
                wz_rad = sign_dir * math.radians(abs(spd_deg))
                est_s = 360.0 / max(5.0, abs(spd_deg))
                max_s = max(est_s * 1.65, est_s + 5.0)
                print(
                    f"  Vuelta continua {t_idx}/{len(turn_speeds_deg_s)} | vel={spd_deg:.1f} °/s "
                    f"(est ~{est_s:.1f}s)..."
                )
                time.sleep(0.3)
                node.start_recording(turn_idx=t_idx, speed_deg_s=spd_deg, is_static=0)
                t_start = time.monotonic()
                unwrapped_deg = 0.0
                prev_ang = None
                last_seen_idx = 0
                last_print = 0.0
                try:
                    while True:
                        elapsed = time.monotonic() - t_start
                        node.publish_spin(wz_rad)
                        snap = node.get_recorded_snapshot()
                        if len(snap) > last_seen_idx:
                            for k in range(last_seen_idx, len(snap)):
                                ang_k = snap[k][0]
                                if prev_ang is not None:
                                    d_ang = angular_diff_deg(ang_k, prev_ang)
                                    if abs(d_ang) < 90.0:
                                        unwrapped_deg += abs(d_ang)
                                prev_ang = ang_k
                            last_seen_idx = len(snap)

                        if elapsed - last_print >= 0.8:
                            last_px = snap[-1][1] if snap else 0.0
                            print(
                                f"    t={elapsed:5.1f}s | giro={unwrapped_deg:5.1f}°/360° "
                                f"| muestras={len(snap):4d} | px={last_px:6.2f}   ",
                                end="\r",
                                flush=True,
                            )
                            last_print = elapsed

                        if unwrapped_deg >= 360.0 or elapsed >= max_s:
                            break
                        time.sleep(dt)
                finally:
                    node.stop_robot(BRAKE_HOLD_S)
                    turn_rec = node.stop_recording()
                print()
                all_recorded.extend(turn_rec)

        if len(all_recorded) < MIN_SAMPLES_PER_DISTANCE:
            print(
                f"  [!] Muy pocas muestras ({len(all_recorded)} < {MIN_SAMPLES_PER_DISTANCE}). "
                "Revisa iluminación/LEDs del maestro."
            )
            retry = input("  ¿Repetir esta distancia? [ENTER=sí / s=saltar]: ").strip().lower()
            if retry == "s":
                idx += 1
            continue

        angs = [r[0] for r in all_recorded]
        pxs = [r[1] for r in all_recorded]
        sectors_hit = len({int(((a + 180.0) % 360.0) // 15.0) for a in angs})
        print(
            f"  Resumen {d_cm:.1f} cm: {len(all_recorded)} muestras | "
            f"sectores 15°={sectors_hit}/24 | "
            f"px min/med/max = {min(pxs):.2f} / {float(np.median(pxs)):.2f} / {max(pxs):.2f} "
            f"(amplitud={max(pxs) - min(pxs):.2f} px)"
        )

        keep = input("  ¿Guardar esta captura? [ENTER=sí / r=repetir]: ").strip().lower()
        if keep == "r":
            continue

        samples_by_dist[d_cm] = all_recorded
        idx += 1

    if len(samples_by_dist) < 2:
        print("\n[!] No hay suficientes distancias capturadas (mínimo 2). Saliendo sin generar tabla.")
        spin_stop.set()
        rclpy.shutdown()
        return 1

    print("\n" + "=" * 74)
    print(" [2/3] CALCULANDO TABLA POLAR 2D (Armónicos Circulares + PAVA Monótono)")
    print("=" * 74)

    table = build_polar_table(
        samples_by_dist,
        angle_step_deg=int(args.step_deg),
        harmonic_order=int(args.harmonic_order),
    )
    stats, global_mae, global_med = evaluate_table(table, samples_by_dist)

    print(f"\nValidación sobre las {sum(s['n'] for s in stats)} muestras (estabilidad de maestro fijo en 360°):")
    print(f"  {'Dist (cm)':>9} | {'N':>5} | {'Media':>7} | {'Std 360°':>8} | {'MAE':>6} | {'Mediana':>7} | {'P95':>6} | {'Min..Max':>13}")
    print("  " + "-" * 74)
    for s in stats:
        print(
            f"  {s['d_cm']:9.1f} | {s['n']:5d} | {s['mean_cm']:7.2f} | "
            f"{s['std_cm']:7.2f}cm | {s['mae_cm']:5.2f} | {s['median_err_cm']:6.2f} | "
            f"{s['p95_err_cm']:5.2f} | {s['min_cm']:5.1f}..{s['max_cm']:5.1f}"
        )
    print("  " + "-" * 74)
    print(f"  GLOBAL -> Error mediano = {global_med:.2f} cm | MAE = {global_mae:.2f} cm\n")

    ts = datetime.now().strftime("%Y%m%d_%H%M%S")
    out_dir = os.path.join(_PROJECT_ROOT, "Resultados", "Calibracion_Camara")
    os.makedirs(out_dir, exist_ok=True)
    csv_path = os.path.join(out_dir, f"calib_cam_{robot_id}_{mode}_{ts}.csv")
    py_path = os.path.join(out_dir, f"calib_cam_{robot_id}_{mode}_{ts}_table.py")

    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow([
            "distance_cm_true", "angle_deg_raw", "distance_px", "area",
            "color", "t_monotonic", "turn_idx", "ang_speed_deg_s", "is_static"
        ])
        for d_cm in sorted(samples_by_dist.keys()):
            for ang, px, area, color, tw, turn_i, spd_deg, is_stat in samples_by_dist[d_cm]:
                w.writerow([
                    f"{d_cm:.2f}", f"{ang:.3f}", f"{px:.4f}", f"{area:.1f}",
                    color, f"{tw:.4f}", turn_i, f"{spd_deg:.2f}", is_stat
                ])

    snippet = format_table_python_snippet(
        robot_id, table, global_med, global_mae, sorted(samples_by_dist.keys()), mode
    )
    with open(py_path, "w", encoding="utf-8") as f:
        f.write("# Pega este bloque dentro de ROBOT_CAM_CALIB_TABLES en Controller/apprentice_entries.py\n\n")
        f.write(snippet + "\n")

    print("=" * 74)
    print(" [3/3] BLOQUE LISTO PARA Controller/apprentice_entries.py (ROBOT_CAM_CALIB_TABLES)")
    print("=" * 74)
    print(snippet)
    print("=" * 74)
    print(f"  CSV crudo guardado en : {csv_path}")
    print(f"  Snippet guardado en   : {py_path}\n")

    verify = input("¿Quieres probar la nueva tabla EN VIVO moviendo/girando el robot? [s/N]: ").strip().lower()
    if verify == "s":
        print("Modo verificación en vivo (Ctrl+C para salir). Gira el aprendiz con la mano y revisa que r_cm no cambie:")
        try:
            while True:
                best, age, _ = node.get_latest_best()
                if best is not None and age < 1.0:
                    ang_raw = normalize_deg_180(float(best.angle_deg))
                    px = float(best.distance_px)
                    r_cm = eval_polar_table_cm(table, px, ang_raw)
                    rad = math.radians(ang_raw)
                    x_cm = r_cm * math.cos(rad)
                    y_cm = r_cm * math.sin(rad)
                    print(
                        f"  color={best.color:<6} | px={px:6.2f} | ang={ang_raw:+6.1f}° "
                        f"-> r={r_cm:5.2f} cm  (x={x_cm:+6.1f}, y={y_cm:+6.1f} cm)   ",
                        end="\r",
                        flush=True,
                    )
                else:
                    print("  Sin detección activa...                                                              ", end="\r", flush=True)
                time.sleep(0.1)
        except KeyboardInterrupt:
            print()

    node.stop_robot(0.2)
    spin_stop.set()
    rclpy.shutdown()
    return 0


def main():
    parser = argparse.ArgumentParser(
        description="Calibración polar 2D (360°) de cámara omnidireccional para Qupa físico."
    )
    parser.add_argument("--id", default=DEFAULT_ROBOT_ID, help="ID del robot aprendiz (ej. 48 o qupa_48)")
    parser.add_argument(
        "--mode",
        choices=("step", "continuous"),
        default=DEFAULT_MODE,
        help="Modo de captura: 'step' (gira cada 20°, frena y mide quieto) o 'continuous' (giro continuo).",
    )
    parser.add_argument(
        "--distances",
        default=",".join(str(int(d)) for d in DEFAULT_DISTANCES_CM),
        help="Distancias reales en cm separadas por coma (default: 10,20,30,40,50,60)",
    )
    parser.add_argument("--turns", type=int, default=DEFAULT_TURNS, help="N vueltas por distancia (default: 3)")
    parser.add_argument(
        "--speed_min_deg",
        type=float,
        default=DEFAULT_SPEED_MIN_DEG_S,
        help="Velocidad angular mínima en °/s para el barrido de vueltas (default: 40.0)",
    )
    parser.add_argument(
        "--speed_max_deg",
        type=float,
        default=DEFAULT_SPEED_MAX_DEG_S,
        help="Velocidad angular máxima en °/s para el barrido de vueltas (default: 44.0)",
    )
    parser.add_argument(
        "--step_move_deg",
        type=float,
        default=DEFAULT_STEP_MOVE_DEG,
        help="Paso angular entre paradas en modo 'step' (default: 20.0°)",
    )
    parser.add_argument(
        "--settle_s",
        type=float,
        default=DEFAULT_SETTLE_S,
        help="Segundos de estabilización tras frenar antes de capturar en modo 'step' (default: 0.35)",
    )
    parser.add_argument(
        "--static_samples",
        type=int,
        default=DEFAULT_STATIC_SAMPLES,
        help="Frames estáticos a capturar en cada parada en modo 'step' (default: 6)",
    )
    parser.add_argument(
        "--static_timeout_s",
        type=float,
        default=DEFAULT_STATIC_TIMEOUT_S,
        help="Timeout máximo por parada estática en segundos (default: 2.5)",
    )
    parser.add_argument("--cw", action="store_true", help="Girar en sentido horario en lugar de antihorario")
    parser.add_argument(
        "--colors",
        default=",".join(DEFAULT_ALLOWED_COLORS),
        help="Colores de detección permitidos separados por coma (default: BLUE,YELLOW,RED; usa ALL para todos)",
    )
    parser.add_argument("--step_deg", type=int, default=DEFAULT_ANGLE_STEP_DEG, help="Resolución angular de la tabla final (default: 15°)")
    parser.add_argument(
        "--harmonic_order",
        type=int,
        default=DEFAULT_HARMONIC_ORDER,
        help="Orden armónico circular de Fourier (default: 2)",
    )
    args = parser.parse_args()
    sys.exit(run_calibration(args))


if __name__ == "__main__":
    main()