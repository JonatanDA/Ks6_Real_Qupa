# ============================================================================
# MÓDULO: CENTROIDE BÁSICO (ACTIVE LEARNING)
# Todas las variables se leen desde shared_config (definidas en
# Controller/Ks6_apprentice_controller.py), con valores de respaldo por seguridad.
# ============================================================================

import math
from Controller import apprentice_process
from Functions import math_helper, shared_config

history_x = []
history_y = []
current_target_x = None
current_target_y = None
last_recalc_trigger = False


def _cfg(name: str, fallback):
    val = getattr(shared_config, name, None)
    return fallback if val is None else val


def get_smoothed_values(new_x: float, new_y: float):
    smooth_ticks = max(1, int(_cfg("AL_SMOOTH_TICKS", 2)))
    smooth_method = str(_cfg("AL_SMOOTH_METHOD", "median"))

    history_x.append(new_x)
    history_y.append(new_y)
    while len(history_x) > smooth_ticks:
        history_x.pop(0)
        history_y.pop(0)
    if smooth_ticks == 1:
        return new_x, new_y
    if smooth_method == "mean":
        return sum(history_x) / len(history_x), sum(history_y) / len(history_y)
    tx = sorted(history_x)
    ty = sorted(history_y)
    mid = len(tx) // 2
    if len(tx) % 2 == 0:
        return (tx[mid - 1] + tx[mid]) / 2.0, (ty[mid - 1] + ty[mid]) / 2.0
    return tx[mid], ty[mid]


def process(obs_ang_offset_global: float, updated_anterior_indices: dict, app_x_m: float = 0.0, app_y_m: float = 0.0):
    global current_target_x, current_target_y, last_recalc_trigger

    active_count = 0
    sum_x, sum_y = 0.0, 0.0
    closest_master_dist = 999999.0
    angle_of_closest = 0.0

    for k, data in apprentice_process.srt_anterior_data.items():
        if updated_anterior_indices.get(k) and data.get('angle') is not None and data.get('distance') is not None:
            mx, my = math_helper.polarACartesianoPAR(float(data['distance']), float(data['angle']) * (math.pi / 180.0))
            sum_x += mx
            sum_y += my
            active_count += 1
            if float(data['distance']) < closest_master_dist:
                closest_master_dist = float(data['distance'])
                angle_of_closest = float(data['angle'])

    if active_count > 0 and bool(_cfg("ENABLE_ACTIVE_LEARNING", True)):
        if active_count == 1:
            active_count = 2

        raw_centroid_x = sum_x / active_count
        raw_centroid_y = sum_y / active_count
        smooth_x, smooth_y = get_smoothed_values(raw_centroid_x, raw_centroid_y)

        target_tol = float(_cfg("TARGET_REACH_TOLERANCE", 15.0))
        recalculate = True
        if current_target_x is not None and current_target_y is not None:
            dist_to_old = math.hypot(smooth_x - current_target_x, smooth_y - current_target_y)
            if dist_to_old <= target_tol:
                recalculate = False
                smooth_x = current_target_x
                smooth_y = current_target_y

        if recalculate:
            current_target_x = smooth_x
            current_target_y = smooth_y

        trigger_pause = (recalculate and not last_recalc_trigger)
        last_recalc_trigger = recalculate

        centroid_dist, centroid_angle_rad = math_helper.cartesianoAPolarPAR(smooth_x, smooth_y)
        centroid_angle = centroid_angle_rad * (180.0 / math.pi)

        tracker_tray_fn = getattr(apprentice_process, 'Print_tracker_trayectory_data', None)
        if callable(tracker_tray_fn):
            ang_total_cent = centroid_angle_rad + obs_ang_offset_global
            cgx, cgy = math_helper.polarACartesianoPAR(centroid_dist, ang_total_cent)
            tracker_tray_fn("Active_learning", 1, "Qupa4", app_x_m, app_y_m, cgx / 100.0, cgy / 100.0)

        if int(_cfg("AL_LOG_MODE", 0)) == 2:
            apprentice_process.log_py(f"[ACTIVE LEARNING] Básico | Dist: {centroid_dist:.1f} cm")

        return {
            'should_move'     : True,
            'pause_ticks'     : int(_cfg("PAUSE_TICKS_ON_CHANGE", 0)) if trigger_pause else 0,
            'target_x'        : smooth_x,
            'target_y'        : smooth_y,
            'target_dist'     : centroid_dist,
            'target_angle'    : centroid_angle,
            'speed_d'         : float(_cfg("d_speed", 8.0)),
            'speed_g'         : float(_cfg("g_speed", 44.0)),
            'closest_dist'    : closest_master_dist,
            'closest_angle'   : angle_of_closest,
            'front_threshold' : float(_cfg("front_threshold", 20.0)),
            'back_threshold'  : float(_cfg("back_threshold", 20.0)),
            'prox_threshold'  : float(_cfg("PROX_CRITICAL_THRESHOLD", 0.85)),
            'state_name'      : "PERSIGUIENDO_CENTROIDE",
            'state_msg'       : f"BÁSICO | Dist: {centroid_dist:.1f} cm",
            'is_centroid'     : True,
        }
    else:
        history_x.clear()
        history_y.clear()
        current_target_x, current_target_y = None, None
        return None


def reset_history():
    global current_target_x, current_target_y, last_recalc_trigger
    history_x.clear()
    history_y.clear()
    current_target_x, current_target_y = None, None
    last_recalc_trigger = False


class ActiveLearning:
    process = staticmethod(process)
    reset_history = staticmethod(reset_history)