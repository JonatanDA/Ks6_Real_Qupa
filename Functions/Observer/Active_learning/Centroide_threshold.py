# ============================================================================
# MÓDULO: CENTROIDE THRESHOLD (ACTIVE LEARNING)
# Todas las variables se leen desde shared_config (definidas en
# Controller/Ks6_apprentice_controller.py), con valores de respaldo por seguridad.
# ============================================================================

import math
from Controller import apprentice_process
from Functions import math_helper, shared_config

history_x = []
history_y = []
last_do_move_state = False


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
    global last_do_move_state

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

        centroid_dist, centroid_angle_rad = math_helper.cartesianoAPolarPAR(smooth_x, smooth_y)
        centroid_angle = centroid_angle_rad * (180.0 / math.pi)

        tracker_tray_fn = getattr(apprentice_process, 'Print_tracker_trayectory_data', None)
        if callable(tracker_tray_fn):
            ang_total_cent = centroid_angle_rad + obs_ang_offset_global
            cgx, cgy = math_helper.polarACartesianoPAR(centroid_dist, ang_total_cent)
            tracker_tray_fn("Active_learning", 2, "Qupa4", app_x_m, app_y_m, cgx / 100.0, cgy / 100.0)

        max_track_dist = float(_cfg("max_tracking_distance", 20.0))
        do_move = (centroid_dist > max_track_dist)
        trigger_pause = False
        if do_move and not last_do_move_state:
            trigger_pause = True
        last_do_move_state = do_move

        # Corrección activa de ángulo en pasos cortos (solo si no toca avanzar por distancia)
        eff_angle = centroid_angle
        if eff_angle > 90.0:
            eff_angle -= 180.0
        elif eff_angle < -90.0:
            eff_angle += 180.0

        enable_align = bool(_cfg("ENABLE_ANGLE_ALIGN", True))
        align_thresh = float(_cfg("ALIGN_ANGLE_THRESHOLD", 30.0))
        align_step   = float(_cfg("ALIGN_STEP_ANGLE", 30.0))

        do_align = (
            (not do_move)
            and enable_align
            and (abs(eff_angle) > align_thresh)
        )

        if do_align:
            step_ang = math.copysign(min(abs(eff_angle), align_step), eff_angle)
            out_should_move = True
            out_pause_ticks = 0
            out_target_dist = 0.0
            out_target_ang  = step_ang
            out_state_name  = "ALINEANDO_ANGULO"
            out_state_msg   = f"ALINEANDO | Giro: {step_ang:+.1f}° (err: {eff_angle:+.1f}°)"
            out_is_centroid = False
        else:
            out_should_move = do_move
            out_pause_ticks = int(_cfg("PAUSE_TICKS_ON_CHANGE", 0)) if trigger_pause else 0
            out_target_dist = centroid_dist
            out_target_ang  = centroid_angle
            out_state_name  = "PERSIGUIENDO_CENTROIDE"
            out_state_msg   = f"THRESHOLD | Dist: {centroid_dist:.1f} cm"
            out_is_centroid = True

        if int(_cfg("AL_LOG_MODE", 0)) == 2:
            apprentice_process.log_py(
                f"[ACTIVE LEARNING] Threshold({centroid_dist:.1f}) | AngEff({eff_angle:+.1f}°) | Activos: {active_count} | Cerca: {closest_master_dist:.1f} cm"
            )

        return {
            'should_move'     : out_should_move,
            'pause_ticks'     : out_pause_ticks,
            'target_x'        : smooth_x,
            'target_y'        : smooth_y,
            'target_dist'     : out_target_dist,
            'target_angle'    : out_target_ang,
            'speed_d'         : float(_cfg("d_speed", 8.0)),
            'speed_g'         : float(_cfg("g_speed", 44.0)),
            'closest_dist'    : closest_master_dist,
            'closest_angle'   : angle_of_closest,
            'front_threshold' : float(_cfg("front_threshold", 20.0)),
            'back_threshold'  : float(_cfg("back_threshold", 20.0)),
            'prox_threshold'  : float(_cfg("PROX_CRITICAL_THRESHOLD", 0.85)),
            'state_name'      : out_state_name,
            'state_msg'       : out_state_msg,
            'is_centroid'     : out_is_centroid,
        }
    else:
        history_x.clear()
        history_y.clear()
        return None


def reset_history():
    global last_do_move_state
    history_x.clear()
    history_y.clear()
    last_do_move_state = False


class ActiveLearning:
    process = staticmethod(process)
    reset_history = staticmethod(reset_history)