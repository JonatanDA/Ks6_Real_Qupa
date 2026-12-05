# ============================================================================
# MÓDULO: CAMPOS VECTORIALES (FUERZAS FÍSICAS - ANTI-VAIVÉN PARA QUPA REAL)
# Todas las variables se leen desde shared_config (definidas en
# Controller/Ks6_apprentice_controller.py), con valores de respaldo por seguridad.
# ============================================================================

import math
import sys

sys.modules["Functions.Observer.Active_learning.CamposVectoriales"] = sys.modules[__name__]

from Controller import apprentice_process
from Functions import math_helper, shared_config

history_x = []
history_y = []
last_vector_mag = 0.0
last_cmd_angle = None
reverse_hold_count = 0


def _cfg(name: str, fallback):
    val = getattr(shared_config, name, None)
    return fallback if val is None else val


def _angle_diff_deg(a: float, b: float) -> float:
    return ((a - b + 180.0) % 360.0) - 180.0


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
    n = len(tx)
    mid = n // 2
    if n % 2 == 0:
        return (tx[mid - 1] + tx[mid]) / 2.0, (ty[mid - 1] + ty[mid]) / 2.0
    return tx[mid], ty[mid]


def process(obs_ang_offset_global: float, updated_anterior_indices: dict, app_x_m: float = 0.0, app_y_m: float = 0.0):
    global last_vector_mag, last_cmd_angle, reverse_hold_count

    m_max_dist       = float(_cfg("CV_M_MAX_DIST", 65.0))
    push_limit       = float(_cfg("CV_PUSH_LIMIT", 34.0))
    neutral_zone     = float(_cfg("CV_NEUTRAL_ZONE", 12.0))
    n_crit_dist      = float(_cfg("CV_N_CRIT_DIST", 15.0))
    k_force          = float(_cfg("CV_K_FORCE", 0.50))
    min_force_ignore = float(_cfg("CV_MIN_FORCE_IGNORE", 18.0))
    max_step_cm      = float(_cfg("CV_MAX_STEP_CM", 12.0))
    min_step_cm      = float(_cfg("CV_MIN_STEP_CM", 4.0))
    step_gain        = float(_cfg("CV_STEP_GAIN", 0.20))
    reverse_hold_req = max(0, int(_cfg("CV_REVERSE_HOLD_TICKS", 6)))
    vector_chg_tol   = float(_cfg("CV_VECTOR_CHANGE_TOL", 15.0))

    active_count = 0
    sum_fx, sum_fy = 0.0, 0.0
    sum_mx, sum_my = 0.0, 0.0
    net_repulsive = False
    closest_master_dist = 999999.0
    angle_of_closest = 0.0

    upper_neutral = push_limit + neutral_zone
    lower_neutral = push_limit - neutral_zone
    attract_span = max(1.0, m_max_dist - upper_neutral)
    repulse_span = max(1.0, lower_neutral - n_crit_dist)

    for k, data in apprentice_process.srt_anterior_data.items():
        if updated_anterior_indices.get(k) and data.get('angle') is not None and data.get('distance') is not None:
            active_count += 1
            d = float(data['distance'])
            ang_rad = float(data['angle']) * (math.pi / 180.0)
            mx, my = math_helper.polarACartesianoPAR(d, ang_rad)
            sum_mx += mx
            sum_my += my

            force_mag = 0.0
            if d >= upper_neutral:
                effective_d = min(d, m_max_dist)
                f_ratio = (effective_d - upper_neutral) / attract_span
                force_mag = f_ratio * 100.0
            elif d <= lower_neutral:
                effective_d = max(d, n_crit_dist)
                f_ratio = (lower_neutral - effective_d) / repulse_span
                force_mag = -(f_ratio * 100.0 * k_force)
                net_repulsive = True

            sum_fx += force_mag * math.cos(ang_rad)
            sum_fy += force_mag * math.sin(ang_rad)

            if d < closest_master_dist:
                closest_master_dist = d
                angle_of_closest = float(data['angle'])

    if active_count > 0 and bool(_cfg("ENABLE_ACTIVE_LEARNING", True)):
        smooth_fx, smooth_fy = get_smoothed_values(sum_fx, sum_fy)
        resultant_force, resultant_angle_rad = math_helper.cartesianoAPolarPAR(smooth_fx, smooth_fy)
        resultant_angle = resultant_angle_rad * (180.0 / math.pi)

        # Paso proporcional a la fuerza (evita saturación bang-bang en el punto medio)
        scaled_step = abs(resultant_force) * step_gain
        effective_step = min(max(scaled_step, min_step_cm), max_step_cm) if abs(resultant_force) > min_force_ignore else 0.0

        tracker_tray_fn = getattr(apprentice_process, 'Print_tracker_trayectory_data', None)
        if callable(tracker_tray_fn):
            ang_total_res = resultant_angle_rad + obs_ang_offset_global
            res_gx, res_gy = math_helper.polarACartesianoPAR(effective_step, ang_total_res)
            tracker_tray_fn("Active_learning", 4, "Qupa4", app_x_m, app_y_m, res_gx / 100.0, res_gy / 100.0)

        do_force_move = abs(resultant_force) > min_force_ignore

        # Histeresis anti-vaivén: si se invierte >120° y no es emergencia, exige confirmación
        is_emergency = closest_master_dist <= (n_crit_dist + 3.0)
        if do_force_move and (last_cmd_angle is not None) and (not is_emergency) and reverse_hold_req > 0:
            if abs(_angle_diff_deg(resultant_angle, last_cmd_angle)) > 120.0:
                reverse_hold_count += 1
                if reverse_hold_count < reverse_hold_req:
                    do_force_move = False
                else:
                    reverse_hold_count = 0
            else:
                reverse_hold_count = 0
        elif not do_force_move:
            reverse_hold_count = 0

        trigger_pause = False
        if abs(resultant_force - last_vector_mag) > vector_chg_tol:
            trigger_pause = True
        last_vector_mag = resultant_force

        # Ángulo medio hacia los maestros activos (para alineación en zona neutra)
        _, mean_ang_rad = math_helper.cartesianoAPolarPAR(sum_mx / active_count, sum_my / active_count)
        mean_ang_deg = mean_ang_rad * (180.0 / math.pi)
        eff_angle = mean_ang_deg
        if eff_angle > 90.0:
            eff_angle -= 180.0
        elif eff_angle < -90.0:
            eff_angle += 180.0

        enable_align = bool(_cfg("ENABLE_ANGLE_ALIGN", True))
        align_thresh = float(_cfg("ALIGN_ANGLE_THRESHOLD", 30.0))
        align_step   = float(_cfg("ALIGN_STEP_ANGLE", 30.0))

        do_align = (
            (not do_force_move)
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
            out_state_msg   = f"CAMPOS ALINEANDO | Giro: {step_ang:+.1f}° (err: {eff_angle:+.1f}°)"
        elif do_force_move and net_repulsive and bool(_cfg("AL_EVASION_STRAIGHT_ONLY", True)):
            ev_sign = -1.0 if abs(angle_of_closest) <= 90.0 else 1.0
            dir_lbl = "Retrocediendo" if ev_sign < 0 else "Avanzando"
            last_cmd_angle = 180.0 if ev_sign < 0 else 0.0
            out_should_move = True
            out_pause_ticks = int(_cfg("PAUSE_TICKS_ON_CHANGE", 0)) if trigger_pause else 0
            out_target_dist = ev_sign * effective_step
            out_target_ang  = 0.0
            out_state_name  = "REPULSION_CAMPOS"
            out_state_msg   = f"CAMPOS REPULSIÓN | {dir_lbl} {effective_step:.1f} cm (Cerca: {closest_master_dist:.1f} cm)"
        else:
            if do_force_move:
                last_cmd_angle = resultant_angle
            out_should_move = do_force_move
            out_pause_ticks = int(_cfg("PAUSE_TICKS_ON_CHANGE", 0)) if trigger_pause else 0
            out_target_dist = effective_step
            out_target_ang  = resultant_angle
            out_state_name  = "SIGUIENDO_FUERZAS"
            out_state_msg   = f"FUERZA | Mag: {resultant_force:.1f} (Step: {effective_step:.1f} cm) | Ang: {resultant_angle:+.1f}°"

        d_spd     = float(_cfg("d_speed", 8.0))
        g_spd     = float(_cfg("g_speed", 44.0))
        front_thr = float(_cfg("front_threshold", 20.0))
        back_thr  = float(_cfg("back_threshold", 20.0))

        if int(_cfg("AL_LOG_MODE", 0)) == 2:
            apprentice_process.log_py(
                f"[ACTIVE LEARNING] Campos | Mag: {resultant_force:.1f} -> Step: {effective_step:.1f} cm | Ang: {resultant_angle:+.1f}° | Cerca: {closest_master_dist:.1f} cm"
            )

        return {
            'should_move'     : out_should_move,
            'pause_ticks'     : out_pause_ticks,
            'target_x'        : smooth_fx,
            'target_y'        : smooth_fy,
            'target_dist'     : out_target_dist,
            'target_angle'    : out_target_ang,
            'speed_d'         : d_spd if d_spd > 0.0 else 0.0,
            'speed_g'         : g_spd if g_spd > 0.0 else 0.0,
            'closest_dist'    : closest_master_dist,
            'closest_angle'   : angle_of_closest,
            'front_threshold' : front_thr,
            'back_threshold'  : back_thr,
            'prox_threshold'  : float(_cfg("PROX_CRITICAL_THRESHOLD", 0.85)),
            'state_name'      : out_state_name,
            'state_msg'       : out_state_msg,
            'is_centroid'     : False,
        }
    else:
        history_x.clear()
        history_y.clear()
        return None


def reset_history():
    global last_vector_mag, last_cmd_angle, reverse_hold_count
    history_x.clear()
    history_y.clear()
    last_vector_mag = 0.0
    last_cmd_angle = None
    reverse_hold_count = 0


class CamposVectoriales:
    def __init__(self):
        pass

    def process(self, obs_ang_offset_global: float, updated_anterior_indices: dict, app_x_m: float = 0.0, app_y_m: float = 0.0):
        return process(obs_ang_offset_global, updated_anterior_indices, app_x_m, app_y_m)

    @staticmethod
    def reset_history():
        return reset_history()


ActiveLearning = CamposVectoriales