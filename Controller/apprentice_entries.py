# Archivo: Ks6/apprentice_entries.py
# Ubicación: ~/sim_ws_qupa/Ks6/Controller/apprentice_entries.py
# Descripción:
#   Submódulo de entradas físicas, cámara omnidireccional (/Qupa4/camera/detections),
#   odometría, supervivencia (SP) y control de movimiento por Active Learning del aprendiz
#   en ROS 2 + Gazebo Harmonic / Robot Real.
#   Equivalente 1:1 de Ks6/Controller/apprentice_entries.lua.

import importlib
import math
import sys

sys.modules["Controller.apprentice_entries"] = sys.modules[__name__]
sys.modules["apprentice_entries"] = sys.modules[__name__]


def _require_any(candidates):
    for name in candidates:
        try:
            return importlib.import_module(name)
        except ImportError:
            continue
    raise ImportError("No se pudo cargar ninguno de los módulos: " + ", ".join(candidates))


shared_config      = _require_any(["Functions.shared_config", "shared_config"])
math_helper        = _require_any(["Functions.math_helper", "math_helper"])
Sensors            = _require_any(["Functions.sensors", "sensors"])
Move               = _require_any(["Functions.move", "move"])
Utils              = _require_any(["Functions.utils", "utils"])
from Functions.Observer.noise_manager import NoiseManager
import Functions.Observer.Active_learning.CamposVectoriales as ActiveLearning
apprentice_process = _require_any(["Controller.apprentice_process", "apprentice_process"])

# ============================================================================
# 1. CONFIGURACIÓN (TOMADA DE shared_config) Y ESTADO FÍSICO DEL APRENDIZ
#    Todas las variables editables viven en Controller/Ks6_apprentice_controller.py
# ============================================================================
ENABLE_ACTIVE_LEARNING    = shared_config.ENABLE_ACTIVE_LEARNING
PAUSE_OBS_DURING_MOTION   = shared_config.PAUSE_OBS_DURING_MOTION
PAUSE_OBS_ONLY_ON_TURN    = shared_config.PAUSE_OBS_ONLY_ON_TURN
AL_CAMERA_SETTLE_TICKS    = shared_config.AL_CAMERA_SETTLE_TICKS
AL_USE_IR_EVASION         = shared_config.AL_USE_IR_EVASION
AL_EVASION_WAIT_SECONDS   = shared_config.AL_EVASION_WAIT_SECONDS
AL_EVASION_STRAIGHT_ONLY  = shared_config.AL_EVASION_STRAIGHT_ONLY
AL_MIN_TURN_ANGLE_DEG     = shared_config.AL_MIN_TURN_ANGLE_DEG
SP_OBS_CRITICAL_THRESHOLD = shared_config.SP_OBS_CRITICAL_THRESHOLD
MAX_WAIT_SECONDS          = shared_config.MAX_WAIT_SECONDS
MAX_WAIT_TICKS            = int(float(shared_config.MAX_WAIT_SECONDS) * float(shared_config.ticks_per_second))

# Variables de estado interno en ejecución (no de configuración)
motion_active         = False
last_motion_marker    = [0.0, 0.0]
srt_ang_mark_ant      = 0.0
x_mark, y_mark        = 0.0, 0.0
x_ant_r, y_ant_r      = 0.0, 0.0
current_wait_ticks    = 0
obs_stop_flag         = False
al_current_state      = "IDLE"
al_evasion_queue      = []
al_pause_timer        = 0
srt_c1                = 0


def _norm_rad(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def change_al_state(app, new_state: str, log_msg: str = "", finish_reason: str = None):
    global al_current_state
    if app.al_current_state != new_state:
        if apprentice_process.AL_LOG_MODE == 3 and app.al_current_state != "IDLE":
            razon = finish_reason or "Razón desconocida"
            apprentice_process.log_py(f">>> [FIN] Estado '{app.al_current_state}' - Razón: {razon} \n")

        app.al_current_state = new_state
        al_current_state = new_state

        if apprentice_process.AL_LOG_MODE == 3 and new_state != "IDLE":
            apprentice_process.log_py(f"\n>>> [ALERTA] {log_msg}")


# ============================================================================
# 2. FASE A: RECOLECCIÓN DE BLOBS OMNIDIRECCIONALES Y RUIDO
# ============================================================================
# ----------------------------------------------------------------------------
# VARIABLES CONFIGURABLES DE CALIBRACIÓN DE CÁMARA OMNIDIRECCIONAL (px -> cm)
# La cámara apunta hacia un espejo superior de 360° (wideanglecamera / espejo hiperbólico).
# Modos disponibles en CAM_CALIB_MODE:
#   - "optical"   : Modelo inverso catadióptrico/ojo de pez (r_norm = c1*fun(theta/c2) -> d = dH*tan(theta))
#   - "polynomial": Polinomio empírico de grado 3 (a3*px^3 + a2*px^2 + a1*px + a0)
#   - "table"     : Interpolación lineal por tramos sobre puntos medidos (px, cm)
#   - "linear"    : Escala lineal directa (px * CAM_PX_TO_CM_LINEAR + CAM_RADIAL_OFFSET_CM)
# ----------------------------------------------------------------------------
CAM_CALIB_MODE              = shared_config.CAM_CALIB_MODE

# Geometría de imagen y anillo en píxeles (acorde a camera_sim.yaml / mirror.xacro)
CAM_IMG_WIDTH_PX            = 640.0
CAM_IMG_HEIGHT_PX           = 480.0
CAM_IMG_HALF_SIZE_PX        = 320.0   # Radio de normalización del shader (width / 2)
CAM_INNER_RADIUS_PX         = 80.0    # Radio interno de la zona muerta del espejo
CAM_OUTER_RADIUS_PX         = 300.0   # Radio externo útil del espejo

# Parámetros ópticos del lente/espejo 360° (mirror.xacro: r = c1 * fun(theta / c2))
CAM_LENS_C1                 = 1.0
CAM_LENS_C2                 = 2.0
CAM_LENS_F                  = 0.0
CAM_LENS_FUN                = "sin"   # "sin", "tan" o "id"
CAM_MAX_THETA_DEG           = 88.5    # Cota superior para evitar asíntota de tan(90°)

# Alturas físicas (en cm) desde el suelo/base_link para proyección trigonométrica
CAM_MIRROR_HEIGHT_CM        = 18.0    # Altura del punto nodal cámara-espejo (0.18 m en mirror.xacro)
CAM_TARGET_BEACON_HEIGHT_CM = 9.0     # Altura media del centroide visual del LED/domo del maestro (0.09 m)
# CAM_EFFECTIVE_DELTA_H_CM    = CAM_MIRROR_HEIGHT_CM - CAM_TARGET_BEACON_HEIGHT_CM
CAM_EFFECTIVE_DELTA_H_CM    = 4.88

# Factores de ajuste fino radial y angular
CAM_RADIAL_SCALE_FACTOR     = 1.0     # Multiplicador global de escala en cm
CAM_RADIAL_OFFSET_CM        = 0.0     # Offset aditivo en cm tras la conversión
CAM_PX_TO_CM_LINEAR         = 0.35    # Equivalente directo cm/px (usado si CAM_CALIB_MODE == "linear")
CAM_MIN_DISTANCE_CM         = shared_config.CAM_MIN_DISTANCE_CM
CAM_MAX_DISTANCE_CM         = shared_config.CAM_MAX_DISTANCE_CM

# Coeficientes para ajuste polinomial [a3, a2, a1, a0] -> d_cm = a3*px^3 + a2*px^2 + a1*px + a0
CAM_POLY_COEFFS             = [0.0, 0.0022, -0.15, 5.0]

# Tabla empírica de pares (distance_px, distance_cm) para interpolación si CAM_CALIB_MODE == "table"
# Respaldo por defecto (tabla 1D de qupa_AE) si un robot_id no está en ROBOT_CAM_CALIB_TABLES:
CAM_CALIB_POINTS_PX_CM = [
    (73.32, 8.0),
    (77.49, 12.0),
    (82.27, 16.0),
    (85.25, 20.0),
    (87.74, 24.0),
    (89.80, 28.0),
    (91.13, 32.0),
    (92.05, 36.0),
    (92.89, 40.0),
    (93.67, 44.0),
    (94.16, 48.0),
    (94.91, 52.0),
    (95.29, 56.0),
    (95.49, 60.0),
    (95.76, 64.0),
    (96.65, 68.0),
    (96.70, 72.0),
    (96.75, 76.0),
    (96.86, 80.0),
    (97.10, 84.0),
    (97.52, 88.0),
    (98.03, 92.0),
]

# Convención de ángulo usada en las claves de ROBOT_CAM_CALIB_TABLES:
#   True  -> usa det.angle_deg directo de /camera/detections (tal cual sale en `ros2 topic echo`)
#   False -> usa raw_angle_deg ya convertido al marco ROS 2 del robot
CAM_TABLE_USE_RAW_DET_ANGLE = shared_config.CAM_TABLE_USE_RAW_DET_ANGLE

# Mapas de calibración por robot (soporta 1 solo ángulo o mapa polar cada 45°):
#   - Si un robot tiene 1 solo ángulo con datos (ej. {0: [...]}) o una lista directa [(px, cm), ...],
#     ese mismo perfil se aplica a los 360° (total compatibilidad con qupa_AE y qupa_3A).
#   - Si un robot tiene varios ángulos (ej. 0, 45, 90, 135, 180, -135, -90, -45 o 0..315),
#     interpola circularmente entre los dos ángulos vecinos y linealmente en px -> cm.
#   - Las entradas con lista vacía [] se ignoran automáticamente mientras completas las medidas.
ROBOT_CAM_CALIB_TABLES = {

    # Mapa polar 2D calibrado para qupa_AE [modo=step] (24 ángulos, 10..60 cm) | Error mediano = 0.40 cm | MAE = 0.54 cm
    "qupa_AE": {
        -180: [(75.52, 10.0), (86.05, 20.0), (90.98, 30.0), (93.49, 40.0), (95.02, 50.0), (96.25, 60.0)],
        -165: [(74.79, 10.0), (85.33, 20.0), (90.27, 30.0), (92.83, 40.0), (94.33, 50.0), (95.51, 60.0)],
        -150: [(74.35, 10.0), (84.68, 20.0), (89.62, 30.0), (92.22, 40.0), (93.71, 50.0), (94.86, 60.0)],
        -135: [(74.18, 10.0), (84.14, 20.0), (89.07, 30.0), (91.71, 40.0), (93.19, 50.0), (94.34, 60.0)],
        -120: [(74.21, 10.0), (83.73, 20.0), (88.65, 30.0), (91.32, 40.0), (92.81, 50.0), (93.98, 60.0)],
        -105: [(74.30, 10.0), (83.44, 20.0), (88.36, 30.0), (91.06, 40.0), (92.56, 50.0), (93.78, 60.0)],
         -90: [(74.33, 10.0), (83.27, 20.0), (88.21, 30.0), (90.95, 40.0), (92.48, 50.0), (93.73, 60.0)],
         -75: [(74.20, 10.0), (83.22, 20.0), (88.20, 30.0), (90.98, 40.0), (92.56, 50.0), (93.83, 60.0)],
         -60: [(73.89, 10.0), (83.26, 20.0), (88.33, 30.0), (91.16, 40.0), (92.80, 50.0), (94.08, 60.0)],
         -45: [(73.47, 10.0), (83.42, 20.0), (88.60, 30.0), (91.49, 40.0), (93.20, 50.0), (94.46, 60.0)],
         -30: [(73.06, 10.0), (83.69, 20.0), (89.00, 30.0), (91.96, 40.0), (93.74, 50.0), (94.96, 60.0)],
         -15: [(72.81, 10.0), (84.09, 20.0), (89.52, 30.0), (92.55, 40.0), (94.39, 50.0), (95.58, 60.0)],
           0: [(72.86, 10.0), (84.62, 20.0), (90.14, 30.0), (93.22, 40.0), (95.11, 50.0), (96.27, 60.0)],
          15: [(73.31, 10.0), (85.26, 20.0), (90.82, 30.0), (93.93, 40.0), (95.86, 50.0), (97.01, 60.0)],
          30: [(74.14, 10.0), (85.97, 20.0), (91.53, 30.0), (94.64, 40.0), (96.57, 50.0), (97.74, 60.0)],
          45: [(75.26, 10.0), (86.71, 20.0), (92.20, 30.0), (95.27, 40.0), (97.19, 50.0), (98.41, 60.0)],
          60: [(76.50, 10.0), (87.40, 20.0), (92.79, 30.0), (95.78, 40.0), (97.67, 50.0), (98.95, 60.0)],
          75: [(77.64, 10.0), (87.96, 20.0), (93.23, 30.0), (96.11, 40.0), (97.96, 50.0), (99.32, 60.0)],
          90: [(78.50, 10.0), (88.34, 20.0), (93.48, 30.0), (96.25, 40.0), (98.04, 50.0), (99.46, 60.0)],
         105: [(78.91, 10.0), (88.48, 20.0), (93.51, 30.0), (96.17, 40.0), (97.91, 50.0), (99.37, 60.0)],
         120: [(78.83, 10.0), (88.37, 20.0), (93.32, 30.0), (95.89, 40.0), (97.57, 50.0), (99.04, 60.0)],
         135: [(78.29, 10.0), (88.02, 20.0), (92.92, 30.0), (95.44, 40.0), (97.06, 50.0), (98.50, 60.0)],
         150: [(77.44, 10.0), (87.47, 20.0), (92.37, 30.0), (94.85, 40.0), (96.44, 50.0), (97.82, 60.0)],
         165: [(76.45, 10.0), (86.79, 20.0), (91.70, 30.0), (94.18, 40.0), (95.74, 50.0), (97.04, 60.0)],
    },

    "qupa_3A": {
        0: [
            (77.77, 12.0),
            (84.83, 15.0),
            (88.67, 18.0),
            (91.73, 21.0),
            (92.73, 24.0),
            (94.72, 27.0),
            (95.79, 30.0),
            (96.72, 33.0),
            (97.71, 36.0),
            (98.68, 40.5),
            (99.65, 45.0),
            (100.71, 51.0),
            (101.70, 60.0),
            (102.64, 70.0),
            (103.64, 80.0),
        ],
    },

    # Mapa polar 2D calibrado para qupa_48 [modo=step] (24 ángulos, 10..60 cm) | Error mediano = 0.53 cm | MAE = 0.77 cm
    #     "qupa_48": {
    #     -180: [(77.45, 10.0), (91.01, 20.0), (95.00, 30.0), (98.15, 40.0), (99.35, 50.0), (100.56, 60.0)],
    #     -165: [(77.76, 10.0), (91.57, 20.0), (95.49, 30.0), (98.46, 40.0), (99.63, 50.0), (100.81, 60.0)],
    #     -150: [(78.43, 10.0), (92.32, 20.0), (96.17, 30.0), (98.96, 40.0), (100.17, 50.0), (101.34, 60.0)],
    #     -135: [(79.36, 10.0), (93.19, 20.0), (96.99, 30.0), (99.64, 40.0), (100.94, 50.0), (102.09, 60.0)],
    #     -120: [(80.39, 10.0), (94.09, 20.0), (97.88, 30.0), (100.42, 40.0), (101.84, 50.0), (102.97, 60.0)],
    #     -105: [(81.36, 10.0), (94.95, 20.0), (98.75, 30.0), (101.24, 40.0), (102.76, 50.0), (103.90, 60.0)],
    #      -90: [(82.11, 10.0), (95.70, 20.0), (99.53, 30.0), (102.04, 40.0), (103.61, 50.0), (104.75, 60.0)],
    #      -75: [(82.53, 10.0), (96.29, 20.0), (100.16, 30.0), (102.73, 40.0), (104.30, 50.0), (105.44, 60.0)],
    #      -60: [(82.62, 10.0), (96.69, 20.0), (100.61, 30.0), (103.26, 40.0), (104.76, 50.0), (105.92, 60.0)],
    #      -45: [(82.40, 10.0), (96.91, 20.0), (100.84, 30.0), (103.61, 40.0), (105.00, 50.0), (106.17, 60.0)],
    #      -30: [(82.00, 10.0), (96.95, 20.0), (100.87, 30.0), (103.74, 40.0), (105.02, 50.0), (106.20, 60.0)],
    #      -15: [(81.54, 10.0), (96.82, 20.0), (100.71, 30.0), (103.68, 40.0), (104.86, 50.0), (106.05, 60.0)],
    #        0: [(81.14, 10.0), (96.54, 20.0), (100.37, 30.0), (103.44, 40.0), (104.59, 50.0), (105.78, 60.0)],
    #       15: [(80.88, 10.0), (96.14, 20.0), (99.90, 30.0), (103.06, 40.0), (104.24, 50.0), (105.44, 60.0)],
    #       30: [(80.77, 10.0), (95.61, 20.0), (99.32, 30.0), (102.56, 40.0), (103.85, 50.0), (105.05, 60.0)],
    #       45: [(80.75, 10.0), (94.98, 20.0), (98.66, 30.0), (101.98, 40.0), (103.42, 50.0), (104.63, 60.0)],
    #       60: [(80.75, 10.0), (94.26, 20.0), (97.95, 30.0), (101.35, 40.0), (102.96, 50.0), (104.18, 60.0)],
    #       75: [(80.66, 10.0), (93.48, 20.0), (97.23, 30.0), (100.70, 40.0), (102.45, 50.0), (103.68, 60.0)],
    #       90: [(80.39, 10.0), (92.69, 20.0), (96.51, 30.0), (100.06, 40.0), (101.88, 50.0), (103.12, 60.0)],
    #      105: [(79.92, 10.0), (91.95, 20.0), (95.86, 30.0), (99.44, 40.0), (101.27, 50.0), (102.52, 60.0)],
    #      120: [(79.28, 10.0), (91.32, 20.0), (95.31, 30.0), (98.90, 40.0), (100.65, 50.0), (101.90, 60.0)],
    #      135: [(78.58, 10.0), (90.87, 20.0), (94.91, 30.0), (98.46, 40.0), (100.07, 50.0), (101.33, 60.0)],
    #      150: [(77.95, 10.0), (90.65, 20.0), (94.71, 30.0), (98.17, 40.0), (99.62, 50.0), (100.86, 60.0)],
    #      165: [(77.53, 10.0), (90.69, 20.0), (94.73, 30.0), (98.06, 40.0), (99.36, 50.0), (100.59, 60.0)],
    # },
    "qupa_48": {
        -180: [(92.71, 10.0), (97.35, 20.0), (99.94, 30.0), (101.18, 40.0), (101.95, 50.0), (102.69, 60.0)],
        -165: [(93.18, 10.0), (97.70, 20.0), (100.23, 30.0), (101.48, 40.0), (102.24, 50.0), (102.99, 60.0)],
        -150: [(93.59, 10.0), (97.98, 20.0), (100.45, 30.0), (101.74, 40.0), (102.52, 50.0), (103.29, 60.0)],
        -135: [(93.88, 10.0), (98.17, 20.0), (100.59, 30.0), (101.94, 40.0), (102.77, 50.0), (103.55, 60.0)],
        -120: [(93.99, 10.0), (98.25, 20.0), (100.61, 30.0), (102.05, 40.0), (102.95, 50.0), (103.72, 60.0)],
        -105: [(93.91, 10.0), (98.19, 20.0), (100.53, 30.0), (102.03, 40.0), (103.01, 50.0), (103.77, 60.0)],
         -90: [(93.62, 10.0), (97.98, 20.0), (100.32, 30.0), (101.88, 40.0), (102.92, 50.0), (103.68, 60.0)],
         -75: [(93.15, 10.0), (97.63, 20.0), (100.01, 30.0), (101.59, 40.0), (102.68, 50.0), (103.44, 60.0)],
         -60: [(92.55, 10.0), (97.16, 20.0), (99.59, 30.0), (101.17, 40.0), (102.29, 50.0), (103.07, 60.0)],
         -45: [(91.88, 10.0), (96.61, 20.0), (99.11, 30.0), (100.68, 40.0), (101.80, 50.0), (102.61, 60.0)],
         -30: [(91.23, 10.0), (96.02, 20.0), (98.59, 30.0), (100.16, 40.0), (101.26, 50.0), (102.11, 60.0)],
         -15: [(90.65, 10.0), (95.46, 20.0), (98.09, 30.0), (99.66, 40.0), (100.74, 50.0), (101.64, 60.0)],
           0: [(90.20, 10.0), (94.97, 20.0), (97.64, 30.0), (99.24, 40.0), (100.30, 50.0), (101.25, 60.0)],
          15: [(89.90, 10.0), (94.61, 20.0), (97.29, 30.0), (98.95, 40.0), (99.99, 50.0), (100.97, 60.0)],
          30: [(89.75, 10.0), (94.39, 20.0), (97.07, 30.0), (98.79, 40.0), (99.82, 50.0), (100.83, 60.0)],
          45: [(89.75, 10.0), (94.33, 20.0), (96.98, 30.0), (98.77, 40.0), (99.81, 50.0), (100.81, 60.0)],
          60: [(89.86, 10.0), (94.42, 20.0), (97.04, 30.0), (98.87, 40.0), (99.92, 50.0), (100.89, 60.0)],
          75: [(90.05, 10.0), (94.62, 20.0), (97.23, 30.0), (99.07, 40.0), (100.12, 50.0), (101.05, 60.0)],
          90: [(90.29, 10.0), (94.93, 20.0), (97.52, 30.0), (99.32, 40.0), (100.37, 50.0), (101.25, 60.0)],
         105: [(90.59, 10.0), (95.30, 20.0), (97.89, 30.0), (99.62, 40.0), (100.65, 50.0), (101.46, 60.0)],
         120: [(90.93, 10.0), (95.70, 20.0), (98.31, 30.0), (99.93, 40.0), (100.91, 50.0), (101.68, 60.0)],
         135: [(91.31, 10.0), (96.13, 20.0), (98.75, 30.0), (100.24, 40.0), (101.17, 50.0), (101.91, 60.0)],
         150: [(91.74, 10.0), (96.55, 20.0), (99.18, 30.0), (100.55, 40.0), (101.42, 50.0), (102.14, 60.0)],
         165: [(92.22, 10.0), (96.96, 20.0), (99.58, 30.0), (100.87, 40.0), (101.68, 50.0), (102.40, 60.0)],
    },
}


# Convención angular entre camera_sim_node (atan2(vx, -vy), horario+) y marco ROS 2 del robot (antihorario+)
CAMERA_ANGLE_SIGN           = shared_config.CAMERA_ANGLE_SIGN
CAMERA_ANGLE_OFFSET_DEG     = shared_config.CAMERA_ANGLE_OFFSET_DEG

latest_detections           = []


def update_camera_detections(app, detection_array_msg):
    """Callback auxiliar que almacena las detecciones recibidas desde /Qupa4/camera/detections."""
    global latest_detections
    targets = list(getattr(detection_array_msg, 'targets', []) or [])
    latest_detections = targets
    if app is not None:
        app.latest_detections = targets


def _interp_1d_px_to_cm(px: float, points_px_cm) -> float:
    """Interpolación lineal por tramos sobre una lista de pares (distance_px, distance_cm)."""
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
    denom = (p1[0] - p0[0])
    t = ((px - p0[0]) / denom) if abs(denom) > 1e-6 else 0.0
    return p0[1] + t * (p1[1] - p0[1])


def _resolve_robot_cam_table(robot_id=None):
    """
    Devuelve un dict normalizado {ang_360: [(px, cm), ...]} solo con ángulos que tengan >= 2 puntos.
    Si el robot no está en ROBOT_CAM_CALIB_TABLES o su mapa está vacío, usa CAM_CALIB_POINTS_PX_CM.
    """
    entry = None
    if robot_id is not None:
        raw = str(robot_id).strip().lstrip("/")
        candidates = [raw, raw.lower(), raw.upper()]
        if not raw.lower().startswith("qupa"):
            candidates.extend([f"qupa_{raw}", f"qupa_{raw.lower()}", f"qupa_{raw.upper()}"])
        lookup = {k.lower(): val for k, val in ROBOT_CAM_CALIB_TABLES.items()}
        for cand in candidates:
            if cand.lower() in lookup:
                entry = lookup[cand.lower()]
                break

    angle_map = {}
    if isinstance(entry, dict):
        for ang_key, pts in entry.items():
            if pts and len(pts) >= 2:
                angle_map[float(ang_key) % 360.0] = list(pts)
    elif isinstance(entry, (list, tuple)) and len(entry) >= 2:
        angle_map[0.0] = list(entry)

    if not angle_map and len(CAM_CALIB_POINTS_PX_CM) >= 2:
        angle_map[0.0] = list(CAM_CALIB_POINTS_PX_CM)

    return angle_map


def distance_px_to_cm(distance_px: float, angle_deg: float = None, robot_id=None) -> float:
    """
    Convierte la distancia radial en píxeles (medida desde el centro del espejo 360°)
    a distancia horizontal real en centímetros en el plano de la arena.
    Soporta tabla 1D (un solo ángulo mapeado a 360°) y mapa polar 2D por ángulo (ej. cada 45°).
    """
    px = float(distance_px)
    if px <= 0.0:
        return 0.0

    mode = str(CAM_CALIB_MODE).lower()

    if mode == "polynomial":
        a3, a2, a1, a0 = CAM_POLY_COEFFS
        dist_cm = ((a3 * px + a2) * px + a1) * px + a0
        dist_cm = dist_cm * float(CAM_RADIAL_SCALE_FACTOR) + float(CAM_RADIAL_OFFSET_CM)
        return max(float(CAM_MIN_DISTANCE_CM), min(float(CAM_MAX_DISTANCE_CM), dist_cm))

    if mode == "table":
        angle_map = _resolve_robot_cam_table(robot_id)
        if angle_map:
            sorted_angles = sorted(angle_map.keys())
            if len(sorted_angles) == 1 or angle_deg is None:
                dist_cm = _interp_1d_px_to_cm(px, angle_map[sorted_angles[0]])
            else:
                ang_360 = float(angle_deg) % 360.0
                # Buscar los dos ángulos vecinos en el círculo [0, 360)
                a_lo = None
                a_hi = None
                for i in range(len(sorted_angles) - 1):
                    if sorted_angles[i] <= ang_360 <= sorted_angles[i + 1]:
                        a_lo = sorted_angles[i]
                        a_hi = sorted_angles[i + 1]
                        break
                if a_lo is None:
                    # Envoltura circular entre el último ángulo y el primero (+360°)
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
                d_lo = _interp_1d_px_to_cm(px, pts_lo)
                d_hi = _interp_1d_px_to_cm(px, pts_hi)
                dist_cm = (1.0 - w) * d_lo + w * d_hi

            dist_cm = dist_cm * float(CAM_RADIAL_SCALE_FACTOR) + float(CAM_RADIAL_OFFSET_CM)
            return max(float(CAM_MIN_DISTANCE_CM), min(float(CAM_MAX_DISTANCE_CM), dist_cm))

    if mode == "linear":
        dist_cm = px * float(CAM_PX_TO_CM_LINEAR) * float(CAM_RADIAL_SCALE_FACTOR) + float(CAM_RADIAL_OFFSET_CM)
        return max(float(CAM_MIN_DISTANCE_CM), min(float(CAM_MAX_DISTANCE_CM), dist_cm))

    # Modo por defecto ("optical"): inversión del modelo de proyección del espejo superior 360°
    r_norm = px / max(1.0, float(CAM_IMG_HALF_SIZE_PX) * float(CAM_LENS_C1))
    fun_name = str(CAM_LENS_FUN).lower()
    if fun_name == "sin":
        r_clipped = max(-0.9999, min(0.9999, r_norm))
        theta_rad = (math.asin(r_clipped) - float(CAM_LENS_F)) * float(CAM_LENS_C2)
    elif fun_name == "tan":
        theta_rad = (math.atan(r_norm) - float(CAM_LENS_F)) * float(CAM_LENS_C2)
    else:
        theta_rad = (r_norm - float(CAM_LENS_F)) * float(CAM_LENS_C2)

    max_theta_rad = math.radians(float(CAM_MAX_THETA_DEG))
    theta_rad = max(0.01, min(max_theta_rad, theta_rad))

    delta_h_cm = float(CAM_EFFECTIVE_DELTA_H_CM)
    if delta_h_cm <= 0.1:
        delta_h_cm = max(1.0, float(CAM_MIRROR_HEIGHT_CM) - float(CAM_TARGET_BEACON_HEIGHT_CM))

    dist_cm = delta_h_cm * math.tan(theta_rad) * float(CAM_RADIAL_SCALE_FACTOR) + float(CAM_RADIAL_OFFSET_CM)
    return max(float(CAM_MIN_DISTANCE_CM), min(float(CAM_MAX_DISTANCE_CM), dist_cm))


def collect_omnidirectional_blobs(app, robots: dict = None, max_fov_radius_cm: float = 0.0, evaluator_ruido_fn=None):
    """
    Construye yellow_blobs y green_blobs exclusivamente a partir de las detecciones
    de la cámara omnidireccional (/Qupa4/camera/detections, qupa_msgs/msg/DetectionArray).
    """
    yellow_blobs = []
    green_blobs  = []

    dets = getattr(app, 'latest_detections', None)
    if dets is None:
        dets = latest_detections

    rob_id = (
        getattr(app, 'id', None)
        or getattr(app, 'name', None)
        or getattr(app, 'robot_id', None)
    ) if app is not None else None

    for det in (dets or []):
        raw_angle_deg = math_helper.normalize_deg_180(
            float(CAMERA_ANGLE_SIGN) * float(det.angle_deg) + float(CAMERA_ANGLE_OFFSET_DEG)
        )
        lookup_angle_deg = float(det.angle_deg) if CAM_TABLE_USE_RAW_DET_ANGLE else raw_angle_deg
        raw_dist_cm = distance_px_to_cm(float(det.distance_px), angle_deg=lookup_angle_deg, robot_id=rob_id)

        # Log de diagnóstico en consola (visible con NIVEL_LOG = 2)
        # apprentice_process.log_py(
        #     f"[CAM_BLOB] color={det.color} | px={det.distance_px:.1f} -> dist={raw_dist_cm:.2f} cm "
        #     f"| ang_raw={det.angle_deg:.1f}° -> ang={raw_angle_deg:.2f}° | area={det.area} "
        #     f"| fov_max={max_fov_radius_cm:.1f} cm"
        # )

        if max_fov_radius_cm > 0.0 and raw_dist_cm > max_fov_radius_cm:
            # apprentice_process.log_py(
            #     f"   [!] Descartado por FOV: {raw_dist_cm:.2f} cm > {max_fov_radius_cm:.2f} cm"
            # )
            continue

        noisy_dist, noisy_angle = NoiseManager.aplicar_ruido(
            raw_dist_cm, raw_angle_deg, apprentice_process.noise_cfg
        )

        if callable(evaluator_ruido_fn):
            evaluator_ruido_fn(raw_angle_deg, raw_dist_cm, noisy_angle, noisy_dist)

        color_upper = str(getattr(det, 'color', '')).strip().upper()
        if color_upper in ("BLUE", "YELLOW"):
            yellow_blobs.append({'angle': noisy_angle, 'distance': noisy_dist, 'type': 2})
        elif color_upper == "RED":
            yellow_blobs.append({'angle': noisy_angle, 'distance': noisy_dist, 'type': 1})
        elif color_upper == "GREEN":
            green_blobs.append({'angle': noisy_angle, 'distance': noisy_dist})

    return yellow_blobs, green_blobs


# ============================================================================
# 3. GESTIÓN FÍSICA, SENSORIAL Y ACTIVE LEARNING (store_relative_positions)
# ============================================================================
def store_relative_positions(
    app,
    robots: dict,
    timer_tick: int,
    max_fov_radius_cm: float,
    active_learning,
    set_led_fn=None,
    tracker_printer=None,
):
    global motion_active, last_motion_marker, srt_ang_mark_ant
    global x_mark, y_mark, x_ant_r, y_ant_r, current_wait_ticks, obs_stop_flag
    global al_evasion_queue, al_pause_timer, srt_c1, MAX_WAIT_TICKS

    MAX_WAIT_TICKS = int(float(shared_config.MAX_WAIT_SECONDS) * float(shared_config.ticks_per_second))

    if apprentice_process.AP_1 == 1:
        if apprentice_process.UP_LOG_MODE >= 1 or apprentice_process.SRP_LOG_MODE >= 1:
            apprentice_process.log_py("\n\n\n===========================================================")
            apprentice_process.log_py(" [INICIO CICLO DE APRENDIZAJE] ")
            apprentice_process.log_py("===========================================================")
        apprentice_process.AP_1 = 0

    if tracker_printer is not None:
        tracker_printer.Print_tracker_trayectory_data("trajectory", "Qupa4", 0, 0)

    # Lectura de proximidad y colisiones (usa max_val para evitar dilución por promedio)
    prox_det_col = Sensors.proximidad(app, True)
    proximity = [
        float(prox_det_col['max_val']['valor']),
        float(prox_det_col['max_val']['angulo']),
    ]
    if proximity[0] < 1.0:
        app.srt_c1 = 0
        srt_c1 = 0
    else:
        if app.srt_c1 == 0:
            apprentice_process.log_py(" CHOQUE!!!!!!! ")
            app.srt_c1 += 1
            srt_c1 = app.srt_c1

    Utils.Temporizador_1(app, 20.0, apprentice_process.ticks_per_second)
    if not app.temp and callable(set_led_fn):
        set_led_fn(app, "black")

    # =========================================================================
    # FASE 0: EJECUCIÓN DE ODOMETRÍA, OBSTÁCULOS Y SUPERVIVENCIA (SP)
    # =========================================================================
    if app.motion_active:
        prox_det_sp = Sensors.proximidad(app, True)
        app.obs_stop_flag = False

        evadiendo_hacia_atras = (app.last_motion_marker[0] < 0)
        dir_max_val = 0.0
        dir_max_ang = 0.0
        for s in prox_det_sp['lista']:
            s_val = float(s['valor'])
            s_ang = float(s['angulo'])
            in_dir = (abs(s_ang) >= 135.0) if evadiendo_hacia_atras else (abs(s_ang) <= 45.0)
            if in_dir and s_val > dir_max_val:
                dir_max_val = s_val
                dir_max_ang = s_ang

        prox_data = [dir_max_val, dir_max_ang]
        is_object_critical = (dir_max_val > float(shared_config.SP_OBS_CRITICAL_THRESHOLD))

        if is_object_critical:
            app.obs_stop_flag = True

        if app.obs_stop_flag:
            app.current_wait_ticks += 1
            if app.current_wait_ticks > MAX_WAIT_TICKS:
                cur_ang_abort = _norm_rad(srt_ang_mark_ant + float(getattr(app, 'move_angle', 0.0)))
                dx_ab, dy_ab = math_helper.polarACartesianoPAR(
                    float(getattr(app, 'move_distance', 0.0)), cur_ang_abort
                )
                x_ant_r = x_ant_r + dx_ab
                y_ant_r = y_ant_r + dy_ab
                srt_ang_mark_ant = cur_ang_abort
                app.x_mark = x_ant_r
                app.y_mark = y_ant_r
                x_mark = app.x_mark
                y_mark = app.y_mark
                Move.r_move(app)
                Move.set_wheels_cm_s(app, 0.0, 0.0, apprentice_process.FOOTBOT_INTERWHEEL_DISTANCE)

                escape_dir = 1.0 if evadiendo_hacia_atras else -1.0
                app.last_motion_marker = [
                    escape_dir * float(apprentice_process.back_threshold) * float(apprentice_process.porcentaje),
                    0.0,
                    float(apprentice_process.d_speed),
                    float(apprentice_process.g_speed),
                ]
                app.current_wait_ticks = 0
                app.obs_stop_flag = False

                accion_str = "Avanzando" if escape_dir > 0 else "Retrocediendo"
                msg = f"EVADIENDO OBJETO FÍSICO | {accion_str} | Intensidad SP: {prox_data[0]:.2f}"
                change_al_state(app, "EVASION_SP", msg)
        else:
            app.current_wait_ticks = 0

        dyn_sd = (
            app.last_motion_marker[2]
            if len(app.last_motion_marker) > 2
            else float(apprentice_process.d_speed)
        )
        dyn_sg = (
            app.last_motion_marker[3]
            if len(app.last_motion_marker) > 3
            else float(apprentice_process.g_speed)
        )

        pre_move_c1 = int(getattr(app, 'c1', 0))
        _, _, cur_move_dist, cur_move_ang = Move.move(
            app,
            app.last_motion_marker[0],
            app.last_motion_marker[1],
            dyn_sd,
            dyn_sg,
            timer_tick,
            app.obs_stop_flag,
        )
        post_move_c1 = int(getattr(app, 'c1', 0))
    else:
        pre_move_c1 = -1
        post_move_c1 = -1
        app.current_wait_ticks = 0
        cur_move_dist = 0.0
        cur_move_ang = 0.0

    # =========================================================================
    # FASE A: Recolección y Ruido
    # =========================================================================
    eval_ruido_fn = (
        tracker_printer.evaluator_ruido
        if (tracker_printer is not None and tracker_printer.enable_eval_ruido)
        else None
    )
    yellow_blobs, green_blobs = collect_omnidirectional_blobs(
        app, robots, max_fov_radius_cm, eval_ruido_fn
    )

    # =========================================================================
    # FASE A.5: CORRECCIÓN DE ODOMETRÍA (EXCLUSIVAMENTE DESDE LO QUE DEVUELVE Move.move)
    # =========================================================================
    obs_ang_offset_global = _norm_rad(srt_ang_mark_ant + float(cur_move_ang))
    dx_mov_cm, dy_mov_cm = math_helper.polarACartesianoPAR(
        float(cur_move_dist), obs_ang_offset_global
    )
    app.x_mark = x_ant_r + dx_mov_cm
    app.y_mark = y_ant_r + dy_mov_cm
    x_mark = app.x_mark
    y_mark = app.y_mark

    was_moving_this_tick = bool(app.motion_active)
    was_turning_this_tick = was_moving_this_tick and (pre_move_c1 == 0 or post_move_c1 == 0)
    turn_just_finished = was_moving_this_tick and (pre_move_c1 == 0 and post_move_c1 != 0)

    if app.motion_active and app.c1 == 2:
        x_ant_r = app.x_mark
        y_ant_r = app.y_mark
        srt_ang_mark_ant = obs_ang_offset_global
        app.motion_active = False
        app.current_wait_ticks = 0
        if not shared_config.PAUSE_OBS_ONLY_ON_TURN or turn_just_finished:
            app.al_camera_settle_ticks = max(0, int(shared_config.AL_CAMERA_SETTLE_TICKS))
        Move.r_move(app)
        Move.set_wheels_cm_s(app, 0.0, 0.0, apprentice_process.FOOTBOT_INTERWHEEL_DISTANCE)
        change_al_state(app, "IDLE", "")
    elif shared_config.PAUSE_OBS_ONLY_ON_TURN and turn_just_finished:
        app.al_camera_settle_ticks = max(0, int(shared_config.AL_CAMERA_SETTLE_TICKS))

    settle_ticks = int(getattr(app, 'al_camera_settle_ticks', 0))
    active_pause_cond = was_turning_this_tick if shared_config.PAUSE_OBS_ONLY_ON_TURN else (was_moving_this_tick or app.motion_active)
    prev_paused = bool(getattr(app, '_al_was_paused_prev_tick', False))

    if shared_config.PAUSE_OBS_DURING_MOTION and (active_pause_cond or settle_ticks > 0):
        pause_recording = True
        if not active_pause_cond and settle_ticks > 0:
            app.al_camera_settle_ticks = settle_ticks - 1
    else:
        pause_recording = False

    just_resumed_from_pause = (prev_paused and not pause_recording)
    app._al_was_paused_prev_tick = pause_recording

    motion_active = app.motion_active
    last_motion_marker = app.last_motion_marker
    current_wait_ticks = app.current_wait_ticks
    obs_stop_flag = app.obs_stop_flag

    # =========================================================================
    # EMPAQUETADO DE DATOS FÍSICOS Y LLAMADO A apprentice_process
    # =========================================================================
    datos_fisicos = {
        'yellow_blobs'            : yellow_blobs,
        'green_blobs'             : green_blobs,
        'obs_ang_offset_global'   : obs_ang_offset_global,
        'x_mark'                  : app.x_mark,
        'y_mark'                  : app.y_mark,
        'pause_recording'         : pause_recording,
        'just_resumed_from_pause' : just_resumed_from_pause,
    }

    updated_anterior_indices, timeout_occurred = (
        apprentice_process.procesar_datos_logicos_y_reconstruccion(datos_fisicos)
    )

    if timeout_occurred:
        return

    # =========================================================================
    # FASE E: CÁLCULO Y DECISIÓN DE MOVIMIENTO (ACTIVE LEARNING)
    # =========================================================================
    if active_learning is not None:
        al_result = active_learning.process(
            obs_ang_offset_global, updated_anterior_indices, app.x, app.y
        )

        if al_result:
            use_ir_al = bool(shared_config.AL_USE_IR_EVASION)
            if use_ir_al:
                prox_det_al = Sensors.proximidad(app, True)
                prox_data = [
                    float(prox_det_al['max_val']['valor']),
                    float(prox_det_al['max_val']['angulo']),
                ]
                is_prox_critical = (prox_data[0] > al_result['prox_threshold'])
            else:
                prox_data = [0.0, 0.0]
                is_prox_critical = False

            is_cam_critical = (al_result['closest_dist'] < al_result['front_threshold'])

            is_evading = app.al_current_state in (
                "EVASION_VISUAL",
                "EVASION_CIEGA",
                "EVASION_LATERAL",
            )
            override_normal_move = False

            # Si el peligro desapareció, cancelar cualquier cuenta regresiva de espera de evasión
            if not (is_prox_critical or is_cam_critical):
                if getattr(app, 'al_evasion_wait_ticks', 0) > 0:
                    app.al_evasion_wait_ticks = 0
                    if app.al_current_state == "ESPERANDO_EVASION":
                        change_al_state(app, "IDLE", "", finish_reason="Maestro despejado durante espera")

            # 1. DETENER MOVIMIENTO SI HAY UNA EMERGENCIA NUEVA (Y no estamos ya evadiendo)
            if (is_prox_critical or is_cam_critical) and app.motion_active and not is_evading:
                x_ant_r = app.x_mark
                y_ant_r = app.y_mark
                srt_ang_mark_ant = obs_ang_offset_global
                app.motion_active = False
                app.al_camera_settle_ticks = max(0, int(shared_config.AL_CAMERA_SETTLE_TICKS))
                Move.r_move(app)
                Move.set_wheels_cm_s(app, 0.0, 0.0, apprentice_process.FOOTBOT_INTERWHEEL_DISTANCE)
                app.al_evasion_queue.clear()
                app.al_pause_timer = 0
                app.al_evasion_wait_ticks = 0

            # 2. GENERACIÓN DE RUTAS DE ESCAPE (Si estamos detenidos y no hay nada encolado)
            if (is_prox_critical or is_cam_critical) and len(app.al_evasion_queue) == 0 and not app.motion_active:
                override_normal_move = True

                ev_wait_s = float(shared_config.AL_EVASION_WAIT_SECONDS)
                ev_wait_total = max(0, int(round(ev_wait_s * float(apprentice_process.ticks_per_second))))
                ev_wait_rem = int(getattr(app, 'al_evasion_wait_ticks', 0))

                # Pausa de verificación antes de evadir (ej: 2.0 s)
                if ev_wait_total > 0 and app.al_current_state != "ESPERANDO_EVASION":
                    app.al_evasion_wait_ticks = ev_wait_total
                    change_al_state(
                        app,
                        "ESPERANDO_EVASION",
                        f"Esperando {ev_wait_s:.1f}s antes de evadir (Dist: {al_result['closest_dist']:.1f} cm)",
                    )
                elif ev_wait_rem > 1:
                    app.al_evasion_wait_ticks = ev_wait_rem - 1
                else:
                    app.al_evasion_wait_ticks = 0
                    straight_only = bool(shared_config.AL_EVASION_STRAIGHT_ONLY)

                    is_sandwich = False
                    if is_prox_critical and is_cam_critical:
                        diff = abs(al_result['closest_angle'] - prox_data[1])
                        if 90.0 < diff < 270.0:
                            is_sandwich = True

                    if is_sandwich:
                        # REGLA C: Sándwich -> Evasión Lateral (90° respecto a la cámara)
                        escape_ang = al_result['closest_angle'] + 90.0
                        app.al_evasion_queue.append({
                            'dist': al_result['back_threshold'],
                            'ang': escape_ang,
                            'sp_d': float(apprentice_process.d_speed),
                            'sp_g': float(apprentice_process.g_speed),
                            'msg': "Evasión Lateral (Sándwich)",
                            'state': "EVASION_LATERAL",
                        })

                    elif is_cam_critical:
                        if straight_only:
                            # Evasión recta sin girar: retrocede si el maestro está al frente, avanza si está atrás
                            c_ang = float(al_result['closest_angle'])
                            ev_dist = -abs(float(al_result['back_threshold'])) if abs(c_ang) <= 90.0 else abs(float(al_result['back_threshold']))
                            dir_lbl = "Retrocediendo" if ev_dist < 0 else "Avanzando"
                            app.al_evasion_queue.append({
                                'dist': ev_dist,
                                'ang': 0.0,
                                'sp_d': float(apprentice_process.d_speed),
                                'sp_g': float(apprentice_process.g_speed),
                                'msg': f"Evasión Visual Recta ({dir_lbl}, sin giro)",
                                'state': "EVASION_VISUAL",
                            })
                        else:
                            # REGLA A clásica: Evasión Visual girando hacia el lado opuesto
                            escape_ang = (
                                (al_result['closest_angle'] - 180.0)
                                if al_result['closest_angle'] > 0
                                else (al_result['closest_angle'] + 180.0)
                            )
                            app.al_evasion_queue.append({
                                'dist': al_result['back_threshold'],
                                'ang': escape_ang,
                                'sp_d': float(apprentice_process.d_speed),
                                'sp_g': float(apprentice_process.g_speed),
                                'msg': "Evasión Visual (Cámara)",
                                'state': "EVASION_VISUAL",
                            })

                    elif is_prox_critical:
                        # REGLA B: Solo Proximidad -> Evasión Ciega en 2 Pasos
                        sign_val = -1.0 if prox_data[1] >= 0.0 else 1.0
                        ang_1 = 45.0 * sign_val
                        ang_2 = -45.0 * sign_val
                        base_escape = 180.0 if abs(prox_data[1]) <= 90.0 else 0.0

                        app.al_evasion_queue.append({
                            'dist': al_result['back_threshold'],
                            'ang': base_escape + ang_1,
                            'sp_d': float(apprentice_process.d_speed),
                            'sp_g': float(apprentice_process.g_speed),
                            'msg': "Evasión Ciega P1",
                            'state': "EVASION_CIEGA",
                        })
                        app.al_evasion_queue.append({
                            'dist': al_result['back_threshold'],
                            'ang': ang_2,
                            'sp_d': float(apprentice_process.d_speed),
                            'sp_g': float(apprentice_process.g_speed),
                            'msg': "Evasión Ciega P2",
                            'state': "EVASION_CIEGA",
                        })

            # REGLA 4 / 3.a.2: Verificación de Solapamiento con el Centroide
            if not override_normal_move and al_result.get('is_centroid') and al_result.get('should_move'):
                is_overlapping = False
                for k, data in apprentice_process.srt_anterior_data.items():
                    if updated_anterior_indices.get(k) and data.get('distance') is not None:
                        r_x, r_y = math_helper.polarACartesianoPAR(
                            float(data['distance']), float(data['angle']) * (math.pi / 180.0)
                        )
                        dist_c_to_r = math.hypot(al_result['target_x'] - r_x, al_result['target_y'] - r_y)
                        if dist_c_to_r < 15.0:
                            is_overlapping = True
                            break

                if is_overlapping:
                    change_al_state(
                        app, "ESPERANDO_DESPEJE", "Centroide solapado con robot. Modo estático."
                    )
                    override_normal_move = True

            # 3. EJECUTOR DE COLA DE EVASIÓN Y PAUSAS
            if app.al_pause_timer > 0 and not app.motion_active:
                app.al_pause_timer -= 1

            elif not app.motion_active and len(app.al_evasion_queue) > 0:
                next_step = app.al_evasion_queue.pop(0)
                ev_ang  = float(next_step['ang'])
                ev_dist = float(next_step['dist'])

                while ev_ang > 180.0:
                    ev_ang -= 360.0
                while ev_ang < -180.0:
                    ev_ang += 360.0

                if ev_ang > 90.0:
                    ev_ang -= 180.0
                    ev_dist = -ev_dist
                elif ev_ang < -90.0:
                    ev_ang += 180.0
                    ev_dist = -ev_dist

                app.motion_active = True
                app.last_motion_marker = [ev_dist, ev_ang, next_step['sp_d'], next_step['sp_g']]
                change_al_state(app, next_step['state'], next_step['msg'])
                Move.r_move(app)

            # 4. MOVIMIENTO NORMAL Y DESVÍOS (Solo si no hay emergencias ni solapamientos)
            elif not override_normal_move and not app.motion_active and al_result.get('should_move'):
                if al_result.get('pause_ticks', 0) > 0:
                    app.al_pause_timer = int(al_result['pause_ticks'])
                else:
                    path_blocked = False
                    if al_result.get('is_centroid'):
                        t_len = float(al_result['target_dist'])
                        for k, data in apprentice_process.srt_anterior_data.items():
                            if (
                                updated_anterior_indices.get(k)
                                and data.get('distance') is not None
                                and float(data['distance']) < t_len
                            ):
                                r_ang_rad = float(data['angle']) * (math.pi / 180.0)
                                t_ang_rad = float(al_result['target_angle']) * (math.pi / 180.0)
                                angle_diff = r_ang_rad - t_ang_rad
                                p = float(data['distance']) * math.cos(angle_diff)
                                if 0.0 < p < t_len:
                                    dist_to_path = abs(float(data['distance']) * math.sin(angle_diff))
                                    if dist_to_path < (float(al_result['front_threshold']) * 0.8):
                                        path_blocked = True
                                        break

                    if path_blocked:
                        app.al_evasion_queue.append({
                            'dist': float(al_result['target_dist']) / 2.0,
                            'ang': float(al_result['target_angle']) + 45.0,
                            'sp_d': float(apprentice_process.d_speed),
                            'sp_g': float(apprentice_process.g_speed),
                            'msg': "Parada Extra: Rodeando bloqueo",
                            'state': "CALCULANDO_DESVIO",
                        })
                        change_al_state(app, "CALCULANDO_DESVIO", "Ruta bloqueada, encolando desvío.")
                    else:
                        opt_ang  = float(al_result['target_angle'])
                        opt_dist = float(al_result['target_dist']) * float(apprentice_process.porcentaje)

                        if opt_ang > 90.0:
                            opt_ang -= 180.0
                            opt_dist = -opt_dist
                        elif opt_ang < -90.0:
                            opt_ang += 180.0
                            opt_dist = -opt_dist

                        # Filtro global de giros mínimos en Active Learning (todos los métodos):
                        # si hay avance/retroceso y el ángulo es menor al umbral, se omite el giro.
                        min_turn_deg = float(getattr(shared_config, 'AL_MIN_TURN_ANGLE_DEG', 20.0))
                        if abs(opt_dist) > 1e-3 and abs(opt_ang) < min_turn_deg:
                            opt_ang = 0.0

                        app.motion_active = True
                        app.last_motion_marker = [
                            opt_dist,
                            opt_ang,
                            float(al_result['speed_d']),
                            float(al_result['speed_g']),
                        ]
                        change_al_state(app, al_result['state_name'], al_result['state_msg'])
                        Move.r_move(app)

            motion_active = app.motion_active
            last_motion_marker = app.last_motion_marker
            al_evasion_queue = app.al_evasion_queue
            al_pause_timer = app.al_pause_timer


# ============================================================================
# 4. FUNCIONES DE RESET DEL OBSERVADOR (resetOBS, soft_reset_observer)
# ============================================================================
def resetOBS(app, set_led_fn=None):
    global srt_c1, srt_ang_mark_ant, x_mark, y_mark, x_ant_r, y_ant_r
    global last_motion_marker, motion_active, current_wait_ticks, obs_stop_flag
    global al_evasion_queue, al_pause_timer

    srt_c1 = 0
    srt_ang_mark_ant = 0.0
    x_mark, y_mark, x_ant_r, y_ant_r = 0.0, 0.0, 0.0, 0.0

    last_motion_marker  = [0.0, 0.0, float(apprentice_process.d_speed), float(apprentice_process.g_speed)]
    motion_active       = False
    current_wait_ticks  = 0
    obs_stop_flag       = False
    al_evasion_queue    = []
    al_pause_timer      = 0

    app.srt_c1 = 0
    app.x_mark = 0.0
    app.y_mark = 0.0
    app.last_motion_marker = list(last_motion_marker)
    app.motion_active = False
    app.current_wait_ticks = 0
    app.obs_stop_flag = False
    app.al_evasion_queue = []
    app.al_pause_timer = 0
    app.al_evasion_wait_ticks = 0
    app.posiciones_guardadas = {}
    app.indice = 1
    app.PI_end = False
    app.PI_counter_seg = 0

    apprentice_process.c4 = 0

    if callable(set_led_fn):
        set_led_fn(app, "black")
    Utils.r_Temporizador_1(app)
    Utils.r_Temporizador_2(app)
    Move.r_move(app)


def soft_reset_observer(app, set_led_fn=None):
    resetOBS(app, set_led_fn)
    apprentice_process.soft_reset_observer_logic()
    app.cycle_origin_x = app.x
    app.cycle_origin_y = app.y
    app.cycle_origin_yaw = app.yaw
    if hasattr(ActiveLearning, "reset_history"):
        ActiveLearning.reset_history()
    change_al_state(app, "IDLE", "Fin del Random Walk, volviendo a observar")


class ApprenticeEntries:
    change_al_state               = staticmethod(change_al_state)
    distance_px_to_cm             = staticmethod(distance_px_to_cm)
    update_camera_detections      = staticmethod(update_camera_detections)
    collect_omnidirectional_blobs = staticmethod(collect_omnidirectional_blobs)
    store_relative_positions      = staticmethod(store_relative_positions)
    resetOBS                      = staticmethod(resetOBS)
    soft_reset_observer           = staticmethod(soft_reset_observer)