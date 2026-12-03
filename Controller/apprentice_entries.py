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
    "qupa_AE": {
        0: CAM_CALIB_POINTS_PX_CM,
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
    # Mapa polar 2D completo de alta resolución para qupa_48 (24 ángulos cada 15°, 8..80 cm):
    # Generado desde barrido 360° en 22 paradas (6,700+ muestras) con ajuste armónico circular + PAVA monótono.
    # Error mediano = 0.96 cm | MAE global = 1.59 cm (<=45 cm: 1.10 cm; >45 cm: 1.91 cm).
    "qupa_48": {
        -180: [(77.25, 8.0), (82.91, 13.0), (89.69, 18.0), (92.74, 23.0), (94.58, 28.0), (95.99, 32.0), (96.69, 38.0), (97.05, 43.0), (97.94, 48.0), (99.03, 53.0), (99.54, 58.0), (99.81, 60.0), (100.27, 63.0), (100.37, 66.0), (100.84, 68.0), (101.11, 70.0), (101.30, 72.0), (101.55, 75.0), (101.78, 78.0), (102.48, 80.0)],
        -165: [(77.42, 8.0), (83.66, 13.0), (90.28, 18.0), (93.34, 23.0), (95.21, 28.0), (96.54, 32.0), (97.09, 38.0), (97.53, 43.0), (98.38, 48.0), (99.55, 53.0), (99.99, 58.0), (100.24, 60.0), (100.73, 63.0), (100.89, 66.0), (101.30, 68.0), (101.60, 70.0), (101.93, 72.0), (102.05, 75.0), (102.77, 78.0), (103.16, 80.0)],
        -150: [(77.64, 8.0), (84.22, 13.0), (90.67, 18.0), (93.82, 23.0), (95.71, 28.0), (97.05, 32.0), (97.33, 38.0), (97.93, 43.0), (98.81, 48.0), (100.02, 53.0), (100.44, 58.0), (100.67, 60.0), (101.14, 63.0), (101.40, 66.0), (101.72, 68.0), (102.00, 70.0), (102.48, 74.0), (103.86, 79.0)],
        -135: [(77.91, 8.0), (84.47, 13.0), (90.89, 18.0), (94.12, 23.0), (96.03, 28.0), (97.47, 35.0), (98.22, 43.0), (99.22, 48.0), (100.40, 53.0), (100.86, 58.0), (101.06, 60.0), (101.46, 63.0), (101.83, 66.0), (102.06, 68.0), (102.29, 70.0), (102.82, 74.0), (104.63, 79.0)],
        -120: [(78.18, 8.0), (84.44, 13.0), (90.99, 18.0), (94.31, 23.0), (96.23, 28.0), (97.71, 35.0), (98.42, 43.0), (99.58, 48.0), (100.68, 53.0), (101.21, 58.0), (101.40, 60.0), (101.61, 62.0), (101.79, 64.0), (102.14, 66.0), (102.30, 68.0), (102.50, 70.0), (102.93, 72.0), (103.02, 74.0), (103.15, 76.0), (105.10, 79.0)],
        -105: [(78.40, 8.0), (84.27, 13.0), (91.10, 18.0), (94.44, 23.0), (96.38, 28.0), (97.94, 35.0), (98.55, 43.0), (99.88, 48.0), (100.90, 53.0), (101.49, 58.0), (101.68, 60.0), (101.76, 62.0), (102.05, 64.0), (102.33, 66.0), (102.49, 68.0), (102.66, 70.0), (102.98, 72.0), (103.18, 74.0), (103.34, 76.0), (105.20, 79.0)],
         -90: [(78.50, 8.0), (84.15, 13.0), (91.23, 18.0), (94.58, 23.0), (96.57, 28.0), (98.18, 35.0), (98.64, 43.0), (100.11, 48.0), (101.08, 53.0), (101.68, 58.0), (101.91, 61.0), (102.28, 64.0), (102.44, 66.0), (102.65, 68.0), (102.82, 70.0), (103.03, 72.0), (103.32, 74.0), (103.49, 76.0), (104.98, 79.0)],
         -75: [(78.38, 8.0), (84.19, 13.0), (91.37, 18.0), (94.70, 23.0), (96.78, 28.0), (98.38, 35.0), (98.72, 43.0), (100.25, 48.0), (101.23, 53.0), (101.79, 58.0), (102.01, 60.0), (102.13, 62.0), (102.48, 65.0), (102.81, 68.0), (102.97, 70.0), (103.14, 72.0), (103.45, 74.0), (103.62, 76.0), (104.58, 79.0)],
         -60: [(78.00, 8.0), (84.38, 13.0), (91.40, 18.0), (94.74, 23.0), (96.94, 28.0), (98.43, 32.0), (98.51, 38.0), (98.76, 43.0), (100.27, 48.0), (101.34, 53.0), (101.81, 58.0), (102.01, 60.0), (102.28, 62.0), (102.54, 65.0), (102.94, 68.0), (103.07, 70.0), (103.28, 72.0), (103.55, 74.0), (103.71, 76.0), (104.19, 79.0)],
         -45: [(77.37, 8.0), (84.58, 13.0), (91.25, 18.0), (94.62, 23.0), (96.92, 28.0), (98.25, 32.0), (98.49, 38.0), (98.74, 43.0), (100.16, 48.0), (101.35, 53.0), (101.72, 58.0), (101.89, 60.0), (102.31, 62.0), (102.50, 65.0), (102.99, 68.0), (103.08, 70.0), (103.37, 72.0), (103.56, 74.0), (103.72, 76.0), (103.83, 78.0), (103.98, 80.0)],
         -30: [(76.62, 8.0), (84.62, 13.0), (90.88, 18.0), (94.30, 23.0), (96.66, 28.0), (97.96, 32.0), (98.20, 38.0), (98.61, 43.0), (99.93, 48.0), (101.23, 53.0), (101.54, 58.0), (101.64, 60.0), (102.15, 62.0), (102.34, 65.0), (102.91, 69.0), (103.31, 72.0), (103.46, 74.0), (103.61, 77.0), (103.87, 80.0)],
         -15: [(75.93, 8.0), (84.37, 13.0), (90.37, 18.0), (93.83, 23.0), (96.18, 28.0), (97.60, 32.0), (97.69, 38.0), (98.37, 43.0), (99.61, 48.0), (100.98, 53.0), (101.29, 59.0), (101.82, 62.0), (102.07, 65.0), (102.64, 69.0), (103.05, 72.0), (103.26, 75.0), (103.45, 78.0), (103.81, 80.0)],
           0: [(75.51, 8.0), (83.83, 13.0), (89.86, 18.0), (93.31, 23.0), (95.60, 28.0), (97.16, 35.0), (98.04, 43.0), (99.24, 48.0), (100.62, 53.0), (100.94, 59.0), (101.37, 62.0), (101.63, 64.0), (101.77, 66.0), (102.19, 68.0), (102.30, 70.0), (102.62, 72.0), (102.88, 75.0), (103.20, 78.0), (103.67, 80.0)],
          15: [(75.47, 8.0), (83.12, 13.0), (89.46, 18.0), (92.85, 23.0), (95.06, 28.0), (96.71, 35.0), (97.67, 43.0), (98.86, 48.0), (100.21, 53.0), (100.60, 59.0), (100.90, 62.0), (101.18, 64.0), (101.41, 66.0), (101.70, 68.0), (101.88, 70.0), (102.11, 72.0), (102.42, 75.0), (102.82, 78.0), (103.36, 80.0)],
          30: [(75.82, 8.0), (82.44, 13.0), (89.23, 18.0), (92.54, 23.0), (94.68, 28.0), (96.34, 35.0), (97.31, 43.0), (98.49, 48.0), (99.82, 53.0), (100.28, 59.0), (100.50, 62.0), (100.77, 64.0), (101.04, 66.0), (101.22, 68.0), (101.47, 70.0), (101.62, 72.0), (101.97, 75.0), (102.34, 78.0), (102.86, 80.0)],
          45: [(76.42, 8.0), (81.93, 13.0), (89.11, 18.0), (92.36, 23.0), (94.47, 28.0), (96.04, 35.0), (96.98, 43.0), (98.14, 48.0), (99.46, 53.0), (100.00, 59.0), (100.20, 62.0), (100.43, 64.0), (100.70, 66.0), (100.82, 68.0), (101.08, 70.0), (101.25, 72.0), (101.57, 75.0), (101.85, 78.0), (102.24, 80.0)],
          60: [(77.07, 8.0), (81.62, 13.0), (89.01, 18.0), (92.24, 23.0), (94.36, 28.0), (95.77, 35.0), (96.69, 43.0), (97.83, 48.0), (99.15, 53.0), (99.75, 59.0), (99.97, 62.0), (100.16, 64.0), (100.40, 66.0), (100.52, 68.0), (100.72, 70.0), (100.98, 72.0), (101.24, 75.0), (101.43, 78.0), (101.65, 80.0)],
          75: [(77.59, 8.0), (81.48, 13.0), (88.82, 18.0), (92.08, 23.0), (94.23, 28.0), (95.38, 32.0), (95.60, 38.0), (96.42, 43.0), (97.54, 48.0), (98.86, 53.0), (99.51, 59.0), (99.76, 62.0), (99.93, 64.0), (100.14, 66.0), (100.30, 68.0), (100.39, 70.0), (100.77, 72.0), (100.97, 75.0), (101.17, 79.0)],
          90: [(77.84, 8.0), (81.40, 13.0), (88.53, 18.0), (91.85, 23.0), (94.01, 28.0), (95.01, 32.0), (95.42, 38.0), (96.18, 43.0), (97.29, 48.0), (98.57, 53.0), (99.27, 59.0), (99.54, 62.0), (99.73, 64.0), (99.90, 66.0), (100.11, 69.0), (100.56, 72.0), (100.75, 75.0), (100.95, 79.0)],
         105: [(77.84, 8.0), (81.31, 13.0), (88.21, 18.0), (91.58, 23.0), (93.70, 28.0), (94.72, 32.0), (95.26, 38.0), (96.00, 43.0), (97.11, 48.0), (98.31, 53.0), (99.06, 59.0), (99.32, 62.0), (99.56, 64.0), (99.69, 66.0), (99.93, 69.0), (100.34, 72.0), (100.58, 75.0), (100.76, 78.0), (100.95, 80.0)],
         120: [(77.65, 8.0), (81.24, 13.0), (88.01, 18.0), (91.38, 23.0), (93.43, 28.0), (94.60, 32.0), (95.21, 38.0), (95.91, 43.0), (97.03, 48.0), (98.12, 53.0), (98.86, 58.0), (98.99, 60.0), (99.17, 62.0), (99.44, 64.0), (99.54, 66.0), (99.85, 69.0), (100.16, 72.0), (100.42, 74.0), (100.59, 77.0), (101.07, 80.0)],
         135: [(77.41, 8.0), (81.30, 13.0), (88.07, 18.0), (91.37, 23.0), (93.33, 28.0), (94.69, 32.0), (95.35, 38.0), (95.98, 43.0), (97.07, 48.0), (98.08, 53.0), (98.81, 58.0), (99.00, 60.0), (99.17, 62.0), (99.48, 65.0), (99.90, 69.0), (100.11, 72.0), (100.46, 74.0), (100.57, 77.0), (101.27, 80.0)],
         150: [(77.24, 8.0), (81.60, 13.0), (88.43, 18.0), (91.62, 23.0), (93.51, 28.0), (94.99, 32.0), (95.70, 38.0), (96.21, 43.0), (97.25, 48.0), (98.23, 53.0), (98.90, 58.0), (99.15, 60.0), (99.37, 62.0), (99.61, 65.0), (100.13, 69.0), (100.29, 72.0), (100.70, 76.0), (101.56, 80.0)],
         165: [(77.18, 8.0), (82.16, 13.0), (89.02, 18.0), (92.12, 23.0), (93.96, 28.0), (95.45, 32.0), (96.19, 38.0), (96.59, 43.0), (97.55, 48.0), (98.56, 53.0), (99.16, 58.0), (99.43, 60.0), (99.77, 62.0), (99.90, 65.0), (100.41, 68.0), (100.60, 70.0), (100.71, 72.0), (101.07, 76.0), (101.95, 80.0)],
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