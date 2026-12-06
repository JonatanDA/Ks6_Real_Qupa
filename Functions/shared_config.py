# Variante: Ks6 Real Qupa (sin Gazebo, sin /odom global, move lazo abierto por tiempo)
# Archivo: Ks6/Functions/shared_config.py
# Ubicación: ~/sim_ws_qupa/Ks6/Functions/shared_config.py
# Descripción:
#   Módulo puente de configuración y enlace de variables para Ks6.
#   Toma los valores definidos en el controlador principal activo (Ks6_master_controller
#   o Ks6_apprentice_controller) y solo usa valores de respaldo ("or default" estilo Lua)
#   cuando una variable no fue definida en el controlador principal o al importar aislado.

import sys

sys.modules["Functions.shared_config"] = sys.modules[__name__]
sys.modules["shared_config"] = sys.modules[__name__]

_CONTROLLER_MODULE_NAMES = (
    "Ks6_apprentice_controller",
    "Controller.Ks6_apprentice_controller",
    "Ks6_master_controller",
    "Controller.Ks6_master_controller",
)


def get_active_controller_module():
    """Retorna el módulo del controlador principal activo en este proceso (Maestro o Aprendiz)."""
    for mod_name in _CONTROLLER_MODULE_NAMES:
        mod = sys.modules.get(mod_name)
        if mod is not None:
            return mod
    return None


def get_controller_var(name: str, default=None):
    """
    Equivalente en Python al patrón de Lua `var = var or default`, pero respetando
    valores numéricos cero (0, 0.0) y booleanos (False) definidos en el controlador.
    """
    ctrl = get_active_controller_module()
    if ctrl is not None and hasattr(ctrl, name):
        val = getattr(ctrl, name)
        if val is not None:
            return val
    return default


# ============================================================================
# 1. ACTIVE LEARNING, EVASIÓN Y SUPERVIVENCIA (Heredadas del Controlador)
# ============================================================================
ENABLE_ACTIVE_LEARNING              = bool(get_controller_var("ENABLE_ACTIVE_LEARNING", True))
ACTIVE_LEARNING_METHOD              = str(get_controller_var("ACTIVE_LEARNING_METHOD", "centroide_threshold"))
front_threshold                     = get_controller_var("front_threshold", 20)
back_threshold                      = get_controller_var("back_threshold", 20)
max_tracking_distance               = get_controller_var("max_tracking_distance", 20)
porcentaje                          = get_controller_var("porcentaje", 1.0)

ENABLE_ANGLE_ALIGN                  = bool(get_controller_var("ENABLE_ANGLE_ALIGN", True))
ALIGN_ANGLE_THRESHOLD               = float(get_controller_var("ALIGN_ANGLE_THRESHOLD", 30.0))
ALIGN_STEP_ANGLE                    = float(get_controller_var("ALIGN_STEP_ANGLE", 30.0))
AL_MIN_TURN_ANGLE_DEG               = float(get_controller_var("AL_MIN_TURN_ANGLE_DEG", 20.0))

AL_USE_IR_EVASION                   = bool(get_controller_var("AL_USE_IR_EVASION", False))
AL_EVASION_WAIT_SECONDS             = float(get_controller_var("AL_EVASION_WAIT_SECONDS", 2.0))
AL_EVASION_STRAIGHT_ONLY            = bool(get_controller_var("AL_EVASION_STRAIGHT_ONLY", True))

PAUSE_OBS_DURING_MOTION             = bool(get_controller_var("PAUSE_OBS_DURING_MOTION", True))
PAUSE_OBS_ONLY_ON_TURN              = bool(get_controller_var("PAUSE_OBS_ONLY_ON_TURN", True))
AL_CAMERA_SETTLE_TICKS              = int(get_controller_var("AL_CAMERA_SETTLE_TICKS", 2))

AL_SMOOTH_TICKS                     = int(get_controller_var("AL_SMOOTH_TICKS", 2))
AL_SMOOTH_METHOD                    = str(get_controller_var("AL_SMOOTH_METHOD", "median"))
PAUSE_TICKS_ON_CHANGE               = int(get_controller_var("PAUSE_TICKS_ON_CHANGE", 0))
PROX_CRITICAL_THRESHOLD             = float(get_controller_var("PROX_CRITICAL_THRESHOLD", 0.85))
SP_OBS_CRITICAL_THRESHOLD           = float(get_controller_var("SP_OBS_CRITICAL_THRESHOLD", 0.90))
MAX_WAIT_SECONDS                    = float(get_controller_var("MAX_WAIT_SECONDS", 2.0))

# Parámetros específicos de métodos de Active Learning (CamposVectoriales, Centroide_basic, Centroide_PID)
CV_M_MAX_DIST                       = float(get_controller_var("CV_M_MAX_DIST", 65.0))
CV_PUSH_LIMIT                       = float(get_controller_var("CV_PUSH_LIMIT", 32.0))
CV_NEUTRAL_ZONE                     = float(get_controller_var("CV_NEUTRAL_ZONE", 8.0))
CV_N_CRIT_DIST                      = float(get_controller_var("CV_N_CRIT_DIST", 15.0))
CV_K_FORCE                          = float(get_controller_var("CV_K_FORCE", 0.65))
CV_MIN_FORCE_IGNORE                 = float(get_controller_var("CV_MIN_FORCE_IGNORE", 10.0))
CV_MAX_STEP_CM                      = float(get_controller_var("CV_MAX_STEP_CM", 20.0))
CV_VECTOR_CHANGE_TOL                = float(get_controller_var("CV_VECTOR_CHANGE_TOL", 15.0))
TARGET_REACH_TOLERANCE              = float(get_controller_var("TARGET_REACH_TOLERANCE", 15.0))
PID_KP                              = float(get_controller_var("PID_KP", 0.8))
PID_KI                              = float(get_controller_var("PID_KI", 0.01))
PID_KD                              = float(get_controller_var("PID_KD", 0.1))
PID_TARGET_DIST                     = float(get_controller_var("PID_TARGET_DIST", 0.0))
PID_TOLERANCE                       = float(get_controller_var("PID_TOLERANCE", 10.0))
PID_MAX_OUTPUT                      = float(get_controller_var("PID_MAX_OUTPUT", 25.0))
PID_MIN_OUTPUT                      = float(get_controller_var("PID_MIN_OUTPUT", 0.0))

# ============================================================================
# 2. VELOCIDADES, TIEMPOS Y LÍMITES FÍSICOS (Heredadas del Controlador)
# ============================================================================
ticks_per_second                    = get_controller_var("ticks_per_second", 5)
max_time                            = get_controller_var("max_time", 5000 * ticks_per_second)
d_speed                             = get_controller_var("d_speed", 8.0)
g_speed                             = get_controller_var("g_speed", 44.0)
factor_vel                          = get_controller_var("factor_vel", 1.3)
speed_dem                           = get_controller_var("speed_dem", 3.75)
speed_dem_g                         = get_controller_var("speed_dem_g", 40.0)
MAX_LINEAR_SPEED_CM_S               = get_controller_var("MAX_LINEAR_SPEED_CM_S", 8.0)       # 0.08 m/s
MAX_ANGULAR_SPEED_RAD_S             = get_controller_var("MAX_ANGULAR_SPEED_RAD_S", 0.776)   # ~44.46 deg/s
distance_factor                     = get_controller_var("distance_factor", 1)
SMART_MASTERS                       = get_controller_var("SMART_MASTERS", True)

# ============================================================================
# 3. IMITACIÓN, PACIENCIA Y EXPLORACIÓN (Heredadas del Controlador)
# ============================================================================
IMITATION_METHOD                    = str(get_controller_var("IMITATION_METHOD", "jonatan")).strip().lower()
IMITATION_START_ANGLE_DEG           = float(get_controller_var("IMITATION_START_ANGLE_DEG", 0.0))
RETURN_TO_ORIGIN_BEFORE_IMITATION   = bool(get_controller_var("RETURN_TO_ORIGIN_BEFORE_IMITATION", False))
MIN_SEGMENTS_BEHAVIOR               = int(get_controller_var("MIN_SEGMENTS_BEHAVIOR", 2))
distance_treshold                   = get_controller_var("distance_treshold", 20)
MASTER_LOST_TIMEOUT_S               = float(get_controller_var("MASTER_LOST_TIMEOUT_S", 2.5))
MAX_PATIENCE                        = get_controller_var("MAX_PATIENCE", 40 * ticks_per_second)
BASE_RESTORE                        = get_controller_var("BASE_RESTORE", 8 * ticks_per_second)
PATIENCE_LVL2_MULTIPLIER            = float(get_controller_var("PATIENCE_LVL2_MULTIPLIER", 2.0))
DECAY_RATES                         = dict(get_controller_var("DECAY_RATES", {1: 0.30, 2: 0.25, 3: 0.20}))
K_UMBRAL_SIMILITUD                  = float(get_controller_var("K_UMBRAL_SIMILITUD", 0.85))
ENABLE_RANDOM_WALK                  = bool(get_controller_var("ENABLE_RANDOM_WALK", False))
TIEMPO_RW_SEG                       = float(get_controller_var("TIEMPO_RW_SEG", 30))
N_MAX_INTENTOS                      = int(get_controller_var("N_MAX_INTENTOS", 0))

# ============================================================================
# 4. LOGS Y DEPURACIÓN (Heredadas del Controlador)
# ============================================================================
SRP_LOG_MODE                        = get_controller_var("SRP_LOG_MODE", 0)
UP_LOG_MODE                         = get_controller_var("UP_LOG_MODE", 2)
AL_LOG_MODE                         = get_controller_var("AL_LOG_MODE", 3)
DEBUG_EVASION                       = get_controller_var("DEBUG_EVASION", 0)

# ============================================================================
# 5. SEGMENTACIÓN, RECONSTRUCCIÓN Y RUIDO (Heredadas del Controlador)
# ============================================================================
CONFIG = dict(get_controller_var("CONFIG", {
    'TOL_DIST': 7.5,
    'TOL_ANG' : 15,
}))
seg_cfg = dict(get_controller_var("seg_cfg", {
    'distance_treshold'     : 7.5,
    'limite_maximo_ventana' : (30) / factor_vel,
    'tamano_subsampling'    : 15,
    'use_subsampling'       : False,
}))
winfield_cfg = dict(get_controller_var("winfield_cfg", {
    'max_displacement'     : 8.0,
    'sensitivity'          : 1.5,
    'finish_only_on_green' : True,
    'use_improvements'     : False,
    'min_puntos'           : 4,
    'max_ruido'            : 5.0,
}))
noise_cfg = dict(get_controller_var("noise_cfg", {
    'ENABLE_NOISE'           : False,
    'USE_DISTANCE_DEPENDENT' : True,
    'USE_OUTLIERS'           : False,
    'USE_BIAS'               : True,
    'NOISE_BASE_RADIUS'      : 0.000,
    'NOISE_SIGMAS'           : 2.0,
    'NOISE_FACTOR'           : 0.1,
    'OUTLIER_PROB'           : 0.01,
    'BIAS_OFFSET'            : 0.0,
}))

# ============================================================================
# 6. GEOMETRÍA DEL ROBOT Y CÁMARA (Heredadas del Controlador)
# ============================================================================
Distribucion_sensores_de_proximidad = get_controller_var("Distribucion_sensores_de_proximidad", [0, -45, 45, -90, 90, 180])
Num_cantidad_leds                   = get_controller_var("Num_cantidad_leds", 2)
FOOTBOT_INTERWHEEL_DISTANCE         = get_controller_var("FOOTBOT_INTERWHEEL_DISTANCE", 8.6)
CAM_CALIB_MODE                      = str(get_controller_var("CAM_CALIB_MODE", "table"))
CAM_MIN_DISTANCE_CM                 = float(get_controller_var("CAM_MIN_DISTANCE_CM", 8.0))
CAM_MAX_DISTANCE_CM                 = float(get_controller_var("CAM_MAX_DISTANCE_CM", 80.0))
CAMERA_ANGLE_SIGN                   = float(get_controller_var("CAMERA_ANGLE_SIGN", -1.0))
CAMERA_ANGLE_OFFSET_DEG             = float(get_controller_var("CAMERA_ANGLE_OFFSET_DEG", 0.0))
CAM_TABLE_USE_RAW_DET_ANGLE         = bool(get_controller_var("CAM_TABLE_USE_RAW_DET_ANGLE", True))

# ============================================================================
# 7. TÓPICOS ROS 2 DE TELEMETRÍA Y SINCRONIZACIÓN (Ks6)
# ============================================================================
TELEMETRY_INIT_TOPIC = "/ks6/telemetry_init"
TELEMETRY_TOPIC      = "/ks6/telemetry"
TRACKER_READY_TOPIC  = "/ks6/tracker_ready"
MASTER_READY_TOPIC   = "/ks6/master_ready"

_telemetry_emit_fn      = None
_telemetry_init_emit_fn = None

_SHARED_VAR_NAMES = (
    # Active Learning y Evasión
    "ENABLE_ACTIVE_LEARNING",
    "ACTIVE_LEARNING_METHOD",
    "front_threshold",
    "back_threshold",
    "max_tracking_distance",
    "porcentaje",
    "ENABLE_ANGLE_ALIGN",
    "ALIGN_ANGLE_THRESHOLD",
    "ALIGN_STEP_ANGLE",
    "AL_USE_IR_EVASION",
    "AL_EVASION_WAIT_SECONDS",
    "AL_EVASION_STRAIGHT_ONLY",
    "PAUSE_OBS_DURING_MOTION",
    "PAUSE_OBS_ONLY_ON_TURN",
    "AL_CAMERA_SETTLE_TICKS",
    "AL_SMOOTH_TICKS",
    "AL_SMOOTH_METHOD",
    "PAUSE_TICKS_ON_CHANGE",
    "PROX_CRITICAL_THRESHOLD",
    "SP_OBS_CRITICAL_THRESHOLD",
    "MAX_WAIT_SECONDS",
    "CV_M_MAX_DIST",
    "CV_PUSH_LIMIT",
    "CV_NEUTRAL_ZONE",
    "CV_N_CRIT_DIST",
    "CV_K_FORCE",
    "CV_MIN_FORCE_IGNORE",
    "CV_MAX_STEP_CM",
    "CV_VECTOR_CHANGE_TOL",
    "TARGET_REACH_TOLERANCE",
    "PID_KP",
    "PID_KI",
    "PID_KD",
    "PID_TARGET_DIST",
    "PID_TOLERANCE",
    "PID_MAX_OUTPUT",
    "PID_MIN_OUTPUT",
    # Velocidades y Tiempos
    "ticks_per_second",
    "max_time",
    "d_speed",
    "g_speed",
    "factor_vel",
    "speed_dem",
    "speed_dem_g",
    "MAX_LINEAR_SPEED_CM_S",
    "MAX_ANGULAR_SPEED_RAD_S",
    "distance_factor",
    "SMART_MASTERS",
    # IMU (opcional si se define en el controlador)
    "IMU_TOPIC_SUFFIX",
    "IMU_TARE_SERVICE_SUFFIX",
    "IMU_GYRO_Z_SIGN",
    "IMU_ANGULAR_SPEED_SLOW_RAD_S",
    "IMU_TURN_SLOW_ZONE_DEG",
    "IMU_TURN_EARLY_STOP_DEG",
    "IMU_ADAPTIVE_EARLY_STOP",
    "IMU_RETARE_EACH_SEGMENT",
    "IMU_RETARE_EACH_SEGMENT_APPRENTICE",
    "IMU_SETTLE_S_APPRENTICE",
    "IMU_TURN_PAUSE_S_APPRENTICE",
    "IMU_TARE_TIMEOUT_S_APPRENTICE",
    "IMU_TURN_PAUSE_S",
    "IMU_SETTLE_S",
    "IMU_TARE_TIMEOUT_S",
    "IMU_TIMEOUT_FACTOR",
    "IMU_MEASURED_LINEAR_SPEED_CM_S",
    # Imitación, Paciencia y Exploración
    "IMITATION_METHOD",
    "IMITATION_START_ANGLE_DEG",
    "MIN_SEGMENTS_BEHAVIOR",
    "distance_treshold",
    "MASTER_LOST_TIMEOUT_S",
    "MAX_PATIENCE",
    "BASE_RESTORE",
    "PATIENCE_LVL2_MULTIPLIER",
    "DECAY_RATES",
    "K_UMBRAL_SIMILITUD",
    "ENABLE_RANDOM_WALK",
    "TIEMPO_RW_SEG",
    "N_MAX_INTENTOS",
    # Logs
    "SRP_LOG_MODE",
    "UP_LOG_MODE",
    "AL_LOG_MODE",
    "DEBUG_EVASION",
    # Segmentación, Reconstrucción y Ruido
    "CONFIG",
    "seg_cfg",
    "winfield_cfg",
    "noise_cfg",
    # Geometría y Cámara
    "Distribucion_sensores_de_proximidad",
    "Num_cantidad_leds",
    "FOOTBOT_INTERWHEEL_DISTANCE",
    "CAM_CALIB_MODE",
    "CAM_MIN_DISTANCE_CM",
    "CAM_MAX_DISTANCE_CM",
    "CAMERA_ANGLE_SIGN",
    "CAMERA_ANGLE_OFFSET_DEG",
    "CAM_TABLE_USE_RAW_DET_ANGLE",
)


def set_telemetry_emitters(telemetry_fn=None, telemetry_init_fn=None):
    """Registra los callbacks de publicación ROS 2 del nodo activo en este proceso."""
    global _telemetry_emit_fn, _telemetry_init_emit_fn
    _telemetry_emit_fn = telemetry_fn
    _telemetry_init_emit_fn = telemetry_init_fn


def emit_telemetry(line: str, is_init: bool = False):
    """
    Envía una línea de telemetría al tópico ROS 2 correspondiente (/ks6/telemetry_init
    o /ks6/telemetry) y la imprime en stdout para registro local.
    """
    if line is None:
        return
    text = str(line)
    print(text, flush=True)
    if is_init and callable(_telemetry_init_emit_fn):
        _telemetry_init_emit_fn(text)
    elif callable(_telemetry_emit_fn):
        _telemetry_emit_fn(text)


def log_py(msg):
    """Imprime y publica en telemetría mensajes con prefijo [PYTHON GESTOR]."""
    for subline in str(msg).split("\n"):
        emit_telemetry(f"[PYTHON GESTOR] {subline}", is_init=False)


log = log_py


def sync_from_controller(ctrl_module=None, extra_targets=None):
    """
    Propaga las variables definidas en el controlador principal hacia shared_config
    y hacia los submódulos cargados (move, apprentice_process, apprentice_entries, ActiveLearning),
    de modo que el controlador principal sea siempre la única fuente de verdad.
    """
    ctrl = ctrl_module or get_active_controller_module()
    if ctrl is None:
        return

    this_mod = sys.modules[__name__]
    targets = [this_mod]
    for mod_key in (
        "Functions.move",
        "move",
        "Controller.apprentice_process",
        "apprentice_process",
        "Controller.apprentice_entries",
        "apprentice_entries",
        "Functions.Observer.Active_learning.Estatico",
        "Functions.Observer.Active_learning.Centroide_basic",
        "Functions.Observer.Active_learning.Centroide_threshold",
        "Functions.Observer.Active_learning.Centroide_PID",
        "Functions.Observer.Active_learning.CamposVectoriales",
    ):
        m = sys.modules.get(mod_key)
        if m is not None and m not in targets:
            targets.append(m)

    for et in (extra_targets or []):
        if et is not None and et not in targets:
            targets.append(et)

    for var_name in _SHARED_VAR_NAMES:
        if hasattr(ctrl, var_name):
            val = getattr(ctrl, var_name)
            for tgt in targets:
                if tgt is not ctrl:
                    setattr(tgt, var_name, val)


def apply_injected_vars(vars_dict: dict, target_module=None):
    """
    Inyecta únicamente las variables explícitamente enviadas en `--vars` desde
    run_sim_ros2.py / multi_run_sim_ros2.py sobre el controlador principal y submódulos.
    Si `vars_dict` está vacío, conserva intactos todos los valores definidos en el controlador.
    """
    ctrl = target_module or get_active_controller_module()
    if not vars_dict:
        sync_from_controller(ctrl)
        return

    this_mod = sys.modules[__name__]
    base_fvel = float(getattr(ctrl, "factor_vel", getattr(this_mod, "factor_vel", 1.0)) or 1.0)
    base_sdem = float(getattr(ctrl, "speed_dem", getattr(this_mod, "speed_dem", 10.0)))
    sdem_per_fvel = (base_sdem / base_fvel) if abs(base_fvel) > 1e-9 else base_sdem

    for k, v in vars_dict.items():
        setattr(this_mod, k, v)
        if ctrl is not None:
            setattr(ctrl, k, v)

    target_ref = ctrl if ctrl is not None else this_mod
    new_fvel = float(getattr(target_ref, "factor_vel", 1.0))
    new_tps = float(getattr(target_ref, "ticks_per_second", 4.0))

    if "factor_vel" in vars_dict and "speed_dem" not in vars_dict:
        new_sdem = sdem_per_fvel * new_fvel
        setattr(target_ref, "speed_dem", new_sdem)
        if "speed_dem_g" not in vars_dict:
            setattr(target_ref, "speed_dem_g", new_sdem / 2.0)
    elif "speed_dem" in vars_dict and "speed_dem_g" not in vars_dict:
        setattr(target_ref, "speed_dem_g", float(vars_dict["speed_dem"]) / 2.0)

    if "ticks_per_second" in vars_dict and "max_time" not in vars_dict:
        setattr(target_ref, "max_time", int(5000 * new_tps))

    sync_from_controller(ctrl)