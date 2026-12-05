#!/usr/bin/env python3
# Archivo: scripts/run_sim_run_all.py
# Ubicación: ~/sim_ws/Ks6_Real_Qupa/scripts/run_sim_run_all.py (PC Central)
# Descripción:
#   Orquestador ligero para:
#     1) Ejecutar `git pull origin main` en paralelo en cada Qupa habilitado (avisando si alguno falla).
#     2) Lanzar simultáneamente el Gestor de Trackers (P2) en la PC, la PC de cámara global (opcional)
#        y los controladores P0 en cada Qupa vía SSH.
#     3) Guardar toda la salida completa de la terminal en un archivo `.txt` unificado (y opcionalmente
#        un log individual por proceso) dentro de la carpeta configurada.
#     4) Detener todos los procesos en simultáneo y de forma ordenada con un solo Ctrl+C.
#
# Uso:
#   python3 scripts/run_sim_run_all.py
#   python3 scripts/run_sim_run_all.py --exp-name etapa2_prueba1
#   python3 scripts/run_sim_run_all.py --out-dir Resultados/Case_1/Exp2
#   python3 scripts/run_sim_run_all.py --dry-run
#   python3 scripts/run_sim_run_all.py --no-pull
#   python3 scripts/run_sim_run_all.py --only tracker_p2,master_D2

import argparse
import concurrent.futures
import datetime
import os
import re
import shlex
import signal
import subprocess
import sys
import threading
import time

_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT_DIR = os.path.dirname(_THIS_DIR) if os.path.basename(_THIS_DIR) == "scripts" else _THIS_DIR

# =============================================================================
# 1. CONFIGURACIÓN GENERAL
# =============================================================================
LOCAL_PC_IP          = "192.168.0.105"
DEFAULT_SSH_USER     = "qupa"
DEFAULT_REMOTE_DIR   = "~/sim_ws_qupa/Ks6_Real_Qupa"
SSH_CONNECT_TIMEOUT  = 5
SHUTDOWN_TIMEOUT_SEC        = 20.0   # Margen amplio para que trackers (PNG/CSV) y cámara cierren tras Ctrl+C
AUTO_STOP_ON_END_SIMULATION = True   # True: al recibir "End_simulation", cierra todo automáticamente (como Ctrl+C)
END_SIM_TRACKER_GRACE_SEC   = 20.0   # Espera máx. a que tracker_p2 guarde sus gráficas/CSVs antes de cerrar todo (0 = inmediato)
CLEAR_LEDS_ON_SHUTDOWN      = True   # True = al detener o finalizar run_all, envía LEDCommand clear a cada robot SSH
CLEAR_LEDS_TIMEOUT_SEC      = 6.0    # Timeout por robot para el servicio ros2 service call /<robot_id>/set

# Guardado automático de toda la salida de esta terminal
SAVE_LOGS              = True
DEFAULT_OUT_DIR        = "Resultados/Case_1/Exp1"  # Carpeta base del experimento (se crea si no existe; modificable con --out-dir)
LOGS_SUBDIR_NAME       = "logs_run_all"             # Subcarpeta de logs dentro de --out-dir
TRACKERS_SUBDIR_NAME   = "trackers"                 # Subcarpeta por experimento para Data/, Varianza/ y Calidad_Imitacion/
COMBINED_LOG_FILENAME  = "run_all_output.txt"  # Archivo .txt único con TODA la salida cronológica de la terminal
SAVE_PER_PROCESS_LOGS  = True                  # True: además guarda <nombre>.txt separado por cada proceso
ADD_TIMESTAMPS_TO_TXT  = True                  # True: antepone [HH:MM:SS.mmm] a cada línea del .txt unificado

# Sincronización automática con Git antes de lanzar los controladores
AUTO_GIT_PULL        = True    # True: hace `git pull origin main` en cada robot remoto habilitado antes de lanzar
GIT_PULL_REMOTE      = "origin"
GIT_PULL_BRANCH      = "main"
GIT_PULL_ON_LOCAL    = False   # False: no hace pull en la PC (donde normalmente editas/haces push)
GIT_PULL_TIMEOUT_SEC = 25
ABORT_ON_PULL_ERROR  = True    # True: si algún robot da error en git pull, avisa y cancela el lanzamiento
# Carpetas/archivos del repo que NO se descargan en los Qupa (sparse-checkout antes de cada git pull)
GIT_PULL_EXCLUDE_PATHS = ["Resultados", "qupa_imu_test.zip"]

# Entorno cargado automáticamente en cada Qupa al entrar por SSH (incluye sesiones no interactivas).
# Si existe ~/.qupa_env.sh en el robot, lo carga (ahí va tu CYCLONEDDS_URI propio de ese robot).
REMOTE_ENV_BOOTSTRAP = (
    'if [ -f "$HOME/.qupa_env.sh" ]; then '
    '  source "$HOME/.qupa_env.sh"; '
    'else '
    '  source /opt/ros/jazzy/setup.bash; '
    '  [ -f "$HOME/qupa_ws/install/setup.bash" ] && source "$HOME/qupa_ws/install/setup.bash"; '
    '  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; '
    '  export ROS_DOMAIN_ID=0; '
    '  export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET; '
    'fi'
)

# =============================================================================
# 2. DICCIONARIO DE PROCESOS A LANZAR (EDITAR AQUÍ)
# =============================================================================
# Campos por entrada:
#   "ip"           : IP del dispositivo ("192.168.0.105" o "local" -> corre en esta PC; otra IP -> vía SSH)
#   "cmd"          : Comando a ejecutar
#   "delay_s"      : Segundos de espera DESPUÉS de lanzar esta entrada antes de pasar a la siguiente (0 = inmediato)
#   "enabled"      : True para incluirlo en el lanzamiento, False para omitirlo
#   "user"         : (Opcional) usuario SSH (default: DEFAULT_SSH_USER = "qupa")
#   "workdir"      : (Opcional) carpeta de trabajo (default: DEFAULT_REMOTE_DIR en remoto / PROJECT_ROOT_DIR en local)
#   "git_pull"     : (Opcional) True/False para incluir u omitir en `git pull` (default: True en remoto, False en local)
#   "use_qupa_env" : (Opcional) True carga entorno ROS/CycloneDDS de Qupa; False usa el entorno propio de esa PC (default: True)
#   "stop_cmd"     : (Opcional) Comando de cierre explícito al detener (Ctrl+C o End_simulation), ej. `record_experiment.py stop`
#   Placeholders   : `{exp_name}` (ID único de corrida) y `{out_dir}` (carpeta absoluta de salida de --out-dir) en cmd/stop_cmd
LAUNCH_CONFIG = {
    "tracker_p2": {
        "ip": "192.168.0.105",
        "cmd": "python3 scripts/run_sim_ros2_p2.py --out-dir {tracker_out_dir}",
        "delay_s": 2.0,
        "enabled": True,
    },
    # --- Cámara global + AprilTags en ESTA PC (Docker qupa_gpu_camara) ---
    # NO abras camera_node ni tracking.launch.py en otra terminal: record_experiment.py arranca el pipeline calibrado solo.
    "camara_global_local": {
        "ip": "192.168.0.105",
        "workdir": "/root/apriltag_tracking",
        "cmd": "env -u CYCLONEDDS_URI ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST APRILTAG_RECORDINGS_DIR={out_dir}/apriltag_recordings python3 /root/apriltag_tracking/scripts/record_experiment.py start {exp_name}",
        "stop_cmd": "env -u CYCLONEDDS_URI ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST APRILTAG_RECORDINGS_DIR={out_dir}/apriltag_recordings python3 /root/apriltag_tracking/scripts/record_experiment.py stop",
        "delay_s": 2.0,
        "enabled": True,
    },
    # --- Laptop de cámara global + AprilTags remota (Byron) ---
    # Una sola vez desde esta PC: ssh-copy-id byron@192.168.0.67
    # Cambia "enabled": True cuando quieras grabar en la laptop de Byron.
    "camara_global": {
        "ip": "192.168.0.67",
        "user": "byron",
        "workdir": "",
        "cmd": "python3 /home/byron/apriltag_lab_ws/scripts/record_experiment.py start {exp_name}",
        "stop_cmd": "python3 /home/byron/apriltag_lab_ws/scripts/record_experiment.py stop",
        "delay_s": 2.0,
        "enabled": False,
        "git_pull": False,
        "use_qupa_env": False,
    },
    "apprentice_AE": {
        "ip": "192.168.0.117",
        "cmd": "python3 scripts/run_sim_ros2_p0.py --id AE --role apprentice --no_camera --no_imu",
        "delay_s": 0.0,
        "enabled": False,
    },
    "master_48": {
        "ip": "192.168.0.114",
        "cmd": "python3 scripts/run_sim_ros2_p0.py --id 48 --role apprentice --no_camera --no_imu",
        "delay_s": 0.0,
        "enabled": True,
    },
    "master_D2": {
        "ip": "192.168.0.116",
        "cmd": "python3 scripts/run_sim_ros2_p0.py --id D2 --role master --figura triangulo_regular --no_imu",
        "delay_s": 5.0,
        "enabled": True,
    },
    "master_F7": {
        "ip": "192.168.0.111",
        "cmd": "python3 scripts/run_sim_ros2_p0.py --id F7 --role master --figura triangulo_regular --no_imu",
        "delay_s": 0.0,
        "enabled": False,
    },
    "master_7E": {
        "ip": "192.168.0.112",
        "cmd": "python3 scripts/run_sim_ros2_p0.py --id 7E --role master --figura triangulo_regular --no_imu",
        "delay_s": 0.0,
        "enabled": False,
    },

    # --method jonatan_puro --imitation_angle 90 
    # --method winfield --imitation_angle -90 

    # "master_3A": {
    #     "ip": "192.168.0.118",
    #     "cmd": "python3 scripts/run_sim_ros2_p0.py --id 3A --role master --figura cuadrado --no_imu",
    #     "delay_s": 0.0,
    #     "enabled": False,
    # },
    # "master_F4": {
    #     "ip": "192.168.0.119",
    #     "cmd": "python3 scripts/run_sim_ros2_p0.py --id F4 --role master --figura cuadrado --no_imu",
    #     "delay_s": 0.0,
    #     "enabled": False,
    # },
}

# Colores ANSI
_ANSI_COLORS = [
    "\033[1;36m",  # Cyan
    "\033[1;32m",  # Verde
    "\033[1;33m",  # Amarillo
    "\033[1;35m",  # Magenta
    "\033[1;34m",  # Azul
    "\033[1;91m",  # Rojo claro
    "\033[1;96m",  # Cyan claro
]
_ANSI_GREEN = "\033[1;32m"
_ANSI_RED   = "\033[1;91m"
_ANSI_RESET = "\033[0m"
_ANSI_RE    = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")


def _strip_ansi(text: str) -> str:
    return _ANSI_RE.sub("", text)


class _ConsoleLogger:
    """Imprime a la terminal y refleja en tiempo real toda la salida limpia al .txt unificado."""

    def __init__(self, combined_log_path: str = None, add_timestamps: bool = True):
        self.lock = threading.Lock()
        self.add_timestamps = add_timestamps
        self.combined_log_path = combined_log_path
        self._fp = None
        if combined_log_path:
            os.makedirs(os.path.dirname(combined_log_path), exist_ok=True)
            self._fp = open(combined_log_path, "w", encoding="utf-8")

    def log(self, text: str = ""):
        with self.lock:
            sys.stdout.write(f"{text}\n")
            sys.stdout.flush()
            if self._fp is not None:
                try:
                    clean_block = _strip_ansi(text)
                    ts_prefix = f"[{datetime.datetime.now().strftime('%H:%M:%S.%f')[:-3]}] " if self.add_timestamps else ""
                    for subline in clean_block.split("\n"):
                        self._fp.write(f"{ts_prefix}{subline}\n")
                    self._fp.flush()
                except Exception:
                    pass

    def close(self):
        with self.lock:
            if self._fp is not None:
                try:
                    self._fp.close()
                except Exception:
                    pass
                self._fp = None


def _is_local_ip(ip: str) -> bool:
    clean = str(ip or "").strip().lower()
    return clean in ("", "local", "localhost", "127.0.0.1", LOCAL_PC_IP.lower())


def _format_cmd(template: str, exp_id: str, out_dir: str = "") -> str:
    tracker_out_dir = os.path.join(out_dir, TRACKERS_SUBDIR_NAME, exp_id) if (out_dir and exp_id) else out_dir
    return (
        str(template or "").strip()
        .replace("{exp_name}", exp_id)
        .replace("{tracker_out_dir}", tracker_out_dir)
        .replace("{out_dir}", out_dir)
    )


def _build_command(name: str, cfg: dict, exp_id: str = "", out_dir: str = "", raw_cmd_override: str = None, allocate_tty: bool = True):
    ip = str(cfg.get("ip", "local")).strip()
    raw_cmd = _format_cmd(cfg.get("cmd", "") if raw_cmd_override is None else raw_cmd_override, exp_id, out_dir)
    is_local = _is_local_ip(ip)

    if is_local:
        workdir = os.path.expanduser(str(cfg.get("workdir", PROJECT_ROOT_DIR)))
        argv = shlex.split(raw_cmd)
        return True, argv, workdir, raw_cmd

    user = str(cfg.get("user", DEFAULT_SSH_USER)).strip()
    use_qupa_env = bool(cfg.get("use_qupa_env", True))
    default_dir = DEFAULT_REMOTE_DIR if use_qupa_env else ""
    remote_dir = str(cfg.get("workdir", default_dir)).strip()

    parts = []
    if use_qupa_env:
        parts.append(REMOTE_ENV_BOOTSTRAP)
    if remote_dir:
        parts.append(f"cd {remote_dir}")
    parts.append(raw_cmd)
    remote_script = " && ".join(parts)

    # En PCs externas (use_qupa_env=False) usamos `bash -lic` para que cargue su propio ~/.bashrc (ROS/AprilTags)
    bash_flags = "-lc" if use_qupa_env else "-lic"
    argv = ["ssh"]
    if allocate_tty:
        argv.append("-tt")
    else:
        argv.extend(["-o", "BatchMode=yes"])
    argv.extend([
        "-o", f"ConnectTimeout={SSH_CONNECT_TIMEOUT}",
        "-o", "ServerAliveInterval=5",
        "-o", "ServerAliveCountMax=3",
        f"{user}@{ip}",
        f"bash {bash_flags} {shlex.quote(remote_script)}",
    ])
    display_inner = f"cd {remote_dir} && {raw_cmd}" if remote_dir else raw_cmd
    tty_flag = "-tt " if allocate_tty else ""
    display_cmd = f"ssh {tty_flag}{user}@{ip} '{display_inner}'"
    return False, argv, PROJECT_ROOT_DIR, display_cmd


def _build_remote_pull_cmd(workdir: str) -> str:
    pull_cmd = f"git pull {GIT_PULL_REMOTE} {GIT_PULL_BRANCH} && echo COMMIT=$(git rev-parse --short HEAD)"
    excludes = [p.strip().strip("/") for p in (GIT_PULL_EXCLUDE_PATHS or []) if p and p.strip()]
    if not excludes:
        return f"cd {workdir} && {pull_cmd}"
    patterns = ["/*"]
    for p in excludes:
        patterns.append(f"!/{p}/")
        patterns.append(f"!/{p}")
    quoted_pats = " ".join(shlex.quote(pat) for pat in patterns)
    sparse_cmd = f"git sparse-checkout init --no-cone && git sparse-checkout set {quoted_pats}"
    return f"cd {workdir} && {sparse_cmd} && {pull_cmd}"


def _run_git_pull_one(label: str, is_local: bool, user: str, ip: str, workdir: str):
    pull_cmd = f"git pull {GIT_PULL_REMOTE} {GIT_PULL_BRANCH}"
    if is_local:
        argv = ["bash", "-lc", f"{pull_cmd} && echo COMMIT=$(git rev-parse --short HEAD)"]
        cwd = os.path.expanduser(workdir)
    else:
        remote_cmd = _build_remote_pull_cmd(workdir)
        argv = [
            "ssh",
            "-o", "BatchMode=yes",
            "-o", f"ConnectTimeout={SSH_CONNECT_TIMEOUT}",
            f"{user}@{ip}",
            f"bash -lc {shlex.quote(remote_cmd)}",
        ]
        cwd = PROJECT_ROOT_DIR

    try:
        res = subprocess.run(
            argv,
            cwd=cwd,
            capture_output=True,
            text=True,
            timeout=GIT_PULL_TIMEOUT_SEC,
        )
        stdout_lines = [l.strip() for l in res.stdout.splitlines() if l.strip()]
        commit_tag = ""
        summary_lines = []
        for l in stdout_lines:
            if l.startswith("COMMIT="):
                commit_tag = l.split("=", 1)[1].strip()
            else:
                summary_lines.append(l)
        summary = summary_lines[0] if summary_lines else "OK"
        if commit_tag:
            summary = f"{summary} [commit {commit_tag}]"
        combined = "\n".join(x for x in (res.stdout.strip(), res.stderr.strip()) if x).strip()
        return {
            "label": label,
            "ip": "LOCAL" if is_local else ip,
            "ok": (res.returncode == 0),
            "code": res.returncode,
            "summary": summary,
            "output": combined or "(sin salida)",
        }
    except subprocess.TimeoutExpired:
        return {
            "label": label,
            "ip": "LOCAL" if is_local else ip,
            "ok": False,
            "code": -1,
            "output": f"Timeout ({GIT_PULL_TIMEOUT_SEC}s) ejecutando `{pull_cmd}`",
        }
    except Exception as e:
        return {
            "label": label,
            "ip": "LOCAL" if is_local else ip,
            "ok": False,
            "code": -1,
            "output": str(e),
        }


def _sync_git_repos(selected: list, pull_local: bool, use_ansi: bool, logger: _ConsoleLogger) -> bool:
    targets = []
    seen_keys = set()

    for name, cfg in selected:
        ip = str(cfg.get("ip", "local")).strip()
        is_local = _is_local_ip(ip)
        entry_pull = cfg.get("git_pull", None)
        if entry_pull is False:
            continue
        if is_local and not pull_local and entry_pull is not True:
            continue
        user = str(cfg.get("user", DEFAULT_SSH_USER)).strip()
        workdir = str(cfg.get("workdir", PROJECT_ROOT_DIR if is_local else DEFAULT_REMOTE_DIR)).strip()
        if not workdir:
            continue
        key = ("LOCAL", workdir) if is_local else (user, ip, workdir)
        if key in seen_keys:
            continue
        seen_keys.add(key)
        targets.append((name, is_local, user, ip, workdir))

    if not targets:
        return True

    logger.log(f"[GIT PULL] Ejecutando `git pull {GIT_PULL_REMOTE} {GIT_PULL_BRANCH}` en {len(targets)} destino(s)...")
    results = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=len(targets)) as pool:
        futs = [pool.submit(_run_git_pull_one, *t) for t in targets]
        for fut in concurrent.futures.as_completed(futs):
            results.append(fut.result())

    # Mostrar en el mismo orden de LAUNCH_CONFIG
    order = {t[0]: i for i, t in enumerate(targets)}
    results.sort(key=lambda r: order.get(r["label"], 999))

    failed = []
    for r in results:
        if r["ok"]:
            first_line = r.get("summary") or (r["output"].splitlines()[-1] if r["output"] else "OK")
            tag = f"{_ANSI_GREEN}[OK]{_ANSI_RESET}" if use_ansi else "[OK]"
            logger.log(f"  {tag} {r['label']} ({r['ip']}): {first_line}")
        else:
            failed.append(r)
            tag = f"{_ANSI_RED}[ERROR]{_ANSI_RESET}" if use_ansi else "[ERROR]"
            logger.log(f"  {tag} {r['label']} ({r['ip']}) [code={r['code']}]:")
            for line in r["output"].splitlines():
                logger.log(f"         {line}")

    if failed:
        banner = (
            f"\n[GIT PULL] Falló en {len(failed)} equipo(s): "
            + ", ".join(f"{r['label']} ({r['ip']})" for r in failed)
        )
        if use_ansi:
            logger.log(f"{_ANSI_RED}{banner}{_ANSI_RESET}\n")
        else:
            logger.log(f"{banner}\n")
        return False

    logger.log("[GIT PULL] Todos los equipos quedaron sincronizados.\n")
    return True


def _stream_output(name: str, proc: subprocess.Popen, color: str, use_ansi: bool, logger: _ConsoleLogger, log_fp=None, end_sim_event: threading.Event = None, end_sim_tracker: dict = None):
    prefix = f"{color}[{name}]{_ANSI_RESET} " if use_ansi else f"[{name}] "
    try:
        for line in iter(proc.stdout.readline, ""):
            if not line:
                break
            clean = line.rstrip("\r\n")
            logger.log(f"{prefix}{clean}")
            if end_sim_event is not None and not end_sim_event.is_set():
                if "End_simulation" in clean:
                    if end_sim_tracker is not None:
                        with end_sim_tracker["lock"]:
                            if name in end_sim_tracker["expected"]:
                                end_sim_tracker["done"].add(name)
                                if end_sim_tracker["done"] >= end_sim_tracker["expected"]:
                                    end_sim_event.set()
                            elif len(end_sim_tracker["expected"]) <= 1:
                                end_sim_event.set()
                    else:
                        end_sim_event.set()
            if log_fp is not None:
                try:
                    log_fp.write(f"{_strip_ansi(clean)}\n")
                    log_fp.flush()
                except Exception:
                    pass
    except Exception:
        pass
    finally:
        if log_fp is not None:
            try:
                log_fp.close()
            except Exception:
                pass



def _normalize_robot_id(raw_id: str) -> str:
    rid = str(raw_id or "").strip()
    if not rid:
        return ""
    if rid.lower().startswith("qupa_"):
        return "qupa_" + rid[5:].upper()
    return f"qupa_{rid.upper()}"


def _extract_robot_id(cfg: dict) -> str:
    cmd_str = str(cfg.get("cmd", "") or "")
    try:
        tokens = shlex.split(cmd_str)
    except Exception:
        tokens = cmd_str.split()
    for idx, tok in enumerate(tokens):
        if tok == "--id" and idx + 1 < len(tokens):
            return _normalize_robot_id(tokens[idx + 1])
        if tok.startswith("--id="):
            return _normalize_robot_id(tok.split("=", 1)[1])
    return ""

def _clear_robot_leds_ssh(running_entries: list, logger: _ConsoleLogger):
    if not CLEAR_LEDS_ON_SHUTDOWN:
        return
    targets = []
    seen = set()
    for entry in running_entries:
        if entry.get("is_local"):
            continue
        cfg = entry.get("cfg") or {}
        ssh_host = str(cfg.get("ip", "")).strip()
        if not ssh_host:
            continue
        robot_id = _extract_robot_id(cfg)
        if not robot_id:
            continue
        key = (ssh_host, robot_id)
        if key in seen:
            continue
        seen.add(key)
        targets.append((entry["name"], cfg, ssh_host, robot_id))

    if not targets:
        return

    logger.log(f"[RUN_ALL] Apagando LEDs en {len(targets)} robot(s)...")

    def _clear_one(name, cfg, ssh_host, robot_id):
        ssh_user = cfg.get("user", DEFAULT_SSH_USER)
        led_payload = "{command: '{\"mode\": \"clear\"}'}"
        remote_script = (
            f"{REMOTE_ENV_BOOTSTRAP}; "
            f"ros2 service call /{robot_id}/set qupa_msgs/srv/LEDCommand {shlex.quote(led_payload)}"
        )
        argv = [
            "ssh",
            "-o", "BatchMode=yes",
            "-o", f"ConnectTimeout={SSH_CONNECT_TIMEOUT}",
            f"{ssh_user}@{ssh_host}",
            f"bash -lc {shlex.quote(remote_script)}",
        ]
        try:
            res = subprocess.run(
                argv,
                capture_output=True,
                text=True,
                timeout=CLEAR_LEDS_TIMEOUT_SEC,
            )
            if res.returncode == 0:
                logger.log(f"  [OK] LEDs apagados en {robot_id} ({ssh_host})")
            else:
                err = (res.stderr or res.stdout or "").strip().splitlines()
                tail = err[-1] if err else f"código {res.returncode}"
                logger.log(f"  [AVISO] No se pudieron apagar LEDs en {robot_id} ({ssh_host}): {tail}")
        except Exception as exc:
            logger.log(f"  [AVISO] Timeout/error apagando LEDs en {robot_id} ({ssh_host}): {exc}")

    threads = []
    for name, cfg, ssh_host, robot_id in targets:
        t = threading.Thread(target=_clear_one, args=(name, cfg, ssh_host, robot_id), daemon=True)
        t.start()
        threads.append(t)
    for t in threads:
        t.join(timeout=CLEAR_LEDS_TIMEOUT_SEC + 1.0)


    if not CLEAR_LEDS_ON_SHUTDOWN:
        return
    targets = []
    seen = set()
    for entry in running_entries:
        cfg = entry.get("cfg") or {}
        if not cfg.get("ssh_host"):
            continue
        robot_id = _extract_robot_id(cfg)
        if not robot_id:
            continue
        key = (cfg["ssh_host"], robot_id)
        if key in seen:
            continue
        seen.add(key)
        targets.append((entry["name"], cfg, robot_id))

    if not targets:
        return

    logger.log(f"[RUN_ALL] Apagando LEDs en {len(targets)} robot(s)...")

    def _clear_one(name, cfg, robot_id):
        ssh_host = cfg["ssh_host"]
        ssh_user = cfg.get("ssh_user", DEFAULT_SSH_USER)
        led_payload = "{command: '{\"mode\": \"clear\"}'}"
        remote_script = (
            "source /opt/ros/jazzy/setup.bash 2>/dev/null; "
            "[ -f ~/qupa_ws/install/setup.bash ] && source ~/qupa_ws/install/setup.bash 2>/dev/null; "
            f"ros2 service call /{robot_id}/set qupa_msgs/srv/LEDCommand {shlex.quote(led_payload)}"
        )
        argv = [
            "ssh",
            "-o", "BatchMode=yes",
            "-o", f"ConnectTimeout={SSH_CONNECT_TIMEOUT}",
            f"{ssh_user}@{ssh_host}",
            f"bash -lc {shlex.quote(remote_script)}",
        ]
        try:
            res = subprocess.run(
                argv,
                capture_output=True,
                text=True,
                timeout=CLEAR_LEDS_TIMEOUT_SEC,
            )
            if res.returncode == 0:
                logger.log(f"  [OK] LEDs apagados en {robot_id} ({ssh_host})")
            else:
                err = (res.stderr or res.stdout or "").strip().splitlines()
                tail = err[-1] if err else f"código {res.returncode}"
                logger.log(f"  [AVISO] No se pudieron apagar LEDs en {robot_id} ({ssh_host}): {tail}")
        except Exception as exc:
            logger.log(f"  [AVISO] Timeout/error apagando LEDs en {robot_id} ({ssh_host}): {exc}")

    threads = []
    for name, cfg, robot_id in targets:
        t = threading.Thread(target=_clear_one, args=(name, cfg, robot_id), daemon=True)
        t.start()
        threads.append(t)
    for t in threads:
        t.join(timeout=CLEAR_LEDS_TIMEOUT_SEC + 1.0)


def _shutdown_all(running_entries: list, logger: _ConsoleLogger, exp_id: str = "", out_dir: str = ""):
    logger.log("\n[RUN_ALL] Deteniendo todos los procesos en simultáneo...")

    # Ejecutar stop_cmd explícito en entradas que lo definan (ej. cámara global start/stop)
    for entry in running_entries:
        cfg = entry.get("cfg") or {}
        stop_cmd = str(cfg.get("stop_cmd", "")).strip()
        if not stop_cmd:
            continue
        is_local, argv, workdir, display_cmd = _build_command(
            entry["name"], cfg, exp_id=exp_id, out_dir=out_dir, raw_cmd_override=stop_cmd, allocate_tty=False
        )
        logger.log(f"[RUN_ALL] Ejecutando stop_cmd de '{entry['name']}': {display_cmd}")
        try:
            res = subprocess.run(
                argv,
                cwd=workdir if is_local else PROJECT_ROOT_DIR,
                capture_output=True,
                text=True,
                timeout=SHUTDOWN_TIMEOUT_SEC,
            )
            out = "\n".join(x for x in (res.stdout.strip(), res.stderr.strip()) if x).strip()
            if out:
                for line in out.splitlines():
                    logger.log(f"[{entry['name']}][stop] {line}")
            if res.returncode != 0:
                logger.log(f"[RUN_ALL] Aviso: stop_cmd de '{entry['name']}' retornó código {res.returncode}.")
        except Exception as exc:
            logger.log(f"[RUN_ALL] Error ejecutando stop_cmd de '{entry['name']}': {exc}")

    for entry in running_entries:
        p = entry["proc"]
        if p.poll() is not None:
            continue
        if not entry["is_local"] and p.stdin and not p.stdin.closed:
            try:
                p.stdin.write("\x03")
                p.stdin.flush()
            except Exception:
                pass
        try:
            os.killpg(os.getpgid(p.pid), signal.SIGINT)
        except Exception:
            try:
                p.send_signal(signal.SIGINT)
            except Exception:
                pass

    deadline = time.time() + SHUTDOWN_TIMEOUT_SEC
    while time.time() < deadline:
        if all(e["proc"].poll() is not None for e in running_entries):
            break
        time.sleep(0.15)

    for entry in running_entries:
        p = entry["proc"]
        if p.poll() is None:
            logger.log(f"[RUN_ALL] Forzando cierre de '{entry['name']}' (PID {p.pid})...")
            try:
                os.killpg(os.getpgid(p.pid), signal.SIGTERM)
            except Exception:
                try:
                    p.terminate()
                except Exception:
                    pass

    time.sleep(0.5)
    for entry in running_entries:
        p = entry["proc"]
        if p.poll() is None:
            try:
                os.killpg(os.getpgid(p.pid), signal.SIGKILL)
            except Exception:
                try:
                    p.kill()
                except Exception:
                    pass

    _clear_robot_leds_ssh(running_entries, logger)
    logger.log("[RUN_ALL] Apagado completo.")


def main():
    parser = argparse.ArgumentParser(description="Sincroniza git y lanza simultáneamente P2 local, cámara global y Qupas remotos (P0) por SSH.")
    parser.add_argument("--dry-run", action="store_true", help="Muestra los comandos que se lanzarían sin ejecutarlos.")
    parser.add_argument("--only", type=str, default=None, help="Lista separada por comas de entradas a lanzar (ej: tracker_p2,master_D2).")
    parser.add_argument("--no-pull", action="store_true", help="Omitir el `git pull origin main` automático en esta corrida.")
    parser.add_argument("--pull-local", action="store_true", help="Ejecutar también `git pull origin main` en la PC local.")
    parser.add_argument("--no-logs", action="store_true", help="No guardar archivos de log en disco.")
    parser.add_argument("--out-dir", "--log-dir", dest="out_dir", type=str, default=None, help=f"Carpeta de salida del experimento (ej. Resultados/Case_1/Exp1; se crea si no existe; default: {DEFAULT_OUT_DIR}).")
    parser.add_argument("--exp-name", type=str, default=None, help="Etiqueta opcional para la subcarpeta de la corrida (ej: etapa2_p1).")
    args = parser.parse_args()

    only_set = None
    if args.only:
        only_set = {x.strip() for x in args.only.split(",") if x.strip()}

    selected = []
    for name, cfg in LAUNCH_CONFIG.items():
        if only_set is not None:
            if name not in only_set:
                continue
        elif not cfg.get("enabled", True):
            continue
        selected.append((name, cfg))

    if not selected:
        print("[RUN_ALL] No hay entradas habilitadas para lanzar.")
        return

    # Detectar aprendices habilitados y si todos corren Caso 0 (winfield / jonatan_puro)
    enabled_apprentices_ids = []
    enabled_apprentice_cmds = []
    for _n, _c in selected:
        _cmd_s = str(_c.get("cmd", "") or "")
        if "--role apprentice" in _cmd_s or "--role=apprentice" in _cmd_s:
            _rid = _extract_robot_id(_c)
            if _rid:
                enabled_apprentices_ids.append(_rid)
            enabled_apprentice_cmds.append(_cmd_s.lower())

    all_single_shot = bool(enabled_apprentice_cmds) and all(
        ("--method winfield" in c or "--method=winfield" in c or "--method jonatan_puro" in c or "--method=jonatan_puro" in c)
        for c in enabled_apprentice_cmds
    )

    extra_p2_flags = []
    if len(enabled_apprentices_ids) >= 2:
        extra_p2_flags.append(f"--apprentices {','.join(enabled_apprentices_ids)}")
    if all_single_shot:
        extra_p2_flags.append("--no-patience")

    if extra_p2_flags:
        extra_str = " " + " ".join(extra_p2_flags)
        selected = [
            (n, (dict(c, cmd=str(c.get("cmd", "")).strip() + extra_str) if "run_sim_ros2_p2.py" in str(c.get("cmd", "")) else c))
            for n, c in selected
        ]

    do_pull = AUTO_GIT_PULL and (not args.no_pull)
    pull_local = GIT_PULL_ON_LOCAL or args.pull_local
    use_ansi = bool(getattr(sys.stdout, "isatty", lambda: False)())

    ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    exp_id = f"{ts}_{args.exp_name.strip()}" if args.exp_name and args.exp_name.strip() else f"exp_{ts}"

    raw_out_dir = args.out_dir if args.out_dir else DEFAULT_OUT_DIR
    expanded_out = os.path.expanduser(raw_out_dir)
    out_dir = expanded_out if os.path.isabs(expanded_out) else os.path.join(PROJECT_ROOT_DIR, expanded_out)
    if not args.dry_run:
        os.makedirs(out_dir, exist_ok=True)

    session_log_dir = None
    combined_log_path = None
    if SAVE_LOGS and (not args.no_logs) and (not args.dry_run):
        session_log_dir = os.path.join(out_dir, LOGS_SUBDIR_NAME, exp_id)
        os.makedirs(session_log_dir, exist_ok=True)
        combined_log_path = os.path.join(session_log_dir, COMBINED_LOG_FILENAME)

    logger = _ConsoleLogger(combined_log_path=combined_log_path, add_timestamps=ADD_TIMESTAMPS_TO_TXT)

    try:
        logger.log("\n=================================================================")
        logger.log(" RUN_ALL - ORQUESTADOR MULTIRROBOT (Ks6_Real_Qupa)")
        logger.log("=================================================================")
        logger.log(f" Experimento:   {exp_id}")
        logger.log(f" Carpeta base:  {out_dir}")
        logger.log(f" Trackers exp:  {os.path.join(out_dir, TRACKERS_SUBDIR_NAME, exp_id)}")
        logger.log(f" Auto git pull: {'ON' if do_pull else 'OFF'} ({GIT_PULL_REMOTE}/{GIT_PULL_BRANCH} | local={'ON' if pull_local else 'OFF'})")
        if combined_log_path:
            logger.log(f" Log completo:  {combined_log_path}")
        for idx, (name, cfg) in enumerate(selected, 1):
            is_local, _, _, display_cmd = _build_command(name, cfg, exp_id=exp_id, out_dir=out_dir)
            mode = "LOCAL" if is_local else f"SSH ({cfg.get('ip')})"
            delay_s = float(cfg.get("delay_s", 0.0))
            flags = []
            if not is_local and cfg.get("git_pull", True) is False:
                flags.append("no-pull")
            if not is_local and cfg.get("use_qupa_env", True) is False:
                flags.append("env-propio")
            flag_str = f" [{', '.join(flags)}]" if flags else ""
            logger.log(f" {idx}. {name:15s} | {mode:20s} | delay={delay_s:.1f}s{flag_str} | {display_cmd}")
        logger.log("=================================================================\n")

        if args.dry_run:
            logger.log("[RUN_ALL] Modo --dry-run finalizado (no se ejecutó git pull ni se lanzó ningún proceso).")
            return

        if do_pull:
            all_ok = _sync_git_repos(selected, pull_local=pull_local, use_ansi=use_ansi, logger=logger)
            if not all_ok and ABORT_ON_PULL_ERROR:
                logger.log("[RUN_ALL] Lanzamiento cancelado porque falló `git pull`. Corrige el error o usa `--no-pull` para omitirlo.")
                sys.exit(1)

        running_entries = []
        stop_event = threading.Event()
        end_sim_event = threading.Event()
        expected_apprentices = {
            n for n, c in selected
            if "--role apprentice" in str(c.get("cmd", "")) or "--role=apprentice" in str(c.get("cmd", ""))
        }
        end_sim_tracker = {
            "lock": threading.Lock(),
            "expected": expected_apprentices,
            "done": set(),
        }

        def _sigterm_handler(signum, frame):
            stop_event.set()

        signal.signal(signal.SIGTERM, _sigterm_handler)

        try:
            for idx, (name, cfg) in enumerate(selected):
                if stop_event.is_set():
                    break

                is_local, argv, workdir, _ = _build_command(name, cfg, exp_id=exp_id, out_dir=out_dir)
                color = _ANSI_COLORS[idx % len(_ANSI_COLORS)]
                env = os.environ.copy()
                env["PYTHONUNBUFFERED"] = "1"

                log_fp = None
                if session_log_dir is not None and SAVE_PER_PROCESS_LOGS:
                    log_fp = open(os.path.join(session_log_dir, f"{name}.txt"), "w", encoding="utf-8")

                logger.log(f"[RUN_ALL] Lanzando '{name}' ({'LOCAL' if is_local else cfg.get('ip')})...")

                proc = subprocess.Popen(
                    argv,
                    cwd=workdir if is_local else PROJECT_ROOT_DIR,
                    env=env,
                    stdin=subprocess.PIPE,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True,
                    bufsize=1,
                    preexec_fn=os.setsid,
                )

                t = threading.Thread(
                    target=_stream_output,
                    args=(name, proc, color, use_ansi, logger, log_fp, end_sim_event if AUTO_STOP_ON_END_SIMULATION else None, end_sim_tracker if AUTO_STOP_ON_END_SIMULATION else None),
                    daemon=True,
                )
                t.start()

                running_entries.append({
                    "name": name,
                    "proc": proc,
                    "thread": t,
                    "is_local": is_local,
                    "cfg": cfg,
                })

                delay_s = float(cfg.get("delay_s", 0.0))
                if delay_s > 0.0 and idx < len(selected) - 1:
                    deadline = time.time() + delay_s
                    while time.time() < deadline and not stop_event.is_set():
                        time.sleep(0.05)

            logger.log("\n[RUN_ALL] Todos los procesos lanzados. Presiona Ctrl+C para detener todo a la vez.\n")

            end_sim_deadline = None
            while not stop_event.is_set():
                alive = [e for e in running_entries if e["proc"].poll() is None]
                if not alive:
                    logger.log("\n[RUN_ALL] Todos los procesos finalizaron por sí solos.")
                    break
                if AUTO_STOP_ON_END_SIMULATION and end_sim_event.is_set():
                    if end_sim_deadline is None:
                        tracker_entries = [e for e in running_entries if "tracker" in e["name"].lower() and e["proc"].poll() is None]
                        if tracker_entries and END_SIM_TRACKER_GRACE_SEC > 0.0:
                            logger.log(f"\n[RUN_ALL] 'End_simulation' detectado. Esperando cierre de trackers (máx {END_SIM_TRACKER_GRACE_SEC:.0f}s) antes de detener todo...")
                            end_sim_deadline = time.time() + END_SIM_TRACKER_GRACE_SEC
                        else:
                            logger.log("\n[RUN_ALL] 'End_simulation' detectado. Deteniendo todos los procesos...")
                            break
                    else:
                        tracker_alive = [e for e in running_entries if "tracker" in e["name"].lower() and e["proc"].poll() is None]
                        if not tracker_alive:
                            logger.log("\n[RUN_ALL] Trackers finalizados. Deteniendo el resto de procesos...")
                            break
                        if time.time() >= end_sim_deadline:
                            logger.log("\n[RUN_ALL] Tiempo de espera de trackers cumplido. Deteniendo todos los procesos...")
                            break
                time.sleep(0.2)

        except KeyboardInterrupt:
            pass
        finally:
            if running_entries:
                _shutdown_all(running_entries, logger, exp_id=exp_id, out_dir=out_dir)
    finally:
        if combined_log_path:
            logger.log(f"[RUN_ALL] Salida completa guardada en: {combined_log_path}")
        logger.close()


if __name__ == "__main__":
    main()