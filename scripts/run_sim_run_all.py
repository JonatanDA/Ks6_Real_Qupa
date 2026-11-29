#!/usr/bin/env python3
# Archivo: scripts/run_sim_run_all.py
# Ubicación: ~/sim_ws/Ks6_Real_Qupa/scripts/run_sim_run_all.py (PC Central)
# Descripción:
#   Orquestador ligero para:
#     1) Ejecutar `git pull origin main` en paralelo en cada Qupa habilitado (avisando si alguno falla).
#     2) Lanzar simultáneamente el Gestor de Trackers (P2) en la PC y los controladores P0 en cada Qupa vía SSH.
#     3) Detener todos los procesos en simultáneo y de forma ordenada con un solo Ctrl+C.
#
# Uso:
#   python3 scripts/run_sim_run_all.py
#   python3 scripts/run_sim_run_all.py --dry-run
#   python3 scripts/run_sim_run_all.py --no-pull
#   python3 scripts/run_sim_run_all.py --only tracker_p2,master_D2

import argparse
import concurrent.futures
import datetime
import os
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
SHUTDOWN_TIMEOUT_SEC = 6.0
SAVE_LOGS            = True
LOGS_BASE_DIR        = os.path.join(PROJECT_ROOT_DIR, "logs_run_all")

# Sincronización automática con Git antes de lanzar los controladores
AUTO_GIT_PULL        = True    # True: hace `git pull origin main` en cada robot remoto habilitado antes de lanzar
GIT_PULL_REMOTE      = "origin"
GIT_PULL_BRANCH      = "main"
GIT_PULL_ON_LOCAL    = False   # False: no hace pull en la PC (donde normalmente editas/haces push)
GIT_PULL_TIMEOUT_SEC = 25
ABORT_ON_PULL_ERROR  = True    # True: si algún robot da error en git pull, avisa y cancela el lanzamiento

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
#   "ip"      : IP del dispositivo ("192.168.0.105" o "local" -> corre en esta PC; otra IP -> vía SSH)
#   "cmd"     : Comando a ejecutar dentro del repositorio Ks6_Real_Qupa
#   "delay_s" : Segundos de espera DESPUÉS de lanzar esta entrada antes de pasar a la siguiente (0 = inmediato)
#   "enabled" : True para incluirlo en el lanzamiento, False para omitirlo
#   "user"    : (Opcional) usuario SSH (default: DEFAULT_SSH_USER = "qupa")
#   "workdir" : (Opcional) carpeta de trabajo (default: DEFAULT_REMOTE_DIR en remoto / PROJECT_ROOT_DIR en local)
LAUNCH_CONFIG = {
    "tracker_p2": {
        "ip": "192.168.0.105",
        "cmd": "python3 scripts/run_sim_ros2_p2.py",
        "delay_s": 2.0,
        "enabled": True,
    },
    "master_D2": {
        "ip": "192.168.0.116",
        "cmd": "python3 scripts/run_sim_ros2_p0.py --id D2 --role master --figura triangulo_regular --no_imu",
        "delay_s": 0.0,
        "enabled": True,
    },
    # "apprentice_AE": {
    #     "ip": "192.168.0.117",
    #     "cmd": "python3 scripts/run_sim_ros2_p0.py --id AE --role apprentice --no_camera",
    #     "delay_s": 0.0,
    #     "enabled": False,
    # },
    # --- Ejemplos listos para activar en Etapas 3 y 4 ---
    # "qupa_48": {
    #     "ip": "192.168.0.114",
    #     "cmd": "python3 scripts/run_sim_ros2_p0.py --id 48 --role apprentice --no_camera",
    #     "delay_s": 0.0,
    #     "enabled": False,
    # },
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
    # "global_tracking": {
    #     "ip": "192.168.0.105",
    #     "cmd": "python3 scripts/global_tracking_node.py",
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


def _is_local_ip(ip: str) -> bool:
    clean = str(ip or "").strip().lower()
    return clean in ("", "local", "localhost", "127.0.0.1", LOCAL_PC_IP.lower())


def _build_command(name: str, cfg: dict):
    ip = str(cfg.get("ip", "local")).strip()
    raw_cmd = str(cfg.get("cmd", "")).strip()
    is_local = _is_local_ip(ip)

    if is_local:
        workdir = os.path.expanduser(str(cfg.get("workdir", PROJECT_ROOT_DIR)))
        argv = shlex.split(raw_cmd)
        return True, argv, workdir, raw_cmd

    user = str(cfg.get("user", DEFAULT_SSH_USER)).strip()
    remote_dir = str(cfg.get("workdir", DEFAULT_REMOTE_DIR)).strip()
    remote_script = f"{REMOTE_ENV_BOOTSTRAP} && cd {remote_dir} && {raw_cmd}"
    argv = [
        "ssh",
        "-tt",
        "-o", f"ConnectTimeout={SSH_CONNECT_TIMEOUT}",
        "-o", "ServerAliveInterval=5",
        "-o", "ServerAliveCountMax=3",
        f"{user}@{ip}",
        f"bash -lc {shlex.quote(remote_script)}",
    ]
    display_cmd = f"ssh -tt {user}@{ip} 'cd {remote_dir} && {raw_cmd}'"
    return False, argv, PROJECT_ROOT_DIR, display_cmd


def _run_git_pull_one(label: str, is_local: bool, user: str, ip: str, workdir: str):
    pull_cmd = f"git pull {GIT_PULL_REMOTE} {GIT_PULL_BRANCH}"
    if is_local:
        argv = ["git", "pull", GIT_PULL_REMOTE, GIT_PULL_BRANCH]
        cwd = os.path.expanduser(workdir)
    else:
        argv = [
            "ssh",
            "-o", "BatchMode=yes",
            "-o", f"ConnectTimeout={SSH_CONNECT_TIMEOUT}",
            f"{user}@{ip}",
            f"bash -lc {shlex.quote(f'cd {workdir} && {pull_cmd}')}",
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
        combined = "\n".join(x for x in (res.stdout.strip(), res.stderr.strip()) if x).strip()
        return {
            "label": label,
            "ip": "LOCAL" if is_local else ip,
            "ok": (res.returncode == 0),
            "code": res.returncode,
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


def _sync_git_repos(selected: list, pull_local: bool, use_ansi: bool) -> bool:
    targets = []
    seen_keys = set()

    for name, cfg in selected:
        ip = str(cfg.get("ip", "local")).strip()
        is_local = _is_local_ip(ip)
        if is_local and not pull_local:
            continue
        user = str(cfg.get("user", DEFAULT_SSH_USER)).strip()
        workdir = str(cfg.get("workdir", PROJECT_ROOT_DIR if is_local else DEFAULT_REMOTE_DIR)).strip()
        key = ("LOCAL", workdir) if is_local else (user, ip, workdir)
        if key in seen_keys:
            continue
        seen_keys.add(key)
        targets.append((name, is_local, user, ip, workdir))

    if not targets:
        return True

    print(f"[GIT PULL] Ejecutando `git pull {GIT_PULL_REMOTE} {GIT_PULL_BRANCH}` en {len(targets)} destino(s)...")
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
            first_line = r["output"].splitlines()[-1] if r["output"] else "OK"
            tag = f"{_ANSI_GREEN}[OK]{_ANSI_RESET}" if use_ansi else "[OK]"
            print(f"  {tag} {r['label']} ({r['ip']}): {first_line}")
        else:
            failed.append(r)
            tag = f"{_ANSI_RED}[ERROR]{_ANSI_RESET}" if use_ansi else "[ERROR]"
            print(f"  {tag} {r['label']} ({r['ip']}) [code={r['code']}]:")
            for line in r["output"].splitlines():
                print(f"         {line}")

    if failed:
        banner = (
            f"\n[GIT PULL] Falló en {len(failed)} equipo(s): "
            + ", ".join(f"{r['label']} ({r['ip']})" for r in failed)
        )
        if use_ansi:
            print(f"{_ANSI_RED}{banner}{_ANSI_RESET}\n")
        else:
            print(f"{banner}\n")
        return False

    print("[GIT PULL] Todos los equipos quedaron sincronizados.\n")
    return True


def _stream_output(name: str, proc: subprocess.Popen, color: str, use_ansi: bool, print_lock: threading.Lock, log_fp=None):
    prefix = f"{color}[{name}]{_ANSI_RESET} " if use_ansi else f"[{name}] "
    try:
        for line in iter(proc.stdout.readline, ""):
            if not line:
                break
            clean = line.rstrip("\r\n")
            with print_lock:
                sys.stdout.write(f"{prefix}{clean}\n")
                sys.stdout.flush()
            if log_fp is not None:
                try:
                    log_fp.write(f"{clean}\n")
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


def _shutdown_all(running_entries: list, print_lock: threading.Lock):
    with print_lock:
        sys.stdout.write("\n[RUN_ALL] Deteniendo todos los procesos en simultáneo...\n")
        sys.stdout.flush()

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
            with print_lock:
                sys.stdout.write(f"[RUN_ALL] Forzando cierre de '{entry['name']}' (PID {p.pid})...\n")
                sys.stdout.flush()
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

    with print_lock:
        sys.stdout.write("[RUN_ALL] Apagado completo.\n")
        sys.stdout.flush()


def main():
    parser = argparse.ArgumentParser(description="Sincroniza git y lanza simultáneamente P2 local y Qupas remotos (P0) por SSH.")
    parser.add_argument("--dry-run", action="store_true", help="Muestra los comandos que se lanzarían sin ejecutarlos.")
    parser.add_argument("--only", type=str, default=None, help="Lista separada por comas de entradas a lanzar (ej: tracker_p2,master_D2).")
    parser.add_argument("--no-pull", action="store_true", help="Omitir el `git pull origin main` automático en esta corrida.")
    parser.add_argument("--pull-local", action="store_true", help="Ejecutar también `git pull origin main` en la PC local.")
    parser.add_argument("--no-logs", action="store_true", help="No guardar archivos .log en logs_run_all/.")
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

    do_pull = AUTO_GIT_PULL and (not args.no_pull)
    pull_local = GIT_PULL_ON_LOCAL or args.pull_local
    use_ansi = bool(getattr(sys.stdout, "isatty", lambda: False)())

    print("\n=================================================================")
    print(" RUN_ALL - ORQUESTADOR MULTIRROBOT (Ks6_Real_Qupa)")
    print("=================================================================")
    print(f" Auto git pull: {'ON' if do_pull else 'OFF'} ({GIT_PULL_REMOTE}/{GIT_PULL_BRANCH} | local={'ON' if pull_local else 'OFF'})")
    for idx, (name, cfg) in enumerate(selected, 1):
        is_local, _, _, display_cmd = _build_command(name, cfg)
        mode = "LOCAL" if is_local else f"SSH ({cfg.get('ip')})"
        delay_s = float(cfg.get("delay_s", 0.0))
        print(f" {idx}. {name:15s} | {mode:20s} | delay={delay_s:.1f}s | {display_cmd}")
    print("=================================================================\n")

    if args.dry_run:
        print("[RUN_ALL] Modo --dry-run finalizado (no se ejecutó git pull ni se lanzó ningún proceso).")
        return

    if do_pull:
        all_ok = _sync_git_repos(selected, pull_local=pull_local, use_ansi=use_ansi)
        if not all_ok and ABORT_ON_PULL_ERROR:
            print("[RUN_ALL] Lanzamiento cancelado porque falló `git pull`. Corrige el error o usa `--no-pull` para omitirlo.")
            sys.exit(1)

    session_log_dir = None
    if SAVE_LOGS and not args.no_logs:
        ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        session_log_dir = os.path.join(LOGS_BASE_DIR, ts)
        os.makedirs(session_log_dir, exist_ok=True)
        print(f"[RUN_ALL] Guardando logs por proceso en: {session_log_dir}\n")

    print_lock = threading.Lock()
    running_entries = []
    stop_event = threading.Event()

    def _sigterm_handler(signum, frame):
        stop_event.set()

    signal.signal(signal.SIGTERM, _sigterm_handler)

    try:
        for idx, (name, cfg) in enumerate(selected):
            if stop_event.is_set():
                break

            is_local, argv, workdir, _ = _build_command(name, cfg)
            color = _ANSI_COLORS[idx % len(_ANSI_COLORS)]
            env = os.environ.copy()
            env["PYTHONUNBUFFERED"] = "1"

            log_fp = None
            if session_log_dir is not None:
                log_fp = open(os.path.join(session_log_dir, f"{name}.log"), "w", encoding="utf-8")

            with print_lock:
                sys.stdout.write(f"[RUN_ALL] Lanzando '{name}' ({'LOCAL' if is_local else cfg.get('ip')})...\n")
                sys.stdout.flush()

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
                args=(name, proc, color, use_ansi, print_lock, log_fp),
                daemon=True,
            )
            t.start()

            running_entries.append({
                "name": name,
                "proc": proc,
                "thread": t,
                "is_local": is_local,
            })

            delay_s = float(cfg.get("delay_s", 0.0))
            if delay_s > 0.0 and idx < len(selected) - 1:
                deadline = time.time() + delay_s
                while time.time() < deadline and not stop_event.is_set():
                    time.sleep(0.05)

        print("\n[RUN_ALL] Todos los procesos lanzados. Presiona Ctrl+C para detener todo a la vez.\n")

        while not stop_event.is_set():
            alive = [e for e in running_entries if e["proc"].poll() is None]
            if not alive:
                print("\n[RUN_ALL] Todos los procesos finalizaron por sí solos.")
                break
            time.sleep(0.3)

    except KeyboardInterrupt:
        pass
    finally:
        if running_entries:
            _shutdown_all(running_entries, print_lock)


if __name__ == "__main__":
    main()