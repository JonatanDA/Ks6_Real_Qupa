#!/usr/bin/env python3
# Archivo: scripts/run_sim_ros2_p2.py
# Ubicación: ~/sim_ws_qupa/Ks6/scripts/run_sim_ros2_p2.py
# Descripción: Lanza únicamente el Gestor de Trackers que lee la telemetría de ROS 2.
# Uso: Ejecutar en Terminal 2.

import argparse
import os
import sys
import signal
import subprocess
import json
import time

_THIS_FILE_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT_DIR = os.path.dirname(_THIS_FILE_DIR) if os.path.basename(_THIS_FILE_DIR) == "scripts" else _THIS_FILE_DIR
CONFIG_JSON_PATH = f"/tmp/ks6_trackers_config_p2_{os.getpid()}.json"

# =============================================================================
# ---------- CONFIGURACIÓN DE TRACKERS ----------
# =============================================================================
# Aquí defines qué gráficas o evaluadores se abren. Si el robot (P1) no está enviando
# la telemetría de uno de estos, la ventana simplemente se quedará esperando.
TRACKERS = [
    {"script": "scripts/tracker_trayectory.py", "args": []},
    {"script": "scripts/tracker_paciencia.py", "args": []},
    {"script": "scripts/tracker_calidad_imitacion.py", "args": []},
    {"script": "scripts/tracker_varianza.py", "args": []},
]

# 1 = Solo errores y avisos de trackers
# 2 = Muestra también qué datos crudos está pasando a los trackers (el eco de la telemetría)
NIVEL_LOG_P2 = 1

def print_log(msg):
    sys.stdout.write(msg + "\n")
    sys.stdout.flush()

def _build_trackers_with_out_dir(out_dir):
    if not out_dir:
        return [dict(t, args=list(t.get("args", []) or [])) for t in TRACKERS]

    base_dir = os.path.abspath(out_dir)
    subdir_map = {
        "tracker_trayectory.py": ("--csv-dir", os.path.join(base_dir, "Data")),
        "tracker_varianza.py": ("--out-dir", os.path.join(base_dir, "Varianza")),
        "tracker_calidad_imitacion.py": ("--out-dir", os.path.join(base_dir, "Calidad_Imitacion")),
    }
    resolved = []
    for t in TRACKERS:
        t_copy = dict(t)
        t_args = list(t.get("args", []) or [])
        script_base = os.path.basename(t.get("script", ""))
        if script_base in subdir_map:
            flag, target_dir = subdir_map[script_base]
            if flag not in t_args and "--out-dir" not in t_args:
                t_args.extend([flag, target_dir])
        t_copy["args"] = t_args
        resolved.append(t_copy)
    return resolved


def main():
    parser = argparse.ArgumentParser(description="Lanza el Gestor de Trackers (P2) escuchando /ks6/telemetry.")
    parser.add_argument(
        "--out-dir",
        type=str,
        default=None,
        help="Carpeta base del experimento para propagar Data/, Varianza/ y Calidad_Imitacion/ a los trackers.",
    )
    args, _ = parser.parse_known_args()

    os.chdir(PROJECT_ROOT_DIR)
    resolved_trackers = _build_trackers_with_out_dir(args.out_dir)

    with open(CONFIG_JSON_PATH, "w", encoding="utf-8") as f:
        json.dump({"trackers": resolved_trackers}, f, indent=2)

    run_env = os.environ.copy()
    run_env["PYTHONUNBUFFERED"] = "1"
    existing_py_path = run_env.get("PYTHONPATH", "")
    extra_py_paths = f"{PROJECT_ROOT_DIR}:{os.path.join(PROJECT_ROOT_DIR, 'Controller')}:{os.path.join(PROJECT_ROOT_DIR, 'scripts')}"
    run_env["PYTHONPATH"] = f"{extra_py_paths}:{existing_py_path}" if existing_py_path else extra_py_paths

    tm_proc = None

    try:
        print_log("\n===========================================================")
        print_log(" INICIANDO TERMINAL 2: GESTOR DE TRACKERS (P2)")
        print_log("===========================================================")
        
        tm_cmd = [
            sys.executable, "-u", "Controller/tracker_manager_node.py",
            "--ros-args", 
            "-p", f"config_file:={CONFIG_JSON_PATH}",
            "-p", f"auto_stop_on_end:=true",
            "-p", f"nivel_log:={NIVEL_LOG_P2}"
        ]
        
        print_log("[P2] Lanzando tracker_manager_node.py...")
        print_log(f"[P2] Ejecutando {len(TRACKERS)} trackers.")
        if NIVEL_LOG_P2 == 1:
            print_log("[P2] Modo Silencioso: Ocultando flujo de datos crudos (Eco ROS 2).")
        print_log("[P2] Escuchando red ROS 2 (/ks6/telemetry)...\n")
        
        stop_requested = False

        def _sigterm_handler(signum, frame):
            nonlocal stop_requested
            stop_requested = True

        signal.signal(signal.SIGTERM, _sigterm_handler)

        tm_proc = subprocess.Popen(tm_cmd, env=run_env)
        
        while tm_proc.poll() is None and not stop_requested:
            time.sleep(0.25)

        if stop_requested:
            print_log("\n[P2] Señal de cierre recibida. Esperando guardado de trackers...")

    except KeyboardInterrupt:
        print_log("\n[P2] Interrumpido (Ctrl+C). Esperando guardado de gráficas y CSVs...")
    finally:
        if tm_proc and tm_proc.poll() is None:
            try:
                tm_proc.send_signal(signal.SIGINT)
            except Exception:
                pass
            try:
                tm_proc.wait(timeout=18.0)
            except subprocess.TimeoutExpired:
                print_log("[P2] Timeout esperando guardado de trackers; forzando cierre...")
                tm_proc.terminate()
                try:
                    tm_proc.wait(timeout=3.0)
                except subprocess.TimeoutExpired:
                    tm_proc.kill()
            
        if os.path.exists(CONFIG_JSON_PATH):
            os.remove(CONFIG_JSON_PATH)

if __name__ == '__main__':
    main()