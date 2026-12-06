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
    {"script": "scripts/tracker_paciencia.py", "args": []},  # Desactivado por defecto
    {"script": "scripts/tracker_calidad_imitacion.py", "args": []},
    {"script": "scripts/tracker_varianza.py", "args": []},
]

# 0 = Silencio total (solo errores graves)
# 1 = Solo errores y avisos de trackers
# 2 = Muestra también qué datos crudos está pasando a los trackers (el eco de la telemetría)
NIVEL_LOG_P2 = 0

def print_log(msg):
    sys.stdout.write(msg + "\n")
    sys.stdout.flush()

def _build_trackers_for_owner(base_dir, owner=None, owner_idx=0, no_patience=False):
    subdir_map = {
        "tracker_trayectory.py": ("--csv-dir", os.path.join(base_dir, "Data") if base_dir else None),
        "tracker_varianza.py": ("--out-dir", os.path.join(base_dir, "Varianza") if base_dir else None),
        "tracker_calidad_imitacion.py": ("--out-dir", os.path.join(base_dir, "Calidad_Imitacion") if base_dir else None),
    }
    resolved = []
    for t in TRACKERS:
        script_base = os.path.basename(t.get("script", ""))
        if no_patience and script_base == "tracker_paciencia.py":
            continue
        t_copy = dict(t)
        t_args = list(t.get("args", []) or [])
        if script_base in subdir_map:
            flag, target_dir = subdir_map[script_base]
            if target_dir and flag not in t_args and "--out-dir" not in t_args:
                t_args.extend([flag, target_dir])
        if owner and script_base == "tracker_trayectory.py":
            if "--title" not in t_args:
                t_args.extend(["--title", f"Observación ({owner})"])
            if "--pos-x" not in t_args:
                t_args.extend(["--pos-x", str(80 + owner_idx * 680)])
            if "--pos-y" not in t_args:
                t_args.extend(["--pos-y", "180"])
        t_copy["args"] = t_args
        if owner:
            t_copy["owner"] = owner
        resolved.append(t_copy)
    return resolved


def _build_trackers_with_out_dir(out_dir, apprentices=None, no_patience=False):
    clean_apps = [a.strip() for a in (apprentices or []) if a and a.strip()]
    base_root = os.path.abspath(out_dir) if out_dir else None

    if len(clean_apps) >= 2:
        all_resolved = []
        for idx, rid in enumerate(clean_apps):
            owner_dir = os.path.join(base_root, rid) if base_root else None
            all_resolved.extend(_build_trackers_for_owner(owner_dir, owner=rid, owner_idx=idx, no_patience=no_patience))
        return all_resolved

    return _build_trackers_for_owner(base_root, owner=None, owner_idx=0, no_patience=no_patience)


def main():
    parser = argparse.ArgumentParser(description="Lanza el Gestor de Trackers (P2) escuchando /ks6/telemetry.")
    parser.add_argument(
        "--out-dir",
        type=str,
        default=None,
        help="Carpeta base del experimento para propagar Data/, Varianza/ y Calidad_Imitacion/ a los trackers.",
    )
    parser.add_argument(
        "--apprentices",
        type=str,
        default=None,
        help="Lista separada por comas de IDs de aprendices (ej: qupa_AE,qupa_48) para abrir trackers separados por aprendiz.",
    )
    parser.add_argument(
        "--no-patience",
        action="store_true",
        help="Omitir tracker_paciencia.py (útil en Caso 0 single-shot).",
    )
    args, _ = parser.parse_known_args()

    apprentices_list = [x.strip() for x in args.apprentices.split(",") if x.strip()] if args.apprentices else []
    os.chdir(PROJECT_ROOT_DIR)
    resolved_trackers = _build_trackers_with_out_dir(args.out_dir, apprentices=apprentices_list, no_patience=args.no_patience)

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
        print_log(f"[P2] Ejecutando {len(resolved_trackers)} tracker(s)" + (f" para aprendices: {apprentices_list}" if len(apprentices_list) >= 2 else "") + ".")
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