#!/usr/bin/env python3
# Archivo: Ks6/Controller/tracker_manager_node.py
# Ubicación: ~/sim_ws_qupa/Ks6/Controller/tracker_manager_node.py
# Descripción:
#   Nodo central receptor de telemetría en ROS 2 (Fase 2 de Ks6).
#   Recibe la lista de TRACKERS desde el JSON de configuración, los levanta como
#   subprocesos con stdin=subprocess.PIPE y les reenvía por stdin cada línea recibida
#   en /ks6/telemetry_init (RELIABLE + TRANSIENT_LOCAL) y /ks6/telemetry (RELIABLE),
#   manteniendo los 9 scripts tracker_*.py y evaluator_*.py 100% intactos.
#   Incluye resaltado en tiempo real de eventos de CHOQUE con contador, hora y tick.

import json
import os
import signal
import subprocess
import sys
import threading
import time

_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
_PROJECT_ROOT = os.path.dirname(_THIS_DIR) if os.path.basename(_THIS_DIR) == "Controller" else _THIS_DIR
for _p in (_THIS_DIR, _PROJECT_ROOT):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from Functions import shared_config

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


class TrackerManagerNode(Node):
    def __init__(self):
        super().__init__(
            'ks6_tracker_manager_node',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, False)],  # Reloj de pared: compatible con Gazebo y robots reales
        )

        self.declare_parameter('config_file', '/tmp/ks6_robots_config.json')
        self.declare_parameter('auto_stop_on_end', True)
        self.declare_parameter('max_idle_timeout_sec', 240.0)
        self.declare_parameter('nivel_log', 2)

        self.config_file = self.get_parameter('config_file').get_parameter_value().string_value
        self.auto_stop_on_end = self.get_parameter('auto_stop_on_end').get_parameter_value().bool_value
        self.max_idle_timeout_sec = self.get_parameter('max_idle_timeout_sec').get_parameter_value().double_value
        self.nivel_log = self.get_parameter('nivel_log').get_parameter_value().integer_value

        self.print_lock = threading.Lock()
        self.stdin_lock = threading.Lock()
        self.tracker_procs = []
        self.tracker_owners = {}          # pid -> owner robot_id (o None si modo único)
        self.expected_owners = set()
        self.ended_owners = set()
        self.tracker_activity = {}
        self.end_received = False
        self.shutdown_complete = False
        self.last_timer_tick = None
        self.collision_count = 0
        self._use_ansi = bool(getattr(sys.stdout, "isatty", lambda: False)())

        trackers_cfg = []
        if self.config_file and os.path.exists(self.config_file):
            try:
                with open(self.config_file, 'r', encoding='utf-8') as f:
                    data = json.load(f)
                trackers_cfg = data.get('trackers', []) or []
            except Exception as e:
                self._log(f"[TrackerManager] Error leyendo {self.config_file}: {e}", 0)

        self._spawn_trackers(trackers_cfg)

        qos_init = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=50,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        qos_stream = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=200,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.sub_init = self.create_subscription(
            String,
            shared_config.TELEMETRY_INIT_TOPIC,
            self._telemetry_init_cb,
            qos_init,
        )
        self.sub_stream = self.create_subscription(
            String,
            shared_config.TELEMETRY_TOPIC,
            self._telemetry_cb,
            qos_stream,
        )

        self.ready_pub = self.create_publisher(
            String,
            shared_config.TRACKER_READY_TOPIC,
            qos_init,
        )
        ready_msg = String()
        ready_msg.data = "READY"
        self.ready_pub.publish(ready_msg)
        self._log("[TRACKER_MANAGER_READY]", 1)

    def _log(self, msg: str, min_level: int = 1, end: str = "\n"):
        if self.nivel_log >= min_level:
            with self.print_lock:
                sys.stdout.write(msg + end)
                sys.stdout.flush()

    def _monitor_tracker_stdout(self, p, p_pid):
        buffer_line = ""
        while True:
            char = p.stdout.read(1)
            if not char:
                if buffer_line and self.nivel_log >= 2:
                    with self.print_lock:
                        sys.stdout.write(buffer_line)
                        sys.stdout.flush()
                break

            buffer_line += char
            if char == '\n' or char == '\r':
                if self.nivel_log >= 2:
                    with self.print_lock:
                        sys.stdout.write(buffer_line)
                        sys.stdout.flush()
                buffer_line = ""

            self.tracker_activity[p_pid] = time.time()

    def _spawn_trackers(self, trackers_cfg: list):
        run_env = os.environ.copy()
        run_env["PYTHONUNBUFFERED"] = "1"

        for t_conf in trackers_cfg:
            script_rel = t_conf.get("script", "")
            script_args = t_conf.get("args", []) or []
            owner = t_conf.get("owner", None)
            owner_clean = str(owner).strip() if owner else None
            script_path = (
                script_rel
                if os.path.isabs(script_rel)
                else os.path.join(_PROJECT_ROOT, script_rel)
            )
            if not os.path.exists(script_path):
                self._log(f"[Gestor] Aviso: No se encontró {script_rel}, omitiendo...", 1)
                continue

            cmd = [sys.executable, "-u", script_path] + [str(a) for a in script_args]
            try:
                owner_tag = f" [{owner_clean}]" if owner_clean else ""
                self._log(f"[Gestor] Lanzando tracker{owner_tag}: {script_rel}...", 1)
                p = subprocess.Popen(
                    cmd,
                    stdin=subprocess.PIPE,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True,
                    bufsize=1,
                    env=run_env,
                    cwd=_PROJECT_ROOT,
                    start_new_session=True,
                )
                self.tracker_procs.append(p)
                self.tracker_owners[p.pid] = owner_clean
                if owner_clean:
                    self.expected_owners.add(owner_clean)
                self.tracker_activity[p.pid] = time.time()

                t = threading.Thread(
                    target=self._monitor_tracker_stdout,
                    args=(p, p.pid),
                    daemon=True,
                )
                t.start()
            except FileNotFoundError as e:
                self._log(f"[Gestor] Error al lanzar {script_rel}: {e}", 0)

    def _format_collision_banner(self, subline: str) -> str:
        self.collision_count += 1
        now_str = time.strftime("%H:%M:%S")
        tick_str = f"Timer={self.last_timer_tick}" if self.last_timer_tick is not None else "Timer=?"
        banner = (
            "=================================================================\n"
            f" [CHOQUE #{self.collision_count} | {now_str} | {tick_str}] {subline.strip()}\n"
            "=================================================================\n"
        )
        if self._use_ansi:
            return f"\033[1;91m{banner}\033[0m"
        return banner

    @staticmethod
    def _split_sender_prefix(line: str):
        if line.startswith("@") and "|" in line:
            head, body = line.split("|", 1)
            sender = head[1:].strip()
            if sender:
                return sender, body
        return None, line

    def _forward_line(self, raw_data: str):
        if raw_data is None:
            return
        for raw_subline in str(raw_data).splitlines():
            sender_id, subline = self._split_sender_prefix(raw_subline)
            stripped = subline.strip()
            if stripped.startswith("Timer="):
                self.last_timer_tick = stripped.split("=", 1)[1].strip()

            line_with_nl = subline + "\n"
            display_line = f"[{sender_id}] {line_with_nl}" if (sender_id and len(self.expected_owners) > 1) else line_with_nl
            is_collision = "CHOQUE" in subline.upper()

            with self.print_lock:
                if is_collision:
                    banner_src = f"[{sender_id}] {subline}" if sender_id else subline
                    sys.stdout.write(self._format_collision_banner(banner_src))
                else:
                    sys.stdout.write(display_line)
                sys.stdout.flush()

            with self.stdin_lock:
                for p in self.tracker_procs:
                    if p.poll() is not None or not p.stdin or p.stdin.closed:
                        continue
                    p_owner = self.tracker_owners.get(p.pid)
                    # Enrutamiento:
                    # - Sin sender_id (maestro): broadcast a TODOS los trackers
                    # - Con sender_id (aprendiz): solo a trackers de ese owner (o owner None en modo único)
                    if sender_id is not None and p_owner is not None and p_owner.lower() != sender_id.lower():
                        continue
                    try:
                        p.stdin.write(line_with_nl)
                        p.stdin.flush()
                    except OSError:
                        pass

            if "End_simulation" in subline and not self.end_received:
                if self.expected_owners and sender_id:
                    for exp_o in self.expected_owners:
                        if exp_o.lower() == sender_id.lower():
                            self.ended_owners.add(exp_o)
                    all_done = self.ended_owners >= self.expected_owners
                else:
                    all_done = True

                if all_done:
                    self.end_received = True
                    if self.auto_stop_on_end:
                        threading.Thread(target=self._finalize_trackers, daemon=True).start()

    def _telemetry_init_cb(self, msg: String):
        self._forward_line(msg.data)

    def _telemetry_cb(self, msg: String):
        self._forward_line(msg.data)

    def _finalize_trackers(self):
        with self.stdin_lock:
            for p in self.tracker_procs:
                if p.stdin and not p.stdin.closed:
                    try:
                        p.stdin.close()
                    except Exception:
                        pass

        self._log(
            f"[+] Esperando a que los trackers finalicen sus tareas (Timeout: {int(self.max_idle_timeout_sec)}s)...",
            1,
        )
        wait_start = time.time()
        while self.tracker_procs:
            for p in list(self.tracker_procs):
                if p.poll() is not None:
                    self.tracker_procs.remove(p)
                    continue

                # Reiniciar referencia de inactividad al recibir End_simulation para no matar
                # trackers silenciosos (ej. tracker_trayectory / tracker_paciencia) tras corridas > 240s
                last_active = max(self.tracker_activity.get(p.pid, wait_start), wait_start)
                if self.auto_stop_on_end and (time.time() - last_active) > self.max_idle_timeout_sec:
                    self._log(f"\n[!] ERROR: Tracker PID:{p.pid} congelado. Matando...", 0)
                    p.terminate()
                    try:
                        p.wait(timeout=5)
                    except Exception:
                        p.kill()
                    self.tracker_procs.remove(p)
            time.sleep(0.5)

        self._log(f"\n[+] Resumen de colisiones detectadas: {self.collision_count}", 1)
        self._log("[+] Todos los procesos y trackers han finalizado.", 1)
        self.shutdown_complete = True

    def terminate_all_trackers(self, graceful_timeout_sec: float = 15.0):
        if getattr(self, "_terminating", False):
            return
        self._terminating = True

        # 1. Cerrar stdin de todos los trackers para que salgan del bucle de lectura
        #    y ejecuten normalmente el guardado de gráficas PNG y CSVs (incl. tracker_varianza).
        with self.stdin_lock:
            for p in self.tracker_procs:
                try:
                    if p.stdin and not p.stdin.closed:
                        p.stdin.close()
                except Exception:
                    pass

        alive = [p for p in self.tracker_procs if p.poll() is None]
        if alive and graceful_timeout_sec > 0.0:
            self._log(
                f"\n[+] Cierre solicitado (Ctrl+C/SIGTERM). Esperando hasta {int(graceful_timeout_sec)}s "
                f"a que {len(alive)} tracker(s) guarden gráficas y CSVs...",
                1,
            )
            deadline = time.time() + graceful_timeout_sec
            while time.time() < deadline:
                if all(p.poll() is not None for p in self.tracker_procs):
                    break
                time.sleep(0.2)

        # 2. Solo forzar cierre en trackers que no terminaron dentro del margen
        for p in self.tracker_procs:
            if p.poll() is None:
                self._log(f"[!] Tracker PID:{p.pid} no cerró a tiempo; enviando SIGTERM...", 1)
                try:
                    p.terminate()
                except Exception:
                    pass

        if any(p.poll() is None for p in self.tracker_procs):
            time.sleep(0.5)
            for p in self.tracker_procs:
                if p.poll() is None:
                    try:
                        p.kill()
                    except Exception:
                        pass

        self._log(f"\n[+] Resumen de colisiones detectadas: {self.collision_count}", 1)
        self._log("[+] Todos los procesos y trackers han finalizado.", 1)
        self.shutdown_complete = True


def main(args=None):
    rclpy.init(args=args)
    node = TrackerManagerNode()
    stop_requested = False

    def _handle_stop_signal(signum, frame):
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGTERM, _handle_stop_signal)

    try:
        while rclpy.ok() and not node.shutdown_complete and not stop_requested:
            rclpy.spin_once(node, timeout_sec=0.1)
        if stop_requested and not node.shutdown_complete:
            node.terminate_all_trackers(graceful_timeout_sec=15.0)
    except KeyboardInterrupt:
        node.terminate_all_trackers(graceful_timeout_sec=15.0)
    finally:
        if not node.shutdown_complete:
            node.terminate_all_trackers(graceful_timeout_sec=15.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()