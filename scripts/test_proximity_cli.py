#!/usr/bin/env python3
# Archivo: Ks6_Real_Qupa/scripts/test_proximity_cli.py
# Ubicación: ~/sim_ws_qupa/Ks6_Real_Qupa/scripts/test_proximity_cli.py
# Descripción:
#   Monitor en tiempo real de los sensores de proximidad IR (/{robot_id}/scan)
#   y del mapeo exacto usado por Functions/sensors.py (process_laser_scan + proximidad).
#   Útil para medir con regla qué valores [0.0..1.0] y distancias [cm] entrega cada
#   sensor y a qué distancia exacta se dispara PROX_CRITICAL_THRESHOLD (0.80).
#
# Uso en el Qupa:
#   python3 scripts/test_proximity_cli.py --id 48
#   python3 scripts/test_proximity_cli.py --id 48 --threshold 0.80 --hz 5

import argparse
import math
import os
import sys
import time
from types import SimpleNamespace

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.dirname(SCRIPT_DIR)
if REPO_ROOT not in sys.path:
    sys.path.insert(0, REPO_ROOT)

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

from Functions import sensors as Sensors

DEFAULT_DIST_SENS = [0, -45, 45, -90, 90, 180]


def normalize_robot_id(raw_id: str) -> str:
    rid = str(raw_id).strip()
    if not rid:
        return "qupa_48"
    if rid.startswith("qupa_"):
        return rid
    return f"qupa_{rid}"


class ProximityMonitorNode(Node):
    def __init__(self, robot_id: str, threshold: float, hz: float, show_raw: bool):
        super().__init__(f"test_proximity_cli_{robot_id}")
        self.robot_id = robot_id
        self.threshold = float(threshold)
        self.show_raw = bool(show_raw)
        self.topic = f"/{self.robot_id}/scan"

        # Objeto robot mínimo compatible con Functions/sensors.py
        self.rob = SimpleNamespace(
            id=self.robot_id,
            prox_sensors=[{"angulo": float(a), "valor": 0.0} for a in DEFAULT_DIST_SENS],
        )

        self.last_msg = None
        self.msg_count = 0
        self.last_msg_t = None
        self.header_printed = False

        self.create_subscription(LaserScan, self.topic, self._scan_cb, 10)
        self.create_timer(1.0 / max(0.5, float(hz)), self._print_tick)

        print("=================================================================")
        print(f" MONITOR DE SENSORES DE PROXIMIDAD IR -> {self.robot_id}")
        print("=================================================================")
        print(f" Tópico LaserScan: {self.topic}")
        print(f" Ángulos mapeados: {DEFAULT_DIST_SENS}")
        print(f" Umbral crítico:   {self.threshold:.2f} (PROX_CRITICAL_THRESHOLD)")
        print(" Presiona Ctrl+C para salir.\n")
        print(f"[ESPERANDO] Mensajes en {self.topic}...")

    def _scan_cb(self, msg: LaserScan):
        self.last_msg = msg
        self.msg_count += 1
        self.last_msg_t = time.monotonic()
        Sensors.process_laser_scan(self.rob, msg)

    def _map_index(self, msg: LaserScan, angle_deg: float):
        n = len(msg.ranges)
        if n == 0 or msg.angle_increment == 0.0:
            return None, float("nan")
        two_pi = 2.0 * math.pi
        target_rad = math.radians(angle_deg)
        rel_rad = (target_rad - msg.angle_min) % two_pi
        step_idx = int(round(rel_rad / abs(msg.angle_increment)))
        effective_n = (
            (n - 1)
            if (n > 1 and abs((n - 1) * abs(msg.angle_increment) - two_pi) < 1e-2)
            else n
        )
        idx = step_idx % effective_n
        return idx, msg.ranges[idx]

    def _fmt_cm(self, r_m: float) -> str:
        if r_m is None or math.isnan(r_m):
            return "   NaN"
        if math.isinf(r_m):
            return "   inf"
        return f"{r_m * 100.0:6.1f}"

    def _print_tick(self):
        msg = self.last_msg
        if msg is None:
            return

        if not self.header_printed:
            self.header_printed = True
            r_min_eff = max(0.02, msg.range_min if msg.range_min > 0.0 else 0.06)
            r_max_eff = min(0.35, msg.range_max if msg.range_max > 0.0 else 0.35)
            print("\n[OK] Primer LaserScan recibido:")
            print(
                f"  len(ranges)={len(msg.ranges)} | "
                f"angle_min={math.degrees(msg.angle_min):.1f}° | "
                f"angle_max={math.degrees(msg.angle_max):.1f}° | "
                f"angle_inc={math.degrees(msg.angle_increment):.1f}°"
            )
            print(
                f"  msg range_min={msg.range_min * 100.0:.1f} cm, "
                f"range_max={msg.range_max * 100.0:.1f} cm | "
                f"sensors.py efectivo: [{r_min_eff * 100.0:.1f} .. {r_max_eff * 100.0:.1f}] cm\n"
            )

        det = Sensors.proximidad(self.rob, modo_detallado=True)
        prom_v = det["prom_val"]["valor"]
        prom_a = det["prom_val"]["angulo"]
        max_v = det["max_val"]["valor"]
        max_a = det["max_val"]["angulo"]
        age_ms = (time.monotonic() - self.last_msg_t) * 1000.0 if self.last_msg_t else 0.0
        crit_tag = "  <<< CRITICO (DISPARA EVASION!) >>>" if prom_v > self.threshold else ""

        print("-" * 78)
        print(
            f"[scan #{self.msg_count:4d} | edad={age_ms:4.0f}ms]  "
            f"prom_v={prom_v:.3f} @ {prom_a:+6.1f}°  |  "
            f"max_v={max_v:.3f} @ {max_a:+6.1f}°{crit_tag}"
        )

        # Tabla de los 6 sensores mapeados por Functions/sensors.py
        print("  ang(°) | idx |  r_raw(cm) | valor[0..1] | barra")
        for s in self.rob.prox_sensors:
            ang = s["angulo"]
            val = float(s["valor"])
            idx, r_m = self._map_index(msg, ang)
            bar_len = int(round(max(0.0, min(1.0, val)) * 20))
            bar = "#" * bar_len + "." * (20 - bar_len)
            idx_str = f"{idx:3d}" if idx is not None else "  -"
            print(f"  {ang:+6.1f} | {idx_str} | {self._fmt_cm(r_m)} cm  |    {val:5.3f}    | [{bar}]")

        if self.show_raw:
            raw_parts = []
            for i, r in enumerate(msg.ranges):
                ang_i = math.degrees(msg.angle_min + i * msg.angle_increment)
                raw_parts.append(f"[{i}@{ang_i:+.0f}°]={self._fmt_cm(r).strip()}cm")
            print("  RAW: " + " | ".join(raw_parts))


def main():
    parser = argparse.ArgumentParser(
        description="Monitor en tiempo real de sensores de proximidad IR (/{robot_id}/scan)."
    )
    parser.add_argument("--id", required=True, help="ID del Qupa (ej: 48, qupa_48, AE)")
    parser.add_argument(
        "--threshold",
        type=float,
        default=0.80,
        help="Umbral crítico de evasión (default: 0.80)",
    )
    parser.add_argument(
        "--hz",
        type=float,
        default=4.0,
        help="Frecuencia de impresión en consola en Hz (default: 4.0)",
    )
    parser.add_argument(
        "--no_raw",
        action="store_true",
        help="Ocultar el vector crudo completo de msg.ranges",
    )
    args = parser.parse_args()

    robot_id = normalize_robot_id(args.id)
    rclpy.init()
    node = ProximityMonitorNode(
        robot_id=robot_id,
        threshold=args.threshold,
        hz=args.hz,
        show_raw=not args.no_raw,
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\n[SALIDA] Monitor detenido por el usuario.")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()