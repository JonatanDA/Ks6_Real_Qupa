# Archivo: Functions/Observer/Winfield_Segmenter.py
# Descripción:
#   Implementación del algoritmo de observación, segmentación y parametrización de
#   Erbas, Bull & Winfield (2015) ("On the Evolution of Behaviours Through
#   Embodied Imitation", Sec. IV, Algorithms 1 & 2).
#
#   Control mediante `winfield_cfg['use_improvements']`:
#     - False (MODO PURO - fiel al paper):
#         1) filtrar_ruido(max_displacement): descarta saltos > max_displacement (Sec. IV, paso 3).
#         2) detect_seg(sensitivity, min_puntos=2, max_ruido=0.0): DetectTurns (Alg. 2) sin filtros extra.
#         3) parameterize_pure(segmentos): LineFitBetweenTurns (Alg. 2, Ec. 1-3) por segmento
#            independiente (regresión y = mx + b + proyección directa de inicio/fin), SIN cruzar
#            rectas infinitas entre segmentos consecutivos.
#     - True (CON PEQUEÑAS MEJORAS):
#         1) filtrar_ruido(max_displacement).
#         2) detect_seg(sensitivity, min_puntos=4, max_ruido=5.0): filtra micro-segmentos de ruido.
#         3) Parametrización vía SegmentParameterizer (regresión ortogonal/invertida + intersecciones).

import math

try:
    from Functions import math_helper
except ImportError:
    math_helper = None


class WinfieldSegmenter:
    LOG_MODE = 0  # 1 para activar trazas detalladas de filtrado, segmentación y parametrización

    DEFAULT_CFG = {
        'max_displacement':     8.0,   # cm/frame máx. aceptado (Winfield 2015, Sec. IV paso 3)
        'sensitivity':          1.5,   # cm/frame umbral giro vs. avance recto (DetectTurns, Alg. 2)
        'finish_only_on_green': True,  # True: no cierra por pérdida; espera LED verde de fin de patrón
        'use_improvements':     False, # False: Winfield puro del paper; True: aplica pequeñas mejoras
        'min_puntos':           4,     # Solo usado si use_improvements=True
        'max_ruido':            5.0,   # cm, solo usado si use_improvements=True
    }

    @classmethod
    def sys_log(cls, msg):
        for subline in str(msg).split("\n"):
            print(f"[PYTHON GESTOR] {subline}", flush=True)

    @staticmethod
    def _normalize_deg_180(angle_deg):
        if math_helper is not None and hasattr(math_helper, "normalize_deg_180"):
            return math_helper.normalize_deg_180(angle_deg)
        ang = float(angle_deg)
        while ang > 180.0:
            ang -= 360.0
        while ang <= -180.0:
            ang += 360.0
        return ang

    @classmethod
    def use_improvements(cls, cfg=None) -> bool:
        cfg = cfg or {}
        if 'use_improvements' in cfg:
            return bool(cfg['use_improvements'])
        # Compatibilidad hacia atrás si alguna config vieja aún usa use_noise_filter_helper
        if 'use_noise_filter_helper' in cfg:
            return bool(cfg['use_noise_filter_helper'])
        return bool(cls.DEFAULT_CFG['use_improvements'])

    @classmethod
    def filtrar_ruido(cls, xx, yy, max_displacement):
        """Filtro de desplazamiento máximo consecutivo (Winfield 2015, Sec. IV paso 3)."""
        if not xx or not yy:
            return [], []

        n = min(len(xx), len(yy))
        clean_x = [float(xx[0])]
        clean_y = [float(yy[0])]

        if cls.LOG_MODE >= 1:
            cls.sys_log(
                f"[WINFIELD filtrar_ruido] Puntos entrada: {n} | max_displacement={max_displacement:.2f} cm"
            )

        for i in range(1, n):
            x_prev = clean_x[-1]
            y_prev = clean_y[-1]
            x_curr = float(xx[i])
            y_curr = float(yy[i])
            dist = math.hypot(x_curr - x_prev, y_curr - y_prev)
            if dist <= max_displacement:
                clean_x.append(x_curr)
                clean_y.append(y_curr)

        if cls.LOG_MODE >= 1:
            cls.sys_log(
                f"[WINFIELD filtrar_ruido] Puntos aceptados: {len(clean_x)}/{n}"
            )

        return clean_x, clean_y

    @classmethod
    def detect_seg(cls, xx, yy, sensitivity, min_puntos=2, max_ruido=0.0):
        """Detección de giros por distancia consecutiva (Winfield 2015, Algorithm 2)."""
        n = min(len(xx), len(yy))
        if n < 2:
            return [], [], []

        segmentos = []
        seg_actual = []
        estaba_girando = True

        for i in range(n - 1):
            dist = math.hypot(xx[i + 1] - xx[i], yy[i + 1] - yy[i])
            if dist > sensitivity:
                if estaba_girando:
                    if len(seg_actual) > 0:
                        segmentos.append(seg_actual)
                    seg_actual = [[xx[i], yy[i]], [xx[i + 1], yy[i + 1]]]
                    estaba_girando = False
                else:
                    seg_actual.append([xx[i + 1], yy[i + 1]])
            else:
                estaba_girando = True

        if len(seg_actual) > 0:
            segmentos.append(seg_actual)

        clean_mov = []
        clean_type = []
        clean_valid = []

        for seg in segmentos:
            if len(seg) >= min_puntos:
                p_ini = seg[0]
                p_fin = seg[-1]
                dist_total = math.hypot(p_fin[0] - p_ini[0], p_fin[1] - p_ini[1])
                if dist_total > max_ruido:
                    clean_mov.append(seg)
                    clean_type.append([1] * len(seg))
                    clean_valid.append(True)

        if cls.LOG_MODE >= 1:
            lens = [len(s) for s in clean_mov]
            cls.sys_log(
                f"[WINFIELD detect_seg] sensitivity={sensitivity:.2f} cm | "
                f"brutos={len(segmentos)} -> válidos={len(clean_mov)} (puntos={lens})"
            )

        return clean_mov, clean_type, clean_valid

    @classmethod
    def _line_fit_pure(cls, points):
        """
        Ajuste lineal ordinario y = m*x + b (Erbas, Bull & Winfield 2015, Ec. 1-3)
        sobre los puntos de UN segmento independiente, devolviendo (heading_deg, displacement)
        sin calcular intersecciones con otros segmentos.
        """
        n = len(points)
        if n < 2:
            return None

        sum_x = sum(float(p[0]) for p in points)
        sum_y = sum(float(p[1]) for p in points)
        sum_xx = sum(float(p[0]) * float(p[0]) for p in points)
        sum_xy = sum(float(p[0]) * float(p[1]) for p in points)

        vx = float(points[-1][0]) - float(points[0][0])
        vy = float(points[-1][1]) - float(points[0][1])

        den = (n * sum_xx) - (sum_x * sum_x)
        if abs(den) > 1e-9:
            # Ecuaciones (2) y (3) de Erbas, Bull & Winfield (2015)
            m = ((n * sum_xy) - (sum_x * sum_y)) / den
            norm = math.hypot(1.0, m)
            ux, uy = 1.0 / norm, m / norm
            # Orientar el vector unitario de la recta en el sentido real de avance (p_0 -> p_last)
            if (vx * ux + vy * uy) < 0.0:
                ux, uy = -ux, -uy
            displacement = abs(vx * ux + vy * uy)
            if displacement < 1e-6:
                displacement = math.hypot(vx, vy)
            heading_deg = math.degrees(math.atan2(uy, ux))
        else:
            # Caso degenerado (todos los x idénticos): recta vertical sin ZeroDivisionError
            displacement = abs(vy)
            heading_deg = 90.0 if vy >= 0.0 else -90.0

        return heading_deg, displacement

    @classmethod
    def parameterize_pure(cls, segmentos_movement, valid_segments=None):
        """
        Parametrización directa fiel a Algorithm 2 de Erbas, Bull & Winfield (2015):
          for i = 1 -> size(Turns) - 1:
              move <- LineFitBetweenTurns(LinePositionList)
              MoveList <- AddNewMove(move->angle, move->displacement)
        Devuelve el mismo formato `vector_packet` de SegmentParameterizer.
        """
        if not segmentos_movement:
            return {}

        moves = []
        for idx, seg in enumerate(segmentos_movement):
            fit = cls._line_fit_pure(seg)
            if fit is None:
                continue
            heading_deg, displacement = fit
            is_valid = True
            if valid_segments is not None and idx < len(valid_segments):
                is_valid = bool(valid_segments[idx])
            moves.append((heading_deg, displacement, is_valid))

        if not moves:
            return {}

        structure_values = []
        structure_valid = []

        for i, (heading_deg, displacement, is_valid) in enumerate(moves):
            if i > 0:
                prev_heading = moves[i - 1][0]
                rel_angle = cls._normalize_deg_180(heading_deg - prev_heading)
                structure_values.append(rel_angle)
                structure_valid.append(True)
            structure_values.append(displacement)
            structure_valid.append(is_valid)

        vector_packet = {
            'type': 0,  # Empieza con Distancia: [D0, A1, D1, A2, D2, ...]
            'value': structure_values,
            'valid': structure_valid,
        }
        if math_helper is not None and hasattr(math_helper, "init_vector_history"):
            math_helper.init_vector_history(vector_packet)

        if cls.LOG_MODE >= 1:
            cls.sys_log(f"[WINFIELD parameterize_pure] Tramos={len(moves)} | values={structure_values}")

        return vector_packet

    @classmethod
    def process(cls, master_id, raw_x, raw_y, raw_type, cfg=None):
        """
        Interfaz compatible 1:1 con PointCloudSegmenter.process(...).
        Retorna: (clean_mov, clean_type, clean_valid, pattern_start, pattern_end)
        """
        cfg = cfg or {}
        max_displacement = float(cfg.get('max_displacement', cls.DEFAULT_CFG['max_displacement']))
        sensitivity      = float(cfg.get('sensitivity',      cls.DEFAULT_CFG['sensitivity']))
        improved         = cls.use_improvements(cfg)

        if improved:
            min_puntos = int(cfg.get('min_puntos', cls.DEFAULT_CFG['min_puntos']))
            max_ruido  = float(cfg.get('max_ruido', cls.DEFAULT_CFG['max_ruido']))
        else:
            # Winfield puro: sin filtros extra no documentados en el paper (solo >=2 puntos para definir segmento)
            min_puntos = 2
            max_ruido  = 0.0

        clean_x, clean_y = cls.filtrar_ruido(raw_x, raw_y, max_displacement)
        clean_mov, clean_type, clean_valid = cls.detect_seg(
            clean_x, clean_y, sensitivity, min_puntos=min_puntos, max_ruido=max_ruido
        )

        pattern_start = any(t == 2 for t in (raw_type or []))
        pattern_end   = any(t == 3 for t in (raw_type or []))

        return clean_mov, clean_type, clean_valid, pattern_start, pattern_end