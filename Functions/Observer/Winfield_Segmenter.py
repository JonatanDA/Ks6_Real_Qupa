# Archivo: Functions/Observer/Winfield_Segmenter.py
# Descripción:
#   Implementación fiel al algoritmo de observación y segmentación de
#   Erbas, Bull & Winfield (2015) ("On the Evolution of Behaviours Through
#   Embodied Imitation", Algorithms 1 & 2) y su port directo desde W_exp1.lua.
#
#   Cadena:
#     1) filtrar_ruido(xx, yy, max_displacement):
#        Descarta muestras cuya distancia euclidiana al último punto aceptado
#        supera `max_displacement` (Algorithm 1).
#     2) detect_seg(xx, yy, sensitivity, min_puntos, max_ruido):
#        Detecta giros/pausas cuando la distancia entre muestras consecutivas
#        cae por debajo de `sensitivity` (`DetectTurns`, Algorithm 2) y agrupa
#        los tramos rectos entre giros.
#
#   Devuelve exactamente la misma tupla que PointCloudSegmenter.process(...)
#   para reutilizar SegmentParameterizer (con enable_merge=False) sin tocar
#   el resto del pipeline ni los trackers.

import math


class WinfieldSegmenter:
    LOG_MODE = 0  # 1 para activar trazas detalladas de filtrado y segmentación

    DEFAULT_CFG = {
        'max_displacement':        8.0,   # cm/frame máx. aceptado (Winfield 2015, Algorithm 1)
        'sensitivity':             1.5,   # cm/frame umbral giro vs. avance recto (DetectTurns, Algorithm 2)
        'finish_only_on_green':    True,  # True: no cierra por pérdida; espera LED verde de fin de patrón
        'use_noise_filter_helper': False, # False: Winfield puro (min_puntos=2, max_ruido=0.0); True: ayuda anti-ruido
        'min_puntos':              4,     # solo usado si use_noise_filter_helper=True
        'max_ruido':               5.0,   # cm, solo usado si use_noise_filter_helper=True
    }

    @classmethod
    def sys_log(cls, msg):
        for subline in str(msg).split("\n"):
            print(f"[PYTHON GESTOR] {subline}", flush=True)

    @classmethod
    def filtrar_ruido(cls, xx, yy, max_displacement):
        """Filtro de desplazamiento máximo consecutivo (Winfield 2015, Algorithm 1)."""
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
    def detect_seg(cls, xx, yy, sensitivity, min_puntos=4, max_ruido=5.0):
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
                    # Winfield trata todos los segmentos detectados de la única pasada como válidos
                    clean_valid.append(True)

        if cls.LOG_MODE >= 1:
            lens = [len(s) for s in clean_mov]
            cls.sys_log(
                f"[WINFIELD detect_seg] sensitivity={sensitivity:.2f} cm | "
                f"brutos={len(segmentos)} -> válidos={len(clean_mov)} (puntos={lens})"
            )

        return clean_mov, clean_type, clean_valid

    @classmethod
    def process(cls, master_id, raw_x, raw_y, raw_type, cfg=None):
        """
        Interfaz compatible 1:1 con PointCloudSegmenter.process(...).
        Retorna: (clean_mov, clean_type, clean_valid, pattern_start, pattern_end)
        """
        cfg = cfg or {}
        max_displacement        = float(cfg.get('max_displacement', cls.DEFAULT_CFG['max_displacement']))
        sensitivity             = float(cfg.get('sensitivity',      cls.DEFAULT_CFG['sensitivity']))
        use_noise_filter_helper = bool(cfg.get('use_noise_filter_helper', cls.DEFAULT_CFG['use_noise_filter_helper']))

        if use_noise_filter_helper:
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