#!/usr/bin/env python3
"""
tracker_varianza.py

- controllers compatibles: Tr6, Ks1 -> Qupa

DEPENDENCIAS LUA REQUERIDAS:
- Función: `Print_tracker_varianza(k, var)`

CARACTERÍSTICAS PRINCIPALES:
- Maneja exclusivamente la recepción y gráfica de los datos de varianza de los maestros.
- NO grafica en vivo la trayectoria continua. Acumula las posiciones y cuando recibe 
  los datos de varianza, abre la ventana graficando ambos (Varianza + Trayectoria completada).
- Guardado independiente de la visualización (puede trabajar en modo headless).
- Gestión dinámica del límite de ventanas (desliza y cierra las más antiguas).
"""

# =============================================================================
# ---------- CONFIGURACIÓN DE VISUALIZACIÓN E INTERFAZ ----------
# =============================================================================
# --- Control de Gráficas y Modos ---
MOSTRAR_TRAYECTORIA             = 2                 # 0: Sin gráfica visual, 1: Solo varianza, 2: Varianza + Trayectoria
MODO_SUBSAMPLING                = 0                 # 0: Ver todos los puntos, 1: Solo puntos subsampleados, 2: Gráfica dual (Todos vs Subsampling)
VENTANA_N                       = 1                 # Límite máximo de ventanas emergentes simultáneas (cierra la más antigua).
VENTANA_POS_X                   = 75                # Coordenada X en píxeles (esquina superior izquierda, pantalla 1920x1080; None = automático)
VENTANA_POS_Y                   = 35                # Coordenada Y en píxeles (esquina superior izquierda, pantalla 1920x1080; None = automático)
GRAFICAR_VARIANZA_COMO_LINEA    = True              # True: Grafica varianza como línea continua, False: Como puntos discretos
GRAFICAR_TRAYECTORIA_COMO_LINEA = True              # True: Grafica trayectoria como línea continua, False: Como puntos discretos

# =============================================================================
# ---------- CONFIGURACIÓN DE GUARDADO DE DATOS ----------
# =============================================================================
# --- Imágenes ---
GUARDAR_IMAGEN          = 2                 # 0: No guardar, 1: Guardar solo Varianza, 2: Guardar Varianza + Trayectoria
DIRECTORIO_GUARDADO     = "Resultados/Case_1/Exp_1/P_4/Varianza" # Directorio donde se almacenarán las capturas
NOMBRE_BASE             = "Qa"              # Prefijo de la imagen guardada. (Ej: 'Qa' genera 'Qa1.png', 'Qa2.png')

# --- Datos CSV ---
GUARDAR_CSV             = True              # True: Guarda CSV con los datos de varianza por maestro, False: No guarda CSV
DIRECTORIO_GUARDADO_CSV = DIRECTORIO_GUARDADO # Carpeta donde se guardan los CSV (por defecto la misma de imágenes)
NOMBRE_BASE_CSV         = "Qa"              # Prefijo del CSV guardado. (Ej: 'Qa' genera 'Qa1.csv', 'Qa2.csv')

# =============================================================================
# ---------- CONFIGURACIÓN DEL TRACKER Y SISTEMA ----------
# =============================================================================
# --- Identificadores y Filtros ---
MODO_GRAFICA            = 1                 # 0: Todos los maestros, 1: Solo los del filtro
FILTRO_MAESTROS         = "None"            # IDs de los maestros a escuchar (ej. "None" o "1,2")
SEPARAR_CICLOS_MAESTROS = True              # Si True, al reaparecer maestroN en un nuevo ciclo lo renombra a maestroN.2, maestroN.3, etc.

# --- Control de Finalización ---
DEFAULT_END_PATTERN     = "End_simulation"  # Frase en consola que finaliza la ejecución
AUTO_CLOSE_TIME         = None              # Segundos sin datos para forzar el cierre
AUTO_CLOSE_WINDOWS      = False             # True: Cierra automático al terminar / False: Cierre manual

# =============================================================================
# ---------- CONFIGURACIÓN DE PROCESAMIENTO Y LÓGICA ----------
# =============================================================================
TIEMPO_ESPERA_MAESTRO   = 1.0               # Tiempo mínimo entre actualizaciones gráficas por maestro en vivo

import sys
import os
import csv
import argparse
import threading
import queue
import re
import time
from collections import defaultdict
import matplotlib.pyplot as plt

NUMBER_RE = re.compile(r'[-]?\d+[.,]?\d*(?:[eE][-+]?\d+)?')

def parse_line(line):
    """
    Parsea la línea detectando si se envían 1 dato (varianza) o >=2 datos (coordenadas de trayectoria).
    Normaliza MasterX a MaestroX para que coincidan en el mismo diccionario.
    """
    line_str = line.strip()
    if not line_str: return None

    # --- 0. LÓGICA PARA LÍNEA DE SUBSAMPLING ---
    # Ejemplo: [varianza](tamano_subsampling=15
    if line_str.startswith("[varianza](tamano_subsampling="):
        match = re.search(r'tamano_subsampling\s*=\s*(\d+)', line_str)
        if match:
            try:
                val = int(match.group(1))
                return 'subsampling', None, 'sub', val, 0.0
            except ValueError:
                pass
        return None

    # --- 1. LÓGICA PARA NUEVO FORMATO DE TRAYECTORIA ---
    # Ejemplo: [trajectory];Master74;1,2032686387454;0,28824953661076
    if line_str.startswith("[trajectory];"):
        parts = line_str.split(';')
        if len(parts) >= 4:
            name_raw = parts[1].strip()
            name_clean = name_raw.lower().replace(" ", "")
            
            # Normalización: "master" se convierte en "maestro"
            if name_clean.startswith("master"):
                name_clean = name_clean.replace("master", "maestro")
                
            if name_clean.startswith("maestro"):
                try:
                    x = float(parts[2].replace(',', '.'))
                    y = float(parts[3].replace(',', '.'))
                    return 'maestro', name_clean, 'traj', x, y
                except ValueError:
                    pass
        return None

    # --- 2. LÓGICA PARA FORMATO DE VARIANZA (Y ANTIGUAS TRAYECTORIAS) ---
    if '&' not in line_str: return None
    parts = line_str.split('&', 1)
    name_raw = parts[0].strip()
    nums = NUMBER_RE.findall(parts[1])
    
    # Limpieza de nombre
    name_clean = re.sub(r'^\[.*?\]\s*', '', name_raw).lower().replace(" ", "")
    
    # Normalización: "master1" se convierte en "maestro1" para vincular los datos
    if name_clean.startswith("master"):
        name_clean = name_clean.replace("master", "maestro")
        
    if name_clean.startswith("maestro"):
        name = name_clean
        
        # Si tiene 1 solo número -> Es un dato de Varianza
        if len(nums) == 1:
            try:
                var = float(nums[0].replace(',', '.'))
                return 'maestro', name, 'var', var, None
            except ValueError:
                pass
        
        # Si tiene 2 (o más) números -> Es un dato de Trayectoria (X, Y)
        elif len(nums) >= 2:
            try:
                x = float(nums[0].replace(',', '.'))
                y = float(nums[1].replace(',', '.'))
                return 'maestro', name, 'traj', x, y
            except ValueError:
                pass
            
    return None

def parse_maestros_arg(s):
    if not s or s.lower() == "none": return None
    parts = [p.strip() for p in s.split(',') if p.strip()]
    names = set()
    for p in parts:
        if p.isdigit(): names.add(f"maestro{int(p)}")
        else: names.add(p.lower().replace(" ", ""))
    return names

def _make_maestro_cycle_renamer():
    """Renombra maestroN -> maestroN.2, maestroN.3, ... cuando reaparece tras completar un ciclo previo."""
    vision_count = {}
    has_var = {}
    last_var_ts = {}
    max_num_seen = [0]
    pat = re.compile(r'^maestro(\d+)$')

    def resolve(base_name, dtype, ts):
        if not SEPARAR_CICLOS_MAESTROS or not base_name:
            return base_name
        m = pat.match(base_name)
        if not m:
            return base_name
        num = int(m.group(1))
        if base_name not in vision_count:
            vision_count[base_name] = 1
            has_var[base_name] = False

        if dtype == 'traj':
            if has_var.get(base_name, False):
                vision_count[base_name] += 1
                has_var[base_name] = False
        elif dtype == 'var':
            if has_var.get(base_name, False) and (ts - last_var_ts.get(base_name, ts)) > TIEMPO_ESPERA_MAESTRO and max_num_seen[0] >= num:
                vision_count[base_name] += 1
            has_var[base_name] = True
            last_var_ts[base_name] = ts

        if num > max_num_seen[0]:
            max_num_seen[0] = num

        v = vision_count[base_name]
        return base_name if v == 1 else f"{base_name}.{v}"

    return resolve

def stdin_reader(q, stop_event, end_pattern, last_time_holder):
    resolve_name = _make_maestro_cycle_renamer()
    try:
        while True:
            raw = sys.stdin.readline()
            if raw == '': break
            line = raw.strip()
            if not line: continue
            if end_pattern and end_pattern in line:
                stop_event.set()
                break
            
            parsed = parse_line(line)
            if parsed:
                category, name, dtype, val1, val2 = parsed
                ts = time.time()
                if category == 'maestro':
                    name = resolve_name(name, dtype, ts)
                q.put((category, name, dtype, val1, val2, ts))
                last_time_holder[0] = ts
    except Exception:
        pass
    finally:
        stop_event.set()

def dibujar_canvas(m_name, fig, ax_m, ax_t1, data_maestro, mode_config, subsampling_val=1, ax_t2=None):
    """
    Función centralizada para dibujar. Se usa tanto para la GUI interactiva como para renderizar 
    las imágenes de guardado en background de forma independiente.
    """
    vars_data = data_maestro['vars']
    xs_data = data_maestro['xs']
    ys_data = data_maestro['ys']

    # --- 1. Gráfica de Varianza ---
    ax_m.clear()
    x_data_var = list(range(1, len(vars_data) + 1))
    
    sin_trayectoria = (mode_config == 2) and not xs_data
    titulo_var = f'Varianza: {m_name}'
    if sin_trayectoria:
        titulo_var += '\n(Sin datos de trayectoria)'
        
    ax_m.set_title(titulo_var)
    ax_m.set_xlabel('Número de dato')
    ax_m.set_ylabel('Varianza')
    ax_m.grid(True)
    if vars_data:
        if GRAFICAR_VARIANZA_COMO_LINEA:
            ax_m.plot(x_data_var, vars_data, lw=1.5, color='orange')
        else:
            ax_m.scatter(x_data_var, vars_data, s=25, color='orange')
        ax_m.scatter([x_data_var[-1]], [vars_data[-1]], s=25, color='red')

    # --- 2. Gráfica de Trayectoria (Opcional) ---
    if mode_config == 2 and ax_t1 is not None:
        step = max(1, int(subsampling_val))
        
        if MODO_SUBSAMPLING == 2:
            # Centro: Todos los datos
            ax_t1.clear()
            if xs_data and ys_data:
                ax_t1.set_title(f'Trayectoria: {m_name}')
                ax_t1.set_xlabel('X')
                ax_t1.set_ylabel('Y')
                ax_t1.grid(True)
                if GRAFICAR_TRAYECTORIA_COMO_LINEA:
                    ax_t1.plot(xs_data, ys_data, lw=1.5, color='blue', alpha=0.7)
                else:
                    ax_t1.scatter(xs_data, ys_data, s=25, color='blue', alpha=0.7)
                ax_t1.scatter([xs_data[-1]], [ys_data[-1]], s=25, color='green', zorder=5)
                ax_t1.scatter([xs_data[0]], [ys_data[0]], s=20, color='black', marker='x', label='Inicio')
                ax_t1.legend()
            else:
                ax_t1.set_title('Sin datos de trayectoria')
                ax_t1.text(0.5, 0.5, 'No se registraron posiciones', 
                          horizontalalignment='center', verticalalignment='center', 
                          transform=ax_t1.transAxes, color='gray')
                ax_t1.axis('off')

            # Derecha: Subsampling
            if ax_t2 is not None:
                ax_t2.clear()
                if xs_data and ys_data:
                    xs_sub = xs_data[::step]
                    ys_sub = ys_data[::step]
                    ax_t2.set_title(f'Trayectoria (Subsampling {step}): {m_name}')
                    ax_t2.set_xlabel('X')
                    ax_t2.set_ylabel('Y')
                    ax_t2.grid(True)
                    if GRAFICAR_TRAYECTORIA_COMO_LINEA:
                        ax_t2.plot(xs_sub, ys_sub, lw=1.5, color='blue', alpha=0.7)
                    else:
                        ax_t2.scatter(xs_sub, ys_sub, s=25, color='blue', alpha=0.7)
                    if xs_sub and ys_sub:
                        ax_t2.scatter([xs_sub[-1]], [ys_sub[-1]], s=25, color='green', zorder=5)
                        ax_t2.scatter([xs_sub[0]], [ys_sub[0]], s=20, color='black', marker='x', label='Inicio')
                    ax_t2.legend()
                else:
                    ax_t2.set_title('Sin datos de trayectoria')
                    ax_t2.text(0.5, 0.5, 'No se registraron posiciones', 
                              horizontalalignment='center', verticalalignment='center', 
                              transform=ax_t2.transAxes, color='gray')
                    ax_t2.axis('off')
        else:
            ax_t1.clear()
            if xs_data and ys_data:
                if MODO_SUBSAMPLING == 1:
                    xs_plot = xs_data[::step]
                    ys_plot = ys_data[::step]
                    titulo_traj = f'Trayectoria (Subsampling {step}): {m_name}'
                else:
                    xs_plot = xs_data
                    ys_plot = ys_data
                    titulo_traj = f'Trayectoria: {m_name}'

                ax_t1.set_title(titulo_traj)
                ax_t1.set_xlabel('X')
                ax_t1.set_ylabel('Y')
                ax_t1.grid(True)
                
                if GRAFICAR_TRAYECTORIA_COMO_LINEA:
                    ax_t1.plot(xs_plot, ys_plot, lw=1.5, color='blue', alpha=0.7)
                else:
                    ax_t1.scatter(xs_plot, ys_plot, s=25, color='blue', alpha=0.7)
                    
                if xs_plot and ys_plot:
                    ax_t1.scatter([xs_plot[-1]], [ys_plot[-1]], s=25, color='green', zorder=5)
                    ax_t1.scatter([xs_plot[0]], [ys_plot[0]], s=20, color='black', marker='x', label='Inicio')
                ax_t1.legend()
            else:
                ax_t1.set_title('Sin datos de trayectoria')
                ax_t1.text(0.5, 0.5, 'No se registraron posiciones', 
                          horizontalalignment='center', verticalalignment='center', 
                          transform=ax_t1.transAxes, color='gray')
                ax_t1.axis('off')

    fig.canvas.draw_idle()


def _extraer_sufijo_maestro(m_name):
    match_num = re.search(r'\d+(?:\.\d+)?', m_name)
    return match_num.group(0) if match_num else m_name


def guardar_csvs_varianza(data_maestros, directorio, nombre_base):
    """Guarda un archivo CSV por cada maestro que haya registrado datos de varianza."""
    os.makedirs(directorio, exist_ok=True)
    print(f"\n[Tracker Varianza] [+] Guardando CSVs de varianza en: {directorio}")
    for m_name, data_m in data_maestros.items():
        vars_data = data_m['vars']
        if not vars_data:
            continue
        sufijo = _extraer_sufijo_maestro(m_name)
        ruta_csv = os.path.join(directorio, f"{nombre_base}{sufijo}.csv")
        with open(ruta_csv, mode='w', newline='', encoding='utf-8') as f:
            writer = csv.writer(f)
            writer.writerow(['indice', 'varianza'])
            for idx, val in enumerate(vars_data, start=1):
                writer.writerow([idx, val])
        print(f"    -> CSV guardado: {ruta_csv}")
    print()



def posicionar_ventana(fig, pos_x=None, pos_y=None):
    """Coloca la ventana de Matplotlib en (pos_x, pos_y) píxeles (compatible con TkAgg y Qt)."""
    if pos_x is None or pos_y is None:
        return
    try:
        mgr = fig.canvas.manager
        win = getattr(mgr, "window", None)
        if win is None:
            return
        if hasattr(win, "wm_geometry"):
            win.wm_geometry(f"+{int(pos_x)}+{int(pos_y)}")
        elif hasattr(win, "move"):
            win.move(int(pos_x), int(pos_y))
    except Exception:
        pass


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--end-pattern', type=str, default=DEFAULT_END_PATTERN)
    parser.add_argument('--inactivity-timeout', type=float, default=AUTO_CLOSE_TIME)
    parser.add_argument('--out-dir', type=str, default=None, help='Carpeta destino para guardar imágenes y CSV de varianza.')
    parser.add_argument('--csv-dir', type=str, default=None, help='Carpeta opcional independiente para los CSV de varianza.')
    args = parser.parse_args()

    effective_img_dir = args.out_dir if args.out_dir else DIRECTORIO_GUARDADO
    effective_csv_dir = args.csv_dir if args.csv_dir else (args.out_dir if args.out_dir else DIRECTORIO_GUARDADO_CSV)

    maestros_filter = parse_maestros_arg(FILTRO_MAESTROS)

    q = queue.Queue()
    stop_event = threading.Event()
    last_time_holder = [time.time()]

    reader_thread = threading.Thread(target=stdin_reader, args=(q, stop_event, args.end_pattern, last_time_holder), daemon=True)
    reader_thread.start()

    # Se agregan 'xs' e 'ys' al diccionario de cada maestro para la trayectoria
    data_maestros = defaultdict(lambda: {'vars': [], 'xs': [], 'ys': []})
    
    # Control de la GUI en vivo
    maestro_figs = {}            
    last_seen_maestro = {}       
    maestro_needs_plot = {}      
    historial_ventanas = [] # Usado para controlar el límite de ventanas
    current_subsampling = 1 # Valor global de subsampling detectado

    if MOSTRAR_TRAYECTORIA > 0:
        plt.ion() 

    try:
        while not stop_event.is_set():
            current_time = time.time()
            
            # 1. Procesar todos los datos nuevos
            while True:
                try:
                    category, name, dtype, val1, val2, ts = q.get_nowait()
                except queue.Empty:
                    break
                
                # Control de línea de subsampling
                if category == 'subsampling':
                    current_subsampling = int(val1)
                    continue

                # Control por Modo de Gráfica (1: Aplica el filtro, 0: Lo ignora)
                if MODO_GRAFICA == 1 and maestros_filter and (name not in maestros_filter and name.split('.')[0] not in maestros_filter):
                    continue
                
                # --- ACUMULACIÓN DE DATOS SEGÚN SU TIPO ---
                if dtype == 'traj':
                    data_maestros[name]['xs'].append(val1)
                    data_maestros[name]['ys'].append(val2)
                
                elif dtype == 'var':
                    # Solo nos preocupamos de las ventanas si MOSTRAR_TRAYECTORIA > 0
                    if MOSTRAR_TRAYECTORIA > 0 and name not in maestro_figs:
                        
                        # Lógica de cierre para limitar el número de ventanas emergentes (VENTANA_N)
                        if VENTANA_N > 0 and len(historial_ventanas) >= VENTANA_N:
                            oldest_m = historial_ventanas.pop(0)
                            if oldest_m in maestro_figs:
                                fig_old = maestro_figs[oldest_m][0]
                                plt.close(fig_old)
                                del maestro_figs[oldest_m]
                                
                        historial_ventanas.append(name)

                        # Creación de la ventana
                        if MOSTRAR_TRAYECTORIA == 2:
                            if MODO_SUBSAMPLING == 2:
                                fig_m, axes = plt.subplots(1, 3, figsize=(15, 4))
                                ax_m, ax_t1, ax_t2 = axes[0], axes[1], axes[2]
                                maestro_figs[name] = (fig_m, ax_m, ax_t1, ax_t2)
                            else:
                                fig_m, axes = plt.subplots(1, 2, figsize=(10, 4))
                                ax_m, ax_t = axes[0], axes[1]
                                maestro_figs[name] = (fig_m, ax_m, ax_t, None)
                        else: # MOSTRAR_TRAYECTORIA == 1
                            fig_m, ax_m = plt.subplots(figsize=(5, 3))
                            maestro_figs[name] = (fig_m, ax_m, None, None)
                        
                        fig_m.canvas.manager.set_window_title(f'Resultados - {name}')
                        posicionar_ventana(fig_m, VENTANA_POS_X, VENTANA_POS_Y)
                        plt.show(block=False)
                    
                    data_maestros[name]['vars'].append(val1)
                    last_seen_maestro[name] = current_time
                    
                    if MOSTRAR_TRAYECTORIA > 0:
                        maestro_needs_plot[name] = True

            # 2. Actualizar gráficos en vivo (Si la visualización está encendida)
            if MOSTRAR_TRAYECTORIA > 0:
                for m_name, figs in maestro_figs.items():
                    if maestro_needs_plot.get(m_name, False):
                        tiempo_silencio = current_time - last_seen_maestro.get(m_name, current_time)
                        if tiempo_silencio >= TIEMPO_ESPERA_MAESTRO:
                            fig_m, ax_m, ax_t1, ax_t2 = figs
                            dibujar_canvas(m_name, fig_m, ax_m, ax_t1, data_maestros[m_name], MOSTRAR_TRAYECTORIA, current_subsampling, ax_t2)
                            maestro_needs_plot[m_name] = False
                
                plt.pause(0.1) # Mantiene viva la interfaz
            else:
                time.sleep(0.1) # Pausa ligera para no saturar CPU en modo headless

            # 3. Timeout general
            if args.inactivity_timeout is not None:
                if (time.time() - last_time_holder[0]) > args.inactivity_timeout:
                    stop_event.set()
                    break

    except KeyboardInterrupt:
        stop_event.set()
    
    # --- LIMPIEZA Y GRÁFICA FINAL (GUI en vivo) ---
    if MOSTRAR_TRAYECTORIA > 0:
        for m_name, figs in maestro_figs.items():
            if maestro_needs_plot.get(m_name, False):
                fig_m, ax_m, ax_t1, ax_t2 = figs
                dibujar_canvas(m_name, fig_m, ax_m, ax_t1, data_maestros[m_name], MOSTRAR_TRAYECTORIA, current_subsampling, ax_t2)

    # --- GUARDADO INDEPENDIENTE DE IMÁGENES ---
    if GUARDAR_IMAGEN > 0:
        os.makedirs(effective_img_dir, exist_ok=True)
        print(f"\n[Tracker Varianza] [+] Generando y guardando imágenes en background en: {effective_img_dir}")
        
        for m_name, data_m in data_maestros.items():
            if not data_m['vars']: # Solo guardamos si el maestro registró datos de varianza
                continue
                
            # Construir un lienzo exclusivo para el guardado (no se muestra al usuario)
            if GUARDAR_IMAGEN == 2:
                if MODO_SUBSAMPLING == 2:
                    fig_save, axes = plt.subplots(1, 3, figsize=(15, 4))
                    ax_m_save, ax_t1_save, ax_t2_save = axes[0], axes[1], axes[2]
                else:
                    fig_save, axes = plt.subplots(1, 2, figsize=(10, 4))
                    ax_m_save, ax_t1_save = axes[0], axes[1]
                    ax_t2_save = None
            else: # GUARDAR_IMAGEN == 1
                fig_save, ax_m_save = plt.subplots(figsize=(5, 3))
                ax_t1_save = None
                ax_t2_save = None

            # Pintar el canvas y guardarlo
            dibujar_canvas(m_name, fig_save, ax_m_save, ax_t1_save, data_m, GUARDAR_IMAGEN, current_subsampling, ax_t2_save)
            
            sufijo = _extraer_sufijo_maestro(m_name)
            ruta_imagen = os.path.join(effective_img_dir, f"{NOMBRE_BASE}{sufijo}.png")
            
            fig_save.savefig(ruta_imagen, bbox_inches='tight', dpi=150)
            plt.close(fig_save) # Liberamos la memoria de la figura guardada
            print(f"    -> Imagen guardada: {ruta_imagen}")
        print()

    # --- GUARDADO INDEPENDIENTE DE CSVs ---
    if GUARDAR_CSV:
        guardar_csvs_varianza(data_maestros, effective_csv_dir, NOMBRE_BASE_CSV)

    # --- LÓGICA DE CIERRE GUI ---
    if maestro_figs and MOSTRAR_TRAYECTORIA > 0:
        if AUTO_CLOSE_WINDOWS:
            print("[Tracker Varianza] Simulación terminada. Cerrando ventanas automáticamente...")
            plt.close('all')
        else:
            print("[Tracker Varianza] Simulación terminada. Cierra las ventanas manualmente para salir.")
            plt.ioff()
            plt.show()

if __name__ == '__main__':
    main()