#!/usr/bin/env python3
"""
Monitor en vivo de R, Q, P y K del EKF de altura.

Por defecto se suscribe al puente (puente_usb_directo.py, puerto 5557) y recibe el
diagnostico FH de la ESP32 (10 Hz) en el topico diag/alt. Se puede correr
AL MISMO TIEMPO que suscriptor_grafico_directo.py: el PUB del puente admite varios suscriptores.

Uso:
    python monitor_ekf.py                          # en vivo desde el puente (127.0.0.1:5557)
    python monitor_ekf.py --host 192.168.1.50      # el puente esta en otro PC
    python monitor_ekf.py --ventana 60             # ventana de 60 s
    python monitor_ekf.py --consola                # solo texto, sin ventana grafica

Modo archivo (como antes, `tail -f` de un CSV que se va escribiendo):
    python monitor_ekf.py ekf_20261214_144857.csv  # un archivo concreto
    python monitor_ekf.py --dir registros_ekf      # el ekf_*.csv mas reciente de la carpeta
    python monitor_ekf.py archivo.csv --png foto.png   # lee todo una vez y guarda una imagen

Necesita que el firmware mande el diagnóstico FH: en main.cpp param::ENVIAR_TODO = true.
Con ENVIAR_TODO = false (solo lo importante) este monitor no recibe nada.

Que muestra:
  P : desviacion estandar sqrt(P_ii) de cada estado (en las unidades del estado)
  K : ganancias principales (NaN cuando esa medicion no corrigio en ese paso)
  Q : ruido del proceso REAL (diagonal de la matriz Q del firmware, n x n; se recalcula en cada paso)
  R : ruido de medicion REAL (diagonal de la matriz R del firmware, se recalcula en cada paso;
      la imprime la ESP32 en la linea FH, no se reconstruye)
"""
import argparse
import glob
import json
import os
import sys
import time
from collections import deque

import numpy as np

# ----------------------------------------------------------------------------
# Definicion de los dos filtros: (prefijo, n estados, m mediciones, nombres)
# ----------------------------------------------------------------------------
FILTROS = {
    "alt": dict(
        titulo="Altura", n=3, m=2, topico="diag/alt",
        estados=["v [m/s]", "h [m]", "T [°C]"],
        meds=["presión", "temperatura"],
        unidad_med=["Pa²", "°C²"],
        r_cols=["alt_R_P", "alt_R_T"],     # diagonal de R que imprime el firmware
        k_sel=[(1, 0, "K h←P [m/Pa]"), (2, 0, "K T←P [°C/Pa]"),
               (0, 0, "K v←P [m/s/Pa]"), (2, 1, "K T←T")],
    ),
}
TOPICO_A_FILTRO = {cfg["topico"]: pre for pre, cfg in FILTROS.items()}

FONDO = "black"
TEXTO = "#e6e6e6"
COLORES = ["#ff5555", "#50fa7b", "#8be9fd", "#ffb86c", "#bd93f9", "#f1fa8c"]


# ----------------------------------------------------------------------------
# Fuentes de datos. Ambas entregan eventos (prefijo_filtro, t_esp_s, {columna: valor})
# ----------------------------------------------------------------------------
class FuenteZMQ:
    """Recibe diag/alt del puente (en vivo)."""

    def __init__(self, host, port):
        import zmq
        self.zmq = zmq
        ctx = zmq.Context()
        self.sub = ctx.socket(zmq.SUB)
        self.sub.connect(f"tcp://{host}:{port}")
        self.sub.setsockopt_string(zmq.SUBSCRIBE, "diag/")
        self.descripcion = f"puente tcp://{host}:{port}"

    def leer(self):
        eventos = []
        while True:
            try:
                msg = self.sub.recv_string(flags=self.zmq.NOBLOCK)
            except self.zmq.Again:
                break
            topico, _, payload = msg.partition(" ")
            pre = TOPICO_A_FILTRO.get(topico)
            if pre is None:
                continue
            try:
                d = json.loads(payload)
                vals = {k: (np.nan if v is None else float(v)) for k, v in d["d"].items()}
                eventos.append((pre, d["t"] / 1000.0, vals))
            except (ValueError, KeyError, TypeError):
                continue
        return eventos


class FuenteCSV:
    """Sigue un ekf_*.csv mientras se escribe (como tail -f; solo consume lineas completas)."""

    def __init__(self, ruta):
        self.ruta = ruta
        self.pos = 0
        self.cab = None
        self.descripcion = f"archivo {ruta}"

    def leer(self):
        if not os.path.exists(self.ruta):
            return []
        with open(self.ruta, "r", newline="") as f:
            f.seek(self.pos)
            datos = f.read()
        ultimo_nl = datos.rfind("\n")
        if ultimo_nl < 0:                  # linea incompleta: esperar
            return []
        completo = datos[: ultimo_nl + 1]
        self.pos += len(completo.encode("utf-8"))
        eventos = []
        for linea in completo.splitlines():
            if not linea.strip():
                continue
            partes = linea.split(",")
            if self.cab is None:
                self.cab = [p.strip() for p in partes]
                continue
            if len(partes) != len(self.cab):
                continue                   # linea cortada o corrupta
            try:
                vals = {c: (float(x) if x.strip() else np.nan) for c, x in zip(self.cab, partes)}
            except ValueError:
                continue
            t = vals.get("t_esp_ms", np.nan) / 1000.0
            for pre in FILTROS:
                if f"{pre}_P00" in vals:
                    eventos.append((pre, t, vals))
        return eventos


# ----------------------------------------------------------------------------
# Calculos por muestra
# ----------------------------------------------------------------------------
def matriz(vals, pre, tipo, r, c):
    """Reconstruye la matriz pre_tipo{i}{j} (r x c) del diccionario de columnas."""
    return np.array([[vals.get(f"{pre}_{tipo}{i}{j}", np.nan) for j in range(c)] for i in range(r)])


def calcular(vals, pre):
    """Devuelve sigma(P), K seleccionadas, la diagonal de R REAL y la diagonal de Q (las imprime el firmware)."""
    cfg = FILTROS[pre]
    n, m = cfg["n"], cfg["m"]
    P = matriz(vals, pre, "P", n, n)
    K = matriz(vals, pre, "K", n, m)

    sigma = np.sqrt(np.clip(np.diag(P), 0, None))

    activa = np.abs(K).sum(axis=0) > 0          # columna de K != 0  ->  medicion activa
    k_vals = np.full(len(cfg["k_sel"]), np.nan)
    for q, (e, md, _) in enumerate(cfg["k_sel"]):
        if activa[md]:
            k_vals[q] = K[e, md]

    R = np.array([vals.get(c, np.nan) for c in cfg["r_cols"]])

    Q = np.diag(matriz(vals, pre, "Q", n, n)).astype(float)
    Q[Q <= 0] = np.nan                     # escala logaritmica: un Q = 0 no se puede dibujar
    return sigma, k_vals, R, Q


class Serie:
    """Historial de un filtro (ventana deslizante en segundos de la ESP32)."""

    def __init__(self, ventana_s):
        self.ventana = ventana_s
        self.limpiar()

    def limpiar(self):
        self.t = deque()
        self.sigma = deque()
        self.k = deque()
        self.R = deque()
        self.Q = deque()

    def agregar(self, t, vals, pre):
        if self.t and t < self.t[-1] - 1.0:      # el reloj de la ESP32 volvio a 0: la placa se reinicio
            self.limpiar()
        s, k, r, q = calcular(vals, pre)
        self.t.append(t)
        self.sigma.append(s)
        self.k.append(k)
        self.R.append(r)
        self.Q.append(q)
        while self.t and self.t[-1] - self.t[0] > self.ventana:
            self.t.popleft()
            self.sigma.popleft()
            self.k.popleft()
            self.R.popleft()
            self.Q.popleft()


class Historial:
    def __init__(self, ventana_s):
        self.series = {pre: Serie(ventana_s) for pre in FILTROS}
        self.ultimo_rx = 0.0       # reloj del PC de la ultima muestra recibida
        self.total = 0

    def set_ventana(self, ventana_s):
        for s in self.series.values():
            s.ventana = ventana_s

    def agregar(self, pre, t, vals):
        self.series[pre].agregar(t, vals, pre)
        self.ultimo_rx = time.time()
        self.total += 1


def ultimo_valido(serie, j):
    """Ultimo valor no NaN de la columna j de una deque de arrays."""
    for v in reversed(serie):
        if not np.isnan(v[j]):
            return v[j]
    return np.nan


def etiqueta_k(e, md, lab):
    """'K h←P [m/Pa]' -> 'K[1,0] h←P [m/Pa]'  (K es n x m: fila = estado, columna = medicion)."""
    return f"K[{e},{md}] {lab[2:]}"


def resumen_texto(h):
    lineas = []
    if h.total == 0:
        return "(sin datos todavia)"
    for pre, cfg in FILTROS.items():
        s = h.series[pre]
        if not s.t:
            continue
        lineas.append(f"--- {cfg['titulo']}   t_esp = {s.t[-1]:8.2f} s ---")
        lineas.append("  estados x      : " + ", ".join(f"[{i}]={nm}" for i, nm in enumerate(cfg["estados"])))
        lineas.append("  mediciones z   : " + ", ".join(f"[{j}]={nm}" for j, nm in enumerate(cfg["meds"])))
        sig = s.sigma[-1]
        lineas.append("  P (covarianza) : " + "  ".join(f"sqrt(P[{i},{i}])={sig[i]:.4g} {nm}" for i, nm in enumerate(cfg["estados"])))
        lineas.append("  K (ganancia)   : " + "  ".join(
            f"K[{e},{md}]={ultimo_valido(s.k, q):.4g}" for q, (e, md, _) in enumerate(cfg["k_sel"])))
        q = s.Q[-1]
        lineas.append("  Q (ruido proc.): " + "  ".join(f"Q[{i},{i}]={q[i]:.4g} ({nm})" for i, nm in enumerate(cfg["estados"])))
        lineas.append("  R (ruido med.) : " + "  ".join(
            f"R[{j},{j}]={ultimo_valido(s.R, j):.4g} {cfg['unidad_med'][j]} ({cfg['meds'][j]})" for j in range(cfg["m"])))
    return "\n".join(lineas)


# ----------------------------------------------------------------------------
# Graficas (las lineas se crean una vez y solo se actualizan sus datos)
# ----------------------------------------------------------------------------
class Grafica:
    def __init__(self, plt, hist):
        self.hist = hist
        plt.rcParams.update({"text.color": TEXTO, "axes.labelcolor": TEXTO,
                             "xtick.color": TEXTO, "ytick.color": TEXTO})
        self.fig, self.ejes = plt.subplots(4, len(FILTROS), figsize=(9, 11.5), sharex="col",
                                           facecolor=FONDO, squeeze=False)
        self.fig.suptitle("EKF de altura: R, Q, P y K en vivo", fontsize=13, color=TEXTO)
        self.estado = self.fig.text(0.985, 0.995, "", fontsize=9, family="monospace", ha="right", va="top")
        self.lineas = {}
        self.mapa_leyenda = {}     # entrada de leyenda -> (eje, curva, marca, texto)
        for col, (pre, cfg) in enumerate(FILTROS.items()):
            ax_r, ax_q, ax_p, ax_k = (self.ejes[0][col], self.ejes[1][col], self.ejes[2][col], self.ejes[3][col])
            for ax in (ax_r, ax_q, ax_p, ax_k):
                ax.set_facecolor(FONDO)
                ax.grid(alpha=0.3, which="both", color="#444444")
                for sp in ax.spines.values():
                    sp.set_color("#555555")
            self.lineas[pre] = dict(R=[], Q=[], sigma=[], K=[])
            for j, nm in enumerate(cfg["meds"]):
                (ln,) = ax_r.plot([], [], label=f"R[{j},{j}]  {nm} [{cfg['unidad_med'][j]}]", lw=1.0,
                                  marker=".", ms=2, color=COLORES[j % len(COLORES)])
                self.lineas[pre]["R"].append(ln)
            ax_r.set_yscale("log")
            ax_r.set_title("R — ruido de medición (diagonal de R, m×m; real, del firmware)", color=TEXTO, fontsize=10)
            ax_r.set_ylabel("varianza de la medición")
            self._leyenda(ax_r, self.lineas[pre]["R"], fontsize=8, loc="upper left")

            for i, nm in enumerate(cfg["estados"]):
                (ln,) = ax_q.plot([], [], label=f"Q[{i},{i}]  {nm}", lw=1.2, color=COLORES[i % len(COLORES)])
                self.lineas[pre]["Q"].append(ln)
            ax_q.set_yscale("log")
            ax_q.set_title("Q — ruido del proceso (diagonal de Q, n×n; real, del firmware)", color=TEXTO, fontsize=10)
            ax_q.set_ylabel("varianza del proceso")
            self._leyenda(ax_q, self.lineas[pre]["Q"], fontsize=7, ncol=2, loc="upper right")

            for i, nm in enumerate(cfg["estados"]):
                (ln,) = ax_p.plot([], [], label=f"√P[{i},{i}]  {nm}", lw=1.2, color=COLORES[i % len(COLORES)])
                self.lineas[pre]["sigma"].append(ln)
            ax_p.set_yscale("log")
            ax_p.set_title("P — covarianza del estado (σ = √ de la diagonal de P, n×n)", color=TEXTO, fontsize=10)
            ax_p.set_ylabel("desviación estándar del estado")
            self._leyenda(ax_p, self.lineas[pre]["sigma"], fontsize=7, ncol=2, loc="upper right")

            for q, (e, md, lab) in enumerate(cfg["k_sel"]):
                (ln,) = ax_k.plot([], [], label=etiqueta_k(e, md, lab), lw=1.0, marker=".", ms=2, color=COLORES[q % len(COLORES)])
                self.lineas[pre]["K"].append(ln)
            ax_k.set_title("K — ganancia de Kalman (n×m; fila = estado, columna = medición; la línea une solo los pasos con corrección)", color=TEXTO, fontsize=10)
            ax_k.set_ylabel("ganancia")
            pie = ("Índices de P, Q, K y R   estados x: " + "  ".join(f"[{i}]={nm}" for i, nm in enumerate(cfg["estados"]))
                   + "   |   mediciones z: " + "  ".join(f"[{j}]={nm}" for j, nm in enumerate(cfg["meds"])))
            self.fig.text(0.5, 0.012, pie, ha="center", fontsize=8, color="#aaaaaa")
            ax_k.set_xlabel("t ESP32 [s]")
            self._leyenda(ax_k, self.lineas[pre]["K"], fontsize=7, ncol=2, loc="upper right")
        self.fig.text(0.01, 0.995, "clic en la leyenda: apagar / prender curva", fontsize=8,
                      color="#888888", ha="left", va="top")
        self.fig.canvas.mpl_connect("pick_event", self._al_clic)
        self.fig.tight_layout(rect=(0, 0.03, 1, 0.96))

    # ------------------------------------------------------------------ leyenda interactiva
    def _leyenda(self, ax, lineas, **kw):
        """Leyenda donde un clic sobre una entrada apaga / prende esa curva."""
        leg = ax.legend(facecolor="#111111", edgecolor="#555555", labelcolor=TEXTO, **kw)
        for ln, marca, texto in zip(lineas, leg.get_lines(), leg.get_texts()):
            for art in (marca, texto):
                art.set_picker(True)
                if hasattr(art, "set_pickradius"):     # solo las marcas (Line2D); el Text no lo tiene
                    art.set_pickradius(8)
                self.mapa_leyenda[art] = (ax, ln, marca, texto)

    def _al_clic(self, ev):
        info = self.mapa_leyenda.get(ev.artist)
        if info is None:
            return
        ax, ln, marca, texto = info
        visible = not ln.get_visible()
        ln.set_visible(visible)
        alfa = 1.0 if visible else 0.25
        marca.set_alpha(alfa)
        texto.set_alpha(alfa)
        self._reescalar(ax)
        self.fig.canvas.draw_idle()

    @staticmethod
    def _reescalar(ax):
        """El eje vertical se adapta solo a las curvas visibles (y a lo que hay en la ventana)."""
        ax.relim(visible_only=True)
        ax.autoscale_view(scalex=False)

    def dibujar(self, descripcion):
        h = self.hist
        sin_datos = time.time() - h.ultimo_rx > 2.0
        if h.total == 0:
            self.estado.set_text(f"esperando datos de {descripcion} ... (necesita ENVIAR_TODO = true en main.cpp)")
            self.estado.set_color("#ffb86c")
        elif sin_datos:
            self.estado.set_text("sin datos nuevos (¿puente / ESP32 detenidos?)")
            self.estado.set_color("#ff5555")
        else:
            self.estado.set_text(f"recibiendo de {descripcion}")
            self.estado.set_color("#50fa7b")

        for col, (pre, cfg) in enumerate(FILTROS.items()):
            s = h.series[pre]
            if not s.t:
                continue
            t = np.array(s.t)
            R, Q, sig, K = np.array(s.R), np.array(s.Q), np.array(s.sigma), np.array(s.k)
            ln = self.lineas[pre]
            for j, l in enumerate(ln["R"]):
                l.set_data(t, R[:, j])
            for i, l in enumerate(ln["Q"]):
                l.set_data(t, Q[:, i])
            for i, l in enumerate(ln["sigma"]):
                l.set_data(t, sig[:, i])
            for q, l in enumerate(ln["K"]):
                # K solo existe en los pasos donde corrigio esa medicion (el resto es NaN). Si se
                # dibujara con los NaN, matplotlib no une los puntos y la curva sale como puntos
                # sueltos. Se quitan los NaN para que la linea una las correcciones consecutivas.
                ok = ~np.isnan(K[:, q])
                l.set_data(t[ok], K[ok, q])
            for ax in self.ejes[:, col]:
                ax.set_xlim(t[-1] - s.ventana, max(t[-1], t[0] + 1.0))
                self._reescalar(ax)


# ----------------------------------------------------------------------------
def elegir_archivo(args):
    if args.archivo:
        return args.archivo
    patron = os.path.join(args.dir or ".", "ekf_*.csv")
    cand = glob.glob(patron)
    if not cand:
        sys.exit(f"No hay archivos que coincidan con {patron}")
    return max(cand, key=os.path.getmtime)


def main():
    ap = argparse.ArgumentParser(description="Monitor en vivo de R, P y K de los EKF")
    ap.add_argument("archivo", nargs="?", help="CSV a seguir (ekf_*.csv). Sin esto se usa el puente en vivo")
    ap.add_argument("--dir", default=None, help="carpeta donde buscar el ekf_*.csv mas reciente (modo archivo)")
    ap.add_argument("--host", default="127.0.0.1", help="PC donde corre el puente")
    ap.add_argument("--port", type=int, default=5557, help="puerto PUB del puente")
    ap.add_argument("--ventana", type=float, default=30.0, help="segundos visibles (default 30)")
    ap.add_argument("--intervalo", type=int, default=100, help="refresco de la grafica en ms (default 100)")
    ap.add_argument("--consola", action="store_true", help="solo texto en la terminal")
    ap.add_argument("--png", help="(modo archivo) lee todo el CSV una vez y guarda una imagen")
    args = ap.parse_args()

    modo_archivo = bool(args.archivo or args.dir or args.png)
    if modo_archivo:
        fuente = FuenteCSV(elegir_archivo(args))
    else:
        fuente = FuenteZMQ(args.host, args.port)
    print(f"Leyendo de: {fuente.descripcion}")
    hist = Historial(args.ventana)

    def actualizar_datos():
        eventos = fuente.leer()
        for pre, t, vals in eventos:
            hist.agregar(pre, t, vals)
        return len(eventos)

    # --- modo foto ---
    if args.png:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        hist.set_ventana(1e12)
        actualizar_datos()
        print(resumen_texto(hist))
        g = Grafica(plt, hist)
        g.dibujar(fuente.descripcion)
        g.fig.savefig(args.png, dpi=110, facecolor=FONDO)
        print(f"Guardado {args.png}")
        return

    # --- modo consola ---
    if args.consola:
        try:
            while True:
                actualizar_datos()
                print("\033[2J\033[H" + resumen_texto(hist), flush=True)
                time.sleep(0.5)
        except KeyboardInterrupt:
            return

    # --- modo grafico en vivo ---
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    g = Grafica(plt, hist)
    ultimo_print = [0.0]

    def paso(_):
        actualizar_datos()
        g.dibujar(fuente.descripcion)
        if time.time() - ultimo_print[0] > 2.0:     # resumen en la terminal cada 2 s
            ultimo_print[0] = time.time()
            print(resumen_texto(hist), "\n", flush=True)

    _anim = FuncAnimation(g.fig, paso, interval=args.intervalo, cache_frame_data=False)
    plt.show()


if __name__ == "__main__":
    main()