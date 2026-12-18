#!/usr/bin/env python3
"""
MYOKI - Lab 2 / Reto 3 | Visor con fondo negro: vista 3D y vista de altura.

Se suscribe a los tópicos est/ekf, est/mag y est/alt que publica el puente (puerto 5557).
Con param::ENVIAR_TODO = false en main.cpp solo llegan est/ekf (E) y est/alt (A): se ven la vista 3D y la vista de
altura completas, pero la brújula queda sin datos porque est/mag (línea C) solo se manda con ENVIAR_TODO = true.

Vistas (botón "Vista" o teclas 1 y 2):
    1) 3D: placa del EKF de actitud + curvas de roll, pitch y yaw + brújula del magnetómetro
    2) Altura: altura del EKF vs. solo barómetro, velocidad vertical, aceleración vertical sin gravedad,
       temperatura estimada e innovaciones de presión y temperatura

Botón "Kalman extendido" o tecla "e": muestra u oculta el filtro en la vista 3D.

Los ángulos llegan ya en los ejes de la placa (el filtro hace el cambio de ejes), así que aquí no se
intercambia ni se invierte nada: roll en ±180°, pitch en ±90°, yaw acumulado.
Yaw de la vista 3D: botón "Yaw" o tecla "y". Apagado, la vista pasa a 2D (roll y pitch por separado)
y se oculta la brújula.

Conexión con la ESP32 (a través de puente_usb_directo.py, que debe estar corriendo; no hay que cerrarlo):
    Botón "ESP32: ..." o tecla "c": libera el puerto serie para poder programar la placa y lo vuelve a abrir.
    Vista 2 (Altura): cajas GammaQ, GammaR, kappaR, betaR y alphaR del EKF de altura. Se escribe el valor
    y Enter lo envía a la ESP32; la caja se pone naranja hasta que la ESP32 confirma el valor.

Uso:
    pip install pyzmq matplotlib numpy
    python suscriptor_grafico_directo.py
    python suscriptor_grafico_directo.py --host 192.168.1.50 --port 5557 --cmd-port 5558
"""
import argparse
import json
import math
import time
from collections import deque

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation
from matplotlib.patches import Polygon
from matplotlib.widgets import Button, TextBox
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

FONDO = "black"
TEXTO = "#e6e6e6"
CAMPOS = ("phi", "theta", "psi")
NOMBRES = {"phi": "Roll φ [°]", "theta": "Pitch θ [°]", "psi": "Yaw ψ [°]"}
COLOR_ANG = {"phi": "#ff5555", "theta": "#50fa7b", "psi": "#8be9fd"}
TOPICOS = ("est/ekf", "est/mag")   # est/mag solo se usa para la brújula
FILTROS = ("est/ekf",)
ESTILO = {  # tópico -> (etiqueta, color, grosor, estilo de línea)
    "est/ekf": ("Kalman extendido", "#ffb86c", 1.8, "--"),
}

# Altura (EKF de altura que corre en la ESP32)
TOPICO_ALT = "est/alt"
CAMPOS_ALT = ("h", "h_baro", "v", "uz", "T", "inn_P", "inn_T")   # "T" se guarda en °C (llega en K)
ESTILO_ALT = {  # campo -> (etiqueta, color, grosor, estilo de línea, marcador)
    "h": ("Kalman altura", "#ffb86c", 1.8, "-", "None"),
    "h_baro": ("Solo barómetro", "#50fa7b", 1.0, "-", "None"),
    "v": ("Velocidad vertical", "#8be9fd", 1.5, "-", "None"),
    "uz": ("u sin gravedad", "#ff5555", 1.0, "-", "None"),
    "T": ("T estimada", "#ffb86c", 1.5, "-", "None"),
    "inn_P": ("Innovación presión", "#50fa7b", 0.8, "-", "."),
    "inn_T": ("Innovación temperatura", "#8be9fd", 0.8, "-", "."),
}

# Parámetros del EKF de altura que se pueden cambiar desde la vista 2: (clave en el firmware, etiqueta de la caja)
PARAMS_ALT = (("gammaQ", "GammaQ"), ("gammaR", "GammaR"), ("kappaR", "kappaR"),
              ("betaR", "betaR"), ("alphaR", "alphaR"))
COLOR_PENDIENTE = "#ffb86c"   # caja enviada, esperando que la ESP32 confirme

VISTAS = ("3d", "alt")
NOMBRE_VISTA = {"3d": "3D", "alt": "Altura"}

# Placa: largo en X, ancho en Y, grosor en Z
DIM = np.array([1.6, 1.0, 0.18]) / 2.0
VERTICES = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * DIM
CARAS = [  # índices de vértices (orden: sx, sy, sz)
    [0, 1, 3, 2], [4, 5, 7, 6],   # x = - / +
    [0, 1, 5, 4], [2, 3, 7, 6],   # y = - / +
    [0, 2, 6, 4], [1, 3, 7, 5],   # z = - (abajo) / + (arriba)
]
COLOR_CARAS = ["#2a2a40", "#2a2a40", "#2a2a40", "#2a2a40", "#303030", "#00b4d8"]


def rotacion(phi, theta, psi):
    """Matriz de rotación Rz(psi) @ Ry(theta) @ Rx(phi). Ángulos en grados."""
    p, t, s = np.radians([phi, theta, psi])
    Rx = np.array([[1, 0, 0], [0, np.cos(p), -np.sin(p)], [0, np.sin(p), np.cos(p)]])
    Ry = np.array([[np.cos(t), 0, np.sin(t)], [0, 1, 0], [-np.sin(t), 0, np.cos(t)]])
    Rz = np.array([[np.cos(s), -np.sin(s), 0], [np.sin(s), np.cos(s), 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


class Visor:
    def __init__(self, ventana_s=10.0, enviar=None):
        self.ventana = ventana_s
        self.enviar = enviar or (lambda _orden: None)   # manda órdenes al puente (conectar, desconectar, parámetros)
        self.esp = {"conectado": False, "quiere": True, "puerto": "?", "csv": ""}
        self.t_estado = 0.0          # última vez que el puente informó su estado (0 = nunca)
        self.params = {}             # valores que la ESP32 confirmó
        self.ultimo_error = (0.0, "")
        self.vista = "3d"
        self.t_max = 0.0
        self.datos = {tp: {"t": deque(), "phi": deque(), "theta": deque(), "psi": deque()} for tp in TOPICOS}
        self.alt = {"t": deque(), **{k: deque() for k in CAMPOS_ALT}}
        self.activo = {"est/ekf": True}   # filtros visibles
        self.yaw_on = True                           # yaw en la vista 3D (apagado -> vista 2D)

        plt.rcParams.update({"text.color": TEXTO, "axes.labelcolor": TEXTO,
                             "xtick.color": TEXTO, "ytick.color": TEXTO})
        self.fig = plt.figure(figsize=(13, 7.5), facecolor=FONDO)
        self._crear_vista_3d()
        self._crear_vista_alt()
        self._crear_controles()
        self._aplicar_vista()

    # ------------------------------------------------------------------ construcción
    def _estilo_eje(self, ax):
        ax.grid(True, color="#333333", lw=0.6)
        for sp in ax.spines.values():
            sp.set_color("#555555")

    def _crear_vista_3d(self):
        gs = self.fig.add_gridspec(3, 2, width_ratios=[1.6, 1], left=0.03, right=0.97,
                                   top=0.95, bottom=0.21, hspace=0.25, wspace=0.12)
        self.gs3 = gs
        self.gs2 = self.fig.add_gridspec(2, 2, width_ratios=[1.6, 1], left=0.03, right=0.97,
                                         top=0.95, bottom=0.21, hspace=0.25, wspace=0.12)
        self.ax3 = self.fig.add_subplot(gs[:, 0], projection="3d", facecolor=FONDO)
        self.ax3.set_axis_off()
        self.ax3.set_box_aspect((1, 1, 1), zoom=1.5)
        lim = 1.4
        self.ax3.set_xlim(-lim, lim)
        self.ax3.set_ylim(-lim, lim)
        self.ax3.set_zlim(-lim, lim)
        self.ax3.view_init(elev=22, azim=-60)

        for v, nombre in ((np.array([1.3, 0, 0]), "X"), (np.array([0, 1.3, 0]), "Y"), (np.array([0, 0, 1.3]), "Z")):
            self.ax3.plot([0, v[0]], [0, v[1]], [0, v[2]], color="#555555", lw=1)
            self.ax3.text(*(v * 1.08), nombre, color="#777777", fontsize=9)

        # Placa del EKF (borde naranja)
        self.cajas, self.ejes_cuerpo, self.textos = {}, {}, {}
        for tp, x_texto, alpha in (("est/ekf", 0.04, 0.45),):
            _, color, _, ls = ESTILO[tp]
            caja = Poly3DCollection(self._caras(np.eye(3)), facecolors=COLOR_CARAS,
                                    edgecolors=color, linewidths=1.4, alpha=alpha)
            self.ax3.add_collection3d(caja)
            self.cajas[tp] = caja
            ejes = []
            for c in ("#ff3b3b", "#3bff3b", "#3b8bff"):
                (ln,) = self.ax3.plot([0, 0], [0, 0], [0, 0], color=c, lw=2.2, ls=ls)
                ejes.append(ln)
            self.ejes_cuerpo[tp] = ejes
            self.textos[tp] = self.fig.text(x_texto, 0.93, "", fontsize=11, family="monospace",
                                            va="top", color=color)

        # Vista 2D (yaw apagado): roll visto de frente y pitch visto de lado, un panel por ángulo
        gs2d = self.fig.add_gridspec(1, 2, left=0.03, right=0.60, top=0.76, bottom=0.24, wspace=0.12)
        self.ax2d = {}
        self.parches2d = {}
        for j, (clave, titulo) in enumerate((("phi", "Roll φ (vista frontal)"),
                                             ("theta", "Pitch θ (vista lateral)"))):
            ax = self.fig.add_subplot(gs2d[0, j], facecolor=FONDO)
            ax.set_xlim(-1.0, 1.0)
            ax.set_ylim(-1.0, 1.0)
            ax.set_aspect("equal")
            ax.set_xticks([])
            ax.set_yticks([])
            for sp in ax.spines.values():
                sp.set_color("#555555")
            ax.axhline(0, color="#555555", lw=1, ls=":")          # horizonte
            ax.axvline(0, color="#333333", lw=0.8, ls=":")
            ax.set_title(titulo, color=TEXTO, fontsize=10)
            self.ax2d[clave] = ax
            for tp in FILTROS:
                _, color, _, ls = ESTILO[tp]
                pol = Polygon(np.zeros((4, 2)), closed=True, facecolor="#2a2a40", edgecolor=color,
                              lw=1.6, ls=ls, alpha=0.6)
                ax.add_patch(pol)
                (tapa,) = ax.plot([], [], color="#00b4d8", lw=3.5, solid_capstyle="round")  # cara superior (+z)
                self.parches2d[(tp, clave)] = (pol, tapa)

        # Curvas pequeñas de roll, pitch y yaw
        self.ax_small = []
        for i, campo in enumerate(CAMPOS):
            ax = self.fig.add_subplot(gs[i, 1], facecolor=FONDO)
            ax.set_ylabel(NOMBRES[campo], color=COLOR_ANG[campo])
            self._estilo_eje(ax)
            lineas = {}
            for tp in FILTROS:
                etiqueta, color, grosor, ls = ESTILO[tp]
                (ln,) = ax.plot([], [], color=color, lw=grosor * 0.75, ls=ls, label=etiqueta)
                lineas[tp] = ln
            if i == 0:
                ax.legend(loc="upper left", fontsize=7, ncol=2, facecolor="#111111",
                          edgecolor="#555555", labelcolor=TEXTO)
            self.ax_small.append((ax, lineas, campo))
        self.ax_small[-1][0].set_xlabel("Tiempo [s]")

        # Brújula: la aguja es el eje X de la placa; debe quedar en N cuando psi_mag = 0
        self.ax_brujula = self.fig.add_axes([0.03, 0.22, 0.17, 0.27], projection="polar", facecolor=FONDO)
        self.ax_brujula.set_theta_zero_location("N")
        self.ax_brujula.set_theta_direction(-1)
        self.ax_brujula.set_ylim(0, 1)
        self.ax_brujula.set_yticks([])
        self.ax_brujula.set_xticks(np.radians([0, 90, 180, 270]))
        self.ax_brujula.set_xticklabels(["N", "E", "S", "O"], color=TEXTO)
        self.ax_brujula.grid(True, color="#444444", lw=0.6)
        self.ax_brujula.spines["polar"].set_color("#555555")
        (self.aguja,) = self.ax_brujula.plot([0, 0], [0, 0.9], color="#ff5555", lw=3.5,
                                             solid_capstyle="round")
        self.ax_brujula.set_title("sin datos est/mag (solo con ENVIAR_TODO = true)", color=TEXTO, fontsize=9, pad=14)

    def _crear_vista_alt(self):
        """Seis paneles: izquierda h, v, u; derecha T, innovación de presión, innovación de temperatura."""
        gs = self.fig.add_gridspec(3, 2, left=0.07, right=0.97, top=0.90, bottom=0.30,
                                   hspace=0.30, wspace=0.18)
        paneles = [  # (fila, columna, etiqueta del eje, curvas, rango vertical mínimo)
            (0, 0, "Altura [m]", ("h", "h_baro"), 2.0),
            (1, 0, "Velocidad vertical [m/s]", ("v",), 1.0),
            (2, 0, "Aceleración u [m/s²]", ("uz",), 2.0),
            (0, 1, "Temperatura T [°C]", ("T",), 1.0),
            (1, 1, "Innovación presión [Pa]", ("inn_P",), 5.0),
            (2, 1, "Innovación temperatura [K]", ("inn_T",), 1.0),
        ]
        self.ejes_alt = []      # (ax, campos, rango mínimo)
        self.lineas_alt = {}
        self.ax_alt = []
        primero = None
        for fila, col, ylabel, campos, span in paneles:
            ax = self.fig.add_subplot(gs[fila, col], facecolor=FONDO, sharex=primero)
            if primero is None:
                primero = ax
            ax.set_ylabel(ylabel, fontsize=9)
            self._estilo_eje(ax)
            if campos[0].startswith("inn"):
                ax.axhline(0, color="#555555", lw=0.8)
            for c in campos:
                etiqueta, color, grosor, ls, marca = ESTILO_ALT[c]
                (ln,) = ax.plot([], [], color=color, lw=grosor, ls=ls, marker=marca, ms=3, label=etiqueta)
                self.lineas_alt[c] = ln
            if len(campos) > 1:
                ax.legend(loc="upper left", fontsize=8, ncol=2, facecolor="#111111",
                          edgecolor="#555555", labelcolor=TEXTO)
            if fila < 2:
                ax.tick_params(labelbottom=False)
            else:
                ax.set_xlabel("Tiempo [s]")
            self.ejes_alt.append((ax, campos, span))
            self.ax_alt.append(ax)

        self.texto_alt = self.fig.text(0.08, 0.96, "", fontsize=11, family="monospace", va="top")

    def _crear_controles(self):
        self.botones = {}
        defs = [("vista", self._cambiar_vista, [0.02, 0.03, 0.23, 0.06]),
                ("est/ekf", lambda: self._alternar("est/ekf"), [0.26, 0.03, 0.22, 0.06]),
                ("yaw", self._alternar_yaw, [0.50, 0.03, 0.18, 0.06]),
                ("esp", self._alternar_conexion, [0.70, 0.03, 0.28, 0.06])]
        for clave, accion, pos in defs:
            ax = self.fig.add_axes(pos)
            b = Button(ax, "", color="#1b1b1b", hovercolor="#383838")
            b.label.set_color(TEXTO)
            b.label.set_fontsize(9)
            b.on_clicked(lambda _e, f=accion: f())
            self.botones[clave] = b

        # Cajas de los parámetros del EKF de altura (solo se ven en la vista 2)
        self.tb_param, self.ax_params = {}, []
        for i, (clave, etiqueta) in enumerate(PARAMS_ALT):
            x0 = 0.02 + i * 0.196
            ax = self.fig.add_axes([x0 + 0.065, 0.125, 0.11, 0.045])
            tb = TextBox(ax, etiqueta + " ", initial="-", color="#1b1b1b", hovercolor="#383838", label_pad=0.05)
            tb.label.set_color(TEXTO)
            tb.label.set_fontsize(10)
            tb.text_disp.set_color(TEXTO)
            try:
                tb.cursor.set_color(TEXTO)
            except Exception:
                pass
            for sp in ax.spines.values():
                sp.set_color("#555555")
            tb.on_submit(lambda texto, c=clave: self._enviar_parametro(c, texto))
            self.tb_param[clave] = tb
            self.ax_params.append(ax)
        self.txt_params = self.fig.text(0.02, 0.19, "Parámetros del EKF de altura  (escribe el valor y pulsa Enter para enviarlo a la ESP32)",
                                        fontsize=8, color="#888888")

        # Estado del enlace con la ESP32 (arriba a la derecha)
        self.texto_estado = self.fig.text(0.985, 0.997, "", fontsize=8, family="monospace", ha="right", va="top",
                                          color=TEXTO)
        self.fig.canvas.mpl_connect("key_press_event", self._tecla)
        self._actualizar_botones()

    # ------------------------------------------------------------------ interacción
    def _tecla(self, ev):
        if any(tb.capturekeystrokes for tb in self.tb_param.values()):
            return   # se está escribiendo en una caja de parámetros: las teclas no cambian la vista
        if ev.key in ("1", "2"):
            self.vista = {"1": "3d", "2": "alt"}[ev.key]
            self._aplicar_vista()
        elif ev.key == "e":
            self._alternar("est/ekf")
        elif ev.key == "y":
            self._alternar_yaw()
        elif ev.key == "c":
            self._alternar_conexion()

    def _alternar_yaw(self):
        self.yaw_on = not self.yaw_on
        self._aplicar_vista()

    def _distribuir_curvas(self):
        """3 curvas (con yaw) o 2 curvas (sin yaw) en la columna derecha de la vista 3D/2D."""
        gs = self.gs3 if self.yaw_on else self.gs2
        n = 3 if self.yaw_on else 2
        for i, (ax, _, _) in enumerate(self.ax_small):
            if i < n:
                ax.set_subplotspec(gs[i, 1])
            ax.set_xlabel("Tiempo [s]" if i == n - 1 else "")

    def _alternar(self, tp):
        self.activo[tp] = not self.activo[tp]
        self._actualizar_botones()
        self.refrescar()
        self.fig.canvas.draw_idle()

    def _cambiar_vista(self):
        self.vista = VISTAS[(VISTAS.index(self.vista) + 1) % len(VISTAS)]
        self._aplicar_vista()

    def _aplicar_vista(self):
        en3d = self.vista == "3d"
        self._distribuir_curvas()
        self.ax3.set_visible(en3d and self.yaw_on)
        for ax in self.ax2d.values():
            ax.set_visible(en3d and not self.yaw_on)
        for i, (ax, _, _) in enumerate(self.ax_small):
            ax.set_visible(en3d and (self.yaw_on or i < 2))
        for tx in self.textos.values():
            tx.set_visible(en3d)
        for ax in self.ax_alt:
            ax.set_visible(self.vista == "alt")
        self.texto_alt.set_visible(self.vista == "alt")
        for ax in self.ax_params:
            ax.set_visible(self.vista == "alt")
        self.txt_params.set_visible(self.vista == "alt")
        self.ax_brujula.set_visible(en3d and self.yaw_on)
        self._actualizar_botones()
        self.refrescar()
        self.fig.canvas.draw_idle()

    def _actualizar_botones(self):
        self.botones["vista"].label.set_text(f"Vista: {NOMBRE_VISTA[self.vista]}  (cambiar)")
        self.botones["yaw"].label.set_text(f"Yaw 3D: {'ON' if self.yaw_on else 'OFF (2D)'}")
        self.botones["yaw"].label.set_color(TEXTO if self.yaw_on else "#666666")
        for tp in FILTROS:
            on = self.activo[tp]
            b = self.botones[tp]
            b.label.set_text(f"{ESTILO[tp][0]}: {'ON' if on else 'OFF'}")
            b.label.set_color(ESTILO[tp][1] if on else "#666666")
        b = self.botones["esp"]
        if self.esp["conectado"]:
            b.label.set_text("ESP32: CONECTADO")
            b.label.set_color("#50fa7b")
        elif self.esp["quiere"]:
            b.label.set_text("ESP32: CONECTANDO...")
            b.label.set_color(COLOR_PENDIENTE)
        else:
            b.label.set_text("ESP32: DESCONECTADO")
            b.label.set_color("#ff5555")

    # ------------------------------------------------------------------ conexión con la ESP32 y parámetros
    def _alternar_conexion(self):
        """Libera el puerto serie para programar la placa, o lo vuelve a abrir."""
        quiere = not self.esp["quiere"]
        self.esp["quiere"] = quiere
        if not quiere:
            self.esp["conectado"] = False
        self.enviar({"cmd": "conectar" if quiere else "desconectar"})
        self._actualizar_botones()
        self.fig.canvas.draw_idle()

    def _estado(self, d):
        for k in ("conectado", "quiere", "puerto", "csv"):
            if k in d:
                self.esp[k] = d[k]
        self.t_estado = time.time()
        self._actualizar_botones()

    def _params(self, d):
        for clave, _ in PARAMS_ALT:
            if d.get(clave) is not None:
                self.params[clave] = d[clave]
                self._mostrar_param(clave)

    def _mostrar_param(self, clave):
        """Pone en la caja el valor que la ESP32 tiene (sin disparar un nuevo envío)."""
        tb = self.tb_param[clave]
        if tb.capturekeystrokes:
            return                      # se está escribiendo ahí: no se pisa
        texto = f"{self.params[clave]:g}" if clave in self.params else "-"
        tb.eventson = False
        tb.set_val(texto)
        tb.eventson = True
        tb.text_disp.set_color(TEXTO)

    def _enviar_parametro(self, clave, texto):
        try:
            valor = float(texto.strip().replace(",", "."))
            if not math.isfinite(valor):
                raise ValueError
        except ValueError:
            print(f"Valor inválido para {clave}: {texto!r}")
            self.ultimo_error = (time.time(), f"valor inválido en {clave}: {texto!r}")
            self._mostrar_param(clave)
            return
        actual = self.params.get(clave)
        if actual is not None and math.isclose(actual, valor, rel_tol=1e-6, abs_tol=1e-9):
            self._mostrar_param(clave)   # no cambió nada: no se manda
            return
        self.tb_param[clave].text_disp.set_color(COLOR_PENDIENTE)
        self.enviar({"cmd": "set", "nombre": clave, "valor": valor})

    def _info_esp(self, d):
        msg = d.get("msg", "")
        if msg.startswith("# ERR"):
            print("[ESP32]", msg)
            self.ultimo_error = (time.time(), msg[2:])
            for clave, _ in PARAMS_ALT:   # lo rechazado vuelve al valor real
                self._mostrar_param(clave)

    def _actualizar_estado(self):
        ahora = time.time()
        e = self.esp
        if ahora - self.t_estado > 3.0:
            txt, color = "sin respuesta del puente (¿está corriendo puente_usb_directo.py?)", "#ff5555"
        elif e["conectado"]:
            txt, color = f"ESP32 conectada en {e['puerto']}", "#50fa7b"
        elif e["quiere"]:
            txt, color = f"buscando la ESP32 en {e['puerto']}...", COLOR_PENDIENTE
        else:
            txt, color = f"ESP32 desconectada: {e['puerto']} libre para programar", "#ff5555"
        if e.get("csv"):
            txt += f"   |   CSV: {e['csv']}"
        t_err, msg = self.ultimo_error
        if msg and ahora - t_err < 6.0:
            txt += f"   |   {msg}"
        if txt != self.texto_estado.get_text():
            self.texto_estado.set_text(txt)
            self.texto_estado.set_color(color)

    # ------------------------------------------------------------------ datos
    def _caras(self, R):
        v = VERTICES @ R.T
        return [v[idx] for idx in CARAS]

    def _salida(self, topico):
        d = self.datos[topico]
        n = len(d["t"])
        if n == 0:
            return None
        ang = {k: (np.array(d[k]) if len(d[k]) == n else None) for k in CAMPOS}
        if all(v is None for v in ang.values()):
            return None
        return np.array(d["t"]), ang

    def _ingresar_alt(self, d):
        """Los campos sin dato (None) se guardan como NaN para que todas las colas queden alineadas."""
        t = d["t"] / 1000.0
        self.t_max = max(self.t_max, t)
        self.alt["t"].append(t)
        for k in CAMPOS_ALT:
            v = d.get(k)
            if k == "T" and v is not None:
                v = v - 273.15              # llega en Kelvin, se muestra en °C
            self.alt[k].append(np.nan if v is None else v)
        corte = self.t_max - self.ventana - 1.0
        while self.alt["t"] and self.alt["t"][0] < corte:
            self.alt["t"].popleft()
            for k in CAMPOS_ALT:
                self.alt[k].popleft()

    def _reiniciar_datos(self):
        """La ESP32 se reinició al reconectar (su reloj vuelve a 0): se borra lo anterior para que no se mezcle."""
        self.t_max = 0.0
        for ds in self.datos.values():
            for cola in ds.values():
                cola.clear()
        for cola in self.alt.values():
            cola.clear()
        for ln in self.lineas_alt.values():
            ln.set_data([], [])
        for _, lineas, _ in self.ax_small:
            for ln in lineas.values():
                ln.set_data([], [])

    def ingresar(self, mensaje):
        topico, _, payload = mensaje.partition(" ")
        if topico == "esp/estado":
            self._estado(json.loads(payload))
            return
        if topico == "esp/params":
            self._params(json.loads(payload))
            return
        if topico == "esp/info":
            self._info_esp(json.loads(payload))
            return
        if topico != TOPICO_ALT and topico not in self.datos:
            return
        d = json.loads(payload)
        t = d["t"] / 1000.0
        if t < self.t_max - 1.0:        # el reloj de la ESP32 volvió a 0: la placa se reinició
            self._reiniciar_datos()
        if topico == TOPICO_ALT:
            self._ingresar_alt(d)
            return
        ds = self.datos[topico]
        self.t_max = max(self.t_max, t)
        ds["t"].append(t)
        for k in CAMPOS:
            if d.get(k) is not None:
                ds[k].append(d[k])
        corte = self.t_max - self.ventana - 1.0
        while ds["t"] and ds["t"][0] < corte:
            ds["t"].popleft()
            for k in CAMPOS:
                if ds[k]:
                    ds[k].popleft()

    def _ajustar_x(self, ax):
        ax.set_xlim(self.t_max - self.ventana, max(self.t_max, 1.0))
        ax.relim(visible_only=True)
        ax.autoscale_view(scalex=False)

    def refrescar(self):
        self._actualizar_estado()
        if self.vista == "3d":
            self._refrescar_3d()
        else:
            self._refrescar_alt()

    def _rect2d(self, vista, ang):
        """Esquinas (x, y) de la placa vista de frente (eje de roll) o de lado (eje de pitch), y su cara +z."""
        if vista == "phi":      # se mira a lo largo de X: horizontal = Y (ancho), vertical = Z (grosor)
            R, h_i, v_i, a, b = rotacion(ang, 0.0, 0.0), 1, 2, DIM[1], DIM[2]
        else:                   # se mira a lo largo de Y: horizontal = X (largo), vertical = Z (grosor)
            R, h_i, v_i, a, b = rotacion(0.0, ang, 0.0), 0, 2, DIM[0], DIM[2]
        pts = np.array([[-a, -b, 0], [a, -b, 0], [a, b, 0], [-a, b, 0]])
        cols = {"phi": (1, 2), "theta": (0, 2)}[vista]
        P = np.zeros((4, 3))
        P[:, cols[0]] = pts[:, 0]
        P[:, cols[1]] = pts[:, 1]
        Q = P @ R.T
        xy = Q[:, [h_i, v_i]]
        return xy, xy[[2, 3]]

    def _refrescar_brujula(self):
        psis = self.datos["est/mag"]["psi"]
        if not psis:
            return
        psi = psis[-1]
        th = np.radians(psi)
        ok = abs(psi) <= 5.0
        color = "#50fa7b" if ok else "#ff5555"
        self.aguja.set_data([th, th], [0, 0.9])
        self.aguja.set_color(color)
        self.ax_brujula.set_title(f"Eje X → Norte: {'SÍ' if ok else 'NO'}\nψ mag = {psi:7.1f}°",
                                  color=color, fontsize=9, pad=14)

    def _refrescar_3d(self):
        if self.yaw_on:
            self._refrescar_brujula()
        for tp in FILTROS:
            on = self.activo[tp]
            self.cajas[tp].set_visible(on)
            for ln in self.ejes_cuerpo[tp]:
                ln.set_visible(on)
            self.textos[tp].set_visible(on and self.vista == "3d")
            for _, lineas, _ in self.ax_small:
                lineas[tp].set_visible(on)
            for clave in ("phi", "theta"):
                pol, tapa = self.parches2d[(tp, clave)]
                pol.set_visible(on)
                tapa.set_visible(on)
            s = self._salida(tp)
            if not on or s is None:
                if not on:
                    self.textos[tp].set_text("")
                continue
            t, ang = s
            phi, theta, psi = ang["phi"][-1], ang["theta"][-1], ang["psi"][-1]
            if self.yaw_on:
                R = rotacion(phi, theta, psi)
                self.cajas[tp].set_verts(self._caras(R))
                for i, ln in enumerate(self.ejes_cuerpo[tp]):
                    e = R[:, i]
                    ln.set_data_3d([0, e[0]], [0, e[1]], [0, e[2]])
                self.textos[tp].set_text(f"{ESTILO[tp][0]}\nRoll  φ = {phi:7.2f}°\n"
                                         f"Pitch θ = {theta:7.2f}°\nYaw   ψ = {psi:7.2f}°")
            else:
                for clave, valor in (("phi", phi), ("theta", theta)):
                    xy, tapa_xy = self._rect2d(clave, valor)
                    pol, tapa = self.parches2d[(tp, clave)]
                    pol.set_xy(xy)
                    tapa.set_data(tapa_xy[:, 0], tapa_xy[:, 1])
                self.textos[tp].set_text(f"{ESTILO[tp][0]}\nRoll  φ = {phi:7.2f}°\n"
                                         f"Pitch θ = {theta:7.2f}°")
            for _, lineas, campo in self.ax_small:
                lineas[tp].set_data(t, ang[campo])
        for ax, _, _ in self.ax_small:
            self._ajustar_x(ax)

    def _refrescar_alt(self):
        if not self.alt["t"]:
            return
        t = np.array(self.alt["t"])
        d = {k: np.array(self.alt[k]) for k in CAMPOS_ALT}
        for ax, campos, span_min in self.ejes_alt:
            for c in campos:
                self.lineas_alt[c].set_data(t, d[c])
            self._ajustar_x(ax)
            lo, hi = ax.get_ylim()
            if hi - lo < span_min:                 # rango mínimo para que no se vea plano
                centro = (hi + lo) / 2.0
                ax.set_ylim(centro - span_min / 2.0, centro + span_min / 2.0, auto=True)   # auto=True: sigue autoescalando
        self.texto_alt.set_text(f"h = {d['h'][-1]:8.2f} m   v = {d['v'][-1]:7.2f} m/s   "
                                f"T = {d['T'][-1]:6.2f} °C   h_baro = {d['h_baro'][-1]:8.2f} m")


def main():
    import zmq
    ap = argparse.ArgumentParser(description="Visor 3D y altura (MYOKI)")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=5557)
    ap.add_argument("--cmd-port", type=int, default=5558, help="puerto donde el puente recibe órdenes")
    ap.add_argument("--ventana", type=float, default=10.0, help="segundos visibles en las curvas")
    args = ap.parse_args()

    ctx = zmq.Context()
    sub = ctx.socket(zmq.SUB)
    sub.connect(f"tcp://{args.host}:{args.port}")
    sub.setsockopt_string(zmq.SUBSCRIBE, "est/")
    sub.setsockopt_string(zmq.SUBSCRIBE, "esp/")
    print(f"Suscrito a tcp://{args.host}:{args.port} (est/*, esp/*)")

    push = ctx.socket(zmq.PUSH)
    push.setsockopt(zmq.LINGER, 0)
    push.setsockopt(zmq.IMMEDIATE, 1)      # sin puente conectado, la orden se descarta en vez de quedar en cola
    push.connect(f"tcp://{args.host}:{args.cmd_port}")

    def enviar(orden):
        try:
            push.send_string(json.dumps(orden), flags=zmq.NOBLOCK)
        except zmq.Again:
            print("El puente no responde: orden descartada:", orden)

    v = Visor(args.ventana, enviar)

    def actualizar(_frame):
        while True:
            try:
                v.ingresar(sub.recv_string(flags=zmq.NOBLOCK))
            except zmq.Again:
                break
        v.refrescar()

    anim = FuncAnimation(v.fig, actualizar, interval=50, cache_frame_data=False)  # noqa: F841
    plt.show()


if __name__ == "__main__":
    main()