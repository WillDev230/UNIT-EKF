#!/usr/bin/env python3
"""Puente USB (serie) -> ZeroMQ para la MYOKI (ESP32-S3) con EKF de actitud + EKF de altura.

Publica directamente los tópicos que lee suscriptor_grafico_directo.py y monitor_ekf.py (puerto 5557) y recibe órdenes
del visor por otro puerto (5558): conectar / desconectar la ESP32 y cambiar parámetros del filtro de altura.

Lee de la ESP32 (main.cpp). Lo que llega depende de la bandera param::ENVIAR_TODO del firmware:
    ENVIAR_TODO = false (solo lo importante):  E y A   (el CSV queda vacío y monitor_ekf.py no recibe datos)
    ENVIAR_TODO = true  (todo):                E, C, A, FA y FH
    E,t,phi,theta,psi                                           -> est/ekf   (siempre)
    A,t,h,v,T_K,inn_P,inn_T,u_z,h_baro                          -> est/alt   (siempre)
    C,t,psi_mag                                                 -> est/mag   (solo ENVIAR_TODO)
    FA,t,...   diagnóstico completo del EKF de actitud          -> diag/act (y CSV)   (solo ENVIAR_TODO)
    FH,t,...   diagnóstico completo del EKF de altura + parámetros + R real (diagonal) -> diag/alt (y CSV)   (solo ENVIAR_TODO)
    PAR,gammaQ,gammaR,kappaR,betaR,alphaR                       -> esp/params
    # ...                                                       -> esp/info
Y publica el estado del enlace en esp/estado (conectado, puerto, nombre del CSV).

CSV (una carpeta, un archivo nuevo por cada vez que se ejecuta este script; nunca se sobrescribe):
    registros_ekf/ekf_AAAAMMDD_HHMMSS.csv
    Una fila por cada diagnóstico (FA / FH) de la ESP32. Columnas:
        conexion   número de conexión dentro de esta ejecución (sube al reconectar; t_esp_ms vuelve a 0 al reiniciar la placa)
        t_pc_s     segundos desde que arrancó este script (reloj del PC)
        t_esp_ms   reloj de la ESP32
        act_*      EKF de actitud  (n = 6 estados: roll, pitch, yaw, sesgo_x/y/z;  m = 3 mediciones: roll, pitch, yaw)
        alt_*      EKF de altura   (n = 3 estados: v, h, T;  m = 2 mediciones: P, T)  + gammaQ, gammaR, kappaR, betaR, alphaR
        alt_R_P, alt_R_T = diagonal de la R REAL que usó el filtro de altura (la imprime el firmware)
        Para cada filtro:
            x_*     estados (después de corregir)
            z_*     mediciones
            hx_*    h(x): medición predicha (con el estado predicho)
            inn_*   innovación z - h(x)  (0 si esa medición no corrigió en ese paso)
            P{i}{j} covarianza (matriz n x n completa)
            Q{i}{j} ruido del proceso (n x n completa)
            H{i}{j} Jacobiano de h  (i = medición, j = estado)
            K{i}{j} ganancia de Kalman (i = estado, j = medición; en cero si no hubo corrección)
    Las celdas quedan vacías si ese dato no llegó en ese instante (p. ej. altura antes de tener la referencia).

Uso:
    python puente_usb_directo.py --puerto COM5
    python suscriptor_grafico_directo.py          (se conecta a tcp://127.0.0.1:5557 y 5558, no hay que cambiarle nada)

Para programar la ESP32: botón "ESP32" del visor (o tecla c) -> libera el puerto; al terminar de programar, lo mismo para
volver a conectar. El puente no hay que cerrarlo. Si el puerto se cae solo (se desenchufa, la placa se reinicia), el puente
lo vuelve a abrir cada segundo mientras el visor esté en "CONECTADO".

Si la serie va por UART (no por USB nativo) y subiste el baud en el firmware:
    python puente_usb_directo.py --puerto COM5 --baud 921600
"""
import argparse
import csv
import json
import math
import time
from datetime import datetime
from pathlib import Path

import serial
import zmq

# Parámetros del filtro de altura que se pueden cambiar (mismo orden que la línea PAR del firmware)
PARAMETROS = ("gammaQ", "gammaR", "kappaR", "betaR", "alphaR")

# ---------------------------------------------------------------------------------------------- columnas del CSV
EST_ACT = ("roll", "pitch", "yaw", "sesgo_x", "sesgo_y", "sesgo_z")
MED_ACT = ("roll", "pitch", "yaw")
EST_ALT = ("v", "h", "T")
MED_ALT = ("P", "T")


def columnas_filtro(pref, estados, meds):
    """Mismo orden que imprimirDiagnostico() del firmware: x, z, hx, inn, P, Q, H, K (matrices completas, por filas)."""
    n, m = len(estados), len(meds)
    c = [f"{pref}_x_{e}" for e in estados]
    c += [f"{pref}_z_{e}" for e in meds]
    c += [f"{pref}_hx_{e}" for e in meds]
    c += [f"{pref}_inn_{e}" for e in meds]
    c += [f"{pref}_P{i}{j}" for i in range(n) for j in range(n)]
    c += [f"{pref}_Q{i}{j}" for i in range(n) for j in range(n)]
    c += [f"{pref}_H{i}{j}" for i in range(m) for j in range(n)]
    c += [f"{pref}_K{i}{j}" for i in range(n) for j in range(m)]
    return c


COLS_FA = columnas_filtro("act", EST_ACT, MED_ACT)                                   # 123
COLS_FH = (columnas_filtro("alt", EST_ALT, MED_ALT) + [f"alt_{p}" for p in PARAMETROS]
           + [f"alt_R_{e}" for e in MED_ALT])                                       # 39 + 5 + 2
COLUMNAS = ["conexion", "t_pc_s", "t_esp_ms"] + COLS_FA + COLS_FH


class RegistroCSV:
    """Un CSV nuevo por ejecución. Junta en una fila todas las líneas que llegan con el mismo t de la ESP32."""

    def __init__(self, carpeta):
        carpeta = Path(carpeta)
        carpeta.mkdir(parents=True, exist_ok=True)
        marca = datetime.now().strftime("%Y%m%d_%H%M%S")
        k = 0
        while True:   # modo "x": si ya existe no lo toca, prueba con otro nombre
            ruta = carpeta / (f"ekf_{marca}.csv" if k == 0 else f"ekf_{marca}_{k}.csv")
            try:
                self.f = open(ruta, "x", newline="", encoding="utf-8")
                break
            except FileExistsError:
                k += 1
        self.ruta = ruta
        self.w = csv.DictWriter(self.f, fieldnames=COLUMNAS, restval="")
        self.w.writeheader()
        self.t0 = time.time()
        self.t_flush = self.t0
        self.fila = None
        self.t_esp = None
        self.conexion = None
        self.filas = 0

    def agregar(self, t_esp_ms, datos, conexion):
        if self.fila is not None and (t_esp_ms != self.t_esp or conexion != self.conexion):
            self.cerrar_fila()
        if self.fila is None:
            self.fila = {"conexion": conexion, "t_pc_s": f"{time.time() - self.t0:.3f}", "t_esp_ms": t_esp_ms}
            self.t_esp, self.conexion = t_esp_ms, conexion
        self.fila.update(datos)

    def cerrar_fila(self):
        if self.fila is not None:
            self.w.writerow(self.fila)
            self.filas += 1
            self.fila = None

    def vaciar(self):
        """Pasa lo escrito al disco como máximo una vez por segundo (si el script se cae, se pierde poco)."""
        ahora = time.time()
        if ahora - self.t_flush >= 1.0:
            self.f.flush()
            self.t_flush = ahora

    def cerrar(self):
        self.cerrar_fila()
        self.f.flush()
        self.f.close()


# ---------------------------------------------------------------------------------------------- parseo
def num(s):
    """Texto -> float; 'nan' -> None (el visor ignora los None)."""
    v = float(s)
    return None if math.isnan(v) else v


def parsear(linea):
    """Devuelve (publicar, fila_csv) o None si la línea no es válida.
    publicar: lista de (tópico, dict).   fila_csv: (t_ms, {columna: texto}) o None."""
    linea = linea.strip()
    if not linea:
        return [], None
    if linea.startswith("#"):
        return [("esp/info", {"msg": linea})], None
    p = linea.split(",")
    try:
        if p[0] == "E" and len(p) == 5:
            t = int(p[1])
            phi, theta, psi = (num(x) for x in p[2:])
            return [("est/ekf", {"t": t, "phi": phi, "theta": theta, "psi": psi})], None
        if p[0] == "C" and len(p) == 3:
            return [("est/mag", {"t": int(p[1]), "psi": num(p[2])})], None
        if p[0] == "A" and len(p) == 9:
            t = int(p[1])
            h, v, T, inn_P, inn_T, uz, h_baro = (num(x) for x in p[2:])
            return [("est/alt", {"t": t, "h": h, "v": v, "T": T,
                                 "inn_P": inn_P, "inn_T": inn_T, "uz": uz, "h_baro": h_baro})], None
        if p[0] in ("FA", "FH"):
            cols = COLS_FA if p[0] == "FA" else COLS_FH
            if len(p) == 2 + len(cols):
                t = int(p[1])
                vals = [float(x) for x in p[2:]]   # valida que todo sea numérico (una línea cortada se descarta)
                d = {c: (None if math.isnan(v) else v) for c, v in zip(cols, vals)}
                topico = "diag/act" if p[0] == "FA" else "diag/alt"
                return [(topico, {"t": t, "d": d})], (t, dict(zip(cols, p[2:])))
        if p[0] == "PAR" and len(p) == 1 + len(PARAMETROS):
            return [("esp/params", {k: float(x) for k, x in zip(PARAMETROS, p[1:])})], None
    except ValueError:
        pass
    return None


# ---------------------------------------------------------------------------------------------- puerto serie
class Enlace:
    """Puerto serie de la ESP32: abrir, cerrar, leer líneas completas y escribir órdenes."""

    def __init__(self, puerto, baud):
        self.puerto = puerto
        self.baud = baud
        self.ser = None
        self.quiere = True            # el usuario quiere el puerto abierto (False = liberado para programar)
        self.proximo_intento = 0.0
        self.conexion = 0
        self.cambio = True            # hay que publicar el estado
        self.buf = bytearray()

    @property
    def abierto(self):
        return self.ser is not None and self.ser.is_open

    def abrir(self):
        ser = serial.Serial()
        ser.port = self.puerto
        ser.baudrate = self.baud
        ser.timeout = 0.05            # corto: así el puente atiende rápido las órdenes del visor
        ser.write_timeout = 1.0       # nunca quedarse colgado esperando a la ESP32
        ser.dtr = True
        ser.rts = False
        ser.open()
        self.ser = ser
        self.buf.clear()
        self.conexion += 1
        self.cambio = True

    def cerrar(self):
        if self.ser is not None:
            try:
                self.ser.close()
            except (serial.SerialException, OSError):
                pass
        self.ser = None
        self.cambio = True

    def leer_lineas(self):
        n = self.ser.in_waiting
        self.buf += self.ser.read(n if n else 1)     # con n = 0 espera hasta el timeout
        lineas = []
        while True:
            i = self.buf.find(b"\n")
            if i < 0:
                break
            lineas.append(self.buf[:i].decode("ascii", errors="ignore"))
            del self.buf[:i + 1]
        if len(self.buf) > 8192:                      # basura sin salto de línea
            self.buf.clear()
        return lineas

    def escribir(self, texto):
        """True si se envió. Si el puerto falla, lo cierra (el bucle principal lo reintenta)."""
        if not self.abierto:
            return False
        try:
            self.ser.write(texto.encode("ascii"))
            return True
        except serial.SerialTimeoutException:
            return False                  # la ESP32 no aceptó los datos a tiempo: se avisa, pero no se cierra el puerto
        except (serial.SerialException, OSError):
            self.cerrar()
            self.proximo_intento = time.time() + 1.0
            return False


# ---------------------------------------------------------------------------------------------- principal
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--puerto", required=True)
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--bind", default="tcp://*:5557")         # el puerto que escucha el visor
    ap.add_argument("--bind-cmd", default="tcp://*:5558")     # por aquí el visor manda órdenes
    ap.add_argument("--carpeta-csv", default=str(Path(__file__).resolve().parent / "registros_ekf"),
                    help="carpeta donde se guardan los CSV (se crea si no existe)")
    ap.add_argument("--sin-csv", action="store_true", help="no guardar CSV")
    ap.add_argument("--desconectado", action="store_true",
                    help="arrancar sin abrir el puerto (se abre con el botón del visor)")
    args = ap.parse_args()

    ctx = zmq.Context()
    pub = ctx.socket(zmq.PUB)
    pub.bind(args.bind)
    pull = ctx.socket(zmq.PULL)
    pull.bind(args.bind_cmd)
    print(f"ZeroMQ publicando en {args.bind} "
          f"(est/ekf, est/mag, est/alt, diag/act, diag/alt, esp/info, esp/estado, esp/params)")
    print(f"Órdenes del visor en {args.bind_cmd}")

    logger = None
    if not args.sin_csv:
        logger = RegistroCSV(args.carpeta_csv)
        print(f"Guardando CSV en {logger.ruta}")
    nombre_csv = logger.ruta.name if logger else ""

    enlace = Enlace(args.puerto, args.baud)
    enlace.quiere = not args.desconectado

    params = {}                     # últimos parámetros confirmados por la ESP32
    t_estado = 0.0
    cnt = {"n": 0, "alt": 0, "malas": 0}
    avisado = False
    t_info = time.time()

    def publicar_estado():
        pub.send_string("esp/estado " + json.dumps({"conectado": enlace.abierto, "quiere": enlace.quiere,
                                                    "puerto": enlace.puerto, "csv": nombre_csv}))
        if params:
            pub.send_string("esp/params " + json.dumps(params))

    def info(msg):
        pub.send_string("esp/info " + json.dumps({"msg": msg}))

    def atender(orden):
        nonlocal avisado
        cmd = orden.get("cmd")
        if cmd == "conectar":
            enlace.quiere = True
            enlace.proximo_intento = 0.0
            avisado = False
            print("Orden del visor: conectar")
        elif cmd == "desconectar":
            enlace.quiere = False
            if enlace.abierto:
                enlace.cerrar()
                if logger:
                    logger.cerrar_fila()
            print(f"Orden del visor: desconectar -> {enlace.puerto} libre (ya se puede programar la ESP32)")
        elif cmd == "set":
            nombre, valor = orden.get("nombre"), orden.get("valor")
            if nombre not in PARAMETROS or not isinstance(valor, (int, float)) or not math.isfinite(valor):
                print(f"Orden inválida: {orden}")
                info(f"# ERR orden inválida: {orden}")
                return
            texto = f"SET,{nombre},{valor:.9g}\n"
            if enlace.escribir(texto):
                print("->ESP32:", texto.strip())
            else:
                print("No se envió (ESP32 desconectada):", texto.strip())
                info("# ERR la ESP32 no está conectada")
        enlace.cambio = True

    print("Ctrl+C para terminar.")
    try:
        while True:
            ahora = time.time()

            # 1) órdenes del visor
            while True:
                try:
                    orden = json.loads(pull.recv_string(flags=zmq.NOBLOCK))
                except zmq.Again:
                    break
                except ValueError:
                    continue
                atender(orden)

            # 2) abrir / reabrir el puerto
            if enlace.quiere and not enlace.abierto and ahora >= enlace.proximo_intento:
                try:
                    enlace.abrir()
                    avisado = False
                    print(f"Puerto {args.puerto} abierto (conexión {enlace.conexion}), leyendo...")
                except (serial.SerialException, OSError) as e:
                    enlace.proximo_intento = ahora + 1.0
                    if not avisado:
                        print(f"No se pudo abrir {args.puerto} ({e}). Reintento cada 1 s...")
                        avisado = True

            # 3) leer
            if enlace.abierto:
                try:
                    lineas = enlace.leer_lineas()
                except (serial.SerialException, OSError) as e:
                    print(f"Puerto perdido ({e})." + (" Se intentará reconectar..." if enlace.quiere else ""))
                    enlace.cerrar()
                    enlace.proximo_intento = ahora + 1.0
                    if logger:
                        logger.cerrar_fila()
                    lineas = []
                for linea in lineas:
                    r = parsear(linea)
                    if r is None:
                        cnt["malas"] += 1
                        if cnt["malas"] <= 5:
                            print("Línea descartada:", repr(linea))
                        continue
                    publicar, fila = r
                    for topico, d in publicar:
                        if topico == "esp/info":
                            print("[ESP32]", d["msg"])
                        elif topico == "est/ekf":
                            cnt["n"] += 1
                        elif topico == "est/alt":
                            cnt["alt"] += 1
                        elif topico == "esp/params":
                            params = d
                        pub.send_string(topico + " " + json.dumps(d))
                    if fila is not None and logger is not None:
                        logger.agregar(fila[0], fila[1], enlace.conexion)
            else:
                time.sleep(0.05)

            # 4) estado hacia el visor (al cambiar y cada segundo) y CSV al disco
            if enlace.cambio or ahora - t_estado >= 1.0:
                publicar_estado()
                enlace.cambio = False
                t_estado = ahora
            if logger:
                logger.vaciar()
            if ahora - t_info >= 2:
                extra = f", {logger.filas} filas en el CSV" if logger else ""
                estado = "conectado" if enlace.abierto else ("buscando puerto" if enlace.quiere else "DESCONECTADO")
                print(f"[{estado}] {cnt['n']} estimaciones de actitud, {cnt['alt']} de altura, "
                      f"{cnt['malas']} líneas descartadas{extra}")
                t_info = ahora
    except KeyboardInterrupt:
        print("\nTerminado")
    finally:
        enlace.cerrar()
        if logger:
            logger.cerrar()
            print(f"CSV guardado: {logger.ruta} ({logger.filas} filas)")
            if logger.filas == 0:
                print("El CSV quedó vacío: solo se llena con las líneas FA / FH (poner ENVIAR_TODO = true en main.cpp)")


if __name__ == "__main__":
    main()
