#!/usr/bin/env python3
"""
Lanzador: abre de una vez el puente, el visor y el monitor, y los cierra juntos.

Pone los tres archivos en la misma carpeta que este script:
    puente_usb_directo.py
    suscriptor_grafico_directo.py
    monitor_ekf.py

Uso:
    python lanzador.py --puerto COM5
    python lanzador.py --puerto COM5 --baud 921600
    python lanzador.py --puerto COM5 --espera 3

Cierre:
    Ctrl+C en esta terminal, o cerrar cualquiera de las ventanas (visor o monitor),
    o que el puente termine. En todos los casos se cierran los tres.
"""
import argparse
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

CARPETA = Path(__file__).resolve().parent
ES_WINDOWS = os.name == "nt"


def lanzar(nombre, args_extra):
    ruta = CARPETA / nombre
    if not ruta.exists():
        sys.exit(f"No se encontró {ruta}")
    return subprocess.Popen([sys.executable, str(ruta), *args_extra], cwd=str(CARPETA))


def cerrar(proc, nombre, plazo=4.0):
    """Cierra un proceso: primero con calma (SIGINT en Linux/Mac) y, si no responde, a la fuerza."""
    if proc.poll() is not None:
        return
    try:
        if ES_WINDOWS:
            proc.terminate()
        else:
            proc.send_signal(signal.SIGINT)   # el puente cierra bien el CSV con Ctrl+C
        proc.wait(timeout=plazo)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait()
    except OSError:
        pass
    print(f"  cerrado: {nombre}")


def main():
    ap = argparse.ArgumentParser(description="Abre y cierra puente + visor + monitor")
    ap.add_argument("--puerto", required=True, help="puerto serie de la ESP32 (p. ej. COM5 o /dev/ttyACM0)")
    ap.add_argument("--baud", type=int, default=None, help="baudios (solo si no es el valor por defecto del puente)")
    ap.add_argument("--espera", type=float, default=2.0,
                    help="segundos que se espera después de abrir el puente antes de abrir las ventanas (default 2)")
    args = ap.parse_args()

    args_puente = ["--puerto", args.puerto]
    if args.baud is not None:
        args_puente += ["--baud", str(args.baud)]

    procesos = []   # (nombre, proceso), en el orden en que se abren
    try:
        print("Abriendo puente...")
        procesos.append(("puente_usb_directo.py", lanzar("puente_usb_directo.py", args_puente)))
        time.sleep(args.espera)   # el puente tiene que estar publicando antes de que se conecten las ventanas

        print("Abriendo visor y monitor...")
        procesos.append(("suscriptor_grafico_directo.py", lanzar("suscriptor_grafico_directo.py", [])))
        procesos.append(("monitor_ekf.py", lanzar("monitor_ekf.py", [])))

        print("Todo en marcha. Ctrl+C aquí (o cerrar cualquier ventana) para cerrar los tres.")
        while True:
            for nombre, p in procesos:
                if p.poll() is not None:
                    print(f"{nombre} terminó (código {p.returncode}). Cerrando todo...")
                    return
            time.sleep(0.5)
    except KeyboardInterrupt:
        print("\nCtrl+C: cerrando todo...")
    finally:
        # Primero las ventanas y al final el puente, para que alcance a guardar el CSV
        for nombre, p in reversed(procesos):
            cerrar(p, nombre)
        print("Listo.")


if __name__ == "__main__":
    main()
