from __future__ import annotations

import argparse
import logging
import threading
import time
from datetime import datetime
from typing import Any, Dict, Optional

from flask import Flask, request, jsonify
from flask_cors import CORS

try:
    import serial
except ImportError:
    serial = None

app = Flask(__name__)
CORS(app)

logging.basicConfig(level=logging.INFO, format="%(asctime)s [%(levelname)s] %(message)s")
log = logging.getLogger("servidor_zedbox")

ultimo_ejercicio: Dict[str, Any] = {}
ultima_trama_stm32: str = ""
ultimo_envio_serial: Dict[str, Any] = {}
ultimo_error_serial: Optional[str] = None
stm32_link: Optional["STM32SerialLink"] = None


class STM32SerialLink:
    def __init__(
        self,
        port="/dev/ttyACM1",
        baud=115200,
        timeout=0.2,
        write_timeout=0.5,
        enabled=True,
        autoconnect=True,
    ):
        self.port = port
        self.baud = baud
        self.timeout = timeout
        self.write_timeout = write_timeout
        self.enabled = enabled
        self.autoconnect = autoconnect
        self._ser = None
        self._lock = threading.RLock()
        self.last_ok_at = None
        self.last_error = None

        if self.enabled and self.autoconnect:
            self.connect()

    def connect(self):
        with self._lock:
            if not self.enabled:
                return {"ok": True, "enabled": False, "mensaje": "Serial deshabilitado."}

            if serial is None:
                self.last_error = "pyserial no está instalado. Ejecuta: pip install pyserial"
                return {"ok": False, "error": self.last_error}

            if self._ser is not None and self._ser.is_open:
                return {"ok": True, "mensaje": "Serial ya conectado."}

            try:
                log.info(f"Abriendo serial {self.port} @ {self.baud}")
                self._ser = serial.Serial(
                    port=self.port,
                    baudrate=self.baud,
                    timeout=self.timeout,
                    write_timeout=self.write_timeout,
                )
                time.sleep(0.1)
                self.last_error = None
                self.last_ok_at = time.time()
                return {"ok": True, "mensaje": "Serial conectado."}
            except Exception as exc:
                self._ser = None
                self.last_error = str(exc)
                return {"ok": False, "error": self.last_error}

    def close(self):
        with self._lock:
            if self._ser is not None:
                try:
                    self._ser.close()
                except Exception:
                    pass
                self._ser = None

    def reconnect(self):
        with self._lock:
            self.close()
            return self.connect()

    def is_connected(self):
        return bool(self._ser is not None and self._ser.is_open)

    def status(self):
        return {
            "enabled": self.enabled,
            "connected": self.is_connected(),
            "port": self.port,
            "baud": self.baud,
            "last_ok_at": self.last_ok_at,
            "last_error": self.last_error,
        }

    def send_line(self, line: str):
        global ultimo_error_serial

        if not line.endswith("\n"):
            line += "\n"

        if not self.enabled:
            log.info(f"[SIMULADO → STM32] {line.rstrip()}")
            return {"ok": True, "simulado": True, "bytes": len(line.encode("utf-8"))}

        with self._lock:
            if not self.is_connected():
                conn = self.connect()
                if not conn.get("ok"):
                    ultimo_error_serial = conn.get("error")
                    return {"ok": False, "error": ultimo_error_serial}

            try:
                raw = line.encode("utf-8")
                self._ser.write(raw)
                self._ser.flush()
                self.last_ok_at = time.time()
                self.last_error = None
                ultimo_error_serial = None
                log.info(f"[ZEDBOX → STM32] {line.rstrip()}")
                return {"ok": True, "bytes": len(raw)}
            except Exception as exc:
                self.last_error = str(exc)
                ultimo_error_serial = self.last_error
                self.close()
                return {"ok": False, "error": self.last_error}


def now_iso():
    return datetime.now().isoformat(timespec="milliseconds")


def construir_trama_stm32(datos: Dict[str, Any]) -> str:
    angulo = datos.get("angulo", "0")
    repeticiones = datos.get("repeticiones", "0")
    velocidad = datos.get("velocidad", "0")
    modo = datos.get("modo", "")

    modo_id = 1 if "Activo" in str(modo) else 0

    return f"<{angulo},{repeticiones},{velocidad},{modo_id}>"


def imprimir_ejercicio_recibido(datos: Dict[str, Any], trama: str):
    print("\n" + "=" * 70)
    print(f"[{datetime.now().strftime('%H:%M:%S')}] Ejercicio recibido desde la aplicación")
    print(datos)
    print("-" * 70)
    print(f"Trama enviada a STM32: {trama}")
    print("=" * 70)


@app.route("/api/recibir", methods=["POST", "OPTIONS"])
def recibir_ejercicio():
    global ultimo_ejercicio, ultima_trama_stm32, ultimo_envio_serial

    if request.method == "OPTIONS":
        return jsonify({"status": "ok"}), 200

    if not request.is_json:
        return jsonify({"status": "error", "error": "Se esperaba JSON."}), 400

    datos = request.get_json(silent=True)

    if not isinstance(datos, dict):
        return jsonify({"status": "error", "error": "JSON inválido."}), 400

    ultimo_ejercicio = datos

    trama = construir_trama_stm32(datos)
    ultima_trama_stm32 = trama

    imprimir_ejercicio_recibido(datos, trama)

    if stm32_link is None:
        resultado_serial = {"ok": False, "error": "Enlace serial no inicializado."}
    else:
        resultado_serial = stm32_link.send_line(trama)

    ultimo_envio_serial = {
        "at": now_iso(),
        "trama": trama,
        "resultado": resultado_serial,
    }

    ok = bool(resultado_serial.get("ok"))

    return jsonify({
        "status": "ok" if ok else "error_serial",
        "mensaje": "Ejercicio recibido y enviado a STM32." if ok else "Ejercicio recibido, pero falló el envío serial.",
        "trama_stm32": trama,
        "serial": resultado_serial,
    }), 200 if ok else 503


@app.route("/api/estado", methods=["GET"])
def estado():
    serial_status = stm32_link.status() if stm32_link else {"enabled": False, "connected": False}

    return jsonify({
        "status": "activo",
        "time": now_iso(),
        "serial": serial_status,
        "ultimo_ejercicio": ultimo_ejercicio,
        "ultima_trama_stm32": ultima_trama_stm32,
        "ultimo_envio_serial": ultimo_envio_serial,
        "ultimo_error_serial": ultimo_error_serial,
    }), 200


@app.route("/api/stm32/raw", methods=["POST"])
def enviar_raw_stm32():
    if not request.is_json:
        return jsonify({"status": "error", "error": "Se esperaba JSON."}), 400

    body = request.get_json(silent=True) or {}
    raw = str(body.get("raw", "")).strip()

    if not raw:
        return jsonify({"status": "error", "error": "Campo raw vacío."}), 400

    resultado = stm32_link.send_line(raw) if stm32_link else {"ok": False, "error": "Enlace serial no inicializado."}

    return jsonify({
        "status": "ok" if resultado.get("ok") else "error_serial",
        "serial": resultado,
    }), 200 if resultado.get("ok") else 503


@app.route("/api/stm32/reconectar", methods=["POST"])
def reconectar_stm32():
    if stm32_link is None:
        return jsonify({"status": "error", "error": "Enlace serial no inicializado."}), 500

    resultado = stm32_link.reconnect()

    return jsonify({
        "status": "ok" if resultado.get("ok") else "error_serial",
        "serial": resultado,
    }), 200 if resultado.get("ok") else 503


@app.route("/api/stop", methods=["POST"])
def detener_motores():
    trama = "<0,0,0,0>"
    resultado = stm32_link.send_line(trama) if stm32_link else {"ok": False, "error": "Enlace serial no inicializado."}

    return jsonify({
        "status": "ok" if resultado.get("ok") else "error_serial",
        "trama_stm32": trama,
        "serial": resultado,
    }), 200 if resultado.get("ok") else 503


def parse_args():
    parser = argparse.ArgumentParser(description="Servidor ZED Box: App gráfica → STM32 por serial")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--flask-port", type=int, default=5000)
    parser.add_argument("--serial-port", default="/dev/ttyACM2")




    3
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--timeout", type=float, default=0.2)
    parser.add_argument("--write-timeout", type=float, default=0.5)
    parser.add_argument("--no-serial", action="store_true")
    parser.add_argument("--no-autoconnect", action="store_true")
    parser.add_argument("--debug", action="store_true")
    return parser.parse_args()


def main():
    global stm32_link

    args = parse_args()

    stm32_link = STM32SerialLink(
        port=args.serial_port,
        baud=args.baud,
        timeout=args.timeout,
        write_timeout=args.write_timeout,
        enabled=not args.no_serial,
        autoconnect=not args.no_autoconnect,
    )

    log.info("Servidor ZED Box listo")
    log.info(f"HTTP: http://{args.host}:{args.flask_port}")
    log.info(f"STM32 serial: {args.serial_port} @ {args.baud}")

    app.run(
        host=args.host,
        port=args.flask_port,
        debug=args.debug,
        threaded=True,
        use_reloader=False,
    )


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        log.info("Servidor detenido.")
        if stm32_link:
            stm32_link.close()