"""
servidor_zedbox.py
==================
Servidor HTTP en la ZED Box para recibir comandos desde la aplicación gráfica
y enviarlos a la STM32 por comunicación serial.

Flujo principal:
    Aplicación gráfica  →  POST /api/recibir  →  ZED Box  →  Serial USB  →  STM32

La STM32 debe leer una línea terminada en '\n' y parsear JSON.

Requisitos:
    pip install flask flask-cors pyserial

Uso recomendado:
    python servidor_zedbox.py --serial-port /dev/ttyUSB0 --baud 115200

Prueba sin hardware serial:
    python servidor_zedbox.py --no-serial
"""

from __future__ import annotations

import argparse
import json
import logging
import threading
import time
from datetime import datetime
from typing import Any, Dict, Optional

from flask import Flask, request, jsonify
from flask_cors import CORS

try:
    import serial  # pyserial
except ImportError:  # Permite iniciar Flask aunque falte pyserial
    serial = None


# ─────────────────────────────────────────────────────────────────────────────
# Configuración Flask y logging
# ─────────────────────────────────────────────────────────────────────────────
app = Flask(__name__)
CORS(app)

LOG_FORMAT = "%(asctime)s [%(levelname)s] %(message)s"
logging.basicConfig(level=logging.INFO, format=LOG_FORMAT)
log = logging.getLogger("servidor_zedbox")


# ─────────────────────────────────────────────────────────────────────────────
# Estado global del servidor
# ─────────────────────────────────────────────────────────────────────────────
ultimo_ejercicio: Dict[str, Any] = {}
ultimo_payload_stm32: Dict[str, Any] = {}
ultimo_envio_serial: Dict[str, Any] = {}
ultimo_error_serial: Optional[str] = None
stm32_link: Optional["STM32SerialLink"] = None


# ─────────────────────────────────────────────────────────────────────────────
# Enlace serial hacia STM32
# ─────────────────────────────────────────────────────────────────────────────
class STM32SerialLink:
    """Maneja apertura, reconexión y envío serial hacia la STM32."""

    def __init__(
        self,
        port: str = "/dev/ttyUSB0",
        baud: int = 115200,
        timeout: float = 0.2,
        write_timeout: float = 0.5,
        enabled: bool = True,
        autoconnect: bool = True,
    ):
        self.port = port
        self.baud = baud
        self.timeout = timeout
        self.write_timeout = write_timeout
        self.enabled = enabled
        self.autoconnect = autoconnect
        self._ser = None
        self._lock = threading.RLock()
        self.last_ok_at: Optional[float] = None
        self.last_error: Optional[str] = None

        if self.enabled and self.autoconnect:
            self.connect()

    def connect(self) -> Dict[str, Any]:
        """Abre el puerto serial si no está abierto."""
        with self._lock:
            if not self.enabled:
                return {"ok": True, "enabled": False, "mensaje": "Serial deshabilitado (--no-serial)."}

            if serial is None:
                self.last_error = "pyserial no está instalado. Ejecuta: pip install pyserial"
                log.error(self.last_error)
                return {"ok": False, "error": self.last_error}

            if self._ser is not None and getattr(self._ser, "is_open", False):
                return {"ok": True, "mensaje": "Serial ya estaba conectado."}

            try:
                log.info(f"Abriendo puerto serial hacia STM32: {self.port} @ {self.baud}")
                self._ser = serial.Serial(
                    port=self.port,
                    baudrate=self.baud,
                    timeout=self.timeout,
                    write_timeout=self.write_timeout,
                )
                time.sleep(0.10)
                try:
                    self._ser.reset_input_buffer()
                    self._ser.reset_output_buffer()
                except Exception:
                    pass

                self.last_error = None
                self.last_ok_at = time.time()
                return {"ok": True, "mensaje": "Serial conectado."}
            except Exception as exc:
                self._ser = None
                self.last_error = str(exc)
                log.error(f"No se pudo abrir el puerto serial {self.port}: {exc}")
                return {"ok": False, "error": self.last_error}

    def close(self) -> None:
        """Cierra el puerto serial."""
        with self._lock:
            if self._ser is not None:
                try:
                    self._ser.close()
                except Exception:
                    pass
                self._ser = None

    def reconnect(self) -> Dict[str, Any]:
        """Fuerza cierre y reapertura del puerto serial."""
        with self._lock:
            self.close()
            return self.connect()

    def is_connected(self) -> bool:
        return bool(self._ser is not None and getattr(self._ser, "is_open", False))

    def status(self) -> Dict[str, Any]:
        return {
            "enabled": self.enabled,
            "connected": self.is_connected(),
            "port": self.port,
            "baud": self.baud,
            "last_ok_at": self.last_ok_at,
            "last_error": self.last_error,
        }

    def send_line(self, line: str) -> Dict[str, Any]:
        """
        Envía una línea a STM32. Siempre agrega '\n' si no existe.
        Retorna un diccionario con ok/error para responder al frontend.
        """
        global ultimo_error_serial

        if not line.endswith("\n"):
            line += "\n"

        if not self.enabled:
            log.info(f"[SIMULADO → STM32] {line.rstrip()}")
            self.last_ok_at = time.time()
            self.last_error = None
            ultimo_error_serial = None
            return {
                "ok": True,
                "simulado": True,
                "bytes": len(line.encode("utf-8")),
                "mensaje": "Serial deshabilitado; envío simulado.",
            }

        with self._lock:
            # Intento 1: conectar si hace falta
            if not self.is_connected():
                conn = self.connect()
                if not conn.get("ok"):
                    ultimo_error_serial = conn.get("error", "No se pudo conectar al puerto serial.")
                    return {"ok": False, "error": ultimo_error_serial}

            # Intento 2: escribir. Si falla, reconecta una vez y reintenta.
            for attempt in (1, 2):
                try:
                    raw = line.encode("utf-8")
                    self._ser.write(raw)
                    self._ser.flush()
                    self.last_ok_at = time.time()
                    self.last_error = None
                    ultimo_error_serial = None
                    log.info(f"[ZEDBOX → STM32] {line.rstrip()}")
                    return {"ok": True, "bytes": len(raw), "attempt": attempt}
                except Exception as exc:
                    self.last_error = str(exc)
                    ultimo_error_serial = self.last_error
                    log.error(f"Error enviando a STM32, intento {attempt}: {exc}")
                    self.close()
                    if attempt == 1:
                        self.connect()
                    else:
                        return {"ok": False, "error": self.last_error}

        return {"ok": False, "error": "Error serial no identificado."}

    def send_json(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        """Serializa un diccionario como JSON compacto y lo envía terminado en '\n'."""
        line = json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
        return self.send_line(line)


# ─────────────────────────────────────────────────────────────────────────────
# Utilidades de normalización
# ─────────────────────────────────────────────────────────────────────────────
def now_iso() -> str:
    return datetime.now().isoformat(timespec="milliseconds")


def to_int(value: Any, default: int = 0) -> int:
    try:
        if value is None or value == "":
            return default
        return int(float(value))
    except Exception:
        return default


def to_float(value: Any, default: float = 0.0) -> float:
    try:
        if value is None or value == "":
            return default
        return float(value)
    except Exception:
        return default


def velocidad_a_nivel(velocidad: Any) -> int:
    """
    Convierte velocidad textual a nivel numérico para firmware.
    Mantiene también el texto original en el payload.
    """
    if isinstance(velocidad, (int, float)):
        return int(velocidad)

    txt = str(velocidad or "").strip().lower()
    mapa = {
        "baja": 1,
        "lenta": 1,
        "lento": 1,
        "low": 1,
        "media": 2,
        "medio": 2,
        "normal": 2,
        "medium": 2,
        "alta": 3,
        "alto": 3,
        "rápida": 3,
        "rapida": 3,
        "rápido": 3,
        "rapido": 3,
        "high": 3,
    }
    return mapa.get(txt, 0)


def construir_payload_stm32(datos: Dict[str, Any]) -> Dict[str, Any]:
    """
    Envía a la STM32 exactamente el mismo JSON recibido desde la aplicación.
    No modifica campos, no agrega campos y no convierte tipos.
    """
    return dict(datos)

def imprimir_ejercicio_recibido(datos: Dict[str, Any], payload: Dict[str, Any]) -> None:
    print("\n" + "=" * 70)
    print(f"[{datetime.now().strftime('%H:%M:%S')}] ✅ Ejercicio recibido desde la aplicación")
    print(json.dumps(datos, indent=2, ensure_ascii=False))
    print("-" * 70)
    print("📤 Payload enviado a STM32:")
    print(json.dumps(payload, indent=2, ensure_ascii=False))
    print("=" * 70)


# ─────────────────────────────────────────────────────────────────────────────
# Rutas HTTP
# ─────────────────────────────────────────────────────────────────────────────
@app.route("/api/recibir", methods=["POST", "OPTIONS"])
def recibir_ejercicio():
    """
    Ruta usada por la aplicación gráfica.
    Recibe el ejercicio, lo normaliza y lo envía a STM32 por serial.
    """
    global ultimo_ejercicio, ultimo_payload_stm32, ultimo_envio_serial

    if request.method == "OPTIONS":
        response = jsonify({"status": "ok"})
        response.headers.add("Access-Control-Allow-Origin", "*")
        response.headers.add("Access-Control-Allow-Headers", "Content-Type")
        response.headers.add("Access-Control-Allow-Methods", "POST, OPTIONS")
        return response, 200

    if not request.is_json:
        return jsonify({"status": "error", "error": "Se esperaba JSON."}), 400

    datos = request.get_json(silent=True)
    if not isinstance(datos, dict):
        return jsonify({"status": "error", "error": "JSON inválido o vacío."}), 400

    ultimo_ejercicio = datos
    payload = construir_payload_stm32(datos)
    ultimo_payload_stm32 = payload
    imprimir_ejercicio_recibido(datos, payload)

    if stm32_link is None:
        resultado_serial = {"ok": False, "error": "Enlace serial no inicializado."}
    else:
        resultado_serial = stm32_link.send_json(payload)

    ultimo_envio_serial = {
        "at": now_iso(),
        "payload": payload,
        "resultado": resultado_serial,
    }

    ok = bool(resultado_serial.get("ok"))
    status_code = 200 if ok else 503
    return jsonify({
        "status": "ok" if ok else "error_serial",
        "mensaje": "Ejercicio recibido y enviado a STM32." if ok else "Ejercicio recibido, pero falló el envío serial a STM32.",
        "payload_stm32": payload,
        "serial": resultado_serial,
    }), status_code


@app.route("/api/estado", methods=["GET"])
def estado():
    """Devuelve estado del servidor y del enlace serial."""
    serial_status = stm32_link.status() if stm32_link else {"enabled": False, "connected": False}
    return jsonify({
        "status": "activo",
        "time": now_iso(),
        "serial": serial_status,
        "ultimo_ejercicio": ultimo_ejercicio,
        "ultimo_payload_stm32": ultimo_payload_stm32,
        "ultimo_envio_serial": ultimo_envio_serial,
        "ultimo_error_serial": ultimo_error_serial,
    }), 200


@app.route("/api/stm32/enviar", methods=["POST"])
def enviar_json_directo_stm32():
    """
    Envía un JSON directo a STM32.
    Útil para pruebas manuales sin pasar por la lógica de ejercicios.
    """
    if not request.is_json:
        return jsonify({"status": "error", "error": "Se esperaba JSON."}), 400

    payload = request.get_json(silent=True)
    if not isinstance(payload, dict):
        return jsonify({"status": "error", "error": "JSON inválido o vacío."}), 400

    resultado = stm32_link.send_json(payload) if stm32_link else {"ok": False, "error": "Enlace serial no inicializado."}
    return jsonify({"status": "ok" if resultado.get("ok") else "error_serial", "serial": resultado}), 200 if resultado.get("ok") else 503


@app.route("/api/stm32/raw", methods=["POST"])
def enviar_raw_stm32():
    """
    Envía texto crudo a STM32.
    Body esperado:
        {"raw":"LED_ON"}
    """
    if not request.is_json:
        return jsonify({"status": "error", "error": "Se esperaba JSON."}), 400

    body = request.get_json(silent=True) or {}
    raw = str(body.get("raw", "")).strip()
    if not raw:
        return jsonify({"status": "error", "error": "Campo 'raw' vacío."}), 400

    resultado = stm32_link.send_line(raw) if stm32_link else {"ok": False, "error": "Enlace serial no inicializado."}
    return jsonify({"status": "ok" if resultado.get("ok") else "error_serial", "serial": resultado}), 200 if resultado.get("ok") else 503


@app.route("/api/stm32/reconectar", methods=["POST"])
def reconectar_stm32():
    """Fuerza reconexión del puerto serial."""
    if stm32_link is None:
        return jsonify({"status": "error", "error": "Enlace serial no inicializado."}), 500

    resultado = stm32_link.reconnect()
    return jsonify({"status": "ok" if resultado.get("ok") else "error_serial", "serial": resultado}), 200 if resultado.get("ok") else 503


@app.route("/api/stop", methods=["POST"])
def detener_motores():
    """Comando rápido de parada para STM32."""
    payload = {"cmd": "stop", "ts": time.time()}
    resultado = stm32_link.send_json(payload) if stm32_link else {"ok": False, "error": "Enlace serial no inicializado."}
    return jsonify({
        "status": "ok" if resultado.get("ok") else "error_serial",
        "payload_stm32": payload,
        "serial": resultado,
    }), 200 if resultado.get("ok") else 503


# ─────────────────────────────────────────────────────────────────────────────
# Main
# ─────────────────────────────────────────────────────────────────────────────
def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Servidor ZED Box: App gráfica → STM32 por serial")
    parser.add_argument("--host", default="0.0.0.0", help="Host Flask")
    parser.add_argument("--flask-port", type=int, default=5000, help="Puerto HTTP Flask")
    parser.add_argument("--serial-port", default="/dev/ttyUSB0", help="Puerto serial de la STM32")
    parser.add_argument("--baud", type=int, default=115200, help="Baudrate serial")
    parser.add_argument("--timeout", type=float, default=0.2, help="Timeout de lectura serial")
    parser.add_argument("--write-timeout", type=float, default=0.5, help="Timeout de escritura serial")
    parser.add_argument("--no-serial", action="store_true", help="No abre puerto serial; solo simula envíos")
    parser.add_argument("--no-autoconnect", action="store_true", help="No abre serial al iniciar; conecta en el primer envío")
    parser.add_argument("--debug", action="store_true", help="Activa modo debug Flask sin reloader")
    return parser.parse_args()


def main() -> None:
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
    log.info(f"STM32 serial: {args.serial_port} @ {args.baud} | enabled={not args.no_serial}")

    # use_reloader=False evita que Flask abra dos veces el puerto serial en modo debug.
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
        log.info("Servidor detenido por usuario.")
        if stm32_link:
            stm32_link.close()
