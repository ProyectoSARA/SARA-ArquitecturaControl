#!/usr/bin/env python3

# SARA - CONTROL UNIFICADO DE MOTORES + TELEMETRIA DE SENSORES
# Integracion de control_motores_webFINAL2.py y serial_ws_sensores_v4_autoport.py

#!/usr/bin/env python3
import sys
import time
import json
import os
import glob
import struct
import asyncio
import threading
import serial
import numpy as np
import websockets

# =============================================================================
# CONTRATO DE INTERFAZ BINARIA
# Mantiene el receptor validado por el usuario y SOLO agrega WebSocket.
# =============================================================================
LITTLE_ENDIAN = chr(60)
SYNC_WORD_EXPECTED = 0xAA55

HEADER_PARSER = struct.Struct(LITTLE_ENDIAN + "H B B I")
IMU_PARSER    = struct.Struct(LITTLE_ENDIAN + "21f")
FSR_PARSER    = struct.Struct(LITTLE_ENDIAN + "12H B")

SIZE_HEADER = HEADER_PARSER.size
SIZE_IMU    = IMU_PARSER.size
SIZE_FSR    = FSR_PARSER.size

FLAG_IMU_ACTIVE = 0x01
FLAG_FSR_ACTIVE = 0x02

WS_HOST = "0.0.0.0"
WS_PORT = 8765

# Segun el codigo de prueba que SI funciono:
# indices 3,4,5 = Ax,Ay,Az e indice 6 = temperatura por cada bloque de 7.
GYRO_FIRST_IN_IMU_BLOCK = True


# =============================================================================
# WEBSOCKET EN HILO INDEPENDIENTE
# Se levanta ANTES de abrir el puerto serie para que no retrase ni purgue datos.
# =============================================================================
class WebSocketBridge:
    def __init__(self, host=WS_HOST, port=WS_PORT):
        self.host = host
        self.port = port
        self.loop = None
        self.clients = set()
        self.ready = threading.Event()

    async def handler(self, websocket, path=None):
        self.clients.add(websocket)
        print("\n[WS] Cliente conectado: {} | clientes={}".format(
            getattr(websocket, "remote_address", None), len(self.clients)
        ))
        try:
            await websocket.wait_closed()
        finally:
            self.clients.discard(websocket)
            print("\n[WS] Cliente desconectado | clientes={}".format(len(self.clients)))

    async def broadcast(self, text):
        if not self.clients:
            return
        dead = []
        for client in list(self.clients):
            try:
                await client.send(text)
            except Exception:
                dead.append(client)
        for client in dead:
            self.clients.discard(client)

    async def server_main(self):
        self.loop = asyncio.get_running_loop()
        async with websockets.serve(self.handler, self.host, self.port):
            print("[WS] Servidor activo en ws://{}:{}".format(self.host, self.port))
            self.ready.set()
            await asyncio.Future()

    def thread_main(self):
        try:
            asyncio.run(self.server_main())
        except Exception as err:
            print("\n[WS][FATAL] {}".format(err))
            self.ready.set()

    def start(self):
        threading.Thread(target=self.thread_main, daemon=True).start()
        self.ready.wait(timeout=3.0)

    def publish(self, obj):
        if self.loop is None:
            return
        text = json.dumps(sanitize_for_json(obj), separators=(",", ":"))
        asyncio.run_coroutine_threadsafe(self.broadcast(text), self.loop)


def sanitize_for_json(value):
    if isinstance(value, float):
        return value if np.isfinite(value) else None
    if isinstance(value, dict):
        return {k: sanitize_for_json(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [sanitize_for_json(v) for v in value]
    return value


def imu_block_to_dict(values):
    if GYRO_FIRST_IN_IMU_BLOCK:
        gx, gy, gz, ax, ay, az, temp = values
    else:
        ax, ay, az, gx, gy, gz, temp = values
    return {
        "ax": float(ax), "ay": float(ay), "az": float(az),
        "gx": float(gx), "gy": float(gy), "gz": float(gz),
        "temp": float(temp),
    }


# =============================================================================
# RECEPTOR SERIAL
# El nucleo de lectura/parsing conserva el flujo del codigo que SI funciono.
# =============================================================================

def detectar_puerto_stlink():
    """
    Busca primero el enlace estable creado por Linux para el STLINK-V3.
    Ejemplo:
      /dev/serial/by-id/usb-STMicroelectronics_STLINK-V3_...-if02
        -> ../../ttyACM0

    Si no lo encuentra, intenta detectar automáticamente cualquier /dev/ttyACM*.
    """
    patrones_stlink = [
        "/dev/serial/by-id/usb-STMicroelectronics_STLINK-V3_*-if02",
        "/dev/serial/by-id/*STLINK-V3*-if02",
        "/dev/serial/by-id/*STLink*-if02",
    ]

    for patron in patrones_stlink:
        candidatos = sorted(glob.glob(patron))
        for enlace in candidatos:
            if os.path.exists(enlace):
                puerto_real = os.path.realpath(enlace)
                print("[AUTO] STLINK-V3 detectado:")
                print("       enlace estable : {}".format(enlace))
                print("       puerto real    : {}".format(puerto_real))
                return enlace

    # Fallback: cualquier ttyACM disponible.
    candidatos_acm = sorted(glob.glob("/dev/ttyACM*"))
    if candidatos_acm:
        print("[AUTO][WARN] No se encontro STLINK-V3 por /dev/serial/by-id/.")
        print("[AUTO][WARN] Se usara automaticamente: {}".format(candidatos_acm[0]))
        return candidatos_acm[0]

    raise RuntimeError(
        "No se encontro ningun STLINK-V3 ni dispositivo /dev/ttyACM*. "
        "Verifica que la STM/STLINK este conectada."
    )


def run_telemetry_validator(port=None, baudrate=115200):
    if port is None:
        port = detectar_puerto_stlink()

    # IMPORTANTE: el WebSocket se levanta ANTES de abrir la STM.
    ws = WebSocketBridge()
    ws.start()

    print("=" * 80)
    print("[INIT] Apertura de enlace serial determinista: {} @ {} bps".format(port, baudrate))
    print("=" * 80)

    try:
        ser = serial.Serial(port, baudrate, timeout=0.5)
    except serial.SerialException as err:
        print("[FATAL] Imposible acceder al descriptor {}: {}".format(port, err))
        print("Accion correctiva: cierre Serial Monitor/otro proceso que use el puerto.")
        sys.exit(1)

    # EXACTAMENTE al abrir el puerto, como en el receptor validado.
    ser.reset_input_buffer()

    rx_buffer = bytearray()
    delta_t_history = []
    last_hw_timestamp = None
    packet_count = 0
    start_time = time.time()

    latest_state = {}

    # Diagnostico de flujo crudo. No altera el parser.
    raw_total = 0
    discarded_sync_bytes = 0
    last_diag_time = time.time()
    last_raw_total = 0

    print("[INFO] Buscando sincronizacion con palabra de estado 0xAA55...")
    print("[INFO] Diagnostico RX habilitado: cada 1 s se mostraran bytes crudos recibidos.")

    try:
        while True:
            # -----------------------------------------------------------------
            # 1. CAPTURA CRUDA - MISMO FLUJO QUE EL CODIGO FUNCIONAL
            # -----------------------------------------------------------------
            bytes_available = ser.in_waiting
            if bytes_available > 0:
                chunk = ser.read(bytes_available)
                raw_total += len(chunk)
                rx_buffer.extend(chunk)

            # Diagnostico independiente del parser.
            now = time.time()
            if now - last_diag_time >= 1.0:
                raw_last_sec = raw_total - last_raw_total
                preview = " ".join("{:02X}".format(b) for b in rx_buffer[:16])
                print(
                    "\n[RX] {} bytes/s | total={} | buffer={} | descartados_sync={} | inicio=[{}]".format(
                        raw_last_sec, raw_total, len(rx_buffer), discarded_sync_bytes, preview
                    )
                )
                last_raw_total = raw_total
                last_diag_time = now

            # -----------------------------------------------------------------
            # 2. PARSER - MISMA VENTANA DESLIZANTE DEL CODIGO FUNCIONAL
            # -----------------------------------------------------------------
            while len(rx_buffer) >= SIZE_HEADER:
                sync, flags, payload_len, hw_timestamp = HEADER_PARSER.unpack_from(rx_buffer, 0)

                if sync != SYNC_WORD_EXPECTED:
                    del rx_buffer[0:1]
                    discarded_sync_bytes += 1
                    continue

                total_expected_size = SIZE_HEADER + payload_len
                if len(rx_buffer) < total_expected_size:
                    break

                # Igual que el codigo funcional: copia/slice de payload y purga exacta.
                payload = memoryview(rx_buffer[SIZE_HEADER:total_expected_size])
                del rx_buffer[0:total_expected_size]

                packet_count += 1
                offset = 0

                if last_hw_timestamp is not None:
                    delta_ms = hw_timestamp - last_hw_timestamp
                    delta_t_history.append(delta_ms)
                    if len(delta_t_history) > 100:
                        delta_t_history.pop(0)
                last_hw_timestamp = hw_timestamp

                imu_data = None
                fsr_data = None
                stance_flag = None

                # -----------------------------------------------------------------
                # 3. DESERIALIZACION - MISMO BITMASK DEL CODIGO FUNCIONAL
                # -----------------------------------------------------------------
                try:
                    if flags & FLAG_IMU_ACTIVE:
                        imu_data = IMU_PARSER.unpack_from(payload, offset)
                        offset += SIZE_IMU

                        latest_state["imu1"] = imu_block_to_dict(imu_data[0:7])
                        latest_state["imu2"] = imu_block_to_dict(imu_data[7:14])
                        latest_state["imu3"] = imu_block_to_dict(imu_data[14:21])

                    if flags & FLAG_FSR_ACTIVE:
                        fsr_tuple = FSR_PARSER.unpack_from(payload, offset)
                        fsr_data = fsr_tuple[:12]
                        stance_flag = fsr_tuple[12]
                        offset += SIZE_FSR

                        latest_state["fsr"] = [int(v) for v in fsr_data]
                        latest_state["stance"] = int(stance_flag)
                except struct.error as err:
                    print("\n[PARSE ERROR] flags=0x{:02X} payload_len={} error={}".format(
                        flags, payload_len, err
                    ))
                    continue

                latest_state["timestamp"] = int(hw_timestamp)
                latest_state["flags"] = int(flags)
                latest_state["payload_length"] = int(payload_len)
                latest_state["packet_count"] = int(packet_count)

                # -----------------------------------------------------------------
                # 4. SOLO AQUI SE AGREGA LA PUBLICACION WEB
                # -----------------------------------------------------------------
                ws.publish(latest_state.copy())

                # -----------------------------------------------------------------
                # 5. MISMA SALIDA DIEZMADA DEL CODIGO FUNCIONAL
                # -----------------------------------------------------------------
                if packet_count % 20 == 0:
                    elapsed = time.time() - start_time
                    freq_real = packet_count / elapsed if elapsed > 0 else 0.0
                    mean_dt = np.mean(delta_t_history) if delta_t_history else 0.0
                    std_dt = np.std(delta_t_history) if delta_t_history else 0.0

                    msg = "\r[PKT #{:06d}] Freq: {:5.1f} Hz | dt: {:4.1f}+/-{:3.2f} ms | Flags: 0x{:02X} | ".format(
                        packet_count, freq_real, mean_dt, std_dt, flags
                    )

                    if imu_data:
                        msg += "Pelvis Acc: [{:+5.2f}, {:+5.2f}, {:+5.2f}] g | T: {:4.1f} C | ".format(
                            imu_data[3], imu_data[4], imu_data[5], imu_data[6]
                        )

                    if fsr_data:
                        msg += "FSR_0: {:05d} | Stance: {}".format(fsr_data[0], stance_flag)

                    print(msg, end="", flush=True)

            # Cede CPU sin bloquear adquisicion significativamente.
            time.sleep(0.0005)

    except KeyboardInterrupt:
        print("\n" + "=" * 80)
        print("[TERMINACION] Adquisicion finalizada por el usuario.")
        print("Total bytes crudos recibidos: {}".format(raw_total))
        print("Total paquetes procesados: {}".format(packet_count))
        print("Bytes descartados buscando sync: {}".format(discarded_sync_bytes))
        if delta_t_history:
            mean_dt = np.mean(delta_t_history)
            if mean_dt != 0:
                print("Frecuencia efectiva media: {:.2f} Hz".format(1000.0 / mean_dt))
            print("Jitter temporal (RMS): {:.4f} ms".format(np.std(delta_t_history)))
        print("=" * 80)
    finally:
        ser.close()


# =============================================================================
# CONTROL DE MOTORES / API HTTP
# =============================================================================

import math
import re
import threading
import time
from typing import Dict, Iterable, List

import serial
from flask import Flask, jsonify, request

# ==========================================================
# CONFIGURACION GENERAL
# ==========================================================
PORT = "/dev/ttyCH341USB0"
BAUD = 2_000_000
HOST = "0.0.0.0"
HTTP_PORT = 5000

# Parametros MIT que ya funcionaban en tu codigo original
KP = 12.0
KD = 0.8

P_MIN = -12.5
P_MAX = 12.5
V_MIN = -30.0
V_MAX = 30.0
KP_MIN = 0.0
KP_MAX = 500.0
KD_MIN = 0.0
KD_MAX = 5.0
T_MIN = -18.0
T_MAX = 18.0

ENTER = bytes([0xFF] * 7 + [0xFC])
EXIT = bytes([0xFF] * 7 + [0xFD])

# Frecuencia con la que se actualizan los objetivos durante una interpolacion.
CONTROL_HZ = 50.0

# Mapeo fisico indicado para SARA
MOTORES = {
    "cadera_lumbar_derecha": 1,
    "cadera_lumbar_izquierda": 2,
    "cadera_derecha": 3,
    "cadera_izquierda": 4,
    "rodilla_derecha": 5,
    "rodilla_izquierda": 6,
    "tobillo_derecho": 7,
    "tobillo_izquierdo": 8,
}

# Posicion que el software considera neutra al iniciar una rutina.
# Si tu cero mecanico no coincide con 0 grados, cambia estos offsets.
OFFSET_GRADOS = {motor_id: 0.0 for motor_id in range(1, 9)}

# ------------------------------------------------------------------
# CAMINATA
# ------------------------------------------------------------------
# Cada elemento representa una fase de la marcha.
# "angulos" debe contener LOS 8 motores para una caminata coordinada.
# Los valores son grados y "duracion" esta en segundos.
#
# NO se colocan angulos inventados aqui: debes reemplazar esta lista por
# la trayectoria de marcha que hayas definido/validado para tu robot.
#
# Ejemplo DE FORMATO (no es una trayectoria recomendada):
# SECUENCIA_CAMINATA = [
#     {"duracion": 0.40, "angulos": {1: 0, 2: 0, 3: 0, 4: 0, 5: 0, 6: 0, 7: 0, 8: 0}},
# ]
SECUENCIA_CAMINATA: List[dict] = []


# ==========================================================
# PROTOCOLO MIT
# ==========================================================
def constrain(x, a, b):
    return min(max(x, a), b)


def float_to_uint(x, xmin, xmax, bits):
    span = xmax - xmin
    x = constrain(x, xmin, xmax)
    return int((x - xmin) * ((1 << bits) - 1) / span)


def pack_cmd(pos, vel, kp, kd, tau):
    p = float_to_uint(pos, P_MIN, P_MAX, 16)
    v = float_to_uint(vel, V_MIN, V_MAX, 12)
    kp_i = float_to_uint(kp, KP_MIN, KP_MAX, 12)
    kd_i = float_to_uint(kd, KD_MIN, KD_MAX, 12)
    t = float_to_uint(tau, T_MIN, T_MAX, 12)

    return bytes([
        p >> 8,
        p & 0xFF,
        v >> 4,
        ((v & 0xF) << 4) | (kp_i >> 8),
        kp_i & 0xFF,
        kd_i >> 4,
        ((kd_i & 0xF) << 4) | (t >> 8),
        t & 0xFF,
    ])


# ==========================================================
# WAVESHARE
# ==========================================================
def checksum(frame):
    return sum(frame[2:]) & 0xFF


def configurar(ser):
    frame = [
        0xAA, 0x55,
        0x12,
        0x01,
        0x01,
        0, 0, 0, 0,
        0, 0, 0, 0,
        0,
        0,
        0, 0, 0, 0,
    ]
    frame.append(checksum(frame))
    ser.write(bytes(frame))
    ser.flush()
    time.sleep(0.5)


def enviar(ser, motor_id, data):
    if motor_id < 1 or motor_id > 8:
        raise ValueError(f"ID de motor invalido: {motor_id}")

    pkt = bytearray()
    pkt.append(0xAA)
    pkt.append(0xC8)
    pkt.append(motor_id & 0xFF)
    pkt.append(motor_id >> 8)
    pkt.extend(data)
    pkt.append(0x55)

    ser.write(pkt)
    ser.flush()


# ==========================================================
# CONTROL DE MOTORES
# ==========================================================
class ControlMotores:
    def __init__(self, port: str, baud: int):
        self.ser = serial.Serial(port, baud, timeout=0.01)
        self.serial_lock = threading.Lock()
        self.routine_lock = threading.Lock()
        self.estado_lock = threading.Lock()
        self.posicion_grados = {motor_id: 0.0 for motor_id in range(1, 9)}
        self.estado = {
            "ocupado": False,
            "rutina": None,
            "error": None,
            "fase": "En espera",
            "mensaje": "Robot listo para recibir una rutina",
            "repeticion_actual": 0,
            "repeticiones_total": 0,
            "porcentaje": 0,
            "lado": None,
            "motores": [],
            "angulo_objetivo": None,
            "historial": [],
        }

        configurar(self.ser)
        print(f"[OK] Waveshare configurado en {port} a {baud} baudios")

    def set_estado(self, **kwargs):
        with self.estado_lock:
            self.estado.update(kwargs)

    def get_estado(self):
        with self.estado_lock:
            return dict(self.estado)

    def progreso(self, porcentaje=None, fase=None, mensaje=None,
                 repeticion_actual=None, repeticiones_total=None,
                 lado=None, motores=None, angulo_objetivo=None):
        with self.estado_lock:
            if porcentaje is not None:
                self.estado["porcentaje"] = max(0, min(100, int(round(float(porcentaje)))))
            if fase is not None:
                self.estado["fase"] = str(fase)
            if mensaje is not None:
                mensaje = str(mensaje)
                self.estado["mensaje"] = mensaje
                historial = list(self.estado.get("historial", []))
                if not historial or historial[-1] != mensaje:
                    historial.append(mensaje)
                    self.estado["historial"] = historial[-40:]
            if repeticion_actual is not None:
                self.estado["repeticion_actual"] = int(repeticion_actual)
            if repeticiones_total is not None:
                self.estado["repeticiones_total"] = int(repeticiones_total)
            if lado is not None:
                self.estado["lado"] = lado
            if motores is not None:
                self.estado["motores"] = list(motores)
            if angulo_objetivo is not None:
                self.estado["angulo_objetivo"] = angulo_objetivo

    def enter(self, motor_id: int):
        with self.serial_lock:
            enviar(self.ser, motor_id, ENTER)
        time.sleep(0.02)

    def exit(self, motor_id: int):
        with self.serial_lock:
            enviar(self.ser, motor_id, EXIT)
        time.sleep(0.02)

    def enter_varios(self, ids: Iterable[int]):
        for motor_id in sorted(set(ids)):
            self.enter(motor_id)

    def exit_varios(self, ids: Iterable[int]):
        for motor_id in sorted(set(ids)):
            try:
                self.exit(motor_id)
            except Exception as exc:
                print(f"[WARN] No se pudo apagar motor {motor_id}: {exc}")

    def mandar_angulo(self, motor_id: int, angulo_grados: float):
        angulo_real = float(angulo_grados) + OFFSET_GRADOS[motor_id]
        rad = math.radians(angulo_real)

        if not P_MIN <= rad <= P_MAX:
            raise ValueError(
                f"Angulo fuera del rango MIT para motor {motor_id}: {angulo_real:.2f} grados"
            )

        cmd = pack_cmd(rad, 0.0, KP, KD, 0.0)
        with self.serial_lock:
            enviar(self.ser, motor_id, cmd)

        self.posicion_grados[motor_id] = float(angulo_grados)

    def mandar_objetivos(self, objetivos: Dict[int, float]):
        """
        Envia todos los objetivos de un ciclo uno detras de otro.
        En un bus serie/CAN no existe un envio literalmente simultaneo de ocho
        tramas; esta funcion los actualiza dentro del mismo ciclo de control.
        """
        for motor_id in sorted(objetivos):
            self.mandar_angulo(motor_id, objetivos[motor_id])

    def mover_interpolado(self, objetivos: Dict[int, float], velocidad_deg_s: float = 30.0,
                           duracion: float = None):
        if not objetivos:
            return

        velocidad_deg_s = abs(float(velocidad_deg_s))
        if velocidad_deg_s <= 0:
            velocidad_deg_s = 30.0

        inicial = {
            motor_id: self.posicion_grados.get(motor_id, 0.0)
            for motor_id in objetivos
        }

        if duracion is None:
            max_delta = max(
                abs(float(objetivos[motor_id]) - inicial[motor_id])
                for motor_id in objetivos
            )
            duracion = max_delta / velocidad_deg_s if max_delta > 0 else 0.0

        duracion = max(float(duracion), 0.02)
        pasos = max(1, int(duracion * CONTROL_HZ))
        periodo = duracion / pasos

        for paso in range(1, pasos + 1):
            alpha = paso / pasos
            frame_objetivos = {
                motor_id: inicial[motor_id] +
                (float(objetivos[motor_id]) - inicial[motor_id]) * alpha
                for motor_id in objetivos
            }
            self.mandar_objetivos(frame_objetivos)
            time.sleep(periodo)

    def rutina_un_motor(self, motor_id: int, angulo: float, repeticiones: int,
                        descanso: float, velocidad: float):
        usados = [motor_id]
        self.progreso(
            porcentaje=0,
            fase="Preparando rutina",
            mensaje=f"Activando motor ID {motor_id}",
            repeticion_actual=0,
            repeticiones_total=repeticiones,
            motores=usados,
            angulo_objetivo=angulo,
        )
        self.enter_varios(usados)
        try:
            for n in range(repeticiones):
                rep_actual = n + 1
                inicio = (n / repeticiones) * 100.0
                mitad = ((n + 0.5) / repeticiones) * 100.0
                fin = (rep_actual / repeticiones) * 100.0

                print(f"[RUTINA] Motor {motor_id}: repeticion {rep_actual}/{repeticiones}")
                self.progreso(
                    porcentaje=inicio,
                    fase="Ejecutando repetición",
                    mensaje=f"Motor ID {motor_id} hacia {angulo}°",
                    repeticion_actual=rep_actual,
                )
                self.mover_interpolado({motor_id: angulo}, velocidad)

                self.progreso(
                    porcentaje=mitad,
                    fase="Retorno",
                    mensaje=f"Motor ID {motor_id} regresando a 0°",
                    repeticion_actual=rep_actual,
                )
                self.mover_interpolado({motor_id: 0.0}, velocidad)

                self.progreso(
                    porcentaje=fin,
                    fase="Repetición completada",
                    mensaje=f"Repetición {rep_actual} de {repeticiones} completada",
                    repeticion_actual=rep_actual,
                )
                if descanso > 0 and n < repeticiones - 1:
                    self.progreso(
                        fase="Descanso",
                        mensaje=f"Descanso de {descanso:g} s antes de la siguiente repetición",
                    )
                    time.sleep(descanso)
        finally:
            self.exit_varios(usados)
            self.progreso(
                porcentaje=100,
                fase="Finalizada",
                mensaje="Rutina completada correctamente",
                repeticion_actual=repeticiones,
            )

    def rutina_ejercicio1_tobillo(self, motor_tobillo: int, motor_cadera: int,
                                   motor_rodilla: int, angulo_tobillo: float,
                                   angulo_cadera: float, angulo_rodilla: float,
                                   repeticiones: int, descanso: float, velocidad: float):
        """Ejercicio 1 de tobillo con preposicionamiento de cadera y rodilla."""
        usados = [motor_cadera, motor_rodilla, motor_tobillo]

        self.progreso(
            porcentaje=0,
            fase="Preparando rutina",
            mensaje="Activando cadera, rodilla y tobillo",
            repeticion_actual=0,
            repeticiones_total=repeticiones,
            motores=usados,
            angulo_objetivo=angulo_tobillo,
        )
        self.enter_varios(usados)
        try:
            print("[PREPOSICION] Ejercicio 1 de tobillo")
            print(f"  Cadera ID {motor_cadera} -> {angulo_cadera} grados")
            print(f"  Rodilla ID {motor_rodilla} -> {angulo_rodilla} grados")

            self.progreso(
                porcentaje=3,
                fase="Preposición",
                mensaje=(f"Posicionando cadera ID {motor_cadera} a {angulo_cadera}° "
                         f"y rodilla ID {motor_rodilla} a {angulo_rodilla}°"),
            )
            self.mover_interpolado(
                {motor_cadera: angulo_cadera, motor_rodilla: angulo_rodilla},
                velocidad,
            )

            print("[OK] Cadera y rodilla en posicion. Iniciando repeticiones del tobillo.")
            self.progreso(
                porcentaje=10,
                fase="Preposición completada",
                mensaje="Cadera y rodilla fijas. Iniciando movimiento del tobillo",
            )

            for n in range(repeticiones):
                rep_actual = n + 1
                base = 10.0 + (n / repeticiones) * 80.0
                mitad = 10.0 + ((n + 0.5) / repeticiones) * 80.0
                fin = 10.0 + (rep_actual / repeticiones) * 80.0

                print(f"[RUTINA] Tobillo ID {motor_tobillo}: repeticion {rep_actual}/{repeticiones}")
                print(f"  Tobillo -> {angulo_tobillo} grados")

                self.progreso(
                    porcentaje=base,
                    fase="Ejecutando repetición",
                    mensaje=f"Tobillo ID {motor_tobillo} hacia {angulo_tobillo}°",
                    repeticion_actual=rep_actual,
                )
                self.mover_interpolado({motor_tobillo: angulo_tobillo}, velocidad)

                self.progreso(
                    porcentaje=mitad,
                    fase="Retorno del tobillo",
                    mensaje=f"Tobillo ID {motor_tobillo} regresando a 0°",
                    repeticion_actual=rep_actual,
                )
                self.mover_interpolado({motor_tobillo: 0.0}, velocidad)

                self.progreso(
                    porcentaje=fin,
                    fase="Repetición completada",
                    mensaje=f"Repetición {rep_actual} de {repeticiones} completada",
                    repeticion_actual=rep_actual,
                )

                if descanso > 0 and n < repeticiones - 1:
                    self.progreso(
                        fase="Descanso",
                        mensaje=f"Descanso de {descanso:g} s antes de la siguiente repetición",
                    )
                    time.sleep(descanso)

        finally:
            try:
                print("[FIN] Regresando cadera, rodilla y tobillo a 0 grados...")
                self.progreso(
                    porcentaje=92,
                    fase="Finalizando",
                    mensaje="Regresando cadera, rodilla y tobillo a 0°",
                )
                self.mover_interpolado(
                    {motor_cadera: 0.0, motor_rodilla: 0.0, motor_tobillo: 0.0},
                    velocidad,
                )
                self.progreso(
                    porcentaje=100,
                    fase="Finalizada",
                    mensaje="Rutina de tobillo completada correctamente",
                    repeticion_actual=repeticiones,
                )
            finally:
                self.exit_varios(usados)

    def rutina_ejercicio4_rodilla(self, motor_rodilla: int, motor_cadera: int,
                                  angulo_rodilla: float, angulo_cadera: float,
                                  repeticiones: int, descanso: float, velocidad: float):
        """Ejercicio 4 de rodilla con preposicionamiento de cadera."""
        usados = [motor_cadera, motor_rodilla]
        self.progreso(
            porcentaje=0,
            fase="Preparando rutina",
            mensaje="Activando cadera y rodilla",
            repeticion_actual=0,
            repeticiones_total=repeticiones,
            motores=usados,
            angulo_objetivo=angulo_rodilla,
        )
        self.enter_varios(usados)
        try:
            print("[PREPOSICION] Ejercicio 4 de rodilla")
            print(f"  Cadera ID {motor_cadera} -> {angulo_cadera} grados")
            self.progreso(
                porcentaje=5,
                fase="Preposición",
                mensaje=f"Posicionando cadera ID {motor_cadera} a {angulo_cadera}°",
            )
            self.mover_interpolado({motor_cadera: angulo_cadera}, velocidad)

            print("[OK] Cadera en posicion. Iniciando repeticiones de la rodilla.")
            self.progreso(
                porcentaje=10,
                fase="Preposición completada",
                mensaje="Cadera fija. Iniciando repeticiones de la rodilla",
            )

            for n in range(repeticiones):
                rep_actual = n + 1
                base = 10.0 + (n / repeticiones) * 80.0
                mitad = 10.0 + ((n + 0.5) / repeticiones) * 80.0
                fin = 10.0 + (rep_actual / repeticiones) * 80.0

                print(f"[RUTINA] Rodilla ID {motor_rodilla}: repeticion {rep_actual}/{repeticiones}")
                print(f"  Rodilla -> {angulo_rodilla} grados")
                self.progreso(
                    porcentaje=base,
                    fase="Ejecutando repetición",
                    mensaje=f"Rodilla ID {motor_rodilla} hacia {angulo_rodilla}°",
                    repeticion_actual=rep_actual,
                )
                self.mover_interpolado({motor_rodilla: angulo_rodilla}, velocidad)

                self.progreso(
                    porcentaje=mitad,
                    fase="Retorno de rodilla",
                    mensaje=f"Rodilla ID {motor_rodilla} regresando a 0°",
                    repeticion_actual=rep_actual,
                )
                self.mover_interpolado({motor_rodilla: 0.0}, velocidad)

                self.progreso(
                    porcentaje=fin,
                    fase="Repetición completada",
                    mensaje=f"Repetición {rep_actual} de {repeticiones} completada",
                    repeticion_actual=rep_actual,
                )
                if descanso > 0 and n < repeticiones - 1:
                    self.progreso(
                        fase="Descanso",
                        mensaje=f"Descanso de {descanso:g} s antes de la siguiente repetición",
                    )
                    time.sleep(descanso)
        finally:
            try:
                print("[FIN] Regresando cadera y rodilla a 0 grados...")
                self.progreso(
                    porcentaje=92,
                    fase="Finalizando",
                    mensaje="Regresando cadera y rodilla a 0°",
                )
                self.mover_interpolado({motor_cadera: 0.0, motor_rodilla: 0.0}, velocidad)
                self.progreso(
                    porcentaje=100,
                    fase="Finalizada",
                    mensaje="Rutina de rodilla completada correctamente",
                    repeticion_actual=repeticiones,
                )
            finally:
                self.exit_varios(usados)

    def rutina_ejercicio7_cadera(self, motor_cadera: int, motor_rodilla: int,
                                 angulo_cadera: float, repeticiones: int,
                                 descanso: float, velocidad: float):
        if motor_rodilla == 5:
            angulo_rodilla = -100.0
        elif motor_rodilla == 6:
            angulo_rodilla = 100.0
        else:
            raise ValueError(f"Motor de rodilla no valido para ejercicio 7: {motor_rodilla}")

        usados = [motor_cadera, motor_rodilla]
        self.progreso(
            porcentaje=0,
            fase="Preparando rutina",
            mensaje="Activando cadera y rodilla",
            repeticion_actual=0,
            repeticiones_total=repeticiones,
            motores=usados,
            angulo_objetivo=angulo_cadera,
        )
        self.enter_varios(usados)
        try:
            for n in range(repeticiones):
                rep_actual = n + 1
                inicio = (n / repeticiones) * 100.0
                mitad = ((n + 0.5) / repeticiones) * 100.0
                fin = (rep_actual / repeticiones) * 100.0
                print(f"[RUTINA] Ejercicio 6 cadera: repeticion {rep_actual}/{repeticiones}")
                print(f"  Cadera ID {motor_cadera} -> {angulo_cadera} grados")
                print(f"  Rodilla ID {motor_rodilla} -> {angulo_rodilla} grados")

                self.progreso(
                    porcentaje=inicio,
                    fase="Ejecutando repetición",
                    mensaje=(f"Cadera ID {motor_cadera} a {angulo_cadera}° y "
                             f"rodilla ID {motor_rodilla} a {angulo_rodilla}°"),
                    repeticion_actual=rep_actual,
                )
                self.mover_interpolado(
                    {motor_cadera: angulo_cadera, motor_rodilla: angulo_rodilla},
                    velocidad,
                )
                self.progreso(
                    porcentaje=mitad,
                    fase="Retorno",
                    mensaje="Cadera y rodilla regresando a 0°",
                    repeticion_actual=rep_actual,
                )
                self.mover_interpolado({motor_cadera: 0.0, motor_rodilla: 0.0}, velocidad)
                self.progreso(
                    porcentaje=fin,
                    fase="Repetición completada",
                    mensaje=f"Repetición {rep_actual} de {repeticiones} completada",
                    repeticion_actual=rep_actual,
                )
                if descanso > 0 and n < repeticiones - 1:
                    self.progreso(fase="Descanso", mensaje=f"Descanso de {descanso:g} s")
                    time.sleep(descanso)
        finally:
            self.exit_varios(usados)
            self.progreso(
                porcentaje=100,
                fase="Finalizada",
                mensaje="Rutina de cadera completada correctamente",
                repeticion_actual=repeticiones,
            )

    def rutina_dos_tobillos(self, angulo_flexion: float, angulo_dorsiflexion: float,
                             repeticiones: int, descanso: float, velocidad: float):
        usados = [7, 8]
        self.progreso(
            porcentaje=0,
            fase="Preparando rutina",
            mensaje="Activando ambos tobillos",
            repeticion_actual=0,
            repeticiones_total=repeticiones,
            motores=usados,
        )
        self.enter_varios(usados)
        try:
            for n in range(repeticiones):
                rep_actual = n + 1
                base = (n / repeticiones) * 100.0
                p1 = ((n + 1/3) / repeticiones) * 100.0
                p2 = ((n + 2/3) / repeticiones) * 100.0
                fin = (rep_actual / repeticiones) * 100.0
                print(f"[RUTINA] Punta-talon: repeticion {rep_actual}/{repeticiones}")

                self.progreso(
                    porcentaje=base,
                    fase="Flexión",
                    mensaje=f"Ambos tobillos hacia {angulo_flexion}°",
                    repeticion_actual=rep_actual,
                )
                self.mover_interpolado({7: angulo_flexion, 8: angulo_flexion}, velocidad)
                self.progreso(
                    porcentaje=p1,
                    fase="Dorsiflexión",
                    mensaje=f"Ambos tobillos hacia {angulo_dorsiflexion}°",
                )
                self.mover_interpolado({7: angulo_dorsiflexion, 8: angulo_dorsiflexion}, velocidad)
                self.progreso(
                    porcentaje=p2,
                    fase="Retorno",
                    mensaje="Ambos tobillos regresando a 0°",
                )
                self.mover_interpolado({7: 0.0, 8: 0.0}, velocidad)
                self.progreso(
                    porcentaje=fin,
                    fase="Repetición completada",
                    mensaje=f"Repetición {rep_actual} de {repeticiones} completada",
                )
                if descanso > 0 and n < repeticiones - 1:
                    self.progreso(fase="Descanso", mensaje=f"Descanso de {descanso:g} s")
                    time.sleep(descanso)
        finally:
            self.exit_varios(usados)
            self.progreso(
                porcentaje=100,
                fase="Finalizada",
                mensaje="Rutina punta-talón completada correctamente",
                repeticion_actual=repeticiones,
            )

    def rutina_caminata(self, repeticiones: int, descanso: float,
                        secuencia: List[dict] = None):
        secuencia = secuencia if secuencia is not None else SECUENCIA_CAMINATA
        if not secuencia:
            raise ValueError(
                "SECUENCIA_CAMINATA esta vacia. Debes cargar la trayectoria validada de los 8 motores."
            )

        usados = list(range(1, 9))
        for indice, fase in enumerate(secuencia, start=1):
            angulos = normalizar_angulos_fase(fase.get("angulos", {}))
            faltantes = sorted(set(usados) - set(angulos.keys()))
            if faltantes:
                raise ValueError(f"Fase {indice} de caminata incompleta. Faltan motores: {faltantes}")

        self.progreso(
            porcentaje=0,
            fase="Preparando caminata",
            mensaje="Activando los 8 motores",
            repeticion_actual=0,
            repeticiones_total=repeticiones,
            motores=usados,
        )
        self.enter_varios(usados)
        total_fases = len(secuencia)
        try:
            for rep in range(repeticiones):
                rep_actual = rep + 1
                print(f"[RUTINA] Caminata: ciclo {rep_actual}/{repeticiones}")
                for idx, fase in enumerate(secuencia, start=1):
                    progreso_fases = rep * total_fases + idx - 1
                    total = repeticiones * total_fases
                    pct = (progreso_fases / total) * 95.0
                    self.progreso(
                        porcentaje=pct,
                        fase=f"Marcha - fase {idx}/{total_fases}",
                        mensaje=f"Ciclo {rep_actual}/{repeticiones}, fase {idx}/{total_fases}",
                        repeticion_actual=rep_actual,
                    )
                    angulos = normalizar_angulos_fase(fase["angulos"])
                    duracion = float(fase.get("duracion", 0.4))
                    self.mover_interpolado(angulos, duracion=duracion)

                if descanso > 0 and rep < repeticiones - 1:
                    self.progreso(fase="Descanso", mensaje=f"Descanso de {descanso:g} s")
                    time.sleep(descanso)
        finally:
            try:
                self.progreso(
                    porcentaje=96,
                    fase="Finalizando",
                    mensaje="Regresando los 8 motores a 0°",
                )
                self.mover_interpolado({i: 0.0 for i in usados}, velocidad_deg_s=20.0)
                self.progreso(
                    porcentaje=100,
                    fase="Finalizada",
                    mensaje="Caminata completada correctamente",
                    repeticion_actual=repeticiones,
                )
            finally:
                self.exit_varios(usados)

    def close(self):
        try:
            self.exit_varios(range(1, 9))
        finally:
            self.ser.close()


# ==========================================================
# UTILIDADES DE LA API
# ==========================================================
def numero_ejercicio(texto) -> int:
    match = re.search(r"(\d+)", str(texto or ""))
    if not match:
        raise ValueError("No se pudo obtener el numero de ejercicio")
    return int(match.group(1))


def normalizar_texto(valor) -> str:
    return str(valor or "").strip().lower()


def normalizar_lado(valor) -> str:
    lado = normalizar_texto(valor)
    if lado in {"derecho", "derecha", "right", "d"}:
        return "derecha"
    if lado in {"izquierdo", "izquierda", "left", "i"}:
        return "izquierda"
    raise ValueError(f"Lado no reconocido: {valor}")


def motor_por_articulacion(articulacion: str, lado: str) -> int:
    articulacion = normalizar_texto(articulacion)
    lado = normalizar_lado(lado)

    mapa = {
        ("tobillo", "derecha"): 7,
        ("tobillo", "izquierda"): 8,
        ("rodilla", "derecha"): 5,
        ("rodilla", "izquierda"): 6,
        ("cadera", "derecha"): 3,
        ("cadera", "izquierda"): 4,
    }

    try:
        return mapa[(articulacion, lado)]
    except KeyError as exc:
        raise ValueError(
            f"No existe mapeo para articulacion={articulacion}, lado={lado}"
        ) from exc


def normalizar_angulos_fase(angulos) -> Dict[int, float]:
    normalizados = {}
    for clave, valor in dict(angulos).items():
        motor_id = int(clave)
        if motor_id < 1 or motor_id > 8:
            raise ValueError(f"ID invalido en secuencia: {motor_id}")
        normalizados[motor_id] = float(valor)
    return normalizados


def detectar_articulacion(data: dict) -> str:
    # Forma nueva y recomendada desde el HTML.
    if data.get("articulacion"):
        return normalizar_texto(data["articulacion"])

    # Compatibilidad con los HTML que ya mandan el nombre del selector.
    if "rodilla" in data:
        return "rodilla"
    if "cadera" in data:
        return "cadera"
    if "tobillo" in data:
        return "tobillo"

    raise ValueError(
        "Falta 'articulacion'. Envia tobillo, rodilla o cadera desde la pagina web."
    )


def obtener_lado(data: dict, articulacion: str):
    return (
        data.get("lado")
        or data.get(articulacion)
        or data.get("rodilla")
        or data.get("tobillo")
        or data.get("cadera")
    )


# ==========================================================
# FLASK / INTERFAZ WEB
# ==========================================================
app = Flask(__name__)
control = ControlMotores(PORT, BAUD)


@app.after_request
def agregar_cors(response):
    # Util para trabajar con la pagina web desde otro origen durante pruebas.
    response.headers["Access-Control-Allow-Origin"] = "*"
    response.headers["Access-Control-Allow-Headers"] = "Content-Type"
    response.headers["Access-Control-Allow-Methods"] = "GET, POST, OPTIONS"
    return response


@app.route("/api/recibir", methods=["OPTIONS"])
def preflight():
    return ("", 204)


@app.route("/api/estado", methods=["GET"])
def api_estado():
    estado = control.get_estado()
    return jsonify({
        "ok": True,
        "api_estado_version": 2,
        **estado,
        "posiciones_grados": dict(control.posicion_grados),
    })


def ejecutar_peticion(data: dict):
    articulacion = detectar_articulacion(data)
    ejercicio = numero_ejercicio(data.get("ejercicio"))
    repeticiones = max(1, int(float(data.get("repeticiones", 1))))
    descanso = max(0.0, float(data.get("descanso", 0)))
    velocidad = abs(float(data.get("velocidad", 30))) or 30.0

    print("\n========== NUEVA RUTINA ==========")
    print("Articulacion:", articulacion)
    print("Ejercicio:", ejercicio)
    print("Repeticiones:", repeticiones)
    print("Descanso:", descanso)
    print("Velocidad:", velocidad)
    print("Modo:", data.get("modo"))

    # ------------------------------------------------------
    # CAMINATA CON LOS 8 MOTORES
    # En tu pagina de cadera, el ejercicio 5 es "Caminata con apoyo".
    # ------------------------------------------------------
    if articulacion == "cadera" and ejercicio == 5:
        secuencia_web = data.get("secuencia")
        control.rutina_caminata(
            repeticiones=repeticiones,
            descanso=descanso,
            secuencia=secuencia_web,
        )
        return

    # ------------------------------------------------------
    # TOBILLO: EJERCICIO 1
    # Antes de las repeticiones del tobillo se fija cadera + rodilla
    # del mismo lado. El terapeuta configura solo el movimiento del tobillo.
    #
    # Derecho:   cadera ID 3 -> +220 grados, rodilla ID 5 -> -100 grados
    # Izquierdo: cadera ID 4 -> -200 grados, rodilla ID 6 -> +100 grados
    # ------------------------------------------------------
    if articulacion == "tobillo" and ejercicio == 1:
        lado = normalizar_lado(obtener_lado(data, articulacion))
        angulo_tobillo = float(data["angulo"])

        if lado == "derecha":
            motor_cadera = 3
            motor_rodilla = 5
            motor_tobillo = 7
            angulo_cadera = 220.0
            angulo_rodilla = -100.0
        else:
            motor_cadera = 4
            motor_rodilla = 6
            motor_tobillo = 8
            angulo_cadera = -200.0
            angulo_rodilla = 100.0

        print("Ejercicio especial 1 de tobillo")
        print("Lado:", lado)
        print(f"Cadera ID {motor_cadera}: {angulo_cadera} grados")
        print(f"Rodilla ID {motor_rodilla}: {angulo_rodilla} grados")
        print(f"Tobillo ID {motor_tobillo}: {angulo_tobillo} grados")

        control.rutina_ejercicio1_tobillo(
            motor_tobillo=motor_tobillo,
            motor_cadera=motor_cadera,
            motor_rodilla=motor_rodilla,
            angulo_tobillo=angulo_tobillo,
            angulo_cadera=angulo_cadera,
            angulo_rodilla=angulo_rodilla,
            repeticiones=repeticiones,
            descanso=descanso,
            velocidad=velocidad,
        )
        return

    # ------------------------------------------------------
    # TOBILLO: ejercicio 3 = Punta-talon, usa los dos tobillos.
    # Se usan exactamente los dos angulos que envia la pagina.
    # ------------------------------------------------------
    if articulacion == "tobillo" and ejercicio == 3:
        angulo_flexion = float(data["angulo_flexion"])
        angulo_dorsiflexion = float(data["angulo_dorsiflexion"])
        control.rutina_dos_tobillos(
            angulo_flexion=angulo_flexion,
            angulo_dorsiflexion=angulo_dorsiflexion,
            repeticiones=repeticiones,
            descanso=descanso,
            velocidad=velocidad,
        )
        return


    # ------------------------------------------------------
    # RODILLA: EJERCICIO 4
    # Antes de las repeticiones de la rodilla se fija la cadera
    # del mismo lado. El terapeuta configura solo el movimiento
    # de la rodilla.
    #
    # Derecha:   cadera ID 3 -> +220 grados, rodilla ID 5
    # Izquierda: cadera ID 4 -> -220 grados, rodilla ID 6
    # ------------------------------------------------------
    if articulacion == "rodilla" and ejercicio == 4:
        lado = normalizar_lado(obtener_lado(data, articulacion))
        angulo_rodilla = float(data["angulo"])

        if lado == "derecha":
            motor_cadera = 3
            motor_rodilla = 5
            angulo_cadera = 220.0
        else:
            motor_cadera = 4
            motor_rodilla = 6
            angulo_cadera = -220.0

        print("Ejercicio especial 4 de rodilla")
        print("Lado:", lado)
        print(f"Cadera ID {motor_cadera}: {angulo_cadera} grados")
        print(f"Rodilla ID {motor_rodilla}: {angulo_rodilla} grados")

        control.rutina_ejercicio4_rodilla(
            motor_rodilla=motor_rodilla,
            motor_cadera=motor_cadera,
            angulo_rodilla=angulo_rodilla,
            angulo_cadera=angulo_cadera,
            repeticiones=repeticiones,
            descanso=descanso,
            velocidad=velocidad,
        )
        return

    # ------------------------------------------------------
    # CADERA: EJERCICIO 6
    # El terapeuta configura solamente el angulo de la cadera.
    # La rodilla del mismo lado usa un angulo fijo segun el lado.
    #
    # Derecha:   cadera ID 3 + rodilla ID 5 -> -100 grados
    # Izquierda: cadera ID 4 + rodilla ID 6 -> +100 grados
    # ------------------------------------------------------
    if articulacion == "cadera" and ejercicio == 7:
        lado = normalizar_lado(obtener_lado(data, articulacion))
        angulo_cadera = float(data["angulo"])

        if lado == "derecha":
            motor_cadera = 3
            motor_rodilla = 5
        else:
            motor_cadera = 4
            motor_rodilla = 6

        print("Ejercicio especial 7")
        print("Lado:", lado)
        print(f"Cadera ID {motor_cadera}: {angulo_cadera} grados")
        angulo_rodilla = -100.0 if lado == "derecha" else 100.0
        print(f"Rodilla ID {motor_rodilla}: {angulo_rodilla} grados")

        control.rutina_ejercicio7_cadera(
            motor_cadera=motor_cadera,
            motor_rodilla=motor_rodilla,
            angulo_cadera=angulo_cadera,
            repeticiones=repeticiones,
            descanso=descanso,
            velocidad=velocidad,
        )
        return

    # ------------------------------------------------------
    # RESTO DE EJERCICIOS: un motor segun articulacion + lado
    # ------------------------------------------------------
    lado = obtener_lado(data, articulacion)
    motor_id = motor_por_articulacion(articulacion, lado)
    angulo = float(data["angulo"])

    print(f"Motor seleccionado: {motor_id}")
    print(f"Angulo objetivo: {angulo} grados")

    control.rutina_un_motor(
        motor_id=motor_id,
        angulo=angulo,
        repeticiones=repeticiones,
        descanso=descanso,
        velocidad=velocidad,
    )


@app.route("/api/recibir", methods=["POST"])
def api_recibir():
    data = request.get_json(silent=True)
    if not isinstance(data, dict):
        return jsonify({"ok": False, "error": "JSON invalido"}), 400

    # No se permite arrancar otra rutina mientras una anterior sigue activa.
    if control.routine_lock.locked() or control.get_estado().get("ocupado"):
        return jsonify({
            "ok": False,
            "error": "El robot esta ejecutando otra rutina",
        }), 409

    # Validacion basica antes de devolver OK al navegador.
    try:
        articulacion = detectar_articulacion(data)
        ejercicio = numero_ejercicio(data.get("ejercicio"))

        if articulacion == "cadera" and ejercicio == 5:
            secuencia = data.get("secuencia", SECUENCIA_CAMINATA)
            if not secuencia:
                return jsonify({
                    "ok": False,
                    "error": (
                        "La caminata requiere SECUENCIA_CAMINATA o el campo "
                        "'secuencia' con los angulos de los 8 motores."
                    ),
                }), 400
        elif articulacion == "tobillo" and ejercicio == 3:
            float(data["angulo_flexion"])
            float(data["angulo_dorsiflexion"])
        else:
            motor_por_articulacion(
                articulacion,
                obtener_lado(data, articulacion),
            )
            float(data["angulo"])

        int(float(data.get("repeticiones", 1)))
        float(data.get("descanso", 0))
        float(data.get("velocidad", 30))

    except (ValueError, TypeError, KeyError) as exc:
        return jsonify({"ok": False, "error": str(exc)}), 400

    # Marcar inmediatamente como ocupada para evitar que una segunda petición
    # entre en el pequeño intervalo antes de que arranque el hilo de trabajo.
    control.set_estado(
        ocupado=True,
        rutina={"articulacion": articulacion, "ejercicio": ejercicio},
        error=None,
        fase="En cola",
        mensaje="Rutina recibida. Iniciando...",
        repeticion_actual=0,
        repeticiones_total=max(1, int(float(data.get("repeticiones", 1)))),
        porcentaje=0,
        historial=["Rutina recibida. Iniciando..."],
        motores=[],
        angulo_objetivo=None,
        lado=None,
    )

    def worker():
        with control.routine_lock:
            control.set_estado(
                ocupado=True,
                rutina={
                    "articulacion": articulacion,
                    "ejercicio": ejercicio,
                },
                error=None,
                fase="Iniciando",
                mensaje="Rutina recibida. Preparando motores...",
                repeticion_actual=0,
                repeticiones_total=max(1, int(float(data.get("repeticiones", 1)))),
                porcentaje=0,
                historial=["Rutina recibida. Preparando motores..."],
                motores=[],
                angulo_objetivo=None,
                lado=None,
            )
            try:
                ejecutar_peticion(data)
            except Exception as exc:
                print(f"[ERROR] {exc}")
                control.set_estado(
                    error=str(exc),
                    fase="Error",
                    mensaje=str(exc),
                )
            finally:
                control.set_estado(ocupado=False)

    threading.Thread(target=worker, daemon=True).start()

    # Respuesta inmediata: el HTML no tiene que esperar a que terminen todas
    # las repeticiones para saber que el robot recibio la rutina.
    return jsonify({
        "ok": True,
        "mensaje": "Rutina recibida e iniciada",
        "articulacion": articulacion,
        "ejercicio": ejercicio,
    }), 202


if __name__ == "__main__":
    # Sensores y motores corren dentro del MISMO proceso, pero cada hardware
    # conserva su propio puerto serie y su propia velocidad.
    sensor_port = sys.argv[1] if len(sys.argv) > 1 else None
    sensor_thread = threading.Thread(
        target=run_telemetry_validator,
        kwargs={"port": sensor_port, "baudrate": 115200},
        daemon=True,
        name="SARA-Sensores",
    )
    sensor_thread.start()

    try:
        print("[SARA] Sistema unificado iniciado")
        print(f"[MOTORES] API HTTP: http://{HOST}:{HTTP_PORT}")
        print(f"[SENSORES] WebSocket: ws://{WS_HOST}:{WS_PORT}")
        print("[SENSORES] Puerto STLINK: autodeteccion" if sensor_port is None
              else f"[SENSORES] Puerto solicitado: {sensor_port}")
        app.run(host=HOST, port=HTTP_PORT, debug=False, threaded=True)
    finally:
        control.close()
