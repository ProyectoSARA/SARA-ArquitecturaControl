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


if __name__ == "__main__":
    target_port = sys.argv[1] if len(sys.argv) > 1 else None
    run_telemetry_validator(port=target_port, baudrate=115200)
