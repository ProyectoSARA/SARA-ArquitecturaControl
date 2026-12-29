#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
sara_terminal_receiver.py
Receptor serial de telemetría STM32H755ZI (117 bytes) para terminal.
Compatible con Windows (laptop) y Linux (ZED Box / Ubuntu).

Uso:
    python sara_terminal_receiver.py
    python sara_terminal_receiver.py --port COM4 --baud 115200
    python sara_terminal_receiver.py --port /dev/ttyACM0 --baud 115200
"""

import argparse
import struct
import sys
import time
import serial
import serial.tools.list_ports

# =============================================================================
# CONTRATO BINARIO (coincide con telemetry.c tras corregir payload_length = -8)
# =============================================================================
SYNC_WORD_EXPECTED = 0xAA55
HEADER_STRUCT = struct.Struct("<HBBI")      # sync(2), flags(1), len(1), dwt(4) = 8 B
KINEMATICS_STRUCT = struct.Struct("<21f")   # 3 bloques de 7 floats = 84 B
FSR_STRUCT = struct.Struct("<12HB")         # 12 uint16 + stance_flag uint8 = 25 B

SIZE_HEADER = HEADER_STRUCT.size            # 8
SIZE_KIN = KINEMATICS_STRUCT.size           # 84
SIZE_FSR = FSR_STRUCT.size                  # 25
EXPECTED_PAYLOAD_LEN = SIZE_KIN + SIZE_FSR  # 109

FLAG_IMU_ACTIVE = 0x01
FLAG_FSR_ACTIVE = 0x02

ERROR_SENTINEL = -99.0


def detect_stlink_port() -> str:
    """Detecta automáticamente el puerto serial del ST-Link en Windows o Linux."""
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        raise RuntimeError(
            "No se detectó ningún puerto serial. Verifica el cable USB del ST-Link."
        )

    # Prioriza STLink / STMicroelectronics / VCP
    keywords = ("stlink", "st-link", "stmicroelectronics", "virtual com")
    for p in ports:
        desc = f"{p.description} {p.manufacturer or ''} {p.hwid}".lower()
        if any(k in desc for k in keywords):
            print(f"[AUTO] ST-Link detectado: {p.device} ({p.description})")
            return p.device

    # Fallback: primer puerto disponible (muestra la lista para referencia)
    print("[AUTO][WARN] No se identificó ST-Link por nombre. Puertos disponibles:")
    for p in ports:
        print(f"  - {p.device}: {p.description}")
    print(f"[AUTO][WARN] Usando el primero: {ports[0].device}")
    return ports[0].device


def check_imu_status(gx: float, gy: float, gz: float) -> str:
    """Detecta el centinela de error I2C (-99.0) enviado por kinematic_ekf.c."""
    if abs(gx - ERROR_SENTINEL) < 0.01 and abs(gy - ERROR_SENTINEL) < 0.01 and abs(gz - ERROR_SENTINEL) < 0.01:
        return "ERROR I2C (-99)"
    return "OK"


def format_imu(label: str, block: tuple, extra_name: str, extra_unit: str) -> str:
    gx, gy, gz, ax, ay, az, extra = block
    status = check_imu_status(gx, gy, gz)
    if status != "OK":
        return f"  {label:<8}: [{status}]  Acc=({ax:+5.2f},{ay:+5.2f},{az:+5.2f}) g  Gyr=({gx:+6.1f},{gy:+6.1f},{gz:+6.1f}) dps"
    return (
        f"  {label:<8}: [OK] Acc=({ax:+5.2f},{ay:+5.2f},{az:+5.2f}) g | "
        f"Gyr=({gx:+6.1f},{gy:+6.1f},{gz:+6.1f}) dps | "
        f"{extra_name}={extra:+6.2f} {extra_unit}"
    )


def main():
    parser = argparse.ArgumentParser(description="Receptor de telemetría SARA (STM32H755ZI)")
    parser.add_argument("--port", "-p", type=str, default=None, help="Ej: COM4 o /dev/ttyACM0")
    parser.add_argument("--baud", "-b", type=int, default=115200, help="Baudrate (default: 115200)")
    parser.add_argument("--every", "-e", type=int, default=10, help="Mostrar cada N paquetes (default: 10)")
    args = parser.parse_args()

    port = args.port if args.port else detect_stlink_port()

    try:
        ser = serial.Serial(port, args.baud, timeout=0.5)
    except serial.SerialException as err:
        print(f"[FATAL] No se pudo abrir {port}: {err}")
        print("Cierra cualquier monitor serial u otro script que esté usando el puerto.")
        sys.exit(1)

    ser.reset_input_buffer()
    rx_buffer = bytearray()

    packet_count = 0
    bad_len_count = 0
    discarded_sync = 0
    raw_bytes = 0
    t_start = time.time()
    t_diag = t_start
    last_raw = 0

    print("=" * 84)
    print(f"[INIT] Escuchando {port} @ {args.baud} bps | Trama esperada: {SIZE_HEADER + EXPECTED_PAYLOAD_LEN} B (payload={EXPECTED_PAYLOAD_LEN} B)")
    print("[INFO] Presiona Ctrl+C para detener.")
    print("=" * 84)

    try:
        while True:
            waiting = ser.in_waiting
            if waiting > 0:
                chunk = ser.read(waiting)
                raw_bytes += len(chunk)
                rx_buffer.extend(chunk)

            # Diagnóstico de flujo crudo si no llegan paquetes válidos
            now = time.time()
            if packet_count == 0 and (now - t_diag) >= 1.5:
                bps = raw_bytes - last_raw
                preview = " ".join(f"{b:02X}" for b in rx_buffer[:16])
                print(
                    f"[DIAG] Recibiendo {bps} B/s (descartados sync={discarded_sync}) | "
                    f"primeros bytes=[{preview}]"
                )
                last_raw = raw_bytes
                t_diag = now

            while len(rx_buffer) >= SIZE_HEADER:
                sync, flags, payload_len, dwt_cycles = HEADER_STRUCT.unpack_from(rx_buffer, 0)

                if sync != SYNC_WORD_EXPECTED:
                    del rx_buffer[0:1]
                    discarded_sync += 1
                    continue

                if payload_len != EXPECTED_PAYLOAD_LEN:
                    bad_len_count += 1
                    print(
                        f"\n[WARN] payload_length recibido={payload_len}, esperado={EXPECTED_PAYLOAD_LEN}. "
                        f"Verifica que telemetry.c tenga 'sizeof(TelemetryFrame_t) - 8'."
                    )
                    del rx_buffer[0:2]  # Avanza tras sync para no trabarse
                    continue

                total_size = SIZE_HEADER + payload_len
                if len(rx_buffer) < total_size:
                    break

                payload = memoryview(rx_buffer[SIZE_HEADER:total_size])
                del rx_buffer[0:total_size]

                packet_count += 1
                offset = 0

                kin = None
                fsr = None
                stance = None

                if flags & FLAG_IMU_ACTIVE:
                    kin = KINEMATICS_STRUCT.unpack_from(payload, offset)
                    offset += SIZE_KIN

                if flags & FLAG_FSR_ACTIVE:
                    fsr_full = FSR_STRUCT.unpack_from(payload, offset)
                    fsr = fsr_full[:12]
                    stance = fsr_full[12]
                    offset += SIZE_FSR

                if packet_count % max(1, args.every) == 0:
                    elapsed = max(time.time() - t_start, 1e-6)
                    hz = packet_count / elapsed

                    print(f"\n[PKT #{packet_count:06d}] {hz:5.1f} Hz | Flags=0x{flags:02X} | DWT={dwt_cycles} | SyncDrop={discarded_sync}")
                    if kin is not None:
                        print(format_imu("Pelvis", kin[0:7],   "HipCal",  "deg"))
                        print(format_imu("Muslo",  kin[7:14],  "KneeCal", "deg"))
                        print(format_imu("Tibia",  kin[14:21], "WCET",    "ms"))
                    if fsr is not None:
                        fsr_str = " ".join(f"{v:4d}" for v in fsr)
                        print(f"  FSR[0-11]: {fsr_str} | Stance={stance}")

            time.sleep(0.0005)

    except KeyboardInterrupt:
        elapsed = max(time.time() - t_start, 1e-6)
        print("\n" + "=" * 84)
        print("[FIN] Recepción detenida por el usuario.")
        print(f"  Bytes recibidos     : {raw_bytes}")
        print(f"  Paquetes válidos    : {packet_count} ({packet_count / elapsed:.2f} Hz promedio)")
        print(f"  Bytes desc. sync    : {discarded_sync}")
        print(f"  Errores de longitud : {bad_len_count}")
        print("=" * 84)
    finally:
        ser.close()


if __name__ == "__main__":
    main()