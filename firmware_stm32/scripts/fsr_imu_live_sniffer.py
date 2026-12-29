#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Módulo: fsr_imu_live_sniffer.py
Propósito: Validación concurrente en tiempo real de la trama de 117 bytes @ 100 Hz.
           Certificación de coherencia sensorial: IMUs (Pelvis, Muslo, Tibia) y Matriz FSR.
"""

import sys
import time
import struct
import serial
import numpy as np

# Estructura canónica rígida: 117 bytes
# Header (2B) + FrameID (1B) + Status (1B) + DWT (4B) + 21 Floats (84B) + 12 uint16 (24B) + Stance (1B)
FRAME_FORMAT = "<H B B I 21f 12H B"
FRAME_SIZE = struct.calcsize(FRAME_FORMAT)  # 117 bytes
HEADER_SYNC = 0xAA55


def parse_telemetry(port: str = "COM4", baudrate: int = 115200):
    try:
        ser = serial.Serial(port, baudrate, timeout=0.1)
        ser.reset_input_buffer()
    except serial.SerialException as err:
        print(f"[ERROR CRÍTICO] No se pudo acceder al puerto serie: {err}")
        sys.exit(1)

    print("=" * 80)
    print(f"AUDITORÍA DE CONCURRENCIA TELEMÉTRICA (100 Hz) - {port} @ {baudrate} bps")
    print(f"Tamaño de Trama: {FRAME_SIZE} bytes | Sincronismo: 0x{HEADER_SYNC:04X}")
    print("=" * 80)

    last_frame_id = None
    frame_drop_count = 0
    t_start = time.time()
    frames_received = 0

    try:
        while True:
            # Sincronización de cabecera de 2 bytes
            raw_header = ser.read(2)
            if len(raw_header) < 2:
                continue

            header = struct.unpack("<H", raw_header)[0]
            if header != HEADER_SYNC:
                # Pérdida de alineación de flujo: escanear byte a byte
                continue

            # Lectura del payload restante (115 bytes)
            payload = ser.read(FRAME_SIZE - 2)
            if len(payload) < (FRAME_SIZE - 2):
                continue

            full_frame = raw_header + payload
            data = struct.unpack(FRAME_FORMAT, full_frame)

            _, frame_id, _, dwt_cycles, *floats_and_fsr = data
            kin_floats = floats_and_fsr[0:21]
            fsr_raw = floats_and_fsr[21:33]
            stance_flag = floats_and_fsr[33]

            # Verificación de saltos en el contador de tramas
            if last_frame_id is not None:
                expected_id = (last_frame_id + 1) & 0xFF
                if frame_id != expected_id:
                    frame_drop_count += (frame_id - expected_id) & 0xFF

            last_frame_id = frame_id
            frames_received += 1

            # Desempaquetado de estados críticos
            # Indices basados en el arreglo cinemático de 21 floats
            gx_p, gy_p, gz_p = kin_floats[0:3]
            gx_m, gy_m, gz_m = kin_floats[3:6]
            gx_t, gy_t, gz_t = kin_floats[6:9]
            ax_p, ay_p, az_p = kin_floats[9:12]
            ax_m, ay_m, az_m = kin_floats[12:15]
            ax_t, ay_t, az_t = kin_floats[15:18]
            hip_angle = kin_floats[18]
            knee_angle = kin_floats[19]
            wcet_ms = kin_floats[20]

            fsr_sum = sum(fsr_raw)

            # Emisión de telemetría formateada cada 10 tramas (10 Hz de refresco visual)
            if frames_received % 10 == 0:
                dt_elapsed = time.time() - t_start
                real_freq = frames_received / dt_elapsed

                print(
                    f"\r[T={dt_elapsed:6.1f}s | {real_freq:5.1f} Hz] "
                    f"Rodilla: {knee_angle:6.1f}° | Cadera: {hip_angle:6.1f}° | "
                    f"FSR_Sum: {fsr_sum:6d} LSB | Stance: {stance_flag} | "
                    f"WCET: {wcet_ms:4.2f} ms | Frame Drops: {frame_drop_count}",
                    end="",
                    flush=True,
                )

    except KeyboardInterrupt:
        print("\n\n" + "=" * 80)
        print("RESUMEN DE CERTIFICACIÓN DE CONCURRENCIA")
        print(f"Total Tramas Procesadas: {frames_received}")
        print(f"Total Tramas Perdidas  : {frame_drop_count}")
        loss_rate = (
            (frame_drop_count / (frames_received + frame_drop_count)) * 100
            if (frames_received + frame_drop_count) > 0
            else 0.0
        )
        print(f"Tasa de Pérdida        : {loss_rate:.3f}%")
        print("=" * 80)
        ser.close()


if __name__ == "__main__":
    # Ajuste el identificador del puerto COM asignado al ST-Link VCP
    parse_telemetry(port="COM4", baudrate=115200)