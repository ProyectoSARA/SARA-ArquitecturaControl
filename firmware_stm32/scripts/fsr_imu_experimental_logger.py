#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Módulo: fsr_imu_experimental_logger.py
Protocolo: Captura determinista isócrona de telemetría vestible (117 bytes).
Formato: HDF5/CSV para inferencia cinética offline y validación de EKF.
"""

import sys
import time
import struct
import csv
import argparse
from datetime import datetime
from pathlib import Path
import serial

FRAME_FORMAT = "<H B B I 21f 12H B"
FRAME_SIZE = struct.calcsize(FRAME_FORMAT)  # 117 bytes
HEADER_SYNC = 0xAA55

CSV_HEADER = [
    "timestamp_pc", "frame_id", "status_flags", "dwt_cycles",
    "gx_p", "gy_p", "gz_p", "gx_m", "gy_m", "gz_m", "gx_t", "gy_t", "gz_t",
    "ax_p", "ay_p", "az_p", "ax_m", "ay_m", "az_m", "ax_t", "ay_t", "az_t",
    "hip_angle_raw", "knee_angle_raw", "hip_angle_calib", "knee_angle_calib",
    "ankle_torque_sagittal", "cop_y_norm", "wcet_ms",
    "fsr_c0", "fsr_c1", "fsr_c2", "fsr_c3", "fsr_c4", "fsr_c5",
    "fsr_c6", "fsr_c7", "fsr_c8", "fsr_c9", "fsr_c10", "fsr_c11",
    "stance_flag"
]


def execute_logging(port: str, baudrate: int, test_label: str):
    output_dir = Path("experimental_data/dynamic_trials")
    output_dir.mkdir(parents=True, exist_ok=True)
    
    timestamp_str = datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = output_dir / f"EXP_{test_label}_{timestamp_str}.csv"

    try:
        ser = serial.Serial(port, baudrate, timeout=0.1)
        ser.reset_input_buffer()
    except serial.SerialException as err:
        print(f"[ERROR CRÍTICO] Falla de apertura del puerto {port}: {err}")
        sys.exit(1)

    print("=" * 85)
    print(f"ENSAYO REGISTRADO : {csv_path.name}")
    print(f"CANAL FÍSICO      : {port} @ {baudrate} bps | TRAMA: {FRAME_SIZE} Bytes")
    print(f"PROTOCOLO ACTIVO  : {test_label}")
    print("=" * 85)

    last_frame_id = None
    frame_drops = 0
    records_saved = 0
    t_start = time.time()

    with open(csv_path, mode="w", newline="", buffering=1024*1024, encoding="utf-8") as f_out:
        writer = csv.writer(f_out)
        writer.writerow(["# METROLOGÍA BIOMECÁNICA - SISTEMA VESTIBLE DUAL-CORE"])
        writer.writerow([f"# PROTOCOLO: {test_label}", f"# TIMESTAMP: {timestamp_str}"])
        writer.writerow(CSV_HEADER)

        try:
            while True:
                raw_header = ser.read(2)
                if len(raw_header) < 2:
                    continue

                header = struct.unpack("<H", raw_header)[0]
                if header != HEADER_SYNC:
                    continue

                payload = ser.read(FRAME_SIZE - 2)
                if len(payload) < (FRAME_SIZE - 2):
                    continue

                t_arrival = time.time()
                full_frame = raw_header + payload
                unpacked = struct.unpack(FRAME_FORMAT, full_frame)

                _, f_id, status, dwt, *payload_fields = unpacked

                if last_frame_id is not None:
                    # Cálculo determinista de pérdida considerando desbordamiento uint8
                    delta = (f_id - last_frame_id) & 0xFF
                    if delta > 1:
                        frame_drops += (delta - 1)
                last_frame_id = f_id

                row = [f"{t_arrival:.6f}", f_id, status, dwt]
                row.extend(payload_fields)
                writer.writerow(row)
                records_saved += 1

                if records_saved % 10 == 0:
                    t_elapsed = time.time() - t_start
                    freq = records_saved / t_elapsed
                    wcet = payload_fields[20]
                    stance = payload_fields[-1]
                    torque = payload_fields[18]
                    print(
                        f"\r[T={t_elapsed:6.1f}s | {freq:5.1f} Hz] "
                        f"Muestras: {records_saved:6d} | Drops: {frame_drops:4d} | "
                        f"WCET: {wcet:4.2f} ms | Stance: {stance} | τ_ankle: {torque:6.2f} Nm",
                        end="", flush=True
                    )

        except KeyboardInterrupt:
            ser.close()
            print("\n\n" + "=" * 85)
            print("FINALIZACIÓN Y PERSISTENCIA DE ENSAYO")
            print(f"Destino en Disco  : {csv_path.resolve()}")
            print(f"Muestras Válidas  : {records_saved}")
            print(f"Tramas Perdidas   : {frame_drops}")
            total_expected = records_saved + frame_drops
            loss_pct = (frame_drops / total_expected) * 100 if total_expected > 0 else 0.0
            print(f"Tasa de Pérdida   : {loss_pct:.3f} %")
            print("=" * 85)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Adquisición telemétrica biomecánica @ 100 Hz")
    parser.add_argument("--port", type=str, default="COM4", help="Identificador del puerto COM")
    parser.add_argument("--baudrate", type=int, default=115200, help="Velocidad de transmisión serie")
    parser.add_argument("--test_label", type=str, required=True, help="Etiqueta del protocolo (COND1_STAND, COND2_SWING, COND3_GAIT)")
    args = parser.parse_args()

    execute_logging(port=args.port, baudrate=args.baudrate, test_label=args.test_label)