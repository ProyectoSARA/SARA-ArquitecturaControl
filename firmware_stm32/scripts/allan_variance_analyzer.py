#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
allan_variance_analyzer.py
Protocolo Metrológico de Adquisición y Análisis de Varianza de Allan Tri-Axial
Normas IEEE Std 952-1997 / IEEE Std 647-2006
Proyecto: S.A.R.A. (Exoesqueleto de Miembros Inferiores)
"""

import sys
import os
import time
import argparse
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from scipy.stats import pearsonr
import serial
import serial.tools.list_ports

# =============================================================================
# 1. PARÁMETROS METROLÓGICOS Y FORMATO DE DATOS
# =============================================================================
EXPECTED_CHANNELS = 22
HEADER_COLUMNS = [
    "Timestamp_ms",
    "Gx_p", "Gy_p", "Gz_p", "Ax_p", "Ay_p", "Az_p", "Temp_p",
    "Gx_m", "Gy_m", "Gz_m", "Ax_m", "Ay_m", "Az_m", "Temp_m",
    "Gx_t", "Gy_t", "Gz_t", "Ax_t", "Ay_t", "Az_t", "Temp_t"
]

def auto_detect_serial_port():
    """Identifica automáticamente descriptores de hardware POSIX / Win32."""
    ports = serial.tools.list_ports.comports()
    for port in ports:
        if "STM" in port.description or "ACM" in port.device or "USB" in port.description:
            return port.device
    return "/dev/ttyACM0" if os.name == 'posix' else "COM3"

# =============================================================================
# 2. ADQUISICIÓN CONTINUA DETERMINISTA
# =============================================================================
def record_telemetry(port: str, baud: int, duration_hours: float, output_file: str):
    """
    Ejecuta el registro determinista continuo sin descarte de paquetes.
    """
    total_seconds = duration_hours * 3600.0
    print(f"[ACQUISITION] Iniciando captura en {port} @ {baud} bps.")
    print(f"[ACQUISITION] Duración nominal: {duration_hours:.2f} h ({total_seconds:.0f} s).")
    print(f"[ACQUISITION] Archivo de persistencia: {output_file}")

    try:
        ser = serial.Serial(port, baud, timeout=1.0)
    except serial.SerialException as e:
        print(f"[ERROR CRÍTICO] No fue posible abrir el puerto serial: {e}")
        sys.exit(1)

    ser.reset_input_buffer()
    
    # Abrir archivo para escritura en streaming (Buffer Flush periódico)
    with open(output_file, 'w', encoding='utf-8') as f:
        f.write(",".join(HEADER_COLUMNS) + "\n")
        
        start_time = time.time()
        packet_count = 0
        last_flush = time.time()

        while True:
            elapsed = time.time() - start_time
            if elapsed >= total_seconds:
                break

            line = ser.readline().decode('ascii', errors='replace').strip()
            if not line:
                continue

            tokens = line.split(',')
            if len(tokens) == EXPECTED_CHANNELS:
                f.write(line + "\n")
                packet_count += 1
            
            # Flush a disco y reporte periódico cada 10 segundos
            if time.time() - last_flush > 10.0:
                f.flush()
                last_flush = time.time()
                progress = (elapsed / total_seconds) * 100.0
                rate = packet_count / elapsed
                print(f"[PROGRESO] {elapsed/3600:.2f}h / {duration_hours:.2f}h | "
                      f"{progress:.1f}% | Muestras: {packet_count} | Frecuencia: {rate:.1f} Hz\r", end="")

    ser.close()
    print(f"\n[ACQUISITION FINALIZADA] Total de paquetes íntegros: {packet_count}")

# =============================================================================
# 3. CÁLCULO VECTORIZADO DE VARIANZA DE ALLAN SUPERPUESTA (OVERLAPPING)
# =============================================================================
def overlapping_allan_deviation(data: np.ndarray, rate: float, max_clusters: int = 100):
    """
    Computa la desviación de Allan superpuesta (OADEV) optimizada vectorialmente.
    """
    N = len(data)
    # Generar intervalos de cluster m espaciados logarítmicamente
    m_max = N // 10
    m = np.unique(np.logspace(0, np.log10(m_max), num=max_clusters).astype(int))
    m = m[(m >= 1) & (m < m_max)]

    # Integración de la tasa angular / aceleración (Theta = ángulo/velocidad)
    theta = np.cumsum(data) / rate
    tau = m / rate
    allan_var = np.zeros(len(m))

    for idx, cluster_len in enumerate(m):
        # Diferencias de segundo orden en el arreglo acumulado
        two_cluster = 2 * cluster_len
        d = theta[two_cluster:] - 2.0 * theta[cluster_len:-cluster_len] + theta[:-two_cluster]
        allan_var[idx] = np.sum(d ** 2) / (2.0 * (cluster_len ** 2) * (N - two_cluster))

    return tau, np.sqrt(allan_var)

# =============================================================================
# 4. EXTRACCIÓN DE PARÁMETROS ESTOCÁSTICOS (IEEE 952 / 1293)
# =============================================================================
def extract_stochastic_parameters(tau: np.ndarray, oadev: np.ndarray):
    """
    Desacopla analíticamente N (Random Walk) y B (Bias Instability).
    """
    # 1. Angle/Velocity Random Walk (N): Ajuste pendiente -1/2 en tau = 1s
    log_tau = np.log10(tau)
    log_oadev = np.log10(oadev)
    
    # Búsqueda en ventana corta [0.5s, 5s]
    fit_mask = (tau >= 0.5) & (tau <= 5.0)
    if np.sum(fit_mask) >= 3:
        p = np.polyfit(log_tau[fit_mask], log_oadev[fit_mask], 1)
        # N corresponde a oadev en tau = 1 (log_tau = 0)
        N = 10 ** p[1]
    else:
        N = oadev[0] * np.sqrt(tau[0])

    # 2. Bias Instability (B): Mínimo local de la curva / sqrt(2*ln(2)/pi)
    min_idx = np.argmin(oadev)
    tau_bias = tau[min_idx]
    B = oadev[min_idx] / np.sqrt(2.0 * np.log(2.0) / np.pi)

    return N, B, tau_bias

# =============================================================================
# 5. GENERACIÓN DE CURVAS DE PUBLICACIÓN (Q1 COMPLIANT)
# =============================================================================
def plot_allan_results(df: pd.DataFrame, rate: float, prefix: str):
    """Genera y almacena las gráficas log-log normalizadas para publicación."""
    sensors = ["p", "m", "t"]
    sensor_names = {"p": "Pelvis (I2C2)", "m": "Muslo (I2C1)", "t": "Tibia (I2C1)"}
    
    results = {}

    for s in sensors:
        fig, axs = plt.subplots(2, 2, figsize=(14, 10), constrained_layout=True)
        fig.suptitle(f"Caracterización Estocástica Varianza de Allan: Sensor {sensor_names[s]}", fontsize=14, fontweight='bold')

        # --- A. Giróscopo (Ejes sagital y transversales) ---
        ax_gyro = axs[0, 0]
        for axis, color in zip(["Gx", "Gy", "Gz"], ["#1f77b4", "#2ca02c", "#d62728"]):
            col_name = f"{axis}_{s}"
            series = df[col_name].values
            tau, oadev = overlapping_allan_deviation(series, rate)
            N, B, tau_b = extract_stochastic_parameters(tau, oadev)
            results[f"{col_name}_N"] = N
            results[f"{col_name}_B"] = B

            ax_gyro.loglog(tau, oadev, label=f"{axis} (N={N:.2e}, B={B:.2e})", color=color, linewidth=1.5)
            # Marcar piso de inestabilidad
            ax_gyro.plot(tau_b, B * np.sqrt(2.0 * np.log(2.0) / np.pi), 'o', color=color, markersize=4)

        ax_gyro.set_title("Giróscopo (deg/s)")
        ax_gyro.set_xlabel(r"Tiempo de Integración $\tau$ (s)")
        ax_gyro.set_ylabel(r"Desviación de Allan $\sigma(\tau)$ (deg/s)")
        ax_gyro.grid(True, which="both", ls="--", alpha=0.5)
        ax_gyro.legend(fontsize=8)

        # --- B. Acelerómetro (Ejes X, Y, Z) ---
        ax_acc = axs[0, 1]
        for axis, color in zip(["Ax", "Ay", "Az"], ["#1f77b4", "#2ca02c", "#d62728"]):
            col_name = f"{axis}_{s}"
            series = df[col_name].values
            tau, oadev = overlapping_allan_deviation(series, rate)
            N, B, tau_b = extract_stochastic_parameters(tau, oadev)
            results[f"{col_name}_N"] = N
            results[f"{col_name}_B"] = B

            ax_acc.loglog(tau, oadev, label=f"{axis} (N={N:.2e}, B={B:.2e})", color=color, linewidth=1.5)
            ax_acc.plot(tau_b, B * np.sqrt(2.0 * np.log(2.0) / np.pi), 'o', color=color, markersize=4)

        ax_acc.set_title("Acelerómetro (g)")
        ax_acc.set_xlabel(r"Tiempo de Integración $\tau$ (s)")
        ax_acc.set_ylabel(r"Desviación de Allan $\sigma(\tau)$ (g)")
        ax_acc.grid(True, which="both", ls="--", alpha=0.5)
        ax_acc.legend(fontsize=8)

        # --- C. Correlación Térmica ---
        ax_temp = axs[1, 0]
        temp_col = f"Temp_{s}"
        time_axis = (df["Timestamp_ms"].values - df["Timestamp_ms"].values[0]) / 3600.0
        ax_temp.plot(time_axis, df[temp_col].values, color="#ff7f0e", linewidth=1.2)
        ax_temp.set_title(f"Perfil Térmico del Sustrato: $\\Delta T$ = {df[temp_col].max() - df[temp_col].min():.2f} °C")
        ax_temp.set_xlabel("Tiempo Transcurrido (Horas)")
        ax_temp.set_ylabel("Temperatura (°C)")
        ax_temp.grid(True, ls="--", alpha=0.5)

        # --- D. Distribución Temporal del Muestreo (Jitter Check) ---
        ax_jitter = axs[1, 1]
        dt_ms = np.diff(df["Timestamp_ms"].values)
        ax_jitter.hist(dt_ms, bins=50, color="#9467bd", edgecolor='black', alpha=0.7)
        ax_jitter.set_title(f"Determinismo Temporal: $\\mu_\\Delta$={np.mean(dt_ms):.2f} ms, $\\sigma_\\Delta$={np.std(dt_ms):.3f} ms")
        ax_jitter.set_xlabel(r"Periodo de Muestreo $\Delta t$ (ms)")
        ax_jitter.set_ylabel("Ocurrencias")
        ax_jitter.set_yscale('log')
        ax_jitter.grid(True, ls="--", alpha=0.5)

        plot_path = f"{prefix}_allan_sensor_{s}.png"
        plt.savefig(plot_path, dpi=300)
        plt.close()
        print(f"[GRÁFICA GENERADA] Guardada en {plot_path}")

    return results

# =============================================================================
# 6. FUNCIÓN PRINCIPAL DE EJECUCIÓN
# =============================================================================
def main():
    parser = argparse.ArgumentParser(description="Analizador de Varianza de Allan para Red Inercial SARA.")
    parser.add_argument("--record", action="store_true", help="Activa el modo de adquisición serial directa.")
    parser.add_argument("--hours", type=float, default=4.0, help="Duración del ensayo en horas.")
    parser.add_argument("--port", type=str, default=auto_detect_serial_port(), help="Puerto serie de telemetría.")
    parser.add_argument("--baud", type=int, default=115200, help="Velocidad en baudios.")
    parser.add_argument("--file", type=str, default="allan_dataset_3imu.csv", help="Ruta del archivo CSV.")
    parser.add_argument("--rate", type=float, default=100.0, help="Frecuencia nominal de muestreo (Hz).")
    args = parser.parse_args()

    if args.record:
        record_telemetry(args.port, args.baud, args.hours, args.file)

    if not os.path.exists(args.file):
        print(f"[ERROR] Archivo de datos no encontrado: {args.file}")
        sys.exit(1)

    print(f"\n[ANALYSIS] Cargando dataset: {args.file}")
    df = pd.read_csv(args.file)
    print(f"[ANALYSIS] Filas totales cargadas: {len(df)}")

    # Ejecución del análisis estocástico completo
    prefix = os.path.splitext(args.file)[0]
    stoch_params = plot_allan_results(df, args.rate, prefix)

    # Imprimir parámetros listos para inyección en Q_k (app_ekf.cpp)
    print("\n" + "="*80)
    print("PARÁMETROS ESTOCÁSTICOS PARA MATRIZ DE COVARIANZA Q_k (app_ekf.cpp)")
    print("="*80)
    for k, v in stoch_params.items():
        print(f"constexpr float {k:<15} = {v:.6e}f;")
    print("="*80 + "\n")

if __name__ == "__main__":
    main()