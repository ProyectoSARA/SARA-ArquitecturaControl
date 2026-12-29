#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Plataforma HIL: Mapeo Somatotópico Baropodométrico Plantar (12 Canales FSR)
Estimación Cinética para Exoesqueleto Pasivo de Miembros Inferiores.
Compatible con Windows (COMx) y GNU/Linux (/dev/ttyACMx).
"""

import sys
import csv
import argparse
from datetime import datetime
from collections import deque
import numpy as np
import serial
import serial.tools.list_ports
from PyQt5 import QtWidgets, QtCore, QtGui
import pyqtgraph as pg

# ==============================================================================
# 1. PARÁMETROS METROLÓGICOS Y DISTRIBUCIÓN SOMATOTÓPICA (R^12)
# ==============================================================================
BAUD_RATE = 115200
TIMEOUT_SEC = 1.0
BUFFER_SIZE = 300  # Ventana móvil de observación temporal (30 segundos @ 10 Hz)

HEADERS_FSR = [
    "Timestamp_ms",
    "FSR_0", "FSR_1", "FSR_2", "FSR_3", "FSR_4", "FSR_5",
    "FSR_10", "FSR_11", "FSR_12", "FSR_13", "FSR_14", "FSR_15",
    "Stance_Flag"
]
NUM_EXPECTED_FIELDS = len(HEADERS_FSR)

# Coordenadas anatómicas 2D normalizadas en el plano sagital/frontal
ANATOMICAL_MAP = {
    "FSR_0":  {"name": "Talón Lat.",          "pos": (-0.35, -0.80)},
    "FSR_1":  {"name": "Talón Med.",          "pos": ( 0.35, -0.80)},
    "FSR_2":  {"name": "Retropié Ant. Lat.",  "pos": (-0.30, -0.50)},
    "FSR_3":  {"name": "Retropié Ant. Med.",  "pos": ( 0.30, -0.50)},
    "FSR_4":  {"name": "Arco Medial",         "pos": ( 0.35, -0.15)},
    "FSR_5":  {"name": "Mediopié Lat.",       "pos": (-0.40, -0.10)},
    "FSR_10": {"name": "Metatarso Central",   "pos": ( 0.00,  0.25)},
    "FSR_11": {"name": "5to Metatarsiano",    "pos": (-0.45,  0.45)},
    "FSR_12": {"name": "1er Metatarsiano",    "pos": ( 0.45,  0.45)},
    "FSR_13": {"name": "3er Metatarsiano",    "pos": ( 0.00,  0.50)},
    "FSR_14": {"name": "Dedos Menores",       "pos": (-0.30,  0.80)},
    "FSR_15": {"name": "Hallux",              "pos": ( 0.35,  0.85)},
}

# ==============================================================================
# 2. RESOLUCIÓN DETERMINISTA DE PUERTOS
# ==============================================================================
def resolve_serial_port(user_port=None):
    if user_port:
        return user_port
    if sys.platform.startswith('win'):
        return 'COM3'
    elif sys.platform.startswith('linux'):
        available = list(serial.tools.list_ports.comports())
        for port in available:
            if 'ACM' in port.device or 'USB' in port.device:
                return port.device
        return '/dev/ttyACM0'
    return 'COM3'

# ==============================================================================
# 3. HILO ASÍNCRONO DE ADQUISICIÓN SERIAL (QThread)
# ==============================================================================
class FSRSerialWorker(QtCore.QThread):
    data_received = QtCore.pyqtSignal(list)
    connection_error = QtCore.pyqtSignal(str)

    def __init__(self, port, baudrate, filename):
        super().__init__()
        self.port = port
        self.baudrate = baudrate
        self.filename = filename
        self.running = True

    def run(self):
        try:
            ser = serial.Serial(self.port, self.baudrate, timeout=TIMEOUT_SEC)
            ser.reset_input_buffer()
        except serial.SerialException as exc:
            self.connection_error.emit(f"Fallo al abrir puerto {self.port}: {str(exc)}")
            return

        try:
            with open(self.filename, mode='w', newline='', encoding='utf-8') as csv_file:
                writer = csv.writer(csv_file)
                writer.writerow(HEADERS_FSR)
                csv_file.flush()

                while self.running:
                    raw_line = ser.readline().decode('utf-8', errors='ignore').strip()
                    if not raw_line or raw_line.startswith('[') or 'SYS_' in raw_line or raw_line.startswith("Timestamp"):
                        continue

                    tokens = raw_line.split(',')
                    if len(tokens) == NUM_EXPECTED_FIELDS:
                        try:
                            # Parseo: 1 Timestamp (ms) + 12 Presiones (ADC) + 1 Bandera de Apoyo
                            sample = [int(tokens[0])] + [float(v) for v in tokens[1:13]] + [int(tokens[13])]
                            writer.writerow(sample)
                            csv_file.flush()
                            self.data_received.emit(sample)
                        except ValueError:
                            continue
        except Exception as exc:
            self.connection_error.emit(f"Error en flujo de datos: {str(exc)}")
        finally:
            if ser.is_open:
                ser.close()

    def stop(self):
        self.running = False
        self.wait()

# ==============================================================================
# 4. INTERFAZ GRÁFICA SOMATOTÓPICA (PyQt5 + PyQtGraph)
# ==============================================================================
class PlantarPressureGUI(QtWidgets.QMainWindow):
    def __init__(self, port, baudrate):
        super().__init__()
        self.setWindowTitle(f"Plataforma HIL: Análisis Baropodométrico Somatotópico [{port}]")
        self.resize(1350, 800)

        # Generación determinista del archivo de sesión
        timestamp_session = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.output_csv = f"baropodometry_dataset_{timestamp_session}.csv"

        # Búferes circulares para series temporales
        self.time_buffer = deque(maxlen=BUFFER_SIZE)
        self.fsr_buffers = [deque(maxlen=BUFFER_SIZE) for _ in range(12)]
        self.stance_buffer = deque(maxlen=BUFFER_SIZE)

        # Configuración del lienzo principal
        pg.setConfigOptions(antialias=True)
        self.main_widget = QtWidgets.QWidget()
        self.setCentralWidget(self.main_widget)
        main_layout = QtWidgets.QHBoxLayout(self.main_widget)

        # --- PANEL IZQUIERDO: Mapa Somatotópico Anatómico ---
        left_container = QtWidgets.QGroupBox("Distribución Anatómica de Carga Plantar")
        left_layout = QtWidgets.QVBoxLayout(left_container)

        self.plantar_plot = pg.PlotWidget()
        self.plantar_plot.setAspectLocked(True)
        self.plantar_plot.setXRange(-1.0, 1.0)
        self.plantar_plot.setYRange(-1.1, 1.1)
        self.plantar_plot.hideAxis('bottom')
        self.plantar_plot.hideAxis('left')
        left_layout.addWidget(self.plantar_plot)

        # Silueta esquemática del pie
        t = np.linspace(0, 2 * np.pi, 200)
        foot_x = 0.55 * np.cos(t) * (1.0 + 0.2 * np.sin(t))
        foot_y = 0.95 * np.sin(t)
        self.plantar_plot.plot(foot_x, foot_y, pen=pg.mkPen(color='#6272A4', width=2, style=QtCore.Qt.DashLine))

        # Nodos sensoriales
        self.sensor_scatter = pg.ScatterPlotItem(size=35, pen=pg.mkPen('#F8F8F2', width=1.5))
        self.plantar_plot.addItem(self.sensor_scatter)

        # Etiquetas anatómicas
        for key, data in ANATOMICAL_MAP.items():
            text = pg.TextItem(f"{key}\n{data['name']}", anchor=(0.5, 0.5), color='#F8F8F2')
            text.setFont(QtGui.QFont("SansSerif", 8, QtGui.QFont.Bold))
            text.setPos(data['pos'][0], data['pos'][1])
            self.plantar_plot.addItem(text)

        main_layout.addWidget(left_container, stretch=2)

        # --- PANEL DERECHO: Dinámica Temporal y Clasificación ZUPT ---
        right_container = QtWidgets.QWidget()
        right_layout = QtWidgets.QVBoxLayout(right_container)

        self.time_plot = pg.PlotWidget(title="Series Temporales Baropodométricas (Resolución ADC)")
        self.time_plot.showGrid(x=True, y=True, alpha=0.3)
        self.time_plot.addLegend(offset=(-10, 10))
        right_layout.addWidget(self.time_plot, stretch=3)

        self.stance_plot = pg.PlotWidget(title="Detección de Fase de Apoyo (Stance Phase Trigger)")
        self.stance_plot.showGrid(x=True, y=True, alpha=0.3)
        self.stance_plot.setYRange(-0.2, 1.2)
        right_layout.addWidget(self.stance_plot, stretch=1)

        self.cmap = pg.colormap.get('turbo')
        self.colors = [self.cmap.map(i / 12.0, mode='byte') for i in range(12)]

        self.time_curves = []
        for i in range(12):
            key = HEADERS_FSR[i + 1]
            label = f"{key} ({ANATOMICAL_MAP[key]['name']})"
            curve = self.time_plot.plot(pen=pg.mkPen(color=self.colors[i], width=1.5), name=label)
            self.time_curves.append(curve)

        self.stance_curve = self.stance_plot.plot(pen=pg.mkPen(color='#50FA7B', width=2.0), name="Stance Event")
        main_layout.addWidget(right_container, stretch=3)

        # Inicialización del hilo de comunicación
        self.worker = FSRSerialWorker(port, baudrate, self.output_csv)
        self.worker.data_received.connect(self.update_telemetry)
        self.worker.connection_error.connect(self.handle_error)
        self.worker.start()

    @QtCore.pyqtSlot(list)
    def update_telemetry(self, sample):
        t_sec = sample[0] / 1000.0
        self.time_buffer.append(t_sec)

        for i in range(12):
            self.fsr_buffers[i].append(sample[i + 1])
        self.stance_buffer.append(sample[13])

        # Actualización de curvas temporales
        time_arr = list(self.time_buffer)
        for i in range(12):
            self.time_curves[i].setData(time_arr, list(self.fsr_buffers[i]))
        self.stance_curve.setData(time_arr, list(self.stance_buffer))

        # Actualización del mapa de calor somatotópico
        spots = []
        keys = list(ANATOMICAL_MAP.keys())
        for i in range(12):
            val = sample[i + 1]
            pos = ANATOMICAL_MAP[keys[i]]["pos"]

            # Normalización del gradiente cromático (ADC 0 - 20000)
            norm_val = np.clip(val / 20000.0, 0.0, 1.0)
            color = self.cmap.map(norm_val, mode='qcolor')
            spot_size = 25 + int(norm_val * 35)

            spots.append({
                'pos': pos,
                'size': spot_size,
                'brush': pg.mkBrush(color),
                'pen': pg.mkPen('#F8F8F2', width=1.5)
            })

        self.sensor_scatter.setData(spots)

    @QtCore.pyqtSlot(str)
    def handle_error(self, err_msg):
        QtWidgets.QMessageBox.critical(self, "Excepción de Comunicación Serial", err_msg)

    def closeEvent(self, event):
        self.worker.stop()
        event.accept()

# ==============================================================================
# 5. PUNTO DE ENTRADA
# ==============================================================================
if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Visualizador Somatotópico Baropodométrico HIL")
    parser.add_argument('--port', type=str, default=None, help="Identificador del puerto serial (ej. COM3 o /dev/ttyACM0)")
    parser.add_argument('--baud', type=int, default=BAUD_RATE, help="Velocidad de transmisión en baudios")
    args = parser.parse_args()

    selected_port = resolve_serial_port(args.port)

    app = QtWidgets.QApplication(sys.argv)
    app.setStyle('Fusion')
    window = PlantarPressureGUI(port=selected_port, baudrate=args.baud)
    window.show()
    sys.exit(app.exec_())