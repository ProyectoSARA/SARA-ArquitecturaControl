#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Plataforma HIL: Adquisición y Telemetría Cinemática Tri-Segmento (Pelvis, Muslo, Tibia)
Estimador Cinético para Exoesqueleto Pasivo de Miembros Inferiores.
Compatible nativamente con Windows (COMx) y GNU/Linux (/dev/ttyACMx /dev/ttyUSBx).
"""

import sys
import csv
import argparse
from datetime import datetime
from collections import deque

import serial
import serial.tools.list_ports
from PyQt5 import QtWidgets, QtCore
import pyqtgraph as pg

# ==============================================================================
# 1. PARÁMETROS METROLÓGICOS Y DEFINICIÓN DEL ESPACIO DE ESTADOS
# ==============================================================================
BAUD_RATE = 115200
TIMEOUT_SEC = 1.0
BUFFER_SIZE = 300  # Ventana temporal móvil visible (300 muestras = 30s @ 10Hz)

# Vector de medición inercial R^18 (9 ejes giroscópicos + 9 ejes acelerométricos)
HEADERS_IMU = [
    "Timestamp_ms",
    "Gx_p", "Gy_p", "Gz_p", "Ax_p", "Ay_p", "Az_p",  # Pelvis (I2C2 - 0x68)
    "Gx_m", "Gy_m", "Gz_m", "Ax_m", "Ay_m", "Az_m",  # Muslo (I2C1 - 0x68)
    "Gx_t", "Gy_t", "Gz_t", "Ax_t", "Ay_t", "Az_t"   # Tibia  (I2C1 - 0x69)
]
NUM_EXPECTED_FIELDS = len(HEADERS_IMU)

# ==============================================================================
# 2. RESOLUCIÓN DETERMINISTA DE PUERTOS (MULTIPLATAFORMA)
# ==============================================================================
def resolve_serial_port(user_port=None):
    """
    Resuelve el descriptor del puerto serial dinámicamente según el SO.
    Prioriza argumentos explícitos; en su defecto, detecta interfaces CDC/ACM.
    """
    if user_port:
        return user_port

    if sys.platform.startswith('win'):
        return 'COM3'
    elif sys.platform.startswith('linux'):
        available_ports = list(serial.tools.list_ports.comports())
        for p in available_ports:
            # Detección prioritaria de enlaces CDC USB / ST-Link VCP
            if 'ACM' in p.device or 'USB' in p.device:
                return p.device
        return '/dev/ttyACM0'
    
    return 'COM3'

# ==============================================================================
# 3. HILO ASÍNCRONO DE ADQUISICIÓN Y PERSISTENCIA (WORKER THREAD)
# ==============================================================================
class IMUSerialWorker(QtCore.QThread):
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
                writer.writerow(HEADERS_IMU)
                csv_file.flush()

                while self.running:
                    raw_line = ser.readline().decode('utf-8', errors='ignore').strip()
                    if not raw_line:
                        continue

                    # Filtrado de metadatos de arranque, diagnósticos y eco de cabeceras
                    if raw_line.startswith('[') or 'SYS_' in raw_line or raw_line.startswith("Timestamp"):
                        continue

                    tokens = raw_line.split(',')
                    if len(tokens) == NUM_EXPECTED_FIELDS:
                        try:
                            # Validación y casteo determinista: 1 Timestamp (ms) + 18 Mediciones (Float)
                            sample = [int(tokens[0])] + [float(val) for val in tokens[1:]]
                            writer.writerow(sample)
                            csv_file.flush()
                            self.data_received.emit(sample)
                        except ValueError:
                            # Descarte preventivo de tramas corruptas por ruido de canal
                            continue
        except Exception as exc:
            self.connection_error.emit(f"Excepción en flujo de datos serial: {str(exc)}")
        finally:
            if ser.is_open:
                ser.close()

    def stop(self):
        self.running = False
        self.wait()

# ==============================================================================
# 4. INTERFAZ GRÁFICA DE TIEMPO REAL (MAIN THREAD / PYQTGRAPH)
# ==============================================================================
class KinematicsTelemetryGUI(QtWidgets.QMainWindow):
    def __init__(self, port, baudrate):
        super().__init__()
        self.setWindowTitle(f"Plataforma HIL: Adquisición Cinemática Multicanal [{port}]")
        self.resize(1250, 850)

        # Generación determinista del dataset de sesión
        timestamp_session = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.output_csv = f"kinematics_dataset_{timestamp_session}.csv"

        # Inicialización de búferes circulares de longitud fija
        self.time_buffer = deque(maxlen=BUFFER_SIZE)
        self.data_buffers = [deque(maxlen=BUFFER_SIZE) for _ in range(18)]

        # Configuración del lienzo PyQtGraph
        pg.setConfigOptions(antialias=True)
        self.main_widget = QtWidgets.QWidget()
        self.setCentralWidget(self.main_widget)
        layout = QtWidgets.QGridLayout(self.main_widget)

        # Segmentación visual tri-segmento (Pelvis, Muslo, Tibia)
        self.plots = []
        self.curves = []
        titles = [
            "Pelvis (Giroscopios [rad/s] | Acelerómetros [m/s²])",
            "Muslo Derecho (Giroscopios [rad/s] | Acelerómetros [m/s²])",
            "Tibia Derecha (Giroscopios [rad/s] | Acelerómetros [m/s²])"
        ]
        
        # Paleta cromática adaptada a interfaces oscuras (Formato RGB de alto contraste)
        colors = [
            ['#FF5555', '#50FA7B', '#8BE9FD', '#FFB86C', '#BD93F9', '#F1FA8C'],  # Pelvis
            ['#FF5555', '#50FA7B', '#8BE9FD', '#FFB86C', '#BD93F9', '#F1FA8C'],  # Muslo
            ['#FF5555', '#50FA7B', '#8BE9FD', '#FFB86C', '#BD93F9', '#F1FA8C']   # Tibia
        ]
        labels = ['Gx', 'Gy', 'Gz', 'Ax', 'Ay', 'Az']

        for row in range(3):
            plot = pg.PlotWidget(title=titles[row])
            plot.showGrid(x=True, y=True, alpha=0.3)
            plot.addLegend(offset=(-10, 10))
            layout.addWidget(plot, row, 0)
            self.plots.append(plot)

            segment_curves = []
            for col in range(6):
                curve = plot.plot(
                    pen=pg.mkPen(color=colors[row][col], width=1.5),
                    name=labels[col]
                )
                segment_curves.append(curve)
            self.curves.append(segment_curves)

        # Inicialización del hilo de comunicación asíncrono
        self.worker = IMUSerialWorker(port, baudrate, self.output_csv)
        self.worker.data_received.connect(self.update_telemetry)
        self.worker.connection_error.connect(self.handle_error)
        self.worker.start()

    @QtCore.pyqtSlot(list)
    def update_telemetry(self, sample):
        # Mapeo de tiempo en segundos relativos
        t_sec = sample[0] / 1000.0
        self.time_buffer.append(t_sec)

        for i in range(18):
            self.data_buffers[i].append(sample[i + 1])

        # Renderizado vectorizado sobre el plano temporal
        time_arr = list(self.time_buffer)
        for segment in range(3):
            for axis in range(6):
                idx = segment * 6 + axis
                self.curves[segment][axis].setData(time_arr, list(self.data_buffers[idx]))

    @QtCore.pyqtSlot(str)
    def handle_error(self, err_msg):
        QtWidgets.QMessageBox.critical(self, "Excepción de Comunicación Serial", err_msg)

    def closeEvent(self, event):
        self.worker.stop()
        event.accept()

# ==============================================================================
# 5. PUNTO DE ENTRADA METODOLÓGICO
# ==============================================================================
if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Plataforma HIL: Telemetría Cinemática Inercial (3 IMUs)")
    parser.add_argument('--port', type=str, default=None, 
                        help="Descriptor del puerto serie (ej. COM3 en Windows o /dev/ttyACM0 en Linux)")
    parser.add_argument('--baud', type=int, default=BAUD_RATE, 
                        help="Velocidad de transmisión en baudios")
    args = parser.parse_args()

    # Detección y resolución dinámica del puerto
    selected_port = resolve_serial_port(args.port)

    app = QtWidgets.QApplication(sys.argv)
    app.setStyle('Fusion')
    gui = KinematicsTelemetryGUI(port=selected_port, baudrate=args.baud)
    gui.show()
    sys.exit(app.exec_())