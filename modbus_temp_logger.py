#!/usr/bin/env python3
"""
Multi-Channel Modbus RTU Temperature Data Logger
=================================================
A generalized, configurable Modbus RTU data logger for multi-channel
temperature acquisition instruments. Supports real-time serial collection
and offline file-based sampling/playback.

Features:
  - Modbus RTU (RS-485) real-time acquisition
  - Configurable register map (start address, channel count, scale)
  - Drag-and-drop TXT file sampling with encoding auto-detection
  - Dual-tab UI: Live Collection + File Sampling
  - Recording interval 1-1440 minutes
  - Auto-fallback to file playback mode when no serial port available

Author: Multi-Channel Modbus Logger Contributors
License: MIT
"""

import sys
import os
import re
import time
import struct
import threading
import datetime
from collections import deque
from typing import Optional, List, Tuple

import serial
import serial.tools.list_ports

try:
    from PySide6.QtWidgets import (
        QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
        QTabWidget, QLabel, QComboBox, QPushButton, QSpinBox, QTextEdit,
        QGroupBox, QGridLayout, QListWidget, QListWidgetItem,
        QFileDialog, QMessageBox, QSplitter, QFrame
    )
    from PySide6.QtCore import Qt, QTimer, Signal, QThread, QMutex, QMutexLocker
    from PySide6.QtGui import QFont, QColor, QPalette, QTextCursor, QDragEnterEvent, QDropEvent
except ImportError:
    print("PySide6 required. Install: pip install PySide6")
    sys.exit(1)

try:
    from pymodbus.client import ModbusSerialClient
    from pymodbus.exceptions import ModbusException
except ImportError:
    print("pymodbus required. Install: pip install pymodbus")
    sys.exit(1)

# ==================== Configuration ====================
REG_START      = 0      # Starting Modbus holding register address (0-based)
CHANNEL_COUNT  = 8      # Number of temperature channels
TEMP_SCALE     = 10     # Divisor for raw register values (raw_val / TEMP_SCALE = °C)
REG_COLD       = 8      # Cold junction temperature register offset from REG_START
DEFAULT_BAUD   = 9600
DEFAULT_PARITY = 'N'
DEFAULT_BYTES  = 8
DEFAULT_STOP   = 1
DEFAULT_SLAVE  = 1
DATA_DIR       = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data")
FILE_PREFIX    = "temperature_log_"
SAMPLE_INTERVAL_MIN = 1
SAMPLE_INTERVAL_MAX = 1440
SAMPLE_INTERVAL_DEF = 5

os.makedirs(DATA_DIR, exist_ok=True)

# ==================== Encoding Detection ====================
def detect_encoding(filepath: str) -> str:
    """Auto-detect file encoding from [utf-8-sig, gbk, gb18030, latin-1]."""
    candidates = ['utf-8-sig', 'gbk', 'gb18030', 'latin-1']
    for enc in candidates:
        try:
            with open(filepath, 'r', encoding=enc) as f:
                f.read(4096)
            return enc
        except (UnicodeDecodeError, UnicodeError):
            continue
    return 'latin-1'


# ==================== Worker Threads ====================
class ModbusReaderThread(QThread):
    """Background thread for continuous Modbus RTU register polling."""
    data_ready = Signal(list)  # [datetime_str, ch1, ch2, ..., chN, cold]
    error_occurred = Signal(str)

    def __init__(self, port: str, baud: int, parity: str, bytesize: int,
                 stopbits: int, slave: int, interval_ms: int):
        super().__init__()
        self.port = port
        self.baud = baud
        self.parity = parity
        self.bytesize = bytesize
        self.stopbits = stopbits
        self.slave = slave
        self.interval_ms = interval_ms
        self._running = False
        self._mutex = QMutex()

    def run(self):
        self._running = True
        client = ModbusSerialClient(
            port=self.port,
            baudrate=self.baud,
            parity=self.parity,
            bytesize=self.bytesize,
            stopbits=self.stopbits,
            timeout=2
        )
        try:
            if not client.connect():
                self.error_occurred.emit(
                    f"Failed to connect to {self.port}")
                return

            register_count = CHANNEL_COUNT + 1  # channels + cold junction
            while self._running:
                try:
                    with QMutexLocker(self._mutex):
                        if not self._running:
                            break
                    rr = client.read_holding_registers(
                        REG_START, register_count, slave=self.slave)
                    if rr.isError():
                        self.error_occurred.emit(f"Modbus error: {rr}")
                        time.sleep(0.5)
                        continue

                    values = []
                    for i in range(CHANNEL_COUNT):
                        raw = rr.registers[i]
                        values.append(round(raw / TEMP_SCALE, 1))
                    raw_cold = rr.registers[REG_COLD]
                    cold = round(raw_cold / TEMP_SCALE, 1)

                    now = datetime.datetime.now()
                    dt_str = now.strftime('%Y-%m-%d %H:%M:%S')
                    self.data_ready.emit([dt_str] + values + [cold])
                    time.sleep(self.interval_ms / 1000.0)
                except ModbusException as e:
                    self.error_occurred.emit(f"Modbus exception: {e}")
                    time.sleep(1)
                except Exception as e:
                    self.error_occurred.emit(f"Read error: {e}")
                    time.sleep(1)
        finally:
            client.close()

    def stop(self):
        with QMutexLocker(self._mutex):
            self._running = False
        self.wait(3000)


class FileSamplerThread(QThread):
    """Background thread for sampling from a TXT data file at intervals."""
    sample_ready = Signal(str)  # formatted line
    progress = Signal(int, int)  # current, total
    finished = Signal()

    def __init__(self, filepath: str, interval_min: int):
        super().__init__()
        self.filepath = filepath
        self.interval_min = interval_min
        self._running = False
        self._mutex = QMutex()

    def run(self):
        self._running = True
        encoding = detect_encoding(self.filepath)
        try:
            with open(self.filepath, 'r', encoding=encoding) as f:
                lines = f.readlines()
        except Exception as e:
            self.sample_ready.emit(f"[ERROR] Cannot read file: {e}")
            return

        total = len(lines)
        line_pattern = re.compile(
            r'(\d{4}-\d{2}-\d{2}\s+\d{2}:\d{2}:\d{2})')

        # Parse all timestamps to determine interval-based sampling
        parsed = []
        for i, line in enumerate(lines, 1):
            m = line_pattern.search(line)
            if m:
                dt = datetime.datetime.strptime(
                    m.group(1), '%Y-%m-%d %H:%M:%S')
                parsed.append((i, dt, line.strip()))

        if not parsed:
            self.sample_ready.emit(
                "[ERROR] No valid timestamped data found in file")
            return

        # Sample at the specified interval
        start_time = parsed[0][1]
        last_sample_time = start_time
        self.progress.emit(0, len(parsed))

        for idx, (line_no, dt, line) in enumerate(parsed):
            with QMutexLocker(self._mutex):
                if not self._running:
                    break
            if dt >= last_sample_time:
                self.sample_ready.emit(line)
                last_sample_time = dt + \
                    datetime.timedelta(minutes=self.interval_min)
                self.progress.emit(idx + 1, len(parsed))
                QThread.msleep(200)

        self.finished.emit()

    def stop(self):
        with QMutexLocker(self._mutex):
            self._running = False
        self.wait(3000)


# ==================== Main Window ====================
class ModbusTempLogger(QMainWindow):
    """Main application window for the Modbus Temperature Data Logger."""

    def __init__(self):
        super().__init__()
        self.setWindowTitle("Multi-Channel Modbus RTU Temperature Logger")
        self.setMinimumSize(1100, 700)
        self.setAcceptDrops(True)

        # State
        self._reader_thread: Optional[ModbusReaderThread] = None
        self._sampler_thread: Optional[FileSamplerThread] = None
        self._record_file: Optional[str] = None
        self._sample_count = 0
        self._record_count = 0
        self._export_buffer = deque(maxlen=1000)

        self._init_ui()
        self._refresh_serial_ports()

        # Serial port refresh timer
        self._port_timer = QTimer(self)
        self._port_timer.timeout.connect(self._refresh_serial_ports)
        self._port_timer.start(3000)

    def _init_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        layout = QVBoxLayout(central)

        # Tab widget
        self.tabs = QTabWidget()
        layout.addWidget(self.tabs)

        # --- Tab 1: Real-time Collection ---
        self.live_tab = QWidget()
        self._build_live_tab()
        self.tabs.addTab(self.live_tab, "Real-time Collection")

        # --- Tab 2: File Sampling ---
        self.sample_tab = QWidget()
        self._build_sample_tab()
        self.tabs.addTab(self.sample_tab, "File Sampling")

        # Status bar
        self.status_label = QLabel("Ready")
        self.statusBar().addWidget(self.status_label)

    # ========== Live Tab ==========
    def _build_live_tab(self):
        layout = QVBoxLayout(self.live_tab)

        # --- Serial Configuration ---
        config_group = QGroupBox("Serial Port Configuration")
        cfg = QGridLayout()
        cfg.setSpacing(8)

        cfg.addWidget(QLabel("Port:"), 0, 0)
        self.port_combo = QComboBox()
        self.port_combo.setMinimumWidth(140)
        cfg.addWidget(self.port_combo, 0, 1)
        self.refresh_btn = QPushButton("Refresh")
        self.refresh_btn.clicked.connect(self._refresh_serial_ports)
        cfg.addWidget(self.refresh_btn, 0, 2)

        cfg.addWidget(QLabel("Baud:"), 0, 3)
        self.baud_combo = QComboBox()
        for b in [4800, 9600, 19200, 38400, 57600, 115200]:
            self.baud_combo.addItem(str(b))
        self.baud_combo.setCurrentText(str(DEFAULT_BAUD))
        cfg.addWidget(self.baud_combo, 0, 4)

        cfg.addWidget(QLabel("Parity:"), 1, 0)
        self.parity_combo = QComboBox()
        self.parity_combo.addItems(['N', 'E', 'O'])
        self.parity_combo.setCurrentText(DEFAULT_PARITY)
        cfg.addWidget(self.parity_combo, 1, 1)

        cfg.addWidget(QLabel("Slave ID:"), 1, 2)
        self.slave_spin = QSpinBox()
        self.slave_spin.setRange(1, 247)
        self.slave_spin.setValue(DEFAULT_SLAVE)
        cfg.addWidget(self.slave_spin, 1, 3)

        config_group.setLayout(cfg)
        layout.addWidget(config_group)

        # --- Recording Controls ---
        rec_group = QGroupBox("Recording")
        rec_layout = QHBoxLayout()

        rec_layout.addWidget(QLabel("Interval (min):"))
        self.interval_spin = QSpinBox()
        self.interval_spin.setRange(
            SAMPLE_INTERVAL_MIN, SAMPLE_INTERVAL_MAX)
        self.interval_spin.setValue(SAMPLE_INTERVAL_DEF)
        rec_layout.addWidget(self.interval_spin)

        self.record_btn = QPushButton("Start Recording")
        self.record_btn.setCheckable(True)
        self.record_btn.clicked.connect(self._toggle_recording)
        rec_layout.addWidget(self.record_btn)

        rec_layout.addStretch()
        rec_group.setLayout(rec_layout)
        layout.addWidget(rec_group)

        # --- Connect/Disconnect ---
        conn_layout = QHBoxLayout()
        self.connect_btn = QPushButton("Connect & Start Monitoring")
        self.connect_btn.clicked.connect(self._toggle_connection)
        conn_layout.addWidget(self.connect_btn)
        conn_layout.addStretch()
        layout.addLayout(conn_layout)

        # --- Data Display ---
        self.live_display = QTextEdit()
        self.live_display.setReadOnly(True)
        self.live_display.setFont(QFont("Consolas", 10))
        layout.addWidget(self.live_display)

    # ========== Sample Tab ==========
    def _build_sample_tab(self):
        layout = QVBoxLayout(self.sample_tab)

        # --- File Selection ---
        file_group = QGroupBox("Input Data File")
        f_layout = QHBoxLayout()
        self.file_path_label = QLabel("Drop a TXT file here or click Browse")
        self.file_path_label.setFrameStyle(QFrame.Panel | QFrame.Sunken)
        self.file_path_label.setMinimumHeight(40)
        self.file_path_label.setAlignment(Qt.AlignCenter)
        self.file_path_label.setStyleSheet(
            "background-color: #2d2d2d; border: 2px dashed #555; border-radius: 4px;")
        f_layout.addWidget(self.file_path_label)
        self.browse_btn = QPushButton("Browse...")
        self.browse_btn.clicked.connect(self._browse_file)
        f_layout.addWidget(self.browse_btn)
        file_group.setLayout(f_layout)
        layout.addWidget(file_group)

        # --- Sampling Controls ---
        samp_group = QGroupBox("Sampling Parameters")
        s_layout = QHBoxLayout()
        s_layout.addWidget(QLabel("Sample Interval (min):"))
        self.sample_interval_spin = QSpinBox()
        self.sample_interval_spin.setRange(
            SAMPLE_INTERVAL_MIN, SAMPLE_INTERVAL_MAX)
        self.sample_interval_spin.setValue(SAMPLE_INTERVAL_DEF)
        s_layout.addWidget(self.sample_interval_spin)

        self.sample_btn = QPushButton("Start Sampling")
        self.sample_btn.clicked.connect(self._toggle_sampling)
        s_layout.addWidget(self.sample_btn)

        s_layout.addStretch()
        samp_group.setLayout(s_layout)
        layout.addWidget(samp_group)

        # --- Progress ---
        self.progress_label = QLabel("")
        layout.addWidget(self.progress_label)

        # --- Sample Output ---
        self.sample_display = QTextEdit()
        self.sample_display.setReadOnly(True)
        self.sample_display.setFont(QFont("Consolas", 10))
        layout.addWidget(self.sample_display)

        # --- Export ---
        exp_layout = QHBoxLayout()
        self.export_btn = QPushButton("Export Sampled Data")
        self.export_btn.clicked.connect(self._export_sampled_data)
        self.export_btn.setEnabled(False)
        exp_layout.addWidget(self.export_btn)
        exp_layout.addStretch()
        layout.addLayout(exp_layout)

    # ==================== Drag & Drop ====================
    def dragEnterEvent(self, event: QDragEnterEvent):
        if event.mimeData().hasUrls():
            event.acceptProposedAction()

    def dropEvent(self, event: QDropEvent):
        for url in event.mimeData().urls():
            filepath = url.toLocalFile()
            if filepath.lower().endswith('.txt'):
                self.file_path_label.setText(filepath)
                self.tabs.setCurrentIndex(1)

    # ==================== Serial Port Management ====================
    def _refresh_serial_ports(self):
        current = self.port_combo.currentText()
        self.port_combo.clear()
        ports = serial.tools.list_ports.comports()
        for port in ports:
            label = f"{port.device} - {port.description}"
            self.port_combo.addItem(label, port.device)
        if not self.port_combo.count():
            self.port_combo.addItem("(No ports found)")
        else:
            idx = self.port_combo.findText(current,
                                           Qt.MatchFlag.MatchStartsWith if hasattr(Qt.MatchFlag, 'MatchStartsWith') else Qt.MatchStartsWith)
            if idx >= 0:
                self.port_combo.setCurrentIndex(idx)

    # ==================== Live Monitoring ====================
    def _toggle_connection(self):
        if self._reader_thread and self._reader_thread.isRunning():
            self._disconnect()
        else:
            self._connect()

    def _connect(self):
        if self.port_combo.currentIndex() < 0:
            QMessageBox.warning(self, "Warning", "No serial port selected")
            return
        port_data = self.port_combo.currentData()
        if not port_data:
            # No real port, enter file playback mode
            self._enter_playback_mode()
            return
        port = port_data
        baud = int(self.baud_combo.currentText())
        parity = self.parity_combo.currentText()
        slave = self.slave_spin.value()

        self._reader_thread = ModbusReaderThread(
            port=port, baud=baud, parity=parity,
            bytesize=DEFAULT_BYTES, stopbits=DEFAULT_STOP,
            slave=slave, interval_ms=500
        )
        self._reader_thread.data_ready.connect(self._on_live_data)
        self._reader_thread.error_occurred.connect(self._on_live_error)
        self._reader_thread.start()

        self.connect_btn.setText("Disconnect")
        self.record_btn.setEnabled(True)
        self.status_label.setText(f"Connected: {port}")

    def _disconnect(self):
        if self._reader_thread:
            if self.record_btn.isChecked():
                self._toggle_recording()
            self._reader_thread.stop()
            self._reader_thread = None
        self.connect_btn.setText("Connect & Start Monitoring")
        self.record_btn.setEnabled(False)
        self.status_label.setText("Disconnected")

    def _enter_playback_mode(self):
        """Enter file playback mode when no serial port available."""
        filepath, _ = QFileDialog.getOpenFileName(
            self, "Select Data File for Playback",
            "", "Text Files (*.txt);;All Files (*)"
        )
        if not filepath:
            return
        self.file_path_label.setText(filepath)
        self.tabs.setCurrentIndex(1)
        self.status_label.setText(
            "No serial port available - switched to File Sampling mode")

    def _on_live_data(self, data: list):
        dt_str = data[0]
        channels = data[1:-1]
        cold = data[-1]

        ch_str = " | ".join(
            [f"CH{i+1}: {v:6.1f}°C" for i, v in enumerate(channels)])
        line = f"[{dt_str}]  {ch_str}  |  Cold Junction: {cold:.1f}°C"

        self.live_display.append(line)

        # Auto-scroll
        cursor = self.live_display.textCursor()
        cursor.movePosition(QTextCursor.MoveOperation.End)
        self.live_display.setTextCursor(cursor)

        # Recording
        if self.record_btn.isChecked():
            self._write_record(dt_str, channels, cold)
            self._record_count += 1

    def _on_live_error(self, msg: str):
        self.live_display.append(
            f"[ERROR] {datetime.datetime.now():%H:%M:%S} - {msg}")

    # ==================== Recording ====================
    def _toggle_recording(self):
        if self.record_btn.isChecked():
            # Start recording
            ts = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
            filename = f"{FILE_PREFIX}live_{ts}.txt"
            self._record_file = os.path.join(DATA_DIR, filename)
            self._record_count = 0
            self.record_btn.setText("Stop Recording")
            self.live_display.append(
                f"[REC] Started recording to: {filename}")
        else:
            # Stop recording
            self.record_btn.setText("Start Recording")
            self.live_display.append(
                f"[REC] Stopped. {self._record_count} samples recorded.")

    def _write_record(self, dt_str: str, channels: list, cold: float):
        if not self._record_file:
            return
        ch_vals = ",".join([f"{v:.1f}" for v in channels])
        line = f"{dt_str},{ch_vals},{cold:.1f}\n"
        self._export_buffer.append(line)
        if len(self._export_buffer) >= 100:
            self._flush_record_buffer()

    def _flush_record_buffer(self):
        if not self._record_file or not self._export_buffer:
            return
        with open(self._record_file, 'a', encoding='utf-8') as f:
            while self._export_buffer:
                f.write(self._export_buffer.popleft())

    def closeEvent(self, event):
        self._flush_record_buffer()
        if self._reader_thread:
            self._reader_thread.stop()
        if self._sampler_thread:
            self._sampler_thread.stop()
        event.accept()

    # ==================== File Sampling ====================
    def _browse_file(self):
        filepath, _ = QFileDialog.getOpenFileName(
            self, "Select Data File", "", "Text Files (*.txt);;All Files (*)"
        )
        if filepath:
            self.file_path_label.setText(filepath)

    def _toggle_sampling(self):
        if self._sampler_thread and self._sampler_thread.isRunning():
            self._sampler_thread.stop()
            self._sampler_thread = None
            self.sample_btn.setText("Start Sampling")
            return

        filepath = self.file_path_label.text()
        if not filepath or not os.path.isfile(filepath):
            QMessageBox.warning(self, "Warning", "Please select a valid TXT file")
            return

        interval = self.sample_interval_spin.value()
        self._sample_count = 0
        self.sample_display.clear()
        self.export_btn.setEnabled(True)

        self._sampler_thread = FileSamplerThread(filepath, interval)
        self._sampler_thread.sample_ready.connect(self._on_sample_data)
        self._sampler_thread.progress.connect(self._on_sample_progress)
        self._sampler_thread.finished.connect(self._on_sample_finished)
        self._sampler_thread.start()

        self.sample_btn.setText("Stop Sampling")

    def _on_sample_data(self, line: str):
        self._sample_count += 1
        self.sample_display.append(f"[#{self._sample_count}] {line}")
        self._export_buffer.append(line + "\n")

    def _on_sample_progress(self, current: int, total: int):
        self.progress_label.setText(
            f"Processing: {current}/{total} samples")

    def _on_sample_finished(self):
        self.sample_btn.setText("Start Sampling")
        self.progress_label.setText(
            f"Complete. {self._sample_count} samples extracted.")
        self._sampler_thread = None
        self._flush_sampled_data()

    def _flush_sampled_data(self):
        if not self._export_buffer:
            return
        ts = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        filename = f"{FILE_PREFIX}sampled_{ts}.txt"
        filepath = os.path.join(DATA_DIR, filename)
        with open(filepath, 'w', encoding='utf-8') as f:
            while self._export_buffer:
                f.write(self._export_buffer.popleft())

    def _export_sampled_data(self):
        ts = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        filename = f"{FILE_PREFIX}export_{ts}.txt"
        filepath, _ = QFileDialog.getSaveFileName(
            self, "Export Sampled Data",
            os.path.join(DATA_DIR, filename),
            "Text Files (*.txt)"
        )
        if not filepath:
            return
        content = self.sample_display.toPlainText()
        with open(filepath, 'w', encoding='utf-8') as f:
            f.write(content)
        QMessageBox.information(
            self, "Exported", f"Data exported to:\n{filepath}")


# ==================== Entry Point ====================
def main():
    app = QApplication(sys.argv)
    app.setStyle("Fusion")

    # Dark theme palette
    palette = QPalette()
    palette.setColor(QPalette.ColorRole.Window, QColor(45, 45, 45))
    palette.setColor(QPalette.ColorRole.WindowText, QColor(220, 220, 220))
    palette.setColor(QPalette.ColorRole.Base, QColor(30, 30, 30))
    palette.setColor(QPalette.ColorRole.AlternateBase, QColor(45, 45, 45))
    palette.setColor(QPalette.ColorRole.ToolTipBase, QColor(220, 220, 220))
    palette.setColor(QPalette.ColorRole.ToolTipText, QColor(220, 220, 220))
    palette.setColor(QPalette.ColorRole.Text, QColor(220, 220, 220))
    palette.setColor(QPalette.ColorRole.Button, QColor(53, 53, 53))
    palette.setColor(QPalette.ColorRole.ButtonText, QColor(220, 220, 220))
    palette.setColor(QPalette.ColorRole.BrightText, QColor(255, 0, 0))
    palette.setColor(QPalette.ColorRole.Highlight, QColor(42, 130, 218))
    palette.setColor(QPalette.ColorRole.HighlightedText, QColor(255, 255, 255))
    app.setPalette(palette)

    window = ModbusTempLogger()
    window.show()
    sys.exit(app.exec())


if __name__ == '__main__':
    main()
