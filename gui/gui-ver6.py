import sys
import csv
import math
import struct
import zlib
from datetime import datetime, timedelta
import serial
import serial.tools.list_ports
from PySide6.QtWidgets import (QApplication, QMainWindow, QWidget, QHBoxLayout,
                               QVBoxLayout, QCheckBox, QLabel, QComboBox,
                               QSpinBox, QRadioButton, QPushButton, QProgressBar,
                               QGroupBox, QFrame, QFileDialog, QMessageBox)
from PySide6.QtCore import Qt, QObject, QThread, Signal, QTimer
import pyqtgraph as pg

BAUDRATE = 115200

# Quantity bits - must match the MASK_* values in main.c
MASK_TEMP = 0x01
MASK_HUM = 0x02
MASK_PRESS = 0x04

# External flash log page - must match Log_Page_t in main.c
FLASH_PAGE_SIZE = 264
FLASH_PAGE_MAGIC = 0xA55A
FLASH_RECORDS_PER_PAGE = 20
FLASH_PAGE_RETRIES = 3          # requests of one damaged / missing page
FLASH_LINE_TIMEOUT_MS = 3000    # no flash line for this long -> repair / give up


def local_now_secs():
    """Local wall-clock time in seconds since 1970 (sent to the STM32 RTC)."""
    now = datetime.now().astimezone()
    return int(now.timestamp() + now.utcoffset().total_seconds())


def decode_flash_page(raw):
    """Checks and decodes one 264-byte log page.

    Returns (page dict, "") or (None, error text). The CRC-32 was calculated
    by the MCU when the page was written, so a good CRC means that the data is
    unchanged in the flash, on the SPI bus and on the UART.
    """
    if len(raw) != FLASH_PAGE_SIZE:
        return None, "hossz"
    magic, count, flags, seq, start_epoch = struct.unpack_from("<HBBII", raw, 0)
    (crc,) = struct.unpack_from("<I", raw, 260)
    if magic != FLASH_PAGE_MAGIC:
        return None, "magic"
    if not 1 <= count <= FLASH_RECORDS_PER_PAGE:
        return None, "count"
    if zlib.crc32(raw[:260]) != crc:
        return None, "CRC"
    records = [struct.unpack_from("<Ihhi", raw, 12 + 12 * i) for i in range(count)]
    return {"flags": flags, "seq": seq, "start_epoch": start_epoch, "records": records}, ""


class SerialReader(QObject):
    """Reads the serial port in a separate thread and emits a signal for every received line."""
    data_received = Signal(float, float, float, float, int)   # time [s], T [degC], H [%rH], P [hPa], RTC epoch
    measurement_ended = Signal()
    line_received = Signal(str)   # every other line (OK, FULL, FINFO, P, FEND, ...)
    finished = Signal()

    def __init__(self, ser):
        super().__init__()
        self.ser = ser
        self._running = True

    def run(self):
        # The lines are assembled here: readline() with a timeout can return
        # half a line, which would break the long flash page lines.
        buf = b""
        while self._running:
            try:
                buf += self.ser.read(self.ser.in_waiting or 1)
            except serial.SerialException:
                break
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode(errors="ignore").strip()
                if line:
                    self.handle_line(line)
        self.finished.emit()

    def handle_line(self, line):
        if line.startswith("D,"):
            # D,<time_ms>,<T*100>,<H*100>,<P*100>,<rtc_epoch>
            parts = line.split(",")
            if len(parts) in (5, 6):
                try:
                    t = int(parts[1]) / 1000.0
                    temp = int(parts[2]) / 100.0
                    hum = int(parts[3]) / 100.0
                    press = int(parts[4]) / 100.0
                    epoch = int(parts[5]) if len(parts) == 6 else 0   # RTC time, 0 = not set
                except ValueError:
                    return
                self.data_received.emit(t, temp, hum, press, epoch)
        elif line == "END":
            self.measurement_ended.emit()
        else:
            self.line_received.emit(line)

    def stop(self):
        self._running = False


class EnvironmentalMonitorApp(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Környezeti Monitorozó")
        self.resize(1100, 700)

        self.ser = None
        self.reader = None
        self.full_reported = False
        self.reader_thread = None
        self.active_mask = 0
        self.clear_data()

        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QHBoxLayout(central_widget)

        left_panel = QFrame()
        left_panel.setFrameShape(QFrame.StyledPanel)
        left_panel.setMaximumWidth(400)
        left_layout = QVBoxLayout(left_panel)

        # 0. Serial port connection (ST-LINK Virtual COM Port)
        conn_group = QGroupBox("Kapcsolat")
        conn_layout = QHBoxLayout()
        self.combo_port = QComboBox()
        self.btn_refresh = QPushButton("Frissít")
        self.btn_connect = QPushButton("Csatlakozás")
        conn_layout.addWidget(self.combo_port, stretch=1)
        conn_layout.addWidget(self.btn_refresh)
        conn_layout.addWidget(self.btn_connect)
        conn_group.setLayout(conn_layout)
        left_layout.addWidget(conn_group)

        # 1. Selection of the quantities
        sensor_group = QGroupBox("Mérni kívánt mennyiségek")
        sensor_layout = QHBoxLayout()
        self.cb_temp = QCheckBox("Hőmérséklet")
        self.cb_humidity = QCheckBox("Páratartalom")
        self.cb_pressure = QCheckBox("Nyomás")
        self.cb_temp.setChecked(True)
        sensor_layout.addWidget(self.cb_temp)
        sensor_layout.addWidget(self.cb_humidity)
        sensor_layout.addWidget(self.cb_pressure)
        sensor_group.setLayout(sensor_layout)
        left_layout.addWidget(sensor_group)

        # 2. Measurement duration (0 min 0 s = until the Stop button)
        duration_group = QGroupBox("Mérés időtartama (0 = Stop gombig)")
        duration_layout = QHBoxLayout()
        self.spin_min = QSpinBox()
        self.spin_min.setSuffix(" min")
        self.spin_min.setRange(0, 1440)
        self.spin_sec = QSpinBox()
        self.spin_sec.setSuffix(" s")
        self.spin_sec.setRange(0, 59)
        self.spin_sec.setValue(30)
        duration_layout.addWidget(QLabel("Idő:"))
        duration_layout.addWidget(self.spin_min)
        duration_layout.addWidget(self.spin_sec)
        duration_group.setLayout(duration_layout)
        left_layout.addWidget(duration_group)

        # 3. Measurement interval (in ms, not Hz, because of the one-shot measurements)
        sampling_group = QGroupBox("Mérés időköze")
        sampling_layout = QHBoxLayout()
        self.spin_interval = QSpinBox()
        self.spin_interval.setSuffix(" ms")
        self.spin_interval.setRange(200, 3600000)
        self.spin_interval.setSingleStep(100)
        self.spin_interval.setValue(1000)
        sampling_layout.addWidget(QLabel("Időköz:"))
        sampling_layout.addWidget(self.spin_interval)
        sampling_group.setLayout(sampling_layout)
        left_layout.addWidget(sampling_group)

        # 4. Start / Stop
        run_layout = QHBoxLayout()
        self.btn_start = QPushButton("Mérés indítása")
        self.btn_stop = QPushButton("Leállítás")
        self.btn_start.setMinimumHeight(40)
        self.btn_stop.setMinimumHeight(40)
        self.btn_start.setEnabled(False)
        self.btn_stop.setEnabled(False)
        run_layout.addWidget(self.btn_start)
        run_layout.addWidget(self.btn_stop)
        left_layout.addLayout(run_layout)

        self.label_status = QLabel("Nincs kapcsolat")
        left_layout.addWidget(self.label_status)

        # 5. Handling of a full flash memory (sent with the START command)
        flash_mode_group = QGroupBox("Memória megtelése esetén")
        flash_mode_layout = QVBoxLayout()
        self.radio_stop = QRadioButton("Álljon le a mérés")
        self.radio_overwrite = QRadioButton("Korábbi mérések felülírása elölről")
        self.radio_stop.setChecked(True)
        flash_mode_layout.addWidget(self.radio_stop)
        flash_mode_layout.addWidget(self.radio_overwrite)
        flash_mode_group.setLayout(flash_mode_layout)
        left_layout.addWidget(flash_mode_group)

        # 6. Flash operations: download (with CRC check) and erase
        flash_ops_group = QGroupBox("Flash műveletek")
        flash_ops_layout = QVBoxLayout()
        flash_btn_layout = QHBoxLayout()
        self.btn_read_flash = QPushButton("Adatok lekérése")
        self.btn_clear_flash = QPushButton("Törlés")
        self.btn_read_flash.setEnabled(False)
        self.btn_clear_flash.setEnabled(False)
        flash_btn_layout.addWidget(self.btn_read_flash)
        flash_btn_layout.addWidget(self.btn_clear_flash)
        self.label_flash = QLabel("Flash: -")
        flash_ops_layout.addLayout(flash_btn_layout)
        flash_ops_layout.addWidget(self.label_flash)
        flash_ops_group.setLayout(flash_ops_layout)
        left_layout.addWidget(flash_ops_group)

        # 7. CSV export
        self.btn_save_csv = QPushButton("Mentés CSV-be")
        self.btn_save_csv.setMinimumHeight(40)
        left_layout.addWidget(self.btn_save_csv)

        # 8. Progress bar (measurement progress)
        self.progress_bar = QProgressBar()
        self.progress_bar.setValue(0)
        self.progress_bar.setFormat("%p%")
        left_layout.addWidget(self.progress_bar)

        left_layout.addStretch()

        # Right side: three separate plots (different scales: degC, %rH, hPa)
        right_panel = QFrame()
        right_panel.setFrameShape(QFrame.StyledPanel)
        right_layout = QVBoxLayout(right_panel)

        pg.setConfigOption('background', 'w')
        pg.setConfigOption('foreground', 'k')

        self.plot_area = pg.GraphicsLayoutWidget()
        self.plot_temp = self.plot_area.addPlot(row=0, col=0, title="Hőmérséklet",
                                                axisItems={'bottom': pg.DateAxisItem(utcOffset=0)})
        self.plot_hum = self.plot_area.addPlot(row=1, col=0, title="Páratartalom",
                                               axisItems={'bottom': pg.DateAxisItem(utcOffset=0)})
        self.plot_press = self.plot_area.addPlot(row=2, col=0, title="Nyomás",
                                                 axisItems={'bottom': pg.DateAxisItem(utcOffset=0)})
        # Date axes show the RTC clock time (utcOffset=0: the RTC already holds local time)
        self.plot_temp.setLabel('left', '°C')
        self.plot_hum.setLabel('left', '%rH')
        self.plot_press.setLabel('left', 'hPa')
        self.plot_press.setLabel('bottom', 'Idő')
        for p in (self.plot_temp, self.plot_hum, self.plot_press):
            p.showGrid(x=True, y=True)
        # The x axes are linked in link_x_axes() at every measurement start,
        # always to a plot that actually receives data

        self.curve_temp = self.plot_temp.plot(pen=pg.mkPen(color='r', width=2))
        self.curve_hum = self.plot_hum.plot(pen=pg.mkPen(color='b', width=2))
        self.curve_press = self.plot_press.plot(pen=pg.mkPen(color='g', width=2))

        right_layout.addWidget(self.plot_area)

        main_layout.addWidget(left_panel, stretch=1)
        main_layout.addWidget(right_panel, stretch=3)

        # Signals
        self.btn_refresh.clicked.connect(self.refresh_ports)
        self.btn_connect.clicked.connect(self.toggle_connection)
        self.btn_start.clicked.connect(self.start_measurement)
        self.btn_stop.clicked.connect(self.stop_measurement)
        self.btn_save_csv.clicked.connect(self.save_to_csv)
        self.btn_read_flash.clicked.connect(self.read_flash)
        self.btn_clear_flash.clicked.connect(self.erase_flash)

        # Flash download state
        self.flash_busy = False         # download or erase running
        self.dl_timer = QTimer(self)    # watchdog: no answer from the MCU
        self.dl_timer.setSingleShot(True)
        self.dl_timer.timeout.connect(self.on_dl_timeout)

        self.refresh_ports()

    # ---------------- Serial port ----------------

    def refresh_ports(self):
        self.combo_port.clear()
        for port in serial.tools.list_ports.comports():
            self.combo_port.addItem(f"{port.device} - {port.description}", port.device)
            if "STLink" in port.description or "STM" in port.description:
                self.combo_port.setCurrentIndex(self.combo_port.count() - 1)

    def toggle_connection(self):
        if self.ser is None:
            port = self.combo_port.currentData()
            if port is None:
                return
            try:
                self.ser = serial.Serial(port, BAUDRATE, timeout=0.1)
            except serial.SerialException as e:
                QMessageBox.critical(self, "Hiba", f"Nem sikerült megnyitni: {e}")
                self.ser = None
                return

            # Start the reader thread
            self.reader_thread = QThread()
            self.reader = SerialReader(self.ser)
            self.reader.moveToThread(self.reader_thread)
            self.reader_thread.started.connect(self.reader.run)
            self.reader.finished.connect(self.reader_thread.quit)
            self.reader.data_received.connect(self.on_data)
            self.reader.measurement_ended.connect(self.on_measurement_ended)
            self.reader.line_received.connect(self.on_line)
            self.reader_thread.start()

            # Set the STM32 RTC to the PC clock, then ask for the flash state
            self.ser.write(f"TIME {local_now_secs()}\n".encode())
            QTimer.singleShot(300, self.request_flash_info)

            self.btn_connect.setText("Bontás")
            self.btn_start.setEnabled(True)
            self.btn_read_flash.setEnabled(True)
            self.btn_clear_flash.setEnabled(True)
            self.label_status.setText(f"Csatlakozva: {port}")
        else:
            self.disconnect_serial()

    def disconnect_serial(self):
        if self.ser is None:
            return
        try:
            self.ser.write(b"STOP\n")
        except serial.SerialException:
            pass
        self.reader.stop()
        self.reader_thread.quit()
        self.reader_thread.wait()
        self.ser.close()
        self.ser = None
        self.dl_timer.stop()
        self.flash_busy = False
        self.btn_connect.setText("Csatlakozás")
        self.btn_start.setEnabled(False)
        self.btn_stop.setEnabled(False)
        self.btn_read_flash.setEnabled(False)
        self.btn_clear_flash.setEnabled(False)
        self.label_status.setText("Nincs kapcsolat")
        self.label_flash.setText("Flash: -")

    # ---------------- Measurement control ----------------

    def start_measurement(self):
        mask = 0
        if self.cb_temp.isChecked():
            mask |= MASK_TEMP
        if self.cb_humidity.isChecked():
            mask |= MASK_HUM
        if self.cb_pressure.isChecked():
            mask |= MASK_PRESS
        if mask == 0:
            QMessageBox.warning(self, "Figyelem", "Válassz legalább egy mennyiséget!")
            return

        # Clear the previous data FIRST: clear_data() also resets duration_s
        self.clear_data()
        self.active_mask = mask
        self.link_x_axes()
        interval_ms = self.spin_interval.value()
        self.duration_s = self.spin_min.value() * 60 + self.spin_sec.value()

        self.update_curves()
        self.progress_bar.setValue(0)

        # Re-sync the RTC (e.g. after an MCU reset), then start:
        # START <mask> <interval_ms> <duration_s> <full_mode>
        # full_mode: 0 = stop when the flash is full, 1 = overwrite the oldest data
        full_mode = 1 if self.radio_overwrite.isChecked() else 0
        self.full_reported = False
        self.ser.write(f"TIME {local_now_secs()}\n".encode())
        self.ser.write(f"START {mask} {interval_ms} {self.duration_s} {full_mode}\n".encode())

        self.btn_start.setEnabled(False)
        self.btn_stop.setEnabled(True)
        self.btn_read_flash.setEnabled(False)
        self.btn_clear_flash.setEnabled(False)
        self.label_status.setText("Mérés folyamatban...")

    def stop_measurement(self):
        if self.ser is not None:
            self.ser.write(b"STOP\n")

    def on_data(self, t, temp, hum, press, epoch):
        # Real time of the sample: RTC time at start + elapsed time.
        # If the RTC was not set (epoch = 0), the PC clock is used instead.
        if self.t0_epoch is None:
            self.t0_epoch = (epoch if epoch else local_now_secs()) - t
        self.x_data.append(self.t0_epoch + t)
        self.t_data.append(t)
        self.temp_data.append(temp)
        self.hum_data.append(hum)
        self.press_data.append(press)
        self.update_curves()
        if self.duration_s > 0:
            self.progress_bar.setValue(min(100, int(100 * t / self.duration_s)))

    def on_measurement_ended(self):
        connected = self.ser is not None
        self.btn_start.setEnabled(connected)
        self.btn_stop.setEnabled(False)
        self.btn_read_flash.setEnabled(connected)
        self.btn_clear_flash.setEnabled(connected)
        self.progress_bar.setValue(100)
        if self.full_reported:
            self.label_status.setText(f"Mérés vége: a flash megtelt ({len(self.t_data)} minta)")
        else:
            self.label_status.setText(f"Mérés vége ({len(self.t_data)} minta)")
        # The MCU writes the last (partial) page right after END
        QTimer.singleShot(500, self.request_flash_info)

    def clear_data(self):
        self.t_data, self.temp_data, self.hum_data, self.press_data = [], [], [], []
        self.duration_s = 0
        self.x_data = []        # x axis: RTC-based time [s since 1970]
        self.t0_epoch = None    # RTC time at measurement start

    def link_x_axes(self):
        """Links the x axes of the selected plots to the first selected plot.

        A plot without data cannot follow the data with its x range, so it
        must never be the master of the link.
        """
        plots = [(MASK_TEMP, self.plot_temp),
                 (MASK_HUM, self.plot_hum),
                 (MASK_PRESS, self.plot_press)]
        selected = [plot for mask, plot in plots if self.active_mask & mask]

        for _, plot in plots:
            plot.setXLink(None)            # remove the previous links
        for plot in selected[1:]:
            plot.setXLink(selected[0])     # master: first selected plot
        for plot in selected:
            plot.enableAutoRange()         # follow the data again (also after a manual zoom)

    def update_curves(self):
        # Only the curves of the selected quantities are shown.
        # connect="finite": NaN values (quantity not measured in that part
        # of the flash data) leave a gap in the curve.
        self.curve_temp.setData(self.x_data if self.active_mask & MASK_TEMP else [],
                                self.temp_data if self.active_mask & MASK_TEMP else [],
                                connect="finite")
        self.curve_hum.setData(self.x_data if self.active_mask & MASK_HUM else [],
                               self.hum_data if self.active_mask & MASK_HUM else [],
                               connect="finite")
        self.curve_press.setData(self.x_data if self.active_mask & MASK_PRESS else [],
                                 self.press_data if self.active_mask & MASK_PRESS else [],
                                 connect="finite")

    # ---------------- Other messages of the MCU ----------------

    def on_line(self, line):
        if line == "FULL":
            self.full_reported = True
            self.label_status.setText("A flash megtelt - a mérés leáll")
        elif line.startswith("FINFO,"):
            self.on_flash_info(line)
        elif line.startswith("EPROG,"):
            parts = line.split(",")
            if len(parts) == 3 and parts[1].isdigit() and parts[2].isdigit() and int(parts[2]) > 0:
                self.progress_bar.setValue(int(100 * int(parts[1]) / int(parts[2])))
                self.label_status.setText(f"Flash törlése: {parts[1]}/{parts[2]} blokk")
        elif line == "ERASED":
            self.flash_busy = False
            self.label_status.setText("A flash törölve")
            self.progress_bar.setValue(100)
            self.set_flash_buttons(True)
            self.request_flash_info()
        elif line == "FERR":
            self.on_flash_error()
        elif line.startswith(("FBEGIN,", "P,", "FEND,")):
            self.on_flash_download_line(line)

    # ---------------- External flash ----------------

    def request_flash_info(self):
        if self.ser is not None and not self.flash_busy:
            self.ser.write(b"INFO\n")

    def on_flash_info(self, line):
        # FINFO,<ok>,<valid pages>,<all pages>,<records>,<corrupt pages>,<status>,<write errors>
        p = line.split(",")
        if len(p) != 8 or not all(x.isdigit() for x in p[1:]):
            return
        ok, pages, total, records, corrupt, status, werr = (int(x) for x in p[1:])
        if not ok:
            self.label_flash.setText(f"Flash: nem található (státusz: 0x{status:02X})")
            return
        text = f"Flash: {pages}/{total} lap ({100 * pages / total:.1f}%), {records} minta"
        if corrupt or werr:
            text += f"\nhibás lap: {corrupt}, írási hiba: {werr}"
        self.label_flash.setText(text)

    def set_flash_buttons(self, enabled):
        connected = self.ser is not None
        self.btn_read_flash.setEnabled(enabled and connected)
        self.btn_clear_flash.setEnabled(enabled and connected)
        self.btn_start.setEnabled(enabled and connected)

    def erase_flash(self):
        if self.ser is None:
            return
        answer = QMessageBox.question(self, "Flash törlése",
                                      "Biztosan törlöd a flash-ben tárolt összes mérést?")
        if answer != QMessageBox.Yes:
            return
        self.flash_busy = True
        self.set_flash_buttons(False)
        self.progress_bar.setValue(0)
        self.label_status.setText("Flash törlése...")
        self.ser.write(b"ERASE\n")

    def read_flash(self):
        """Downloads all stored pages (DUMP), then asks again for every
        missing or damaged page (PAGE <idx>)."""
        if self.ser is None:
            return
        self.flash_busy = True
        self.set_flash_buttons(False)
        self.progress_bar.setValue(0)
        self.label_status.setText("Flash letöltése...")
        self.dl_total = None        # number of pages (from FBEGIN)
        self.dl_pages = {}          # index -> decoded page (only CRC-checked pages)
        self.dl_expected = 0        # next page index during the DUMP
        self.dl_phase = "dump"      # "dump" -> "repair" -> done
        self.dl_repair = []         # indices to ask for again
        self.dl_attempts = {}       # index -> number of requests
        self.dl_current = None      # index asked with PAGE
        self.ser.write(b"DUMP\n")
        self.dl_timer.start(FLASH_LINE_TIMEOUT_MS)

    def on_flash_download_line(self, line):
        if not self.flash_busy or self.dl_phase not in ("dump", "repair"):
            return
        self.dl_timer.start(FLASH_LINE_TIMEOUT_MS)
        parts = line.split(",")

        if parts[0] == "FBEGIN":
            if len(parts) == 3 and parts[1].isdigit():
                self.dl_total = int(parts[1])
            return

        if parts[0] == "FEND":
            if self.dl_phase == "dump":
                self.start_repair()
            return

        # P,<idx>,<528 hex characters>
        if len(parts) != 3 or not parts[1].isdigit() or len(parts[2]) != 2 * FLASH_PAGE_SIZE:
            return                  # damaged line: the page is asked for again later
        idx = int(parts[1])
        try:
            page, _ = decode_flash_page(bytes.fromhex(parts[2]))
        except ValueError:
            page = None

        if self.dl_phase == "dump":
            # The pages come in order. A larger index means lost lines (or a
            # damaged index): those pages and this one are asked for again.
            if idx == self.dl_expected and page is not None:
                self.dl_pages[idx] = page
            if idx >= self.dl_expected:
                self.dl_expected = idx + 1
            if self.dl_total:
                self.progress_bar.setValue(int(100 * len(self.dl_pages) / self.dl_total))
                self.label_status.setText(f"Flash letöltése: {len(self.dl_pages)}/{self.dl_total} lap")
        elif idx == self.dl_current:
            if page is not None:
                self.dl_pages[idx] = page
            self.next_repair()

    def on_flash_error(self):
        if self.flash_busy and getattr(self, "dl_phase", None) == "repair":
            self.next_repair()                     # this page could not be sent
        elif self.flash_busy:
            self.dl_timer.stop()
            self.flash_busy = False
            self.dl_phase = None
            self.set_flash_buttons(True)
            self.label_status.setText("Flash hiba: nem elérhető vagy mérés fut")

    def on_dl_timeout(self):
        if not self.flash_busy:
            return
        if self.dl_phase == "dump":
            self.start_repair()                    # FEND was lost
        elif self.dl_phase == "repair":
            self.next_repair()                     # no answer to PAGE

    def start_repair(self):
        if self.dl_total is None:                  # FBEGIN lost: use what we have
            self.dl_total = max(self.dl_pages.keys(), default=-1) + 1
        self.dl_phase = "repair"
        self.dl_repair = [i for i in range(self.dl_total) if i not in self.dl_pages]
        self.dl_current = None
        self.next_repair()

    def next_repair(self):
        # Ask for the next missing page (each page max. FLASH_PAGE_RETRIES times)
        while self.dl_repair:
            idx = self.dl_repair[0]
            if idx in self.dl_pages or self.dl_attempts.get(idx, 0) >= FLASH_PAGE_RETRIES:
                self.dl_repair.pop(0)
                continue
            self.dl_attempts[idx] = self.dl_attempts.get(idx, 0) + 1
            self.dl_current = idx
            self.label_status.setText(f"Hibás/hiányzó lap újrakérése: {idx}")
            self.ser.write(f"PAGE {idx}\n".encode())
            self.dl_timer.start(FLASH_LINE_TIMEOUT_MS)
            return
        self.finish_download()

    def finish_download(self):
        self.dl_timer.stop()
        self.dl_phase = None
        self.flash_busy = False
        self.set_flash_buttons(True)
        bad = self.dl_total - len(self.dl_pages)

        # Chronological order by the page sequence number of the MCU
        pages = sorted(self.dl_pages.values(), key=lambda pg: pg["seq"])
        self.clear_data()
        mask = 0
        for pg in pages:
            flags = pg["flags"]
            mask |= flags
            for t_ms, t100, h100, p100 in pg["records"]:
                t = t_ms / 1000.0
                # Real time: RTC time of the START + nominal sample time
                self.x_data.append(pg["start_epoch"] + t)
                self.t_data.append(t)
                self.temp_data.append(t100 / 100.0 if flags & MASK_TEMP else math.nan)
                self.hum_data.append(h100 / 100.0 if flags & MASK_HUM else math.nan)
                self.press_data.append(p100 / 100.0 if flags & MASK_PRESS else math.nan)
        self.active_mask = mask
        self.link_x_axes()
        self.update_curves()
        self.progress_bar.setValue(100)

        text = f"Flash letöltve: {len(pages)} lap, {len(self.t_data)} minta"
        if bad:
            text += f", {bad} lap hibás (CRC) - kihagyva"
            QMessageBox.warning(self, "Flash letöltés",
                                f"{bad} lapot többszöri kérésre sem sikerült hibátlanul (CRC) "
                                f"letölteni, ezek kimaradtak.")
        self.label_status.setText(text)

    # ---------------- Export ----------------

    def save_to_csv(self):
        if not self.t_data:
            QMessageBox.information(self, "Mentés", "Nincs menthető adat.")
            return
        filename, _ = QFileDialog.getSaveFileName(self, "Adatok mentése", "", "CSV Fájlok (*.csv)")
        if not filename:
            return
        header = ["datum_ido", "ido_s"]
        # Date/time column from the RTC based time axis
        dates = [(datetime(1970, 1, 1) + timedelta(seconds=x)).strftime("%Y-%m-%d %H:%M:%S")
                 for x in self.x_data]
        cols = [dates, self.t_data]
        if self.active_mask & MASK_TEMP:
            header.append("homerseklet_C")
            cols.append(self.temp_data)
        if self.active_mask & MASK_HUM:
            header.append("paratartalom_rH")
            cols.append(self.hum_data)
        if self.active_mask & MASK_PRESS:
            header.append("nyomas_hPa")
            cols.append(self.press_data)
        with open(filename, "w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f, delimiter=";")
            writer.writerow(header)
            for row in zip(*cols):
                writer.writerow(["" if isinstance(v, float) and math.isnan(v) else v for v in row])
        self.label_status.setText(f"Mentve: {filename}")

    def closeEvent(self, event):
        self.disconnect_serial()
        event.accept()


if __name__ == "__main__":
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    window = EnvironmentalMonitorApp()
    window.show()
    sys.exit(app.exec())
