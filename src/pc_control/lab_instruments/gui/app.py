from __future__ import annotations

import argparse
import sys
from functools import partial

from qtpy.QtCore import QLocale, Qt, QSignalBlocker, QTimer
from qtpy.QtWidgets import (
    QApplication, QFrame, QHBoxLayout, QLabel, QListWidget, QListWidgetItem, QMainWindow,
    QMessageBox, QPushButton, QStackedWidget, QTabWidget, QVBoxLayout, QWidget,
)

from .. import __version__
from ..model import DeviceSession
from ..temperature import SimulatedTemperature
from .about import APP_NAME, AboutDialog
from .calibration import CalibrationTab
from .connection import SerialDialog
from .jobs import Job
from .overview import Overview, PropertiesOverview
from .settings import SettingsTab

STYLE = """
QMainWindow, QDialog { background: #f3f6fb; }
QWidget { color: #172541; font: 10pt "Segoe UI"; }
QLabel[role="muted"] { color: #51627c; }
QLabel[role="section"] { font-size: 15pt; font-weight: 600; }
QLabel[role="metric"] { font-size: 27pt; font-weight: 650; color: #172c54; }
QLabel[role="error"] { color: #a12632; }
QLabel[role="status"] { color: #136653; }
QFrame[card="true"] { background: white; border: 1px solid #dfe6f0; border-radius: 12px; }
QPushButton { background: white; border: 1px solid #d3dded; border-radius: 7px; padding: 6px 12px; }
QPushButton:hover { background: #eaf1ff; border-color: #9ab5ea; }
QPushButton[accent="true"]:enabled { color: white; background: #255bc2; border-color: #255bc2; font-weight: 600; }
QPushButton[accent="true"]:hover { background: #16499e; }
QPushButton[stop="true"]:enabled { color: #9b2231; background: #fff3f4; border-color: #f0c4ca; }
QPushButton:disabled { color: #63748d; background: #e9eef5; border-color: #e2e8f0; }
QLineEdit, QComboBox, QSpinBox, QDoubleSpinBox {
    background: white; border: 1px solid #cbd6e7; border-radius: 6px; padding: 5px 8px; min-height: 18px;
}
QLineEdit:focus, QComboBox:focus, QSpinBox:focus, QDoubleSpinBox:focus {
    border-color: #255bc2;
}
QLineEdit:disabled, QComboBox:disabled, QSpinBox:disabled, QDoubleSpinBox:disabled { background: #eaf0f6; }
QFrame#rail { background: #122240; }
QFrame#rail QLabel { color: #ecf2ff; }
QFrame#rail QLabel[role="muted"] { color: #b7c8e6; }
QListWidget { background: transparent; color: #eef4ff; border: none; outline: none; }
QListWidget::item { padding: 10px 12px; margin-bottom: 4px; border-radius: 7px; }
QListWidget::item:hover { background: #1d365e; }
QListWidget::item:selected { background: #294b82; color: white; }
QTabBar::tab { padding: 8px 15px; color: #445674; border-bottom: 2px solid transparent; }
QTabBar::tab:selected { border-bottom-color: #255bc2; color: #1e50a7; font-weight: 600; }
QTabWidget::pane { border: none; border-top: 1px solid #d7e1ee; }
QScrollArea, QScrollArea > QWidget > QWidget { background: transparent; }
"""


class InstrumentPanel(QWidget):
    """Embeddable Qt widget for an instrument with a shared session."""

    def __init__(self, session, overview_factory=None):
        super().__init__()
        self.session = session
        self.job = None
        self.snapshot = None
        self._reset_key = None
        self._pending = None
        self._success_message = ""
        self._notice = ""
        self._error = None
        device = session.device
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        title = QLabel(device.profile.name)
        title.setProperty("role", "section")
        layout.addWidget(title)
        self.status = QLabel("Reading instrument…")
        self.status.setTextFormat(Qt.TextFormat.PlainText)
        self.status.setWordWrap(True)
        layout.addWidget(self.status)
        self.tabs = QTabWidget()
        if overview_factory is None:
            overview_factory = Overview if device.profile.kind == "temperature" else PropertiesOverview
        self.overview = overview_factory()
        self.tabs.addTab(self.overview, "Live view")
        self.rows = {}
        self.actions = {}
        self._control_actions = {}
        self._pid_hint = None
        self.calibration = None
        self.network = QLabel()
        self.network.setTextFormat(Qt.TextFormat.PlainText)
        self.network.setProperty("role", "muted")
        self.network.setWordWrap(True)
        groups = dict.fromkeys(spec.group for spec in device.profile.settings)
        for group in groups:
            header = None
            if group in ("Control", "Operation") and device.profile.pid_actions:
                header = self._pid_bar(group)
            elif group == "Network":
                header = self.network
            tab = SettingsTab((item for item in device.profile.settings if item.group == group), header)
            for field in tab.rows.values():
                field.apply.connect(self._write)
            self.rows.update(tab.rows)
            self.tabs.addTab(tab, group)
        if device.profile.kind == "temperature" and device.profile.pid_actions:
            self.calibration = CalibrationTab()
            self.calibration.command.connect(self._calibration_action)
            self.tabs.addTab(self.calibration, "PID calibration")
        layout.addWidget(self.tabs, 1)
        self.timer = QTimer(self)
        self.timer.setInterval(850)
        self.timer.timeout.connect(self.poll)
        self.timer.start()
        self.poll()

    def _pid_bar(self, group):
        on_control_tab = group == "Control"
        actions = self._control_actions if on_control_tab else self.actions
        header = QWidget()
        layout = QHBoxLayout(header)
        layout.setContentsMargins(0, 0, 0, 6)
        for operation, label, style in (("start", "Start PID", "accent"), ("stop", "Stop PID", "stop")):
            button = QPushButton(label)
            button.setProperty(style, True)
            button.clicked.connect(partial(self._action, operation))
            actions[operation] = button
            layout.addWidget(button)
        if on_control_tab:
            self._pid_hint = QLabel()
            self._pid_hint.setWordWrap(True)
            self._pid_hint.setProperty("role", "muted")
            layout.addWidget(self._pid_hint)
        layout.addStretch()
        return header

    def poll(self):
        if self.job is None:
            self.job = Job.start(self.session.read, self._finish)

    def test(self):
        def verify():
            self._success_message = "Connection test passed"
            self.poll()
        if self.job is None:
            verify()
        elif self._pending is None:
            self._pending = verify

    def _write(self, key, value):
        if self.job is not None:
            if self._pending is None:
                self._pending = partial(self._write, key, value)
            return
        self._reset_key = key
        self._success_message = "Setting saved"
        self.job = Job.start(lambda: self.session.write(key, value), self._finish)
        self._controls()

    def _action(self, operation):
        if self.job is not None:
            if operation == "stop" or self._pending is None:
                self._pending = partial(self._action, operation)
            return

        def execute():
            self.session.action(operation)
            return self.session.read()

        self._success_message = "Command acknowledged"
        self.job = Job.start(execute, self._finish)
        self._controls()

    def _calibration_action(self, operation, args):
        if operation == "stop":
            self._action(operation)
            return
        if self.job is not None:
            if self._pending is None:
                self._pending = partial(self._calibration_action, operation, args)
            return

        def execute():
            self.session.action(operation, **args)
            return self.session.read()

        self._success_message = {
            "trial_start": "Heat trial requested",
            "trial_apply": "Candidate gains saved. Start the PID to validate them.",
            "trial_restore": "Previous PID gains restored",
        }[operation]
        self.job = Job.start(execute, self._finish)
        self._controls()

    def _finish(self, snapshot, error):
        self.job = None
        reset, self._reset_key = self._reset_key, None
        if not error and self._success_message:
            self._notice = self._success_message
        self._success_message = ""
        if error:
            self.snapshot = None
            self._notice = ""
            self._error = str(error)
            self.overview.refresh(None)
        elif snapshot is not None:
            self.snapshot = snapshot
            self._error = None
            self.overview.refresh(snapshot)
        self._controls(reset=reset if not error else None)
        if self._pending is not None:
            pending, self._pending = self._pending, None
            pending()

    def _controls(self, reset=None):
        snapshot = self.snapshot
        readings = snapshot.values if snapshot else {}
        settings = snapshot.settings if snapshot else {}
        busy = self.session.busy
        running = readings.get("running") is True
        if self.calibration:
            self.calibration.refresh(snapshot, busy or bool(self._success_message and self.job))
        calibrating = bool(self.calibration and self.calibration.active)
        for key, row in self.rows.items():
            allowed = snapshot is not None and not busy and not calibrating and self._reset_key is None
            allowed &= not (running and row.spec.stopped_only)
            if key in ("setpoint", "Setpoint") and "max_temperature" in settings:
                with QSignalBlocker(row.editor):
                    row.editor.setMaximum(settings["max_temperature"] - 1)
            row.refresh(settings, allowed, reset == key)
        can_start = bool(settings.get("enabled")) and not running and not busy and not calibrating and self.job is None
        for buttons in (self.actions, self._control_actions):
            if buttons:
                buttons["start"].setEnabled(can_start)
        if self._pid_hint is not None:
            hint = ""
            if running and not (busy or calibrating):
                hint = "Stop the PID to edit gains and probe settings."
            elif snapshot is not None and not (running or busy or calibrating):
                hint = "PID stopped"
            self._pid_hint.setText(hint)
        self.status.setProperty("role", "error" if self._error else "status")
        self.status.style().unpolish(self.status)
        self.status.style().polish(self.status)
        if self._notice == "Heat trial requested":
            phase = readings.get("trial_phase")
            if phase == "complete":
                self._notice = "Heat trial complete"
            elif phase == "failed":
                self._notice = str(readings.get("trial_message") or "Heat trial stopped")
        status = "Acquisition running" if busy else "Heat trial in progress" if calibrating else self._notice
        message = self._error or status
        if not message:
            message = "Connected" if snapshot else "Reading instrument…"
        self.status.setText(message)
        wifi = readings.get("wifi_ip") or "—"
        ap = readings.get("ap_ip") or "—"
        sta_mac = readings.get("wifi_mac", "—")
        ap_mac = readings.get("ap_mac", "—")
        notice = readings.get("network_notice")
        self.network.setText(f"Station  {wifi}  ·  {sta_mac}\nAccess point  {ap}  ·  {ap_mac}"
                             + (f"\n{notice}" if notice else ""))

    def can_close(self):
        return self.job is None and not self.session.busy and not (self.calibration and self.calibration.active)

    def shutdown(self):
        self.timer.stop()
        self.session.close()


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle(APP_NAME)
        self.setLocale(QLocale(QLocale.Language.English))
        self.resize(1080, 680)
        self.setMinimumSize(820, 560)
        self.panels = []
        root = QWidget()
        layout = QHBoxLayout(root)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)
        rail = QFrame(objectName="rail")
        rail.setFixedWidth(224)
        nav = QVBoxLayout(rail)
        nav.setSpacing(10)
        nav.setContentsMargins(15, 23, 15, 20)
        brand = QLabel(APP_NAME)
        brand.setProperty("role", "section")
        nav.addWidget(brand)
        subtitle = QLabel("Local workstation")
        subtitle.setProperty("role", "muted")
        nav.addWidget(subtitle)
        nav.addSpacing(12)
        connect = QPushButton("Serial connection…")
        connect.setProperty("accent", True)
        connect.clicked.connect(self._connect)
        nav.addWidget(connect)
        self.devices = QListWidget()
        self.devices.currentRowChanged.connect(self._select)
        nav.addWidget(self.devices, 1)
        self.simulate = QPushButton("Open simulator")
        self.simulate.clicked.connect(self.open_demo)
        nav.addWidget(self.simulate)
        layout.addWidget(rail)
        body = QVBoxLayout()
        body.setContentsMargins(24, 19, 24, 20)
        top = QHBoxLayout()
        top.addStretch()
        self.test = QPushButton("Test connection")
        self.test.clicked.connect(lambda: self._active().test())
        self.disconnect = QPushButton("Disconnect")
        self.disconnect.clicked.connect(self._disconnect)
        for button in (self.test, self.disconnect):
            button.setEnabled(False)
            top.addWidget(button)
        about = QPushButton("About…")
        about.clicked.connect(self._show_about)
        top.addWidget(about)
        body.addLayout(top)
        self.stack = QStackedWidget()
        empty = QLabel("Connect a serial instrument or open the simulator.")
        empty.setWordWrap(True)
        empty.setAlignment(Qt.AlignmentFlag.AlignCenter)
        empty.setProperty("role", "muted")
        self.stack.addWidget(empty)
        body.addWidget(self.stack, 1)
        layout.addLayout(body, 1)
        self.setCentralWidget(root)
        self.setStyleSheet(STYLE)

    def _active(self):
        return self.panels[self.devices.currentRow()]

    def _select(self, row):
        self.stack.setCurrentIndex(row + 1)
        self.test.setEnabled(row >= 0)
        self.disconnect.setEnabled(row >= 0)

    def _connect(self):
        dialog = SerialDialog(self, {panel.session.device.name for panel in self.panels})
        if dialog.exec() and dialog.session is not None:
            self.add_session(dialog.session)

    def _show_about(self):
        AboutDialog(self).exec()

    def add_session(self, session, overview_factory=None):
        panel = InstrumentPanel(session, overview_factory)
        self.panels.append(panel)
        self.stack.addWidget(panel)
        item = QListWidgetItem(session.device.name)
        item.setToolTip(session.device.profile.name)
        self.devices.addItem(item)
        self.devices.setCurrentItem(item)
        return panel

    def open_demo(self):
        self.add_session(DeviceSession(SimulatedTemperature()))
        self.simulate.setEnabled(False)

    def _disconnect(self):
        row = self.devices.currentRow()
        panel = self.panels[row]
        if not panel.can_close():
            QMessageBox.information(self, "Instrument busy", "Wait for the current read or acquisition to finish.")
            return
        panel.shutdown()
        self.panels.pop(row)
        self.devices.takeItem(row)
        self.stack.removeWidget(panel)
        panel.deleteLater()
        self._select(self.devices.currentRow())
        self.simulate.setEnabled(not any(isinstance(p.session.device, SimulatedTemperature) for p in self.panels))

    def closeEvent(self, event):
        if any(not panel.can_close() for panel in self.panels):
            event.ignore()
            self.statusBar().showMessage("Instrument busy. Try closing the window after the read or acquisition finishes.", 4000)
            return
        for panel in self.panels:
            panel.shutdown()
        super().closeEvent(event)


def main(argv=None):
    args = argparse.ArgumentParser(description="Python instrument console")
    args.add_argument("--demo", action="store_true", help="open the temperature simulator on startup")
    args.add_argument("--version", action="version", version=f"{APP_NAME} {__version__}")
    options = args.parse_args(argv)
    app = QApplication(sys.argv[:1])
    app.setApplicationName(APP_NAME)
    app.setStyle("Fusion")
    window = MainWindow()
    if options.demo:
        window.open_demo()
    window.show()
    return app.exec()
