from __future__ import annotations

import argparse
import sys
from functools import partial

from qtpy.QtCore import Qt, QSignalBlocker, QTimer
from qtpy.QtWidgets import (
    QApplication, QFrame, QHBoxLayout, QLabel, QListWidget, QListWidgetItem, QMainWindow,
    QMessageBox, QPushButton, QStackedWidget, QTabWidget, QVBoxLayout, QWidget,
)

from ..model import DeviceSession
from ..temperature import SimulatedTemperature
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
    """Widget embarquable dans une application Qt avec une session partagée."""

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
        self.status = QLabel("Lecture de l’instrument…")
        self.status.setTextFormat(Qt.TextFormat.PlainText)
        self.status.setWordWrap(True)
        layout.addWidget(self.status)
        self.tabs = QTabWidget()
        if overview_factory is None:
            overview_factory = Overview if device.profile.kind == "temperature" else PropertiesOverview
        self.overview = overview_factory()
        self.tabs.addTab(self.overview, "Vue en direct")
        self.rows = {}
        self.actions = {}
        self.network = QLabel()
        self.network.setTextFormat(Qt.TextFormat.PlainText)
        self.network.setProperty("role", "muted")
        self.network.setWordWrap(True)
        groups = dict.fromkeys(spec.group for spec in device.profile.settings)
        for group in groups:
            header = None
            if group == "Opération" and device.profile.pid_actions:
                header = QWidget()
                bar = QHBoxLayout(header)
                bar.setContentsMargins(0, 0, 0, 6)
                for op, label in (("start", "Démarrer le PID"), ("stop", "Arrêter le PID")):
                    button = QPushButton(label)
                    button.setProperty("stop" if op == "stop" else "accent", True)
                    button.clicked.connect(partial(self._action, op))
                    self.actions[op] = button
                    bar.addWidget(button)
                bar.addStretch()
            if group == "Réseau":
                header = self.network
            tab = SettingsTab((item for item in device.profile.settings if item.group == group), header)
            for field in tab.rows.values():
                field.apply.connect(self._write)
            self.rows.update(tab.rows)
            self.tabs.addTab(tab, group)
        layout.addWidget(self.tabs, 1)
        self.timer = QTimer(self)
        self.timer.setInterval(850)
        self.timer.timeout.connect(self.poll)
        self.timer.start()
        self.poll()

    def poll(self):
        if self.job is None:
            self.job = Job.start(self.session.read, self._finish)

    def test(self):
        def verify():
            self._success_message = "Test de communication réussi"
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
        self._success_message = "Réglage enregistré"
        self.job = Job.start(lambda: self.session.write(key, value), self._finish)
        self._controls()

    def _action(self, operation):
        if self.job is not None:
            if operation == "stop" or self._pending is None:
                self._pending = partial(self._action, operation)
            return
        self._success_message = "Commande reçue"
        self.job = Job.start(lambda: self.session.action(operation), self._finish)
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
        for key, row in self.rows.items():
            allowed = snapshot is not None and not busy and self._reset_key is None
            allowed &= not (running and row.spec.stopped_only)
            if key in ("setpoint", "Setpoint") and "max_temperature" in settings:
                with QSignalBlocker(row.editor):
                    row.editor.setMaximum(settings["max_temperature"] - 1)
            row.refresh(settings, allowed, reset == key)
        if self.actions:
            self.actions["start"].setEnabled(
                bool(settings.get("enabled")) and not running and not busy and self.job is None
            )
            self.actions["stop"].setEnabled(True)
        self.status.setProperty("role", "error" if self._error else "status")
        self.status.style().unpolish(self.status)
        self.status.style().polish(self.status)
        message = self._error or ("Acquisition en cours" if busy else self._notice)
        if not message:
            message = "Liaison active" if snapshot else "Lecture de l’instrument…"
        self.status.setText(message)
        wifi = readings.get("wifi_ip") or "—"
        ap = readings.get("ap_ip") or "—"
        sta_mac = readings.get("wifi_mac", "—")
        ap_mac = readings.get("ap_mac", "—")
        notice = readings.get("network_notice")
        self.network.setText(f"Station  {wifi}  ·  {sta_mac}\nPoint d’accès  {ap}  ·  {ap_mac}"
                             + (f"\n{notice}" if notice else ""))

    def can_close(self):
        return self.job is None and not self.session.busy

    def shutdown(self):
        self.timer.stop()
        self.session.close()


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Pupitre des instruments")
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
        brand = QLabel("Pupitre instruments")
        brand.setProperty("role", "section")
        nav.addWidget(brand)
        subtitle = QLabel("Poste local")
        subtitle.setProperty("role", "muted")
        nav.addWidget(subtitle)
        nav.addSpacing(12)
        connect = QPushButton("Connexion série…")
        connect.setProperty("accent", True)
        connect.clicked.connect(self._connect)
        nav.addWidget(connect)
        self.devices = QListWidget()
        self.devices.currentRowChanged.connect(self._select)
        nav.addWidget(self.devices, 1)
        self.simulate = QPushButton("Ouvrir le simulateur")
        self.simulate.clicked.connect(self.open_demo)
        nav.addWidget(self.simulate)
        layout.addWidget(rail)
        body = QVBoxLayout()
        body.setContentsMargins(24, 19, 24, 20)
        top = QHBoxLayout()
        top.addStretch()
        self.test = QPushButton("Tester la communication")
        self.test.clicked.connect(lambda: self._active().test())
        self.disconnect = QPushButton("Déconnecter")
        self.disconnect.clicked.connect(self._disconnect)
        for button in (self.test, self.disconnect):
            button.setEnabled(False)
            top.addWidget(button)
        body.addLayout(top)
        self.stack = QStackedWidget()
        empty = QLabel("Ajoutez un instrument par le port série ou ouvrez le simulateur.")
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
            QMessageBox.information(self, "Instrument occupé", "Attendez la fin de la lecture ou de l’acquisition.")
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
            self.statusBar().showMessage("Instrument occupé. Fermez la fenêtre après la lecture ou l’acquisition.", 4000)
            return
        for panel in self.panels:
            panel.shutdown()
        super().closeEvent(event)


def main(argv=None):
    args = argparse.ArgumentParser(description="Pupitre Python des instruments")
    args.add_argument("--demo", action="store_true", help="ouvrir directement le simulateur thermique")
    options = args.parse_args(argv)
    app = QApplication(sys.argv[:1])
    app.setStyle("Fusion")
    window = MainWindow()
    if options.demo:
        window.open_demo()
    window.show()
    return app.exec()
