from serial.tools.list_ports import comports
from qtpy.QtWidgets import (
    QComboBox, QDialog, QFormLayout, QHBoxLayout, QLabel, QPushButton, QVBoxLayout,
)

from ..model import DeviceSession
from ..temperature import FRAMES, RATES
from ..usb import SerialTemperature
from .jobs import Job


class SerialDialog(QDialog):
    def __init__(self, parent, used_ports):
        super().__init__(parent)
        self.setWindowTitle("Connexion série")
        self.setMinimumWidth(470)
        self.session = None
        self._job = None
        self._used_ports = used_ports
        self.ports, self.profiles, self.baud, self.framing = (QComboBox() for _ in range(4))
        for label, mode in (
            ("PID de banc", "bench"),
            ("Arduino historique", "legacy"),
            ("Banc ESPHome NTC", "esphome"),
        ):
            self.profiles.addItem(label, mode)
        self.baud.addItems(list(map(str, RATES)))
        self.framing.addItems(FRAMES)
        self.profiles.currentIndexChanged.connect(self._defaults)
        self._defaults()
        form = QFormLayout()
        self.refresh = QPushButton("Actualiser")
        self.refresh.clicked.connect(self._refresh)
        ports = QHBoxLayout()
        ports.addWidget(self.ports, 1)
        ports.addWidget(self.refresh)
        form.addRow("Port", ports)
        form.addRow("Firmware", self.profiles)
        form.addRow("Débit", self.baud)
        form.addRow("Format", self.framing)
        self.status = QLabel()
        self.status.setWordWrap(True)
        self.status.setProperty("role", "muted")
        buttons = QHBoxLayout()
        cancel = QPushButton("Annuler")
        cancel.clicked.connect(self.reject)
        self.test = QPushButton("Tester la communication")
        self.test.setProperty("accent", True)
        self.test.clicked.connect(self._test)
        self.add = QPushButton("Ajouter")
        self.add.setEnabled(False)
        self.add.clicked.connect(self.accept)
        buttons.addStretch()
        for button in (cancel, self.test, self.add):
            buttons.addWidget(button)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(22, 22, 22, 22)
        layout.setSpacing(15)
        layout.addLayout(form)
        layout.addWidget(self.status)
        layout.addLayout(buttons)
        self._refresh()

    def _defaults(self):
        self.baud.setCurrentText("9600" if self.profiles.currentData() == "legacy" else "115200")
        self.framing.setCurrentText("8N1")

    def _refresh(self):
        self.ports.clear()
        for port in sorted(comports()):
            if port.device not in self._used_ports:
                self.ports.addItem(f"{port.device}  ·  {port.description}", port.device)
        self.test.setEnabled(self.ports.count() > 0)
        self.status.setText("Sélectionnez le port du contrôleur." if self.ports.count() else "Aucun port disponible.")

    def _test(self):
        port = self.ports.currentData()
        if not port:
            return
        mode = self.profiles.currentData()
        baud = int(self.baud.currentText())
        framing = self.framing.currentText()
        self.status.setText("Recherche d’une réponse du contrôleur…")
        for widget in (self.ports, self.profiles, self.baud, self.framing, self.refresh, self.test):
            widget.setEnabled(False)
        self._job = Job.start(lambda: DeviceSession(SerialTemperature(port, mode, baud, framing)), self._tested)

    def _tested(self, session, error):
        self._job = None
        if error:
            self.status.setText(str(error))
            for widget in (self.ports, self.profiles, self.baud, self.framing, self.refresh, self.test):
                widget.setEnabled(True)
            return
        self.session = session
        self.status.setText(f"Communication confirmée · {session.device.profile.name}")
        self.add.setEnabled(True)
        self.add.setFocus()

    def reject(self):
        if self._job is not None:
            return
        if self.session is not None:
            self.session.close()
            self.session = None
        super().reject()
