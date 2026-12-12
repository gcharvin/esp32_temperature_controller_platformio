from pathlib import Path

from qtpy.QtCore import Qt, Signal
from qtpy.QtWidgets import QFileDialog, QHBoxLayout, QLabel, QMessageBox, QPushButton, QVBoxLayout, QWidget

from ..pid_calibration import completed_trial, recommend
from .jobs import Job
from .overview import TemperatureChart

_ACTIVE_PHASES = {
    "pending": "Waiting for the controller to start the trial",
    "baseline": "Recording the baseline with heating off",
    "heating": "Applying the heat pulse",
    "cooling": "Recording cooldown with heating off",
}


class CalibrationTab(QWidget):
    command = Signal(str, dict)

    def __init__(self):
        super().__init__()
        self.active = False
        self._snapshot = None
        self._blocked = False
        self._log = None
        self._key = None
        self._analysis = None
        self._analyzed_key = None
        self._candidate = None
        self._analysis_error = None
        self._recorded_at = None
        self._plotted_key = None

        steps = QLabel(
            "Place the NTC at its final position and wait for a stable temperature. "
            "Stop the PID and leave heating enabled. The controller records a baseline, "
            "applies a limited heat pulse, and records the cooldown."
        )
        steps.setWordWrap(True)
        steps.setProperty("role", "muted")
        self.phase = QLabel()
        self.phase.setTextFormat(Qt.TextFormat.PlainText)
        self.phase.setWordWrap(True)
        self.gains = QLabel()
        self.gains.setWordWrap(True)
        self.result = QLabel()
        self.result.setTextFormat(Qt.TextFormat.PlainText)
        self.result.setWordWrap(True)
        self.chart = TemperatureChart()
        self.chart.setAccessibleName("Heat trial temperature")

        self.run = QPushButton("Run heat trial")
        self.run.setProperty("accent", True)
        self.run.clicked.connect(lambda: self.command.emit("trial_start", {}))
        self.cancel = QPushButton("Cancel trial")
        self.cancel.setProperty("stop", True)
        self.cancel.clicked.connect(lambda: self.command.emit("stop", {}))
        self.save = QPushButton("Save trial log…")
        self.save.clicked.connect(self._save_log)
        self.apply = QPushButton("Apply candidate gains")
        self.apply.clicked.connect(self._apply)
        self.restore = QPushButton("Restore previous gains")
        self.restore.clicked.connect(lambda: self.command.emit("trial_restore", {}))

        controls = QHBoxLayout()
        for button in (self.run, self.cancel, self.save):
            controls.addWidget(button)
        controls.addStretch()
        gains_controls = QHBoxLayout()
        for button in (self.apply, self.restore):
            gains_controls.addWidget(button)
        gains_controls.addStretch()

        layout = QVBoxLayout(self)
        layout.setContentsMargins(10, 12, 10, 0)
        layout.addWidget(steps)
        layout.addLayout(controls)
        layout.addWidget(self.phase)
        layout.addWidget(QLabel("Trial temperature (°C)"))
        layout.addWidget(self.chart, 1)
        layout.addWidget(self.gains)
        layout.addWidget(self.result)
        layout.addLayout(gains_controls)
        self.refresh(None, False)

    def refresh(self, snapshot, blocked):
        self._snapshot, self._blocked = snapshot, blocked
        values = snapshot.values if snapshot else {}
        settings = snapshot.settings if snapshot else {}
        phase = values.get("trial_phase")
        self.active = phase in _ACTIVE_PHASES or values.get("trial_active") is True
        ready = bool(snapshot and phase is not None and not blocked and not self.active and not values.get("running"))
        self.run.setEnabled(ready and snapshot.measurement_valid and settings.get("enabled") is True)
        self.cancel.setEnabled(self.active)
        self.restore.setEnabled(ready and values.get("gain_backup") is True)

        self._key = (snapshot.boot_id, values.get("trial_sequence")) if snapshot and phase is not None else None
        if snapshot and snapshot.trial_log:
            self._log = snapshot.trial_log
        elif self._key and self._key != self._plotted_key:
            self._log = None
        self.save.setEnabled(bool(self._log))

        if self._key is not None and self._key != self._plotted_key:
            self.chart.points.clear()
            self.chart.update()
            self._plotted_key = self._key
            self._recorded_at = None
        if snapshot and self.active and snapshot.received_monotonic != self._recorded_at:
            self.chart.append(snapshot, include_setpoint=False)
            self._recorded_at = snapshot.received_monotonic

        if phase in _ACTIVE_PHASES:
            status = _ACTIVE_PHASES[phase]
        elif snapshot is None:
            status = "Waiting for controller state"
        elif phase is None:
            status = "Update the bench firmware to run heat trials from the console."
        elif phase == "failed":
            status = values.get("trial_message") or "Heat trial stopped"
        elif phase == "complete":
            status = "Heat trial complete"
        elif values.get("running"):
            status = "Stop the PID to start a heat trial"
        elif settings.get("enabled") is not True:
            status = "Enable heating in Operation to run a heat trial"
        elif not snapshot.measurement_valid:
            status = "A valid probe reading is required to run the heat trial"
        else:
            status = "Ready to run a heat trial"
        self.phase.setText(status)

        gains = [settings.get(key) for key in ("kp", "ki", "kd")]
        self.gains.setText("Current gains  " + self._format_gains(*gains) if all(g is not None for g in gains) else "")
        self._update_analysis(phase, ready)

    @staticmethod
    def _format_gains(kp, ki, kd):
        return f"Kp {kp:.1f}    Ki {ki:.3f}    Kd {kd:.2f}"

    def _update_analysis(self, phase, ready):
        current = self._key is not None and self._key == self._analyzed_key
        self.apply.setEnabled(ready and phase == "complete" and current and self._candidate is not None)
        if phase != "complete":
            self.result.clear()
        elif not current:
            self.result.setText("Fitting the thermal response…" if self._log else "No trial log was captured.")
            if self._log and self._analysis is None:
                self._analyzed_key = self._key
                self._candidate = self._analysis_error = None
                log = self._log
                self._analysis = Job.start(lambda: recommend(completed_trial(log)), self._fit_finished)
        elif self._analysis is not None:
            self.result.setText("Fitting the thermal response…")
        elif self._analysis_error:
            self.result.setText(f"No candidate gains. {self._analysis_error}")
        elif self._candidate is not None:
            kp, ki, _, tau, delay, rmse = self._candidate
            formatted = self._format_gains(kp, ki, 0.0)
            self.result.setText(
                f"Candidate gains  {formatted}\n"
                f"Time constant {tau:.1f} s  ·  Delay {delay:.1f} s  ·  Fit error {rmse:.3f} °C"
            )

    def _fit_finished(self, result, error):
        self._analysis = None
        self._candidate, self._analysis_error = result, error
        self.refresh(self._snapshot, self._blocked)

    def _apply(self):
        if not self.apply.isEnabled() or self._candidate is None:
            return
        kp, ki, *_ = self._candidate
        boot, sequence = self._key
        self.command.emit("trial_apply", dict(kp=kp, ki=ki, kd=0.0, boot=boot, trial_sequence=sequence))

    def _save_log(self):
        destination, _ = QFileDialog.getSaveFileName(self, "Save heat trial log", "heat-trial.txt", "Text log (*.txt)")
        if destination and self._log:
            try:
                Path(destination).write_text(self._log + "\n", encoding="utf-8")
            except OSError as error:
                QMessageBox.warning(self, "Could not save trial log", str(error))
