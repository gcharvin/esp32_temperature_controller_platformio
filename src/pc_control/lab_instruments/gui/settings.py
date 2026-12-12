from qtpy.QtCore import QSignalBlocker, Signal, Qt
from qtpy.QtWidgets import (
    QAbstractSpinBox, QCheckBox, QComboBox, QDoubleSpinBox, QFormLayout, QHBoxLayout, QLabel,
    QLineEdit, QPushButton, QScrollArea, QSpinBox, QVBoxLayout, QWidget,
)


class SettingRow(QWidget):
    apply = Signal(str, object)

    def __init__(self, spec):
        super().__init__()
        self.spec = spec
        self.current = None
        self._secret_configured = False
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        kind = spec.kind
        if kind in ("number", "int"):
            self.editor = QSpinBox() if kind == "int" else QDoubleSpinBox()
            if kind == "number":
                self.editor.setDecimals(spec.decimals)
            self.editor.setRange(*spec.limits)
            self.editor.setSuffix(f" {spec.unit}" if spec.unit else "")
            self.editor.setButtonSymbols(QAbstractSpinBox.ButtonSymbols.NoButtons)
            self.editor.valueChanged.connect(self._buttons)
        elif kind == "bool":
            self.editor = QCheckBox("Activé")
            self.editor.toggled.connect(self._buttons)
        elif spec.choices:
            self.editor = QComboBox()
            self.editor.addItems(spec.choices)
            self.editor.currentTextChanged.connect(self._buttons)
        elif kind == "readonly":
            self.editor = QLabel("—")
        else:
            self.editor = QLineEdit()
            self.editor.setMaxLength(63 if kind == "secret" else 32)
            self.editor.textEdited.connect(self._buttons)
        layout.addWidget(self.editor, 1)
        if kind in ("number", "int", "baud", "choice"):
            self.editor.setMaximumWidth(185)
            layout.addStretch(2)
        self.save = QPushButton("Appliquer")
        self.save.setVisible(kind != "readonly")
        self.save.clicked.connect(lambda: self.apply.emit(spec.key, self.value()))
        layout.addWidget(self.save)
        self.clear = QPushButton("Effacer")
        self.clear.setVisible(kind == "secret")
        self.clear.clicked.connect(lambda: self.apply.emit(spec.key, ""))
        layout.addWidget(self.clear)
        if kind == "secret":
            self.editor.setEchoMode(QLineEdit.EchoMode.Password)
        self.ready = False
        self.setEnabled(False)

    def value(self):
        kind = self.spec.kind
        if kind in ("number", "int"):
            return self.editor.value()
        if kind == "bool":
            return self.editor.isChecked()
        if self.spec.choices:
            text = self.editor.currentText()
            return int(text) if kind == "baud" else text
        return self.editor.text()

    def _buttons(self):
        self.save.setEnabled(self.ready and self.value() != self.current)
        self.clear.setEnabled(self.ready and self._secret_configured)

    def refresh(self, settings, allowed, reset=False):
        key, kind = self.spec.key, self.spec.kind
        if kind == "readonly":
            value = settings.get(key)
            self.editor.setText(f"{value} {self.spec.unit}" if value is not None else "—")
            self.setEnabled(True)
            return
        target = settings.get(key + "_set" if kind == "secret" else key)
        self.ready = allowed and target is not None
        self.setEnabled(self.ready)
        dirty = self.current is not None and self.value() != self.current
        with QSignalBlocker(self.editor):
            if kind == "secret":
                if reset:
                    self.editor.clear()
                self.editor.setPlaceholderText("Mot de passe enregistré" if target else "Aucun mot de passe")
                self._secret_configured = bool(target)
                self.current = ""
                self._buttons()
                return
            if target is not None and (not dirty or reset):
                if kind in ("number", "int"):
                    self.editor.setValue(target)
                elif kind == "bool":
                    self.editor.setChecked(target)
                elif self.spec.choices:
                    self.editor.setCurrentText(str(target))
                else:
                    self.editor.setText(target)
            self.current = target
        self._buttons()


class SettingsTab(QScrollArea):
    def __init__(self, specs, header=None):
        super().__init__()
        specs = tuple(specs)
        self.setWidgetResizable(True)
        self.setFrameShape(QScrollArea.Shape.NoFrame)
        self.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        content = QWidget()
        layout = QVBoxLayout(content)
        if header is not None:
            layout.addWidget(header)
        form = QFormLayout()
        form.setFieldGrowthPolicy(QFormLayout.FieldGrowthPolicy.ExpandingFieldsGrow)
        form.setVerticalSpacing(9)
        self.rows = {spec.key: SettingRow(spec) for spec in specs}
        for spec in specs:
            form.addRow(spec.label, self.rows[spec.key])
        layout.addLayout(form)
        layout.addStretch()
        self.setWidget(content)
