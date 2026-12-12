from importlib.resources import files

from qtpy.QtWidgets import QDialog, QHBoxLayout, QLabel, QPushButton, QTextBrowser, QVBoxLayout

from .. import __version__

APP_NAME = "Instrument Console"


class AboutDialog(QDialog):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowTitle(f"About {APP_NAME}")
        self.resize(540, 430)
        self.setMinimumSize(430, 310)

        title = QLabel(APP_NAME)
        title.setProperty("role", "section")
        version = QLabel(f"Version {__version__}")
        version.setProperty("role", "muted")
        notes = QTextBrowser()
        notes.setMarkdown(files("lab_instruments").joinpath("RELEASE_NOTES.md").read_text(encoding="utf-8"))
        notes.setAccessibleName("Release notes")

        close = QPushButton("Close")
        close.setDefault(True)
        close.clicked.connect(self.accept)
        actions = QHBoxLayout()
        actions.addStretch()
        actions.addWidget(close)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(22, 18, 22, 18)
        layout.setSpacing(10)
        layout.addWidget(title)
        layout.addWidget(version)
        layout.addWidget(notes, 1)
        layout.addLayout(actions)
        close.setFocus()
