from collections import deque

from qtpy.QtCore import QPointF, QRectF, Qt
from qtpy.QtGui import QColor, QPainter, QPainterPath, QPen
from qtpy.QtWidgets import QFrame, QHBoxLayout, QLabel, QVBoxLayout, QWidget


class TemperatureChart(QWidget):
    def __init__(self):
        super().__init__()
        self.setMinimumHeight(190)
        self.points = deque(maxlen=240)

    def append(self, state, *, include_setpoint=True):
        measured = state.values.get("temperature_c") if state.measurement_valid else None
        target = state.values.get("setpoint_c") if include_setpoint else None
        self.points.append((state.received_monotonic, measured, target))
        self.update()

    def gap(self):
        if self.points and self.points[-1][1:] != (None, None):
            self.points.append((self.points[-1][0], None, None))
            self.update()

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        area = QRectF(self.rect()).adjusted(49, 16, -16, -30)
        if not self.points or area.width() <= 0:
            return
        numbers = [value for point in self.points for value in point[1:] if value is not None]
        if not numbers:
            return
        upper = max(numbers) + 0.5
        lower = min(numbers) - 0.5
        end = self.points[-1][0]
        start = min(end - 30, self.points[0][0])
        for i in range(5):
            y = area.top() + i * area.height() / 4
            painter.setPen(QColor("#e2e8f0"))
            painter.drawLine(QPointF(area.left(), y), QPointF(area.right(), y))
            painter.setPen(QColor("#64748b"))
            painter.drawText(QPointF(3, y + 4), f"{upper - i * (upper - lower) / 4:.1f}")
        painter.drawText(QPointF(area.left(), area.bottom() + 21), f"−{round(end - start)} s")
        painter.drawText(QPointF(area.right() - 13, area.bottom() + 21), "0 s")
        for index, color in ((2, "#9472d5"), (1, "#2764d8")):
            path = QPainterPath()
            active = False
            for stamp, measured, target in self.points:
                value = (measured, target)[index - 1]
                if value is None:
                    active = False
                    continue
                x = area.left() + (stamp - start) * area.width() / (end - start)
                y = area.bottom() - (value - lower) * area.height() / (upper - lower)
                if active:
                    path.lineTo(x, y)
                else:
                    path.moveTo(x, y)
                    active = True
            painter.setPen(QPen(QColor(color), 2))
            painter.drawPath(path)


class Overview(QWidget):
    def __init__(self):
        super().__init__()
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 7, 0, 0)
        layout.setSpacing(13)
        cards = QHBoxLayout()
        self.values = {}
        for key, name, suffix in (
            ("temperature_c", "NTC temperature", "°C"),
            ("setpoint_c", "Active setpoint", "°C"),
            ("output_percent", "Requested heater output", "%"),
        ):
            frame = QFrame()
            frame.setProperty("card", True)
            group = QVBoxLayout(frame)
            group.setContentsMargins(16, 13, 16, 13)
            caption = QLabel(name)
            caption.setProperty("role", "muted")
            value = QLabel("—")
            value.setProperty("role", "metric")
            self.values[key] = (value, suffix)
            group.addWidget(caption)
            group.addWidget(value)
            cards.addWidget(frame, 1)
        layout.addLayout(cards)

        frame = QFrame()
        frame.setProperty("card", True)
        group = QVBoxLayout(frame)
        group.setContentsMargins(16, 13, 16, 9)
        title = QLabel("Temperature history")
        title.setProperty("role", "section")
        legend = QLabel('<span style="color:#2764d8">●</span> Measured &nbsp; '
                        '<span style="color:#9472d5">●</span> Setpoint')
        group.addWidget(title)
        group.addWidget(legend)
        self.chart = TemperatureChart()
        group.addWidget(self.chart, 1)
        layout.addWidget(frame, 1)
        self.detail = QLabel()
        self.detail.setTextFormat(Qt.TextFormat.PlainText)
        self.detail.setProperty("role", "muted")
        self.detail.setWordWrap(True)
        layout.addWidget(self.detail)

    def refresh(self, state):
        for key, (label, suffix) in self.values.items():
            value = state.values.get(key) if state else None
            if key == "temperature_c" and state and not state.measurement_valid:
                value = None
            label.setText(f"{value:.1f} {suffix}" if isinstance(value, (int, float)) else "—")
        if state is None:
            self.chart.gap()
            self.detail.setText("Measurement unavailable")
            return
        extras = [str(state.values.get("message", ""))]
        for key, label, unit in (("ambient_c", "Ambient", "°C"), ("ntc_mv", "NTC voltage", "mV")):
            if isinstance(value := state.values.get(key), (int, float)):
                extras.append(f"{label} {value:.1f} {unit}")
        age = state.age()
        extras.append(f"Estimated sample age ≤ {age:.2f} s" if age is not None else "Host receipt time")
        self.detail.setText("  ·  ".join(filter(None, extras)))
        self.chart.append(state)


class PropertiesOverview(QLabel):
    """Basic readout for instruments without a dedicated measurement widget."""

    def __init__(self):
        super().__init__()
        self.setTextFormat(Qt.TextFormat.PlainText)
        self.setAlignment(Qt.AlignmentFlag.AlignTop | Qt.AlignmentFlag.AlignLeft)
        self.setWordWrap(True)

    def refresh(self, state):
        if state is None:
            self.setText("No data available")
        else:
            self.setText("\n".join(f"{key}    {value}" for key, value in state.values.items()))
