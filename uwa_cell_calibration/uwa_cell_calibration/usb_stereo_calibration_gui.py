"""Desktop view for collecting native USB OAK stereo calibration pairs."""
import argparse
import os
from pathlib import Path
import sys

# Avoid loading GTK/GIO modules injected by a Snap-based editor terminal.
for _name in ("GTK_PATH", "GTK_EXE_PREFIX", "GTK_IM_MODULE_FILE", "GIO_MODULE_DIR", "GSETTINGS_SCHEMA_DIR"):
    if "/snap/" in os.environ.get(_name, ""):
        os.environ.pop(_name, None)
# Use the Qt style directly on ROSmini, which has incompatible GTK XSettings schemas.
os.environ.setdefault("QT_QPA_PLATFORMTHEME", "generic")

from python_qt_binding import QtCore, QtGui, QtWidgets


TITLE = "UWA USB Stereo Calibration"
IDLE_STATES = {"disconnected", "busy", "error"}
STATUS = {
    "disconnected": ("Disconnected", "#c2cede", "#293444"),
    "starting": ("Connecting", "#9ce8ff", "#173648"),
    "ready": ("Live", "#a5f3d2", "#17483d"),
    "capturing": ("Capturing pair", "#ffe3a3", "#55431e"),
    "stopping": ("Disconnecting", "#c2cede", "#293444"),
    "busy": ("Camera in use", "#ffe3a3", "#55431e"),
    "error": ("Camera error", "#ffc9bc", "#582f31"),
}
STYLE = """
QMainWindow, QWidget#capturePage {
    background: #101822;
    color: #eef6ff;
}
QLabel, QCheckBox {
    color: #eef6ff;
    font-size: 14px;
}
QLabel#heading {
    font-size: 27px;
    font-weight: 700;
}
QLabel#subheading, QLabel#captureHint, QLabel#cameraSocket {
    color: #afc2d7;
}
QLabel#cameraName {
    font-size: 17px;
    font-weight: 600;
}
QLabel#pairCount {
    font-size: 19px;
    font-weight: 600;
}
QFrame#statusBar, QFrame#cameraPanel {
    background: #192635;
    border: 1px solid #32465d;
    border-radius: 8px;
}
QLabel#operatorMessage {
    color: #d8e6f4;
}
QPushButton {
    background: #233348;
    color: #f1f7ff;
    border: 2px solid #54718d;
    border-radius: 7px;
    min-height: 38px;
    padding: 2px 14px;
    font-size: 14px;
    font-weight: 600;
}
QPushButton:hover {
    background: #2c4661;
}
QPushButton:focus, QCheckBox:focus {
    border: 2px solid #b0e8ff;
}
QPushButton#captureButton {
    background: #83ddff;
    border-color: #83ddff;
    color: #10202d;
    min-width: 140px;
}
QPushButton#captureButton:hover {
    background: #b0ebff;
}
QPushButton:disabled, QPushButton#captureButton:disabled {
    background: #202d3d;
    border-color: #3f5267;
    color: #a4b5c5;
}
QPushButton#captureButton:focus {
    border-color: #f6fbff;
}
"""


class Preview(QtWidgets.QWidget):
    """Fit a live image inside the viewport without growing the layout."""

    def __init__(self, name):
        super().__init__()
        self.setAccessibleName(f"{name} live image")
        self.setMinimumSize(245, 165)
        self.image = QtGui.QPixmap()
        self.rotated = True
        self.board_target = False
        self.placeholder = "Camera disconnected"

    def show_image(self, image):
        self.image = image
        self.update()

    def set_rotated(self, rotated):
        self.rotated = rotated
        self.update()

    def set_board_target(self, visible):
        self.board_target = visible
        self.update()

    def clear(self, message):
        self.image = QtGui.QPixmap()
        self.placeholder = message
        self.update()

    def paintEvent(self, event):
        painter = QtGui.QPainter(self)
        painter.fillRect(self.rect(), QtGui.QColor("#0a131d"))
        if self.image.isNull():
            painter.setPen(QtGui.QColor("#aabed2"))
            painter.drawText(self.rect(), QtCore.Qt.AlignmentFlag.AlignCenter, self.placeholder)
            return

        target = QtCore.QRect(QtCore.QPoint(0, 0), self.image.size())
        target.setSize(target.size().scaled(self.size(), QtCore.Qt.AspectRatioMode.KeepAspectRatio))
        target.moveCenter(self.rect().center())
        painter.setRenderHint(QtGui.QPainter.RenderHint.SmoothPixmapTransform)
        center = QtCore.QRectF(target).center()
        painter.save()
        if self.rotated:
            painter.translate(center)
            painter.rotate(180)
            painter.translate(-center)
        painter.drawPixmap(target, self.image)
        painter.restore()
        if self.board_target:
            radius = target.height() * 0.10
            guide = QtGui.QPainterPath()
            guide.addEllipse(center, radius, radius)
            for axis in (QtCore.QPointF(radius, 0), QtCore.QPointF(0, radius)):
                guide.moveTo(center - axis * 1.3)
                guide.lineTo(center - axis * 0.72)
                guide.moveTo(center + axis * 0.72)
                guide.lineTo(center + axis * 1.3)
            painter.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing)
            for color, width in (("#0a131d", 6), ("#83fbd3", 2.5)):
                painter.setPen(QtGui.QPen(QtGui.QColor(color), width))
                painter.drawPath(guide)


def camera_panel(name, socket, preview):
    panel = QtWidgets.QFrame()
    panel.setObjectName("cameraPanel")
    layout = QtWidgets.QVBoxLayout(panel)
    layout.setContentsMargins(10, 8, 10, 10)
    heading = QtWidgets.QHBoxLayout()
    title = QtWidgets.QLabel(name)
    title.setObjectName("cameraName")
    badge = QtWidgets.QLabel(socket)
    badge.setObjectName("cameraSocket")
    heading.addWidget(title)
    heading.addStretch()
    heading.addWidget(badge)
    layout.addLayout(heading)
    layout.addWidget(preview, 1)
    return panel


class Window(QtWidgets.QMainWindow):
    def __init__(self, session, *, board_target=False):
        super().__init__()
        self.session = session
        self.state = "disconnected"
        self.closing = False
        self.setWindowTitle(TITLE)
        self.resize(1350, 735)
        self.setMinimumSize(660, 435)
        self.setStyleSheet(STYLE)

        page = QtWidgets.QWidget()
        page.setObjectName("capturePage")
        self.setCentralWidget(page)
        layout = QtWidgets.QVBoxLayout(page)
        layout.setContentsMargins(18, 16, 18, 16)
        layout.setSpacing(12)

        heading = QtWidgets.QHBoxLayout()
        name = QtWidgets.QVBoxLayout()
        name.setSpacing(3)
        title = QtWidgets.QLabel("USB OAK stereo capture")
        title.setObjectName("heading")
        subtitle = QtWidgets.QLabel("OAK-D Pro · 1280 × 800 raw mono pairs")
        subtitle.setObjectName("subheading")
        name.addWidget(title)
        name.addWidget(subtitle)
        heading.addLayout(name)
        heading.addStretch()
        self.pair_count = QtWidgets.QLabel("0 pairs saved")
        self.pair_count.setObjectName("pairCount")
        heading.addWidget(self.pair_count)
        layout.addLayout(heading)

        status = QtWidgets.QFrame()
        status.setObjectName("statusBar")
        feedback = QtWidgets.QHBoxLayout(status)
        feedback.setContentsMargins(10, 8, 10, 8)
        self.state_text = QtWidgets.QLabel()
        self.state_text.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
        self.message = QtWidgets.QLabel()
        self.message.setObjectName("operatorMessage")
        self.message.setWordWrap(True)
        self.message.setTextFormat(QtCore.Qt.TextFormat.PlainText)
        self.message.setTextInteractionFlags(QtCore.Qt.TextInteractionFlag.TextSelectableByMouse)
        feedback.addWidget(self.state_text)
        feedback.addWidget(self.message, 1)
        layout.addWidget(status)

        images = QtWidgets.QHBoxLayout()
        images.setSpacing(12)
        self.left = Preview("Left mono")
        self.right = Preview("Right mono")
        images.addWidget(camera_panel("Left mono", "CAM_B", self.left), 1)
        images.addWidget(camera_panel("Right mono", "CAM_C", self.right), 1)
        layout.addLayout(images, 1)

        controls = QtWidgets.QHBoxLayout()
        self.connection = QtWidgets.QPushButton("Connect camera")
        self.connection.clicked.connect(self.toggle_connection)
        rotate = QtWidgets.QCheckBox("Rotate previews 180°")
        rotate.setToolTip("Preview orientation only. Saved images use the original sensor orientation.")
        rotate.setChecked(True)
        rotate.toggled.connect(self.left.set_rotated)
        rotate.toggled.connect(self.right.set_rotated)
        target = QtWidgets.QCheckBox("Show board target")
        target.setToolTip("Place the center of the board inside both rings. The rings guide image position only.")
        target.toggled.connect(self.left.set_board_target)
        target.toggled.connect(self.right.set_board_target)
        self.folder = QtWidgets.QPushButton("Open captures")
        self.folder.clicked.connect(self.open_captures)
        self.capture_button = QtWidgets.QPushButton("Capture pair")
        self.capture_button.setObjectName("captureButton")
        self.capture_button.setToolTip("Capture a fresh pair with Space.")
        self.capture_button.clicked.connect(self.capture_pair)
        self.capture_shortcut = QtGui.QShortcut(QtGui.QKeySequence("Space"), self)
        self.capture_shortcut.setAutoRepeat(False)
        self.capture_shortcut.activated.connect(self.capture_pair)
        controls.addWidget(self.connection)
        controls.addWidget(rotate)
        controls.addWidget(target)
        controls.addStretch()
        controls.addWidget(self.folder)
        controls.addWidget(self.capture_button)
        layout.addLayout(controls)

        hint = QtWidgets.QLabel(
            "Hold the board still until the pair is saved. Move or tilt it between captures."
        )
        hint.setObjectName("captureHint")
        hint.setWordWrap(True)
        capture_hint = hint.text()
        target.toggled.connect(lambda visible: hint.setText(
            "Place the center of the board inside both rings." if visible else capture_hint))
        target.setChecked(board_target)
        layout.addWidget(hint)

        session.state_changed.connect(self.set_state)
        session.preview_received.connect(self.show_pair)
        session.pair_saved.connect(self.show_saved)
        self.set_state("disconnected", "Connect to see both mono sensors.")

    def set_state(self, state, detail):
        self.state = state
        label, foreground, background = STATUS[state]
        self.state_text.setText(label)
        self.state_text.setStyleSheet(
            f"color: {foreground}; background: {background};"
            " font-weight: 700; padding: 5px 9px; border-radius: 4px;"
        )
        self.message.setText(detail)
        self.connection.setText("Connect camera" if state in IDLE_STATES else "Disconnect")
        self.connection.setEnabled(state != "stopping" and not self.closing)
        self.capture_button.setEnabled(state == "ready" and not self.closing)
        self.capture_shortcut.setEnabled(self.capture_button.isEnabled())
        self.update_output_folder()

        if state in IDLE_STATES or state == "starting":
            placeholder = {
                "starting": "Waiting for paired live images…",
                "busy": "Camera in use",
                "error": "Camera unavailable",
            }.get(state, "Camera disconnected")
            self.left.clear(placeholder)
            self.right.clear(placeholder)
        if self.closing and state in IDLE_STATES:
            QtCore.QTimer.singleShot(0, self.close)

    def toggle_connection(self):
        if self.state in IDLE_STATES:
            self.set_state("starting", "Opening the USB OAK camera on N100…")
            self.session.start()
        elif self.state != "stopping":
            self.set_state("stopping", "Releasing the stereo camera…")
            self.session.stop()

    def capture_pair(self):
        if self.state == "ready":
            self.set_state("capturing", "Hold still. Saving the next synchronized pair…")
            self.session.capture()

    def show_pair(self, left, right):
        if self.state not in {"starting", "ready", "capturing"}:
            return
        left_image, right_image = QtGui.QPixmap(), QtGui.QPixmap()
        if left_image.loadFromData(left) and right_image.loadFromData(right):
            self.left.show_image(left_image)
            self.right.show_image(right_image)

    def show_saved(self, path, count):
        self.pair_count.setText(f"{count} {'pair' if count == 1 else 'pairs'} saved")
        self.message.setText(f"Saved {Path(path).name}. You can move the board.")
        self.update_output_folder()

    def update_output_folder(self):
        directory = self.session.output_dir
        self.folder.setEnabled(bool(directory and Path(directory).is_dir()))
        self.folder.setToolTip(str(directory) if directory else "")

    def open_captures(self):
        directory = self.session.output_dir
        if directory and not QtGui.QDesktopServices.openUrl(QtCore.QUrl.fromLocalFile(str(directory))):
            self.message.setText(f"Could not open the capture folder. Files are saved in {directory}.")

    def closeEvent(self, event):
        if self.state in IDLE_STATES:
            event.accept()
            return
        event.ignore()
        if not self.closing:
            self.closing = True
            if self.state != "stopping":
                self.set_state("stopping", "Releasing the stereo camera…")
                self.session.stop()


def main(argv=None):
    from .usb_stereo_calibration_session import StereoSession

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--connect", action="store_true", help="Connect to the stereo camera on launch.")
    parser.add_argument("--board-target", action="store_true", help="Show the board center target on launch.")
    args = parser.parse_args(argv)
    app = QtWidgets.QApplication([sys.argv[0]])
    app.setApplicationName(TITLE)
    session = StereoSession()
    window = Window(session, board_target=args.board_target)
    window.show()
    if args.connect:
        QtCore.QTimer.singleShot(0, window.toggle_connection)
    try:
        return app.exec()
    finally:
        session.stop()
