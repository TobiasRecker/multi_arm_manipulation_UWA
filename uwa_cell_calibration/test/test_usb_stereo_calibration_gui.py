"""Exercise the stereo capture controls with an in-process camera session."""
import os

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from python_qt_binding import QtCore, QtGui, QtWidgets

from uwa_cell_calibration.usb_stereo_calibration_gui import Window


class Session(QtCore.QObject):
    state_changed = QtCore.Signal(str, str)
    preview_received = QtCore.Signal(bytes, bytes)
    pair_saved = QtCore.Signal(str, int)

    def __init__(self, directory):
        super().__init__()
        self.output_dir = directory
        self.starts = self.stops = self.requests = 0

    def start(self):
        self.starts += 1

    def stop(self):
        self.stops += 1

    def capture(self):
        self.requests += 1


def png(gray):
    image = QtGui.QImage(32, 20, QtGui.QImage.Format.Format_Grayscale8)
    image.fill(gray)
    data = QtCore.QBuffer()
    data.open(QtCore.QIODevice.OpenModeFlag.WriteOnly)
    assert image.save(data, "PNG")
    return bytes(data.data())


def test_capture_updates_both_views_and_waits_for_camera_release_on_close(tmp_path):
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    session = Session(tmp_path)
    window = Window(session)
    window.show()
    app.processEvents()

    assert not window.capture_button.isEnabled()
    window.connection.click()
    assert session.starts == 1
    session.state_changed.emit("ready", "Both sensors are streaming")
    session.preview_received.emit(png(40), png(130))
    assert window.left.image.toImage().pixelColor(0, 0).lightness() == 40
    assert window.right.image.toImage().pixelColor(0, 0).lightness() == 130

    window.capture_button.click()
    assert session.requests == 1
    assert not window.capture_button.isEnabled()
    session.state_changed.emit("ready", "Pair saved")
    session.pair_saved.emit(str(tmp_path / "pair-0001"), 1)
    assert window.pair_count.text() == "1 pair saved"
    assert window.capture_button.isEnabled()

    assert not window.close()
    assert session.stops == 1
    assert window.isVisible()
    session.state_changed.emit("disconnected", "Camera released")
    app.processEvents()
    assert not window.isVisible()
    assert window.left.image.isNull() and window.right.image.isNull()
