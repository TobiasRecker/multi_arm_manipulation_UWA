"""Desktop controls for the live distance field and its USB artifact mask."""

import json
import os
import sys

# Keep Qt independent of GTK modules inherited from the editor environment.
for variable in ('GTK_PATH', 'GTK_EXE_PREFIX', 'GTK_IM_MODULE_FILE', 'GIO_MODULE_DIR', 'GSETTINGS_SCHEMA_DIR'):
    if '/snap/' in os.environ.get(variable, ''):
        os.environ.pop(variable, None)
os.environ.setdefault('QT_QPA_PLATFORMTHEME', 'generic')

from python_qt_binding import QtCore, QtWidgets
import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger


TITLE = 'UWA Distance Field Controls'
MODES = {'opencv': 'OpenCV', 'mesh': 'Camera mesh', 'device': 'Device default'}
STYLE = """
QWidget { background: #14202c; color: #edf5fc; font-size: 14px; }
QLabel#heading { font-size: 24px; font-weight: 700; }
QLabel#status { color: #a3e7ce; font-weight: 600; }
QLabel#detail { color: #bfcedf; }
QGroupBox { border: 1px solid #486078; border-radius: 6px; margin-top: 12px; padding-top: 9px; }
QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 4px; }
QPushButton { background: #24384c; border: 1px solid #688199; border-radius: 5px;
              padding: 7px 10px; min-height: 24px; }
QPushButton:hover { background: #345472; }
QPushButton:checked, QPushButton#record { background: #89def5; color: #132431; font-weight: 700; }
QPushButton:disabled { background: #273544; color: #99aabd; border-color: #4d5f71; }
QCheckBox { padding: 4px 0; }
QProgressBar { border: 1px solid #688199; border-radius: 4px; text-align: center; min-height: 20px; }
QProgressBar::chunk { background: #3982a2; }
"""


class Controls(QtWidgets.QWidget):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.metrics = {}
        self.pending = False
        self.command_message = ''
        self.setWindowTitle(TITLE)
        self.resize(490, 415)
        self.setStyleSheet(STYLE)

        viewer = '/uwa_cell/live_distance_field/field'
        self.parameters = node.create_client(SetParameters, viewer + '/set_parameters')
        self.record = node.create_client(SetBool, viewer + '/record_artifact_mask')
        self.cancel = node.create_client(Trigger, viewer + '/cancel_artifact_mask')
        self.subscription = node.create_subscription(String, '/uwa_cell/live_distance_field/metrics', self.receive, 1)

        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(16, 14, 16, 14)
        layout.setSpacing(8)
        heading = QtWidgets.QLabel('Live distance field')
        heading.setObjectName('heading')
        layout.addWidget(heading)
        self.cameras = QtWidgets.QLabel('Waiting for the live viewer…')
        self.cameras.setObjectName('status')
        self.cameras.setWordWrap(True)
        layout.addWidget(self.cameras)

        modes = QtWidgets.QGroupBox('OAK-D Pro depth')
        mode_layout = QtWidgets.QHBoxLayout(modes)
        self.mode_buttons = {}
        for mode, label in MODES.items():
            button = QtWidgets.QPushButton(label)
            button.setCheckable(True)
            button.clicked.connect(lambda _checked, value=mode: self.set_parameter('usb_backend', value))
            mode_layout.addWidget(button)
            self.mode_buttons[mode] = button
        layout.addWidget(modes)

        group = QtWidgets.QGroupBox('USB artifact mask')
        mask_layout = QtWidgets.QVBoxLayout(group)
        self.reference = QtWidgets.QCheckBox('Keep surfaces confirmed by OAK4')
        self.reference.setChecked(True)
        mask_layout.addWidget(self.reference)
        row = QtWidgets.QHBoxLayout()
        self.capture_button = QtWidgets.QPushButton('Record mask · 30 s')
        self.capture_button.setObjectName('record')
        self.capture_button.clicked.connect(self.record_clicked)
        self.apply_button = QtWidgets.QPushButton('Apply mask')
        self.apply_button.clicked.connect(self.apply_clicked)
        row.addWidget(self.capture_button)
        row.addWidget(self.apply_button)
        mask_layout.addLayout(row)
        self.progress = QtWidgets.QProgressBar()
        self.progress.setRange(0, 300)
        self.progress.setVisible(False)
        mask_layout.addWidget(self.progress)
        self.mask_status = QtWidgets.QLabel('No viewer connected')
        self.mask_status.setObjectName('detail')
        self.mask_status.setWordWrap(True)
        mask_layout.addWidget(self.mask_status)
        layout.addWidget(group)

        filter_row = QtWidgets.QHBoxLayout()
        self.clusters = QtWidgets.QCheckBox('Outlier filter')
        self.lines = QtWidgets.QCheckBox('Thin-line filter')
        self.clusters.clicked.connect(lambda value: self.set_parameter('outlier_filter', value))
        self.lines.clicked.connect(lambda value: self.set_parameter('line_filter', value))
        filter_row.addWidget(self.clusters)
        filter_row.addWidget(self.lines)
        layout.addLayout(filter_row)
        self.feedback = QtWidgets.QLabel()
        self.feedback.setWordWrap(True)
        self.feedback.setObjectName('detail')
        self.feedback.setVisible(False)
        layout.addWidget(self.feedback)
        layout.addStretch()

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.spin)
        self.timer.start(30)
        self.refresh()

    def spin(self):
        if rclpy.ok():
            rclpy.spin_once(self.node, timeout_sec=0)
        else:
            self.close()

    def receive(self, message):
        self.metrics = json.loads(message.data)
        self.refresh()

    def refresh(self):
        have_metrics = bool(self.metrics)
        mask = self.metrics.get('artifact_mask', {})
        recording = mask.get('recording', False)
        active = mask.get('enabled', False)
        can_click = have_metrics and not self.pending
        backend = self.metrics.get('usb_backend')
        for mode, button in self.mode_buttons.items():
            button.setChecked(mode == backend)
            button.setEnabled(can_click and not recording and mode != backend)

        cameras = self.metrics.get('cameras', {})
        if cameras:
            self.cameras.setText('OAK-D Pro  ' + cameras['oak_usb']['state']
                                 + '     •     OAK4  ' + cameras['oak4']['state'])
        self.reference.setEnabled(can_click and not recording)
        self.capture_button.setEnabled(can_click)
        self.capture_button.setText('Cancel recording' if recording else 'Record mask · 30 s')
        self.apply_button.setText('Remove mask from preview' if active else 'Apply mask')
        self.apply_button.setEnabled(can_click and not recording and mask.get('available', False))
        self.progress.setVisible(recording)
        if recording:
            remaining = mask['remaining_s']
            self.progress.setValue(round((30 - remaining) * 10))
            self.progress.setFormat(f'{remaining:.0f} s left · {mask["samples"]} USB frames')
        status = mask.get('message', 'No viewer connected')
        if not recording and mask.get('available'):
            status += f' · {mask["voxels"]} masked voxels'
        self.mask_status.setText(status)

        self.clusters.setChecked(self.metrics.get('outlier_filter', False))
        self.clusters.setEnabled(can_click)
        self.lines.setChecked(self.metrics.get('line_filter', False))
        self.lines.setEnabled(can_click and self.clusters.isChecked())
        self.feedback.setText(self.command_message)
        self.feedback.setVisible(bool(self.command_message))

    def record_clicked(self):
        if self.metrics.get('artifact_mask', {}).get('recording'):
            self.send(self.cancel, Trigger.Request())
            return
        confirm = QtWidgets.QMessageBox(self)
        confirm.setWindowTitle('Confirm empty cell')
        confirm.setText('Is the cell clear of people and temporary objects?')
        confirm.setInformativeText('The arms, tables and modeled fixtures can stay. '
                                   'The USB preview will hide returns in the recorded voxels when the mask is applied.')
        accept = confirm.addButton('Record 30 seconds', QtWidgets.QMessageBox.ButtonRole.AcceptRole)
        cancel = confirm.addButton(QtWidgets.QMessageBox.StandardButton.Cancel)
        confirm.setDefaultButton(cancel)
        confirm.exec()
        if confirm.clickedButton() is accept:
            self.send(self.record, SetBool.Request(data=self.reference.isChecked()))

    def apply_clicked(self):
        self.set_parameter('mask_enabled', not self.metrics['artifact_mask']['enabled'])

    def set_parameter(self, name, value):
        if isinstance(value, bool):
            param = ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=value)
        else:
            param = ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=value)
        self.send(self.parameters, SetParameters.Request(parameters=[Parameter(name=name, value=param)]))

    def send(self, client, request):
        if not client.service_is_ready():
            self.command_message = 'The viewer is not available yet.'
            self.refresh()
            return
        self.command_message = ''
        self.pending = True
        future = client.call_async(request)
        future.add_done_callback(self.completed)
        self.refresh()

    def completed(self, future):
        self.pending = False
        try:
            response = future.result()
            if hasattr(response, 'results'):
                result = response.results[0]
                self.command_message = '' if result.successful else result.reason
            elif not response.success:
                self.command_message = response.message
        except Exception as error:
            self.command_message = str(error)
        self.refresh()


def main():
    rclpy.init()
    node = rclpy.create_node('distance_field_controls')
    app = QtWidgets.QApplication([sys.argv[0]])
    app.setApplicationName(TITLE)
    window = Controls(node)
    window.show()
    try:
        return app.exec()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
