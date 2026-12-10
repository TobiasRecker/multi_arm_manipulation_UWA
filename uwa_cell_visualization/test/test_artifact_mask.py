from types import SimpleNamespace

import numpy as np

from uwa_cell_visualization.artifact_mask import ArtifactMask
from uwa_cell_visualization.distance_field_core import OCCUPIED, UNKNOWN, VoxelGrid
from uwa_cell_visualization.known_cell_geometry import KnownCellGeometry


def test_capture_keeps_reference_surfaces_and_reloads_per_depth_backend(tmp_path):
    grid = VoxelGrid(((-.5, .5), (-.5, .5), (0., 5.)), voxel_size=1.)
    mask = ArtifactMask(grid, tmp_path, tmp_path / 'layout.yaml')
    mask.select_backend('opencv')
    mask.start(12., use_oak4=True)
    assert mask.deadline == 42.
    mask.observe_usb(np.array([0, 1, 3]), sequence=42)
    mask.observe_usb(np.array([4]), sequence=42)
    mask.observe_reference(np.array([1]), sequence=6)
    assert mask.finish()
    assert mask.samples == 1
    np.testing.assert_array_equal(mask.saved.ravel(), [False, False, False, True, False])

    camera = grid.camera(np.eye(3), np.eye(4), (1, 1))
    depth = np.array([[3500]], dtype=np.uint16)
    usb = mask.apply(camera, depth)
    assert usb.item() == 0 and depth.item() == 3500
    assert np.all(grid.compute([(camera, usb)]).state == UNKNOWN)
    assert grid.compute([(camera, usb), (camera, depth)]).state[0, 0, 3] == OCCUPIED

    mask.select_backend('mesh')
    assert mask.saved is None
    mask.select_backend('opencv')
    assert mask.saved[0, 0, 3]
    mask.start(45., use_oak4=True)
    mask.observe_usb(np.array([4]), sequence=2)
    assert not mask.finish()
    assert mask.saved[0, 0, 3]


def test_known_robot_and_table_geometry_is_evaluated_at_their_tf_pose():
    description = '''
        <robot name="cell">
          <link name="table"><collision><geometry><box size="1 1 .06"/></geometry></collision></link>
          <link name="arm"><collision><origin xyz="0 0 .2"/>
            <geometry><cylinder radius=".05" length=".4"/></geometry>
          </collision></link>
        </robot>
    '''
    # The arm local z axis points horizontally in world y.
    half = 2 ** -.5
    poses = {
        'table': ([0, 0, 0, 1], [0, 0, .9]),
        'arm': ([-half, 0, 0, half], [.6, 0, 1.2]),
    }

    def lookup(_world, frame, _when):
        q, t = poses[frame]
        return SimpleNamespace(transform=SimpleNamespace(
            rotation=SimpleNamespace(**dict(zip('xyzw', q))),
            translation=SimpleNamespace(**dict(zip('xyz', t)))))

    geometry = KnownCellGeometry(description, .04)
    points = np.array([[0, 0, .92], [.6, .27, 1.22], [.75, .27, 1.22], [0, 0, 1.5]])
    hits = np.concatenate(list(geometry.known_indices(points, SimpleNamespace(lookup_transform=lookup))))
    np.testing.assert_array_equal(hits, [0, 1])


def test_mask_capture_button_requires_one_confirmation(monkeypatch):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    from python_qt_binding import QtCore, QtWidgets
    from uwa_cell_visualization.distance_field_controls import Controls

    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    node = SimpleNamespace(create_client=lambda *_: object(), create_subscription=lambda *_: None)
    window = Controls(node)
    window.timer.stop()
    sent = []
    monkeypatch.setattr(window, 'send', lambda client, request: sent.append((client, request.data)))

    def choose(label):
        dialog = app.activeModalWidget()
        assert dialog.windowTitle() == 'Confirm empty cell'
        next(button for button in dialog.buttons() if button.text() == label).click()

    QtCore.QTimer.singleShot(0, lambda: choose('Cancel'))
    window.record_clicked()
    assert sent == []
    QtCore.QTimer.singleShot(0, lambda: choose('Record 30 seconds'))
    window.record_clicked()
    assert sent == [(window.record, True)]
    window.close()
