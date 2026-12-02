"""Offline tests for the contact review display."""

from pathlib import Path
import sys

from PIL import Image, ImageDraw
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools'))
from carton_entry_preview import MAX_SIZE, prepare_contact_preview
import carton_entry_preview


def test_contact_preview_uses_native_regions_and_preserves_originals(tmp_path, monkeypatch):
    native, metadata, output = (tmp_path / name for name in ('native.png', 'metadata.json', 'display.jpg'))
    windows = dict(right_front=(100, 350, 340, 560), right_rear=(600, 180, 900, 320))
    image = Image.new('RGB', (1200, 900), 'white')
    draw = ImageDraw.Draw(image)
    draw.rectangle(windows['right_front'], fill='red')
    draw.rectangle(windows['right_rear'], fill='blue')
    image.save(native)
    metadata.write_text('{}')
    before = (native.read_bytes(), metadata.read_bytes())
    monkeypatch.setattr(carton_entry_preview, '_projected_windows', lambda *_: windows)

    result = prepare_contact_preview(native, output, metadata=metadata, camera_session=metadata,
                                     intrinsics=metadata, entry_review=metadata, object_pose=metadata,
                                     positions={})

    assert result == dict(mode='contact_crops', size=(1340, 618), windows=windows)
    assert (native.read_bytes(), metadata.read_bytes()) == before
    with Image.open(output) as display:
        assert display.format == 'JPEG'
        assert display.size == result['size']
        assert display.getpixel((876, 150))[0] > 245
        assert display.getpixel((876, 150))[2] < 10
        assert display.getpixel((1178, 118))[2] > 245
        assert display.getpixel((1178, 118))[0] < 10


def test_invalid_projection_keeps_full_overview(tmp_path):
    native, bad, output = (tmp_path / name for name in ('native.png', 'missing.json', 'display.jpg'))
    Image.new('RGB', (2400, 1800), 'white').save(native)
    result = prepare_contact_preview(native, output, metadata=bad, camera_session=bad,
                                     intrinsics=bad, entry_review=bad, object_pose=bad, positions={})
    assert result['mode'] == 'overview'
    assert result['size'] == MAX_SIZE
    with Image.open(output) as display:
        assert display.size == MAX_SIZE


def test_preview_cannot_replace_capture(tmp_path):
    path = tmp_path / 'standard.png'
    with pytest.raises(ValueError, match='native photo'):
        prepare_contact_preview(path, path)
