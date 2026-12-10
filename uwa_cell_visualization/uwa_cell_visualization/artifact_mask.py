"""Record an empty-cell background mask for the USB RViz preview."""

from pathlib import Path
from tempfile import NamedTemporaryFile

import numpy as np
from scipy.ndimage import binary_dilation

RECORD_SECONDS = 30.0


class ArtifactMask:
    def __init__(self, grid, directory, layout_path):
        self.grid = grid
        self.directory = Path(directory)
        self.layout = str(Path(layout_path).resolve())
        self.saved = None
        self.backend = None
        self.recording = False
        self.message = 'No saved mask'
        self.samples = 0
        self.reference_samples = 0

    @property
    def path(self):
        return self.directory / f'usb-{self.backend}.npz'

    def select_backend(self, backend):
        self.backend = backend
        self.saved = None
        try:
            with np.load(self.path, allow_pickle=False) as data:
                mask = data['mask']
                if (data['layout'].item() != self.layout or mask.shape != self.grid.shape
                        or mask.dtype != np.bool_ or not np.array_equal(data['bounds'], self.grid.bounds)
                        or data['voxel_size'].item() != self.grid.voxel_size):
                    raise ValueError('Saved mask belongs to a different layout or grid')
                self.saved = mask
        except FileNotFoundError:
            self.message = 'No saved mask for this depth mode'
        except (OSError, ValueError, KeyError) as error:
            self.message = f'Could not load mask: {error}'
        else:
            self.message = 'Saved mask ready'

    def start(self, now, use_oak4):
        self.recording = True
        self.use_oak4 = use_oak4
        self.started_at = now
        self.deadline = now + RECORD_SECONDS
        self.candidates = np.zeros(self.grid.shape, dtype=bool)
        self.reference = np.zeros_like(self.candidates)
        self.samples = 0
        self.reference_samples = 0
        self.last_usb = self.last_oak4 = None
        self.message = 'Recording empty cell'

    def observe_reference(self, voxels, sequence):
        if sequence != self.last_oak4:
            self.reference.flat[voxels] = True
            self.reference_samples += 1
            self.last_oak4 = sequence

    def observe_usb(self, voxels, sequence):
        if sequence != self.last_usb:
            self.candidates.flat[voxels] = True
            self.samples += 1
            self.last_usb = sequence
            self.message = 'Recording empty cell'

    def cancel(self):
        self.recording = False
        self.message = 'Recording cancelled'

    def finish(self):
        self.recording = False
        if not self.samples:
            self.message = 'No USB samples with known geometry. Saved mask kept.'
            return False
        if self.use_oak4 and not self.reference_samples:
            self.message = 'No OAK4 reference samples. Saved mask kept.'
            return False
        mask = self.candidates
        if self.use_oak4:
            # Allow one voxel for the two cameras' different sampling and calibration.
            mask = mask & ~binary_dilation(self.reference)
        try:
            self.directory.mkdir(parents=True, exist_ok=True)
            with NamedTemporaryFile(dir=self.directory, suffix='.npz', delete=False) as stream:
                temporary = Path(stream.name)
                try:
                    np.savez_compressed(stream, mask=mask, bounds=self.grid.bounds,
                                        voxel_size=self.grid.voxel_size, layout=self.layout)
                    stream.close()
                    temporary.replace(self.path)
                finally:
                    temporary.unlink(missing_ok=True)
        except OSError as error:
            self.message = f'Could not save mask: {error}'
            return False
        self.saved = mask
        self.message = 'Mask saved. Apply to preview when ready.'
        return True

    def apply(self, projection, depth):
        pixels, voxels = projection.grid_returns(depth)
        masked_pixels = pixels[self.saved.flat[voxels]]
        result = depth.copy()
        result.flat[masked_pixels] = 0
        return result

    def status(self, now, enabled):
        return dict(recording=self.recording, enabled=enabled and self.saved is not None,
                    available=self.saved is not None,
                    voxels=int(np.count_nonzero(self.saved)) if self.saved is not None else 0,
                    remaining_s=max(0., self.deadline - now) if self.recording else 0.,
                    samples=self.samples, reference_samples=self.reference_samples,
                    message=self.message)
