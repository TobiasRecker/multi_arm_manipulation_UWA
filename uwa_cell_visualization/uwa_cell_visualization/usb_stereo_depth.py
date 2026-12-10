"""Compute right-aligned depth from native USB OAK mono pairs on ROSmini."""

import cv2
import numpy as np

from uwa_cell_description.calibration_profile import rigid


NATIVE_SIZE = (1280, 800)
PAIR_BYTES = 2 * NATIVE_SIZE[0] * NATIVE_SIZE[1]


class UsbStereoDepth:
    def __init__(self, geometry):
        intrinsics = np.asarray(geometry['mono_k'], dtype=float)
        distortion = np.asarray(geometry['mono_d'], dtype=float)
        rotations = np.asarray(geometry['rotations'], dtype=float)
        projections = np.asarray(geometry['projections'], dtype=float)
        baseline_m = float(geometry['baseline_m'])
        if (intrinsics.shape != (2, 3, 3) or rotations.shape != (2, 3, 3)
                or projections.shape != (2, 3, 4) or distortion.shape[0:1] != (2,)
                or not all(np.isfinite(item).all() for item in (intrinsics, distortion, rotations, projections))
                or not np.isfinite(baseline_m) or baseline_m <= 0
                or not np.allclose(projections[0, :, :3], projections[1, :, :3])
                or min(projections[1, 0, 0], projections[1, 1, 1]) <= 0):
            raise ValueError('Invalid USB rectified stereo geometry')
        self.rgb_from_depth = rigid(geometry['rgb_from_depth'])
        self.k = projections[1, :, :3].copy()
        self.disparity_to_mm = self.k[0, 0] * baseline_m * 1000
        self.k[:2] *= .5  # Output samples every other native pixel starting at (0, 0).
        cv2.setNumThreads(2)
        self.maps = [cv2.initUndistortRectifyMap(k, d, r, p, NATIVE_SIZE, cv2.CV_16SC2)
                     for k, d, r, p in zip(intrinsics, distortion, rotations, projections)]
        self.matcher = cv2.StereoSGBM_create(
            minDisparity=0, numDisparities=96, blockSize=5, P1=200, P2=800,
            uniquenessRatio=10, speckleWindowSize=60, speckleRange=2,
            disp12MaxDiff=1, mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)

    def depth(self, pair):
        raw = np.frombuffer(pair, dtype=np.uint8).reshape(2, NATIVE_SIZE[1], NATIVE_SIZE[0])
        left, right = [cv2.remap(image, *maps, cv2.INTER_LINEAR) for image, maps in zip(raw, self.maps)]
        # Reverse the stereo direction and mirror both images to measure positive disparity
        # on the right reference grid, then return to its sensor orientation.
        disparity = cv2.flip(self.matcher.compute(cv2.flip(right, 1), cv2.flip(left, 1)), 1)
        disparity = disparity[::2, ::2].astype(np.float32) / 16
        depth_mm = np.divide(self.disparity_to_mm, disparity, out=np.zeros_like(disparity), where=disparity > 0)
        depth_mm[depth_mm > np.iinfo(np.uint16).max] = 0
        return np.rint(depth_mm).astype(np.uint16)
