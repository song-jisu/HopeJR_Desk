"""Use a shared RGB pixel geometry for placement and recorded depth."""
import cv2
import numpy as np


class ColorGeometry:
    def __init__(self, rs, intr):
        self.native = {
            "intrinsics": {k: getattr(intr, k) for k in ("fx", "fy", "ppx", "ppy")},
            "distortion_model": str(intr.model),
            "coeffs": list(intr.coeffs),
        }
        self.metadata = self.native
        self.maps = None
        if intr.model not in (rs.distortion.inverse_brown_conrady,
                              rs.distortion.modified_brown_conrady):
            return
        self.metadata = self.native | {"distortion_model": "none", "coeffs": [0.] * 5,
                                       "native_rgb_geometry": self.native}
        if not any(intr.coeffs):
            return
        # Map ideal output pixels back to the native image with the SDK projection.
        x = (np.arange(intr.width) - intr.ppx) / intr.fx
        y = (np.arange(intr.height) - intr.ppy) / intr.fy
        project = rs.rs2_project_point_to_pixel
        pixels = np.array([project(intr, [u, v, 1.]) for v in y.tolist() for u in x.tolist()],
                          dtype=np.float32).reshape(intr.height, intr.width, 2)
        self.maps = pixels

    def rectify(self, image, *, depth=False):
        if self.maps is None:
            return image
        # Do not blend depths across occlusion boundaries or fill missing returns.
        interpolation = cv2.INTER_NEAREST if depth else cv2.INTER_LINEAR
        return cv2.remap(image, self.maps, None, interpolation)
