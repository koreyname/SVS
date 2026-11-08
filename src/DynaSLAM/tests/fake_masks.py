"""Controlled external detector for C++ bridge/error-path regression tests."""
import numpy as np


class Mask:
    def GetDynSeg(self, image):
        if image.flat[0] == 99:
            raise ValueError('intentional detector failure')
        if image.flat[0] == 88:
            return np.zeros((1, 1), dtype=np.uint8)
        result = np.zeros(image.shape[:2], dtype=np.uint8)
        result[0, 0] = 255
        return result
