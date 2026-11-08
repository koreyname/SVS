"""Mask postprocessing tests; the expensive external detector is substituted."""
import importlib.util
from pathlib import Path
import unittest

import numpy as np


class MaskPostprocessingTest(unittest.TestCase):
    def setUp(self):
        path = Path(__file__).resolve().parents[2] / 'src/DynaSLAM/src/python/MaskRCNN.py'
        spec = importlib.util.spec_from_file_location('dynaslam_masks', path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        self.mask = module.Mask.__new__(module.Mask)

    def test_unions_dynamic_instances_and_excludes_static_class(self):
        masks = np.zeros((2, 3, 3), dtype=bool)
        masks[0, 0, 0] = True  # person
        masks[1, 2, 1] = True  # car
        masks[0, 1, 2] = True  # traffic light: static

        class Detector:
            def detect(self, images, verbose):
                return [{'class_ids': np.array([1, 3, 10]), 'masks': masks}]

        self.mask.model = Detector()
        result = self.mask.GetDynSeg(np.zeros((2, 3, 3), dtype=np.uint8))
        np.testing.assert_array_equal(result, [[1, 0, 0], [0, 0, 1]])
        self.assertEqual(result.dtype, np.uint8)

    def test_grayscale_is_replicated_as_three_channels(self):
        image = np.array([[12, 40], [96, 255]], dtype=np.uint8)

        class Detector:
            def detect(detector, images, verbose):
                self.assertEqual(images[0].shape, (2, 2, 3))
                for channel in range(3):
                    np.testing.assert_array_equal(images[0][:, :, channel], image)
                return [{'class_ids': np.array([], dtype=int),
                         'masks': np.zeros((2, 2, 0), dtype=bool)}]

        self.mask.model = Detector()
        np.testing.assert_array_equal(self.mask.GetDynSeg(image), np.zeros((2, 2)))

    def test_empty_detection_uses_input_shape_for_blank_warmup(self):
        class Detector:
            def detect(self, images, verbose):
                # The original model returns (0, 28, 28), not (H, W, 0),
                # when there are no final detections.
                return [{'class_ids': np.array([], dtype=int),
                         'masks': np.empty((0, 28, 28))}]

        self.mask.model = Detector()
        result = self.mask.GetDynSeg(np.zeros((480, 640, 3), dtype=np.uint8))
        self.assertEqual(result.shape, (480, 640))
        self.assertFalse(result.any())

    def test_original_animal_class_boundaries_exclude_backpack(self):
        masks = np.zeros((1, 3, 3), dtype=bool)
        for index in range(3):
            masks[0, index, index] = True

        class Detector:
            def detect(self, images, verbose):
                return [{'class_ids': np.array([15, 24, 25]), 'masks': masks}]

        self.mask.model = Detector()
        np.testing.assert_array_equal(
            self.mask.GetDynSeg(np.zeros((1, 3, 3), dtype=np.uint8)), [[1, 1, 0]])


if __name__ == '__main__':
    unittest.main()
