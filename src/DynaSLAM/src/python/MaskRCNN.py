"""Original DynaSLAM/Matterport Mask R-CNN, with Python 3 compatible glue."""
import os
from pathlib import Path

import numpy as np


class Mask:
    # Original potentially dynamic COCO classes: person through boat, bird through giraffe.
    DYNAMIC_CLASS_IDS = frozenset(range(1, 10)) | frozenset(range(15, 25))

    def __init__(self):
        import tensorflow as tf
        import keras.backend as backend
        import coco
        import model as modellib

        root = Path(__file__).resolve().parent
        weights = Path(os.environ.get('DYNA_SLAM_MASK_WEIGHTS',
                                      str(root / 'mask_rcnn_coco.h5'))).expanduser()
        if not weights.is_file():
            raise FileNotFoundError('Mask R-CNN weights missing: {}'.format(weights))

        # Leave CPU time for the SLAM threads; network structure is unchanged.
        threads = int(os.environ.get('DYNA_SLAM_TF_THREADS', '4'))
        session_config = tf.ConfigProto(intra_op_parallelism_threads=threads,
                                        inter_op_parallelism_threads=1)
        session_config.gpu_options.allow_growth = True
        self.session = tf.Session(config=session_config)
        backend.set_session(self.session)

        class InferenceConfig(coco.CocoConfig):
            GPU_COUNT = 1
            IMAGES_PER_GPU = 1

        print('Initializing original Mask R-CNN with {}'.format(weights), flush=True)
        self.model = modellib.MaskRCNN(mode='inference', model_dir=str(root / 'logs'),
                                      config=InferenceConfig())
        self.model.load_weights(str(weights), by_name=True)
        print('Mask R-CNN weights loaded.', flush=True)

    def GetDynSeg(self, image, image2=None):
        if image.ndim == 2:
            image = np.repeat(image[:, :, np.newaxis], 3, axis=2)
        result = self.model.detect([image], verbose=0)[0]
        selected = np.isin(result['class_ids'], list(self.DYNAMIC_CLASS_IDS))
        if not selected.any():
            return np.zeros(image.shape[:2], dtype=np.uint8)
        return np.any(result['masks'][:, :, selected], axis=2).astype(np.uint8)
