"""Everything done to a picture before anything leaves this computer: turn it, look for faces, notice change, make it small."""
import io
import os

import numpy as np
from PIL import Image, ImageOps

from .config import HERE, Problem


class Sight:
    def __init__(self, width, change):
        self.width, self.change = width, change
        self.last = None
        os.environ.setdefault("OPENCV_LOG_LEVEL", "ERROR")
        import cv2
        self.cv2 = cv2
        model = HERE / "face" / "face_detection_yunet_2023mar.onnx"
        if not model.exists():
            raise Problem(f"{model.name} is missing from brain/face, and without it no picture may be sent.")
        self.finder = cv2.FaceDetectorYN.create(str(model), "", (320, 240), score_threshold=0.5)

    def open(self, jpeg, turn=0):
        try:
            im = Image.open(io.BytesIO(jpeg), formats=["JPEG"])
            if im.width * im.height > 4_000_000:
                raise ValueError
            im = im.convert("RGB")
        except Exception:                                      # half a picture, or none: treat it as none
            return None
        return im.rotate(-turn, expand=True) if turn else im

    def faces(self, im):
        """How many faces. It misses some: from the side, far away, in the dark."""
        a = np.asarray(im)[:, :, ::-1].copy()
        self.finder.setInputSize((im.width, im.height))
        found = self.finder.detect(a)[1]
        return 0 if found is None else len(found)

    def changed(self, im):
        """Compared with the last picture that counted as new."""
        small = np.asarray(ImageOps.autocontrast(im.convert("L").resize((32, 24), Image.BOX), cutoff=2), dtype=np.float32)
        if self.last is not None and (np.abs(small - self.last) > 25).mean() * 100 < self.change:
            return False
        self.last = small
        return True

    def small_jpeg(self, im):
        """Re-made from the bare pixels, so nothing hidden in the file goes along."""
        im = im.copy()
        im.thumbnail((self.width, self.width))
        out = io.BytesIO()
        im.save(out, "JPEG", quality=70)
        return out.getvalue(), im.size
