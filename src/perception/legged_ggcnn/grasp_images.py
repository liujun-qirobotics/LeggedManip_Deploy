"""One representative RGB-D inference frame per wrist observation request."""
from datetime import datetime
import json
from pathlib import Path
import re
import tempfile

import cv2

FILES = ('rgb.png', 'yolo26_seg.png', 'ggcnn.png', 'candidate.json')


class GraspImages:
    def __init__(self, root, logger):
        self.root = Path(root)
        self.logger = logger
        self.best = None

    def remember(self, rgb, segmentation, overlay, result):
        # Keep the latest frame at the best available processing stage.
        rank = (3 if 'grasp_xyz_m' in result or 'object_xyz_m' in result else 2 if 'score' in result
                else 1 if 'confidence' in result else 0)
        if self.best is None or rank >= self.best[0]:
            self.best = (rank, (rgb, segmentation, overlay), result.copy())

    def finish(self):
        if self.best is None:
            return
        _, images, result = self.best
        self.best = None
        name = datetime.now().strftime('%Y%m%d_%H%M%S_%f') + '_' + result['label']
        try:
            self.root.mkdir(parents=True, exist_ok=True)
            with tempfile.TemporaryDirectory(dir=self.root) as tmp:
                folder = Path(tmp)
                for file, image in zip(FILES, images):
                    if not cv2.imwrite(str(folder/file), cv2.cvtColor(image, cv2.COLOR_RGB2BGR)):
                        raise OSError(f'cannot encode {file}')
                (folder/FILES[-1]).write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
                folder.rename(self.root/name)
            self.logger.info(f'Saved perception images: {self.root/name}')
            runs = sorted(p for p in self.root.iterdir()
                          if re.fullmatch(r'\d{8}_\d{6}_\d{6}_[a-z]+(?:_[a-z]+)*', p.name)
                          and not p.is_symlink() and p.is_dir() and (p/FILES[-1]).is_file())
            for old in runs[:-10]:
                for file in FILES:
                    (old/file).unlink(missing_ok=True)
                if not any(old.iterdir()):
                    old.rmdir()
        except (OSError, cv2.error, ValueError) as exc:
            self.logger.warning(f'Could not archive perception images: {exc}')
