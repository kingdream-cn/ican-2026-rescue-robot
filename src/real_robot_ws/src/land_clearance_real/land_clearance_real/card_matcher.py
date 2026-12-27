"""Official template matching for the 640x480 ground camera. Scores are correlations."""

from pathlib import Path
import cv2
import numpy as np

from .rules import CARD_CATEGORIES, valid_card_match


def normalize(gray):
    smooth = cv2.GaussianBlur(gray.astype(np.float32), (3, 3), 0.7)
    detail = smooth - cv2.GaussianBlur(smooth, (0, 0), 3)
    variance = cv2.GaussianBlur(detail * detail, (0, 0), 3)
    return np.clip(detail / np.sqrt(variance + 0.2), -2, 2)


class CardMatcher:
    def __init__(self, directory, angles=(0, -5, 5, -10, 10)):
        self.templates = []
        for number in range(1, 11):
            path = Path(directory) / f'{number}.png'
            gray = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
            if gray is None:
                raise FileNotFoundError(path)
            image = normalize(cv2.resize(gray, (64, 45), interpolation=cv2.INTER_AREA))
            for turns in range(4):
                rotated = np.rot90(image, turns)
                patch = rotated[6:37, 4:-4] if turns % 2 else rotated[4:28, 8:-8]
                self.templates.append((number, turns * 90, np.ascontiguousarray(patch)))

        source = np.float32([[170, 314], [475, 308], [568, 377], [97, 381]])
        target = np.float32([[42, 36], [138, 36], [138, 104], [42, 104]])
        projection = cv2.getPerspectiveTransform(source, target)
        crop = np.float32([[2, 0, -44], [0, 2, -60], [0, 0, 3]]) / 3
        self.transforms = []
        for angle in angles:
            rotation = cv2.getRotationMatrix2D((90, 80), angle, 1.0)
            transform = crop @ np.vstack([rotation, (0, 0, 1)]) @ projection
            self.transforms.append((angle, transform))
        self.recovery_views = {}
        self.prefer_recovery = False
        for name, scale, shift in [('near', 1.0, -24), ('far', 1.1, 24)]:
            window = np.float32([
                [scale, 0, 40 - scale * 45],
                [0, scale, 30 - scale * 30 + shift],
                [0, 0, 1],
            ])
            self.recovery_views[name] = window @ crop @ projection

    def predict(self, image, encoding='bgr8'):
        if image.shape[:2] != (480, 640):
            raise ValueError('Camera requires a 640x480 frame')
        if image.ndim == 3:
            color = {'bgr8': cv2.COLOR_BGR2GRAY, 'rgb8': cv2.COLOR_RGB2GRAY}
            image = cv2.cvtColor(image, color[encoding.lower()])
        image = cv2.GaussianBlur(image, (3, 3), 1.0)
        if self.prefer_recovery:
            candidate = self._recover(image)
            if candidate is not None:
                return candidate
            self.prefer_recovery = False
            return self._match(image, self.transforms, (91, 79))

        primary = self._match(image, self.transforms, (91, 79))
        if primary['accepted']:
            return primary
        candidate = self._recover(image)
        self.prefer_recovery = candidate is not None
        return candidate if candidate is not None else primary

    def _recover(self, image):
        candidates = []
        for name, transform in self.recovery_views.items():
            result = self._match(image, [(0, transform)], (80, 56))
            if result['accepted']:
                result['view'] = name
                candidates.append(result)
        if len({item['category'] for item in candidates}) == 1:
            return max(candidates, key=lambda item: item['score'])
        return None

    def _match(self, image, transforms, size):
        scores = {}
        for angle, transform in transforms:
            if abs(angle) > 5 and len(scores) == len(CARD_CATEGORIES):
                ranked = sorted(scores.values(), reverse=True)
                if ranked[0][0] >= .60 and ranked[0][0] - ranked[1][0] >= .20:
                    break
            plane = cv2.warpPerspective(image, transform, size, borderMode=cv2.BORDER_REPLICATE)
            detail = normalize(plane)
            for number, rotation, template in self.templates:
                correlation = cv2.matchTemplate(detail, template, cv2.TM_CCOEFF_NORMED)
                _, score, _, offset = cv2.minMaxLoc(correlation)
                name = CARD_CATEGORIES[(number - 1) // 2]
                if name not in scores or score > scores[name][0]:
                    scores[name] = score, number, rotation - angle, offset
        best, second = sorted(scores, key=scores.get, reverse=True)[:2]
        score, number, rotation, offset = scores[best]
        margin = score - scores[second][0]
        result = dict(method='template', category=best, template=number,
                      score=score, margin=margin, rotation=rotation, offset=offset)
        result['accepted'] = valid_card_match(result)
        return result
