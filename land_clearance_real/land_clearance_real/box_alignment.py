"""Measure a local parking error against the stationary, centred laser scan."""
import json
import math

import numpy as np


def chassis_points(ranges, start, step):
    angles = start + np.arange(len(ranges)) * step
    return np.column_stack((.06 - ranges * np.cos(angles), -ranges * np.sin(angles)))


class BoxReference:
    def __init__(self, path):
        data = json.loads(path.read_text())
        ranges = np.array(data['ranges_mm'], dtype=float) / 1000
        self.start = data['angle_min']
        self.step = data['angle_increment']
        self.points = chassis_points(ranges, self.start, self.step)
        before = np.roll(self.points, 4, axis=0)
        after = np.roll(self.points, -4, axis=0)
        tangent = after - before
        length = np.linalg.norm(tangent, axis=1)
        self.normals = tangent[:, ::-1] * [-1, 1] / np.maximum(length[:, None], 1e-6)
        midpoint = .5 * (before + after)
        self.usable = ((ranges > .3) & (length > .025) & (length < .36)
                       & (np.linalg.norm(midpoint - self.points, axis=1) < .035))
        if self.usable.sum() < 220:
            raise ValueError('insufficient parking reference data')

    def measure(self, scan):
        if scan.header.frame_id != 'laser_link' or not math.isfinite(scan.angle_min):
            return None
        ranges = np.asarray(scan.ranges, dtype=float)
        valid = ((ranges >= max(.30, scan.range_min)) & (ranges <= min(5., scan.range_max)))
        if valid.sum() < 240 or not 6. < abs(scan.angle_increment) * len(ranges) < 6.4:
            return None
        points = chassis_points(np.where(valid, ranges, 0.), scan.angle_min, scan.angle_increment)[valid]
        translation = np.zeros(2)
        yaw = 0.
        for tolerance in (.16, .09, .05, .035, .025):
            cosine, sine = math.cos(yaw), math.sin(yaw)
            rotated = points @ np.array([[cosine, sine], [-sine, cosine]])
            aligned = rotated + translation
            angle = np.arctan2(-aligned[:, 1], .06 - aligned[:, 0])
            bearing = np.remainder(angle - self.start + .5 * self.step, 2 * np.pi)
            index = np.minimum((bearing / self.step).astype(int), len(self.points) - 1)
            normals = self.normals[index]
            delta = self.points[index] - aligned
            residual = (delta * normals).sum(axis=1)
            keep = (self.usable[index] & (np.abs(residual) < tolerance)
                    & (np.linalg.norm(delta, axis=1) < max(.08, tolerance * 2)))
            if keep.sum() < max(180, .5 * len(points)):
                return None
            spin = rotated[:, 0] * normals[:, 1] - rotated[:, 1] * normals[:, 0]
            system = np.column_stack((normals, spin))[keep]
            update, _, _, singular = np.linalg.lstsq(system, residual[keep], rcond=None)
            if singular[-1] < .15 * singular[0]:
                return None
            translation += update[:2]
            yaw += update[2]
        sectors = np.bincount(index[keep] * 8 // len(self.points), minlength=8)
        if (np.count_nonzero(sectors >= 12) < 6 or np.median(np.abs(residual[keep])) > .012
                or np.linalg.norm(translation) > .095 or abs(yaw) > math.radians(6)):
            return None
        return float(translation[0]), float(translation[1]), yaw
