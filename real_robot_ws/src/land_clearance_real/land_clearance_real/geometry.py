"""Explicit four-vertex containment in map coordinates (including body offsets)."""
import math


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def inside_point(map_pose, box_pose, footprint, box):
    if map_pose is None:
        return False
    values = (*map_pose, box_pose['x'], box_pose['y'], box_pose['box_yaw_rad'],
              *footprint.values(), *box.values())
    if not all(math.isfinite(v) for v in values):
        return False
    x, y, yaw = map_pose
    c, s = math.cos(yaw), math.sin(yaw)
    heading = box_pose['box_yaw_rad']
    bc, bs = math.cos(heading), math.sin(heading)
    for sx, sy in ((-1, -1), (-1, 1), (1, -1), (1, 1)):
        bx = sx * footprint['half_length'] + footprint.get('x_offset', 0.)
        by = sy * footprint['half_width'] + footprint.get('y_offset', 0.)
        dx = x + c * bx - s * by - box_pose['x']
        dy = y + s * bx + c * by - box_pose['y']
        lx, ly = bc * dx + bs * dy, -bs * dx + bc * dy
        if (abs(lx) > box['length'] / 2 - box['margin']
                or abs(ly) > box['width'] / 2 - box['margin']):
            return False
    return True
