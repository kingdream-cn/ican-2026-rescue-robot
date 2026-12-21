# 本模块是比赛的“规则真值表”：任务点坐标、识别话术、类别→靶号映射、
# 限速函数与整车在框判定。它只提供规则常量与纯函数，不做任何视觉计算。
"""Public V1.0 land-task rules; no random texture assignments are read."""
import math  # 标准库数学函数：pi、三角函数、hypot 等

# 图像类别的固定顺序（下标 0..4）。该顺序被 target_id 用来推导靶号，
# 因此不能随意调换，否则类别到靶号的映射会出错。
CATEGORIES = ('collapsed_ruins', 'landslide', 'trapped_people', 'damaged_vehicle', 'rescue_camp')
# 每个类别对应的语音播报话术：识别成功后由任务节点朗读，向裁判说明识别结果。
PHRASES = {
    # 坍塌废墟
    'collapsed_ruins': '已识别到坍塌废墟，前方道路被废墟阻断，开始清除障碍，打通救援通道。',
    # 滑坡塌方
    'landslide': '已识别到滑坡塌方，落石阻断救援道路，开始清除障碍，打通救援通道。',
    # 被困人员
    'trapped_people': '已识别到被困人员，救援通道存在障碍，开始清除障碍，实施被困人员救援。',
    # 受损车辆
    'damaged_vehicle': '已识别到受损车辆，车辆阻碍救援通道，开始清除障碍，实施被困人员救援。',
    # 救援营地
    'rescue_camp': '已识别到救援营地，前方存在障碍，开始清除障碍，建立救援通道。',
}
# center x, center y, shooting heading, target-plane distance, point heading
# 任务点参数表：键为点位编号 1..4，值为 5 元组
#   (框中心 x, 框中心 y, 射击朝向, 到靶面的距离, 到达点朝向)
# 坐标单位为米；角度单位为弧度。
POINTS = {
    # 1 号固定靶点：射击/到达朝向均为 0（+x 方向），距靶面约 1.544 m
    1: (0.030951, -1.359743, 0.0, 1.544049, 0.0),
    # 2 号轮式靶点：朝向 0（+x 方向），距靶面约 1.548 m
    2: (0.027137, -2.700000, 0.0, 1.547863, 0.0),
    # 3 号移动靶点：从 -π/2 方向射击，到达朝向 +π/2
    3: (1.120240, -1.913890, -math.pi / 2, 1.056110, math.pi / 2),
    # 4 号移动靶点：从 +π/2 方向射击，到达朝向 +π/2
    4: (1.120112, -0.784766, math.pi / 2, 1.054766, math.pi / 2),
}
# 点位编号 → 仿真中靶标模型/命名，供任务节点发布指令或调试时参考。
TARGET_NAMES = {1: 'target_fixed', 2: 'target_wheel', 3: 'target_moving_3', 4: 'target_moving_4'}


def target_id(point, category):
    """把视觉类别转换成规则规定的靶号；这是规则映射，不是图片答案。"""
    # 先取类别在 CATEGORIES 中的下标 0..4。
    index = CATEGORIES.index(category)
    # 规则映射：1 号点恒为 0（固定靶不编号）；2 号点用下标+1 得到 1..5；
    # 其余点（3/4 号移动靶）用查表 (6,6,7,7,8)[index]。
    # 三目运算符左结合，等价于：point==1 ? 0 : (point==2 ? index+1 : 查表)。
    return 0 if point == 1 else index + 1 if point == 2 else (6, 6, 7, 7, 8)[index]


def wrap(angle):
    # 航向差限制到 [-π, π]，例如 +179° 到 -179° 应转 2° 而非 358°。
    # 原理：atan2(sin, cos) 把任意角映射回"同一方向的最小等价角"。
    return math.atan2(math.sin(angle), math.cos(angle))


def limit_planar(x, y, maximum=0.49):
    # 裁判限制的是合速度。等比例缩放保留运动方向，不能分别截断两个轴。
    # 先做合法性检查：三个数都必须是有限值，且 0 < maximum <= 0.49。
    if not all(math.isfinite(v) for v in (x, y, maximum)) or not 0 < maximum <= 0.49:
        # 参数不合法直接报错，避免带着 NaN/超限值继续下发速度指令。
        raise ValueError('Velocity must be finite; limit must be in (0, 0.49].')
    # 合速度 v = hypot(x, y)；scale = min(1, maximum/v) 表示"最多缩小到上限"。
    # 分母用 max(..., 1e-12) 防止 x=y=0 时除零（此时 scale=1，结果仍为 0）。
    scale = min(1.0, maximum / max(math.hypot(x, y), 1e-12))
    # 两个分量同乘 scale：方向不变、合速度模长不超过 maximum。
    return x * scale, y * scale


def inside_point(x, y, yaw, point, margin=0.005):
    """转到点位坐标系后，检查旋转车体在两轴的最大投影都能容纳。

    0.18/0.16 是保守整车长宽的一半；公式来自矩形四个角的坐标极值。
    轮胎 STL 经 URDF 固定关节旋转后横向接近 ±0.16 m，不能只用
    底盘碰撞盒宽度或原 Nav2 的 ±0.13 m 代替整车视觉边界。
    margin 为额外 5 mm 余量。车中心在框内不能证明整车在框内。
    """
    # 取出该任务点的框中心 (cx, cy) 与点朝向 heading（忽略中间的射击朝向/距离）。
    cx, cy, _, _, heading = POINTS[point]
    # 车中心相对于框中心的偏移量。
    dx, dy = x - cx, y - cy
    # 重点：把偏移从世界系旋转到"框坐标系"，按 -heading 做二维旋转：
    #   lx 为沿框长边方向的分量，ly 为沿框短边方向的分量。
    lx = math.cos(heading) * dx + math.sin(heading) * dy
    ly = -math.sin(heading) * dx + math.cos(heading) * dy
    # 车体朝向 yaw 与框朝向 heading 的夹角 a：决定车矩形投影到两轴的半宽高。
    a = yaw - heading
    # Entire configured Nav2 footprint must fit on the task rectangle.
    # 车半长 L=0.18、半宽 W=0.16；旋转 a 后在框两轴上的半投影：
    #   rx = |cos a|*L + |sin a|*W，ry = |sin a|*L + |cos a|*W。
    # 这是"旋转矩形的轴对齐包围盒"公式，即四角坐标的极值差之半。
    rx = abs(math.cos(a)) * 0.18 + abs(math.sin(a)) * 0.16
    ry = abs(math.sin(a)) * 0.18 + abs(math.cos(a)) * 0.16
    # 两个轴都要满足：中心偏移 + 车半投影 + 余量 <= 框半长/半宽。
    # 0.52971/0.38454 为任务框的长、宽（米），除以 2 得半长半宽。
    return abs(lx) + rx + margin <= 0.52971 / 2 and abs(ly) + ry + margin <= 0.38454 / 2
