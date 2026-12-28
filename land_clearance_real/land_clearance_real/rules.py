"""Public category mapping preserved from main; no simulator coordinates."""
from .geometry import inside_point, wrap
from .safety import limit_planar

CATEGORIES = ('collapsed_ruins', 'landslide', 'trapped_people', 'damaged_vehicle', 'rescue_camp')
CARD_CATEGORIES = ('collapsed_ruins', 'damaged_vehicle', 'landslide', 'rescue_camp', 'trapped_people')


def valid_card_match(item):
    number = item['template']
    return (type(number) is int and 1 <= number <= 10
            and item['category'] == CARD_CATEGORIES[(number - 1) // 2]
            and .49 <= item['score'] <= 1.
            and .13 <= item['margin'] <= item['score'] + 1.)


def valid_recognition(item):
    if item['accepted'] is not True or item['category'] not in CATEGORIES:
        return False
    method = item.get('method', 'onnx')
    if method == 'template':
        return valid_card_match(item)
    return (method == 'onnx' and .75 <= item['prob'] <= 1.
            and 0 <= item['top2_prob'] <= 1.
            and item['prob'] - item['top2_prob'] >= .25)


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

def target_id(point, category):
    """把视觉类别转换成规则规定的靶号；这是规则映射，不是图片答案。"""
    # 先取类别在 CATEGORIES 中的下标 0..4。
    index = CATEGORIES.index(category)
    # 规则映射：1 号点恒为 0（固定靶不编号）；2 号点用下标+1 得到 1..5；
    # 其余点（3/4 号移动靶）用查表 (6,6,7,7,8)[index]。
    # 三目运算符左结合，等价于：point==1 ? 0 : (point==2 ? index+1 : 查表)。
    return 0 if point == 1 else index + 1 if point == 2 else (6, 6, 7, 7, 8)[index]
