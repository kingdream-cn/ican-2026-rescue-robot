# 视觉识别模块：仅用摄像头识别地面图片（透视矫正+NCC 或 SIFT+单应），
# 以及靶标 9×9 编码识别、环靶圆度识别，并提供一个运行识别的 ROS 2 节点。
"""Camera-only recognition of ground pictures and legacy target markers."""
import json  # 解析/生成 ROS String 消息里的 JSON 请求与结果
from pathlib import Path  # 以面向对象方式遍历模板图片目录
import cv2  # OpenCV：图像处理、特征、模板匹配、几何变换
import numpy as np  # 数值/数组运算
from .rules import CATEGORIES  # 复用规则里的类别顺序，保证识别与规则一致


def ordered_corners(points):
    # 把任意 4 个点整理成"左上、右上、右下、左下"固定顺序，
    # 供透视变换使用（顺序错会导致矫正图翻转/错位）。
    # 先转成 float32 的 4×2 数组，reshape 保证形状规范。
    pts = np.asarray(points, dtype=np.float32).reshape(4, 2)
    # Sum/difference corner ordering duplicates vertices on shallow trapezoids.
    # 说明：用"和/差"排序顶点在浅梯形上会重复顶点，所以改用更稳的分行排序。
    # 按 y 坐标排序：前两点是上方两点，后两点是下方两点。
    rows = pts[np.argsort(pts[:, 1])]
    # 上方两点再按 x 排序，得到左上、右上。
    top = rows[:2][np.argsort(rows[:2, 0])]
    # 下方两点再按 x 排序，得到左下、右下。
    bottom = rows[2:][np.argsort(rows[2:, 0])]
    # 按 左上→右上→右下→左下 的顺序返回。
    return np.float32([top[0], top[1], bottom[1], bottom[0]])


def binary(image, size=100):
    # 把输入图统一缩放到 size×size，再生成二值图（模板预处理用）。
    # INTER_AREA 缩小抗摩尔纹、保留灰度均值，适合下采样。
    image = cv2.resize(image, (size, size), interpolation=cv2.INTER_AREA)
    # 先 3×3 高斯模糊去噪；再 OTSU 自动阈值 + 正向二值化（暗→0，亮→255）。
    # 重点：OTSU 依据灰度直方图自动选取使"类间方差最大"的阈值，无需人工指定。
    return cv2.threshold(cv2.GaussianBlur(image, (3, 3), 0), 0, 255,
                         cv2.THRESH_BINARY + cv2.THRESH_OTSU)[1]


class GroundRecognizer:
    # 地面图片识别器：加载官方候选模板，提供"地面边界透视矫正+NCC"
    # 与"SIFT 特征+单应性 RANSAC"两条互补路径。
    def __init__(self, directory):
        # 创建 SIFT 特征检测器：最多 1400 个特征点；
        # contrastThreshold=0.025 降低对比度门限，保留更多弱特征。
        self.sift = cv2.SIFT_create(nfeatures=1400, contrastThreshold=0.025)
        # 暴力匹配器：用 L2 距离比较 SIFT 描述子。
        self.matcher = cv2.BFMatcher(cv2.NORM_L2)
        # 存放 SIFT 模板：每项为 (类别, 灰度图尺寸, 关键点, 描述子)。
        self.templates = []
        # 存放 NCC 灰度模板：每项为 (类别, 灰度图)。
        self.color_templates = []
        # 遍历模板目录下所有文件（sorted 保证加载顺序稳定）。
        for path in sorted(Path(directory).glob('*')):
            # 文件名形如 "<类别>_xxx"；从中解析类别，无法归类则为 None。
            category = next((c for c in CATEGORIES if path.stem.startswith(c + '_')), None)
            # 非候选图片文件直接跳过。
            if category is None:
                continue
            # 以灰度方式读取模板图片。
            gray = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
            # 读取失败（损坏/不存在）则跳过。
            if gray is None:
                continue
            # 保存原始灰度模板，供 NCC 路径使用。
            self.color_templates.append((category, gray))
            # 缩放使最长边为 600 px：兼顾特征质量与计算量。
            gray = cv2.resize(gray, None, fx=600 / max(gray.shape), fy=600 / max(gray.shape))
            # 计算 SIFT 关键点与描述子（用于后续特征匹配）。
            keys, desc = self.sift.detectAndCompute(gray, None)
            # 有有效描述子才记录为 SIFT 模板。
            if desc is not None:
                self.templates.append((category, gray.shape, keys, desc))
        # 候选模板：全国初评新图 10 张 + 旧图 10 张兜底，共 20 张。
        if len(self.templates) not in (10, 20):
            raise ValueError('Expected 10 or 20 official candidate picture templates.')

    def detect(self, image, point=None):
        # 第一优先：用"地面边界透视矫正 + NCC"识别（对浅视角更稳）。
        rectified = self.rectified_match(image, point)
        # 若该方法给出结果就直接返回；否则回退到 SIFT 特征匹配。
        if rectified is not None:
            return rectified
        # 转灰度，供 SIFT 使用。
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        # 构造掩膜：只在画面下半部（地面区）检测特征，排除墙面/天空干扰。
        mask = np.zeros_like(gray)
        # 第 51% 高度以下置 255（有效），以上为 0（屏蔽）。
        mask[int(gray.shape[0] * 0.51):, :] = 255
        # 在掩膜范围内检测关键点与描述子。
        keys, desc = self.sift.detectAndCompute(gray, mask)
        # 特征太少（<8）不足以可靠匹配，判无结果。
        if desc is None or len(keys) < 8:
            return None
        # 每类记录最大内点数作为得分。
        scores = {}
        # 逐个模板做特征匹配与几何校验。
        for category, shape, tkeys, tdesc in self.templates:
            # 对每个模板描述子取最近的两个近邻（k=2），用于比值判据。
            pairs = self.matcher.knnMatch(tdesc, desc, k=2)
            # 重点：Lowe 比值判据——最近距离 < 0.70×次近距离才算可靠匹配，
            # 可过滤歧义/误匹配。此处把结果展平成 good 列表。
            good = [a for pair in pairs if len(pair) == 2 for a, b in [pair]
                    if a.distance < 0.70 * b.distance]
            # 可靠匹配少于 8 对，无法拟合单应，跳过该模板。
            if len(good) < 8:
                continue
            # 模板侧匹配点坐标（源点），整理成 findHomography 需要的 N×1×2。
            src = np.float32([tkeys[m.queryIdx].pt for m in good]).reshape(-1, 1, 2)
            # 场景侧匹配点坐标（目标点）。
            dst = np.float32([keys[m.trainIdx].pt for m in good]).reshape(-1, 1, 2)
            # 重点：用 RANSAC 估计单应矩阵 H（3×3），把模板平面映射到场景平面。
            # RANSAC 反复随机抽取最小点集拟合 H，剔除重投影误差超阈值(3.0 px)
            # 的外点；inliers 标记被接受的内点。
            h, inliers = cv2.findHomography(src, dst, cv2.RANSAC, 3.0)
            # 估计失败（h 为空）则跳过。
            if h is None or inliers is None:
                continue
            # 内点数量。
            count = int(inliers.sum())
            # 内点太少，或内点占比 < 0.5，判不可信，跳过。
            if count < 8 or count / len(good) < 0.5:
                continue
            # 取模板图像的高 th、宽 tw。
            th, tw = shape
            # 重点：把模板四角 (0,0)-(tw,0)-(tw,th)-(0,th) 经 H 投影到场景，
            # 得到模板在画面中的四边形顶点（用于可见性/位置判断）。
            corners = cv2.perspectiveTransform(np.float32(
                [[[0, 0]], [[tw, 0]], [[tw, th]], [[0, th]]]), h).reshape(4, 2)
            # 多重几何合理性检查，任一条不满足即跳过：
            #  - 投影角点必须全为有限值（排除发散）；
            #  - 四边形必须是凸的；
            #  - 面积在 (800, 0.65×画面) 之间（太小/太大都不可信）；
            #  - 四边形质心 y 必须在画面下半部（地面才可能贴图）。
            if (not np.isfinite(corners).all() or not cv2.isContourConvex(corners)
                    or not 800 < abs(cv2.contourArea(corners)) < gray.size * .65
                    or corners.mean(axis=0)[1] < gray.shape[0] * .53):
                continue
            # 该类别得分取历史最高内点数（同一类别可能有多个模板）。
            scores[category] = max(count, scores.get(category, 0))
        # 按得分从高到低排序。
        ranked = sorted(scores.items(), key=lambda x: x[1], reverse=True)
        # 无候选，或最高分领先次高分不足 3（区分度不足），判无结果。
        if not ranked or (len(ranked) > 1 and ranked[0][1] - ranked[1][1] < 3):
            return None
        # 返回类别与内点数。
        return {'category': ranked[0][0], 'inliers': ranked[0][1]}

    def rectified_match(self, image, point=None):
        # The official floor is purple; use its visible boundary to undo the
        # severe ground-plane perspective before comparing the picture pixels.
        # 官方地面是紫色：先分割出紫色地面，用其可见边界推回（逆掉）
        # 严重的地面透视，再做像素级模板相关（NCC）比较。
        # 转 HSV 颜色空间，便于按色相/饱和度阈值分割紫色地面。
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        # 生成紫色掩膜：H∈[105,155]、S∈[85,255]、V∈[30,255] 的像素置 255。
        floor = cv2.inRange(hsv, np.array([105, 85, 30]), np.array([155, 255, 255]))
        # 取反：非紫色（应为图片/障碍）区域置 255，突出要找的图片区域。
        mask = cv2.bitwise_not(floor)
        # 取画面高 h、宽 w。
        h, w = image.shape[:2]
        # 屏蔽上部 54.5%：排除远处墙面等干扰。
        mask[:int(h*.545)] = 0
        # 屏蔽下部 68% 以下：排除可见的车头罩（会挡住地面图片）。
        mask[int(h*.68):] = 0  # exclude the visible robot hood
        # 形态学闭运算（先膨胀后腐蚀）：弥合小孔洞/断裂，使图片区域更完整。
        # 结构元是 5×9 的矩形核。
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 9), np.uint8))
        # 查找外轮廓。
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        # 存放疑似图片四边形的几何候选。
        candidates = []
        # 逐个轮廓做四边形拟合。
        for c in contours:
            # 求凸包：去掉凹陷毛刺，便于逼近为四边。
            hull = cv2.convexHull(c)
            # 多边形逼近：epsilon 取凸包周长的 2.5%，拟合出少量顶点。
            approx = cv2.approxPolyDP(hull, .025*cv2.arcLength(hull, True), True)
            # 恰好四边，且面积在 (1500, 0.20×画面) 之间，视为候选四边形。
            if len(approx) == 4 and 1500 < cv2.contourArea(approx) < h*w*.20:
                candidates.append(approx)
        # 图片自身可能有紫色像素，导致地面分割裁掉图片角点。
        # 固定相机/0.75 m 观察位置的标定四角作为几何候选；只表示
        # 图片应在何处，不包含类别答案。仍必须通过图像内容的严格匹配。
        # 1/2 点从矩形长边观察，3/4 点从短边观察，投影比例不同。
        # 预标定的图片四角坐标（800×600 基准分辨率下），键为观察方向分组。
        calibration = {1: [[252,464],[545,464],[682,529],[116,528]],
                       3: [[282,460],[489,460],[638,548],[138,548]]}
        # 依任务点选择观察朝向：1/2 用长边(键 1)，3/4 用短边(键 3)，
        # 未指定时同时尝试两种。
        keys = (1,) if point in (1,2) else (3,) if point in (3,4) else (1,3)
        # 把标定坐标按实际画面尺寸缩放，得到候选四边形列表。
        quads = [np.float32(calibration[k]) * [w/800,h/800] for k in keys]
        # 若从轮廓找到了真实四边形，也加入候选（与标定候选并列比较）。
        if candidates:
            quads.append(ordered_corners(max(candidates, key=cv2.contourArea)))
        # 转灰度，NCC 只比较灰度结构。
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        # 存放所有透视矫正后的图片小片（不同裁边组合）。
        patches = []
        for corners in quads:
            # 重点：由候选四角 → 240×160 标准矩形求透视变换矩阵（4 点对应定单应）。
            transform = cv2.getPerspectiveTransform(np.float32(corners),
                         np.float32([[0,0],[239,0],[239,159],[0,159]]))
            # 按该矩阵做透视矫正（正视图化），输出 240×160 灰度图。
            patch = cv2.warpPerspective(gray, transform, (240,160))
            # 比较尺寸降为 120×80，减少计算延迟，避免识别结果到达时过期。
            # 枚举少量裁边（上下各切 cut、左右各切 side），统一缩放到 120×80
            # 后加入 patches，用于补偿成像误差。
            patches.extend(cv2.resize(patch[:160-cut, side:240-side], (120,80))
                           for cut in (0,8,16,24) for side in (0,5))
        # 每类的最高 NCC 相关度得分。
        scores = {}
        # 相机斜看地面时，轮廓包含图片底座的黑色侧面。枚举少量裁边，
        # 再统一尺寸：只补偿成像误差，不读取场景的随机分配答案。
        # NCC 比较灰度结构而非绝对亮度；仍保留最低分和类别间差距门槛。
        for category, template in self.color_templates:
            # 该类别的初始最佳分（相关度范围约 [-1, 1]）。
            best = -1.
            # 模板可能以 4 个不同方向出现，逐一旋转比较取最高。
            for rotation in range(4):
                # 模板旋转 90°×rotation 后缩放到 240×160（与矫正片同尺寸）。
                reference = cv2.resize(np.ascontiguousarray(np.rot90(template, rotation)), (240,160))
                # 矫正不能恢复浅视角丢失的细节，模板轻度低通后与实际采样相匹配。
                # 轻度高斯模糊（σ=2）模拟浅视角的高频损失，提高相关性可比性。
                reference = cv2.GaussianBlur(reference, (0, 0), 2.)
                # 裁掉模板边缘 10/12 像素，避开黑边与透视残差。
                reference = reference[10:-10, 12:-12]
                # 再缩到 108×70，与候选 patches（120×80）留出可滑动余量。
                reference = cv2.resize(reference, (108,70))
                # 重点：TM_CCOEFF_NORMED 是归一化互相关(NCC)——各自先减均值
                # 再求相关并除以标准差，得到对亮度/对比度不敏感、取值在
                # [-1,1] 的相似度。在所有候选小片上取最大响应。
                score = max(float(cv2.matchTemplate(candidate, reference,
                            cv2.TM_CCOEFF_NORMED).max()) for candidate in patches)
                # 取 4 个旋转中的最高分。
                best = max(best, score)
            # 该类别取所有模板/候选中的最高分。
            scores[category] = max(best, scores.get(category, -1.))
        # 类别按得分降序排序。
        ranked = sorted(scores.items(), key=lambda v: v[1], reverse=True)
        # 浅视角会丢失高频细节；以随机透视回归标定最低相关度，
        # 同时提高不同类别之间的分差要求，并由任务端三帧再次确认。
        # 门限：最高相关度 < 0.55，或与次高差 < 0.12，判无结果。
        if ranked[0][1] < .55 or ranked[0][1]-ranked[1][1] < .12:
            return None
        # 返回类别与该方法的相关度（inliers 置 0 表示非特征法）。
        return {'category': ranked[0][0], 'inliers': 0, 'correlation': ranked[0][1],
                'method': 'visible_ground_boundary_perspective'}


class TargetRecognizer:
    # 靶标识别器：读 9×9 编码靶（含 8 种纹理模板）与环靶（圆度检测）。
    @staticmethod
    def cell_variants(patch):
        # 15 px 靶框的一像素角点误差在矫正图上很大。枚举约半像素
        # 的网格偏移；积分图同时采样 9×25 个小区域，避免逐格 Python 循环。
        # 生成 9 种直角网格偏移（dx、dy 各取 -3/0/3），补偿角点误差。
        shifts = np.array([(dx,dy) for dx in (-3,0,3) for dy in (-3,0,3)])
        # 编码在 9×9 网格中央的 5×5 内；每格取中部 0.25~0.75 区间。
        # lo/hi 为采样区间的下/上边界（相对整图 100 像素）。
        lo = ((2+np.arange(5)+.25)*100/9).astype(int)
        hi = ((2+np.arange(5)+.75)*100/9).astype(int)
        # 把 x/y 边界与 9 种偏移组合，得到每种偏移下的采样框。
        xl, xh = lo[None,None,:]+shifts[:,0,None,None], hi[None,None,:]+shifts[:,0,None,None]
        yl, yh = lo[None,:,None]+shifts[:,1,None,None], hi[None,:,None]+shifts[:,1,None,None]
        # 重点：积分图(integral image)预计算前缀和，使任意矩形区域的灰度
        # 只需 4 次查表相减即可得到，避免逐像素累加。
        integral = cv2.integral(patch)
        # 用积分图算每个采样小区域的平均灰度：
        # 区域和 = I[yh,xh]-I[yl,xh]-I[yh,xl]+I[yl,xl]，再除以区域像素数。
        values = (integral[yh,xh]-integral[yl,xh]-integral[yh,xl]+integral[yl,xl])/((yh-yl)*(xh-xl))
        # 每种偏移用 (最小+最大)/2 作自适应阈值，转成 0/1 编码。
        threshold = (values.min(axis=(1,2))+values.max(axis=(1,2)))[:,None,None]/2
        return values > threshold

    @staticmethod
    def cells(patch):
        """官方图案是 9×9 网格，中间 5×5 承载编码。

        仅采样每格中部，避开抗锯齿边缘；比较编码而非大面积公共黑边。
        """
        # 对 5×5 每格取中部 0.25~0.75 区间的灰度均值（用索引切片直接取）。
        values = np.array([[np.mean(patch[int((2+y+.25)*100/9):int((2+y+.75)*100/9),
            int((2+x+.25)*100/9):int((2+x+.75)*100/9)]) for x in range(5)] for y in range(5)])
        # 以 (min+max)/2 为阈值，把灰度均值二值化成 5×5 编码矩阵。
        return values > (values.min()+values.max())/2

    def __init__(self, directory):
        # 模板表：靶号 → 100×100 二值模板。
        self.templates = {}
        # 依次读取 1..5 号靶的纹理模板图片。
        for i in range(1, 6):
            # 读取 <i>.png 灰度图。
            image = cv2.imread(str(Path(directory) / f'{i}.png'), cv2.IMREAD_GRAYSCALE)
            # 读取成功则二值化后存入模板表。
            if image is not None:
                self.templates[i] = binary(image)
        # 读取 board.png：一张包含 6/7/8 号靶纹理的拼板。
        board = cv2.imread(str(Path(directory) / 'board.png'), cv2.IMREAD_GRAYSCALE)
        if board is not None:
            # 复制一份用于处理，避免改动原图。
            clean = board.copy()
            # 把上下各 5 行、左右各 5 列置白，去掉拼板边框。
            clean[:5] = clean[-5:] = 255
            clean[:, :5] = clean[:, -5:] = 255
            # 反二值化（阈值 60）后找外轮廓，定位拼板上的各块纹理。
            contours, _ = cv2.findContours(cv2.threshold(clean, 60, 255, cv2.THRESH_BINARY_INV)[1],
                                          cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            # 收集合格纹理块（连同其 x 坐标用于排序）。
            crops = []
            for c in contours:
                # 轮廓的外接矩形。
                x, y, w, h = cv2.boundingRect(c)
                # 面积足够大(>10000)且近似方形(宽高比 0.75~1.25)才收下。
                if w * h > 10000 and .75 < w / h < 1.25:
                    crops.append((x, board[y:y+h, x:x+w]))
            # 从左到右排序得到 6/7/8 号纹理，各自二值化后存入模板表。
            for i, (_, crop) in zip((6, 7, 8), sorted(crops, key=lambda v: v[0])):
                self.templates[i] = binary(crop)
        # 校验模板齐全（应为 1..8）。
        if set(self.templates) != set(range(1, 9)):
            raise ValueError('Missing target texture templates 1..8.')
        # 模板不随帧改变，编码只计算一次；避免每个轮廓重复采样 8 份模板。
        # 预计算每个模板的 5×5 编码。
        self.codes = {i: self.cells(t) for i, t in self.templates.items()}
        # 预生成所有"靶号×4 旋转"的编码模式堆叠：形状 (8×4, 5, 5)，
        # 用于后续一次性向量化比对。
        self.patterns = np.stack([np.rot90(self.codes[i], k) for i in range(1,9) for k in range(4)])

    def markers(self, image):
        # 转灰度。
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        # 收集不同阈值下找到的候选轮廓。
        contours = []
        # 黑色靶框贴在深灰墙面：65 阈值会把整面墙粘成一个轮廓。
        # 多个较低阈值分离靶框，之后用严格编码匹配拒绝背景候选。
        for threshold in (20, 30, 40, 65):
            # 反二值化：暗于阈值的像素置 255，突出黑色靶框。
            dark = cv2.threshold(gray, threshold, 255, cv2.THRESH_BINARY_INV)[1]
            # 屏蔽画面中心偏下区域，排除车头/近景干扰。
            dark[image.shape[0] // 2 + 25:] = 0
            # 查找外轮廓。
            found, _ = cv2.findContours(dark, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            # 追加到候选列表。
            contours.extend(found)
        # 检测结果列表。
        detections = []
        for c in contours:
            # 轮廓面积。
            area = cv2.contourArea(c)
            # 面积须在 (50, 0.05×画面) 之间，排除过小噪点与过大背景。
            if not 50 < area < image.shape[0] * image.shape[1] * .05:
                continue
            # 多边形逼近（epsilon = 周长 3.5%）。
            approx = cv2.approxPolyDP(c, .035 * cv2.arcLength(c, True), True)
            # 必须是四边且为凸，才算矩形靶框。
            if len(approx) != 4 or not cv2.isContourConvex(approx):
                continue
            # 整理四角顺序。
            corners = ordered_corners(approx)
            # 计算四条边长。
            sides = [np.linalg.norm(corners[(i+1) % 4] - corners[i]) for i in range(4)]
            # 最短边须 >7 px，且最长/最短 <1.8，排除过扁/退化的四边形。
            if min(sides) < 7 or max(sides) / min(sides) > 1.8:
                continue
            # 重点：由四角求单应，把靶框透视矫正成 100×100 正视图（消除倾斜）。
            h = cv2.getPerspectiveTransform(corners, np.float32([[0, 0], [99, 0], [99, 99], [0, 99]]))
            # 矫正后取多种网格偏移的编码（cell_variants 返回 9×5×5 布尔编码）。
            patches = self.cell_variants(cv2.warpPerspective(gray, h, (100, 100)))
            # 重点：把候选编码(9×5×5)与全部模板模式(32×5×5)广播比较，
            # 逐元素相等取均值即得每个"候选偏移×模式"的相似度(9×32)。
            similarities = (patches[:,None,:,:] == self.patterns[None,:,:,:]).mean(axis=(2,3))
            # 存放本轮廓中通过门限的候选（得分、分差、靶号）。
            qualified = []
            # 把 32 种模式重排成 (9 偏移, 8 靶号, 4 旋转)，对旋转取最大，
            # 得到每个偏移下每个靶号的最高相似度。
            for scores in similarities.reshape(9,8,4).max(axis=2):
                # 该偏移下按相似度降序的 (分, 靶号) 列表。
                ranked = sorted([(float(score), i+1) for i, score in enumerate(scores)], reverse=True)
                # 门限：最高分 >=0.96 且领先次高至少 0.08，才算合格。
                if ranked[0][0] >= .96 and ranked[0][0]-ranked[1][0]+1e-9 >= .08:
                    qualified.append((ranked[0][0], ranked[0][0]-ranked[1][0], ranked[0][1]))
            # 无合格项则跳过。
            if not qualified:
                continue
            # 按得分排序取最优。
            qualified.sort(reverse=True)
            best_score, _, best_id = qualified[0]
            # 比较类别分差时必须使用同一采样网格；不同网格的最高分
            # 不能拼成一个虚假的竞争结果。同等最佳网格有不同 ID 时拒识。
            # 若同一最高分对应多个不同靶号，说明区分不开，拒识。
            if len({i for s, _, i in qualified if s == best_score}) != 1:
                continue
            # 靶框中心（四角均值）作为定位坐标。
            center = corners.mean(axis=0)
            # 记录一条检测：靶号、得分、中心 x/y、平均边长。
            detections.append({'id': best_id, 'score': best_score,
                               'x': float(center[0]), 'y': float(center[1]),
                               'size': float(np.mean(sides))})
        # 去重：按得分降序，抑制中心距离 <5 px 的重复检测。
        unique = []
        for item in sorted(detections, key=lambda d: d['score'], reverse=True):
            if not any(np.hypot(item['x']-d['x'], item['y']-d['y']) < 5 for d in unique):
                unique.append(item)
        return unique

    @staticmethod
    def ring(image):
        # 环靶识别：在 HSV 中提取红色圆环，再用圆度筛选。
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        # 红色在 HSV 中跨 0 度，需两段色相共同构成红色掩膜（低段 0~15）。
        mask = cv2.inRange(hsv, np.array([0, 80, 45]), np.array([15, 255, 255]))
        # 叠加高段（165~179）的红色掩膜，两者按位或合成完整红色区域。
        mask |= cv2.inRange(hsv, np.array([165, 80, 45]), np.array([179, 255, 255]))
        # 屏蔽画面中心偏下区域，排除车头/近景。
        mask[image.shape[0] // 2 + 20:] = 0
        # 查找外轮廓。
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        # 候选圆列表。
        candidates = []
        for c in contours:
            # 轮廓面积与周长（closed=True）。
            area, perimeter = cv2.contourArea(c), cv2.arcLength(c, True)
            # 面积太小或周长为零则跳过（同时防止后面除零）。
            if area < 30 or perimeter == 0:
                continue
            # 重点：圆度 circularity = 4πA/P²（正圆为 1，越接近 1 越圆）。
            circularity = 4 * np.pi * area / perimeter ** 2
            # 最小外接圆：圆心 (x,y)、半径 r。
            (x, y), r = cv2.minEnclosingCircle(c)
            # 半径 >4 且圆度 >0.65 才视为候选环。
            if r > 4 and circularity > .65:
                candidates.append((area * circularity, x, y, r))
        # 无候选则返回 None。
        if not candidates:
            return None
        # 取"面积×圆度"最大的候选作为环靶。
        _, x, y, r = max(candidates)
        # 返回环靶结果：id=0 表示环靶，尺寸为直径 2r。
        return {'id': 0, 'score': 1., 'x': float(x), 'y': float(y), 'size': float(r * 2)}


def main():
    # ROS 2 依赖在函数内导入：仅运行节点时才需要，便于离线复用上面的识别类。
    import rclpy  # ROS 2 Python 客户端库
    from rclpy.executors import ExternalShutdownException  # 外部关闭异常
    from rclpy.node import Node  # 节点基类
    from rclpy.qos import QoSProfile, ReliabilityPolicy  # QoS 配置
    from ament_index_python.packages import get_package_share_directory  # 查包资源目录
    from cv_bridge import CvBridge  # ROS Image ↔ OpenCV 图像互转
    from sensor_msgs.msg import Image  # 图像消息类型
    from std_msgs.msg import String  # 字符串消息类型（JSON 载体）

    class VisionNode(Node):
        # 视觉节点：订阅请求与相机图像，用上面的识别器处理后发布结果。
        def __init__(self):
            # 注册节点名 competition_vision。
            super().__init__('competition_vision')
            # OpenCV 限制为单线程，降低 CPU 占用、避免多线程抢占影响实时性。
            cv2.setNumThreads(1)
            # 初始化：图像转换桥、当前请求、最近一帧图像。
            self.bridge, self.request, self.image = CvBridge(), {}, None
            # 加载地面图片模板（来自本功能包的 pictures 目录）。
            self.ground = GroundRecognizer(Path(get_package_share_directory('land_clearance_mission')) / 'pictures')
            # 加载靶标纹理模板：优先用随包上传的 targets/（不依赖评测环境里官方仿真包的路径）。
            self.targets = TargetRecognizer(self.find_target_textures(get_package_share_directory))
            # 发布识别结果到 /mission/vision（JSON 字符串）。
            self.result = self.create_publisher(String, '/mission/vision', 10)
            # 订阅识别请求 /mission/vision_request（含 mode/point 等字段）。
            self.create_subscription(String, '/mission/vision_request', self.on_request, 10)
            # 视觉决策只需最新图像，队列深度 1 防止处理期间旧帧积压。
            # BEST_EFFORT 尽力而为 + 深度 1：宁可丢旧帧，也要降低延迟。
            self.create_subscription(Image, '/camera/image', self.on_image,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
            # 定时器每 0.08 s（约 12.5 Hz）触发一次处理。
            self.create_timer(.08, self.process)

        @staticmethod
        def find_target_textures(get_share):
            """返回随包上传的靶面纹理目录（targets/）。

            平台禁止参赛代码访问评测环境的仿真资源目录（读取贴图可能泄露本轮
            随机分配），所以这里**只读本功能包内的 targets/**，
            不做任何 /opt 或官方包目录的回退探测。
            """
            directory = Path(get_share('land_clearance_mission')) / 'targets'
            # 只接受“本包自带”的 1.png..5.png 与 board.png。
            if (directory / '1.png').is_file() and (directory / 'board.png').is_file():
                return directory
            raise FileNotFoundError(
                'Bundled target textures missing in package targets/: ' + str(directory))

        def on_request(self, msg):
            # 收到请求：把 JSON 字符串解析成字典保存。
            self.request = json.loads(msg.data)

        def on_image(self, msg):
            # 收到图像：只保留最新一帧。
            self.image = msg

        def process(self):
            # 没请求或没图像就不处理。
            if not self.request or self.image is None:
                return
            # 取走当前图像并立即清空，保证下一轮拿到的是新帧。
            msg, self.image = self.image, None
            # ROS 图像消息转 OpenCV BGR 图像。
            image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            # 请求中的模式：ground / ring / 其它（默认按靶标处理）。
            mode = self.request.get('mode')
            if mode == 'ground':
                # 地面图片识别（可选传入任务点 point）。
                result = self.ground.detect(image, self.request.get('point'))
                # 结果包装成列表（无结果则空列表）。
                items = [] if result is None else [result]
            elif mode == 'ring':
                # 环靶识别。
                result = self.targets.ring(image)
                items = [] if result is None else [result]
            else:
                # 默认：9×9 编码靶标识别（可能有多个）。
                items = self.targets.markers(image)
            # 发布结果：把原请求、时间戳(秒+纳秒)、图像宽高与 items 合并成 JSON。
            self.result.publish(String(data=json.dumps({**self.request,
                'stamp': msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                'width': msg.width, 'height': msg.height, 'items': items})))

    # 初始化 ROS 2 上下文。
    rclpy.init()
    # 创建视觉节点实例。
    node = VisionNode()
    try:
        # 自旋：持续处理订阅回调与定时器。
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # Ctrl-C 或外部关闭属正常退出，忽略。
        pass
    except RuntimeError:
        # 其它 RuntimeError：若上下文仍正常则向上抛出，否则吞掉（多为关闭期）。
        if rclpy.ok():
            raise
    finally:
        # 销毁节点，释放资源。
        node.destroy_node()
        # 若上下文仍有效则关闭 ROS 2。
        if rclpy.ok():
            rclpy.shutdown()
