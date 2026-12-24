"""栅格地图质量评估：把「这张图能不能用于导航」量化成可比较的指标。

只看地图自身，不依赖真值世界：
- known_ratio      已知格（自由+障碍）占地图矩形比例；漏扫房间会明显偏低
- largest_free    最大连通自由区域占全部自由格比例；门洞被墙封死/地图断裂会变低
- noise_ratio     1~2 格障碍孤点占障碍格比例；单帧噪点/重影会抬高
- frontier_cells  已知自由格紧邻未知格的数量；还有大片未探索边界时偏多
- enclosed_unknown 被已知区域包围的未知格占比；漏扫的封闭房间/家具后阴影
- quality_score   0~100 综合分（已知 35 + 连通 25 + 去噪 20 + 完整 20）

输入统一为 OccupancyGrid 的 int8 语义：-1 未知、0 自由、>=50 障碍。
"""
import numpy as np


MAP_KEYS = ('width', 'height', 'resolution', 'origin')


def occupancy_from_bytes(data, width, height):
    """media.map_grid 的 data（int8 字节）→ int8 二维数组，行 0 = 南侧。"""
    width, height = int(width), int(height)
    if width <= 0 or height <= 0 or len(data) != width * height:
        raise ValueError(
            f'非法栅格数据：{width}×{height}，数据长度 {len(data)}')
    raw = np.frombuffer(data, dtype=np.int8)
    if raw.size != width * height:
        raw = np.frombuffer(data, dtype=np.uint8).astype(np.int8)
    return raw.astype(np.int8, copy=False).reshape(height, width)


def occupancy_from_image(image, negate=0, occupied_thresh=0.65,
                         free_thresh=0.25):
    """灰度 PGM/PNG（PIL Image 或 ndarray）→ OccupancyGrid 三态数组。"""
    pixels = np.asarray(image, dtype=np.uint8)
    occ = (255.0 - pixels.astype(np.float32)) / 255.0
    if negate:
        occ = 1.0 - occ
    raw = np.full(pixels.shape, -1, dtype=np.int8)
    raw[occ > float(occupied_thresh)] = 100
    raw[occ < float(free_thresh)] = 0
    return raw


def _components(mask, connectivity=4):
    """连通域统计：返回 [(size, touches_border), ...]。

    用一圈 False 边框 + 一维下标展开，避免逐邻域做二维边界判断；
    numpy 布尔数组转 Python list 后访问更快，331×265 栅格约提速 2~3 倍。
    """
    height, width = mask.shape
    stride = width + 2
    padded = np.zeros((height + 2, stride), dtype=bool)
    padded[1:-1, 1:-1] = mask
    flat = padded.ravel().tolist()
    seen = [False] * len(flat)
    if connectivity == 8:
        offsets = (-stride - 1, -stride, -stride + 1, -1,
                   1, stride - 1, stride, stride + 1)
    else:
        offsets = (-stride, stride, -1, 1)
    result = []
    for idx, value in enumerate(flat):
        if not value or seen[idx]:
            continue
        seen[idx] = True
        stack = [idx]
        size = 0
        border = False
        while stack:
            cur = stack.pop()
            size += 1
            y, x = divmod(cur, stride)
            if y == 1 or x == 1 or y == height or x == width:
                border = True
            for off in offsets:
                nxt = cur + off
                if flat[nxt] and not seen[nxt]:
                    seen[nxt] = True
                    stack.append(nxt)
        result.append((size, border))
    return result


def evaluate_occupancy(raw, resolution=0.03):
    """对三态 OccupancyGrid 数组计算质量指标。"""
    raw = np.asarray(raw, dtype=np.int8)
    height, width = raw.shape
    free = raw == 0
    occupied = raw >= 50
    unknown = raw < 0
    total = int(raw.size)
    free_cells = int(free.sum())
    occupied_cells = int(occupied.sum())
    unknown_cells = int(unknown.sum())
    known_cells = free_cells + occupied_cells

    # 8 邻域内存在未知格的自由格：未探索前沿
    near_unknown = np.zeros_like(unknown, dtype=bool)
    near_unknown[1:, :] |= unknown[:-1, :]
    near_unknown[:-1, :] |= unknown[1:, :]
    near_unknown[:, 1:] |= unknown[:, :-1]
    near_unknown[:, :-1] |= unknown[:, 1:]
    near_unknown[1:, 1:] |= unknown[:-1, :-1]
    near_unknown[1:, :-1] |= unknown[:-1, 1:]
    near_unknown[:-1, 1:] |= unknown[1:, :-1]
    near_unknown[:-1, :-1] |= unknown[1:, 1:]
    frontier_cells = int((free & near_unknown).sum())

    free_comps = _components(free, 4)
    largest_free = max((item[0] for item in free_comps), default=0)
    occupied_comps = _components(occupied, 8)
    noisy_cells = sum(size for size, _ in occupied_comps if size <= 2)

    unknown_comps = _components(unknown, 4)
    enclosed_unknown = sum(size for size, border in unknown_comps if not border)

    known_ratio = known_cells / max(1, total)
    largest_free_ratio = largest_free / max(1, free_cells)
    noise_ratio = noisy_cells / max(1, occupied_cells)
    frontier_ratio = frontier_cells / max(1, free_cells)
    enclosed_ratio = enclosed_unknown / max(1, unknown_cells)
    # 完整度：前沿/自由格超过 2% 说明还有成片边界没扫到；包围未知越少越好
    # 全未知/空图没有任何已建成的自由空间，不能因“无噪点、无前沿”拿虚高分
    if known_cells == 0 or free_cells == 0:
        completeness = 0.0
        score = 0.0
    else:
        completeness = max(0.0, 1.0 - frontier_ratio / 0.02) * 0.6 \
            + max(0.0, 1.0 - enclosed_ratio) * 0.4
        score = (known_ratio * 35.0 + largest_free_ratio * 25.0
                 + max(0.0, 1.0 - noise_ratio * 10.0) * 20.0
                 + completeness * 20.0)
    area = float(resolution) * float(resolution)
    return {
        'width': int(width),
        'height': int(height),
        'resolution': float(resolution),
        'total_cells': total,
        'free_cells': free_cells,
        'occupied_cells': occupied_cells,
        'unknown_cells': unknown_cells,
        'known_ratio': round(known_ratio, 4),
        'largest_free_component_ratio': round(largest_free_ratio, 4),
        'noise_ratio': round(noise_ratio, 4),
        'occupied_components': len(occupied_comps),
        'free_components': len(free_comps),
        'frontier_cells': frontier_cells,
        'frontier_ratio': round(frontier_ratio, 5),
        'enclosed_unknown_cells': int(enclosed_unknown),
        'enclosed_unknown_ratio': round(enclosed_ratio, 4),
        'known_area_m2': round(known_cells * area, 2),
        'free_area_m2': round(free_cells * area, 2),
        'occupied_area_m2': round(occupied_cells * area, 2),
        'quality_score': round(max(0.0, min(100.0, score)), 1),
    }


def evaluate_grid(grid):
    """评估 media.map_grid() 返回的字典。"""
    raw = occupancy_from_bytes(grid['data'], grid['width'], grid['height'])
    result = evaluate_occupancy(raw, float(grid.get('resolution', 0.03)))
    result['origin'] = list(grid.get('origin', [0.0, 0.0, 0.0]))
    return result


def evaluate_yaml(yaml_path):
    """评估磁盘上的 nav2 地图 yaml + pgm。"""
    import os

    import yaml
    from PIL import Image

    yaml_path = os.path.abspath(os.path.expanduser(str(yaml_path)))
    with open(yaml_path, 'r', encoding='utf-8') as fp:
        meta = yaml.safe_load(fp) or {}
    image_path = str(meta.get('image') or '')
    if not image_path:
        raise ValueError(f'{yaml_path} 缺少 image 字段')
    base_dir = os.path.realpath(os.path.dirname(yaml_path))
    if not os.path.isabs(image_path):
        image_path = os.path.join(base_dir, image_path)
    # 地图 yaml 来自地图库，image 字段不允许越出该目录（防路径穿越读任意文件）
    real_image = os.path.realpath(image_path)
    if os.path.commonpath([real_image, base_dir]) != base_dir:
        raise ValueError(f'地图 image 路径越界：{image_path}')
    image = Image.open(real_image).convert('L')
    raw = occupancy_from_image(
        image, int(meta.get('negate', 0)),
        float(meta.get('occupied_thresh', 0.65)),
        float(meta.get('free_thresh', 0.25)))
    result = evaluate_occupancy(raw, float(meta.get('resolution', 0.05)))
    result['origin'] = [float(v) for v in meta.get('origin', [0, 0, 0])]
    result['name'] = os.path.splitext(os.path.basename(yaml_path))[0]
    return result
