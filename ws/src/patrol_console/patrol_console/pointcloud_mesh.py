"""3D 点云后处理：统计离群点过滤、法线估计、TSDF 融合与 Marching Cubes 网格重建。

输入是任意 map 坐标系下的彩色/单色点云（来自 3D LiDAR LIO 或深度相机体素图）；
不依赖 ROS，可离线测试。TSDF 使用点云法线加权的 surfel splatting 建立截断符号
距离场，再由 VTK Marching Cubes 提取等值面，输出：
  - 清洗后的点云 PLY（离群点过滤）
  - 三角网格 PLY / OBJ
  - TSDF 体数据 NPZ（origin / resolution / truncation / grid）
网格法线默认朝向最近的传感器位姿（传入 origins 时），因此墙面、家具、地面的
正负方向与机器人观测到的自由空间一致；没有轨迹时退回以点云中心为参考方向。
"""
import math
import os
import time

import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

DEFAULTS = {
    'outlier_k': 20,
    'outlier_std_ratio': 2.5,
    'normal_k': 16,
    'tsdf_voxel': 0.05,
    'tsdf_truncation': 0.12,
    'mesh_input_voxel': 0.035,
    'min_keep_points': 200,
}


def _colors_or_none(points, colors):
    if colors is None:
        return None
    colors = np.asarray(colors, dtype=np.uint8).reshape(-1, 3)
    if colors.shape[0] != points.shape[0]:
        return None
    return colors


def voxel_downsample(points, colors=None, voxel=0.04, return_index=False):
    """体素降采样：返回体素内均值点与均值颜色。"""
    points = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    colors = _colors_or_none(points, colors)
    if points.shape[0] == 0:
        return (points, colors, np.zeros(0, dtype=np.int64)) if return_index \
            else (points, colors)
    voxel = max(1e-4, float(voxel))
    idx = np.floor(points / voxel).astype(np.int64)
    # 平移避免负坐标 pack 冲突：逐轴转无符号后组合
    mins = idx.min(axis=0)
    keys = (idx[:, 0] - mins[0]) * (int(idx[:, 1].max() - mins[1] + 1))
    keys = (keys + (idx[:, 1] - mins[1])) * int(idx[:, 2].max() - mins[2] + 1)
    keys = keys + (idx[:, 2] - mins[2])
    uniq, inverse, counts = np.unique(keys, return_inverse=True,
                                      return_counts=True)
    n = uniq.size
    out = np.zeros((n, 3), dtype=np.float64)
    for axis in range(3):
        out[:, axis] = np.bincount(
            inverse, weights=points[:, axis], minlength=n) / counts
    out_colors = None
    if colors is not None:
        out_colors = np.zeros((n, 3), dtype=np.uint8)
        for c in range(3):
            out_colors[:, c] = np.clip(np.rint(
                np.bincount(inverse, weights=colors[:, c].astype(np.float64),
                            minlength=n) / counts), 0, 255).astype(np.uint8)
    if return_index:
        # 每个体素取代表点（离均值最近的点索引，便于后续取颜色）
        # 简化：取每个体素第一个点
        first = np.full(n, -1, dtype=np.int64)
        for i in range(points.shape[0] - 1, -1, -1):
            first[inverse[i]] = i
        rep = np.where(first >= 0, first, 0)
        return out, out_colors, rep
    return out, out_colors


def statistical_outlier_filter(points, colors=None, k=20, std_ratio=2.5):
    """统计离群点滤波（SOR）：k 近邻平均距离超过均值 + std_ratio * 标准差则剔除。"""
    points = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    colors = _colors_or_none(points, colors)
    finite = np.isfinite(points).all(axis=1)
    if colors is not None:
        finite &= np.isfinite(colors).all(axis=1)
    n = points.shape[0]
    if n == 0:
        return {'points': points, 'colors': colors, 'keep_mask': np.zeros(0, bool),
                'removed': 0, 'threshold': 0.0, 'mean_dist': 0.0, 'std_dist': 0.0}
    good_idx = np.flatnonzero(finite)
    pts = points[good_idx]
    use_k = max(2, min(int(k), pts.shape[0] - 1))
    tree = cKDTree(pts)
    distances, _ = tree.query(pts, k=use_k + 1, workers=-1)
    mean_d = distances[:, 1:].mean(axis=1)
    mu = float(mean_d.mean())
    sigma = float(mean_d.std())
    threshold = mu + float(std_ratio) * sigma
    keep_good = mean_d <= threshold
    if keep_good.sum() < min(200, max(20, pts.shape[0] // 2)):
        # 点云本身很少时不强行删到空
        keep_good = np.ones_like(keep_good, dtype=bool)
    keep_mask = np.zeros(n, dtype=bool)
    keep_mask[good_idx[keep_good]] = True
    out_points = points[keep_mask]
    out_colors = colors[keep_mask] if colors is not None else None
    return {
        'points': out_points,
        'colors': out_colors,
        'keep_mask': keep_mask,
        'removed': int(n - out_points.shape[0]),
        'threshold': round(threshold, 5),
        'mean_dist': round(mu, 5),
        'std_dist': round(sigma, 5),
    }


def estimate_normals(points, k=16, origins=None, chunk=20000):
    """PCA 法线估计，并朝向最近传感器位姿（无 origins 时朝向点云质心）。"""
    points = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    n = points.shape[0]
    normals = np.zeros((n, 3), dtype=np.float64)
    if n == 0:
        return normals
    if n < 3:
        normals[:, 2] = 1.0
        return normals
    tree = cKDTree(points)
    use_k = max(3, min(int(k), n))
    for start in range(0, n, int(chunk)):
        end = min(n, start + int(chunk))
        block = points[start:end]
        _, idx = tree.query(block, k=use_k, workers=-1)
        nb = points[idx]  # (m, k, 3)
        centered = nb - nb.mean(axis=1, keepdims=True)
        cov = np.einsum('mki,mkj->mij', centered, centered) / float(use_k)
        _, vecs = np.linalg.eigh(cov)  # 特征值升序，[:, :, 0] 为最小特征向量
        normals[start:end] = vecs[:, :, 0]
    # 方向：朝向最近的观测位姿（自由空间一侧）
    if origins is not None and len(origins) > 0:
        origins = np.asarray(origins, dtype=np.float64).reshape(-1, 3)
        otree = cKDTree(origins)
        _, oi = otree.query(points, k=1, workers=-1)
        ref = origins[oi] - points
    else:
        ref = points.mean(axis=0, keepdims=True) - points
    dots = np.einsum('ij,ij->i', normals, ref)
    flip = dots < 0
    normals[flip] *= -1.0
    # 归一化
    norm = np.linalg.norm(normals, axis=1, keepdims=True)
    normals = normals / np.maximum(norm, 1e-12)
    return normals


def build_tsdf(points, normals, resolution=0.05, truncation=0.12,
               pad=None, chunk=12000):
    """点云法线 surfel splatting 构建 TSDF 体数据（numpy 数组，z 变化最快）。"""
    points = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    normals = np.asarray(normals, dtype=np.float64).reshape(-1, 3)
    if points.shape[0] == 0:
        raise ValueError('TSDF 输入点云为空')
    resolution = max(0.01, float(resolution))
    truncation = max(resolution * 1.2, float(truncation))
    pad = truncation + resolution * 2.0 if pad is None else float(pad)
    low = points.min(axis=0) - pad
    high = points.max(axis=0) + pad
    dims = np.maximum(4, np.ceil((high - low) / resolution).astype(int) + 1)
    # 限制最大网格规模，防止极端坐标把内存打爆
    max_voxels = 12_000_000
    if int(np.prod(dims)) > max_voxels:
        scale = (max_voxels / float(np.prod(dims))) ** (1.0 / 3.0)
        resolution = resolution / scale
        truncation = max(resolution * 1.2, truncation)
        dims = np.maximum(4, np.ceil((high - low) / resolution).astype(int) + 1)
    nx, ny, nz = [int(v) for v in dims]
    total = nx * ny * nz
    radius = int(math.ceil(truncation / resolution))
    offsets = np.stack(np.meshgrid(
        np.arange(-radius, radius + 1), np.arange(-radius, radius + 1),
        np.arange(-radius, radius + 1), indexing='ij'), axis=-1).reshape(-1, 3)
    weight_sum = np.zeros(total, dtype=np.float32)
    value_sum = np.zeros(total, dtype=np.float32)
    inv_res = 1.0 / resolution
    tan_limit2 = (2.2 * resolution) ** 2
    normal_w = max(resolution * 1.2, resolution)
    for start in range(0, points.shape[0], int(chunk)):
        end = min(points.shape[0], start + int(chunk))
        p = points[start:end]
        nrm = normals[start:end]
        base = np.floor((p - low) * inv_res).astype(np.int32)
        # (m, K, 3)
        vox = base[:, None, :] + offsets[None, :, :]
        valid = ((vox[:, :, 0] >= 0) & (vox[:, :, 0] < nx)
                 & (vox[:, :, 1] >= 0) & (vox[:, :, 1] < ny)
                 & (vox[:, :, 2] >= 0) & (vox[:, :, 2] < nz))
        if not valid.any():
            continue
        vi, vj, vk = vox[:, :, 0], vox[:, :, 1], vox[:, :, 2]
        # 体素中心世界坐标
        cw = low[None, None, :] + (vox.astype(np.float64) + 0.5) * resolution
        diff = cw - p[:, None, :]
        sdf = np.einsum('mkj,mj->mk', diff, nrm)
        dist2 = np.einsum('mkj,mkj->mk', diff, diff)
        tang2 = np.maximum(0.0, dist2 - sdf * sdf)
        keep = valid & (np.abs(sdf) < truncation) & (tang2 <= tan_limit2)
        idx = ((vi * ny + vj) * nz + vk)[keep]
        val = (sdf[keep] / truncation).astype(np.float32)
        # 权重：法向近表面权重大，切向衰减
        w = np.clip(1.0 - np.abs(sdf[keep]) / truncation, 0.0, 1.0)
        w *= np.exp(-tang2[keep] / (2.0 * normal_w ** 2))
        w = w.astype(np.float32)
        weight_sum += np.bincount(idx, weights=w, minlength=total).astype(np.float32)
        value_sum += np.bincount(idx, weights=val * w,
                                 minlength=total).astype(np.float32)
    tsdf = np.full(total, 1.0, dtype=np.float32)
    got = weight_sum > 1e-6
    tsdf[got] = np.clip(value_sum[got] / weight_sum[got], -1.0, 1.0)
    tsdf = tsdf.reshape(nx, ny, nz)
    # 轻微平滑，降低体素阶梯；不影响未观测区域的 +1 边界
    if got.any():
        tsdf = ndimage.gaussian_filter(tsdf, sigma=0.55)
    return {
        'tsdf': tsdf,
        'origin': low,
        'resolution': float(resolution),
        'truncation': float(truncation),
        'dims': (nx, ny, nz),
    }


def marching_cubes(tsdf, origin, resolution, iso=0.0):
    """用 VTK Marching Cubes 从 TSDF 提等值面，返回 (vertices Nx3, faces Mx3)。"""
    try:
        import vtk
        from vtk.util.numpy_support import numpy_to_vtk, vtk_to_numpy
    except Exception as exc:  # noqa: BLE001
        raise RuntimeError(f'网格重建需要 python3-vtk9/VTK：{exc}') from exc
    tsdf = np.ascontiguousarray(tsdf, dtype=np.float32)
    nx, ny, nz = tsdf.shape
    image = vtk.vtkImageData()
    image.SetDimensions(nx, ny, nz)
    image.SetSpacing(float(resolution), float(resolution), float(resolution))
    image.SetOrigin(float(origin[0]), float(origin[1]), float(origin[2]))
    # numpy tsdf 形状 (nx, ny, nz)，'F' 顺序让 x 变化最快，正好符合 VTK
    flat = np.ascontiguousarray(tsdf).ravel(order='F')
    vtk_arr = numpy_to_vtk(flat, deep=True, array_type=vtk.VTK_FLOAT)
    image.GetPointData().SetScalars(vtk_arr)

    mc = vtk.vtkMarchingCubes()
    mc.SetInputData(image)
    mc.SetValue(0, float(iso))
    mc.ComputeNormalsOn()
    mc.ComputeGradientsOff()
    mc.ComputeScalarsOff()
    mc.Update()
    poly = mc.GetOutput()
    if poly is None or poly.GetNumberOfPoints() == 0:
        return np.zeros((0, 3), np.float64), np.zeros((0, 3), np.int32)

    # 可选轻量平滑 + 清理
    try:
        smoother = vtk.vtkWindowedSincPolyDataFilter()
        smoother.SetInputData(poly)
        smoother.SetNumberOfIterations(8)
        smoother.BoundarySmoothingOn()
        smoother.FeatureEdgeSmoothingOn()
        smoother.SetFeatureAngle(60.0)
        smoother.SetPassBand(0.12)
        smoother.NonManifoldSmoothingOn()
        smoother.NormalizeCoordinatesOn()
        smoother.Update()
        poly = smoother.GetOutput()
        clean = vtk.vtkCleanPolyData()
        clean.SetInputData(poly)
        clean.SetTolerance(1e-5)
        clean.Update()
        poly = clean.GetOutput()
    except Exception:  # noqa: BLE001
        pass

    pts_vtk = poly.GetPoints().GetData()
    verts = np.asarray(vtk_to_numpy(pts_vtk), dtype=np.float64).reshape(-1, 3)
    polys = poly.GetPolys()
    if polys is None or polys.GetNumberOfCells() == 0:
        return verts, np.zeros((0, 3), np.int32)
    raw = np.asarray(vtk_to_numpy(polys.GetData()), dtype=np.int64)
    # 三角形：[3,a,b,c, 3,...]
    if raw.size >= 4 and raw[0] == 3 and raw.size % 4 == 0:
        faces = raw.reshape(-1, 4)[:, 1:4].astype(np.int32)
    else:
        # 兼容旧式 connectivity/offsets API
        conn = polys.GetConnectivityArray()
        offs = polys.GetOffsetsArray()
        c = vtk_to_numpy(conn) if conn is not None else np.zeros(0, np.int64)
        o = vtk_to_numpy(offs) if offs is not None else np.zeros(0, np.int64)
        tri = []
        for start, end in zip(o[:-1], o[1:]):
            if end - start == 3:
                tri.append(c[start:end])
        faces = np.asarray(tri, dtype=np.int32).reshape(-1, 3)
    return verts, faces


def write_mesh_ply(path, vertices, faces, comments=()):
    """写二进制小端三角网格 PLY（vertex x/y/z float + face uchar/int list）。"""
    vertices = np.asarray(vertices, dtype='<f4').reshape(-1, 3)
    faces = np.asarray(faces, dtype='<i4').reshape(-1, 3)
    header = ['ply', 'format binary_little_endian 1.0']
    header += [f'comment {item}' for item in comments]
    header += [f'element vertex {vertices.shape[0]}',
               'property float x', 'property float y', 'property float z',
               f'element face {faces.shape[0]}',
               'property list uchar int vertex_indices', 'end_header']
    face_dtype = np.dtype([('n', 'u1'), ('i', '<i4', (3,))])
    face_rows = np.empty(faces.shape[0], dtype=face_dtype)
    face_rows['n'] = 3
    face_rows['i'] = faces
    tmp = f'{path}.tmp'
    with open(tmp, 'wb') as fp:
        fp.write(('\n'.join(header) + '\n').encode('ascii'))
        fp.write(vertices.tobytes())
        fp.write(face_rows.tobytes())
    os.replace(tmp, path)


def write_obj(path, vertices, faces, comments=()):
    """写 ASCII OBJ 网格。"""
    lines = [f'# {item}' for item in comments]
    for x, y, z in np.asarray(vertices, dtype=np.float64):
        lines.append(f'v {x:.5f} {y:.5f} {z:.5f}')
    for a, b, c in np.asarray(faces, dtype=np.int64):
        lines.append(f'f {a + 1} {b + 1} {c + 1}')
    tmp = f'{path}.tmp'
    with open(tmp, 'w', encoding='ascii') as fp:
        fp.write('\n'.join(lines) + '\n')
    os.replace(tmp, path)


def reconstruct_pointcloud(points, colors=None, origins=None, options=None):
    """完整 3D 后处理流水线：SOR → 降采样/法线 → TSDF → Marching Cubes。

    返回 dict：过滤后的点云/颜色、网格顶点/面、TSDF 体数据与统计信息。
    """
    opts = dict(DEFAULTS)
    if options:
        opts.update({k: v for k, v in options.items() if v is not None})
    t0 = time.time()
    points = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    colors = _colors_or_none(points, colors)
    if points.shape[0] < 10:
        raise ValueError('3D 点云点太少，无法重建')
    clean = statistical_outlier_filter(
        points, colors, k=int(opts['outlier_k']),
        std_ratio=float(opts['outlier_std_ratio']))
    clean_xyz = clean['points']
    clean_colors = clean['colors']
    if clean_xyz.shape[0] < 20:
        raise ValueError('离群点过滤后点云不足')
    # 网格输入：按体素降采样，减少法线/TSDF 计算量
    mesh_xyz, _ = voxel_downsample(
        clean_xyz, None, voxel=float(opts['mesh_input_voxel']))
    # 若降采样后仍太大，再抽稀到 12 万点以内
    if mesh_xyz.shape[0] > 120000:
        stride = int(math.ceil(mesh_xyz.shape[0] / 120000.0))
        mesh_xyz = mesh_xyz[::stride]
    normals = estimate_normals(
        mesh_xyz, k=int(opts['normal_k']), origins=origins)
    tsdf_data = build_tsdf(
        mesh_xyz, normals, resolution=float(opts['tsdf_voxel']),
        truncation=float(opts['tsdf_truncation']))
    verts, faces = marching_cubes(
        tsdf_data['tsdf'], tsdf_data['origin'], tsdf_data['resolution'])
    stats = {
        'input_points': int(points.shape[0]),
        'filtered_points': int(clean_xyz.shape[0]),
        'removed_outliers': int(clean['removed']),
        'outlier_threshold': clean['threshold'],
        'outlier_mean_dist': clean['mean_dist'],
        'outlier_std_dist': clean['std_dist'],
        'mesh_input_points': int(mesh_xyz.shape[0]),
        'tsdf_voxel': tsdf_data['resolution'],
        'tsdf_truncation': tsdf_data['truncation'],
        'tsdf_shape': list(tsdf_data['dims']),
        'mesh_vertices': int(verts.shape[0]),
        'mesh_triangles': int(faces.shape[0]),
        'elapsed_sec': round(time.time() - t0, 2),
    }
    return {
        'points': clean_xyz,
        'colors': clean_colors,
        'vertices': verts,
        'faces': faces,
        'tsdf': tsdf_data,
        'stats': stats,
    }
