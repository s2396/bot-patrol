"""3D 后处理：离群点过滤、TSDF/Marching Cubes 网格重建离线测试."""
import numpy as np

from patrol_console.pointcloud_mesh import (
    build_tsdf,
    estimate_normals,
    marching_cubes,
    reconstruct_pointcloud,
    statistical_outlier_filter,
    voxel_downsample,
)


def _box_shell(n=18, size=0.4, center=(0.0, 0.0, 0.5)):
    """生成一个无顶/有顶立方体表面点云，法线朝外。"""
    g = np.linspace(-size / 2, size / 2, n)
    pts = []
    # 六个面
    for axis in range(3):
        for sign in (-1.0, 1.0):
            other = [a for a in range(3) if a != axis]
            u, v = np.meshgrid(g, g, indexing='ij')
            face = np.zeros((n * n, 3))
            face[:, axis] = sign * size / 2
            face[:, other[0]] = u.ravel()
            face[:, other[1]] = v.ravel()
            pts.append(face)
    pts = np.vstack(pts) + np.asarray(center)
    return pts


def test_voxel_downsample_merges_and_averages_color():
    pts = np.array([[0.0, 0.0, 0.0], [0.01, 0.01, 0.01],
                    [0.5, 0.5, 0.5]])
    col = np.array([[0, 0, 0], [100, 100, 100], [200, 0, 0]])
    out, cols = voxel_downsample(pts, col, voxel=0.05)
    assert out.shape == (2, 3)
    assert cols.shape == (2, 3)
    assert np.allclose(out[0], [0.005, 0.005, 0.005], atol=1e-6)
    assert cols[0].tolist() == [50, 50, 50]


def test_statistical_outlier_filter_removes_far_noise():
    rng = np.random.default_rng(0)
    dense = rng.normal(0.0, 0.02, (400, 3))
    noise = np.array([[5.0, 5.0, 5.0], [-4.0, 3.0, 2.0]])
    pts = np.vstack([dense, noise])
    res = statistical_outlier_filter(pts, k=12, std_ratio=2.0)
    assert res['removed'] >= 2
    assert np.all(np.linalg.norm(res['points'], axis=1) < 0.5)


def test_estimate_normals_points_toward_origin():
    pts = _box_shell(n=12, size=0.4)
    normals = estimate_normals(pts, k=10, origins=np.array([[0.0, 0.0, 0.5]]))
    # 立方体中心观察：外表面法线应指向中心（反向于外法线）
    center = np.array([0.0, 0.0, 0.5])
    vec = center - pts
    dots = np.einsum('ij,ij->i', normals, vec)
    assert (dots >= -1e-6).mean() > 0.95
    assert np.allclose(np.linalg.norm(normals, axis=1), 1.0, atol=1e-6)


def test_tsdf_and_marching_cubes_reconstruct_box_surface():
    pts = _box_shell(n=16, size=0.4)
    # 原点在盒子中心：外表面法线朝中心，TSDF 在盒子内部为负？这里只验证零等值面
    normals = estimate_normals(pts, k=12, origins=np.array([[0.0, 0.0, 0.5]]))
    data = build_tsdf(pts, normals, resolution=0.04, truncation=0.10)
    assert data['tsdf'].shape == tuple(data['dims'])
    assert np.min(data['tsdf']) < 0 < np.max(data['tsdf'])
    verts, faces = marching_cubes(
        data['tsdf'], data['origin'], data['resolution'])
    assert verts.shape[0] > 100 and faces.shape[0] > 100
    center = np.array([0.0, 0.0, 0.5])
    lo = verts.min(axis=0) - center
    hi = verts.max(axis=0) - center
    # 网格范围应接近中心在 (0,0,0.5) 的 0.4m 盒子
    assert np.all(lo > -0.35) and np.all(hi < 0.35)


def test_reconstruct_pipeline_removes_outlier_and_returns_mesh():
    pts = _box_shell(n=14, size=0.4)
    colors = np.tile(np.array([[120, 90, 60]], dtype=np.uint8),
                     (pts.shape[0], 1))
    pts = np.vstack([pts, [[3.0, 3.0, 3.0]]])
    colors = np.vstack([colors, [[255, 0, 0]]])
    res = reconstruct_pointcloud(
        pts, colors, origins=np.array([[0.0, 0.0, 0.5]]),
        options={'tsdf_voxel': 0.04, 'tsdf_truncation': 0.1,
                 'mesh_input_voxel': 0.03})
    assert res['stats']['removed_outliers'] >= 1
    assert res['stats']['mesh_triangles'] > 100
    assert res['points'].shape[0] < pts.shape[0]
