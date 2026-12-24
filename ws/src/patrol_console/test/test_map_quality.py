"""栅格质量评估与地图阈值语义回归测试."""
import numpy as np

from patrol_console.map_quality import (
    evaluate_occupancy, occupancy_from_bytes, occupancy_from_image)


def test_unknown_205_preserved_when_free_thresh_is_0196():
    pixels = np.array([[0, 205, 254]], dtype=np.uint8)
    raw = occupancy_from_image(pixels, free_thresh=0.196,
                               occupied_thresh=0.65)
    assert raw.tolist() == [[100, -1, 0]]


def test_threshold_025_bug_turns_unknown_into_free():
    # 记录旧版行为：free_thresh=0.25 会把 205（未知）误判为自由区
    pixels = np.array([[0, 205, 254]], dtype=np.uint8)
    raw = occupancy_from_image(pixels, free_thresh=0.25,
                               occupied_thresh=0.65)
    assert raw.tolist() == [[100, 0, 0]]


def test_quality_metrics_penalize_unknown_and_noise():
    clean = np.zeros((20, 20), dtype=np.int8)
    clean[0, :] = clean[-1, :] = clean[:, 0] = clean[:, -1] = 100
    full = evaluate_occupancy(clean, 0.05)
    assert full['known_ratio'] == 1.0
    assert full['frontier_cells'] == 0
    assert full['quality_score'] > 95

    partial = clean.copy()
    partial[5:15, 5:15] = -1
    cut = evaluate_occupancy(partial, 0.05)
    assert cut['known_ratio'] < 1.0
    assert cut['frontier_cells'] > 0
    assert cut['quality_score'] < full['quality_score']

    noisy = clean.copy()
    noisy[8, 8] = 100       # 单格孤点
    metrics = evaluate_occupancy(noisy, 0.05)
    assert metrics['noise_ratio'] > 0
    assert metrics['quality_score'] < full['quality_score']


def test_unknown_or_empty_map_scores_zero():
    # 全未知/空图不能因为“无噪点、无前沿”而拿到虚高分数
    assert evaluate_occupancy(np.full((20, 20), -1, dtype=np.int8))[
        'quality_score'] == 0.0
    assert evaluate_occupancy(np.zeros((0, 0), dtype=np.int8))[
        'quality_score'] == 0.0


def test_occupancy_from_bytes_rejects_invalid_shape():
    import pytest

    with pytest.raises(ValueError):
        occupancy_from_bytes(b'\x00\x00', 0, 2)
    with pytest.raises(ValueError):
        occupancy_from_bytes(b'\x00', 2, 2)
